"""`mission` node: order web page/REST stub + the order state machine on the real (or emulated) robot.

  ros2 run autocart_mission mission --ros-args --params-file config/mission.yaml
  ros2 launch autocart_mission mission.launch.py [navigation:=bench]

Publishes /mission/status (std_msgs/String JSON, 2 Hz) and /mission/report (String JSON, latched, once per order).
Services /mission/cancel and /mission/resume (std_srvs/Trigger) mirror the web buttons for CLI/RViz use.
"""
import json
import os

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .elevator import ElevatorCrossing, ElevatorParams
from .geometry import ArmGeometry, TofParams
from .order import ShelfMap
from .ros_robot import RosRobot, parse_bench_tags
from .safety import SafetyMonitor, SafetyParams
from .state_machine import MissionParams, MissionStateMachine
from .web import MissionController, resolve_token, start_server


def _declare_dataclass(node, prefix, obj, skip=()):
    for k, v in vars(obj).items():
        if k in skip or isinstance(v, dict):
            continue
        val = node.declare_parameter(prefix + k, list(v) if isinstance(v, tuple) else v).value
        setattr(obj, k, type(v)(val) if not isinstance(v, bool) else bool(val))
    return obj


def load_shelves(path):
    import yaml
    with open(path) as f:
        return ShelfMap.from_dict(yaml.safe_load(f))


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission')
        dp = self.declare_parameter
        default_shelves = ''
        try:
            from ament_index_python.packages import get_package_share_directory
            default_shelves = os.path.join(get_package_share_directory('autocart_mission'), 'config', 'shelves.yaml')
        except Exception:  # noqa: BLE001
            pass
        shelves_file = dp('shelves_file', default_shelves).value
        navigation = dp('navigation', 'nav2').value              # nav2 | bench (no driving, robot already parked)
        web_host = dp('web_host', '127.0.0.1').value
        web_port = dp('web_port', 8080).value
        web_token, generated = resolve_token(web_host, dp('web_token', '').value)
        # THE module switch (sw/constants.yaml end_effector -> mission.yaml): so100 (default) | elbow (fallback)
        end_effector = dp('end_effector', 'so100').value
        if end_effector not in ('so100', 'elbow'):
            raise ValueError('end_effector must be so100 or elbow, got %r' % end_effector)
        geo = _declare_dataclass(self, 'geometry.', ArmGeometry())
        mp = _declare_dataclass(self, 'mission.', MissionParams())
        sp = _declare_dataclass(self, 'safety.', SafetyParams())
        tp = _declare_dataclass(self, 'tof.', TofParams())
        ep = _declare_dataclass(self, 'elevator.', ElevatorParams())
        mp.vmax = {'lift_joint': dp('vmax.lift', 0.012).value, 'arm_joint': dp('vmax.arm', 0.050).value,
                   'head_pan_joint': dp('vmax.pan', 1.57).value, 'gripper_joint': dp('vmax.gripper', 0.15).value,
                   'elbow_joint': dp('vmax.elbow', 2.618).value}
        self.robot = RosRobot(
            self, navigation=navigation,
            tag_frame_fmt=dp('tag_frame_fmt', 'tag36h11:{id}').value,
            base_frame=dp('base_frame', 'base_footprint').value,
            tag_samples=dp('tag_samples', 5).value,
            tag_max_spread=dp('tag_max_spread', 0.010).value,
            people_topic=dp('people_topic', '/people/nearest_distance').value,
            scan_topic=dp('scan_topic', '/scan_filtered').value,
            cmd_vel_topic=dp('cmd_vel_topic', '/cmd_vel').value,
            nudge_speed=dp('nudge_speed', 0.05).value,
            nudge_min_speed=dp('nudge_min_speed', 0.03).value,
            nudge_tol=dp('nudge_tol', 0.005).value,
            vmax=mp.vmax,
            bench_tags=parse_bench_tags(dp('bench_tags', '').value),
            speed_limit_topic=dp('speed_limit_topic', '/speed_limit').value,
            bridge_node=dp('bridge_node', '/bridge').value,
            corridor_front_x=dp('safety.corridor_front_x', 0.245).value,
            corridor_half_width=dp('safety.corridor_half_width', 0.25).value,
            laser_xy=tuple(dp('laser_xy', [0.234, 0.0]).value),
            end_effector=end_effector)
        self.shelves = load_shelves(shelves_file)
        log = self.get_logger()

        def logfn(level, msg):
            # one call site per severity: rclpy refuses a severity change at the same call site
            if level == 'error':
                log.error(msg)
            elif level == 'warn':
                log.warning(msg)
            else:
                log.info(msg)
        if end_effector == 'so100':
            from .so100_mission import So100MissionStateMachine, So100Params
            so = _declare_dataclass(self, 'so100.', So100Params())
            self.sm = So100MissionStateMachine(self.robot, self.shelves, geo, mp, SafetyMonitor(sp), tp, logfn, so)
        else:
            self.sm = MissionStateMachine(self.robot, self.shelves, geo, mp, SafetyMonitor(sp), tp, logfn)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_status = self.create_publisher(String, '/mission/status', 10)
        self.pub_report = self.create_publisher(String, '/mission/report', latched)
        self.ctrl = MissionController(self.sm, self.shelves, self._on_report)
        safety_cb = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self.sm.on_safety_tick, callback_group=safety_cb)
        self.create_timer(0.5, self._pub_status, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(Trigger, '/mission/cancel', self._srv_cancel, callback_group=self.robot.cb)
        self.create_service(Trigger, '/mission/resume', self._srv_resume, callback_group=self.robot.cb)
        # elevator RECIPE (sim/reports/elevator.md, CR-E1): data true = enter (robot at the staging pose facing the
        # door), false = exit (robot at the turn point facing out). Door normal = the heading at the call.
        self.elevator = ElevatorCrossing(self.robot, ep, logfn)
        self.create_service(SetBool, '/autocart/elevator_cross', self._srv_elevator, callback_group=self.robot.cb)
        self.web = start_server(self.ctrl, web_host, web_port, web_token)
        url = 'http://%s:%d/%s' % (web_host, web_port, ('?token=' + web_token) if web_token else '')
        log.info('mission ready: END_EFFECTOR=%s, %d shelves, navigation=%s, order page %s  arm_max=%.3f step_mode=%s'
                 % (end_effector, len(self.shelves.shelves), navigation, url, geo.arm_max, mp.step_mode))
        if generated:
            log.warning('web_host %s is not loopback and web_token was empty: generated token, open %s' % (web_host,
                                                                                                         url))
        if navigation != 'nav2':
            log.warning('BENCH MODE: navigation is skipped; the robot must already be parked at the shelf')

    def _on_report(self, report):
        self.pub_report.publish(String(data=json.dumps(report)))

    def _pub_status(self):
        self.pub_status.publish(String(data=json.dumps(self.sm.status())))

    def _srv_cancel(self, req, res):
        if not self.sm.busy:
            res.success, res.message = False, 'no active order'
        else:
            self.sm.cancel()
            res.success, res.message = True, 'cancel requested'
        return res

    def _srv_elevator(self, req, res):
        if self.sm.busy:
            res.success, res.message = False, 'an order is running'
            return res
        _, _, yaw = self.robot.base_pose()
        r = self.elevator.run('enter' if req.data else 'exit', door_yaw=yaw)
        res.success = r.ok
        res.message = 'ok (%d retries, %d holds)' % (r.retries, r.holds) if r.ok else r.reason
        return res

    def _srv_resume(self, req, res):
        self.sm.resume()
        res.success, res.message = True, 'resume sent'
        return res

    def destroy_node(self):
        try:
            self.web.shutdown()
        except Exception:  # noqa: BLE001
            pass
        if self.sm.busy:
            self.sm.cancel()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

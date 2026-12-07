"""`so100_driver` node (CONTRACT 10): SO-ARM100 (6x STS3215, 12 V) on the Waveshare bus adapter, /dev/autocart_so100.

  ros2 run autocart_so100 so100_driver --ros-args --params-file config/so100.yaml [-p fake:=true]
  ros2 launch autocart_so100 so100.launch.py [fake:=true]

Publishes  /joint_states (so100_* joints, 50 Hz), /so100/powered (std_msgs/Bool, bus answering), /so100/status (String
           JSON 5 Hz: enabled, gate, fault, voltage, per-joint load %, temperature, seated / stowed (encoders,
           elec rev C8: no stow switch; the bridge's base + R9 interlock reads it), holding)
Serves     /so100/follow_path (autocart_interfaces/FollowJointPath), /so100/enable (std_srvs/SetBool: torque on at the
           present position / off), /so100/stop (std_srvs/Trigger: freeze in place, abort the path)
Subscribes /autocart/status (gate: ARMED or HOMING; battery voltage for the ground-fault guard: 0 = unknown, guard
skipped; elec rev C10 measures it again),
           /joint_states (lift_joint for the R1 TCP-height check)
fake:=true runs the same driver on an in-process simulated bus (sts.FakeBus), calibration not required.
"""
import json
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from autocart_interfaces.action import FollowJointPath
from autocart_interfaces.msg import RobotStatus

from . import driver as D
from . import sts
from .calib import Calibration
from .kinematics import JOINTS, ROS_PREFIX, So100Kinematics

MODE_HOMING, MODE_ARMED = 2, 3


def _share(*p):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('autocart_so100'), *p)
    except Exception:  # noqa: BLE001
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', *p)


class So100Node(Node):
    def __init__(self):
        super().__init__('so100_driver')
        dp = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        fake = dp('fake', False)
        port = dp('port', '/dev/autocart_so100')
        baud = dp('baud', 1000000)
        calib_file = dp('calib_file', _share('config', 'so100_calib.json'))
        cfg = D.DriverConfig()
        for k, v in list(vars(cfg).items()):
            if isinstance(v, dict):
                for j in JOINTS:
                    if j in v:
                        v[j] = float(dp('%s.%s' % (k, j), float(v[j])))
            elif isinstance(v, tuple):
                setattr(cfg, k, tuple(dp(k, [float(x) for x in v])))
            elif isinstance(v, bool):
                setattr(cfg, k, bool(dp(k, v)))
            else:
                setattr(cfg, k, type(v)(dp(k, v)))
        if fake:
            cfg.require_calibrated = False
        try:
            cal = Calibration.load(calib_file)
        except (OSError, ValueError) as e:
            self.get_logger().error('calibration %s: %s -> template (torque refused on hardware)' % (calib_file, e))
            cal = Calibration.template()
        if fake:
            ids = cal.ids()
            start = {ids[j]: cal.joints[j].to_raw(cfg.stow_q[k]) for k, j in enumerate(JOINTS)}
            self.bus = sts.FakeBus(list(ids.values()), start)
        else:
            self.bus = None
            self.port, self.baud = port, baud
        log = self.get_logger()

        def logfn(level, msg):
            if level == 'error':
                log.error(msg)
            elif level == 'warn':
                log.warning(msg)
            else:
                log.info(msg)
        self.drv = D.So100Driver(self.bus or _NoBus(), cal, cfg, So100Kinematics(), log=logfn)
        self.fake = fake
        if fake:
            self.drv.set_robot_state(True)          # no ESP32 gate in fake mode unless /autocart/status arrives
            self.drv.set_lift(0.30)                  # until the bridge / sim publishes lift_joint (refreshed in _tick)
        self._lift_seen = False
        self.lock = threading.RLock()
        cb = ReentrantCallbackGroup()
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_pw = self.create_publisher(Bool, '/so100/powered', 10)
        self.pub_st = self.create_publisher(String, '/so100/status', 10)
        self.create_subscription(RobotStatus, '/autocart/status', self._on_status, 10, callback_group=cb)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=cb)
        self.create_service(SetBool, '/so100/enable', self._srv_enable, callback_group=cb)
        self.create_service(Trigger, '/so100/stop', self._srv_stop, callback_group=cb)
        self.action = ActionServer(self, FollowJointPath, '/so100/follow_path', execute_callback=self._execute,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=cb)
        self._status_age = None
        self.create_timer(1.0 / cfg.rate_hz, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.2, self._pub_status, callback_group=MutuallyExclusiveCallbackGroup())
        if dp('auto_enable', False):
            self.drv.want_enabled = True
        # fake only: an item between the jaws whenever the arm is off its rest (bench runs of the full pick)
        self.fake_item = float(dp('fake_grip_item', 0.0)) if fake else 0.0
        log.info('so100_driver: %s, calibration %s (%s)' % ('FAKE bus' if fake else '%s @ %d' % (port, baud),
                                                           calib_file, 'ok' if cal.calibrated else 'TEMPLATE'))

    # ------------------------------------------------------------------ bus (re)connect
    def _ensure_bus(self):
        if self.bus is not None:
            return True
        try:
            self.bus = sts.SerialBus(self.port, self.baud)
            self.drv.bus = self.bus
            self.get_logger().info('opened %s' % self.port)
            return True
        except Exception as e:  # noqa: BLE001 - USB not there (yet)
            self.drv.bus = _NoBus()
            if not getattr(self, '_warned', False):
                self.get_logger().warning('cannot open %s: %s (retrying)' % (self.port, e))
                self._warned = True
            return False

    def _tick(self):
        with self.lock:
            if not self._ensure_bus():
                return
            if self.fake and not self._lift_seen:
                self.drv.set_lift(0.30)                   # fake bench without a bridge: keep the placeholder fresh
            if self._status_age is not None and time.monotonic() - self._status_age > 0.5 and not self.fake:
                self.drv.set_robot_state(False)           # no /autocart/status: gate closed
            if self.fake_item > 0.0 and self.drv.q:
                gid = self.drv.ids['gripper']
                raw = self.drv.cal.joints['gripper'].to_raw(self.fake_item)
                self.bus.servos[gid].obstacle = None if self.drv.is_seated() else (
                    (0, raw) if self.drv.cal.joints['gripper'].sign > 0 else (raw, 4095))
            try:
                self.drv.tick()
            except OSError as e:                          # USB pulled: drop the port, reconnect later
                self.get_logger().error('serial error: %s' % e)
                try:
                    self.bus.close()
                except Exception:  # noqa: BLE001
                    pass
                self.bus = None
                self.drv._comm_lost('serial error')
            q = self.drv.positions()
        if q:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [ROS_PREFIX + j for j in JOINTS if j in q]
            js.position = [float(q[j]) for j in JOINTS if j in q]
            self.pub_js.publish(js)

    def _pub_status(self):
        with self.lock:
            st = self.drv.status()
        self.pub_pw.publish(Bool(data=bool(st['powered'])))
        self.pub_st.publish(String(data=json.dumps(st)))

    # ------------------------------------------------------------------ inputs
    def _on_status(self, m):
        with self.lock:
            self._status_age = time.monotonic()
            vb = float(m.battery_voltage) if m.battery_voltage and m.battery_voltage > 1.0 else None
            self.drv.set_robot_state(m.link_ok and m.mode in (MODE_ARMED, MODE_HOMING), bool(m.estop),
                                     'TILT' in list(m.active_faults), vb)

    def _on_js(self, m):
        if 'lift_joint' in m.name:
            with self.lock:
                self._lift_seen = True
                self.drv.set_lift(m.position[list(m.name).index('lift_joint')])

    # ------------------------------------------------------------------ services
    def _srv_enable(self, req, res):
        with self.lock:
            ok, msg = self.drv.enable(bool(req.data))
        res.success, res.message = bool(ok), msg
        return res

    def _srv_stop(self, req, res):
        with self.lock:
            self.drv.cancel('stop service')
        res.success, res.message = True, 'frozen'
        return res

    # ------------------------------------------------------------------ action
    def _execute(self, gh):
        R = FollowJointPath.Result
        req = gh.request
        names = [n[len(ROS_PREFIX):] if n.startswith(ROS_PREFIX) else '?' + n for n in req.joint_names]
        k = len(names)
        res = R()
        if k == 0 or len(req.positions) % k != 0:
            res.error_code, res.message = R.INVALID_JOINT, 'positions must be N x len(joint_names)'
            gh.abort()
            return res
        pts = [list(req.positions[i:i + k]) for i in range(0, len(req.positions), k)]
        with self.lock:
            ok, code, msg = self.drv.start_path(names, pts, req.speed_scale, req.label)
            mid = self.drv.motion['id'] if ok else None
        if not ok:
            res.error_code, res.message = code, msg
            gh.abort()
            return res
        timeout = req.timeout if req.timeout > 0 else 3.0 + 3.0 * (len(pts) * 0.2 + 2.0)
        t0 = time.monotonic()
        fb = FollowJointPath.Feedback()
        fb.n_points = len(pts)
        while True:
            time.sleep(0.02)
            with self.lock:
                m = self.drv.motion
                mine = m is not None and m['id'] == mid
                lr = self.drv.last_result
                result = lr if (lr is not None and lr.get('id') == mid) else None
                if result is None and not mine:      # superseded without a result (should not happen)
                    result = dict(id=mid, code=D.PREEMPTED, message='superseded', index=0, final={})
                elif mine and gh.is_cancel_requested:
                    self.drv.cancel('goal cancelled')
                    result = self.drv.last_result
                elif mine and time.monotonic() - t0 > timeout:
                    self.drv.cancel('timeout')
                    result = dict(self.drv.last_result, code=D.TIMEOUT, message='timeout %.1f s' % timeout)
                elif mine:
                    fb.point_index = int(m['index']) - 1
            if result is not None:
                break
            gh.publish_feedback(fb)
        res.error_code = int(result['code'])
        res.message = result['message']
        res.point_index = int(result['index']) - 1          # last point reached (-1 = none); pts[0] = the start
        res.final_positions = [float(result['final'].get(n, float('nan'))) for n in names]
        if gh.is_cancel_requested:
            gh.canceled()
        elif res.error_code in (R.SUCCESS, R.GRIP_CONTACT):
            gh.succeed()
        else:
            gh.abort()
        return res


class _NoBus:
    def sync_read(self, *a, **k):
        return {}

    def sync_write(self, *a, **k):
        raise sts.BusError('no port')

    def read(self, *a, **k):
        raise sts.BusError('no port')

    def write(self, *a, **k):
        raise sts.BusError('no port')


def main(args=None):
    rclpy.init(args=args)
    node = So100Node()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with node.lock:
            if node.drv.motion is not None:
                node.drv.cancel('shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

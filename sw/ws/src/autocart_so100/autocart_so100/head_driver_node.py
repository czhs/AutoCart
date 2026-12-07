"""`head_driver` node (CONTRACT 15, elec rev C10): head_pan_joint STS3215 (7.4 V version, ID 7) on /dev/autocart_head.

  ros2 launch autocart_so100 head.launch.py [fake:=true]

Publishes  /joint_states (head_pan_joint, rad, rate_hz; the last known position is kept through a comm loss),
           /head/status (String JSON 10 Hz: ok, comm, enabled, fault, q, target, moving, volt, max_volt, overvolt, temp)
Subscribes /head/pan_cmd (std_msgs/Float64, rad; clamped to +-limit). Callers use the bridge's /autocart/move_joints
           (head_pan_joint goals are forwarded here when HELLO bit5 FEAT_PAN_EXTERNAL is set).
fake:=true runs the same driver on an in-process simulated bus (sts.FakeBus, 7.0 V).
"""
import json
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from . import sts
from .head_driver import HeadConfig, HeadDriver, rad_to_ticks

JOINT = 'head_pan_joint'


class HeadNode(Node):
    def __init__(self):
        super().__init__('head_driver')
        dp = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.fake = bool(dp('fake', False))
        self.port = dp('port', '/dev/autocart_head')
        self.baud = int(dp('baud', 1000000))
        rate = float(dp('rate_hz', 50.0))
        d = HeadConfig()
        cfg = HeadConfig(servo_id=int(dp('servo_id', d.servo_id)), limit=float(dp('limit', d.limit)),
                         vmax=float(dp('vmax', d.vmax)), accel_reg=int(dp('accel_reg', d.accel_reg)),
                         center_ticks=int(dp('center_ticks', d.center_ticks)), direction=int(dp('direction', d.direction)),
                         torque_limit_pct=float(dp('torque_limit_pct', d.torque_limit_pct)),
                         supply_v=tuple(float(x) for x in dp('supply_v', list(d.supply_v))))
        log = self.get_logger()

        def logfn(level, msg):
            if level == 'error':
                log.error(msg)
            elif level == 'warn':
                log.warning(msg)
            else:
                log.info(msg)
        self.bus = sts.FakeBus([cfg.servo_id], {cfg.servo_id: rad_to_ticks(0.0, cfg)}, voltage=7.0) if self.fake \
            else None
        self.drv = HeadDriver(self.bus or _NoBus(), cfg, log=logfn)
        self._warned = False
        self.lock = threading.Lock()
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_st = self.create_publisher(String, '/head/status', 10)
        self.create_subscription(Float64, '/head/pan_cmd', self._on_cmd, 10)
        self.create_timer(1.0 / rate, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._pub_status, callback_group=MutuallyExclusiveCallbackGroup())
        log.info('head_driver: %s, servo id %d, limit +-%.3f rad' % (
            'FAKE bus' if self.fake else '%s @ %d' % (self.port, self.baud), cfg.servo_id, cfg.limit))

    def _ensure_bus(self):
        if self.bus is not None:
            return True
        try:
            self.bus = sts.SerialBus(self.port, self.baud)
            self.drv.bus = self.bus
            self.get_logger().info('opened %s' % self.port)
            return True
        except Exception as e:  # noqa: BLE001 - USB not there (yet)
            if not self._warned:
                self.get_logger().warning('cannot open %s: %s (retrying; head stays where it is)' % (self.port, e))
                self._warned = True
            return False

    def _tick(self):
        with self.lock:
            if self._ensure_bus():
                try:
                    self.drv.tick()
                except OSError as e:                      # USB pulled: drop the port, reconnect later
                    self.get_logger().error('head serial error: %s' % e)
                    self.bus.close()
                    self.bus = None
                    self.drv.bus = _NoBus()
                    self.drv.comm_lost('serial error')
            q = self.drv.q
        if q is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [JOINT]
            js.position = [float(q)]
            self.pub_js.publish(js)

    def _pub_status(self):
        with self.lock:
            st = self.drv.status()
        self.pub_st.publish(String(data=json.dumps(st)))

    def _on_cmd(self, m):
        with self.lock:
            self.drv.set_target(m.data)

    def shutdown(self):
        with self.lock:
            if self.bus is not None and self.drv.comm:
                self.drv.relax('shutdown')


class _NoBus:
    def read(self, *a, **k):
        raise sts.BusError('no port')

    def write(self, *a, **k):
        raise sts.BusError('no port')


def main(args=None):
    rclpy.init(args=args)
    node = HeadNode()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

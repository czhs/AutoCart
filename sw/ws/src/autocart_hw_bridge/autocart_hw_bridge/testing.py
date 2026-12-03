"""Test client used by the launch tests of both bridges (and handy from a Python shell on the bench)."""
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, JointState, LaserScan, Range
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus


class Client(Node):
    TOPICS = {'/autocart/status': RobotStatus, '/odom': Odometry, '/joint_states': JointState,
              '/cliff/range': Range, '/gripper/tof/depth': Image,
              '/scan': LaserScan, '/scan_filtered': LaserScan, '/head_camera/image_raw': Image,
              '/head_camera/depth/image_raw': Image, '/sim/ground_truth': Odometry}

    def __init__(self, name='autocart_test_client'):
        super().__init__(name)
        self.last = {}
        self.count = {}
        for topic, typ in self.TOPICS.items():
            qos = qos_profile_sensor_data if typ in (LaserScan, Image) else 10
            self.create_subscription(typ, topic, lambda m, t=topic: self._cb(t, m), qos)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/estop', lambda m: self._cb('/estop', m), latched)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_teleop = self.create_publisher(Twist, '/teleop/cmd_vel', 10)
        self.srv = {n: self.create_client(t, n) for n, t in (
            ('/autocart/arm', SetBool), ('/autocart/home', Trigger), ('/autocart/clear_fault', Trigger),
            ('/autocart/cliff_override', SetBool),
            ('/sim/estop', SetBool), ('/sim/reset', Trigger))}
        self.move = ActionClient(self, MoveJoints, '/autocart/move_joints')
        self.ex = MultiThreadedExecutor(num_threads=4)
        self.ex.add_node(self)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _cb(self, topic, msg):
        self.last[topic] = msg
        self.count[topic] = self.count.get(topic, 0) + 1

    def wait_for(self, pred, timeout, period=0.05):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            try:
                if pred():
                    return True
            except (KeyError, AttributeError, IndexError):
                pass
            time.sleep(period)
        return False

    def status(self):
        return self.last.get('/autocart/status')

    def call(self, name, req, timeout=5.0):
        cli = self.srv[name]
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service %s not available' % name)
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.01)
        if not fut.done():
            raise RuntimeError('service %s timed out' % name)
        return fut.result()

    def set_bool(self, name, value, timeout=5.0):
        return self.call(name, SetBool.Request(data=value), timeout)

    def trigger(self, name, timeout=5.0):
        return self.call(name, Trigger.Request(), timeout)

    def send_goal(self, joints, positions, timeout=0.0, max_velocities=()):
        """Returns a (goal_handle, result_future) pair once accepted."""
        if not self.move.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('move_joints server not available')
        g = MoveJoints.Goal()
        g.joint_names = list(joints)
        g.positions = [float(p) for p in positions]
        g.max_velocities = [float(v) for v in max_velocities]
        g.timeout = float(timeout)
        fut = self.move.send_goal_async(g)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            time.sleep(0.01)
        gh = fut.result()
        return gh, gh.get_result_async()

    def wait_result(self, res_fut, timeout):
        t0 = time.monotonic()
        while not res_fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        if not res_fut.done():
            raise RuntimeError('goal did not finish in %.1f s' % timeout)
        return res_fut.result().result

    def move_joints(self, joints, positions, timeout=60.0, **kw):
        _, rf = self.send_goal(joints, positions, **kw)
        return self.wait_result(rf, timeout)

    def drive(self, v, w, seconds, teleop=False, rate=20.0):
        pub = self.pub_teleop if teleop else self.pub_cmd
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            pub.publish(m)
            time.sleep(1.0 / rate)

    def bring_up(self, home_timeout=120.0):
        """Wait for link + config, ARM, HOME all, wait until lift/arm/pan homed and ARMED."""
        assert self.wait_for(lambda: self.status().link_ok and self.status().config_ok, 30.0), \
            'link/config never came up: %s' % self.status()
        r = self.set_bool('/autocart/arm', True)
        assert r.success, r.message
        assert self.wait_for(lambda: self.status().mode == RobotStatus.MODE_ARMED, 2.0)
        r = self.trigger('/autocart/home')
        assert r.success, r.message
        ok = self.wait_for(lambda: self.status().mode == RobotStatus.MODE_ARMED and
                           {'lift_joint', 'arm_joint', 'head_pan_joint'} <= set(self.status().homed_joints),
                           home_timeout)
        assert ok, 'homing did not finish: %s' % self.status()

    def close(self):
        self.ex.shutdown()
        self.destroy_node()

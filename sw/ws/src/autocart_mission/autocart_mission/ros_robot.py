"""RobotInterface on ROS 2 Humble (CONTRACT 2): bridge services + MoveJoints, Nav2 NavigateToPose, AprilTag TF,
/scan_filtered, optional people detector. (The gripper ToF was removed from the robot: read_tof() returns None.)

All blocking calls are made from the mission worker thread while a MultiThreadedExecutor spins the node in another
thread; futures are polled (never spun here), so a call can be interrupted within ~20 ms.
"""
import json
import math
import threading
import time

from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float32, String
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from autocart_interfaces.action import MoveJoints
try:                                        # CONTRACT 10 (v1.3): SO-100 module
    from autocart_interfaces.action import FollowJointPath
except ImportError:                         # pragma: no cover - interfaces built before v1.3
    FollowJointPath = None
from autocart_interfaces.msg import RobotStatus

from . import robot_api as R
from .geometry import fuse_tag_samples
from .safety import MODE_ARMED, MODE_LINK_LOST, SafetyInputs, corridor_distance

POLL = 0.02
STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6     # action_msgs/GoalStatus


def _yaw_quat(yaw):
    return math.sin(0.5 * yaw), math.cos(0.5 * yaw)


class RosRobot(R.RobotInterface):
    def __init__(self, node, navigation='nav2', tag_frame_fmt='tag36h11:{id}', base_frame='base_footprint',
                 tag_samples=5, tag_max_spread=0.010, people_topic='/people/nearest_distance',
                 scan_topic='/scan_filtered', cmd_vel_topic='/cmd_vel', nudge_speed=0.05, nudge_min_speed=0.03,
                 nudge_tol=0.005, nudge_yaw_gain=2.0, nudge_max_w=0.2, vmax=None, bench_tags=None,
                 speed_limit_topic='/speed_limit', bridge_node='/bridge', corridor_front_x=0.245,
                 corridor_half_width=0.25, laser_xy=(0.234, 0.0), laser_yaw=0.0, end_effector='elbow'):
        self.node = node
        self.navigation = navigation
        self.tag_frame_fmt = tag_frame_fmt
        self.base_frame = base_frame
        self.tag_samples = max(3, int(tag_samples))
        self.tag_max_spread = tag_max_spread
        self.nudge_speed = nudge_speed
        self.nudge_min_speed = nudge_min_speed      # slowest speed the wheel PID really holds (measure; caster stiction)
        self.nudge_tol = nudge_tol
        self.nudge_yaw_gain = nudge_yaw_gain
        self.nudge_max_w = nudge_max_w
        self.vmax = vmax or {R.LIFT: 0.012, R.ARM: 0.050, R.PAN: 1.57, R.GRIP: 0.15, R.ELBOW: 2.618}
        self.corridor_front_x, self.corridor_half_width = corridor_front_x, corridor_half_width
        self.laser_xy, self.laser_yaw = tuple(laser_xy), laser_yaw     # CAD URDF laser frame (no TF lookup per scan)
        self._corridor = math.inf
        self.bench_tags = {int(k): tuple(v) for k, v in (bench_tags or {}).items()}
        self._lock = threading.Lock()
        self._status = None
        self._status_t = -math.inf
        self._q = {}
        self._person = math.inf
        self._person_t = -math.inf
        self._scan_all = math.inf
        self._scan_t = -math.inf
        self._odom = None
        self._speed_fraction = 1.0
        cb = ReentrantCallbackGroup()
        self.cb = cb
        node.create_subscription(RobotStatus, '/autocart/status', self._on_status, 10, callback_group=cb)
        node.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=cb)
        node.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data, callback_group=cb)
        node.create_subscription(Odometry, '/odom', self._on_odom, 10, callback_group=cb)
        if people_topic:
            node.create_subscription(Float32, people_topic, self._on_person, 10, callback_group=cb)
        self.pub_cmd = node.create_publisher(Twist, cmd_vel_topic, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, node)
        self.move_client = ActionClient(node, MoveJoints, '/autocart/move_joints', callback_group=cb)
        self.srv_arm = node.create_client(SetBool, '/autocart/arm', callback_group=cb)
        self.srv_home = node.create_client(Trigger, '/autocart/home', callback_group=cb)
        self.srv_clear = node.create_client(Trigger, '/autocart/clear_fault', callback_group=cb)
        self.srv_cliff = node.create_client(SetBool, '/autocart/cliff_override', callback_group=cb)
        self.srv_params = node.create_client(GetParameters, bridge_node.rstrip('/') + '/get_parameters',
                                             callback_group=cb)
        self.end_effector = end_effector
        self._so100 = {}
        self._so100_t = -math.inf
        self.so100_client = None
        if end_effector == 'so100':
            if FollowJointPath is None:
                raise RuntimeError('autocart_interfaces has no FollowJointPath (rebuild autocart_interfaces, CONTRACT 10)')
            self.so100_client = ActionClient(node, FollowJointPath, '/so100/follow_path', callback_group=cb)
            self.srv_so100_enable = node.create_client(SetBool, '/so100/enable', callback_group=cb)
            node.create_subscription(String, '/so100/status', self._on_so100, 10, callback_group=cb)
        self.nav_client = None
        self.pub_speed = None
        if navigation == 'nav2':
            from nav2_msgs.action import NavigateToPose
            from nav2_msgs.msg import SpeedLimit
            self._NavigateToPose, self._SpeedLimit = NavigateToPose, SpeedLimit
            self.nav_client = ActionClient(node, NavigateToPose, 'navigate_to_pose', callback_group=cb)
            self.pub_speed = node.create_publisher(SpeedLimit, speed_limit_topic, 10)

    # ------------------------------------------------------------------ callbacks
    def _on_status(self, m):
        with self._lock:
            self._status, self._status_t = m, time.monotonic()

    def _on_js(self, m):
        with self._lock:
            for n, p in zip(m.name, m.position):
                self._q[n] = float(p)

    def _on_so100(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self._lock:
            self._so100, self._so100_t = d, time.monotonic()

    def _on_person(self, m):
        with self._lock:
            self._person, self._person_t = float(m.data), time.monotonic()

    def _on_scan(self, m):
        # /scan_filtered already has the basket/mast blind sector masked (scan_mask_node)
        all_min = math.inf
        for r in m.ranges:
            if math.isfinite(r) and m.range_min <= r <= m.range_max:
                all_min = min(all_min, r)
        cd = corridor_distance(m.ranges, m.angle_min, m.angle_increment, self.laser_xy, self.laser_yaw,
                               self.corridor_front_x, self.corridor_half_width, m.range_min, m.range_max)
        with self._lock:
            self._scan_all, self._scan_t = all_min, time.monotonic()
            self._corridor = cd

    def _on_odom(self, m):
        p = m.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        with self._lock:
            self._odom = (p.position.x, p.position.y, yaw, time.monotonic())

    # ------------------------------------------------------------------ time / state
    def now(self):
        return time.monotonic()

    def sleep(self, dt):
        time.sleep(dt)

    def safety_inputs(self, manipulating, expect_armed):
        t = time.monotonic()
        with self._lock:
            s = self._status
            age = t - self._status_t
            scan = self._scan_all          # only used while the base may drive (see safety.py)
            corridor = self._corridor
            if t - self._scan_t > 1.0:
                scan = corridor = math.inf   # no scan: e-stop / collision_monitor still apply (Nav2 will stop anyway)
            pdist, page = self._person, t - self._person_t
        if s is None:
            return SafetyInputs(now=t, status_age=math.inf, link_ok=False, mode=MODE_LINK_LOST,
                                manipulating=manipulating, expect_armed=expect_armed)
        return SafetyInputs(now=t, status_age=age, link_ok=s.link_ok, estop=s.estop, mode=s.mode,
                            active_faults=tuple(s.active_faults), person_distance=pdist, person_age=page,
                            scan_min_range=scan, manipulating=manipulating, expect_armed=expect_armed,
                            cliff_override=s.cliff_override, corridor_distance=corridor)

    def map_xy(self):
        try:
            tf = self.tf.lookup_transform('map', self.base_frame, Time())
        except Exception:  # noqa: BLE001 - no localisation yet
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    # ------------------------------------------------------------------ elevator behaviour primitives (elevator.py)
    def base_pose(self):
        with self._lock:
            o = self._odom
        return (o[0], o[1], o[2]) if o is not None else (0.0, 0.0, 0.0)

    def cmd_vel(self, v, w):
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        self.pub_cmd.publish(tw)

    def holding(self):
        # conservative: a closed gripper (on an item or empty) refuses the elevator leg; the travel pose opens it
        with self._lock:
            g = self._q.get(R.GRIP)
        return g is not None and g < 0.03

    def battery_mV(self):
        """Elec rev C10: the ESP32 measures the battery again (/autocart/status battery_voltage, valid >= 9 V; 0 = not
        sensed, e.g. rev C9 firmware). Fallback: the SO-100 servo bus voltage from /so100/status (F7 on the always-on
        battery bus; reads a little LOW under load = conservative). None = unknown (the elevator battery check is then
        skipped)."""
        with self._lock:
            s = self._status
            so = self._so100 if time.monotonic() - self._so100_t <= 1.0 else {}
        if s is not None and s.battery_voltage >= 9.0:
            return 1000.0 * s.battery_voltage
        v = so.get('volt')
        return 1000.0 * float(v) if isinstance(v, (int, float)) and v > 1.0 else None

    def corridor_distance(self):
        with self._lock:
            return self._corridor if time.monotonic() - self._scan_t <= 1.0 else math.inf

    def safety_stop(self):
        with self._lock:
            s, age, odom = self._status, time.monotonic() - self._status_t, self._odom
        if s is None or age > 0.5 or not s.link_ok:
            return 'link lost'
        if s.estop:
            return 'estop'
        if s.mode != MODE_ARMED:
            return 'not armed (mode %d)' % s.mode
        if odom is None or time.monotonic() - odom[3] > 0.5:
            return 'no fresh /odom'
        return ''

    def joint_positions(self):
        with self._lock:
            return dict(self._q)

    def homed_joints(self):
        with self._lock:
            return set(self._status.homed_joints) if self._status is not None else set()

    def mode(self):
        with self._lock:
            if self._status is None or time.monotonic() - self._status_t > 0.5:
                return MODE_LINK_LOST
            return self._status.mode

    # ------------------------------------------------------------------ services
    def _call(self, client, req, timeout=3.0):
        if not client.wait_for_service(timeout_sec=1.0):
            return False, 'service %s not available' % client.srv_name
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                fut.cancel()
                return False, 'service %s timed out' % client.srv_name
            time.sleep(POLL)
        res = fut.result()
        return bool(res.success), res.message

    def set_motors_armed(self, on):
        return self._call(self.srv_arm, SetBool.Request(data=bool(on)))

    def clear_fault(self):
        return self._call(self.srv_clear, Trigger.Request())

    def start_homing(self):
        return self._call(self.srv_home, Trigger.Request())

    def set_cliff_override(self, on):
        return self._call(self.srv_cliff, SetBool.Request(data=bool(on)))

    def set_speed_fraction(self, f):
        self._speed_fraction = max(0.0, min(1.0, f))
        if self.pub_speed is None or f <= 0.0:     # 0 means "no limit" to Nav2; HOLD/STOP cancel the goal instead
            return
        m = self._SpeedLimit()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.percentage = True
        m.speed_limit = float(max(1.0, min(100.0, 100.0 * f)))
        self.pub_speed.publish(m)

    # ------------------------------------------------------------------ actions
    def _run_action(self, client, goal, timeout, interrupt, what):
        if not client.wait_for_server(timeout_sec=2.0):
            return None, R.MotionResult(R.FAILED, '%s server not available' % what)
        send = client.send_goal_async(goal)
        t0 = time.monotonic()
        while not send.done():
            if time.monotonic() - t0 > 3.0:
                return None, R.MotionResult(R.FAILED, '%s goal not acknowledged' % what)
            time.sleep(POLL)
        gh = send.result()
        if gh is None or not gh.accepted:
            return None, R.MotionResult(R.FAILED, '%s goal rejected' % what)
        res_f = gh.get_result_async()
        why = None
        while not res_f.done():
            if interrupt is not None and interrupt.is_set():
                why = R.INTERRUPTED
            elif time.monotonic() - t0 > timeout:
                why = R.TIMEOUT
            if why:
                gh.cancel_goal_async()
                t1 = time.monotonic()
                while not res_f.done() and time.monotonic() - t1 < 2.0:
                    time.sleep(POLL)
                return None, R.MotionResult(why, '%s cancelled (%s)' % (what, why))
            time.sleep(POLL)
        return res_f.result(), None

    def move_joints(self, targets, timeout, interrupt, speed_fraction=1.0):
        g = MoveJoints.Goal()
        g.joint_names = list(targets)
        g.positions = [float(targets[j]) for j in g.joint_names]
        g.max_velocities = []              # joints always run at the firmware speed (SLOW limits only the base)
        g.timeout = float(timeout)
        wrapped, err = self._run_action(self.move_client, g, timeout + 2.0, interrupt, 'move_joints')
        if err is not None:
            return err
        r = wrapped.result
        pos = dict(zip(g.joint_names, r.final_positions))
        code = {MoveJoints.Result.SUCCESS: R.OK, MoveJoints.Result.GRIP_CONTACT: R.CONTACT,
                MoveJoints.Result.ESTOP: R.ESTOP,      # NOT_ARMED -> FAILED: the safety check decides
                MoveJoints.Result.TIMEOUT: R.TIMEOUT}.get(r.error_code, R.FAILED)
        if r.error_code == MoveJoints.Result.PREEMPTED and interrupt is not None and interrupt.is_set():
            code = R.INTERRUPTED
        return R.MotionResult(code, '%d %s' % (r.error_code, r.message), pos)

    # ------------------------------------------------------------------ SO-100 module (CONTRACT 10)
    def move_so100(self, joint_names, points, timeout, interrupt, label=''):
        if self.so100_client is None:
            return R.MotionResult(R.FAILED, 'END_EFFECTOR is not so100')
        g = FollowJointPath.Goal()
        g.joint_names = list(joint_names)
        g.positions = [float(v) for p in points for v in p]
        g.speed_scale = 1.0
        g.timeout = float(timeout)
        g.label = str(label)
        wrapped, err = self._run_action(self.so100_client, g, timeout + 2.0, interrupt, 'so100 ' + label)
        if err is not None:
            return err
        r = wrapped.result
        pos = dict(zip(g.joint_names, r.final_positions))
        pos['_index'] = int(r.point_index)
        Rr = FollowJointPath.Result
        code = {Rr.SUCCESS: R.OK, Rr.GRIP_CONTACT: R.CONTACT, Rr.ESTOP: R.ESTOP, Rr.TIMEOUT: R.TIMEOUT,
                Rr.OVERLOAD: R.OVERLOAD}.get(r.error_code, R.FAILED)
        if r.error_code == Rr.PREEMPTED and interrupt is not None and interrupt.is_set():
            code = R.INTERRUPTED
        return R.MotionResult(code, '%d %s' % (r.error_code, r.message), pos)

    def so100_enable(self, on):
        if self.so100_client is None:
            return False, 'END_EFFECTOR is not so100'
        return self._call(self.srv_so100_enable, SetBool.Request(data=bool(on)))

    def so100_status(self):
        with self._lock:
            if time.monotonic() - self._so100_t > 1.0:
                return {}
            return dict(self._so100)

    def navigate(self, pose, timeout, interrupt):
        if self.navigation != 'nav2':
            self.node.get_logger().warning('[bench] navigation skipped: (%.2f, %.2f, %.2f)'
                                           % (pose.x, pose.y, pose.yaw))
            time.sleep(0.5)
            return R.MotionResult(R.OK, 'bench')
        g = self._NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = pose.frame
        ps.pose.position.x, ps.pose.position.y = float(pose.x), float(pose.y)
        ps.pose.orientation.z, ps.pose.orientation.w = _yaw_quat(pose.yaw)
        g.pose = ps
        wrapped, err = self._run_action(self.nav_client, g, timeout, interrupt, 'navigate_to_pose')
        if err is not None:
            return err
        if wrapped.status == STATUS_SUCCEEDED:
            return R.MotionResult(R.OK)
        if wrapped.status == STATUS_CANCELED and interrupt is not None and interrupt.is_set():
            return R.MotionResult(R.INTERRUPTED, 'nav cancelled')
        return R.MotionResult(R.FAILED, 'nav status %d' % wrapped.status)

    def nudge_base(self, dx, timeout, interrupt):
        """Drive straight by dx (m, + = forward) on /cmd_vel using /odom, holding the start heading with a small
        clamped angular correction. Never slower than nudge_min_speed (stiction), stops within nudge_tol.
        The mission makes every nudge END forward. Result positions: dx driven, dyaw heading change."""
        with self._lock:
            o = self._odom
        if o is None or time.monotonic() - o[3] > 0.5:
            return R.MotionResult(R.FAILED, 'no fresh /odom')
        x0, y0, yaw0, _ = o
        sign = 1.0 if dx >= 0 else -1.0
        t0 = time.monotonic()
        code = R.OK
        done, yaw = 0.0, yaw0
        try:
            while True:
                with self._lock:
                    x, y, yaw, _ = self._odom
                done = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
                remaining = dx - done
                if remaining * sign <= self.nudge_tol:
                    break
                if interrupt.is_set():
                    code = R.INTERRUPTED
                    break
                if time.monotonic() - t0 > timeout:
                    code = R.TIMEOUT
                    break
                vmax = max(self.nudge_min_speed, self.nudge_speed * self._speed_fraction)
                v = max(self.nudge_min_speed, min(vmax, 1.5 * abs(remaining)))
                eyaw = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
                tw = Twist()
                tw.linear.x = sign * v
                tw.angular.z = max(-self.nudge_max_w, min(self.nudge_max_w, -self.nudge_yaw_gain * eyaw))
                self.pub_cmd.publish(tw)
                time.sleep(0.05)
        finally:
            for _ in range(3):
                self.pub_cmd.publish(Twist())
                time.sleep(0.02)
        dyaw = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
        return R.MotionResult(code, 'nudge %.3f (did %.3f, dyaw %.3f)' % (dx, done, dyaw), {'dx': done, 'dyaw': dyaw})

    def fitted_module(self):
        """bridge parameter config.end_effector (CONFIG 26: 0 so100, 1 elbow) -> 'so100' | 'elbow' | None."""
        if not self.srv_params.wait_for_service(timeout_sec=1.0):
            return None
        fut = self.srv_params.call_async(GetParameters.Request(names=['config.end_effector']))
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 2.0:
                fut.cancel()
                return None
            time.sleep(POLL)
        vals = fut.result().values
        if not vals:
            return None
        v = vals[0]
        x = float(v.double_value) if v.type == 3 else float(v.integer_value) if v.type == 2 else None
        if x is None:
            return None
        return 'so100' if abs(x) < 0.5 else 'elbow'

    def hardware_limits(self):
        """Read-only parameters the bridge may publish (arm_max from HELLO, lift limits, measured vmax). Missing or
        unset ones are simply not returned; the mission then keeps its config values."""
        names = ['arm_max', 'lift_min', 'lift_max', 'vmax.lift', 'vmax.arm']
        if not self.srv_params.wait_for_service(timeout_sec=1.0):
            return {}
        fut = self.srv_params.call_async(GetParameters.Request(names=names))
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 2.0:
                fut.cancel()
                return {}
            time.sleep(POLL)
        out, vmax = {}, {}
        for n, v in zip(names, fut.result().values):
            if v.type == 3:                  # PARAMETER_DOUBLE
                val = float(v.double_value)
            elif v.type == 2:                # PARAMETER_INTEGER
                val = float(v.integer_value)
            else:
                continue
            if n.startswith('vmax.'):
                vmax[{'vmax.lift': R.LIFT, 'vmax.arm': R.ARM}[n]] = val
            else:
                out[n] = val
        if vmax:
            out['vmax'] = vmax
        return out

    # ------------------------------------------------------------------ perception
    def find_tag(self, tag_id, timeout):
        if tag_id in self.bench_tags:
            self.node.get_logger().warning('[bench] tag %d from parameters' % tag_id)
            return self.bench_tags[tag_id]
        frame = self.tag_frame_fmt.format(id=tag_id)
        t0 = time.monotonic()
        since = self.node.get_clock().now()  # the mission calls this after the head/base stopped + look_settle
        samples, stamps = [], set()
        while time.monotonic() - t0 < timeout:
            try:
                tf = self.tf.lookup_transform(self.base_frame, frame, Time())
            except Exception:  # noqa: BLE001 - LookupException / ExtrapolationException / ConnectivityException
                tf = None
            if tf is not None:
                st = Time.from_msg(tf.header.stamp)
                key = (tf.header.stamp.sec, tf.header.stamp.nanosec)
                if st >= since and key not in stamps:     # only frames taken while everything was still
                    stamps.add(key)
                    tr = tf.transform.translation
                    samples.append((tr.x, tr.y, tr.z))
                    if len(samples) >= self.tag_samples:
                        break
            time.sleep(0.03)
        if not samples:
            return None
        xyz, info = fuse_tag_samples(samples, min(3, self.tag_samples), self.tag_max_spread)
        if xyz is None:
            self.node.get_logger().warning('tag %d rejected: %s' % (tag_id, info))
        return xyz

    def read_tof(self, timeout):
        return None                         # no gripper ToF on the robot (CAMERAS decision); mission tof_align=False


def parse_bench_tags(text):
    if not text:
        return {}
    d = json.loads(text)
    return {int(k): tuple(float(x) for x in v) for k, v in d.items()}

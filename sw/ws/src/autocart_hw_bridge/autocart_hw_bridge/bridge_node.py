"""autocart bridge node (CONTRACT 2): PROTO 1.1 serial link <-> ROS 2 Humble interface.

Elec rev C10: with HELLO bit5 (FEAT_PAN_EXTERNAL) head_pan_joint is NOT the ESP32's: MoveJoints forwards the pan part to
the head_driver (/head/pan_cmd Float64, feedback /head/status), never sets CMD joint_mask bit2, and /joint_states carries
no head_pan_joint from STATE (the head_driver publishes it).

The same node runs on the robot (port /dev/autocart_esp32) and in simulation (port /tmp/autocart_esp32_sim, the
sim's ESP32 emulator or the firmware's native build). It never branches on "sim"; there is no sim parameter.

Threads (2.5): serial reader (transport), CMD sender (own 20 ms monotonic schedule, never waits on rclpy), and a
MultiThreadedExecutor with one ReentrantCallbackGroup for subscriptions, services, timers and the action server.
"""
import array
import collections
import json
import math
import struct
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Image, JointState, Range
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import Fault as FaultMsg
from autocart_interfaces.msg import RobotStatus

from . import protocol as P
from .constants_gen import C
from .head_link import HeadLink
from .odometry import DiffOdometry
from .so100_gate import So100Gate
from .transport import SerialTransport

TOL = {P.AX_LIFT: 0.001, P.AX_ARM: 0.001, P.AX_PAN: 0.01, P.AX_ELBOW: 0.01, P.AX_GRIP: 0.002}
VMAX_PARAM = {P.AX_LIFT: 'vmax_lift', P.AX_ARM: 'vmax_arm', P.AX_PAN: 'vmax_pan', P.AX_ELBOW: 'vmax_elbow',
              P.AX_GRIP: 'vmax_grip'}
ACCEL_CFG = {P.AX_LIFT: 4, P.AX_ARM: 5, P.AX_PAN: 6}       # CONFIG keys lift_accel / arm_accel / pan_accel
WHEEL_JOINTS = ('left_wheel_joint', 'right_wheel_joint')
# Parameters applied live by `ros2 param set` (day-2 calibration). Anything else needs a bridge restart.
LIVE_PARAMS = ('wheel_radius', 'track', 'counts_per_wheel_rev', 'imu_yaw_sign', 'odom_yaw_source', 'max_lin',
               'max_ang', 'teleop_latch_s', 'twist_timeout_s', 'cliff_override_s', 'cliff_override_cooldown_s',
               'lift_min', 'lift_max', 'arm_max_fallback', 'gripper_gap_max', 'pan_limit', 'pan_servo_limit',
               'elbow_min', 'elbow_max') + tuple(VMAX_PARAM.values())


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


def to_time_msg(t_ns):
    m = TimeMsg()
    m.sec = int(t_ns // 1_000_000_000)
    m.nanosec = int(t_ns % 1_000_000_000)
    return m


class _Goal:
    __slots__ = ('axes', 'preempted', 'handle')

    def __init__(self, axes, handle):
        self.axes, self.preempted, self.handle = axes, False, handle


class Bridge(Node):
    def __init__(self):
        super().__init__('bridge')
        dp = self.declare_parameter
        self.port = dp('port', '/dev/autocart_esp32').value
        self.baud = dp('baud', 921600).value
        self.odom_frame = dp('odom_frame', 'odom').value
        self.base_frame = dp('base_frame', 'base_footprint').value
        self.publish_odom_tf = dp('publish_odom_tf', True).value
        self.max_lin = dp('max_lin', 0.35).value
        self.max_ang = dp('max_ang', 1.5).value
        self.teleop_latch_s = dp('teleop_latch_s', 3.0).value
        self.twist_timeout_s = dp('twist_timeout_s', 0.5).value
        self.cliff_override_s = dp('cliff_override_s', 5.0).value
        self.cliff_override_cooldown_s = dp('cliff_override_cooldown_s', 10.0).value
        self.link_timeout_s = dp('link_timeout_s', 0.2).value
        self.reconnect_quiet_s = dp('reconnect_quiet_s', 0.5).value
        self.hello_timeout_s = dp('hello_timeout_s', 3.0).value
        # joint limits and default speeds: bridge.yaml is the one place (checked against cad/src/spec.py by
        # test/test_spec_consistency.py); the firmware keeps its own soft limits / caps as the last line.
        self.lift_min = dp('lift_min', 0.300).value
        self.lift_max = dp('lift_max', C['lift']['max']).value             # defaults = sw/constants.yaml
        self.arm_max_fallback = dp('arm_max_fallback', C['arm']['max']).value   # used until HELLO reports arm_max
        self.gap_max = dp('gripper_gap_max', C['gripper']['gap_max']).value
        # E2E fix 2026-11-22 (rev 2): interface-drift gate. The firmware-in-the-loop run aborted because firmware and
        # laptop disagreed on limits (HELLO arm_max 0.304 vs 0.339 here). ARM is refused while HELLO arm_max differs
        # from arm_max_fallback (= the laptop's expected value) by more than this; <= 0 disables the gate.
        self.hello_limit_tol = dp('hello_limit_tol', 0.002).value
        self.pan_limit = dp('pan_limit', 2.967).value                 # NEMA 17 pan (HELLO bit2 = 0)
        self.pan_servo_limit = dp('pan_servo_limit', C['pan']['limit']).value    # servo pan (HELLO bit2 = 1)
        self.elbow_min = dp('elbow_min', C['elbow']['min']).value                    # elbow_joint (PROTO 1.2, HELLO bit0)
        self.elbow_max = dp('elbow_max', C['elbow']['max']).value
        defaults = {P.AX_LIFT: 0.012, P.AX_ARM: 0.050, P.AX_PAN: 1.57, P.AX_ELBOW: 2.618, P.AX_GRIP: 0.15}
        self.vmax_default = {a: float(dp(n, defaults[a]).value) for a, n in VMAX_PARAM.items()}
        self.wheel_radius = dp('wheel_radius', 0.045).value
        self.track = dp('track', 0.380).value
        cpr = dp('counts_per_wheel_rev', 8384.0).value
        self.odom = DiffOdometry(self.wheel_radius, self.track, cpr, dp('odom_yaw_source', 'imu').value,
                                 dp('imu_yaw_sign', 1.0).value)
        self.cfg = {}
        for key, (name, default, _, _) in P.CONFIG_KEYS.items():
            self.cfg[key] = float(dp('config.' + name, float(default)).value)
        # elec rev C8: no SO100_STOWED switch; base motion and R9 (TCP_CLEAR) follow the so100 driver's encoder flag
        self.so100_gate = So100Gate(dp('so100_status_stale_s', 0.5).value,
                                    dp('so100_seated_interlock', True).value and
                                    int(self.cfg.get(26, P.EE_SO100)) == P.EE_SO100)
        self.so100_block_logged = False
        self.head = HeadLink(dp('head_status_stale_s', 1.0).value, TOL[P.AX_PAN])   # rev C10 head_driver
        self.add_on_set_parameters_callback(self._on_params)

        self.cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_cliff = self.create_publisher(Range, '/cliff/range', 10)
        self.pub_tof = self.create_publisher(Image, '/gripper/tof/depth', 10)
        # AMG8833 removed (spec head override 2026-11-21): no /thermal/image, no set_thermal; type 0x04 reserved.
        self.pub_batt = self.create_publisher(BatteryState, '/battery_state', 10)
        self.pub_estop = self.create_publisher(Bool, '/estop', latched)
        self.pub_status = self.create_publisher(RobotStatus, '/autocart/status', 10)
        self.pub_fault = self.create_publisher(FaultMsg, '/autocart/fault', 10)
        self.pub_pan = self.create_publisher(Float64, '/head/pan_cmd', 10)
        self.tf = TransformBroadcaster(self)

        self.create_subscription(Twist, '/cmd_vel', self._on_nav, 10, callback_group=self.cb)
        self.create_subscription(Twist, '/teleop/cmd_vel', self._on_teleop, 10, callback_group=self.cb)
        self.create_subscription(String, '/so100/status', self._on_so100_status, 10, callback_group=self.cb)
        self.create_subscription(String, '/head/status', lambda m: self.head.on_status(m.data, time.monotonic()), 10,
                                 callback_group=self.cb)
        self.create_service(SetBool, '/autocart/arm', self._srv_arm, callback_group=self.cb)
        self.create_service(Trigger, '/autocart/home', self._srv_home, callback_group=self.cb)
        self.create_service(Trigger, '/autocart/clear_fault', self._srv_clear_fault, callback_group=self.cb)
        self.create_service(SetBool, '/autocart/cliff_override', self._srv_cliff_override, callback_group=self.cb)
        self.action = ActionServer(self, MoveJoints, '/autocart/move_joints', execute_callback=self._execute,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cb)

        # ---- shared state (self.lock guards targets/goals/state snapshot)
        self.lock = threading.RLock()
        self.state = None
        self.state_count = 0
        self.hello = None
        self.proto_ok = True
        self.t_last_state = None
        self.link_ok = False
        self.targets = [self.lift_min, 0.0, 0.0, 0.0, 0.0]   # never used while mask = 0
        self.mask = 0
        self.vmax = [self.vmax_default[a] for a in (P.AX_LIFT, P.AX_ARM, P.AX_PAN)]   # always explicit, never 0
        self.goals = []
        self.nav = (None, Twist())           # (monotonic rx time, twist)
        self.teleop = (None, Twist())
        self.drive_source = RobotStatus.DRIVE_NONE
        self.override_until = 0.0
        self.override_last_enable = None
        self.connect_time = None
        self.hello_since_open = False
        self.check_boot_on_open = False
        self.last_hello_complaint = 0.0
        self.last_refusal = ''
        self.last_nonfinite_warn = 0.0
        self.first_open = True
        self.pending = {}                    # (seq, type) -> [Event, Ack]
        self.pending_lock = threading.Lock()
        self.cmd_sent = [None] * 256         # monotonic send time per seq
        self.rtt = collections.deque()       # (monotonic, rtt_ms)
        self.last_cmd_seq_seen = None
        self.vsw_hist = collections.deque()  # (monotonic, V)
        self.esp_t_raw = None
        self.esp_t_epoch = 0
        self.offset_win = collections.deque()  # (esp_t, ros_ns - esp_ns)
        self.last_stamp_ns = None
        self.prev_status_key = None
        self.prev_estop = None
        self.config_lock = threading.Lock()   # guards config_thread / config_rerun
        self.config_thread = None
        self.config_rerun = False

        self.transport = SerialTransport(self.port, self.baud, self._on_frame, on_raw_text=self._on_raw_text,
                                         on_open=self._on_open, on_close=self._on_close, log=self._tlog)
        self.create_timer(0.1, self._status_timer, callback_group=self.cb)
        self.create_timer(1.0, self._slow_timer, callback_group=self.cb)
        self.create_timer(0.05, self._link_watchdog, callback_group=self.cb)
        self._running = True
        self.cmd_thread = threading.Thread(target=self._cmd_loop, name='cmd_sender', daemon=True)
        self.transport.start()
        self.cmd_thread.start()
        self.get_logger().info('bridge up on %s (PROTO %d.%d)' % (self.port, P.PROTO_MAJOR, P.PROTO_MINOR))

    # ================================================================== helpers
    def _log_level(self, level, msg):
        # rclpy pins one severity per call site, so each severity needs its own call line
        lg = self.get_logger()
        if level >= 40:
            lg.error(msg)
        elif level >= 30:
            lg.warning(msg)
        elif level >= 20:
            lg.info(msg)
        else:
            lg.debug(msg)

    def _tlog(self, level, msg):
        self._log_level({'error': 40, 'warn': 30, 'info': 20}.get(level, 10), msg)

    def _on_params(self, params):
        """Validate everything first, then apply: config.* go to the ESP32, LIVE_PARAMS take effect at once,
        anything else is refused (it would otherwise 'succeed' and do nothing)."""
        cfg_new, live_new = {}, {}
        for p in params:
            if p.name.startswith('config.'):
                key = P.CONFIG_KEY_BY_NAME.get(p.name[7:])
                if key is None:
                    return SetParametersResult(successful=False, reason='unknown CONFIG key %s' % p.name)
                _, _, lo, hi = P.CONFIG_KEYS[key]
                v = float(p.value)
                if not (math.isfinite(v) and lo <= v <= hi):
                    return SetParametersResult(successful=False, reason='%s out of range [%g, %g]' % (p.name, lo, hi))
                cfg_new[key] = v
            elif p.name in LIVE_PARAMS:
                if p.name == 'odom_yaw_source':
                    if p.value not in ('imu', 'wheels'):
                        return SetParametersResult(successful=False, reason='odom_yaw_source must be imu|wheels')
                    live_new[p.name] = p.value
                    continue
                v = float(p.value)
                if not math.isfinite(v) or (p.name != 'imu_yaw_sign' and v < 0) \
                        or (p.name in ('wheel_radius', 'track', 'counts_per_wheel_rev') and v <= 0) \
                        or (p.name == 'imu_yaw_sign' and v not in (1.0, -1.0)):
                    return SetParametersResult(successful=False, reason='bad value for %s: %r' % (p.name, p.value))
                live_new[p.name] = v
            elif p.name == 'use_sim_time':
                continue
            else:
                return SetParametersResult(successful=False, reason='restart the bridge to change %s' % p.name)
        for name, v in live_new.items():
            self._apply_live(name, v)
            self.get_logger().info('param %s = %r (live)' % (name, v))
        if cfg_new:
            self.cfg.update(cfg_new)
            if self.hello is not None:
                threading.Thread(target=self._send_config, args=(sorted(cfg_new),), daemon=True).start()
        return SetParametersResult(successful=True)

    def _apply_live(self, name, v):
        o = self.odom
        if name == 'wheel_radius':
            self.wheel_radius = o.r = v
        elif name == 'track':
            self.track = o.track = v
        elif name == 'counts_per_wheel_rev':
            o.cpr = v
        elif name == 'imu_yaw_sign':
            o.imu_yaw_sign = v
        elif name == 'odom_yaw_source':
            o.yaw_source = v
        elif name in VMAX_PARAM.values():
            ax = [a for a, n in VMAX_PARAM.items() if n == name][0]
            self.vmax_default[ax] = v
        elif name == 'gripper_gap_max':
            self.gap_max = v
        else:
            setattr(self, name, v)

    def send_reliable(self, msg_type, payload, tries=3, timeout=0.1):
        """Send ACTION/CONFIG, resend if un-ACKed after 100 ms, 3 tries. Returns the Ack or None."""
        for _ in range(tries):
            ev = threading.Event()
            with self.transport.tx_lock:
                seq = self.transport.tx_seq
                with self.pending_lock:
                    self.pending[(seq, msg_type)] = [ev, None]
                sent = self.transport.send(msg_type, payload)
            if sent is None:
                with self.pending_lock:
                    self.pending.pop((seq, msg_type), None)
                time.sleep(timeout)
                continue
            ok = ev.wait(timeout)
            with self.pending_lock:
                entry = self.pending.pop((seq, msg_type), None)
            if ok and entry is not None:
                return entry[1]
        return None

    def action_req(self, op, arg=0):
        return self.send_reliable(P.ACTION, P.pack_payload(P.ACTION, op, arg))

    def _send_config(self, keys=None):
        keys = keys or sorted(P.CONFIG_KEYS)
        failed = []
        for k in keys:
            ack = self.send_reliable(P.CONFIG, P.pack_payload(P.CONFIG, k, self.cfg[k]))
            if ack is None or ack.result != P.ACK_OK:
                failed.append((P.CONFIG_KEYS[k][0], 'no ACK' if ack is None else P.ACK_RESULT_NAMES[ack.result]))
        if failed:
            self.get_logger().error('CONFIG not accepted: %s' % failed)
        else:
            self.get_logger().info('CONFIG sent (%d keys)' % len(keys))

    def _kick_config(self, rerun_if_busy=True):
        """Start the CONFIG sender, or ask the running one to go round again. Called from HELLO and the 1 Hz
        timer (when the ESP still lacks config_ok), so a lost HELLO or a lost re-run cannot leave ARM blocked."""
        with self.config_lock:
            if self.config_thread is None:
                self.config_thread = threading.Thread(target=self._config_worker, daemon=True)
                self.config_thread.start()
            elif rerun_if_busy:
                self.config_rerun = True

    def _config_worker(self):
        while True:
            with self.config_lock:
                self.config_rerun = False
            self._send_config()
            with self.config_lock:
                if not self.config_rerun:
                    self.config_thread = None
                    return

    def _new_timebase(self, why):
        """The ONE 'ESP may have rebooted / time base unknown' path: port (re)open, every HELLO, and a STATE gap
        longer than the link timeout. Re-seeds odometry (no jump) and the ESP->ROS clock offset."""
        self.esp_t_raw = None
        self.esp_t_epoch = 0
        self.offset_win.clear()
        self.odom.prev = None
        self.get_logger().debug('new time base: %s' % why)

    def _on_open(self):
        self.connect_time = time.monotonic()
        self.hello_since_open = False
        self.check_boot_on_open = True
        self._new_timebase('port open')
        first, self.first_open = self.first_open, False

        def startup():
            if first:
                self.action_req(P.OP_DISARM)       # bridge start: DISARM then HELLO_REQ (1.4)
            self.action_req(P.OP_HELLO_REQ)
        threading.Thread(target=startup, daemon=True).start()

    def _on_close(self):
        self.get_logger().error('serial port closed; reconnecting')

    def _on_raw_text(self, text):
        self.get_logger().error('[esp32 raw] %s' % text)

    def ros_now_ns(self):
        return self.get_clock().now().nanoseconds

    def _esp_seconds(self, t_us):
        if self.esp_t_raw is not None and t_us < self.esp_t_raw:
            if self.esp_t_raw - t_us > 0x80000000:
                self.esp_t_epoch += 1 << 32           # u32 wrap (71.6 min)
            else:
                self._new_timebase('ESP time went backwards (reboot)')
        self.esp_t_raw = t_us
        return (self.esp_t_epoch + t_us) * 1e-6

    def _stamp(self, esp_s):
        """2.6: stamp = esp_t + min(ros_now_at_rx - esp_t) over a 10 s window."""
        ros_ns = self.ros_now_ns()
        off = ros_ns - int(esp_s * 1e9)
        w = self.offset_win
        while w and w[-1][1] >= off:
            w.pop()
        w.append((esp_s, off))
        while w and w[0][0] < esp_s - 10.0:
            w.popleft()
        ns = int(esp_s * 1e9) + w[0][1]
        if self.last_stamp_ns is not None and ns <= self.last_stamp_ns and \
                self.last_stamp_ns - ns < 1_000_000_000:
            ns = self.last_stamp_ns + 1000        # the window minimum just dropped: never step backwards
        self.last_stamp_ns = ns
        return to_time_msg(ns)

    # ================================================================== rx
    def _on_frame(self, t, seq, msg):
        if t == P.STATE:
            self._on_state(msg)
        elif t == P.ACK:
            with self.pending_lock:
                entry = self.pending.get((msg.acked_seq, msg.acked_type))
                if entry is not None:
                    entry[1] = msg
                    entry[0].set()
        elif t == P.HELLO:
            self._on_hello(msg)
        elif t == P.TOF:
            self._on_tof(msg)
        elif t == P.LOG:
            self._log_level(msg.level, '[esp32] %s' % msg.text)
        elif t == P.FAULT:
            m = FaultMsg()
            m.stamp = self.get_clock().now().to_msg()
            m.code = msg.code
            m.name = P.FAULT_NAMES[msg.code] if msg.code < 16 else 'UNKNOWN'
            m.joint = P.FAULT_AXIS_JOINT[msg.axis] if msg.axis < len(P.FAULT_AXIS_JOINT) else ''
            m.active = bool(msg.active)
            m.data = msg.data
            self.pub_fault.publish(m)
            if m.active and m.name != 'SOFT_LIMIT':
                self.get_logger().warning('fault %s %s data=%d' % (m.name, m.joint, m.data))

    def _on_hello(self, h):
        first = self.hello is None or h.git_hash != self.hello.git_hash or h.reset_reason != self.hello.reset_reason
        self.hello = h
        self.hello_since_open = True
        self._new_timebase('HELLO')            # a HELLO is either requested (port open) or a fresh boot
        self.proto_ok = h.proto_major == P.PROTO_MAJOR
        if not self.proto_ok:
            self.get_logger().error('firmware PROTO %d.%d != bridge %d.%d: arming refused'
                                    % (h.proto_major, h.proto_minor, P.PROTO_MAJOR, P.PROTO_MINOR))
        if first:
            self.get_logger().info('HELLO firmware %d.%d %08x reset_reason %d features 0x%02x arm_max %.3f'
                                   % (h.proto_major, h.proto_minor, h.git_hash, h.reset_reason, h.features,
                                      h.arm_max))
        self._kick_config()

    @property
    def elbow_fitted(self):
        # PROTO 1.2: HELLO bit0 = the elbow servo on axis 3 (1.1: head tilt, never fitted)
        return self.hello is not None and bool(self.hello.features & P.FEAT_ELBOW)

    @property
    def pan_external(self):
        # elec rev C10: HELLO bit5 = head_pan_joint is the head_driver's STS3215 (CMD pan ignored, STATE pan_pos 0)
        return self.hello is not None and bool(self.hello.features & P.FEAT_PAN_EXTERNAL)

    def pan_lim(self):
        if self.hello is not None and self.hello.features & P.FEAT_PAN_SERVO:
            return self.pan_servo_limit
        return self.pan_limit

    @property
    def arm_max(self):
        return self.hello.arm_max if self.hello is not None else self.arm_max_fallback

    def _on_state(self, s):
        now = time.monotonic()
        if self.t_last_state is not None and now - self.t_last_state > self.link_timeout_s:
            self._new_timebase('STATE gap %.0f ms' % ((now - self.t_last_state) * 1000))
        if self.check_boot_on_open:
            self.check_boot_on_open = False
            if s.t_us < 2_000_000:
                self.get_logger().warning(
                    'ESP32 uptime %.2f s at port open: it (re)booted. If this happens on EVERY open, the DevKitC '
                    'DTR/RTS auto-reset is firing (arm and pan lose home): cut the auto-reset path (CONTRACT 1.7)'
                    % (s.t_us * 1e-6))
        esp_s = self._esp_seconds(s.t_us)
        stamp = self._stamp(esp_s)
        prev = self.state
        with self.lock:
            self.state = s
            self.state_count += 1
            self.t_last_state = now
            if prev is not None and prev.mode == P.MODE_ARMED and s.mode != P.MODE_ARMED:
                self.mask = 0                       # never resume old targets after a mode change
        # (a lost CONFIG is re-sent by _slow_timer whenever health lacks config_ok)
        if s.cmd_seq != self.last_cmd_seq_seen:
            self.last_cmd_seq_seen = s.cmd_seq
            ts = self.cmd_sent[s.cmd_seq]
            if ts is not None and now - ts < 1.0:
                self.rtt.append((now, (now - ts) * 1000.0))
        while self.rtt and now - self.rtt[0][0] > 1.0:
            self.rtt.popleft()
        if s.vsw_mV >= 9000:   # elec rev C10: measured again; 0 / < 9 V = not sensed (rev C9 fw, J1 out): 0 = unknown
            self.vsw_hist.append((now, s.vsw_mV / 1000.0))
        while self.vsw_hist and now - self.vsw_hist[0][0] > 5.0:
            self.vsw_hist.popleft()

        # ---- odometry
        imu_ok = bool(s.health & P.HEALTH_IMU)
        # DiffOdometry itself re-seeds on dt > 0.2 s or > 2000 counts per tick (implausible: ESP reset)
        if self.odom.update(esp_s, s.enc_l, s.enc_r, s.yaw / 100.0, imu_ok) or self.odom.prev is not None:
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = self.odom_frame
            o.child_frame_id = self.base_frame
            o.pose.pose.position.x = self.odom.x
            o.pose.pose.position.y = self.odom.y
            q = quat_from_yaw(self.odom.th)
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = q
            pc = [0.0] * 36
            pc[0] = pc[7] = 0.01
            pc[14] = pc[21] = pc[28] = 1e6
            pc[35] = 0.02 if self.odom.using_imu else 0.05
            o.pose.covariance = pc
            tc = [0.0] * 36
            tc[0] = 0.01
            tc[7] = tc[14] = tc[21] = tc[28] = 1e6
            tc[35] = 0.02
            o.twist.covariance = tc
            o.twist.twist.linear.x = self.odom.v
            o.twist.twist.angular.z = self.odom.w
            self.pub_odom.publish(o)
            if self.publish_odom_tf:
                tf = TransformStamped()
                tf.header = o.header
                tf.child_frame_id = self.base_frame
                tf.transform.translation.x = self.odom.x
                tf.transform.translation.y = self.odom.y
                tf.transform.rotation = o.pose.pose.orientation
                self.tf.sendTransform(tf)

        # ---- joint states
        js = JointState()
        js.header.stamp = stamp
        k = 2.0 * math.pi / self.odom.cpr
        names = ['lift_joint', 'arm_joint']
        pos = [s.lift_pos, s.arm_pos]
        if self.hello is not None and not self.pan_external:    # rev C10 (or no HELLO yet): head_driver's joint
            names.append('head_pan_joint')
            pos.append(s.pan_pos)
        if self.elbow_fitted and math.isfinite(s.elbow_pos):    # NaN = angle unknown (not ARMed since boot/e-stop)
            names.append('elbow_joint')
            pos.append(s.elbow_pos)
        names.append('gripper_joint')
        pos.append(s.grip_gap)
        vel = [float('nan')] * len(names)     # NaN = not measured (steppers/servos report no velocity)
        names += list(WHEEL_JOINTS)
        pos += [s.enc_l * k, s.enc_r * k]
        vel += [self.odom.wl, self.odom.wr]   # rad/s over the real ESP dt (0 right after a re-seed)
        js.name, js.position, js.velocity = names, [float(p) for p in pos], vel
        self.pub_js.publish(js)

        # (PROTO 1.2: no cliff sensor; /cliff/range is no longer published)

        # ---- e-stop and status edges (elec rev C9: no hardware e-stop, MODE_ESTOP never comes: /estop stays false)
        estop = s.mode == P.MODE_ESTOP
        if estop != self.prev_estop:
            self.prev_estop = estop
            self.pub_estop.publish(Bool(data=estop))
        key = (s.mode, s.fault_bits, s.homed_mask, s.health & 0xC1)
        if key != self.prev_status_key:
            self.prev_status_key = key
            self._publish_status()

    def _image(self, esp_t_us, frame, values):
        im = Image()
        im.header.stamp = self._stamp_from_us(esp_t_us)
        im.header.frame_id = frame
        im.height = im.width = 8
        im.encoding = '32FC1'
        im.is_bigendian = 0
        im.step = 32
        im.data = array.array('B', struct.pack('<64f', *values))
        return im

    def _stamp_from_us(self, t_us):
        if self.esp_t_raw is None or not self.offset_win:
            return self.get_clock().now().to_msg()
        epoch = self.esp_t_epoch
        if t_us > self.esp_t_raw and t_us - self.esp_t_raw > 0x80000000:
            epoch -= 1 << 32
        esp_ns = int((epoch + t_us) * 1000)
        return to_time_msg(esp_ns + self.offset_win[0][1])

    def _on_tof(self, m):
        vals = [r / 1000.0 if r else float('nan') for r in m.ranges]
        self.pub_tof.publish(self._image(m.t_us, 'gripper_tof_optical_frame', vals))

    # ================================================================== tx: CMD sender thread
    def _mux(self, now):
        tt, tw = self.teleop
        nt, nw = self.nav
        if tt is not None and now - tt < self.teleop_latch_s:
            src = RobotStatus.DRIVE_TELEOP
            tw_fresh = now - tt <= self.twist_timeout_s
            return src, (tw if tw_fresh else None)
        if nt is not None and now - nt <= self.twist_timeout_s:
            return RobotStatus.DRIVE_NAV, nw
        return RobotStatus.DRIVE_NONE, None

    def _cmd_loop(self):
        period = 0.02
        nxt = time.monotonic()
        while self._running:
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()
            now = time.monotonic()
            src, tw = self._mux(now)
            self.drive_source = src
            wl = wr = 0.0
            flags = 0
            if tw is not None and not (math.isfinite(tw.linear.x) and math.isfinite(tw.angular.z)):
                # min(0.35, nan) == 0.35 in Python: a NaN twist would otherwise drive at full speed
                tw = None
                if now - self.last_nonfinite_warn > 1.0:
                    self.last_nonfinite_warn = now
                    self.get_logger().error('non-finite twist from %s: drive disabled'
                                            % ('teleop' if src == RobotStatus.DRIVE_TELEOP else 'nav'))
            if tw is not None:
                v = max(-self.max_lin, min(self.max_lin, tw.linear.x))
                w = max(-self.max_ang, min(self.max_ang, tw.angular.z))
                wl = (v - 0.5 * w * self.track) / self.wheel_radius
                wr = (v + 0.5 * w * self.track) / self.wheel_radius
                flags |= P.FLAG_DRIVE_ENABLE
            if now < self.override_until:
                flags |= P.FLAG_CLIFF_OVERRIDE
            wl, wr, flags, blocked = self.so100_gate.apply(now, wl, wr, flags)
            if blocked != self.so100_block_logged:
                self.so100_block_logged = blocked
                if blocked:
                    self.get_logger().warn('base held: SO-100 not seated on its rest (or /so100/status stale)')
            with self.lock:
                tg, mask, vm = list(self.targets), self.mask, list(self.vmax)
            if self.connect_time is None or now - self.connect_time < self.reconnect_quiet_s:
                mask = 0
                flags &= ~P.FLAG_DRIVE_ENABLE
                wl = wr = 0.0
            if self.pan_external:
                mask &= ~(1 << P.AX_PAN)              # rev C10: pan is the head_driver's (fw ignores bit2 anyway)
                tg[2] = 0.0                           # (never a NaN head position on the wire)
            payload = P.pack_payload(P.CMD, wl, wr, tg[0], tg[1], tg[2], tg[3], tg[4], vm[0], vm[1], vm[2],
                                     mask, flags)
            seq = self.transport.send(P.CMD, payload)
            if seq is not None:
                self.cmd_sent[seq] = now

    def _on_nav(self, msg):
        self.nav = (time.monotonic(), msg)

    def _on_teleop(self, msg):
        self.teleop = (time.monotonic(), msg)

    def _on_so100_status(self, msg):
        self.so100_gate.on_status(msg.data, time.monotonic())

    # ================================================================== status
    def _link_watchdog(self):
        ok = self.t_last_state is not None and time.monotonic() - self.t_last_state <= self.link_timeout_s
        if ok != self.link_ok:
            self.link_ok = ok
            if not ok:
                with self.lock:
                    self.mask = 0
                self.get_logger().error('link lost: no STATE for %.0f ms' % (self.link_timeout_s * 1000))
            else:
                self.get_logger().info('link up')
            self._publish_status()

    def mode(self):
        if not self.link_ok or self.state is None:
            return P.MODE_LINK_LOST
        return self.state.mode

    def _publish_status(self):
        s = self.state
        m = RobotStatus()
        m.stamp = self.get_clock().now().to_msg()
        m.mode = self.mode()
        m.drive_source = self.drive_source
        m.link_ok = self.link_ok
        m.rx_crc_errors_host = self.transport.decoder.crc_errors
        m.rx_seq_gaps_host = self.transport.decoder.seq_gaps
        # final close-out fix: rtt / vsw_hist are appended + trimmed by the serial reader thread; iterating them here raced and
        # killed the bridge ('deque mutated during iteration', e2e seed 4). tuple() copies atomically under the GIL.
        rtt = tuple(self.rtt)
        m.link_rtt_ms = float(sum(r for _, r in rtt) / len(rtt)) if rtt else float('nan')
        h = self.hello
        m.firmware = '%d.%d %08x' % (h.proto_major, h.proto_minor, h.git_hash) if h else ''
        vh = tuple(self.vsw_hist)
        m.battery_voltage = float(sum(v for _, v in vh) / len(vh)) if vh else 0.0
        m.cliff_range = float('nan')
        if s is not None:
            m.estop = s.mode == P.MODE_ESTOP
            m.heartbeat_ok = bool(s.health & P.HEALTH_HEARTBEAT)
            m.config_ok = bool(s.health & P.HEALTH_CONFIG)
            m.cliff_override = bool(s.health & P.HEALTH_OVERRIDE)
            m.imu_ok = bool(s.health & P.HEALTH_IMU)
            m.tof_ok = False                                       # no gripper ToF (removed 2026-11-22)
            m.fault_bits = s.fault_bits
            m.active_faults = P.fault_names(s.fault_bits)
            homed, moving = s.homed_mask, s.moving_mask
            if self.pan_external:                                 # rev C10: pan state from the head_driver
                now = time.monotonic()
                bit = 1 << P.AX_PAN
                homed = (homed & ~bit) | (bit if self.head.state(now)[0] else 0)
                moving = (moving & ~bit) | (bit if self.head.moving(now) else 0)
            m.homed_joints = [P.JOINT_NAMES[i] for i in range(5) if homed & (1 << i)]
            m.moving_joints = [P.JOINT_NAMES[i] for i in range(5) if moving & (1 << i)]
            m.cliff_range = float('nan')
            m.reset_reason = s.reset_reason
            m.rx_crc_errors_esp = s.rx_crc_err
        m.last_refusal = self.last_refusal
        self.pub_status.publish(m)

    def _status_timer(self):
        self._publish_status()

    def _slow_timer(self):
        now = time.monotonic()
        # wrong device on the port (e.g. the lidar's CP210x got the ESP32 symlink) or firmware not running
        if self.transport.is_open and not self.hello_since_open and self.connect_time is not None and \
                now - self.connect_time > self.hello_timeout_s and now - self.last_hello_complaint > 5.0:
            self.last_hello_complaint = now
            self.last_refusal = 'no HELLO from %s: wrong device or firmware not running' % self.port
            self.get_logger().error('no HELLO from %s within %.0f s of opening it: wrong device on this port '
                                    '(check the udev symlink: lidar and ESP32 are both CP210x) or firmware not '
                                    'running. ARM refused. Re-requesting HELLO.' % (self.port, self.hello_timeout_s))
            threading.Thread(target=self.action_req, args=(P.OP_HELLO_REQ,), daemon=True).start()
        # CONFIG missing on the ESP (reset whose HELLO we missed, lost re-run, ...): (re)send it
        if self.link_ok and self.state is not None and self.hello is not None and \
                not self.state.health & P.HEALTH_CONFIG:
            self._kick_config(rerun_if_busy=False)
        s = self.state
        estop = s is not None and s.mode == P.MODE_ESTOP
        self.pub_estop.publish(Bool(data=estop))
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        vh = tuple(self.vsw_hist)   # reader-thread deque: copy before iterating (final close-out race fix)
        b.voltage = float(sum(v for _, v in vh) / len(vh)) if vh else float('nan')
        b.current = b.charge = b.capacity = b.design_capacity = b.percentage = float('nan')
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        b.present = bool(s is not None and not estop and s.vsw_mV >= 9000)   # not sensed: voltage NaN, present False
        self.pub_batt.publish(b)

    # ================================================================== services
    def _ack_text(self, ack):
        if ack is None:
            return False, 'no ACK from the ESP32 (link down?)'
        if ack.result == P.ACK_OK:
            return True, 'ok'
        txt = P.ACK_RESULT_NAMES[ack.result] if ack.result < 5 else str(ack.result)
        if ack.detail and ack.acked_type == P.ACTION:
            txt += ': ' + P.ARM_REFUSE_DETAIL.get(ack.detail, 'detail %d' % ack.detail)
        return False, txt

    def _srv_arm(self, req, res):
        if req.data:
            res = self._srv_arm_on(res)
            self.last_refusal = '' if res.success else 'ARM: ' + res.message
            if not res.success:
                self.get_logger().warning('ARM refused: %s' % res.message)
            return res
        ack = self.action_req(P.OP_DISARM)
        with self.lock:
            self.mask = 0
        res.success, res.message = self._ack_text(ack)
        return res

    def _srv_arm_on(self, res):
        if not self.link_ok:
            res.success, res.message = False, 'link down'
        elif not self.hello_since_open:
            res.success, res.message = False, 'no HELLO from %s since it was opened (wrong device?)' % self.port
        elif not self.proto_ok:
            res.success, res.message = False, 'firmware PROTO major mismatch'
        elif self.hello is not None and self.hello_limit_tol > 0 and \
                abs(self.hello.arm_max - self.arm_max_fallback) > self.hello_limit_tol:
            res.success, res.message = False, (
                'interface constants out of sync: firmware HELLO arm_max %.3f != bridge arm_max_fallback %.3f '
                '(regenerate params.h / bridge.yaml from one source, or set hello_limit_tol 0 to override)'
                % (self.hello.arm_max, self.arm_max_fallback))
        else:
            ack = self.action_req(P.OP_ARM)
            res.success, res.message = self._ack_text(ack)
            if res.success:
                self._wait_mode(P.MODE_ARMED, 0.3)       # return only once STATE (and /autocart/status) agree
                with self.lock:
                    s = self.state
                    if s is not None:
                        self.targets = self._positions()
                    self.mask = 0
        return res

    def _wait_mode(self, mode, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.state is not None and self.state.mode == mode:
                return True
            time.sleep(0.005)
        return False

    def _srv_home(self, req, res):
        m = self.mode()
        if m == P.MODE_LINK_LOST:
            res.success, res.message = False, 'link down'
            return res
        # E2E fix 2026-11-22: home only the steppers that are NOT homed (CONTRACT 1.4 homed-state table: a TR8x2 lift
        # keeps its home through an e-stop; the TR8x8 default does not, CONTRACT 11). With arg 0 (= all) every post-e-stop recovery drove the
        # lift from the shelf height down to its switch and back (~60 s at 0.02 m/s, with the item in the gripper).
        # Everything already homed -> 0 (= all): an explicit re-home request still re-homes everything.
        s = self.state
        mask = 0
        if s is not None:
            pan = 0 if self.pan_external else 1 << P.AX_PAN
            mask = ((1 << P.AX_LIFT) | (1 << P.AX_ARM) | pan) & ~s.homed_mask & 0xFF
        ack = self.action_req(P.OP_HOME, mask)    # the ESP decides (its mode is the truth, STATE may lag)
        res.success, res.message = self._ack_text(ack)
        if res.success:
            res.message = 'accepted'
        elif ack is not None and ack.result == P.ACK_REFUSED_STATE:
            res.message = 'not ARMED (mode %s)' % P.MODE_NAMES.get(self.mode(), self.mode())
        return res

    def _srv_clear_fault(self, req, res):
        res.success, res.message = self._ack_text(self.action_req(P.OP_CLEAR_FAULT))
        return res

    def _srv_cliff_override(self, req, res):
        now = time.monotonic()
        if req.data:
            last = self.override_last_enable
            if last is not None and now - last < self.cliff_override_cooldown_s:
                # one enable per cooldown: an app loop must not be able to hold cliff protection off forever
                res.success = False
                res.message = 'cliff override refused: last enabled %.1f s ago (cooldown %.0f s)' % (
                    now - last, self.cliff_override_cooldown_s)
                self.get_logger().warning(res.message)
                return res
            self.override_last_enable = now
            self.override_until = now + self.cliff_override_s
            res.message = 'cliff override on for %.1f s' % self.cliff_override_s
            self.get_logger().warning(res.message)
        else:
            self.override_until = 0.0
            res.message = 'cliff override off'
        res.success = True
        return res

    # ================================================================== MoveJoints
    def _limits(self, ax):
        return {P.AX_LIFT: (self.lift_min, self.lift_max), P.AX_ARM: (0.0, self.arm_max),
                P.AX_PAN: (-self.pan_lim(), self.pan_lim()), P.AX_ELBOW: (self.elbow_min, self.elbow_max),
                P.AX_GRIP: (0.0, self.gap_max)}[ax]

    def _positions(self):
        s = self.state
        if s is None:
            pos = [0.0] * 5
        else:
            elbow = s.elbow_pos if math.isfinite(s.elbow_pos) else self.elbow_max
            pos = [s.lift_pos, s.arm_pos, s.pan_pos, elbow, s.grip_gap]
        if self.pan_external:
            pos[P.AX_PAN] = self.head.q()                  # rev C10: measured by the head_driver (NaN = unknown)
        return pos

    def _finish(self, gh, goal, code, msg, how):
        res = MoveJoints.Result()
        res.error_code = code
        res.message = msg
        pos = self._positions()
        res.final_positions = [float(pos[a]) for a in goal.axes] if goal else []
        with self.lock:
            if goal in self.goals:
                self.goals.remove(goal)
        getattr(gh, how)()
        return res

    def _hold_axis(self, a, pos):
        self.mask &= ~(1 << a)
        self.targets[a] = pos[a]
        if a == P.AX_PAN and self.pan_external and math.isfinite(pos[a]):
            self.pub_pan.publish(Float64(data=float(pos[a])))

    def _hold(self, goal):
        with self.lock:
            pos = self._positions()
            for a in goal.axes:
                self._hold_axis(a, pos)

    def _execute(self, gh):
        req = gh.request
        R = MoveJoints.Result
        names = list(req.joint_names)
        valid = {n: i for i, n in enumerate(P.JOINT_NAMES)}
        if not self.elbow_fitted:
            valid.pop('elbow_joint')
        if not names or len(names) != len(req.positions) or len(set(names)) != len(names) or \
                any(n not in valid for n in names) or \
                (len(req.max_velocities) not in (0, len(names))):
            return self._finish(gh, None, R.INVALID_JOINT, 'invalid joint_names / lengths: %s' % names, 'abort')
        axes = [valid[n] for n in names]
        if any(not math.isfinite(v) or v < 0 for v in req.max_velocities) or not math.isfinite(req.timeout):
            return self._finish(gh, None, R.OUT_OF_LIMITS, 'max_velocities / timeout must be finite and >= 0',
                                'abort')
        for a, p in zip(axes, req.positions):
            lo, hi = self._limits(a)
            if not lo - 1e-6 <= p <= hi + 1e-6 or math.isnan(p):     # 1 um: HELLO arm_max is a float32 (0.33899998)
                return self._finish(gh, None, R.OUT_OF_LIMITS, '%s target %.4f outside [%.4f, %.4f]'
                                    % (P.JOINT_NAMES[a], p, lo, hi), 'abort')
        # rev C10: a head_pan_joint goal goes to the head_driver and does not depend on the ESP32 mode / homing
        head_goal = self.pan_external and P.AX_PAN in axes
        esp_axes = [a for a in axes if not (head_goal and a == P.AX_PAN)]
        s = self.state
        m = self.mode()
        if esp_axes:
            if s is not None and m == P.MODE_ESTOP:
                return self._finish(gh, None, R.ESTOP, 'e-stopped', 'abort')
            if m != P.MODE_ARMED:
                return self._finish(gh, None, R.NOT_ARMED, 'mode %s' % P.MODE_NAMES.get(m, m), 'abort')
            not_homed = [P.JOINT_NAMES[a] for a in esp_axes if not s.homed_mask & (1 << a)]
            if not_homed:
                return self._finish(gh, None, R.NOT_HOMED, 'not homed: %s' % not_homed, 'abort')
        if head_goal:
            ok, why = self.head.state(time.monotonic())
            if not ok:
                return self._finish(gh, None, R.FAULT, why, 'abort')

        goal = _Goal(axes, gh)
        start = time.monotonic()
        with self.lock:
            pos = self._positions()
            for g in self.goals:
                if set(g.axes) & set(axes):
                    g.preempted = True
                    for a in g.axes:            # partial overlap: the old goal's other joints get no owner,
                        if a not in axes:       # so hold them where they are (as cancel would)
                            self._hold_axis(a, pos)
            self.goals.append(goal)
            move_t = 0.0
            for i, (a, p) in enumerate(zip(axes, req.positions)):
                self.targets[a] = float(p)
                if head_goal and a == P.AX_PAN:
                    self.pub_pan.publish(Float64(data=float(p)))
                else:
                    self.mask |= 1 << a
                req_v = req.max_velocities[i] if len(req.max_velocities) else 0.0
                # max_velocities can only slow a joint down; bridge.yaml vmax_* is the default AND the ceiling
                # (the firmware caps again, e.g. lift 0.020 m/s). CMD always carries the speed explicitly.
                # (rev C10 head: the head_driver always runs at its own vmax)
                v = min(req_v, self.vmax_default[a]) if req_v > 0 else self.vmax_default[a]
                if a in (P.AX_LIFT, P.AX_ARM, P.AX_PAN):
                    self.vmax[a] = v
                acc = self.cfg[ACCEL_CFG[a]] if a in ACCEL_CFG else 0.0
                d = abs(p - pos[a]) if math.isfinite(pos[a]) else 2.0 * self.pan_lim()
                move_t = max(move_t, d / v + (v / acc if acc > 0 else 0.0))
            n0 = self.state_count
        timeout = req.timeout if req.timeout > 0 else move_t * 1.5 + 2.0
        fb = MoveJoints.Feedback()
        last_fb = last_pan = 0.0
        while rclpy.ok():
            time.sleep(0.02)
            now = time.monotonic()
            s = self.state
            m = self.mode()
            if goal.preempted:
                return self._finish(gh, goal, R.PREEMPTED, 'preempted by a goal sharing a joint', 'abort')
            if gh.is_cancel_requested:
                self._hold(goal)
                return self._finish(gh, goal, R.PREEMPTED, 'cancelled; joints held', 'canceled')
            if esp_axes:
                if m == P.MODE_ESTOP:
                    self._hold(goal)
                    return self._finish(gh, goal, R.ESTOP, 'e-stop', 'abort')
                if m == P.MODE_FAULT:
                    self._hold(goal)
                    return self._finish(gh, goal, R.FAULT, 'fault: %s' % P.fault_names(s.fault_bits), 'abort')
                if m != P.MODE_ARMED:
                    self._hold(goal)
                    return self._finish(gh, goal, R.NOT_ARMED, 'mode %s' % P.MODE_NAMES.get(m, m), 'abort')
                lost = [P.JOINT_NAMES[a] for a in esp_axes if not s.homed_mask & (1 << a)]
                if lost:
                    self._hold(goal)
                    return self._finish(gh, goal, R.FAULT, 'axis un-homed (UNEXPECTED_SWITCH?): %s' % lost, 'abort')
            if head_goal:
                ok, why = self.head.state(now)
                if not ok:                      # head bus lost mid-move: the head stays where it is
                    self._hold(goal)
                    return self._finish(gh, goal, R.FAULT, why, 'abort')
                if now - last_pan >= 0.5:       # re-send: a head_driver (re)started mid-goal still gets it
                    last_pan = now
                    self.pub_pan.publish(Float64(data=self.targets[P.AX_PAN]))
            pos = self._positions()
            if not esp_axes or self.state_count - n0 >= 3:
                if P.AX_GRIP in axes and s.grip_flags & 0x01 and \
                        self.targets[P.AX_GRIP] < pos[P.AX_GRIP] - TOL[P.AX_GRIP]:
                    return self._finish(gh, goal, R.GRIP_CONTACT, 'gripper stopped on an object', 'succeed')
                done = all(self.head.reached(self.targets[a], now) if head_goal and a == P.AX_PAN else
                           abs(pos[a] - self.targets[a]) <= TOL[a] + 1e-6 and not s.moving_mask & (1 << a)
                           for a in axes)
                if done:
                    return self._finish(gh, goal, R.SUCCESS, 'reached', 'succeed')
            if now - start > timeout:
                self._hold(goal)
                return self._finish(gh, goal, R.TIMEOUT, 'timeout after %.1f s' % timeout, 'abort')
            if now - last_fb >= 0.1:
                last_fb = now
                fb.positions = [float(pos[a]) for a in axes]
                gh.publish_feedback(fb)
        return self._finish(gh, goal, R.NOT_ARMED, 'shutdown', 'abort')

    def shutdown(self):
        self._running = False
        self.transport.stop()


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    # each running MoveJoints goal holds a thread in its 20 ms poll loop; 12 leaves room for /cmd_vel, timers and
    # a blocking service call even with several concurrent goals
    ex = MultiThreadedExecutor(num_threads=12)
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

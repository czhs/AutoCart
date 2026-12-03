"""cliff_guard: drop-off ToF (/cliff/range, VL53L4CD at the front) -> cancel Nav2 on a CONFIRMED cliff.

The ESP32 firmware is the PRIMARY cliff stop (it blocks forward wheel motion on CLIFF / CLIFF_STALE, CONTRACT 1.5).
This node only keeps Nav2 from fighting the firmware (guide rev: minimal side effects):
  * a real CLIFF (same thresholds as the firmware CONFIG cliff_floor_mm / cliff_drop_mm) held >= debounce_s (0.5 s)
    -> cancels all NavigateToPose / NavigateThroughPoses goals once, and /perception/cliff (Bool, transient-local) = true.
    The mission resends its goal after the operator clears it.
  * STALE (no valid sample for stale_s, e.g. one I2C glitch) is only logged (throttled): it no longer cancels anything.
  * it publishes NOTHING on /teleop/cmd_vel (the old zero-twist hold fought the joystick when backing off an edge).
  * respects /autocart/status.cliff_override (elevator sill crossing, CONTRACT 1.6).
Launch with cliff_guard:=false if the demo floor has no drop.
"""
from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool

from ._main import run
from .core import CliffMonitor

try:
    from autocart_interfaces.msg import RobotStatus
except ImportError:  # interfaces not built: run without the override input
    RobotStatus = None


class CliffGuard(Node):
    def __init__(self):
        super().__init__('cliff_guard')
        dp = self.declare_parameter
        self.mon = CliffMonitor(floor=float(dp('floor_m', 0.067).value), drop=float(dp('drop_m', 0.080).value),
                                n_consec=int(dp('n_consec', 3).value), n_clear=int(dp('n_clear', 5).value),
                                stale_s=float(dp('stale_s', 0.15).value))
        self.debounce_s = float(dp('debounce_s', 0.5).value)
        self.cancel_nav = bool(dp('cancel_nav', True).value)
        self.override = False
        self.prev = False
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(Bool, '/perception/cliff', latched)
        self.cancel_clients = [self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
                               self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')]
        self.create_subscription(Range, '/cliff/range', self.on_range, qos_profile_sensor_data)
        if RobotStatus is not None:
            self.create_subscription(RobotStatus, '/autocart/status', self.on_status, 10)
        self.create_timer(0.05, self.tick)
        self.pub_state.publish(Bool(data=False))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, msg):
        self.override = bool(msg.cliff_override)

    def on_range(self, msg):
        self.mon.update(msg.range, self.now())

    def tick(self):
        t = self.now()
        state = self.mon.check(t)
        if state == 'stale':
            self.get_logger().warn('cliff sensor stale (no valid sample for %.2f s); firmware still guards'
                                   % self.mon.stale_s, throttle_duration_sec=5.0)
        hazard = self.mon.confirmed_cliff(t, self.debounce_s) and not self.override
        if hazard == self.prev:
            return
        self.prev = hazard
        self.pub_state.publish(Bool(data=hazard))
        if hazard:
            self.get_logger().warn('cliff guard: CLIFF confirmed -> cancelling navigation')
            if self.cancel_nav:
                for c in self.cancel_clients:
                    if c.service_is_ready():
                        c.call_async(CancelGoal.Request())
        else:
            self.get_logger().info('cliff guard: clear')


def main(args=None):
    run(CliffGuard, args)

"""The robot as the mission state machine sees it. The ROS adapter (ros_robot.py) and the unit-test mock implement it.

Every motion call BLOCKS until done, failed, timed out, or `interrupt` is set (then it cancels the goal and returns
INTERRUPTED within ~50 ms). The state machine never touches ROS directly, so it is tested without ROS.
"""
from dataclasses import dataclass, field

OK = 'ok'
CONTACT = 'contact'          # gripper stopped on an object (MoveJoints GRIP_CONTACT) - a successful grasp close
INTERRUPTED = 'interrupted'  # interrupt event set (safety/cancel); the goal was cancelled
TIMEOUT = 'timeout'
FAILED = 'failed'            # rejected/aborted for another reason (see message)
ESTOP = 'estop'              # the bridge aborted the goal because of the e-stop / disarm
OVERLOAD = 'overload'        # SO-100 driver froze on its R3 load watchdog (latched fault: operator + Resume)

LIFT, ARM, PAN, GRIP = 'lift_joint', 'arm_joint', 'head_pan_joint', 'gripper_joint'
ELBOW = 'elbow_joint'                 # PROTO 1.2: 0 = forearm along the reach (picking), pi = stowed over the basket
MANIP_JOINTS = (LIFT, ARM)            # joints the bridge homes (elec rev C10: the pan is the head_driver's absolute-encoder
                                      # servo, never homed; a dead head bus must not hold PREFLIGHT)
# SO-100 end-effector module (END_EFFECTOR = "so100", CONTRACT 10): 6 STS3215 joints from autocart_so100/so100_driver
SO100_JOINTS = ('so100_shoulder_pan', 'so100_shoulder_lift', 'so100_elbow_flex', 'so100_wrist_flex', 'so100_wrist_roll',
                'so100_gripper')
SO100_ARM = SO100_JOINTS[:5]
SO100_GRIP = SO100_JOINTS[5]


@dataclass
class MotionResult:
    code: str
    message: str = ''
    positions: dict = field(default_factory=dict)

    @property
    def ok(self):
        return self.code in (OK, CONTACT)


class RobotInterface:
    # --- time (the mock fakes it) ---
    def now(self) -> float: raise NotImplementedError
    def sleep(self, dt: float): raise NotImplementedError

    # --- state ---
    def safety_inputs(self, manipulating: bool, expect_armed: bool): raise NotImplementedError   # -> SafetyInputs
    def joint_positions(self) -> dict: raise NotImplementedError
    def homed_joints(self) -> set: raise NotImplementedError
    def mode(self) -> int: raise NotImplementedError

    # --- services (return (ok, message)) ---
    def set_motors_armed(self, on: bool): raise NotImplementedError
    def clear_fault(self): raise NotImplementedError
    def start_homing(self): raise NotImplementedError
    def set_cliff_override(self, on: bool): raise NotImplementedError
    def set_speed_fraction(self, f: float): raise NotImplementedError   # BASE only (Nav2 /speed_limit, nudges)

    def hardware_limits(self) -> dict:
        """What the robot itself reports: {'arm_max', 'lift_min', 'lift_max', 'vmax': {joint: v}} (any subset).
        The mission uses min(config, hardware). Default: nothing reported."""
        return {}

    # --- motion (blocking, interruptible) ---
    def move_joints(self, targets: dict, timeout: float, interrupt, speed_fraction: float = 1.0) -> MotionResult:
        raise NotImplementedError

    def navigate(self, pose, timeout: float, interrupt) -> MotionResult: raise NotImplementedError

    # --- SO-100 module (only called when END_EFFECTOR = so100) ---
    def move_so100(self, joint_names, points, timeout: float, interrupt, label: str = '') -> MotionResult:
        """Joint path (list of points, each len(joint_names), rad) on /so100/follow_path. Blocking, interruptible.
        result.positions = final joint values + '_index' = last point reached (-1 = none)."""
        raise NotImplementedError

    def so100_enable(self, on: bool):
        """Torque on at the present position (snap-free) / off. -> (ok, message)"""
        raise NotImplementedError

    def so100_status(self) -> dict:
        """Latest /so100/status (enabled, seated, holding, fault, volt, ...) or {} when the driver is silent."""
        return {}

    def fitted_module(self):
        """The end-effector module the ROBOT side is configured for ('so100' | 'elbow': the bridge's CONFIG 26 =
        config.end_effector, which the firmware checks against the fitted module), or None when unknown.
        The mission compares it with its own end_effector at PREFLIGHT."""
        return None

    def map_xy(self):
        """-> (x, y) of the base in the map frame, or None when unknown (only used for the CR-MECH4 shelf SLOW)."""
        return None

    # straight along base x; result.positions = {'dx': driven, 'dyaw': heading change (rad)}
    def nudge_base(self, dx: float, timeout: float, interrupt) -> MotionResult: raise NotImplementedError

    # --- perception ---
    # -> (x, y, z) base_footprint | None. Only frames taken AFTER the call started count (head/base already still),
    # several samples, rejected if they spread more than ~10 mm.
    def find_tag(self, tag_id: int, timeout: float): raise NotImplementedError
    def read_tof(self, timeout: float): raise NotImplementedError                  # -> rows x cols depth (m) | None

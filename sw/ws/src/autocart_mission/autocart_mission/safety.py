"""Mission-level safety supervisor. Pure Python (no ROS).

The hard safety layer is NOT here (elec rev C9: there is no hardware e-stop any more: stop = software STOP / DISARM, or
unplug the battery J1; the ESP32 never reports MODE_ESTOP, so the ESTOP level below never fires on the robot), the ESP32 blocks forward driving on a cliff,
stops on heartbeat loss and clamps every joint to its soft limits (CONTRACT 1.4-1.6). This supervisor makes the
mission react sensibly to those events and adds the behaviours only the laptop can do: the people slow/stop zone,
cancelling Nav2 on a cliff, and refusing to continue after a fault until an operator says so.

Levels (higher = more severe):
  CLEAR  - run normally
  SLOW   - someone/something inside the slow zone: Nav2 speed limit only (BASE motion). Joint speeds are never
           scaled: a 12-20 mm/s lift and a 100 mm/s arm do not need people-slowing, and a slowed lift times out.
  HOLD   - a person is too close: stop motion now; the mission waits in place and re-issues the SAME absolute joint
           target once the zone has been clear for hold_clear_s (no restart of the pick)
  STOP   - cliff / fault / link lost / unexpectedly disarmed: stop, wait for an operator "resume"
  ESTOP  - (pre-rev-C9 / mocks only) e-stop pressed: wait for release + operator "resume", then re-arm and re-home (arm, pan) before continuing
"""
import math
from dataclasses import dataclass, field

CLEAR, SLOW, HOLD, STOP, ESTOP = 0, 1, 2, 3, 4
LEVEL_NAMES = {CLEAR: 'CLEAR', SLOW: 'SLOW', HOLD: 'HOLD', STOP: 'STOP', ESTOP: 'ESTOP'}

# RobotStatus.mode (CONTRACT 2.5)
MODE_BOOT, MODE_DISARMED, MODE_HOMING, MODE_ARMED, MODE_ESTOP, MODE_FAULT, MODE_LINK_LOST = 0, 1, 2, 3, 4, 5, 255

# faults (CONTRACT 1.5) that stop the mission until an operator resumes
STOP_FAULTS = ('CLIFF', 'DRIVE_STALL', 'HOMING_TIMEOUT', 'LADDER_FAULT', 'BATTERY_LOW', 'UNEXPECTED_SWITCH', 'DRIVER')
# faults that only slow the robot down
SLOW_FAULTS = ('CLIFF_STALE', 'DRIVE_OVERLOAD')


@dataclass
class SafetyInputs:
    now: float
    status_age: float = 0.0          # s since the last /autocart/status (inf = never)
    link_ok: bool = True
    estop: bool = False
    mode: int = MODE_ARMED
    active_faults: tuple = ()
    person_distance: float = math.inf    # m, nearest person from the people detector (inf = none)
    person_age: float = math.inf         # s since that detector last published (stale -> ignored, see below)
    scan_min_range: float = math.inf     # m, nearest lidar return (blind sector masked by scan_mask_node)
    manipulating: bool = False           # parked at a shelf (LOOK..DROP): the base is not driving
    expect_armed: bool = True            # mission believes the robot is armed (False during preflight/idle)
    cliff_override: bool = False         # firmware cliff override active (operator crossing an elevator sill)
    corridor_distance: float = math.inf  # m from the front bumper to the nearest lidar return in the drive corridor
    near_shelf: bool = False             # driving a shelf leg within shelf_slow_radius of its park pose (CR-MECH4)


@dataclass
class SafetyParams:
    status_timeout: float = 0.5
    person_slow: float = 1.5             # m
    person_hold: float = 0.6             # m
    person_timeout: float = 1.0          # s; detector older than this is ignored (lidar still applies)
    require_person_detector: bool = False  # True: a stale detector => SLOW (fail-safe) instead of ignored
    scan_slow: float = 0.6               # m, anything this close while the base may drive -> SLOW (Nav2 limit)
    hold_clear_s: float = 2.0            # zone must be clear this long before a HOLD auto-resumes
    slow_fraction: float = 0.4           # Nav2 speed limit in SLOW (base only)
    # Lidar corridor = the PRIMARY person rule (e2e scenario 2c): no YOLO needed. Anything in the footprint-wide
    # corridor ahead of the bumper slows the base at corridor_slow and HOLDs it at corridor_hold. Base motion only
    # (the parked robot has the shelf beside it, not ahead). Demo rule: park / approach goals >= 0.85 m from a wall ahead.
    corridor_slow: float = 1.5
    corridor_hold: float = 0.6
    # CR-MECH4: on the final approach the shelf itself sits in the corridor while Nav2 turns toward it (0.23-0.53 m), so a
    # HOLD there never clears. Within shelf_slow_radius of the shelf park pose the corridor gives SLOW only; Nav2's
    # collision_monitor and the e-stop remain the contact backstop. 0 = off (HOLD everywhere).
    shelf_slow_radius: float = 1.2


@dataclass
class SafetyDecision:
    level: int
    reasons: list = field(default_factory=list)
    speed_fraction: float = 1.0

    @property
    def name(self):
        return LEVEL_NAMES[self.level]

    @property
    def needs_operator(self):
        return self.level >= STOP


class SafetyMonitor:
    """Stateless except for the HOLD hysteresis timer. Call evaluate() at 10-20 Hz and before every mission phase."""

    def __init__(self, params: SafetyParams = None):
        self.p = params or SafetyParams()
        self._hold_until = -math.inf
        self._hold_reason = ''

    def evaluate(self, s: SafetyInputs) -> SafetyDecision:
        p = self.p
        reasons = []
        level = CLEAR
        if s.estop or s.mode == MODE_ESTOP:
            return SafetyDecision(ESTOP, ['estop'], 0.0)
        if (not s.link_ok) or s.status_age > p.status_timeout or s.mode == MODE_LINK_LOST:
            return SafetyDecision(STOP, ['link_lost'], 0.0)
        if s.mode == MODE_FAULT:
            level, reasons = STOP, ['fault_mode']
        if s.expect_armed and s.mode in (MODE_DISARMED, MODE_BOOT):
            level = STOP
            reasons.append('disarmed')
        for f in s.active_faults:
            if f in STOP_FAULTS and not (f == 'CLIFF' and s.cliff_override):
                level = max(level, STOP)
                reasons.append(f.lower())
        if level >= STOP:
            return SafetyDecision(level, reasons, 0.0)

        # people / proximity zone
        hold_now = False
        person_fresh = s.person_age <= p.person_timeout
        if person_fresh and s.person_distance < p.person_hold:
            hold_now = True
            reasons.append('person_close')
        elif person_fresh and s.person_distance < p.person_slow:
            level = max(level, SLOW)
            reasons.append('person_near')
        elif not person_fresh and p.require_person_detector:
            level = max(level, SLOW)
            reasons.append('person_detector_stale')
        # Lidar corridor ahead of the bumper: HOLD / SLOW for anything (a person is the reason; a box is treated the same)
        if not s.manipulating and s.corridor_distance < p.corridor_hold and s.near_shelf:
            level = max(level, SLOW)
            reasons.append('lidar_corridor_close_at_shelf')
        elif not s.manipulating and s.corridor_distance < p.corridor_hold:
            hold_now = True
            reasons.append('lidar_corridor_close')
        elif not s.manipulating and s.corridor_distance < p.corridor_slow:
            level = max(level, SLOW)
            reasons.append('lidar_corridor_near')
        # The 185 mm scan plane cannot see a hand in the arm sweep, so the lidar is a base-motion-only condition (the
        # parked robot always has the shelf inside 0.6 m).
        if not s.manipulating and s.scan_min_range < p.scan_slow:
            level = max(level, SLOW)
            reasons.append('obstacle_near')
        for f in s.active_faults:
            if f in SLOW_FAULTS or f == 'CLIFF':   # CLIFF reaching here means the override is on
                level = max(level, SLOW)
                reasons.append(f.lower())

        if hold_now:
            self._hold_until = s.now + p.hold_clear_s
            self._hold_reason = reasons[0] if reasons else 'hold'
        if s.now < self._hold_until:
            if not hold_now:
                reasons.append('hold_clearing')
            return SafetyDecision(HOLD, reasons or [self._hold_reason], 0.0)
        frac = p.slow_fraction if level == SLOW else 1.0
        return SafetyDecision(level, reasons, frac)

    def reset(self):
        self._hold_until = -math.inf


def corridor_distance(ranges, angle_min, angle_increment, laser_xy=(0.234, 0.0), laser_yaw=0.0, front_x=0.245,
                      half_width=0.25, range_min=0.05, range_max=12.0):
    """Nearest lidar return inside the drive corridor ahead of the robot, as a distance from the front bumper (m).

    ranges in the laser frame (NaN / inf / out-of-range ignored: the blind sector is NaN after scan_mask).
    Corridor in base_footprint: x > front_x and |y| <= half_width. Returns inf when the corridor is clear."""
    best = math.inf
    lx, ly = laser_xy
    a = angle_min + laser_yaw
    for r in ranges:
        if r is not None and math.isfinite(r) and range_min <= r <= range_max:
            x = lx + r * math.cos(a)
            y = ly + r * math.sin(a)
            if x > front_x and abs(y) <= half_width and x - front_x < best:
                best = x - front_x
        a += angle_increment
    return best

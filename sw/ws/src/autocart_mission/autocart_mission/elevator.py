"""Elevator crossing behaviour: the RECIPE of sim/reports/elevator.md rev B (CR-E1). Pure Python (no ROS).

Not a plain Nav2 goal (its yaw/xy tolerances can leave the robot dead square or eat the door clearance). From the
staging pose (0.85 m out on the entry line, facing the door; Nav2 brings it there):

  enter: spin on IMU yaw to door_yaw + skew_in (-10 deg, nose toward the arm side, +-3 deg), drive with heading hold at
         0.30 m/s (never stop on the sill) until the robot centre is turn_point (0.56 m) past the landing edge, turn
         180 deg in place.
  exit:  from the turn point facing out: spin to door_yaw + skew_out (+10 deg), drive to exit_goal (0.45 m) past the
         landing edge.
  progress check: < progress_dist (3 cm) in progress_window_s (1.4 s) -> stop, back off backoff_dist (0.55 m) at
         backoff_speed (0.15 m/s) - the ONE scripted reverse (CR-E8) -, re-skew, retry (max_retries = 2).
  preconditions: arm retracted, elbow stowed, gripper empty, battery >= battery_min_mV (CR-E4). A person holds the door.
  safety: stop / fault (incl. battery unplugged) / link loss -> stop and fail; something in the lidar corridor closer than hold_dist (0.25 m
         inside the cab: its back wall is ahead) -> stop and wait (a person), then continue the same leg.

The robot object provides: now(), sleep(dt), base_pose() -> (x, y, yaw) on odom (IMU yaw), cmd_vel(v, w),
joint_positions(), holding(), battery_mV(), corridor_distance(), safety_stop() -> '' or a reason.
"""
import math
from dataclasses import dataclass

from . import robot_api as R


@dataclass
class ElevatorParams:
    staging_dist: float = 0.85
    staging_side_offset: float = 0.10
    lateral_tol: float = 0.05
    skew_in_deg: float = -10.0
    skew_out_deg: float = 10.0
    skew_tol_deg: float = 3.0
    speed: float = 0.30
    turn_point: float = 0.56
    exit_goal: float = 0.45
    progress_dist: float = 0.03
    progress_window_s: float = 1.4
    backoff_dist: float = 0.55
    backoff_speed: float = 0.15
    max_retries: float = 2.0          # float: ROS params from sw/constants.yaml are doubles
    battery_min_mV: float = 12000.0
    hold_dist: float = 0.25
    # controller (not in the recipe)
    yaw_gain: float = 2.0             # rad/s per rad of heading error while driving
    spin_speed: float = 0.8           # rad/s max in-place turn
    spin_timeout_s: float = 8.0
    leg_timeout_s: float = 30.0
    hold_timeout_s: float = 60.0
    dt: float = 0.05
    arm_eps: float = 0.005
    elbow_stowed: float = 3.14159
    elbow_tol: float = 0.05

    @classmethod
    def from_dict(cls, d):
        p = cls()
        for k, v in (d or {}).items():
            if hasattr(p, k):
                setattr(p, k, type(getattr(p, k))(v))
        return p


@dataclass
class CrossingResult:
    ok: bool
    reason: str = ''
    retries: int = 0
    progress: float = 0.0             # m along the door normal on the last attempt
    holds: int = 0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ElevatorCrossing:
    def __init__(self, robot, params: ElevatorParams = None, log=None):
        self.r = robot
        self.p = params or ElevatorParams()
        self.log = log or (lambda level, msg: None)
        self.holds = 0

    # ------------------------------------------------------------------ public
    def run(self, leg, door_yaw):
        """leg 'enter' (from the staging pose, facing the door) or 'exit' (from the turn point, facing out).
        door_yaw: the sill-normal heading for this leg (direction of travel through the door). Blocking."""
        p = self.p
        if leg not in ('enter', 'exit'):
            return CrossingResult(False, 'bad leg %r' % leg)
        why = self._preconditions()
        if why:
            return CrossingResult(False, why)
        skew = math.radians(p.skew_in_deg if leg == 'enter' else p.skew_out_deg)
        heading = wrap(door_yaw + skew)
        dist = (p.staging_dist + p.turn_point) if leg == 'enter' else (p.turn_point + p.exit_goal)
        x0, y0, _ = self.r.base_pose()
        nx, ny = math.cos(door_yaw), math.sin(door_yaw)
        retries = 0
        progress = 0.0
        self.holds = 0
        while True:
            err = self._spin_to(heading)
            if err:
                return CrossingResult(False, err, retries, progress, self.holds)
            ok, why, progress = self._drive(heading, (x0, y0, nx, ny), dist)
            if ok:
                break
            if why != 'stuck':
                return CrossingResult(False, why, retries, progress, self.holds)
            if retries >= int(p.max_retries):
                return CrossingResult(False, 'stuck after %d retries (progress %.2f of %.2f m)'
                                      % (retries, progress, dist), retries, progress, self.holds)
            retries += 1
            self.log('warn', 'elevator %s: no progress at %.2f m, back off %.2f m and retry %d/%d'
                     % (leg, progress, p.backoff_dist, retries, int(p.max_retries)))
            err = self._backoff(heading)
            if err:
                return CrossingResult(False, err, retries, progress, self.holds)
        if leg == 'enter':
            err = self._spin_to(wrap(door_yaw + math.pi))       # turn 180 deg in place at the turn point
            if err:
                return CrossingResult(False, 'turn in the cab: ' + err, retries, progress, self.holds)
        self.log('info', 'elevator %s done (%d retries)' % (leg, retries))
        return CrossingResult(True, '', retries, progress, self.holds)

    # ------------------------------------------------------------------ pieces
    def _preconditions(self):
        p, q = self.p, self.r.joint_positions()
        if q.get(R.ARM, 0.0) > p.arm_eps:
            return 'arm not retracted'
        if abs(q.get(R.ELBOW, p.elbow_stowed) - p.elbow_stowed) > p.elbow_tol:
            return 'elbow not stowed'
        if self.r.holding():
            return 'item in the gripper'
        mv = self.r.battery_mV()
        if mv is not None and mv < p.battery_min_mV:
            return 'battery %.2f V < %.2f V: elevator leg refused (CR-E4)' % (mv / 1000.0, p.battery_min_mV / 1000.0)
        stop = self.r.safety_stop()
        if stop:
            return 'safety: ' + stop
        return ''

    def _stop(self):
        self.r.cmd_vel(0.0, 0.0)

    def _wait_clear(self):
        """Something closer than hold_dist ahead: stop and wait (a person in the door). Returns '' or a failure."""
        p = self.p
        t0 = self.r.now()
        self.holds += 1
        self._stop()
        self.log('warn', 'elevator: lidar corridor %.2f m < %.2f m: holding' % (self.r.corridor_distance(), p.hold_dist))
        while self.r.corridor_distance() < p.hold_dist:
            stop = self.r.safety_stop()
            if stop:
                return 'safety: ' + stop
            if self.r.now() - t0 > p.hold_timeout_s:
                return 'held for %.0f s' % p.hold_timeout_s
            self.r.sleep(p.dt)
        return ''

    def _spin_to(self, target):
        p = self.p
        tol = math.radians(p.skew_tol_deg) * 0.5
        t0 = self.r.now()
        while True:
            stop = self.r.safety_stop()
            if stop:
                self._stop()
                return 'safety: ' + stop
            _, _, yaw = self.r.base_pose()
            e = wrap(target - yaw)
            if abs(e) <= tol:
                self._stop()
                return ''
            if self.r.now() - t0 > p.spin_timeout_s:
                self._stop()
                return 'spin timeout (error %.1f deg)' % math.degrees(e)
            w = max(-p.spin_speed, min(p.spin_speed, 2.0 * e))
            if abs(w) < 0.15:
                w = math.copysign(0.15, e)
            self.r.cmd_vel(0.0, w)
            self.r.sleep(p.dt)

    def _drive(self, heading, frame, dist):
        """Heading-hold drive until `dist` along the door normal. -> (ok, reason, progress)."""
        p = self.p
        x0, y0, nx, ny = frame
        t0 = self.r.now()
        win_t, win_s = t0, None
        s = 0.0
        while True:
            stop = self.r.safety_stop()
            if stop:
                self._stop()
                return False, 'safety: ' + stop, s
            if self.r.corridor_distance() < p.hold_dist:
                why = self._wait_clear()
                if why:
                    return False, why, s
                win_t, win_s = self.r.now(), None
            x, y, yaw = self.r.base_pose()
            s = (x - x0) * nx + (y - y0) * ny
            if s >= dist:
                self._stop()
                return True, '', s
            now = self.r.now()
            if win_s is None:
                win_t, win_s = now, s
            elif now - win_t >= p.progress_window_s:
                if s - win_s < p.progress_dist:
                    self._stop()
                    return False, 'stuck', s
                win_t, win_s = now, s
            if now - t0 > p.leg_timeout_s:
                self._stop()
                return False, 'leg timeout at %.2f m' % s, s
            w = max(-1.0, min(1.0, p.yaw_gain * wrap(heading - yaw)))
            self.r.cmd_vel(p.speed, w)
            self.r.sleep(p.dt)

    def _backoff(self, heading):
        p = self.p
        x0, y0, _ = self.r.base_pose()
        t0 = self.r.now()
        while True:
            stop = self.r.safety_stop()
            if stop:
                self._stop()
                return 'safety: ' + stop
            x, y, yaw = self.r.base_pose()
            if math.hypot(x - x0, y - y0) >= p.backoff_dist:
                self._stop()
                return ''
            if self.r.now() - t0 > p.backoff_dist / p.backoff_speed * 2.5:
                self._stop()
                return 'back-off timeout'
            self.r.cmd_vel(-p.backoff_speed, max(-1.0, min(1.0, p.yaw_gain * wrap(heading - yaw))))
            self.r.sleep(p.dt)

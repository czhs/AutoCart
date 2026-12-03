"""A small fake world for the mission state machine: fake clock, joints that move, tags, a ToF, a gripper with
SER0044-style feedback, an e-stop, faults and people. Scripted events run on the fake clock or on call counts."""
import math

from autocart_mission import robot_api as R
from autocart_mission.safety import (MODE_ARMED, MODE_DISARMED, MODE_ESTOP, MODE_FAULT, MODE_HOMING,
                                     SafetyInputs)

FAULT_NAMES = ('CLIFF', 'UNEXPECTED_SWITCH', 'DRIVE_STALL')


class MockRobot(R.RobotInterface):
    def __init__(self, tags=None, items=None, armed=True, homed=True):
        self.t = 0.0
        self.q = {R.LIFT: 0.30, R.ARM: 0.0, R.PAN: 0.0, R.GRIP: 0.074, R.ELBOW: math.pi}
        self.swing_lift_min = 0.45        # firmware ELBOW_SWING_LIFT_MIN
        self.tcp_drop = 0.0               # = ArmGeometry().tcp_drop in these tests
        self.mode_ = MODE_ARMED if armed else MODE_DISARMED
        self.homed = set(R.MANIP_JOINTS) if homed else set()
        self.estop = False
        self.faults = set()
        self.link_ok = True
        self.cliff_override = False
        self.person_distance = math.inf
        self.scan_min = math.inf
        self.corridor = math.inf          # lidar corridor distance ahead of the bumper (m)
        self.location = 'home'
        self.base_x = 0.0                 # x offset of the base from the parked pose (nudges)
        self.tags = tags or {}            # tag_id -> (x, y, z) in base_footprint when parked at its shelf
        self.items = items or {}          # tag_id -> dict(width, outcomes=[True, False, ...]) per grip attempt
        self.tag_shelf = {}               # tag_id -> shelf pose key
        self.visible_pans = {}            # tag_id -> (lo, hi) pan window in which the tag is detected
        self.held = None
        self.attempts = {}
        self.calls = []                   # (name, args, snapshot of q, location)
        self.timeline = []                # (t, fn) run once when the clock passes t
        self.hooks = {}                   # (name, nth call) -> fn returning an override MotionResult or None
        self.counts = {}
        self.nav_fail = []                # codes to return for successive navigate calls
        self.speed_fractions = []
        self.tof_enabled = True
        self.tof_lateral_cols = (3, 4)
        self.target_tag = None
        self.violations = []
        self.pad_gap = 0.0                # gap the servo reports when it closes on nothing (finger pads)
        self.hw_limits = {}
        self.nudge_dyaw = 0.0             # heading change reported by every nudge
        self.on_nudge = None              # fn(robot, dx) called after each nudge
        self.cam_half_fov = 0.45          # rad, head camera half FoV (used when visible_pans has no entry)
        self.tof_extra = None             # fn(img) -> img, e.g. a shelf board in the bottom rows

    # ---------------- time
    def now(self):
        return self.t

    def sleep(self, dt):
        self._advance(dt)

    def _advance(self, dt):
        end = self.t + dt
        while True:
            due = [ev for ev in self.timeline if ev[0] <= end]
            if not due:
                break
            ev = min(due, key=lambda e: e[0])
            self.timeline.remove(ev)
            self.t = max(self.t, ev[0])
            ev[1](self)
        self.t = end

    def at(self, t, fn):
        self.timeline.append((t, fn))

    def _hook(self, name):
        n = self.counts.get(name, 0) + 1
        self.counts[name] = n
        fn = self.hooks.get((name, n))
        return fn(self) if fn else None

    def _record(self, name, args):
        self.calls.append((name, args, dict(self.q), self.location))

    # ---------------- events
    def press_estop(self):
        self.estop = True
        self.mode_ = MODE_ESTOP
        self.homed -= {R.ARM, R.PAN}
        # elec rev C8: the lift driver is on the always-on bus and holds: a stationary lift stays homed (either screw)

    def release_estop(self):
        self.estop = False
        self.mode_ = MODE_DISARMED

    # ---------------- state
    def safety_inputs(self, manipulating, expect_armed):
        return SafetyInputs(now=self.t, status_age=0.0, link_ok=self.link_ok, estop=self.estop, mode=self.mode_,
                            active_faults=tuple(sorted(self.faults)), person_distance=self.person_distance,
                            person_age=0.0 if math.isfinite(self.person_distance) else math.inf,
                            scan_min_range=self.scan_min, manipulating=manipulating, expect_armed=expect_armed,
                            cliff_override=self.cliff_override, corridor_distance=self.corridor)

    def joint_positions(self):
        return dict(self.q)

    def homed_joints(self):
        return set(self.homed)

    def mode(self):
        return self.mode_

    def set_motors_armed(self, on):
        self._record('arm', on)
        if self.estop:
            return False, 'e-stopped'
        self.mode_ = MODE_ARMED if on else MODE_DISARMED
        return True, ''

    def clear_fault(self):
        self._record('clear_fault', None)
        if self.mode_ == MODE_FAULT:
            self.mode_ = MODE_DISARMED
        return True, ''

    def start_homing(self):
        self._record('home', None)
        if self.mode_ != MODE_ARMED:
            return False, 'not armed'
        self.mode_ = MODE_HOMING

        def bits(r):                      # like the bridge: homed bits one STATE before the mode flips
            r.homed = set(R.MANIP_JOINTS)
        self.at(self.t + 7.9, bits)

        def done(r):
            r.mode_ = MODE_ARMED
            r.homed = set(R.MANIP_JOINTS)
            r.faults.discard('UNEXPECTED_SWITCH')
            r.q[R.ARM] = 0.0
        self.at(self.t + 8.0, done)
        return True, 'accepted'

    def set_cliff_override(self, on):
        self._record('cliff_override', on)
        self.cliff_override = on
        if on:
            def lapse(r):
                r.cliff_override = False
            self.at(self.t + 5.0, lapse)
        return True, ''

    def set_speed_fraction(self, f):
        self.speed_fractions.append(f)

    def hardware_limits(self):
        return dict(self.hw_limits)

    # ---------------- motion
    def _blocked(self):
        return self.estop or self.mode_ not in (MODE_ARMED,) or not self.link_ok

    def move_joints(self, targets, timeout, interrupt, speed_fraction=1.0):
        self._record('move', dict(targets))
        self.speeds = getattr(self, 'speeds', []) + [speed_fraction]
        o = self._hook('move')
        if o is not None:
            return o
        if interrupt.is_set():
            return R.MotionResult(R.INTERRUPTED, 'interrupt')
        if self._blocked():
            if not self.estop and self.mode_ == MODE_HOMING:
                self.violations.append('move while HOMING')
            return R.MotionResult(R.ESTOP if self.estop else R.FAILED, 'not armed')
        # invariants the mission must respect
        elbow_out = abs(self.q[R.ELBOW] - math.pi) > 0.05
        if R.LIFT in targets and self.q[R.ARM] > 0.005 and elbow_out and \
                abs(targets[R.LIFT] - self.q[R.LIFT]) > 0.031:
            self.violations.append('big lift move with arm out: %r at %r' % (targets, self.q))
        if R.ELBOW in targets and abs(targets[R.ELBOW] - self.q[R.ELBOW]) > 1e-3:
            # firmware R-E4 + e2e CR (d): the flip would be REFUSED -> the goal times out
            if self.q[R.ARM] > 0.05 or self.q[R.LIFT] < self.swing_lift_min - 0.002 or len(targets) > 1:
                self.violations.append('elbow move refused by firmware: %r at %r' % (targets, self.q))
                self._advance(timeout)
                return R.MotionResult(R.TIMEOUT, 'elbow refused')
        if R.LIFT in targets and elbow_out and targets[R.LIFT] < self.swing_lift_min - 0.05 - 1e-6:
            self.violations.append('gripper lowered into the basket with the elbow out: %r at %r' % (targets, self.q))
        if R.ARM in targets and targets[R.ARM] > 0.005 and self.location == 'moving':
            self.violations.append('arm out while driving')
        dur = 0.5
        for j, v in targets.items():
            vmax = {R.LIFT: 0.012, R.ARM: 0.05, R.PAN: 1.57, R.GRIP: 0.15, R.ELBOW: 2.0}[j] * max(speed_fraction, 0.05)
            dur = max(dur, abs(v - self.q[j]) / vmax)
        self._advance(dur)
        if interrupt.is_set() or self._blocked():
            return R.MotionResult(R.ESTOP if self.estop else R.INTERRUPTED, 'stopped')
        code = R.OK
        for j, v in targets.items():
            if j == R.GRIP and v < 0.01 and v < self.q[R.GRIP]:
                code = self._close()
            else:
                self.q[j] = v
            if j == R.GRIP and v >= 0.06 and self.held is not None:
                self.held = None              # released
        return R.MotionResult(code, '', dict(self.q))

    def _close(self):
        tag = self.target_tag
        item = self.items.get(tag)
        if item is None or self.location != self.tag_shelf.get(tag):
            self.q[R.GRIP] = self.pad_gap
            return R.OK
        n = self.attempts.get(tag, 0)
        self.attempts[tag] = n + 1
        outcomes = item.get('outcomes', [True])
        success = outcomes[n] if n < len(outcomes) else outcomes[-1]
        # the TCP must be inside the item (reach within 3 cm of the grasp reach)
        tx, ty, tz = self.tags[tag]
        want_reach = (-0.260 - ty) + 0.02
        if success and abs(self.q[R.ARM] - want_reach) < 0.03 and abs(self.q[R.LIFT] - self.tcp_drop - tz) < 0.03 \
                and abs(self.q[R.ELBOW]) < 0.05:
            self.q[R.GRIP] = item['width']
            self.held = tag
            return R.CONTACT
        self.q[R.GRIP] = self.pad_gap
        return R.OK

    def navigate(self, pose, timeout, interrupt):
        self._record('navigate', (pose.x, pose.y))
        if self.q[R.ARM] > 0.005:
            self.violations.append('navigate with arm out')
        if abs(self.q[R.ELBOW] - math.pi) > 0.05 or self.held is not None:
            self.violations.append('navigate refused by firmware: elbow %.2f held %r' % (self.q[R.ELBOW], self.held))
        o = self._hook('navigate')
        if o is not None:
            return o
        if self.nav_fail:
            code = self.nav_fail.pop(0)
            if code is not None:
                self._advance(5.0)
                return R.MotionResult(code, 'scripted')
        if self._blocked():
            return R.MotionResult(R.FAILED, 'not armed')
        self.location = 'moving'
        self._advance(10.0)
        if interrupt.is_set() or self._blocked():
            return R.MotionResult(R.INTERRUPTED, 'stopped')
        self.location = (pose.x, pose.y)
        self.base_x = 0.0
        return R.MotionResult(R.OK)

    def nudge_base(self, dx, timeout, interrupt):
        self._record('nudge', dx)
        if self.q[R.ARM] > 0.005:
            self.violations.append('nudge with arm out')
        if abs(self.q[R.ELBOW] - math.pi) > 0.05 or self.held is not None:
            self.violations.append('nudge refused by firmware: elbow %.2f held %r' % (self.q[R.ELBOW], self.held))
        self._advance(1.0 + abs(dx) / 0.03)
        self.base_x += dx
        if self.on_nudge:
            self.on_nudge(self, dx)
        return R.MotionResult(R.OK, '', {'dx': dx, 'dyaw': self.nudge_dyaw})

    # ---------------- perception
    def find_tag(self, tag_id, timeout):
        self._record('find_tag', tag_id)
        self._advance(0.3)
        if tag_id not in self.tags or self.location != self.tag_shelf.get(tag_id):
            self._advance(timeout)
            return None
        x, y, z = self.tags[tag_id]
        if tag_id in self.visible_pans:
            lo, hi = self.visible_pans[tag_id]
            visible = lo <= self.q[R.PAN] <= hi
        else:                             # camera on the mast (x = -0.110), pan 0 looks along -y, +pan toward +x
            b = math.atan2((x - self.base_x) - (-0.110), -y)
            visible = abs(b - self.q[R.PAN]) <= self.cam_half_fov
        if not visible:
            self._advance(timeout)
            return None
        if tag_id in self.items:
            self.target_tag = tag_id
        return (x - self.base_x, y, z)

    def read_tof(self, timeout):
        self._record('read_tof', None)
        if not self.tof_enabled or self.target_tag is None:
            return None
        tx, ty, tz = self.tags[self.target_tag]
        surface_reach = -0.260 - ty                 # reach at which the TCP touches the front face
        dist = surface_reach - self.q[R.ARM] + 0.040
        img = [[float('nan')] * 8 for _ in range(8)]
        c0, c1 = self.tof_lateral_cols
        for r in range(3, 5):
            for c in range(c0, c1 + 1):
                img[r][c] = dist
        return self.tof_extra(img) if self.tof_extra else img

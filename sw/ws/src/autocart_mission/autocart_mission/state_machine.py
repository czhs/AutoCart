"""AutoCart order state machine. Pure Python: talks to the robot only through robot_api.RobotInterface.

Mission states:   IDLE -> PREFLIGHT -> PICKING (per item, per phase) -> RETURNING -> IDLE
                  any active state -> PAUSED -> (recover) -> back where it was;  CANCELLED / ABORTED -> IDLE
Item phases:      NAVIGATE -> LOOK -> LIFT -> REACH -> ALIGN -> GRIP -> VERIFY -> RETRACT -> LOWER -> DROP
ELBOW (PROTO 1.2): stowed (pi, forearm back over the basket) for every drive / nudge / LOOK; swung out (0) in LIFT with
the arm retracted and the lift at/above elbow_swing_lift_min (gripper clear of the basket pile); LOWER brings the lift to
the swing height and stows it; DROP extends the arm to the next spread drop point over the basket, lowers, releases.

Design rules (robustness over cleverness):
  * One blocking step at a time, each with a timeout. No concurrency inside the mission.
  * Every phase is idempotent and starts by checking safety. A people HOLD (person < 0.6 m) does NOT restart anything:
    the mission waits in place and re-issues the same absolute joint / Nav2 target once the zone is clear. Only a
    STOP/ESTOP (or a HOLD during a relative base nudge) restarts the item from a SAFE point: before a verified grip ->
    open, retract, re-LOOK; after a verified grip -> retract (gripper stays shut) and carry on; driving -> re-send.
  * SLOW (person < 1.5 m) limits only the BASE (Nav2 /speed_limit, nudges). Joint speeds are never scaled.
  * step_mode: the operator's Resume gates every phase (first hardware bring-up).
  * Geometric guards in one place (_move): the base never drives with the arm out, the elbow out or an item in the
    gripper; the lift never makes a big move with the TCP outside the footprint (arm out AND elbow out) and never goes
    below the swing height with the elbow out; every target is inside the joint limits. A violated guard is a bug ->
    skip the item, never move. The firmware enforces the same elbow / base rules (R-E4, R-E5) independently.
  * A failed item is skipped with a reason, the order continues, and the robot always tries to go home at the end.
"""
import threading
import time
from dataclasses import dataclass, field

from . import robot_api as R
import csv
import math
import os

from .geometry import (ArmGeometry, GraspPlan, PlanError, TofParams, check_grip, clamp, plan_grasp,
                       reach_from_tof, shelf_yaw, tof_background_mask, tof_target, within)
from .order import ItemResult, Order
from .safety import (CLEAR, ESTOP, HOLD, MODE_ARMED, MODE_BOOT, MODE_DISARMED, MODE_FAULT, MODE_LINK_LOST, SLOW,
                     STOP, SafetyDecision, SafetyMonitor)

IDLE, PREFLIGHT, PICKING, PAUSED, RETURNING = 'IDLE', 'PREFLIGHT', 'PICKING', 'PAUSED', 'RETURNING'
NAVIGATE, LOOK, LIFT, REACH, ALIGN, GRIP, VERIFY, RETRACT, LOWER, DROP = (
    'NAVIGATE', 'LOOK', 'LIFT', 'REACH', 'ALIGN', 'GRIP', 'VERIFY', 'RETRACT', 'LOWER', 'DROP')
PHASES = (NAVIGATE, LOOK, LIFT, REACH, ALIGN, GRIP, VERIFY, RETRACT, LOWER, DROP)
MANIP_PHASES = (LIFT, REACH, ALIGN, GRIP, VERIFY, RETRACT, LOWER, DROP)


@dataclass
class MissionParams:
    # poses
    travel_pan: float = 1.5708          # head looks forward while driving (pan 0 = robot's right / shelf side)
    travel_lift_max: float = 0.60       # never drive with the arm higher than this
    travel_lift: float = 0.35           # where the lift goes if it is above travel_lift_max before a drive
    drop_lift: float = 0.35             # arm height for releasing into the basket (basket top z = 0.20)
    arm_eps: float = 0.005              # arm counts as retracted below this
    max_lift_with_arm_out: float = 0.03  # largest lift move allowed with the arm extended (ToF dz, lift-off)
    liftoff: float = 0.010              # raise this much after closing, then re-check the grip (slip test)
    # grasp
    insert: float = 0.02                # TCP this far past the item front face
    pregrasp_back: float = 0.10         # pre-grasp: item face ~120 mm from the gripper ToF (its central 4x4 zones)
    open_margin: float = 0.02           # only for items/slots marked `tight`; otherwise the gripper opens fully
    max_base_dx: float = 0.30
    base_tol: float = 0.010             # nudge the base when the item is further than this from the TCP along x
    max_base_nudges: int = 3            # incl. one coarse nudge when the tag is only seen off-centre
    plan_pan: float = 0.0               # the ONLY pan at which a tag is measured for planning (calibrated pose)
    tag_correction: tuple = (0.0, 0.0, 0.0)   # camera->base calibration at plan_pan, added to every planning tag
    yaw_tol: float = 0.07               # rad, base vs shelf line from the two lip tags; above -> re-approach once
    max_reapproach: int = 1
    nudge_preload: float = 0.06         # nudges only finish FORWARD: a -dx nudge backs up dx - preload, then + preload
    max_nudge_dyaw: float = 0.03        # rad of heading change during a nudge -> re-LOOK
    tof_lat_tol: float = 0.015
    max_tof_nudges: int = 1
    tof_tag_agree: float = 0.03         # use the ToF reach only if it agrees with the tag to within this
    tof_behind_tcp: float = 0.040
    tof_align: bool = False             # the gripper ToF was REMOVED (CAMERAS decision): ALIGN uses the head-camera tag
                                        # estimate only (no wait, no topic). True = legacy ToF path (tests / a refit)
    max_grip_attempts: int = 2          # = retry once
    min_hold_gap: float = 0.004         # used only if the preflight empty-close calibration did not run
    hold_gap_margin: float = 0.003      # holding = gap > empty-close gap + this
    calibrate_gripper: bool = True      # preflight: close the empty gripper once, then capture a ToF background
    width_tol: float = 0.015
    # timeouts / retries
    nav_timeout: float = 120.0
    max_nav_attempts: int = 2
    nudge_timeout: float = 15.0
    look_settle: float = 0.4
    look_timeout: float = 2.0
    tof_timeout: float = 1.0
    homing_timeout: float = 120.0
    grip_timeout: float = 4.0
    drop_settle: float = 0.6
    pause_timeout: float = 900.0        # paused longer than this -> abort the order
    max_interruptions_per_item: int = 6
    move_margin: float = 3.0            # s added to every computed joint-move timeout
    move_timeout_factor: float = 1.5    # joint timeout = distance / vmax x factor + margin
    lift_timeout_factor: float = 2.5    # lift: speed not yet measured on the loaded lead screw (TR8x8 default)
    item_timeout: float = 420.0         # one item may not take longer than this
    link_wait: float = 10.0             # preflight waits this long for the bridge link
    auto_arm: bool = True               # the order submit counts as the operator's go: ARM if disarmed
    step_mode: bool = False             # bring-up: wait for the operator's Resume before every phase
    group_by_shelf: bool = True         # run items shelf by shelf (first-appearance order); no re-drive on one shelf
    pick_log_csv: str = ''              # append one row per grip attempt (tag xyz, ToF, reach, gap) for tuning
    speed_limit_period: float = 1.0     # re-publish the Nav2 speed limit this often (a restarted controller forgets)
    # timeout basis only (the firmware sets the real speed); min(config, hardware) at preflight
    vmax: dict = field(default_factory=lambda: {R.LIFT: 0.012, R.ARM: 0.050, R.PAN: 1.57, R.GRIP: 0.15,
                                                R.ELBOW: 2.618})
    # elbow (sw/constants.yaml)
    elbow: bool = True                  # False: a robot without the elbow (PROTO 1.1 behaviour)
    elbow_stowed: float = 3.14159
    elbow_out: float = 0.0
    elbow_tol: float = 0.05
    elbow_swing_lift_min: float = 0.45  # lift_joint at/above which the elbow swings (gripper clear of the pile)
    elbow_lower_after_swing: float = 0.05   # a grasp lift up to this far below the swing height: swing, then lower
    drop_reaches: tuple = (0.09, 0.165, 0.24)   # arm_joint at elbow pi: spread drop points over the basket


class Interrupted(Exception):
    def __init__(self, decision):
        super().__init__(','.join(decision.reasons) or decision.name)
        self.decision = decision


class SkipItem(Exception):
    def __init__(self, reason, detail=''):
        super().__init__('%s: %s' % (reason, detail))
        self.reason, self.detail = reason, detail


class Cancelled(Exception):
    pass


class Abort(Exception):
    pass


class _Goto(Exception):
    def __init__(self, phase):
        super().__init__(phase)
        self.phase = phase


class Busy(Exception):
    pass


@dataclass
class _ItemCtx:
    phase: str = NAVIGATE
    plan: GraspPlan = None
    final_reach: float = None
    holding: bool = False
    nav_attempts: int = 0
    base_nudges: int = 0
    tof_nudges: int = 0
    grip_attempts: int = 0
    started: float = 0.0
    item_width: float = None
    reapproaches: int = 0
    tag: tuple = None                   # planning tag measurement (after correction)
    tof: object = None                  # last TofTarget
    yaw: float = None


class MissionStateMachine:
    def __init__(self, robot: R.RobotInterface, shelf_map, geometry: ArmGeometry = None,
                 params: MissionParams = None, safety: SafetyMonitor = None, tof_params: TofParams = None, log=None):
        self.robot = robot
        self.shelves = shelf_map
        self.geo = geometry or ArmGeometry()
        self.p = params or MissionParams()
        self.safety = safety or SafetyMonitor()
        self.tofp = tof_params or TofParams()
        self._log_fn = log or (lambda level, msg: None)
        self.interrupt = threading.Event()       # set -> the running motion call cancels and returns INTERRUPTED
        self._cancel = threading.Event()
        self._resume = threading.Event()
        self._resume_cliff = False
        self._lock = threading.RLock()
        self._busy = False
        self._state = IDLE
        self._pause_reason = ''
        self._needs_operator = False
        self._operator_hint = ''                 # what the operator must do by hand (e.g. ARM refused: stow the elbow)
        self._phase = ''
        self._item_index = -1
        self._order_id = ''
        self._results = []
        self._events = []
        self._last_report = None
        self._decision = SafetyDecision(CLEAR)
        self._manipulating = False
        self._expect_armed = False
        self._ctx = None
        self._parked_at = None                   # shelf id the base is parked at (no re-drive for the same shelf)
        self._shelf_goal = None                  # park pose of the shelf being driven to (CR-MECH4 corridor SLOW)
        self._gap_empty = None                   # preflight empty-close gripper gap
        self._drops = 0                          # items released into the basket in this order (drop point index)
        self._tof_mask = frozenset()             # ToF zones that see the fingers
        self._last_speed_pub = -math.inf
        self._log_warned = False

    # ------------------------------------------------------------------ public API (thread-safe)
    def try_start(self, order: Order):
        """Reserve the machine for `order` (raises Busy). Then call run_order(order) from the worker thread."""
        with self._lock:
            if self._busy:
                raise Busy('busy with %s' % self._order_id)
            self._busy = True
            self._order_id = order.order_id
            self._results = [ItemResult(i, it.name, it.shelf_id, it.tag_id) for i, it in enumerate(order.items)]
            self._cancel.clear()
            self._resume.clear()

    def cancel(self):
        self._event('warn', 'cancel requested')
        self._cancel.set()
        self.interrupt.set()

    def resume(self, cliff_override=False):
        with self._lock:
            self._resume_cliff = bool(cliff_override)
        self._event('info', 'operator resume%s' % (' (cliff override)' if cliff_override else ''))
        self._resume.set()

    def on_safety_tick(self):
        """Call at 10-20 Hz from the node: re-evaluates safety, sets the Nav2 speed limit and interrupts motion on
        HOLD/STOP/ESTOP within one tick (the bridge/firmware already stopped the motors for STOP/ESTOP)."""
        d = self._evaluate()
        if self._state in (PICKING, RETURNING, PREFLIGHT) and d.level >= HOLD:
            self.interrupt.set()
        return d

    @property
    def busy(self):
        with self._lock:
            return self._busy

    def status(self):
        with self._lock:
            return dict(state=self._state, order_id=self._order_id, item_index=self._item_index, phase=self._phase,
                        pause_reason=self._pause_reason, needs_operator=self._needs_operator,
                        operator_hint=self._operator_hint,
                        safety=self._decision.name, safety_reasons=list(self._decision.reasons),
                        speed_fraction=self._decision.speed_fraction,
                        items=[r.to_dict() for r in self._results], events=list(self._events[-25:]),
                        last_report=self._last_report)

    # ------------------------------------------------------------------ main entry
    def run_order(self, order: Order):
        """Blocking. Executes the whole order and returns the report dict. try_start() is called if needed."""
        if not self.busy or self._order_id != order.order_id:
            self.try_start(order)
        self.interrupt.clear()
        self._drops = 0
        outcome, note = 'completed', ''
        try:
            self._set_state(PREFLIGHT)
            self._run_safe(self._preflight)
            self._set_state(PICKING)
            for i in self._item_sequence(order):
                self._run_item(i, order.items[i])
            self._set_state(RETURNING)
            self._return_home()
        except Cancelled:
            outcome, note = 'cancelled', self._cancel_and_go_home()
        except Abort as e:
            outcome, note = 'aborted', '%s; %s' % (e, self._wind_down('aborted'))
        except Exception as e:  # noqa: BLE001 - a bug must not leave the robot "busy" forever
            outcome, note = 'aborted', 'internal error: %r; %s' % (e, self._wind_down('internal error'))
        report = self._report(order, outcome, note)
        with self._lock:
            self._last_report = report
            self._busy = False
            self._state = IDLE
            self._phase = ''
            self._item_index = -1
            self._manipulating = False
        self._event('info', 'order %s %s: %d picked, %d skipped'
                    % (order.order_id, outcome, report['picked'], report['skipped']))
        return report

    def _item_sequence(self, order):
        """Shelf by shelf, in the order each shelf first appears (stable within a shelf): no re-drive per item."""
        seq = list(range(len(order.items)))
        if self.p.group_by_shelf:
            first = {}
            for i, it in enumerate(order.items):
                first.setdefault(it.shelf_id, i)
            seq.sort(key=lambda i: first[order.items[i].shelf_id])
        return seq

    # ------------------------------------------------------------------ helpers: state, events, safety
    def _event(self, level, msg):
        with self._lock:
            self._events.append(dict(t=round(self.robot.now(), 2), level=level, msg=msg))
            del self._events[:-200]
        self._log_fn(level, msg)

    def _set_state(self, state, reason=''):
        with self._lock:
            self._state = state
            if state != PAUSED:
                self._pause_reason, self._needs_operator = '', False
        self._event('info', 'state %s%s' % (state, (' (%s)' % reason) if reason else ''))

    def _set_phase(self, ctx, phase):
        ctx.phase = phase
        with self._lock:
            self._phase = phase
            self._manipulating = phase in MANIP_PHASES or phase == LOOK
        self._event('info', 'item %d: %s' % (self._item_index, phase))

    def _evaluate(self):
        with self._lock:
            manip, armed = self._manipulating, self._expect_armed
        si = self.robot.safety_inputs(manipulating=manip, expect_armed=armed)
        goal, r = self._shelf_goal, self.safety.p.shelf_slow_radius
        if goal is not None and r > 0:
            xy = self.robot.map_xy()
            si.near_shelf = xy is not None and math.hypot(xy[0] - goal.x, xy[1] - goal.y) < r
        d = self.safety.evaluate(si)
        now = self.robot.now()
        with self._lock:
            changed = d.level != self._decision.level
            self._decision = d
            publish = changed or now - self._last_speed_pub >= self.p.speed_limit_period
            if publish:
                self._last_speed_pub = now
        if publish:
            try:
                self.robot.set_speed_fraction(d.speed_fraction if d.level <= SLOW else 0.0)
            except Exception:  # noqa: BLE001
                pass
        if changed:
            self._event('warn' if d.level >= HOLD else 'info',
                        'safety %s %s' % (d.name, ','.join(d.reasons)))
        return d

    def _guard(self):
        """Phase entry check: cancellation, safety. A HOLD is waited out here; STOP/ESTOP raise Interrupted."""
        if self._cancel.is_set():
            raise Cancelled()
        d = self._evaluate()
        if d.level >= STOP:
            raise Interrupted(d)
        if d.level == HOLD:
            self._hold_in_place(d, 'phase %s' % self._phase)
        self.interrupt.clear()               # a tick's interrupt for a HOLD that has cleared again: nothing to undo
        return self._decision

    def _hold_in_place(self, d, what):
        """People HOLD: nothing restarts. Wait here until the zone has been clear for hold_clear_s; the caller then
        re-issues the same ABSOLUTE target. Escalation to STOP/ESTOP raises Interrupted (pause + safe restart)."""
        prev = self._state
        with self._lock:
            self._state = PAUSED
            self._pause_reason = ','.join(d.reasons) or d.name
            self._needs_operator = False
            if prev == PICKING and 0 <= self._item_index < len(self._results):
                self._results[self._item_index].holds += 1
        self._event('warn', 'HOLD in place (%s) during %s' % (self._pause_reason, what))
        t0 = self.robot.now()
        try:
            while True:
                if self._cancel.is_set():
                    raise Cancelled()
                if self.robot.now() - t0 > self.p.pause_timeout:
                    raise Abort('held for more than %.0f s (%s)' % (self.p.pause_timeout, self._pause_reason))
                d = self._evaluate()
                if d.level >= STOP:
                    raise Interrupted(d)
                if d.level < HOLD:
                    break
                self.robot.sleep(0.1)
        finally:
            with self._lock:
                self._state = prev if prev != PAUSED else PICKING
                self._pause_reason, self._needs_operator = '', False
        self.interrupt.clear()
        self._event('info', 'HOLD cleared: continuing %s' % what)

    def _step_gate(self, what):
        """step_mode: wait for the operator's Resume before `what` (bring-up on real hardware)."""
        if not self.p.step_mode:
            return
        prev = self._state
        self._resume.clear()
        with self._lock:
            self._state = PAUSED
            self._pause_reason = 'step mode: next %s' % what
            self._needs_operator = True
        self._event('info', 'step mode: press Resume for %s' % what)
        while not self._resume.is_set():
            if self._cancel.is_set():
                raise Cancelled()
            self.robot.sleep(0.1)
        self._resume.clear()
        with self._lock:
            self._state = prev
            self._pause_reason, self._needs_operator = '', False

    def _hold_gap(self):
        if self._gap_empty is not None:
            return self._gap_empty + self.p.hold_gap_margin
        return self.p.min_hold_gap

    def _check_grip(self, item_width, open_gap=None):
        return check_grip(self.robot.joint_positions().get(R.GRIP), item_width, self._hold_gap(), self.p.width_tol,
                          open_gap)

    # ------------------------------------------------------------------ guarded motion
    def _move(self, targets, timeout=None, tag=''):
        g, q = self.geo, self.robot.joint_positions()
        limits = {R.LIFT: (g.lift_min, g.lift_max), R.ARM: (g.arm_min, g.arm_max), R.PAN: (g.pan_min, g.pan_max),
                  R.GRIP: (g.grip_min, g.grip_max), R.ELBOW: (min(self.p.elbow_out, self.p.elbow_stowed),
                                                             max(self.p.elbow_out, self.p.elbow_stowed))}
        for j, v in targets.items():
            lo, hi = limits[j]
            if not within(v, lo, hi, 1e-6):
                raise SkipItem('joint_limit', '%s target %.3f outside %.3f..%.3f (%s)' % (j, v, lo, hi, tag))
        # "arm out" = TCP outside the footprint: arm extended with the elbow out. With the elbow stowed the TCP is over
        # the basket (inside the footprint) at any reach, so lowering onto a drop point is not an arm-out lift move.
        arm_out = q.get(R.ARM, 0.0) > self.p.arm_eps and not self._elbow_is_stowed(q)
        if R.LIFT in targets and R.ARM in targets:
            raise SkipItem('guard', 'lift and arm in one move (%s)' % tag)
        if R.ELBOW in targets and len(targets) > 1:
            raise SkipItem('guard', 'elbow with another joint in one move (%s)' % tag)
        dlift = targets[R.LIFT] - q.get(R.LIFT, 0.0) if R.LIFT in targets else 0.0
        if arm_out and abs(dlift) > self.p.max_lift_with_arm_out + 1e-6:
            raise SkipItem('guard', 'lift move %.3f m with the arm out (%s)' % (dlift, tag))
        if self.p.elbow and R.LIFT in targets and not self._elbow_is_stowed(q) and \
                targets[R.LIFT] < self.p.elbow_swing_lift_min - self.p.elbow_lower_after_swing - 1e-6:
            raise SkipItem('guard', 'lift to %.3f with the elbow out (gripper into the basket) (%s)'
                           % (targets[R.LIFT], tag))
        if R.ELBOW in targets and (q.get(R.ARM, 0.0) > self.p.arm_eps or
                                   q.get(R.LIFT, 0.0) < self.p.elbow_swing_lift_min - 2e-3):
            raise SkipItem('guard', 'elbow swing needs the arm retracted and lift >= %.3f (%s)'
                           % (self.p.elbow_swing_lift_min, tag))
        for n in range(100):
            to = timeout
            if to is None:
                q = self.robot.joint_positions()
                to = self.p.move_margin + max(
                    [abs(v - q.get(j, v)) / self.p.vmax.get(j, 1.0)
                     * (self.p.lift_timeout_factor if j == R.LIFT else self.p.move_timeout_factor)
                     for j, v in targets.items()] + [0.0])
            res = self.robot.move_joints(dict(targets), to, self.interrupt)
            if res.code == R.INTERRUPTED and not self._cancel.is_set():
                d = self._evaluate()
                if d.level < STOP:           # people HOLD (or a transient): wait, then the SAME absolute target
                    self._hold_in_place(d, tag)
                    continue
            return self._check_motion(res, tag)
        raise Interrupted(SafetyDecision(HOLD, ['repeated_hold']))

    def _check_motion(self, res, tag):
        if res.code == R.INTERRUPTED or res.code == R.ESTOP:
            if self._cancel.is_set():
                raise Cancelled()
            d = self._evaluate()
            self.interrupt.clear()
            raise Interrupted(d if d.level >= HOLD else SafetyDecision(STOP if res.code == R.ESTOP else HOLD,
                                                                       [res.code, res.message]))
        return res

    def _move_ok(self, targets, tag, timeout=None, skip_reason='motion_failed'):
        res = self._move(targets, timeout, tag)
        if not res.ok:
            d = self._evaluate()          # a goal aborted by a fault/e-stop is a safety event, not a bad item
            if d.level >= HOLD:
                self.interrupt.clear()
                raise Interrupted(d)
            raise SkipItem(skip_reason, '%s: %s %s' % (tag, res.code, res.message))
        return res

    def _pan_to(self, pan, tag):
        """Head pan, best effort (elec rev C10: own servo bus, head_driver). A failed pan (head bus down, supply fault,
        timeout) is logged and the mission goes on with the head where it is; a safety stop still interrupts."""
        res = self._move({R.PAN: pan}, tag=tag)
        if not res.ok:
            d = self._evaluate()
            if d.level >= HOLD:
                self.interrupt.clear()
                raise Interrupted(d)
            self._event('warn', 'head pan failed (%s): %s %s - continuing with the head where it is'
                        % (tag, res.code, res.message))
        return res.ok

    def _retract_arm(self, open_gripper=None):
        q = self.robot.joint_positions()
        if open_gripper is not None and q.get(R.GRIP, 0.0) < open_gripper - 0.004:
            self._move_ok({R.GRIP: open_gripper}, 'open before retract', self.p.grip_timeout)
        if q.get(R.ARM, 0.0) > self.p.arm_eps:
            self._move_ok({R.ARM: 0.0}, 'retract')

    # ------------------------------------------------------------------ elbow
    def _elbow_is_stowed(self, q=None):
        if not self.p.elbow:
            return True
        q = q if q is not None else self.robot.joint_positions()
        return abs(q.get(R.ELBOW, self.p.elbow_stowed) - self.p.elbow_stowed) <= self.p.elbow_tol

    def _set_elbow(self, angle, tag):
        """Swing the elbow: arm retracted first, lift raised to the swing height if below it (never lowered here)."""
        if not self.p.elbow:
            return
        q = self.robot.joint_positions()
        if abs(q.get(R.ELBOW, self.p.elbow_stowed) - angle) <= self.p.elbow_tol:
            return
        self._retract_arm()
        if self.robot.joint_positions().get(R.LIFT, 0.0) < self.p.elbow_swing_lift_min - 1e-3:
            self._move_ok({R.LIFT: self.p.elbow_swing_lift_min}, 'raise to the elbow swing height')
        self._move_ok({R.ELBOW: angle}, tag, timeout=self.p.move_margin + 3.0)

    def _travel_pose(self):
        """Arm in, elbow stowed, lift low enough, head looking forward. Required before every drive."""
        self._retract_arm()
        self._set_elbow(self.p.elbow_stowed, 'stow elbow for travel')
        q = self.robot.joint_positions()
        if q.get(R.LIFT, 0.0) > self.p.travel_lift_max:
            self._move_ok({R.LIFT: self.p.travel_lift}, 'lower for travel')
        pan = clamp(self.p.travel_pan, self.geo.pan_min, self.geo.pan_max)
        if abs(q.get(R.PAN, pan) - pan) > 0.05:
            self._pan_to(pan, 'head forward')

    def _drive(self, pose, tag):
        q = self.robot.joint_positions()
        if q.get(R.ARM, 0.0) > self.p.arm_eps or q.get(R.LIFT, 0.0) > self.p.travel_lift_max + 1e-6:
            raise SkipItem('guard', 'refusing to drive with the arm out or high (%s)' % tag)
        if not self._elbow_is_stowed(q):
            raise SkipItem('guard', 'refusing to drive with the elbow out (%s)' % tag)
        if self._ctx is not None and self._ctx.holding:
            raise SkipItem('guard', 'refusing to drive with an item in the gripper (%s)' % tag)
        for n in range(100):
            res = self.robot.navigate(pose, self.p.nav_timeout, self.interrupt)
            if res.code == R.INTERRUPTED and not self._cancel.is_set():
                d = self._evaluate()
                if d.level < STOP:           # people HOLD: wait, then re-send the same goal
                    self._hold_in_place(d, tag)
                    continue
            return self._check_motion(res, tag)
        raise Interrupted(SafetyDecision(HOLD, ['repeated_hold']))

    # ------------------------------------------------------------------ recovery
    def _run_safe(self, fn, *args):
        """Run fn; on an interruption pause, recover and run it again (fn must be idempotent)."""
        n = 0
        while True:
            try:
                return fn(*args)
            except Interrupted as e:
                n += 1
                if n > self.p.max_interruptions_per_item * 2:
                    raise Abort('too many interruptions in %s' % getattr(fn, '__name__', 'step'))
                self._pause_and_recover(e.decision)

    def _pause_and_recover(self, decision):
        """Wait until it is safe (and, for STOP/ESTOP, until the operator resumes), then re-arm/home as needed."""
        prev_state = self._state
        need_op = decision.level >= STOP
        need_rearm = decision.level == ESTOP or any(r in ('disarmed', 'fault_mode', 'estop') for r in decision.reasons)
        with self._lock:
            self._state = PAUSED
            self._pause_reason = ','.join(decision.reasons) or decision.name
            self._needs_operator = need_op
        self._event('warn', 'PAUSED (%s)%s' % (self._pause_reason, ' - waiting for operator resume' if need_op else ''))
        if need_op:
            self._resume.clear()
        t0 = self.robot.now()
        while True:
            if self._cancel.is_set():
                raise Cancelled()
            if self.robot.now() - t0 > self.p.pause_timeout:
                raise Abort('paused for more than %.0f s (%s)' % (self.p.pause_timeout, self._pause_reason))
            with self._lock:
                self._expect_armed = not need_rearm
            d = self._evaluate()
            if d.level >= STOP and not need_op:
                need_op = True                        # escalated while holding
                need_rearm = need_rearm or d.level == ESTOP or 'disarmed' in d.reasons or 'fault_mode' in d.reasons
                self._resume.clear()
                with self._lock:
                    self._needs_operator = True
                    self._pause_reason = ','.join(d.reasons)
                self._event('warn', 'PAUSED escalated to %s (%s)' % (d.name, self._pause_reason))
            if need_op:
                with self._lock:
                    self._pause_reason = ','.join(d.reasons) or self._pause_reason
                if d.level == ESTOP or 'link_lost' in d.reasons or not self._resume.is_set():
                    self.robot.sleep(0.1)
                    continue
                # operator said resume and the hard conditions are met: do the recovery actions
                self._resume.clear()
                if not self._operator_recovery(need_rearm):
                    continue
                with self._lock:
                    self._expect_armed = True
                d = self._evaluate()
                if d.level >= HOLD:
                    self._event('warn', 'still not safe after resume: %s' % ','.join(d.reasons))
                    if d.level < STOP:
                        need_op = False               # only a HOLD left: wait for it to clear by itself
                    continue
                break
            else:
                if d.level < HOLD:
                    break
                self.robot.sleep(0.1)
        with self._lock:
            self._expect_armed = True
        self.interrupt.clear()
        self.safety.reset()
        with self._lock:
            self._state = prev_state if prev_state != PAUSED else PICKING
            self._pause_reason, self._needs_operator, self._operator_hint = '', False, ''
        self._event('info', 'resumed')

    def _operator_recovery(self, need_rearm):
        """After an operator resume: clear fault, ARM, cliff override, re-home. Returns False to keep waiting."""
        r = self.robot
        with self._lock:
            cliff = self._resume_cliff
            self._resume_cliff = False
        mode = r.mode()
        if mode == MODE_FAULT:
            ok, msg = r.clear_fault()
            self._event('info' if ok else 'warn', 'clear_fault: %s %s' % (ok, msg))
            mode = r.mode()
        if mode in (MODE_DISARMED, MODE_BOOT, MODE_FAULT) or (need_rearm and mode != MODE_ARMED):
            ok, msg = r.set_motors_armed(True)
            self._event('info' if ok else 'warn', 'arm: %s %s' % (ok, msg))
            with self._lock:
                self._operator_hint = '' if ok else 'ARM refused: %s - then press Resume' % msg
            if not ok:
                return False
        if cliff:
            ok, msg = r.set_cliff_override(True)
            self._event('info' if ok else 'warn', 'cliff override: %s %s' % (ok, msg))
        return self._home_if_needed()

    def _home_if_needed(self):
        r = self.robot
        missing = set(R.MANIP_JOINTS) - set(r.homed_joints())
        if not missing:
            return True
        ok, msg = r.start_homing()
        self._event('info' if ok else 'warn', 'homing %s: %s %s' % (sorted(missing), ok, msg))
        if not ok:
            return False
        t0 = r.now()
        while r.now() - t0 < self.p.homing_timeout:
            if self._cancel.is_set():
                raise Cancelled()
            if not (set(R.MANIP_JOINTS) - set(r.homed_joints())) and r.mode() == MODE_ARMED:
                self._event('info', 'homed')      # homed bits can arrive one STATE before mode leaves HOMING
                return True
            d = self.safety.evaluate(r.safety_inputs(manipulating=False, expect_armed=True))
            if d.level == ESTOP or 'link_lost' in d.reasons:   # other faults (UNEXPECTED_SWITCH) clear by homing
                self._event('warn', 'homing interrupted: %s' % ','.join(d.reasons))
                return False
            r.sleep(0.2)
        self._event('warn', 'homing timed out')
        return False

    # ------------------------------------------------------------------ preflight / home
    def _preflight(self):
        if self._cancel.is_set():
            raise Cancelled()
        r = self.robot
        t0 = r.now()
        while r.mode() == MODE_LINK_LOST:            # bridge just started / ESP32 resetting: give it a moment
            if r.now() - t0 > self.p.link_wait:
                raise Abort('no link to the robot (no /autocart/status with link_ok)')
            if self._cancel.is_set():
                raise Cancelled()
            r.sleep(0.2)
        with self._lock:
            self._expect_armed = False
        d = self._evaluate()
        if d.level == ESTOP:
            raise Interrupted(d)
        mode = r.mode()
        if mode == MODE_FAULT:
            r.clear_fault()
            mode = r.mode()
        if mode != MODE_ARMED:
            if not self.p.auto_arm:
                raise Abort('robot is not armed (auto_arm is off)')
            ok, msg = r.set_motors_armed(True)
            if not ok:
                with self._lock:
                    self._operator_hint = 'ARM refused: %s' % msg
                raise Abort('ARM refused: %s' % msg)
        with self._lock:
            self._expect_armed = True
        if not self._home_if_needed():
            raise Abort('homing failed')
        self._check_module()
        self._guard()
        self._travel_pose()
        self._apply_hardware_limits()
        self._calibrate_gripper()

    END_EFFECTOR = 'elbow'                   # So100MissionStateMachine: 'so100'

    def _check_module(self):
        """The mission and the robot side (bridge CONFIG 26 -> firmware) must run the same end-effector module."""
        try:
            fitted = self.robot.fitted_module()
        except Exception as e:  # noqa: BLE001
            self._event('warn', 'fitted module unknown: %r' % e)
            return
        if fitted is not None and fitted != self.END_EFFECTOR:
            with self._lock:
                self._operator_hint = ('module mismatch: run sw/tools/switch_module.sh %s (or %s), rebuild, restart '
                                       'bridge + driver + mission' % (fitted, self.END_EFFECTOR))
            raise Abort('module mismatch: mission %s, robot %s' % (self.END_EFFECTOR, fitted))

    def _apply_hardware_limits(self):
        """Use min(config, hardware) for arm_max / lift_max / vmax so a stale config can never exceed the robot."""
        try:
            hw = self.robot.hardware_limits() or {}
        except Exception as e:  # noqa: BLE001
            self._event('warn', 'hardware limits unavailable: %r' % e)
            hw = {}
        g = self.geo
        for key in ('arm_max', 'lift_max'):
            v = hw.get(key)
            if isinstance(v, (int, float)) and math.isfinite(v) and v > 0:
                setattr(g, key, min(getattr(g, key), float(v)))
        v = hw.get('lift_min')
        if isinstance(v, (int, float)) and math.isfinite(v):
            g.lift_min = max(g.lift_min, float(v))
        for j, v in (hw.get('vmax') or {}).items():
            if isinstance(v, (int, float)) and math.isfinite(v) and v > 0:
                self.p.vmax[j] = min(self.p.vmax.get(j, v), float(v))
        self._event('info', 'limits: lift %.3f..%.3f arm_max %.3f vmax lift %.4f arm %.3f (hardware: %s)' % (
            g.lift_min, g.lift_max, g.arm_max, self.p.vmax.get(R.LIFT, 0), self.p.vmax.get(R.ARM, 0),
            sorted(hw) if hw else 'none reported'))

    def _calibrate_gripper(self):
        """Close the EMPTY gripper once: its gap + hold_gap_margin is the 'holding' threshold (pads may not close to
        0). Then open fully and capture a ToF background: zones that see the fingers are ignored at ALIGN."""
        if not self.p.calibrate_gripper:
            return
        try:
            self._move({R.GRIP: 0.0}, self.p.grip_timeout, 'empty close (calibration)')
            gap = self.robot.joint_positions().get(R.GRIP)
            if gap is not None and math.isfinite(gap) and gap < 0.03:
                self._gap_empty = max(0.0, gap)
            self._move_ok({R.GRIP: self.geo.grip_max}, 'open (calibration)', self.p.grip_timeout)
            depth = self.robot.read_tof(self.p.tof_timeout) if self.p.tof_align else None
            self._tof_mask = frozenset(tof_background_mask(depth, self.tofp)) if depth else frozenset()
            self._event('info', 'gripper calibration: empty gap %s -> hold threshold %.4f m%s' % (
                'n/a' if self._gap_empty is None else '%.4f' % self._gap_empty, self._hold_gap(),
                '; ToF finger zones %d' % len(self._tof_mask) if self.p.tof_align else ''))
        except SkipItem as e:
            self._event('warn', 'gripper calibration failed (%s): using min_hold_gap %.4f' % (e, self.p.min_hold_gap))

    def _return_home(self):
        def go():
            self._guard()
            self._travel_pose()
            self._parked_at = None
            last = None
            for attempt in range(self.p.max_nav_attempts):
                res = self._drive(self.shelves.home, 'home')
                if res.ok:
                    self._event('info', 'home reached')
                    return True
                last = res
                self._event('warn', 'nav home attempt %d failed: %s %s' % (attempt + 1, res.code, res.message))
            raise Abort('could not reach home: %s %s' % (last.code, last.message))
        try:
            self._run_safe(go)
        except SkipItem as e:
            raise Abort('return home: %s' % e)

    def _cancel_and_go_home(self):
        """First cancel: stop picking, release a held item into the basket, drive home. A second cancel (or any
        failure on the way) stops the robot where it is."""
        with self._lock:
            for r in self._results:
                if r.status in ('pending', 'active'):
                    r.status, r.reason = 'cancelled', 'operator cancel'
        self._cancel.clear()
        self.interrupt.clear()
        try:
            self._set_state(RETURNING, 'cancelled')
            self._run_safe(self._stow_after_cancel)
            self._return_home()
            return 'cancelled, returned home'
        except Cancelled:
            return 'cancelled twice: ' + self._wind_down('cancelled twice')
        except (Abort, SkipItem) as e:
            return 'cancelled; %s; %s' % (e, self._wind_down('cancel failed'))

    def _stow_after_cancel(self):
        self._guard()
        ctx = self._ctx
        if ctx is not None and ctx.holding:
            self._drop_into_basket(ctx)
        else:
            self._retract_arm()

    def _wind_down(self, why):
        """After cancel/abort: if it is safe, retract the arm (a held item stays in the gripper). No driving."""
        self.interrupt.clear()
        try:
            d = self.safety.evaluate(self.robot.safety_inputs(manipulating=True, expect_armed=True))
            if d.level >= HOLD:
                return 'robot left in place (%s)' % ','.join(d.reasons)
            q = self.robot.joint_positions()
            if q.get(R.ARM, 0.0) > self.p.arm_eps:
                self.robot.move_joints({R.ARM: 0.0}, 10.0, self.interrupt)
            return 'arm stowed, robot not driven home'
        except Exception as e:  # noqa: BLE001
            return 'stow failed: %r' % e

    # ------------------------------------------------------------------ item execution
    def _run_item(self, index, item):
        res = self._results[index]
        with self._lock:
            self._item_index = index
            res.status, res.started = 'active', self.robot.now()
        ctx = _ItemCtx(started=self.robot.now(), item_width=item.width)
        self._ctx = ctx
        phase = NAVIGATE
        self._event('info', 'item %d (%s) start: shelf %s tag %d' % (index, item.name, item.shelf_id, item.tag_id))
        while True:
            try:
                if self.robot.now() - ctx.started > self.p.item_timeout:
                    raise SkipItem('item_timeout', 'more than %.0f s' % self.p.item_timeout)
                self._phases_from(phase, item, ctx)
                self._finish_item(res, 'picked', 'ok', '', ctx)
                return
            except _Goto as g:
                phase = g.phase
            except SkipItem as e:
                self._skip(res, ctx, e.reason, e.detail)
                return
            except Interrupted as e:
                res.interruptions += 1
                self._event('warn', 'item %d interrupted in %s: %s' % (index, ctx.phase, e))
                self._pause_and_recover(e.decision)
                if res.interruptions > self.p.max_interruptions_per_item:
                    self._skip(res, ctx, 'too_many_interruptions', '')
                    return
                try:
                    phase = self._run_safe(self._restart_point, ctx)
                except SkipItem as e2:
                    self._skip(res, ctx, e2.reason, 'while recovering: ' + e2.detail)
                    return

    def _skip(self, res, ctx, reason, detail):
        self._event('warn', 'item %d skipped: %s %s' % (res.index, reason, detail))
        try:
            self._run_safe(self._cleanup_after_skip, ctx)
        except SkipItem as e:
            # cleanup could not stow the arm: driving on would be unsafe -> stop the order here
            self._finish_item(res, 'skipped', reason, detail, ctx)
            raise Abort('could not stow the arm after skipping item %d: %s' % (res.index, e))
        self._finish_item(res, 'skipped', reason, detail, ctx)

    def _finish_item(self, res, status, reason, detail, ctx):
        with self._lock:
            res.status, res.reason, res.detail = status, reason, detail
            res.grip_attempts = ctx.grip_attempts
            res.finished = self.robot.now()
            self._manipulating = False
        self._event('info', 'item %d %s %s' % (res.index, status, reason))

    def _restart_point(self, ctx):
        """Bring the robot to a safe state after an interruption and return the phase to continue from."""
        self._guard()
        if ctx.phase == NAVIGATE:
            self._travel_pose()
            return NAVIGATE
        if ctx.holding:
            chk = self._check_grip(ctx.item_width)
            if ctx.phase in (LOWER, DROP) or chk.holding:
                self._retract_arm()
                return RETRACT if ctx.phase not in (LOWER, DROP) else LOWER
            ctx.holding = False                       # lost it during the interruption
        open_to = ctx.plan.grip_open if ctx.plan else self.geo.grip_max
        self._retract_arm(open_gripper=open_to)
        # E2E fix 2026-11-22: re-LOOK from the travel height. With the rev3 500 mm spine at shelf height the arm sits
        # between the head camera and the shelf tag, so every recovery LOOK after an interruption at the high shelf
        # (e-stop in REACH, lift held at 0.88 m) ended in tag_not_found. A normal LOOK already happens at travel height.
        self._set_elbow(self.p.elbow_stowed, 'stow elbow before re-LOOK')
        q = self.robot.joint_positions()
        if q.get(R.LIFT, 0.0) > self.p.travel_lift_max:
            self._move_ok({R.LIFT: self.p.travel_lift}, 'lower to re-LOOK (arm clear of the camera view)')
        ctx.plan, ctx.final_reach = None, None
        return LOOK

    def _cleanup_after_skip(self, ctx):
        self._guard()
        open_to = ctx.plan.grip_open if ctx.plan else self.geo.grip_max
        if ctx.holding:                               # never skip while holding: drop it in the basket instead
            self._drop_into_basket(ctx)
        self._retract_arm(open_gripper=open_to)
        ctx.holding = False

    def _phases_from(self, phase, item, ctx):
        steps = {NAVIGATE: self._ph_navigate, LOOK: self._ph_look, LIFT: self._ph_lift, REACH: self._ph_reach,
                 ALIGN: self._ph_align, GRIP: self._ph_grip, VERIFY: self._ph_verify, RETRACT: self._ph_retract,
                 LOWER: self._ph_lower, DROP: self._ph_drop}
        for ph in PHASES[PHASES.index(phase):]:
            if self.robot.now() - ctx.started > self.p.item_timeout:
                raise SkipItem('item_timeout', 'in %s' % ph)
            self._set_phase(ctx, ph)
            self._step_gate(ph)
            self._guard()
            steps[ph](item, ctx)

    # --- phases
    def _ph_navigate(self, item, ctx):
        """Approach waypoint (approach_dist behind the park pose, same heading) then the park pose, so the last leg is
        a straight line along the shelf. Already parked at this shelf (previous item) -> no driving at all."""
        if self._parked_at == item.shelf_id:
            self._event('info', 'already parked at shelf %s' % item.shelf_id)
            return
        self._travel_pose()
        self._parked_at = None
        shelf = self.shelves.shelves[item.shelf_id]
        legs = [('approach %s' % item.shelf_id, shelf.approach_pose())] if shelf.approach_dist > 0 else []
        legs.append(('shelf %s' % item.shelf_id, shelf.pose))
        self._shelf_goal = shelf.pose
        try:
            self._drive_legs(legs, ctx)
        finally:
            self._shelf_goal = None
        self._parked_at = item.shelf_id

    def _drive_legs(self, legs, ctx):
        for name, pose in legs:
            attempts = 0
            while True:
                attempts += 1
                ctx.nav_attempts += 1
                res = self._drive(pose, name)
                if res.ok:
                    break
                self._event('warn', 'nav to %s failed (%d/%d): %s %s'
                            % (name, attempts, self.p.max_nav_attempts, res.code, res.message))
                if attempts >= self.p.max_nav_attempts:
                    raise SkipItem('nav_failed', '%s: %s %s' % (name, res.code, res.message))
                self._guard()

    def _search_tag(self, tag_id, pans):
        """Pan through `pans` (plan_pan first); returns (tag_xyz, pan) or (None, None). find_tag only accepts frames
        taken after the call started, i.e. after the head (and base) stopped and look_settle passed."""
        for pan in pans:
            pan = clamp(pan, self.geo.pan_min, self.geo.pan_max)
            if abs(self.robot.joint_positions().get(R.PAN, 1e9) - pan) > 0.01 and \
                    not self._pan_to(pan, 'look pan %.2f' % pan):
                pan = self.robot.joint_positions().get(R.PAN, pan)   # look from wherever the head is
            self.robot.sleep(self.p.look_settle)
            tag = self.robot.find_tag(tag_id, self.p.look_timeout)
            if tag is not None:
                return tag, pan
            self._guard()
        return None, None

    def _ph_look(self, item, ctx):
        self._retract_arm()
        self._set_elbow(self.p.elbow_stowed, 'stow elbow for LOOK')
        shelf = self.shelves.shelves[item.shelf_id]
        pp = self.p.plan_pan
        pans = [pp] + [a for a in shelf.look_pans if abs(a - pp) > 0.02]
        while True:
            tag, pan = self._search_tag(item.tag_id, pans)
            if tag is None:
                raise SkipItem('tag_not_found', 'tag %d at shelf %s, pans %s' % (item.tag_id, item.shelf_id, pans))
            if abs(pan - pp) > 0.02:
                # seen only off-centre (servo pan error ~2 deg = ~23 mm at range): use it only for the nudge
                # direction, then measure again at plan_pan
                dx = clamp(tag[0] + item.grasp_offset[0] - self.geo.tcp_x, -self.p.max_base_dx, self.p.max_base_dx)
                if ctx.base_nudges >= self.p.max_base_nudges or abs(dx) <= self.p.base_tol:
                    raise SkipItem('tag_off_centre', 'tag %d seen only at pan %.2f (dx %.3f m)' % (item.tag_id, pan, dx))
                ctx.base_nudges += 1
                self._event('info', 'tag seen at pan %.2f only: coarse nudge %.3f m, re-look at pan %.2f' % (pan, dx, pp))
                self._nudge(dx)
                continue
            tag = tuple(tag[i] + self.p.tag_correction[i] for i in range(3))
            ctx.tag = tag
            self._check_yaw(shelf, item, ctx)
            plan = self._make_plan(tag, item, ctx)
            if isinstance(plan, PlanError):
                raise SkipItem(plan.reason, plan.detail)
            if abs(plan.base_dx) <= self.p.base_tol:
                ctx.plan = plan
                self._event('info', 'plan lift %.3f reach %.3f (pre %.3f) open %.3f' % (
                    plan.lift, plan.reach, plan.pregrasp_reach, plan.grip_open))
                return
            if ctx.base_nudges >= self.p.max_base_nudges:
                if abs(plan.base_dx) <= 2 * self.p.base_tol:
                    ctx.plan = plan
                    return
                raise SkipItem('base_misaligned', 'still %.3f m off after %d nudges' % (plan.base_dx, ctx.base_nudges))
            ctx.base_nudges += 1
            self._nudge(plan.base_dx)

    def _make_plan(self, tag, item, ctx):
        """Tag (base frame, corrected) -> plan with .base_dx (and .lift/.reach/.pregrasp_reach/.grip_open for the log),
        or PlanError. The SO-100 module overrides this (so100_mission.py)."""
        return plan_grasp(tag, self.geo, item.grasp_offset, self.p.insert, self.p.pregrasp_back, item.width,
                          self.p.open_margin, self.p.max_base_dx, tight=item.tight)

    def _check_yaw(self, shelf, item, ctx):
        """Two shelf-lip tags -> base yaw vs the shelf line (the arm has no lateral axis: 0.1 rad at 0.3 m reach
        sweeps the fingers 30 mm sideways). Too large -> drive back to the approach waypoint once, then skip."""
        if len(shelf.lip_tags) != 2:
            return
        obs = []
        for tid in shelf.lip_tags:
            t = ctx.tag if tid == item.tag_id else self.robot.find_tag(tid, self.p.look_timeout)
            if t is None:
                self._event('warn', 'yaw check skipped: lip tag %d not seen at pan %.2f' % (tid, self.p.plan_pan))
                return
            obs.append(tuple(t[i] + (self.p.tag_correction[i] if tid != item.tag_id else 0.0) for i in range(3)))
        yaw = shelf_yaw(obs[0], obs[1])
        if yaw is None:
            return
        ctx.yaw = yaw
        standoff = -0.5 * (obs[0][1] + obs[1][1])
        self._event('info', 'shelf %s: yaw %.3f rad, lip %.3f m from base centreline' % (shelf.shelf_id, yaw,
                                                                                          standoff))
        if abs(yaw) <= self.p.yaw_tol:
            return
        if ctx.reapproaches < self.p.max_reapproach:
            ctx.reapproaches += 1
            self._parked_at = None
            self._event('warn', 'yaw %.3f rad > %.3f: re-approach shelf %s' % (yaw, self.p.yaw_tol, shelf.shelf_id))
            raise _Goto(NAVIGATE)
        raise SkipItem('yaw_misaligned', 'yaw %.3f rad after %d re-approach(es)' % (yaw, ctx.reapproaches))

    def _nudge(self, dx):
        """Straight base nudge along x that always ENDS moving forward (caster flip on reversal kicks the base
        sideways): dx < 0 -> back up dx - preload, then forward preload. Returns the total heading change (rad)."""
        q = self.robot.joint_positions()
        if q.get(R.ARM, 0.0) > self.p.arm_eps:
            raise SkipItem('guard', 'refusing to nudge the base with the arm out')
        if self._ctx is not None and self._ctx.holding:
            raise SkipItem('guard', 'refusing to nudge the base with an item in the gripper')
        self._set_elbow(self.p.elbow_stowed, 'stow elbow before a base nudge')   # firmware: base only when stowed
        steps = [dx] if dx >= 0 else [dx - self.p.nudge_preload, self.p.nudge_preload]
        dyaw = 0.0
        for d in steps:
            self._event('info', 'nudge base %.3f m' % d)
            res = self._check_motion(self.robot.nudge_base(d, self.p.nudge_timeout, self.interrupt), 'nudge')
            if not res.ok:
                raise SkipItem('nudge_failed', '%s %s' % (res.code, res.message))
            dyaw += float((res.positions or {}).get('dyaw', 0.0))
        self._guard()
        return dyaw

    def _ph_lift(self, item, ctx):
        self._retract_arm()
        lift = ctx.plan.lift
        if self.p.elbow and not abs(self.robot.joint_positions().get(R.ELBOW, self.p.elbow_stowed) -
                                    self.p.elbow_out) <= self.p.elbow_tol:
            swing = max(lift, self.p.elbow_swing_lift_min)
            if swing - lift > self.p.elbow_lower_after_swing + 1e-6:
                raise SkipItem('too_low_for_elbow', 'grasp lift %.3f m < elbow swing %.3f - %.3f' % (
                    lift, self.p.elbow_swing_lift_min, self.p.elbow_lower_after_swing))
            self._move_ok({R.LIFT: swing, R.GRIP: ctx.plan.grip_open}, 'lift to %.3f (elbow swing)' % swing)
            self._set_elbow(self.p.elbow_out, 'elbow out')
        self._move_ok({R.LIFT: lift, R.GRIP: ctx.plan.grip_open}, 'lift to %.3f' % lift)

    def _ph_reach(self, item, ctx):
        q = self.robot.joint_positions()
        if abs(q.get(R.LIFT, 0.0) - ctx.plan.lift) > 0.005:
            raise _Goto(LIFT)
        if self.p.elbow and abs(q.get(R.ELBOW, self.p.elbow_stowed) - self.p.elbow_out) > self.p.elbow_tol:
            raise _Goto(LIFT)
        self._move_ok({R.ARM: ctx.plan.pregrasp_reach}, 'pregrasp %.3f' % ctx.plan.pregrasp_reach)

    def _ph_align(self, item, ctx):
        """Gripper ToF at the pre-grasp, central 4x4 zones only, finger zones masked. Lateral error -> one nudge,
        still off after it -> skip 'misaligned' (never grip anyway). No lift correction: the lift is absolute from
        its home switch and the board below the item is what a vertical correction would lock onto.
        tof_align False (the built robot, no gripper ToF): the reach is the head-camera tag estimate; the gripper opens
        107 mm for ~50 mm items, so +-25 mm lateral error is tolerated and LOOK already nudged the base to base_tol."""
        plan = ctx.plan
        if not self.p.tof_align:
            ctx.tof = None
            ctx.final_reach = plan.reach
            if ctx.final_reach > self.geo.arm_max + 1e-9:
                raise SkipItem('out_of_reach', 'final reach %.3f > arm_max %.3f' % (ctx.final_reach, self.geo.arm_max))
            ctx.final_reach = max(ctx.final_reach, self.geo.arm_min)
            return
        depth = self.robot.read_tof(self.p.tof_timeout)
        t = tof_target(depth, self.tofp, self._tof_mask) if depth is not None else None
        ctx.tof = t
        if t is None:
            self._event('warn', 'gripper ToF: no target, using the tag estimate')
            ctx.final_reach = plan.reach
            return
        if abs(t.lateral_x) > self.p.tof_lat_tol:
            if ctx.tof_nudges >= self.p.max_tof_nudges:
                raise SkipItem('misaligned', 'ToF lateral error %.3f m after %d nudge(s)' % (t.lateral_x,
                                                                                         ctx.tof_nudges))
            ctx.tof_nudges += 1
            self._event('info', 'ToF lateral error %.3f m: retract, nudge, re-reach' % t.lateral_x)
            self._retract_arm()
            dyaw = self._nudge(t.lateral_x)
            if abs(dyaw) > self.p.max_nudge_dyaw:
                self._event('warn', 'nudge turned the base %.3f rad: re-LOOK' % dyaw)
                ctx.plan, ctx.final_reach = None, None
                raise _Goto(LOOK)
            raise _Goto(REACH)
        cur = self.robot.joint_positions().get(R.ARM, plan.pregrasp_reach)
        r_tof = reach_from_tof(cur, t, self.p.tof_behind_tcp, self.p.insert)
        if abs(r_tof - plan.reach) <= self.p.tof_tag_agree:
            ctx.final_reach = r_tof
        else:
            self._event('warn', 'ToF reach %.3f disagrees with tag %.3f: using the tag' % (r_tof, plan.reach))
            ctx.final_reach = plan.reach
        if ctx.final_reach > self.geo.arm_max + 1e-9:
            raise SkipItem('out_of_reach', 'final reach %.3f > arm_max %.3f' % (ctx.final_reach, self.geo.arm_max))
        ctx.final_reach = max(ctx.final_reach, self.geo.arm_min)

    def _ph_grip(self, item, ctx):
        if ctx.final_reach is None:
            raise _Goto(ALIGN)
        self._move_ok({R.ARM: ctx.final_reach}, 'reach %.3f' % ctx.final_reach)
        ctx.grip_attempts += 1
        res = self._move({R.GRIP: 0.0}, self.p.grip_timeout, 'close')
        if res.code not in (R.OK, R.CONTACT, R.TIMEOUT):     # a timeout is judged by the feedback check
            raise SkipItem('gripper_failed', '%s %s' % (res.code, res.message))

    def _ph_verify(self, item, ctx):
        plan = ctx.plan
        q = self.robot.joint_positions()
        chk = self._check_grip(item.width, plan.grip_open)
        lifted = False
        if chk.holding:
            target = min(q.get(R.LIFT, plan.lift) + self.p.liftoff, self.geo.lift_max)
            self._move_ok({R.LIFT: target}, 'lift-off')
            lifted = True
            self.robot.sleep(0.3)
            chk = self._check_grip(item.width, plan.grip_open)
            if not chk.holding:
                chk.reason = 'slipped_' + chk.reason
        self._log_pick(item, ctx, chk)
        if chk.holding:
            ctx.holding = True
            self._event('info', 'grip verified, gap %.4f m' % chk.gap)
            return
        self._event('warn', 'grip check failed (%s, gap %.4f), attempt %d/%d' % (
            chk.reason, chk.gap, ctx.grip_attempts, self.p.max_grip_attempts))
        self._move_ok({R.GRIP: plan.grip_open}, 'reopen', self.p.grip_timeout)
        if lifted:
            self._move_ok({R.LIFT: target - self.p.liftoff}, 'back down')
        if ctx.grip_attempts >= self.p.max_grip_attempts:
            raise SkipItem('grip_failed',
                           '%s (gap %.4f m) after %d attempts' % (chk.reason, chk.gap, ctx.grip_attempts))
        self._move_ok({R.ARM: plan.pregrasp_reach}, 'back off for retry')
        ctx.final_reach = None
        raise _Goto(ALIGN)

    def _ph_retract(self, item, ctx):
        self._retract_arm()
        chk = self._check_grip(item.width)
        if not chk.holding:
            ctx.holding = False
            raise SkipItem('dropped_item', 'lost the item while retracting (%s, gap %.4f)' % (chk.reason, chk.gap))

    def _ph_lower(self, item, ctx):
        self._retract_arm()
        if not self.p.elbow:
            self._move_ok({R.LIFT: self.p.drop_lift}, 'lower to basket')
            return
        # to the swing height (down from a high shelf / up from a low one), then swing the item back over the basket
        if not self._elbow_is_stowed():
            self._move_ok({R.LIFT: max(self.p.elbow_swing_lift_min, self.p.drop_lift)}, 'to the elbow swing height')
            self._set_elbow(self.p.elbow_stowed, 'elbow back over the basket')

    def _ph_drop(self, item, ctx):
        chk = self._check_grip(item.width)
        if not chk.holding:                  # never count a pick that fell out on the way down
            ctx.holding = False
            self._retract_arm()
            raise SkipItem('dropped_in_transit', '%s, gap %.4f m before release' % (chk.reason, chk.gap))
        self._drop_into_basket(ctx)

    def _drop_into_basket(self, ctx):
        """Release the held item over the basket. With the elbow: stowed, arm out to the next spread drop point
        (drop_reaches cycle), lift down to drop_lift, release, settle, arm back in. Idempotent (restartable)."""
        if self.p.elbow:
            self._set_elbow(self.p.elbow_stowed, 'elbow back over the basket')     # retracts + raises if needed
            q = self.robot.joint_positions()
            if q.get(R.ARM, 0.0) <= self.p.arm_eps and q.get(R.LIFT, 0.0) < self.p.elbow_swing_lift_min - 1e-3:
                # (restart at a low lift) extend above the pile, never through it
                self._move_ok({R.LIFT: self.p.elbow_swing_lift_min}, 'raise above the basket pile')
            reach = self.p.drop_reaches[self._drops % len(self.p.drop_reaches)]
            reach = min(max(reach, self.geo.arm_min), self.geo.arm_max)
            if abs(self.robot.joint_positions().get(R.ARM, 0.0) - reach) > 0.003:
                self._move_ok({R.ARM: reach}, 'to drop point %d (%.3f)' % (self._drops % len(self.p.drop_reaches),
                                                                        reach))
        else:
            self._retract_arm()
        self._move_ok({R.LIFT: self.p.drop_lift}, 'lower to basket')
        self._move_ok({R.GRIP: self.geo.grip_max}, 'release', self.p.grip_timeout)
        self.robot.sleep(self.p.drop_settle)
        ctx.holding = False
        self._drops += 1
        self._retract_arm()

    # ------------------------------------------------------------------ tuning log
    def _log_pick(self, item, ctx, chk):
        """One CSV row per grip attempt: what the camera, the ToF and the gripper said (bench tuning)."""
        path = self.p.pick_log_csv
        if not path:
            return
        q = self.robot.joint_positions()
        t, tof, plan = ctx.tag or (float('nan'),) * 3, ctx.tof, ctx.plan

        def f(v):
            return '' if v is None else ('%.4f' % v if isinstance(v, float) else v)
        row = dict(t=f(self.robot.now()), order=self._order_id, item=self._item_index, tag_id=item.tag_id,
                   attempt=ctx.grip_attempts, tag_x=f(t[0]), tag_y=f(t[1]), tag_z=f(t[2]), yaw=f(ctx.yaw),
                   base_nudges=ctx.base_nudges, tof_dist=f(tof.distance if tof else None),
                   tof_lat=f(tof.lateral_x if tof else None), plan_reach=f(plan.reach if plan else None),
                   final_reach=f(ctx.final_reach), lift=f(q.get(R.LIFT)), grip_gap=f(chk.gap), result=chk.reason)
        try:
            new = not os.path.exists(path)
            with open(path, 'a', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=list(row))
                if new:
                    w.writeheader()
                w.writerow(row)
        except OSError as e:
            if not self._log_warned:
                self._log_warned = True
                self._event('warn', 'pick log %s: %s' % (path, e))

    # ------------------------------------------------------------------ report
    def _report(self, order, outcome, note):
        items = [r.to_dict() for r in self._results]
        return dict(order_id=order.order_id, outcome=outcome, note=note,
                    picked=sum(1 for r in items if r['status'] == 'picked'),
                    skipped=sum(1 for r in items if r['status'] == 'skipped'),
                    not_attempted=sum(1 for r in items if r['status'] in ('pending', 'active', 'cancelled')),
                    items=items, finished=self.robot.now(), wall_time=time.time())

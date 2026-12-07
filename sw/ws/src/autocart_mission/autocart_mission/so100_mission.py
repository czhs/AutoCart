"""Mission state machine for the SO-100 end-effector module (END_EFFECTOR = "so100", the default; the elbow module keeps
state_machine.MissionStateMachine unchanged). Pure Python: talks to the robot only through robot_api.RobotInterface.

Same states and phases as the elbow mission (the list is frozen); each phase runs its part of the verified waypoint chain
(autocart_so100.chains, cad/so100/B_final/paths_b.py):

  NAVIGATE  travel pose = SO-100 seated on its rest (stow pose), stage r 0, lift <= travel max; never with an item
  LOOK      arm seated, lift down (head camera sees the tag only then): tag -> shelf face x (R8 re-dock if outside
            the -10..+5 mm band; an item tag on a bay without lip tags is refused), board top, item depth (catalogue, or
            measured with tag_on item), item rule R5 rev 3, base nudge so the item sits 5 mm on the -Y side of the TCP
            line, then the chain is built (inside the verified envelope, R1 checked on every sample, or skip)
  LIFT      IN1 stage 0 -> 150, IN2 lift -> board top - 50 (the lift moves only at r <= 150)
  REACH     IN3a joint move to the pre-grasp joints, open, IN3b stage -> 339 (+ docking shift)
  ALIGN     nothing (look-then-reach, open loop; the chain already carries the measured item). The SO-100 wrist camera
            (2026-11-23, optional) publishes /wrist_camera/image_raw for the operator view, the R7 bench sag calibration
            and a later closed-loop final alignment; nothing here subscribes, so a missing camera changes nothing (the
            fallback IS the current path: head-camera tag + R7 sag offsets).
  GRIP      IN4 descend 80, close (stall on the item)
  VERIFY    gripper angle vs the preflight empty close, lift-off 10 mm, re-check; failed -> undo to the hover, retry once
  RETRACT   L1 lift-out (front row: stage back with the TCP held), L2 stage -> r_c
  LOWER     L3 lift -> 300 (high shelf)
  DROP      L4 out, L5 lower, L6 slide in, release, U1 up, close, U2 stage 0, U3 joint move to stow (seated)
Recovery: before the close, a chain is UNDONE (every executed step reversed: the same verified path backwards); after
the close it is FINISHED forward (into the basket, with or without the item). People HOLD: wait in place, then resend the
rest of the same path (the driver freeze keeps the gripper's close goal: the grip never relaxes). E-stop (elec rev C8;
elec rev C9: the hardware e-stop is deleted, this path now only runs on a battery unplug / fault or in the mocks):
the SO-100 bus and the lift driver stay powered, so the arm HOLDS its pose (and the item) and the lift stays homed; only
the stage driver (and the wheels) lose power, so the stage re-homes after the resume. The stage is homed only with the
arm seated on its rest (the encoder-based `seated`, no switch since rev C8): if it is not, the operator turns the arm's
torque off (/so100/enable false), seats it by hand and presses Resume again; the item then restarts from LOOK. SO-100 driver fault (OVERLOAD with load_trip_action freeze, undervoltage, ground fault, comm lost): STOP with an
operator hint; Resume re-enables the arm (/so100/enable, clears the fault) and the chain is then undone (before the close)
or finished into the basket (after it), exactly as after any other stop.
"""
import math
from dataclasses import dataclass, field

from . import robot_api as R
from .geometry import GripCheck, PlanError, clamp
from .order import OrderError
from .safety import HOLD, STOP, SafetyDecision
from .state_machine import (DROP, GRIP, LIFT, LOOK, LOWER, NAVIGATE, REACH, RETRACT, VERIFY, Abort, Interrupted,
                            MissionStateMachine, SkipItem, _Goto)

try:                                            # the chain generator lives in autocart_so100 (pure Python + numpy)
    from autocart_so100 import constants_gen as CG
    from autocart_so100.chains import PHASE_SEGS, ChainBuilder, ChainError, PickRequest
    from autocart_so100.kinematics import So100Kinematics
except ImportError:                             # pragma: no cover - only without the package installed
    ChainBuilder = None

    class CG:                                   # noqa: N801 - placeholder: the so100 mission refuses to start without it
        STOW_Q = STOW_CMD_Q = (float('nan'),) * 6
        ITEM_MAX_KG_FRONT = ITEM_MAX_KG_DEEP = 0.0
        DOCK_BAND_MM = (0.0, 0.0)
        SAG_EMPTY_MM = SAG_LOADED_MM = (0.0, 0.0)

FAULT_REASON = 'so100_fault'                    # SafetyDecision reason for a latched SO-100 driver fault


@dataclass
class So100Params:
    # item rule R5 rev 3 (so100_on_stage.md s1/s3) + grasp / drop-line size limits; mass, depth and size come from
    # the shelf stocking metadata (weighed and measured demo items)
    item_max_kg_front: float = CG.ITEM_MAX_KG_FRONT     # 0.25
    item_max_kg_deep: float = CG.ITEM_MAX_KG_DEEP       # 0.05
    front_depth_max: float = 0.100      # m behind the face (item centre)
    deep_depth_max: float = 0.150
    depth_min: float = 0.050
    # close-out 2026-11-23 (CR-SO100-SIM1): the jaws close along CAD Y = along the shelf face, i.e. on the item WIDTH w.
    jaw_max: float = 0.060              # item w (along the shelf face) = the JAW axis; capture +-5 mm at 60, +-10 mm at <= 50
    jaw_min: float = 0.025              # thinner items would read as "empty" after the close
    depth_size_max: float = 0.060       # item d (front-to-back, along the pad thickness) - verified chain envelope 25..60
    depth_size_min: float = 0.025
    height_min: float = 0.060
    height_max: float = 0.120           # item height + R7 loaded sag <= this
    # docking R8 rev 3
    face_x_nominal: float = 0.420       # shelf face CAD x when docked (base frame: y = -0.420)
    dock_band: tuple = tuple(v / 1000.0 for v in CG.DOCK_BAND_MM)   # (-0.010, +0.005) m: re-dock outside
    require_lip_tag: bool = True        # item tag + no lip tags = face not measured -> refuse (never assume nominal)
    max_redock: int = 2
    lip_tag_dz: float = 0.030           # board top - lip tag centre (tag on the board edge, under the top)
    board_match_tol: float = 0.060
    lateral_aim: float = 0.0            # close-out CR-SO100-SIM1: was -0.005 (pushed items onto the fixed pad); the chain
                                        # now aims the open-gap centre itself (chains.GAP_AIM_MM)
    max_lateral: float = 0.015
    # motion
    # R7 sag offsets (mm), [front row, deep row]: empty -> grasp z, loaded -> item clearance over the nose / funnel lip
    sag_empty_mm: tuple = tuple(CG.SAG_EMPTY_MM)
    sag_loaded_mm: tuple = tuple(CG.SAG_LOADED_MM)
    drop_x: tuple = (0.150, 0.210, 0.270)   # close-out: <= 271 (drop-leg SF, constants.yaml); CAD x of the release points (basket x 85..325), cycled per item
    stage_lift_max: float = 0.150       # the lift moves only with the stage at or below this
    stow_q: tuple = tuple(CG.STOW_Q)    # contact pose on the deck rest (spec SO100_STOW_Q_RAD)
    stow_cmd_q: tuple = tuple(CG.STOW_CMD_Q)   # commanded stow (chain U3 target)
    stow_tol: float = 0.08
    grip_open: float = 1.2
    grip_close: float = -0.15
    grip_stow: float = 0.0
    hold_margin: float = 0.15           # holding = gripper angle > empty close + this (rad)
    grip_hold_min: float = 0.25         # fallback threshold when the preflight empty close did not run
    path_v: float = 0.5                 # rad/s timeout basis
    path_margin: float = 5.0
    r9_face_margin: float = 0.010       # no upward lift with the TCP past the face - 10 mm (R9)


@dataclass
class So100Plan:
    base_dx: float
    x_item: float                       # measured item centre x in base_footprint (-> lateral offset)
    face_shift_mm: float
    board_top: float
    depth: float
    size: tuple
    lift: float = 0.0                   # (log fields shared with the elbow plan)
    reach: float = 0.339
    pregrasp_reach: float = 0.150
    grip_open: float = 1.2


class So100MissionStateMachine(MissionStateMachine):
    END_EFFECTOR = 'so100'

    def __init__(self, robot, shelf_map, geometry=None, params=None, safety=None, tof_params=None, log=None,
                 so100: So100Params = None, builder=None):
        super().__init__(robot, shelf_map, geometry, params, safety, tof_params, log)
        self.p.elbow = False
        self.p.tof_align = False
        self.sp = so100 or So100Params()
        if builder is None:
            if ChainBuilder is None:
                raise RuntimeError('END_EFFECTOR so100 needs the autocart_so100 package')
            builder = ChainBuilder(q_stow=self.sp.stow_q, q_stow_cmd=self.sp.stow_cmd_q)
        self.builder = builder
        self.K = builder.K
        self._in_chain = False

    # ------------------------------------------------------------------ order validation (R5, sizes)
    def item_rule(self, item, depth=None):
        """-> '' if the item may be picked, else the reason. depth: measured (m), else the catalogue value."""
        sp = self.sp
        d = item.depth if depth is None else depth
        if item.mass is None:
            return 'no catalogue mass (shelf slot "mass") - required for the SO-100 item rule'
        if d is None:
            return 'no depth behind the shelf face (slot "depth")'
        if item.size is None:
            return 'no catalogue size (slot "size": [w, d, h] m, measured demo item)'
        w, dd, h = item.size
        if d < sp.depth_min - 1e-9 or d > sp.deep_depth_max + 1e-9:
            return 'depth %.3f m outside %.3f..%.3f' % (d, sp.depth_min, sp.deep_depth_max)
        cap = sp.item_max_kg_front if d <= sp.front_depth_max + 1e-9 else sp.item_max_kg_deep
        if item.mass > cap + 1e-9:
            return 'mass %.2f kg > %.2f kg at %.0f mm deep (R5: heavy items in the front row)' % (item.mass, cap,
                                                                                                 1000 * d)
        if w > sp.jaw_max + 1e-9 or dd > sp.depth_size_max + 1e-9:
            return 'size w %.0f x d %.0f mm > %.0f wide (jaw axis) / %.0f deep' % (1000 * w, 1000 * dd,
                                                                                  1000 * sp.jaw_max,
                                                                                  1000 * sp.depth_size_max)
        if w < sp.jaw_min - 1e-9:
            return '%.0f mm wide (jaw axis) < %.0f (too thin: the close would read as empty)' % (
                1000 * w, 1000 * sp.jaw_min)
        if dd < sp.depth_size_min - 1e-9:
            return '%.0f mm deep < %.0f (outside the verified chain envelope)' % (1000 * dd, 1000 * sp.depth_size_min)
        _, sag_l = self._sag(d)
        if not (sp.height_min - 1e-9 <= h <= sp.height_max - sag_l / 1000.0 + 1e-9):
            return 'height %.0f mm outside %.0f..%.0f (%.0f minus the %.0f mm R7 loaded sag allowance)' % (
                1000 * h, 1000 * sp.height_min, 1000 * sp.height_max - sag_l, 1000 * sp.height_max, sag_l)
        return ''

    def _sag(self, depth):
        """-> (empty, loaded) R7 sag offsets in mm for an item this deep (front row <= front_depth_max)."""
        k = 0 if depth <= self.sp.front_depth_max + 1e-9 else 1
        return float(self.sp.sag_empty_mm[k]), float(self.sp.sag_loaded_mm[k])

    def validate_order(self, order):
        bad = ['item %d (%s): %s' % (i, it.name, why) for i, it in enumerate(order.items)
               for why in [self.item_rule(it)] if why]
        if bad:
            raise OrderError('SO-100 item rule: ' + '; '.join(bad))

    def status(self):
        s = super().status()
        s['end_effector'] = 'so100'
        try:
            s['so100'] = self.robot.so100_status()
        except Exception:  # noqa: BLE001
            s['so100'] = {}
        return s

    # ------------------------------------------------------------------ SO-100 state helpers
    def _q5(self, q=None):
        q = q if q is not None else self.robot.joint_positions()
        return [q.get(n, float('nan')) for n in R.SO100_ARM]

    def _seated(self, q=None):
        q5 = self._q5(q)
        return all(math.isfinite(v) and abs(v - self.sp.stow_q[k]) <= self.sp.stow_tol for k, v in enumerate(q5))

    def _tcp_cad_x(self, q):
        q5 = self._q5(q)
        if not all(math.isfinite(v) for v in q5):
            return float('inf')
        p, _, _ = self.K.tcp_world(q5, 1000.0 * q.get(R.ARM, 0.0), 1000.0 * q.get(R.LIFT, 0.3))
        return p[0] / 1000.0

    def _so100_fault(self):
        st = self.robot.so100_status() or {}
        return str(st.get('fault') or '')

    def _raise_fault(self, fault):
        """A latched driver fault (OVERLOAD, undervoltage, ground fault): STOP, the operator checks the arm, Resume."""
        with self._lock:
            self._operator_hint = 'SO-100 %s: check the arm (nothing jammed, bus power), then press Resume' % fault
        self._event('error', 'SO-100 fault: %s' % fault)
        self.interrupt.clear()
        raise Interrupted(SafetyDecision(STOP, [FAULT_REASON], 0.0))

    def _so100_ready(self, hard=False):
        """Torque on and no latched fault (the driver re-enables by itself after a re-ARM; this asks once more).
        A latched fault is never cleared here: it goes to the operator (STOP, Resume re-enables)."""
        st = self.robot.so100_status() or {}
        if st.get('fault'):
            if hard:
                with self._lock:
                    self._operator_hint = 'SO-100 %s: check the arm, then /so100/enable true' % st['fault']
                raise Abort('SO-100 fault latched: %s' % st['fault'])
            self._raise_fault(st['fault'])
        if st.get('enabled'):
            return True
        ok, msg = self.robot.so100_enable(True)
        if ok:
            return True
        with self._lock:
            self._operator_hint = 'SO-100 torque refused: %s' % msg
        if hard:
            raise Abort('SO-100 not ready: %s' % msg)
        raise SkipItem('so100_not_ready', msg)

    def _require_seated(self, why, hard=False):
        self._so100_ready(hard)
        if not self._seated():
            msg = 'SO-100 not on its rest (%s); q %s' % (why, [round(v, 2) for v in self._q5()])
            with self._lock:
                self._operator_hint = 'Seat the SO-100 on its rest (torque off: /so100/enable false), then Resume'
            if hard:
                raise Abort(msg)
            raise SkipItem('so100_not_seated', msg)

    # ------------------------------------------------------------------ guarded motion
    def _move(self, targets, timeout=None, tag=''):
        q = self.robot.joint_positions()
        if R.GRIP in targets or R.ELBOW in targets:
            raise SkipItem('guard', 'elbow-module joint commanded with END_EFFECTOR so100 (%s)' % tag)
        if R.LIFT in targets and abs(targets[R.LIFT] - q.get(R.LIFT, 0.0)) > 0.002:
            if q.get(R.ARM, 0.0) > self.sp.stage_lift_max + 1e-3:
                raise SkipItem('guard', 'lift move with the stage at %.3f > %.3f (%s)' % (
                    q.get(R.ARM, 0.0), self.sp.stage_lift_max, tag))
            if targets[R.LIFT] > q.get(R.LIFT, 0.0) and \
                    self._tcp_cad_x(q) > self.sp.face_x_nominal - self.sp.r9_face_margin:
                raise SkipItem('guard', 'R9: lift up with the TCP inside the shelf bay (%s)' % tag)
        if R.ARM in targets and abs(targets[R.ARM] - q.get(R.ARM, 0.0)) > 0.002 and not self._in_chain \
                and not self._seated(q):
            raise SkipItem('guard', 'stage move with the SO-100 off its rest outside a chain (%s)' % tag)
        return super()._move(targets, timeout, tag)

    def _so100_path(self, names, pts, label, ctx=None, i=None, offset=0):
        """Blocking SO-100 path with the people-HOLD rule (wait, then the rest of the SAME path)."""
        pts = [list(p) for p in pts]
        for _ in range(100):
            if not pts:
                return R.MotionResult(R.OK, 'nothing left')
            span = max(abs(b - a) for p0, p1 in zip(pts[:-1], pts[1:]) for a, b in zip(p0, p1)) if len(pts) > 1 \
                else 0.5
            to = self.sp.path_margin + 0.25 * len(pts) + 3.0 * span / self.sp.path_v
            res = self.robot.move_so100(list(names), pts, to, self.interrupt, label)
            idx = int((res.positions or {}).get('_index', -1))
            if ctx is not None and i is not None and idx >= 0:
                ctx.reached[i] = offset + idx
            if res.code == R.INTERRUPTED and not self._cancel.is_set():
                d = self._evaluate()
                if d.level < STOP:
                    self._hold_in_place(d, label)
                    pts = pts[idx + 1:]
                    offset += idx + 1
                    continue
            res = self._check_motion(res, label)
            if not res.ok:
                fault = self._so100_fault()
                if fault or res.code == R.OVERLOAD:
                    self._raise_fault(fault or res.message)
                d = self._evaluate()
                if d.level >= HOLD:
                    self.interrupt.clear()
                    raise Interrupted(d)
                raise SkipItem('so100_motion_failed', '%s: %s %s' % (label, res.code, res.message))
            return res
        raise Interrupted(SafetyDecision(HOLD, ['repeated_hold']))

    def _grip(self, what, label):
        t = {'open': self.sp.grip_open, 'close': self.sp.grip_close, 'stow': self.sp.grip_stow}[what]
        return self._so100_path([R.SO100_GRIP], [[t]], label)

    # ------------------------------------------------------------------ chain execution
    @staticmethod
    def _chain_reset(ctx):
        ctx.chain, ctx.next_step, ctx.reached, ctx.before = None, 0, {}, {}

    def _snap(self):
        q = self.robot.joint_positions()
        return dict(r=q.get(R.ARM, 0.0), z=q.get(R.LIFT, 0.3), q5=self._q5(q))

    def _exec_step(self, ctx, i):
        s = ctx.chain.steps[i]
        if i not in ctx.before:
            ctx.before[i] = self._snap()
        self._in_chain = True
        try:
            if s.kind == 'stage':
                # the firmware reports arm_max as float32 (0.33899998): a verified 0.339 is that value (< 1 mm)
                tgt = min(s.target, self.geo.arm_max) if s.target - self.geo.arm_max < 1e-3 else s.target
                self._move_ok({R.ARM: tgt}, s.label)
            elif s.kind == 'lift':
                self._move_ok({R.LIFT: s.target}, s.label)
            elif s.kind == 'grip':
                self._grip(s.target, s.label)
            else:
                start = ctx.reached.get(i, -1) + 1
                self._so100_path(R.SO100_ARM, s.target[start:], s.label, ctx, i, start)
                ctx.reached[i] = len(s.target) - 1
        finally:
            self._in_chain = False
        if s.seg == 'R':
            ctx.holding = False
        ctx.next_step = i + 1

    def _run_until(self, ctx, end):
        while ctx.next_step < end:
            self._exec_step(ctx, ctx.next_step)

    def _phase_range(self, ctx, phase):
        idx = [k for k, s in enumerate(ctx.chain.steps) if s.seg in PHASE_SEGS[phase]]
        return (idx[0], idx[-1] + 1) if idx else None

    def _run_phase(self, ctx, phase):
        if ctx.chain is None:
            raise _Goto(LOOK)
        rng = self._phase_range(ctx, phase)
        if rng is not None:
            self._run_until(ctx, rng[1])

    def _close_index(self, ctx):
        return next(k for k, s in enumerate(ctx.chain.steps) if s.seg == 'G')

    def _reverse_step(self, ctx, i):
        s = ctx.chain.steps[i]
        b = ctx.before.get(i)
        if b is None:
            return
        self._in_chain = True
        try:
            if s.kind == 'stage':
                self._move_ok({R.ARM: b['r']}, 'undo ' + s.label)
            elif s.kind == 'lift':
                self._move_ok({R.LIFT: b['z']}, 'undo ' + s.label)
            elif s.kind == 'grip':
                back = {'open': 'stow', 'close': 'open'}.get(s.target)
                if back:
                    self._grip(back, 'undo ' + s.label)
            else:
                k = ctx.reached.get(i, -1)
                path = [list(p) for p in reversed(s.target[:k + 1])] + [list(b['q5'])]
                self._so100_path(R.SO100_ARM, path, 'undo ' + s.label)
        finally:
            self._in_chain = False
        ctx.before.pop(i, None)
        ctx.reached.pop(i, None)

    def _unwind_to(self, ctx, k):
        """Reverse every started step >= k (newest first): the verified path backwards."""
        for i in sorted([j for j in ctx.before if j >= k], reverse=True):
            self._reverse_step(ctx, i)
        ctx.next_step = k

    def _safe_out(self, ctx):
        """Leave the chain safely: before the close -> undo to the start; from the close on -> finish forward
        (release over the basket, stow). Afterwards the arm is seated and the stage at 0."""
        if ctx is None or getattr(ctx, 'chain', None) is None:
            return
        g = self._close_index(ctx)
        if not ctx.before:
            self._chain_reset(ctx)
            return
        if ctx.next_step <= g and g not in ctx.before:
            self._event('info', 'SO-100: undoing the chain from step %d' % ctx.next_step)
            self._unwind_to(ctx, 0)
        else:
            self._event('info', 'SO-100: finishing the chain from step %d (into the basket)' % ctx.next_step)
            self._run_until(ctx, len(ctx.chain.steps))
            if ctx.holding:
                self._drops += 1
            ctx.holding = False
        self._chain_reset(ctx)

    # ------------------------------------------------------------------ overrides of the shared machine
    def _operator_recovery(self, need_rearm):
        """Base recovery (clear fault, ARM, re-home), then re-enable the SO-100 (this clears a latched driver fault: the
        operator pressed Resume after checking the arm)."""
        if not super()._operator_recovery(need_rearm):
            return False
        st = self.robot.so100_status() or {}
        if st.get('fault') or not st.get('enabled'):
            ok, msg = self.robot.so100_enable(True)
            self._event('info' if ok else 'warn', 'SO-100 enable after resume: %s %s' % (ok, msg))
            if not ok:
                with self._lock:
                    self._operator_hint = 'SO-100 enable refused: %s - fix it, then press Resume' % msg
                return False
        return True

    def _home_if_needed(self):
        """Stage / lift HOME only with the SO-100 seated on its rest (homing drives the stage to r 0 and would drag an
        arm that reaches into a bay). Elec rev C8: this check (joint encoders) replaces the firmware's SO100_STOWED
        switch refusal."""
        missing = set(R.MANIP_JOINTS) - set(self.robot.homed_joints())
        if missing and not self._seated():
            with self._lock:
                self._operator_hint = ('SO-100 off its rest after the stop: torque off (/so100/enable false), seat it on '
                                       'the rest by hand, then press Resume (the stage re-homes)')
            self._event('warn', 'homing %s held: SO-100 not seated (q %s)' % (
                sorted(missing), [round(v, 2) for v in self._q5()]))
            return False
        return super()._home_if_needed()

    def _check_grip(self, item_width=None, open_gap=None):
        g = self.robot.joint_positions().get(R.SO100_GRIP)
        if g is None or not math.isfinite(g):
            return GripCheck(False, 'no_feedback', float('nan'))
        thr = (self._gap_empty + self.sp.hold_margin) if self._gap_empty is not None else self.sp.grip_hold_min
        if g >= self.sp.grip_open - 0.1:
            return GripCheck(False, 'did_not_close', g)
        if g <= thr:
            return GripCheck(False, 'empty', g)
        return GripCheck(True, 'ok', g)

    def _calibrate_gripper(self):
        """Empty close on the rest (the jaw stalls on its closed stop): that angle + hold_margin = holding."""
        if not self.p.calibrate_gripper:
            return
        try:
            self._grip('close', 'empty close (calibration)')
            g = self.robot.joint_positions().get(R.SO100_GRIP)
            if g is not None and math.isfinite(g) and g < self.sp.grip_open / 2:
                self._gap_empty = g
            self._grip('stow', 'jaw to the stow angle')
            self._event('info', 'SO-100 gripper: empty close %s rad -> holding above %.3f' % (
                'n/a' if self._gap_empty is None else '%.3f' % self._gap_empty,
                (self._gap_empty if self._gap_empty is not None else self.sp.grip_hold_min - self.sp.hold_margin)
                + self.sp.hold_margin))
        except SkipItem as e:
            self._event('warn', 'SO-100 gripper calibration failed (%s): threshold %.2f rad' % (
                e, self.sp.grip_hold_min))

    def _retract_arm(self, open_gripper=None):
        ctx = self._ctx
        if ctx is not None and getattr(ctx, 'chain', None) is not None:
            self._safe_out(ctx)
        q = self.robot.joint_positions()
        if q.get(R.ARM, 0.0) > self.p.arm_eps:
            self._require_seated('retracting the stage')
            self._move_ok({R.ARM: 0.0}, 'retract stage')

    def _travel_pose(self):
        """SO-100 seated, stage in, lift low enough, head forward. Required before every drive."""
        self._retract_arm()
        self._require_seated('travel pose', hard=self._state == 'PREFLIGHT')
        q = self.robot.joint_positions()
        if q.get(R.LIFT, 0.0) > self.p.travel_lift_max:
            self._move_ok({R.LIFT: self.p.travel_lift}, 'lower for travel')
        pan = clamp(self.p.travel_pan, self.geo.pan_min, self.geo.pan_max)
        if abs(q.get(R.PAN, pan) - pan) > 0.05:
            self._pan_to(pan, 'head forward')

    def _drive(self, pose, tag):
        if not self._seated():
            raise SkipItem('guard', 'refusing to drive with the SO-100 off its rest (%s)' % tag)
        return super()._drive(pose, tag)

    def _nudge(self, dx):
        if not self._seated():
            raise SkipItem('guard', 'refusing to nudge with the SO-100 off its rest')
        return super()._nudge(dx)

    def _wind_down(self, why):
        self.interrupt.clear()
        try:
            d = self.safety.evaluate(self.robot.safety_inputs(manipulating=True, expect_armed=True))
            if d.level >= HOLD:
                return 'robot left in place (%s)' % ','.join(d.reasons)
            ctx = self._ctx
            if ctx is not None and getattr(ctx, 'chain', None) is not None:
                self._safe_out(ctx)
            if self._seated() and self.robot.joint_positions().get(R.ARM, 0.0) > self.p.arm_eps:
                self.robot.move_joints({R.ARM: 0.0}, 15.0, self.interrupt)
            return 'SO-100 stowed, robot not driven home' if self._seated() else 'SO-100 left off its rest'
        except Exception as e:  # noqa: BLE001
            return 'stow failed: %r' % e

    def _stow_after_cancel(self):
        self._guard()
        self._retract_arm()

    def _cleanup_after_skip(self, ctx):
        self._guard()
        self._retract_arm()                    # safe_out: undo before the close, finish into the basket after it
        ctx.holding = False

    def _drop_into_basket(self, ctx):
        self._retract_arm()

    def _restart_point(self, ctx):
        self._guard()
        if ctx.phase == NAVIGATE:
            self._travel_pose()
            return NAVIGATE
        q = self.robot.joint_positions()
        chain = getattr(ctx, 'chain', None)
        if chain is not None and self._seated(q) and q.get(R.ARM, 0.0) <= self.p.arm_eps and ctx.before:
            # e-stop: the operator seated the arm by hand and the stage re-homed -> the chain progress is void
            self._event('warn', 'SO-100 seated by hand after the stop: restarting the item from LOOK')
            self._chain_reset(ctx)
            ctx.holding = False
        elif chain is not None:
            self._so100_ready()
            g = self._close_index(ctx)
            if ctx.next_step > g and self._check_grip().holding:
                ph = next(p for p, segs in PHASE_SEGS.items() if chain.steps[min(ctx.next_step,
                                                                                 len(chain.steps) - 1)].seg in segs)
                self._event('info', 'restart: still holding, continuing the chain in %s' % ph)
                return ph
            self._safe_out(ctx)
        ctx.holding = False
        self._retract_arm()
        self._require_seated('restart')
        if q.get(R.LIFT, 0.0) > self.p.travel_lift_max:
            self._move_ok({R.LIFT: self.p.travel_lift}, 'lower to re-LOOK (arm clear of the camera view)')
        ctx.plan, ctx.final_reach = None, None
        return LOOK

    # ------------------------------------------------------------------ phases
    def _ph_look(self, item, ctx):
        if not hasattr(ctx, 'chain'):
            self._chain_reset(ctx)
            ctx.redocks = 0
        self._retract_arm()
        self._require_seated('LOOK')
        if self.robot.joint_positions().get(R.LIFT, 0.0) > self.p.travel_lift_max:
            self._move_ok({R.LIFT: self.p.travel_lift}, 'lift down for LOOK (camera view)')
        super()._ph_look(item, ctx)
        self._build_chain(item, ctx)

    def _make_plan(self, tag, item, ctx):
        sp, geo = self.sp, self.geo
        shelf = self.shelves.shelves[item.shelf_id]
        # shelf face x (R8): the ordered lip tag and/or the bay's lip tags
        faces = []
        if item.tag_on == 'lip':
            faces.append(-tag[1])
        for tid in shelf.lip_tags:
            if tid == item.tag_id:
                continue
            t = self.robot.find_tag(tid, self.p.look_timeout)
            if t is not None:
                faces.append(-(t[1] + self.p.tag_correction[1]))
        if faces:
            face = sum(faces) / len(faces)
            shift = 1000.0 * (face - sp.face_x_nominal)
        elif sp.require_lip_tag:
            return PlanError('no_lip_tag', 'item tag on shelf %s without lip tags: the shelf face is not measured, cannot '
                                           'check docking (R8); add lip_tags to the bay or order the lip tag'
                             % item.shelf_id)
        else:
            face, shift = sp.face_x_nominal, 0.0
            self._event('warn', 'shelf face not measured (item tag, no lip tags): docking shift assumed 0')
        lo, hi = 1000.0 * sp.dock_band[0], 1000.0 * sp.dock_band[1]
        if not (lo - 1e-6 <= shift <= hi + 1e-6):
            if getattr(ctx, 'redocks', 0) < sp.max_redock:
                ctx.redocks = getattr(ctx, 'redocks', 0) + 1
                self._parked_at = None
                self._event('warn', 'R8: shelf face %+.0f mm off nominal (band %+.0f..%+.0f): re-dock %d/%d' % (
                    shift, lo, hi, ctx.redocks, sp.max_redock))
                raise _Goto(NAVIGATE)
            return PlanError('dock_out_of_tolerance', 'face %.0f mm off nominal after %d re-docks' % (shift,
                                                                                                   ctx.redocks))
        w, d, h = item.size
        # board top: nearest measured board to the tag
        ref = tag[2] + sp.lip_tag_dz if item.tag_on == 'lip' else tag[2]
        if item.tag_on == 'lip':
            board = min(shelf.board_tops, key=lambda b: abs(b - ref))
            if abs(board - ref) > sp.board_match_tol:
                return PlanError('no_board', 'lip tag z %.3f matches no board top %s' % (tag[2], shelf.board_tops))
        else:
            below = [b for b in shelf.board_tops if b <= tag[2] + 1e-3]
            if not below:
                return PlanError('no_board', 'item tag z %.3f below every board top %s' % (tag[2], shelf.board_tops))
            board = max(below)
        # item centre
        if item.tag_on == 'lip':
            depth = item.depth
        else:
            depth = (-tag[1] + d / 2.0) - face           # tag on the item front face
        why = self.item_rule(item, depth)
        if why:
            return PlanError('item_rule', why)
        x_item = tag[0] + item.grasp_offset[0]
        base_dx = x_item - (geo.tcp_x + sp.lateral_aim)
        if abs(base_dx) > self.p.max_base_dx:
            return PlanError('base_misaligned', 'item %.3f m along x from the TCP' % base_dx)
        return So100Plan(base_dx=base_dx, x_item=x_item, face_shift_mm=shift, board_top=board, depth=depth,
                         size=(w, d, h), lift=board - 0.050, reach=min(0.339, 0.339 + shift / 1000.0),
                         grip_open=sp.grip_open)

    def _build_chain(self, item, ctx):
        pl = ctx.plan
        w, d, h = pl.size
        lateral = 1000.0 * (pl.x_item - self.geo.tcp_x)
        if abs(lateral) > 1000.0 * self.sp.max_lateral:
            raise SkipItem('base_misaligned', 'lateral %.0f mm after the nudges' % lateral)
        x_drop = self.sp.drop_x[self._drops % len(self.sp.drop_x)]
        sag_e, sag_l = self._sag(pl.depth)
        req = PickRequest(board_top=1000.0 * pl.board_top, depth=1000.0 * pl.depth, x_drop=1000.0 * x_drop,
                          shift=pl.face_shift_mm, lateral=lateral, height=1000.0 * h, along_jaw=1000.0 * d,
                          across=1000.0 * w, sag_empty=sag_e, sag_loaded=sag_l)
        try:
            ch = self.builder.build(req, (1000.0 * self.geo.lift_min, 1000.0 * self.geo.lift_max))
        except ChainError as e:
            raise SkipItem(e.reason, e.detail)
        ctx.chain, ctx.next_step, ctx.reached, ctx.before = ch, 0, {}, {}
        ctx.final_reach = ch.r_g / 1000.0
        self._event('info', 'SO-100 chain: board %.3f depth %.0f mm lateral %+.0f shift %+.0f drop x %.0f -> %d '
                            'steps, r_g %.0f r_c %.0f' % (pl.board_top, 1000 * pl.depth, lateral, pl.face_shift_mm,
                                                          1000 * x_drop, len(ch.steps), ch.r_g, ch.r_c))

    def _ph_lift(self, item, ctx):
        self._so100_ready()
        self._run_phase(ctx, LIFT)

    def _ph_reach(self, item, ctx):
        self._run_phase(ctx, REACH)

    def _ph_align(self, item, ctx):
        if getattr(ctx, 'chain', None) is None:
            raise _Goto(LOOK)

    def _ph_grip(self, item, ctx):
        ctx.grip_attempts += 1
        self._run_phase(ctx, GRIP)

    def _ph_verify(self, item, ctx):
        chk = self._check_grip()
        if chk.holding:
            ctx.holding = True                    # (finish forward from here on, never undo with an item)
            self._run_phase(ctx, VERIFY)          # lift-off 10 mm = slip test
            self.robot.sleep(0.3)
            chk = self._check_grip()
            if not chk.holding:
                chk.reason = 'slipped_' + chk.reason
        self._log_pick(item, ctx, chk)
        if chk.holding:
            self._event('info', 'grip verified, gripper %.3f rad' % chk.gap)
            return
        ctx.holding = False
        self._event('warn', 'grip check failed (%s, %.3f rad), attempt %d/%d' % (
            chk.reason, chk.gap, ctx.grip_attempts, self.p.max_grip_attempts))
        k = next(i for i, s in enumerate(ctx.chain.steps) if s.seg == 'IN4')
        self._unwind_to(ctx, k)                   # open, back down the lift-off, up to the hover
        if ctx.grip_attempts >= self.p.max_grip_attempts:
            raise SkipItem('grip_failed', '%s (%.3f rad) after %d attempts' % (chk.reason, chk.gap,
                                                                               ctx.grip_attempts))
        raise _Goto(GRIP)

    def _ph_retract(self, item, ctx):
        self._run_phase(ctx, RETRACT)
        chk = self._check_grip()
        if not chk.holding:
            self._safe_out(ctx)
            raise SkipItem('dropped_item', 'lost the item while retracting (%s, %.3f rad)' % (chk.reason, chk.gap))

    def _ph_lower(self, item, ctx):
        self._run_phase(ctx, LOWER)

    def _ph_drop(self, item, ctx):
        chk = self._check_grip()
        if not chk.holding:
            ctx.holding = False
            self._safe_out(ctx)
            raise SkipItem('dropped_in_transit', '%s, %.3f rad before release' % (chk.reason, chk.gap))
        self._run_phase(ctx, DROP)
        self.robot.sleep(self.p.drop_settle)
        self._drops += 1
        ctx.holding = False
        self._chain_reset(ctx)
        self._require_seated('after the drop')

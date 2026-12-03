"""Scripted pick -> basket waypoint chains for the SO-100 on the telescoping stage. Pure Python + numpy (no ROS).

The chain is the ONLY allowed SO-100 motion in week 1 (cad/so100/B_final/paths_b.py, 26/26 verified with the held item
modelled). This module re-generates the same chain at run time for the measured item (depth behind the shelf face, lateral
offset, item height, docking shift) and drop x, with the same IK acceptance rules (< 1 mm, < 2 deg, joint step < 0.25 rad
between 10 mm samples, positive wrist-roll family). Collision safety is NOT checked here: it comes from the design-time
check of the same algorithm (tools/verify_chains_cad.py runs every runtime chain of a dense parameter grid through
robot_b's collision model) and from the ENVELOPE below, which rejects any request outside the verified parameter range.

Chain (CAD world mm, z relative to the floor; Z = lift for the pick = board top - 50 for both shelves):
  IN1 stage r 0 -> 150 (arm stowed) | IN2 lift 300 -> Z (stowed, r 150; the lift moves only at r <= 150)
  IN3a joint move stow -> pre-grasp joints (r 150) | open | IN3b stage r 150 -> r_g at hover height
  IN4 descend 80 to the grasp | close
  L1 lift the item until its bottom is item_clear (20 mm + R7 loaded sag) over the nose top (front row: 80 up, stage back with the TCP held, rest up)
  L2 stage r -> r_c (TCP <= 80 ahead of the pan axis, r_c <= 150) | L3 lift Z -> 300 | L4 out to y -200 | L5 lower to
  TCP z 219 + h | L6 slide in to the release y   (close-out 2026-11-23, CR-SO100-SIM3 / integration v5 CR 1: was 140 / y -260,
  which put the shoulder_lift at static SF 2.1-2.4 on L5; now >= 3 at 0.25 kg x1.2)

Jaw axis (close-out 2026-11-23, CR-SO100-SIM1): the jaws close along CAD Y (along the shelf face, the item width w), NOT
along X. The fixed pad is 26.5 mm from the TCP and the open-gap centre is ~12 mm off it, so the descend aims the TCP
GAP_AIM_MM toward CAD -Y of the item centre (the open gap is then centred on the item; the moving jaw pushes it onto the
fixed pad, ending within ~1-7 mm of the TCP). `along_jaw` below is the item size along CAD X (d, pad-thickness direction);
`across` is the size along CAD Y (w) = the JAW axis.
  open | U1 up 120 | close to the stow value | U2 stage r -> 0 | U3 joint move to stow (commanded stow, preload on the pad)

Stow (rev 3, spec SO100_STOW_Q_RAD / SO100_STOW_CMD_Q_RAD via constants_gen): IN3a starts from the CONTACT pose (knuckle on
the deck rest pad), U3 ends at the COMMANDED pose (0.01 rad into the pad). R1 (TCP <= 230 mm from the shoulder-lift axis,
<= 1050 mm above the floor) is checked on every arm sample at BUILD time, so a too-tall item is refused at LOOK, never
mid-chain by the driver.
"""
import json
import math
import os
from dataclasses import dataclass, field

import numpy as np

from . import constants_gen as CG
from .kinematics import PAN_X0, Y0, So100Kinematics

# ---- B_final geometry (paths_b.py / robot_b.py REV2), CAD mm
FACE_NOM = 420.0            # shelf front face x when docked at nominal (spec SHELF front_face_x)
R_MAX = 339.0               # stage software max
R_MID = 150.0               # lift moves only at r <= 150; the joint move to the pre-grasp happens there
Z_DROP_LIFT = 300.0         # lift for the basket drop (and the travel lift)
BOARD_TO_LIFT = 50.0        # lift for a pick = board top - 50 (nose 22 mm above the board)
NOSE_TOP_REL = 118.0        # bumper-nose top = z_arm + 118
ITEM_CLEAR = 20.0           # design item clearance over the nose top / funnel lip (+ the R7 loaded sag of the request)
OFFSET_MIN = 140.0          # TCP >= this far ahead of the pan axis before the vertical lift-out
OFFSET_DROP = 80.0          # close-out: TCP this far ahead of the pan axis on the drop legs L4-L6 (was OFFSET_MIN 140)
GAP_AIM_MM = 12.0           # close-out CR-SO100-SIM1: TCP aimed 12 mm toward CAD -Y of the item centre (open-gap centre)
GRIP_BELOW_TOP = 20.0       # TCP 20 mm below the item top
PRE_UP = 80.0               # pre-grasp hover above the grasp
LIP_TOP = 219.0             # printed funnel lip top on the basket -Y rim
DROP_Y_OUT = -200.0         # outboard lowering line (close-out: was -260; shoulder_lift SF, CR-SO100-SIM3)
U1_UP = 120.0
STEP_MM, STEP_RAD, JUMP_RAD = 10.0, 0.04, 0.25
COMP_STEP_MM = 5.0          # stage-back-with-TCP-held is run as alternating 5 mm stage / arm steps (stage first)
DOWN = np.array([0.0, 0.0, -1.0])
JAW_X = np.array([1.0, 0.0, 0.0])

# ---- verified envelope (tools/verify_chains_cad.py grid). shift = R8 dock band rev 3 (-10..+5 mm, spec
# SO100_DOCK_BAND_MM); along_jaw 25..60 mm (>= +-12 mm grasp margin in the ~85 mm jaw); sag = R7 offsets 0..20 mm.
ENVELOPE = dict(depth=(50.0, 150.0), x_drop=(150.0, 290.0), shift=tuple(CG.DOCK_BAND_MM), lateral=(-15.0, 15.0),
                height=(60.0, 120.0), along_jaw=tuple(CG.ALONG_JAW_MM), across_max=CG.ACROSS_MAX_MM,
                z_pick=(300.0, 900.0), sag_empty=(0.0, 20.0), sag_loaded=(0.0, 20.0))

HERE = os.path.dirname(os.path.abspath(__file__))


class ChainError(Exception):
    def __init__(self, reason, detail=''):
        super().__init__('%s: %s' % (reason, detail))
        self.reason, self.detail = reason, detail


@dataclass
class Step:
    kind: str                   # 'stage' (target m) | 'lift' (target m) | 'arm' (path: list of 5-joint lists, rad)
                                # | 'grip' (target 'open' | 'close' | 'stow')
    seg: str                    # IN1 .. U3 (phase grouping and logs)
    label: str
    target: object
    holding: bool = False       # item in the jaws during this step

    def summary(self):
        if self.kind == 'arm':
            return '%s arm %d pts' % (self.seg, len(self.target))
        return '%s %s %s' % (self.seg, self.kind, self.target if isinstance(self.target, str) else
                             '%.4f' % self.target)


@dataclass
class PickRequest:
    """Everything in CAD mm. depth = item centre behind the (measured) face; lateral = item y - (-110)."""
    board_top: float            # measured board top z (shelf map)
    depth: float
    x_drop: float
    shift: float = 0.0          # measured face x - 420 (R8 band -10..+5)
    lateral: float = 0.0
    height: float = 100.0      # item height (default: + the 10 mm sag allowance stays inside the verified 120)
    along_jaw: float = 55.0     # item size along CAD X (d; pad-thickness direction - legacy name, NOT the jaw axis)
    across: float = 60.0        # item size along CAD Y (w) = the JAW axis (close-out CR-SO100-SIM1: <= 60, was 66 default)
    sag_empty: float = 0.0      # R7: TCP droop without the item (added to the commanded grasp z)
    sag_loaded: float = 10.0    # R7: TCP droop with the item (added to the item clearance); 10 until measured

    @property
    def item_clear(self):
        return ITEM_CLEAR + self.sag_loaded

    @property
    def z_pick(self):
        return self.board_top - BOARD_TO_LIFT

    @property
    def face(self):
        return FACE_NOM + self.shift

    def grasp(self):
        return np.array([self.face + self.depth, Y0 + self.lateral - GAP_AIM_MM,
                         self.board_top + self.height - GRIP_BELOW_TOP + self.sag_empty])

    def drop_z(self):
        return LIP_TOP + self.item_clear + (self.height - GRIP_BELOW_TOP)

    def drop_y(self):
        """Release line: the item lands 5 mm inside the -Y wall (y -200): y = -195 + across/2 (B_final 1.5)."""
        return -195.0 + self.across / 2.0


@dataclass
class Chain:
    request: PickRequest
    steps: list = field(default_factory=list)
    r_g: float = 0.0
    r_c: float = 0.0
    q_grasp: list = None
    release: dict = None
    max_jump: float = 0.0
    n_ik: int = 0

    def by_seg(self, *prefixes):
        return [s for s in self.steps if any(s.seg.startswith(p) for p in prefixes)]


def check_envelope(req: PickRequest, lift_range_mm=(300.0, 960.0)):
    E = ENVELOPE
    for key, val in (('depth', req.depth), ('x_drop', req.x_drop), ('shift', req.shift), ('lateral', req.lateral),
                     ('height', req.height), ('z_pick', req.z_pick), ('sag_empty', req.sag_empty),
                     ('sag_loaded', req.sag_loaded)):
        lo, hi = E[key]
        if not (lo - 1e-6 <= val <= hi + 1e-6) or not math.isfinite(val):
            raise ChainError('outside_envelope', '%s %.1f mm outside the verified %.0f..%.0f' % (key, val, lo, hi))
    if req.height + req.sag_loaded > E['height'][1] + 1e-6:
        raise ChainError('too_tall', 'item %.0f mm + R7 loaded sag %.0f mm > %.0f (lift-out / drop reach)' % (
            req.height, req.sag_loaded, E['height'][1]))
    if req.along_jaw > E['along_jaw'][1] + 1e-6:
        raise ChainError('too_wide', 'item %.0f mm along the jaws > %.0f' % (req.along_jaw, E['along_jaw'][1]))
    if req.along_jaw < E['along_jaw'][0] - 1e-6:
        raise ChainError('too_thin', 'item %.0f mm along the jaws < %.0f' % (req.along_jaw, E['along_jaw'][0]))
    if req.across > E['across_max'] + 1e-6:
        raise ChainError('too_wide', 'item %.0f mm across > %.0f' % (req.across, E['across_max']))
    if not (lift_range_mm[0] - 1e-6 <= req.z_pick <= lift_range_mm[1] + 1e-6):
        raise ChainError('out_of_lift_range', 'pick lift %.0f mm outside %.0f..%.0f' % (req.z_pick, *lift_range_mm))


def load_verified(path=None):
    path = path or _share('config', 'verified_chains.json')
    with open(path) as f:
        return json.load(f)


def _share(*p):
    cands = [os.path.join(HERE, '..', *p)]
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.insert(0, os.path.join(get_package_share_directory('autocart_so100'), *p))
    except Exception:  # noqa: BLE001
        pass
    for c in cands:
        if os.path.exists(c):
            return os.path.abspath(c)
    return os.path.abspath(cands[-1])


class ChainBuilder:
    def __init__(self, kin: So100Kinematics = None, verified=None, q_stow=None, q_stow_cmd=None,
                 r1_max_mm=CG.R1_MAX_MM, tcp_z_max_mm=CG.TCP_Z_MAX_MM):
        self.K = kin or So100Kinematics()
        self.V = verified if verified is not None else load_verified()
        # IN3a starts from the contact pose (the arm sits on the pad); U3 ends at the commanded stow (preload)
        self.q_stow = np.array(q_stow if q_stow is not None else CG.STOW_Q, float)[:5]
        self.q_stow_cmd = np.array(q_stow_cmd if q_stow_cmd is not None else CG.STOW_CMD_Q, float)[:5]
        self.r1_max_mm, self.tcp_z_max_mm = float(r1_max_mm), float(tcp_z_max_mm)
        # pre-grasp seeds from the verified chains (IN3a 'to' = pre-grasp joints), keyed by shelf / depth / shift
        self.seeds = []
        for c in self.V['chains']:
            if not c.get('ok'):
                continue
            for s in c['segments']:
                if s['seg'].startswith('IN3a'):
                    self.seeds.append((c['shelf'], float(c['depth']), float(c['shift']), np.array(s['to'], float)))

    # ------------------------------------------------------------------ IK helpers (paths_b.ik_step / ik_fresh)
    def _ik_step(self, target, q_prev, r, z):
        s = self.K.ik(target, DOWN, r, z, q_prev, jaw_axis=JAW_X)
        jump = float(np.max(np.abs(s['q'] - np.asarray(q_prev)[:5])))
        ok = s['pos_err_mm'] < 1.0 and s['dir_err_deg'] < 2.0 and jump < JUMP_RAD
        return ok, s, jump

    def _seed_pre(self, req):
        shelf = 'high' if req.z_pick > 550.0 else 'low'
        cands = [x for x in self.seeds if x[0] == shelf] or self.seeds
        cands.sort(key=lambda x: (abs(x[1] - req.depth) + 2.0 * abs(x[2] - req.shift)))
        return [c[3] for c in cands[:3]]

    def _fresh_pre(self, pre, r_g, Z, req):
        best = None
        for seed in self._seed_pre(req):
            s = self.K.ik(pre, DOWN, r_g, Z, seed, jaw_axis=JAW_X)
            if s['pos_err_mm'] < 1.0 and s['dir_err_deg'] < 2.0 and s['q'][4] >= 0.0:   # positive wrist-roll family
                d = float(np.max(np.abs(s['q'] - seed)))
                if best is None or d < best[0]:
                    best = (d, s['q'])
        if best is None:
            raise ChainError('ik_failed', 'no top-down pre-grasp solution (positive roll) at %s' % np.round(pre, 1))
        if best[0] > 0.6:
            raise ChainError('ik_branch', 'pre-grasp joints %.2f rad from the verified chain' % best[0])
        return best[1]

    # ------------------------------------------------------------------ chain
    def build(self, req: PickRequest, lift_range_mm=(300.0, 960.0)):
        check_envelope(req, lift_range_mm)
        C = Chain(request=req)
        K = self.K
        Z = req.z_pick
        r_g = min(R_MAX, R_MAX + req.shift)          # docked too close: stop the stage short (arm pose stays nominal)
        C.r_g = r_g
        grasp = req.grasp()
        pre = grasp + np.array([0.0, 0.0, PRE_UP])
        qp = self._fresh_pre(pre, r_g, Z, req)
        st = dict(q=self.q_stow.copy(), r=0.0, z=Z_DROP_LIFT)

        def stage(seg, label, r, holding=False):
            C.steps.append(Step('stage', seg, label, r / 1000.0, holding))
            st['r'] = r

        def lift(seg, label, z, holding=False):
            if st['r'] > R_MID + 1e-6:
                raise ChainError('guard', 'lift move at r %.0f > %.0f' % (st['r'], R_MID))
            C.steps.append(Step('lift', seg, label, z / 1000.0, holding))
            st['z'] = z

        def grip(seg, label, what, holding=False):
            C.steps.append(Step('grip', seg, label, what, holding))

        def joint(seg, label, q1, holding=False):
            q0 = st['q']
            n = max(1, int(math.ceil(float(np.max(np.abs(q1 - q0))) / STEP_RAD)))
            path = [list(map(float, q0 + (q1 - q0) * k / n)) for k in range(1, n + 1)]
            C.steps.append(Step('arm', seg, label, path, holding))
            st['q'] = np.array(q1, float)

        def cart(seg, label, target, holding=False):
            p0 = K.tcp_world(st['q'], st['r'], st['z'])[0]
            target = np.asarray(target, float)
            n = max(1, int(math.ceil(np.linalg.norm(target - p0) / STEP_MM)))
            path, q = [], st['q']
            for k in range(1, n + 1):
                ok, s, jump = self._ik_step(p0 + (target - p0) * k / n, q, st['r'], st['z'])
                C.n_ik += 1
                C.max_jump = max(C.max_jump, jump)
                if not ok or s['q'][4] < -1e-6:
                    raise ChainError('ik_failed', '%s sample %d/%d: %.1f mm / %.1f deg / jump %.2f rad' % (
                        seg, k, n, s['pos_err_mm'], s['dir_err_deg'], jump))
                q = s['q']
                path.append(list(map(float, q)))
            C.steps.append(Step('arm', seg, label, path, holding))
            st['q'] = np.array(q, float)

        def comp(seg, label, r_to, holding=True):
            """Stage back with the TCP held still: alternating COMP_STEP_MM stage steps (first) and arm corrections."""
            p0 = K.tcp_world(st['q'], st['r'], st['z'])[0]
            r0 = st['r']
            n = max(1, int(math.ceil(abs(r_to - r0) / COMP_STEP_MM)))
            q = st['q']
            for k in range(1, n + 1):
                rr = r0 + (r_to - r0) * k / n
                ok, s, jump = self._ik_step(p0, q, rr, st['z'])
                C.n_ik += 1
                C.max_jump = max(C.max_jump, jump)
                if not ok or s['q'][4] < -1e-6:
                    raise ChainError('ik_failed', '%s step %d/%d' % (seg, k, n))
                stage(seg, '%s (%d/%d stage)' % (label, k, n), rr, holding)
                q = s['q']
                C.steps.append(Step('arm', seg, '%s (%d/%d arm)' % (label, k, n), [list(map(float, q))], holding))
                st['q'] = np.array(q, float)

        # ---- inbound (empty)
        stage('IN1', 'extend r 0->150 (stowed)', R_MID)
        if abs(Z - Z_DROP_LIFT) > 0.5:
            lift('IN2', 'lift 300->%.0f (stowed, r 150)' % Z, Z)
        joint('IN3a', 'joint move stow->pre-grasp (r 150)', qp)
        grip('IN3a', 'open at r 150', 'open')
        stage('IN3b', 'extend r 150->%.0f at hover height' % r_g, r_g)
        cart('IN4', 'descend 80 to the grasp', grasp)
        C.q_grasp = list(map(float, st['q']))
        grip('G', 'close', 'close', True)
        # ---- loaded
        lift_to = Z + NOSE_TOP_REL + req.item_clear + (req.height - GRIP_BELOW_TOP)   # item bottom clear of the nose top
        off = grasp[0] - (PAN_X0 + r_g)
        top = max(lift_to, grasp[2] + PRE_UP)
        cart('L1liftoff', 'lift-off 10 (slip test)', grasp + [0.0, 0.0, 10.0], True)
        if off < OFFSET_MIN:                                     # front row: the item is over the nose x range
            cart('L1a', 'lift item 80', grasp + [0.0, 0.0, PRE_UP], True)
            comp('L1b', 'stage back, item held still', r_g - (OFFSET_MIN - off), True)
            cart('L1c', 'lift item clear of the nose top', [grasp[0], grasp[1], top], True)
        else:
            cart('L1', 'lift item clear of the nose top', [grasp[0], grasp[1], top], True)
        r_c = float(np.clip(req.x_drop - PAN_X0 - OFFSET_DROP, 0.0, R_MID))   # <= 150: the lift (L3) may move
        C.r_c = r_c
        if abs(st['z'] - Z_DROP_LIFT) > 0.5:
            # high shelf: lower with the item OFFSET_MIN-retracted (as verified: a deep item at r 150 passes the 850
            # board at 6 mm), then run the stage out to the drop r_c at z 300 (L3b)
            r_l = min(r_c, float(np.clip(req.x_drop - PAN_X0 - OFFSET_MIN, 0.0, R_MAX)))
            stage('L2', 'retract r -> %.0f' % r_l, r_l, True)
            lift('L3', 'lower lift %.0f->300' % st['z'], Z_DROP_LIFT, True)
            if r_c > r_l + 0.5:
                stage('L3b', 'stage out r -> %.0f (drop legs <= %.0f ahead of the pan)' % (r_c, OFFSET_DROP), r_c, True)
        else:
            stage('L2', 'retract r -> %.0f' % r_c, r_c, True)
        p_now = K.tcp_world(st['q'], st['r'], st['z'])[0]
        dz, dy = req.drop_z(), req.drop_y()
        cart('L4', 'out to y %.0f (x -> drop x)' % DROP_Y_OUT, [req.x_drop, DROP_Y_OUT, p_now[2]], True)
        cart('L5', 'lower outboard to TCP z %.0f' % dz, [req.x_drop, DROP_Y_OUT, dz], True)
        cart('L6', 'slide in to y %.0f (release)' % dy, [req.x_drop, dy, dz], True)
        C.release = dict(q=list(map(float, st['q'])), r=st['r'], x=req.x_drop, y=dy, z=dz)
        grip('R', 'release', 'open', True)
        # ---- empty return
        cart('U1', 'up 120 (empty, jaws open)', [req.x_drop, dy, dz + U1_UP])
        grip('U1', 'close jaws for the stow', 'stow')
        stage('U2', 'retract r -> 0', 0.0)
        joint('U3', 'joint move to stow', self.q_stow_cmd)
        self._check_r1(C)
        return C

    def _check_r1(self, C):
        """R1 on every arm sample with the lift / stage at that step (the driver re-checks; this refuses at LOOK)."""
        r, z = 0.0, Z_DROP_LIFT
        for s in C.steps:
            if s.kind == 'stage':
                r = 1000.0 * s.target
            elif s.kind == 'lift':
                z = 1000.0 * s.target
            elif s.kind == 'arm':
                for q in s.target:
                    h = self.K.shoulder_tcp_horizontal_mm(list(q) + [0.0])
                    zt = self.K.tcp_world(q, r, z)[0][2]
                    if h > self.r1_max_mm + 1e-6:
                        raise ChainError('workspace', '%s: TCP %.0f mm from the shoulder > %.0f (R1)' % (
                            s.seg, h, self.r1_max_mm))
                    if zt > self.tcp_z_max_mm + 1e-6:
                        raise ChainError('workspace', '%s: TCP z %.0f mm > %.0f (R1; item %.0f mm tall, item clearance '
                                         '%.0f mm)' % (s.seg, zt, self.tcp_z_max_mm, C.request.height,
                                                       C.request.item_clear))


# ---------------------------------------------------------------------------------------------------- phase groups
PHASE_SEGS = {          # mission phase -> chain segments (the mission state list is frozen; segments map onto it)
    'LIFT': ('IN1', 'IN2'),
    'REACH': ('IN3a', 'IN3b'),
    'GRIP': ('IN4', 'G'),
    'VERIFY': ('L1liftoff',),
    'RETRACT': ('L1a', 'L1b', 'L1c', 'L1', 'L2'),
    'LOWER': ('L3', 'L3b'),
    'DROP': ('L4', 'L5', 'L6', 'R', 'U1', 'U2', 'U3'),
}


def steps_for_phase(chain: Chain, phase):
    segs = PHASE_SEGS[phase]
    out = []
    for s in chain.steps:
        if s.seg in segs:
            out.append(s)
    return out

"""AutoCart design study B_final - SO-ARM100 follower arm riding ON TOP of the telescoping-stage carrier (team owns the SO-100,
keeps the telescoping stage). Replaces the moving bar + elbow + forearm + SER0044 gripper.

Run (python3 with CadQuery 2.7 + VTK + scipy; writes only into this folder):
    PYTHONDONTWRITEBYTECODE=1 python3 robot_b.py               # analysis + renders -> renders/, results.json
    PYTHONDONTWRITEBYTECODE=1 python3 robot_b.py --no-render
    PYTHONDONTWRITEBYTECODE=1 python3 robot_b.py --step        # also one STEP per pose (SO-100 links as STL shells)

READ-ONLY use of cad/src/{spec,base,mast,head,arm,common}.py and cad/out/*_report.json.

LAYOUT (global AutoCart frame, mm: X right / shelf side, Y forward, Z up; z relative to z_arm unless stated):
  * Lift carriage, carriage face x -125, 4x M5 40x120 interface: UNCHANGED.
  * Telescoping stage = arm REV5 UNCHANGED where it matters: UNCUT 500 mm 2020 spine (x -120..380, z +78..+98), stage bracket,
    motor plate, NEMA 17 + 20T pulley, idler, GT2 belt, end cap + pads + nose, home switch, V-wheel carrier (4 wheels, S = 120,
    axles x -97/+23 + r), stops r -3 / 342, software 0..339. Belt drive and homing unchanged.
  * DELETED: moving bar 2020 x 215 (it only carried the elbow), elbow yoke/hub/servo/608s/stops, forearm, gripper frame, fingers,
    SER0044 gripper, wrist-cam mount, 10-way ribbon floor (3 parts) + ribbon bridge tray.
  * NEW: printed SO-100 DECK on top of the carrier (plate z +124..+132 over the spine and the top wheels, foot block on the carrier
    top between the wheels, 4x M5 + captive nuts); SO-100 base clamped on it with two printed clamp bars over its table-clamp lip.
    SO-100 upright (pan axis vertical), base bottom at z_arm + 132, pan axis at (41 + r, -110), pan 0 = arm toward +X (shelf).
  * REV2 (review 2026-11-22): the stage cable bundle (elec_sw.md: J12 4x 18 AWG + USB-C + ladder-B pair, flat-laced ~18 x 6) is a
    free-hanging SERVICE LOOP (L 330 mm) from a P-clip on the stage bracket's -Y face (x -40) to a P-clip under the deck's -Y
    overhang (x -88 + r); the spine's -Y face is now CLEAR (rolling loop and
    idc_fixed deleted), so the basket drop strip is y -200..-120 (80 mm). Carrier REPRINT: C-pocket / ledges / striker of the
    deleted bar cut off below z_arm + 52 (+ 4 M5 captive-nut bosses on the top edge for the deck). Printed bin FUNNEL LIP on the
    basket -Y rim (y -215..-200, z 204..219). Stage + deck + SO-100 base are now checked against the shelf (stage_shelf_clear).
    High-shelf lift FIXED at z_arm 840 (candidates >= 800 only).
  * SO-100 geometry + kinematics: vendor URDF + STL (TheRobotStudio/SO-ARM100 Simulation/SO100, Apache-2.0, ../vendor).
"""
import os, sys, json, math, time, argparse, warnings
warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(CAD, "src"))
sys.path.insert(0, HERE)
import numpy as np
import cadquery as cq
import spec
import so100_kin as K

OUTDIR = os.path.join(HERE, "renders")
os.makedirs(OUTDIR, exist_ok=True)
G = 9.81

# ------------------------------------------------------------------ B_final parameters
PAN_X0 = 41.0                        # SO-100 pan axis x at r = 0 (= carrier front face 41 + r)
ZB_OFF = 132.0                       # SO-100 base bottom = z_arm + 132 (deck plate z +124..+132; top wheels reach +120)
Y0 = spec.ARM_Y                      # -110
R_HARD = (-3.0, 342.0)               # REV5 stops unchanged
R_SOFT = (0.0, 339.0)                # REV5 software range unchanged
PAN_IN_BASE = np.array([0.0, -45.2, 0.0])   # URDF: shoulder_pan axis in the SO-100 base frame (mm)
# TCP in the URDF 'gripper' frame (m): 88 mm along the fingers (jaw tips at -106), 17 mm off the gripper axis toward the
# moving jaw (centre of a ~50 mm item held against the fixed jaw; same as cad/so100/so100_kin.py).
TCP_GRIP = np.array([-0.017, -0.088, 0.0])
APPROACH_GRIP = np.array([0.0, -1.0, 0.0])
JAWAXIS_GRIP = np.array([0.0, 0.0, 1.0])

# Masses. URDF link masses (each incl. its STS3215) as given; URDF base 1.0 kg is a placeholder -> SO-101 URDF printed base
# + base motor ~0.15 kg.
SO_BASE_MASS, SO_BASE_COM = 0.150, np.array([0.0, -0.025, 0.035])
SO_CABLES = 0.030
SO_CLAMPS = 0.040                    # 2 printed clamp bars + 4x M5
KGCM = 0.0980665
# STS3215 stall torque: vendor README (TheRobotStudio SO-ARM100): 7.4 V version 16.5 kg.cm at 6 V; 12 V version 30 kg.cm.
# Feetech/Seeed listing for the C001 7.4 V servo: 19.5 kg.cm at 7.4 V.
SERVOS = {
    "7.4V servo @7.4V (19.5 kg.cm)": 19.5 * KGCM,
    "7.4V servo @6.0V (16.5 kg.cm)": 16.5 * KGCM,
    "12V servo @12V (30 kg.cm)": 30.0 * KGCM,
}
HOT_DERATE = 0.85
PAYLOADS = (0.0, 0.35, 0.5)          # 0.35 = item cap (actuators.md); 0.5 = LOAD_REQ design payload

# Shelf / basket world boxes
SH = spec.SHELF
FACE = SH["front_face_x"]
BOARDS = [(FACE, FACE + SH["depth"], SH["y"][0] + 18, SH["y"][1] - 18, zt - SH["board_thk"], zt) for zt in SH["board_top_z"]]
UPRIGHTS = [(FACE, FACE + SH["depth"], SH["y"][0], SH["y"][0] + 18, 0, 1100), (FACE, FACE + SH["depth"], SH["y"][1] - 18, SH["y"][1], 0, 1100)]
BACKP = [(FACE + SH["depth"] - 6, FACE + SH["depth"], SH["y"][0] + 18, SH["y"][1] - 18, 0, 1100)]
BASKET = dict(x=(85.0, 325.0), y=(-200.0, -30.0), z=(114.0, 204.0))
CAN = dict(d=66.0, h=120.0)
LIP = (85.0, 325.0, -215.0, -200.0, 204.0, 219.0)          # REV2 printed funnel lip on the bin -Y rim (box envelope)
CAN_GRIP_BELOW_TOP = 20.0                                  # TCP 20 mm below the item top; item hangs h - 20 below the TCP
DROP_Z = LIP[5] + 20.0 + CAN["h"] - CAN_GRIP_BELOW_TOP     # REV2: can bottom 20 mm over the funnel-lip top (219) -> TCP 339
DROP_Y = -160.0                                            # REV2 release line (strip y -200..-120 with the spine face clear)
DROP_Y_OUT = -260.0                                        # REV2 outboard lowering line (sideways entry over the lip)
STAGE_SHELF_CLEAR = 10.0                                   # REV2: stage / deck / SO-100 base vs shelf boxes, mm
Z_HIGH_PICK = 800.0                                        # REV2: high-shelf lift = board top - 50 (same relative pose as the low shelf; nose 22 above the board)

_Rz90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])   # SO-100 base -Y (its front) -> world +X


def mount_T(r, z_arm):
    xp = PAN_X0 + r
    o = np.array([xp, Y0, z_arm + ZB_OFF]) - _Rz90 @ PAN_IN_BASE
    T = np.eye(4); T[:3, :3] = _Rz90 * 1000.0; T[:3, 3] = o
    return T


def q_from(v):
    return {n: float(x) for n, x in zip(K.JOINTS, list(v) + [0.0] * (6 - len(v)))}


def link_T_world(q, r, z_arm):
    Tl = K.fk(q)
    M = mount_T(r, z_arm)
    return {k: M @ v for k, v in Tl.items()}


def tcp_world(q, r, z_arm):
    Tw = link_T_world(q, r, z_arm)["gripper"]
    p = (Tw @ np.r_[TCP_GRIP, 1.0])[:3]
    a = Tw[:3, :3] @ APPROACH_GRIP; a /= np.linalg.norm(a)
    j = Tw[:3, :3] @ JAWAXIS_GRIP; j /= np.linalg.norm(j)
    return p, a, j


_MESH = {}


def mesh_points(link):
    if link not in _MESH:
        import vtk
        from vtk.util.numpy_support import vtk_to_numpy
        P = []
        for m in K.LINKS[link]["meshes"]:
            rd = vtk.vtkSTLReader(); rd.SetFileName(os.path.join(K.VEND, m)); rd.Update()
            P.append(vtk_to_numpy(rd.GetOutput().GetPoints().GetData()).astype(float))
        _MESH[link] = np.vstack(P)
    return _MESH[link]


MOVING_LINKS = ["shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]


def so_points_world(q, r, z_arm, stride=2, links=None):
    Tw = link_T_world(q, r, z_arm)
    out = {}
    for ln in (links or K.LINKS):
        P = mesh_points(ln)[::stride]
        T = Tw[ln]
        out[ln] = (T[:3, :3] @ P.T).T + T[:3, 3]
    return out


# ------------------------------------------------------------------ IK (5 DOF + the stage r and lift z as outer scan)
LIM = [(j["lo"], j["hi"]) for j in K.JOINTS_DEF][:5]
SEEDS = [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 1.5), (0, 1.6, -2.6, 1.0, 0.0),
         (0.5, 2.2, -1.2, -1.0, 0.0), (-0.5, 2.2, -1.2, -1.0, 0.0), (0, 0.8, -2.8, 0.8, 0.0), (0, 3.0, -0.6, -1.5, 0.0),
         (1.5, 1.8, -1.8, 0.0, 0.0), (-1.5, 1.8, -1.8, 0.0, 0.0), (0, 0.5, -0.5, -0.5, 0.0), (0, 1.0, -1.0, -2.0, 0.0),
         (0, 2.0, -2.0, 1.0, 1.57), (0, 1.5, -1.0, -1.2, 1.57)]


def ik(target, approach, r, z_arm, jaw_axis=None, seeds=None, w_dir=150.0, w_jaw=60.0):
    from scipy.optimize import least_squares
    target = np.asarray(target, float); approach = np.asarray(approach, float); approach /= np.linalg.norm(approach)

    def res(v):
        p, a, j = tcp_world(q_from(v), r, z_arm)
        out = list(p - target) + list(w_dir * (a - approach))
        if jaw_axis is not None:
            out.append(w_jaw * (1.0 - abs(float(np.dot(j, jaw_axis)))))
        return np.array(out)
    lo = np.array([l for l, h in LIM]); hi = np.array([h for l, h in LIM])
    sols = []
    for s in (seeds or [np.array(s) for s in SEEDS]):
        s = np.clip(np.asarray(s, float), lo + 1e-3, hi - 1e-3)
        try:
            R = least_squares(res, s, bounds=(lo, hi), xtol=1e-9, ftol=1e-9, max_nfev=3000)
        except Exception:
            continue
        p, a, j = tcp_world(q_from(R.x), r, z_arm)
        sols.append(dict(q=R.x, pos_err_mm=float(np.linalg.norm(p - target)),
                         dir_err_deg=float(math.degrees(math.acos(max(-1, min(1, float(np.dot(a, approach))))))),
                         jaw_dot=None if jaw_axis is None else float(np.dot(j, jaw_axis))))
    return sols


# ------------------------------------------------------------------ statics
def so_mass_items(q, r, z_arm, payload=0.0):
    Tw = link_T_world(q, r, z_arm)
    items = []
    for ln, L in K.LINKS.items():
        m, c = (SO_BASE_MASS, SO_BASE_COM) if ln == "base" else (L["mass"], np.array(L["com"]))
        items.append((f"so100/{ln}", m, (Tw[ln] @ np.r_[c, 1.0])[:3]))
    items.append(("so100/cables", SO_CABLES, (Tw["lower_arm"] @ np.r_[0, 0, 0.05, 1.0])[:3]))
    items.append(("so100/clamp bars + M5", SO_CLAMPS, (Tw["base"] @ np.r_[0, -0.02, 0.005, 1.0])[:3]))
    if payload:
        items.append(("payload", payload, tcp_world(q, r, z_arm)[0]))
    return items


DOWN = {"shoulder_pan": ["shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"],
        "shoulder_lift": ["upper_arm", "lower_arm", "wrist", "gripper", "jaw"],
        "elbow_flex": ["lower_arm", "wrist", "gripper", "jaw"], "wrist_flex": ["wrist", "gripper", "jaw"],
        "wrist_roll": ["gripper", "jaw"], "gripper": ["jaw"]}


def joint_torques(q, r, z_arm, payload=0.0):
    """Static gravity torque (N.m) about each SO-100 joint axis (world gravity -Z), payload at the TCP."""
    q = dict(q)
    jf, _ = K.joint_frames(q)
    M = mount_T(r, z_arm)
    Tw = link_T_world(q, r, z_arm)
    p_tcp = tcp_world(q, r, z_arm)[0]
    out = {}
    for jn, links in DOWN.items():
        pj = (M @ np.r_[jf[jn][0], 1.0])[:3]
        aj = _Rz90 @ jf[jn][1]; aj /= np.linalg.norm(aj)
        tau = np.zeros(3)
        for ln in links:
            c = (Tw[ln] @ np.r_[np.array(K.LINKS[ln]["com"]), 1.0])[:3]
            tau += np.cross((c - pj) / 1000.0, np.array([0, 0, -K.LINKS[ln]["mass"] * G]))
        if payload and jn != "gripper":
            tau += np.cross((p_tcp - pj) / 1000.0, np.array([0, 0, -payload * G]))
        out[jn] = float(np.dot(tau, aj))
    return out


def worst_joint(q, r, z_arm, pl):
    t = joint_torques(q, r, z_arm, pl)
    n = max(("shoulder_lift", "elbow_flex", "wrist_flex"), key=lambda k: abs(t[k]))
    return n, abs(t[n]), t


def max_payload(q, r, z_arm, stall, sf):
    lo_, hi_ = 0.0, 3.0
    for _ in range(30):
        mid = (lo_ + hi_) / 2
        if stall * HOT_DERATE / worst_joint(q, r, z_arm, mid)[1] >= sf:
            lo_ = mid
        else:
            hi_ = mid
    return round(lo_, 3)


# ------------------------------------------------------------------ robot geometry (team modules, read-only)
_SUB = {}


def static_subs():
    if "base" not in _SUB:
        import base, head
        _SUB["base"] = base.parts(dict(spec.DEFAULT_POSE))
        _SUB["head"] = head.parts(dict(spec.DEFAULT_POSE, pan_deg=0.0))
    return _SUB["base"], _SUB["head"]


def mast_parts(z_arm):
    import mast
    k = ("mast", round(z_arm, 1))
    if k not in _SUB:
        _SUB[k] = mast.parts(dict(spec.DEFAULT_POSE, z_arm=z_arm))
    return _SUB[k]


KEEP_FIXED = {"spine_2020", "stage_bracket", "motor_plate", "pad_rear", "nema17", "gt2_pulley_20t", "gt2_idler", "gt2_belt_6mm",
              "end_cap", "pad_front", "bumper_nose", "idc_fixed", "limit_switch", "limit_switch_lever"}
KEEP_MOVING = {"carrier", "axle_strip_top", "axle_strip_bottom", "wheel_front_top", "wheel_rear_bottom", "wheel_front_bottom",
               "wheel_rear_top", "axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "belt_clamp"}
DELETED = ["bar_2020", "ribbon_floor_1", "ribbon_floor_2", "ribbon_floor_3", "ribbon_bridge_tray", "elbow_yoke", "elbow_strip",
           "servo_elbow", "bearing_608_upper", "bearing_608_lower", "elbow_axle", "stop_0deg", "stop_180deg", "stop_sleeve_0deg",
           "stop_sleeve_180deg", "switch_block", "elbow_switch", "elbow_switch_lever", "gripper_board", "yoke_cables", "elbow_hub",
           "elbow_horn", "striker_m5", "forearm_2020", "gripper_frame", "servo_ser0044", "wristcam", "cam_spacers", "servo_lead",
           "servo_feedback_lead", "usb_wrist_local", "finger_root_fixed", "finray_fixed", "finger_root_driven", "finray_driven"]
DELETED += ["so100_bus_loop (rev1 rolling loop on the spine -Y face)"]
# REV3: idc_fixed is KEPT - it is J15 ARM-SIG, the shared module connector on the stage-bracket cheek (elec REV C4).
# REV3 (two-module decision, spec.py ARM MODULE DECISION 2026-11-22): "DELETED" now means "NOT FITTED while END_EFFECTOR = so100".
# Those parts are the ELBOW MODULE (fallback, cad/src/arm.py REV5.1) and stay designed, printed and ordered. The carrier is SHARED:
# the REV5.1 carrier UNCUT (C-pocket, ledges, rib and the stage HOME-SWITCH STRIKER at z +30..+40 all kept; the rev2 cut below
# z_arm + 52 also removed the home striker) + one DECK BOSS block on the +Y face of the web for the deck's 4x M5 captive nuts.
NOT_FITTED_SO100 = list(DELETED)
CARRIER_CUT_Z = None                 # REV3: no cut (shared carrier). rev2 value was 52.0 (it removed the home striker)
# REV3 deck boss block on the carrier's +Y web face (z rel. z_arm). Clear of the bridge-seat notch (x -75..-35), the ribbon groove
# (x -66..-45 with tie slots), the front top-wheel boss (x 14..32), the belt upper run (z <= 95), the belt clamp (z <= 91) and,
# at r 325..342, the fixed end-cap idler arm / belt guard (y -85..-63.5, top z 98) that the boss passes over.
# 4x M5 x 12 vertical, captive nuts in side-entry pockets z +105..+109 (7 mm below the top), pitch 22 (X) x 14 (Y): >= 4 mm wall.
DECK_BOSS = (-31.0, 8.0, -88.0, -60.0, 103.0, 116.0)   # REV3: 4 mm to the bridge tray (x -35), 5 mm over the end-cap idler arm (z 98)
DECK_BOLTS = [(x, y) for x in (-23.0, -1.0) for y in (-81.0, -67.0)]
NOSE_TIP_X = 397.0                   # REV2: shortened TPU nose (end cap face 392 + 5 mm); 23 mm short of the shelf face
ARM_REPORT = json.load(open(os.path.join(CAD, "out", "arm_report.json")))
ARM_MASS = {p["name"]: p["mass_kg"] for p in ARM_REPORT["parts"]}


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


_ST = {}


def deck_local():
    """Printed PETG deck (r = 0, z rel. z_arm). Plate under the whole SO-100 base footprint (base x -29..67, y -165.5..-54.5 at
    r = 0) extended back over the carrier; foot block on the carrier top (z 116) between the top wheels (x -85..+11); front
    gusset down the carrier front face. 4x M5 vertical through the foot into captive nuts in the carrier top (carrier reprint)."""
    if "deck" not in _ST:
        plate = _box(-95.0, 74.0, -170.0, -50.0, 124.0, ZB_OFF)
        foot = _box(-80.0, 8.0, -98.0, -60.0, 116.0, 124.0)          # REV3: covers the deck boss block (x -33..8, y -88..-60)
        gusset = _box(41.0, 49.0, -98.0, -68.0, 86.0, 124.0)        # bears on the carrier front face (x 41)
        lip = _box(-34.0, -28.0, -170.0, -50.0, ZB_OFF, ZB_OFF + 10.0)   # rear locating lip behind the SO-100 base
        side = _box(-28.0, 30.0, -170.0, -166.0, ZB_OFF, ZB_OFF + 10.0)  # REV3 side stop on the base -Y edge (y -165.5): datum corner
        _ST["deck"] = plate.union(foot).union(gusset).union(lip).union(side)
    return _ST["deck"]


# REV2 SO-100 bus lead: free-hanging service loop between two P-clips (z relative to z_arm)
LEAD_L = 330.0                                        # chord at r 342 is 295 mm -> 35 mm slack at the hard stop
LEAD_FIX = np.array([-40.0, -157.0, 100.0])           # P-clip on the stage bracket -Y face (fixed; bracket face y -146)
LEAD_MOV0 = np.array([-88.0, -160.0, 122.0])          # P-clip under the deck -Y overhang (moves with r)
LEAD_R = 9.0                                          # half of the 18 mm bundle width (width along Y, bends in the X-Z plane)
LEAD_BEND = 25.0                                      # elec_sw.md minimum bend radius: the real U is >= 50 mm wide
LEAD_SWING = 25.0                                     # clearance kept for swing while driving


def _catenary(P1, P2, L, n=60):
    """Points of a hanging cable of length L between P1, P2 (3D, z up). Shape solved in the vertical plane through P1, P2."""
    from scipy.optimize import brentq
    d = P2[:2] - P1[:2]; h = max(float(np.linalg.norm(d)), 0.5); e = d / h if np.linalg.norm(d) > 1e-9 else np.array([1.0, 0.0])
    v = float(P2[2] - P1[2])
    k = math.sqrt(max(L * L - v * v, (h * 1.0001) ** 2))
    f = lambda la: 2 * math.exp(la) * math.sinh(h / (2 * math.exp(la))) - k
    la = brentq(f, math.log(h / 2 / 700.0), math.log(1e6))
    a = math.exp(la)
    # z(u) = a cosh((u - u0)/a) + c ; through (0, z1), (h, z2)
    u0 = h / 2 - a * math.asinh(v / (2 * a * math.sinh(h / (2 * a))))
    c = P1[2] - a * math.cosh(-u0 / a)
    u = np.linspace(0, h, n)
    z = a * np.cosh((u - u0) / a) + c
    pts = np.c_[P1[0] + e[0] * u, P1[1] + e[1] * u, z]
    return pts


def bus_lead_points(r, z_arm, n=60):
    """Centreline of the hanging loop (catenary). Envelopes add LEAD_R and widen the bottom by LEAD_BEND in X (stiff bundle)."""
    P1 = LEAD_FIX + np.array([0, 0, z_arm]); P2 = LEAD_MOV0 + np.array([r, 0, z_arm])
    P = _catenary(P1, P2, LEAD_L, n)
    zb = P[:, 2].min()
    low = P[:, 2] < zb + LEAD_BEND
    xm = P[low, 0].mean()
    extra = np.array([[xm - LEAD_BEND, P[low, 1].mean(), zb + LEAD_BEND], [xm + LEAD_BEND, P[low, 1].mean(), zb + LEAD_BEND]])
    return np.vstack([P, extra])


def stage_parts0():
    """Stage parts at r = 0, z_arm = 0: [(name, prov, wp, moving)]."""
    if "p0" not in _ST:
        import arm
        out = []
        for n, prov, wp in arm._parts_at(0.0, 0.7, 0.0, 0.0, with_ribbon=False, with_fasteners=False):
            if n in KEEP_FIXED:
                if n == "bumper_nose":               # REV2 reprint: TPU nose 15 -> 5 mm deep (tip x 407 -> 397)
                    wp = wp.cut(_box(NOSE_TIP_X, 600.0, -300.0, 100.0, -100.0, 300.0))
                out.append((n, prov, wp, False))
            elif n in KEEP_MOVING:
                if n == "carrier":                   # REV3 shared carrier: REV5.1 uncut + deck boss block
                    if CARRIER_CUT_Z is not None:
                        wp = wp.cut(_box(-300.0, 300.0, -300.0, 100.0, -100.0, CARRIER_CUT_Z))
                    wp = wp.union(_box(*DECK_BOSS))
                out.append((n, prov, wp, True))
        out.append(("so100_deck", "printed", deck_local(), True))
        _ST["p0"] = out
    return _ST["p0"]


def stage_parts(r, z_arm):
    return [(n, prov, wp.translate((r if mv else 0.0, 0, z_arm))) for n, prov, wp, mv in stage_parts0()]


def stage_mass_items(r, z_arm):
    items = []
    for n, prov, wp, mv in stage_parts0():
        sh = wp.val()
        c = sh.Center(); c = np.array([c.x + (r if mv else 0.0), c.y, c.z + z_arm])
        if n == "so100_deck":
            m = sh.Volume() * 1.27e-3 * 0.75 / 1000.0
        else:
            m = ARM_MASS.get(n, 0.0)
        items.append((f"stage/{n}", m, c, mv))
    items.append(("stage/cable service loop (J12 + USB-C + ladder B)", 0.06, np.array([-64.0 + r / 2, -158.0, z_arm + 30.0]), True))
    items.append(("stage/fasteners fixed (lumped)", 0.050, np.array([-60.0, Y0, z_arm + 60]), False))
    items.append(("stage/fasteners moving (lumped)", 0.030, np.array([-30.0 + r, Y0, z_arm + 90]), True))
    return items


# ------------------------------------------------------------------ non-arm robot mass (current reports)
def _rep(s):
    return json.load(open(os.path.join(CAD, "out", f"{s}_report.json")))


BASE_R, MAST_R, HEAD_R = _rep("base"), _rep("mast"), _rep("head")
CARR_KG = MAST_R["carriage"]["mass_kg"]


def nonarm_items(z_arm):
    mc = np.array(MAST_R["cg_global_mm"], float); mc[2] += CARR_KG * (z_arm - 600.0) / MAST_R["total_mass_kg"]
    return [("base", BASE_R["total_mass_kg"], np.array(BASE_R["cg_global_mm"], float)),
            ("mast (+lift carriage at z_arm)", MAST_R["total_mass_kg"], mc),
            ("head", HEAD_R["total_mass_kg"], np.array(HEAD_R["cg_global_mm"], float)),
            ("SO-100 servo supply: buck + bus adapter (tray, est.)", 0.10, np.array([60.0, 60.0, 130.0]))]


def cg(items):
    M = sum(i[1] for i in items)
    return M, np.sum([i[1] * np.asarray(i[2]) for i in items], axis=0) / M


POLY_STOCK = dict(name="base rev G (rear centre caster)", pts=[(190, 0), (0, -160), (-190, 0)], names=["R wheel", "rear caster", "L wheel"])
POLY_CC = dict(name="rear corner casters (spec recommendation)", pts=[(190, 0), (150, -170), (-150, -170), (-190, 0)],
               names=["R wheel", "R corner caster", "L corner caster", "L wheel"])


def stability(items, z_push, poly):
    M, c = cg(items)
    P = poly["pts"]; nm = poly["names"]; n = len(P)
    rows = []
    for i in range(n):
        a, b = np.array(P[i], float), np.array(P[(i + 1) % n], float)
        kind = "front (nods onto the catch caster)" if (nm[i].endswith("wheel") and nm[(i + 1) % n].endswith("wheel")) else "tip edge"
        e = b - a; nrm = np.array([e[1], -e[0]]) / np.linalg.norm(e)
        if float(np.dot(np.mean(np.array(P, float), axis=0) - a, nrm)) > 0:
            nrm = -nrm
        m = float(-np.dot(c[:2] - a, nrm))
        rows.append(dict(edge=f"{nm[i]} - {nm[(i + 1) % n]}", kind=kind, margin_mm=round(m, 1),
                         push_N_at_tcp=round(M * G * m / max(z_push, 1.0), 1)))
    w = min([r_ for r_ in rows if r_["kind"] == "tip edge"], key=lambda r_: r_["push_N_at_tcp"])
    return dict(mass_kg=round(M, 3), cg_mm=[round(float(x), 1) for x in c], weakest=w)


def carriage_moment(items, x_ref=spec.CARRIAGE_FACE_X):
    M = sum(m * G * (c[0] - x_ref) / 1000.0 for _, m, c in items)
    return dict(M_Nm=round(M, 2), lift_wheel_N=round(M / 0.160 / 2, 1))


def carrier_wheel_loads(moving_items, r):
    """arm.py convention: front-top W (S + d)/S, rear-bottom W d/S, d = CG ahead of the front axle (x 23 + r); torsion about X
    from the lateral CG offset, reacted by the top/bottom wheel rows 39.4 mm apart."""
    W = sum(m for _, m, _ in moving_items) * G
    _, c = cg(moving_items)
    S = 120.0; xf = 23.0 + r; d = c[0] - xf
    Mx = sum(m * G * (cc[1] - Y0) / 1000.0 for _, m, cc in moving_items)
    return dict(W_N=round(W, 1), d_mm=round(d, 1), front_top_N=round(W * (S + d) / S, 1), rear_bottom_N=round(W * d / S, 1),
                torsion_Nm=round(Mx, 2), lateral_per_wheel_N=round(abs(Mx) / 0.0394 / 2, 1))


# ------------------------------------------------------------------ clearance: boxes (fast, for IK screening)
def _box_sd(P, b):
    lo = np.array([b[0], b[2], b[4]]); hi = np.array([b[1], b[3], b[5]])
    c = (lo + hi) / 2; h = (hi - lo) / 2
    q = np.abs(P - c) - h
    return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(np.max(q, axis=1), 0)


def robot_boxes(r, z_arm):
    out = []
    if "bb" not in _ST:
        _ST["bb"] = [(n, wp.val().BoundingBox(), mv) for n, prov, wp, mv in stage_parts0()]
    for n, b, mv in _ST["bb"]:
        dx = r if mv else 0.0
        out.append((f"stage/{n}", (b.xmin + dx, b.xmax + dx, b.ymin, b.ymax, b.zmin + z_arm, b.zmax + z_arm)))
    out += [("mast column", (-185.0, -145.0, -120.0, -100.0, 110.0, 1110.0)),
            ("head pan envelope (r 130)", (-295.0, -35.0, -215.0, 45.0, 1080.0, 1300.0)),
            ("lift carriage + adapter", (-190.0, -125.0, -180.0, -60.0, z_arm - 90.0, z_arm + 90.0)),
            ("base electronics tray / laptop", (-200.0, 200.0, -205.0, 245.0, 0.0, 160.0))]
    return out


def env_boxes(r, z_arm, include_basket=True):
    B = [("shelf board z350", BOARDS[0]), ("shelf board z850", BOARDS[1]), ("shelf upright -Y", UPRIGHTS[0]),
         ("shelf upright +Y", UPRIGHTS[1]), ("shelf back", BACKP[0]), ("floor", (-2000, 2000, -2000, 2000, -100, 0))]
    if include_basket:
        B.append(("basket (solid to rim z 204)", (BASKET["x"][0], BASKET["x"][1], BASKET["y"][0], BASKET["y"][1], 0.0, BASKET["z"][1])))
    B.append(("bin funnel lip (-Y rim)", LIP))
    return B + robot_boxes(r, z_arm)


def shelf_boxes():
    """Shelf boards / uprights / back, read at call time (poses_b.py shifts them for the docking study)."""
    return [("shelf board z350", BOARDS[0]), ("shelf board z850", BOARDS[1]), ("shelf upright -Y", UPRIGHTS[0]),
            ("shelf upright +Y", UPRIGHTS[1]), ("shelf back", BACKP[0])]


def _bb_dist(a, b):
    """Signed distance between two axis-aligned boxes (x0, x1, y0, y1, z0, z1): > 0 gap, < 0 penetration depth."""
    g = [max(a[2 * i] - b[2 * i + 1], b[2 * i] - a[2 * i + 1]) for i in range(3)]
    if max(g) < 0:
        return max(g)
    return float(np.linalg.norm([max(x, 0.0) for x in g]))


def _so_base_box(r, z_arm):
    P = so_points_world(q_from([0, 0, 0, 0, 0]), r, z_arm, stride=1, links=["base"])["base"]
    return (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), P[:, 2].max())


def stage_shelf_clear(r, z_arm):
    """REV2 (review item 2): every FIXED stage part (spine, end cap, nose, pads, belt, bracket, motor), every MOVING one (carrier,
    wheels, strips, deck) and the SO-100 base (mesh bounding box) vs the shelf boxes. Returns (min_mm, part, shelf part)."""
    if "bb" not in _ST:
        _ST["bb"] = [(n, wp.val().BoundingBox(), mv) for n, prov, wp, mv in stage_parts0()]
    parts = [(n, (b.xmin + (r if mv else 0.0), b.xmax + (r if mv else 0.0), b.ymin, b.ymax, b.zmin + z_arm, b.zmax + z_arm))
             for n, b, mv in _ST["bb"]]
    parts.append(("so100 base", _so_base_box(r, z_arm)))
    P = bus_lead_points(r, z_arm, 30)
    parts.append(("stage cable loop", _lead_box(r, z_arm, 0.0)))
    best = (1e9, None, None)
    for pn, pb in parts:
        for sn, sb in shelf_boxes():
            d = _bb_dist(pb, sb)
            if d < best[0]:
                best = (round(d, 1), pn, sn)
    return best


def box_clearance(q, r, z_arm, include_basket=True, stride=4, links=MOVING_LINKS):
    pts = so_points_world(q, r, z_arm, stride=stride, links=links)
    out = []
    for nm, b in env_boxes(r, z_arm, include_basket):
        best = (1e9, None)
        for ln, P in pts.items():
            if nm == "stage/so100_deck" and ln == "shoulder":
                continue
            d = float(_box_sd(P, b).min())
            if d < best[0]:
                best = (d, ln)
        out.append(dict(obstacle=nm, min_mm=round(best[0], 1), link=best[1]))
    return sorted(out, key=lambda x: x["min_mm"])


# ------------------------------------------------------------------ clearance: real tessellated parts (final check)
_IMP = {}


def _implicit(key, wp):
    if key not in _IMP:
        import vtk
        from vtk.util.numpy_support import numpy_to_vtk
        sh = wp.val() if isinstance(wp, cq.Workplane) else wp
        vs, tr = sh.tessellate(0.4, 0.4)
        if not tr:
            _IMP[key] = None
            return None
        poly = vtk.vtkPolyData(); vp = vtk.vtkPoints()
        vp.SetData(numpy_to_vtk(np.array([[v.x, v.y, v.z] for v in vs]), deep=True)); poly.SetPoints(vp)
        ca = vtk.vtkCellArray()
        for t in tr:
            ca.InsertNextCell(3); [ca.InsertCellPoint(i) for i in t]
        poly.SetPolys(ca)
        imp = vtk.vtkImplicitPolyDataDistance(); imp.SetInput(poly)
        bb = sh.BoundingBox()
        _IMP[key] = (imp, np.array([bb.xmin, bb.ymin, bb.zmin]), np.array([bb.xmax, bb.ymax, bb.zmax]))
    return _IMP[key]


def _eval(imp, P):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
    inp = numpy_to_vtk(np.ascontiguousarray(P, dtype=float), deep=True)
    out = vtk.vtkDoubleArray()
    imp.FunctionValue(inp, out)
    return vtk_to_numpy(out)


_MAST_MOVING = None


def mast_split():
    """Mast parts that move with z_arm (lift carriage etc.) vs static, by comparing two lift heights."""
    global _MAST_MOVING
    if _MAST_MOVING is None:
        a, b = mast_parts(300.0), mast_parts(700.0)
        _MAST_MOVING = set()
        for (n, _, wa), (_, _, wb) in zip(a, b):
            if abs(wa.val().BoundingBox().zmin - wb.val().BoundingBox().zmin) > 1.0:
                _MAST_MOVING.add(n)
    return _MAST_MOVING


def robot_clearance(q, r, z_arm, stride=2, top=8, skip_basket=False):
    """Signed min distance (mm, < 0 = penetration) of every moving SO-100 link's mesh vertices to every robot part (base, mast,
    head, stage incl. deck), using VTK implicit distance on tessellated CadQuery solids. Parts are tessellated once and the
    query points are moved into the part's reference placement (stage: r, z_arm; lift carriage group: z_arm)."""
    pts = so_points_world(q, r, z_arm, stride=stride, links=MOVING_LINKS)
    base_p, head_p = static_subs()
    mov = mast_split()
    cand = [("base/" + n, w, np.zeros(3)) for n, _, w in base_p] + [("head/" + n, w, np.zeros(3)) for n, _, w in head_p]
    for n, _, w in mast_parts(300.0):
        cand.append(("mast/" + n, w, np.array([0, 0, z_arm - 300.0]) if n in mov else np.zeros(3)))
    for n, _, w, mv in stage_parts0():
        cand.append(("stage/" + n, w, np.array([r if mv else 0.0, 0.0, z_arm])))
    res = []
    for name, wp, off in cand:
        if skip_basket and name in ("base/storage_bin", "base/basket_divider_1"):
            continue
        I = _implicit(name, wp)
        if I is None:
            continue
        imp, lo, hi = I
        for ln, P in pts.items():
            Pl = P - off
            sel = Pl[np.all((Pl > lo - 30) & (Pl < hi + 30), axis=1)]
            if not len(sel):
                continue
            d = float(_eval(imp, sel).min())
            res.append((round(d, 1), ln, name))
    res.sort()
    return res[:top]


# ------------------------------------------------------------------ poses
def solve_pose(name, target, approaches, r_list, z_list, jaw_axis=None, include_basket=True, min_clear=5.0, first_ok=True,
               shelf_check=True):
    """Treat the stage r and the lift z as outer scan variables; keep the solution that is exact (< 1 mm, < 2 deg), clear of
    every box by > min_clear, and has the lowest worst-joint gravity torque with a 0.35 kg item. Approaches are tried in the
    given order of preference; with first_ok the scan stops at the first approach that has a feasible solution."""
    best = None; prev = None
    for ap in approaches:
        for za in z_list:
            for r in r_list:
                if shelf_check and stage_shelf_clear(r, za)[0] < STAGE_SHELF_CLEAR:
                    continue                          # REV2: stage / deck / SO-100 base would face the shelf
                seeds = None
                if prev is not None:
                    seeds = [prev] + [np.array(x) for x in SEEDS]
                for s in ik(target, ap, r, za, jaw_axis, seeds=seeds):
                    ok = s["pos_err_mm"] < 1.0 and s["dir_err_deg"] < 2.0
                    q = q_from(s["q"])
                    m = min(x["min_mm"] for x in box_clearance(q, r, za, include_basket)) if ok else -99.0
                    ok = ok and m > min_clear
                    sc = (0 if ok else 1, worst_joint(q, r, za, 0.35)[1] if ok else s["pos_err_mm"] + s["dir_err_deg"] - min(m, 0))
                    if best is None or sc < best[0]:
                        best = (sc, s, m, r, za, ap)
                    if ok:
                        prev = s["q"]
        if first_ok and best is not None and best[0][0] == 0:
            break
    if best is None:
        return dict(name=name, target=[float(x) for x in target], feasible=False, r=None, z_arm=None, q=None, approach=None,
                    box_min_mm=None, note="no (r, z_arm) passes the stage-vs-shelf check")
    sc, s, m, r, za, ap = best
    return dict(name=name, target=[float(x) for x in target], approach=[round(float(x), 3) for x in ap], r=float(r), z_arm=float(za),
                feasible=sc[0] == 0, q=[round(float(x), 4) for x in s["q"]], pos_err_mm=round(s["pos_err_mm"], 2),
                dir_err_deg=round(s["dir_err_deg"], 2), box_min_mm=round(m, 1),
                stage_shelf=list(stage_shelf_clear(r, za)))


STOW_FOOT = dict(x=(-125.0, 200.0), y=(-205.0, 245.0))     # base plan outline (spine root at -120 .. base side rail 200)


def stow_search(z_arm=300.0):
    """Folded travel pose: minimise the SO-100's top height, all moving links inside the base plan outline x -125..200, clear of the
    stage / deck / tray boxes by >= 8 mm; scan r 0..100 and pan 0 / 180-ish."""
    best = None
    for r in (0.0, 40.0, 80.0):
        for q1 in (0.0,):
            for q2 in np.linspace(0.0, 3.5, 29):
                for q3 in np.linspace(-3.14, 0.0, 27):
                    for q4 in np.linspace(-2.5, 1.2, 16):
                        q = q_from([q1, q2, q3, q4, 0.0])
                        pts = so_points_world(q, r, z_arm, stride=14, links=MOVING_LINKS)
                        P = np.vstack(list(pts.values()))
                        if P[:, 0].max() > STOW_FOOT["x"][1] or P[:, 0].min() < STOW_FOOT["x"][0]:
                            continue
                        if P[:, 1].min() < STOW_FOOT["y"][0] or P[:, 1].max() > STOW_FOOT["y"][1]:
                            continue
                        ztop = P[:, 2].max()
                        if best is not None and ztop >= best[0]:
                            continue
                        m = min(x["min_mm"] for x in box_clearance(q, r, z_arm, True, stride=6))
                        if m < 8.0:
                            continue
                        best = (ztop, r, [q1, q2, q3, q4, 0.0], m)
    return best


# ------------------------------------------------------------------ joint-space envelope (every configuration, every lift height)
def _lead_box(r, z_arm, m=0.0):
    P = bus_lead_points(r, z_arm, 40)
    m = m + LEAD_R                                   # bundle half-width + extra margin (swing)
    return (P[:, 0].min() - m, P[:, 0].max() + m, P[:, 1].min() - m, P[:, 1].max() + m, P[:, 2].min() - m, P[:, 2].max() + m)


def envelope_scan(r, z_arm, step=(0.25, 0.25, 0.25, 0.3), pan_lim=None):
    """Sample the whole SO-100 joint space; per obstacle box: min signed distance over all configurations, and the fraction of
    configurations that intersect it. Shows which obstacles need a software keep-out and which are unreachable by construction."""
    obst = [("mast column", (-185.0, -145.0, -120.0, -100.0, 110.0, 1110.0)),
            ("lift carriage + adapter", (-190.0, -125.0, -180.0, -60.0, z_arm - 90.0, z_arm + 90.0)),
            ("head pan envelope (r 130)", (-295.0, -35.0, -215.0, 45.0, 1080.0, 1300.0)),
            ("stage bracket + motor (fixed)", (-125.0, -20.0, -146.0, -20.0, z_arm - 70.0, z_arm + 118.0)),
            ("spine + end cap + nose + belt (fixed)", (-120.0, NOSE_TIP_X, -126.0, -61.0, z_arm + 72.0, z_arm + 118.0)),
            ("bus lead service loop (+swing)", _lead_box(r, z_arm, LEAD_SWING)),
            ("base deck / tray / laptop (z <= 160)", (-200.0, 200.0, -205.0, 245.0, 0.0, 160.0)),
            ("basket (to rim)", (85.0, 325.0, -200.0, -30.0, 0.0, 204.0)),
            ("floor", (-2000, 2000, -2000, 2000, -100, 0))]
    res = {n: dict(min_mm=1e9, n_hit=0) for n, _ in obst}
    N = 0
    L = LIM
    p0, p1 = pan_lim if pan_lim else L[0]
    for q1 in np.arange(p0, p1 + 1e-6, step[0]):
        for q2 in np.arange(L[1][0], L[1][1] + 1e-6, step[1]):
            for q3 in np.arange(L[2][0], L[2][1] + 1e-6, step[2]):
                for q4 in np.arange(L[3][0], L[3][1] + 1e-6, step[3]):
                    pts = so_points_world(q_from([q1, q2, q3, q4, 0.0]), r, z_arm, stride=12, links=MOVING_LINKS)
                    P = np.vstack(list(pts.values()))
                    N += 1
                    for n, b in obst:
                        d = float(_box_sd(P, b).min())
                        if d < res[n]["min_mm"]:
                            res[n]["min_mm"] = d
                        if d < 0:
                            res[n]["n_hit"] += 1
    for n in res:
        res[n]["min_mm"] = round(res[n]["min_mm"], 1)
        res[n]["hit_fraction"] = round(res[n]["n_hit"] / N, 3)
    return dict(r=r, z_arm=z_arm, pan_lim_rad=pan_lim or L[0], n_configs=N, obstacles=res)


# ------------------------------------------------------------------ rendering
SO_COL = {"printed": (0.95, 0.95, 0.93), "servo": (0.08, 0.08, 0.09)}


def stl_actor(path, T_mm, color):
    import vtk
    rd = vtk.vtkSTLReader(); rd.SetFileName(path)
    tf = vtk.vtkTransform(); tf.SetMatrix(T_mm.flatten().tolist())
    f = vtk.vtkTransformPolyDataFilter(); f.SetInputConnection(rd.GetOutputPort()); f.SetTransform(tf)
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(f.GetOutputPort()); nm.SetFeatureAngle(40)
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(nm.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(mp); a.GetProperty().SetColor(*color)
    a.GetProperty().SetSpecular(0.3); a.GetProperty().SetSpecularPower(20)
    return a


def so_actors(q, r, z_arm):
    Tw = link_T_world(q, r, z_arm)
    return [stl_actor(os.path.join(K.VEND, m), Tw[ln], SO_COL["servo"] if "Motor" in m else SO_COL["printed"])
            for ln, L in K.LINKS.items() for m in L["meshes"]]


def robot_assembly(r, z_arm, pk, items=()):
    a = cq.Assembly(name=f"AutoCart_B_final_{pk}")
    base_p, head_p = static_subs()
    alu, dark = cq.Color(0.78, 0.80, 0.82), cq.Color(0.15, 0.15, 0.17)

    def col(n, prov):
        if "2020" in n or "2040" in n or "strip" in n:
            return alu
        if any(k in n for k in ("nema", "motor", "battery", "laptop", "lidar", "esp32", "fastener", "belt", "axle", "screw", "harness", "loop")):
            return dark
        if n.startswith("wheel") or "caster" in n:
            return cq.Color(0.92, 0.92, 0.92)
        if n == "so100_deck":
            return cq.Color(0.10, 0.45, 0.80)
        return {"bought": cq.Color(0.89, 0.44, 0.12), "owned": cq.Color(0.55, 0.58, 0.62), "printed": cq.Color(0.18, 0.56, 0.51)}.get(prov, dark)
    for n, prov, w in base_p:
        a.add(w, name=f"base/{n}", color=col(n, prov))
    for n, prov, w in mast_parts(z_arm):
        a.add(w, name=f"mast/{n}", color=col(n, prov))
    for n, prov, w in head_p:
        a.add(w, name=f"head/{n}", color=col(n, prov))
    for n, prov, w in stage_parts(r, z_arm):
        a.add(w, name=f"stage/{n}", color=col(n, prov))
    shelf_c = cq.Color(0.80, 0.68, 0.50, 0.35)
    for i, b in enumerate(BOARDS + BACKP):           # uprights left out of the renders so the side view is not occluded
        a.add(_box(*b), name=f"shelf/p{i}", color=shelf_c)
    for i, (x, y, z) in enumerate(items):
        a.add(cq.Workplane("XY").circle(CAN["d"] / 2).extrude(CAN["h"]).translate((x, y, z)), name=f"item{i}", color=cq.Color(0.85, 0.2, 0.2))
    return a


VIEWS = {"iso": ((-0.8, -1.3, 0.75), (0, 0, 1)), "side": ((0.0, -1.0, 0.0), (0, 0, 1)), "top": ((0.0, 0.0, 1.0), (0, 1, 0)),
         "front": ((1.0, 0.0, 0.0), (0, 0, 1))}


def render_pose(pk, q, r, z_arm, items=(), views=("iso", "side", "top"), size=(1400, 1050), extra=()):
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    assy = robot_assembly(r, z_arm, pk, items)
    ren = toVTK(assy, tolerance=0.4, angularTolerance=0.35)
    for act in so_actors(q, r, z_arm):
        ren.AddActor(act)
    for q2, r2, z2 in extra:                       # ghost poses (e.g. lift sweep)
        for act in so_actors(q2, r2, z2):
            act.GetProperty().SetOpacity(0.35); ren.AddActor(act)
    ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
    paths = []
    for v in views:
        cam = ren.GetActiveCamera()
        d, up = VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        cam.SetParallelProjection(v != "iso")
        ren.ResetCamera(); cam.Zoom(1.15)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.ReadFrontBufferOff(); f.Update()
        w = vtk.vtkPNGWriter(); p = os.path.join(OUTDIR, f"B_{pk}_{v}.png"); w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(p)
    return paths, assy


def so100_brep(q, r, z_arm):
    from OCP.StlAPI import StlAPI_Reader
    from OCP.TopoDS import TopoDS_Shape
    Tw = link_T_world(q, r, z_arm)
    out = []
    for ln, L in K.LINKS.items():
        for m in L["meshes"]:
            s = TopoDS_Shape(); StlAPI_Reader().Read(s, os.path.join(K.VEND, m))
            T = Tw[ln]
            out.append((f"so100/{ln}_{os.path.splitext(os.path.basename(m))[0]}", cq.Shape.cast(s).transformGeometry(cq.Matrix([list(T[0]), list(T[1]), list(T[2])]))))
    return out


# ------------------------------------------------------------------ current design (REV5) for comparison
def current_items(z_arm, payload):
    cv = ARM_REPORT["mass_breakdown"]["cg_vs_reach_elbow_payload"]
    e = cv["reach209_elbow0" + ("_payload0.5" if payload else "")]; dz = z_arm - 600.0
    it = [("arm carriage group", e["carriage"]["mass_kg"], np.array(e["carriage"]["cg"]) + [0, 0, dz])]
    if payload:
        c0 = np.array(cv["reach209_elbow0"]["moving"]["cg"]) + [0, 0, dz]
        tcp = np.array(e["tcp"]) + [0, 0, dz]
        it += [("arm moving group", cv["reach209_elbow0"]["moving"]["mass_kg"], c0), ("payload", payload, tcp)]
    else:
        it.append(("arm moving group", e["moving"]["mass_kg"], np.array(e["moving"]["cg"]) + [0, 0, dz]))
    return it, np.array(e["tcp"]) + [0, 0, dz]


# ------------------------------------------------------------------ main
def pose_report(pk, P, with_mesh=True):
    q = q_from(P["q"]); r = P["r"]; za = P["z_arm"]
    p, a, j = tcp_world(q, r, za)
    row = dict(P, tcp=[round(float(x), 1) for x in p], approach_actual=[round(float(x), 3) for x in a],
               joints_deg={n: round(math.degrees(v), 1) for n, v in q.items()},
               pan_axis_xy=[PAN_X0 + r, Y0], so100_base_z=za + ZB_OFF)
    row["box_clearance_top5"] = box_clearance(q, r, za)[:5]
    if with_mesh:
        row["mesh_clearance_top6"] = robot_clearance(q, r, za)[:6]
    tq, sf, mp = {}, {}, {}
    for pl in PAYLOADS:
        if pk == "stow" and pl:
            continue
        n, w, t = worst_joint(q, r, za, pl)
        tq[f"{pl}kg"] = {k: round(v, 3) for k, v in t.items()}
        sf[f"{pl}kg"] = dict(worst_joint=n, tau_Nm=round(w, 3), **{sv: round(st * HOT_DERATE / max(w, 1e-6), 2) for sv, st in SERVOS.items()})
    for sv in SERVOS:
        for sfr in (2.0, 3.0):
            mp[f"{sv} SF{sfr:.0f}"] = max_payload(q, r, za, SERVOS[sv], sfr)
    row.update(torque_Nm=tq, servo_sf_hot=sf, max_payload_kg=mp)
    st_items = stage_mass_items(r, za)
    for pl in (0.0, 0.5):
        so_it = so_mass_items(q, r, za, pl)
        arm_items = [(n, m, c) for n, m, c, _ in st_items] + so_it
        allit = nonarm_items(za) + arm_items
        row[f"stability_{pl}kg"] = {"stock": stability(allit, p[2], POLY_STOCK), "corner_casters": stability(allit, p[2], POLY_CC)}
        row[f"carriage_{pl}kg"] = carriage_moment(arm_items)
        mov = [(n, m, c) for n, m, c, mv in st_items if mv] + so_it
        row[f"carrier_wheels_{pl}kg"] = carrier_wheel_loads(mov, r)
        row[f"arm_mass_{pl}kg"] = round(sum(i[1] for i in arm_items), 3)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--step", action="store_true")
    ap.add_argument("--quick", action="store_true", help="skip envelope scan + lift sweep")
    A = ap.parse_args()
    t0 = time.time()
    R = dict(variant="B_final: SO-100 upright on a deck on the telescoping-stage carrier; uncut 500 spine, stroke 0..339",
             params=dict(pan_x0=PAN_X0, zb_off=ZB_OFF, r_hard=R_HARD, r_soft=R_SOFT, tcp_in_gripper_m=TCP_GRIP.tolist(),
                         deleted_parts=DELETED, not_fitted_note="REV3: elbow module parts are NOT FITTED with the SO-100, not deleted"))

    jf0, _ = K.joint_frames({})
    L1 = float(np.linalg.norm(jf0["elbow_flex"][0] - jf0["shoulder_lift"][0]) * 1000)
    L2 = float(np.linalg.norm(jf0["wrist_flex"][0] - jf0["elbow_flex"][0]) * 1000)
    Tg = K.fk({})["gripper"]
    L3 = float(np.linalg.norm((Tg @ np.r_[TCP_GRIP, 1])[:3] - jf0["wrist_flex"][0]) * 1000)
    so_mass = SO_BASE_MASS + sum(v["mass"] for k, v in K.LINKS.items() if k != "base") + SO_CABLES + SO_CLAMPS
    R["so100_geometry"] = dict(base_footprint_mm=[111.0, 96.0], base_height_mm=83.5,
                               pan_axis_from_base_front_mm=25.8, pan_axis_from_base_rear_mm=70.2,
                               shoulder_lift_above_base_bottom_mm=round(jf0["shoulder_lift"][0][2] * 1000, 1),
                               shoulder_ahead_of_pan_mm=round(abs(jf0["shoulder_lift"][0][1] - jf0["shoulder_pan"][0][1]) * 1000, 1),
                               upper_arm_mm=round(L1, 1), forearm_mm=round(L2, 1), wrist_flex_to_tcp_mm=round(L3, 1),
                               max_reach_shoulder_to_tcp_mm=round(L1 + L2 + L3, 1), mass_on_robot_kg=round(so_mass, 3),
                               urdf_link_masses_kg={k: v["mass"] for k, v in K.LINKS.items()})
    print("geometry", R["so100_geometry"], flush=True)

    RL = list(np.linspace(R_SOFT[0], R_SOFT[1], 14))
    R_PICK = [339.0, 300.0, 260.0, 220.0]
    Z_LOW, Z_HIGH = [300.0], [800.0, 840.0, 880.0]           # REV2: 600-780 removed (nose / deck / base level with the board)
    # Horizontal side grasps BELOW the shoulder are out of reach close in (the SO-100 wrist-flex limits need TCP >= ~220 mm ahead
    # of the shoulder; see geometry.md), so picks are TOP-DOWN (approach -Z), with 15 / 30 deg tilt toward the shelf as fallback.
    APPR_PICK = [(0, 0, -1), (0.259, 0, -0.966), (0.5, 0, -0.866)]
    poses = {}
    poses["pick_low"] = solve_pose("pick_low", (520.0, Y0, 350.0 + 60.0), APPR_PICK, R_PICK, Z_LOW)
    poses["pick_high"] = solve_pose("pick_high", (520.0, Y0, 850.0 + 60.0), APPR_PICK, R_PICK, [Z_HIGH_PICK])
    print("picks", {k: (v["feasible"], v["r"], v["z_arm"], v["approach"]) for k, v in poses.items()}, round(time.time() - t0), flush=True)
    APPR_DROP = [(0, 0, -1)]                       # REV2: vertical only; jaws open along X (never toward the spine or the wall)
    R_BASK = [0.0, 25.0, 50.0, 100.0, 150.0, 200.0]
    poses["place_basket"] = solve_pose("place_basket", (200.0, DROP_Y, DROP_Z), APPR_DROP, R_BASK, [300.0], jaw_axis=(1, 0, 0),
                                       shelf_check=False)
    st = stow_search(300.0)
    poses["stow"] = dict(name="stow", r=float(st[1]), z_arm=300.0, q=[round(float(x), 4) for x in st[2]], feasible=True,
                         so100_top_z_mm=round(float(st[0]), 1), box_min_mm=round(float(st[3]), 1))
    print("place/stow", poses["place_basket"]["feasible"], poses["stow"], round(time.time() - t0), flush=True)

    # reach sweep: grasp x 50/100/150 (+200 margin) behind the face, two grasp heights, both shelves, + pre-grasp 80 mm back
    sweep = []
    for shelf, zt, zl in (("low", 350.0, Z_LOW), ("high", 850.0, Z_HIGH)):
        for xg in (470.0, 520.0, 570.0, 620.0):
            for zg in (zt + 40.0, zt + 100.0):
                s = solve_pose("sweep", (xg, Y0, zg), APPR_PICK, R_PICK, zl)
                q = q_from(s["q"])
                apv = np.array(s["approach"], float)
                pre = ik(np.array([xg, Y0, zg]) - 80.0 * apv / np.linalg.norm(apv), apv, s["r"], s["z_arm"], None,
                         seeds=[s["q"]] + [np.array(x) for x in SEEDS[:6]])
                pre = min(pre, key=lambda x: x["pos_err_mm"] + x["dir_err_deg"])
                pre_ok = pre["pos_err_mm"] < 1 and pre["dir_err_deg"] < 2 and min(c["min_mm"] for c in box_clearance(q_from(pre["q"]), s["r"], s["z_arm"])) > 5
                n, w, _ = worst_joint(q, s["r"], s["z_arm"], 0.35)
                sweep.append(dict(shelf=shelf, x=xg, depth_behind_face=xg - FACE, z=zg, z_arm=s["z_arm"], r=round(s["r"], 1), approach=s["approach"],
                                  ok=s["feasible"], pregrasp_ok=bool(pre_ok), pos_err=s["pos_err_mm"], dir_err=s["dir_err_deg"],
                                  box_min=s["box_min_mm"], worst_joint=n, tau_035_Nm=round(w, 3),
                                  sf_74V=round(SERVOS["7.4V servo @7.4V (19.5 kg.cm)"] * HOT_DERATE / w, 2),
                                  sf_12V=round(SERVOS["12V servo @12V (30 kg.cm)"] * HOT_DERATE / w, 2),
                                  maxpl_74V_SF2=max_payload(q, s["r"], s["z_arm"], SERVOS["7.4V servo @7.4V (19.5 kg.cm)"], 2.0),
                                  maxpl_12V_SF2=max_payload(q, s["r"], s["z_arm"], SERVOS["12V servo @12V (30 kg.cm)"], 2.0),
                                  maxpl_74V_SF3=max_payload(q, s["r"], s["z_arm"], SERVOS["7.4V servo @7.4V (19.5 kg.cm)"], 3.0),
                                  maxpl_12V_SF3=max_payload(q, s["r"], s["z_arm"], SERVOS["12V servo @12V (30 kg.cm)"], 3.0),
                                  q=s["q"]))
                print("sweep", sweep[-1], flush=True)
    R["reach_sweep"] = sweep

    bk = []
    for (x, y) in [(120, DROP_Y), (200, DROP_Y), (290, DROP_Y), (120, DROP_Y_OUT), (200, DROP_Y_OUT), (290, DROP_Y_OUT),
                   (200, -150), (200, -140), (200, -50)]:
        s = solve_pose("basket", (float(x), float(y), DROP_Z), APPR_DROP, R_BASK, [300.0], jaw_axis=(1, 0, 0), shelf_check=False)
        bk.append(dict(x=x, y=y, r=None if s["r"] is None else round(s["r"], 1), z_arm=s["z_arm"], ok=s["feasible"], approach=s["approach"],
                       pos_err=s["pos_err_mm"], dir_err=s["dir_err_deg"], box_min=s["box_min_mm"], q=s["q"]))
        print("basket", bk[-1], flush=True)
    R["basket_drop_points"] = bk

    out_p = {}
    for pk, P in poses.items():
        out_p[pk] = pose_report(pk, P)
        print("pose", pk, out_p[pk]["mesh_clearance_top6"][:3], round(time.time() - t0), flush=True)
    R["poses"] = out_p

    if not A.quick:
        # lift sweep with the arm in stow and in the place pose, every 75 mm of lift, stage at 0 / 170 / 339 (stow pose only)
        qs = q_from(poses["stow"]["q"])
        ls = []
        for za in np.arange(300.0, 976.0, 75.0):
            for r in (0.0, 170.0, 339.0):
                c = robot_clearance(qs, r, za, stride=3, top=3)
                ls.append(dict(z_arm=float(za), r=r, pose="stow", min=c[0] if c else None))
        R["lift_sweep_stow"] = ls
        print("lift sweep done", round(time.time() - t0), flush=True)
        R["envelope"] = [envelope_scan(0.0, 975.0), envelope_scan(0.0, 975.0, pan_lim=(-1.0, 1.0)),
                         envelope_scan(100.0, 975.0), envelope_scan(150.0, 975.0), envelope_scan(200.0, 975.0),
                         envelope_scan(0.0, 300.0), envelope_scan(339.0, 300.0), envelope_scan(339.0, 975.0)]
        print("envelope done", round(time.time() - t0), flush=True)

    cur = {}
    for za in (300.0, 880.0):
        for pl in (0.0, 0.5):
            it, tcp = current_items(za, pl)
            allit = nonarm_items(za)[:3] + it
            cur[f"z{int(za)}_{pl}kg"] = dict(tcp=tcp.tolist(), stock=stability(allit, tcp[2], POLY_STOCK),
                                            corner_casters=stability(allit, tcp[2], POLY_CC), carriage=carriage_moment(it),
                                            arm_mass=round(sum(i[1] for i in it), 3))
    R["current_rev5_at_cap"] = cur
    R["current_rev5_carrier_wheels"] = ARM_REPORT["wheels"]["loads_N"]

    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(R, f, indent=1, default=float)

    if not A.no_render:
        items = {"pick_low": [(520.0, Y0, 350.0)], "pick_high": [(520.0, Y0, 850.0)], "stow": []}
        pb = poses["place_basket"]; pt = tcp_world(q_from(pb["q"]), pb["r"], pb["z_arm"])[0]
        items["place_basket"] = [(pt[0], pt[1], pt[2] + 20.0 - CAN["h"])]
        R["renders"] = []
        for pk, P in poses.items():
            q = q_from(P["q"])
            paths, assy = render_pose(pk, q, P["r"], P["z_arm"], items[pk])
            R["renders"] += [os.path.relpath(p, HERE) for p in paths]
            if A.step:
                for n, sh in so100_brep(q, P["r"], P["z_arm"]):
                    assy.add(sh, name=n, color=cq.Color(0.95, 0.95, 0.93))
                assy.save(os.path.join(OUTDIR, f"B_{pk}.step"))
            print(pk, "rendered", round(time.time() - t0, 1), "s", flush=True)
        # lift-range overview: stow at z 300 solid, ghosts at 640 / 975 (stage at 0)
        qs = q_from(poses["stow"]["q"])
        paths, _ = render_pose("lift_range", qs, poses["stow"]["r"], 975.0, (), views=("iso", "side"),
                               extra=[(qs, poses["stow"]["r"], 300.0), (qs, poses["stow"]["r"], 640.0)])
        R["renders"] += [os.path.relpath(p, HERE) for p in paths]
    R["runtime_s"] = round(time.time() - t0, 1)
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(R, f, indent=1, default=float)
    print("done", R["runtime_s"])


if __name__ == "__main__":
    main()

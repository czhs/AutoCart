"""AutoCart design study - VARIANT B: SO-ARM100 follower arm on a SHORTENED telescoping stage (replaces elbow + gripper).

Run from anywhere (python3, CadQuery 2.7 + VTK):
    python3 b_on_stage.py            # analysis + renders (iso/right/top) of the 4 poses -> renders/, results.json
    python3 b_on_stage.py --no-render
    python3 b_on_stage.py --step     # also export one STEP per pose (SO-100 links as triangulated shells; large files)

READ-ONLY use of cad/src/{spec,base,mast,head,arm,common}.py. Nothing outside cad/so100/ is written.

Layout (global AutoCart frame, mm: X right / shelf side, Y forward, Z up):
  * Lift carriage, carriage face x -125, 4x M5 40x120 interface: UNCHANGED (arm REV4 stage bracket, motor plate, NEMA 17,
    20T pulley, home switch, V-wheel carrier and its 4 wheels / axles / alu strips are re-used as-is).
  * SPINE 2020 cut to 280 (x -120..160, was 500 uncut); the end cap / idler / front pad / TPU nose are the REV4 parts moved
    220 mm back (end cap x 160..172, nose to x 187). Hard stops r -3 / +122, software r 0..118.
  * MOVING BAR 2020 x 316 (x -21..295 at r = 0, was 215) under the spine. A printed SADDLE on its front end carries the SO-100
    base (base bottom at z_arm + 56). SO-100 pan axis at (265 + r, -110); pan 0 = arm toward +X (shelf).
  * SO-100 geometry + kinematics = vendor URDF + STL meshes (TheRobotStudio/SO-ARM100 Simulation/SO100, Apache-2.0).
  * Elbow yoke/hub/forearm, gripper frame, fingers, SER0044 gripper servo, elbow servo, wrist-cam board mount: REMOVED.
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
from common import vslot
import so100_kin as K

OUTDIR = os.path.join(HERE, "renders")
os.makedirs(OUTDIR, exist_ok=True)
G = 9.81

# ------------------------------------------------------------------ variant-B parameters
SPINE_X = (-120.0, 160.0)            # 280 mm spine (cut from the 500 bar; 220 mm offcut spare)
D_END = SPINE_X[1] - 380.0           # -220: REV4 end-cap group shift
R_HARD = (-3.0, 342.0 + D_END)       # carrier front (41 + r) on the moved front pad (383 + D_END)
R_SOFT = (0.0, 118.0)                # SO-100 base front edge <= x 409 (shelf face 420 - 11 mm)
BAR_X0, BAR_L = -21.0, 316.0
XP0 = 265.0                          # SO-100 pan axis x at r = 0 (base rear edge 194.8 vs nose tip 187)
ZB_OFF = 56.0                        # SO-100 base bottom = z_arm + 56 (bar top +50, saddle deck 6 mm)
Y0 = spec.ARM_Y                      # -110
PAN_IN_BASE = np.array([0.0, -45.2, 0.0])   # URDF: shoulder_pan origin in the SO-100 base frame (mm)
TCP_GRIP = np.array([0.0, -0.085, 0.0])     # grasp centre in the URDF 'gripper' frame (m): 21 mm behind the jaw tips (y -0.106)
APPROACH_GRIP = np.array([0.0, -1.0, 0.0])  # fingers point along gripper -y
JAWAXIS_GRIP = np.array([0.0, 0.0, 1.0])    # moving-jaw hinge axis (jaws close in the gripper x-y plane)

# Masses. URDF link masses are used as given (they include each link's STS3215, 55 g); the URDF 'base' mass (1.0 kg) is a
# placeholder, replaced by an ESTIMATE: printed base ~75 g + base STS3215 55 g.
SO_BASE_MASS, SO_BASE_COM = 0.130, np.array([0.0, -0.025, 0.035])
SO_CABLES = 0.030                    # 3-pin daisy-chain leads (est.)
BUS_ADAPTER = 0.025                  # Waveshare Bus Servo Adapter (A) on the saddle (est. incl. mount)
STS_MASS = 0.055
# STS3215 (servodatabase / Seeed / TheRobotStudio README): C001 7.4 V 19.5 kg.cm stall at 7.4 V (16.5 at 6 V);
# C018/C047 12 V 30 kg.cm stall at 12 V; rated (continuous) ~1/3 of stall (Seeed lists 10 kg.cm rated for the 12 V one).
KGCM = 0.0980665
SERVOS = {
    "STS3215 7.4V (C001) @7.4V": 19.5 * KGCM,
    "STS3215 7.4V (C001) @6.0V": 16.5 * KGCM,
    "STS3215 12V (C018) @12V": 30.0 * KGCM,
    "STS3215 12V (C018) @11V buck": 30.0 * 11.0 / 12.0 * KGCM,
}
HOT_DERATE = 0.85                    # same idea as plan/actuators.md (0.77/0.90): warm motor, worn gears, low rail

PAYLOADS = (0.0, 0.35, 0.5)          # 0.35 = item cap (actuators.md rev3); 0.5 = LOAD_REQ design payload

# Shelf / basket world boxes (spec.SHELF + task statement basket)
SH = spec.SHELF
FACE = SH["front_face_x"]
BOARDS = [(FACE, FACE + SH["depth"], SH["y"][0] + 18, SH["y"][1] - 18, zt - SH["board_thk"], zt) for zt in SH["board_top_z"]]
UPRIGHTS = [(FACE, FACE + SH["depth"], SH["y"][0], SH["y"][0] + 18, 0, 1100), (FACE, FACE + SH["depth"], SH["y"][1] - 18, SH["y"][1], 0, 1100)]
BACKP = [(FACE + SH["depth"] - 6, FACE + SH["depth"], SH["y"][0] + 18, SH["y"][1] - 18, 0, 1100)]
BASKET = dict(x=(85.0, 325.0), y=(-200.0, -30.0), z=(114.0, 204.0))
CAN = dict(d=66.0, h=120.0)          # 330 ml can class demo item, 0.35 kg cap
DROP_Z = BASKET["z"][1] + 20.0 + 100.0                    # top-down grasp 20 mm below the can top: can bottom 20 mm over the rim
BASKET_MAIN = (130.0, -170.0, DROP_Z)                    # main drop point (beside the spine, behind the SO-100 base)

# ------------------------------------------------------------------ SO-100 placement + meshes
_Rz90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])   # SO-100 base -Y (its 'front') -> world +X


def mount_T(r, z_arm):
    """4x4 (mm) world <- SO-100 base frame (URDF metres scaled to mm)."""
    xp = XP0 + r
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
    """Vertices (m, link frame) of every visual mesh of a link."""
    if link not in _MESH:
        import vtk
        from vtk.util.numpy_support import vtk_to_numpy
        P = []
        for m in K.LINKS[link]["meshes"]:
            rd = vtk.vtkSTLReader(); rd.SetFileName(os.path.join(K.VEND, m)); rd.Update()
            P.append(vtk_to_numpy(rd.GetOutput().GetPoints().GetData()).astype(float))
        _MESH[link] = np.vstack(P)
    return _MESH[link]


def so_points_world(q, r, z_arm, stride=2, links=None):
    Tw = link_T_world(q, r, z_arm)
    out = {}
    for ln in (links or K.LINKS):
        P = mesh_points(ln)[::stride]
        T = Tw[ln]
        out[ln] = (T[:3, :3] @ P.T).T + T[:3, 3]
    return out


# ------------------------------------------------------------------ IK (5 DOF: pan, lift, elbow, wrist flex, wrist roll)
LIM = [(j["lo"], j["hi"]) for j in K.JOINTS_DEF][:5]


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
    seeds = seeds or [np.array(s) for s in [
        (0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 1.5), (0, 1.6, -2.6, 1.0, 0.0),
        (0.5, 2.2, -1.2, -1.0, 0.0), (-0.5, 2.2, -1.2, -1.0, 0.0), (0, 0.8, -2.8, 0.8, 0.0), (0, 3.0, -0.6, -1.5, 0.0),
        (1.5, 1.8, -1.8, 0.0, 0.0), (-1.5, 1.8, -1.8, 0.0, 0.0), (0, 0.5, -0.5, -0.5, 0.0), (0, 1.0, -1.0, -2.0, 0.0)]]
    sols = []
    for s in seeds:
        s = np.clip(s, lo + 1e-3, hi - 1e-3)
        try:
            R = least_squares(res, s, bounds=(lo, hi), xtol=1e-10, ftol=1e-10, max_nfev=4000)
        except Exception:
            continue
        p, a, j = tcp_world(q_from(R.x), r, z_arm)
        sols.append(dict(q=R.x, pos_err_mm=float(np.linalg.norm(p - target)),
                         dir_err_deg=float(math.degrees(math.acos(max(-1, min(1, float(np.dot(a, approach))))))),
                         jaw_dot=None if jaw_axis is None else float(np.dot(j, jaw_axis))))
    return sols


# ------------------------------------------------------------------ statics
def so_mass_items(q, r, z_arm, payload=0.0):
    """[(name, kg, world com mm)] for the SO-100 links (+ cables, bus adapter, payload at the TCP)."""
    Tw = link_T_world(q, r, z_arm)
    items = []
    for ln, L in K.LINKS.items():
        m, c = (SO_BASE_MASS, SO_BASE_COM) if ln == "base" else (L["mass"], np.array(L["com"]))
        items.append((f"so100/{ln}", m, (Tw[ln] @ np.r_[c, 1.0])[:3]))
    items.append(("so100/cables", SO_CABLES, (Tw["lower_arm"] @ np.r_[0, 0, 0.05, 1.0])[:3]))
    items.append(("so100/bus_adapter", BUS_ADAPTER, (Tw["base"] @ np.r_[0, 0.01, 0.01, 1.0])[:3]))
    if payload:
        items.append(("payload", payload, tcp_world(q, r, z_arm)[0]))
    return items


def joint_torques(q, r, z_arm, payload=0.0):
    """Static gravity torque (N.m) about each SO-100 joint axis (signed, world gravity -Z)."""
    q = dict(q)
    jf, _ = K.joint_frames(q)
    M = mount_T(r, z_arm)
    Tw = link_T_world(q, r, z_arm)
    down = {"shoulder_pan": ["shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"],
            "shoulder_lift": ["upper_arm", "lower_arm", "wrist", "gripper", "jaw"],
            "elbow_flex": ["lower_arm", "wrist", "gripper", "jaw"], "wrist_flex": ["wrist", "gripper", "jaw"],
            "wrist_roll": ["gripper", "jaw"], "gripper": ["jaw"]}
    p_tcp = tcp_world(q, r, z_arm)[0]
    out = {}
    for jn, links in down.items():
        pj = (M @ np.r_[jf[jn][0], 1.0])[:3]                    # mm
        aj = _Rz90 @ jf[jn][1]; aj /= np.linalg.norm(aj)
        tau = np.zeros(3)
        for ln in links:
            c = (Tw[ln] @ np.r_[np.array(K.LINKS[ln]["com"]), 1.0])[:3]
            tau += np.cross((c - pj) / 1000.0, np.array([0, 0, -K.LINKS[ln]["mass"] * G]))
        if payload and jn != "gripper":
            tau += np.cross((p_tcp - pj) / 1000.0, np.array([0, 0, -payload * G]))
        if jn in ("shoulder_lift", "elbow_flex"):               # cable share
            pass
        out[jn] = float(np.dot(tau, aj))
    return out


def lever_mm(q, r, z_arm):
    """Horizontal distance shoulder-lift axis -> TCP (mm)."""
    jf, _ = K.joint_frames(q)
    pj = (mount_T(r, z_arm) @ np.r_[jf["shoulder_lift"][0], 1.0])[:3]
    p = tcp_world(q, r, z_arm)[0]
    return float(np.hypot(*(p - pj)[:2]))


# ------------------------------------------------------------------ robot geometry (re-uses the team's modules)
_SUB = {}


def static_subs():
    if "base" not in _SUB:
        import base, head
        _SUB["base"] = base.parts(dict(spec.DEFAULT_POSE))
        _SUB["head"] = head.parts(dict(spec.DEFAULT_POSE, pan_deg=0.0))
    return _SUB["base"], _SUB["head"]


def mast_parts(z_arm):
    import mast
    k = ("mast", z_arm)
    if k not in _SUB:
        _SUB[k] = mast.parts(dict(spec.DEFAULT_POSE, z_arm=z_arm))
    return _SUB[k]


KEEP_FIXED = {"stage_bracket", "motor_plate", "pad_rear", "nema17", "gt2_pulley_20t", "idc_fixed", "limit_switch", "limit_switch_lever"}
SHIFT_FIXED = {"gt2_idler", "end_cap", "pad_front", "bumper_nose"}
KEEP_MOVING = {"carrier", "axle_strip_top", "axle_strip_bottom", "wheel_front_top", "wheel_rear_bottom", "wheel_front_bottom",
               "wheel_rear_top", "axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "belt_clamp",
               "ribbon_bridge_tray"}
ARM_REPORT = json.load(open(os.path.join(CAD, "out", "arm_report.json")))
ARM_MASS = {p["name"]: p["mass_kg"] for p in ARM_REPORT["parts"]}


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


_STAGE_CACHE = {}


def saddle_local():
    """Printed PETG saddle (z relative to z_arm, x at r = 0): 6 mm deck under the SO-100 base + two cheeks gripping the bar,
    2x M5 into bar T-nuts through each cheek, 4x M3 + nuts through the SO-100 base flange (drilled to the base's clamp lip)."""
    if "saddle" not in _STAGE_CACHE:
        x0, x1 = XP0 - 72.0, BAR_X0 + BAR_L
        deck = _box(x0, x1, Y0 - 60, Y0 + 60, 50.0, ZB_OFF)
        ch1 = _box(x0 + 20, x1, Y0 - 16, Y0 - 10, 26.0, 50.0)
        ch2 = _box(x0 + 20, x1, Y0 + 10, Y0 + 16, 26.0, 50.0)
        rib = _box(x0, x0 + 6, Y0 - 60, Y0 + 60, 36.0, 50.0)
        _STAGE_CACHE["saddle"] = deck.union(ch1).union(ch2).union(rib)
    return _STAGE_CACHE["saddle"]


def stage_parts(r, z_arm):
    """Variant-B stage: REV4 carriage-side + carrier parts re-used, spine / bar / belt / saddle new."""
    import arm
    k = ("armsrc", r)
    if k not in _STAGE_CACHE:
        _STAGE_CACHE[k] = arm._parts_at(r, 0.7, 0.0, 0.0, with_ribbon=False, with_fasteners=False)
    out = []
    for n, prov, wp in _STAGE_CACHE[k]:
        if n in KEEP_FIXED or n in KEEP_MOVING:
            out.append((n, prov, wp.translate((0, 0, z_arm))))
        elif n in SHIFT_FIXED:
            out.append((n, prov, wp.translate((D_END, 0, z_arm))))
    sp = vslot("2020", SPINE_X[1] - SPINE_X[0]).rotate((0, 0, 0), (0, 1, 0), 90).translate((SPINE_X[0], Y0, z_arm + 88.0))
    out.append(("spine_2020_280", "bought", sp))
    bar = vslot("2020", BAR_L).rotate((0, 0, 0), (0, 1, 0), 90).translate((BAR_X0 + r, Y0, z_arm + 40.0))
    out.append(("bar_2020_316", "bought", bar))
    x_idl = 335.0 + D_END
    belt = _box(-97, x_idl, -81.5, -75.5, 88 + 6.4 - 0.8, 88 + 6.4 + 0.8).union(_box(-97, x_idl, -81.5, -75.5, 88 - 6.4 - 0.8, 88 - 6.4 + 0.8))
    out.append(("gt2_belt_6mm_short", "owned", belt.translate((0, 0, z_arm))))
    out.append(("so100_saddle", "printed", saddle_local().translate((r, 0, z_arm))))
    return out


def stage_mass_items(r, z_arm):
    """(name, kg, com) for the stage; masses from arm_report (REV5 parts) or length-scaled; saddle from its volume."""
    items = []
    for n, prov, wp in stage_parts(r, z_arm):
        sh = wp.val()
        c = sh.Center() if not hasattr(sh, "CenterOfBoundBox") else sh.CenterOfBoundBox()
        c = np.array([c.x, c.y, c.z])
        if n == "spine_2020_280":
            m = 0.50 * 0.280
        elif n == "bar_2020_316":
            m = 0.50 * BAR_L / 1000
        elif n == "gt2_belt_6mm_short":
            m = 0.0085 * 0.55
        elif n == "so100_saddle":
            m = sh.Volume() * 1.27e-3 * 0.75 / 1000.0
        else:
            m = ARM_MASS.get(n, 0.0)
        items.append((f"stage/{n}", m, c))
    items.append(("stage/fasteners (lumped)", 0.080, np.array([0.0 + r * 0.5, Y0, z_arm + 60])))
    items.append(("stage/ribbon+loop+bus cable (lumped)", 0.050, np.array([60.0, Y0 - 30, z_arm + 90])))
    return items


MOVING_STAGE = {"carrier", "axle_strip_top", "axle_strip_bottom", "wheel_front_top", "wheel_rear_bottom", "wheel_front_bottom",
                "wheel_rear_top", "axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "belt_clamp",
                "ribbon_bridge_tray", "bar_2020_316", "so100_saddle"}


# ------------------------------------------------------------------ non-arm robot mass (current reports)
def _rep(s):
    return json.load(open(os.path.join(CAD, "out", f"{s}_report.json")))


BASE_R, MAST_R, HEAD_R = _rep("base"), _rep("mast"), _rep("head")
CARR_KG = MAST_R["carriage"]["mass_kg"]


def nonarm_items(z_arm, b_extra=True):
    mc = np.array(MAST_R["cg_global_mm"], float); mc[2] += CARR_KG * (z_arm - 600.0) / MAST_R["total_mass_kg"]
    it = [("base", BASE_R["total_mass_kg"], np.array(BASE_R["cg_global_mm"], float)),
          ("mast (+lift carriage at z_arm)", MAST_R["total_mass_kg"], mc),
          ("head", HEAD_R["total_mass_kg"], np.array(HEAD_R["cg_global_mm"], float))]
    if b_extra:
        it.append(("B electronics: 12 V 8 A buck + fuse + USB hub (tray)", 0.10, np.array([60.0, 60.0, 130.0])))
    return it


def cg(items):
    M = sum(i[1] for i in items)
    return M, np.sum([i[1] * np.asarray(i[2]) for i in items], axis=0) / M


# support polygons (contact points z = 0); the front caster is the 11 mm catch wheel (nod, not tip)
POLY_STOCK = dict(name="base rev G (rear centre caster)", pts=[(190, 0), (0, -160), (-190, 0)], names=["R wheel", "rear caster", "L wheel"])
POLY_CC = dict(name="rear corner casters (base rev H / spec recommendation)", pts=[(190, 0), (150, -170), (-150, -170), (-190, 0)],
               names=["R wheel", "R corner caster", "L corner caster", "L wheel"])


def stability(items, z_push, poly):
    M, c = cg(items)
    P = poly["pts"]; nm = poly["names"]; n = len(P)
    rows = []
    for i in range(n):
        a, b = np.array(P[i], float), np.array(P[(i + 1) % n], float)
        if i == n - 1 and poly is not None and nm[i].endswith("wheel") and nm[0].endswith("wheel"):
            kind = "front (wheel-wheel: nods onto the catch caster)"
        else:
            kind = "tip edge"
        e = b - a; nrm = np.array([e[1], -e[0]]) / np.linalg.norm(e)    # outward normal for CW order
        d = float(np.dot(np.mean(np.array(P, float), axis=0) - a, nrm))
        if d > 0:
            nrm = -nrm
        m = float(-np.dot(c[:2] - a, nrm))                              # +inside
        rows.append(dict(edge=f"{nm[i]} - {nm[(i + 1) % n]}", kind=kind, margin_mm=round(m, 1),
                         push_N_at_tcp=round(M * G * m / max(z_push, 1.0), 1), lat_g=round(m / c[2], 3)))
    tips = [r_ for r_ in rows if r_["kind"] == "tip edge"]
    w = min(tips, key=lambda r_: r_["push_N_at_tcp"])
    return dict(mass_kg=round(M, 3), cg_mm=[round(float(x), 1) for x in c], edges=rows, weakest=w)


def carriage_moment(items, x_ref=spec.CARRIAGE_FACE_X):
    """Moment about Y on the lift carriage (arm.py convention: about the carriage face x = -125) and per-wheel load at the
    160 mm lift wheel-pair spacing (M / 0.160 / 2)."""
    M = sum(m * G * (c[0] - x_ref) / 1000.0 for _, m, c in items)
    return dict(M_Nm=round(M, 2), lift_wheel_N=round(M / 0.160 / 2, 1))


def carrier_wheel_loads(moving_items, r):
    """arm.py convention: W (S + d) / S on the loaded front-top wheel, W d / S on the rear-bottom wheel; d = CG ahead of the
    front axle (x 23 + r). Also torsion about X (lateral CG offset) reacted by the top/bottom wheel rows 39.4 mm apart."""
    W = sum(m for _, m, _ in moving_items) * G
    _, c = cg(moving_items)
    S = 120.0; xf = 23.0 + r
    d = c[0] - xf
    Mx = sum(m * G * (cc[1] - Y0) / 1000.0 for _, m, cc in moving_items)
    return dict(W_N=round(W, 1), d_mm=round(d, 1), front_top_N=round(W * (S + d) / S, 1), rear_bottom_N=round(W * d / S, 1),
                torsion_Nm=round(Mx, 2), lateral_per_wheel_N=round(abs(Mx) / 0.0394 / 2, 1))


# ------------------------------------------------------------------ clearance
def _box_sd(P, b):
    """Signed distance (mm, + outside) of points to an axis-aligned box (x0,x1,y0,y1,z0,z1)."""
    lo = np.array([b[0], b[2], b[4]]); hi = np.array([b[1], b[3], b[5]])
    c = (lo + hi) / 2; h = (hi - lo) / 2
    q = np.abs(P - c) - h
    out = np.linalg.norm(np.maximum(q, 0), axis=1)
    ins = np.minimum(np.max(q, axis=1), 0)
    return out + ins


_RBOX = {}


def _robot_boxes0():
    """Bounding boxes (z relative to z_arm, x at r = 0) of the stage parts the SO-100 could hit, split fixed / moving, plus the
    mast column and the head (absolute). Cheap stand-ins for the IK scan; the final pose check uses the real meshes."""
    if not _RBOX:
        fixed, moving = [], []
        for n, prov, wp in stage_parts(0.0, 0.0):
            if n in ("so100_saddle", "bar_2020_316"):
                continue
            b = wp.val().BoundingBox()
            bx = (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)
            (moving if n in MOVING_STAGE else fixed).append((f"stage/{n}", bx))
        _RBOX["fixed"], _RBOX["moving"] = fixed, moving
    return _RBOX


def robot_boxes(r, z_arm):
    R0 = _robot_boxes0()
    out = [(n, (b[0], b[1], b[2], b[3], b[4] + z_arm, b[5] + z_arm)) for n, b in R0["fixed"]]
    out += [(n, (b[0] + r, b[1] + r, b[2], b[3], b[4] + z_arm, b[5] + z_arm)) for n, b in R0["moving"]]
    out += [("mast column", (-185.0, -145.0, -120.0, -100.0, 110.0, 1110.0)), ("head envelope", (-295.0, -35.0, -240.0, 20.0, 1110.0, 1300.0)),
            ("lift carriage adapter", (-190.0, -125.0, -145.0, -75.0, z_arm - 90.0, z_arm + 90.0))]
    return out


def env_boxes(include_basket=True, r=None, z_arm=None):
    B = [("shelf board z350", BOARDS[0]), ("shelf board z850", BOARDS[1]), ("shelf upright -Y", UPRIGHTS[0]),
         ("shelf upright +Y", UPRIGHTS[1]), ("shelf back", BACKP[0])]
    if include_basket:
        B.append(("basket (solid to the rim z 204)", (BASKET["x"][0], BASKET["x"][1], BASKET["y"][0], BASKET["y"][1], BASKET["z"][0], BASKET["z"][1])))
    B.append(("floor", (-2000, 2000, -2000, 2000, -100, 0)))
    if r is not None:
        B += robot_boxes(r, z_arm)
    return B


def robot_clearance(q, r, z_arm, stride=3):
    """Min distance of SO-100 mesh vertices (moving links; the base link vs everything but the saddle) to every robot part
    near it, using VTK implicit distance on the tessellated CadQuery solids. Returns sorted [(dist, so_link, part)]."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk
    pts = so_points_world(q, r, z_arm, stride=stride)
    allP = np.vstack(list(pts.values()))
    lo, hi = allP.min(0) - 40, allP.max(0) + 40
    base_p, head_p = static_subs()
    cand = [("base/" + n, w) for n, _, w in base_p] + [("head/" + n, w) for n, _, w in head_p] + \
           [("mast/" + n, w) for n, _, w in mast_parts(z_arm)] + [("stage/" + n, w) for n, _, w in stage_parts(r, z_arm)]
    res = []
    for name, wp in cand:
        if name in ("stage/so100_saddle", "stage/bar_2020_316"):
            continue
        sh = wp.val() if isinstance(wp, cq.Workplane) else wp
        bb = sh.BoundingBox()
        if bb.xmax < lo[0] or bb.xmin > hi[0] or bb.ymax < lo[1] or bb.ymin > hi[1] or bb.zmax < lo[2] or bb.zmin > hi[2]:
            continue
        vs, tr = sh.tessellate(0.5, 0.5)
        if not tr:
            continue
        poly = vtk.vtkPolyData(); vp = vtk.vtkPoints()
        vp.SetData(numpy_to_vtk(np.array([[v.x, v.y, v.z] for v in vs]), deep=True)); poly.SetPoints(vp)
        ca = vtk.vtkCellArray()
        for t in tr:
            ca.InsertNextCell(3); [ca.InsertCellPoint(i) for i in t]
        poly.SetPolys(ca)
        imp = vtk.vtkImplicitPolyDataDistance(); imp.SetInput(poly)
        for ln, P in pts.items():
            sel = P[np.all((P > np.array([bb.xmin, bb.ymin, bb.zmin]) - 40) & (P < np.array([bb.xmax, bb.ymax, bb.zmax]) + 40), axis=1)]
            if not len(sel):
                continue
            d = min(imp.EvaluateFunction(*p) for p in sel)
            res.append((round(float(d), 1), ln, name))
    return sorted(res)[:6]


def env_clearance(q, r, z_arm, include_basket=True, skip_links=(), stride=2):
    pts = so_points_world(q, r, z_arm, stride=stride)
    out = []
    for nm, b in env_boxes(include_basket, r, z_arm):
        best = (1e9, None)
        for ln, P in pts.items():
            if ln in skip_links:
                continue
            d = float(_box_sd(P, b).min())
            if d < best[0]:
                best = (d, ln)
        out.append(dict(obstacle=nm, min_mm=round(best[0], 1), link=best[1]))
    return sorted(out, key=lambda x: x["min_mm"])


def quick_env_ok(q, r, z_arm, include_basket=True, skip=()):
    c = env_clearance(q, r, z_arm, include_basket, skip, stride=4)
    return min(x["min_mm"] for x in c), c


# ------------------------------------------------------------------ poses
def _worst_ratio(q, r, z_arm, pl=0.35):
    t = joint_torques(q, r, z_arm, pl)
    return max(abs(t["shoulder_lift"]), abs(t["elbow_flex"]), abs(t["wrist_flex"]))


def solve_pose(name, target, approach, r_list, z_list, jaw_axis=None, include_basket=True, skip=()):
    """Scan the stage extension r (and lift height) - the stage is a 6th (prismatic) joint - and keep the solution that is
    exact (< 1 mm, < 2 deg), clear of every box by > 5 mm, and has the lowest worst-joint gravity torque with a 0.35 kg item."""
    best = None; prev = None
    for za in z_list:
        for r in r_list:
            seeds = None
            if prev is not None:
                seeds = [prev] + [np.array(x) for x in [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.4, -2.2, 0.6, 0.0), (0, 2.8, -0.8, -1.0, 0.0),
                                                       (0, 1.0, -0.5, -1.2, 0.0), (0.8, 2.0, -1.5, -0.3, 0.0), (-0.8, 2.0, -1.5, -0.3, 0.0)]]
            sols = ik(target, approach, r, za, jaw_axis, seeds=seeds)
            for s in sols:
                ok = s["pos_err_mm"] < 1.0 and s["dir_err_deg"] < 2.0
                q = q_from(s["q"])
                m, _ = quick_env_ok(q, r, za, include_basket, skip) if ok else (-99.0, None)
                ok = ok and m > 5.0
                score = (0 if ok else 1, _worst_ratio(q, r, za) if ok else s["pos_err_mm"] + s["dir_err_deg"])
                if best is None or score < best[0]:
                    best = (score, s, m, r, za)
                if ok:
                    prev = s["q"]
    sc, s, m, r, za = best
    return dict(name=name, target=list(map(float, target)), approach=list(map(float, approach)), r=float(r), z_arm=float(za),
                feasible=sc[0] == 0, q=[round(float(x), 4) for x in s["q"]], pos_err_mm=round(s["pos_err_mm"], 2),
                dir_err_deg=round(s["dir_err_deg"], 2), env_min_mm=round(m, 1))


def stow_search(r=0.0, z_arm=300.0):
    """Folded travel pose: minimise the SO-100's top height and plan-view overhang while staying >= 10 mm off the basket rim,
    the stage and the saddle (vertex sampling), pan 0."""
    best = None
    for q2 in np.linspace(0.0, 3.5, 36):
        for q3 in np.linspace(-3.14, 0.0, 33):
            for q4 in np.linspace(-2.5, 1.2, 19):
                q = q_from([0.0, q2, q3, q4, 0.0])
                pts = so_points_world(q, r, z_arm, stride=12, links=["upper_arm", "lower_arm", "wrist", "gripper", "jaw"])
                P = np.vstack(list(pts.values()))
                ztop = P[:, 2].max(); xmax = P[:, 0].max(); xmin = P[:, 0].min()
                if P[:, 2].min() < BASKET["z"][1] + 15:
                    continue
                # stay clear of the spine / end cap / nose envelope (x < 192, z < z_arm + 120) and the saddle deck
                if np.any((P[:, 0] < 195) & (P[:, 2] < z_arm + 125) & (np.abs(P[:, 1] - Y0) < 40)):
                    continue
                if np.any((P[:, 0] > XP0 - 75) & (P[:, 0] < XP0 + 30) & (P[:, 2] < z_arm + ZB_OFF + 2) & (np.abs(P[:, 1] - Y0) < 62)):
                    continue
                score = ztop + 0.5 * max(0.0, xmax - 330.0) + 0.2 * max(0.0, 150 - xmin)
                if best is None or score < best[0]:
                    best = (score, [0.0, q2, q3, q4, 0.0], ztop, xmin, xmax)
    return best


# ------------------------------------------------------------------ rendering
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


SO_COL = {"3d_printed": (1.0, 0.80, 0.12), "sts3215": (0.08, 0.08, 0.09)}


def so_actors(q, r, z_arm):
    Tw = link_T_world(q, r, z_arm)
    acts = []
    for ln, L in K.LINKS.items():
        for m in L["meshes"]:
            col = SO_COL["sts3215"] if "Motor" in m else SO_COL["3d_printed"]
            acts.append(stl_actor(os.path.join(K.VEND, m), Tw[ln], col))
    return acts


def robot_assembly(r, z_arm, pk, items=()):
    from cadquery.occ_impl.assembly import toVTK  # noqa
    import arm
    a = cq.Assembly(name=f"AutoCart_B_{pk}")
    base_p, head_p = static_subs()
    alu, dark = cq.Color(0.78, 0.80, 0.82), cq.Color(0.15, 0.15, 0.17)

    def col(sub, n, prov):
        if "2020" in n or "2040" in n or "strip" in n:
            return alu
        if any(k in n for k in ("nema", "motor", "battery", "laptop", "lidar", "esp32", "fastener", "belt", "axle", "screw", "harness")):
            return dark
        if n.startswith("wheel") or "caster" in n:
            return cq.Color(0.92, 0.92, 0.92)
        return {"bought": cq.Color(0.89, 0.44, 0.12), "owned": cq.Color(0.55, 0.58, 0.62), "printed": cq.Color(0.18, 0.56, 0.51)}.get(prov, dark)
    for n, prov, w in base_p:
        a.add(w, name=f"base/{n}", color=col("base", n, prov))
    for n, prov, w in mast_parts(z_arm):
        a.add(w, name=f"mast/{n}", color=col("mast", n, prov))
    for n, prov, w in head_p:
        a.add(w, name=f"head/{n}", color=col("head", n, prov))
    for n, prov, w in stage_parts(r, z_arm):
        a.add(w, name=f"stage/{n}", color=col("stage", n, prov))
    shelf_c = cq.Color(0.80, 0.68, 0.50, 0.35)
    for i, b in enumerate(BOARDS + UPRIGHTS + BACKP):
        a.add(_box(*b), name=f"shelf/p{i}", color=shelf_c)
    for i, (x, y, z) in enumerate(items):
        a.add(cq.Workplane("XY").circle(CAN["d"] / 2).extrude(CAN["h"]).translate((x, y, z)), name=f"item{i}", color=cq.Color(0.85, 0.2, 0.2))
    return a


VIEWS = {"iso": ((1.0, -1.2, 0.8), (0, 0, 1)), "right": ((1.0, 0.0, 0.0), (0, 0, 1)), "top": ((0.0, 0.0, 1.0), (0, 1, 0)),
         "front": ((0.0, 1.0, 0.0), (0, 0, 1))}


def render_pose(pk, q, r, z_arm, items=(), views=("iso", "right", "top"), size=(1400, 1050), extra_actors=()):
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    assy = robot_assembly(r, z_arm, pk, items)
    ren = toVTK(assy, tolerance=0.4, angularTolerance=0.35)
    for act in so_actors(q, r, z_arm):
        ren.AddActor(act)
    for act in extra_actors:
        ren.AddActor(act)
    ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
    paths = []
    for v in views:
        cam = ren.GetActiveCamera()
        d, up = VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        cam.SetParallelProjection(v != "iso")
        ren.ResetCamera(); cam.Zoom(1.1)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.ReadFrontBufferOff(); f.Update()
        w = vtk.vtkPNGWriter(); p = os.path.join(OUTDIR, f"B_{pk}_{v}.png"); w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(p)
    return paths, assy


def so100_brep(q, r, z_arm):
    """SO-100 links as OCC shells (triangulated) placed in the world, for STEP export."""
    from OCP.StlAPI import StlAPI_Reader
    from OCP.TopoDS import TopoDS_Shape
    Tw = link_T_world(q, r, z_arm)
    out = []
    for ln, L in K.LINKS.items():
        for m in L["meshes"]:
            s = TopoDS_Shape(); StlAPI_Reader().Read(s, os.path.join(K.VEND, m))
            sh = cq.Shape.cast(s)
            T = Tw[ln]
            M = cq.Matrix([list(T[0]), list(T[1]), list(T[2])])
            out.append((f"so100/{os.path.splitext(os.path.basename(m))[0]}", sh.transformGeometry(M)))
    return out


# ------------------------------------------------------------------ current design (REV5) comparison from arm_report
def current_items(z_arm, payload):
    cv = ARM_REPORT["mass_breakdown"]["cg_vs_reach_elbow_payload"]
    key = "reach209_elbow0" + ("_payload0.5" if payload else "")
    e = cv[key]; dz = z_arm - 600.0
    it = [("arm carriage group", e["carriage"]["mass_kg"], np.array(e["carriage"]["cg"]) + [0, 0, dz])]
    mov = e["moving"]
    if payload:   # rescale the 0.5 kg entry to the requested payload
        m0 = 1.016; c0 = np.array(cv["reach209_elbow0"]["moving"]["cg"]) + [0, 0, dz]
        tcp = np.array(e["tcp"]) + [0, 0, dz]
        it += [("arm moving group", m0, c0), ("payload", payload, tcp)]
    else:
        it.append(("arm moving group", mov["mass_kg"], np.array(mov["cg"]) + [0, 0, dz]))
    s75 = ARM_REPORT["mass_breakdown"]["with_structural_print_density_075"]
    it.append(("arm structural-print adder", s75["total"] - 1.836, np.array(e["total"]["cg"]) + [0, 0, dz]))
    return it, np.array(e["tcp"]) + [0, 0, dz]


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--step", action="store_true")
    A = ap.parse_args()
    t0 = time.time()
    R = dict(variant="B: SO-100 on a 280 mm spine / 118 mm stroke telescoping stage", params=dict(
        spine_x=SPINE_X, end_shift=D_END, r_hard=R_HARD, r_soft=R_SOFT, bar=(BAR_X0, BAR_X0 + BAR_L), xp0=XP0, zb_off=ZB_OFF,
        tcp_in_gripper_m=TCP_GRIP.tolist()))

    # --- SO-100 geometry facts from the URDF
    jf0, _ = K.joint_frames({})
    L1 = float(np.linalg.norm(jf0["elbow_flex"][0] - jf0["shoulder_lift"][0]) * 1000)
    L2 = float(np.linalg.norm(jf0["wrist_flex"][0] - jf0["elbow_flex"][0]) * 1000)
    q0 = {}
    Tg = K.fk(q0)["gripper"]
    p_tcp0 = (Tg @ np.r_[TCP_GRIP, 1])[:3]
    L3 = float(np.linalg.norm(p_tcp0 - jf0["wrist_flex"][0]) * 1000)
    R["so100_geometry"] = dict(shoulder_lift_above_base_mm=round(jf0["shoulder_lift"][0][2] * 1000, 1),
                               shoulder_offset_from_pan_mm=round(abs(jf0["shoulder_lift"][0][1] - jf0["shoulder_pan"][0][1]) * 1000, 1),
                               upper_arm_mm=round(L1, 1), forearm_mm=round(L2, 1), wrist_flex_to_tcp_mm=round(L3, 1),
                               max_reach_from_shoulder_mm=round(L1 + L2 + L3, 1),
                               urdf_link_masses_kg={k: v["mass"] for k, v in K.LINKS.items()},
                               mass_estimate_kg=round(SO_BASE_MASS + sum(v["mass"] for k, v in K.LINKS.items() if k != "base") + SO_CABLES, 3))

    # --- poses
    zl, zh = 300.0, 760.0
    RL = list(np.arange(R_SOFT[0], R_SOFT[1] + 0.1, 9.833))
    poses = {}
    poses["pick_low"] = solve_pose("pick_low", (520.0, Y0, 350.0 + 60.0), (1, 0, 0), RL, [300.0, 360.0], jaw_axis=(0, 0, 1))
    poses["pick_high"] = solve_pose("pick_high", (520.0, Y0, 850.0 + 60.0), (1, 0, 0), RL, [720.0, 760.0, 800.0, 840.0], jaw_axis=(0, 0, 1))
    poses["place_basket"] = solve_pose("place_basket", BASKET_MAIN, (0, 0, -1), RL, [300.0, 340.0])
    st = stow_search(0.0, 300.0)
    poses["stow"] = dict(name="stow", r=0.0, z_arm=300.0, q=[round(float(x), 4) for x in st[1]], top_z_mm=round(float(st[2]), 1),
                         x_span_mm=[round(float(st[3]), 1), round(float(st[4]), 1)])

    # reach sweep: every grasp x behind the shelf face, both shelves, approach +X, max stroke
    sweep = []
    for shelf, zt, za in (("low", 350.0, zl), ("high", 850.0, zh)):
        for xg in (470.0, 520.0, 570.0, 620.0, 670.0):
            for zg in (zt + 40.0, zt + 100.0):
                s = solve_pose("sweep", (xg, Y0, zg), (1, 0, 0), RL, [za], jaw_axis=(0, 0, 1))
                q = q_from(s["q"])
                tq = joint_torques(q, s["r"], za, 0.35)
                sweep.append(dict(shelf=shelf, x=xg, z=zg, z_arm=za, r=round(s["r"], 1), ok=s["feasible"],
                                  pos_err=s["pos_err_mm"], dir_err=s["dir_err_deg"], env_min=s["env_min_mm"],
                                  tau_lift_035=round(abs(tq["shoulder_lift"]), 3), tau_elbow_035=round(abs(tq["elbow_flex"]), 3)))
    R["reach_sweep_horizontal_approach"] = sweep
    # basket corners (top-down drop, item bottom 20 mm over the rim with a 120 mm can hanging -> TCP 60 mm above can centre)
    bk = []
    for (x, y) in [(110, -175), (110, -50), (160, -175), (160, -50), (205, -115), (240, -185), (240, -42), (310, -115), (310, -180), (310, -50)]:
        s = solve_pose("basket", (x, y, DROP_Z), (0, 0, -1), RL[:5], [300.0, 340.0])
        bk.append(dict(x=x, y=y, r=s["r"], z_arm=s["z_arm"], ok=s["feasible"], pos_err=s["pos_err_mm"],
                       dir_err=s["dir_err_deg"], env_min=s["env_min_mm"], q=s["q"]))
    R["basket_drop_points"] = bk

    # --- statics per pose
    out_p = {}
    for pk, P in poses.items():
        q = q_from(P["q"]); r = P["r"]; za = P["z_arm"]
        p, a, j = tcp_world(q, r, za)
        row = dict(P, tcp=[round(float(x), 1) for x in p], approach=[round(float(x), 3) for x in a],
                   shoulder_lever_mm=round(lever_mm(q, r, za), 1),
                   joints_deg={n: round(math.degrees(v), 1) for n, v in q.items()})
        row["env_clearance"] = env_clearance(q, r, za, include_basket=(pk != "place_basket" or True))
        row["robot_clearance_top6"] = robot_clearance(q, r, za)
        tq = {}
        for pl in PAYLOADS:
            if pk == "stow" and pl:
                continue
            t = joint_torques(q, r, za, pl)
            tq[f"{pl}kg"] = {k: round(v, 3) for k, v in t.items()}
        row["torque_Nm"] = tq
        sf = {}
        for pl in PAYLOADS:
            if f"{pl}kg" not in tq:
                continue
            worst = max(("shoulder_lift", "elbow_flex", "wrist_flex"), key=lambda n: abs(tq[f"{pl}kg"][n]))
            sf[f"{pl}kg"] = dict(worst_joint=worst, tau=abs(tq[f"{pl}kg"][worst]),
                                 **{sv: round(st_ * HOT_DERATE / max(abs(tq[f"{pl}kg"][worst]), 1e-6), 2) for sv, st_ in SERVOS.items()})
        row["servo_sf_hot"] = sf
        # max payload at SF 2 (dynamic) and SF 3 (hold) on the worst joint, 12 V @ 11 V and 7.4 V @ 7.4 V
        mp = {}
        for sv in ("STS3215 7.4V (C001) @7.4V", "STS3215 12V (C018) @11V buck"):
            for sfr in (2.0, 3.0):
                lo_, hi_ = 0.0, 3.0
                for _ in range(30):
                    mid = (lo_ + hi_) / 2
                    t = joint_torques(q, r, za, mid)
                    w = max(abs(t["shoulder_lift"]), abs(t["elbow_flex"]), abs(t["wrist_flex"]))
                    if SERVOS[sv] * HOT_DERATE / w >= sfr:
                        lo_ = mid
                    else:
                        hi_ = mid
                mp[f"{sv} SF{sfr:.0f}"] = round(lo_, 3)
        row["max_payload_kg"] = mp
        # robot mass / CG / stability / carriage / carrier wheels
        st_items = stage_mass_items(r, za)
        for pl in (0.0, 0.5):
            so_it = so_mass_items(q, r, za, pl)
            arm_items = st_items + so_it
            allit = nonarm_items(za) + arm_items
            zt = p[2]
            row[f"stability_{pl}kg"] = {"stock": stability(allit, zt, POLY_STOCK), "corner_casters": stability(allit, zt, POLY_CC)}
            row[f"carriage_{pl}kg"] = carriage_moment(arm_items)
            mov = [i for i in st_items if i[0].split("/", 1)[1] in MOVING_STAGE] + so_it
            row[f"carrier_wheels_{pl}kg"] = carrier_wheel_loads(mov, r)
            row[f"arm_mass_{pl}kg"] = round(sum(i[1] for i in arm_items), 3)
        out_p[pk] = row
    R["poses"] = out_p

    # --- current design (REV5, at the software cap r 209 / elbow 0 / TCP x 599) for comparison
    cur = {}
    for za in (zl, 880.0):
        for pl in (0.0, 0.5):
            it, tcp = current_items(za, pl)
            allit = nonarm_items(za, b_extra=False) + it
            cur[f"z{int(za)}_{pl}kg"] = dict(tcp=tcp.tolist(), stock=stability(allit, tcp[2], POLY_STOCK),
                                            corner_casters=stability(allit, tcp[2], POLY_CC), carriage=carriage_moment(it),
                                            arm_mass=round(sum(i[1] for i in it), 3))
    R["current_rev5_at_cap"] = cur
    R["current_rev5_carrier_wheels"] = ARM_REPORT["wheels"]["loads_N"]

    # --- renders
    if not A.no_render:
        items = {"pick_low": [(520.0, Y0, 350.0)], "pick_high": [(520.0, Y0, 850.0)], "place_basket": [], "stow": []}
        R["renders"] = []
        for pk, P in poses.items():
            q = q_from(P["q"])
            paths, assy = render_pose(pk, q, P["r"], P["z_arm"], items[pk])
            R["renders"] += [os.path.relpath(p, HERE) for p in paths]
            if A.step:
                for n, sh in so100_brep(q, P["r"], P["z_arm"]):
                    assy.add(sh, name=n, color=cq.Color(1.0, 0.8, 0.12))
                assy.save(os.path.join(OUTDIR, f"B_{pk}.step"))
            print(pk, "rendered", round(time.time() - t0, 1), "s", flush=True)
    R["runtime_s"] = round(time.time() - t0, 1)
    with open(os.path.join(HERE, "results.json"), "w") as f:
        json.dump(R, f, indent=1, default=float)
    print("done", R["runtime_s"])


if __name__ == "__main__":
    main()

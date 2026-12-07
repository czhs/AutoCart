"""AutoCart full-robot integration v5: TWO END-EFFECTOR MODULES on one telescoping stage (spec END-EFFECTOR MODULE SWITCH).
base rev H2, mast rev3f (C1 200 mm wheel pairs, one umbilical), head rev3.3, arm stage REV5.1 with the UNIVERSAL carrier
(arm_so100.p_carrier_u, printed once, fitted for both modules) and the bin funnel clips (fitted for both modules), plus ONE of:
  END_EFFECTOR = "so100" (DEFAULT): SO-ARM100 (12 V STS3215) on the printed deck, cad/src/arm_so100.py rev 2
  END_EFFECTOR = "elbow" (FALLBACK): REV5.1 180 deg elbow + 130 mm forearm + SER0044 gripper + wrist cam, cad/src/arm.py (unchanged)

Module selection (ONE switch): spec.END_EFFECTOR, overridden per run by `--ee=so100|elbow` or the env var AUTOCART_EE.
Every stage writes out/integration_data/v5_<ee>/<stage>.json (stages can run in parallel, both modules too):
  python3 src/assembly.py [--ee=so100|elbow] checks   # interferences (+ SO-100 real-mesh link clearance) + shelf + mass/CG/stability
                                                      # (+ module payload, + 4 kg basket, drawer open) + clearance + reach + lidar
  python3 src/assembly.py [--ee=...] sweep            # elbow: lift x reach x ELBOW grid with the largest item; so100: lift x reach x
                                                      # arm-configuration grid + the 30 verified chains re-checked on the real CAD
  python3 src/assembly.py [--ee=...] pan              # head pan sweep at the stop / soft limits vs the module at the top / stow
  python3 src/assembly.py [--ee=...] cables           # cable length + clearance table at every joint-extreme combination
  python3 src/assembly.py [--ee=...] export           # out/AutoCart_<ee>_<pose>.step
  python3 src/assembly.py [--ee=...] render           # out/AutoCart_<ee>_<pose>_{iso,front,right,top,rear_iso}.png
  python3 src/assembly.py [--ee=...] web              # elbow: out/web/ (unchanged path); so100: out/web_so100/ (<group>.glb + rig.json)
  python3 src/assembly.py [--ee=...] robot            # elbow: urdf/autocart.urdf + sim/model/autocart.xml (meshes/visual, meshes)
                                                      # so100: urdf/autocart_so100.urdf + sim/model/autocart_so100.xml
                                                      #        (meshes/visual_so100 + meshes/so100, sim/model/meshes_so100)
  python3 src/assembly.py report5                     # out/integration_report_v5.md from BOTH modules' data + integration_validation/v5
  python3 src/assembly.py report4                     # (history) v4 report generator, elbow data
"""
import os, sys, json, math, glob, struct, time, warnings, fnmatch, shutil, subprocess
sys.path.insert(0, os.path.dirname(__file__))
warnings.simplefilter("ignore")
import numpy as np
import cadquery as cq
import spec
from common import OUT, STL_DIR, VIEWS, C_BOUGHT, C_OWNED, C_PRINTED, C_DARK, C_ALU
import base, mast, arm, head


# ------------------------------------------------------------------ END-EFFECTOR MODULE SWITCH (integration v5)
def _ee_select():
    ee = None
    for a in list(sys.argv[1:]):
        if a.startswith("--ee="):
            ee = a.split("=", 1)[1].strip()
            sys.argv.remove(a)
    ee = ee or os.environ.get("AUTOCART_EE") or getattr(spec, "END_EFFECTOR", "elbow")
    if ee not in ("so100", "elbow"):
        raise SystemExit(f"END_EFFECTOR must be 'so100' or 'elbow', got {ee!r}")
    os.environ["AUTOCART_EE"] = ee          # sweep worker subprocesses inherit the module
    return ee


EE = _ee_select()
SO = EE == "so100"
import arm_so100 as AS                    # universal carrier + funnel clips (both modules) and the SO-100 module

PROJ = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SUBS = {"base": base, "mast": mast, "arm": arm, "head": head}
PAYLOAD = float(spec.SO100_ITEM_MAX_KG["front_row_le_100mm"]) if SO else 0.5   # kg at the TCP: SO-100 item cap 0.25 / elbow sizing load 0.5
PAYLOAD_SIM1 = 0.35                             # kg: so100_on_stage.md SIM1 / gate M1 tip case (high shelf, r 339, 0.35 kg)
BASKET_KG = spec.LOAD_REQ["basket_load_kg"]     # 4 kg in the drawer bin
G = 9.81
STAGE = "misc"
REPORTS = {s: json.load(open(os.path.join(OUT, f"{s}_report.json"))) for s in SUBS}
REPORTS_SO = json.load(open(os.path.join(OUT, "arm_so100_report.json")))
JOINTS = {s: json.load(open(os.path.join(OUT, f"{s}_joints.json"))) for s in SUBS}
T0 = time.time()

# limits taken from the subsystem joint files (spec.py still carries older numbers - see report change requests)
MJ = JOINTS["mast"]["joints"]["z_arm"]
Z_HARD = tuple(MJ["range"])                     # 290 / 971.6 (bottom stop / top EVA pad crushed)
Z_SOFT = tuple(MJ["software_range"])            # 300 / 960
AJ = JOINTS["arm"]["joints"]
R_SOFT = tuple(AJ["reach"]["range"])            # 0 / 339
R_HARD = tuple(AJ["reach"]["hard_stops"])       # -3 / 342
R_CAP0 = AJ["reach"]["software_cap_when_elbow_below_90deg"]   # 209 (TCP x <= 599 at elbow 0)
EJ = AJ["elbow_deg"]
ELBOW_RANGE = tuple(EJ["range"])                # 0 / 180
ELBOW_SWING_MIN_Z = 420.0                       # arm REV5.1 CR: elbow moves only with z_arm >= 420 (R-E4); verified by the sweep below
HJ = JOINTS["head"]["joints"]["pan_deg"]
PAN_SOFT = tuple(HJ["range_soft_deg"])          # -117 / 117
PAN_MECH = tuple(HJ["range_mech_deg"])          # -120 / 120 (external yaw stop; servo internal +-135)
PAN_ORIGIN = tuple(HJ["origin"])                # (-165, -85, 1166.5)
THETA = lambda g: -45.0 + 94.5 * g              # driven finger angle (deg) vs grip_open (arm_joints.json)
G_PARALLEL = 45.0 / 94.5                        # grip_open at theta 0 (parallel jaws, 55 mm)
FOREARM_L, ELB_DROP = arm.FOREARM_L, arm.DROP   # 130 / 45
PIV_FA = (102.0, 37.0, -45.0)                   # driven-finger pivot in the forearm frame (elbow axis origin, elbow 0)

# integration poses (explicit elbow; spec POSE_* still carry the REV4 values, see change requests)
POSES = {
    "stow": dict(z_arm=350.0, reach=0.0, elbow_deg=180.0, pan_deg=0.0, tilt_deg=-40.0, grip_open=1.0),        # arm CR: stow z 350
    "default": dict(z_arm=600.0, reach=150.0, elbow_deg=0.0, pan_deg=0.0, tilt_deg=-40.0, grip_open=0.7),
    "high_reach": dict(z_arm=945.0, reach=R_CAP0, elbow_deg=0.0, pan_deg=0.0, tilt_deg=-40.0, grip_open=0.4),  # TCP (599, -110, 900); high-board window z_arm 938.5..960
    "elbow_drop": dict(z_arm=450.0, reach=60.0, elbow_deg=180.0, pan_deg=0.0, tilt_deg=-40.0, grip_open=1.0),  # item released over the bin
}
ITEM = dict(along=(0.0, 80.0), lat=(-40.0, 40.0), z=(-130.0, 20.0))   # largest demo item 80x80x150 rel. TCP, off-centre outward + hanging
POSES_ELBOW = POSES

# SO-100 integration poses (spec.SO100_POSES rev 2: verified robot_b IK chains; stage reach mm, lift z_arm mm, joints rad URDF order)
SO_P = spec.SO100_POSES
POSES_SO100 = {k: dict(z_arm=float(SO_P[k]["z_arm"]), reach=float(SO_P[k]["reach"]), so100_q=tuple(SO_P[k]["q"]), pan_deg=0.0, tilt_deg=-40.0,
                       grip_open=0.7, elbow_deg=0.0) for k in ("stow", "pick_low", "pick_high", "place_basket")}
# demo item for the SO-100 renders / checks: 60 (X, jaw axis) x 80 (Y) box standing on the board up to TCP + 20 (front row, 100 mm deep)
SO_ITEM = dict(x=60.0, y=80.0, above_tcp=20.0, hang=80.0)
if SO:
    POSES = POSES_SO100


# Integration edits / interface mismatches fixed in THIS stream (file + reason). Filled by hand after reviewing the runs.
EDITS = []   # v4: filled at the end of this file (EDITS_V4)


def log(*a):
    print(f"[{time.time() - T0:7.1f}s]", *a, flush=True)


# ------------------------------------------------------------------ mock shelf
def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


TARGET = dict(x=arm.tcp_at(R_CAP0, 0.0)[0] + 20.0, y=-114.0, d=40.0, h=120.0)     # v4: HIGH_REACH grasp centre (619, -114)


def shelf_parts():
    """spec.SHELF: two 18 mm boards (tops 350 / 850), two 18 mm uprights, 6 mm back, three boxes clear of the arm line and
    a Ø40 target can at the HIGH_REACH grasp centre (TCP + 20 mm, touching the fixed jaw face y -135 + 1)."""
    S = spec.SHELF
    x0, x1 = S["front_face_x"], S["front_face_x"] + S["depth"]
    y0, y1 = S["y"]
    t = S["board_thk"]
    top = max(S["board_top_z"]) + 250
    P = [(f"board_z{int(zt)}", _box(x0, x1, y0 + t, y1 - t, zt - t, zt)) for zt in S["board_top_z"]]
    P += [("upright_ny", _box(x0, x1, y0, y0 + t, 0, top)), ("upright_py", _box(x0, x1, y1 - t, y1, 0, top)),
          ("back_panel", _box(x1 - 6, x1, y0 + t, y1 - t, 0, top))]
    P += [("item_box_upper_a", _box(470, 550, 20, 100, 850, 1040)),
          ("item_box_upper_b", _box(450, 530, -330, -230, 850, 970)),
          ("item_box_lower_a", _box(460, 560, -290, -200, 350, 470)),   # close-out 2026-11-23 venue rule: neighbours >= 90 mm from the arm line (SO-100 jaws close ALONG the shelf face; was y -170)
          ("item_target_can", cq.Workplane("XY").circle(TARGET["d"] / 2).extrude(TARGET["h"]).translate((TARGET["x"], TARGET["y"], 850)))]
    return P


SHELF_COL = cq.Color(0.80, 0.68, 0.50)
ITEM_COL = cq.Color(0.85, 0.30, 0.30)


# ------------------------------------------------------------------ parts
def _shape(wp):
    if isinstance(wp, cq.Workplane):
        v = [x for x in wp.vals() if isinstance(x, cq.Shape)]
        return v[0] if len(v) == 1 else cq.Compound.makeCompound(v)
    return wp


_SUBCACHE = {}
ARM_FIXED = {n for n, _, _, _ in arm.FIXED_SPECS} | {"fasteners_fixed"}
ARM_ROLL = {"ribbon_10way", "usb_loop"}
_ARM_TH, _ARM_R = {}, {}


def _moved(sh, dx, dy, dz):
    return sh if (dx == 0 and dy == 0 and dz == 0) else sh.moved(cq.Location(cq.Vector(dx, dy, dz)))


def arm_parts_raw(r, grip, Z, th):
    """arm parts at (reach r, grip, z_arm Z, elbow th) WITHOUT the software clamp (hard-stop poses allowed). The elbow-angle
    geometry (incl. the elastica elbow loop) is built once per (th, grip) at r 0 / Z 0 and then only translated."""
    k = (round(float(th), 3), round(float(grip), 4))
    if k not in _ARM_TH:
        # v5: the REV5.1 carrier is replaced by the UNIVERSAL carrier (REV5.1 carrier + SO-100 deck boss), printed once and fitted
        # for both modules (spec END-EFFECTOR MODULE SWITCH; arm_so100.p_carrier_u, r 0 / z_arm 0 frame like _parts_at here)
        _ARM_TH[k] = [(n, prov, _shape(AS.p_carrier_u() if n == "carrier" else w)) for n, prov, w in arm._parts_at(0.0, grip, 0.0, th)]
    rk = round(float(r), 3)
    if rk not in _ARM_R:
        _ARM_R[rk] = {"ribbon_10way": _shape(arm.p_ribbon(r)), "usb_loop": _shape(arm.p_usb_loop(r))}
    out = []
    for n, prov, sh in _ARM_TH[k]:
        if n in ARM_FIXED:
            out.append((n, prov, _moved(sh, 0, 0, Z)))
        elif n in ARM_ROLL:
            out.append((n, prov, _moved(_ARM_R[rk][n], 0, 0, Z)))
        else:
            out.append((n, prov, _moved(sh, r, 0, Z)))
    return out + funnel_clips()


_CLIPS = []


def funnel_clips():
    """Bin funnel clips (CAD-3, arm_so100.p_funnel_half): base-fixed (world frame), fitted for BOTH modules."""
    if not _CLIPS:
        _CLIPS.extend((f"bin_funnel_clip_{'ab'[i]}", "printed", _shape(AS.p_funnel_half(xa, xb))) for i, (xa, xb) in enumerate(AS.CLIP_HALVES))
    return list(_CLIPS)


CLIP_NAMES = {"bin_funnel_clip_a", "bin_funnel_clip_b"}


def so_pose(pose):
    """assembly pose -> arm_so100 pose (z_arm, reach, so100_q)."""
    p = dict(spec.DEFAULT_POSE); p.update(pose)
    return dict(z_arm=float(p["z_arm"]), reach=float(p["reach"]), so100_q=tuple(p.get("so100_q", AS.STOW_Q)))


def so_parts_raw(r, Z, q):
    """SO-100 module parts at (reach r incl. the hard stops, z_arm Z, joints q): stage (cached at r 0 / Z 0, translated), the
    service loop at r, the SO-100 link meshes (shells) and the funnel clips."""
    if "so_stage" not in _ARM_TH:
        _ARM_TH["so_stage"] = [(n, prov, _shape(wp), mv) for n, prov, wp, mv in AS.stage_local()]
    rk = ("so_loop", round(float(r), 3))
    if rk not in _ARM_R:
        _ARM_R[rk] = _shape(AS.p_loop(r))
    out = [(n, prov, _moved(sh, r if mv else 0.0, 0, Z)) for n, prov, sh, mv in _ARM_TH["so_stage"]]
    out.append(("stage_service_loop", "owned", _moved(_ARM_R[rk], 0, 0, Z)))
    out += [(n, prov, _shape(wp)) for n, prov, wp in AS.so100_shapes(list(q), r, Z)]
    return out + funnel_clips()


def item_solid(r, th, Z):
    """largest demo item (80 x 80 x 150) in the gripper, off-centre outward along the forearm and hanging below the fingers."""
    t = arm.tcp_at(0.0, 0.0, 0.0)
    b = cq.Workplane("XY").box(ITEM["along"][1] - ITEM["along"][0], ITEM["lat"][1] - ITEM["lat"][0], ITEM["z"][1] - ITEM["z"][0], centered=False) \
        .translate((t[0] + ITEM["along"][0], t[1] + ITEM["lat"][0], t[2] + ITEM["z"][0]))
    return _shape(arm.rot_e(b, th)).moved(cq.Location(cq.Vector(r, 0, Z)))


def sub_parts(s, pose):
    if s == "arm" and SO:
        sp = so_pose(pose)
        Z, r, q = AS.pose_of(sp)
        k = ("arm_so", Z, r) + tuple(round(float(v), 5) for v in q)
        if k not in _SUBCACHE:
            _SUBCACHE[k] = so_parts_raw(r, Z, q)
        return _SUBCACHE[k]
    keys = {"base": (), "mast": ("z_arm",), "arm": ("z_arm", "reach", "grip_open", "elbow_deg"), "head": ("pan_deg",)}[s]
    p = dict(spec.DEFAULT_POSE, elbow_deg=arm.elbow_of(pose)); p.update(pose)
    k = (s,) + tuple(float(p[x]) for x in keys)
    if k not in _SUBCACHE:
        if s == "arm":
            pc, r = arm.clamp_pose(p)
            _SUBCACHE[k] = arm_parts_raw(r, pc["grip_open"], pc["z_arm"], pc["elbow_deg"])
        else:
            _SUBCACHE[k] = [(n, prov, _shape(w)) for n, prov, w in SUBS[s].parts(p)]
    return _SUBCACHE[k]


def all_parts(pose):
    return [(s, n, prov, sh) for s in SUBS for n, prov, sh in sub_parts(s, pose)]


def reach_used(pose):
    if SO:
        return AS.pose_of(so_pose(pose))[1]
    return arm.clamp_pose(pose)[1]


def elbow_used(pose):
    if SO:
        return None
    return arm.clamp_pose(pose)[0]["elbow_deg"]


def tcp(pose):
    if SO:
        Z, r, q = AS.pose_of(so_pose(pose))
        return tuple(float(v) for v in AS.tcp(q, r, Z))
    return arm.tcp_at(reach_used(pose), elbow_used(pose), pose["z_arm"])


# ------------------------------------------------------------------ interference engine
INTENDED = [
    ("head/m5x20_shcs_mast_*", "mast/mast_2040x1000", "head M5x20 threaded into the mast's tapped centre bores (spec MAST_TOP_BORES_XY)"),
    ("arm/*", "shelf/item_target*", "intended grasp: the target can sits in the jaw at HIGH_REACH"),
    ("item/*", "arm/finray_*", "the demo item is held between the fin-rays"),
    ("item/*", "arm/finger_root_*", "the demo item is held between the fingers"),
    ("arm/bin_funnel_clip_*", "base/storage_bin*", "funnel clip snaps over the bin -Y rim (CAD-3, both modules)"),
]


def _intended(a, b):
    for pa, pb, why in INTENDED:
        if (fnmatch.fnmatch(a, pa) and fnmatch.fnmatch(b, pb)) or (fnmatch.fnmatch(b, pa) and fnmatch.fnmatch(a, pb)):
            return why
    return None


_BB = {}


def _bb(sh):
    k = id(sh)
    if k not in _BB:
        b = sh.BoundingBox()
        _BB[k] = (sh, (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax))
    return _BB[k][1]


_IX = {}


def _ivol(sa, sb):
    k = (id(sa), id(sb))
    if k not in _IX:
        try:
            _IX[k] = sa.intersect(sb).Volume()
        except Exception:
            _IX[k] = -1.0
    return _IX[k]


def cross_hits(A, B, min_vol=0.5):
    out = []
    for a, sa in A:
        ba = _bb(sa)
        for b, sb in B:
            bb = _bb(sb)
            if ba[3] < bb[0] or bb[3] < ba[0] or ba[4] < bb[1] or bb[4] < ba[1] or ba[5] < bb[2] or bb[5] < ba[2]:
                continue
            v = _ivol(sa, sb)
            if v > min_vol or v < 0:
                out.append([a, b, round(v, 1), _intended(a, b)])
    return out


_SHELF = None


def shelf_shapes():
    global _SHELF
    if _SHELF is None:
        _SHELF = [(f"shelf/{n}", _shape(w)) for n, w in shelf_parts()]
    return _SHELF


def global_interferences(pose):
    P = [x for x in all_parts(pose) if not x[1].startswith("so100_link")]     # SO-100 links are mesh shells: so_link_check()
    by = {s: [(f"{s}/{n}", sh) for ss, n, _, sh in P if ss == s] for s in SUBS}
    hits = []
    names = list(SUBS)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            hits += cross_hits(by[names[i]], by[names[j]])
    robot = [x for s in names for x in by[s]]
    return hits, cross_hits(robot, shelf_shapes())


# ------------------------------------------------------------------ sweeps
MAST_MOVING = set(MJ["rigid_parts"]) | {p["part"] for p in MJ["stretch_parts"]} | set(MJ["half_speed_parts"])
GRID_Z = [Z_HARD[0], Z_SOFT[0], 350.0, ELBOW_SWING_MIN_Z, 450.0, 600.0, 800.0, 900.0, Z_SOFT[1], Z_HARD[1]]
GRID_TH = [float(t) for t in range(0, 181, 15)]
TURNING = set(EJ["parts"]) | {"elbow_loop"}


def _gap(a, b):
    return max(a[0] - b[3], b[0] - a[3], a[1] - b[4], b[1] - a[4], a[2] - b[5], b[2] - a[5], 0.0)


def min_dist(A, B, near=20.0):
    """min OCC distance between named-shape lists A and B (pairs whose bbox gap < near); (d, a, b) or (None, ...)."""
    best = (None, None, None)
    for a, sa in A:
        ba = _bb(sa)
        for b, sb in B:
            g = _gap(ba, _bb(sb))
            if g >= near or (best[0] is not None and g >= best[0]):
                continue
            try:
                d = sa.distance(sb)
            except Exception:
                continue
            if best[0] is None or d < best[0]:
                best = (d, a, b)
    return best


def grid_rows(ths):
    """lift x reach x elbow grid (software-reachable reach for that elbow angle) with the largest demo item in the gripper."""
    B = [(f"base/{n}", sh) for n, _, sh in sub_parts("base", POSES["default"])]
    H = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", POSES["default"])]
    rows, mrows = [], []
    for z in GRID_Z:
        M = [(f"mast/{n}", sh) for n, _, sh in sub_parts("mast", dict(z_arm=z))]
        Mmv = [x for x in M if x[0] in MAST_MOVING]
        if 0.0 in ths:
            mh = cross_hits(Mmv, B + H)
            mrows.append(dict(z_arm=z, hits=mh))
            log(f"  mast moving z {z}: {[h[:3] for h in mh if not h[3]]}")
        for th in ths:
            for r in ([0.0, 100.0, R_CAP0] + ([R_SOFT[1]] if th >= 90.0 else [])):
                Ap = [(f"arm/{n}", sh) for n, _, sh in arm_parts_raw(r, G_PARALLEL, z, th)]
                it = [("item/demo_80x80x150", item_solid(r, th, z))]
                turn = [x for x in Ap if x[0].split("/", 1)[1] in TURNING]
                arm_static = [x for x in Ap if x[0].split("/", 1)[1] not in TURNING]
                hits = cross_hits(Ap + it, B + M + H) + cross_hits(it, arm_static)
                real = [h for h in hits if not h[3]]
                d_turn = min_dist(turn + it, B + M + H)
                d_item_arm = min_dist(it, arm_static)
                lo_turn = min(_bb(sh)[2] for _, sh in turn)
                rows.append(dict(z_arm=z, reach=r, elbow=th, hits=hits, n_real=len(real),
                                 item_hits=[h[:3] for h in real if h[0].startswith("item")],
                                 robot_hits=[h[:3] for h in real if not h[0].startswith("item")],
                                 clear_turning_item_to_other_modules=None if d_turn[0] is None else [round(d_turn[0], 1), d_turn[1], d_turn[2]],
                                 clear_item_to_arm_static=None if d_item_arm[0] is None else [round(d_item_arm[0], 1), d_item_arm[1], d_item_arm[2]],
                                 lowest_turning_z=round(lo_turn, 1), item_bottom_z=round(_bb(it[0][1])[2], 1)))
                log(f"  z {z} r {r} th {th}: hits {[h[:2] for h in real]} clear {rows[-1]['clear_turning_item_to_other_modules']}")
    return rows, mrows


def stage_sweep_worker(D):
    ths = [float(x) for x in sys.argv[2].split(",")]
    rows, mrows = grid_rows(ths)
    os.makedirs(os.path.join(DATA_DIR, "sweep_parts"), exist_ok=True)
    json.dump(dict(rows=rows, mast=mrows), open(os.path.join(DATA_DIR, "sweep_parts", f"th_{sys.argv[2].replace(',', '_')}.json"), "w"), default=str)


def stage_sweep(D, workers=7):
    if SO:
        return stage_sweep_so(D)
    groups = [GRID_TH[i::workers] for i in range(workers)]
    procs = []
    for g in groups:
        arg = ",".join(f"{t:g}" for t in g)
        lf = open(os.path.join(OUT, "logs", f"sweep_{arg.replace(',', '_')}.log"), "w")
        procs.append(subprocess.Popen(["nice", "-n", "10", sys.executable, __file__, "sweep_worker", arg], stdout=lf, stderr=subprocess.STDOUT,
                                      cwd=os.path.dirname(OUT)))
    for p in procs:
        p.wait()
    rows, mrows = [], []
    for f in sorted(glob.glob(os.path.join(DATA_DIR, "sweep_parts", "*.json"))):
        d = json.load(open(f)); rows += d["rows"]; mrows += d["mast"]
    rows.sort(key=lambda r: (r["z_arm"], r["elbow"], r["reach"]))
    # min swing height: lowest z_arm where every elbow angle / reach is free of real hits (item included)
    ok_z = [z for z in GRID_Z if all(r["n_real"] == 0 for r in rows if r["z_arm"] == z)]
    bad = [r for r in rows if r["n_real"]]
    clear = [r for r in rows if r["z_arm"] >= ELBOW_SWING_MIN_Z and r["clear_turning_item_to_other_modules"]]
    worst = min(clear, key=lambda r: r["clear_turning_item_to_other_modules"][0]) if clear else None
    D["sweep"] = dict(rows=rows, mast=mrows, n_poses=len(rows), z_all_clear=ok_z, n_bad=len(bad),
                      bad_summary=sorted({(r["z_arm"], r["elbow"], r["reach"], tuple(tuple(h[:2]) for h in r["item_hits"] + r["robot_hits"])) for r in bad}),
                      min_swing_z_clear=min([z for z in ok_z if all(zz in ok_z for zz in GRID_Z if zz >= z)], default=None),
                      worst_clear_above_swing_min=worst)
    log("sweep: poses", len(rows), "bad", len(bad), "z all clear", ok_z)
    save_data(D, STAGE)


PAN_LIST = [PAN_MECH[0], PAN_SOFT[0], -90.0, 0.0, 90.0, PAN_SOFT[1], PAN_MECH[1]]
PAN_POSES = {"top_hard_elbow0": dict(z_arm=Z_HARD[1], reach=0.0, elbow_deg=0.0, grip_open=1.0),
             "top_hard_elbow180": dict(z_arm=Z_HARD[1], reach=0.0, elbow_deg=180.0, grip_open=1.0),
             "high_reach": POSES_ELBOW["high_reach"], "stow": POSES_ELBOW["stow"]}


def pan_sweep(pk):
    base_pose = PAN_POSES[pk]
    others = [(f"{s}/{n}", sh) for s, n, _, sh in all_parts(base_pose) if s != "head"]
    res = []
    for pan in PAN_LIST:
        pose = dict(base_pose, pan_deg=float(pan))
        hp = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", pose)]
        mv = [x for x in hp if x[0] in HJ["parts"]]
        hits = cross_hits(mv, others + shelf_shapes())
        d = min_dist(mv, others, near=60.0)
        r = 0.0
        for n, sh in mv:
            vs, _ = sh.tessellate(1.0)
            r = max([r] + [math.hypot(v.x - PAN_ORIGIN[0], v.y - PAN_ORIGIN[1]) for v in vs])
        res.append(dict(pan=pan, hits=hits, swept_r=round(r, 1), min_clear=None if d[0] is None else [round(d[0], 1), d[1], d[2]]))
        log(f"  pan {pk} {pan}: {[h for h in hits if not h[3]]} clear {res[-1]['min_clear']}")
    return res


# ------------------------------------------------------------------ mass / CG / inertia
def _com(sh):
    try:
        c = cq.Shape.centerOfMass(sh)
    except Exception:
        c = sh.Center()
    return (c.x, c.y, c.z)


ARM_MOVING_PARTS = set(AJ["reach"]["parts"]) | {"elbow_loop"}


def _rname(s, e):
    return e["name"].split("/", 1)[1] if e["name"].startswith(s + "/") else e["name"]


BIN_BB = None


def mass_items(pose, payload=0.0, basket=0.0, drawer=0.0, so_scale=1.0):
    """[(label, kg, (x, y, z), shape_or_None)] at this pose: report masses, CG from each part's geometry at the pose
    (lumped report items at their report CG; arm lumps at the arm CG; head lumps at the pan axis)."""
    geo = {(s, n): sh for s, n, _, sh in all_parts(pose)}
    items, unplaced, arm_geo = [], [], []
    for s in SUBS:
        if s == "arm" and SO:
            items += so_arm_items(pose, geo, so_scale)
            continue
        for e in REPORTS[s]["parts"]:
            m = e.get("mass_kg") or 0.0
            n = _rname(s, e)
            if "NOT on the" in n or "bench" in n:
                continue
            if (s, n) in geo:
                sh = geo[(s, n)]
                c = _com(sh)
                items.append((f"{s}/{n}", m, c, sh))
                if s == "arm":
                    arm_geo.append((n, m, c))
            elif e.get("cg_mm"):
                items.append((f"{s}/{n[:40]} (lumped)", m, tuple(e["cg_mm"]), None))
            else:
                unplaced.append((s, n, m))
    cgf = lambda L: tuple(sum(m * c[i] for _, m, c in L) / sum(m for _, m, _ in L) for i in range(3))
    if not SO:
        car = [(n, m, c) for n, m, c in arm_geo if n not in ARM_MOVING_PARTS]
        mov = [(n, m, c) for n, m, c in arm_geo if n in ARM_MOVING_PARTS]
        cg_car, cg_mov = cgf(car), cgf(mov)
        m_car, m_mov = sum(m for _, m, _ in car), sum(m for _, m, _ in mov)
    for s, n, m in unplaced:
        if s == "arm":       # lumped fasteners: split carriage / moving by mass
            items.append((f"arm/{n[:24]} (lumped, carriage share)", m * m_car / (m_car + m_mov), cg_car, None))
            items.append((f"arm/{n[:24]} (lumped, moving share)", m * m_mov / (m_car + m_mov), cg_mov, None))
        elif s == "head":
            items.append((f"head/{n[:30]} (lumped, pan axis)", m, (PAN_ORIGIN[0], PAN_ORIGIN[1], 1150.0), None))
        else:
            items.append((f"{s}/{n[:30]} (UNPLACED at origin)", m, (0.0, 0.0, 0.0), None))
    if not SO:
        ab = REPORTS["arm"]["mass_breakdown"]
        s75 = ab["with_structural_print_density_075"]
        items.append(("arm/adder: structural print 0.75 (carriage)", round(s75["carriage"] - ab["carried_by_lift_carriage"]["mass_kg"], 4), cg_car, None))
        items.append(("arm/adder: structural print 0.75 (moving)", round(s75["moving"] - ab["moving_stage_plus_gripper"]["mass_kg"], 4), cg_mov, None))
        # v5: universal carrier (deck boss added to the REV5.1 carrier) + the bin funnel clips, both fitted for the elbow module too
        cu = [it for it in items if it[0] == "arm/carrier"][0]
        items.append(("arm/adder: universal carrier boss (moving)", round(carrier_u_delta_kg(), 4), cu[2], None))
        for n, prov, sh in funnel_clips():
            items.append((f"arm/{n}", AS.part_mass(n, prov, cq.Workplane(obj=sh)), _com(sh), sh))
    hp = REPORTS["head"]["planning_mass"]["mass_kg"]
    hsum = sum(m for lab, m, _, _ in items if lab.startswith("head/"))
    if hp - hsum > 1e-3:
        items.append(("head/adder: planning mass", round(hp - hsum, 4), (PAN_ORIGIN[0], PAN_ORIGIN[1], 1150.0), None))
    if payload:
        items.append((f"payload {payload} kg at TCP", payload, tcp(pose), None))
    if basket:
        b = _bb(geo[("base", "storage_bin")])        # bin x 85..325, y -200..-30, floor 114: load CG 35 mm over the floor
        items.append((f"basket {basket} kg (drawer {drawer:.0f} mm out)", basket, ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2 - drawer, b[2] + 35.0), None))
    if drawer:   # the empty drawer unit (sled, tab, bin, divider) slides out too
        for n in base.DRAWER_NAMES:
            for i, it in enumerate(items):
                if it[0] == f"base/{n}":
                    items[i] = (it[0], it[1], (it[2][0], it[2][1] - drawer, it[2][2]), it[3])
    return items


def cg_of(items):
    M = sum(it[1] for it in items)
    return M, tuple(sum(it[1] * it[2][i] for it in items) / M for i in range(3))


def group_totals(items):
    d = {}
    for it in items:
        k = "payload" if it[0].startswith("payload") else it[0].split("/")[0]
        d.setdefault(k, []).append(it)
    return {k: cg_of(v) for k, v in d.items()}


# ------------------------------------------------------------------ stability (base rev H2 contacts)
_SI = REPORTS["base"]["stability_for_integrator"]
WHEELS = [tuple(p[:2]) for p in _SI["contacts_mm"]["wheels"]]                     # (+-190, 0)
CASTERS = [tuple(p[:2]) for p in _SI["contacts_mm"]["caster_contacts_used"]]      # front (0,160) catch; rear corners (+-150,-170) inward trail
FRONT_CATCH_GAP = base.FRONT_CASTER_LIFT                                          # 11 mm
CF = [c for c in CASTERS if c[1] > 0][0]
CR = sorted([c for c in CASTERS if c[1] < 0])                                     # [(-150,-170), (150,-170)]
POLY = [tuple(e["a"]) for e in _SI["edges"]]                                      # pentagon R wheel -> front caster -> L wheel -> RL -> RR
POLY_NAMES = [e["edge"] for e in _SI["edges"]]
STANCE = [(190.0, 0.0), (-190.0, 0.0), CR[0], CR[1]]                              # static 4-point stance (front caster 11 mm up)
ARM_FORCE = REPORTS["arm"]["belt_force"]
ARM_TCP_CAP_N = spec.SAFETY_INTERLOCKS["arm_stall_N"]                             # 6 N Vref-set stall (spec; arm report: never raise the 6 N cap)
ARM_TCP_FULL_N = ARM_FORCE["belt_force_at_holding_torque_N"]


def _sd(p, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ex, ey)
    return (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / L, (ey / L, -ex / L)


def stability(M, cg, t, poly, names, z_contact=0.0):
    """poly CCW? -> margins signed so that + = inside. Works for either winding (sign fixed from the centroid)."""
    cx, cy = sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)
    edges = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        sg = 1.0 if _sd((cx, cy), a, b)[0] > 0 else -1.0
        d, nrm = _sd(cg[:2], a, b); d *= sg; nrm = (sg * nrm[0], sg * nrm[1])      # nrm: outward normal
        dt, _ = _sd(t[:2], a, b); dt *= sg
        load = (M * d / -dt) if (dt < 0 < d) else None
        h = t[2] - z_contact
        edges.append(dict(edge=names[i], margin_mm=round(d, 1), tcp_to_edge_mm=round(dt, 1), normal=[round(nrm[0], 4), round(nrm[1], 4)],
                          tip_load_at_tcp_kg=None if load is None else round(load, 2),
                          push_N_at_tcp_h=round(M * G * d / h, 1) if d > 0 else 0.0,
                          tilt_deg=round(math.degrees(math.atan2(d, cg[2] - z_contact)), 1),
                          lat_accel_g=round(d / (cg[2] - z_contact), 3)))
    crit = min(edges, key=lambda e: e["margin_mm"])
    loads = [e for e in edges if e["tip_load_at_tcp_kg"] is not None]
    dpush = {}
    for k, u in {"-X": (-1, 0), "+X": (1, 0), "+Y": (0, 1), "-Y": (0, -1)}.items():
        best = None
        for e in edges:
            c = u[0] * e["normal"][0] + u[1] * e["normal"][1]
            if c > 1e-6 and e["margin_mm"] > 0:
                f = M * G * e["margin_mm"] / ((t[2] - z_contact) * c)
                if best is None or f < best[0]:
                    best = (round(f, 1), e["edge"])
        dpush[k] = best
    return dict(edges=edges, critical=crit, min_tip_load=min(loads, key=lambda e: e["tip_load_at_tcp_kg"]) if loads else None,
                min_push=min(edges, key=lambda e: e["push_N_at_tcp_h"]), dir_push=dpush)


def forward_rock(M, cg):
    """4-point stance (wheels + rear corner casters; front caster 11 mm up). Braking deceleration that unloads the rear casters
    and rocks the robot onto the front catch caster; rear caster loads."""
    d = -cg[1]                                   # CG behind the axle line (y = 0)
    ang = math.degrees(math.atan2(FRONT_CATCH_GAP, CF[1]))
    rear = M * G * d / -CR[0][1] if d > 0 else 0.0
    return dict(cg_behind_axle_mm=round(d, 1), decel_to_rock_g=round(d / cg[2], 3), decel_to_rock_m_s2=round(G * d / cg[2], 2),
                rock_angle_deg=round(ang, 2), rear_casters_load_N=round(rear, 1), nav2_decel_cap_m_s2=spec.SAFETY_INTERLOCKS["accel_max_m_s2"],
                ok=bool(d > 0 and G * d / cg[2] > spec.SAFETY_INTERLOCKS["accel_max_m_s2"]))


# ------------------------------------------------------------------ ground clearance
CLEAR_EXEMPT = ("wheel_L", "wheel_R", "hub_L", "hub_R", "caster_F", "caster_RR", "caster_RL")


def ground_clearance(pose):
    rows = []
    for s, n, _, sh in all_parts(pose):
        rows.append((round(_bb(sh)[2], 1), f"{s}/{n}", n.startswith(CLEAR_EXEMPT)))
    rows.sort()
    req = spec.TERRAIN_REQ["min_ground_clearance_mm"]
    viol = [r for r in rows if not r[2] and r[0] < req - 0.05]
    lowest = [r for r in rows if not r[2]][:6]
    exempt = [r for r in rows if r[2]]
    return dict(required_mm=req, violations=viol, lowest_non_exempt=lowest,
                exempt_lowest=sorted({(r[1].split("/")[1][:12], r[0]) for r in exempt}, key=lambda x: x[1])[:8])


# ------------------------------------------------------------------ reach / shelf windows
def reach_check():
    S = spec.SHELF
    face = S["front_face_x"]
    rmax = R_CAP0                                   # v4: shelf reach is at elbow 0, software cap 209
    pose = dict(spec.DEFAULT_POSE, z_arm=600.0, reach=rmax, elbow_deg=0.0, grip_open=1.0)
    P = [(n, sh) for n, _, sh in sub_parts("arm", pose)]
    past = [(n, _bb(sh)) for n, sh in P if _bb(sh)[3] > face]
    zlo = min(b[2] for _, b in past) - 600.0
    zhi = max(b[5] for _, b in past) - 600.0
    xmax = max(_bb(sh)[3] for _, sh in P)
    fixed_tip = max(_bb(sh)[3] for n, sh in P if n not in ARM_MOVING_PARTS and not n.startswith("ribbon"))
    tcp_max = arm.tcp_at(rmax, 0.0)[0]
    grasp_c = tcp_max + 20.0
    boards = sorted(S["board_top_z"])
    t = S["board_thk"]
    windows = []
    for i, zt in enumerate(boards):
        lo = zt - zlo + 5.0
        hi = (boards[i + 1] - t - zhi - 5.0) if i + 1 < len(boards) else Z_SOFT[1]
        windows.append(dict(board_top=zt, z_arm_min=round(lo, 1), z_arm_max=round(min(hi, Z_SOFT[1]), 1),
                            feasible=bool(lo <= min(hi, Z_SOFT[1]) and lo >= Z_SOFT[0])))
    return dict(spec_REACH_MAX=spec.REACH_MAX, achieved_soft=rmax, hard_stops=list(R_HARD), tcp_x_range=[arm.tcp_at(0, 0)[0], tcp_max], tcp_z_rel_z_arm=-ELB_DROP,
                elbow180_tcp_x_range=[arm.tcp_at(0, 180)[0], arm.tcp_at(R_SOFT[1], 180)[0]], basket_x=list(spec.BASKET["x"]),
                requirement_tcp_x=560.0, meets_560=tcp_max >= 560.0, margin_mm=tcp_max - 560.0,
                grasp_centre_x_max=grasp_c, depth_behind_face_max=grasp_c - face, items_required_behind_face=[50, 150],
                fingertip_x_max=round(xmax, 1), fixed_spine_tip_x=round(fixed_tip, 1),
                parts_past_face_z_rel=[round(zlo, 1), round(zhi, 1)], shelf_windows=windows,
                lift_soft=list(Z_SOFT), lift_hard=list(Z_HARD), spec_z=[spec.Z_ARM_MIN, spec.Z_ARM_MAX])


# ------------------------------------------------------------------ lidar
def lidar_arc(pose):
    lx, ly = base.LIDAR_XY
    zs = base.LIDAR_SCAN_Z
    slab = cq.Solid.makeBox(1400, 1400, 2.0, pnt=cq.Vector(-700, -700, zs - 1.0))
    shadows = []
    for s, n, _, sh in all_parts(pose):
        if n in ("rplidar_c1",):
            continue
        b = _bb(sh)
        if b[2] > zs + 1 or b[5] < zs - 1:
            continue
        try:
            cut = sh.intersect(slab)
            if cut.Volume() < 1e-3:
                continue
            vs, _ = cut.tessellate(0.5)
        except Exception:
            continue
        ang = [math.degrees(math.atan2(v.y - ly, v.x - lx)) for v in vs if math.hypot(v.x - lx, v.y - ly) > 32]
        if not ang:
            continue
        a0 = ang[0]
        rel = [((a - a0 + 180) % 360) - 180 for a in ang]
        shadows.append((f"{s}/{n}", round(a0 + min(rel), 1), round(a0 + max(rel), 1)))
    iv = []
    for _, lo, hi in shadows:
        lo2 = ((lo + 180) % 360) - 180
        hi2 = lo2 + (hi - lo)
        iv += [(lo2, 180.0), (-180.0, hi2 - 360)] if hi2 > 180 else [(lo2, hi2)]
    iv.sort()
    merged = []
    for lo, hi in iv:
        if merged and lo <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], hi)
        else:
            merged.append([lo, hi])
    blocked = sum(h - l for l, h in merged)
    return dict(shadows=shadows, merged=[[round(a, 1), round(b, 1)] for a, b in merged], blocked=round(blocked, 1), clear=round(360 - blocked, 1))


# ------------------------------------------------------------------ printed parts
def stl_bbox(path):
    with open(path, "rb") as f:
        data = f.read()
    mn, mx = [1e9] * 3, [-1e9] * 3
    if data[:5] == b"solid" and b"facet" in data[:400]:
        for line in data.decode(errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                v = [float(t) for t in line.split()[1:4]]
                mn = [min(a, b) for a, b in zip(mn, v)]; mx = [max(a, b) for a, b in zip(mx, v)]
    else:
        n = struct.unpack("<I", data[80:84])[0]
        V = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<3f4", (3,)), ("a", "<u2")]), count=n)["v"].reshape(-1, 3)
        mn, mx = V.min(0).tolist(), V.max(0).tolist()
    return [round(mx[i] - mn[i], 1) for i in range(3)]


def printed_list():
    bed = spec.PRINT_BED
    rows = []
    for p in sorted(glob.glob(os.path.join(STL_DIR, "*.stl"))):
        bn = os.path.basename(p)[:-4]
        if "__" not in bn:
            continue
        sub, name = bn.split("__", 1)
        dims = stl_bbox(p)
        fits = all(sorted(dims)[i] <= sorted(bed)[i] for i in range(3))
        rows.append([sub, name, dims, fits, "fixture/fallback (not on robot)" if ("bench" in name or "FALLBACK" in name) else ""])
    return rows


# ------------------------------------------------------------------ STEP / render
SHELF_COL_RENDER = cq.Color(0.80, 0.68, 0.50, 0.22)


def full_assembly(pk, for_render=False, payload=True):
    pose = POSES[pk]
    a = cq.Assembly(name=f"AutoCart_{EE}_{pk}")
    for s, mod in SUBS.items():
        if s == "arm":       # v5: the arm module as integrated (universal carrier + funnel clips; SO-100 or elbow)
            aa = cq.Assembly(name="arm")
            for n, prov, shp in sub_parts("arm", pose):
                col = AS._colour(n, prov) if (SO or n in CLIP_NAMES) else (AS._colour("carrier_u", prov) if n == "carrier" else arm._colour(n, prov))
                aa.add(cq.Workplane(obj=shp), name=f"arm/{n}", color=col)
            a.add(aa, name="arm")
        else:
            a.add(mod.build(pose), name=s)
    sh = cq.Assembly(name="shelf")
    for n, w in shelf_parts():
        if n.startswith("item_target") and pk != "high_reach":
            continue
        sh.add(w, name=f"shelf/{n}", color=ITEM_COL if n.startswith("item") else (SHELF_COL_RENDER if for_render else SHELF_COL))
    if SO and pk in ("pick_low", "pick_high", "place_basket"):
        sh.add(cq.Workplane(obj=so_item_solid(pose, pk)), name="shelf/item_demo_so100", color=ITEM_COL)
    if pk == "elbow_drop":
        r = reach_used(pose)
        sh.add(item_solid(r, elbow_used(pose), pose["z_arm"]), name="shelf/item_demo_in_gripper", color=ITEM_COL)
    a.add(sh, name="shelf")
    return a


def render_views(assy, prefix, views=("iso", "front", "right", "top", "rear_iso"), size=(1400, 1050)):
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    ren = toVTK(assy, tolerance=0.4, angularTolerance=0.35)
    ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
    paths = []
    for v in views:
        cam = ren.GetActiveCamera()
        d, up = VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        cam.SetParallelProjection(v not in ("iso", "rear_iso"))
        ren.ResetCamera(); cam.Zoom(1.1)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.ReadFrontBufferOff(); f.Update()
        w = vtk.vtkPNGWriter(); p = f"{prefix}_{v}.png"; w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(p)
    return paths


# ------------------------------------------------------------------ joint groups (web explorer + robot description)
DRIVEN = set(AJ["grip_open"]["members"][0]["parts"])          # finger_root_driven, finray_driven
FIXED_FINGER = {"finger_root_fixed", "finray_fixed"}
MAST_RIGID = {p.split("/", 1)[1] for p in MJ["rigid_parts"]}
MAST_FLEX = {p["part"].split("/", 1)[1] for p in MJ["stretch_parts"]} | {p.split("/", 1)[1] for p in MJ["half_speed_parts"]}
SCREW = {p.split("/", 1)[1] for cr in MJ["coupled_rotations"] if "lead_screw" in str(cr["parts"]) for p in cr["parts"]}
HEAD_PAN = {p.split("/", 1)[1] for p in HJ["parts"]}


TURNING_PARTS = set(EJ["parts"])
DRAWER = set(base.DRAWER_NAMES)


def web_group(s, n):
    if s == "base":
        if n in ("wheel_L", "hub_L"): return "wheel_L"
        if n in ("wheel_R", "hub_R"): return "wheel_R"
        if n in ("caster_F", "caster_RR", "caster_RL"): return n
        if n in DRAWER: return "drawer"
        return "static"
    if s == "mast":
        if n in MAST_RIGID: return "lift_carriage"
        if n in MAST_FLEX: return "lift_flex"
        if n in SCREW: return "lead_screw"
        return "static"
    if s == "arm":
        if n in CLIP_NAMES: return "static"
        if SO:
            if n.startswith("so100_link_"): return "so100_" + n[len("so100_link_"):].replace("_motor", "")
            if n == "stage_service_loop": return "stage_loop"
            if n in so_moving(): return "arm_moving"
            return "lift_carriage"
        if n in DRIVEN: return "gripper_driven"
        if n in TURNING_PARTS: return "forearm"
        if n == "elbow_loop": return "elbow_loop"
        if n in ARM_MOVING_PARTS: return "arm_moving"
        return "lift_carriage"
    if s == "head":
        return "head_pan" if n in HEAD_PAN else "static"
    return "static"


def _colour_class(s, n, prov):
    if (s == "base" and base._is_alu(n)) or n.startswith(("mast_2040", "brace_2020", "spine_2020", "bar_2020", "axle_strip")):
        return "alu"
    if s == "base" and n == "rplidar_c1":
        return "lidar"
    return {"bought": "bought", "owned": "owned", "printed": "printed"}.get(prov, "dark")


CLS_RGBA = {"alu": (0.78, 0.80, 0.82, 1), "printed": (0.18, 0.56, 0.51, 1), "bought": (0.89, 0.44, 0.12, 1),
            "owned": (0.55, 0.58, 0.62, 1), "dark": (0.15, 0.15, 0.17, 1), "lidar": (0.10, 0.10, 0.11, 1)}


def _tess(sh, tol, ang):
    vs, tris = sh.tessellate(tol, ang)
    if not tris:
        return None, None
    return np.array([(v.x, v.y, v.z) for v in vs], dtype=np.float64), np.array(tris, dtype=np.int64)


def web_export(tol=0.6, ang=0.6):
    import trimesh
    wdir = os.path.join(OUT, "web_so100" if SO else "web")
    os.makedirs(wdir, exist_ok=True)
    for f in glob.glob(os.path.join(wdir, "*")):
        os.remove(f)
    pose = REF if SO else POSES["default"]
    masses = {}
    for s in SUBS:
        for e in (REPORTS_SO["parts"] if (SO and s == "arm") else REPORTS[s]["parts"]):
            masses[(s, _rname(s, e))] = (e.get("mass_kg"), e.get("source"))
    scenes, meta = {}, []
    for s, n, prov, sh in all_parts(pose):
        g = web_group(s, n)
        try:
            V, F = _tess(sh, tol, ang)
        except Exception as ex:
            log("tessellate failed", s, n, ex); continue
        if V is None:
            continue
        cls = _colour_class(s, n, prov)
        rgba = [int(255 * x) for x in CLS_RGBA[cls][:3]] + [255]
        m = trimesh.Trimesh(vertices=V.astype(np.float32), faces=F, process=False)
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=rgba, metallicFactor=0.6 if cls == "alu" else 0.1, roughnessFactor=0.7))
        node = f"{s}/{n}"
        scenes.setdefault(g, trimesh.Scene()).add_geometry(m, node_name=node, geom_name=node)
        mk, src = masses.get((s, n), (None, None))
        meta.append(dict(name=node, subsystem=s, provenance=prov, group=g, mass_kg=mk, source=src, triangles=int(len(F)), colour=cls))
    files, sizes = {}, {}
    for g, sc in scenes.items():
        p = os.path.join(wdir, f"{g}.glb")
        sc.export(p)
        files[g] = f"{g}.glb"
        sizes[files[g]] = os.path.getsize(p)
    rig = rig_json_so(pose, meta, files, sizes) if SO else rig_json(pose, meta, files, sizes)
    json.dump(rig, open(os.path.join(wdir, "rig.json"), "w"), indent=1)
    tot = sum(sizes.values())
    log("web export", sizes, "total MB", round(tot / 1e6, 2))
    return dict(files=files, sizes=sizes, total_mb=round(tot / 1e6, 2), parts=len(meta), tol=tol, ang=ang,
                triangles=sum(m["triangles"] for m in meta), groups=sorted(files))


def rig_json(p, meta, files, sizes):
    r = reach_used(p)
    eo = [spec.TCP_RETRACTED_X + r, spec.ARM_Y, p["z_arm"]]
    return {
        "robot": "AutoCart", "revision": "integration v4 (base H2, mast 3d, arm REV5.1 elbow, head 3.3)",
        "frame": "CAD global frame (spec.py): X right (shelf/arm side), Y forward, Z up, millimetres. Meshes are stored in this frame "
                 "(NOT glTF Y-up metres): in three.js put everything under one root with rotation.x = -PI/2 and scale 0.001.",
        "exported_at_pose": dict(p, elbow_deg=elbow_used(p)), "reach_used_at_export": r,
        "how_to_pose": "Every mesh is already placed at exported_at_pose. For a joint value v apply (v - value_at_export) about/along "
                       "`axis` through `origin` (origin at the exported pose), parent first (child origins move with the parent). "
                       "Angles in degrees, + = right-hand rule about the axis.",
        "groups": {
            "static": dict(type="fixed", file=files.get("static"), note="base frame/tray/laptop/battery/lidar, mast + lift motor + foot/top, head cradle + servo"),
            "wheel_L": dict(type="continuous", joint="left_wheel_joint", axis=[1, 0, 0], origin=[-spec.WHEEL_CX, 0.0, spec.AXLE_Z], file=files.get("wheel_L")),
            "wheel_R": dict(type="continuous", joint="right_wheel_joint", axis=[1, 0, 0], origin=[spec.WHEEL_CX, 0.0, spec.AXLE_Z], file=files.get("wheel_R")),
            "caster_F": dict(type="passive swivel", axis=[0, 0, 1], origin=[0.0, base.CASTER_YF, 0.0], file=files.get("caster_F"), note="front catch caster, 11 mm off the floor"),
            "caster_RR": dict(type="passive swivel", axis=[0, 0, 1], origin=[150.0, -190.0, 0.0], file=files.get("caster_RR")),
            "caster_RL": dict(type="passive swivel", axis=[0, 0, 1], origin=[-150.0, -190.0, 0.0], file=files.get("caster_RL")),
            "drawer": dict(type="prismatic (hand)", axis=[0, -1, 0], origin=[165.0, -190.0, 110.0], range=[0.0, base.DRAWER_TRAVEL], value_at_export=0.0,
                           file=files.get("drawer"), note="pull-out basket: sled + bin + divider + stop tab; robot stationary only"),
            "lift_carriage": dict(type="prismatic", joint="z_arm", axis=[0, 0, 1], origin=[spec.CARRIAGE_FACE_X, spec.ARM_Y, p["z_arm"]],
                                  range=list(Z_SOFT), hard_range=list(Z_HARD), value_at_export=p["z_arm"], parent=None, file=files.get("lift_carriage"),
                                  note="V-wheel carriage + lead nut + the arm's fixed stage (500 spine, stage bracket, arm motor, end cap, ribbon floor)"),
            "lead_screw": dict(type="rotation coupled to z_arm", axis=[0, 0, 1], origin=MJ["coupled_rotations"][0]["origin"],
                               deg_per_mm=MJ["coupled_rotations"][0]["deg_per_mm"], file=files.get("lead_screw"), note="%s screw + coupler; cosmetic" % mast.LIFT_SCREW_NAME),
            "lift_flex": dict(type="stretch (optional)", joint="z_arm", file=files.get("lift_flex"), stretch_parts=MJ["stretch_parts"],
                              half_speed_parts=MJ["half_speed_parts"], note="nested rolling loops (sig + pwr)"),
            "arm_moving": dict(type="prismatic", joint="reach", axis=[1, 0, 0], origin=eo,
                               range=list(R_SOFT), hard_stops=list(R_HARD), cap_when_elbow_below_90=R_CAP0, value_at_export=r, parent="lift_carriage",
                               file=files.get("arm_moving"), note="carrier + 215 bar + elbow yoke / elbow servo / gripper board (stationary side of the elbow); origin = elbow axis"),
            "forearm": dict(type="revolute", joint="elbow_deg", axis=[0, 0, -1], origin=eo, range=list(ELBOW_RANGE), value_at_export=elbow_used(p),
                            parent="arm_moving", file=files.get("forearm"),
                            note="130 mm forearm + hub + gripper + wrist cam + FIXED fin-ray; 0 = shelf (+X), 180 = basket (-X), clockwise from above"),
            "elbow_loop": dict(type="deforming (cosmetic)", joint="elbow_deg", parent="arm_moving", file=files.get("elbow_loop"),
                               note="140 mm cable arch; shape is solved per angle in arm.py - show at elbow 0 or hide while the forearm turns"),
            "gripper_driven": dict(type="revolute", joint="grip_open", axis=[0, 0, 1],
                                   origin=[eo[0] + PIV_FA[0], eo[1] + PIV_FA[1], p["z_arm"] + PIV_FA[2]],
                                   angle_deg="theta(g) = -45 + 94.5*g (0 = closed stop, 0.476 = parallel 55 mm, 1 = open stop)",
                                   range_deg=[-45.0, 49.5], value_at_export=p["grip_open"], angle_at_export_deg=round(THETA(p["grip_open"]), 3),
                                   parent="forearm", file=files.get("gripper_driven"), note="single-acting jaw: only the driven finger moves"),
            "head_pan": dict(type="revolute", joint="pan_deg", axis=[0, 0, 1], origin=list(PAN_ORIGIN), range=list(PAN_SOFT), mech_range=list(PAN_MECH),
                             value_at_export=p["pan_deg"], parent=None, file=files.get("head_pan"), note="STS3215 7.4 V bus servo (ID 7) direct, external yaw stop +-120; tilt FIXED -40 deg"),
        },
        "mesh_bytes": sizes, "parts": meta,
        "colours": {k: "#%02x%02x%02x" % tuple(int(255 * c) for c in v[:3]) for k, v in CLS_RGBA.items()},
    }


# ================================================================== robot description (URDF + MJCF)
C2R = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])     # CAD (X right, Y fwd) -> ROS (x fwd, y left)
RZm90 = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])   # Rz(-90 deg)
REF = dict(z_arm=600.0, reach=150.0, elbow_deg=0.0, pan_deg=0.0, tilt_deg=-40.0, grip_open=G_PARALLEL, so100_q=tuple(spec.SO100_STOW_Q_RAD))
_EO = (spec.TCP_RETRACTED_X + REF["reach"], spec.ARM_Y, REF["z_arm"])           # elbow axis at REF (= arm_link origin)

# link frames: CAD origin (mm) at REF and rotation of the link frame w.r.t. ROS base axes
LINKS = {
    "base_link": dict(o=(0.0, 0.0, spec.AXLE_Z), R=np.eye(3)),
    "mast_link": dict(o=(spec.MAST_AXIS_XY[0], spec.MAST_AXIS_XY[1], spec.DECK_Z), R=np.eye(3)),
    "left_wheel_link": dict(o=(-spec.WHEEL_CX, 0.0, spec.AXLE_Z), R=np.eye(3)),
    "right_wheel_link": dict(o=(spec.WHEEL_CX, 0.0, spec.AXLE_Z), R=np.eye(3)),
    "lift_link": dict(o=(spec.CARRIAGE_FACE_X, spec.ARM_Y, REF["z_arm"]), R=np.eye(3)),
    "arm_link": dict(o=_EO, R=np.eye(3)),
    "forearm_link": dict(o=_EO, R=np.eye(3)),
    "left_finger_link": dict(o=(_EO[0] + PIV_FA[0], _EO[1] + PIV_FA[1], _EO[2] + PIV_FA[2]), R=np.eye(3)),
    "right_finger_link": dict(o=_EO, R=np.eye(3)),
    "head_pan_link": dict(o=PAN_ORIGIN, R=RZm90),
    "caster_F": dict(o=(0.0, base.CASTER_YF, 0.0), R=np.eye(3)),       # URDF: part of base_link; MJCF: own bodies (primitives)
    "caster_RR": dict(o=(150.0, -190.0, 0.0), R=np.eye(3)),
    "caster_RL": dict(o=(-150.0, -190.0, 0.0), R=np.eye(3)),
}


def robot_link(s, n):
    if s == "base":
        if n in ("wheel_L", "hub_L"): return "left_wheel_link"
        if n in ("wheel_R", "hub_R"): return "right_wheel_link"
        if n in ("caster_F", "caster_RR", "caster_RL"): return n
        return "base_link"
    if s == "mast":
        if n in MAST_RIGID or n == "ribbon_moving_run": return "lift_link"
        return "mast_link"
    if s == "arm":
        if n in CLIP_NAMES: return "base_link"
        if SO:
            if n.startswith("so100_link_"): return "so100_" + n[len("so100_link_"):].replace("_motor", "")
            if n in so_moving(): return "arm_link"
            return "lift_link"          # fixed stage + SO-100 stage kit + service loop
        if n in DRIVEN: return "left_finger_link"
        if n in FIXED_FINGER: return "right_finger_link"
        if n in TURNING_PARTS: return "forearm_link"
        if n in ARM_MOVING_PARTS: return "arm_link"
        return "lift_link"
    if s == "head":
        return "head_pan_link" if n in HEAD_PAN else "mast_link"
    raise KeyError(s)


def _to_link(L, P_mm):
    """CAD points (N,3 mm) -> link frame (m)."""
    o = np.array(LINKS[L]["o"])
    M = LINKS[L]["R"].T @ C2R
    return ((np.asarray(P_mm, float) - o) @ M.T) / 1000.0


def _rot_to_link(L):
    return LINKS[L]["R"].T @ C2R


def part_inertia(sh, m):
    """(com_cad_mm, I_about_com_cad kg*m^2) for a part of mass m with its geometry (uniform density); bbox box fallback."""
    try:
        vol = sh.Volume()
        if vol > 1.0:
            c = cq.Shape.centerOfMass(sh)
            I = np.array(cq.Shape.matrixOfInertia(sh), float) * (m / vol) * 1e-6
            if np.all(np.isfinite(I)) and np.trace(I) > 0:
                return (c.x, c.y, c.z), I
    except Exception:
        pass
    b = _bb(sh)
    dx, dy, dz = (b[3] - b[0]) / 1000, (b[4] - b[1]) / 1000, (b[5] - b[2]) / 1000
    I = m / 12.0 * np.diag([dy * dy + dz * dz, dx * dx + dz * dz, dx * dx + dy * dy])
    return ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2), I


def link_inertials(items, link_of):
    """items from mass_items(REF) -> {link: (mass, com_link_m, I_link_about_com)} (parallel-axis combined, rotated to link axes)."""
    acc = {}
    for lab, m, c, sh in items:
        if m <= 0:
            continue
        L = link_of(lab)
        if sh is not None:
            com, I = part_inertia(sh, m)
        else:
            com, I = c, np.zeros((3, 3))
        acc.setdefault(L, []).append((m, np.array(com, float), I))
    out = {}
    for L, lst in acc.items():
        M = sum(m for m, _, _ in lst)
        com = sum(m * c for m, c, _ in lst) / M
        Itot = np.zeros((3, 3))
        for m, c, I in lst:
            d = (c - com) / 1000.0
            Itot += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        R = _rot_to_link(L)
        Il = R @ Itot @ R.T
        # floor tiny principal moments (point masses, thin parts) so physics engines accept the tensor
        w, V = np.linalg.eigh((Il + Il.T) / 2)
        w = np.maximum(w, max(1e-7, 1e-4 * w.max()))
        w = np.maximum(w, 0)
        a, b2, c3 = sorted(w)
        if c3 > a + b2:                                       # triangle inequality
            w = w + (c3 - a - b2) / 2 + 1e-9
        Il = V @ np.diag(w) @ V.T
        out[L] = (M, _to_link(L, com[None, :])[0], Il)
    return out


def _lab_link(lab):
    s, rest = lab.split("/", 1)
    if lab.startswith("payload"):
        return None
    if s == "so100":
        return "so100_lower_arm" if rest == "cables" else "so100_" + rest
    if " (lumped" in rest or rest.startswith("adder"):
        if s == "arm":
            return "lift_link" if ("carriage" in rest) else "arm_link"
        if s == "head":
            return "mast_link"
        if s == "mast":
            return "mast_link"
        return "base_link"
    return robot_link(s, rest)


# ---- simplified collision geometry: union bbox (in link axes) of named part groups
COLL = {
    "base_link": {
        "chassis": ["base/side_rail_*", "base/end_rail_*", "base/member_*", "base/corner_bracket_*", "base/mast_stub*"],
        "motor_l": ["base/gearmotor_L", "base/motor_bracket_L"], "motor_r": ["base/gearmotor_R", "base/motor_bracket_R"],
        "battery_cradle": ["base/battery_cradle", "base/battery_EP1210"],
        "laptop_box": ["base/laptop_P1_gen7", "base/laptop_clip_*", "base/clip_foam_*", "base/laptop_strap"],
        "storage_bin": ["base/storage_bin", "base/drawer_sled"], "lidar_stand": ["base/lidar_stand", "base/crash_foam_10mm"],
        "caster_block_f": ["base/caster_block_F"], "caster_block_rr": ["base/corner_caster_block_R"], "caster_block_rl": ["base/corner_caster_block_L"],
    },
    "mast_link": {
        "mast": ["mast/mast_2040x1000", "mast/lift_top_*", "mast/top_*", "mast/bearing_608"],
        "lift_foot": ["mast/nema17_lift", "mast/lift_foot", "mast/coupler", "mast/foot_*", "mast/stop_bottom"],
        "brace": ["mast/brace_2020", "mast/brace_foot", "mast/brace_top"],
        "estop": ["mast/estop_mast", "mast/estop_bracket"],
        "head_base": ["head/head_cradle", "head/pan_servo_STS3215"],
    },
    "lift_link": {
        "carriage": ["mast/carriage_adapter", "mast/v_wheels", "mast/wheel_hardware", "mast/lead_nut", "arm/stage_bracket"],
        "arm_root": ["arm/motor_plate", "arm/nema17", "arm/gt2_pulley_20t", "arm/pad_rear", "arm/limit_switch*", "arm/idc_fixed"],
        "arm_spine": ["arm/spine_2020", "arm/end_cap", "arm/pad_front", "arm/bumper_nose", "arm/gt2_idler"],
    },
    "arm_link": {
        "carrier": ["arm/carrier", "arm/bar_2020", "arm/wheel_*", "arm/axle_*", "arm/belt_clamp", "arm/ribbon_bridge_tray"],
        "elbow_yoke": ["arm/elbow_yoke", "arm/servo_elbow", "arm/elbow_strip", "arm/gripper_board", "arm/switch_block", "arm/elbow_axle"],
    },
    "forearm_link": {
        "forearm": ["arm/forearm_2020", "arm/elbow_hub"],
        "gripper": ["arm/gripper_frame", "arm/servo_ser0044", "arm/wristcam"],
    },
    "left_finger_link": {"finger_l": ["arm/finray_driven", "arm/finger_root_driven"]},
    "right_finger_link": {"finger_r": ["arm/finray_fixed", "arm/finger_root_fixed"]},
    "head_pan_link": {"camera": ["head/cam_bracket", "head/webcam_C270_PLACEHOLDER"]},
}


def collision_boxes(parts_ref, coll=None):
    out = {}
    for L, groups in (coll or COLL).items():
        for gname, pats in groups.items():
            pts = []
            for s, n, _, sh in parts_ref:
                if any(fnmatch.fnmatch(f"{s}/{n}", p) for p in pats):
                    b = _bb(sh)
                    pts += [(x, y, z) for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])]
            if not pts:
                log("collision group empty", L, gname); continue
            P = _to_link(L, np.array(pts))
            lo, hi = P.min(0), P.max(0)
            out.setdefault(L, []).append((gname, (lo + hi) / 2, (hi - lo) / 2))
    return out


def export_meshes(parts_ref, mesh_dirs, tol=0.5, ang=0.5):
    """One binary STL per (link, colour class) in the link frame (metres). Returns {link: [(file, cls, ntri)]}."""
    import trimesh
    acc = {}
    for s, n, prov, sh in parts_ref:
        L = robot_link(s, n)
        cls = _colour_class(s, n, prov)
        try:
            V, F = _tess(sh, tol, ang)
        except Exception as ex:
            log("tess fail", s, n, ex); continue
        if V is None:
            continue
        acc.setdefault((L, cls), []).append((_to_link(L, V), F))
    res = {}
    for d in mesh_dirs:
        os.makedirs(d, exist_ok=True)
        for f in glob.glob(os.path.join(d, "*.stl")):
            os.remove(f)
    for (L, cls), lst in sorted(acc.items()):
        Vs, Fs, off = [], [], 0
        for V, F in lst:
            Vs.append(V); Fs.append(F + off); off += len(V)
        m = trimesh.Trimesh(vertices=np.vstack(Vs), faces=np.vstack(Fs), process=True)
        fn = f"{L}__{cls}.stl"
        for d in mesh_dirs:
            m.export(os.path.join(d, fn))
        res.setdefault(L, []).append((fn, cls, int(len(m.faces))))
    return res


def _f(v, n=6):
    out = []
    for x in v:
        t = f"{float(x):.{n}f}".rstrip("0").rstrip(".")
        out.append("0" if t in ("-0", "", "-") else t)
    return " ".join(out)


def _inertia_attrs(I):
    return (f'ixx="{I[0, 0]:.6g}" ixy="{I[0, 1]:.6g}" ixz="{I[0, 2]:.6g}" iyy="{I[1, 1]:.6g}" iyz="{I[1, 2]:.6g}" izz="{I[2, 2]:.6g}"')


def _rpy_from_R(R):
    """URDF rpy (fixed XYZ) from a rotation matrix."""
    sy = -R[2, 0]
    p = math.asin(max(-1.0, min(1.0, sy)))
    if abs(abs(sy) - 1) < 1e-9:
        r, y = 0.0, math.atan2(-R[0, 1], R[1, 1])
    else:
        r, y = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    return (r, p, y)


def sensor_frames():
    bj = JOINTS["base"]["sensor_frames"]
    lz = spec.AXLE_Z / 1000.0
    las = bj["laser"]["origin"]; imu = bj["imu_link"]["origin"]
    wc = JOINTS["arm"]["sensors"]["wrist_camera"]["origin_rel_elbow_axis_mm"]       # CAD offsets from the elbow axis at elbow 0
    hu = JOINTS["head"]["urdf"]
    c2r = lambda v: (v[1] / 1000, -v[0] / 1000, v[2] / 1000)
    return dict(laser=(las[1] / 1000, -las[0] / 1000, las[2] / 1000 - lz), imu=(imu[1] / 1000, -imu[0] / 1000, imu[2] / 1000 - lz),
                wrist_cam=c2r(wc), tcp_in_forearm=c2r((FOREARM_L, 0.0, -ELB_DROP)), grasp_in_forearm=c2r((FOREARM_L + 20.0, 0.0, -ELB_DROP)),
                piv_in_forearm=c2r(PIV_FA),
                cam_in_pan=tuple(hu["head_camera_link"]["xyz_m_in_head_pan_link"]), cam_rpy=tuple(hu["head_camera_link"]["rpy_rad"]))


def _limits():
    mot = json.load(open(os.path.join(PROJ, "sim", "harness", "motors.json")))
    dc = mot["drive_dc"]
    tau_w = 1.75          # N*m per wheel at the day-0 DRV8871 ILIM 2.99 A (75k || 30k = 21.4 kOhm; plan/actuators.md sec. 1, spec fix list)
    w_max = round((12.0 - dc["i_noload_A"] * dc["R_ohm"]) / dc["ke_V_s_per_rad"], 2)
    ls = mot["steppers"]["lift_joint"]
    lift_hold_N = round(2 * math.pi * ls["hold_Nm_at_rated"] * ls["eff"] / ls["lead_m"], 0)
    return dict(wheel_effort=tau_w, wheel_vel=w_max,
                lift_effort=JOINTS["mast"]["urdf"]["lift_joint"]["effort_N"], lift_vel=JOINTS["mast"]["urdf"]["lift_joint"]["velocity_m_s"],
                lift_vel_cap=JOINTS["mast"]["urdf"]["lift_joint"]["velocity_stretch_m_s"], lift_hold_N_rated=lift_hold_N,
                arm_effort=spec.SAFETY_INTERLOCKS["arm_stall_N"], arm_effort_full=ARM_TCP_FULL_N, arm_vel=0.050, arm_drag_N=2.6,
                pan_effort=0.90, pan_vel=JOINTS["head"]["urdf"]["head_pan_link"]["velocity_rad_s"],
                elbow_effort=0.90, elbow_vel=EJ["urdf"]["velocity"],
                grip_effort=16.0, grip_vel=0.10)


GAP_MAX = 0.107          # m, gap at the grasp centre (x 280 + reach) at the open stop (arm_report gripper.gap_table: 107.4 mm)
TH_LO, TH_HI = math.radians(-45.0), math.radians(49.5)
GAP_K = (TH_HI - TH_LO) / GAP_MAX       # rad per m: finger angle = TH_LO + GAP_K * gap (linear two-point fit of the gap table)
GAP_REF = -TH_LO / GAP_K                # gap at theta 0 (parallel)


def elbow_urdf_subtree(A, link, joint, frame, lim, sf):
    """REV5.1 elbow module subtree of the URDF (unchanged from v4)."""
    link("forearm_link")
    joint("elbow_joint", "revolute", "arm_link", "forearm_link", (0, 0, 0), axis=(0, 0, -1),
          limit=dict(lower="0.0", upper=f"{math.pi:.4f}", effort=lim["elbow_effort"], velocity=lim["elbow_vel"]))
    frame("gripper_tcp", "forearm_link", sf["tcp_in_forearm"], (0, 0, -math.pi / 2))
    A('  <link name="gripper_gap_link"/>')
    joint("gripper_joint", "prismatic", "gripper_tcp", "gripper_gap_link", (0, 0, 0), axis=(0, 1, 0),
          limit=dict(lower="0.0", upper=f"{GAP_MAX:.3f}", effort=lim["grip_effort"], velocity=lim["grip_vel"]))
    link("left_finger_link")
    joint("left_finger_joint", "revolute", "forearm_link", "left_finger_link", sf["piv_in_forearm"], axis=(0, 0, 1),
          limit=dict(lower=f"{TH_LO:.4f}", upper=f"{TH_HI:.4f}", effort=0.90, velocity=5.0), mimic=("gripper_joint", GAP_K, TH_LO))
    link("right_finger_link")
    joint("right_finger_joint", "fixed", "forearm_link", "right_finger_link", (0, 0, 0))
    frame("wrist_camera_link", "forearm_link", sf["wrist_cam"], (0, 0, -math.pi / 2))
    frame("wrist_camera_optical_frame", "wrist_camera_link", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2))


def write_urdf(path, inert, coll, meshes, lim):
    sf = sensor_frames()
    pkg = "package://autocart_description/meshes/" + ("visual_so100" if SO else "visual")
    L = []
    A = L.append
    A('<?xml version="1.0"?>')
    A("<!--")
    if SO:
        A("  END_EFFECTOR = so100 (DEFAULT module). GENERATED by cad/src/assembly.py with END_EFFECTOR=so100 (stage `robot`, integration v5) from the")
        A("  integrated CAD: base rev H2, mast rev3f, arm stage REV5.1 + UNIVERSAL carrier + SO-100 module (arm_so100.py rev 2: deck, rest +")
        A("  SO100_STOWED lever, bus adapter, P-clips, 5 mm nose, loop anchor, service loop), head rev3.3, bin funnel clips (base_link).")
        A("  The SO-100 subtree is the vendor URDF (TheRobotStudio SO-ARM100, Apache-2.0; meshes/so100/, metres) on so100_mount_joint")
        A("  (arm_link -> so100_base, from spec.SO100_MOUNT: pan axis CAD x 41 + reach, base bottom z_arm + 132). Joint names / frames =")
        A("  sw/CONTRACT.md section 10 (so100_shoulder_pan .. so100_gripper, gripper_tcp in so100_gripper at (-0.017, -0.088, 0)).")
        A("  so100 effort = STS3215 12 V stall 2.94 N*m (30 kg*cm); velocities = sw/constants.yaml so100.vmax. Vendor link masses; so100_base")
        A("  0.15 kg (vendor 1.0 kg is a placeholder); 30 g of servo leads lumped on so100_lower_arm. The elbow chain does not exist here:")
        A("  the FALLBACK module's URDF is autocart.urdf (assembly.py with END_EFFECTOR=elbow). Do not hand-edit: re-run `python3 src/assembly.py with END_EFFECTOR=so100 robot`.")
        A("  CAD -> ROS: x = Y/1000, y = -X/1000, z = Z/1000. URDF limits = SOFTWARE ranges (lift 0.300..0.960, reach 0..0.339; the lift moves")
        A("  only with reach <= 0.150 (FW2); SO-100 = vendor ranges); the MJCF uses the hard stops.")
    else:
        A("  AutoCart URDF - GENERATED by cad/src/assembly.py (stage `robot`, integration v4) from the integrated CAD (base rev H2,")
        A("  mast rev3d, arm REV5.1 with the 180 deg ELBOW, head rev3.3). Do not hand-edit: re-run `python3 src/assembly.py robot` from cad/.")
        A("  Frames/joint names follow sw/CONTRACT.md 2.2/2.4 + section 9 (PROTO 1.2 elbow).  CAD -> ROS: x = Y/1000, y = -X/1000, z = Z/1000.")
        A("  Link masses / CoM / inertia: per-part report masses x part geometry (uniform density) from the CAD, combined per link")
        A("  (arm incl. the 0.75 structural-print adders; head = planning mass). Visual meshes: meshes/visual/<link>__<colour>.stl")
        A("  in the link frame (metres). Collision: boxes = bounding boxes of part groups (link axes), wheels = cylinders.")
        A(f"  URDF limits = SOFTWARE ranges (lift {Z_SOFT[0] / 1000:.3f}..{Z_SOFT[1] / 1000:.3f}, reach 0..{R_SOFT[1] / 1000:.3f} (firmware caps it at")
        A(f"  {R_CAP0 / 1000:.3f} while elbow_joint < pi/2), elbow 0..pi, pan +-{PAN_SOFT[1]:.0f} deg); the MJCF uses the hard stops.")
        A("  elbow_joint: vertical axis at the arm carrier tip (arm_link origin), CAD -Z (clockwise from above): 0 = forearm along the reach")
        A("  (robot -y, shelf), pi = back over the basket. forearm_link carries the gripper (TCP 0.130 out, 0.045 down) and the wrist camera.")
        A("  Single-acting gripper: right_finger_link (fixed fin-ray) is rigid on the forearm; left_finger_link (driven fin-ray) is a revolute")
        A(f"  mimic of gripper_joint (fingertip gap at the grasp centre, m): angle = {GAP_K:.3f} * gap {TH_LO:+.4f} rad.")
        A("  Casters (front catch caster 11 mm up + two rear corner casters) are part of base_link here; the MJCF has real swivel + wheel joints.")
        A("  Removed (team 2026-11-22): cliff_tof_link, gripper_tof_*, thermal_* frames.")
        A("  v5: END_EFFECTOR = elbow (FALLBACK module): arm_link carries the UNIVERSAL carrier (REV5.1 + SO-100 deck boss); bin funnel")
        A("  clips on base_link; mast rev3f. The DEFAULT module's URDF is autocart_so100.urdf (assembly.py with END_EFFECTOR=so100).")
    A("-->")
    A('<robot name="%s">' % ("autocart_so100" if SO else "autocart"))
    for cls, c in CLS_RGBA.items():
        A(f'  <material name="{cls}"><color rgba="{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {c[3]:.0f}"/></material>')

    def link(name, extra_vis=(), extra_coll=()):
        A(f'  <link name="{name}">')
        if name in inert:
            M, com, I = inert[name]
            A(f'    <inertial><origin xyz="{_f(com)}" rpy="0 0 0"/><mass value="{M:.4f}"/><inertia {_inertia_attrs(I)}/></inertial>')
        for fn, cls, _ in meshes.get(name, []):
            A(f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{pkg}/{fn}"/></geometry><material name="{cls}"/></visual>')
        for v in extra_vis:
            A(v)
        for g, c, h in coll.get(name, []):
            A(f'    <collision name="{g}"><origin xyz="{_f(c)}" rpy="0 0 0"/><geometry><box size="{_f(2 * h)}"/></geometry></collision>')
        for c in extra_coll:
            A(c)
        A("  </link>")

    def joint(name, typ, parent, child, xyz, rpy=(0, 0, 0), axis=None, limit=None, mimic=None, extra=""):
        A(f'  <joint name="{name}" type="{typ}">')
        A(f'    <parent link="{parent}"/><child link="{child}"/><origin xyz="{_f(xyz)}" rpy="{_f(rpy)}"/>')
        if axis:
            A(f'    <axis xyz="{_f(axis)}"/>')
        if limit:
            A("    <limit " + " ".join(f'{k}="{v}"' for k, v in limit.items()) + "/>")
        if mimic:
            A(f'    <mimic joint="{mimic[0]}" multiplier="{mimic[1]:.5f}" offset="{mimic[2]:.5f}"/>')
        if extra:
            A(extra)
        A("  </joint>")

    def frame(name, parent, xyz, rpy=(0, 0, 0), jname=None):
        A(f'  <link name="{name}"/>')
        joint(jname or f"{name}_joint", "fixed", parent, name, xyz, rpy)

    lz = spec.AXLE_Z / 1000
    A('  <link name="base_footprint"/>')
    cas_vis, cas_coll = [], []
    for cn in ("caster_F", "caster_RR", "caster_RL"):
        for fn, cls, _ in meshes.get(cn, []):
            o = _to_link("base_link", np.array([LINKS[cn]["o"]]))[0]
            cas_vis.append(f'    <visual><origin xyz="{_f(o)}" rpy="0 0 0"/><geometry><mesh filename="{pkg}/{fn}"/></geometry><material name="{cls}"/></visual>')
    for (x, y), dz, nm in ((CF, FRONT_CATCH_GAP, "caster_f"), (CR[1], 0.0, "caster_rr"), (CR[0], 0.0, "caster_rl")):
        o = _to_link("base_link", np.array([[x, y, 25.0 + dz]]))[0]
        cas_coll.append(f'    <collision name="{nm}"><origin xyz="{_f(o)}"/><geometry><sphere radius="0.025"/></geometry></collision>')
    link("base_link", cas_vis, cas_coll)
    joint("base_link_joint", "fixed", "base_footprint", "base_link", (0, 0, lz))
    for side, x in (("left", -spec.WHEEL_CX), ("right", spec.WHEEL_CX)):
        ln = f"{side}_wheel_link"
        wcol = f'    <collision name="{side}_wheel"><origin xyz="0 0 0" rpy="{math.pi / 2:.5f} 0 0"/><geometry><cylinder radius="{spec.WHEEL_D / 2000:.4f}" length="{spec.WHEEL_W / 1000:.4f}"/></geometry></collision>'
        link(ln, (), (wcol,))
        joint(f"{side}_wheel_joint", "continuous", "base_link", ln, (0, -x / 1000, 0), axis=(0, 1, 0),
              limit=dict(effort=lim["wheel_effort"], velocity=lim["wheel_vel"]))
    frame("laser", "base_link", sf["laser"])
    frame("imu_link", "base_link", sf["imu"])
    mo = LINKS["mast_link"]["o"]
    link("mast_link")
    joint("mast_link_joint", "fixed", "base_link", "mast_link", (mo[1] / 1000, -mo[0] / 1000, mo[2] / 1000 - lz))
    link("lift_link")
    lo_ = LINKS["lift_link"]["o"]
    joint("lift_joint", "prismatic", "base_link", "lift_link", (lo_[1] / 1000, -lo_[0] / 1000, -lz), axis=(0, 0, 1),
          limit=dict(lower=f"{Z_SOFT[0] / 1000:.3f}", upper=f"{Z_SOFT[1] / 1000:.3f}", effort=lim["lift_effort"], velocity=lim["lift_vel"]))
    link("arm_link")
    joint("arm_joint", "prismatic", "lift_link", "arm_link", (0, -(spec.TCP_RETRACTED_X - spec.CARRIAGE_FACE_X) / 1000, 0), axis=(0, -1, 0),
          limit=dict(lower=f"{R_SOFT[0] / 1000:.3f}", upper=f"{R_SOFT[1] / 1000:.3f}", effort=lim["arm_effort"], velocity=lim["arm_vel"]))
    if SO:
        so_urdf_subtree(A, joint, frame, lim)
    else:
        elbow_urdf_subtree(A, link, joint, frame, lim, sf)
    link("head_pan_link")
    po = PAN_ORIGIN
    joint("head_pan_joint", "revolute", "base_link", "head_pan_link", (po[1] / 1000, -po[0] / 1000, po[2] / 1000 - lz), (0, 0, -math.pi / 2),
          axis=(0, 0, 1), limit=dict(lower=f"{math.radians(PAN_SOFT[0]):.4f}", upper=f"{math.radians(PAN_SOFT[1]):.4f}",
                                     effort=lim["pan_effort"], velocity=lim["pan_vel"]))
    A("  <!-- head_tilt_joint is FIXED (spec: no tilt axis; printed -40 deg = pitch +0.698 rad in head_pan_link, whose x = look direction) -->")
    frame("head_tilt_link", "head_pan_link", sf["cam_in_pan"], sf["cam_rpy"], jname="head_tilt_joint")
    frame("head_camera_link", "head_tilt_link", (0, 0, 0))
    frame("head_camera_optical_frame", "head_camera_link", (0, 0, 0), (0, math.pi / 2, 0))   # unchanged from rev3 (raw portrait sensor)
    A("</robot>")
    txt = "\n".join(L) + "\n"
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w").write(txt)
    return txt


def write_mjcf(path, inert, coll, meshes, lim, items_ref):
    """MJCF following sim/README 'Robot MJCF contract'."""
    sf = sensor_frames()
    lz = spec.AXLE_Z / 1000
    E = []
    A = E.append

    def inertial(name, pad=6):
        M, com, I = inert[name]
        return (" " * pad + f'<inertial pos="{_f(com)}" mass="{M:.4f}" fullinertia="{I[0, 0]:.6g} {I[1, 1]:.6g} {I[2, 2]:.6g} '
                f'{I[0, 1]:.6g} {I[0, 2]:.6g} {I[1, 2]:.6g}"/>')

    def vis(name, pad=6):
        out = []
        for fn, cls, _ in meshes.get(name, []):
            grp = 3 if cls == "lidar" else 2
            nm = "lidar_puck" if cls == "lidar" else f"{name}_{cls}_vis"
            out.append(" " * pad + f'<geom name="{nm}" class="visual" mesh="{fn[:-4]}" material="m_{cls}" group="{grp}"/>')
        return out

    def boxes(name, pad=6, prefix=""):
        return [" " * pad + f'<geom name="{prefix}{g}" type="box" pos="{_f(c)}" size="{_f(h)}"/>' for g, c, h in coll.get(name, [])]

    A('<mujoco model="%s">' % ("autocart_so100" if SO else "autocart"))
    if SO:
        A("  <!-- END_EFFECTOR = so100 (DEFAULT module), integration v5: GENERATED by cad/src/assembly.py with END_EFFECTOR=so100 (stage `robot`). SO-100 subtree =")
        A("       vendor URDF (TheRobotStudio SO-ARM100, Apache-2.0, meshes_so100/so100/) with 6 hinge joints so100_* (vendor ranges) driven by")
        A("       position servos with REALISTIC STS3215 12 V limits: stall 2.94 N*m (30 kg*cm at 12 V) x the shipped Torque_Limit registers")
        A("       (sw/constants.yaml so100.torque_limit_pct: pan 35 %, roll 50 %, gripper 50 %, others 100 %); design capability for SF")
        A("       = 2.29 N*m (30 kg*cm x 11/12 x 0.85, hot, custom numeric so100_capability_Nm). The FALLBACK elbow module is autocart.xml. -->")
    A(f"  <!-- GENERATED by cad/src/assembly.py with END_EFFECTOR={EE} (stage `robot`, integration v5) from the integrated CAD (base rev H2, mast rev3f, arm stage REV5.1 +")
    A(f"       universal carrier, {'SO-100 module (arm_so100 rev 2)' if SO else 'REV5.1 elbow module'}, head rev3.3, bin funnel clips).")
    A(f"       Do not hand-edit; re-run `python3 src/assembly.py with END_EFFECTOR={EE} robot` in cad/. Contract: sim/README.md 'Robot MJCF contract'.")
    A("       Frame: base_footprint on the floor under the axle midpoint, x forward, y left, z up (sw/CONTRACT.md 2.1).")
    A("       Masses/inertias: per-link sums of the CAD parts (report masses, geometry inertia); battery + laptop are mass geoms")
    A("       on base_footprint (harness mod com_x moves them); everything else is an explicit <inertial>. Joint ranges = HARD stops.")
    A("       Robot geoms: contype 2 / conaffinity 1 (collide with the world, not with each other). Visual meshes group 2, lidar puck group 3. -->")
    A('  <compiler angle="radian" autolimits="true" meshdir="%s"/>' % ("meshes_so100" if SO else "meshes"))
    if SO:
        A(f'  <custom><numeric name="lift_self_lock_frictionloss_N" data="{LIFT_FRICTIONLOSS:.0f}"/>'
          f'<numeric name="so100_capability_Nm" data="{SO_CAP_NM}"/><numeric name="so100_stall_Nm" data="{SO_STALL_NM}"/></custom>')
    else:
        A(f'  <custom><numeric name="lift_self_lock_frictionloss_N" data="{LIFT_FRICTIONLOSS:.0f}"/></custom>')
    A('  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>')
    A("  <default>")
    A('    <default class="robot">')
    A('      <geom contype="2" conaffinity="1" group="1" rgba="0.35 0.38 0.42 0.4" friction="0.6 0.005 0.0001" solref="0.004 1" mass="0"/>')
    A('      <default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/></default>')
    A('      <default class="mass"><geom contype="0" conaffinity="0" group="4"/></default>')
    A('      <default class="wheel"><geom type="cylinder" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 1" solref="0.004 1" condim="3"/></default>')
    A('      <default class="caster_wheel"><geom type="cylinder" friction="0.8 0.005 0.0001" rgba="0.6 0.6 0.6 1" solref="0.004 1" condim="3"/></default>')
    A('      <default class="skid"><geom type="sphere" friction="0.3 0.005 0.0001" rgba="0.18 0.56 0.51 1" solref="0.004 1" condim="3"/></default>')
    A('      <default class="finger"><geom friction="0.6 0.01 0.0001" rgba="0.85 0.75 0.2 0.6" solref="0.004 1" condim="4"/></default>')
    A("    </default>")
    A("  </default>")
    A("  <asset>")
    for cls, c in CLS_RGBA.items():
        A(f'    <material name="m_{cls}" rgba="{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 1" specular="{0.5 if cls == "alu" else 0.2}"/>')
    for L_ in meshes:
        for fn, cls, _ in meshes[L_]:
            if L_ in ("caster_F", "caster_RR", "caster_RL"):
                continue
            A(f'    <mesh name="{fn[:-4]}" file="{fn}" inertia="shell"/>')
    if SO:
        A('    <material name="m_so100_printed" rgba="1.0 0.82 0.12 1" specular="0.2"/>')
        A('    <material name="m_so100_servo" rgba="0.1 0.1 0.1 1" specular="0.3"/>')
        for f in sorted({f for L_ in so_vendor()["links"].values() for f in L_["visual"] + L_["collision"]}):
            A(f'    <mesh name="so100_{f[:-4]}" file="so100/{f}" inertia="shell"/>')
    A("  </asset>")
    A("  <worldbody>")
    A('    <body name="base_footprint" pos="0 0 0" childclass="robot">')
    A('      <freejoint name="base_free"/>')
    # battery + laptop as mass boxes (exact CAD mass + bbox) on base_footprint
    refp = {f"{s}/{n}": sh for s, n, _, sh in all_parts(REF)}       # REF carries so100_q (stow) for the SO-100 module
    mm = {lab: m for lab, m, _, _ in items_ref}
    for lab, gname in (("base/battery_EP1210", "battery"), ("base/laptop_P1_gen7", "laptop")):
        b = _bb(refp[lab])
        P = _to_link("base_link", np.array([[b[0], b[1], b[2]], [b[3], b[4], b[5]]]))
        c = P.mean(0) + np.array([0, 0, lz]); h = np.abs(P[1] - P[0]) / 2
        A(f'      <geom name="{gname}" class="mass" type="box" pos="{_f(c)}" size="{_f(h)}" mass="{mm[lab]:.4f}" rgba="0.2 0.25 0.55 0"/>')
    A(f'      <site name="laser" pos="{_f((sf["laser"][0], sf["laser"][1], sf["laser"][2] + lz))}"/>')
    A(f'      <site name="imu" pos="{_f((sf["imu"][0], sf["imu"][1], sf["imu"][2] + lz))}"/>')
    A(f'      <body name="base_link" pos="0 0 {lz:.4f}">')
    A(inertial("base_link_mjcf", 8))
    E.extend(vis("base_link", 8))
    E.extend(boxes("base_link", 8))
    A("        <!-- base rev H2: NO anti-tip skids (deleted); two rear corner casters + the front catch caster -->")
    A(f'        <camera name="rear_view" pos="-1.2 -0.9 1.0" xyaxes="0.6 -0.8 0 0.35 0.26 0.9" fovy="50"/>')
    # wheels
    for side, x in (("left", -spec.WHEEL_CX), ("right", spec.WHEEL_CX)):
        ln = f"{side}_wheel_link"
        A(f'        <body name="{ln}" pos="0 {-x / 1000:.4f} 0">')
        A(inertial(ln, 10))
        A(f'          <joint name="{side}_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" armature="0.02"/>')
        A(f'          <geom name="{side}_wheel" class="wheel" zaxis="0 1 0" size="{spec.WHEEL_D / 2000:.4f} {spec.WHEEL_W / 2000:.4f}"/>')
        E.extend(vis(ln, 10))
        A("        </body>")
    # casters: swivel + wheel joints, primitives (2" top-plate caster: D50 x 18 wheel, trail 20, 63.5 overall), inward trail
    for cn, (x, y), (sx, sy), dz, part in (("caster_f", CF, (0.0, base.CASTER_YF), FRONT_CATCH_GAP, "caster_F"),
                                           ("caster_rr", CR[1], (150.0, -190.0), 0.0, "caster_RR"),
                                           ("caster_rl", CR[0], (-150.0, -190.0), 0.0, "caster_RL")):
        top = base.CASTER_H + dz
        ax = _to_link("base_link", np.array([[sx, sy, top - 8.0]]))[0]
        wc = _to_link("base_link", np.array([[x, y, 25.0 + dz]]))[0] - ax
        mtot = mm.get(f"base/{part}", 0.07)
        A(f'        <body name="{cn}_swivel" pos="{_f(ax)}">')
        A(f'          <inertial pos="{_f(wc / 2)}" mass="{0.6 * mtot:.4f}" diaginertia="2e-5 2e-5 2e-5"/>')
        A(f'          <joint name="{cn}_swivel_joint" type="hinge" axis="0 0 1" damping="0.0005" armature="2e-5"/>')
        A(f'          <geom name="fork_{cn[7:]}_vis" type="box" pos="{_f(wc / 2 + np.array([0, 0, 0.012]))}" size="0.0125 {math.hypot(wc[0], wc[1]) / 2 + 0.008:.4f} 0.012" '
          f'zaxis="0 0 1" contype="0" conaffinity="0" group="2" rgba="0.55 0.58 0.62 1"/>')
        A(f'          <body name="{cn}_wheel_link" pos="{_f(wc)}">')
        A(f'            <inertial pos="0 0 0" mass="{0.4 * mtot:.4f}" diaginertia="1.2e-5 2.2e-5 1.2e-5"/>')
        A(f'            <joint name="{cn}_wheel_joint" type="hinge" axis="0 1 0" damping="0.0002"/>')
        A(f'            <geom name="{cn}" class="caster_wheel" zaxis="0 1 0" size="0.025 0.009"/>')
        A("          </body>")
        A("        </body>")
        A(f'        <geom name="plate_{cn[7:]}_vis" type="box" pos="{_f(_to_link("base_link", np.array([[sx, sy, top - 4.0]]))[0])}" size="0.021 0.021 0.004" contype="0" conaffinity="0" group="2" rgba="0.55 0.58 0.62 1"/>')
    # mast (welded)
    mo = LINKS["mast_link"]["o"]
    A(f'        <body name="mast_link" pos="{_f((mo[1] / 1000, -mo[0] / 1000, mo[2] / 1000 - lz))}">')
    A(inertial("mast_link", 10))
    E.extend(vis("mast_link", 10))
    E.extend(boxes("mast_link", 10))
    A("        </body>")
    # lift
    lo_ = LINKS["lift_link"]["o"]
    zr = Z_SOFT[0] / 1000
    _sl = mast.LIFT_SELF_LOCKING
    _p2 = (mast.LEAD / 1000.0 / (2 * math.pi)) ** 2
    A(f"        <!-- lift: {mast.SCREW_DESC} lead screw driven directly (brass nut). q = z_arm (m); body drawn at q = ref = {zr} (STOW).")
    A(f"             POSITION-CONTROLLED SLIDE: the lift never back-drives while the stepper holds (power_cut in the harness keeps the")
    A(f"             setpoint). Screw friction is NOT added as joint frictionloss while powered: the harness converts actuator force to")
    A(f"             motor torque through motors.json eff, which already contains it (adding it twice would halve the SF).")
    if _sl:
        A(f"             Unpowered (self-locking screw): set dof_frictionloss = custom numeric lift_self_lock_frictionloss_N ({LIFT_FRICTIONLOSS:.0f} N >= the")
        A(f"             static lift load incl. 0.5 kg payload, {LIFT_STATIC_N:.0f} N) and zero the actuator gains.")
    else:
        A(f"             Unpowered: the screw is NOT self-locking and back-drives; free fall is prevented by the fail-safe COIL-SHORT BRAKE")
        A(f"             (elec rev C5 s20: relay NC contacts short both phases with VM off) -> creep ~1-2 mm/s (sim/reports/lift_tr8x8.md).")
        A(f"             Model it as in sim/e2e/e2e_rev3.py Rev3Power (E2E_LIFT_BRAKE): frictionloss ~5 N (V-wheel drag), armature")
        A(f"             J/(p^2 eta_b), damping ke^2/R/(p^2 eta_b); lift_self_lock_frictionloss_N ({LIFT_FRICTIONLOSS:.0f} N) applies to the TR8x2 fallback only.")
    A(f"             armature 53 kg = rotor 54 g*cm^2 reflected through a 2 mm lead (ESTIMATE, motors.json; kept for the tuned position")
    A(f"             loop; through the {mast.LEAD:g} mm lead it would be {5.4e-6 / _p2:.1f} kg). -->")
    A(f'        <body name="lift_link" pos="{_f((lo_[1] / 1000, -lo_[0] / 1000, -lz + zr))}">')
    A(inertial("lift_link", 10))
    A(f'          <joint name="lift_joint" type="slide" axis="0 0 1" ref="{zr:.3f}" range="{Z_HARD[0] / 1000:.3f} {Z_HARD[1] / 1000:.3f}" '
      f'damping="20" armature="53" frictionloss="1"/>')
    E.extend(vis("lift_link", 10))
    E.extend(boxes("lift_link", 10))
    A(f'          <body name="arm_link" pos="0 {-(spec.TCP_RETRACTED_X - spec.CARRIAGE_FACE_X) / 1000:.4f} 0">')
    A("            <!-- arm REV5.1: single stage on 4 V-wheels, GT2 20T belt; soft 0..0.339 (0.209 while the elbow < pi/2), hard stops -0.003/0.342;")
    A(f"                 armature = rotor reflected through the 20T pulley (0.13 kg); frictionloss = V-wheel drag gate {lim['arm_drag_N']} N (plan/actuators.md BT-2b).")
    A("                 arm_link origin = the ELBOW axis (the REV4 TCP, x 260 + reach). -->")
    A(inertial("arm_link", 12))
    A(f'            <joint name="arm_joint" type="slide" axis="0 -1 0" range="{R_HARD[0] / 1000:.3f} {R_HARD[1] / 1000:.3f}" damping="5" armature="0.13" frictionloss="{lim["arm_drag_N"]}"/>')
    E.extend(vis("arm_link", 12))
    E.extend(boxes("arm_link", 12))
    if SO:
        so_mjcf_subtree(A, lim)
    else:
        A("            <!-- ELBOW: SER0044 #2 direct on 2x 608 (axle M8), metal stops at exactly 0 and pi (CAD axis -Z = clockwise from above:")
        A("                 forearm +X(CAD) -> -Y -> -X). 0 = forearm along the reach (ROS -y, shelf), pi = over the basket. armature = SER0044")
        A("                 gear train reflected (ESTIMATE 1.5e-3 kg m^2, plan/actuators.md sim). -->")
        A('            <body name="forearm_link" pos="0 0 0">')
        A(inertial("forearm_link", 14))
        A('              <joint name="elbow_joint" type="hinge" axis="0 0 -1" range="0 3.14159" damping="0.005" armature="0.0015" solreflimit="0.004 1"/>')
        E.extend(vis("forearm_link", 14))
        E.extend(boxes("forearm_link", 14))
        A(f'              <site name="gripper_tcp" pos="{_f(sf["tcp_in_forearm"])}"/>')
        A(f'              <site name="grasp_centre" pos="{_f(sf["grasp_in_forearm"])}"/>')
        wc = sf["wrist_cam"]
        A(f'              <site name="wrist_camera" pos="{_f(wc)}"/>')
        A(f'              <camera name="wrist_camera" pos="{_f(wc)}" xyaxes="-1 0 0 0 0 1" fovy="75"/>')
        A(f"              <!-- gripper: single-acting jaw. gripper_joint = fingertip gap at the grasp centre (m, contract) as a PRISMATIC driven jaw")
        A(f"                   (robust contact + a meaningful force limit; the real fin-ray swings -45..+49.5 deg about its pivot, which the URDF")
        A(f"                   mimics). Body drawn at theta 0 (= gap ref {GAP_REF:.4f} on the contract's linear two-point gap scale); the jaw")
        A(f"                   closes along -x (towards the fixed fin-ray). armature = SER0044 gear train reflected to the jaw (ESTIMATE). -->")
        pv = sf["piv_in_forearm"]
        A(f'              <body name="left_finger_link" pos="{_f(pv)}">')
        A(inertial("left_finger_link", 16))
        A(f'                <joint name="gripper_joint" type="slide" axis="1 0 0" ref="{GAP_REF:.5f}" range="0 {GAP_MAX:.3f}" damping="2" armature="0.05"/>')
        E.extend(vis("left_finger_link", 16))
        for g, c, h in coll.get("left_finger_link", []):
            A(f'                <geom name="{g}" class="finger" type="box" pos="{_f(c)}" size="{_f(h)}"/>')
        A("              </body>")
        A('              <body name="right_finger_link" pos="0 0 0">')
        A(inertial("right_finger_link", 16))
        E.extend(vis("right_finger_link", 16))
        for g, c, h in coll.get("right_finger_link", []):
            A(f'                <geom name="{g}" class="finger" type="box" pos="{_f(c)}" size="{_f(h)}"/>')
        A("              </body>")
        A("            </body>")
    A("          </body>")
    A("        </body>")
    # head
    po = PAN_ORIGIN
    cam = sf["cam_in_pan"]; tl = sf["cam_rpy"][1]
    A("        <!-- head rev3.3: SER0044 pan direct (soft +-117, external yaw stop +-120 deg), FIXED tilt -40 deg, C270 PORTRAIT (v 45.3 deg). Body x = look direction (pan 0 = ROS -y). -->")
    A(f'        <body name="head_pan_link" pos="{_f((po[1] / 1000, -po[0] / 1000, po[2] / 1000 - lz))}" euler="0 0 {-math.pi / 2:.6f}">')
    A(inertial("head_pan_link", 10))
    A(f'          <joint name="head_pan_joint" type="hinge" axis="0 0 1" range="{math.radians(PAN_MECH[0]):.4f} {math.radians(PAN_MECH[1]):.4f}" damping="0.2" armature="0.01"/>')
    E.extend(vis("head_pan_link", 10))
    E.extend(boxes("head_pan_link", 10))
    A(f'          <camera name="head_camera" pos="{_f(cam)}" xyaxes="0 -1 0 {math.sin(tl):.4f} 0 {math.cos(tl):.4f}" fovy="45.3"/>')
    A("        </body>")
    A("      </body>")
    A("    </body>")
    A("  </worldbody>")
    A("  <contact>")
    if SO:
        A('    <exclude body1="arm_link" body2="so100_base"/>')
        for j in so_vendor()["joints"]:
            A(f'    <exclude body1="so100_{j["parent"]}" body2="so100_{j["child"]}"/>')
    else:
        A('    <exclude body1="left_finger_link" body2="right_finger_link"/>')
        A('    <exclude body1="forearm_link" body2="left_finger_link"/>')
        A('    <exclude body1="forearm_link" body2="right_finger_link"/>')
        A('    <exclude body1="arm_link" body2="forearm_link"/>')
    A("  </contact>")
    A("  <actuator>")
    A(f"    <!-- wheels: torque at the wheel at the day-0 DRV8871 ILIM 2.99 A = {lim['wheel_effort']} N*m (plan/actuators.md sec. 1; harness runs the PI speed loop) -->")
    A(f'    <motor name="left_wheel_motor" joint="left_wheel_joint" ctrlrange="{-lim["wheel_effort"]} {lim["wheel_effort"]}"/>')
    A(f'    <motor name="right_wheel_motor" joint="right_wheel_joint" ctrlrange="{-lim["wheel_effort"]} {lim["wheel_effort"]}"/>')
    A(f"    <!-- lift: position servo; thrust cap {lim['lift_effort']} N (mast_joints urdf effort; rated-hold upper bound {lim['lift_hold_N_rated']:.0f} N at eff 0.3); the harness")
    A("         re-clamps forcerange each tick from motors.json (speed-derated) -->")
    A(f'    <position name="lift_act" joint="lift_joint" kp="200000" kv="6000" forcerange="-{lim["lift_effort"]} {lim["lift_effort"]}" ctrlrange="{Z_HARD[0] / 1000:.3f} {Z_HARD[1] / 1000:.3f}"/>')
    A(f"    <!-- arm: belt force capped at {lim['arm_effort']} N by the TMC2209 Vref (spec SAFETY_INTERLOCKS arm_stall_N; {lim['arm_effort_full']} N at full current if the cap is lost) -->")
    A(f'    <position name="arm_act" joint="arm_joint" kp="3000" kv="40" forcerange="-{lim["arm_effort"]} {lim["arm_effort"]}" ctrlrange="{R_HARD[0] / 1000:.3f} {R_HARD[1] / 1000:.3f}"/>')
    A(f"    <!-- servos: SER0044 at 5 V = 0.90 N*m nominal (0.77 hot), plan/actuators.md headline finding (was 1.47) -->")
    if not SO:
        A(f'    <position name="elbow_act" joint="elbow_joint" kp="25" kv="0.6" forcerange="-{lim["elbow_effort"]} {lim["elbow_effort"]}" ctrlrange="0 3.1416"/>')
    A(f'    <position name="pan_act" joint="head_pan_joint" kp="20" kv="1" forcerange="-{lim["pan_effort"]} {lim["pan_effort"]}" ctrlrange="{math.radians(PAN_MECH[0]):.4f} {math.radians(PAN_MECH[1]):.4f}"/>')
    if SO:
        so_mjcf_actuators(A)
    else:
        A(f"    <!-- gripper: SER0044 0.77 N*m hot over the 48 mm lever = 16 N grip (plan/actuators.md sec. 5): gap force cap {lim['grip_effort']} N -->")
        A(f'    <position name="grip_act" joint="gripper_joint" kp="300" kv="5" forcerange="-{lim["grip_effort"]} {lim["grip_effort"]}" ctrlrange="0 {GAP_MAX:.3f}"/>')
    A("  </actuator>")
    A("  <sensor>")
    A('    <jointpos name="lift_pos" joint="lift_joint"/>')
    A('    <jointpos name="arm_pos" joint="arm_joint"/>')
    A('    <jointpos name="pan_pos" joint="head_pan_joint"/>')
    if SO:
        for j in so_vendor()["joints"]:
            A(f'    <jointpos name="so100_{j["name"]}_pos" joint="so100_{j["name"]}"/>')
            A(f'    <jointactuatorfrc name="so100_{j["name"]}_tau" joint="so100_{j["name"]}"/>')
    else:
        A('    <jointpos name="elbow_pos" joint="elbow_joint"/>')
        A('    <jointpos name="grip_gap" joint="gripper_joint"/>')
    A('    <framequat name="base_quat" objtype="body" objname="base_footprint"/>')
    A("  </sensor>")
    A("</mujoco>")
    txt = "\n".join(E) + "\n"
    open(path, "w").write(txt)
    return txt


LIFT_FRICTIONLOSS = 30.0          # applied only when the lift is unpowered AND self-locking (TR8x2 fallback; custom numeric for the harness), see write_mjcf
LIFT_STATIC_N = 0.0


def stage_robot(D):
    """URDF + MJCF + meshes from the CAD at REF (z_arm 600, reach 150, pan 0, grip parallel / SO-100 stowed)."""
    global LIFT_STATIC_N
    if SO:
        return stage_robot_so(D)
    log("robot: parts at REF")
    parts_ref = all_parts(REF)
    items = mass_items(REF, 0.0)
    inert = link_inertials(items, _lab_link)
    # MJCF: base_link minus battery/laptop (mass geoms on base_footprint) minus casters (own bodies)
    ex = ("base/battery_EP1210", "base/laptop_P1_gen7")
    items_b = [it for it in items if it[0] not in ex]
    inert_mj = link_inertials(items_b, _lab_link)
    inert["base_link_mjcf"] = inert_mj["base_link"]
    inert_urdf = link_inertials(items, lambda lab: "base_link" if _lab_link(lab) in ("caster_F", "caster_RR", "caster_RL") else _lab_link(lab))
    lift_sub = sum(inert[k][0] for k in ("lift_link", "arm_link", "forearm_link", "left_finger_link", "right_finger_link"))
    LIFT_STATIC_N = (lift_sub + PAYLOAD) * G
    coll = collision_boxes(parts_ref)
    urdf_dir = os.path.join(PROJ, "sw", "ws", "src", "autocart_description")
    mj_dir = os.path.join(PROJ, "sim", "model")
    meshes = export_meshes(parts_ref, [os.path.join(urdf_dir, "meshes", "visual"), os.path.join(mj_dir, "meshes")])
    lim = _limits()
    write_urdf(os.path.join(urdf_dir, "urdf", "autocart.urdf"), inert_urdf, coll, meshes, lim)
    write_mjcf(os.path.join(mj_dir, "autocart.xml"), inert, coll, meshes, lim, items)
    tot = {k: round(v[0], 4) for k, v in inert_urdf.items()}
    M, cg = cg_of(items)
    D["robot"] = dict(link_mass=tot, total=round(sum(tot.values()), 4), total_items=round(M, 4), cg_ref=[round(c, 1) for c in cg],
                      com_link={k: [round(x, 4) for x in v[1]] for k, v in inert_urdf.items()},
                      inertia_diag={k: [float(f"{x:.4g}") for x in np.diag(v[2])] for k, v in inert_urdf.items()},
                      meshes={k: v for k, v in meshes.items()}, limits=lim, gap=dict(max=GAP_MAX, k=GAP_K, ref=GAP_REF),
                      lift_static_N=round(LIFT_STATIC_N, 1), lift_frictionloss=LIFT_FRICTIONLOSS,
                      collision={k: [g for g, _, _ in v] for k, v in coll.items()})
    log("robot: link masses", tot, "total", D["robot"]["total"])
    save_data(D, STAGE)


# ================================================================== SO-100 MODULE + SHARED-CARRIER helpers (integration v5)
_CU = {}


def carrier_u_delta_kg():
    """mass of the universal carrier's deck boss = carrier_u - REV5.1 carrier, same print model (PETG, arm_so100 PRINT_F)."""
    if "d" not in _CU:
        f = AS.PRINT_F["carrier_u"]
        _CU["d"] = arm.mass_printed(AS.p_carrier_u(), "PETG", f) - arm.mass_printed(arm.p_carrier(), "PETG", f)
    return _CU["d"]


SO_MOVING = None


def so_moving():
    global SO_MOVING
    if SO_MOVING is None:
        SO_MOVING = {n for n, prov, wp, mv in AS.stage_local() if mv}
    return SO_MOVING


def so_arm_items(pose, geo, so_scale=1.0):
    """SO-100 module mass items at the pose: printed / owned / bought stage + module parts (arm_so100.part_mass, CG from the placed
    geometry), the service loop, the funnel clips, arm.py's lumped stage fasteners, and the SO-100 links (vendor URDF masses,
    base 0.15 kg, 30 g of servo leads; x so_scale for the B_final x1.2 mass case)."""
    Z, r, q = AS.pose_of(so_pose(pose))
    out = []
    for n, prov, wp, mv in AS.stage_local():
        sh = geo[("arm", n)]
        out.append((f"arm/{n}", AS.part_mass(n, prov, wp), _com(sh), sh))
    sh = geo[("arm", "stage_service_loop")]
    out.append(("arm/stage_service_loop", AS.OWNED_MASS["stage_service_loop"], _com(sh), sh))
    for n, prov, sh in funnel_clips():
        out.append((f"arm/{n}", AS.part_mass(n, prov, cq.Workplane(obj=sh)), _com(sh), sh))
    out.append(("arm/fasteners fixed (lumped, carriage share)", arm.FASTENER_MASS["carriage"], (-80.0, spec.ARM_Y, Z + 60.0), None))
    out.append(("arm/fasteners moving (lumped, moving share)", 0.030, (-30.0 + r, spec.ARM_Y, Z + 90.0), None))
    for lab, m, c in AS.so_mass_items(q, r, Z):
        out.append((lab, m * so_scale, tuple(float(v) for v in c), None))
    return out


def so_item_solid(pose, pk):
    """demo item (SO_ITEM) for renders: standing on the board under the jaws at a pick, hanging in the jaws at the release."""
    t = tcp(pose)
    if pk == "place_basket":
        z0, z1 = t[2] - SO_ITEM["hang"], t[2] + SO_ITEM["above_tcp"]
    else:
        z0 = max(b for b in spec.SHELF["board_top_z"] if b < t[2])
        z1 = t[2] + SO_ITEM["above_tcp"]
    return cq.Solid.makeBox(SO_ITEM["x"], SO_ITEM["y"], z1 - z0, pnt=cq.Vector(t[0] - SO_ITEM["x"] / 2, t[1] - SO_ITEM["y"] / 2, z0))


# ---- real-mesh SO-100 link clearance (vendor STL vertices vs tessellated CAD solids, VTK implicit distance; < 0 = penetration)
_RB = []


def rb():
    """cad/so100/B_final/robot_b.py patched in memory to THIS module's geometry (arm_so100.patch_robot_b): real base / mast / head /
    stage CAD + the SO-100 vendor meshes. Its rest pad is the CHAIN pad (6 mm lower: the stow knuckle RESTS on the real pad)."""
    if not _RB:
        _RB.append(AS.patch_robot_b())
    return _RB[0]


def pts_vs_shapes(P_by_link, shapes, tag, margin=40.0):
    res = []
    for name, sh in shapes:
        imp, lo, hi = AS._implicit(f"{tag}|{name}", sh)
        for ln, P in P_by_link.items():
            sel = P[np.all((P > lo - margin) & (P < hi + margin), axis=1)]
            if len(sel):
                res.append((round(float(AS._dist(imp, sel).min()), 1), ln, name))
    res.sort()
    return res


def pts_vs_robot(B, P_by_link, r, z_arm, skip=()):
    """robot_b.robot_clearance for arbitrary point sets (held item): base / head / mast (moving group offset) / patched stage."""
    base_p, head_p = B.static_subs()
    mov = B.mast_split()
    cand = [("base/" + n, w, np.zeros(3)) for n, _, w in base_p] + [("head/" + n, w, np.zeros(3)) for n, _, w in head_p]
    cand += [("mast/" + n, w, np.array([0, 0, z_arm - 300.0]) if n in mov else np.zeros(3)) for n, _, w in B.mast_parts(300.0)]
    cand += [("stage/" + n, w, np.array([r if mv else 0.0, 0.0, z_arm])) for n, _, w, mv in B.stage_parts0()]
    res = []
    for name, wp, off in cand:
        if name in skip:
            continue
        I = B._implicit(name, wp)
        if I is None:
            continue
        imp, lo, hi = I
        for ln, P in P_by_link.items():
            Pl = P - off
            sel = Pl[np.all((Pl > lo - 30) & (Pl < hi + 30), axis=1)]
            if len(sel):
                res.append((round(float(B._eval(imp, sel).min()), 1), ln, name))
    res.sort()
    return res


def shelf_shifted(shift):
    return [(n, _moved(sh, shift, 0, 0)) for n, sh in shelf_shapes()]


def so_link_check(q, r, Z, shift=0.0, item=False, stride=2, ignore_board=None):
    """one SO-100 configuration on the integrated CAD: moving links vs base / mast / head / stage (robot_b real meshes), vs the CAD
    shelf (docking shift) + funnel clips; optionally the held item (paths_b can 66 x 120, TCP 20 below its top) vs all of it."""
    B = rb()
    qd = B.q_from(list(q))
    rc = B.robot_clearance(qd, r, Z, stride=stride, top=4)
    pts = B.so_points_world(qd, r, Z, stride=stride, links=B.MOVING_LINKS)
    # the CAD shelf minus the elbow module's own demo target (the Ø40 can at the elbow's HIGH_REACH grasp centre x 619): the SO-100
    # picks its own item at that spot; the neighbour boxes stay (realistic shelf neighbours)
    ext = [(n, sh) for n, sh in shelf_shifted(shift) if n != ignore_board and not n.startswith("shelf/item_target")] + \
          [(f"arm/{n}", sh) for n, _, sh in funnel_clips()]
    ex = pts_vs_shapes(pts, ext, f"s{shift:g}")
    out = dict(robot=[list(x) for x in rc[:4]], world=[list(x) for x in ex[:4]],
               arm_top_z=round(float(max(P[:, 2].max() for P in pts.values())), 1))
    if item:
        import paths_b as PB
        p, a, _ = B.tcp_world(qd, r, Z)
        I = {"item": PB.item_points(p, a)}
        ir = pts_vs_robot(B, I, r, Z) + pts_vs_shapes(I, ext, f"s{shift:g}")
        ir.sort()
        own = min(float(np.linalg.norm(pts[ln][:, None, :] - I["item"][None, ::3, :], axis=2).min()) for ln in ("shoulder", "upper_arm", "lower_arm"))
        out["item"] = [list(x) for x in ir[:4]]
        out["item_vs_own_links_mm"] = round(own, 1)
    return out


# ---- SO-100 sweep: (A) lift x reach x arm-configuration grid on the integrated CAD; (B) the 30 verified chains re-checked
SO_LINK_MIN, SO_ITEM_MIN = 5.0, 10.0          # paths_b thresholds (link 5 mm, held item 10 mm)


def _so_configs():
    PR = json.load(open(os.path.join(AS.B_FINAL, "paths_results.json")))
    cfg = {"stow": (tuple(AS.STOW_Q), [R_HARD[0], 0.0, 75.0, spec.SO100_STOW_R_MAX, R_SOFT[1], R_HARD[1]])}
    for c in PR["chains"]:
        if c["shift"] == 0.0 and c["x_drop"] == 220.0:
            pre = [s for s in c["segments"] if s["seg"].startswith("IN3a")][0]["to"]
            cfg[f"pregrasp_{c['shelf']}_d{int(c['depth'])}"] = (tuple(pre) + (0.0,), [spec.SO100_STOW_R_MAX, R_SOFT[1], R_HARD[1]])
    cfg["pick"] = (tuple(SO_P["pick_low"]["q"]), [R_SOFT[1], R_HARD[1]])
    cfg["place"] = (tuple(SO_P["place_basket"]["q"]), [float(SO_P["place_basket"]["reach"])])
    return cfg


def so_grid():
    cfg = _so_configs()
    B = [(f"base/{n}", sh) for n, _, sh in sub_parts("base", POSES["stow"])]
    H = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", POSES["stow"])]
    rows, solid_rows = [], []
    for z in GRID_Z:
        M = [(f"mast/{n}", sh) for n, _, sh in sub_parts("mast", dict(z_arm=z))]
        for r in sorted({rr for _, (_, rl) in cfg.items() for rr in rl}):
            mod = [(f"arm/{n}", sh) for n, _, sh in so_parts_raw(r, z, AS.STOW_Q) if not n.startswith("so100_link") and n not in CLIP_NAMES]
            hits = [h for h in cross_hits(mod, B + M + H) if not h[3]]
            d = min_dist(mod, B + M + H, near=15.0)
            solid_rows.append(dict(z_arm=z, reach=r, hits=hits, min_mm=None if d[0] is None else [round(d[0], 1), d[1], d[2]]))
        for k, (q, rl) in cfg.items():
            for r in rl:
                c = so_link_check(q, r, z, stride=3)
                worst = min([c["robot"][0]] + [w for w in c["world"][:1]], key=lambda x: x[0])
                rows.append(dict(z_arm=z, reach=r, config=k, q=[round(v, 4) for v in q], robot=c["robot"][:2], world=c["world"][:2],
                                 min=worst, arm_top_z=c["arm_top_z"], ok=bool(worst[0] >= SO_LINK_MIN)))
                log(f"  so grid z {z} r {r} {k}: min {worst} top {c['arm_top_z']}")
    return rows, solid_rows


_PB = []


def _so_chain_init():
    rb()
    import paths_b
    _PB.append(paths_b)


def _so_chain_case(a):
    """one verified chain (paths_b.pick_chain, same cases as arm_so100.run_chains + the 100 mm-deep +-10 rows) re-checked sample by
    sample on the integrated CAD with real meshes (the chain itself checks box models)."""
    PB = _PB[0]
    sh, d, x, s = a
    t0 = time.time()
    C = PB.pick_chain(sh, d, x, spec.SO100_HIGH_PICK_Z_ARM, s, list(AS.STOW_Q[:5]))
    board = "shelf/board_z350" if sh == "low" else "shelf/board_z850"
    res = dict(name=C.name, chain_ok=C.ok, chain_fail=C.fail, n=len(C.samples), roll_family=getattr(C, "roll_family", None),
               link=None, world=None, item=None, item_own=None, worst_seg={}, joint_range_ok=True, q_minmax=None, arm_top=0.0)
    lim = [(j["lo"], j["hi"]) for j in AS.K.JOINTS_DEF][:5]
    qs = np.array([smp["q"][:5] for smp in C.samples])
    res["q_minmax"] = [[round(float(qs[:, i].min()), 3), round(float(qs[:, i].max()), 3)] for i in range(5)]
    res["joint_range_ok"] = bool(all(lim[i][0] - 1e-6 <= qs[:, i].min() and qs[:, i].max() <= lim[i][1] + 1e-6 for i in range(5)))

    def upd(key, v, seg):
        if v is not None and (res[key] is None or v[0] < res[key][0]):
            res[key] = list(v) + [seg]
    for smp in C.samples:
        seg = smp["seg"]
        held = seg.startswith("L")
        ign = board if seg.startswith(("L1a", "L1 ")) else None
        c = so_link_check(smp["q"], smp["r"], smp["z_arm"], shift=s, item=held, stride=3, ignore_board=ign)
        upd("link", c["robot"][0] if c["robot"] else None, seg)
        upd("world", c["world"][0] if c["world"] else None, seg)
        if held:
            if not seg.startswith(("L1a", "L1 ")):          # the item leaves the board / jaws hold it: paths_b min_item rule
                upd("item", c["item"][0] if c["item"] else None, seg)
            v = c["item_vs_own_links_mm"]
            if res["item_own"] is None or v < res["item_own"][0]:
                res["item_own"] = [v, seg]
        w = min([x for x in (c["robot"][:1] + c["world"][:1])], key=lambda x: x[0])
        k = seg.split()[0]
        if k not in res["worst_seg"] or w[0] < res["worst_seg"][k][0]:
            res["worst_seg"][k] = w
        res["arm_top"] = max(res["arm_top"], c["arm_top_z"])
    segs = []
    traj = []
    for smp in C.samples:
        if not segs or segs[-1] != smp["seg"]:
            segs.append(smp["seg"])
        traj.append([len(segs) - 1, smp["r"], smp["z_arm"]] + [round(float(v), 5) for v in smp["q"][:5]])
    res["traj"] = dict(name=C.name, segs=segs, loaded=[sg.startswith("L") for sg in segs], samples=traj)
    lk = min(res["link"][0], res["world"][0] if res["world"] else 1e9)
    res["ok"] = bool(C.ok and lk >= SO_LINK_MIN and (res["item"] is None or res["item"][0] >= SO_ITEM_MIN) and res["joint_range_ok"])
    res["runtime_s"] = round(time.time() - t0, 1)
    return res


def so_chain_cases():
    cases = [(sh, d, x, 0.0) for sh in ("low", "high") for d in (50.0, 100.0, 150.0) for x in (150.0, 220.0, 290.0)]
    cases += [(sh, d, 220.0, s) for sh in ("low", "high") for d in (50.0, 100.0, 150.0) for s in (-10.0, 10.0)]
    return cases


def so_chains(workers=8):
    from concurrent.futures import ProcessPoolExecutor
    cases = so_chain_cases()
    if os.environ.get("SO_CHAINS_QUICK"):
        cases = cases[:1]
    out = []
    with ProcessPoolExecutor(max_workers=workers, initializer=_so_chain_init) as ex:
        for res in ex.map(_so_chain_case, cases):
            log(f"  chain {res['name']}: ok {res['ok']} link {res['link']} world {res['world']} item {res['item']} ({res['runtime_s']} s)")
            out.append(res)
    return out


def stage_sweep_so(D):
    if os.environ.get("SO_SWEEP_CHAINS_ONLY") and os.path.exists(os.path.join(DATA_DIR, "sweep.json")):
        D.update(json.load(open(os.path.join(DATA_DIR, "sweep.json"))))      # keep the grid, redo the chains
        return _so_sweep_chains(D)
    D["sweep"] = dict(module="so100")
    log("so100 sweep: grid")
    rows, srows = so_grid()
    D["sweep"].update(grid=rows, solids=srows, n_grid=len(rows),
                      grid_bad=[r for r in rows if not r["ok"] and r["config"] in ("stow",) and r["reach"] <= spec.SO100_STOW_R_MAX],
                      solids_bad=[r for r in srows if r["hits"]])
    save_data(D, STAGE)
    _so_sweep_chains(D)


def _so_sweep_chains(D):
    log("so100 sweep: chains")
    ch = so_chains()
    REPLAY = ("low_d100_x220_s0_z300", "high_d100_x220_s10_z800", "high_d150_x290_s0_z800", "low_d50_x150_s0_z300")
    D["sweep"]["chain_traj"] = [c["traj"] for c in ch if c["name"] in REPLAY]
    for c in ch:
        c.pop("traj", None)
    D["sweep"].update(chains=ch, n_chains=len(ch), chains_ok=sum(1 for c in ch if c["ok"]),
                      chain_min_link=min((c["link"] for c in ch if c["link"]), key=lambda v: v[0]),
                      chain_min_world=min((c["world"] for c in ch if c["world"]), key=lambda v: v[0]),
                      chain_min_item=min((c["item"] for c in ch if c["item"]), key=lambda v: v[0]),
                      chain_arm_top=max(c["arm_top"] for c in ch))
    save_data(D, STAGE)


def stage_sweep_om(D):
    """SO-100: links vs the OTHER modules only (base / mast / head; stage + deck excluded) over the lift range for every grid
    configuration - the module-to-robot answer that the grid's overall minimum (always the shoulder vs its own deck) hides."""
    B = rb()
    rows = []
    for k, (q, rl) in _so_configs().items():
        for z in GRID_Z:
            for r in rl:
                qd = B.q_from(list(q))
                pts = B.so_points_world(qd, r, z, stride=3, links=B.MOVING_LINKS)
                res = [x for x in pts_vs_robot(B, pts, r, z) if not x[2].startswith("stage/")]
                rows.append(dict(config=k, z_arm=z, reach=r, min=list(res[0]) if res else None, top=[list(x) for x in res[:3]]))
                log(f"  other modules {k} z {z} r {r}: {rows[-1]['min']}")
    D["sweep_other_modules"] = rows
    save_data(D, STAGE)


# ---- SO-100 head pan sweep
def so_pan_poses():
    return {"top_hard_stow": dict(z_arm=Z_HARD[1], reach=0.0, so100_q=AS.STOW_Q, pan_deg=0.0),
            "top_soft_stow_r150": dict(z_arm=Z_SOFT[1], reach=spec.SO100_STOW_R_MAX, so100_q=AS.STOW_Q, pan_deg=0.0),
            "pick_high": POSES["pick_high"], "stow": POSES["stow"]}


def pan_sweep_so(pk):
    base_pose = so_pan_poses()[pk]
    others = [(f"{s}/{n}", sh) for s, n, _, sh in all_parts(base_pose) if s != "head" and not n.startswith("so100_link")]
    Z, r, q = AS.pose_of(so_pose(base_pose))
    B = rb()
    pts = B.so_points_world(B.q_from(list(q)), r, Z, stride=2, links=list(AS.K.LINKS))
    res = []
    for pan in PAN_LIST:
        pose = dict(base_pose, pan_deg=float(pan))
        hp = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", pose)]
        mv = [x for x in hp if x[0] in HJ["parts"]]
        hits = cross_hits(mv, others + shelf_shapes())
        d = min_dist(mv, others, near=60.0)
        dl = pts_vs_shapes(pts, mv, f"pan{pan:g}", margin=80.0)
        res.append(dict(pan=pan, hits=hits, min_clear=None if d[0] is None else [round(d[0], 1), d[1], d[2]],
                        so100_links_min=list(dl[0]) if dl else "> 80 mm"))
        log(f"  pan {pk} {pan}: {[h for h in hits if not h[3]]} clear {res[-1]['min_clear']} links {res[-1]['so100_links_min']}")
    return res


# ---- SO-100 cables
def so_loop_seg(r, Z):
    P = AS.loop_points(r, 80)
    a, b = np.array(AS.PCLIP_FIX, float), np.array(AS.PCLIP_MOV, float) + [r, 0, 0]
    chord = float(np.linalg.norm(b - a))
    L = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    return dict(segment="stage service loop (330 mm free-hanging, flat-laced: J12S 2x18 AWG doubled + USB + J15 ladder B pair)", joint="reach",
                installed_mm=AS.LEAD_L, polyline_mm=round(L, 1), taut_mm=round(chord, 1), slack_mm=round(AS.LEAD_L - chord, 1),
                lowest_z=round(float(P[:, 2].min()) + Z, 1), sag_below_fixed_clip_mm=round(float(a[2] - P[:, 2].min()), 1),
                x_span=[round(float(P[:, 0].min()), 1), round(float(P[:, 0].max()), 1)],
                tension=bool(chord > AS.LEAD_L - 5.0), loose=False)


def stage_cables_so(D):
    cfg = {"stow": AS.STOW_Q, "pick": tuple(SO_P["pick_low"]["q"]), "place": tuple(SO_P["place_basket"]["q"])}
    combos = [(z, r, k, pan) for z in (Z_HARD[0], Z_HARD[1]) for r in (R_HARD[0], R_HARD[1]) for k in cfg for pan in PAN_MECH]
    Bp = [(f"base/{n}", sh) for n, _, sh in sub_parts("base", POSES["stow"])]
    B = rb()
    rows = []
    for z, r, k, pan in combos:
        M = [(f"mast/{n}", sh) for n, _, sh in sub_parts("mast", dict(z_arm=z))]
        A_ = [(f"arm/{n}", sh) for n, _, sh in so_parts_raw(r, z, cfg[k]) if not n.startswith("so100_link")]
        H = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", dict(pan_deg=pan))]
        seg = dict(lift_sig=_mast_loop(z, "sig"), lift_pwr=_mast_loop(z, "pwr"), stage_loop=so_loop_seg(r, z), pan=_pan_loop(pan))
        chains = {
            "SO-100 12 V: J12 ARM-12V (lift pwr loop) -> F7 -> J12S panel -> service loop -> bus adapter": ["lift_pwr", "stage_loop"],
            "SO-100 USB: J17 USB-A extension (lift sig loop) -> panel -> service loop -> bus adapter": ["lift_sig", "stage_loop"],
            "ladder B: J5 ribbon (lift sig loop) -> J15 -> service loop -> SO100_STOWED lever": ["lift_sig", "stage_loop"],
            "J14 stage motor 4x22 AWG (lift pwr loop)": ["lift_pwr"],
            "head C270 USB": ["pan"],
        }
        clear = {}
        loop = [x for x in A_ if x[0] == "arm/stage_service_loop"]
        others = Bp + H + M
        for nm, sh in loop:
            hits = [h for h in cross_hits([(nm, sh)], others) if not h[3]]
            d = min_dist([(nm, sh)], others, near=25.0)
            clear[nm] = dict(min_mm=None if d[0] is None else round(d[0], 1), nearest=d[2], hits=[h[:3] for h in hits])
        for nm, sh in [x for x in M if x[0].split("/", 1)[1] in CABLE_SOLIDS["mast"]]:
            hits = [h for h in cross_hits([(nm, sh)], A_ + Bp + H) if not h[3]]
            d = min_dist([(nm, sh)], A_ + Bp + H, near=25.0)
            clear[nm] = dict(min_mm=None if d[0] is None else round(d[0], 1), nearest=d[2], hits=[h[:3] for h in hits])
        # SO-100 links vs the free-hanging loop centreline (radius LEAD_R) and vs the mast loops
        pts = B.so_points_world(B.q_from(list(cfg[k])), r, z, stride=3, links=B.MOVING_LINKS)
        allp = np.vstack(list(pts.values()))
        LP = AS.loop_points(r, 60) + [0, 0, z]
        d_loop = float(np.linalg.norm(allp[:, None, :] - LP[None, :, :], axis=2).min()) - AS.LEAD_R
        ml = pts_vs_shapes(pts, [x for x in M if x[0].split("/", 1)[1] in CABLE_SOLIDS["mast"]], f"mloop{z:g}")
        clear["so100_links_vs_service_loop"] = dict(min_mm=round(d_loop, 1), nearest="stage_service_loop (centreline - 9 mm bundle radius)", hits=[])
        clear["so100_links_vs_mast_loops"] = dict(min_mm=ml[0][0] if ml else None, nearest=ml[0][2] if ml else "> 40 mm", hits=[])
        crow = {c: dict(segments=sg, min_slack_mm=min(seg[x]["slack_mm"] for x in sg), tension=any(seg[x]["tension"] for x in sg),
                        loose=any(seg[x]["loose"] for x in sg)) for c, sg in chains.items()}
        rows.append(dict(z_arm=z, reach=r, so100=k, pan=pan, segments=seg, chains=crow, cad_clearance=clear))
        log(f"  cables z {z} r {r} {k} pan {pan}: min slack {min(v['min_slack_mm'] for v in crow.values())} "
            f"clear {[(kk, v['min_mm'], v['hits']) for kk, v in clear.items()]}")
    ok = all(not v["tension"] and not v["loose"] for rr in rows for v in rr["chains"].values())
    no_hits = all(not v["hits"] for rr in rows for v in rr["cad_clearance"].values())
    near = min(((v["min_mm"], kk, v["nearest"], rr["z_arm"], rr["reach"], rr["so100"]) for rr in rows for kk, v in rr["cad_clearance"].items()
                if v["min_mm"] is not None), key=lambda t: t[0])
    D["cables"] = dict(module="so100", rows=rows, n_combos=len(rows), no_tension_no_loose=ok, no_cad_hits=no_hits, nearest=near,
                       servo_stop_pan_135=[_pan_loop(-135.0), _pan_loop(135.0)],
                       so100_internal="the SO-100's own 3-pin servo daisy chain is the vendor harness, routed through the links by the kit; it is "
                                      "only safe inside the vendor joint ranges. Every sample of the 30 verified chains stays inside the vendor URDF "
                                      "limits (sweep.chains joint_range_ok); the driver clamps teleop to the same limits.",
                       static=dict(bus_adapter_lead="adapter -> base servo 3-pin lead: both on the deck, ride the stage together (no relative motion)",
                                   stowed_switch="SO100_STOWED lever on the deck rest: deck-side end of the service loop",
                                   head_4core="does not cross the pan joint (servo body fixed)", estop_J6_head_usb_static_run="static in the mast spine channel",
                                   nut_switch_lead="rides on the carriage with J5's carriage end", lift_motor_home="fixed at the mast foot",
                                   battery_lead="moves only when the battery is removed (J1 unplugged first)", drawer="no cable on the drawer"))
    save_data(D, STAGE)


# ---- SO-100 reach / headroom
def reach_check_so():
    S = spec.SHELF
    face = S["front_face_x"]
    B = rb()
    out = dict(module="so100", face_x=face, nose_tip_x=AS.NOSE5_TIP, nose_to_face_mm=face - AS.NOSE5_TIP)
    for k in ("pick_low", "pick_high", "place_basket", "stow"):
        Z, r, q = AS.pose_of(so_pose(POSES[k]))
        t = AS.tcp(q, r, Z)
        pts = B.so_points_world(B.q_from(list(q)), r, Z, stride=2)
        P = np.vstack(list(pts.values()))
        out[k] = dict(reach=r, z_arm=Z, tcp=[round(float(v), 1) for v in t], depth_behind_face=round(float(t[0]) - face, 1),
                      arm_top_z=round(float(P[:, 2].max()), 1), arm_x=[round(float(P[:, 0].min()), 1), round(float(P[:, 0].max()), 1)],
                      arm_y=[round(float(P[:, 1].min()), 1), round(float(P[:, 1].max()), 1)])
    out["headroom_above_high_board_mm"] = round(out["pick_high"]["arm_top_z"] - max(S["board_top_z"]), 1)
    out["rules"] = dict(lift_only_at_r_max=spec.SO100_LIFT_ONLY_AT_R_MAX, dock_band_mm=list(spec.SO100_DOCK_BAND_MM),
                        item_max_kg=spec.SO100_ITEM_MAX_KG, high_pick_z_arm=spec.SO100_HIGH_PICK_Z_ARM, headroom_req=spec.SO100_SHELF_HEADROOM_MM)
    return out


# ---- SO-100 robot description (URDF + MJCF)
SO_STALL_NM = 2.94          # STS3215 12 V: 30 kg*cm stall at 12 V (sw/constants.yaml so100.stall_nm; Feetech C018/C047 12 V class)
SO_CAP_NM = 2.29            # design capability for SF: 30 kg*cm x 11/12 V x 0.85 hot (so100_on_stage.md section 3, loads.md)
SO_TORQ_PCT = dict(shoulder_pan=35.0, shoulder_lift=100.0, elbow_flex=100.0, wrist_flex=100.0, wrist_roll=50.0, gripper=50.0)
SO_VMAX = dict(shoulder_pan=1.2, shoulder_lift=1.2, elbow_flex=1.4, wrist_flex=1.8, wrist_roll=2.0, gripper=2.0)
SO_ACCEL = 3.1              # rad/s^2: STS Acceleration register 20 (R4)
SO_SERVO = dict(kp=40.0, kd=1.0, damping=0.05, armature=0.012, frictionloss=0.05, kp_grip=10.0, kd_grip=0.2, armature_grip=0.012)
SO_W0 = 4.72                # rad/s: STS3215 12 V no-load speed 0.222 s / 60 deg (Feetech, ESTIMATE); torque available ~ stall x (1 - w / w0)
_SOV = {}


def _so_constants():
    """so100 block of sw/constants.yaml (torque_limit_pct, vmax, stall_nm); the defaults above are the same values."""
    try:
        import yaml
        c = yaml.safe_load(open(os.path.join(PROJ, "sw", "constants.yaml")))["so100"]
        SO_TORQ_PCT.update({k: float(v) for k, v in c["torque_limit_pct"].items()})
        SO_VMAX.update({k: float(v) for k, v in c["vmax"].items()})
        return dict(source="sw/constants.yaml so100", stall_nm=float(c.get("stall_nm", SO_STALL_NM)))
    except Exception as ex:
        return dict(source=f"defaults in assembly.py ({ex.__class__.__name__})", stall_nm=SO_STALL_NM)


def so_vendor():
    """vendor SO-100 URDF (cad/so100/vendor/so100_sim/so100.urdf, Apache-2.0): links (mass, com, inertia, meshes) + joints.
    so100_base = 0.15 kg (vendor 1.0 kg placeholder; arm_so100.SO_BASE_MASS), 30 g servo leads lumped on lower_arm."""
    if not _SOV:
        import xml.etree.ElementTree as ET
        root = ET.parse(AS.K.URDF).getroot()
        links = {}
        for L in root.findall("link"):
            inn = L.find("inertial")
            ia = {k: float(v) for k, v in inn.find("inertia").attrib.items()}
            links[L.get("name")] = dict(mass=float(inn.find("mass").get("value")),
                                        com=np.array([float(x) for x in inn.find("origin").get("xyz").split()]),
                                        I=np.array([[ia["ixx"], ia["ixy"], ia["ixz"]], [ia["ixy"], ia["iyy"], ia["iyz"]], [ia["ixz"], ia["iyz"], ia["izz"]]]),
                                        visual=[os.path.basename(v.find("geometry/mesh").get("filename")) for v in L.findall("visual")],
                                        collision=[os.path.basename(c.find("geometry/mesh").get("filename")) for c in L.findall("collision")])
        links["base"].update(mass=AS.SO_BASE_MASS, com=np.array(AS.SO_BASE_COM, float), I=np.diag([1.0e-4, 1.0e-4, 1.2e-4]))
        la = links["lower_arm"]; mc, pc = 0.030, np.array([0.0, 0.0, 0.05])
        M = la["mass"] + mc; c = (la["mass"] * la["com"] + mc * pc) / M
        d1, d2 = la["com"] - c, pc - c
        la.update(mass=M, com=c, I=la["I"] + la["mass"] * (d1 @ d1 * np.eye(3) - np.outer(d1, d1)) + mc * (d2 @ d2 * np.eye(3) - np.outer(d2, d2)))
        _SOV["links"] = links
        _SOV["joints"] = list(AS.K.JOINTS_DEF)
        _SOV["constants"] = _so_constants()
    return _SOV


def so_mount():
    """so100_mount_joint: arm_link (CAD (260 + r, -110, z_arm)) -> so100_base, ROS metres + rpy (from arm_so100.mount_T)."""
    M = AS.mount_T(REF["reach"], REF["z_arm"])
    p = _to_link("arm_link", M[:3, 3][None, :])[0]
    R = _rot_to_link("arm_link") @ (M[:3, :3] / 1000.0)
    return p, _rpy_from_R(R)


def _quat(R):
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    if w > 1e-6:
        return (w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w))
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    t = math.sqrt(max(0.0, 1.0 + R[i, i] - R[j, j] - R[k, k])) / 2.0
    q = [0.0, 0.0, 0.0, 0.0]; q[i + 1] = t
    q[0] = (R[k, j] - R[j, k]) / (4 * t); q[j + 1] = (R[j, i] + R[i, j]) / (4 * t); q[k + 1] = (R[k, i] + R[i, k]) / (4 * t)
    return tuple(q)


def so_urdf_subtree(A, joint, frame, lim):
    V = so_vendor()
    pkg = "package://autocart_description/meshes/so100"
    A("  <!-- SO-100 module (DEFAULT): vendor SO-ARM100 links on the deck; so100_mount_joint from spec.SO100_MOUNT (assembly.py v5) -->")
    A('  <material name="so100_printed"><color rgba="1.0 0.82 0.12 1"/></material>')
    A('  <material name="so100_servo"><color rgba="0.1 0.1 0.1 1"/></material>')
    xyz, rpy = so_mount()
    joint("so100_mount_joint", "fixed", "arm_link", "so100_base", xyz, rpy)
    for ln, L in V["links"].items():
        A(f'  <link name="so100_{ln}">')
        A(f'    <inertial><origin xyz="{_f(L["com"])}" rpy="0 0 0"/><mass value="{L["mass"]:.6f}"/><inertia {_inertia_attrs(L["I"])}/></inertial>')
        for m in L["visual"]:
            A(f'    <visual><geometry><mesh filename="{pkg}/{m}"/></geometry><material name="{"so100_servo" if "Motor" in m else "so100_printed"}"/></visual>')
        for m in L["collision"]:
            A(f'    <collision><geometry><mesh filename="{pkg}/{m}"/></geometry></collision>')
        A("  </link>")
    for j in V["joints"]:
        n = j["name"]
        joint(f"so100_{n}", "revolute", f"so100_{j['parent']}", f"so100_{j['child']}", j["xyz"], j["rpy"], axis=j["axis"],
              limit=dict(lower=f"{j['lo']:.5f}", upper=f"{j['hi']:.5f}", effort=f"{SO_STALL_NM:.2f}", velocity=f"{SO_VMAX[n]:.2f}"))
    frame("gripper_tcp", "so100_gripper", tuple(float(v) for v in AS.TCP_GRIP))


def so_mjcf_subtree(A, lim):
    V = so_vendor()
    S = SO_SERVO
    xyz, rpy = so_mount()
    kids = {}
    for j in V["joints"]:
        kids.setdefault(j["parent"], []).append(j)

    def geoms(ln, pad):
        L = V["links"][ln]
        for m in L["visual"]:
            A(" " * pad + f'<geom name="so100_{ln}_{m[:-4]}_vis" class="visual" mesh="so100_{m[:-4]}" material="m_so100_{"servo" if "Motor" in m else "printed"}"/>')
        for m in L["collision"]:
            A(" " * pad + f'<geom name="so100_{ln}_col" type="mesh" mesh="so100_{m[:-4]}"/>')

    def inert(ln, pad):
        L = V["links"][ln]; I = L["I"]
        A(" " * pad + f'<inertial pos="{_f(L["com"])}" mass="{L["mass"]:.6f}" fullinertia="{I[0, 0]:.6g} {I[1, 1]:.6g} {I[2, 2]:.6g} {I[0, 1]:.6g} {I[0, 2]:.6g} {I[1, 2]:.6g}"/>')

    def body(j, pad):
        ln, n = j["child"], j["name"]
        R = AS.K._rpy(*j["rpy"])
        A(" " * pad + f'<body name="so100_{ln}" pos="{_f(j["xyz"])}" quat="{_f(_quat(R), 8)}">')
        inert(ln, pad + 2)
        g = n == "gripper"
        tl = SO_STALL_NM * SO_TORQ_PCT[n] / 100.0
        A(" " * pad + f'  <joint name="so100_{n}" type="hinge" axis="{_f(j["axis"])}" range="{j["lo"]:.5f} {j["hi"]:.5f}" damping="{S["damping"]}" '
          f'armature="{S["armature_grip"] if g else S["armature"]}" frictionloss="{S["frictionloss"]}" actuatorfrcrange="{-tl:.3f} {tl:.3f}"/>')
        geoms(ln, pad + 2)
        if ln == "gripper":
            A(" " * pad + f'  <site name="gripper_tcp" pos="{_f(AS.TCP_GRIP)}" size="0.004"/>')
            A(" " * pad + f'  <site name="grasp_point" pos="{_f(AS.TCP_GRIP)}" size="0.004"/>')
        for jj in kids.get(ln, []):
            body(jj, pad + 2)
        A(" " * pad + "</body>")

    A("            <!-- SO-100 module (DEFAULT): deck + rest + adapter are arm_link geometry; the SO-100 base is bolted to the deck (4x M4 countersunk).")
    A("                 Vendor joint frames / ranges; armature = STS3215 rotor ~1 g*cm^2 x 345^2 gear (ESTIMATE 0.012 kg m^2), frictionloss 0.05 N*m,")
    A("                 damping 0.05 N*m*s/rad. Joint actuatorfrcrange = the total servo torque limit (stall 2.94 N*m x Torque_Limit %).")
    A("                 Servo = PD on the position ERROR: so100_<j>_act (kp 40 N*m/rad = the 5-10 mm TCP sag of loads.md at ~0.6 N*m, ESTIMATE)")
    A("                 + so100_<j>_vel (kd 1.0 N*m*s/rad on (setpoint velocity - qdot); ctrl 0 = plain damping when holding). -->")
    A(f'            <body name="so100_base" pos="{_f(xyz)}" quat="{_f(_quat(AS.K._rpy(*rpy)), 8)}">')
    inert("base", 14)
    geoms("base", 14)
    for j in kids.get("base", []):
        body(j, 14)
    A("            </body>")


def so_mjcf_actuators(A):
    V = so_vendor()
    S = SO_SERVO
    A(f"    <!-- SO-100: STS3215 12 V servos. Torque limit = stall {SO_STALL_NM} N*m x Torque_Limit % (sw/constants.yaml so100.torque_limit_pct), as joint actuatorfrcrange;")
    A(f"         design capability for SF = {SO_CAP_NM} N*m (custom so100_capability_Nm). Speed (vmax) and Acceleration (R4, {SO_ACCEL} rad/s^2) are")
    A("         applied by the driver / harness as a ramped setpoint, not by the actuator. -->")
    A(f"         Servo = PD on the error: position kp (setpoint) + velocity kd (setpoint velocity, the profile generator's feed-forward); the")
    A(f"         joint actuatorfrcrange clamps the SUM to stall x Torque_Limit. Back-EMF: torque available ~ stall x (1 - w / {SO_W0} rad/s)")
    A("         (ESTIMATE, checked by the harness / validation, not enforced here). -->")
    for j in V["joints"]:
        n = j["name"]
        g = n == "gripper"
        A(f'    <position name="so100_{n}_act" joint="so100_{n}" kp="{S["kp_grip"] if g else S["kp"]}" ctrlrange="{j["lo"]:.5f} {j["hi"]:.5f}"/>')
    for j in V["joints"]:
        n = j["name"]
        g = n == "gripper"
        A(f'    <velocity name="so100_{n}_vel" joint="so100_{n}" kv="{S["kd_grip"] if g else S["kd"]}" ctrlrange="{-1.5 * SO_VMAX[n]:.3f} {1.5 * SO_VMAX[n]:.3f}"/>')


COLL_SO = {
    "base_link": None, "mast_link": None, "head_pan_link": None,      # = COLL
    "lift_link": {
        "carriage": ["mast/carriage_adapter", "mast/v_wheels", "mast/wheel_hardware", "mast/lead_nut", "arm/stage_bracket"],
        "arm_root": ["arm/motor_plate", "arm/nema17", "arm/gt2_pulley_20t", "arm/pad_rear", "arm/limit_switch*", "arm/loop_anchor", "arm/pclip_fixed"],
        "arm_spine": ["arm/spine_2020", "arm/end_cap", "arm/pad_front", "arm/bumper_nose_5", "arm/gt2_idler"],
    },
    "arm_link": {
        "carrier": ["arm/carrier_u", "arm/wheel_*", "arm/axle_*", "arm/belt_clamp"],
        "so100_deck": ["arm/so100_deck", "arm/so100_rest", "arm/so100_stowed_switch", "arm/bus_adapter", "arm/pclip_moving"],
    },
}


def stage_robot_so(D):
    global LIFT_STATIC_N
    log("robot (so100): parts at REF")
    parts_ref = [x for x in all_parts(REF) if not x[1].startswith("so100_link")]
    items = mass_items(REF, 0.0)
    items_n = [it for it in items if not it[0].startswith("so100/")]
    inert = link_inertials(items_n, _lab_link)
    ex = ("base/battery_EP1210", "base/laptop_P1_gen7")
    inert["base_link_mjcf"] = link_inertials([it for it in items_n if it[0] not in ex], _lab_link)["base_link"]
    inert_urdf = link_inertials(items_n, lambda lab: "base_link" if _lab_link(lab) in ("caster_F", "caster_RR", "caster_RL") else _lab_link(lab))
    V = so_vendor()
    so_m = sum(L["mass"] for L in V["links"].values())
    LIFT_STATIC_N = (inert["lift_link"][0] + inert["arm_link"][0] + so_m + PAYLOAD) * G
    coll = collision_boxes(parts_ref, {k: (v if v is not None else COLL[k]) for k, v in COLL_SO.items()})
    urdf_dir = os.path.join(PROJ, "sw", "ws", "src", "autocart_description")
    mj_dir = os.path.join(PROJ, "sim", "model")
    meshes = export_meshes(parts_ref, [os.path.join(urdf_dir, "meshes", "visual_so100"), os.path.join(mj_dir, "meshes_so100")])
    # vendor SO-100 meshes: MJCF copy under meshes_so100/so100/; URDF uses meshes/so100/ (verified identical, copied only if missing)
    import filecmp
    vend = sorted({f for L in V["links"].values() for f in L["visual"] + L["collision"]})
    os.makedirs(os.path.join(mj_dir, "meshes_so100", "so100"), exist_ok=True)
    urdf_mesh = {}
    for f in vend:
        src = os.path.join(AS.VEND, "assets", f) if os.path.exists(os.path.join(AS.VEND, "assets", f)) else os.path.join(AS.VEND, f)
        shutil.copyfile(src, os.path.join(mj_dir, "meshes_so100", "so100", f))
        dst = os.path.join(urdf_dir, "meshes", "so100", f)
        if not os.path.exists(dst):
            os.makedirs(os.path.dirname(dst), exist_ok=True); shutil.copyfile(src, dst); urdf_mesh[f] = "copied"
        else:
            urdf_mesh[f] = "identical" if filecmp.cmp(src, dst, shallow=False) else "DIFFERS from vendor"
    lic = [p for p in AS.LICENSE_FILES if os.path.exists(p)]
    for p in lic:
        shutil.copyfile(p, os.path.join(mj_dir, "meshes_so100", "so100", os.path.basename(p)))
    lim = _limits()
    write_urdf(os.path.join(urdf_dir, "urdf", "autocart_so100.urdf"), inert_urdf, coll, meshes, lim)
    write_mjcf(os.path.join(mj_dir, "autocart_so100.xml"), inert, coll, meshes, lim, items)
    tot = {k: round(v[0], 4) for k, v in inert_urdf.items()}
    tot.update({f"so100_{k}": round(L["mass"], 4) for k, L in V["links"].items()})
    M, cg = cg_of(items)
    # expected TCP / joint values for the MJCF / URDF validation (ROS base_footprint frame, metres)
    tcpc = {}
    for k, P in POSES.items():
        Z, r, q = AS.pose_of(so_pose(P))
        t = AS.tcp(q, r, Z)
        tcpc[k] = dict(lift_joint=Z / 1000.0, arm_joint=r / 1000.0, so100=[float(v) for v in q],
                       tcp_ros=[float(t[1]) / 1000.0, -float(t[0]) / 1000.0, float(t[2]) / 1000.0], tcp_cad=[round(float(v), 2) for v in t])
    D["robot"] = dict(module="so100", link_mass=tot, total=round(sum(tot.values()), 4), total_items=round(M, 4), cg_ref=[round(c, 1) for c in cg],
                      so100_vendor_mass=round(so_m, 4), mount=[list(map(float, so_mount()[0])), list(map(float, so_mount()[1]))],
                      meshes={k: v for k, v in meshes.items()}, vendor_meshes_urdf=urdf_mesh, licence_copied=[os.path.basename(p) for p in lic],
                      limits=lim, so100_limits=dict(stall_Nm=SO_STALL_NM, capability_Nm=SO_CAP_NM, torque_pct=SO_TORQ_PCT, vmax=SO_VMAX, w0=SO_W0,
                                                     accel=SO_ACCEL, servo=SO_SERVO, constants=V["constants"]),
                      lift_static_N=round(LIFT_STATIC_N, 1), tcp_check=tcpc, collision={k: [g for g, _, _ in v] for k, v in coll.items()})
    log("robot (so100): link masses", tot, "total", D["robot"]["total"])
    save_data(D, STAGE)


# ---- SO-100 web rig
def rig_json_so(p, meta, files, sizes):
    Z, r, q = AS.pose_of(so_pose(p))
    Mw = AS.mount_T(r, Z)
    jf, _ = AS.K.joint_frames(AS.q_dict(q))
    so = {}
    for j in so_vendor()["joints"]:
        pos, ax = jf[j["name"]]
        o = (Mw @ np.r_[pos, 1.0])[:3]
        a = (Mw[:3, :3] / 1000.0) @ ax
        so[f"so100_{j['child']}"] = dict(type="revolute", joint=f"so100_{j['name']}", axis=[round(float(v), 5) for v in a], origin=[round(float(v), 2) for v in o],
                                         range_rad=[j["lo"], j["hi"]], value_at_export=round(float(q[[x["name"] for x in so_vendor()["joints"]].index(j["name"])]), 4),
                                         parent=f"so100_{j['parent']}" if j["parent"] != "base" else "so100_base", file=files.get(f"so100_{j['child']}"))
    eo = [41.0 + r, spec.ARM_Y, Z]
    g = {
        "static": dict(type="fixed", file=files.get("static"), note="base frame/tray/laptop/battery/lidar/bin + funnel clips, mast + lift motor + foot/top, head cradle + servo"),
        "wheel_L": dict(type="continuous", joint="left_wheel_joint", axis=[1, 0, 0], origin=[-spec.WHEEL_CX, 0.0, spec.AXLE_Z], file=files.get("wheel_L")),
        "wheel_R": dict(type="continuous", joint="right_wheel_joint", axis=[1, 0, 0], origin=[spec.WHEEL_CX, 0.0, spec.AXLE_Z], file=files.get("wheel_R")),
        "caster_F": dict(type="passive swivel", axis=[0, 0, 1], origin=[0.0, base.CASTER_YF, 0.0], file=files.get("caster_F")),
        "caster_RR": dict(type="passive swivel", axis=[0, 0, 1], origin=[150.0, -190.0, 0.0], file=files.get("caster_RR")),
        "caster_RL": dict(type="passive swivel", axis=[0, 0, 1], origin=[-150.0, -190.0, 0.0], file=files.get("caster_RL")),
        "drawer": dict(type="prismatic (hand)", axis=[0, -1, 0], origin=[165.0, -190.0, 110.0], range=[0.0, base.DRAWER_TRAVEL], value_at_export=0.0, file=files.get("drawer")),
        "lift_carriage": dict(type="prismatic", joint="z_arm", axis=[0, 0, 1], origin=[spec.CARRIAGE_FACE_X, spec.ARM_Y, Z], range=list(Z_SOFT), hard_range=list(Z_HARD),
                              value_at_export=Z, parent=None, file=files.get("lift_carriage"),
                              note="V-wheel carriage + lead nut + the fixed stage (spine, bracket, motor, end cap, 5 mm nose, loop anchor, fixed P-clip)"),
        "lead_screw": dict(type="rotation coupled to z_arm", axis=[0, 0, 1], origin=MJ["coupled_rotations"][0]["origin"], deg_per_mm=MJ["coupled_rotations"][0]["deg_per_mm"], file=files.get("lead_screw")),
        "lift_flex": dict(type="stretch (optional)", joint="z_arm", file=files.get("lift_flex"), stretch_parts=MJ["stretch_parts"], half_speed_parts=MJ["half_speed_parts"]),
        "arm_moving": dict(type="prismatic", joint="reach", axis=[1, 0, 0], origin=eo, range=list(R_SOFT), hard_stops=list(R_HARD), value_at_export=r, parent="lift_carriage",
                           file=files.get("arm_moving"), note="universal carrier + V-wheels + deck + rest/lever + bus adapter + moving P-clip; origin = SO-100 pan axis"),
        "stage_loop": dict(type="deforming (cosmetic)", joint="reach", parent="lift_carriage", file=files.get("stage_loop"), note="330 mm free-hanging service loop (catenary per reach)"),
        "so100_base": dict(type="fixed", parent="arm_moving", file=files.get("so100_base"), note="SO-100 base on the deck (4x M4 countersunk)"),
        "head_pan": dict(type="revolute", joint="pan_deg", axis=[0, 0, 1], origin=list(PAN_ORIGIN), range=list(PAN_SOFT), mech_range=list(PAN_MECH),
                         value_at_export=p.get("pan_deg", 0.0), parent=None, file=files.get("head_pan")),
    }
    g.update(so)
    return {"robot": "AutoCart", "end_effector": "so100", "revision": "integration v5 (base H2, mast 3f, arm stage REV5.1 + universal carrier, SO-100 module rev 2, head 3.3)",
            "frame": "CAD global frame (spec.py): X right (shelf/arm side), Y forward, Z up, millimetres. In three.js put everything under one root with "
                     "rotation.x = -PI/2 and scale 0.001.",
            "exported_at_pose": dict(z_arm=Z, reach=r, so100_q=[round(float(v), 4) for v in q], pan_deg=p.get("pan_deg", 0.0)),
            "how_to_pose": "Every mesh is already placed at exported_at_pose. For a joint value v apply (v - value_at_export) about/along `axis` through "
                           "`origin` (origin at the exported pose), parent first (child origins move with the parent). SO-100 angles in rad, others deg.",
            "groups": g, "mesh_bytes": sizes, "parts": meta,
            "colours": {k: "#%02x%02x%02x" % tuple(int(255 * c) for c in v[:3]) for k, v in CLS_RGBA.items()}}


# ------------------------------------------------------------------ stages
DATA_DIR = os.path.join(OUT, "integration_data", f"v5_{EE}")       # v4 data stays in integration_data/*.json


def load_data():
    D = {}
    for f in sorted(glob.glob(os.path.join(DATA_DIR, "*.json"))):
        for k, v in json.load(open(f)).items():
            if isinstance(v, dict) and isinstance(D.get(k), dict):
                D[k].update(v)
            else:
                D[k] = v
    return D


def save_data(D, stage):
    os.makedirs(DATA_DIR, exist_ok=True)
    json.dump(D, open(os.path.join(DATA_DIR, f"{stage}.json"), "w"), indent=1, default=str)


def stage_checks(D):
    arm.POSE_LOG.clear()
    D["module"] = EE
    for pk, pose in POSES.items():
        log(f"pose {pk}: parts")
        all_parts(pose)
        Dp = D.setdefault(pk, {})
        hits, sh = global_interferences(pose)
        Dp["interferences"], Dp["shelf_interferences"] = hits, sh
        log(f"  interferences {[h for h in hits if not h[3]]}\n  shelf {sh}")
        t = tcp(pose)
        cases = [("nopay", 0.0, 0.0, 0.0, 1.0), ("pay", PAYLOAD, 0.0, 0.0, 1.0), ("pay_basket4", PAYLOAD, BASKET_KG, 0.0, 1.0),
                 ("basket4", 0.0, BASKET_KG, 0.0, 1.0), ("basket4_drawer_open", 0.0, BASKET_KG, float(base.DRAWER_TRAVEL), 1.0)]
        if SO:   # B_final load cases: SO-100 mass x1.2, the SIM1 / M1 0.35 kg tip case
            cases += [("pay_x1.2", PAYLOAD, 0.0, 0.0, 1.2), ("sim1_0.35_x1.2", PAYLOAD_SIM1, 0.0, 0.0, 1.2), ("sim1_0.35_x1.2_basket4", PAYLOAD_SIM1, BASKET_KG, 0.0, 1.2)]
            Z, r, q = AS.pose_of(so_pose(pose))
            Dp["so100_links"] = so_link_check(q, r, Z, item=(pk == "place_basket"), stride=1)
            log(f"  so100 links {Dp['so100_links']}")
        for tag, pl, bk, dr, sc in cases:
            items = mass_items(pose, pl, bk, dr, sc)
            M, cg = cg_of(items)
            Dp[f"mass_{tag}"] = dict(M=round(M, 3), cg=[round(v, 1) for v in cg], tcp=[round(v, 1) for v in t], reach_used=reach_used(pose),
                                     elbow=elbow_used(pose), groups={k: [round(v[0], 3), [round(c, 1) for c in v[1]]] for k, v in group_totals(items).items()},
                                     items=[[lab, round(m, 4), [round(c, 1) for c in cc]] for lab, m, cc, _ in items] if tag in ("nopay", "pay") else None)
            Dp[f"stab_{tag}"] = stability(M, cg, t, POLY, POLY_NAMES)
            Dp[f"stance_{tag}"] = stability(M, cg, t, STANCE, ["axle line (wheels)", "L wheel - RL caster", "rear edge (corner casters)", "RR caster - R wheel"])
            Dp[f"fwd_rock_{tag}"] = forward_rock(M, cg)
            log(f"  {tag} M {M:.3f} cg {[round(c, 1) for c in cg]} crit {Dp[f'stab_{tag}']['critical']['edge']} {Dp[f'stab_{tag}']['critical']['margin_mm']} "
                f"min push {Dp[f'stab_{tag}']['min_push']['push_N_at_tcp_h']} fwd rock {Dp[f'fwd_rock_{tag}']['decel_to_rock_m_s2']}")
        Dp["clearance"] = ground_clearance(pose)
        log("  clearance", Dp["clearance"]["violations"], Dp["clearance"]["lowest_non_exempt"][:3])
        Dp["lidar"] = lidar_arc(pose)
        log(f"  lidar clear {Dp['lidar']['clear']} {Dp['lidar']['merged']}")
        save_data(D, STAGE)
    D["reach"] = reach_check_so() if SO else reach_check()
    log("reach", D["reach"])
    D["pose_log"] = list(dict.fromkeys(arm.POSE_LOG))
    D["printed"] = printed_list()
    save_data(D, STAGE)


def stage_pan(D):
    if SO:
        D["pan_sweep"] = {pk: pan_sweep_so(pk) for pk in so_pan_poses()}
        save_data(D, STAGE)
        return
    D["pan_sweep"] = {pk: pan_sweep(pk) for pk in PAN_POSES}
    save_data(D, STAGE)


# ------------------------------------------------------------------ cables (WIRING: length checked across every joint's full range)
CABLE_SOLIDS = {"mast": ("ribbon_fixed_run", "ribbon_moving_run", "ribbon_bend"), "arm": ("ribbon_10way", "usb_loop", "elbow_loop")}


def _mast_loop(z, k):
    g = mast.loop_geometry(z)
    L = mast.LOOPS[k]
    R = L["R"]
    inst = mast.RIB_LP + math.pi * R                          # installed loop length (fixed run + moving run + bend)
    taut = math.hypot(g["z_tab"] - mast.RIB_ZF, 2 * R)        # anchor-to-anchor straight line
    return dict(segment=f"lift rolling loop ({k}, R{R:.0f})", joint="lift", installed_mm=round(inst, 1), taut_mm=round(taut, 1),
                slack_mm=round(inst - taut, 1), fixed_run_mm=g["fixed_run"], moving_run_mm=g["moving_run"],
                runs_ok=bool(min(g["fixed_run"], g["moving_run"]) >= 20.0), bend_R_mm=R, bend_bottom_z=g["loops"][k]["bend_bottom_z"],
                tension=bool(inst < taut), loose=False)


def _arm_loop(r):
    xl = arm.loop_x(r)
    xm = arm.RIB_XM0 + r
    fixed, moving = xl - arm.RIB_XF, xl - xm
    inst = (arm.loop_x(0.0) - arm.RIB_XF) + (arm.loop_x(0.0) - arm.RIB_XM0) + math.pi * arm.RIB_R
    now = fixed + moving + math.pi * arm.RIB_R
    taut = math.hypot(xm - arm.RIB_XF, 2 * arm.RIB_R)
    return dict(segment="reach rolling loop (10-way ribbon + wrist USB, R16/R15)", joint="reach", installed_mm=round(inst, 1), taut_mm=round(taut, 1),
                slack_mm=round(inst - taut, 1), length_change_mm=round(now - inst, 3), fixed_run_mm=round(fixed, 1), moving_run_mm=round(moving, 1),
                runs_ok=bool(min(fixed, moving) >= 20.0), far_edge_x=round(xl + arm.RIB_R, 1), end_cap_x=380.0,
                bend_R_mm=arm.RIB_R, tension=bool(inst < taut), loose=bool(xl + arm.RIB_R > 380.0))


def _elbow_loop(th):
    pts, Rmin, pen, ok = arm.loop_solution(th)
    chord = math.dist(pts[0], pts[-1])
    L = arm.ELBOW_LOOP_LEN
    top = max(p[2] for p in pts)
    return dict(segment="elbow arch loop A-B (wrist USB + gripper servo 4-way)", joint="elbow", installed_mm=L, taut_mm=round(chord, 1),
                slack_mm=round(L - chord, 1), min_bend_R_mm=round(Rmin, 1), usb_min_bend_ok=bool(Rmin >= 15.0), solver_ok=ok, keepout_penalty=round(pen, 3),
                arch_top_rel_z_arm=round(top, 1), tension=bool(chord > L - 5.0), loose=bool(pen > 1e-3))


def _pan_loop(pan):
    rows = REPORTS["head"]["cable_check"]["cables"][0]["rows"]
    r = min(rows, key=lambda q: abs(q["pan_deg"] - pan))
    free = REPORTS["head"]["cable_check"]["cables"][0]["free_length_mm"]
    return dict(segment="pan loop in the drum (C270 USB)", joint="pan", installed_mm=free, taut_mm=r["shortest_around_servo_mm"],
                slack_mm=round(free - r["shortest_around_servo_mm"], 1), slack_vs_helix_mm=r["slack_vs_helix_mm"], at_pan=r["pan_deg"],
                tension=bool(r["tension"]), loose=False)


def stage_cables(D):
    if SO:
        return stage_cables_so(D)
    combos = [(z, r, th, pan) for z in (Z_HARD[0], Z_HARD[1]) for r in (R_HARD[0], R_HARD[1]) for th in ELBOW_RANGE for pan in PAN_MECH]
    B = [(f"base/{n}", sh) for n, _, sh in sub_parts("base", POSES["default"])]
    rows = []
    for z, r, th, pan in combos:
        M = [(f"mast/{n}", sh) for n, _, sh in sub_parts("mast", dict(z_arm=z))]
        A_ = [(f"arm/{n}", sh) for n, _, sh in arm_parts_raw(r, G_PARALLEL, z, th)]
        H = [(f"head/{n}", sh) for n, _, sh in sub_parts("head", dict(pan_deg=pan))]
        seg = dict(lift_sig=_mast_loop(z, "sig"), lift_pwr=_mast_loop(z, "pwr"), reach=_arm_loop(r), elbow=_elbow_loop(th), pan=_pan_loop(pan))
        chains = {
            "J5 16-way ribbon -> arm 10-way ribbon (to the gripper board on the elbow yoke)": ["lift_sig", "reach"],
            "wrist cam USB (J17 USB-A extension in the lift sig loop -> wrist cam)": ["lift_sig", "reach", "elbow"],
            "J14 arm motor 4x22 AWG + J16 ARM-5V 4x18 AWG (elbow + gripper servos; mast rev3f umbilical)": ["lift_pwr"],
            "gripper servo 4-way extension": ["elbow"],
            "head C270 USB": ["pan"],
        }
        # CAD clearance of each moving cable solid to every part of the OTHER modules (snag / pinch check)
        clear = {}
        for sub, names in CABLE_SOLIDS.items():
            mine = [x for x in (M if sub == "mast" else A_) if x[0].split("/", 1)[1] in names]
            others = B + H + (A_ if sub == "mast" else M)
            for nm, sh in mine:
                hits = [h for h in cross_hits([(nm, sh)], others) if not h[3]]
                d = min_dist([(nm, sh)], others, near=25.0)
                clear[nm] = dict(min_mm=None if d[0] is None else round(d[0], 1), nearest=d[2], hits=[h[:3] for h in hits])
        crow = {}
        for c, segs in chains.items():
            crow[c] = dict(segments=segs, min_slack_mm=min(seg[k]["slack_mm"] for k in segs),
                           tension=any(seg[k]["tension"] for k in segs), loose=any(seg[k]["loose"] for k in segs))
        rows.append(dict(z_arm=z, reach=r, elbow=th, pan=pan, segments=seg, chains=crow, cad_clearance=clear))
        log(f"  cables z {z} r {r} th {th} pan {pan}: min slack {min(v['min_slack_mm'] for v in crow.values())} "
            f"clear {[(k, v['min_mm'], v['hits']) for k, v in clear.items()]}")
    ok = all(not v["tension"] and not v["loose"] for rr in rows for v in rr["chains"].values())
    no_hits = all(not v["hits"] for rr in rows for v in rr["cad_clearance"].values())
    D["cables"] = dict(rows=rows, n_combos=len(rows), no_tension_no_loose=ok, no_cad_hits=no_hits,
                       servo_stop_pan_135=[_pan_loop(-135.0), _pan_loop(135.0)],
                       static=dict(head_4core="does not cross the pan joint (servo body fixed)",
                                   estop_J6_head_usb_static_run="static in the mast spine channel (foot -> top)",
                                   nut_switch_lead="rides on the carriage with J5's carriage end (no relative motion)",
                                   elbow_servo_lead="servo on the stationary side of the elbow: never crosses it",
                                   elbow_stowed_switch_leads="on the yoke plate outside the striker circle: never swept",
                                   lift_motor_home="fixed at the mast foot", battery_lead="moves only when the battery is removed (J1 unplugged first)",
                                   drawer="no cable attached to or under the drawer (base report)"))
    save_data(D, STAGE)


def stage_export(D):
    for pk in POSES:
        a = full_assembly(pk)
        p = os.path.join(OUT, f"AutoCart_{EE}_{pk}.step")
        a.save(p)
        log("STEP", p, round(os.path.getsize(p) / 1e6, 1), "MB")
        D.setdefault("step", {})[pk] = round(os.path.getsize(p) / 1e6, 1)
    save_data(D, STAGE)


def stage_render(D):
    for pk in POSES:
        render_views(full_assembly(pk, for_render=True), os.path.join(OUT, f"AutoCart_{EE}_{pk}"))
        log("rendered", pk)


def stage_web(D):
    D["web"] = web_export(); save_data(D, STAGE)


def stage_report(D):
    import report_md
    report_md.write(D, REPORTS, EDITS)
    log("report written")


# ------------------------------------------------------------------ v4 report
EDITS_V4 = [
    ("assembly.py", "rewritten for base H2 / mast 3d / arm REV5.1 / head 3.3: elbow_deg in every arm pose (arm.clamp_pose + reach cap 209 at elbow < 90), "
     "TCP = (260 + r + 130 cos e, -110 - 130 sin e, z_arm - 45) from arm.tcp_at (was 260 + r, z_arm)"),
    ("assembly.py", "joint ranges from the joint files, not spec.py: lift hard 290 / 971.6, soft 300 / 960 (spec 290/985, 300/975); pan soft +-117, "
     "external stop +-120 (spec and the task text say +-130: the head rev3.3 stop is at 120); reach 0..339 soft, 209 cap at elbow < 90"),
    ("assembly.py", "stability on the base H2 contacts: pentagon (wheels, front catch caster, two rear corner casters) + 4-point stance; skids and the rear "
     "centre caster deleted; new 4 kg basket and drawer-open (126 mm) cases"),
    ("assembly.py", "integration poses: STOW z 350 / elbow 180 (arm CR), HIGH_REACH z 945 / reach 209 / elbow 0 (spec z 880, reach 330 puts the elbow yoke "
     "INTO the 850 board: the high-board window is z_arm 938.5..960), new ELBOW_DROP z 450 / reach 60 / elbow 180"),
    ("assembly.py", "arm belt_force schema changed (tcp_push_at_cap_N gone): arm cap = spec SAFETY_INTERLOCKS arm_stall_N 6 N; arm sensors vl53l5cx -> wrist_camera"),
    ("URDF", "forearm_link + elbow_joint (axis -z at the arm_link origin = elbow axis, 0..pi), gripper_tcp / fingers / wrist_camera_link on the forearm; "
     "cliff_tof, gripper_tof and thermal frames removed; pan +-2.042; lift 0.300..0.960; arm effort 6 N; casters RR/RL"),
    ("MJCF", "native elbow_joint + elbow_act (+-0.90 N*m); CR-ACT2 applied: wheel 1.75 N*m (ILIM 2.99 A), pan 0.90 N*m, grip 16 N, arm frictionloss 2.6 N; "
     "rear corner caster bodies, no skids; sites gripper_tcp / grasp_centre / wrist_camera on forearm_link; wrist_camera camera"),
    ("web", "rig.json groups forearm (elbow), elbow_loop, drawer, caster_RR/RL; gripper_driven parented to the forearm"),
]

CRS_V4 = [
    ("HIGH", "arm (arm.py stage_bracket)", "The stage bracket extends to y -65 on the carriage face x -125 (frozen interface face: y -140..-80). The mast "
     "pwr rolling loop (outer face x -125.5, y -79..-67) passes it at 0.5 mm, and its bend rolls past the bracket at half lift speed whenever z_arm < ~430. "
     "Trim the bracket to y <= -85 on its -X face (bolts are at y -130 / -90, so nothing structural is lost) -> >= 3 mm. No mast change."),
    ("HIGH", "spec.py", "POSE_STOW z_arm 350 + elbow_deg 180; POSE_HIGH_REACH z_arm 945, reach 209, elbow_deg 0; add ELBOW_SWING_MIN_Z_ARM 420 (verified: "
     "largest item clears everything at every angle / reach from 420 up; it hits the bin at <= 350); Z_STOP_HI 971.6, Z_ARM_MAX 960; PAN_RANGE_DEG (-117, 117); "
     "TCP formula with the elbow; HIGH-BOARD window z_arm 938.5..960 (grasp 48..65 mm over the board); TERRAIN battery-cradle exception 18 mm (base CR-H2-4)."),
    ("HIGH", "sw (autocart_description xacro + sw/constants.yaml)", "The default xacro puts the elbow axis 0.130 m BEHIND arm_link with tcp_drop 0.06: CAD has "
     "the elbow axis AT arm_link (x 260 + reach) and the TCP 0.130 out / 0.045 down. Use the generated autocart.urdf (urdf_source:=cad) or copy its "
     "elbow/forearm/wrist-camera numbers; tcp_drop 0.045; pan_limit 2.042; drop gripper_tof / cliff_tof; arm_max 0.339 with the 0.209 cap below pi/2."),
    ("MED", "sim owner (harness)", "reach_high/low_shelf assume REV4 geometry (TCP at z_arm, no elbow, reach to 0.339): they drive the yoke into the shelf "
     "board. Teach them the elbow (TCP -0.045, cap 0.209, high-board window) and use the 50 mm/s arm speed / 6 N cap (motors.json still has the "
     "100 mm/s / 8 N arm and 1.47 N*m servos). Add an elbow-stowed travel mode (cad/out/integration_validation/v4/mjcf_variants.py is the stop-gap)."),
    ("MED", "sim owner", "Measure / set the SER0044 unpowered back-drive torque as elbow frictionloss: with zero friction the limp elbow drifted 93 deg in 10 s "
     "after a power cut (a model artefact; the real gear train holds it, but the twin should show that)."),
    ("MED", "operators / mission", "Drawer must be closed before the arm moves: drawer open + 4 kg + HIGH_REACH gives a {DRAWER_PUSH} N tip push (< 15 N target; {DRAWER_SF} x the 6 N arm cap)."),
    ("LOW", "firmware / mission", "Lowest lift height with the elbow stowed and the arm out: at the hard bottom stop 290 the elbow stop bolt is 2.5 mm over the bin "
     "rim (reach 100); the soft min 300 gives 12.5 mm and STOW 350 > 40 mm. Keep the soft minimum at 300."),
]


def _fmt(v, n=1):
    return "-" if v is None else (f"{v:.{n}f}" if isinstance(v, float) else str(v))


def stage_report4(D):
    V = os.path.join(OUT, "integration_validation", "v4")
    mech = json.load(open(os.path.join(V, "mech_sim.json")))
    suite = json.load(open(os.path.join(V, "suite_summary.json")))
    val = json.load(open(os.path.join(V, "mjcf_validation.json")))
    L = []
    A = L.append
    A("# AutoCart integration report v4 (elbow, wrist cam, corner casters, drawer basket)")
    A("")
    A("Generated by `cad/src/assembly.py` (stages checks / sweep / pan / cables / web / robot / render / report4) from the current subsystem CAD: base rev H2, "
      "mast rev3d, arm REV5.1 (180 deg elbow, 130 mm forearm, wrist webcam), head rev3.3. Mechanisms simulated in MuJoCo 3.3.7 on gpu-4090. "
      "Raw data: `cad/out/integration_data/*.json`, `cad/out/integration_validation/v4/`. Previous: `integration_report_final.md` (rev3).")
    A("")
    sw = D["sweep"]; cb = D["cables"]
    hits_all = {pk: [h for h in D[pk]["interferences"] if not h[3]] for pk in POSES}
    A("## Verdict")
    A("")
    A(f"- **Interference: none.** 0 real clashes at stow / default / high reach / elbow drop; {sw['n_poses']} lift x reach x elbow poses swept "
      f"(lift {Z_HARD[0]:.0f}..{Z_HARD[1]}, reach 0..339, elbow 0..180 in 15 deg steps) with the largest demo item (80 x 80 x 150, off-centre, hanging): "
      f"the robot never hits itself; the item hits only the bin at z_arm <= 350 with the elbow >= 135 deg. **Every angle and reach is clear from z_arm "
      f"{sw['min_swing_z_clear']:.0f}** = the elbow swing rule (ELBOW_SWING_MIN_Z 420) is confirmed. Pan +-120 clears everything by >= 37.6 mm.")
    A("- **Cables: no tension, no loose loop** at all 16 extreme combinations (lift 290/971.6 x reach -3/342 x elbow 0/180 x pan +-120, plus the servo's own +-135 "
      "for the pan loop). One near-contact to fix: the mast pwr loop passes the arm stage bracket at 0.5 mm (CR 1, a 2-cut trim of the bracket).")
    hr = D["high_reach"]
    A(f"- **Stability:** high reach + 0.5 kg tips only at {hr['stab_pay']['min_push']['push_N_at_tcp_h']} N at the TCP (target >= 15 N; rev3 was 11.1 N) thanks to the "
      f"rear corner casters; with 4 kg in the basket {hr['stab_pay_basket4']['min_push']['push_N_at_tcp_h']} N. Drawer open + 4 kg: {hr['stab_basket4_drawer_open']['min_push']['push_N_at_tcp_h']} N "
      "(below target: keep the drawer closed while the arm moves, CR 6).")
    A("- **Every mechanism moves with margin in simulation** (table below). Elbow flip with 0.5 kg: SF 3.8-4.0 dynamic on the hot SER0044; lift SF 3.4; "
      "pan SF 2.4; drive 3.6 flat / 4.4 on a 1:12 ramp; elevator gap + 10 mm step on mu 0.5 passes straight and at +-15 deg. Below 2 only where "
      "a waiver already exists and is unchanged: arm drag (sim 1.4, physical 2.0, W-A1) and the drive's crawl torque on sills (1.0-1.4, terrain waiver).")
    A("- Reach: TCP x 599 at elbow 0 (requirement 560, +39 mm), drop points x 130..469 at elbow 180 (bin x 85..325). Lidar 310.5 deg clear. Ground clearance "
      "30 mm everywhere except the slide-out battery cradle (18 mm, base exception CR-H2-4, sim-checked).")
    A("")
    A("## 1. Interference")
    A("")
    A("| pose | joint values | real clashes | intended contacts | shelf |")
    A("|---|---|---|---|---|")
    for pk, p in POSES.items():
        A(f"| {pk} | z {p['z_arm']:.0f}, reach {reach_used(p):.0f}, elbow {elbow_used(p):.0f}, grip {p['grip_open']} | {len(hits_all[pk])} | "
          f"{len([h for h in D[pk]['interferences'] if h[3]])} (head M5s in the mast bores) | {len([h for h in D[pk]['shelf_interferences'] if not h[3]])} |")
    A("")
    A("**Lift x reach x elbow sweep with the demo item** (`sweep.json`): rows with any contact (all are item vs bin):")
    A("")
    A("| z_arm | elbow deg | reach | contact |")
    A("|---|---|---|---|")
    for z, th, r, hh in sw["bad_summary"]:
        A(f"| {z:.0f} | {th:.0f} | {r:.0f} | {', '.join(h[0].split('/')[-1] + ' x ' + h[1].split('/')[-1] for h in hh)} |")
    A("")
    A(f"z_arm values with every angle / reach clear: {', '.join(f'{z:g}' for z in sw['z_all_clear'])}. Mast moving parts vs base / head: no clash at any of the 10 heights. "
      "Nothing of the turning group or the item comes within 20 mm of the mast, head or base at z_arm >= 420.")
    A("")
    A("Arm (no item) over the bin at the low end: " + "; ".join(f"z {r['z_arm']:.0f} reach {r['reach']:.0f}: {_fmt(r['min_mm'])} mm"
                                                     + (f" ({r['pair'][0].split('/')[-1]})" if r['pair'][0] else " (> 40)") for r in D["stow_clearance"]) + ".")
    A("")
    A("Head pan (moving parts vs everything, at the hard top with elbow 0 / 180, high reach, stow): no clash at -120 / -117 / -90 / 0 / 90 / 117 / 120; min "
      f"clearance {min(r['min_clear'][0] for v in D['pan_sweep'].values() for r in v if r['min_clear'])} mm (yaw striker to the mast).")
    A("")
    A("## 2. Stability (CAD masses, CG at each pose; pentagon of base H2; push = horizontal force at TCP height that tips)")
    A("")
    A("| pose | case | mass kg | CG mm | weakest edge | margin mm | min push N | decel to rock fwd m/s2 |")
    A("|---|---|---|---|---|---|---|---|")
    for pk in POSES:
        for tag, lab in (("nopay", "empty"), ("pay", "+0.5 kg TCP"), ("pay_basket4", "+0.5 kg + 4 kg basket"), ("basket4_drawer_open", "4 kg, drawer open")):
            m = D[pk][f"mass_{tag}"]; st = D[pk][f"stab_{tag}"]; fr = D[pk][f"fwd_rock_{tag}"]
            A(f"| {pk} | {lab} | {m['M']} | {m['cg']} | {st['critical']['edge']} | {st['critical']['margin_mm']} | {st['min_push']['push_N_at_tcp_h']} | {fr['decel_to_rock_m_s2']} |")
    A("")
    lo = min((D[pk][f"fwd_rock_{t}"]["decel_to_rock_m_s2"], pk, t) for pk in POSES for t in ("nopay", "pay", "pay_basket4", "basket4", "basket4_drawer_open"))
    A(f"All forward-rock decelerations exceed the 0.4 m/s2 Nav2 cap (lowest {lo[0]} at {lo[1]}, {lo[2]}). The static stance is 4 points (wheels + rear corner "
      "casters); the front caster only catches after a 3.9 deg rock.")
    A("")
    A("## 3. Cable length at every joint extreme")
    A("")
    A("Each moving cable crosses its joints only through constant-length loops, so the needed length never changes; the table gives the loop's installed length "
      "vs the straight anchor-to-anchor distance (tension if installed < straight), the loop shape check, and the CAD distance from each cable solid to every "
      "part of the other modules at that combination.")
    A("")
    A("| lift | reach | elbow | pan | lift loops sig / pwr slack mm | reach loop slack mm (far edge x / cap 380) | elbow loop chord / 140, min R | pan loop slack | min CAD gap to other modules mm | verdict |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    for r in cb["rows"]:
        sg = r["segments"]; cc = r["cad_clearance"]
        gaps = [v["min_mm"] for v in cc.values() if v["min_mm"] is not None]
        worst = min(cc.items(), key=lambda kv: 1e9 if kv[1]["min_mm"] is None else kv[1]["min_mm"])
        ok = not any(v["tension"] or v["loose"] for v in r["chains"].values()) and not any(v["hits"] for v in cc.values())
        A(f"| {r['z_arm']:g} | {r['reach']:g} | {r['elbow']:g} | {r['pan']:g} | {sg['lift_sig']['slack_mm']} / {sg['lift_pwr']['slack_mm']} | "
          f"{sg['reach']['slack_mm']} ({sg['reach']['far_edge_x']}) | {sg['elbow']['taut_mm']} / 140, R {sg['elbow']['min_bend_R_mm']} | {sg['pan']['slack_mm']} | "
          f"{_fmt(min(gaps)) if gaps else '> 25'} ({worst[0].split('/')[-1]} - {(worst[1]['nearest'] or '').split('/')[-1]}) | {'OK' if ok else 'CHECK'} |")
    A("")
    A("Cables per chain: J5 ribbon (lift sig loop + reach loop); wrist USB (lift sig loop + reach loop + elbow arch, bend >= 15 mm everywhere: min R "
      f"{min(r['segments']['elbow']['min_bend_R_mm'] for r in cb['rows'])} mm); J14 + J12 (lift pwr loop); gripper servo 4-way (elbow arch); C270 USB (pan "
      f"loop; at the servo's own +-135 still {cb['servo_stop_pan_135'][0]['slack_mm']} / {cb['servo_stop_pan_135'][1]['slack_mm']} mm slack). Static: "
      + "; ".join(f"{k.replace('_', ' ')}: {v}" for k, v in cb["static"].items()) + ".")
    A("")
    A("Snag / pinch: the only cable within 3 mm of another module is the mast pwr loop vs the arm stage bracket (0.5 mm, rolling past it below z_arm ~430) -> CR 1. "
      "The arm and elbow loops stay > 25 mm from mast / head / base at every combination; within-module gaps are in the arm (elbow loop >= 1.6 mm, rolling "
      "loop) and mast (loops vs screw 72 mm) reports.")
    A("")
    A("## 4. Mechanisms in simulation (MuJoCo 3.3.7, generated MJCF)")
    A("")
    A(f"MJCF validation: loads ({val['nbody']} bodies, {val['nu']} actuators), stands still on a plane and in the store world at stow / default / high reach "
      "(+0.5 kg) / elbow drop (+0.5 kg) / unpowered; contacts = 2 wheels + 2 rear corner casters; TCP sites match CAD to 0.1 mm. URDF: `check_urdf` OK, "
      "FK of gripper_tcp / wrist_camera_link matches arm.tcp_at exactly.")
    A("")
    A("SF = derated capability / simulated peak demand (capabilities from plan/actuators.md: SER0044 hot 0.77 N*m, lift 107 N at 0.6 A / 12 mm/s, arm 5.8 N at "
      "50 mm/s, wheel ILIM 1.75 N*m). `mech_sim.py`: DEMAND runs open the force limits (logs what is needed), CAPPED runs keep the real limits (must still track).")
    A("")
    A("| run | elbow SF | lift SF | arm SF | pan SF | wheel SF | tracking | item | result |")
    A("|---|---|---|---|---|---|---|---|---|")
    for r in mech:
        sf = r["sf"]
        res = []
        if "reached" in r: res.append("reached" if r["reached"] else "NOT reached")
        if "elbow_reached_deg" in r: res.append(f"elbow at {r['elbow_reached_deg']} deg")
        if "lift_drift_mm" in r: res.append(f"lift drift {r['lift_drift_mm']} mm")
        res.append(f"tilt max {r['tilt_max_deg']} deg")
        it = "-" if r["item_slip_mm"] is None else (f"held (seat shift {r['item_slip_mm']} mm)" if not r["item_dropped"] else "DROPPED")
        f = lambda k: "-" if sf.get(k) is None or sf.get(k) > 50 else f"{sf[k]}"
        A(f"| {r['name']} | {f('elbow')} | {f('lift')} | {f('arm')} | {f('pan')} | {f('wheel')} | elbow {r['track_err']['elbow']} deg, arm {r['track_err']['arm']} mm | {it} | {', '.join(res)} |")
    A("")
    A("Reading the table:")
    A("- Elbow: 0.15-0.20 N*m to flip 0.35-0.5 kg at 150 deg/s, 10 rad/s2 anywhere from z 420 to the top with the arm out -> SF 3.8-5.1 (>= 3 static, >= 2 dynamic). "
      "With the real 0.90 N*m limit the flip completes to 180 deg. The item seats ~11.5 mm toward the fingertips on the first flip and then stays (same for 0.35 / 0.5 kg, "
      "mu 0.40 / 0.64: geometry of the box fingers, not friction); never dropped.")
    A("- Lift 3.4 dynamic over the full stroke with 0.5 kg; sill / elevator shocks reach 2.2-2.8 on the screw "
      + ("which self-locks (no lost motion)." if mast.LIFT_SELF_LOCKING else
         "(TR8x2-era run; the %s is held by the powered stepper - the TMC standstill current reduction must be OFF on the lift driver, sim/reports/lift_tr8x8.md s4)." % mast.LIFT_SCREW_NAME))
    A("- Arm: 1.4-1.5 in the sim (drag 2.6 N + accel + the position-loop transient); the physical need is 2.6 + 0.24 = 2.84 N -> SF 2.0. Waiver W-A1 "
      "(plan/actuators.md) stands: lost steps are re-zeroed on every retract; the BT-2b drag gate is 3.5 N.")
    A("- Pan 2.4 at the contract defaults (90 deg/s, 3 rad/s2).")
    A("- Drive: 3.6 flat, 4.4 on a 1:12 ramp. 13 mm sill / 6 mm lip / elevator: reached every time; at ILIM up to 0.21 s (crawl SF 1.0-1.4: the existing terrain "
      "waiver, crossings rely on 0.20-0.30 m/s). **Elevator on mu 0.5: straight, +15 and -15 deg all pass at 0.25 m/s, and +15 deg at 0.30** (the top terrain priority).")
    A(("- E-stop at the top with 0.5 kg: lift drift 0.0 mm (screw self-lock). " if mast.LIFT_SELF_LOCKING else
       "- E-stop at the top: the %s back-drives; free fall is prevented by the coil-short brake (creep 1.3-1.7 mm/s at mu 0.10, sim/reports/lift_tr8x8.md; the lift re-homes after every e-stop). " % mast.LIFT_SCREW_NAME)
      + "The limp elbow drifts in the model only (no gear friction modelled, CR 5).")
    A("")
    A("**Scenario harness** (`sim/harness/run.py`, 30 scenarios, on two variants of the generated MJCF because the harness does not command the elbow: TRAVEL = "
      "elbow stowed for drive / terrain / e-stop / people; SHELF = elbow 0 + 0.209 cap for turn / push / crash):")
    A("")
    tr = {x["name"]: x for x in suite["travel"]["results"]}
    shv = {x["name"]: x for x in suite["shelf"]["results"]}
    A("| scenario | variant | result | dyn margin mm | note |")
    A("|---|---|---|---|---|")
    notes = {"threshold_13mm": "goal reached; one wheel off the floor 0.33 s (limit 0.30) - same as rev3 (0.31); the fast variant passes",
             "threshold_13mm_yaw15": "goal reached; wheel airborne 0.56 s + corridor-wall contact (rev3: same)",
             "estop_locked_raised": "worst-case locked-gearbox stop with the lift raised: -9 mm (rev3 -20 mm); the real relay coasts (estop_power_cut_raised passes)",
             "people_aisle_blind": "expected fail (lidar-only, no detector)", "elevator_enter_yaw15": "pass (rev3 pass)",
             "threshold_13mm_yaw30": "outside the <= 15 deg approach rule (rev3 fail)", "lip_6mm_yaw30": "outside the <= 15 deg rule",
             "elevator_enter_yaw30": "outside the <= 15 deg rule", "shelf_push": "rock 18.7 N vs harness cap 8 N (real cap 6 N -> SF 3.1)",
             "shelf_push_worst": "diagonal push: rock 12.0 N (rev3 7.5) vs 6 N real cap -> SF 2.0",
             "reach_high_shelf": "harness still REV4 geometry (CR 4) - covered by the CAD sweep + mech_sim",
             "reach_low_shelf": "harness still REV4 geometry (CR 4)"}
    travel_set = {"settle_idle", "drive_estop_stowed", "drive_estop_raised", "estop_power_cut_raised", "estop_locked_raised", "estop_locked_stowed",
                  "threshold_13mm", "lip_6mm", "elevator_enter", "threshold_13mm_fast", "lip_6mm_fast", "elevator_enter_fast", "threshold_13mm_yaw15",
                  "threshold_13mm_yaw30", "lip_6mm_yaw15", "lip_6mm_yaw30", "elevator_enter_yaw15", "elevator_enter_yaw30", "elevator_exit",
                  "people_aisle_lidar_stop", "people_aisle_blind"}
    for x in suite["travel"]["results"]:
        n = x["name"]
        v, src = ("travel", tr) if n in travel_set else ("shelf", shv)
        y = src[n]
        A(f"| {n} | {v} | {y['tier']}{' (expected)' if y['expect_fail'] else ''} | {1000 * y['min_dynamic_margin_m']:.0f} | {notes.get(n, '')} |")
    A("")
    A("Against rev3 (same harness): static tip margin 88 -> 149 mm (corner casters), threshold_13mm_fast now passes, push resistance up, no new failure.")
    A("")
    A("## 5. Reach, clearance, lidar")
    A("")
    rc = D["reach"]
    A(f"- TCP x {rc['tcp_x_range'][0]:.0f}..{rc['tcp_x_range'][1]:.0f} at elbow 0 (z_arm - 45), grasp centre to x {rc['grasp_centre_x_max']:.0f} = "
      f"{rc['depth_behind_face_max']:.0f} mm behind the shelf face (need 50-150). Elbow 180: TCP x {rc['elbow180_tcp_x_range'][0]:.0f}..{rc['elbow180_tcp_x_range'][1]:.0f}.")
    A("- Shelf windows (arm parts past the face, 5 mm margin): " + "; ".join(f"board {w['board_top']:.0f}: z_arm {w['z_arm_min']}..{w['z_arm_max']}" for w in rc["shelf_windows"])
      + ". The high board is reachable only in a 21.5 mm lift window (grasp 48-65 mm above the board) - fine for the demo items, tell the mission (CR 2).")
    A("- Ground clearance >= 30 mm for every part except the battery cradle / strap / battery (18 / 19.5 / 21 mm): the accepted base H2 exception.")
    A(f"- Lidar: {D['stow']['lidar']['clear']} deg clear at every pose (blocked {D['stow']['lidar']['merged']}): the elbow and drawer add nothing.")
    A("")
    A("## 6. Outputs regenerated")
    A("")
    A(f"- `cad/out/web/` ({D['web']['total_mb']} MB, {D['web']['parts']} parts, groups {', '.join(D['web']['groups'])}) + `rig.json` (elbow, drawer, caster joints).")
    A(f"- `sw/ws/src/autocart_description/urdf/autocart.urdf` + `meshes/visual/` and `sim/model/autocart.xml` + `meshes/` (total {D['robot']['total']} kg; "
      f"link masses {D['robot']['link_mass']}).")
    A("- Renders `cad/out/AutoCart_{stow,default,high_reach,elbow_drop}_{iso,front,right,top,rear_iso}.png` (elbow_drop carries the demo item over the bin).")
    A("- Sim evidence: `cad/out/integration_validation/v4/` (mech_sim.py + json, mjcf_variants.py, validate_v4.py, suite logs + summary).")
    A("")
    A("## 7. Integration edits (this stream)")
    A("")
    for f, t in EDITS_V4:
        A(f"- `{f}`: {t}")
    A("")
    A("## 8. Change requests")
    A("")
    A("| # | priority | owner | request |")
    A("|---|---|---|---|")
    dp = D["high_reach"]["stab_basket4_drawer_open"]["min_push"]["push_N_at_tcp_h"]
    for i, (pr, ow, t) in enumerate(CRS_V4, 1):
        t = t.replace("{DRAWER_PUSH}", f"{dp}").replace("{DRAWER_SF}", f"{dp / ARM_TCP_CAP_N:.1f}")
        A(f"| {i} | {pr} | {ow} | {t} |")
    A("")
    open(os.path.join(OUT, "integration_report_v4.md"), "w").write("\n".join(L) + "\n")
    log("report v4 written")


# ------------------------------------------------------------------ v5 report (both modules)
def _load_dir(ee):
    d = os.path.join(OUT, "integration_data", f"v5_{ee}")
    D = {}
    for f in sorted(glob.glob(os.path.join(d, "*.json"))):
        for k, v in json.load(open(f)).items():
            if isinstance(v, dict) and isinstance(D.get(k), dict):
                D[k].update(v)
            else:
                D[k] = v
    return D


def _mm(v, n=1):
    return "-" if v is None else f"{v:.{n}f}"


def _cl(x):
    """[d, link, part(, seg)] -> text"""
    if not x:
        return "> 40 mm"
    if isinstance(x, str):
        return x
    s = f"{x[0]:.1f} ({x[1]} - {str(x[2]).replace('stage/', '').replace('shelf/', 'shelf ')})"
    return s + (f" in {x[3].split()[0]}" if len(x) > 3 and x[3] else "")


EDITS_V5 = [
    ("assembly.py", "ONE module switch: spec.END_EFFECTOR (default 'so100'), per run `--ee=so100|elbow` or AUTOCART_EE; every stage dispatches on it and "
     "writes out/integration_data/v5_<ee>/; renders AutoCart_<ee>_<pose>_*.png, STEP AutoCart_<ee>_<pose>.step, web out/web_so100 (so100) / out/web (elbow)"),
    ("assembly.py", "shared parts fitted for BOTH modules: the REV5.1 carrier is replaced by arm_so100.p_carrier_u (universal carrier = REV5.1 + deck boss, "
     "+8.4 g) and the two bin funnel clips are added (base-fixed; intended contact with the bin rim). The elbow module's interference sweep, cables, "
     "stability, URDF/MJCF and web are regenerated with them (CAD-5)"),
    ("assembly.py", "SO-100 module = arm_so100.py rev 2 parts (stage, deck, rest + SO100_STOWED lever, adapter, P-clips, 5 mm nose, loop anchor, 330 mm service "
     "loop) + the vendor SO-100 link meshes posed by so100_kin; SO-100 poses from spec.SO100_POSES (stow / pick_low / pick_high / place_basket)"),
    ("assembly.py", "SO-100 links are mesh shells (no volume): their clearance is measured from the vendor STL vertices to the tessellated CAD (VTK implicit "
     "distance, robot_b real-mesh method) against base / mast / head / stage + the CAD shelf (docking shift) + funnel clips; held item = paths_b can"),
    ("assembly.py", "SO-100 sweep = lift x reach x arm-configuration grid (stow, pre-grasp per depth, pick, place) + the 30 verified B_final chains "
     "regenerated (paths_b.pick_chain) and re-checked sample by sample on the integrated CAD (the chains themselves use box models)"),
    ("assembly.py", "SO-100 mass model: arm_so100.part_mass per part + vendor link masses (base 0.15 kg, 30 g leads) at the pose; cases: module payload "
     "0.25 kg, x1.2 SO-100 mass, SIM1 0.35 kg, + 4 kg basket, drawer open"),
    ("URDF", "autocart_so100.urdf generated from the CAD (was patched from autocart.urdf by sw/tools/gen_constants.py): CAD visuals of the SO-100 module "
     "(meshes/visual_so100/), arm_link inertia incl. carrier_u + deck + rest + adapter, vendor SO-100 subtree, contract names (CONTRACT.md s10)"),
    ("MJCF", "sim/model/autocart_so100.xml (meshes_so100/): 6 SO-100 hinge joints (vendor ranges); STS3215 12 V servo = PD on the error (position "
     "actuator kp 40 + velocity actuator kd 1.0 fed with the setpoint velocity), joint actuatorfrcrange = stall 2.94 N*m x the shipped Torque_Limit % "
     "(pan 35, roll / gripper 50), armature 0.012 (ESTIMATE), custom so100_capability_Nm 2.29 / so100_stall_Nm; gripper_tcp / grasp_point sites; "
     "jointactuatorfrc sensors"),
    ("URDF/MJCF (elbow)", "regenerated with the universal carrier, the funnel clips and mast rev3f; names / joints unchanged"),
    ("cables", "mast rev3f umbilical names (J12 ARM-12V + J14 + J16 ARM-5V in the pwr loop, J5 + J17 USB in the sig loop); SO-100 service-loop chains"),
]


def stage_report5(D):
    S, E = _load_dir("so100"), _load_dir("elbow")
    S["_chain_statics"] = chain_statics(S)
    VD = os.path.join(OUT, "integration_validation", "v5")
    V = {}
    for f in ("mjcf_validation_v5_so100.json", "mjcf_validation_v5_elbow.json", "mjcf_validation_v5_chains.json", "mjcf_validation_v5_tip2.json",
              "mjcf_validation_v5_chains_slow.json"):
        p = os.path.join(VD, f)
        if os.path.exists(p):
            for k, v in json.load(open(p)).items():
                V.setdefault(k, v)
    if "so100" in V and V.get("so100_tip2"):
        V["so100"]["tip"] = V["so100"].get("tip", []) + V["so100_tip2"]
    L = []
    A = L.append
    A("# AutoCart integration report v5: two swappable end-effector modules (SO-100 default, elbow fallback)")
    A("")
    A("Generated by `cad/src/assembly.py` (stages checks / sweep / pan / cables / robot / web / render / export, run once per module with "
      "`--ee=so100` and `--ee=elbow`, then `report5`) from the current subsystem CAD: base rev H2, mast rev3f, arm stage REV5.1 with the universal "
      "carrier (`arm_so100.p_carrier_u`), head rev3.3, and either the SO-100 module (`arm_so100.py` rev 2, DEFAULT) or the REV5.1 elbow module "
      "(`arm.py`, FALLBACK, unchanged). MuJoCo " + str(V.get("mujoco_version", "?")) + " on gpu-4090. Raw data: `cad/out/integration_data/v5_so100/`, "
      "`v5_elbow/`, `cad/out/integration_validation/v5/`. Previous: `integration_report_v4.md` (elbow only).")
    A("")
    # ---------------- verdict
    so_sw, el_sw = S.get("sweep", {}), E.get("sweep", {})
    A("## Verdict")
    A("")
    for line in VERDICT(S, E, V):
        A("- " + line)
    A("")
    # ---------------- module switch
    A("## 0. One switch, two modules")
    A("")
    A("| | SO-100 module (DEFAULT) | elbow module (FALLBACK) |")
    A("|---|---|---|")
    A("| select | `spec.END_EFFECTOR = \"so100\"` (or `--ee=so100`) | `spec.END_EFFECTOR = \"elbow\"` (or `--ee=elbow`) |")
    A("| arm CAD | `cad/src/arm_so100.py` rev 2 + vendor SO-ARM100 meshes | `cad/src/arm.py` REV5.1 (not modified) |")
    A("| shared, fitted for both | stage (500 spine, belt, NEMA 17, end cap, home switch), **universal carrier**, module connector panel (J12S / J16 / J15 / J17), lift + mast umbilical, bin funnel clips | same |")
    A("| stage kit (swapped) | loop anchor + fixed P-clip, 5 mm nose, 330 mm free-hanging service loop | ribbon floors, IDC, rolling ribbon + USB loop, 15 mm nose |")
    A("| integration poses | stow (r 0, z 300), pick_low (r 339, z 300), pick_high (r 339, z 800), place_basket (r 50, z 300) | stow (z 350, elbow 180), default, high_reach (z 945, r 209), elbow_drop |")
    A("| payload checked | 0.25 kg item cap; 0.35 kg (SIM1) and x1.2 SO-100 mass cases | 0.5 kg sizing load (item cap 0.35 kg) |")
    A("| renders | `cad/out/AutoCart_so100_<pose>_{iso,front,right,top,rear_iso}.png` | `cad/out/AutoCart_elbow_<pose>_*.png` |")
    A("| web | `cad/out/web_so100/` (+ rig.json with the 6 SO-100 joints) | `cad/out/web/` (unchanged path) |")
    A("| URDF | `sw/ws/src/autocart_description/urdf/autocart_so100.urdf` (+ meshes/visual_so100, meshes/so100) | `urdf/autocart.urdf` (+ meshes/visual) |")
    A("| MJCF | `sim/model/autocart_so100.xml` (+ meshes_so100/) | `sim/model/autocart.xml` (+ meshes/) |")
    A("")
    REPORT_SO(S, V, A)
    REPORT_EL(E, V, A)
    REPORT_MJ(V, A)
    A("## 4. Outputs regenerated")
    A("")
    for ee, X in (("so100", S), ("elbow", E)):
        w = X.get("web", {}); r = X.get("robot", {})
        A(f"- **{ee}**: web {w.get('total_mb', '-')} MB, {w.get('parts', '-')} parts, groups {', '.join(w.get('groups', []))}; robot total "
          f"{r.get('total', '-')} kg (link masses {r.get('link_mass', {})}); STEP {X.get('step', {})}.")
    A("")
    A("## 5. Integration edits (this stream)")
    A("")
    for f, t in EDITS_V5:
        A(f"- `{f}`: {t}")
    A("")
    A("## 6. Change requests")
    A("")
    A("| # | priority | owner | request |")
    A("|---|---|---|---|")
    for i, (pr, ow, t) in enumerate(CRS_V5(S, E, V), 1):
        A(f"| {i} | {pr} | {ow} | {t} |")
    A("")
    open(os.path.join(OUT, "integration_report_v5.md"), "w").write("\n".join(L) + "\n")
    log("report v5 written")


CASE_TXT = {"nopay": "empty", "pay": "+ item cap at TCP", "pay_basket4": "+ item + 4 kg basket", "basket4": "4 kg basket", "basket4_drawer_open": "4 kg, drawer open",
            "pay_x1.2": "+ item, SO-100 x1.2", "sim1_0.35_x1.2": "0.35 kg, SO-100 x1.2 (SIM1)", "sim1_0.35_x1.2_basket4": "0.35 kg x1.2 + 4 kg basket"}


def _stab_table(X, poses, A, pay_txt):
    A("| pose | case | mass kg | CG mm | weakest edge | margin mm | min push at TCP N | decel to rock fwd m/s2 |")
    A("|---|---|---|---|---|---|---|---|")
    for pk in poses:
        P = X.get(pk, {})
        for tag in CASE_TXT:
            if f"mass_{tag}" not in P:
                continue
            m, st, fr = P[f"mass_{tag}"], P[f"stab_{tag}"], P[f"fwd_rock_{tag}"]
            A(f"| {pk} | {CASE_TXT[tag].replace('item cap', pay_txt)} | {m['M']} | {m['cg']} | {st['critical']['edge']} | {st['critical']['margin_mm']} | "
              f"{st['min_push']['push_N_at_tcp_h']} | {fr['decel_to_rock_m_s2']} |")
    A("")


def _min_push(X, poses, tags):
    v = [(X[pk][f"stab_{t}"]["min_push"]["push_N_at_tcp_h"], pk, t) for pk in poses for t in tags if f"stab_{t}" in X.get(pk, {})]
    return min(v) if v else (None, None, None)


def _tipmin(V, mod, tag_sub):
    for t in V.get(mod, {}).get("tip", []):
        if tag_sub in t["tag"]:
            return t["min_tip_N"], t["min_dir"]
    return None, None


def _tipsum(V, mod, tag_sub):
    """(min tip N, dir, first gross motion N (tip or 20 mm move), dir, 2-deg rock N, dir, tilt at 10 N)"""
    for t in V.get(mod, {}).get("tip", []):
        if tag_sub == t["tag"]:
            rows = t["rows"]
            fg = min((min([v for v in (r["tip_N"], r["slide_20mm_N"]) if v is not None] or [99.0]), r["dir_deg"]) for r in rows)
            r2 = min(((r["rock_2deg_N"], r["dir_deg"]) for r in rows if r["rock_2deg_N"] is not None), default=(None, None))
            return dict(tip=t["min_tip_N"], tip_dir=t["min_dir"], first=fg[0], first_dir=fg[1], rock2=r2[0], rock2_dir=r2[1], tilt10=t.get("max_tilt_at_10N_deg"))
    return None


TIP_TXT = ("Tip push at the TCP: horizontal force ramped 0 -> 60 N over 12 s in 8 directions (ROS frame: 0 = forward, 90 = left / toward the mast, "
           "270 = right / toward the shelf), wheels held by the firmware zero-speed hold (encoder PD, DRV8871 ILIM). Logged: force at 2 deg of base "
           "tilt (LOAD_REQ: <= 2 deg under 10 N), tilt at 10 N, TIP = tilt > 6 deg (past the 3.9 deg forward rock onto the front catch caster), and "
           "the force at which the base has moved 20 mm (yaw / slide: the robot gives way without tipping).")


def _tip_table(tips, A):
    A("| case | min tip N (dir) | first gross motion N (tip or 20 mm move) | 2 deg tilt at N (dir) | max tilt at 10 N deg | per direction 0/45/90/135/180/225/270/315: tip N, move N |")
    A("|---|---|---|---|---|---|")
    for t in tips:
        rows = t["rows"]
        fg = min((min([v for v in (r["tip_N"], r["slide_20mm_N"]) if v is not None] or [99.0]), r["dir_deg"]) for r in rows)
        r2 = min(((r["rock_2deg_N"], r["dir_deg"]) for r in rows if r["rock_2deg_N"] is not None), default=(None, None))
        per = "; ".join(f"{r['dir_deg']}: {_mm(r['tip_N'])}, {_mm(r['slide_20mm_N'])}" for r in rows)
        A(f"| {t['tag']} | {_mm(t['min_tip_N'])} ({t['min_dir']}) | {fg[0]:.1f} ({fg[1]}) | {_mm(r2[0])} ({r2[1]}) | {t.get('max_tilt_at_10N_deg')} | {per} |")
    A("")


def VERDICT(S, E, V):
    out = []
    sw = S.get("sweep", {})
    ch = sw.get("chains", [])
    hits = {pk: [h for h in S.get(pk, {}).get("interferences", []) if not h[3]] for pk in POSES_SO100}
    lk = {pk: S.get(pk, {}).get("so100_links", {}) for pk in POSES_SO100}
    lmin = min((x["robot"][0][0], pk) for pk, x in lk.items() if x.get("robot"))
    out.append(f"**SO-100 module (DEFAULT): integrates geometrically; two load findings (drop-path servo SF, M1 diagonal tip) need owner action "
               f"before the deck is printed (CRs 1-2).** {sum(len(v) for v in hits.values())} real CAD clashes at stow / pick_low / pick_high / "
               f"place_basket; SO-100 links (real vendor meshes) keep >= {lmin[0]:.1f} mm to every other part at the poses (the stow knuckle vs the "
               f"SO100_STOWED switch body, by design next to the rest pad). The **30 verified chains re-checked on the integrated CAD**: "
               f"{sw.get('chains_ok', '?')}/{sw.get('n_chains', '?')} pass (links >= {_mm((sw.get('chain_min_link') or [None])[0])} mm to the robot, "
               f">= {_mm((sw.get('chain_min_world') or [None])[0])} mm to the shelf / neighbour items / funnel clips, held item >= "
               f"{_mm((sw.get('chain_min_item') or [None])[0])} mm; arm top {_mm(sw.get('chain_arm_top'))} mm).")
    g = sw.get("grid", [])
    stow_ok = [r for r in g if r["config"] == "stow" and r["reach"] <= spec.SO100_STOW_R_MAX]
    out.append(f"SO-100 lift x reach x configuration grid ({len(g)} poses, lift 290..971.6): the stowed arm rides the whole lift range at r <= 150 with "
               f">= {min(r['min'][0] for r in stow_ok):.1f} mm; module solids vs base / mast / head: "
               f"{sum(len(r['hits']) for r in sw.get('solids', []))} clashes over {len(sw.get('solids', []))} lift x reach cases incl. both hard stops.")
    mp = _min_push(S, ("pick_high", "pick_low", "place_basket", "stow"), ("pay",))
    mq = _min_push(S, ("pick_high",), ("sim1_0.35_x1.2",))
    a = _tipsum(V, "so100", "M1 pick_high 0.35 kg") or {}
    b = _tipsum(V, "so100", "M1 pick_high 0.35 kg, SO-100 x1.2") or {}
    c = _tipsum(V, "so100", "pick_high 0.25 kg (item cap)") or {}
    e = _tipsum(V, "elbow", "elbow high_reach 0.5 kg") or {}
    out.append(f"**Stability, gate M1 (MuJoCo, high pick r 339 z 800, 8 push directions at the TCP): marginal.** Closed form {mq[0]} N (0.35 kg, x1.2; "
               f"{mp[0]} N at 0.25 kg). MuJoCo: the robot tips over (> 6 deg) at >= {_mm(a.get('tip'))} N with 0.35 kg (x1.0) and >= {_mm(c.get('tip'))} N "
               f"at the 0.25 kg item cap, but with the x1.2 SO-100 mass + 0.35 kg one diagonal ({b.get('tip_dir')} deg = forward + toward the shelf) "
               f"tips at **{_mm(b.get('tip'))} N < 15 N**; in every case the base first gives way (yaw / slide 20 mm) at {_mm(b.get('first'))}-"
               f"{_mm(a.get('first'))} N. The closed form ignores the 3.9 deg forward rock onto the 11 mm front catch caster, which moves the CG "
               f"toward that edge. The elbow module behaves the same (tip >= {_mm(e.get('tip'))} N, first motion {_mm(e.get('first'))} N at 0.5 kg).")
    out.append(f"**Both modules rock forward 2 deg at ~{_mm(b.get('rock2'))} N at the TCP** ({_mm(e.get('rock2'))} N elbow; {b.get('tilt10')} / "
               f"{e.get('tilt10')} deg at 10 N): a forward push lifts the rear casters onto the front catch caster (base H2 geometry, not the module). "
               f"LOAD_REQ 'tilt <= 2 deg under 10 N' holds in the other 7 directions only; the firmware tilt guard (2 deg) is what stops it (CR).")
    holds = V.get("so100", {}).get("holds", [])
    hp = [h for h in holds if h["payload"] == 0.25 and h["so_scale"] == 1.2]
    if hp:
        w = min(hp, key=lambda h: h["sf_static_design"])
        ch = [c for c in (V.get("so100_chains") or []) if c["payload"] == 0.25]
        dyn = min((c["sf_dynamic_design"]["loaded"] for c in ch), default=None)
        dsp = min((c.get("sf_dynamic_speed_derated", {}).get("loaded", 99) for c in ch), default=None)
        pk = max((max(c["peak_Nm"]["loaded"].values()) for c in ch), default=None)
        sl = [c for c in (V.get("so100_chains_slow") or []) if c["payload"] == 0.25]
        dyn_s = min((c["sf_dynamic_design"]["loaded"] for c in sl), default=None)
        dsp_s = min((c.get("sf_dynamic_speed_derated", {}).get("loaded", 99) for c in sl), default=None)
        cs = S.get("_chain_statics", [])
        if cs:
            g1 = max(c["worst"]["0.25kg_x1.0_shoulder_lift"][0] for c in cs); g2 = max(c["worst"]["0.25kg_x1.2_shoulder_lift"][0] for c in cs)
            out.append(f"**SO-100 servo SF is NOT met on the drop path (new finding).** The grasp and the spec place pose pass (below), but the verified "
                       f"chain's outboard lowering L4-L6 (TCP 140 mm ahead of the pan axis and 150 mm outboard at y -260) needs {g1:.2f} N*m on "
                       f"shoulder_lift at 0.25 kg ({g2:.2f} with the x1.2 mass): **static SF {SO_CAP_NM / g1:.2f} / {SO_CAP_NM / g2:.2f} < 3**. The arm alone "
                       f"(x1.2) is ~0.78 N*m there, so no item cap fixes it: the drop geometry must change (CR 1).")
        out.append(f"SO-100 servos (MuJoCo, 12 V STS3215, design capability {SO_CAP_NM} N*m): static hold at 0.25 kg x1.2 mass, worst {w['worst_joint']} "
                   f"{abs(w['worst_Nm']):.2f} N*m at the spec {w['pose']} pose = static SF {w['sf_static_design']} (>= 3; grasp poses SF >= 4.2). Verified chains replayed with 0.25 kg "
                   f"({len(ch)} chains, speed / acceleration-limited): peak {_mm(pk, 2)} N*m = **dynamic SF {_mm(dyn, 2)}** on the design capability, "
                   f"{_mm(dsp, 2)} with the back-EMF speed derating (target >= 2): **marginal at full speed**. With the LOADED segments at half "
                   f"speed and a 0.6 s ramp: dynamic SF {_mm(dyn_s, 2)} / {_mm(dsp_s, 2)} derated (CR to the driver).")
    ce = S.get("cables", {})
    out.append(f"SO-100 cables: {ce.get('n_combos', '?')} extreme combinations (lift 290/971.6 x reach -3/342 x arm stow/pick/place x pan +-120): "
               f"{'no tension, no loose loop' if ce.get('no_tension_no_loose') else 'TENSION / LOOSE found'}; "
               f"{'no CAD hits' if ce.get('no_cad_hits') else 'CAD HITS'}; nearest {ce.get('nearest', ['-'])[0]} mm ({ce.get('nearest', ['', '', ''])[1]} - {ce.get('nearest', ['', '', ''])[2]}).")
    es = E.get("sweep", {})
    eh = {pk: [h for h in E.get(pk, {}).get("interferences", []) if not h[3]] for pk in POSES_ELBOW}
    out.append(f"**Elbow module (FALLBACK) still integrates on the shared parts** (universal carrier + funnel clips + mast rev3f): "
               f"{sum(len(v) for v in eh.values())} real clashes at its 4 poses; {es.get('n_poses', '?')} lift x reach x elbow poses swept with the 80x80x150 "
               f"item: z_arm with every angle / reach clear = {es.get('z_all_clear')}; min swing height {es.get('min_swing_z_clear')} (rule 420).")
    em = _min_push(E, ("high_reach",), ("pay",))
    et, _ = _tipmin(V, "elbow", "elbow high_reach 0.5 kg")
    out.append(f"Elbow stability: high reach + 0.5 kg tips at {em[0]} N closed form, {_mm(et)} N in MuJoCo (target 15 N). Cables: "
               f"{'no tension / no loose loop' if E.get('cables', {}).get('no_tension_no_loose') else 'ISSUE'} at all "
               f"{E.get('cables', {}).get('n_combos', '?')} extremes.")
    return out


def REPORT_SO(S, V, A):
    A("## 1. SO-100 module (DEFAULT)")
    A("")
    A("### 1.1 Interference at the module poses")
    A("")
    A("CAD solids: OCC boolean between subsystems (+ shelf). SO-100 links: vendor STL vertices (every vertex) to the tessellated CAD (VTK implicit "
      "distance; < 0 = penetration). `robot` = base / mast / head / stage + deck (patched robot_b, chain rest pad); `world` = CAD shelf, neighbour "
      "items, funnel clips.")
    A("")
    A("| pose | stage r / lift z | joints rad | TCP mm | real clashes | intended | SO-100 links vs robot | vs shelf / world | held item | arm top z |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    for pk, P in POSES_SO100.items():
        X = S.get(pk, {})
        lk = X.get("so100_links", {})
        real = [h[:2] for h in X.get("interferences", []) if not h[3]]
        inten = len([h for h in X.get("interferences", []) if h[3]])
        tc = X.get("mass_nopay", {}).get("tcp")
        it = _cl(lk.get("item", [None])[0]) if lk.get("item") else "-"
        A(f"| {pk} | {P['reach']:.0f} / {P['z_arm']:.0f} | {[round(v, 3) for v in P['so100_q'][:5]]} | {tc} | {len(real)} {real if real else ''} | {inten} | "
          f"{_cl(lk.get('robot', [None])[0])} | {_cl((lk.get('world') or [None])[0])} | {it} | {lk.get('arm_top_z', '-')} |")
    A("")
    sw = S.get("sweep", {})
    A("### 1.2 Lift x reach x arm-configuration grid (integrated CAD, real meshes)")
    A("")
    A("Lift GRID " + ", ".join(f"{z:g}" for z in GRID_Z) + ". Configurations: `stow` (the only one allowed to ride the stage at r <= 150 and through the lift; "
      "r 339 / 342 rows are information), `pregrasp_*` (IN3a target per shelf / depth, at r 150 = where the lift moves, and at r 339 / 342), `pick` "
      "(r 339 / 342), `place` (r 50).")
    A("")
    A("| configuration | reach | robot: min over all lift heights (link - part) | robot: other modules only (base / mast / head) | CAD shelf: min (z_arm) | arm top z max |")
    A("|---|---|---|---|---|---|")
    grp, om = {}, {}
    for r in sw.get("grid", []):
        grp.setdefault((r["config"], r["reach"]), []).append(r)
    for r in S.get("sweep_other_modules", []):
        om.setdefault((r["config"], r["reach"]), []).append(r)
    for (cf, rr), rows in sorted(grp.items(), key=lambda x: (x[0][0], x[0][1])):
        w = min(rows, key=lambda r: r["robot"][0][0])
        ws = [r for r in rows if r["world"]]
        wsm = min(ws, key=lambda r: r["world"][0][0]) if ws else None
        o = [r for r in om.get((cf, rr), []) if r["min"]]
        ow = min(o, key=lambda r: r["min"][0]) if o else None
        A(f"| {cf} | {rr:g} | {_cl(w['robot'][0])} | {(_cl(ow['min']) + ' at z ' + format(ow['z_arm'], 'g')) if ow else '> 30 mm at every lift height'} | "
          f"{(_cl(wsm['world'][0]) + ' (z ' + format(wsm['z_arm'], 'g') + ')') if wsm else '> 40 mm'} | {max(r['arm_top_z'] for r in rows)} |")
    A("")
    A("Negative shelf values at r 339 / 342 at lift heights other than the pick heights are the reason for the rule \"the lift moves only with the "
      "stage at r <= 150\" (spec SO100_LIFT_ONLY_AT_R_MAX, firmware FW2): with the stage out, the arm is inside the shelf bay and only the chain's "
      "pick height (board top - 50) is allowed. Every configuration at r <= 150 clears the shelf at every lift height.")
    A("")
    sb = [r for r in sw.get("solids", []) if r["hits"]]
    smin = min((r for r in sw.get("solids", []) if r["min_mm"] and not ("stage_bracket" in r["min_mm"][1] and "carriage_adapter" in r["min_mm"][2])),
               key=lambda r: r["min_mm"][0], default=None)
    A(f"Module solids (deck, rest, adapter, carrier, stage, loop, nose) vs base / mast / head at every lift height x reach (-3, 0, 50, 75, 150, 339, 342; "
      f"the stage bracket bolted to the carriage adapter is the only contact, 0.0 mm, by design): "
      f"{len(sb)} cases with a clash{(': ' + str([(r['z_arm'], r['reach'], r['hits']) for r in sb])) if sb else ''}; closest "
      f"{_cl(smin['min_mm']) if smin else 'the bolted interface (every other pair > 0)'}{(' at z ' + str(smin['z_arm']) + ' r ' + str(smin['reach'])) if smin else ''}.")
    A("")
    A("### 1.3 The 30 verified chains on the integrated CAD")
    A("")
    A("Regenerated with `paths_b.pick_chain` (box-model checks, the B_final method) and then every sample re-checked with the real meshes against the "
      "integrated CAD + the CAD shelf shifted by the docking error + the neighbour items + the funnel clips, and the held can (66 x 120) against all of it. "
      "Pass: links >= 5 mm, held item >= 10 mm (after it leaves the board), joints inside the vendor URDF range.")
    A("")
    A("| chain | chain (box) | samples | min link vs robot | min vs shelf / world | min held item | item vs own links | joints in range | arm top | result |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    for c in sw.get("chains", []):
        A(f"| {c['name']} | {'ok' if c['chain_ok'] else 'FAIL ' + str(c['chain_fail'])} | {c['n']} | {_cl(c['link'])} | {_cl(c['world'])} | {_cl(c['item'])} | "
          f"{c['item_own'][0] if c['item_own'] else '-'} | {'yes' if c['joint_range_ok'] else 'NO'} | {c['arm_top']} | {'PASS' if c['ok'] else '**FAIL**'} |")
    A("")
    A("### 1.3b Servo load along the verified chains (static, every sample)")
    A("")
    A("robot_b.joint_torques (vendor link masses + the item at the TCP) on every sample of the replayed chains (section 3). B_final's SF claims "
      "(static >= 3 within the item rule) are for the GRASP pose; along the chain the governing case is the drop path L4-L6 (TCP out at y -260, "
      "lowered to z 339, slid in to y -160) with the TCP 140 mm ahead of the pan axis (paths_b OFFSET_MIN) and 150 mm outboard.")
    A("")
    A(f"| chain | shoulder_lift max N*m: 0.25 kg x1.0 / x1.2, 0.35 kg x1.2 (where, TCP) | static SF at 0.25 kg x1.0 / x1.2 ({SO_CAP_NM} N*m) | elbow_flex max 0.25 x1.2 | shoulder_lift 0.25 kg x1.2 per loaded segment |")
    A("|---|---|---|---|---|")
    for c in S.get("_chain_statics", []):
        w = c["worst"]
        a, b, d, e = w["0.25kg_x1.0_shoulder_lift"], w["0.25kg_x1.2_shoulder_lift"], w["0.35kg_x1.2_shoulder_lift"], w["0.25kg_x1.2_elbow_flex"]
        A(f"| {c['name']} | {a[0]} / {b[0]} / {d[0]} ({b[1]}, {b[2]}) | {SO_CAP_NM / a[0]:.2f} / {SO_CAP_NM / b[0]:.2f} | {e[0]} ({e[1]}) | {c['by_seg']} |")
    A("")
    A("### 1.4 Stability (CAD masses at the pose; base H2 pentagon; push = horizontal force at TCP height that tips)")
    A("")
    _stab_table(S, POSES_SO100, A, "0.25 kg")
    A("### 1.5 Cable length at every joint extreme")
    A("")
    ce = S.get("cables", {})
    A("Moving cables cross the lift in the mast rev3f umbilical (constant-length rolling loops) and the reach in the free-hanging 330 mm service loop "
      "(catenary between the fixed P-clip on the loop anchor and the moving P-clip under the deck). Slack = installed - straight anchor distance.")
    A("")
    A("| lift | reach | SO-100 | pan | lift sig / pwr slack mm | service loop slack mm, lowest z, x span | pan slack | nearest CAD gap mm | SO-100 links vs loop / mast loops mm | verdict |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    for r in ce.get("rows", []):
        sg = r["segments"]; cc = r["cad_clearance"]
        nz = min(((v["min_mm"], k, v["nearest"]) for k, v in cc.items() if v["min_mm"] is not None and not k.startswith("so100_links")), default=(None, "", ""))
        ok = all(not v["tension"] and not v["loose"] for v in r["chains"].values()) and not any(v["hits"] for v in cc.values())
        A(f"| {r['z_arm']:g} | {r['reach']:g} | {r['so100']} | {r['pan']:g} | {sg['lift_sig']['slack_mm']} / {sg['lift_pwr']['slack_mm']} | "
          f"{sg['stage_loop']['slack_mm']}, {sg['stage_loop']['lowest_z']}, {sg['stage_loop']['x_span']} | {sg['pan']['slack_mm']} | "
          f"{_mm(nz[0])} ({str(nz[1]).split('/')[-1]} - {nz[2]}) | {cc['so100_links_vs_service_loop']['min_mm']} / {_mm(cc['so100_links_vs_mast_loops']['min_mm'])} | {'OK' if ok else '**CHECK**'} |")
    A("")
    if ce.get("rows"):
        A("Cables per chain: " + "; ".join(f"{k}: {'+'.join(v['segments'])}" for k, v in ce["rows"][0]["chains"].items()) + ". " + ce.get("so100_internal", ""))
        A("Static: " + "; ".join(f"{k}: {v}" for k, v in ce.get("static", {}).items()) + ".")
    A("")
    A("### 1.6 Head pan vs the SO-100 module")
    A("")
    A("| pose | pan deg | real clashes | min clearance head moving parts | SO-100 links vs head moving parts |")
    A("|---|---|---|---|---|")
    for pk, rows in S.get("pan_sweep", {}).items():
        for r in rows:
            A(f"| {pk} | {r['pan']:g} | {len([h for h in r['hits'] if not h[3]])} | {r['min_clear']} | {_cl(r['so100_links_min'])} |")
    A("")
    R = S.get("reach", {})
    A("### 1.7 Reach, headroom, clearance, lidar")
    A("")
    if R:
        A(f"- TCP at pick_low / pick_high {R['pick_low']['tcp']} / {R['pick_high']['tcp']} = {R['pick_low']['depth_behind_face']} mm behind the shelf face "
          f"(item rule: 50-150 mm, 0.25 kg up to 100 mm). Nose tip x {R['nose_tip_x']} = {R['nose_to_face_mm']:.0f} mm short of the face.")
        A(f"- Arm top at the high pick z {R['pick_high']['arm_top_z']} = **{R['headroom_above_high_board_mm']} mm above the high board** at the pose "
          f"(chains: up to {_mm(S.get('sweep', {}).get('chain_arm_top'))}); spec SO100_SHELF_HEADROOM_MM {spec.SO100_SHELF_HEADROOM_MM:.0f}.")
        A(f"- Stow: TCP {R['stow']['tcp']}, arm x {R['stow']['arm_x']}, y {R['stow']['arm_y']}, top z {R['stow']['arm_top_z']}.")
    for pk in POSES_SO100:
        X = S.get(pk, {})
        if "clearance" in X:
            A(f"- {pk}: parts below 30 mm ground clearance {[(v[1], v[0]) for v in X['clearance']['violations']]} (the accepted base H2 battery-cradle "
              f"exception, same as v4); lidar {X['lidar']['clear']} deg clear.")
    A("")


def REPORT_EL(E, V, A):
    A("## 2. Elbow module (FALLBACK) on the shared parts")
    A("")
    A("Same stages as v4, re-run with the universal carrier (REV5.1 carrier + deck boss) in place of the REV5.1 carrier, the bin funnel clips, and "
      "mast rev3f (C1 200 mm wheel pairs, one umbilical). arm.py REV5.1 is unchanged.")
    A("")
    A("| pose | joint values | real clashes | intended contacts | shelf |")
    A("|---|---|---|---|---|")
    for pk, P in POSES_ELBOW.items():
        X = E.get(pk, {})
        real = [h[:2] for h in X.get("interferences", []) if not h[3]]
        A(f"| {pk} | z {P['z_arm']:g}, reach {P['reach']:g}, elbow {P['elbow_deg']:g}, grip {P['grip_open']} | {len(real)} {real if real else ''} | "
          f"{len([h for h in X.get('interferences', []) if h[3]])} | {len(X.get('shelf_interferences', []))} |")
    A("")
    es = E.get("sweep", {})
    A(f"**Lift x reach x elbow sweep with the 80x80x150 item** ({es.get('n_poses', '?')} poses): rows with contact {es.get('n_bad', '?')}; z_arm with "
      f"every angle / reach clear {es.get('z_all_clear')}; min swing height {es.get('min_swing_z_clear')} (ELBOW_SWING_MIN_Z_ARM 420). Contacts "
      f"(z, elbow, reach, pairs): {es.get('bad_summary', [])[:40]}{' ...' if len(es.get('bad_summary', [])) > 40 else ''}.")
    w = es.get("worst_clear_above_swing_min")
    if w:
        A(f"Closest approach of the turning group + item to mast / head / base at z_arm >= 420: {w['clear_turning_item_to_other_modules']} at z "
          f"{w['z_arm']}, reach {w['reach']}, elbow {w['elbow']}.")
    fc = sorted({(h[0], h[1]) for r in es.get("rows", []) for h in r.get("hits", []) if "funnel" in h[0] + h[1] and not h[3]})
    A(f"Funnel clips vs the elbow module / item: {fc if fc else 'no contact at any swept pose'}.")
    A("")
    A("### 2.1 Stability")
    A("")
    _stab_table(E, POSES_ELBOW, A, "0.5 kg")
    ce = E.get("cables", {})
    A("### 2.2 Cables (elbow module)")
    A("")
    A(f"{ce.get('n_combos', '?')} combinations (lift 290/971.6 x reach -3/342 x elbow 0/180 x pan +-120): "
      f"{'no tension, no loose loop' if ce.get('no_tension_no_loose') else 'TENSION / LOOSE'}; {'no CAD hits' if ce.get('no_cad_hits') else 'CAD hits'}.")
    rows = ce.get("rows", [])
    if rows:
        mn = min(((v["min_mm"], k, v["nearest"]) for r in rows for k, v in r["cad_clearance"].items() if v["min_mm"] is not None), default=None)
        sl = min((v["min_slack_mm"], k) for r in rows for k, v in r["chains"].items())
        A(f"Min chain slack {sl[0]} mm ({sl[1]}); nearest cable-to-other-module gap {mn}.")
    A("")
    A("### 2.3 Head pan")
    A("")
    for pk, rows in E.get("pan_sweep", {}).items():
        mc = min((r["min_clear"] for r in rows if r["min_clear"]), key=lambda v: v[0], default=None)
        A(f"- {pk}: real clashes {sum(len([h for h in r['hits'] if not h[3]]) for r in rows)} over pan {[r['pan'] for r in rows]}; min clearance {mc}.")
    A("")


def REPORT_MJ(V, A):
    A("## 3. MuJoCo validation (generated MJCFs, " + str(V.get("mujoco_version", "?")) + ", gpu-4090)")
    A("")
    for ee in ("so100", "elbow"):
        pth = os.path.join(OUT, "integration_validation", "v5", f"urdf_fk_{ee}.json")
        if os.path.exists(pth):
            u = json.load(open(pth))
            A(f"**{u['urdf']}**: `check_urdf` parses (gpu-4090); {u['n_links']} links / {u['n_joints']} joints, one root {u['roots']}; FK of `gripper_tcp` "
              f"vs the CAD TCP at the module poses (mm): {dict((k, v['err_mm']) for k, v in u['tcp'].items())} (`urdf_fk_check.py`).")
            A("")
    so = V.get("so100", {})
    if so:
        A(f"**autocart_so100.xml**: {so.get('nbody')} bodies, {so.get('njnt')} joints, {so.get('nu')} actuators, total {so.get('mass')} kg. "
          f"TCP site vs CAD: {so.get('tcp_site_err_mm')} mm. Store world (sim/harness loader): {so.get('store_world', {}).get('stands_still', so.get('store_world'))}.")
        A("")
        A("| pose | payload kg | SO-100 mass | stands still | worst joint | torque N*m | static SF (2.29 N*m) | margin to Torque_Limit (min) | TCP sag mm |")
        A("|---|---|---|---|---|---|---|---|---|")
        for h in so.get("holds", []):
            A(f"| {h['pose']} | {h['payload']} | x{h['so_scale']} | {h['stands_still']} | {h['worst_joint'].replace('_act', '')} | {abs(h['worst_Nm']):.3f} | "
              f"{h['sf_static_design']} | {min(h['limit_margin'].values())} | {h['tcp_sag_mm']} |")
        A("")
        A("Chain replay (the item from grasp to release; speed / acceleration-limited setpoint: SO-100 vmax per joint + 3.1 rad/s^2 (R4), "
          "stage 50 mm/s 0.2 m/s^2, lift 12 mm/s; payload lumped on so100_gripper at the TCP):")
        A("")
        A("| chain | item kg | loaded speed x / ramp s | sim s | peak N*m loaded (pan, lift, elbow, wflex, roll) | dynamic SF loaded / empty (2.29 N*m) | same, back-EMF derated | peak / Torque_Limit max | tracking max rad loaded / empty | tilt max deg |")
        A("|---|---|---|---|---|---|---|---|---|---|")
        for c in (V.get("so100_chains") or so.get("chains", [])) + (V.get("so100_chains_slow") or []):
            pk = c["peak_Nm"]["loaded"]
            sd = c.get("sf_dynamic_speed_derated", {})
            A(f"| {c['name']} | {c['payload']} | {c.get('loaded_speed', 1.0)} / {c.get('ramp_s', '-')} | {c['sim_time_s']} | {list(pk.values())} | "
              f"{c['sf_dynamic_design']['loaded']} / {c['sf_dynamic_design']['empty']} | {sd.get('loaded', '-')} / {sd.get('empty', '-')} | "
              f"{max(max(v.values()) for v in c['peak_over_torque_limit'].values())} | {c['tracking_max_rad']['loaded']} / {c['tracking_max_rad']['empty']} | {c['tilt_max_deg']} |")
        A("")
        A(TIP_TXT)
        A("")
        _tip_table(so.get("tip", []), A)
    el = V.get("elbow", {})
    if el:
        A(f"**autocart.xml (elbow)**: {el.get('nbody')} bodies, {el.get('njnt')} joints, {el.get('nu')} actuators, total {el.get('mass')} kg; store world "
          f"{el.get('store_world', {}).get('stands_still', el.get('store_world'))}.")
        for r in el.get("runs", []):
            A(f"- {r['tag']}: stands still {r['stands_still']}, tilt max {r['tilt_max_deg']} deg, drift {r['drift_xy_m']} m.")
        A("")
        _tip_table(el.get("tip", []), A)
    A("Mechanism SFs of the elbow module (elbow flip, lift, arm, pan, drive) are those of integration v4 section 4: the module is unchanged and the "
      "universal carrier adds 8.4 g to the moving stage.")
    A("")


def chain_statics(S):
    """static joint torques (robot_b.joint_torques: vendor link masses + item at the TCP) on every sample of the replayed chains,
    item 0.25 / 0.35 kg, SO-100 mass x1.0 / x1.2 -> worst shoulder_lift / elbow_flex per chain and per loaded segment."""
    import robot_b as RB
    out = []
    for C in S.get("sweep", {}).get("chain_traj", []):
        segmax, worst = {}, {}
        for row in C["samples"]:
            sg = C["segs"][row[0]].split()[0]
            ld = C["loaded"][row[0]]
            q = RB.q_from(row[3:8])
            t0 = RB.joint_torques(q, row[1], row[2], 0.0)
            for pl in ((0.25, 0.35) if ld else (0.0,)):
                t1 = RB.joint_torques(q, row[1], row[2], pl) if pl else t0
                for sc in (1.0, 1.2):
                    for jn in ("shoulder_lift", "elbow_flex", "wrist_flex"):
                        v = abs(sc * t0[jn] + (t1[jn] - t0[jn]))
                        k = (pl, sc, jn)
                        if v > worst.get(k, (0.0,))[0]:
                            worst[k] = (round(v, 3), sg, [round(float(x)) for x in RB.tcp_world(q, row[1], row[2])[0]])
                        if jn == "shoulder_lift" and pl == 0.25 and sc == 1.2:
                            segmax[sg] = max(segmax.get(sg, 0.0), round(v, 3))
        out.append({"name": C["name"], "worst": {f"{k[0]}kg_x{k[1]}_{k[2]}": v for k, v in worst.items()}, "by_seg": segmax})
    return out


CR_EXTRA = []        # filled after reviewing the v5 runs (priority, owner, text): see CRS_V5


def CRS_V5(S, E, V):
    cs = S.get("_chain_statics", [])
    g2 = max((c["worst"]["0.25kg_x1.2_shoulder_lift"][0] for c in cs), default=0.0)
    g1 = max((c["worst"]["0.25kg_x1.0_shoulder_lift"][0] for c in cs), default=0.0)
    so = V.get("so100", {})
    tips = so.get("tip", [])
    diag = sorted({(t["min_tip_N"], t["tag"]) for t in tips if t["min_tip_N"] is not None and t["min_tip_N"] < 15.0})
    out = [
        ("HIGH", "arm_so100 owner (cad/so100/B_final paths_b.py / loads) + sw (autocart_so100 chains)",
         f"The SO-100 static SF >= 3 rule is broken on the DROP PATH, not at the grasp: L4-L6 (TCP out at y -260, down to z 339, in to y -160) with the "
         f"TCP {140:.0f} mm ahead of the pan axis needs {g1:.2f} N*m (0.25 kg) / {g2:.2f} N*m (x1.2 mass) on shoulder_lift = SF {SO_CAP_NM / max(g1, 1e-6):.2f} / "
         f"{SO_CAP_NM / max(g2, 1e-6):.2f}; the arm alone is ~0.78 N*m there (x1.2), so an item cap cannot fix it. Fix in the chain geometry and re-run "
         "loads_tol on the WHOLE chain: e.g. at L4 move the stage so the TCP is <= ~40 mm ahead of the pan axis (OFFSET_MIN 140 is only needed for the "
         "lift-out over the nose) and bring the outboard line in (y -260 -> ~-230 with a taller funnel lip or a slower slide-in), target <= 0.76 N*m "
         "(SF 3) at 0.25 kg x1.2. Until then the SO-100 drop needs the elbow item rule's spirit: release only light items, or accept dynamic-only SF 2 "
         "(MuJoCo replay: dynamic SF ~2.0 on the design capability at full speed, section 3)."),
        ("HIGH", "sim owner (gate M1) + base owner + arm_so100 owner",
         f"Gate M1 (MuJoCo tip push at the high pick, r 339, z 800, 8 directions): tip-over below 15 N in the forward + shelf-side diagonal (315 deg, "
         f"ROS) in {len(diag)} case(s): {', '.join(f'{v:.1f} N ({t})' for v, t in diag)}; elsewhere >= 19 N, and the base yaws / slides at ~13-17 N "
         "first. The closed form (17.4-17.6 N) misses it because the robot first rocks 3.9 deg forward onto the 11 mm-high front catch caster. The "
         "elbow module shows the same rock and the same diagonal (it slid at 14.6 N there). Options: (a) accept with the firmware tilt guard (2 deg "
         "trips at 10.5-11.7 N in that diagonal, i.e. before the tip) and the SO-100 torque limits that keep its own TCP push below that; (b) base: "
         "reduce the front catch-caster gap 11 -> ~5 mm (rock ~1.8 deg) if the threshold / elevator cases allow; (c) carriage droop (T8) is not "
         "modelled yet - add it before signing M1."),
        ("MED", "spec.py LOAD_REQ / SAFETY_INTERLOCKS (+ firmware, sim)",
         "Forward push at the TCP at the high pick rocks BOTH modules 2 deg at ~8.5-8.8 N (4 deg at 10 N) onto the front catch caster: the LOAD_REQ "
         "/ waiver statement 'no tip and <= 2 deg tilt under 10 N at the TCP' is not true in the forward direction (true in the other 7). Reword the "
         "waiver (forward: rock onto the catch caster, tilt guard stops) and add a forward push scenario to the sim harness."),
        ("HIGH", "sw (sw/tools/gen_constants.py + switch_module.sh)",
         "`autocart_so100.urdf` is now GENERATED BY THE CAD (`assembly.py` with END_EFFECTOR so100, stage robot) like `autocart.urdf`: real SO-100 "
         "module visuals (`meshes/visual_so100/`: universal carrier, deck, rest + lever, bus adapter, P-clips, 5 mm nose, loop anchor), arm_link / "
         "lift_link mass incl. the module, vendor SO-100 subtree. Names, mount (0, 0.2642, 0.132), TCP (-0.017, -0.088, 0), effort 2.94 and vmax are "
         "the CONTRACT s10 values, so nothing downstream changes. `so100_urdf()` must stop rebuilding it from autocart.urdf (it would overwrite the "
         "CAD file and `--check` would report drift): apply only `patch_cad_urdf` to it, like the elbow URDF."),
        ("MED", "sim owner (sim/harness)",
         "`sim/model/autocart_so100.xml` is the SO-100 twin (6 hinge joints, actuators `so100_<joint>_act`, sensors `so100_<joint>_pos/_tau`, site "
         "`gripper_tcp`; no `elbow_act` / `grip_act`). Add it as a harness robot variant (END_EFFECTOR switch), make reach_high / reach_low_shelf replay "
         "the verified chains (as `validate_v5.replay_chain` does) and adopt the M1 tip case into the suite (evidence: integration_validation/v5)."),
        ("LOW", "viewer (autocart-cad.html)", "The default module's web model is `cad/out/web_so100/` (rig.json: groups arm_moving, stage_loop, so100_base "
         "and the six so100_* revolute groups with origin / axis at the export pose); `cad/out/web/` stays the elbow module. Add a module toggle."),
    ]
    out += [
        ("MED", "sw (autocart_so100 driver) + sim", "MJCF servo model (autocart_so100.xml): PD on the error = position actuator (kp 40) + velocity actuator "
         "`so100_<j>_vel` that must be fed the setpoint VELOCITY (0 = damping only); the joint actuatorfrcrange clamps the sum to the Torque_Limit. A "
         "harness that only drives the position actuators will see lag-induced torque. Back-EMF speed derating is not in the model (checked in "
         "validation). Bench gate G4/G6 should log Present_Load on the L5 outboard lowering, the governing pose (CR 1)."),
        ("LOW", "integration (cleanup)", "v4 outputs `cad/out/AutoCart_<pose>_*.png` / `AutoCart_<pose>.step` (elbow, old carrier) are superseded by "
         "`AutoCart_elbow_<pose>_*` (v5); `AutoCart_elbow_drop_*.png` is a v4 file (pose elbow_drop), the v5 one is `AutoCart_elbow_elbow_drop_*`. "
         "Not deleted here; STEP files were not regenerated in v5 (`assembly.py export` per module when needed)."),
    ]
    return out + CR_EXTRA


if __name__ == "__main__":
    st = sys.argv[1:2] if sys.argv[1:2] == ["sweep_worker"] else (sys.argv[1:] or ["all"])
    if st == ["all"]:
        st = ["checks", "sweep"] + (["sweep_om"] if SO else []) + ["pan", "cables", "web", "robot", "render"]
    for s in st:
        log("stage", s)
        STAGE = s
        globals()[f"stage_{s}"](load_data() if s in ("report", "report4", "report5") else {})

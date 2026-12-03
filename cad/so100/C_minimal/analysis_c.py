"""Variant C analysis: IK/FK at the shelves and the basket, shelf/robot clearance from the vendor meshes, servo torques,
mass/CG and tip margins vs the current design.  Writes out/analysis_c.json (consumed by build_c.py and report.md).

Run:  python3 analysis_c.py      (from this folder; ~20 s, no CadQuery needed)
"""
import os, json, math, itertools
import numpy as np
import trimesh
from scipy.optimize import least_squares

import so100_kin as K
import layout_c as L

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
G = 9.81

# ----------------------------------------------------------------------------- meshes (vendor, URDF link frames, mm)
_MESH = {}
def link_meshes():
    if not _MESH:
        for ln, d in K.LINKS.items():
            vs = []
            for fn, mat in d["visuals"]:
                m = trimesh.load(os.path.join(K.ASSETS, fn))
                vs.append((fn, mat, m.vertices * 1000.0, m.faces))
            _MESH[ln] = vs
    return _MESH


def arm_points(q, z_arm, links=None, step=3):
    """Vendor-mesh vertices (subsampled) of the SO-100 links in the ROBOT frame."""
    T = K.fk(q); Tr = L.T_robot_from_sobase(z_arm); out = {}
    for ln, vis in link_meshes().items():
        if links and ln not in links:
            continue
        P = np.vstack([v[::step] for _, _, v, _ in vis])
        M = Tr @ T[ln]
        out[ln] = (M[:3, :3] @ P.T).T + M[:3, 3]
    return out


def to_robot(z_arm, p_base, d_base=None):
    Tr = L.T_robot_from_sobase(z_arm)
    p = Tr[:3, :3] @ p_base + Tr[:3, 3]
    return (p, Tr[:3, :3] @ d_base) if d_base is not None else p


# ----------------------------------------------------------------------------- IK
VARS = ["z_arm", "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def unpack(x):
    q = dict(zip(VARS[1:], x[1:])); q["gripper"] = 0.6       # gripper ~half open
    return x[0], q


def tool_frame(z_arm, q):
    T = L.T_robot_from_sobase(z_arm) @ K.fk(q)["gripper"]
    p = (T @ np.r_[K.TCP_IN_GRIPPER, 1])[:3]
    app = T[:3, :3] @ K.APPROACH_IN_GRIPPER
    jaw = T[:3, :3] @ np.array([1.0, 0, 0])                       # jaw opening direction
    return p, app, jaw


def solve(target, approach=None, z_pref=None, z_fixed=None, n_starts=40, seed=0, jaw_horizontal=True):
    lo = [L.Z_ARM_RANGE[0]] + [K.LIMITS[n][0] for n in VARS[1:]]
    hi = [L.Z_ARM_RANGE[1]] + [K.LIMITS[n][1] for n in VARS[1:]]
    if z_fixed is not None:
        lo[0], hi[0] = z_fixed - 1e-3, z_fixed + 1e-3
    lo, hi = np.array(lo), np.array(hi)
    target = np.asarray(target, float)

    def res(x):
        z, q = unpack(x)
        p, app, jaw = tool_frame(z, q)
        r = list(p - target)
        if approach is not None:
            r += list(200.0 * (app - approach))
        if jaw_horizontal:
            r.append(100.0 * jaw[2])
        if z_pref is not None:
            r.append(0.02 * (z - z_pref))
        return r

    rng = np.random.default_rng(seed); best = None
    for i in range(n_starts):
        x0 = lo + (hi - lo) * rng.random(len(lo))
        if z_fixed is not None:
            x0[0] = z_fixed
        s = least_squares(res, x0, bounds=(lo, hi), xtol=1e-10, ftol=1e-10, max_nfev=3000)
        z, q = unpack(s.x)
        p, app, jaw = tool_frame(z, q)
        perr = float(np.linalg.norm(p - target))
        aerr = float(math.degrees(math.acos(np.clip(np.dot(app, approach), -1, 1)))) if approach is not None else 0.0
        cand = dict(x=s.x, perr=perr, aerr=aerr, cost=perr + 0.5 * aerr)
        cand["clear"] = clearance(z, q)
        cand["coll"] = cand["clear"]["min_robot_mm"] < 3.0 or cand["clear"]["min_shelf_mm"] < 3.0
        key = (cand["coll"], round(cand["perr"], 0) > 1, cand["cost"] + (0 if not cand["coll"] else 1e3))
        if best is None or key < best[0]:
            best = (key, cand)
    return best[1]


def solve_pitch(target, yaw_dir, z_pref=None, pitches=(0, 15, 30, 45, 60, 75, 90), n_starts=30, seed=0):
    """Level grasp if possible, else the smallest downward approach pitch that is reachable and collision-free."""
    yaw_dir = np.asarray(yaw_dir, float); yaw_dir = yaw_dir / np.linalg.norm(yaw_dir)
    last = None
    for pd in pitches:
        a = math.radians(pd)
        app = np.array([yaw_dir[0] * math.cos(a), yaw_dir[1] * math.cos(a), -math.sin(a)])
        s = solve(target, app, z_pref=z_pref, n_starts=n_starts, seed=seed)
        s["pitch_deg"] = pd
        last = s
        if s["perr"] < 1.0 and s["aerr"] < 2.0 and not s["coll"]:
            return s
    return last


# ----------------------------------------------------------------------------- clearance (vendor mesh vertices vs boxes)
def boxes_robot():
    """Static robot obstacles near the arm (robot frame, mm), as built (cad/src modules, integration report)."""
    B = {
        "mast_2040": ((-185, -145), (-120, -100), (110, 1110)),
        "head_envelope": ((-165 - 75, -165 + 75), (-85 - 75, -85 + 75), (1100, 1300)),
        "bin": (L.BIN["x"], L.BIN["y"], L.BIN["z"]),
        "laptop": ((-177.2, 177.2), (-16.0, 225.2), (120.0, 137.1)),
        "deck": ((-200, 200), (-205, 245), (0, 110)),
    }
    return B


def carriage_box(z_arm):
    return ((-166, -125), (-178, -60.5), (z_arm - 88, z_arm + 88))


def bracket_boxes(z_arm):
    return {"spine": L.zbox(L.SPINE, z_arm), "stage_bracket": L.zbox(L.STAGE_BRACKET, z_arm),
            "adapter_plate": L.zbox(L.ADAPTER, z_arm), "adapter_lip": L.zbox(L.ADAPTER_LIP, z_arm)}


def shelf_boxes(face_x=L.SHELF_FACE_X):
    return {f"board_{int(b)}": ((face_x, face_x + 300.0), (-500.0, 300.0), (b - L.BOARD_T, b)) for b in L.BOARDS}


def _box_dist(P, box):
    (x0, x1), (y0, y1), (z0, z1) = box
    d = np.maximum.reduce([np.c_[x0 - P[:, 0], P[:, 0] - x1].max(1), np.c_[y0 - P[:, 1], P[:, 1] - y1].max(1),
                           np.c_[z0 - P[:, 2], P[:, 2] - z1].max(1)])
    # signed-ish: positive outside (Chebyshev lower bound of Euclidean distance), negative inside
    return d


def clearance(z_arm, q, face_x=L.SHELF_FACE_X, step=6):
    pts = arm_points(q, z_arm, step=step)
    moving = np.vstack([v for ln, v in pts.items() if ln not in ("base",)])
    distal = np.vstack([v for ln, v in pts.items() if ln not in ("base", "shoulder")])
    rob = dict(boxes_robot()); rob["carriage"] = carriage_box(z_arm)
    rob.update(bracket_boxes(z_arm))
    res = {}
    for n, b in rob.items():
        P = distal if n in ("adapter_plate", "adapter_lip", "spine") else moving
        res[n] = float(_box_dist(P, b).min())
    sh = {n: float(_box_dist(moving, b).min()) for n, b in shelf_boxes(face_x).items()}
    allp = np.vstack(list(pts.values()))
    return dict(min_robot_mm=min(res.values()), worst_robot=min(res, key=res.get), robot=res,
                min_shelf_mm=min(sh.values()), shelf=sh,
                arm_x_max=float(allp[:, 0].max()), arm_y=(float(allp[:, 1].min()), float(allp[:, 1].max())),
                arm_z=(float(allp[:, 2].min()), float(allp[:, 2].max())))


# ----------------------------------------------------------------------------- torques
# STS3215 (Feetech, vendor/retailer pages 2026-11): C001 7.4 V 1:345 stall 19.5 kg*cm @7.4 V (16.5 @6 V), 2.5 A stall;
# C047/C018 12 V 1:345 stall 30 kg*cm @12 V, rated 10 kg*cm, 2.7 A stall.  Rated for C001 is not published consistently:
# we use stall/3 = 6.5 kg*cm (ASSUMPTION, same ratio as the 12 V part's 10/30).
KGCM = G / 100.0
SERVO = {"7.4V C001": dict(stall=19.5 * KGCM, rated=6.5 * KGCM), "12V C047": dict(stall=30.0 * KGCM, rated=10.0 * KGCM)}
WRIST_CAM_KG = 0.025     # 38x38 UVC board + printed mount (team's wrist cam moved to the SO-100 wrist)


def torques(q, payload):
    lm = {n: (K.LINKS[n]["mass"], K.LINKS[n]["com"]) for n in K.LINKS if n != "base"}
    g_mass, g_com = lm["gripper"]
    # add the wrist camera at the gripper link (approx. 30 mm behind the TCP, on the fixed jaw side)
    cam = np.array([0.0, -40.0, 25.0])
    m2 = g_mass + WRIST_CAM_KG
    lm["gripper"] = (m2, (g_mass * g_com + WRIST_CAM_KG * cam) / m2)
    return K.gravity_torques(q, payload_kg=payload, link_masses=lm)


# ----------------------------------------------------------------------------- mass / CG / tip
def masses_current():
    """From cad/out/integration_report_final.md section 5 (as-built close-out numbers)."""
    return dict(base=(7.162, (3, 12, 98)), mast_fixed=None, head=(0.262, (-155, -75, 1164)))


def stability(items, tcp, supports):
    """items: [(kg, (x,y,z))]. supports: list of (x,y) contact points (convex, CCW order).
    Returns static margin (CG to nearest edge, mm), per-edge push-to-tip at the TCP for horizontal forces."""
    M = sum(m for m, _ in items); cg = sum(m * np.array(p, float) for m, p in items) / M
    W = M * G
    edges = []
    n = len(supports)
    for i in range(n):
        a, b = np.array(supports[i], float), np.array(supports[(i + 1) % n], float)
        e = (b - a) / np.linalg.norm(b - a)
        nrm = np.array([e[1], -e[0]])        # outward normal for a CCW polygon
        d_cg = -np.dot(cg[:2] - a, nrm)      # >0 inside
        d_tcp = -np.dot(np.array(tcp[:2]) - a, nrm)
        # horizontal force F along the outward normal at height z_tcp: tips when F*z_tcp > W*d_cg  (for TCP above the floor)
        F = W * d_cg / max(tcp[2], 1e-6)
        edges.append(dict(edge=f"{tuple(a.astype(int))}-{tuple(b.astype(int))}", margin_mm=round(float(d_cg), 1),
                          push_out_N=round(float(F), 1), tcp_inside_mm=round(float(d_tcp), 1),
                          tip_load_at_tcp_kg=(round(float(M * d_cg / -d_tcp), 2) if d_tcp < 0 else None)))
    w = min(edges, key=lambda e: e["margin_mm"]); wp = min(edges, key=lambda e: e["push_out_N"])
    return dict(mass_kg=round(M, 3), cg=[round(float(c), 1) for c in cg], weakest_margin=w, weakest_push=wp, edges=edges)


SUP_STOCK = [(190.0, 0.0), (0.0, 160.0), (-190.0, 0.0), (0.0, -160.0)]     # base G: wheels, front catch caster, rear caster (diamond, as the integration report)
SUP_CC = [(190.0, 0.0), (0.0, 160.0), (-190.0, 0.0), (-150.0, -170.0), (150.0, -170.0)]   # + recommended rear corner casters (spec)


def ordered_ccw(pts):
    c = np.mean(pts, axis=0)
    return sorted(pts, key=lambda p: math.atan2(p[1] - c[1], p[0] - c[0]))


# ---------------------------------------------------------------- masses (kg, mm). As-built numbers from the close-out reports.
BASE = (7.162, (3.0, 12.0, 98.0))                    # integration_report_final sec. 5 (incl. bin, laptop, battery)
MAST_KG = 2.236
def mast_cg(z):                                      # report: (-162,-132, 510/540/568 at z_arm 300/600/880)
    return (-162.0, -132.0, 510.0 + (z - 300.0) * 58.0 / 580.0)
HEAD = (0.262, (-155.0, -75.0, 1164.0))
# current arm REV4 + elbow (arm_report.json mass_breakdown, cg at z_arm 600 -> shift with z_arm)
ARM_CUR_CARRIAGE = (0.82, (23.0, -85.5, 79.5))       # cg z relative to z_arm
ARM_CUR_MOVING_R339_E0 = (1.016, (497.4, -100.4, 23.5)); TCP_CUR_R339_E0 = (729.0, -110.0, -45.0)
# variant C: kept arm parts + adds
C_KEPT = [("spine_2020 (kept)", 0.25, (130.0, -110.0, 88.0)), ("stage_bracket (kept)", 0.091, (-75.0, -105.0, 24.0)),
          ("fasteners/pads (kept, est.)", 0.04, (0.0, -110.0, 60.0))]
C_ADD = [("adapter_plate PETG (new, est.)", 0.075, (327.0, -132.0, 101.0)),
         ("SO-100 base print + pan servo (est.)", 0.12, None),
         ("bus adapter + cables (est.)", 0.035, (300.0, -165.0, 110.0))]


def items_C(z, q, payload, tcp):
    T = K.fk(q); Tr = L.T_robot_from_sobase(z)
    it = [BASE, (MAST_KG, mast_cg(z)), HEAD]
    for _, m, c in C_KEPT:
        it.append((m, (c[0], c[1], z + c[2])))
    for n in K.LINKS:
        if n == "base":
            continue
        it.append((K.LINKS[n]["mass"], tuple((Tr @ T[n] @ np.r_[K.LINKS[n]["com"], 1])[:3])))
    it.append((C_ADD[0][1], (C_ADD[0][2][0], C_ADD[0][2][1], z + C_ADD[0][2][2])))
    it.append((C_ADD[1][1], tuple(to_robot(z, np.array([0.0, -40.0, 35.0])))))
    it.append((C_ADD[2][1], (C_ADD[2][2][0], C_ADD[2][2][1], z + C_ADD[2][2][2])))
    it.append((WRIST_CAM_KG, tuple(tcp)))
    if payload:
        it.append((payload, tuple(tcp)))
    return it


def items_current(z, payload):
    it = [BASE, (MAST_KG, mast_cg(z)), HEAD]
    m, c = ARM_CUR_CARRIAGE; it.append((m, (c[0], c[1], z + c[2])))
    m, c = ARM_CUR_MOVING_R339_E0; it.append((m, (c[0], c[1], z + c[2])))
    tcp = (TCP_CUR_R339_E0[0], TCP_CUR_R339_E0[1], z + TCP_CUR_R339_E0[2])
    if payload:
        it.append((payload, tcp))
    return it, tcp


def pose_record(name, z, q, target=None, s=None):
    p, app, jaw = tool_frame(z, q)
    c = clearance(z, q, step=4)
    tq = {str(pl): {k: round(v, 3) for k, v in torques(q, pl).items()} for pl in (0.0, 0.2, 0.35, 0.5)}
    rec = dict(z_arm=round(float(z), 1), q_rad={k: round(float(v), 4) for k, v in q.items()},
               q_deg={k: round(math.degrees(v), 1) for k, v in q.items()},
               tcp=[round(float(v), 1) for v in p], approach=[round(float(v), 3) for v in app],
               tcp_from_pan_axis_mm=round(float(np.hypot(p[0] - L.PAN_AXIS_XY[0], p[1] - L.PAN_AXIS_XY[1])), 1),
               clearance=dict(min_robot_mm=round(c["min_robot_mm"], 1), worst_robot=c["worst_robot"],
                              min_shelf_mm=round(c["min_shelf_mm"], 1), arm_x_max=round(c["arm_x_max"], 1),
                              arm_y=[round(v, 1) for v in c["arm_y"]], arm_z=[round(v, 1) for v in c["arm_z"]],
                              robot={k: round(v, 1) for k, v in c["robot"].items()}, shelf={k: round(v, 1) for k, v in c["shelf"].items()}),
               torque_Nm=tq)
    if target is not None:
        rec["target"] = [round(float(v), 1) for v in target]
        rec["pos_err_mm"] = round(s["perr"], 2); rec["approach_err_deg"] = round(s["aerr"], 2)
    return rec


def capacity(q):
    t0 = torques(q, 0.0); t1 = torques(q, 1.0); row = {}
    for sv, sp in SERVO.items():
        per = {}
        for lim_name, lim in (("rated", sp["rated"]), ("half_stall", 0.5 * sp["stall"]), ("stall", sp["stall"])):
            m_ok = []
            for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
                a = abs(t0[j]); b = abs(t1[j] - t0[j])
                m_ok.append((lim - a) / b if b > 1e-9 else 99.0)
            per[lim_name] = round(max(0.0, min(m_ok)), 2)
        row[sv] = per
    return row


def main():
    R = dict(layout=dict(pan_axis_xy=L.PAN_AXIS_XY, so_base_origin_xy=L.SO_BASE_ORIGIN_XY, so_base_z="z_arm + %.0f" % L.PLATE_TOP_DZ,
                         spine=L.SPINE, adapter=L.ADAPTER, bin=L.BIN, drop_points=L.DROP_POINTS, drop_z=L.DROP_Z))
    jo = K.joint_origins({})
    kin = dict(pan_to_shoulder_offset_mm=round(float(np.linalg.norm((jo["shoulder_lift"][0] - jo["shoulder_pan"][0])[:2])), 1),
               shoulder_axis_above_base_mm=round(float(jo["shoulder_lift"][0][2]), 1),
               upper_arm_mm=round(float(np.linalg.norm(jo["elbow_flex"][0] - jo["shoulder_lift"][0])), 1),
               forearm_mm=round(float(np.linalg.norm(jo["wrist_flex"][0] - jo["elbow_flex"][0])), 1),
               wrist_flex_to_tcp_mm=round(float(np.linalg.norm(K.tcp({})[0] - jo["wrist_flex"][0])), 1),
               limits_deg={k: [round(math.degrees(a), 1), round(math.degrees(b), 1)] for k, (a, b) in K.LIMITS.items()},
               link_masses_kg={n: round(K.LINKS[n]["mass"], 4) for n in K.LINKS})
    kin["max_reach_shoulder_axis_to_tcp_mm"] = round(kin["upper_arm_mm"] + kin["forearm_mm"] + kin["wrist_flex_to_tcp_mm"], 1)
    R["kinematics"] = kin
    R["shoulder_axis_z"] = "z_arm + %.1f" % (L.PLATE_TOP_DZ + kin["shoulder_axis_above_base_mm"])

    face = L.SHELF_FACE_X; ypan = L.PAN_AXIS_XY[1]
    tasks = {}
    for b in L.BOARDS:
        for depth in L.ITEM_DEPTHS:
            tasks[f"shelf{int(b)}_d{int(depth)}"] = dict(target=(face + depth, ypan, b + L.GRASP_DZ), approach=np.array([1.0, 0, 0]),
                                                       z_pref=b + L.GRASP_DZ - 223.0)
        for dyo in (-100.0, 100.0):     # item not centred on the arm: approach radially (5-DOF arm), base not re-positioned
            tgt = np.array((face + 100.0, ypan + dyo, b + L.GRASP_DZ))
            d = tgt - np.array([L.PAN_AXIS_XY[0], ypan, tgt[2]]); d[2] = 0; d /= np.linalg.norm(d)
            tasks[f"shelf{int(b)}_d100_dy{int(dyo):+d}"] = dict(target=tuple(tgt), approach=d, z_pref=b + L.GRASP_DZ - 223.0)
    for i, (x, y) in enumerate(L.DROP_POINTS):
        tasks[f"basket_drop{i}"] = dict(target=(x, y, L.DROP_Z), approach=np.array([0, 0, -1.0]), z_pref=300.0)
    poses = {}
    for name, t in tasks.items():
        if name.startswith("shelf"):
            s = solve_pitch(t["target"], t["approach"], z_pref=t.get("z_pref"), seed=abs(hash(name)) % 997)
        else:
            s = solve(t["target"], t["approach"], z_pref=t.get("z_pref"), seed=abs(hash(name)) % 997, n_starts=30); s["pitch_deg"] = 90
        z, q = unpack(s["x"])
        rec = pose_record(name, z, q, t["target"], s); rec["payload_capacity_kg"] = capacity(q)
        rec["approach_pitch_down_deg"] = s["pitch_deg"]
        poses[name] = rec
        c = rec["clearance"]; tq = rec["torque_Nm"]["0.5"]
        print(f"{name:22s} pitch {s['pitch_deg']:3d} z_arm {z:6.1f} perr {s['perr']:5.2f} aerr {s['aerr']:5.1f} r_pan {rec['tcp_from_pan_axis_mm']:5.1f} robot {c['min_robot_mm']:6.1f} ({c['worst_robot']}) "
              f"shelf {c['min_shelf_mm']:6.1f} | tau0.5 lift {tq['shoulder_lift']:+.2f} elbow {tq['elbow_flex']:+.2f} wrist {tq['wrist_flex']:+.2f} | cap12V rated {rec['payload_capacity_kg']['12V C047']['rated']}")
    R["poses"] = poses

    # max depth behind the face for a level grasp at each board (bisection)
    reach = {}
    for b in L.BOARDS:
        lo_d, hi_d = 0.0, 450.0
        for _ in range(12):
            mid = 0.5 * (lo_d + hi_d)
            s = solve((face + mid, ypan, b + L.GRASP_DZ), np.array([1.0, 0, 0]), z_pref=b + L.GRASP_DZ - 223.0, n_starts=12, seed=11)
            ok = s["perr"] < 1.0 and s["aerr"] < 2.0 and not s["coll"]
            lo_d, hi_d = (mid, hi_d) if ok else (lo_d, mid)
        reach[str(int(b))] = round(lo_d, 1)
    R["max_level_grasp_depth_behind_face_mm"] = reach
    print("max level-grasp depth behind face:", reach)

    # stow for driving
    R["stow"] = stow_pose()
    st = R["stow"]; print("stow", st["q_deg"], st["clearance"]["arm_x_max"], st["clearance"]["arm_z"], st["clearance"]["min_robot_mm"])

    # stability: C at its task poses vs the current design (REV4 + elbow 0, reach 339)
    stab = {}
    for sup_name, sup in (("stock_baseG", SUP_STOCK), ("rear_corner_casters", SUP_CC)):
        sup = ordered_ccw(sup)
        for name in ("shelf850_d150", "shelf350_d150", "basket_drop1"):
            r = poses[name]
            for pl in (0.0, 0.5):
                stab[f"C|{sup_name}|{name}|{pl}"] = stability(items_C(r["z_arm"], r["q_rad"], pl, r["tcp"]), r["tcp"], sup)
        r = R["stow"]; tcp, _, _ = tool_frame(r["z_arm"], r["q_rad"])
        stab[f"C|{sup_name}|stow|0.0"] = stability(items_C(r["z_arm"], r["q_rad"], 0.0, tcp), list(tcp), sup)
        for z, nm in ((880.0, "high_reach_z880"), (600.0, "default_z600")):
            for pl in (0.0, 0.5):
                it, tcp = items_current(z, pl)
                stab[f"CURRENT(REV4+elbow0,reach339)|{sup_name}|{nm}|{pl}"] = stability(it, tcp, sup)
    R["stability"] = stab
    for k, v in stab.items():
        print(f"{k:62s} M {v['mass_kg']:6.3f} CG {v['cg']}  margin {v['weakest_margin']['margin_mm']:6.1f} ({v['weakest_margin']['edge']})  "
              f"push {v['weakest_push']['push_out_N']:5.1f} N")
    with open(os.path.join(OUT, "analysis_c.json"), "w") as f:
        json.dump(R, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print("wrote", os.path.join(OUT, "analysis_c.json"))


def stow_pose():
    """Folded travel pose at z_arm 300: arm folded along the spine side (pan ~0, toward +Y) or over the bin (pan ~90),
    inside the old arm envelope
    (x <= 407, the as-built spine nose), clear of the robot, lowest top."""
    best = None
    for pan in np.radians([0, 10, 20, 80, 90, 100, 110]):
        for lift in (0.0, 0.3, 0.6, 0.9, 1.2, 1.5):
            for el in (0.0, -0.3, -0.6, -0.9, -1.2, -1.5):
                for wf in (-1.6, -1.0, -0.5, 0.0, 0.5, 1.0):
                    q = dict(shoulder_pan=pan, shoulder_lift=lift, elbow_flex=el, wrist_flex=wf, wrist_roll=0.0, gripper=0.0)
                    c = clearance(300.0, q, step=8)
                    if c["min_robot_mm"] < 8.0:
                        continue
                    score = max(0.0, c["arm_x_max"] - 407.0) * 20 + max(0.0, c["arm_y"][1] - 245) * 20 + max(0.0, -205 - c["arm_y"][0]) * 20 + c["arm_z"][1]
                    if best is None or score < best[0]:
                        best = (score, q)
    q = best[1]
    rec = pose_record("stow", 300.0, q)
    return rec


if __name__ == "__main__":
    main()

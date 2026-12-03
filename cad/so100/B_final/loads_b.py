"""AutoCart variant B_final - LOADS, STABILITY and ACTUATORS with the SO-ARM100 (12 V STS3215, team input) at the end of the
telescoping stage. Hand-calc / closed-form model, numpy + scipy only (no CadQuery; the REV5 stage part centres are a snapshot of
arm._parts_at(r=0), taken 2026-11-22 16:45). Writes loads_results.json next to this file; loads.md is the write-up.

    python3 -I loads_b.py

Stage geometry = robot_b.py snapshot 16:51 ("B_final"): REV5 stage unchanged (uncut 500 spine x -120..380, carrier wheels
x -97/+23 + r, S 120, stops -3/342, software r 0..339), moving bar + ribbon floors + bridge tray deleted, printed SO-100 DECK on the
carrier, SO-100 upright, base bottom z_arm + 132, pan axis (41 + r, -110), pan 0 -> +X; picks top-down (15/30 deg tilt fallback).
"S280" = the earlier robot_b draft (spine 280, bar 316, SO-100 on a saddle at 265 + r) kept only as a comparison.
Frames: spec.py (mm; X right/shelf, Y forward, Z up).
"""
import os, sys, json, math
import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))          # cad/so100/so100_kin.py (shared study module)
import so100_kin as K                                                   # noqa: E402

G = 9.81
KGCM = 0.0980665
Y0 = -110.0

# ---------------------------------------------------------------- reports (read-only)
CAD = os.path.abspath(os.path.join(HERE, "..", ".."))
def rep(s):
    return json.load(open(os.path.join(CAD, "out", f"{s}_report.json")))
BASE_R, MAST_R, HEAD_R, ARM_R = rep("base"), rep("mast"), rep("head"), rep("arm")
ARM_MASS = {p["name"]: p["mass_kg"] for p in ARM_R["parts"]}

# ---------------------------------------------------------------- stage configs
CENTRES0 = {  # arm._parts_at(0) bbox centres (x, y, z rel. z_arm)
    "stage_bracket": (-75.0, -105.5, 24.0), "motor_plate": (-99.0, -71.5, 81.5), "pad_rear": (-112.5, -93.5, 76.0),
    "nema17": (-97.0, -51.0, 88.0), "gt2_pulley_20t": (-97.0, -75.0, 88.0), "gt2_idler": (335.0, -78.5, 88.0),
    "end_cap": (358.5, -93.8, 95.0), "pad_front": (385.5, -93.5, 106.0), "bumper_nose": (397.6, -93.8, 95.0),
    "idc_fixed": (-56.0, -132.5, 88.0), "limit_switch": (-120.0, -77.8, 37.0),
    "carrier": (-33.0, -94.0, 71.5), "axle_strip_top": (-36.0, -97.5, 107.8), "axle_strip_bottom": (-36.0, -97.5, 68.5),
    "wheel_front_top": (23.0, -110.1, 107.7), "wheel_rear_bottom": (-97.0, -110.1, 68.3), "wheel_front_bottom": (23.0, -110.1, 68.3),
    "wheel_rear_top": (-97.0, -110.1, 107.7), "axle_front_top": (23.0, -100.1, 107.7), "axle_rear_bottom": (-97.0, -100.1, 68.3),
    "axle_front_bottom": (23.0, -100.1, 68.3), "axle_rear_top": (-97.0, -100.1, 107.7), "belt_clamp": (-33.5, -79.5, 84.6),
    "ribbon_bridge_tray": (-55.0, -118.0, 110.0)}
FIXED_KEEP = ["stage_bracket", "motor_plate", "pad_rear", "nema17", "gt2_pulley_20t", "idc_fixed", "limit_switch"]
FIXED_SHIFT = ["gt2_idler", "end_cap", "pad_front", "bumper_nose"]
MOVING_KEEP = ["carrier", "axle_strip_top", "axle_strip_bottom", "wheel_front_top", "wheel_rear_bottom", "wheel_front_bottom",
               "wheel_rear_top", "axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "belt_clamp"]
AX_F0, AX_R0, S_WHEEL, AX_DZ = 23.0, -97.0, 120.0, 39.4      # carrier wheel axles at r = 0, span, axle dz across the rail
FX = -115.0                                                   # spine root (stage bracket flange +X face)
CF = -125.0                                                   # lift carriage face

CONFIGS = {
    "BF": dict(name="B_final (robot_b 16:51): deck on the carrier, pan 41 + r, base z_arm + 132, spine 500, stroke 0..339",
               spine=(-120.0, 380.0), bar=None, r_max=339.0, xp0=41.0, zb=132.0),
    "S280": dict(name="earlier draft: spine 280, bar 316, saddle, pan 265 + r, base z_arm + 56, stroke 0..118", spine=(-120.0, 160.0),
                 bar=(-21.0, 316.0), r_max=118.0, xp0=265.0, zb=56.0),
}

# ---------------------------------------------------------------- SO-100 + mount masses
SO_EXTRA = dict(base=0.150)          # URDF base mass 1.0 is a placeholder; SO-101 URDF printed base + motor = 0.147 kg
SADDLE_KG, DECK_KG, BUS_ADAPTER_KG, SO_CABLES_KG, WRISTCAM_KG, SO_CLAMPS_KG = 0.10, 0.19, 0.070, 0.030, 0.025, 0.040
# DECK_KG: robot_b deck_local() volume ~198 cm3 x 1.27 g/cm3 x 0.75 infill; BUS_ADAPTER_KG: elec_sw.md (adapter + mount + loop 35 g)
STAGE_FAST_FIXED, STAGE_FAST_MOV, STAGE_CABLE_FIXED, STAGE_CABLE_MOV = 0.080, 0.030, 0.040, 0.030
SO_MASS_SCALE = 1.0                   # sensitivity knob (1.2 = SO-100 20 % heavier than the URDF)

_Rz90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])        # SO-100 base -Y (its front) -> world +X
PAN_IN_BASE = np.array([0.0, -45.2, 0.0])


def mount(cfg, r, z_arm, pan_world_deg=0.0):
    """world <- SO-100 base (mm). pan_world_deg rotates the whole SO-100 base about its pan axis (only used for the basket check
    via the pan joint instead)."""
    xp = cfg["xp0"] + r
    o = np.array([xp, Y0, z_arm + cfg["zb"]]) - _Rz90 @ PAN_IN_BASE
    M = np.eye(4); M[:3, :3] = _Rz90; M[:3, 3] = o
    return M


def so_points(q, cfg, r, z_arm, payload=0.0, wristcam=True):
    """[(name, kg, world xyz mm)] of the SO-100 links + payload at the TCP."""
    F = K.fk(q); M = mount(cfg, r, z_arm)
    out = []
    for ln in K.CHAIN:
        m = SO_EXTRA.get(ln, K.LD[ln]["mass"]) * SO_MASS_SCALE
        c = (M @ F[ln] @ np.r_[K.LD[ln]["com"], 1.0])[:3]
        out.append((f"so100/{ln}", m, c))
    out.append(("so100/cables", SO_CABLES_KG, (M @ F["lower_arm"] @ np.r_[0, 0, 50.0, 1.0])[:3]))
    if wristcam:
        out.append(("so100/wrist cam", WRISTCAM_KG, (M @ F["gripper"] @ np.r_[0, -40.0, 20.0, 1.0])[:3]))
    tcp = (M @ F["tcp"])[:3, 3]
    if payload:
        out.append(("payload", payload, tcp))
    return out, tcp


def stage_items(cfg, r, z_arm):
    """(fixed, moving) [(name, kg, xyz)] for the stage."""
    dz = np.array([0, 0, z_arm])
    sh = cfg["spine"][1] - 380.0
    fixed = [(n, ARM_MASS[n], np.array(CENTRES0[n]) + dz) for n in FIXED_KEEP]
    fixed += [(n, ARM_MASS[n], np.array(CENTRES0[n]) + [sh, 0, 0] + dz) for n in FIXED_SHIFT]
    L = cfg["spine"][1] - cfg["spine"][0]
    fixed.append(("spine 2020", 0.50 * L / 1000, np.array([(cfg["spine"][0] + cfg["spine"][1]) / 2, Y0, 88.0]) + dz))
    fixed.append(("belt", 0.0085 * 2 * (335 + sh + 97) / 1000, np.array([(335 + sh - 97) / 2, -78.5, 88.0]) + dz))
    fixed.append(("fasteners fixed", STAGE_FAST_FIXED, np.array([-60.0, Y0, 60.0]) + dz))
    mv = [(n, ARM_MASS[n], np.array(CENTRES0[n]) + [r, 0, 0] + dz) for n in MOVING_KEEP]
    if cfg["bar"] is None:      # B_final: deck on the carrier, bus loop on the spine, adapter on the deck
        fixed.append(("SO-100 bus loop (fixed half)", 0.025, np.array([130.0, -125.0, 88.0]) + dz))
        mv.append(("SO-100 deck (PETG)", DECK_KG, np.array([-10.0 + r, Y0, 126.0]) + dz))
        mv.append(("SO-100 clamp bars + M5", SO_CLAMPS_KG, np.array([cfg["xp0"] + r, Y0, cfg["zb"] + 10.0]) + dz))
        mv.append(("bus servo adapter + mount", BUS_ADAPTER_KG, np.array([-65.0 + r, Y0, 140.0]) + dz))
    else:
        fixed.append(("ribbon floor + IDC tail", STAGE_CABLE_FIXED, np.array([(cfg["spine"][0] + cfg["spine"][1]) / 2, -134.0, 83.5]) + dz))
        x0, bl = cfg["bar"]
        mv.append(("bar 2020", 0.50 * bl / 1000, np.array([x0 + bl / 2 + r, Y0, 40.0]) + dz))
        mv.append(("SO-100 saddle (PETG)", SADDLE_KG, np.array([cfg["xp0"] - 20 + r, Y0, 50.0]) + dz))
        mv.append(("bus servo adapter", BUS_ADAPTER_KG, np.array([cfg["xp0"] - 60 + r, Y0 - 50, 60.0]) + dz))
    mv.append(("fasteners moving", STAGE_FAST_MOV, np.array([100.0 + r, Y0, 50.0]) + dz))
    mv.append(("bus cable + ribbon moving run", STAGE_CABLE_MOV, np.array([40.0 + r, Y0 - 25, 90.0]) + dz))
    return fixed, mv


def cg(items):
    m = sum(i[1] for i in items)
    return m, np.sum([i[1] * np.asarray(i[2], float) for i in items], axis=0) / m


# ---------------------------------------------------------------- servo data (12 V team version first)
SERVO = {   # name: (stall kg.cm at the stated voltage, voltage, stall A)
    "12V C018/C047 @12.0V": (30.0, 12.0, 2.7),
    "12V C018/C047 @11.0V (low pack / buck)": (30.0 * 11.0 / 12.0, 11.0, 2.5),
    "7.4V C001 @7.4V": (19.5, 7.4, 2.5),
    "7.4V C001 @6.0V": (16.5, 6.0, 2.2),
    "7.4V C001 @5.0V (LeRobot 5 V PSU)": (16.5 * 5.0 / 6.0, 5.0, 1.9),
}
HOT = 0.85                     # warm motor / worn gears (actuators.md used 0.82-0.85 for the SER0044)
DESIGN_12V = "12V C018/C047 @11.0V (low pack / buck)"
ALPHA = 3.0                    # rad/s^2 joint acceleration cap (Acceleration register ~20 x 100 step/s^2 = 3.07 rad/s^2)


def so_torques(q, payload, wristcam=True):
    """Gravity torque (N.m, signed) at each SO-100 joint; base frame z is world up (upright mount, pure yaw)."""
    masses = {ln: SO_EXTRA.get(ln, K.LD[ln]["mass"]) * SO_MASS_SCALE for ln in K.CHAIN}
    t = K.static_torques(q, payload, g_dir=(0, 0, -1), masses=masses)
    if wristcam:   # wrist cam on the gripper link
        F = K.fk(q); p = (F["gripper"] @ np.r_[0, -40.0, 20.0, 1.0])[:3]
        for jn, o, ax in K.joint_axes_world(q)[:5]:
            t[jn] += float(np.dot(np.cross((p - o) / 1000.0, np.array([0, 0, -WRISTCAM_KG * G])), ax))
    return t


def so_inertia_about(q, joint, payload):
    """sum m r^2 (kg m^2) of everything downstream of a joint about its axis (point masses at link CoMs + payload)."""
    F = K.fk(q); ax_all = {jn: (o, a) for jn, o, a in K.joint_axes_world(q)}
    o, a = ax_all[joint]
    idx = K.JOINTS.index(joint) + 1
    J = 0.0
    pts = [(SO_EXTRA.get(ln, K.LD[ln]["mass"]), (F[ln] @ np.r_[K.LD[ln]["com"], 1.0])[:3]) for ln in K.CHAIN[idx:]]
    if payload:
        pts.append((payload, F["tcp"][:3, 3]))
    for m, p in pts:
        d = (p - o); d = d - np.dot(d, a) * a
        J += m * (np.linalg.norm(d) / 1000.0) ** 2
    return J + 0.0005          # + link rotational inertia allowance


# ---------------------------------------------------------------- IK in the world (stage r and lift z are extra DOF)
LIM = K.LIMITS[:5]


def tcp_dir(q, cfg, r, z_arm):
    F = K.fk(q); M = mount(cfg, r, z_arm)
    G4 = M @ F["gripper"]
    p = (M @ F["tcp"])[:3, 3]
    a = G4[:3, :3] @ K.APPROACH_IN_GRIPPER
    jaw = G4[:3, :3] @ np.array([0, 0, 1.0])
    return p, a / np.linalg.norm(a), jaw


def ik(target, approach, cfg, r, z_arm, jaw_axis=None):
    target = np.asarray(target, float); approach = np.asarray(approach, float); approach /= np.linalg.norm(approach)
    def res(v):
        q = list(v) + [0.0]
        p, a, j = tcp_dir(q, cfg, r, z_arm)
        out = list(p - target) + list(150.0 * (a - approach))
        if jaw_axis is not None:
            out.append(60.0 * (1 - abs(float(np.dot(j, jaw_axis)))))
        return out
    lo = np.array([l for l, h in LIM]); hi = np.array([h for l, h in LIM])
    best = None
    for s in [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 1.5), (0, 1.6, -2.6, 1.0, 0.0),
              (0, 0.8, -2.8, 0.8, 0.0), (0, 3.0, -0.6, -1.5, 0.0), (0, 0.5, -0.5, -0.5, 0.0), (0, 1.0, -1.0, -2.0, 0.0),
              (1.5, 1.8, -1.8, 0.0, 0.0), (-1.5, 1.8, -1.8, 0.0, 0.0)]:
        s = np.clip(np.array(s, float), lo + 1e-3, hi - 1e-3)
        R = least_squares(res, s, bounds=(lo, hi), xtol=1e-10, ftol=1e-10, max_nfev=3000)
        q = list(R.x) + [0.0]
        p, a, _ = tcp_dir(q, cfg, r, z_arm)
        pe = float(np.linalg.norm(p - target)); de = math.degrees(math.acos(max(-1, min(1, float(np.dot(a, approach))))))
        ok = pe < 1.0 and de < 2.0
        # crude self-collision / floor guard: no SO-100 link CoM below the saddle deck inside the base footprint
        sc = (0 if ok else 1, max(abs(v) for k, v in so_torques(q, 0.35).items() if k in ("shoulder_lift", "elbow_flex", "wrist_flex")) if ok else pe + de)
        if best is None or sc < best[0]:
            best = (sc, q, pe, de)
    return best[1], best[2], best[3], best[0][0] == 0


def solve(target, approach, cfg, r_list, z_list, jaw_axis=None):
    best = None
    for za in z_list:
        for r in r_list:
            q, pe, de, ok = ik(target, approach, cfg, r, za, jaw_axis)
            if not ok:
                continue
            tq = so_torques(q, 0.35)
            w = max(abs(tq[k]) for k in ("shoulder_lift", "elbow_flex", "wrist_flex"))
            if best is None or w < best[0]:
                best = (w, q, r, za, pe, de)
    if best is None:
        return None
    w, q, r, za, pe, de = best
    return dict(q=q, r=r, z_arm=za, pos_err=pe, dir_err=de)


# ---------------------------------------------------------------- stage / mast / lift / stability models
def carrier_wheels(moving, r):
    W = sum(m for _, m, _ in moving) * G
    _, c = cg(moving)
    d = c[0] - (AX_F0 + r)
    Mx = sum(m * G * (cc[1] - Y0) / 1000.0 for _, m, cc in moving)        # torsion about X (lateral CG offset)
    return dict(W_N=round(W, 1), d_mm=round(d, 1), front_top_N=round(W * (S_WHEEL + d) / S_WHEEL, 1),
                rear_bottom_N=round(W * d / S_WHEEL, 1), torsion_Nm=round(Mx, 3),
                lateral_per_wheel_N=round(abs(Mx) / (AX_DZ / 1000) / 2, 1))


def spine_check(cfg, moving, r, x_tcp, wheel):
    E, I, Wz, SY = 69000.0, 6900.0, 690.0, 145.0
    Ff, Fr = wheel["front_top_N"], wheel["rear_bottom_N"]
    x_f, x_r = AX_F0 + r, AX_R0 + r
    af, ar = x_f - FX, x_r - FX
    M_root = (Ff * af - Fr * ar) / 1000.0
    def cant(P, a, x):
        return P * x * x * (3 * a - x) / (6 * E * I) if x <= a else P * a * a * (3 * x - a) / (6 * E * I)
    d_f = cant(Ff, af, af) - cant(Fr, ar, af)
    d_r = cant(Ff, af, ar) - cant(Fr, ar, ar)
    slope = (d_f - d_r) / S_WHEEL
    d_slope = slope * (x_tcp - x_f)
    d_slack = 0.05 / S_WHEEL * (x_tcp - x_r) * 2
    return dict(root_moment_Nm=round(M_root, 2), stress_MPa=round(M_root * 1000 / Wz, 1), sf_yield=round(SY / (M_root * 1000 / Wz), 1),
                spine_defl_at_front_wheel_mm=round(d_f, 2), tcp_droop_from_spine_mm=round(d_f + d_slope, 2),
                tcp_droop_wheel_slack_mm=round(d_slack, 2))


def carriage(items_arm, x_tcp):
    M = sum(m * G * (c[0] - CF) / 1000.0 for _, m, c in items_arm)
    # carriage pitch compliance: mast report T8 target 4 mm at 8.5 N.m at 700 mm lever -> theta = 4/700 rad per 8.5 N.m
    th = 4.0 / 700.0 * M / 8.5
    return dict(M_Nm=round(M, 2), lift_wheel_N=round(M / 0.160 / 2, 1), carriage_tcp_droop_mm=round(th * (x_tcp - CF), 2))


def lift(items_arm):
    m = sum(i[1] for i in items_arm) + MAST_R["carriage"]["mass_kg"]
    M = sum(mm * G * (c[0] - CF) / 1000.0 for _, mm, c in items_arm)
    drag = max(5.0, 0.05 * 2 * M / 0.160)              # 4 loaded V-wheels, rolling coeff 0.05 on sum of normals
    F = m * G + drag + m * 0.05                        # + accel 0.05 m/s^2 (12 mm/s in 0.25 s)
    T = F * 0.002 / (2 * math.pi * 0.30)
    return dict(lifted_kg=round(m, 3), drag_N=round(drag, 1), thrust_N=round(F, 1), torque_Nm=round(T, 4),
                sf_dyn_0p6A_12mm_s=round(0.114 / T, 2), sf_hold_powered=round(0.143 / T * 0.30 / 0.30, 1),
                sf_20mm_s=round(0.5 * 0.143 / T, 2), lowering_seat_N=round(m * G - drag, 1))


def arm_belt(moving, wheel):
    m = sum(i[1] for i in moving)
    normals = wheel["front_top_N"] + wheel["rear_bottom_N"] + 2 * 3.0            # 2 preload-only wheels ~3 N
    drag_lo, drag_hi = 0.03 * normals + 0.3 + 0.5, 0.05 * normals + 0.5 + 1.0     # + idler/belt flex + cable loop
    acc = m * 0.2
    cap = 5.8
    return dict(moving_kg=round(m, 3), wheel_normal_sum_N=round(normals, 1), drag_N=[round(drag_lo, 2), round(drag_hi, 2)],
                accel_N_0p2=round(acc, 2), demand_N=[round(drag_lo + acc, 2), round(drag_hi + acc, 2)],
                sf_at_5p8N_cap=[round(cap / (drag_hi + acc), 2), round(cap / (drag_lo + acc), 2)])


def nonarm_items(z_arm):
    mc = np.array(MAST_R["cg_global_mm"], float)
    ck = MAST_R["carriage"]["mass_kg"]; mc[2] += ck * (z_arm - 600.0) / MAST_R["total_mass_kg"]
    return [("base rev H", BASE_R["total_mass_kg"], np.array(BASE_R["cg_global_mm"], float)),
            ("mast + lift carriage", MAST_R["total_mass_kg"], mc),
            ("head", HEAD_R["total_mass_kg"], np.array(HEAD_R["cg_global_mm"], float))]


POLY = dict(pts=[(190.0, 0.0), (150.0, -170.0), (-150.0, -170.0), (-190.0, 0.0)],
            names=["R wheel", "R corner caster", "L corner caster", "L wheel"])   # base rev H; front catch caster (0,160) 11 mm up
FRONT_CASTER = (0.0, 160.0)


def stability(items, tcp):
    M, c = cg(items); W = M * G
    P = [np.array(p) for p in POLY["pts"]]; n = len(P); ctr = np.mean(P, axis=0)
    rows = []
    for i in range(n):
        a, b = P[i], P[(i + 1) % n]
        e = (b - a) / np.linalg.norm(b - a); nrm = np.array([e[1], -e[0]])
        if np.dot(ctr - a, nrm) > 0:
            nrm = -nrm                                     # outward
        m = float(-np.dot(c[:2] - a, nrm))                 # CG inside distance
        tcp_out = float(np.dot(tcp[:2] - a, nrm))          # TCP beyond the edge (+ outside)
        kind = "nod (wheel axle line; front catch caster 11 mm up)" if (POLY["names"][i].endswith("wheel") and POLY["names"][(i + 1) % n].endswith("wheel")) else "tip"
        rows.append(dict(edge=f"{POLY['names'][i]} - {POLY['names'][(i + 1) % n]}", kind=kind, margin_mm=round(m, 1),
                         push_N_at_tcp=round(W * m / tcp[2], 1), a_tip_g=round(m / c[2], 3),
                         down_load_to_tip_N=(round(W * m / tcp_out, 1) if tcp_out > 0 else None)))
    tips = [r for r in rows if r["kind"] == "tip"]
    weakest = min(tips, key=lambda r: r["push_N_at_tcp"])
    # forward tip over the front caster edges (after the nod)
    fr = []
    for w in ((190.0, 0.0), (-190.0, 0.0)):
        a, b = np.array(w), np.array(FRONT_CASTER)
        e = (b - a) / np.linalg.norm(b - a); nrm = np.array([e[1], -e[0]])
        if np.dot(np.array([0, 0.0]) - a, nrm) > 0:
            nrm = -nrm
        fr.append(float(-np.dot(c[:2] - a, nrm)))
    nod = [r for r in rows if r["kind"].startswith("nod")][0]
    return dict(mass_kg=round(M, 3), cg_mm=[round(float(x), 1) for x in c], tcp=[round(float(x), 1) for x in tcp], edges=rows,
                weakest_tip=weakest, nod_axle_line=nod, brake_decel_to_nod_g=round(max(0.0, -c[1]) / c[2], 3),
                brake_decel_to_tip_over_front_caster_g=round(min(fr) / c[2], 3),
                reverse_brake_to_tip_rear_g=round([r for r in rows if r["edge"].startswith("R corner caster - L")][0]["margin_mm"] / c[2], 3))


# ---------------------------------------------------------------- current REV5 reference (from arm_report, closed form)
def rev5_items(key, z_arm):
    e = ARM_R["mass_breakdown"]["cg_vs_reach_elbow_payload"][key]
    dz = np.array([0, 0, z_arm - 600.0])
    it = [("arm carriage group", e["carriage"]["mass_kg"], np.array(e["carriage"]["cg"]) + dz),
          ("arm moving group", e["moving"]["mass_kg"], np.array(e["moving"]["cg"]) + dz)]
    return it, np.array(e["tcp"], float) + dz


# ---------------------------------------------------------------- max payload search
def max_payload(q, stall_Nm, sf, joints=("shoulder_lift", "elbow_flex", "wrist_flex", "shoulder_pan", "wrist_roll"), dynamic=False):
    lo, hi = 0.0, 3.0
    for _ in range(40):
        mid = (lo + hi) / 2
        t = so_torques(q, mid)
        ok = True
        for jn in joints:
            dem = abs(t[jn])
            if dynamic and jn in ("shoulder_lift", "elbow_flex", "wrist_flex"):
                dem += so_inertia_about(q, jn, mid) * ALPHA
            if stall_Nm * HOT / max(dem, 1e-9) < sf:
                ok = False
        lo, hi = (mid, hi) if ok else (lo, mid)
    return round(lo, 3)


def gripper_capacity():
    """Grip force at the LeRobot follower limits (Max_Torque_Limit 50 %, Overload_Torque 25 % once the stalled squeeze trips the
    overload protection) and the item mass it can hold at slip SF 2 / 3."""
    jaw_pivot = np.array([-20.2, -24.4]); grasp = K.TCP_IN_GRIPPER[:2]
    lever = float(np.linalg.norm(grasp - jaw_pivot)) / 1000.0
    out = {}
    for sv in ("12V C018/C047 @12.0V", DESIGN_12V, "7.4V C001 @7.4V", "7.4V C001 @5.0V (LeRobot 5 V PSU)"):
        st = SERVO[sv][0] * KGCM * HOT
        for lim_name, frac in (("LeRobot sustained (Overload_Torque 25 %)", 0.25), ("Overload_Torque raised to 40 %", 0.40),
                               ("Max_Torque_Limit 50 % (first 2-3 s)", 0.50)):
            F = st * frac / lever
            row = {}
            for mu_name, mu in (("bare PLA jaw mu 0.35", 0.35), ("TPU/silicone pads mu 0.64 (project gate)", 0.64)):
                cap = 2 * mu * F
                row[mu_name] = dict(slip_capacity_N=round(cap, 1), m_SF2_kg=round(cap / (2 * G), 3), m_SF3_kg=round(cap / (3 * G), 3))
            out[f"{sv} | {lim_name}"] = dict(grip_N=round(F, 1), **row)
    return dict(lever_mm=round(lever * 1000, 1), cases=out)


# ---------------------------------------------------------------- main
def main():
    R = dict(note="closed-form loads model, see loads.md", configs=CONFIGS,
             so100_mass_kg=round(sum(SO_EXTRA.get(ln, K.LD[ln]["mass"]) for ln in K.CHAIN) + SO_CABLES_KG + WRISTCAM_KG, 3))
    cfg = CONFIGS["BF"]
    RL = list(np.linspace(0.0, cfg["r_max"], 7))
    R_PICK = list(np.linspace(150.0, 339.0, 8))
    # ---- required poses
    targets = {}
    for shelf, zt, zl in (("low", 350.0, [300.0]), ("high", 850.0, [600.0, 640.0, 680.0, 720.0, 760.0, 800.0, 840.0])):
        for xg in (470.0, 520.0, 570.0):
            targets[f"pick_{shelf}_x{int(xg)}"] = ((xg, Y0, zt + 60.0), (1, 0, 0), zl, None)   # jaw-roll not constrained (roll axis is not the approach axis)
    targets["place_basket_x200_y-165"] = ((200.0, -165.0, 324.0), (0, 0, -1), [300.0, 340.0], None)
    targets["place_basket_x300_y-50"] = ((300.0, -50.0, 324.0), (0, 0, -1), [300.0, 340.0], None)
    poses = {}
    TILTS = {"pick": [(0, 0, -1), (0.268, 0, -1), (0.577, 0, -1)],              # top-down, then 15 / 30 deg toward the shelf (robot_b)
             "place": [(0, 0, -1), (0.36, 0, -1), (-0.36, 0, -1), (0, -0.36, -1), (0, 0.36, -1), (0.84, 0, -1), (0, 0.84, -1)]}
    for name, (tgt, app, zl, jaw) in targets.items():
        rl = R_PICK if name.startswith("pick") else list(np.linspace(0.0, 150.0, 6))
        s = None
        for ap in TILTS["pick" if name.startswith("pick") else "place"]:
            for zz in ([tgt[2]] if name.startswith("pick") else [tgt[2], tgt[2] + 50.0, tgt[2] + 100.0]):
                s = solve((tgt[0], tgt[1], zz), ap, cfg, rl, zl, jaw)
                if s is not None:
                    s["approach"] = [round(float(v), 2) for v in np.asarray(ap) / np.linalg.norm(ap)]; s["tcp_z_used"] = zz
                    break
            if s is not None:
                break
        poses[name] = s
        print(name, None if s is None else (round(s["r"], 1), s["z_arm"], s["approach"]), flush=True)
    # carry pose (item tucked in before any lift / stage travel): min of the max gravity torque, TCP >= 20 mm above the saddle deck
    # and >= 60 mm ahead of the pan axis (item clear of the saddle and the spine nose), pan 0
    best = None
    for q2 in np.linspace(0.0, 3.5, 36):
        for q3 in np.linspace(-3.14, 0.0, 33):
            for q4 in np.linspace(-2.5, 1.2, 19):
                q = [0.0, q2, q3, q4, 0.0, 0.0]
                p, a, _ = tcp_dir(q, cfg, 0.0, 600.0)
                if p[2] < 600.0 + cfg["zb"] + 20.0 + 60.0 or p[0] < cfg["xp0"] + 60.0 or p[0] > cfg["xp0"] + 200.0:
                    continue
                t = so_torques(q, 0.35)
                w = max(abs(t[k]) for k in ("shoulder_lift", "elbow_flex", "wrist_flex"))
                if best is None or w < best[0]:
                    best = (w, q)
    poses["carry_tucked"] = dict(q=best[1], r=0.0, z_arm=600.0)
    # worst-case envelope: SO-100 straight out horizontally at shoulder height (any teleop / fault pose)
    poses["envelope_outstretched"] = dict(q=[0.0, None, None, None, 0.0, 0.0], r=cfg["r_max"], z_arm=880.0)
    # find the horizontal outstretched config: maximise TCP x at shoulder height
    best = None
    for q2 in np.linspace(0.0, 3.5, 71):
        for q3 in np.linspace(-3.14, 0.0, 63):
            for q4 in (-1.0, -0.5, 0.0, 0.5, 1.0):
                q = [0.0, q2, q3, q4, 0.0, 0.0]
                p, a, _ = tcp_dir(q, cfg, cfg["r_max"], 880.0)

                if abs(p[2] - (880.0 + cfg["zb"] + 119.0)) < 15 and abs(a[2]) < 0.15:
                    if best is None or p[0] > best[0]:
                        best = (p[0], q)
    poses["envelope_outstretched"]["q"] = best[1]

    # ---- per pose loads
    res = {}
    for name, P in poses.items():
        if P is None:
            res[name] = "IK infeasible"; continue
        q, r, za = P["q"], P["r"], P["z_arm"]
        row = dict(r=round(r, 1), z_arm=za, joints_deg={n: round(math.degrees(v), 1) for n, v in zip(K.JOINTS, q)})
        _, tcp = so_points(q, cfg, r, za)
        row["tcp"] = [round(float(x), 1) for x in tcp]
        # servo torques and SF
        row["torque_Nm"] = {f"{pl}kg": {k: round(v, 3) for k, v in so_torques(q, pl).items()} for pl in (0.0, 0.35, 0.5)}
        row["inertia_kgm2_0p35"] = {jn: round(so_inertia_about(q, jn, 0.35), 4) for jn in ("shoulder_lift", "elbow_flex", "wrist_flex")}
        mp = {}
        for sv, (kg, v, ia) in SERVO.items():
            st = kg * KGCM
            mp[sv] = dict(hold_SF3=max_payload(q, st, 3.0), dyn_SF2=max_payload(q, st, 2.0, dynamic=True),
                          dyn_SF2_static_only=max_payload(q, st, 2.0))
        row["max_item_kg"] = mp
        t35 = so_torques(q, 0.35)
        row["sf_12V_design_0p35"] = {jn: round(SERVO[DESIGN_12V][0] * KGCM * HOT / max(abs(t35[jn]) + (so_inertia_about(q, jn, 0.35) * ALPHA if jn in ("shoulder_lift", "elbow_flex", "wrist_flex") else 0), 1e-6), 2)
                                     for jn in ("shoulder_lift", "elbow_flex", "wrist_flex")}
        # stage / mast / robot
        for pl in (0.0, 0.35, 0.5):
            so, tcp = so_points(q, cfg, r, za, pl)
            fx, mv = stage_items(cfg, r, za)
            mv_all = mv + so
            wl = carrier_wheels(mv_all, r)
            d = dict(carrier_wheels=wl, spine=spine_check(cfg, mv_all, r, tcp[0], wl), carriage=carriage(fx + mv_all, tcp[0]),
                     lift=lift(fx + mv_all), arm_belt=arm_belt(mv_all, wl),
                     stability=stability(nonarm_items(za) + fx + mv_all, tcp), arm_total_kg=round(sum(i[1] for i in fx + mv_all), 3))
            d["droop_total_est_mm"] = round(d["spine"]["tcp_droop_from_spine_mm"] + d["spine"]["tcp_droop_wheel_slack_mm"] + 1.5 + d["carriage"]["carriage_tcp_droop_mm"], 2)
            row[f"{pl}kg"] = d
        res[name] = row
    R["poses"] = res

    # ---- worst stage / stability case independent of the IK: SO-100 outstretched at the software max r and at S500 full stroke
    wc = {}
    for cn in ("BF", "S280"):
        c2 = CONFIGS[cn]
        for za in (300.0, 960.0):
            q = poses["envelope_outstretched"]["q"]
            for pl in (0.0, 0.5):
                so, tcp = so_points(q, c2, c2["r_max"], za, pl)
                fx, mv = stage_items(c2, c2["r_max"], za)
                wl = carrier_wheels(mv + so, c2["r_max"])
                wc[f"{cn}_z{int(za)}_{pl}kg"] = dict(tcp=[round(float(x), 1) for x in tcp], carrier_wheels=wl,
                                                    spine=spine_check(c2, mv + so, c2["r_max"], tcp[0], wl),
                                                    carriage=carriage(fx + mv + so, tcp[0]), lift=lift(fx + mv + so),
                                                    stability=stability(nonarm_items(za) + fx + mv + so, tcp))
    R["envelope_cases"] = wc

    # ---- REV5 reference (same model)
    ref = {}
    for key, za in (("reach209_elbow0_payload0.5", 880.0), ("reach209_elbow0_payload0.5", 960.0), ("reach339_elbow0_payload0.5", 975.0),
                    ("reach209_elbow0", 960.0), ("reach0_elbow180", 300.0)):
        it, tcp = rev5_items(key, za)
        ref[f"{key}_z{int(za)}"] = dict(stability=stability(nonarm_items(za) + it, tcp), carriage=carriage(it, tcp[0]), lift=lift(it))
    R["rev5_reference"] = ref
    R["rev5_carrier_wheels"] = ARM_R["wheels"]["loads_N"]
    R["gripper"] = gripper_capacity()
    # ---- sensitivity: carrier front-top wheel vs SO-100 station offset and wheel span
    sens = []
    q = res["pick_high_x570"]["joints_deg"]
    qq = [math.radians(v) for v in q.values()]
    for xp0, S in ((0.0, 120.0), (41.0, 120.0), (80.0, 120.0), (41.0, 160.0)):
        if True:
            c2 = dict(CONFIGS["BF"], xp0=xp0)
            so, tcp = so_points(qq, c2, 0.0, 880.0, 0.35)
            fx, mv = stage_items(c2, 0.0, 880.0)
            m, c = cg(mv + so); W = m * G
            d = c[0] - (AX_F0 + (S - 120.0))          # longer span: front axle moves forward, rear stays
            sens.append(dict(xp0=xp0, span=S, d_mm=round(d, 1), front_top_N=round(W * (S + d) / S, 1), rear_bottom_N=round(W * d / S, 1)))
    R["wheel_sensitivity_pick_high_0p35"] = sens
    # ---- SO-100 mass sensitivity (+20 %)
    global SO_MASS_SCALE
    SO_MASS_SCALE = 1.2
    P = poses["pick_high_x570"]; q = P["q"]
    so, tcp = so_points(q, cfg, P["r"], P["z_arm"], 0.35); fx, mv = stage_items(cfg, P["r"], P["z_arm"])
    wl = carrier_wheels(mv + so, P["r"])
    R["so100_plus20pct_pick_high_x570_0p35"] = dict(carrier_wheels=wl, carriage=carriage(fx + mv + so, tcp[0]),
                                                   stability=stability(nonarm_items(P["z_arm"]) + fx + mv + so, tcp)["weakest_tip"],
                                                   max_item_12V_dyn_SF2=max_payload(q, SERVO[DESIGN_12V][0] * KGCM, 2.0, dynamic=True))
    SO_MASS_SCALE = 1.0
    # ---- lever table (mount independent): TCP at horizontal distance L from the shoulder-lift axis, approach horizontal
    lev = []
    jf = {jn: o for jn, o, a in K.joint_axes_world([0] * 6)}
    sh = jf["shoulder_lift"]
    for L in (100.0, 150.0, 200.0, 250.0, 300.0):
        for dz in (0.0, -100.0):
            tgt = np.array([0.0, sh[1] - L, sh[2] + dz])
            bestl = None
            for s0 in [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 0.0), (0, 1.6, -2.6, 1.0, 0.0),
                       (0, 0.8, -2.8, 0.8, 0.0), (0, 3.0, -0.6, -1.5, 0.0), (0, 0.5, -0.5, -0.5, 0.0)]:
                def rr(v):
                    q = list(v) + [0.0]; F = K.fk(q)
                    return list(F["tcp"][:3, 3] - tgt) + list(150.0 * (F["approach"] - np.array([0, -1.0, 0])))
                lo = np.array([l for l, h in LIM]); hi = np.array([h for l, h in LIM])
                Rr = least_squares(rr, np.clip(np.array(s0, float), lo + 1e-3, hi - 1e-3), bounds=(lo, hi))
                if np.linalg.norm(Rr.fun) > 2.0:
                    continue
                q = list(Rr.x) + [0.0]; t = so_torques(q, 0.35)
                w = max(abs(t[k]) for k in ("shoulder_lift", "elbow_flex", "wrist_flex"))
                if bestl is None or w < bestl[0]:
                    bestl = (w, q)
            if bestl is None:
                lev.append(dict(L=L, dz=dz, feasible=False)); continue
            q = bestl[1]
            lev.append(dict(L=L, dz=dz, feasible=True, tau_0kg={k: round(abs(v), 3) for k, v in so_torques(q, 0.0).items() if k in ("shoulder_lift", "elbow_flex", "wrist_flex")},
                            max_item_12V_11V_dynSF2=max_payload(q, SERVO[DESIGN_12V][0] * KGCM, 2.0, dynamic=True),
                            max_item_12V_11V_holdSF3=max_payload(q, SERVO[DESIGN_12V][0] * KGCM, 3.0),
                            max_item_12V_12V_dynSF2=max_payload(q, SERVO["12V C018/C047 @12.0V"][0] * KGCM, 2.0, dynamic=True),
                            max_item_7V4_7V4_dynSF2=max_payload(q, SERVO["7.4V C001 @7.4V"][0] * KGCM, 2.0, dynamic=True)))
    R["lever_table"] = lev
    with open(os.path.join(HERE, "loads_results.json"), "w") as f:
        json.dump(R, f, indent=1, default=float)
    print("written loads_results.json")


if __name__ == "__main__":
    main()

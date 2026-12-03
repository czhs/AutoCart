"""Variant A analysis: SO-100 reach (FK/IK from the vendor URDF), shelf/basket poses, joint torques vs STS3215, mast-position
sweep, mass/CG, tip margin and carriage moment vs the current design. Writes results_A.json + poses_A.json next to this file.

Run:  python3 analysis_A.py        (~3-5 min on the Mac; numpy/scipy/trimesh only, no CadQuery)
"""
import os, sys, json, math, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layout_A as L          # noqa: E402
K = L.K

T0 = time.time()
G = 9.81
RES = {}

# ---------------------------------------------------------------- STS3215 data (sources in report.md section 1)
SERVO = {
    "7.4V (C001, 1/345)": dict(stall_Nm=19.5 * 0.0981, stall_6V_Nm=16.5 * 0.0981, rated_Nm=None, supply="7.4 V (buck)"),
    "12V (C047/C018 class, 1/345)": dict(stall_Nm=30.0 * 0.0981, rated_Nm=10.0 * 0.0981, supply="12 V (DFR1015 12 V setting)"),
}
SERVO["7.4V (C001, 1/345)"]["rated_Nm"] = SERVO["7.4V (C001, 1/345)"]["stall_Nm"] / 3.0     # assumption: same 1/3 ratio as the 12 V part
HOT = 0.8                                                                               # thermal / low-supply derate on stall

# ---------------------------------------------------------------- arm sample points for clearance checks
import trimesh  # noqa: E402
PTS = {}
for ln, meshes in K.link_meshes().items():
    pts = []
    for mf, kind in meshes:
        v = trimesh.load(os.path.join(K.ASSETS, mf)).vertices * 1000.0
        step = max(1, len(v) // 600)
        pts.append(v[::step])
    PTS[ln] = np.vstack(pts) if pts else np.zeros((0, 3))
BASE_BOX_B = (PTS["base"].min(0), PTS["base"].max(0))


def arm_points_world(q, z_arm, links=("shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw")):
    F = K.fk(q)
    out = []
    for ln in links:
        P = PTS[ln]
        Pw = (F[ln][:3, :3] @ P.T).T + F[ln][:3, 3]
        out.append(Pw)
    W = np.vstack(out)
    return W + (L.base_T(z_arm)[:3, 3])


def tcp_world(q, z_arm):
    return L.to_W(K.tcp(q), z_arm)


def torques(q, payload):
    t = K.static_torques(q, payload_kg=payload, masses=K.MASS_OVERRIDE)
    return {k: round(abs(v), 3) for k, v in t.items()}


def ik_world(target_w, z_arm, approach_w, roll):
    tb = L.to_B(target_w, z_arm)
    q, pe, de = K.ik(tb, approach=L.dir_B(approach_w), roll=roll, w_dir=40.0)
    return q, pe, de


HORIZ_ROLL = -math.pi / 2          # jaws close horizontally (along world Y) with a horizontal +X approach


# ---------------------------------------------------------------- 1. reach envelope (radial, vs height above the mount face)
def radial_envelope():
    env = {}
    for name, ap in (("horizontal", [0, -1, 0]), ("down_45", [0, -0.7071, -0.7071]), ("down_90", [0, 0, -1])):
        rows = []
        for h in range(-200, 351, 50):
            feas = []
            for r in range(0, 461, 10):
                q, pe, de = K.ik(L.PAN_IN_B + np.array([0, -r, h]), approach=ap)
                if pe < 1.0 and de < 2.0:
                    feas.append(r)
            rows.append(dict(h=h, r_min=min(feas) if feas else None, r_max=max(feas) if feas else None))
        env[name] = rows
    return env


RES["radial_envelope_mm_from_pan_axis"] = radial_envelope()
R_MAX_H = max(r["r_max"] or 0 for r in RES["radial_envelope_mm_from_pan_axis"]["horizontal"])
print("envelope done", round(time.time() - T0), "s; horizontal r_max", R_MAX_H)

# ---------------------------------------------------------------- 2. mast / pan-axis position sweep (why the boom)
def sweep_pan_x():
    rows = []
    need = L.SHELF_FACE_X + max(L.ITEM_DEPTHS)
    for label, px in (("direct on carriage, mast at x -165 (pan axis = carriage face + 10 mm plate + 55.5 mm half-base)", -125 + 10 + 55.5),
                      ("boom, pan x 200", 200.0), ("boom, pan x 230", 230.0), ("boom, pan x 260 (CHOSEN)", 260.0),
                      ("boom, pan x 290", 290.0),
                      ("mast moved to the right side rail (x +165), direct mount", 185 + 20 + 10 + 55.5)):
        rows.append(dict(option=label, pan_x=round(px, 1), tcp_x_max_horizontal=round(px + R_MAX_H, 1),
                         deepest_item_x=need, shortfall_mm=round(max(0.0, need - (px + R_MAX_H)), 1),
                         reach_used_at_deepest_item=round((need - px) / R_MAX_H, 2) if need > px else None,
                         robot_plus_x_extent=round(max(328.0, px + 55.5), 1)))
    return rows


RES["pan_x_sweep"] = sweep_pan_x()

# ---------------------------------------------------------------- 3. shelf picks
BOARD_T = 18.0


def clearance_to_shelf(W, board_top):
    """min clearance of arm points past the shelf face to the board below (and the board above for the low shelf)."""
    m = W[:, 0] > L.SHELF_FACE_X
    if not m.any():
        return 999.0, 999.0
    below = float(W[m, 2].min() - board_top)
    above = 999.0
    for bt in L.BOARD_TOPS:
        if bt > board_top:
            above = float((bt - BOARD_T) - W[m, 2].max())
    return below, above


def self_clear(q, z_arm):
    """crude self-collision: wrist/gripper/jaw points vs the SO-100 base box and the boom (world)."""
    W = arm_points_world(q, z_arm, links=("lower_arm", "wrist", "gripper", "jaw"))
    Pb = W - L.base_T(z_arm)[:3, 3]
    lo, hi = BASE_BOX_B
    inside_base = np.all((Pb > lo - 3) & (Pb < hi + 3), axis=1).sum()
    zb = z_arm + L.BOOM_Z_OFF
    in_boom = np.all((W[:, 0] > L.BOOM_X[0]) & (W[:, 0] < L.BOOM_X[1]) & (np.abs(W[:, 1] - L.ARM_Y) < 13) & (np.abs(W[:, 2] - zb) < 13 + L.PLATE_T), axis=0) if False else \
        ((W[:, 0] > L.BOOM_X[0]) & (W[:, 0] < L.BOOM_X[1]) & (np.abs(W[:, 1] - L.ARM_Y) < 13) & (W[:, 2] < zb + 10 + L.PLATE_T + 3) & (W[:, 2] > zb - 13)).sum()
    return int(inside_base), int(in_boom)


def best_pick(board_top, depth, dy, payload=0.35):
    tgt = np.array([L.SHELF_FACE_X + depth, L.ARM_Y + dy, board_top + L.GRASP_DZ])
    best = None
    for z_arm in np.arange(L.Z_ARM[0], L.Z_ARM[1] + 0.1, 12.5):
        h = tgt[2] - (z_arm + L.MOUNT_DZ)
        if h < -60 or h > 320:
            continue
        q, pe, de = ik_world(tgt, z_arm, [1, 0, 0], HORIZ_ROLL)
        if pe > 1.5 or de > 6.0:
            continue
        W = arm_points_world(q, z_arm)
        below, above = clearance_to_shelf(W, board_top)
        if below < 5.0 or above < 5.0:
            continue
        sb, sbm = self_clear(q, z_arm)
        if sb or sbm:
            continue
        tq = torques(q, payload)
        score = tq["shoulder_lift"] + 0.6 * tq["elbow_flex"]
        if best is None or score < best["score"]:
            best = dict(score=score, z_arm=float(z_arm), q=[round(float(v), 4) for v in q], pos_err=round(pe, 2), dir_err=round(de, 2),
                        tcp=[round(float(v), 1) for v in tcp_world(q, z_arm)], h_above_mount=round(float(h), 1),
                        clear_board_below=round(below, 1), clear_board_above=round(above, 1) if above < 900 else None,
                        torque_Nm=tq, torque_Nm_0p5kg=torques(q, 0.5), torque_Nm_empty=torques(q, 0.0),
                        r_from_pan=round(float(math.hypot(tgt[0] - L.PAN_X, tgt[1] - L.PAN_Y)), 1))
    return tgt, best


picks = []
for bt in L.BOARD_TOPS:
    for d in L.ITEM_DEPTHS:
        for dy in (0.0, -100.0, 100.0):
            tgt, b = best_pick(bt, d, dy)
            picks.append(dict(board_top=bt, depth_behind_face=d, dy=dy, target=[round(float(v), 1) for v in tgt], ok=b is not None, best=b))
            print("pick", bt, d, dy, "ok" if b else "FAIL", (b or {}).get("z_arm"), (b or {}).get("torque_Nm"), round(time.time() - T0), "s")
RES["picks"] = picks


# deepest-reach limit at each shelf (how far behind the face can it still grasp, straight out)
def deepest(board_top):
    lo, hi = 150.0, 420.0
    while hi - lo > 5:
        m = (lo + hi) / 2
        _, b = best_pick(board_top, m, 0.0)
        if b:
            lo = m
        else:
            hi = m
    return lo


RES["deepest_grasp_behind_face_mm"] = {str(int(bt)): deepest(bt) for bt in L.BOARD_TOPS}
print("deepest", RES["deepest_grasp_behind_face_mm"], round(time.time() - T0), "s")

# ---------------------------------------------------------------- 4. basket drops (z_arm = lift minimum, gripper pointing down)
DROP_Z = 250.0
drops = []
for (x, y) in ((130.0, -115.0), (175.0, -60.0), (175.0, -175.0), (110.0, -60.0), (110.0, -175.0), (255.0, -185.0), (300.0, -190.0)):
    res = None
    for z_arm in (300.0, 325.0, 350.0):
        for name, ap in (("down_90", [0, 0, -1]), ("down_60_toward_-X", [-0.5, 0, -0.866]), ("down_60_toward_-Y", [0, -0.5, -0.866])):
            q, pe, de = K.ik(L.to_B([x, y, DROP_Z], z_arm), approach=ap, roll=0.0)
            if pe > 1.5 or de > 3.0:
                continue
            sb, sbm = self_clear(q, z_arm)
            W = arm_points_world(q, z_arm)
            rim_clear = float(W[:, 2].min() - L.BIN["z"][1])
            if sb or sbm or rim_clear < 5:
                continue
            res = dict(z_arm=z_arm, approach=name, q=[round(float(v), 4) for v in q], tcp=[x, y, DROP_Z], fingertip_above_rim=round(rim_clear, 1),
                       torque_Nm=torques(q, 0.35))
            break
        if res:
            break
    drops.append(dict(drop_xy=[x, y], ok=res is not None, best=res))
    print("drop", x, y, "ok" if res else "FAIL", round(time.time() - T0), "s")
RES["basket_drops"] = drops


# ---------------------------------------------------------------- 5. stow pose (folded over the basket, pan -90 deg)
def stow_search(z_arm=300.0):
    best = None
    for pan in (-math.pi / 2,):
        for sl in np.linspace(0.0, 3.5, 36):
            for el in np.linspace(-3.14, 0.0, 33):
                for wf in np.linspace(-2.5, 1.2, 19):
                    q = [pan, sl, el, wf, 0.0, 0.0]
                    W = arm_points_world(q, z_arm)
                    if W[:, 2].min() < L.BIN["z"][1] + 10:
                        continue
                    if W[:, 0].max() > 328.0 or W[:, 0].min() < -100.0:
                        continue
                    sb, sbm = self_clear(q, z_arm)
                    if sb or sbm:
                        continue
                    zt = float(W[:, 2].max())
                    if best is None or zt < best[0]:
                        best = (zt, q, W)
    zt, q, W = best
    return dict(z_arm=z_arm, q=[round(float(v), 4) for v in q], top_z=round(zt, 1), x_range=[round(float(W[:, 0].min()), 1), round(float(W[:, 0].max()), 1)],
                y_range=[round(float(W[:, 1].min()), 1), round(float(W[:, 1].max()), 1)], min_z=round(float(W[:, 2].min()), 1),
                torque_Nm=torques(q, 0.0))


RES["stow"] = stow_search()
print("stow", RES["stow"], round(time.time() - T0), "s")

# ---------------------------------------------------------------- 6. named poses for the CAD
def pick_named(bt):
    for p in picks:
        if p["board_top"] == bt and p["depth_behind_face"] == 100.0 and p["dy"] == 0.0 and p["ok"]:
            return p
    return None


POSES = {}
for nm, bt in (("pick_low", 350.0), ("pick_high", 850.0)):
    p = pick_named(bt)
    POSES[nm] = dict(z_arm=p["best"]["z_arm"], q=p["best"]["q"][:5] + [0.55], item=p["target"])   # jaw open on a ~50 mm item
d0 = next(d for d in drops if d["ok"])
POSES["place_basket"] = dict(z_arm=d0["best"]["z_arm"], q=d0["best"]["q"][:5] + [1.0], item=None, drop=d0["drop_xy"])
POSES["stow"] = dict(z_arm=RES["stow"]["z_arm"], q=RES["stow"]["q"], item=None)
json.dump(POSES, open(os.path.join(HERE, "poses_A.json"), "w"), indent=1)


# ---------------------------------------------------------------- 7. torque summary vs STS3215
def sf_table():
    rows = []
    cases = [("pick_low 100 mm deep", pick_named(350.0)), ("pick_high 100 mm deep", pick_named(850.0))]
    for p in picks:
        if p["ok"] and p["depth_behind_face"] == 150.0 and p["dy"] == 0.0:
            cases.append((f"pick {int(p['board_top'])} 150 mm deep (worst)", p))
    for nm, p in cases:
        for pl in (0.35, 0.5):
            t = p["best"]["torque_Nm"] if pl == 0.35 else p["best"]["torque_Nm_0p5kg"]
            for sname, s in SERVO.items():
                worst = max(t, key=lambda k: t[k] if k != "shoulder_pan" else -1)
                rows.append(dict(case=nm, payload_kg=pl, servo=sname, worst_joint=worst, tau_Nm=t[worst],
                                 sf_stall=round(s["stall_Nm"] / t[worst], 2), sf_hot_stall=round(HOT * s["stall_Nm"] / t[worst], 2),
                                 pct_of_rated=round(100 * t[worst] / s["rated_Nm"], 0)))
    return rows


RES["servo_sf"] = sf_table()

# max payload at the worst (deepest) pick for SF 2 on hot stall
def max_payload(p, servo, sf=2.0):
    q = p["best"]["q"]
    lo, hi = 0.0, 3.0
    while hi - lo > 0.005:
        m = (lo + hi) / 2
        t = torques(q, m)
        if max(t["shoulder_lift"], t["elbow_flex"], t["wrist_flex"]) * sf <= HOT * servo["stall_Nm"]:
            lo = m
        else:
            hi = m
    return round(lo, 3)


RES["max_payload_kg_sf2_hot"] = {}
for p in picks:
    if p["ok"] and p["dy"] == 0.0:
        key = f"{int(p['board_top'])}/{int(p['depth_behind_face'])}"
        RES["max_payload_kg_sf2_hot"][key] = {s: max_payload(p, v) for s, v in SERVO.items()}

# ---------------------------------------------------------------- 8. mass / CG / tip / carriage moment
SUPPORT = [(-190.0, 0.0), (190.0, 0.0), (150.0, -170.0), (-150.0, -170.0)]   # wheels + rear corner casters (base already has them)
BASE = (7.162, (3.0, 12.0, 98.0))
HEAD = (0.262, (-155.0, -75.0, 1164.0))


def mast_m(z):
    return (2.236, (-162.0, -132.0, 480.0 + 0.1 * z))


def edges():
    P = SUPPORT
    hull = [P[0], P[3], P[2], P[1]]        # CCW: L wheel -> L rear -> R rear -> R wheel
    E = []
    for i in range(4):
        a, b = np.array(hull[i]), np.array(hull[(i + 1) % 4])
        E.append((a, b))
    names = ["L wheel - L rear caster", "L rear caster - R rear caster", "R rear caster - R wheel", "R wheel - L wheel (axle line, front caster 11 mm up)"]
    return list(zip(names, E))


def stability(items, tcp, label):
    M = sum(m for m, _ in items)
    c = sum(m * np.array(p) for m, p in items) / M
    out = dict(label=label, mass_kg=round(M, 3), cg=[round(float(v), 1) for v in c], edges=[])
    for nm, (a, b) in edges():
        d = b - a; n = np.array([d[1], -d[0]]) / np.linalg.norm(d)     # outward normal for a CCW hull
        margin = float(np.dot(a - c[:2], n))
        push = M * G * margin / 1000.0 / (tcp[2] / 1000.0)
        out["edges"].append(dict(edge=nm, margin_mm=round(margin, 1), push_at_tcp_height_N=round(push, 1)))
    w = min(out["edges"], key=lambda e: e["margin_mm"])
    out["weakest"] = w
    wp = min((e for e in out["edges"] if "axle" not in e["edge"]), key=lambda e: e["push_at_tcp_height_N"])
    out["weakest_push_excl_forward_nod"] = wp
    return out


def arm_module_A(q, z_arm, payload):
    """masses of the Variant-A arm module in world coordinates."""
    m_arm, c_b = K.com_and_mass(q)                    # SO-100 links incl. base 0.15 kg
    items = [(m_arm, tuple(L.to_W(c_b, z_arm)))]
    blen = (L.BOOM_X[1] - L.BOOM_X[0]) / 1000.0
    items += [(0.45 * blen, ((L.BOOM_X[0] + L.BOOM_X[1]) / 2, L.ARM_Y, z_arm + L.BOOM_Z_OFF)),       # 2020 boom ~0.45 kg/m
              (0.10, (-114.0, L.ARM_Y, z_arm)),                                                      # printed root bracket + 4x M5
              (0.06, (L.PAN_X, L.ARM_Y + 10, z_arm + 14)),                                           # mount plate + M3/M5
              (0.06, (L.PAN_X - 40, L.ARM_Y + 20, z_arm + 60)),                                      # wrist cam + mount + bus/USB cable share
              ]
    if payload:
        items.append((payload, tuple(tcp_world(q, z_arm))))
    return items


def arm_module_current(pose):
    """REV4 arm from the integration report (1.477 kg) at its reported CGs; payload at the TCP."""
    z, reach = pose
    if z == 880.0:
        c = (180.0, -90.0, 952.0)
    elif z == 600.0:
        c = (104.0, -89.0, 672.0)
    else:
        c = (40.0, -89.0, 372.0)
    tcp = (260.0 + reach, -110.0, z)
    return [(1.477, c)], tcp


STAB = []
for nm in ("pick_low", "pick_high", "place_basket", "stow"):
    P = POSES[nm]
    for pl in ((0.35, 0.5) if nm.startswith("pick") else (0.0,)):
        items = [BASE, mast_m(P["z_arm"]), HEAD] + arm_module_A(P["q"], P["z_arm"], pl)
        tcp = tcp_world(P["q"], P["z_arm"])
        s = stability(items, tcp, f"A {nm} payload {pl}")
        s["arm_module_kg"] = round(sum(m for m, _ in arm_module_A(P["q"], P["z_arm"], 0.0)), 3)
        STAB.append(s)
for nm, pose in (("current HIGH_REACH (z 880, reach 330)", (880.0, 330.0)), ("current DEFAULT (z 600, reach 150)", (600.0, 150.0)), ("current STOW", (300.0, 0.0))):
    arm_items, tcp = arm_module_current(pose)
    for pl in ((0.5,) if "HIGH" in nm else (0.0,)):
        items = [BASE, mast_m(pose[0]), HEAD] + arm_items + ([(pl, tcp)] if pl else [])
        STAB.append(stability(items, tcp, f"{nm} payload {pl}"))
RES["stability"] = STAB


# carriage moment (about the carriage face plane x = -125) and V-wheel load (pairs 160 mm apart)
def carriage(items):
    Mx = sum(m * G * (p[0] - L.CARRIAGE_FACE_X) / 1000.0 for m, p in items)
    return dict(moment_Nm=round(Mx, 2), per_wheel_N=round(Mx / 0.160 / 2, 1), lifted_kg=round(sum(m for m, _ in items) + 0.30, 3))


CAR = {}
for nm in ("pick_low", "pick_high"):
    P = POSES[nm]
    for pl in (0.35, 0.5):
        CAR[f"A {nm} {pl} kg"] = carriage(arm_module_A(P["q"], P["z_arm"], pl))
ai, tcp = arm_module_current((880.0, 330.0))
CAR["current HIGH_REACH 0.5 kg"] = carriage(ai + [(0.5, tcp)])
RES["carriage"] = CAR
RES["servo_data"] = SERVO
RES["layout"] = dict(PAN_X=L.PAN_X, PAN_Y=L.PAN_Y, BOOM_X=L.BOOM_X, BOOM_LEN=round(L.BOOM_X[1] - L.BOOM_X[0], 1), MOUNT_DZ=L.MOUNT_DZ,
                     SHELF_FACE_X=L.SHELF_FACE_X, so100_base_x=[round(L.PAN_X - 55.5, 1), round(L.PAN_X + 55.5, 1)],
                     so100_base_y=[round(L.PAN_Y - 25.8, 1), round(L.PAN_Y + 70.2, 1)])
RES["so100_link_masses_kg"] = {ln: K.MASS_OVERRIDE.get(ln, K.LD[ln]["mass"]) for ln in K.CHAIN}
RES["runtime_s"] = round(time.time() - T0, 1)
json.dump(RES, open(os.path.join(HERE, "results_A.json"), "w"), indent=1)
print("done", RES["runtime_s"], "s")

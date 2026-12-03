"""Reach / coverage / overlap / mass / torque / tip / lidar numbers for the bimanual two-rail concept.
Box-model collision checks against SO-100 mesh vertices (every 3rd vertex). Writes results.json + poses.json next to this file's
parent (cad/out/bimanual/). Run on gpu-4090:  python bim_study.py
"""
import os, sys, math, json, itertools
import numpy as np
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bim_model as M  # noqa: E402
K = M.K
OUT = os.path.abspath(os.path.join(HERE, ".."))
GRIP_OPEN = 0.6           # jaw angle for a 50 mm item (rad)
STOW_Q = [0.0, 0.10, 0.0, 0.96, 0.0, 0.0]   # spec SO100_STOW_Q_RAD
ROLLS = (0.0, math.pi / 2, -math.pi / 2)
DOWN = np.array([0, 0, -1.0]); PX = np.array([1.0, 0, 0])


def solve(target, approaches, Tb, obstacles, margin=3.0, skip=None, rolls=ROLLS, tol_p=2.0, tol_d=3.0):
    """First feasible (IK within tol, collision-free) over approaches x rolls; returns best by clearance among feasible."""
    best = None
    for a in approaches:
        for r in rolls:
            q, pe, de = M.ik_world(target, a, Tb, roll=r)
            if pe > tol_p or de > tol_d:
                continue
            q = list(q); q[5] = GRIP_OPEN
            ok, clr, off = M.check(q, Tb, obstacles, margin=margin, skip_links_for=skip)
            if ok and (best is None or clr > best["clear"]):
                best = dict(q=[round(v, 4) for v in q], clear=round(clr, 1), approach=[round(v, 3) for v in a], roll=r, pe=round(pe, 2))
        if best is not None and best["clear"] >= margin + 5:
            return best
    return best


# ------------------------------------------------------------------ shelf / table picks
def shelf_pick(board_top, d_in, z_s, x_p, arm=1, item_h=50.0, headroom=None):
    y_a = M.SPINE_Y[arm]; Tb = M.arm_base_T(x_p, y_a, z_s)
    xf = M.SHELF_FACE_X
    obst = M.robot_boxes(z_s, [-40.0, -40.0][:arm] + [x_p] + [-40.0][arm:], arm)
    obst = [b for b in obst if not b["name"].startswith("carrier_") or b["name"] == "carrier_%s" % "AB"[arm]]
    shelf = [M.box((xf, xf + 300), (-500, 500), (board_top - 18 if board_top > 100 else 0, board_top), "shelf_board")]
    if headroom:
        shelf.append(M.box((xf, xf + 300), (-500, 500), (board_top + headroom, board_top + headroom + 18), "board_above"))
    target = np.array([xf + d_in, y_a, board_top + item_h / 2])
    apps = [DOWN] + M.dirs_toward(DOWN, PX, (20, 40, 60, 80)) + [PX]
    return target, solve(target, apps, Tb, obst + shelf, margin=3.0)


def table_place(top_z, d_in, z_s, x_p, arm=1):
    y_a = M.SPINE_Y[arm]; Tb = M.arm_base_T(x_p, y_a, z_s)
    xf = M.SHELF_FACE_X
    obst = M.robot_boxes(z_s, [x_p, x_p], arm)
    table = [M.box((xf, xf + 900), (-500, 500), (top_z - 25, top_z), "table_top")]
    target = np.array([xf + d_in, y_a, top_z + 25 + 3])
    apps = [DOWN] + M.dirs_toward(DOWN, PX, (20, 40, 60))
    return target, solve(target, apps, Tb, obst + table, margin=3.0)


def floor_study():
    res = []
    for board in (25.0, 50.0):
        for d_in in (40.0, 60.0, 100.0):
            best = None
            for x_p in (155.0, 140.0, 120.0, 100.0):
                tgt, s = shelf_pick(board, d_in, M.ZS_RANGE[0], x_p)
                if s and (best is None or s["clear"] > best["sol"]["clear"]):
                    best = dict(x_p=x_p, sol=s, target=tgt.round(1).tolist())
            res.append(dict(board_top=board, d_in=d_in, item_h=50, z_s=M.ZS_RANGE[0], best=best))
    # lowest TCP reachable top-down at the shelf face + 40 (no board), arm fully out
    low = None
    for z in np.arange(10.0, 140.0, 5.0):
        Tb = M.arm_base_T(155.0, M.SPINE_Y[1], M.ZS_RANGE[0])
        obst = M.robot_boxes(M.ZS_RANGE[0], [-40.0, 155.0], 1) + [M.box((M.SHELF_FACE_X, 600), (-500, 500), (-50, 0), "floor")]
        s = solve(np.array([M.SHELF_FACE_X + 40, M.SPINE_Y[1], z]), [DOWN] + M.dirs_toward(DOWN, PX, (30, 60)), Tb, obst, margin=2.0)
        if s:
            low = dict(tcp_z=float(z), sol=s); break
    return res, low


def high_study(board=800.0, headroom=360.0):
    out = []
    for d_in in (60.0, 100.0):
        best = None
        for z_s in np.arange(560.0, 905.0, 20.0):
            for x_p in (155.0, 120.0):
                tgt, s = shelf_pick(board, d_in, z_s, x_p, headroom=headroom)
                if s and (best is None or s["clear"] > best["sol"]["clear"]):
                    best = dict(z_s=float(z_s), x_p=x_p, sol=s, target=tgt.round(1).tolist())
        out.append(dict(board_top=board, d_in=d_in, headroom=headroom, best=best))
    zs_ok = []
    for z_s in np.arange(500.0, 905.0, 20.0):
        tgt, s = shelf_pick(board, 60.0, z_s, 155.0, headroom=headroom)
        if s: zs_ok.append(float(z_s))
    return out, zs_ok


def table_study():
    out = []
    for top in (720.0, 760.0):
        row = dict(top_z=top, depths={})
        for d_in in (50.0, 100.0, 150.0, 200.0, 250.0):
            best = None
            for z_s in (top + 30, top + 60, top + 100, top + 140):
                if z_s > M.ZS_RANGE[1]:
                    continue
                tgt, s = table_place(top, d_in, z_s, 155.0)
                if s and (best is None or s["clear"] > best["sol"]["clear"]):
                    best = dict(z_s=z_s, sol=s)
            row["depths"][str(int(d_in))] = best
        out.append(row)
    return out


# ------------------------------------------------------------------ basket coverage
def bin_cells():
    bx, by = M.BIN["x"], M.BIN["y"]; w = M.BIN["wall"]
    xs = np.linspace(bx[0] + w + 25, bx[1] - w - 25, 6); ys = np.linspace(by[0] + w + 25, by[1] - w - 25, 5)
    return [(float(x), float(y)) for x in xs for y in ys]


def cover_cell(args):
    (cx, cy), arm, z_s = args
    y_a = M.SPINE_Y[arm]
    floor_top = z_s - M.BIN["h"] + M.BIN["wall"]
    tgt = np.array([cx, cy, floor_top + 25.0])
    inward = np.array([cx - (-25.0), cy - y_a, 0.0]); inward[2] = 0
    apps = [DOWN]
    for t in (15, 30, 45):
        for v in (np.array([1, 0, 0.0]), np.array([-1, 0, 0.0]), np.array([0, 1, 0.0]), np.array([0, -1, 0.0])):
            apps += M.dirs_toward(DOWN, v, (t,))
    # slider position: try those that put the pan 60-200 mm (horizontally) from the cell first
    xps = sorted(np.arange(M.XP_RANGE[0], M.XP_RANGE[1] + 1, 15.0), key=lambda xp: abs(math.hypot(cx - xp, cy - y_a) - 140.0))
    for x_p in xps[:8]:
        Tb = M.arm_base_T(float(x_p), y_a, z_s)
        xps_all = [-73.0, -73.0]; xps_all[arm] = float(x_p)
        obst = M.robot_boxes(z_s, xps_all, arm)
        obst = [b for b in obst if b["name"] != "base_deck_laptop_electronics"]
        s = solve(tgt, apps, Tb, obst, margin=3.0, skip={"bin_floor": ()})
        if s:
            return dict(cell=(cx, cy), arm=arm, ok=True, x_p=float(x_p), sol=s)
    return dict(cell=(cx, cy), arm=arm, ok=False)


def coverage(z_s=500.0):
    jobs = [(c, a, z_s) for c in bin_cells() for a in (0, 1)]
    with Pool(8) as p:
        R = p.map(cover_cell, jobs)
    by = {}
    for r in R:
        by.setdefault(tuple(r["cell"]), {})["AB"[r["arm"]]] = r
    cells = []
    for c, d in by.items():
        cells.append(dict(cell=c, A=d["A"]["ok"], B=d["B"]["ok"], xpA=d["A"].get("x_p"), xpB=d["B"].get("x_p"),
                          clrA=d["A"].get("sol", {}) and d["A"]["sol"]["clear"], clrB=d["B"].get("sol", {}) and d["B"]["sol"]["clear"]))
    n = len(cells)
    return dict(n=n, either=sum(c["A"] or c["B"] for c in cells), both=sum(c["A"] and c["B"] for c in cells),
                A=sum(c["A"] for c in cells), B=sum(c["B"] for c in cells), cells=cells, z_s=z_s,
                model="50 mm cube on the bin floor, TCP at mid-height, top-down or 15/30/45 deg tilts, links >= 3 mm from bin walls/"
                      "floor/spines/beam/carriers, slider free; the other arm retracted (x_p -73)")


# ------------------------------------------------------------------ bimanual workspace overlap
def overlap(x_pA=40.0, x_pB=40.0, z_s=500.0, n=120000, vox=25.0):
    rng = np.random.default_rng(1)
    lims = np.array(K.LIMITS[:4])
    sets = []
    for arm, xp in ((0, x_pA), (1, x_pB)):
        Tb = M.arm_base_T(xp, M.SPINE_Y[arm], z_s)
        Q = rng.uniform(lims[:, 0], lims[:, 1], size=(n, 4))
        P = []
        for q in Q:
            P.append((Tb @ K.fk(list(q) + [0, 0])["tcp"])[:3, 3])
        P = np.array(P)
        P = P[P[:, 2] > z_s - M.BIN["h"] + 20]          # above the bin floor
        sets.append(set(map(tuple, np.floor(P / vox).astype(int))))
    inter = sets[0] & sets[1]
    pts = np.array(list(inter)) * vox + vox / 2 if inter else np.zeros((0, 3))
    v = vox ** 3 / 1e6
    zone = pts[(pts[:, 0] > M.BIN["x"][0])] if len(pts) else pts
    return dict(x_p=(x_pA, x_pB), z_s=z_s, voxel_mm=vox, volA_L=round(len(sets[0]) * v, 1), volB_L=round(len(sets[1]) * v, 1),
                overlap_L=round(len(inter) * v, 1),
                overlap_extent=dict(x=[float(pts[:, 0].min()), float(pts[:, 0].max())] if len(pts) else None,
                                    y=[float(pts[:, 1].min()), float(pts[:, 1].max())] if len(pts) else None,
                                    z=[float(pts[:, 2].min()), float(pts[:, 2].max())] if len(pts) else None),
                overlap_over_bin_L=round(sum(1 for p in pts if M.BIN["x"][0] <= p[0] <= M.BIN["x"][1] and M.BIN["y"][0] <= p[1] <= M.BIN["y"][1]) * v, 1),
                overlap_beyond_base_L=round(sum(1 for p in pts if p[0] > 215) * v, 1),
                note="TCP reachability only (no orientation, no collision); both pans 225 mm apart")


# ------------------------------------------------------------------ bimanual box pose
def bimanual_pose(z_s=450.0, box=(70.0, 320.0, 70.0), cx=170.0):
    """Both arms lift ONE long item (320 x 70 x 70, too long for one gripper) top-down, one grasp near each end, jaws across X.
    Item centre over the front of the basket / robot edge."""
    L, W, H = box
    cz = z_s + 130.0
    sols = []
    for arm in (0, 1):
        y_a = M.SPINE_Y[arm]
        tgt = np.array([cx, y_a, cz])
        best = None
        for x_p in (60.0, 80.0, 40.0, 100.0, 20.0, 120.0):
            Tb = M.arm_base_T(x_p, y_a, z_s)
            obst = M.robot_boxes(z_s, [x_p, x_p], arm)
            s = solve(tgt, [DOWN] + M.dirs_toward(DOWN, PX, (15, 30)), Tb, obst, margin=3.0, rolls=(math.pi / 2, -math.pi / 2, 0.0))
            if s:
                s["q"][5] = 0.8
                best = dict(x_p=x_p, sol=s, target=tgt.round(1).tolist()); break
        sols.append(best)
    return dict(z_s=z_s, box=dict(size=box, centre=[cx, M.YC, cz]), arms=sols,
                note="long item 320 x 70 x 70 (too long for one gripper), one top-down grasp 110 mm either side of its centre")


# ------------------------------------------------------------------ mass, CG, torque, tip, lidar
SO100_KG = 0.758 + 0.037 + 0.03   # URDF links (base 0.15 override) + wrist cam + cable

def mass_items(z_s, x_pA, x_pB, qA, qB, basket_kg, held_kg=0.0):
    zc = z_s
    def arm_cg(x_p, arm, q):
        m, c = K.com_and_mass(q)
        Tb = M.arm_base_T(x_p, M.SPINE_Y[arm], z_s)
        return (Tb @ np.r_[c, 1])[:3]
    I = [("base (rev H2 report, minus drawer sled + owned bin 0.45 kg)", 7.389 - 0.45, (9.4, 7.8, 96.2), "static"),
         ("2 masts 2040x1000 (0.95 kg/m) + feet/L-brackets", 2 * 0.95 + 0.30, (-185.0, -12.5, 560.0), "static"),
         ("top crossbar 2020x275 + 2 top blocks + 4x 608", 0.14 + 0.20, (-185.0, -12.5, 1060.0), "static"),
         ("2 lift NEMA17 at the top (0.28 each) + couplers", 2 * 0.30, (-185.0, -12.5, 1040.0), "static"),
         ("2 TR8x8 x 850 (0.39 kg/m)", 2 * 0.33, (-185.0, -12.5, 575.0), "static"),
         ("fixed head (simplify C) on the crossbar", 0.18, (-160.0, -12.5, 1160.0), "static"),
         ("bridge: 2040 beam x295 + 2 gantry plates w/ 4 V-wheels + 2 nut blocks + brackets", 0.30 + 2 * 0.22 + 0.10 + 0.10, (-165.0, -12.5, zc - 20), "moving"),
         ("2 slider spines 2020x349 + belts/idlers + motor plates", 2 * (0.19 + 0.10), (25.0, -12.5, zc - 10), "moving"),
         ("2 slider NEMA17 (under the spine, -X end)", 2 * 0.28, (-130.0, -12.5, zc - 41), "moving"),
         ("2 slider carriers (printed + 4 V-wheels + deck)", 2 * 0.22, ((x_pA + x_pB) / 2 - 15, -12.5, zc + 10), "moving"),
         ("owned bin + 2 hanger rails", 0.45, (15.0, M.YC, zc - M.BIN['h'] / 2), "moving"),
         ("SO-100 A (rear)", SO100_KG, tuple(arm_cg(x_pA, 0, qA)), "moving"),
         ("SO-100 B (front)", SO100_KG, tuple(arm_cg(x_pB, 1, qB)), "moving")]
    if basket_kg:
        I.append(("basket contents", basket_kg, (15.0, M.YC, zc - M.BIN['h'] + 30), "moving"))
    if held_kg:
        I.append(("held item(s)", held_kg, (250.0, M.SPINE_Y[1], zc + 100), "moving"))
    return I


def summarize_mass(I):
    m = sum(i[1] for i in I); c = sum(i[1] * np.array(i[2]) for i in I) / m
    mv = sum(i[1] for i in I if i[3] == "moving")
    return m, c, mv


EDGES = [("R wheel - front caster", (190.0, 0.0), (0.0, 160.0)), ("front caster - L wheel", (0.0, 160.0), (-190.0, 0.0)),
         ("L wheel - L rear corner caster", (-190.0, 0.0), (-150.0, -170.0)), ("rear edge (corner casters)", (-150.0, -170.0), (150.0, -170.0)),
         ("R rear corner caster - R wheel", (150.0, -170.0), (190.0, 0.0))]


def tip(m, c, h_push_mm):
    out = []
    for name, a, b in EDGES:
        a = np.array(a); b = np.array(b); t = (b - a) / np.linalg.norm(b - a); n = np.array([-t[1], t[0]])  # CCW polygon: inward normal
        d = float(np.dot(np.array(c[:2]) - a, n))   # distance inside the edge (positive = inside)
        out.append(dict(edge=name, margin_mm=round(d, 1), tip_accel_g=round(d / c[2], 3),
                        push_tip_N=round(m * 9.81 * d / h_push_mm, 1)))
    return out


def lift_torque(moving_kg, n_screws=2, n_motors=2, mu_rows=(0.10, 0.15, 0.20)):
    """Scaled from sim/reports/lift_tr8x8.md: T_up(48 mm/s, a 0.1) = 0.059/0.067/0.075 N*m for 2.96 kg + 5 N drag on ONE TR8x8;
    pull-out at 360 rpm, 0.8 A RMS, 12 V = 2.58 x 0.059 = 0.152 N*m (1.0 A: 0.177). Load split equally between screws."""
    t_ref = dict(zip(mu_rows, (0.059, 0.067, 0.075))); f_ref = 2.96 * 9.81 + 5.0
    out = {}
    for mu in mu_rows:
        f_screw = moving_kg * 9.81 / n_screws + 5.0
        t_screw = t_ref[mu] * f_screw / f_ref
        t_motor = t_screw * n_screws / n_motors / (0.95 if n_motors < n_screws else 1.0)
        out[str(mu)] = dict(F_per_screw_N=round(f_screw, 1), T_motor_Nm=round(t_motor, 3),
                            SF_0p8A=round(0.152 / t_motor, 2), SF_1p0A=round(0.177 / t_motor, 2))
    return out


def lidar_arcs(z_s, include_bridge=True):
    lx, ly = M.LIDAR["xy"]; z = M.LIDAR["z"]
    rects = [("mast rear", M.MAST_X, M.MAST_Y[0]), ("mast front", M.MAST_X, M.MAST_Y[1]),
             ("screw rear", (M.SCREW_XY[0][0] - 4, M.SCREW_XY[0][0] + 4), (M.SCREW_XY[0][1] - 4, M.SCREW_XY[0][1] + 4)),
             ("screw front", (M.SCREW_XY[1][0] - 4, M.SCREW_XY[1][0] + 4), (M.SCREW_XY[1][1] - 4, M.SCREW_XY[1][1] + 4)),
             ("mast foot L-brackets (rear)", (-200, -175), (-160, -100)), ("mast foot L-brackets (front)", (-200, -175), (75, 135))]
    if include_bridge:
        if z_s + M.PLATE_DZ[0] <= z <= z_s + M.PLATE_DZ[1]:
            rects += [("gantry plate rear", M.PLATE_X, (M.MAST_Y[0][0] - 12, M.MAST_Y[0][1] + 12)),
                      ("gantry plate front", M.PLATE_X, (M.MAST_Y[1][0] - 12, M.MAST_Y[1][1] + 12))]
        if z_s - 40 <= z <= z_s:
            rects.append(("beam", M.BEAM_X, M.BEAM_Y))
        if z_s - M.BIN["h"] <= z <= z_s:
            rects.append(("bin", M.BIN["x"], M.BIN["y"]))
        if z_s - 62 <= z <= z_s:
            rects += [("spine A + slider motor", M.SPINE_X, (M.SPINE_Y[0] - 21, M.SPINE_Y[0] + 21)),
                      ("spine B + slider motor", M.SPINE_X, (M.SPINE_Y[1] - 21, M.SPINE_Y[1] + 21))]
    iv = []
    for name, xr, yr in rects:
        angs = [math.degrees(math.atan2(y - ly, x - lx)) for x in xr for y in yr]
        a0, a1 = min(angs), max(angs)
        if a1 - a0 > 180:     # wraps through +-180
            angs = [a % 360 for a in angs]; a0, a1 = min(angs), max(angs)
        iv.append((name, round(a0, 1), round(a1, 1)))
    # merge on [0, 360)
    segs = []
    for _, a0, a1 in iv:
        a0 %= 360; a1 %= 360
        segs += [(a0, a1)] if a0 <= a1 else [(a0, 360), (0, a1)]
    segs.sort(); merged = []
    for s in segs:
        if merged and s[0] <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], s[1]))
        else:
            merged.append(s)
    blocked = sum(b - a for a, b in merged)
    return dict(z_s=z_s, blockers=iv, blocked_deg=round(blocked, 1), clear_deg=round(360 - blocked, 1),
                note="bbox method, same as base_report lidar_clear_arc (today: 300.4 deg clear); base-internal items below 185 ignored")


def _task(t):
    kind = t[0]
    if kind == "floor":
        _, board, d_in, x_p = t
        tgt, s = shelf_pick(board, d_in, M.ZS_RANGE[0], x_p, headroom=420.0 - board - 18.0 if board < 100 else None)
        return t, dict(target=tgt.round(1).tolist(), sol=s)
    if kind == "high":
        _, d_in, z_s, x_p = t
        tgt, s = shelf_pick(800.0, d_in, z_s, x_p, headroom=360.0)
        return t, dict(target=tgt.round(1).tolist(), sol=s)
    if kind == "table":
        _, top, d_in, z_s = t
        tgt, s = table_place(top, d_in, z_s, 155.0)
        return t, dict(target=tgt.round(1).tolist(), sol=s)
    if kind == "cover":
        return t, cover_cell(t[1])
    if kind == "lowest":
        _, z = t
        Tb = M.arm_base_T(155.0, M.SPINE_Y[1], M.ZS_RANGE[0])
        obst = M.robot_boxes(M.ZS_RANGE[0], [-55.0, 155.0], 1) + [M.box((M.SHELF_FACE_X, 600), (-500, 500), (-50, 0), "floor")]
        s = solve(np.array([M.SHELF_FACE_X + 40, M.SPINE_Y[1], z]), [DOWN] + M.dirs_toward(DOWN, PX, (30, 60)), Tb, obst, margin=2.0)
        return t, dict(sol=s)
    if kind == "overlap":
        return t, overlap(*t[1:])


def main():
    T = []
    T += [("floor", b, d, xp) for b in (25.0, 50.0) for d in (40.0, 60.0, 100.0) for xp in (155.0, 135.0, 115.0)]
    T += [("high", d, float(z), xp) for d in (60.0, 100.0) for z in np.arange(560.0, 905.0, 20.0) for xp in (155.0, 125.0)]
    T += [("table", top, d, top + dz) for top in (720.0, 760.0) for d in (50.0, 100.0, 150.0, 200.0, 250.0) for dz in (30.0, 70.0, 110.0)
          if top + dz <= M.ZS_RANGE[1]]
    T += [("cover", (c, a, 500.0)) for c in bin_cells() for a in (0, 1)]
    T += [("lowest", float(z)) for z in np.arange(20.0, 120.0, 5.0)]
    T += [("overlap", 40.0, 40.0), ("overlap", 155.0, 155.0), ("overlap", -55.0, -55.0)]
    with Pool(int(os.environ.get("NPROC", "8"))) as p:
        RES = p.map(_task, T, chunksize=1)
    R = dict(floor={}, high={}, table={}, cover=[], lowest=[], overlap=[])
    for t, r in RES:
        k = t[0]
        if k == "cover":
            R["cover"].append(r)
        elif k == "lowest":
            R["lowest"].append(dict(z=t[1], ok=bool(r["sol"]), sol=r["sol"]))
        elif k == "overlap":
            R["overlap"].append(r)
        else:
            R[k][str(t[1:])] = r
    json.dump(R, open(os.path.join(OUT, "study_raw.json"), "w"), indent=1, default=float)
    print("done")


if __name__ == "__main__":
    main()

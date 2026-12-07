"""CONCEPT 3 numbers (box model) for the mount chosen in hang_model.py (MOUNT=side default: side-saddle drop deck).
    PYTHONDONTWRITEBYTECODE=1 python3 hang_study.py [low|high|bin|table|stow ...]   -> hang_results_<part>.json + log
Pass rules (paths_b / unload_reach_study basis): moving links >= 5 mm from robot / stage / hanger / loop boxes, >= 3 mm from shelf
boards, bin walls/floor, floor; pre-grasp: TCP +30 and +60 mm back along the approach, IK continuous (< 0.6 rad/step) and clear.
SF: static on 2.29 N*m, arm mass x1.2 (+0.2 x unloaded torque), item 0.25 kg (depth <= 100) / 0.05 kg (100-150); dynamic SF
estimated as static x (2.85/3.09) (spec wrist-cam block ratio) - NOT a dynamics run."""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import hang_model as H
B = H.B
HERE = H.HERE
FACE = 420.0
SHELF_Y = (-482.0, 282.0)
DEPTH = 300.0


def board(top, thk=18.0):
    return (FACE, FACE + DEPTH, SHELF_Y[0], SHELF_Y[1], top - thk, top)


FLOOR = ("floor", (-2000.0, 2000.0, -2000.0, 2000.0, -100.0, 0.0))


def shelf_soft(kind, low_top=None, high_top=None):
    s = [FLOOR, ("shelf back", (FACE + DEPTH - 6, FACE + DEPTH, SHELF_Y[0], SHELF_Y[1], 0.0, 1100.0))]
    if low_top is not None:
        s.append(("low board", (FACE, FACE + DEPTH, SHELF_Y[0], SHELF_Y[1], 0.0, low_top)))     # solid plinth under it
    if kind == "mid350":
        s.append(("mid board z350", board(350.0)))
    if high_top is not None:
        s.append(("high board", board(high_top)))
    return s


APPS = [("top-down", (0.0, 0.0, -1.0)), ("tilt30 out", ("tilt", 30.0, "out")), ("tilt30 in", ("tilt", 30.0, "in"))]


def approach_vec(q, r, z):
    return B.tcp_world(B.q_from(q), r, z)[1]


def try_target(tgt, rs, zs, soft, mass, apps=APPS, pre=(30.0, 60.0), robot_min=5.0, soft_min=3.0, loop=True, sf_stop=3.3):
    """Best (highest SF) clear grasp at tgt over the r / z_arm candidates; pre-grasp straight back along the approach."""
    best = None
    tgt = np.asarray(tgt, float)
    for z in zs:
        for r in rs:
            boxes = H.robot_boxes(r, z, loop=loop)
            for an, ap in apps:
                for q in H.ik(tgt, ap, r, z):
                    c, s = H.clearance(q, r, z, boxes, soft)
                    if c[0] < robot_min or s[0] < soft_min:
                        continue
                    a = approach_vec(q, r, z)
                    ok, qq, worst = True, q, (c[0], s[0])
                    for d in pre:
                        t2 = tgt - a * d
                        sol = H.ik(t2, ap if isinstance(ap[0], str) is False else tuple(a), r, z, [qq])
                        if not sol or float(np.max(np.abs(sol[0] - qq))) > 0.6:
                            ok = False; break
                        qq = sol[0]
                        c2, s2 = H.clearance(qq, r, z, boxes, soft)
                        if c2[0] < robot_min or s2[0] < soft_min:
                            ok = False; break
                        worst = (min(worst[0], c2[0]), min(worst[1], s2[0]))
                    if not ok:
                        continue
                    Q = B.q_from(q)
                    sfv = H.sf(Q, r, z, mass)
                    cand = dict(ok=True, r=round(float(r), 1), z_arm=float(z), approach=an, sf=round(sfv, 2),
                                sf_dyn_est=round(sfv * H.DYN_OVER_STATIC, 2), clear_robot=round(worst[0], 1),
                                clear_env=round(worst[1], 1), why_robot=c[1], why_env=s[1],
                                q=[round(float(v), 3) for v in q])
                    if best is None or cand["sf"] > best["sf"]:
                        best = cand
                    if best["sf"] >= sf_stop:
                        return best
    return best or dict(ok=False)


# ---------------------------------------------------------------- LOW BOARD (the new requirement)
def low_job(a):
    kind, top, h, d, dy = a
    m = 0.25 if d <= 100 else 0.05
    tgt = (FACE + d, B.Y0 + dy, top + h - 20.0)
    rs = list(dict.fromkeys(min(339.0, max(0.0, FACE + d - k - H.PAN_X0)) for k in (90.0, 120.0, 150.0, 185.0, 220.0)))
    res = try_target(tgt, rs, (300.0, 330.0), shelf_soft(kind, low_top=top), m)
    res.update(kind=kind, board_top=top, h=h, depth=d, dy=dy, item_kg=m, tcp=list(tgt))
    return res


# ---------------------------------------------------------------- HIGH BOARD
def high_job(a):
    top, h, d = a
    m = 0.25 if d <= 100 else 0.05
    tgt = (FACE + d, B.Y0, top + h - 20.0)
    rs = list(dict.fromkeys(min(339.0, max(0.0, FACE + d - k - H.PAN_X0)) for k in (90.0, 120.0, 150.0, 185.0)))
    zs = (960.0, 920.0, 880.0)
    res = try_target(tgt, rs, zs, shelf_soft("open", high_top=top), m)
    res.update(board_top=top, h=h, depth=d, item_kg=m, tcp=list(tgt))
    return res


# ---------------------------------------------------------------- BASKET (owned bin, floor 114, rim 204, no feet)
BIN_F = 114.0


def bin_job(a):
    x, y, h = a
    soft = M_bin()
    tgt = (x, y, BIN_F + h - 20.0)
    rs = list(dict.fromkeys(min(339.0, max(0.0, x - dx - H.PAN_X0)) for dx in (0.0, 70.0, -70.0, 120.0)))
    res = try_target(tgt, rs, (300.0, 340.0), soft, 0.25, pre=(30.0, 60.0))
    if res.get("ok"):
        # LIFT-ASSISTED extraction: the arm holds the grasp joints and the LIFT raises everything rigidly until the item bottom is
        # 10 mm over the rim (vertical walls -> clearances can only grow); then the stage/arm carry it out. 100 mm at 48 mm/s = 2.1 s.
        res["extract_lift_mm"] = 204.0 + 10.0 - BIN_F
    res.update(x=x, y=y, h=h)
    return res


def M_bin():
    return H.M.bin_boxes(BIN_F) + [FLOOR]


# ---------------------------------------------------------------- TABLE (top T, place d in from the edge)
def table_job(a):
    T, h, k, tilt, z = a
    r = 339.0
    pan = H.PAN_X0 + r
    zt = T + h - 15.0
    t = math.radians(tilt)
    ap = (math.sin(t), 0.0, -math.cos(t))
    best = None
    boxes = H.robot_boxes(r, z)
    for q in H.ik([pan + k, B.Y0, zt], ap, r, z):
        c, _ = H.clearance(q, r, z, boxes)
        if c[0] < 5.0:
            continue
        Q = B.q_from(q)
        P = B.so_points_world(Q, r, z, stride=6, links=B.MOVING_LINKS)
        A = np.vstack(list(P.values()))
        low = A[A[:, 2] < T + 5.0]
        lb = [float(low[:, 0].max()) + 5.0] if len(low) else []
        for n, b in boxes:                     # robot parts at table-top height must stay in front of the edge
            if b[5] > T - 110.0 and b[4] < T + 10.0:
                lb.append(b[1] + 10.0)
        bb = H.base_box(r, z)
        if bb[4] < T + 10.0:
            lb.append(bb[1] + 10.0)
        s = H.sf(Q, r, z, 0.25)
        cand = dict(T=T, h=h, k=k, tilt=tilt, z_arm=z, sf=round(s, 2), edge_lb=round(max(lb) if lb else -1e9, 1), x_tcp=pan + k)
        if best is None or cand["sf"] > best["sf"]:
            best = cand
    return best


def run(part):
    t0 = time.time()
    if part == "low":
        jobs = [(kind, top, h, d, dy) for kind in ("open", "mid350") for top in (25.0, 50.0) for h in (50.0, 120.0)
                for d in (50.0, 100.0, 150.0) for dy in (0.0,)]
        jobs += [("open", 25.0, 50.0, d, dy) for d in (50.0, 100.0) for dy in (-60.0, 60.0)]
        f = low_job
    elif part == "high":
        jobs = [(top, h, d) for top in (800.0, 850.0) for h in (50.0, 120.0) for d in (50.0, 100.0, 150.0)]
        f = high_job
    elif part == "bin":
        xs = np.linspace(110.0, 300.0, 6); ys = np.linspace(-175.0, -55.0, 5)
        jobs = [(float(x), float(y), 50.0) for x in xs for y in ys] + [(float(x), float(y), 120.0) for x in xs[::2] for y in ys[::2]]
        f = bin_job
    elif part == "table":
        jobs = [(T, h, k, tilt, z) for T in (720.0, 760.0) for h in (50.0, 120.0) for k in range(60, 301, 20)
                for tilt in (0.0, 30.0) for z in (960.0, 900.0, 840.0, 800.0)]
        f = table_job
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(f, jobs))
    if part == "table":
        res = [r_ for r_ in res if r_]
    json.dump(res, open(os.path.join(HERE, f"hang_results_{part}.json"), "w"), indent=0)
    print(f"== {part}: {len(res)} rows in {time.time() - t0:.0f} s", flush=True)
    return res


if __name__ == "__main__":
    for p in sys.argv[1:] or ["low", "high", "bin", "table"]:
        run(p)

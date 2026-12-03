"""UNLOAD reach study for simplify/arm_platform.md (2026-11-23).

Question per arm-platform option: (1) can the SO-100 gripper reach EVERY point of the basket floor (top-down, or tilted <= 35 deg)
and lift a small item straight out over the rim; (2) can it place an item on a table (top 720 / 760) 100 / 175 / 250 mm in from
the edge, and how far must the table edge come over the robot for that.

Box model, READ-ONLY reuse of cad/so100/B_final/robot_b.py (FK, meshes, torques, stage part boxes). Nothing there is written.
Bin = HOLLOW (3 mm walls, floor top z 117) + the printed funnel lip on the -Y rim (robot_b.BASKET / LIP).
Clearance: SO-100 moving links (mesh points, stride 6) >= 5 mm from robot / platform boxes, >= 3 mm from the bin walls / floor / lip.
SF: static, 0.25 kg at the TCP, arm mass x1.2, on 2.29 N*m (same basis as paths_b.loaded_torques).
    PYTHONDONTWRITEBYTECODE=1 python3 unload_reach_study.py [A|C|C2 ...]
"""
import os, sys, json, math
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
BF = os.path.abspath(os.path.join(HERE, "..", "..", "so100", "B_final"))
sys.path.insert(0, BF)
import numpy as np
from scipy.optimize import least_squares
import robot_b as B

FLOOR_Z = 117.0                     # bin inner floor (bin box z 114..204, 3 mm floor)
BX, BY = B.BASKET["x"], B.BASKET["y"]
W = 3.0
BIN = [("bin wall -X", (BX[0], BX[0] + W, BY[0], BY[1], 114.0, 204.0)), ("bin wall +X", (BX[1] - W, BX[1], BY[0], BY[1], 114.0, 204.0)),
       ("bin wall -Y", (BX[0], BX[1], BY[0], BY[0] + W, 114.0, 204.0)), ("bin wall +Y", (BX[0], BX[1], BY[1] - W, BY[1], 114.0, 204.0)),
       ("bin floor", (BX[0], BX[1], BY[0], BY[1], 110.0, FLOOR_Z)), ("bin funnel lip", B.LIP)]
STALL = 2.29
LINKS = B.MOVING_LINKS


def common_boxes(z):
    return [("mast column", (-185.0, -145.0, -120.0, -100.0, 110.0, 1110.0)),
            ("lift carriage + adapter", (-190.0, -125.0, -180.0, -60.0, z - 90.0, z + 90.0)),
            ("base tray / laptop (x <= 80, bin removed)", (-200.0, 80.0, -205.0, 245.0, 0.0, 160.0))]


def platform(opt, r, z):
    """Robot / platform obstacle boxes for option opt at stage r (ignored when fixed) and lift z_arm."""
    if opt in ("A", "B"):
        out = [(n, b) for n, b in B.robot_boxes(r, z) if n.startswith("stage/")]
        if opt == "A":
            out.append(("stage cable loop", B._lead_box(r, z, 9.0)))
        return out + common_boxes(z)
    pan, dl = fixed(opt)
    if opt == "C":       # fixed: spine cut at x 200, printed riser, stage bracket as designed
        out = [("spine 2020 (cut)", (-120.0, pan + 10.0, -120.0, -100.0, z + 78.0, z + 98.0)),
               ("riser", (pan - 75.0, pan + 33.0, -170.0, -50.0, z + 98.0, z + 132.0)),
               ("stage_bracket", (-125.0, -25.0, -146.0, -65.0, z - 70.0, z + 118.0))]
    else:                # "F<pan x>_<pan y>_<delta>_<yaw>": SO-100 base on an 8 mm plate on a 2020 spine top at z_arm + delta
        bb = base_bb(z); py = B.Y0       # the spine runs along the pan line y (a bracket jog when py != -110)
        out = [("spine 2020 (cut)", (-120.0, min(pan + 26.0, bb[1]), py - 10.0, py + 10.0, z + dl - 28.0, z + dl - 8.0)),
               ("riser", (min(bb[0], pan - 60.0) - 5.0, bb[1] + 5.0, min(bb[2], py - 10.0) - 5.0, max(bb[3], py + 10.0) + 5.0, z + dl - 8.0, z + dl)),
               ("bracket", (-125.0, -25.0, min(-146.0, py - 36.0), max(-65.0, py + 36.0), min(z - 90.0, z + dl - 40.0), max(z + 60.0, z + dl - 8.0)))]
    out.append(("so100 base (lower part)", base_bb(z) if opt != "C" else (pan - 70.0, pan + 26.0, -165.5, -54.5, z + dl, z + dl + 30.0)))
    return out + common_boxes(z)


def base_bb(z):
    """World box of the SO-100 base mesh up to 30 mm above its bottom (for the current mount patch)."""
    r, dz = r_of(CUR["opt"])
    P = B.so_points_world(B.q_from([0, 0, 0, 0, 0]), r, z + dz, stride=1, links=["base"])["base"]
    zb = P[:, 2].min()
    return (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), zb, zb + 30.0)


CUR = dict(opt=None)
_RZ90 = B._Rz90.copy()
_Y0 = B.Y0


def setup(opt):
    """Patch robot_b (in memory) for the mount: pan y and base yaw (pan 0 direction, deg from +X)."""
    if CUR["opt"] == opt:
        return
    CUR["opt"] = opt
    py, yaw = _Y0, 0.0
    if opt.startswith("F") and opt.count("_") == 3:
        _, py, _, yaw = [float(v) for v in opt[1:].split("_")]
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])
    B._Rz90 = Rz @ _RZ90
    B.Y0 = py


def fixed(opt):
    if opt == "C":
        return 190.0, 132.0
    v = [float(t) for t in opt[1:].split("_")]
    return v[0], v[2] if len(v) == 4 else v[1]


def r_of(opt):
    """robot_b places the base at z_arm + 132 and pan at 41 + r: emulate (pan, delta) by r and a z_arm offset."""
    pan, dl = fixed(opt)
    return pan - B.PAN_X0, dl - 132.0


def sf(q, r, z, m=0.25):
    t0 = B.joint_torques(q, r, z, 0.0); t = B.joint_torques(q, r, z, m)
    w = max(abs(t[k] + 0.2 * t0[k]) for k in ("shoulder_lift", "elbow_flex", "wrist_flex"))
    return STALL / w


def ik(target, approach, r, z, seeds):
    """approach = 3-vector (full direction) or ('tilt', deg, side): angle from straight down fixed, azimuth free; side 'out' =
    gripper leaning away from the pan axis, 'in' = leaning back toward it (checked after the solve)."""
    target = np.asarray(target, float)
    lo = np.array([l for l, h in B.LIM]); hi = np.array([h for l, h in B.LIM])
    if isinstance(approach[0], str):
        ct = math.cos(math.radians(approach[1])); side = approach[2]

        def res(v):
            p, a, j = B.tcp_world(B.q_from(v), r, z)
            return np.r_[p - target, 150.0 * (-a[2] - ct)]
    else:
        a0 = np.asarray(approach, float); a0 /= np.linalg.norm(a0); side = None

        def res(v):
            p, a, j = B.tcp_world(B.q_from(v), r, z)
            return np.r_[p - target, 150.0 * (a - a0)]
    out = []
    pan_xy = np.array([B.PAN_X0 + r, B.Y0])
    for s in seeds:
        s = np.clip(np.asarray(s, float), lo + 1e-3, hi - 1e-3)
        R = least_squares(res, s, bounds=(lo, hi), xtol=1e-7, ftol=1e-7, max_nfev=400)
        rr = res(R.x)
        if np.linalg.norm(rr[:3]) < 1.0 and np.all(np.abs(rr[3:]) < 150.0 * 0.03):
            if side is not None:
                a = B.tcp_world(B.q_from(R.x), r, z)[1]
                radial = float(np.dot(a[:2], target[:2] - pan_xy))
                if (side == "out") != (radial > 0):
                    continue
            out.append(R.x)
    return out


def clear(q, r, z, boxes, bin_boxes):
    P = B.so_points_world(B.q_from(q), r, z, stride=6, links=LINKS)
    worst = (1e9, None)
    for n, b in boxes:
        for ln, pts in P.items():
            if ln == "shoulder" and n in ("riser", "stage/so100_deck", "so100 base (lower part)"):
                continue
            d = float(B._box_sd(pts, b).min())
            if d < worst[0]:
                worst = (d, f"{ln} vs {n}")
    wb = (1e9, None)
    for n, b in bin_boxes:
        for ln, pts in P.items():
            d = float(B._box_sd(pts, b).min())
            if d < wb[0]:
                wb = (d, f"{ln} vs {n}")
    return worst, wb


SEEDS = [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 1.5), (0, 1.6, -2.6, 1.0, 0.0),
         (0.5, 2.2, -1.2, -1.0, 0.0), (-0.5, 2.2, -1.2, -1.0, 0.0), (1.5, 1.8, -1.8, 0.0, 0.0), (-1.5, 1.8, -1.8, 0.0, 0.0),
         (2.0, 2.0, -1.5, 0.0, 0.0), (-2.0, 2.0, -1.5, 0.0, 0.0), (0, 3.0, -0.6, -1.5, 0.0), (0, 0.8, -2.8, 0.8, 0.0)]


def approaches(x=0.0, y=0.0, pan=0.0):
    """5-DOF arm: a tilted approach must lie in the vertical plane through the pan axis -> outward (away from the base) or inward."""
    yield "top-down", (0.0, 0.0, -1.0)
    for td in (30.0, 50.0):
        for nm in ("out", "in"):
            yield f"tilt{int(td)} {nm}", ("tilt", td, nm)


SEEDS_R = SEEDS + [s[:4] + (rr,) for s in SEEDS[:6] for rr in (0.8, 1.57, -0.8, -1.57)]


def bin_point(args):
    opt, x, y, h = args
    setup(opt)
    zg = FLOOR_Z + h - 20.0                    # TCP 20 mm below the item top
    zl = 204.0 + 15.0 + 10.0 + (h - 20.0)      # item bottom 10 mm over the lip top (219)
    if opt in ("A", "B"):
        rs = [x - k - B.PAN_X0 for k in (100.0, 140.0, 60.0, 180.0, 20.0, -60.0, -100.0)]
        rs = [min(339.0, max(0.0, rr)) for rr in rs]
        rs = list(dict.fromkeys(rs)); dz = 0.0
    else:
        r0, dz = r_of(opt); rs = [r0]
    best = None
    for rp in rs:
      for name, a in approaches(x, y, B.PAN_X0 + rp):
        if True:
            for z in (300.0,):
                boxes = platform(opt, rp, z)
                r, zb = rp, z + dz          # robot_b frame: base at zb + 132
                for qg in ik([x, y, zg], a, r, zb, SEEDS_R):
                    c1, b1 = clear(qg, r, zb, boxes, BIN)
                    if c1[0] < 5.0 or b1[0] < 3.0:
                        continue
                    # straight lift-out along -approach (vertical for top-down), 3 waypoints
                    ok, q = True, qg
                    for zz in np.linspace(zg, zl, 4)[1:]:
                        tgt = np.array([x, y, zz])       # straight up
                        s = ik(tgt, a, r, zb, [q])
                        if not s or float(np.max(np.abs(s[0] - q))) > 0.6:
                            ok = False; break
                        q = s[0]
                        c2, b2 = clear(q, r, zb, boxes, BIN)
                        if c2[0] < 5.0 or b2[0] < 3.0:
                            ok = False; break
                    if not ok:
                        continue
                    s_ = min(sf(B.q_from(qg), r, zb), sf(B.q_from(q), r, zb))
                    cand = dict(x=x, y=y, h=h, ok=True, approach=name, r=r, z_arm=z, sf=round(s_, 2),
                                clear_robot=round(c1[0], 1), clear_bin=round(b1[0], 1), q=[round(float(v), 3) for v in qg])
                    if best is None or cand["sf"] > best["sf"]:
                        best = cand
                    if cand["sf"] >= 3.0:
                        return cand

    return best or dict(x=x, y=y, h=h, ok=False)


def table_pose(args):
    """One (option, T, h, k, z_arm, tilt): IK for TCP (pan + k, -110, T + h - 15). Returns the lower bound on the table edge x."""
    opt, T, h, k, z, tilt, pan = args
    setup(opt)
    if opt in ("A", "B"):
        r, dz = pan - B.PAN_X0, 0.0
    else:
        r, dz = r_of(opt)
    zb = z + dz
    zt = T + h - 15.0
    t = math.radians(tilt)
    a = (math.sin(t), 0.0, -math.cos(t))
    sols = ik([pan + k, B.Y0, zt], a, r, zb, SEEDS)
    best = None
    for q in sols:
        Q = B.q_from(q)
        s = sf(Q, r, zb)
        P = B.so_points_world(Q, r, zb, stride=6, links=LINKS)
        A = np.vstack(list(P.values()))
        A_hi = A[A[:, 2] >= zt - 25.0]            # gripper fingers / item zone excluded from the table rule
        low = A[A[:, 2] < T + 5.0]
        lb = [float(low[:, 0].max()) + 5.0] if len(low) else []
        # robot / platform boxes in the band T-110 .. T+10 must be in FRONT of the table edge (apron / top)
        for n, b in platform(opt, r, z):
            if b[5] > T - 110.0 and b[4] < T + 10.0:
                lb.append(b[1] + 10.0)
        c, _ = clear(q, r, zb, platform(opt, r, z), [])
        if c[0] < 5.0:
            continue
        cand = dict(k=k, z_arm=z, tilt=tilt, pan=pan, sf=round(s, 2), edge_lb=round(max(lb) if lb else -1e9, 1))
        if best is None or cand["sf"] > best["sf"]:
            best = cand
    return best


def run(opt):
    out = dict(option=opt, bin=[], table=[])
    pts = [(opt, float(x), float(y), h) for h in (50.0,) for x in np.arange(BX[0] + 20, BX[1] - 19, 24.0)
           for y in np.arange(BY[0] + 20, BY[1] - 19, 26.0)]
    pts += [(opt, float(x), float(y), 120.0) for x in np.arange(BX[0] + 40, BX[1] - 39, 40.0) for y in (-170.0, -110.0, -60.0)]
    with ProcessPoolExecutor(8) as ex:
        out["bin"] = list(ex.map(bin_point, pts))
    pans = [380.0, 300.0, 220.0] if opt in ("A", "B") else [fixed(opt)[0]]
    dl = 132.0 if opt in ("A", "B") else fixed(opt)[1]
    jobs = [(opt, T, h, k, z, tilt, pan) for T in (720.0, 760.0) for h in (50.0, 120.0) for k in range(40, 281, 20)
            for z in sorted({max(300.0, min(960.0, T + dzb - dl)) for dzb in (-60.0, -10.0, 40.0, 100.0, 160.0)}) for tilt in (0.0, 30.0)
            for pan in pans]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(table_pose, jobs))
    out["table"] = [r_ for r_ in res if r_ is not None]
    for j, r_ in zip(jobs, res):
        if r_ is not None:
            r_.update(T=j[1], h=j[2])
    json.dump(out, open(os.path.join(HERE, f"unload_reach_{opt}.json"), "w"), indent=0)
    return out


def summarize(out):
    opt = out["option"]
    b = out["bin"]
    small = [p for p in b if p["h"] == 50.0]
    ok3 = [p for p in small if p.get("ok") and p["sf"] >= 3.0]
    ok = [p for p in small if p.get("ok")]
    print(f"== {opt}: bin floor, 50 mm item: {len(ok)}/{len(small)} reachable, {len(ok3)} at SF>=3; "
          f"top-down {sum(1 for p in ok if p['approach']=='top-down')}")
    xs = sorted({p["x"] for p in small}); ys = sorted({p["y"] for p in small}, reverse=True)
    print("     y\\x " + " ".join(f"{int(x):>4}" for x in xs))
    for y in ys:
        row = []
        for x in xs:
            p = next(p for p in small if p["x"] == x and p["y"] == y)
            row.append("  --" if not p.get("ok") else ("  T" if p["approach"] == "top-down" else "  A") + ("" if p["sf"] >= 3 else "*"))
        print(f"  {int(y):>6} " + " ".join(f"{c:>4}" for c in row))
    tall = [p for p in b if p["h"] == 120.0]
    print(f"   120 mm item: {sum(1 for p in tall if p.get('ok'))}/{len(tall)}")
    for T in (720.0, 760.0):
        for h in (50.0, 120.0):
            for d in (100.0, 175.0, 250.0):
                rows = [t for t in out["table"] if t["T"] == T and t["h"] == h]
                best = None
                for t in rows:
                    xe = t["pan"] + t["k"] - d
                    if xe < t["edge_lb"]:
                        continue
                    for thr in (3.0, 2.45):
                        if t["sf"] >= thr:
                            key = (thr, xe)
                            if best is None or key > best[0]:
                                best = (key, t, xe)
                            break
                print(f"   table T{int(T)} h{int(h)} d{int(d)}: " + ("NONE" if best is None else
                      f"edge x <= {best[2]:.0f} (SF>={best[0][0]}, sf {best[1]['sf']}, k {best[1]['k']}, z_arm {best[1]['z_arm']}, tilt {best[1]['tilt']}, pan {best[1]['pan']})"))


if __name__ == "__main__":
    for opt in (sys.argv[1:] or ["A", "C", "F190_40"]):
        summarize(run(opt))

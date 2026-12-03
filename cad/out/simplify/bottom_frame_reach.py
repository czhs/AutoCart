"""Bottom-frame simplify study, part 2: UNLOAD reach (basket floor coverage + table / shelf place) for each basket option.

READ-ONLY use of cad/so100/B_final/robot_b.py (SO-100 URDF kinematics + mesh points + the stage parts at r, z_arm).
Writes only cad/out/simplify/bottom_frame_reach.json.

Method
 * IK: least_squares over the 5 SO-100 joints PLUS the stage reach r (0..339) and, for table/shelf places, the lift z_arm.
   For the basket z_arm is fixed at the software minimum 300 (lowest the shoulder can go).
 * Target: TCP (robot_b.TCP_GRIP, item centre between the jaws) at a grasp point. Basket: TCP = floor + 25 (a 50 mm item held
   at mid-height; jaw tips 18 mm below the TCP -> ~7 mm over the floor). Approach: straight down, or tilted <= 30 deg.
 * Clearance: SO-100 moving-link mesh points (stride 4) vs boxes: the real stage parts at (r, z_arm), mast, lift carriage,
   electronics tray, laptop, the bin as a HOLLOW box (floor + 3 mm walls to the rim) and the funnel lip. Pass = >= 3 mm to every
   box except the bin floor (>= 2 mm, the jaw tips may graze it). The over-conservative 'base electronics tray / laptop' slab of
   robot_b (z 0..160 over x -200..200) is replaced by the real tray and laptop boxes.
 * Coverage = fraction of a 20 x 15 mm floor grid (inset 25 mm from the walls = the centre of a 50 mm item) that passes.
"""
import os, sys, json, math, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
B_DIR = os.path.abspath(os.path.join(HERE, "..", "..", "so100", "B_final"))
sys.path.insert(0, B_DIR)
import robot_b as B
from scipy.optimize import least_squares

Z_ARM_MIN = 300.0
LIM5 = B.LIM


def boxes_for(bin_opt, r, z_arm, extra=()):
    out = [(n, b) for n, b in B.robot_boxes(r, z_arm) if not n.startswith("base electronics")]
    out += [("electronics tray (+parts)", (-122.0, 38.0, -188.0, -20.0, 0.0, 160.0)),
            ("laptop + clips", (-180.0, 180.0, -16.0, 231.0, 0.0, 140.0))]
    if bin_opt is not None:
        x0, x1 = bin_opt["x"]; y0, y1 = bin_opt["y"]; zf, zt = bin_opt["floor_z"], bin_opt["rim_z"]; t = 3.0
        out += [("bin floor", (x0, x1, y0, y1, 0.0, zf)),
                ("bin wall -X", (x0 - t, x0, y0 - t, y1 + t, 0.0, zt)), ("bin wall +X", (x1, x1 + t, y0 - t, y1 + t, 0.0, zt)),
                ("bin wall -Y", (x0, x1, y0 - t, y0, 0.0, zt)), ("bin wall +Y", (x0, x1, y1, y1 + t, 0.0, zt))]
        if bin_opt.get("lip", True):
            out.append(("funnel lip", (x0, x1, y0 - 15.0, y0, zt, zt + 15.0)))
    return out + list(extra)


def clearance(q, r, z_arm, boxes):
    pts = B.so_points_world(q, r, z_arm, stride=4, links=B.MOVING_LINKS)
    allP = np.vstack(list(pts.values()))
    worst = (1e9, None, None)
    for n, b in boxes:
        d = float(B._box_sd(allP, b).min())
        lim = 2.0 if n == "bin floor" else 3.0
        if d - lim < worst[0]:
            worst = (d - lim, n, round(d, 1))
    return worst   # (margin over the limit, box, raw distance)


SEEDS5 = [(0, 2.6, -1.0, -1.5, 0), (0, 2.2, -0.6, -1.6, 0), (0.6, 2.5, -0.8, -1.6, 0), (-0.6, 2.5, -0.8, -1.6, 0),
          (1.2, 2.4, -0.9, -1.5, 0), (-1.2, 2.4, -0.9, -1.5, 0), (0, 1.66, -0.46, 0.03, 0), (0, 2.0, -1.5, 0.0, 0)]


def solve(target, approach, boxes_fn, r_rng=(0.0, 339.0), z_rng=(Z_ARM_MIN, Z_ARM_MIN), seeds=SEEDS5, r_seeds=(0.0, 150.0, 300.0)):
    target = np.asarray(target, float); a_t = np.asarray(approach, float); a_t /= np.linalg.norm(a_t)
    zfix = z_rng[0] == z_rng[1]
    lo = [l for l, h in LIM5] + [r_rng[0]] + ([] if zfix else [z_rng[0]])
    hi = [h for l, h in LIM5] + [r_rng[1]] + ([] if zfix else [z_rng[1]])
    lo = np.array(lo); hi = np.array(hi)

    def unpack(v):
        return B.q_from(v[:5]), v[5], (z_rng[0] if zfix else v[6])

    def res(v):
        q, r, z = unpack(v)
        p, a, _ = B.tcp_world(q, r, z)
        return np.r_[p - target, 150.0 * (a - a_t)]
    best = None
    for s in seeds:
        for rs in r_seeds:
            v0 = list(s) + [rs] + ([] if zfix else [sum(z_rng) / 2])
            v0 = np.clip(np.array(v0, float), lo + 1e-3, hi - 1e-3)
            try:
                R = least_squares(res, v0, bounds=(lo, hi), xtol=1e-8, ftol=1e-8, max_nfev=600)
            except Exception:
                continue
            q, r, z = unpack(R.x)
            p, a, _ = B.tcp_world(q, r, z)
            pe = float(np.linalg.norm(p - target)); de = math.degrees(math.acos(max(-1, min(1, float(a @ a_t)))))
            if pe > 2.0 or de > 3.0:
                if best is None or (best["ok"] is False and pe < best.get("pos_err", 1e9)):
                    best = dict(ok=False, pos_err=round(pe, 1), why="unreachable")
                continue
            c = clearance(q, r, z, boxes_fn(r, z))
            rec = dict(ok=c[0] >= 0, r=round(float(r), 1), z_arm=round(float(z), 1), q=[round(float(x), 3) for x in R.x[:5]],
                       margin=round(c[0], 1), limiting=c[1], raw=c[2], pos_err=round(pe, 2))
            if rec["ok"]:
                return rec
            if best is None or best["ok"] is False and best.get("why") == "unreachable" or (not best["ok"] and rec["margin"] > best.get("margin", -1e9)):
                best = dict(rec, why="collision")
    return best or dict(ok=False, why="no solution")


def approaches(max_tilt_deg):
    out = [np.array([0, 0, -1.0])]
    for t in (15.0, 30.0):
        if t > max_tilt_deg:
            break
        for az in range(0, 360, 45):
            a = math.radians(az); tt = math.radians(t)
            out.append(np.array([math.sin(tt) * math.cos(a), math.sin(tt) * math.sin(a), -math.cos(tt)]))
    return out


def basket_coverage(name, bin_opt, dx=40.0, dy=30.0, item_half=25.0, max_tilt=30.0):
    x0, x1 = bin_opt["x"]; y0, y1 = bin_opt["y"]
    xs = np.arange(x0 + 25.0, x1 - 25.0 + 0.1, dx); ys = np.arange(y0 + 25.0, y1 - 25.0 + 0.1, dy)
    zt = bin_opt["floor_z"] + item_half
    cells = []
    t0 = time.time()
    for x in xs:
        for y in ys:
            res = None
            for a in approaches(max_tilt):
                res = solve((x, y, zt), a, lambda r, z: boxes_for(bin_opt, r, z))
                if res["ok"]:
                    res["tilt_deg"] = round(math.degrees(math.acos(-a[2])), 0)
                    break
            cells.append(dict(x=float(x), y=float(y), **{k: v for k, v in res.items() if k in ("ok", "r", "margin", "limiting", "why", "tilt_deg", "pos_err")}))
    n_ok = sum(c["ok"] for c in cells)
    out = dict(option=name, bin=bin_opt, tcp_z=zt, grid=f"{len(xs)} x {len(ys)}", n=len(cells), n_ok=n_ok,
               coverage_pct=round(100.0 * n_ok / len(cells), 1), secs=round(time.time() - t0), cells=cells)
    print(name, out["coverage_pct"], "%", out["secs"], "s", flush=True)
    return out


def table_place(edge_x, top_z, depth, item_half=25.0, y=-110.0):
    slab = (edge_x, edge_x + 700.0, -600.0, 400.0, top_z - 25.0, top_z)
    apron = (edge_x + 30.0, edge_x + 700.0, -600.0, 400.0, top_z - 100.0, top_z)   # 75 mm apron set 30 mm back from the edge

    def bx(r, z):
        return boxes_for(None, r, z, extra=[("table top", slab), ("table apron", apron)])
    tgt = (edge_x + depth, y, top_z + item_half)
    for a in approaches(45.0) + [np.array([math.sin(math.radians(45)), 0, -math.cos(math.radians(45)) ])]:
        # stage parts that reach past the table edge (spine/end cap/nose x <= 397, carrier + deck x <= 380 + 33 at r 339) must stay
        # ABOVE the table top: carrier bottom z_arm + 52 >= top + 10 whenever the edge is inboard of x 413 (tucked-under dock)
        z_lo = Z_ARM_MIN if edge_x >= 413.0 else max(Z_ARM_MIN, top_z - 52.0 + 10.0)
        res = solve(tgt, a, bx, z_rng=(z_lo, 960.0), r_seeds=(339.0, 200.0))
        if res["ok"]:
            res["tilt_deg"] = round(math.degrees(math.acos(-a[2])), 0)
            q = B.q_from(res["q"])
            n, tau, _ = B.worst_joint(q, res["r"], res["z_arm"], 0.25)
            res["worst_joint_0p25kg"] = n; res["tau_Nm"] = round(tau, 2); res["sf_12V_hot"] = round(30 * B.KGCM * B.HOT_DERATE / tau, 2)
            res["max_item_sf3_kg"] = B.max_payload(q, res["r"], res["z_arm"], 30 * B.KGCM, 3.0)
            return res
    return res


if __name__ == "__main__":
    which = sys.argv[1:] or ["basket", "table"]
    out = {}
    OPTS = {
        "A_today_bin_floor114_rim204": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=114.0, rim_z=204.0),
        "tray_floor200_rim240": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=200.0, rim_z=240.0, lip=False),
        "tray_floor210_rim250": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=210.0, rim_z=250.0, lip=False),
        "tray_floor220_rim260": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=220.0, rim_z=260.0, lip=False),
        "tray_floor230_rim270": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=230.0, rim_z=270.0, lip=False),
        "tray_floor240_rim280": dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=240.0, rim_z=280.0, lip=False),
    }
    sel = os.environ.get("OPTS")
    if "basket" in which:
        out["basket"] = [basket_coverage(k, v) for k, v in OPTS.items() if not sel or k in sel.split(",")]
    if "table" in which:
        T = []
        for edge in [float(e) for e in os.environ.get("EDGES", "420,340").split(",")]:
            for top in (720.0, 760.0):
                for d in (100.0, 150.0, 200.0, 250.0):
                    r = table_place(edge, top, d)
                    r.update(edge_x=edge, top_z=top, depth=d); T.append(r)
                    print("table", edge, top, d, r.get("ok"), r.get("r"), r.get("z_arm"), r.get("tilt_deg"), r.get("sf_12V_hot"), r.get("limiting"), flush=True)
        out["table"] = T
    fn = os.path.join(HERE, os.environ.get("OUTJSON", "bottom_frame_reach.json"))
    old = json.load(open(fn)) if os.path.exists(fn) else {}
    old.update(out)
    json.dump(old, open(fn, "w"), indent=1)

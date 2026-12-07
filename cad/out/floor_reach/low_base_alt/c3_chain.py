"""CONCEPT 3 helper-arm TRANSFER CHAINS (box model): low board <-> basket, both directions are the same path reversed.
    PYTHONDONTWRITEBYTECODE=1 python3 c3_chain.py CFG [workers]  -> c3_chain_<CFG>.json
Path (TCP, approach straight down, item w 60 x h hanging under the TCP, item top = TCP + 20):
  P0 grasp on the board (centre d behind the face) -> P1 +15 up (item off the board) -> P2 straight back to TCP x 380 (item 5 mm
  out of the face plane), still low (under a 350 mid board) -> P3 straight up to the carry height (item bottom >= rim + 15)
  -> P4 swing about the helper pan axis (polar interpolation: angle, radius, z) to over the basket spot -> P5 straight down until
  the item bottom is 3 mm over the bin floor.
Every 8 mm: IK continuous (< 0.25 rad / step); helper links >= 5 mm from robot / shelf (>= 3 mm board + floor); held item >= 10 mm
from robot / shelf / bin (board ignored on P0-P1, bin floor ignored on the last 15 mm); static + dynamic SF with 0.25 kg (min over
the chain). Pre-grasp approach (P0 from 80 mm above) is the same vertical line as P1 and checked by c3_study.
"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c3_study as S

DOWN = np.array([0.0, 0.0, -1.0])


def line(a, b, step=8.0):
    a = np.asarray(a, float); b = np.asarray(b, float)
    n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
    return [a + (b - a) * k / n for k in range(1, n + 1)]


def polar(a, b, c, step=8.0):
    a = np.asarray(a, float); b = np.asarray(b, float)
    ra, rb = np.linalg.norm(a[:2] - c), np.linalg.norm(b[:2] - c)
    ta, tb = math.atan2(a[1] - c[1], a[0] - c[0]), math.atan2(b[1] - c[1], b[0] - c[0])
    arc = abs(tb - ta) * max(ra, rb) + abs(rb - ra) + abs(b[2] - a[2])
    n = max(1, int(math.ceil(arc / step)))
    out = []
    for k in range(1, n + 1):
        s = k / n; t = ta + (tb - ta) * s; r = ra + (rb - ra) * s
        out.append(np.array([c[0] + r * math.cos(t), c[1] + r * math.sin(t), a[2] + (b[2] - a[2]) * s]))
    return out


def chain_job(a):
    cfg, mode, top, h, d, mid, spot = a
    m = S.M(); m.set_helper(**cfg)
    if mode == "tray" and len(spot) > 2:
        m.TRAY.update(x=(spot[0] - 44.0, spot[0] + 44.0), y=(spot[1] - 41.0, spot[1] + 41.0), floor=float(spot[2]))
        spot = spot[:2]
    face = 420.0
    hard, soft = S.shelf(face, top, mid)
    robot = [b for b in m.robot_static(mode) if not b[0].startswith("bin") and not b[0].startswith("drawer")]
    binb = m.bin_boxes(mode)
    rim, F = m.bin_rim(mode), m.bin_floor(mode)
    P0 = np.array([face + d, cfg["yp"], top + h - 20.0])
    P1 = P0 + [0, 0, 15.0]
    P2 = np.array([380.0, P1[1], P1[2]])
    zc = max(rim + 15.0 + h - 20.0, P2[2])
    P3 = np.array([380.0, P1[1], zc])
    P4 = np.array([spot[0], spot[1], zc])
    P5 = np.array([spot[0], spot[1], F + 3.0 + h - 20.0])
    if mid is None and os.environ.get("CHAIN_PATH", "simple") == "simple":   # open shelf: lift straight up, then swing
        P3 = np.array([P0[0], P0[1], zc])
        legs = [("P1 lift off board", line(P0, P1)), ("P3 rise to carry", line(P1, P3)),
                ("P4 swing to basket spot", polar(P3, P4, np.array([cfg["xp"], cfg["yp"]]))), ("P5 lower into basket", line(P4, P5))]
    else:
        legs = [("P1 lift off board", line(P0, P1)), ("P2 retract under mid", line(P1, P2)), ("P3 rise to carry", line(P2, P3)),
                ("P4 swing to basket spot", polar(P3, P4, np.array([cfg["xp"], cfg["yp"]]))), ("P5 lower into basket", line(P4, P5))]
    sols = m.ik(P0, DOWN)
    best = None
    for q0 in sols:
        rec = dict(ok=True, fail=None, min_link=1e9, min_item=1e9, min_sf=1e9, min_dyn=1e9, n=0, why_link=None, why_item=None)
        q = q0; samples = [[round(float(v), 4) for v in q0]]
        pts_all = [P0] + [p for _, L in legs for p in L]
        leg_of = ["P0"] + [n for n, L in legs for _ in L]
        for i, (p, ln) in enumerate(zip(pts_all, leg_of)):
            if i > 0:
                sol = m.ik(p, DOWN, seeds=[q])
                if not sol or float(np.max(np.abs(sol[0] - q))) > 0.25:
                    rec.update(ok=False, fail=f"IK at {ln} {np.round(p, 0).tolist()}"); break
                q = sol[0]; samples.append([round(float(v), 4) for v in q])
            P = m.pts(q, 6)
            c = m.clearance(q, robot + hard, P=P); s = m.clearance(q, soft + binb, P=P)
            lk = min(c[0], s[0] + 2.0)          # soft (board/floor/bin) rule is 3 mm -> compare on the 5 mm scale
            if lk < rec["min_link"]:
                rec["min_link"], rec["why_link"] = lk, (c[1] if c[0] <= s[0] + 2.0 else s[1])
            it = m.item_box(p, h)
            obst = robot + hard + [b for b in binb if not (b[0].startswith("bin floor") and p[2] < P5[2] + 15.0)]
            if ln not in ("P0", "P1 lift off board"):
                obst = obst + soft
            di = min((m.bb_dist(it, b), n) for n, b in obst)
            if di[0] < rec["min_item"]:
                rec["min_item"], rec["why_item"] = di[0], di[1]
            f = m.sf(q, 0.25)
            rec["min_sf"] = min(rec["min_sf"], float(f["static"])); rec["min_dyn"] = min(rec["min_dyn"], float(f["dyn"]))
            if c[0] < 5.0 or s[0] < 3.0:
                rec.update(ok=False, fail=f"link {c[1] if c[0] < 5 else s[1]} at {ln}"); break
            if di[0] < 10.0:
                rec.update(ok=False, fail=f"item vs {di[1]} at {ln} ({di[0]:.1f} mm)"); break
            rec["n"] += 1
        rec["samples"] = samples if rec["ok"] else None
        for k in ("min_link", "min_item", "min_sf", "min_dyn"):
            rec[k] = round(rec[k], 2)
        if best is None or (rec["ok"], rec["n"], rec["min_sf"]) > (best["ok"], best["n"], best["min_sf"]):
            best = rec
    sf_grasp = S.M().sf(best["samples"][0], 0.25 if d <= 100 else 0.05) if best and best["samples"] else None
    return dict(cfg=cfg, mode=mode, board=top, h=h, d=d, mid=mid, spot=list(spot), carry_z=float(zc), n_grasp_ik=len(sols),
                sf_at_grasp=sf_grasp, result=best)


if __name__ == "__main__":
    cfg = S.cfg_of(sys.argv[1]); nw = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    spots = {"today": [(300.0, -60.0), (260.0, -100.0)], "feet": [(300.0, -60.0), (260.0, -100.0)]}
    if len(sys.argv) > 3:
        spots = json.loads(sys.argv[3])
    jobs = [(cfg, mode, top, h, 100.0, mid, tuple(sp)) for mode in spots for sp in spots[mode]
            for top in (25.0, 50.0) for h in (50.0, 120.0) for mid in ((None,) if os.environ.get("NO_MID") else (None, 350.0))]
    t0 = time.time()
    with ProcessPoolExecutor(nw) as ex:
        res = list(ex.map(chain_job, jobs, chunksize=1))
    out = os.path.join(HERE, f"c3_chain_{sys.argv[1]}.json")
    json.dump(res, open(out, "w"), indent=0)
    print(f"== chain: {sum(1 for r in res if r['result'] and r['result']['ok'])}/{len(res)} ok, {time.time() - t0:.0f} s", flush=True)

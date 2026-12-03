"""C1-Y basket coverage, SF-OPTIMISED (box model): same checks as cover_c1.py (grasp + straight lift-out until the item bottom is
10 mm over the rim; links >= 5 mm robot/stage, 3 mm walls, 2 mm floor; stage >= 5 mm from bin/tray/laptop), bin moved to +Y
(binY.py geometry, floor BINY_FLOOR, walls 40) but, unlike cover_c1.py (first feasible), EVERY approach x z_ref in ZRS is tried and
the solution with the highest static SF at 0.25 kg is kept.  Also the max payload with static >= 3 AND dynamic >= 2 (bisection).
    BINY_FLOOR=195 ITEM_H=50 ZRS=120,160,200,240 python3 cover_best.py -> cover_best_f<F>_h<H>.json"""
import os, sys, json, math, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import binY                                   # patches c1model bin to +Y (re-imported in each spawn worker)
import c1model as M
import shelf_pick as S
import cover_c1 as C
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
ZRS = [float(z) for z in os.environ.get("ZRS", "120,160,200,240").split(",")]


def maxpay(q):
    lo, hi = 0.0, 0.6
    if not (M.sf(q, 0.0)["static"] >= 3 and M.sf(q, 0.0)["dyn"] >= 2):
        return 0.0
    for _ in range(14):
        m = 0.5 * (lo + hi); s = M.sf(q, m)
        if s["static"] >= 3 and s["dyn"] >= 2:
            lo = m
        else:
            hi = m
    return round(lo, 3)


def cell(args):
    x, y, h = args
    if "M" not in S._M:
        S._init()
    zg = M.BIN_FLOOR + h / 2.0
    rise = M.BIN_WALL_H + 10.0
    t0 = time.time(); best = None; last = None
    for zr in ZRS:
        for a in C.apprs():
            tgt = np.array([x, y, zg])
            for q, r in S.ik(M, tgt, a, zr, C.SEEDS, (0.0, 100.0, 170.0, 240.0)):
                s_ = M.sf(q, 0.25)
                if best is not None and s_["static"] <= best["sf_static"]:
                    continue
                boxes = M.stage_boxes(r, zr) + M.fixed_boxes(zr) + M.bin_boxes()
                c = M.clearance(q, r, zr, boxes)
                if c[0] < 0:
                    last = f"grasp {c[1]} {c[2]}"; continue
                sr = M.stage_vs_robot(r, zr)
                if sr[0] < 5.0:
                    last = f"stage {sr}"; continue
                ok, qq, cmin = True, q, c[0]
                for k in range(1, 5):
                    tk = tgt + np.array([0, 0, rise * k / 4])
                    sol = S.ik(M, tk, a, zr, [qq], None, r_fix=r)
                    if not sol or float(np.max(np.abs(sol[0][0] - qq))) > 0.6:
                        ok = False; last = "lift-out IK"; break
                    qq = sol[0][0]
                    ck = M.clearance(qq, r, zr, boxes); cmin = min(cmin, ck[0])
                    if ck[0] < 0:
                        ok = False; last = f"lift-out {ck[1]} {ck[2]}"; break
                if not ok:
                    continue
                best = dict(x=x, y=y, h=h, ok=True, z_ref=zr, r=round(r, 1), tilt=round(math.degrees(math.acos(-a[2]))),
                            pan_deg=round(math.degrees(q[0]), 1), sf_static=float(s_["static"]), sf_dyn=float(s_["dyn"]),
                            clear_min=round(cmin, 1), q=[round(float(v), 3) for v in q])
    if best is None:
        return dict(x=x, y=y, h=h, ok=False, why=last, secs=round(time.time() - t0))
    best["max_payload_kg_sf3_2"] = maxpay(best["q"]); best["secs"] = round(time.time() - t0)
    return best


if __name__ == "__main__":
    h = float(os.environ.get("ITEM_H", "50"))
    jobs = [(x, y, h) for y in binY.C.YS for x in C.XS]
    with ProcessPoolExecutor(int(os.environ.get("NP", "15")), mp_context=mp.get_context("spawn")) as ex:
        res = list(ex.map(cell, jobs))
    fn = os.path.join(HERE, f"cover_best_f{int(M.BIN_FLOOR)}_h{int(h)}_z{os.environ.get('ZRS', 'all').replace(',', '-')}.json")
    json.dump(res, open(fn, "w"), indent=0)
    okc = [c for c in res if c["ok"]]
    print(f"== C1-Y SF-best floor {M.BIN_FLOOR:.0f} item {h:.0f}: reach {len(okc)}/{len(res)}; static>=3 & dyn>=2 @0.25 kg: "
          f"{sum(1 for c in okc if c['sf_static'] >= 3 and c['sf_dyn'] >= 2)}; min max-payload {min((c['max_payload_kg_sf3_2'] for c in okc), default=None)}")
    for c in res:
        print({k: c.get(k) for k in ("x", "y", "ok", "z_ref", "tilt", "pan_deg", "sf_static", "sf_dyn", "max_payload_kg_sf3_2", "clear_min", "why")})

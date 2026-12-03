"""Basket-floor coverage with the owned bin raised to floor F (90 mm walls), current SO-100 module geometry, stage cable loop
(+ bundle half-width + 25 mm swing) as an obstacle. 50 mm item, TCP 25 over the floor (jaw tips ~7 mm over it).
Grid 6 x 5 (item centres 25 mm in from every wall). Pass = SO-100 links >= 3 mm from every box (>= 2 mm to the bin floor).
    PYTHONDONTWRITEBYTECODE=1 python3 cover.py 220 225 230 240"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
XS = [110.0, 150.0, 190.0, 230.0, 270.0, 300.0]
YS = [-175.0, -145.0, -115.0, -85.0, -55.0]
_M = {}


def _init():
    import bfmodel as C
    import bottom_frame_reach as R
    _M["C"], _M["R"] = C, R


def apprs():
    out = [np.array([0, 0, -1.0])]
    for t in (15.0, 30.0, 45.0):
        for az in range(0, 360, 30):
            a, tt = math.radians(az), math.radians(t)
            out.append(np.array([math.sin(tt) * math.cos(a), math.sin(tt) * math.sin(a), -math.cos(tt)]))
    return out


def cell(a):
    F, x, y, h, D = a
    C, R = _M["C"], _M["R"]
    B = C.B
    def bx(r, z):
        out = [(n, b) for n, b in B.robot_boxes(r, z) if not n.startswith("base electronics")]
        out += [("electronics tray (+parts)", (-122.0, 38.0, -188.0, -20.0, 0.0, 160.0)), ("laptop + clips", (-180.0, 180.0, -16.0, 231.0, 0.0, 140.0))]
        return out + C.bin_boxes(F, depth=D) + C.loop_boxes(r, z)
    seeds = R.SEEDS5 + [(0.9, 3.4, -1.35, -0.8, 2.5), (-0.9, 3.4, -1.35, -0.8, -2.5), (0.2, 3.44, -1.28, -0.93, 3.0),
                        (-0.2, 3.44, -1.28, -0.93, -3.0)]
    t0 = time.time(); res = None; best = None
    for ap in apprs():
        res = R.solve((x, y, F + h / 2.0), ap, bx, seeds=seeds, r_seeds=(0.0, 100.0, 170.0, 240.0))
        res["tilt_deg"] = round(math.degrees(math.acos(-ap[2])))
        if res["ok"]:
            best = res; break
        if res.get("margin") is not None and (best is None or best.get("margin") is None or res["margin"] > best["margin"]):
            best = res
    res = best or res
    out = dict(F=F, depth=D, x=x, y=y, h=h, ok=bool(res.get("ok")), r=res.get("r"), q=res.get("q"), tilt=res.get("tilt_deg"),
               margin=res.get("margin"), limiting=res.get("limiting"), why=res.get("why"), secs=round(time.time() - t0))
    if res.get("q"):
        out["pan_deg"] = round(math.degrees(res["q"][0]), 1)
    return out


if __name__ == "__main__":
    cfg = [tuple(float(u) for u in v.split(":")) for v in sys.argv[1:]] or [(230.0, 90.0)]   # floor:wall_height
    h = float(os.environ.get("ITEM_H", "50"))
    jobs = [(F, x, y, h, D) for F, D in cfg for y in YS for x in XS]
    with ProcessPoolExecutor(int(os.environ.get("NP", "9")), initializer=_init) as ex:
        res = list(ex.map(cell, jobs))
    fn = os.path.join(HERE, os.environ.get("OUT", "cover_results.json"))
    old = json.load(open(fn)) if os.path.exists(fn) else {}
    for F, D in cfg:
        rr = [c for c in res if c["F"] == F and c["depth"] == D]
        old[f"F{int(F)}_D{int(D)}_h{int(h)}"] = rr
        print(f"== floor {F:.0f} wall {D:.0f} (rim {F + D:.0f}), item {h:.0f}: {sum(c['ok'] for c in rr)}/{len(rr)} cells", flush=True)
        print("   y\\x  " + " ".join(f"{int(x):>9}" for x in XS))
        for y in YS:
            row = []
            for x in XS:
                c = next(c for c in rr if c["x"] == x and c["y"] == y)
                row.append(f"{'r%d/t%d' % (c['r'], c['tilt']) if c['ok'] else '--':>9}")
            print(f"  {int(y):>5} " + " ".join(row), flush=True)
    json.dump(old, open(fn, "w"), indent=0)

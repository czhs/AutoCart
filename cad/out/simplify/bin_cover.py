"""Bin-floor coverage map per platform option (simplify/arm_platform.md). 50 mm item, TCP 20 mm under its top, then lifted
straight up until the item bottom is 10 mm over the funnel lip. Grid = item centres 35 mm inside the walls (6 x 5) plus the
20 mm 'against the wall' ring (row/column at the walls). Legend: T top-down SF>=3, t top-down SF<3, A tilted (30/50 deg) SF>=3,
a tilted SF<3, -- not reachable.   PYTHONDONTWRITEBYTECODE=1 python3 bin_cover.py OPT [OPT ...]"""
import sys, os, json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import unload_reach_study as U

XS = [105.0, 120.0, 154.0, 188.0, 222.0, 256.0, 290.0, 305.0]
YS = [-50.0, -65.0, -90.0, -115.0, -140.0, -165.0, -180.0]


def cell(p):
    if not p.get("ok"):
        return "--"
    c = "T" if p["approach"] == "top-down" else "A"
    return c if p["sf"] >= 3.0 else c.lower()


if __name__ == "__main__":
    allres = {}
    for opt in sys.argv[1:]:
        pts = [(opt, x, y, 50.0) for y in YS for x in XS]
        with ProcessPoolExecutor(8) as ex:
            res = list(ex.map(U.bin_point, pts))
        allres[opt] = res
        inner = [p for p in res if 120 <= p["x"] <= 290 and -165 <= p["y"] <= -65]
        ok = [p for p in inner if p.get("ok")]
        ok3 = [p for p in ok if p["sf"] >= 3]
        ring = [p for p in res if p not in inner]
        print(f"== {opt}: inner grid {len(ok)}/{len(inner)} reachable ({len(ok3)} at SF>=3, min SF {min([p['sf'] for p in ok] or [0])}); "
              f"wall ring {sum(1 for p in ring if p.get('ok'))}/{len(ring)}", flush=True)
        print("   y\\x  " + " ".join(f"{int(x):>4}" for x in XS))
        for y in YS:
            print(f"  {int(y):>5} " + " ".join(f"{cell(next(p for p in res if p['x'] == x and p['y'] == y)):>4}" for x in XS), flush=True)
        json.dump(allres, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "bin_cover_results.json"), "w"), indent=0)

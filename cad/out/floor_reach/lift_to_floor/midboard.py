"""Concept 1: how much clear height must the shelf give ABOVE the bottom board?  Same checks as shelf_pick.py (box model), with a
MID board (18 mm thick, top at MID, underside MID-18) over the whole bay as an obstacle for the links (3 mm) and stage (10 mm),
and the approach set widened to near-horizontal grasps (tilt 15/30/45/60/75/90 deg outward in X-Z + top-down + 15/30 inward):
a horizontal grasp keeps the elbow outside the shelf.  Face 398 (docking mid-window), z_ref 120 (z_arm C1a 300).
    python3 midboard.py -> midboard.json"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import shelf_pick as S
from concurrent.futures import ProcessPoolExecutor


def approaches():
    out = [("down", np.array([0.0, 0.0, -1.0]))]
    for t in (15.0, 30.0):
        tt = math.radians(t); out.append((f"tilt{int(t)}in", np.array([-math.sin(tt), 0.0, -math.cos(tt)])))
    for t in (15.0, 30.0, 45.0, 60.0, 75.0, 90.0):
        tt = math.radians(t); out.append((f"tilt{int(t)}out", np.array([math.sin(tt), 0.0, -math.cos(tt)])))
    return out


S.approaches = approaches
S.SEEDS = S.SEEDS + [(0, 1.2, -1.2, 0.0, 0), (0, 1.0, -0.8, -0.3, 0), (0, 1.5, -1.8, 0.4, 0), (0, 0.8, -1.0, 0.3, 1.57)]

if __name__ == "__main__":
    jobs = [(b, h, d, 0.0, 120.0, mid, 398.0) for mid in (330.0, 420.0, 520.0) for b in (25.0, 50.0) for h in (50.0, 120.0) for d in (50.0, 100.0)]
    with ProcessPoolExecutor(int(os.environ.get("NP", "3")), initializer=S._init) as ex:
        res = list(ex.map(S.case, jobs))
    json.dump(res, open(os.path.join(HERE, "midboard.json"), "w"), indent=0)
    for r in res:
        print({k: r.get(k) for k in ("mid", "board", "h", "d", "reach", "ok", "approach", "sf_static", "sf_dyn", "clear_min",
                                      "headroom_used_over_board", "why")}, flush=True)

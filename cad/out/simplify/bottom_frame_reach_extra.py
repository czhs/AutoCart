"""Extra cells for bottom_frame_reach.py: the x 300 column (grid stopped at 270) and a retry of the failed cells with more
seeds and tilts up to 45 deg. Writes bottom_frame_reach_extra.json."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import bottom_frame_reach as R

SEEDS = R.SEEDS5 + [(0.9, 3.4, -1.35, -0.8, 2.5), (-0.9, 3.4, -1.35, -0.8, -2.5), (0.2, 3.44, -1.28, -0.93, 3.0),
                    (-0.2, 3.44, -1.28, -0.93, -3.0), (0.6, 3.46, -1.25, -1.0, 2.7), (-0.6, 3.46, -1.25, -1.0, -2.7)]


def apprs():
    out = [np.array([0, 0, -1.0])]
    for t in (15.0, 30.0, 45.0):
        for az in range(0, 360, 30):
            a, tt = math.radians(az), math.radians(t)
            out.append(np.array([math.sin(tt) * math.cos(a), math.sin(tt) * math.sin(a), -math.cos(tt)]))
    return out


def cell(b, x, y):
    for a in apprs():
        r = R.solve((x, y, b["floor_z"] + 25.0), a, lambda rr, z: R.boxes_for(b, rr, z), seeds=SEEDS, r_seeds=(0.0, 100.0, 164.0, 250.0, 339.0))
        if r["ok"]:
            r["tilt_deg"] = round(math.degrees(math.acos(-a[2])))
            return r
    return r


out = {}
for F in [float(v) for v in os.environ.get("FLOORS", "230,240").split(",")]:
    b = dict(x=(85.0, 325.0), y=(-200.0, -30.0), floor_z=F, rim_z=F + 40.0, lip=False)
    pts = [(300.0, y) for y in (-175.0, -145.0, -115.0, -85.0, -55.0)] + [tuple(p) for p in json.loads(os.environ.get("RETRY", "[]"))]
    res = []
    for x, y in pts:
        r = cell(b, x, y)
        res.append(dict(x=x, y=y, ok=r["ok"], r=r.get("r"), tilt=r.get("tilt_deg"), margin=r.get("margin"), limiting=r.get("limiting"), why=r.get("why")))
        print(F, x, y, res[-1], flush=True)
    out[str(int(F))] = res
json.dump(out, open(os.path.join(HERE, os.environ.get("OUTJSON", "bottom_frame_reach_extra.json")), "w"), indent=1)

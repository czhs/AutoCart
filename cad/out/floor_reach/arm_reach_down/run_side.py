"""CONCEPT 2, INVERTED mount: can a SIDE (horizontal-ish) approach rescue the high board and the table within the existing lift
(z_arm <= 960)?  reach.job() with armodel.tilt_dirs patched to approaches tilted 90 / 75 / 60 deg from vertical toward +X (and
+-30 deg azimuth), i.e. the gripper comes in from the robot side instead of from above. Same pass rules as reach.py.
    PYTHONDONTWRITEBYTECODE=1 NP=8 python3 run_side.py inv          -> res_side_<mount>.json
"""
import os, sys, json, math
import multiprocessing as mp
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import reach


def side_dirs(max_tilt, radial_xy=None, azimuths=8):
    out = []
    for t in (90.0, 75.0, 60.0):
        for az in (0.0, 30.0, -30.0):
            tr, ar = math.radians(t), math.radians(az)
            out.append((f"side{int(t)}@{int(az)}", np.array([math.sin(tr) * math.cos(ar), math.sin(tr) * math.sin(ar), -math.cos(tr)])))
    return out


def _init():
    reach._init()
    reach._M["M"].tilt_dirs = side_dirs


def job(a):
    r = reach.job(a)
    return r


if __name__ == "__main__":
    mounts = sys.argv[1:] or ["inv"]
    J = []
    for m in mounts:
        for h in (50.0, 120.0):
            for d in (60.0, 100.0, 150.0):
                J.append((m, "shelf", dict(board=800.0, h=h, d=d, gmax=60.0)))
        for T in (720.0, 760.0):
            for e in (340.0, 420.0):
                J.append((m, "table", dict(T=T, edge=e, d=100.0)))
    with mp.get_context("spawn").Pool(int(os.environ.get("NP", "8")), initializer=_init) as pool:
        res = pool.map(job, J, chunksize=1)
    json.dump(res, open(os.path.join(HERE, f"res_side_{'_'.join(mounts)}.json"), "w"), indent=0, default=float)
    for r in res:
        keys = {k: r[k] for k in ("board", "h", "d", "T", "edge") if k in r}
        if r.get("ok"):
            print(f"{r['mount']:>8} {keys} OK {r['approach']:>10} r {r['r']:6.1f} z {r['z_arm']:6.1f} SF0.25 {r['sf']['static']:.2f}/{r['sf']['dyn']:.2f} "
                  f"SF0.05 {r['sf05']['static']:.2f} clr {r['clear_robot'][0]}/{r['clear_env'][0]} [{r['clear_env'][1]}]", flush=True)
        else:
            print(f"{r['mount']:>8} {keys} FAIL (n_ik {r['n_ik']}) rejects {r.get('reject')}", flush=True)

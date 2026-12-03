"""CONCEPT 2: why does no stow pass for the DROP mounts?  Same grid as stow_drop.py; for each joint set records the first failing
criterion (footprint / lidar+bin height / link clearance at the lowest allowed z_arm, with the limiting pair), and the poses that are
best on link clearance. Also relaxes the footprint (allow x up to 260 = 60 mm past the base front) to see what that buys.
    PYTHONDONTWRITEBYTECODE=1 MOUNT=drop200y75 STOW_R=30 NP=4 python3 stow_diag.py     -> stow_diag_<MOUNT>_r<R>.json
"""
import os, sys, json, math
import multiprocessing as mp
from collections import Counter
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import stow_drop as SD


def job(q):
    if "M" not in SD._M:
        SD._init()
    M = SD._M["M"]; B = M.B; SR = SD.SR
    P = B.so_points_world(B.q_from(q), SR, 300.0, stride=4, links=B.MOVING_LINKS)
    A = np.vstack(list(P.values()))
    fp = dict(xmin=float(A[:, 0].min()), xmax=float(A[:, 0].max()), ymin=float(A[:, 1].min()), ymax=float(A[:, 1].max()))
    dz = max(0.0, SD.LIDAR + 10.0 - A[:, 2].min())
    inb = (A[:, 0] > SD.BIN_XY[0]) & (A[:, 0] < SD.BIN_XY[1]) & (A[:, 1] > SD.BIN_XY[2]) & (A[:, 1] < SD.BIN_XY[3])
    if inb.any():
        dz = max(dz, SD.ITEM_TOP + 10.0 - A[inb, 2].min())
    z0 = 300.0 + math.ceil(dz / 5.0) * 5.0
    if z0 > 700:
        return dict(q=list(q), fail="too low (lidar/bin)", z0=z0, **fp)
    best = (-1e9, None, None)
    for z in np.arange(z0, min(z0 + 150.0, 700.0) + 0.1, 25.0):
        c = M.clearance(q, SR, z, M.robot_boxes(SR, z) + M.bin_boxes(114.0, 90.0), stride=4)
        if c[0] > best[0]:
            best = (c[0], c[1], float(z))
    return dict(q=[float(v) for v in q], z0=z0, clear=round(best[0], 1), pair=best[1], z_arm=best[2], **fp)


if __name__ == "__main__":
    Q = [(0.0, l, e, w, 0.0) for l in np.arange(0.0, 3.51, 0.25) for e in np.arange(-3.1, 0.01, 0.25) for w in np.arange(-2.5, 1.21, 0.3)]
    Q += [(p, l, e, w, 0.0) for p in (0.6, -0.6, 1.2, -1.2) for l in np.arange(0.5, 3.51, 0.5) for e in np.arange(-3.1, 0.01, 0.5) for w in np.arange(-2.5, 1.21, 0.6)]
    with mp.get_context("spawn").Pool(int(os.environ.get("NP", "4")), initializer=SD._init) as pool:
        R = pool.map(job, Q, chunksize=25)
    in_fp = [r for r in R if r.get("clear") is not None and r["xmin"] >= -125 and r["xmax"] <= 200 and r["ymin"] >= -205 and r["ymax"] <= 245]
    relax = [r for r in R if r.get("clear") is not None and r["xmin"] >= -125 and r["xmax"] <= 260 and r["ymin"] >= -205 and r["ymax"] <= 245]
    out = dict(mount=SD.MT, r=SD.SR, n=len(Q),
               fail_low=sum(1 for r in R if r.get("fail")),
               in_footprint=len(in_fp), in_footprint_clear10=sum(1 for r in in_fp if r["clear"] >= 10),
               relaxed_x260=len(relax), relaxed_clear10=sum(1 for r in relax if r["clear"] >= 10),
               limiting_pairs_in_fp=Counter(r["pair"] for r in in_fp).most_common(8),
               best_in_fp=sorted(in_fp, key=lambda r: -r["clear"])[:8],
               best_relaxed=sorted(relax, key=lambda r: (-(r["clear"] >= 10), r["xmax"], -r["clear"]))[:8],
               best_any=sorted([r for r in R if r.get("clear") is not None], key=lambda r: -r["clear"])[:5])
    json.dump(out, open(os.path.join(HERE, f"stow_diag_{SD.MT}_r{int(SD.SR)}.json"), "w"), indent=1, default=float)
    print(json.dumps({k: v for k, v in out.items() if not k.startswith("best")}, default=float))
    for k in ("best_in_fp", "best_relaxed", "best_any"):
        print(k)
        for r in out[k][:5]:
            print("  ", {kk: (round(v, 2) if isinstance(v, float) else v) for kk, v in r.items()})

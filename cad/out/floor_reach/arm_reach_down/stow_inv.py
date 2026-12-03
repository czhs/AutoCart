"""CONCEPT 2: stow search for the INVERTED SO-100 (box model + vendor-mesh link points). 2026-11-24.
Grid over (lift, elbow, wrist) at pan 0 / roll 0, stage r 0. For each joint set: the lowest z_arm (>= 300) at which
  - every moving link point is >= 10 mm above the lidar plane (z >= 195),
  - inside the base plan outline x -125..200, y -205..245 (nothing outboard while driving),
  - over the basket footprint (x 82..328, y -203..-27) every point is >= 10 mm above the tallest binned item top
    (floor 114 + 120 mm = 234 -> z >= 244),
  - links >= 10 mm from every robot box (stage, hanger, carrier, mast, carriage, tray, laptop, base frame, cable loop) and the bin.
Ranked by z_arm (lower = lower CG), then by clearance. Writes stow_inv_results.json.
    PYTHONDONTWRITEBYTECODE=1 NP=10 python3 stow_inv.py
"""
import os, sys, json, math, itertools
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

LIDAR = 185.0; ITEM_TOP = 114.0 + 120.0
_M = {}


MT = os.environ.get("MOUNT", "inv")


def _init():
    import armodel as M, reach
    M.set_mount(**reach.parse_mount(MT)); _M["M"] = M


def job(q):
    if "M" not in _M:
        _init()
    M = _M["M"]; B = M.B
    P = B.so_points_world(B.q_from(q), 0.0, 300.0, stride=4, links=B.MOVING_LINKS)
    A = np.vstack(list(P.values()))
    if A[:, 0].min() < -125 or A[:, 0].max() > 200 or A[:, 1].min() < -205 or A[:, 1].max() > 245:
        return None
    dz = max(0.0, LIDAR + 10.0 - A[:, 2].min())
    inb = (A[:, 0] > 82) & (A[:, 0] < 328) & (A[:, 1] > -203) & (A[:, 1] < -27)
    if inb.any():
        dz = max(dz, ITEM_TOP + 10.0 - A[inb, 2].min())
    z0 = 300.0 + math.ceil(dz / 5.0) * 5.0
    for z in np.arange(z0, min(z0 + 120.0, 700.0) + 0.1, 10.0):
        c = M.clearance(q, 0.0, z, M.robot_boxes(0.0, z) + M.bin_boxes(114.0, 90.0), stride=4)
        if c[0] >= 10.0:
            Pz = A[:, 2] + (z - 300.0)
            return dict(q=[round(float(v), 3) for v in q], z_arm=float(z), clear=[round(c[0], 1), c[1]], lowest_z=round(float(Pz.min()), 1),
                        top_z=round(float(max(Pz.max(), M.so_base_box(0.0, z)[5])), 1),
                        x=[round(float(A[:, 0].min()), 1), round(float(A[:, 0].max()), 1)], y=[round(float(A[:, 1].min()), 1), round(float(A[:, 1].max()), 1)],
                        over_bin=bool(inb.any()))
    return None


if __name__ == "__main__":
    import armodel as M0
    lim = M0.LIM5
    pans = [float(v) for v in os.environ.get("PANS", "0").split(",")]
    Q = [(p, l, e, w, 0.0) for p in pans for l in np.arange(0.0, 3.51, 0.25) for e in np.arange(-3.1, 0.01, 0.25) for w in np.arange(-2.5, 1.21, 0.3)]
    with ProcessPoolExecutor(int(os.environ.get("NP", "8")), initializer=_init) as ex:
        res = [r for r in ex.map(job, Q, chunksize=20) if r]
    res.sort(key=lambda r: (r["z_arm"], -r["clear"][0]))
    json.dump(dict(n_grid=len(Q), n_ok=len(res), best=res[:40]), open(os.path.join(HERE, "stow_inv_results.json" if MT == "inv" else f"stow_{MT}_results.json"), "w"), indent=1)
    print(len(Q), "grid,", len(res), "feasible")
    for r in res[:15]:
        print(r)

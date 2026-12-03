"""CONCEPT 2 (upright SO-100 on a DROP bracket under the carrier): stow search + stow stability (box model + vendor-mesh link points).
2026-11-24. Same criteria as stow_inv.py, plus the dropped SO-100 BASE (z_arm - 68 at D 200) and the drop plate/post must stay
>= 10 mm above the tallest binned item (floor 114 + 120 = 234) wherever they are over the basket footprint.
Grid over (lift, elbow, wrist) at pan 0 / roll 0, stage r 0, plus the verified upright STOW_Q. For each joint set: the lowest
z_arm (>= 300) at which
  - every moving link point is >= 10 mm above the lidar plane (z >= 195) and inside the base plan outline x -125..200, y -205..245,
  - over the basket footprint (x 82..328, y -203..-27) every link point / base / drop hardware is >= 10 mm over the item tops (244),
  - links >= 10 mm from every robot box (stage, drop hardware, carrier, mast, carriage, tray, laptop, base frame, cable loop) and the bin.
Then stability at the best stow (stow_stab.stab, base_report edges) vs today's upright stow at z_arm 300.
    PYTHONDONTWRITEBYTECODE=1 MOUNT=drop200y0 NP=6 python3 stow_drop.py
Writes stow_<MOUNT>_results.json (key 'best' compatible with plat.py).
"""
import os, sys, json, math
import multiprocessing as mp
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

LIDAR = 185.0; ITEM_TOP = 114.0 + 120.0
MT = os.environ.get("MOUNT", "drop200y0")
SR = float(os.environ.get("STOW_R", "30"))   # stage r at the stow: the dropped base hits the fixed stage bracket (x <= -25, down to z_arm - 70) at r < ~20
BIN_XY = (82.0, 328.0, -203.0, -27.0)
_M = {}


def _init():
    import armodel as M, reach
    M.set_mount(**reach.parse_mount(MT)); _M["M"] = M


def _over_bin(b):
    return b[0] < BIN_XY[1] and b[1] > BIN_XY[0] and b[2] < BIN_XY[3] and b[3] > BIN_XY[2]


def job(q):
    if "M" not in _M:
        _init()
    M = _M["M"]; B = M.B
    P = B.so_points_world(B.q_from(q), SR, 300.0, stride=4, links=B.MOVING_LINKS)
    A = np.vstack(list(P.values()))
    if A[:, 0].min() < -125 or A[:, 0].max() > 200 or A[:, 1].min() < float(os.environ.get('FP_YMIN', '-205')) or A[:, 1].max() > 245:
        return None
    dz = max(0.0, LIDAR + 10.0 - A[:, 2].min())
    inb = (A[:, 0] > BIN_XY[0]) & (A[:, 0] < BIN_XY[1]) & (A[:, 1] > BIN_XY[2]) & (A[:, 1] < BIN_XY[3])
    if inb.any():
        dz = max(dz, ITEM_TOP + 10.0 - A[inb, 2].min())
    # fixed hardware (base + drop plate/post) over the bin
    for b in [M.so_base_box(SR, 300.0)] + [bb for _, bb in M.mount_boxes(SR, 300.0)]:
        if _over_bin(b):
            dz = max(dz, ITEM_TOP + 10.0 - b[4])
        dz = max(dz, LIDAR + 10.0 - b[4])
    z0 = 300.0 + math.ceil(dz / 5.0) * 5.0
    for z in np.arange(z0, min(z0 + 150.0, 700.0) + 0.1, 10.0):
        c = M.clearance(q, SR, z, M.robot_boxes(SR, z) + M.bin_boxes(114.0, 90.0), stride=4)
        if c[0] >= 10.0:
            Pz = A[:, 2] + (z - 300.0)
            return dict(q=[round(float(v), 3) for v in q], r=SR, z_arm=float(z), static_clear=M.static_clear(SR, z, [b for b in M.robot_boxes(SR, z, loop=False) if b[0].startswith('stage/') and b[0].split('/')[-1] not in M.DROP_DECK]), clear=[round(c[0], 1), c[1]], lowest_z=round(float(Pz.min()), 1),
                        base_bottom_z=round(float(M.so_base_box(SR, z)[4]), 1),
                        top_z=round(float(max(Pz.max(), M.so_base_box(SR, z)[5])), 1),
                        x=[round(float(A[:, 0].min()), 1), round(float(A[:, 0].max()), 1)], y=[round(float(A[:, 1].min()), 1), round(float(A[:, 1].max()), 1)],
                        over_bin=bool(inb.any()))
    return None


if __name__ == "__main__":
    import armodel as M0, reach
    import arm_so100 as A0
    Q = [tuple(float(v) for v in A0.STOW_Q[:5])]
    if os.environ.get("STOW_Q_LIST"):      # e.g. "-1.2,1.5,-3.1,-0.7,0;-1.2,1.5,-3.1,-1.3,0" (candidates from stow_diag.py)
        Q += [tuple(float(v) for v in t.split(",")) for t in os.environ["STOW_Q_LIST"].split(";")]
    else:
        Q += [(0.0, l, e, w, 0.0) for l in np.arange(0.0, 3.51, 0.25) for e in np.arange(-3.1, 0.01, 0.25) for w in np.arange(-2.5, 1.21, 0.3)]
    ctx = mp.get_context("spawn")
    with ctx.Pool(int(os.environ.get("NP", "6")), initializer=_init) as pool:
        res0 = pool.map(job, Q, chunksize=25)
    stowq = res0[0]
    res = sorted([r for r in res0 if r], key=lambda r: (r["z_arm"], -r["clear"][0]))
    out = dict(mount=MT, n_grid=len(Q), n_ok=len(res), stow_q_upright=stowq, best=res[:40])
    # stability (box model mass items: SO-100 links from robot_b, stage/carriage move with z_arm; drop hardware 0.20 kg)
    import stow_stab as S
    M0.set_mount("up")
    ref = S.robot_items(S.so_items(list(A0.STOW_Q[:5]), 0.0, 300.0, 0.19, (-10.0, -110.0, 428.0)), 300.0)
    out["ref_stab"] = S.stab(ref)
    out["ref_stab_4kg"] = S.stab(ref + [(4.0, np.array([205.0, -115.0, 154.0]))])
    M0.set_mount(**reach.parse_mount(MT))
    for tag, cand in (("best", res[0] if res else None), ("stowq", stowq)):
        if not cand:
            continue
        z = cand["z_arm"]; px = M0.pan_xy(SR)[0]
        hw = (0.20, (px - 30.0, -110.0, M0.face_z(z) + 20.0))
        it = S.robot_items(S.so_items(cand["q"], SR, z, *hw), z)
        out[f"{tag}_stab"] = S.stab(it)
        out[f"{tag}_stab_4kg"] = S.stab(it + [(4.0, np.array([205.0, -115.0, 154.0]))])
    json.dump(out, open(os.path.join(HERE, f"stow_{MT}_r{int(SR)}_results.json"), "w"), indent=1, default=float)
    print(len(Q), "grid,", len(res), "feasible; STOW_Q:", stowq)
    for r in res[:10]:
        print(r)
    for k in ("ref_stab", "ref_stab_4kg", "best_stab", "best_stab_4kg", "stowq_stab", "stowq_stab_4kg"):
        if k in out:
            print(k, out[k]["mass"], out[k]["cg"], out[k]["weakest"])

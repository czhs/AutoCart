"""CONCEPT 2: shelf headroom needed over the LOW board (box model + vendor-mesh link points). For every verified low-board grasp in the
given result files: the highest SO-100 link point (and the dropped base / drop plate) that is over the shelf (x > face + shift) at the
grasp and at the +80 mm pre-grasp (TCP backed out along the approach, same r / z_arm, IK seeded from the grasp). This is the
minimum free height the bottom shelf bay needs (board above it must be higher than this + ~10 mm).
    PYTHONDONTWRITEBYTECODE=1 python3 headroom.py res_c2_sga_<mount>.json ...      -> headroom_results.json
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import armodel as M, reach
B = M.B

out = []
for fn in sys.argv[1:]:
    for r_ in json.load(open(os.path.join(HERE, fn))):
        if not r_.get("ok") or r_.get("task") != "shelf" or r_["board"] > 300:
            continue
        M.set_mount(**reach.parse_mount(r_["mount"]))
        face = M.SHELF_FACE + r_.get("shift", 0.0)
        q, r, z = r_["q"], r_["r"], r_["z_arm"]
        tgt = np.array(r_["target"], float)
        p, a, j = B.tcp_world(B.q_from(q), r, z)
        rows = []
        for tag, qq in (("grasp", q), ("pregrasp80", None)):
            if qq is None:
                s = M.solve(tgt - a * 80.0, a, r_rng=(r, r), z_rng=(z, z), seeds=[tuple(q)], r_seeds=(r,), z_seeds=[z])
                if not s:
                    rows.append((tag, None)); continue
                qq = s[0][:5]
            P = B.so_points_world(B.q_from(qq), r, z, stride=2, links=B.MOVING_LINKS)
            A = np.vstack(list(P.values()))
            over = A[A[:, 0] > face]
            rows.append((tag, round(float(over[:, 2].max()), 1) if len(over) else None))
        bb = M.so_base_box(r, z)
        out.append(dict(mount=r_["mount"], board=r_["board"], h=r_["h"], d=r_["d"], r=r, z_arm=z,
                        link_top_over_shelf=dict(rows), base_front_x=round(float(bb[1]), 1), base_bottom_z=round(float(bb[4]), 1)))
json.dump(out, open(os.path.join(HERE, "headroom_results.json"), "w"), indent=1, default=float)
for o in out:
    print(o)
hs = [v for o in out for v in o["link_top_over_shelf"].values() if v is not None]
print("max link z over the shelf (grasp + pre-grasp):", max(hs) if hs else None)

"""CONCEPT 2: closed-form push-tip at the verified grasp / place poses (box-model mass items, base_report.json edges; same method
as plat.py section 3 and the dynamics.md closed form): F_tip = M g margin_edge / z_TCP for every support edge, empty basket and 4 kg
in the basket. Reference = today's upright SO-100 at its high pick (pick_high: r 339, z_arm 800, B_final pose).
    PYTHONDONTWRITEBYTECODE=1 python3 pushtip.py res_a.json [res_b.json ...]      -> pushtip_results.json
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import armodel as M, reach
import stow_stab as S
B = M.B

BASKET4 = (4.0, np.array([205.0, -115.0, 154.0]))


def case(q, r, z, item_kg=0.25):
    tcp = np.asarray(B.tcp_world(B.q_from(q), r, z)[0], float)
    hw = (0.20 if M.MOUNT["kind"] != "up" else 0.19, (M.pan_xy(r)[0] - 30.0, M.pan_xy(r)[1], M.face_z(z)))
    it = S.robot_items(S.so_items(q, r, z, *hw), z) + [(item_kg, tcp)]
    o = {}
    for tag, items in (("empty", it), ("basket4", it + [BASKET4])):
        st = S.stab(items)
        F = {row["edge"]: round(st["mass"] * 9.81 * row["margin_mm"] / tcp[2], 1) for row in st["rows"]}
        o[tag] = dict(min_N=min(F.values()), edge=min(F, key=F.get), tip_accel_g=float(st["weakest"]["accel_g"]))
    return round(float(tcp[2]), 1), o


out = []
M.set_mount("up")
zt, o = case([0.0, 1.658, -0.459, 0.03, 0.0], 339.0, 800.0)
out.append(dict(mount="up (today)", case="pick_high ref (B_final pose)", tcp_z=zt, **o))
for fn in sys.argv[1:]:
    for r_ in json.load(open(os.path.join(HERE, fn))):
        if not r_.get("ok"):
            continue
        M.set_mount(**reach.parse_mount(r_["mount"]))
        zt, o = case(r_["q"], r_["r"], r_["z_arm"])
        out.append(dict(mount=r_["mount"], case={k: r_[k] for k in ("task", "board", "h", "d", "dy", "T", "edge", "x", "y") if k in r_},
                        tcp_z=zt, **o))
json.dump(out, open(os.path.join(HERE, "pushtip_results.json"), "w"), indent=1, default=float)
for row in out:
    print(row["mount"], row["case"], "tcp_z", row["tcp_z"], "empty", row["empty"]["min_N"], row["empty"]["edge"], "| 4kg", row["basket4"]["min_N"], row["basket4"]["edge"])

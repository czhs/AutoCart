"""CONCEPT 2 platform checks for one mount token (box model): mount hardware + SO-100 base vs the fixed stage / robot over the
stage stroke, stow-pose stability (tip accel) vs today's upright stow, and closed-form push-tip at given pick poses.
    PYTHONDONTWRITEBYTECODE=1 python3 plat.py <mount> <stow_json_key> [res_*.json ...]
Writes plat_<mount>.json.
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import armodel as M, reach
import stow_stab as S
B = M.B
import arm_so100 as A

mt = sys.argv[1]
out = dict(mount=mt)
M.set_mount(**reach.parse_mount(mt))
# 1. mount + base vs fixed stage parts and fixed robot boxes, r 0..339 (all move together with z_arm except mast/tray/bin)
fixed = []
for z in (300.0, 600.0, 960.0):
    rb = [(n, b) for n, b in B.robot_boxes(0.0, z) if n.startswith("stage/")]
    mv = {n for n, b, m in [(n, b, m) for n, b, m in B._ST["bb"]] if m}
    stage_fixed = [(n, b) for n, b in rb if n.split("/")[-1] not in {x for x in mv} and n.split("/")[-1] not in M.DROP_DECK]
    other = [(n, b) for n, b in M.robot_boxes(0.0, z, loop=False) if not n.startswith("stage/") and not n.startswith(("hanger", "side plate", "drop"))]
    other += M.bin_boxes(114.0, 90.0)
    worst = (1e9, None)
    for r in np.arange(0.0, 339.1, 10.0):
        parts = [("so100 base", M.so_base_box(r, z))] + M.mount_boxes(r, z)
        for pn, pb in parts:
            for sn, sb in stage_fixed + other:
                d = B._bb_dist(pb, sb)
                if d < worst[0]:
                    worst = (round(d, 1), f"{pn} vs {sn} at r {r:.0f}")
    fixed.append(dict(z_arm=z, min_clear=worst))
out["mount_vs_fixed"] = fixed
# 2. stability at the stow (stow json: list of dict with q,z_arm)
stw = json.load(open(os.path.join(HERE, sys.argv[2])))["best"][0]
q = stw["q"]
M.set_mount("up")
ref = S.robot_items(S.so_items(list(A.STOW_Q[:5]), 0.0, 300.0, 0.19, (-10.0, -110.0, 428.0)), 300.0)
out["ref_stow"] = S.stab(ref)
M.set_mount(**reach.parse_mount(mt))
hz = M.face_z(stw["z_arm"])
hc = (M.pan_xy(0.0)[0] - 22.0, -110.0, hz + 60.0)
it = S.robot_items(S.so_items(q, 0.0, stw["z_arm"], 0.26, hc), stw["z_arm"])
out["stow"] = dict(pose=stw, stab=S.stab(it))
it4 = it + [(4.0, np.array([205.0, -115.0, 114.0 + 40.0]))]
ref4 = ref + [(4.0, np.array([205.0, -115.0, 114.0 + 40.0]))]
out["stow_4kg_basket"] = S.stab(it4); out["ref_stow_4kg_basket"] = S.stab(ref4)
# 3. push-tip at picks: F = M g margin / z_tcp (worst edge)
pk = []
for fn in sys.argv[3:]:
    for r_ in json.load(open(os.path.join(HERE, fn))):
        if not r_.get("ok"):
            continue
        M.set_mount(**reach.parse_mount(r_["mount"]))
        zt = r_["target"][2]
        tcp = B.tcp_world(B.q_from(r_["q"]), r_["r"], r_["z_arm"])[0]
        items = S.robot_items(S.so_items(r_["q"], r_["r"], r_["z_arm"], 0.26, (M.pan_xy(r_["r"])[0], -110.0, M.face_z(r_["z_arm"]))), r_["z_arm"])
        items.append((0.25, np.asarray(tcp, float)))
        st = S.stab(items)
        Mt = st["mass"]
        F = {row["edge"]: round(Mt * 9.81 * row["margin_mm"] / zt, 1) for row in st["rows"]}
        pk.append(dict(case={k: r_[k] for k in ("task", "board", "h", "d", "x", "y", "T", "edge") if k in r_}, tcp_z=zt,
                       min_push_N=min(F.values()), worst=min(F, key=F.get), tip_accel_g=st["weakest"]["accel_g"]))
out["push_tip"] = pk
json.dump(out, open(os.path.join(HERE, f"plat_{mt}.json"), "w"), indent=1, default=float)
print(json.dumps({k: v for k, v in out.items() if k != "push_tip"}, default=float)[:4000])
for p in pk:
    print(p)

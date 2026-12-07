"""Long fingers: tip stability of the new stow (best of lf_stow_E<E>.json) vs today's stow, 4 kg in today's bin (as plat.py /
c3_aux.py). Push-tip force per edge scaled from c3_aux's closed-form 'today' forces by the margin ratio (same method as concept 3a).
Also the low-board pick pose (worst static moment: 0.25 kg item, arm reaching out at r ~ 339) for the side-edge margin.
    LF_E=300 python3 lf_stab.py -> lf_stab_E<E>.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "arm_reach_down"))
import numpy as np
import lf_model as F
import stow_stab as S
M, B = F.M, F.B
import arm_so100 as A
E = int(F.E)
DECK = (0.19, (-10.0, -110.0, 428.0))
BASKET4 = (4.0, np.array([205.0, -115.0, 154.0]))


def fingers_item(q, r, z):
    T = B.link_T_world(B.q_from(q), r, z)["gripper"]
    return (F.FKG, (T[:3, :3] @ (F.FCOM_MM / 1000.0)) + T[:3, 3])


def items(q, r, z, fingers=True, payload=None):
    it = S.so_items(q, r, z, DECK[0], (DECK[1][0] + r, DECK[1][1], z + 128.0))
    if fingers:
        it.append(fingers_item(q, r, z))
    if payload:
        p, _, _ = B.tcp_world(B.q_from(q), r, z); it.append((payload, p))
    return S.robot_items(it, z) + [BASKET4]


c3 = json.load(open(os.path.join(HERE, "..", "c3_aux_374_125_130_0.json")))["push_tip_closed_form"]
stw = json.load(open(os.path.join(HERE, f"lf_stow_E{E}.json")))["best"][0]
ref = S.stab(items(list(A.STOW_Q[:5]), 0.0, 300.0, fingers=False))
new = S.stab(items(stw["q"], 0.0, 300.0))
out = dict(E=E, stow_q=stw["q"], ref=ref, new=new, push=[])
for rr, rn in zip(ref["rows"], new["rows"]):
    t = c3.get(rr["edge"])
    f = None if not t else round(t["tip_force_today_N_scaled"] * rn["margin_mm"] / max(t["margin_today"], 1e-6), 1)
    out["push"].append(dict(edge=rr["edge"], margin_today=rr["margin_mm"], margin_new=rn["margin_mm"], tip_force_new_N_scaled=f,
                            tip_force_today_N=None if not t else t["tip_force_today_N_scaled"]))
low = json.load(open(os.path.join(HERE, f"lf_E{E}_shelf_low_old.json")))
pk = [r for r in low if r.get("ok") and r.get("mid") is None]
out["pick_poses"] = []
for r in pk:
    s = S.stab(items(r["q"], r["r"], r["z_arm"], payload=0.25 if r["d"] <= 100 else 0.05))
    out["pick_poses"].append(dict(board=r["board"], h=r["h"], d=r["d"], weakest=s["weakest"]))
json.dump(out, open(os.path.join(HERE, f"lf_stab_E{E}.json"), "w"), indent=1, default=float)
print(json.dumps(dict(E=E, ref_weak=ref["weakest"], new_weak=new["weakest"], cg_ref=ref["cg"], cg_new=new["cg"], push=out["push"],
                      worst_pick=min(out["pick_poses"], key=lambda p: p["weakest"]["accel_g"])), default=float))

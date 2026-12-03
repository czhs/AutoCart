"""SO-100 top-down reach envelope vs depth below its base bottom (simplify/arm_platform.md, unload).
For depth dz = base bottom - TCP (mm) and horizontal distance k of the TCP from the pan axis: is there a top-down (or 30 deg
lean-back) IK solution whose links stay >= 5 mm outside the SO-100 base box, and what is the static SF at 0.25 kg (x1.2 arm)?
Read-only reuse of cad/so100/B_final/robot_b.py.  PYTHONDONTWRITEBYTECODE=1 python3 envelope_study.py"""
import json, os, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import unload_reach_study as U
B = U.B
R, Z = 0.0, 300.0                       # pan at x 41, base bottom at 432
BASE = 432.0


def job(a):
    dz, k, mode = a
    tgt = [B.PAN_X0 + k, B.Y0, BASE - dz]
    ap = (0.0, 0.0, -1.0) if mode == "down" else ("tilt", 30.0, "in")
    best = None
    for q in U.ik(tgt, ap, R, Z, U.SEEDS_R):
        P = B.so_points_world(B.q_from(q), R, Z, stride=6, links=["lower_arm", "wrist", "gripper", "jaw"])
        A = np.vstack(list(P.values()))
        if float(B._box_sd(A, (B.PAN_X0 - 70, B.PAN_X0 + 26, -165.5, -54.5, 300.0, BASE + 40)).min()) < 5.0:
            continue
        s = U.sf(B.q_from(q), R, Z)
        best = s if best is None else max(best, s)
    return dict(dz=dz, k=k, mode=mode, sf=None if best is None else round(best, 2))


if __name__ == "__main__":
    jobs = [(dz, k, m) for m in ("down", "lean-back30") for dz in (60, 100, 140, 180, 220, 260) for k in range(40, 321, 20)]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(job, jobs))
    json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "envelope_results.json"), "w"), indent=0)
    for m in ("down", "lean-back30"):
        print(f"== {m}: static SF at 0.25 kg (x1.2 arm), '--' = no clear IK")
        print("  dz\\k " + " ".join(f"{k:>5}" for k in range(40, 321, 20)))
        for dz in (60, 100, 140, 180, 220, 260):
            print(f"  {dz:>4} " + " ".join(f"{(r['sf'] if r['sf'] is not None else '--'):>5}" for r in res if r["mode"] == m and r["dz"] == dz))

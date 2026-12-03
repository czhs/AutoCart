"""Concept 1: table place (top T 720 / 760), item 50 mm held at mid-height (TCP = T + 25), d mm in from the table edge, box
model (bottom_frame_reach.table_place boxes: 25 mm top slab + 75 mm apron set 30 mm back).  Stage r free, z_ref from a list
inside each variant's window.  PASS = links >= 5 mm from robot / stage / table (3 mm for the 'board'-type top is NOT used: 5),
stage + SO-100 base box >= 10 mm from the table, static SF >= 3 (0.25 kg), dynamic >= 2.
    PYTHONDONTWRITEBYTECODE=1 python3 table_c1.py -> table_c1.json"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import shelf_pick as S


def job(args):
    edge, T, d, zr = args
    M = S._M["M"]; B = M.B
    slab = ("table top", (edge, edge + 700.0, -600.0, 400.0, T - 25.0, T))
    apron = ("table apron", (edge + 30.0, edge + 700.0, -600.0, 400.0, T - 100.0, T))
    tgt = np.array([edge + d, -110.0, T + 25.0])
    best = None; why = None
    apps = S.approaches() + [("tilt45out", np.array([math.sin(math.radians(45)), 0.0, -math.cos(math.radians(45))]))]
    for an, a in apps:
        for q, r in S.ik(M, tgt, a, zr, S.SEEDS, (339.0, 250.0)):
            boxes = M.stage_boxes(r, zr) + M.fixed_boxes(zr) + M.bin_boxes() + [slab, apron]
            c = M.clearance(q, r, zr, boxes)
            if c[0] < 0:
                why = f"{c[1]} {c[2]}"; continue
            sv = M.stage_vs([slab, apron], r, zr)
            if sv[0] < 10.0:
                why = f"stage vs table {sv}"; continue
            s_ = M.sf(q, 0.25)
            cand = dict(ok=bool(s_["static"] >= 3.0 and s_["dyn"] >= 2.0), approach=an, r=round(r, 1), sf_static=float(s_["static"]),
                        sf_dyn=float(s_["dyn"]), clear=round(c[0], 1))
            if best is None or (cand["ok"], cand["sf_static"]) > (best["ok"], best["sf_static"]):
                best = cand
    out = dict(edge=edge, T=T, d=d, z_ref=zr, z_arm_C1a=zr + 180.0, z_arm_C1b=zr + 120.0)
    out.update(best or dict(ok=False, why=why))
    return out


if __name__ == "__main__":
    jobs = [(e, T, d, T + dz) for e in (420.0, 340.0) for T in (720.0, 760.0) for d in (100.0, 200.0, 250.0)
            for dz in (-160.0, -100.0, -40.0, 20.0, 80.0) if T + dz <= 840.0]
    with ProcessPoolExecutor(int(os.environ.get("NP", "9")), initializer=S._init) as ex:
        res = list(ex.map(job, jobs))
    json.dump(res, open(os.path.join(HERE, "table_c1.json"), "w"), indent=0)
    for r in res:
        print(r, flush=True)

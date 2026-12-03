"""Variant V55: owned bin walls cut to 55 mm (rim still at the spine top, floor 35 mm higher) + low stop z_s 210.
Re-runs basket coverage, floor picks (25 / 50 mm boards) and the lowest-TCP probe. Writes ../study_variant_v55_x40.json"""
import os, sys, json
import numpy as np
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import bim_model as M
M.BIN["h"] = 55.0; M.BIN["x"] = (-105.0, 135.0)
M.ZS_RANGE = (210.0, M.ZS_RANGE[1])
import bim_study as S

def T(t):
    k = t[0]
    if k == "cover": return t, S.cover_cell(t[1])
    if k == "floor":
        tgt, s = S.shelf_pick(t[1], t[2], 210.0, t[3], headroom=420.0 - t[1] - 18.0)
        return t, dict(sol=s)
    if k == "lowest": return S._task(t)

if __name__ == "__main__":
    J = [("cover", (c, a, 500.0)) for c in S.bin_cells() for a in (0, 1)]
    J += [] and [("floor", b, d, xp) for b in (25.0, 50.0) for d in (40.0, 60.0, 100.0) for xp in (155.0, 125.0)]
    J += [] and [("lowest", float(z)) for z in np.arange(20.0, 70.0, 5.0)]
    with Pool(12) as p: R = p.map(T, J, chunksize=1)
    out = dict(cover=[r for t, r in R if t[0] == "cover"], floor={str(t[1:]): r for t, r in R if t[0] == "floor"},
               lowest=[dict(z=t[1], ok=bool(r["sol"])) for t, r in R if t[0] == "lowest"])
    json.dump(out, open(os.path.join(HERE, "..", "study_variant_v55_x40.json"), "w"), indent=1, default=float)
    print("done")

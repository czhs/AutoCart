"""Concept 1: basket CONTENTS vs the lowered stage (box model).  The spine, drag chain, carrier, deck and SO-100 base pass OVER the
-Y bin (x 85..325, y -200..-30, floor 114).  For each z_ref (lift low positions) and stage r, the tallest item that may stand at
each y band of the bin without touching the stage part above it (5 mm margin).  Also the +Y-bin (C1-Y) lateral gap.
    python3 contents_clear.py -> contents_clear.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c1model as M
B = M.B
BIN = (85.0, 325.0, -200.0, -30.0)
out = {}
for zr in (120.0, 135.0, 150.0, 184.0, 210.0, 240.0, 300.0):
    rows = {}
    ys = np.arange(-200.0, -29.0, 5.0)
    hmax = {float(y): 1e9 for y in ys}
    for r in (0.0, 100.0, 200.0, 339.0):
        parts = M.stage_boxes(r, zr) + [("so100 base", B._so_base_box(r, zr))]
        for n, b in parts:
            if b[1] < BIN[0] or b[0] > BIN[1]:
                continue
            for y in ys:
                if b[2] <= y <= b[3]:
                    h = b[4] - M.BIN_FLOOR - 5.0
                    if h < hmax[float(y)]:
                        hmax[float(y)] = h
                        rows[float(y)] = (n, r)
    band = []
    for y in ys:
        band.append(dict(y=float(y), max_item_h=round(min(hmax[float(y)], 999.0), 0), limiter=rows.get(float(y))))
    out[f"z_ref{int(zr)}"] = dict(z_arm_C1a=zr + 180, z_arm_C1b=zr + 120, bands=band,
                                  frac_bin_width_ok_120=round(sum(1 for b in band if b["max_item_h"] >= 120) / len(band), 2),
                                  frac_bin_width_ok_50=round(sum(1 for b in band if b["max_item_h"] >= 50) / len(band), 2),
                                  worst=min(b["max_item_h"] for b in band))
# C1-Y: lateral gap stage (any r, any z_ref) to the +Y bin wall (y -33)
gap = 1e9
for r in (0.0, 100.0, 200.0, 339.0):
    for n, b in M.stage_boxes(r, 120.0) + [("so100 base", B._so_base_box(r, 120.0))]:
        if b[1] >= 82.0 and b[0] <= 328.0:
            gap = min(gap, -33.0 - b[3])
out["C1Y_stage_to_bin_wall_gap_mm"] = round(gap, 1)
json.dump(out, open(os.path.join(HERE, "contents_clear.json"), "w"), indent=1, default=str)
for k, v in out.items():
    if k.startswith("z_ref"):
        print(k, "worst", v["worst"], "frac>=50", v["frac_bin_width_ok_50"], "frac>=120", v["frac_bin_width_ok_120"])
        seen = None
        for b in v["bands"]:
            s = (b["max_item_h"], b["limiter"][0] if b["limiter"] else None)
            if s != seen:
                print("   y", b["y"], "max h", s); seen = s
print("C1Y gap", out["C1Y_stage_to_bin_wall_gap_mm"])

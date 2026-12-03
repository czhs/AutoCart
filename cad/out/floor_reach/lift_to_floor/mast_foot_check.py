"""Concept 1: does the lowered stage (z_ref 120..150) + its hanger clear the MAST FOOT hardware?  Uses the real mast.py CAD parts
(CadQuery solids, bounding boxes) at z_arm 300 (C1a: motor stays at the foot) and the c1model stage boxes.  Bounding-box distance
(conservative: bbox clear => solids clear; bbox overlap => check solids with OCC distance).
    python3 mast_foot_check.py -> mast_foot_check.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import c1model as M
import mast
import cadquery as cq
out = {}
mp = []
for n, prov, wp in mast.parts(dict(z_arm=300.0)):
    try:
        bb = wp.val().BoundingBox() if hasattr(wp, "val") else wp.BoundingBox()
    except Exception as e:
        continue
    if bb.zmin > 600:
        continue
    mp.append((n, (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax), wp))
out["mast_parts_low"] = {n: [round(v, 1) for v in b] for n, b, _ in mp}


def bbd(a, b):
    import math
    dx = max(a[0] - b[1], b[0] - a[1], 0.0); dy = max(a[2] - b[3], b[2] - a[3], 0.0); dz = max(a[4] - b[5], b[4] - a[5], 0.0)
    if dx == dy == dz == 0.0:
        return -min(a[1] - b[0], b[1] - a[0], a[3] - b[2], b[3] - a[2], a[5] - b[4], b[5] - a[4])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


rows = []
for zr in (120.0, 150.0):
    for r in (0.0, 339.0):
        st = M.stage_boxes(r, zr) + [("stage hanger (new bracket)", (-125.0, -95.0, -146.0, -65.0, zr + 45.0, zr + 180.0 + 70.0))]
        for sn, sb in st:
            for n, b, wp in mp:
                if n in ("mast_2040x1000",):
                    continue
                d = bbd(sb, b)
                if d < 10.0:
                    rows.append(dict(z_ref=zr, r=r, stage=sn, mast=n, bbox_dist=round(d, 1)))
# the mast column itself vs the hanger/stage root (the hanger bolts to the carriage face x -125, so only check others)
out["near_pairs_lt10mm"] = rows
json.dump(out, open(os.path.join(HERE, "mast_foot_check.json"), "w"), indent=1)
for n, b in out["mast_parts_low"].items():
    print(f"{n:24s}", b)
print("near pairs (<10 mm bbox):")
for r in rows:
    print(" ", r)

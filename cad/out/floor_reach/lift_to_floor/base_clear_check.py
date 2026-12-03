"""Concept 1: lowered stage vs the REAL base.py CAD (solids).  Stage parts are c1model boxes at (r, z_ref); base parts are the
actual CadQuery solids of base.parts().  Pairs whose bounding boxes come within 15 mm get an exact OCC distance
(box solid <-> real solid).  The bin (base.BIN, walls 90 today) is reported separately (Concept 1 cuts it to 40).
    python3 base_clear_check.py -> base_clear_check.json"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import c1model as M
import base
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape


def bbd(a, b):
    dx = max(a[0] - b[1], b[0] - a[1], 0.0); dy = max(a[2] - b[3], b[2] - a[3], 0.0); dz = max(a[4] - b[5], b[4] - a[5], 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


BP = []
for n, prov, wp in base.parts():
    try:
        s = wp.val() if hasattr(wp, "val") else wp
        bb = s.BoundingBox()
    except Exception:
        continue
    BP.append((n, s, (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)))
rows = []; worst = {}
for zr in (120.0, 135.0, 150.0):
    for r in (0.0, 100.0, 200.0, 339.0):
        st = M.stage_boxes(r, zr) + [("so100 base", M.B._so_base_box(r, zr))]
        for sn, sb in st:
            sol = cq.Solid.makeBox(sb[1] - sb[0], sb[3] - sb[2], sb[5] - sb[4], cq.Vector(sb[0], sb[2], sb[4]))
            for n, s, b in BP:
                if bbd(sb, b) > 15.0:
                    continue
                d = BRepExtrema_DistShapeShape(sol.wrapped, s.wrapped); d.Perform()
                dist = round(d.Value(), 1)
                rows.append(dict(z_ref=zr, r=r, stage=sn, base=n, dist=dist))
                k = (zr, n)
                if k not in worst or dist < worst[k][0]:
                    worst[k] = (dist, sn, r)
out = dict(pairs=rows, worst_per_base_part={f"z_ref{int(k[0])} {k[1]}": v for k, v in sorted(worst.items())})
json.dump(out, open(os.path.join(HERE, "base_clear_check.json"), "w"), indent=1)
for k, v in out["worst_per_base_part"].items():
    print(k, v)

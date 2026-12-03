"""C1-Y: what real base.py / mast.py parts occupy the proposed +Y bin volume (x 82..328, y -33..143, z 140..260)?  Real CAD
bounding boxes + exact OCC distance to the bin envelope box.   python3 binY_space.py -> binY_space.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import base, mast
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
ENV = (82.0, 328.0, -33.0, 143.0, 140.0, 260.0)
env = cq.Solid.makeBox(ENV[1] - ENV[0], ENV[3] - ENV[2], ENV[5] - ENV[4], cq.Vector(ENV[0], ENV[2], ENV[4]))
rows = []
for src, P in (("base", base.parts()), ("mast", mast.parts(dict(z_arm=300.0)))):
    for n, prov, wp in P:
        s = wp.val() if hasattr(wp, "val") else wp
        bb = s.BoundingBox()
        if bb.xmax < ENV[0] - 60 or bb.xmin > ENV[1] + 60 or bb.ymax < ENV[2] - 60 or bb.ymin > ENV[3] + 60 or bb.zmax < ENV[4] - 60 or bb.zmin > ENV[5] + 60:
            continue
        d = BRepExtrema_DistShapeShape(env.wrapped, s.wrapped); d.Perform()
        rows.append(dict(src=src, part=n, dist=round(d.Value(), 1), bbox=[round(v) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)]))
rows.sort(key=lambda r: r["dist"])
json.dump(rows, open(os.path.join(HERE, "binY_space.json"), "w"), indent=1)
for r in rows:
    print(r)

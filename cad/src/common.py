"""Shared CadQuery helpers for AutoCart. Subsystems import from here; keep it stable.

Run everything from the cad/ directory:  python3 src/<subsystem>.py
"""
import os, json, functools
import cadquery as cq

CAD_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
VENDOR = os.path.join(CAD_DIR, "vendor")
OUT = os.path.join(CAD_DIR, "out")
STL_DIR = os.path.join(OUT, "stl")
os.makedirs(STL_DIR, exist_ok=True)

# colour by provenance (matches the review page legend)
C_BOUGHT = cq.Color(0.89, 0.44, 0.12)
C_OWNED = cq.Color(0.55, 0.58, 0.62)
C_PRINTED = cq.Color(0.18, 0.56, 0.51)
C_ALU = cq.Color(0.78, 0.80, 0.82)
C_DARK = cq.Color(0.15, 0.15, 0.17)

VENDOR_FILES = {
    "wheel_90x10": "pololu-wheel-90x10mm-white.step",        # axis along local X, centred at origin
    "hub_6mm_m3": "pololu_hub_6mm_m3.step",                  # axis along local Z, flange face near z=0
    "ball_caster_1in": "pololu_ball_caster_1in.step",        # axis along local Y; mount face y≈29, ball bottom y≈0
    "gearmotor_37d": "37d-gearmotor-50-70-encoder.step",     # Pololu 37D stand-in for DFRobot FIT0186 (rev1)
    "gearmotor_37d_131": "37d-gearmotor-100-131-150-encoder.step",  # stand-in for DFRobot FIT0185 131:1 (current drive motor)
    "nema17": "adafruit_324_nema17.step",                    # shaft along local +Y
    "drv8871": "adafruit_3190_drv8871.step",
    "bno085": "adafruit_4754_bno085.step",
    "vl53l4cd": "adafruit_5396_vl53l4cd.step",
    "amg8833": "adafruit_3538_amg8833.step",
}


@functools.lru_cache(maxsize=None)
def _load(name):
    return cq.importers.importStep(os.path.join(VENDOR, VENDOR_FILES[name]))


def vendor(name):
    """Return the vendor STEP as a Workplane (cached). Inspect .val().BoundingBox() to learn its local frame."""
    return _load(name)


def bbox(wp):
    b = (wp.val() if isinstance(wp, cq.Workplane) else wp).BoundingBox()
    return dict(x=(round(b.xmin, 2), round(b.xmax, 2)), y=(round(b.ymin, 2), round(b.ymax, 2)), z=(round(b.zmin, 2), round(b.zmax, 2)))


def vslot(profile, length):
    """V-slot extrusion along +Z from z=0 to z=length, centred on XY origin.
    2020 -> 20x20; 2040 -> 20 (X) x 40 (Y). Simplified slots: 6.2 mm opening, 6 mm deep, centre bore 4.2."""
    w, h = (20.0, 20.0) if profile == "2020" else (20.0, 40.0)
    body = cq.Workplane("XY").rect(w, h).extrude(length)
    cells = [(0.0, 0.0)] if profile == "2020" else [(0.0, -10.0), (0.0, 10.0)]
    for cx, cy in cells:
        body = body.cut(cq.Workplane("XY").center(cx, cy).circle(2.1).extrude(length))
        for dx, dy, sw, sh in [(10 - 3, 0, 6, 6.2), (-10 + 3, 0, 6, 6.2)]:
            body = body.cut(cq.Workplane("XY").center(cx + dx, cy + dy).rect(sw, sh).extrude(length))
    ends = [(0.0, h / 2 - 3, 6.2, 6)] + [(0.0, -h / 2 + 3, 6.2, 6)]
    for cx, cy, sw, sh in ends:
        body = body.cut(cq.Workplane("XY").center(cx, cy).rect(sw, sh).extrude(length))
    return body


def mgn12_rail(length):
    """MGN12 rail along +X from x=0, width 12 (Y, centred), height 8 (Z from 0). Holes M3 @ 25 pitch."""
    r = cq.Workplane("XY").box(length, 12, 8, centered=(False, True, False))
    n = int((length - 10) // 25) + 1
    pts = [(12.5 + i * 25, 0) for i in range(n) if 12.5 + i * 25 < length]
    return r.faces(">Z").workplane().pushPoints([(p[0] - length / 2, p[1]) for p in pts]).cboreHole(3.5, 6, 3.5)


def mgn12h_block():
    """MGN12H carriage centred at origin in X/Y, sitting on a rail whose top is z=8: block spans z 3..13 (H=13 from rail base).
    27 wide (Y) x 45.4 long (X); top holes M3 on 20 (X) x 20 (Y)."""
    b = cq.Workplane("XY").box(45.4, 27, 10).translate((0, 0, 8))
    return b.faces(">Z").workplane().rect(20, 20, forConstruction=True).vertices().hole(2.5, 6)


def gt2_pulley(teeth=20, bore=5.0, belt_w=6.0):
    """Flanged GT2 pulley, axis along +Z, hub below. PD = teeth*2/pi."""
    pd = teeth * 2.0 / 3.14159265
    hub = cq.Workplane("XY").circle(8).circle(bore / 2).extrude(7)
    fl1 = cq.Workplane("XY").workplane(offset=7).circle(pd / 2 + 2.0).circle(bore / 2).extrude(1)
    teeth_ = cq.Workplane("XY").workplane(offset=8).circle(pd / 2 - 0.38).circle(bore / 2).extrude(belt_w + 1)
    fl2 = cq.Workplane("XY").workplane(offset=9 + belt_w).circle(pd / 2 + 2.0).circle(bore / 2).extrude(1)
    return hub.union(fl1).union(teeth_).union(fl2)


def gt2_idler(bore=5.0):
    """Toothless flanged idler (F625ZZ pair style): OD 13 running surface, 18 flanges, 8.5 tall, axis +Z."""
    core = cq.Workplane("XY").circle(6.5).circle(bore / 2).extrude(8.5)
    f1 = cq.Workplane("XY").circle(9).circle(bore / 2).extrude(1)
    f2 = cq.Workplane("XY").workplane(offset=7.5).circle(9).circle(bore / 2).extrude(1)
    return core.union(f1).union(f2)


def board(w, l, t=1.6, holes=(), hole_d=2.5, comp_h=0.0):
    """Generic PCB: w (X) x l (Y), bottom at z=0, optional component block height comp_h on top."""
    b = cq.Workplane("XY").box(w, l, t, centered=(True, True, False))
    if holes:
        b = b.faces(">Z").workplane().pushPoints(list(holes)).hole(hole_d)
    if comp_h:
        b = b.union(cq.Workplane("XY").workplane(offset=t).box(w * 0.7, l * 0.7, comp_h, centered=(True, True, False)))
    return b


def placed(wp, rot=(), pos=(0, 0, 0)):
    """Apply rotations [(axis_tuple, deg), ...] about the origin, then translate."""
    for axis, deg in rot:
        wp = wp.rotate((0, 0, 0), axis, deg)
    return wp.translate(pos)


def check_printable(name, wp, bed=(250, 250, 250)):
    """Return list of problems if the part does not fit the A1 bed in its print orientation."""
    bb = wp.val().BoundingBox()
    dims = sorted([bb.xlen, bb.ylen, bb.zlen])
    problems = []
    if dims[2] > max(bed) or dims[1] > sorted(bed)[1]:
        problems.append(f"{name}: {bb.xlen:.0f}x{bb.ylen:.0f}x{bb.zlen:.0f} exceeds bed {bed}")
    return problems


def export_subsystem(name, assy, printed, report):
    """Write out/<name>.step, out/stl/<name>__<part>.stl, out/<name>_report.json."""
    assy.save(os.path.join(OUT, f"{name}.step"))
    for pname, wp in printed.items():
        cq.exporters.export(wp, os.path.join(STL_DIR, f"{name}__{pname}.stl"), tolerance=0.05, angularTolerance=0.2)
    with open(os.path.join(OUT, f"{name}_report.json"), "w") as f:
        json.dump(report, f, indent=1)


VIEWS = {  # camera direction (from target toward camera), view-up
    "iso": ((1.0, -1.2, 0.8), (0, 0, 1)),
    "front": ((0.0, 1.0, 0.0), (0, 0, 1)),    # looking from +Y (front) toward the robot
    "right": ((1.0, 0.0, 0.0), (0, 0, 1)),    # from the shelf side
    "top": ((0.0, 0.0, 1.0), (0, 1, 0)),
    "rear_iso": ((-1.0, -1.0, 0.7), (0, 0, 1)),
}


def render(assy, png_prefix, views=("iso", "front", "right", "top"), size=(1200, 900), tol=0.3):
    """Offscreen VTK render of a cq.Assembly to <png_prefix>_<view>.png. Returns list of paths."""
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    paths = []
    for v in views:
        ren = toVTK(assy, tolerance=tol, angularTolerance=0.3)
        ren.SetBackground(1, 1, 1)
        win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
        cam = ren.GetActiveCamera()
        d, up = VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        ren.ResetCamera(); cam.Zoom(1.15)
        if v != "iso" and v != "rear_iso":
            cam.ParallelProjectionOn(); ren.ResetCamera()
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
        w = vtk.vtkPNGWriter(); p = f"{png_prefix}_{v}.png"; w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(p)
    return paths


def interferences(named_shapes, min_vol=1.0, skip=()):
    """Pairwise solid intersections. named_shapes: list of (name, cq.Shape or Workplane). Returns [(a, b, volume_mm3)].
    `skip` = set of frozenset({a,b}) pairs that are intentional (e.g. screw in hole)."""
    shapes = [(n, (s.val() if isinstance(s, cq.Workplane) else s)) for n, s in named_shapes]
    out = []
    for i in range(len(shapes)):
        for j in range(i + 1, len(shapes)):
            a, sa = shapes[i]; b, sb = shapes[j]
            if frozenset((a, b)) in skip:
                continue
            ba, bb = sa.BoundingBox(), sb.BoundingBox()
            if ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin:
                continue
            try:
                v = sa.intersect(sb).Volume()
            except Exception:
                continue
            if v > min_vol:
                out.append((a, b, round(v, 1)))
    return out

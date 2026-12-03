"""Variant C - the minimal SO-100 AutoCart.  Builds the full robot in CadQuery and renders it at four poses.

  base / mast (Tr8x2 lift) / head : cad/src/{base,mast,head}.py, imported READ-ONLY and used as built
  arm                             : only spine_2020 + stage_bracket kept from cad/src/arm.py (everything that moves is deleted)
  new                             : so100_adapter (printed PETG seat on the spine tip)
  SO-100 follower                 : vendor meshes (TheRobotStudio/SO-ARM100 Simulation/SO100, Apache-2.0) posed by FK from
                                    the vendor URDF (so100_kin.py); joint values come from out/analysis_c.json (IK)

Run from this folder:
    python3 analysis_c.py            # IK / clearance / torque / stability -> out/analysis_c.json
    python3 build_c.py               # renders out/C_<pose>_{iso,right,top}.png  (+ --step to also write STEP files)
"""
import os, sys, json, math, time, argparse
import numpy as np
import cadquery as cq
from OCP.StlAPI import StlAPI_Reader
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Trsf

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
import layout_c as L          # puts cad/src on sys.path
import so100_kin as K
import spec, base, mast, head, arm       # noqa: E402  (read-only imports)
from common import C_ALU, C_PRINTED, C_DARK, C_OWNED, C_BOUGHT  # noqa: E402

POSES = {  # render name -> analysis pose key
    "pick_low_shelf": "shelf350_d150",
    "pick_high_shelf": "shelf850_d150",
    "place_in_basket": "basket_drop1",
    "stowed_for_driving": "stow",
}
ARM_KEEP = ("spine_2020", "stage_bracket", "pad_rear")
C_SO_PRINT = cq.Color(1.0, 0.82, 0.12)          # vendor URDF material '3d_printed'
C_SO_SERVO = cq.Color(0.10, 0.10, 0.10)         # 'sts3215'
C_ADAPTER = cq.Color(0.20, 0.45, 0.85)          # new printed part (highlight)
C_SHELF = cq.Color(0.72, 0.60, 0.45, 0.45)
C_ITEM = cq.Color(0.85, 0.15, 0.15)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


# ------------------------------------------------------------------------------------------------ SO-100 vendor meshes
_MM = {}
def so_mesh_mm(fn):
    """Vendor STL (metres) -> cached mm STL in out/so100_mm -> OCC shape (triangle faces)."""
    if fn not in _MM:
        d = os.path.join(OUT, "so100_mm"); os.makedirs(d, exist_ok=True)
        p = os.path.join(d, fn)
        if not os.path.exists(p):
            import trimesh
            m = trimesh.load(os.path.join(K.ASSETS, fn)); m.apply_scale(1000.0); m.export(p)
        s = TopoDS_Shape(); StlAPI_Reader().Read(s, p)
        _MM[fn] = cq.Shape.cast(s)
    return _MM[fn]


def loc_from(M):
    t = gp_Trsf()
    t.SetValues(*[float(M[i, j]) for i in range(3) for j in range(4)])
    return cq.Location(t)


def so100_parts(z_arm, q):
    T = K.fk(q); Tr = L.T_robot_from_sobase(z_arm); out = []
    for ln, d in K.LINKS.items():
        for fn, mat in d["visuals"]:
            sh = so_mesh_mm(fn).moved(loc_from(Tr @ T[ln]))
            out.append((f"so100/{ln}/{fn[:-4]}", sh, C_SO_SERVO if mat == "sts3215" else C_SO_PRINT))
    return out


# ------------------------------------------------------------------------------------------------ new printed part
def adapter_plate(z_arm):
    """PETG seat for the SO-100 base on the spine tip: 8 mm plate, U-saddle hugging the 2020 spine (2x M5 into roll-in T-nuts
    in the spine top slot), lip over the spine end (1x M5 into the tapped end bore = the old end-cap screw), SO-100 base
    screwed down with 4x M3 into heat-set inserts (hole pattern from the vendor Base_08q STEP - verify on day 0)."""
    z0 = z_arm + L.SPINE["dz"][1]                       # spine top
    xa, xb = L.ADAPTER["x"]; ya, yb = L.ADAPTER["y"]
    plate = box(xa, xb, ya, yb, z0, z0 + L.ADAPTER_T)
    ys0, ys1 = L.SPINE["y"]
    walls = box(xa, 380.0, ys0 - 6.0, ys0, z0 - 24.0, z0).union(box(xa, 380.0, ys1, ys1 + 6.0, z0 - 24.0, z0))
    lip = box(380.0, xb, ys0 - 6.0, ys1 + 6.0, z0 - 24.0, z0)
    # four triangular ribs under the cantilevered wings
    b = plate.union(walls).union(lip)
    for xr in (275.0, 365.0):
        for side in (-1, 1):
            yw = ys0 - 6.0 if side < 0 else ys1 + 6.0
            tri = (cq.Workplane("YZ").polyline([(yw, z0), (yw, z0 - 22.0), (yw + side * 38.0, z0)]).close().extrude(6.0)
                   .translate((xr - 3.0, 0, 0)))
            b = b.union(tri)
    # holes: 2x M5 down into the spine slot, 1x M5 through the lip into the end bore, 4x M3 for the SO-100 base
    for xh in (300.0, 350.0):
        b = b.cut(cq.Workplane("XY").circle(2.75).extrude(60).translate((xh, spec.ARM_Y, z0 - 30)))
    b = b.cut(cq.Workplane("YZ").circle(2.75).extrude(20).translate((376.0, spec.ARM_Y, z0 - 10.0)))
    for dx in (-40.0, 40.0):
        for dy in (-35.0, 35.0):
            b = b.cut(cq.Workplane("XY").circle(2.0).extrude(20).translate((L.PAN_AXIS_XY[0] + dx, L.SO_BASE_ORIGIN_XY[1] + 23.0 + dy, z0 - 5)))
    return b


# ------------------------------------------------------------------------------------------------ mock shelf + items
def shelf_parts():
    f = L.SHELF_FACE_X; P = []
    for zt in L.BOARDS:
        P.append((f"shelf/board_{int(zt)}", box(f, f + 300, -500, 300, zt - L.BOARD_T, zt), C_SHELF))
    # boards only (uprights / back panel left out so the right view shows the robot)
    return P


def can(x, y, zb, d=66.0, h=120.0):
    return cq.Workplane("XY").circle(d / 2).extrude(h).translate((x, y, zb))


# ------------------------------------------------------------------------------------------------ assembly
_STATIC = {}
def static_parts():
    if not _STATIC:
        t = time.time()
        bp = [(f"base/{n}", w, (C_ALU if base._is_alu(n) else base.COLORS[prov])) for n, prov, w in base.parts()]
        hp = [(f"head/{n}", w, head._color(n, prov)) for n, prov, w in head.parts(dict(spec.DEFAULT_POSE, pan_deg=0.0))]
        _STATIC["p"] = bp + hp
        print(f"  static base+head: {len(_STATIC['p'])} parts, {time.time() - t:.1f} s")
    return _STATIC["p"]


def robot_parts(z_arm, q, item=None, with_shelf=True):
    P = list(static_parts())
    P += [(f"mast/{n}", w, mast.colour(n, prov)) for n, prov, w in mast.parts(dict(spec.DEFAULT_POSE, z_arm=z_arm))]
    ap = arm.parts(dict(spec.DEFAULT_POSE, z_arm=z_arm, reach=0.0, elbow_deg=0.0))
    P += [(f"arm_kept/{n}", w, arm._colour(n, prov)) for n, prov, w in ap if n in ARM_KEEP]
    P.append(("so100_adapter (NEW, PETG)", adapter_plate(z_arm), C_ADAPTER))
    P += so100_parts(z_arm, q)
    if with_shelf:
        P += shelf_parts()
    if item is not None:
        P.append(("item", item, C_ITEM))
    return P


def assembly(P, name):
    a = cq.Assembly(name=name)
    for n, w, c in P:
        a.add(w, name=n.replace("/", "__").replace(" ", "_").replace(",", ""), color=c)
    return a


VIEWS = {"iso": ((1.0, -1.2, 0.8), (0, 0, 1)), "right": ((1.0, 0.0, 0.0), (0, 0, 1)), "top": ((0.0, 0.0, 1.0), (0, 1, 0))}


def render(assy, prefix, caption, views=("iso", "right", "top"), size=(1400, 1050)):
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    paths = []
    for v in views:
        ren = toVTK(assy, tolerance=0.4, angularTolerance=0.4)
        ren.SetBackground(1, 1, 1)
        win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
        cam = ren.GetActiveCamera(); d, up = VIEWS[v]
        cam.SetFocalPoint(60, -100, 560); cam.SetPosition(60 + d[0] * 3000, -100 + d[1] * 3000, 560 + d[2] * 3000); cam.SetViewUp(*up)
        if v != "iso":
            cam.ParallelProjectionOn()
        ren.ResetCamera(); cam.Zoom(1.25 if v == "iso" else 1.15)
        txt = vtk.vtkTextActor(); txt.SetInput(f"{caption}   [{v}]"); txt.GetTextProperty().SetFontSize(20)
        txt.GetTextProperty().SetColor(0.1, 0.1, 0.1); txt.SetPosition(15, size[1] - 35); ren.AddActor2D(txt)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
        w = vtk.vtkPNGWriter(); p = f"{prefix}_{v}.png"; w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(p)
    return paths


def interference_report(P):
    """Exact OCC check: SO-100 + adapter vs the rest of the robot and the shelf (bbox pre-filter)."""
    from common import interferences
    so = [(n, w) for n, w, _ in P if n.startswith("so100/") or n.startswith("so100_adapter") or n == "item"]
    rest = [(n, w) for n, w, _ in P if not (n.startswith("so100/") or n.startswith("so100_adapter") or n == "item")]
    hits = []
    for a, sa in so:
        for b, sb in rest:
            r = interferences([(a, sa), (b, sb)], min_vol=1.0)
            hits += r
    return hits


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--step", action="store_true"); ap.add_argument("--only", default=None)
    ap.add_argument("--check", action="store_true", help="exact OCC interference of SO-100/adapter vs robot + shelf (slow)")
    args = ap.parse_args()
    A = json.load(open(os.path.join(OUT, "analysis_c.json")))
    summary = {}
    for rname, key in POSES.items():
        if args.only and args.only != rname:
            continue
        t = time.time()
        pz = A["stow"] if key == "stow" else A["poses"][key]
        z, q = pz["z_arm"], pz["q_rad"]
        item = None
        if key.startswith("shelf"):
            tx, ty, tz = pz["target"]; board = tz - L.GRASP_DZ
            item = can(tx, ty, board)
        elif key.startswith("basket"):
            tx, ty, tz = pz["tcp"]; item = can(tx, ty, tz - 95.0)        # held 25 mm below its top
        P = robot_parts(z, q, item, with_shelf=(key != "stow"))
        cap = (f"Variant C (SO-100 on the fixed spine) - {rname}: z_arm {z:.0f}, TCP ({pz['tcp'][0]:.0f}, {pz['tcp'][1]:.0f}, {pz['tcp'][2]:.0f}) mm")
        assy = assembly(P, f"AutoCart_C_{rname}")
        paths = render(assy, os.path.join(OUT, f"C_{rname}"), cap)
        rec = dict(z_arm=z, q_deg=pz["q_deg"], tcp=pz["tcp"], renders=[os.path.basename(p) for p in paths], n_parts=len(P))
        if args.check:
            rec["interferences"] = interference_report(P)
        if args.step:
            sp = os.path.join(OUT, f"AutoCart_C_{rname}.step"); assy.save(sp); rec["step"] = os.path.basename(sp)
        summary[rname] = rec
        print(f"{rname}: {len(P)} parts, {time.time() - t:.1f} s -> {paths}" + (f"  hits={rec.get('interferences')}" if args.check else ""))
    with open(os.path.join(OUT, "build_c_summary.json"), "w") as f:
        json.dump(summary, f, indent=1)


if __name__ == "__main__":
    main()

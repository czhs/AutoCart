"""Variant A CAD: full AutoCart with the SO-ARM100 follower on the lift carriage (rigid 2020 boom), four poses, offscreen renders.

Reuses cad/src/{base,mast,head}.py read-only (imported, never edited). The old arm (cad/src/arm.py) is NOT built: the telescoping
stage, V-wheel carrier, arm NEMA 17/belt, elbow, forearm and SER0044 gripper are removed. The SO-100 geometry is the vendor
URDF meshes (TheRobotStudio/SO-ARM100, Apache-2.0, cad/so100/vendor/), decimated for rendering and posed by so100_kin.fk.

Run from anywhere:  python3 build_A.py [pose ...]       (poses: pick_low pick_high place_basket stow; default all)
Needs poses_A.json from analysis_A.py. Output: renders/A_<pose>_{iso,right,top,front}.png
"""
import os, sys, json, math, time, warnings
warnings.filterwarnings("ignore")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layout_A as L                      # noqa: E402  (adds cad/so100 and cad/src to sys.path)
K = L.K
import cadquery as cq                     # noqa: E402
import spec, base, mast, head, common     # noqa: E402  (read-only imports)
from OCP.StlAPI import StlAPI_Reader      # noqa: E402
from OCP.TopoDS import TopoDS_Shape       # noqa: E402
from OCP.gp import gp_Trsf                # noqa: E402

OUTR = os.path.join(HERE, "renders")
CACHE = os.path.join(HERE, "_mesh_cache")
os.makedirs(OUTR, exist_ok=True); os.makedirs(CACHE, exist_ok=True)

C_YEL = cq.Color(1.0, 0.82, 0.12)         # SO-100 printed PLA (URDF material colour)
C_SERVO = cq.Color(0.10, 0.10, 0.11)
C_ROOT = cq.Color(0.18, 0.56, 0.51)       # printed (provenance colour used project-wide)
C_ALU = common.C_ALU
C_SHELF = cq.Color(0.80, 0.68, 0.50)
C_ITEM = cq.Color(0.85, 0.30, 0.30)
C_PCB = cq.Color(0.10, 0.35, 0.65)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


# ------------------------------------------------------------------ SO-100 meshes (decimated, mm, link frames)
def _mesh_shape(fname, target_faces=2500):
    cp = os.path.join(CACHE, fname.replace(".stl", f"_mm_{target_faces}.stl"))
    if not os.path.exists(cp):
        import trimesh
        m = trimesh.load(os.path.join(K.ASSETS, fname))
        m.apply_scale(1000.0)
        if len(m.faces) > target_faces:
            try:
                import fast_simplification
                v, f = fast_simplification.simplify(m.vertices, m.faces, target_reduction=1.0 - target_faces / len(m.faces))
                m = trimesh.Trimesh(v, f)
            except Exception:
                pass
        m.export(cp)
    s = TopoDS_Shape(); StlAPI_Reader().Read(s, cp)
    return cq.Shape.cast(s)


_MESH = {}


def mesh(fname):
    if fname not in _MESH:
        _MESH[fname] = _mesh_shape(fname)
    return _MESH[fname]


def placed_shape(shape, M):
    t = gp_Trsf()
    t.SetValues(*[float(M[i, j]) for i in range(3) for j in range(4)])
    return shape.moved(cq.Location(t))


def so100_parts(q, z_arm):
    F = K.fk(q)
    TB = L.base_T(z_arm)
    out = []
    for ln, meshes in K.link_meshes().items():
        for mf, kind in meshes:
            out.append((f"so100_{mf[:-4]}", kind, placed_shape(mesh(mf), TB @ F[ln])))
    return out


# ------------------------------------------------------------------ new structural parts (Variant A)
def root_bracket(z):
    """printed PETG plate on the frozen carriage interface: 4x M5 (y -130/-90, z_arm +-60) into the carriage adapter's captive
    nuts; boom end held by an M5 into its centre bore + two cast 2020 corner brackets (top/bottom, from the owned 20-set)."""
    x0, x1 = L.ROOT["x"]; y0, y1 = L.ROOT["y"]; z0, z1 = z + L.ROOT["dz"][0], z + L.ROOT["dz"][1]
    b = box(x0, x1, y0, y1, z0, z1)
    for yy in (-130.0, -90.0):
        for dz in (-60.0, 60.0):
            b = b.cut(cq.Workplane("YZ").circle(2.75).extrude(40).translate((x0 - 5, yy, z + dz)))
            b = b.cut(cq.Workplane("YZ").circle(5.0).extrude(6).translate((x1 - 6, yy, z + dz)))      # head counterbore
    return b


def corner_brackets(z):
    zb = z + L.BOOM_Z_OFF
    x1 = L.ROOT["x"][1]
    out = None
    for sgn in (1, -1):
        zf = zb + sgn * 10.0
        prof = cq.Workplane("XZ").polyline([(x1, zf), (x1 + 20, zf), (x1, zf + sgn * 20)]).close().extrude(10).translate((0, L.ARM_Y + 5, 0))
        out = prof if out is None else out.union(prof)
    return out


def boom(z):
    x0, x1 = L.BOOM_X
    v = common.vslot("2020", x1 - x0)                      # along +Z from 0
    return v.rotate((0, 0, 0), (0, 1, 0), 90).translate((x0, L.ARM_Y, z + L.BOOM_Z_OFF))


def mount_plate(z):
    zt = z + L.BOOM_Z_OFF + 10.0
    bx = (L.PAN_X - 62.0, L.PAN_X + 62.0)
    by = (L.PAN_Y - 30.0, L.PAN_Y + 74.0)                  # SO-100 base footprint y -25.8..+70.2 about the pan axis
    p = box(bx[0], bx[1], by[0], by[1], zt, zt + L.PLATE_T)
    # rib under the plate, beside the boom (stiffens the overhang toward +Y)
    p = p.union(box(bx[0] + 10, bx[1] - 10, L.ARM_Y + 10.5, L.ARM_Y + 16.5, zt - 20, zt))
    return p


def bus_adapter(z):
    """Waveshare Bus Servo Adapter (A) class board on the boom side near the root (USB-C to the laptop, 12 V in, 3-pin bus out)."""
    zb = z + L.BOOM_Z_OFF
    return box(-80.0, -40.0, L.ARM_Y + 10.5, L.ARM_Y + 13.0, zb - 15, zb + 15).union(box(-75.0, -45.0, L.ARM_Y + 13.0, L.ARM_Y + 20.0, zb - 10, zb + 10))


# ------------------------------------------------------------------ shelf (spec.SHELF; back panel omitted so the 'right' view sees the robot)
def shelf_parts(item_at=None):
    S = spec.SHELF
    x0, x1 = L.SHELF_FACE_X, L.SHELF_FACE_X + S["depth"]
    y0, y1 = S["y"]; t = S["board_thk"]; top = max(S["board_top_z"]) + 250
    P = [(f"board_z{int(zt)}", box(x0, x1, y0 + t, y1 - t, zt - t, zt)) for zt in S["board_top_z"]]
    P += [("upright_ny", box(x0, x1, y0, y0 + t, 0, top)), ("upright_py", box(x0, x1, y1 - t, y1, 0, top))]
    if item_at is not None:
        xi, yi, zi = item_at
        zb = min(S["board_top_z"], key=lambda b: abs(zi - L.GRASP_DZ - b))
        P.append(("item_can_50x120", cq.Workplane("XY").circle(25).extrude(120).translate((xi, yi, zb))))
    return P


# ------------------------------------------------------------------ full robot
MAST_DROP = ()        # all mast parts kept (old arm ribbon/power runs are re-used for the 12 V + USB run to the boom)


def build(pose_name, P):
    z = P["z_arm"]; q = P["q"]
    pose = dict(spec.DEFAULT_POSE); pose.update(z_arm=z, reach=0.0, pan_deg=0.0)
    a = cq.Assembly(name=f"AutoCart_SO100_A_{pose_name}")
    for n, prov, w in base.parts(pose):
        a.add(w, name=f"base/{n}", color=C_ALU if base._is_alu(n) else base.COLORS[prov])
    for n, prov, w in mast.parts(pose):
        if n in MAST_DROP:
            continue
        a.add(w, name=f"mast/{n}", color=mast.colour(n, prov))
    for n, prov, w in head.parts(pose):
        a.add(w, name=f"head/{n}", color=head._color(n, prov))
    a.add(root_bracket(z), name="armA/root_bracket", color=C_ROOT)
    a.add(corner_brackets(z), name="armA/corner_brackets_2020", color=C_ALU)
    a.add(boom(z), name="armA/boom_2020", color=C_ALU)
    a.add(mount_plate(z), name="armA/so100_mount_plate", color=C_ROOT)
    a.add(bus_adapter(z), name="armA/bus_servo_adapter", color=C_PCB)
    for n, kind, sh in so100_parts(q, z):
        a.add(sh, name=f"so100/{n}", color=C_SERVO if kind == "servo" else C_YEL)
    item = P.get("item")
    for n, w in shelf_parts(item_at=item):
        a.add(w, name=f"shelf/{n}", color=C_ITEM if n.startswith("item") else C_SHELF)
    return a


def render(assy, prefix, views=("iso", "right", "top", "front"), size=(1400, 1050), tol=0.5):
    """tessellate once, render several views (common.render re-tessellates per view)."""
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    ren = toVTK(assy, tolerance=tol, angularTolerance=0.35)
    ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
    paths = []
    for v in views:
        cam = ren.GetActiveCamera()
        d, up = common.VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        cam.SetParallelProjection(v not in ("iso", "rear_iso"))
        ren.ResetCamera(); cam.Zoom(1.1)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.ReadFrontBufferOff(); f.Update()
        w = vtk.vtkPNGWriter(); pth = f"{prefix}_{v}.png"; w.SetFileName(pth); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(pth)
    return paths


def main(names):
    poses = json.load(open(os.path.join(HERE, "poses_A.json")))
    made = []
    for nm in names:
        t = time.time()
        a = build(nm, poses[nm])
        made += render(a, os.path.join(OUTR, f"A_{nm}"))
        print(nm, "rendered", round(time.time() - t, 1), "s", flush=True)
    return made


if __name__ == "__main__":
    names = sys.argv[1:] or ["pick_low", "pick_high", "place_basket", "stow"]
    print("\n".join(main(names)))

"""Blender (4.2, Cycles/OptiX) renders of the bimanual concept: today's base meshes (render/robot_meshes, rev H2) + concept STLs
(mesh/<pose>/) + SO-100 URDF meshes posed by poses.json. 4 views per pose -> renders/<pose>_<view>.png

  blender -b --factory-startup -P bim_render.py -- --root <proj_sync_bimanual> --meshes ~/autocart/render/robot_meshes [--samples 96]
"""
import bpy, os, sys, json, math, struct
import numpy as np
from mathutils import Vector, Matrix

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
def arg(k, d):
    return argv[argv.index(k) + 1] if k in argv else d
ROOT = os.path.expanduser(arg("--root", "~/autocart/proj_sync_bimanual"))
RM = os.path.expanduser(arg("--meshes", "~/autocart/render/robot_meshes"))
SAMPLES = int(arg("--samples", "96")); RES = (int(arg("--w", "1600")), int(arg("--h", "1200")))
ONLY = arg("--only", "")
BIM = os.path.join(ROOT, "cad", "out", "bimanual")
ASSETS = os.path.join(ROOT, "cad", "so100", "vendor", "so_arm100_repo", "Simulation", "SO100", "assets")
OUTD = os.path.join(BIM, "renders"); os.makedirs(OUTD, exist_ok=True)
HDRI = os.path.expanduser("~/autocart/render/assets/polyhaven/hdri/gear_store_2k.hdr")
MM = 0.001
for _o in list(bpy.data.objects):
    bpy.data.objects.remove(_o, do_unlink=True)


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)
            return rec["v"].reshape(-1, 3).astype(np.float64)
    V = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
    return np.array(V, dtype=np.float64)


def mesh_from_tris(name, V, smooth_deg=35.0):
    """V: (3n,3) world metres. Welds vertices, auto-smooth by angle."""
    key = np.round(V * 1e5).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    verts = uniq.astype(np.float64) / 1e5
    faces = inv.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])]
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts.tolist(), [], faces.tolist())
    me.validate(); me.update()
    for p in me.polygons:
        p.use_smooth = True
    try:
        me.set_sharp_from_angle(angle=math.radians(smooth_deg))
    except Exception:
        pass
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


# ------------------------------------------------------------------ materials
MATS = {}
def mat(name, color, rough=0.5, metal=0.0, coat=0.0, sss=0.0, alpha=1.0, trans=0.0):
    if name in MATS:
        return MATS[name]
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1.0)
    b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal
    if coat: b.inputs["Coat Weight"].default_value = coat
    if sss:
        b.inputs["Subsurface Weight"].default_value = sss; b.inputs["Subsurface Radius"].default_value = (0.002, 0.002, 0.002)
    if trans: b.inputs["Transmission Weight"].default_value = trans
    if alpha < 1: b.inputs["Alpha"].default_value = alpha
    MATS[name] = m
    return m


P = dict(
    alu=mat("alu_black", (0.02, 0.02, 0.022), 0.35, 1.0), alu_raw=mat("alu_raw", (0.80, 0.80, 0.81), 0.3, 1.0),
    printed=mat("pla_white", (0.83, 0.81, 0.76), 0.5, sss=0.03), printed_dark=mat("pla_char", (0.03, 0.03, 0.035), 0.45),
    base_printed=mat("base_pla_char", (0.035, 0.036, 0.04), 0.46), pom=mat("pom", (0.03, 0.03, 0.03), 0.3),
    nema=mat("nema", (0.04, 0.04, 0.045), 0.38, 0.6), steel=mat("steel", (0.66, 0.66, 0.67), 0.28, 1.0),
    steel_dark=mat("steel_dark", (0.06, 0.06, 0.065), 0.34, 1.0), screw=mat("screw", (0.72, 0.72, 0.73), 0.15, 1.0, coat=0.5),
    brass=mat("brass", (0.9, 0.66, 0.33), 0.26, 1.0), belt=mat("belt", (0.02, 0.02, 0.02), 0.7),
    bin=mat("bin_pp", (0.62, 0.70, 0.74), 0.38, sss=0.05), lens=mat("lens", (0.004, 0.006, 0.01), 0.03, coat=1.0),
    so_white=mat("so100_white", (0.86, 0.84, 0.79), 0.48, sss=0.03), servo=mat("servo", (0.015, 0.015, 0.016), 0.42),
    wood=mat("wood", (0.50, 0.33, 0.18), 0.55), rack=mat("rack", (0.12, 0.12, 0.13), 0.4, 0.8),
    cardboard=mat("cardboard", (0.55, 0.38, 0.22), 0.8),
    item_0=mat("item_orange", (0.85, 0.25, 0.03), 0.4), item_1=mat("item_teal", (0.02, 0.42, 0.45), 0.4),
    item_2=mat("item_yellow", (0.88, 0.66, 0.05), 0.4), item_3=mat("item_red", (0.70, 0.04, 0.06), 0.4),
    plastic_black=mat("plastic_black", (0.018, 0.018, 0.02), 0.45), laptop=mat("laptop", (0.015, 0.015, 0.016), 0.42),
    rubber=mat("rubber", (0.015, 0.015, 0.015), 0.85), pcb=mat("pcb", (0.02, 0.14, 0.06), 0.32, coat=0.4),
    wheel_hub=mat("wheel_white", (0.82, 0.82, 0.80), 0.35), lidar=mat("lidar", (0.05, 0.05, 0.055), 0.2, coat=0.6),
    foam=mat("foam", (0.03, 0.03, 0.03), 0.9),
)


def base_mat(p):
    n, cls, prov = p["part"], p["cls"], p["prov"]
    if prov == "printed": return P["base_printed"]
    if cls == "alu": return P["alu"]
    if n.startswith("laptop_P1"): return P["laptop"]
    if n.startswith(("gearmotor",)): return P["steel"]
    if n.startswith("wheel_"): return P["wheel_hub"]
    if n.startswith(("perfboard", "esp32", "tmc", "drv", "bno", "buck")): return P["pcb"]
    if n.startswith("rplidar"): return P["lidar"]
    if n.startswith(("crash_foam", "clip_foam")): return P["foam"]
    if n.startswith(("hub_", "tray_stud", "tray_nut", "fasteners", "corner_bracket")): return P["steel"]
    return P["plastic_black"]


# ------------------------------------------------------------------ static scene: base
MAN = json.load(open(os.path.join(RM, "manifest.json")))
BASE_OBJS = []
for p in MAN["parts"]:
    if p["sub"] != "base" or p["group"] == "drawer":
        continue
    V = read_stl(os.path.join(RM, "parts", p["file"])) * MM
    ob = mesh_from_tris("base__" + p["part"], V)
    ob.data.materials.append(P["rubber"] if p["part"] in ("wheel_L", "wheel_R") else base_mat(p)); BASE_OBJS.append(ob)

# SO-100 link meshes in the link frame (URDF metres)
import xml.etree.ElementTree as ET
SO_LINKS = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]
LINK_MESHES = {}
urdf = ET.parse(os.path.join(ASSETS, "..", "so100.urdf")).getroot()
for l in urdf.findall("link"):
    LINK_MESHES[l.get("name")] = [v.find("geometry/mesh").get("filename").split("/")[-1] for v in l.findall("visual")]
SO_CACHE = {}
for ln in SO_LINKS:
    for f in LINK_MESHES[ln]:
        SO_CACHE[f] = read_stl(os.path.join(ASSETS, f))   # metres, link frame

# ------------------------------------------------------------------ world, floor, lights, camera
scene = bpy.context.scene
w = bpy.data.worlds.new("w"); scene.world = w; w.use_nodes = True
nt = w.node_tree; bg = nt.nodes["Background"]
if os.path.exists(HDRI):
    env = nt.nodes.new("ShaderNodeTexEnvironment"); env.image = bpy.data.images.load(HDRI)
    nt.links.new(env.outputs[0], bg.inputs[0]); bg.inputs[1].default_value = 0.45
    lp = nt.nodes.new("ShaderNodeLightPath"); bg2 = nt.nodes.new("ShaderNodeBackground"); bg2.inputs[0].default_value = (0.70, 0.71, 0.73, 1)
    bg2.inputs[1].default_value = 1.0
    mx = nt.nodes.new("ShaderNodeMixShader"); out = nt.nodes["World Output"]
    nt.links.new(lp.outputs["Is Camera Ray"], mx.inputs[0]); nt.links.new(bg.outputs[0], mx.inputs[1]); nt.links.new(bg2.outputs[0], mx.inputs[2])
    nt.links.new(mx.outputs[0], out.inputs[0])
bpy.ops.mesh.primitive_plane_add(size=80, location=(0, 0, 0))
fl = bpy.context.active_object; fl.name = "floor"
fl.data.materials.append(mat("floor", (0.30, 0.305, 0.31), 0.55))
fl.is_shadow_catcher = False
for loc, rot, e, s in (((2.2, -1.6, 2.6), (40, 0, 55), 320, 2.0), ((-1.8, 1.6, 1.8), (-50, 0, -130), 110, 2.5), ((0.3, 2.5, 2.2), (-45, 0, 180), 90, 1.5)):
    bpy.ops.object.light_add(type="AREA", location=loc)
    L = bpy.context.active_object; L.data.energy = e; L.data.size = s
    L.rotation_euler = [math.radians(v) for v in rot]
    d = Vector((0.05, 0, 0.55)) - Vector(loc); L.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); scene.collection.objects.link(cam); scene.camera = cam
scene.render.engine = "CYCLES"
cy = scene.cycles; cy.device = "GPU"; cy.samples = SAMPLES; cy.use_denoising = True
try:
    cy.denoiser = "OPTIX"
except Exception:
    pass
pref = bpy.context.preferences.addons["cycles"].preferences
pref.compute_device_type = "OPTIX"; pref.get_devices()
for d in pref.devices:
    d.use = d.type == "OPTIX"
scene.render.resolution_x, scene.render.resolution_y = RES
scene.view_settings.view_transform = "AgX"; scene.view_settings.look = "AgX - Medium High Contrast"
scene.render.film_transparent = False
scene.render.resolution_percentage = int(arg("--pct", "100"))

POSES = json.load(open(os.path.join(BIM, "poses.json")))["poses"]
ISO = {"floor_pick": (0.5, -1.0, 0.13), "high_pick": (0.62, -1.0, 0.55), "stow_drive": (1.0, -0.95, 0.62), "bimanual": (1.0, -0.7, 0.55)}
HIDE_POSTS = {"iso": lambda c: c.y < 0, "front": lambda c: True, "side": lambda c: c.y > 0, "top": lambda c: False}
VIEWS = {"iso": (Vector((1.0, -1.3, 0.78)), Vector((0, 0, 1)), False),
         "front": (Vector((1.0, 0.0, 0.0)), Vector((0, 0, 1)), True),      # from the shelf side (+X): arms face the viewer
         "side": (Vector((0.0, 1.0, 0.0)), Vector((0, 0, 1)), True),       # from +Y (drive direction)
         "top": (Vector((0.0, 0.0, 1.0)), Vector((0, 1, 0)), True)}


def look(direction, up, ortho, bmin, bmax, res, margin=1.06):
    scene.render.resolution_x, scene.render.resolution_y = res
    c = (bmin + bmax) / 2
    d = direction.normalized()
    cam.data.type = "ORTHO" if ortho else "PERSP"
    z = d; x = up.cross(z).normalized(); y = z.cross(x)
    corners = [Vector((a, b, cc)) for a in (bmin.x, bmax.x) for b in (bmin.y, bmax.y) for cc in (bmin.z, bmax.z)]
    us = [(p - c).dot(x) for p in corners]; vs = [(p - c).dot(y) for p in corners]; ws = [(p - c).dot(z) for p in corners]
    c = c + x * (max(us) + min(us)) / 2 + y * (max(vs) + min(vs)) / 2
    wu = max(us) - min(us); wv = max(vs) - min(vs)
    aspect = res[0] / res[1]
    span = (max(wu, wv * aspect) if aspect >= 1 else max(wu / aspect, wv)) * margin
    if ortho:
        cam.data.ortho_scale = span
        cam.location = c + d * 6.0
        cam.data.clip_end = 20
    else:
        cam.data.lens = 55; cam.data.sensor_width = 36; cam.data.sensor_fit = "AUTO"
        fov = 2 * math.atan(36 / (2 * 55))
        dist = (span / 2) / math.tan(fov / 2) + max(ws) * 0.6
        cam.location = c + d * dist
    m = Matrix((x, y, z)).transposed()
    cam.matrix_world = Matrix.Translation(cam.location) @ m.to_4x4()


def bounds(objs):
    lo = Vector((1e9, 1e9, 1e9)); hi = Vector((-1e9, -1e9, -1e9))
    for o in objs:
        for v in o.bound_box:
            p = o.matrix_world @ Vector(v)
            lo = Vector((min(lo.x, p.x), min(lo.y, p.y), min(lo.z, p.z))); hi = Vector((max(hi.x, p.x), max(hi.y, p.y), max(hi.z, p.z)))
    return lo, hi


def build_pose(pname, p):
    objs = []
    meta = json.load(open(os.path.join(BIM, "mesh", pname, "parts.json")))
    for part in meta:
        V = read_stl(os.path.join(BIM, "mesh", pname, part["file"])) * MM
        ob = mesh_from_tris(pname + "__" + part["name"], V)
        ob.data.materials.append(P.get(part["mat"], P["printed"]))
        objs.append(ob)
    for a in p["arms"]:
        for ln in SO_LINKS:
            Tw = np.array(a["links"][ln])
            for f in LINK_MESHES[ln]:
                Vl = SO_CACHE[f] * 1000.0
                Vw = (Vl @ Tw[:3, :3].T + Tw[:3, 3]) * MM
                ob = mesh_from_tris("%s__so100_%s_%s_%s" % (pname, a["arm"], ln, f[:-4]), Vw)
                ob.data.materials.append(P["servo"] if "Motor" in f else P["so_white"])
                objs.append(ob)
    return objs


for pname, p in POSES.items():
    if ONLY and pname not in ONLY.split(","):
        continue
    objs = build_pose(pname, p)
    robot = [o for o in objs if not any(s in o.name for s in ("shelf_", "table_"))] + BASE_OBJS
    for v, (d, up, ortho) in VIEWS.items():
        if v == "iso":
            d = Vector(ISO.get(pname, (1.0, -1.0, 0.6)))
        posts = [o for o in objs if "shelf_post" in o.name]
        for o in posts:
            cc = o.matrix_world @ (sum((Vector(b) for b in o.bound_box), Vector()) / 8)
            o.hide_render = HIDE_POSTS[v](cc)
        frame = robot + [o for o in objs if "shelf_board" in o.name or "table_" in o.name or "item_" in o.name]
        lo, hi = bounds(frame)
        lo.z = max(lo.z, 0.0)
        if pname in ("floor_pick", "high_pick") and v != "top":
            hi.x = min(hi.x, 0.56); lo.y = max(lo.y, -0.33); hi.y = min(hi.y, 0.33)
        if v == "top":
            lo.z = 0.0
        res = (1600, 1200) if v == "top" else (1400, 1750)
        look(d, up, ortho, lo, hi, res, margin=1.05 if ortho else 1.02)
        scene.render.filepath = os.path.join(OUTD, "%s_%s.png" % (pname, v))
        bpy.ops.render.render(write_still=True)
        print("WROTE", scene.render.filepath, flush=True)
    for o in objs:
        bpy.data.objects.remove(o, do_unlink=True)
print("RENDER_DONE")

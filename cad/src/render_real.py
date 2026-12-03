"""AutoCart realistic renderer (VTK 9.3 PBR, offscreen).

Look: physically based materials (anodised aluminium, steel, brass, rubber, PCB green/blue + gold, black plastic, PETG in
the two team filament colours: dark grey = structure, orange = moving parts), image-based studio lighting from a procedural
HDR environment, soft shadows (several jittered shadow-casting key lights), SSAO, ACES tone mapping, supersampling + FXAA,
studio gradient background and a matte floor, fine tessellation.

API (millimetres, Z up, same VIEWS as common.py plus "hero"/"hero_l"/"low"):
    render_assembly(assy_or_parts, out_png, view="iso", size=(1600, 1200), **opts) -> out_png
        assy_or_parts may be
          * a cq.Assembly (leaf names + XCAF/assembly colours are used; names go through the material map),
          * a list of (subsystem, name, provenance, shape) tuples as returned by assembly.all_parts(pose),
          * a list of (name, shape) / (name, shape, material) tuples (material = Material or material-key string),
          * a list of RenderItem.
        opts: mode="real"|"provenance", floor=True, ssao=True, shadows=True, ss=2 (supersampling), zoom=1.0,
              camera=dict(position=, focal=, up=, view_angle=)  (overrides `view`), tol=None (auto);
              studio kwargs: bg="#e9ebee", env_gain=0.30, key=2.2 (key-light intensity), shadow_strength=0.55, vignette=0.10.
    FrameRenderer(size, view=..., **opts): persistent scene for video frames. Tessellates each (key) once; per frame call
        fr.frame(items, out_png, camera=None) where items are RenderItem(name, shape, material, key=..., matrix=4x4 or None).
        Give moving parts a stable `key` and a 4x4 `matrix` (world placement of the key's shape) so nothing is re-meshed.
    material_for(name, provenance=None, color=None) -> Material   (the pattern map MATERIAL_MAP, first match wins)
    MATERIALS: dict key -> Material.

Run: python3 src/render_real.py [pose ...]   -> cad/out/real_<pose>_<view>.png for the integrated robot + a parts gallery.
"""
import os, sys, math, fnmatch, colorsys
from dataclasses import dataclass, field
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "out"))


# ------------------------------------------------------------------ materials
@dataclass(frozen=True)
class Material:
    color: tuple            # linear-ish base colour 0..1 (sRGB values, VTK converts)
    metallic: float = 0.0
    roughness: float = 0.5
    coat: float = 0.0       # clear-coat strength (glossy plastics, anodising)
    opacity: float = 1.0
    emissive: tuple = (0.0, 0.0, 0.0)


def _hex(h):
    h = h.lstrip("#"); return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


MATERIALS = {
    # metals
    "alu_clear": Material(_hex("#d9dcdf"), 1.0, 0.32, 0.3),       # clear-anodised extrusion / aluminium
    "alu_black": Material(_hex("#141518"), 0.85, 0.38, 0.4),       # black-anodised
    "alu_raw": Material(_hex("#e4e6e8"), 1.0, 0.22),
    "steel": Material(_hex("#c4c6c8"), 1.0, 0.25),
    "steel_dark": Material(_hex("#55585c"), 1.0, 0.35),            # motor cans, zinc-plated
    "steel_black": Material(_hex("#1b1b1d"), 0.9, 0.38),           # black-oxide screws
    "zinc_cast": Material(_hex("#a7a9ab"), 1.0, 0.45),             # KFL bearing housing
    "brass": Material(_hex("#e3b25f"), 1.0, 0.28),
    "gold": Material(_hex("#f2c24f"), 1.0, 0.18),                  # ENIG pads, header pins
    "tin": Material(_hex("#d4d6d8"), 1.0, 0.3),                    # solder / shield cans
    "copper": Material(_hex("#d9875a"), 1.0, 0.3),
    # plastics / elastomers
    "rubber_black": Material(_hex("#0b0b0c"), 0.0, 0.88),
    "plastic_black": Material(_hex("#0e0e10"), 0.0, 0.42, 0.15),
    "plastic_black_gloss": Material(_hex("#09090a"), 0.0, 0.15, 0.8),
    "plastic_grey": Material(_hex("#5b5e63"), 0.0, 0.5),
    "plastic_white": Material(_hex("#ecebe6"), 0.0, 0.45),
    "plastic_red": Material(_hex("#c4161c"), 0.0, 0.3, 0.4),
    "plastic_yellow": Material(_hex("#f2c500"), 0.0, 0.4),
    "plastic_blue": Material(_hex("#1f5fbf"), 0.0, 0.4),
    "pom_black": Material(_hex("#121214"), 0.0, 0.32),            # V-wheels
    "nylon_white": Material(_hex("#e8e4d8"), 0.0, 0.55),
    "petg_grey": Material(_hex("#3a3d42"), 0.0, 0.36, 0.25),       # printed structure (dark grey PETG)
    "petg_orange": Material(_hex("#f26b1d"), 0.0, 0.34, 0.25),     # printed moving parts (orange PETG)
    "tpu_black": Material(_hex("#1c1c1e"), 0.0, 0.7),
    "foam": Material(_hex("#2a2b2d"), 0.0, 0.97),
    "foam_light": Material(_hex("#b9bcc0"), 0.0, 0.97),
    "glass_dark": Material(_hex("#0a0d12"), 0.0, 0.05, 1.0),       # lenses / lidar window
    "lens_coat": Material(_hex("#2a1b4a"), 0.3, 0.05, 1.0),
    # electronics
    "pcb_green": Material(_hex("#0f5a2a"), 0.0, 0.35, 0.6),
    "pcb_blue": Material(_hex("#123a8c"), 0.0, 0.35, 0.6),
    "pcb_black": Material(_hex("#121416"), 0.0, 0.35, 0.6),
    "pcb_purple": Material(_hex("#3d1f5c"), 0.0, 0.35, 0.6),
    "chip": Material(_hex("#18191b"), 0.0, 0.55),
    "smd_ceramic": Material(_hex("#b49a74"), 0.0, 0.5),
    "led_red": Material(_hex("#ff2a1a"), 0.0, 0.2, 0.8, 1.0, (0.6, 0.05, 0.02)),
    "led_blue": Material(_hex("#3a7bff"), 0.0, 0.2, 0.8, 1.0, (0.05, 0.15, 0.6)),
    "label_white": Material(_hex("#f2f2ee"), 0.0, 0.6),
    "label_silver": Material(_hex("#c8cacc"), 0.6, 0.4),
    # cables
    "cable_red": Material(_hex("#c3141a"), 0.0, 0.45),
    "cable_black": Material(_hex("#141414"), 0.0, 0.45),
    "cable_grey_ribbon": Material(_hex("#9a9da2"), 0.0, 0.5),
    "cable_yellow": Material(_hex("#e8c11a"), 0.0, 0.45),
    "cable_blue": Material(_hex("#1e56c8"), 0.0, 0.45),
    "cable_white": Material(_hex("#e6e6e2"), 0.0, 0.45),
    # environment
    "wood": Material(_hex("#c9a070"), 0.0, 0.7),
    "item_red": Material(_hex("#c8362f"), 0.0, 0.45, 0.2),
    "item_can": Material(_hex("#b9c2cc"), 1.0, 0.3),
    "laptop": Material(_hex("#17181a"), 0.0, 0.55),
    "battery_case": Material(_hex("#1d1e20"), 0.0, 0.5),
    "floor": Material(_hex("#d8d9db"), 0.0, 0.65),
}

PROVENANCE = {  # explainer mode (matches the review page legend)
    "bought": Material((0.89, 0.44, 0.12), 0.0, 0.45),
    "owned": Material((0.55, 0.58, 0.62), 0.0, 0.45),
    "printed": Material((0.18, 0.56, 0.51), 0.0, 0.45),
    "vendor-model": Material((0.89, 0.44, 0.12), 0.0, 0.45),
}

# Name-pattern -> material key. Matched (fnmatch, lower-case) against "subsystem/name" and the bare name; FIRST match wins.
# Printed parts: orange for things that move with a joint (arm stage, carriage, elbow/forearm, gripper, head pan),
# dark grey for static structure. Builders: put specific patterns above the generic ones.
MATERIAL_MAP = [
    # --- shelf / environment
    ("shelf/item_target*", "item_can"), ("shelf/item*", "item_red"), ("shelf/*", "wood"),
    # --- extrusions & metal stock
    ("*mast_2040*", "alu_clear"), ("*spine_2020*", "alu_clear"), ("*bar_2020*", "alu_clear"), ("*brace_2020*", "alu_clear"),
    ("*foot_angle*", "alu_clear"), ("*axle_strip*", "alu_raw"),
    ("*lead_screw*", "steel"), ("*lead_nut*", "brass"), ("*coupler*", "alu_raw"), ("*bearing_608*", "steel"),
    ("*kfl08*", "zinc_cast"), ("*axle_*", "steel"), ("*capture_pins*", "steel"),
    ("*fastener*", "steel_black"), ("*shcs*", "steel_black"), ("*_hw", "steel_black"), ("*wheel_hardware*", "steel_black"),
    ("*tray_stud*", "steel"), ("*tray_nut*", "steel"), ("*mast_sleeve*", "steel"),
    ("*gt2_pulley*", "alu_raw"), ("*gt2_idler*", "alu_raw"), ("*gt2_belt*", "rubber_black"),
    # --- wheels / casters
    ("*v_wheels*", "pom_black"), ("*wheel_front_*", "pom_black"), ("*wheel_rear_*", "pom_black"),
    ("base/wheel_*", "rubber_black"), ("*hub_*", "alu_black"), ("*caster_block*", "petg_grey"), ("*caster_*", "plastic_grey"),
    # --- motors / servos / sensors
    ("*nema17*", "steel_dark"), ("*gearmotor*", "steel_dark"), ("*servo_lead*", "cable_black"), ("*servo_feedback*", "cable_white"),
    ("*servo*", "plastic_black"), ("*mg90s*", "plastic_black"), ("*rplidar*", "plastic_black"), ("*webcam*", "plastic_black_gloss"),
    ("*wrist_cam*", "pcb_black"), ("*limit_switch_lever*", "steel"), ("*limit_switch*", "plastic_black"),
    ("*estop_harness*", "cable_red"), ("*estop_bracket*", "petg_grey"), ("*estop*", "plastic_red"),
    # --- electronics
    ("*esp32*", "pcb_black"), ("*tmc2209*", "pcb_blue"), ("*drv8871*", "pcb_black"), ("*bno085*", "pcb_black"),
    ("*vl53*", "pcb_black"), ("*buck*", "pcb_blue"), ("*perfboard*", "pcb_green"), ("*gripper_board*", "pcb_green"),
    ("*relay_socket*", "plastic_black"), ("*relay*", "plastic_black"), ("*fuse_holder*", "plastic_black"),
    ("*conn_j1*", "plastic_yellow"), ("*conn_*", "plastic_white"), ("*xh4*", "plastic_white"), ("*idc*", "plastic_black"),
    ("*ribbon*floor*", "petg_orange"), ("*ribbon_bracket*", "petg_grey"), ("*ribbon_bridge*", "petg_orange"), ("*ribbon*", "cable_grey_ribbon"),
    ("*qwiic*", "cable_black"), ("*cable*", "cable_black"), ("*harness*", "cable_black"),
    ("*battery_cradle*", "petg_grey"), ("*battery*", "battery_case"), ("*laptop_clip*", "petg_grey"), ("*laptop_strap*", "rubber_black"),
    ("*laptop*", "laptop"),
    ("*foam*", "foam"), ("*eva*", "foam"), ("*storage_bin*", "plastic_black"), ("*top_pad*", "tpu_black"), ("*pad_*", "tpu_black"),
    # --- printed: moving (orange)
    ("arm/*", "petg_orange"), ("*carriage*", "petg_orange"), ("*elbow*", "petg_orange"), ("*forearm*", "petg_orange"),
    ("*finger*", "petg_orange"), ("*finray*", "petg_orange"), ("*gripper*", "petg_orange"), ("*basket*", "petg_orange"),
    ("head/*cradle*", "petg_orange"), ("head/*bracket*", "petg_orange"),
    # --- printed: structure (dark grey) = everything else printed
]


def material_for(name, provenance=None, color=None, mode="real"):
    n = name.lower()
    if mode == "provenance" and provenance in PROVENANCE:
        return PROVENANCE[provenance]
    bare = n.split("/")[-1]
    for pat, key in MATERIAL_MAP:
        if fnmatch.fnmatch(n, pat) or ("/" not in pat and fnmatch.fnmatch(bare, pat)):
            return MATERIALS[key]
    if color is not None:
        return xcaf_material(color)
    if provenance == "printed":
        return MATERIALS["petg_grey"]
    if provenance in ("vendor-model", "bought"):
        return MATERIALS["plastic_black"]
    return MATERIALS["steel_dark"]


def xcaf_material(rgb):
    """Guess PBR parameters from a vendor STEP colour: unsaturated light greys -> metal, yellows -> gold, rest plastic."""
    r, g, b = rgb[:3]
    h, s, v = colorsys.rgb_to_hsv(r, g, b)
    if s < 0.12 and v > 0.55:
        return Material((r, g, b), 0.9, 0.3)
    if 0.09 < h < 0.17 and s > 0.4 and v > 0.6:
        return Material((r, g, b), 0.9, 0.25)
    return Material((r, g, b), 0.0, 0.45, 0.2)


def _mat(m):
    if isinstance(m, Material) or hasattr(m, "metallic"):     # duck-typed: module may be loaded as __main__ and render_real
        return m
    return MATERIALS[m]


# ------------------------------------------------------------------ scene items
@dataclass
class RenderItem:
    name: str
    shape: object                        # cq.Shape / cq.Workplane / vtkPolyData
    material: object = None              # Material | key | None (-> material map)
    provenance: str = None
    color: tuple = None                  # XCAF colour (used when no pattern matches)
    key: object = None                   # cache key for FrameRenderer (default: id(shape))
    matrix: object = None                # optional 4x4 placement (numpy) applied to the tessellated key shape


def _as_shape(s):
    if isinstance(s, cq.Workplane):
        v = [x for x in s.vals() if isinstance(x, cq.Shape)]
        return v[0] if len(v) == 1 else cq.Compound.makeCompound(v)
    if isinstance(s, cq.Assembly):
        return s.toCompound()
    return s


def _assy_items(assy):
    out = []
    for shape, name, loc, col in assy:     # cq.Assembly.__iter__ -> (shape, name, loc, color) for leaves, world loc
        sh = shape.moved(loc) if loc is not None else shape
        c = col.toTuple()[:3] if col is not None else None
        out.append(RenderItem(name.replace(f"{assy.name}/", "", 1), sh, None, None, c))
    return out


def normalise(obj):
    if isinstance(obj, cq.Assembly):
        return _assy_items(obj)
    items = []
    for it in obj:
        if isinstance(it, RenderItem):
            items.append(it)
        elif len(it) == 4 and isinstance(it[2], (str, type(None))) and not isinstance(it[2], Material):
            s, n, prov, sh = it
            items.append(RenderItem(f"{s}/{n}", sh, None, prov))
        elif len(it) == 3:
            n, sh, m = it
            if isinstance(sh, cq.Assembly):
                for sub in _assy_items(sh):
                    sub.name = f"{n}/{sub.name}"
                    items.append(sub)
                continue
            items.append(RenderItem(n, sh, m))
        else:
            n, sh = it
            items.append(RenderItem(n, sh))
    return items


# ------------------------------------------------------------------ tessellation
def tessellate(shape, tol=None, ang=0.12):
    import vtk
    if isinstance(shape, vtk.vtkPolyData):
        return shape
    sh = _as_shape(shape)
    if tol is None:
        bb = sh.BoundingBox()
        tol = float(np.clip(bb.DiagonalLength * 0.0012, 0.01, 0.25))
    pd = sh.toVtkPolyData(tol, ang, normals=True)
    # Smooth shading with sharp feature edges kept (normals from OCC are per-face; split at >35 deg)
    nrm = vtk.vtkPolyDataNormals(); nrm.SetInputData(pd); nrm.SetFeatureAngle(35); nrm.SplittingOn()
    nrm.ConsistencyOn(); nrm.AutoOrientNormalsOff(); nrm.ComputePointNormalsOn(); nrm.Update()
    out = vtk.vtkPolyData(); out.ShallowCopy(nrm.GetOutput())
    return out


def _actor(pd, m: Material):
    import vtk
    mp = vtk.vtkPolyDataMapper(); mp.SetInputData(pd); mp.ScalarVisibilityOff()
    a = vtk.vtkActor(); a.SetMapper(mp)
    p = a.GetProperty()
    p.SetInterpolationToPBR()
    p.SetColor(*[c ** 2.2 for c in m.color])          # PBR shader works in linear space and gamma-encodes at the end
    p.SetMetallic(m.metallic); p.SetRoughness(m.roughness)
    if m.coat > 0:
        p.SetCoatStrength(m.coat); p.SetCoatRoughness(0.1); p.SetCoatColor(1, 1, 1); p.SetCoatIOR(1.5)
    if m.opacity < 1:
        p.SetOpacity(m.opacity)
    if any(m.emissive):
        p.SetEmissiveFactor(*[e * 3.0 for e in m.emissive])
    return a


# ------------------------------------------------------------------ studio
def _env_texture(w=1024, h=512, gain=0.35):
    """Procedural HDR studio: grey cyclorama, two large softboxes + a top strip, darker floor bounce."""
    import vtk
    from vtk.util import numpy_support as ns
    u = (np.arange(w) + 0.5) / w; v = (np.arange(h) + 0.5) / h
    U, V = np.meshgrid(u, v)                    # V=0 bottom (nadir), V=1 top (zenith) after VTK flip
    lat = (V - 0.5) * math.pi; lon = (U - 0.5) * 2 * math.pi
    base = np.where(lat > 0, 0.55 + 0.35 * np.sin(lat), 0.32 + 0.18 * (1 + np.sin(lat)))
    img = np.stack([base * 0.98, base, base * 1.03], -1)

    def box(lon0, lat0, dlon, dlat, I, tint=(1, 1, 1)):
        m = (np.abs(((lon - lon0 + math.pi) % (2 * math.pi)) - math.pi) < dlon) & (np.abs(lat - lat0) < dlat)
        soft = np.exp(-((((lon - lon0 + math.pi) % (2 * math.pi)) - math.pi) / dlon) ** 8 - ((lat - lat0) / dlat) ** 8)
        for c in range(3):
            img[..., c] += I * tint[c] * soft
        return m

    box(math.radians(-40), math.radians(35), math.radians(22), math.radians(16), 6.0, (1.0, 0.97, 0.92))    # key softbox
    box(math.radians(130), math.radians(25), math.radians(28), math.radians(14), 2.2, (0.9, 0.95, 1.05))    # fill
    box(math.radians(60), math.radians(75), math.radians(70), math.radians(5), 3.0)                         # top strip
    box(math.radians(-150), math.radians(15), math.radians(10), math.radians(25), 2.5)                       # rim
    arr = (img * gain).astype(np.float32).reshape(-1, 3)
    im = vtk.vtkImageData(); im.SetDimensions(w, h, 1)
    sc = ns.numpy_to_vtk(arr, deep=True, array_type=vtk.VTK_FLOAT); sc.SetNumberOfComponents(3)
    im.GetPointData().SetScalars(sc)
    t = vtk.vtkTexture(); t.SetInputData(im); t.MipmapOn(); t.InterpolateOn(); t.SetColorModeToDirectScalars()
    return t


VIEWS = {  # direction from target toward camera, view-up (common.py convention: +Y = robot front, +X = shelf side)
    "iso": ((1.0, -1.2, 0.8), (0, 0, 1)),
    "front": ((0.0, 1.0, 0.0), (0, 0, 1)),
    "right": ((1.0, 0.0, 0.0), (0, 0, 1)),
    "top": ((0.0, 0.0, 1.0), (0, 1, 0)),
    "rear_iso": ((-1.0, -1.0, 0.7), (0, 0, 1)),
    "hero": ((1.15, 0.85, 0.45), (0, 0, 1)),
    "hero_l": ((-0.9, 1.1, 0.5), (0, 0, 1)),
    "low": ((1.0, 0.55, 0.18), (0, 0, 1)),
}


class Studio:
    """Offscreen PBR studio. Shadows: VTK's shadow-map pass does not shade PBR materials, so the floor is a baked
    'shadow catcher' (oblique projection of every mesh along the key-light direction, rendered as a silhouette, blurred at
    two radii = contact + penumbra, plus a vertical ambient-occlusion blob), drawn unlit in the background colour so the
    floor blends into an infinite studio sweep. Object self-occlusion comes from SSAO."""

    KEY_DIR = (0.45, -0.30, 1.0)            # direction toward the key light (from upper right-rear, like the env softbox)

    def __init__(self, size=(1600, 1200), ss=2, floor=True, ssao=True, shadows=True, bg="#e9ebee",
                 exposure=1.0, env_gain=0.30, key=2.2, shadow_strength=0.55, vignette=0.10):
        import vtk
        self.vtk = vtk
        self.key, self.shadow_strength, self.vignette = key, shadow_strength, vignette
        self.size, self.ss = size, max(1, int(ss))
        self.floor, self.ssao, self.shadows = floor, ssao, shadows
        self.exposure = exposure
        if isinstance(bg, (tuple, list)):
            bg = bg[0]
        self.bg = _hex(bg) if isinstance(bg, str) else tuple(bg)
        r = vtk.vtkRenderer()
        r.SetBackground(*self.bg)
        r.SetEnvironmentUp(0, 0, 1); r.SetEnvironmentRight(1, 0, 0)
        r.UseImageBasedLightingOn(); r.SetEnvironmentTexture(_env_texture(gain=env_gain), False)
        r.AutomaticLightCreationOff()
        r.SetUseFXAA(True)
        self.ren = r
        w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.AddRenderer(r)
        w.SetSize(size[0] * self.ss, size[1] * self.ss); w.SetMultiSamples(0)
        self.win = w
        self.actors = {}
        self._floor_actor = None
        self._passes_built = False

    # ---- content
    def add(self, key, pd, m):
        a = _actor(pd, m); self.ren.AddActor(a); self.actors[key] = a; return a

    def clear(self):
        for a in self.actors.values():
            self.ren.RemoveActor(a)
        self.actors = {}

    def bounds(self):
        b = [1e9, -1e9] * 3
        for a in self.actors.values():
            if not a.GetVisibility():
                continue
            ab = a.GetBounds()
            for i in range(3):
                b[2 * i] = min(b[2 * i], ab[2 * i]); b[2 * i + 1] = max(b[2 * i + 1], ab[2 * i + 1])
        return b

    def _lights(self, b):
        vtk = self.vtk
        for l in list(self.ren.GetLights()):
            self.ren.RemoveLight(l)
        kd = np.array(self.KEY_DIR, float); kd /= np.linalg.norm(kd)
        for d, I, col in [(kd, self.key, (1.0, 0.97, 0.93)),                       # key
                          (np.array([-0.8, 0.9, 0.5]), 0.30 * self.key, (0.92, 0.96, 1.0)),   # fill
                          (np.array([-0.4, -1.0, 0.9]), 0.35 * self.key, (1.0, 1.0, 1.0))]:  # rim
            d = d / np.linalg.norm(d)
            L = vtk.vtkLight(); L.SetLightTypeToSceneLight(); L.SetPositional(False)
            L.SetPosition(*d); L.SetFocalPoint(0, 0, 0); L.SetIntensity(I); L.SetColor(*col)
            self.ren.AddLight(L)

    # ---- baked floor
    def _silhouette(self, proj_dir, z0, ctr, half, res):
        """Silhouette (0..1) of every visible actor projected along proj_dir onto z=z0, over the square ctr+-half."""
        vtk = self.vtk
        from vtk.util import numpy_support as ns
        dx, dy, dz = proj_dir / proj_dir[2]
        P = vtk.vtkMatrix4x4()
        for r_, row in enumerate([[1, 0, -dx, dx * z0], [0, 1, -dy, dy * z0], [0, 0, 1e-4, z0 * (1 - 1e-4)], [0, 0, 0, 1]]):
            for c_, v in enumerate(row):
                P.SetElement(r_, c_, v)
        ren = vtk.vtkRenderer(); ren.SetBackground(0, 0, 0)
        for a in self.actors.values():
            if not a.GetVisibility():
                continue
            M = vtk.vtkMatrix4x4()
            if a.GetUserMatrix() is not None:
                vtk.vtkMatrix4x4.Multiply4x4(P, a.GetUserMatrix(), M)
            else:
                M.DeepCopy(P)
            b = vtk.vtkActor(); b.SetMapper(a.GetMapper()); b.SetUserMatrix(M)
            p = b.GetProperty(); p.LightingOff(); p.SetColor(1, 1, 1); p.SetAmbient(1); p.SetDiffuse(0)
            ren.AddActor(b)
        w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.AddRenderer(ren); w.SetSize(res, res)
        cam = ren.GetActiveCamera(); cam.ParallelProjectionOn()
        cam.SetFocalPoint(ctr[0], ctr[1], z0); cam.SetPosition(ctr[0], ctr[1], z0 + 10 * half); cam.SetViewUp(0, 1, 0)
        cam.SetParallelScale(half); cam.SetClippingRange(half, 20 * half)
        w.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(w); f.SetInputBufferTypeToRGB(); f.ReadFrontBufferOff(); f.Update()
        im = f.GetOutput(); nx, ny, _ = im.GetDimensions()
        a = ns.vtk_to_numpy(im.GetPointData().GetScalars()).reshape(ny, nx, 3)[..., 0].astype(np.float32) / 255.0
        w.Finalize()
        return a

    def _floor(self, b):
        vtk = self.vtk
        from vtk.util import numpy_support as ns
        from scipy.ndimage import gaussian_filter
        if self._floor_actor is not None:
            self.ren.RemoveActor(self._floor_actor)
        R = max(b[1] - b[0], b[3] - b[2], b[5] - b[4])
        z0 = b[4] - 0.05
        ctr = ((b[0] + b[1]) / 2, (b[2] + b[3]) / 2)
        half = 2.2 * R; res = 2048
        px = 2 * half / res
        shade = np.zeros((res, res), np.float32)
        if self.shadows:
            kd = np.array(self.KEY_DIR, float)
            sil = self._silhouette(kd, z0, ctr, half, res)
            hard = gaussian_filter(sil, 0.004 * R / px)
            soft = gaussian_filter(sil, 0.025 * R / px)
            shade = np.maximum(shade, 0.45 * hard + 0.55 * soft)
            ao = gaussian_filter(self._silhouette(np.array([0, 0, 1.0]), z0, ctr, half, res), 0.05 * R / px)
            shade = 1 - (1 - shade) * (1 - 0.6 * ao)
        yy, xx = np.mgrid[0:res, 0:res]
        rr = np.hypot(xx - res / 2, yy - res / 2) / (res / 2)
        fade = np.clip((1.0 - rr) / 0.25, 0, 1)                       # shadows fade out at the texture border
        k = 1 - self.shadow_strength * np.clip(shade, 0, 1) * fade
        img = (np.stack([k * c for c in self.bg], -1) * 255).clip(0, 255).astype(np.uint8)
        im = vtk.vtkImageData(); im.SetDimensions(res, res, 1)
        sc = ns.numpy_to_vtk(img.reshape(-1, 3), deep=True); sc.SetNumberOfComponents(3)
        im.GetPointData().SetScalars(sc)
        tex = vtk.vtkTexture(); tex.SetInputData(im); tex.InterpolateOn(); tex.MipmapOn(); tex.RepeatOff(); tex.EdgeClampOn()
        ps = vtk.vtkPlaneSource()
        ps.SetOrigin(ctr[0] - half, ctr[1] - half, z0); ps.SetPoint1(ctr[0] + half, ctr[1] - half, z0)
        ps.SetPoint2(ctr[0] - half, ctr[1] + half, z0); ps.Update()
        big = vtk.vtkPlaneSource()                                    # untextured surround (same bg colour)
        big.SetOrigin(ctr[0] - 40 * R, ctr[1] - 40 * R, z0 - 0.5); big.SetPoint1(ctr[0] + 40 * R, ctr[1] - 40 * R, z0 - 0.5)
        big.SetPoint2(ctr[0] - 40 * R, ctr[1] + 40 * R, z0 - 0.5); big.Update()
        acts = []
        for src, t in [(ps, tex), (big, None)]:
            mp = vtk.vtkPolyDataMapper(); mp.SetInputData(src.GetOutput())
            a = vtk.vtkActor(); a.SetMapper(mp)
            p = a.GetProperty(); p.LightingOff(); p.SetColor(*(self.bg if t is None else (1, 1, 1)))
            if t is not None:
                a.SetTexture(t)
            self.ren.AddActor(a); acts.append(a)
        self._floor_actor = acts[0]; self._floor_extra = acts[1]

    def _passes(self, R):
        vtk = self.vtk
        if self._passes_built:
            self._ssao.SetRadius(0.02 * R); self._ssao.SetBias(0.001 * R)
            return
        seq = vtk.vtkSequencePass(); coll = vtk.vtkRenderPassCollection()
        coll.AddItem(vtk.vtkLightsPass()); coll.AddItem(vtk.vtkOpaquePass())
        coll.AddItem(vtk.vtkTranslucentPass()); coll.AddItem(vtk.vtkOverlayPass())
        seq.SetPasses(coll)
        cam = vtk.vtkCameraPass(); cam.SetDelegatePass(seq)
        top = cam
        self._ssao = vtk.vtkSSAOPass()
        if self.ssao:
            self._ssao.SetDelegatePass(cam); self._ssao.SetRadius(0.02 * R); self._ssao.SetBias(0.001 * R)
            self._ssao.SetKernelSize(128); self._ssao.BlurOn()
            top = self._ssao
        self.ren.SetPass(top)
        self._passes_built = True

    def _hide_floor(self, hide):
        for a in (self._floor_actor, getattr(self, "_floor_extra", None)):
            if a is not None:
                a.SetVisibility(not hide)

    # ---- camera
    def camera(self, view="iso", zoom=1.0, camera=None, b=None):
        cam = self.ren.GetActiveCamera()
        b = b or self.bounds()
        c = np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2])
        if camera:
            cam.SetFocalPoint(*camera.get("focal", c)); cam.SetPosition(*camera["position"])
            cam.SetViewUp(*camera.get("up", (0, 0, 1))); cam.SetViewAngle(camera.get("view_angle", 30))
            cam.SetParallelProjection(bool(camera.get("parallel", False)))
            self.ren.ResetCameraClippingRange()
            return
        d, up = VIEWS[view]
        d = np.array(d, float); d /= np.linalg.norm(d)
        cam.SetParallelProjection(view in ("front", "right", "top"))
        cam.SetViewAngle(24)
        cam.SetFocalPoint(*c); cam.SetPosition(*(c + d)); cam.SetViewUp(*up)
        # fit only the model (not the floor)
        self._hide_floor(True)
        self.ren.ResetCamera(b)
        self._hide_floor(False)
        cam.Zoom(1.12 * zoom)
        self.ren.ResetCameraClippingRange()

    def render(self, out_png):
        vtk = self.vtk
        self.win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(self.win); f.ReadFrontBufferOff(); f.SetInputBufferTypeToRGB(); f.Update()
        img = f.GetOutput()
        if self.ss > 1:
            rs = vtk.vtkImageResize(); rs.SetInputData(img); rs.SetOutputDimensions(self.size[0], self.size[1], 1)
            rs.InterpolateOn(); rs.SetResizeMethodToOutputDimensions(); rs.Update(); img = rs.GetOutput()
        if self.vignette:
            from vtk.util import numpy_support as ns
            nx, ny, _ = img.GetDimensions()
            a = ns.vtk_to_numpy(img.GetPointData().GetScalars()).reshape(ny, nx, -1).astype(np.float32)
            yy, xx = np.mgrid[0:ny, 0:nx]
            r2 = ((xx - nx / 2) / (nx / 2)) ** 2 + ((yy - ny / 2) / (ny / 2)) ** 2
            a *= (1 - self.vignette * np.clip(r2 / 2, 0, 1) ** 1.5)[..., None]
            out = vtk.vtkImageData(); out.SetDimensions(nx, ny, 1)
            sc = ns.numpy_to_vtk(a.clip(0, 255).astype(np.uint8).reshape(nx * ny, -1), deep=True)
            out.GetPointData().SetScalars(sc); img = out
        os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
        w = vtk.vtkPNGWriter(); w.SetFileName(out_png); w.SetInputData(img); w.Write()
        return out_png

    def prepare(self, view="iso", zoom=1.0, camera=None):
        b = self.bounds()
        R = max(b[1] - b[0], b[3] - b[2], b[5] - b[4])
        if self.floor:
            self._floor(b)
        self._lights(b)
        self._passes(R)
        self.camera(view, zoom, camera, b)


def _items_to_studio(st, items, mode, tol):
    n = 0
    for i, it in enumerate(items):
        m = _mat(it.material) if it.material is not None else material_for(it.name, it.provenance, it.color, mode)
        if mode == "provenance" and it.provenance in PROVENANCE:
            m = PROVENANCE[it.provenance]
        try:
            pd = tessellate(it.shape, tol)
        except Exception as e:                       # noqa: keep rendering the rest
            print(f"[render_real] skip {it.name}: {e}")
            continue
        if pd.GetNumberOfPoints() == 0:
            continue
        a = st.add((i, it.name), pd, m)
        if it.matrix is not None:
            a.SetUserMatrix(_vtkmat(it.matrix))
        n += 1
    return n


def _vtkmat(M):
    import vtk
    vm = vtk.vtkMatrix4x4()
    for r in range(4):
        for c in range(4):
            vm.SetElement(r, c, float(M[r][c]))
    return vm


def render_assembly(assy_or_parts, out_png, view="iso", size=(1600, 1200), mode="real", floor=True, ssao=True,
                    shadows=True, ss=2, zoom=1.0, camera=None, tol=None, **studio):
    """Render one still. Returns out_png. See module docstring for accepted inputs."""
    items = normalise(assy_or_parts)
    st = Studio(size, ss, floor, ssao, shadows, **studio)
    _items_to_studio(st, items, mode, tol)
    st.prepare(view, zoom, camera)
    return st.render(out_png)


class FrameRenderer:
    """Persistent studio for video frames. Each distinct item `key` is tessellated once; per frame only visibility and
    the 4x4 matrices change. Lights/floor/camera framing are fixed from the first frame unless `reframe=True`.

        fr = FrameRenderer((1280, 720), view="hero")
        for k, pose in enumerate(poses):
            items = [RenderItem("arm/carrier", carrier_shape_at_zero, key="carrier", matrix=T(pose)), ...]
            fr.frame(items, f"frames/{k:04d}.png")
        # then: ffmpeg -framerate 30 -i frames/%04d.png -pix_fmt yuv420p -crf 18 out.mp4
    Items without a key are keyed by id(shape) (fine when the caller reuses shape objects across frames)."""

    def __init__(self, size=(1280, 720), view="iso", mode="real", floor=True, ssao=True, shadows=True, ss=2, zoom=1.0,
                 tol=None, **studio):
        self.st = Studio(size, ss, floor, ssao, shadows, **studio)
        self.view, self.mode, self.zoom, self.tol = view, mode, zoom, tol
        self.cache = {}
        self.framed = False

    def frame(self, items, out_png, camera=None, reframe=False):
        items = normalise(items)
        seen = set()
        for it in items:
            k = it.key if it.key is not None else (it.name, id(it.shape))
            seen.add(k)
            if k not in self.cache:
                m = _mat(it.material) if it.material is not None else material_for(it.name, it.provenance, it.color, self.mode)
                pd = tessellate(it.shape, self.tol)
                self.cache[k] = self.st.add(k, pd, m)
            a = self.cache[k]
            a.VisibilityOn()
            a.SetUserMatrix(_vtkmat(it.matrix) if it.matrix is not None else None)
        for k, a in self.cache.items():
            if k not in seen:
                a.VisibilityOff()
        if not self.framed or reframe:
            self.st.prepare(self.view, self.zoom, camera)
            self.framed = True
        elif camera:
            self.st.camera(self.view, self.zoom, camera)
        return self.st.render(out_png)


def loc_matrix(loc):
    """cq.Location -> 4x4 numpy matrix (for RenderItem.matrix)."""
    T = loc.wrapped.Transformation()
    M = np.eye(4)
    for r in range(3):
        for c in range(4):
            M[r, c] = T.Value(r + 1, c + 1)
    return M


# ------------------------------------------------------------------ demo
def _robot_items(pk, with_vendor_swap=True, shelf=True):
    import assembly as A
    pose = A.POSES[pk]
    items = [RenderItem(f"{s}/{n}", sh, None, prov) for s, n, prov, sh in A.all_parts(pose)]
    if shelf:
        for n, w in A.shelf_parts():
            if n.startswith("item_target") and pk != "high_reach":
                continue
            items.append(RenderItem(f"shelf/{n}", w))
    if with_vendor_swap:
        try:
            import parts_lib
            items = parts_lib.swap_in_detailed(items, pose)
        except Exception as e:
            print("[render_real] parts_lib swap skipped:", e)
    return items


# camera presets for the demo (mm, robot frame: +Y front, +X shelf side)
TRAY_CAM = dict(position=(-420, -480, 520), focal=(-60, -90, 120), view_angle=22)
HEAD_CAM = dict(position=(-820, 420, 1420), focal=(-170, -110, 1090), view_angle=24)


def demo(poses=("default", "high_reach"), size=(1600, 1200)):
    """Writes cad/out/real_<pose>_<view>.png. Robot-only views hide the mock shelf (it sits on +X and blocks them)."""
    out = []
    for pk in poses:
        items = _robot_items(pk, shelf=True)
        robot = [it for it in items if not it.name.startswith("shelf/")]
        st = Studio(size, 2)
        _items_to_studio(st, robot, "real", None)
        shots = [("hero_l", None), ("rear_iso", None)] if pk == "default" else [("hero_l", None)]
        if pk == "default":
            shots += [("tray_closeup", TRAY_CAM), ("head_closeup", HEAD_CAM)]
        for v, cam in shots:
            st.prepare(v if cam is None else "iso", camera=cam)
            out.append(st.render(os.path.join(OUT, f"real_{pk}_{v}.png"))); print("wrote", out[-1], flush=True)
        st2 = Studio(size, 2)
        _items_to_studio(st2, items, "real", None)
        st2.prepare("iso")
        out.append(st2.render(os.path.join(OUT, f"real_{pk}_iso_shelf.png"))); print("wrote", out[-1], flush=True)
        if pk == "default":
            st3 = Studio(size, 2)
            _items_to_studio(st3, robot, "provenance", None)
            st3.prepare("hero_l")
            out.append(st3.render(os.path.join(OUT, f"real_{pk}_provenance.png"))); print("wrote", out[-1], flush=True)
    return out


if __name__ == "__main__":
    sys.modules.setdefault("render_real", sys.modules["__main__"])
    args = sys.argv[1:]
    if args and args[0] == "gallery":
        import parts_lib
        print(parts_lib.render_gallery(os.path.join(OUT, "real_parts_gallery.png")))
    else:
        demo(tuple(args) if args else ("default", "high_reach"))

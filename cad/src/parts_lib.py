"""AutoCart realistic parts library (render-grade COTS models).

Every part is a list of LAYERS (layer name, cq.Workplane, material key from render_real.MATERIALS), built in a documented
LOCAL FRAME (mm). Models were drawn in CadQuery from datasheet / catalogue dimensions; no new files were downloaded in this
stream (see cad/vendor/DOWNLOADS.md). The vendor STEPs already in cad/vendor/ are registered as well and keep their
XCAF colours.

API
    list_parts()                    -> [names]
    info(name)                      -> dict(frame=..., source=..., material=..., dims=...)
    load_part(name, **kw)           -> (cq.Workplane, material_tag)   one compound of all layers + dominant material
    load_layers(name, **kw)         -> [(layer, cq.Workplane, material_key)]   (multi-material, for render_real)
    load_assembly(name, **kw)       -> cq.Assembly with per-layer colours (STEP export keeps colours)
    render_items(name, rot=(), pos=(0,0,0), prefix=None, **kw) -> [render_real.RenderItem] placed like common.placed()
    swap_in_detailed(items, pose)   -> robot render items with known placeholders replaced by these models (render only)
    render_gallery(out_png)         -> contact sheet of every model

Local-frame conventions (also in REGISTRY[...]["frame"]):
    boards: PCB bottom face z=0, PCB centred in XY, components on +Z, header pins down to z=-8.5.
    servos: output-shaft axis = +Z through the origin, body toward +X, body bottom z=0 (horn on top).
    round parts (bearings, pulleys, wheels, coupler): axis = Z.
"""
import os, sys, math, functools
sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq

CAD_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
VENDOR = os.path.join(CAD_DIR, "vendor")


# ------------------------------------------------------------------ primitives
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cbox(cx, cy, cz, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz).translate((cx, cy, cz))


def cylz(d, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def cyl(p, d, h, direction):
    """Cylinder from point p along unit direction (axis-aligned or not), diameter d, length h."""
    s = cq.Solid.makeCylinder(d / 2, h, cq.Vector(*p), cq.Vector(*direction))
    return cq.Workplane("XY").add(s)


def ring(od, id_, z0, z1, x=0.0, y=0.0):
    return cylz(od, z0, z1, x, y).cut(cylz(id_, z0 - 1, z1 + 1, x, y))


def revolve_z(pts):
    """Revolve an (r, z) polyline profile about Z."""
    return cq.Workplane("XZ").polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0))


def union_all(ws):
    ws = [w for w in ws if w is not None]
    out = ws[0]
    for w in ws[1:]:
        out = out.union(w)
    return out


def compound(ws):
    """Fast non-boolean grouping (for many small identical features: pins, fins)."""
    vals = []
    for w in ws:
        vals += [v for v in w.vals() if isinstance(v, cq.Shape)]
    return cq.Workplane("XY").add(cq.Compound.makeCompound(vals))


# ------------------------------------------------------------------ electronics
def esp32_devkitc():
    L, W, T = 54.4, 27.94, 1.6
    Ls = []
    pcb = box(-L / 2, L / 2, -W / 2, W / 2, 0, T).edges("|Z").fillet(0.8)
    Ls.append(("pcb", pcb, "pcb_black"))
    # 2x19 male headers, rows 25.4 apart, pins down
    pins, plast, joints = [], [], []
    for yr in (-12.7, 12.7):
        plast.append(box(-24.13, 24.13, yr - 1.27, yr + 1.27, -2.5, 0))
        for i in range(19):
            x = (i - 9) * 2.54
            pins.append(box(x - 0.32, x + 0.32, yr - 0.32, yr + 0.32, -8.5, T + 1.0))
            joints.append(cylz(1.5, T, T + 0.35, x, yr))
    Ls += [("header_plastic", compound(plast), "plastic_black"), ("header_pins", compound(pins), "gold"),
           ("solder", compound(joints), "tin")]
    # ESP32-WROOM-32 module at the antenna end (-X): 25.5 x 18 x 3.1, shield can 15.8 x 17.6
    mx0 = -L / 2 - 0.3
    Ls.append(("module_pcb", box(mx0, mx0 + 25.5, -9, 9, T, T + 0.8), "pcb_black"))
    Ls.append(("module_can", box(mx0 + 7.0, mx0 + 25.0, -8.0, 8.0, T + 0.8, T + 3.1).edges("|Z").fillet(0.4), "tin"))
    ant = [box(mx0 + 1.0, mx0 + 1.6, -7.5, 7.5, T + 0.8, T + 0.85)]
    for k in range(5):
        y = -7.5 + k * 3.0
        ant.append(box(mx0 + 1.0, mx0 + 5.6, y, y + 0.5, T + 0.8, T + 0.85))
        ant.append(box(mx0 + 5.0 if k % 2 == 0 else mx0 + 1.0, (mx0 + 5.6) if k % 2 == 0 else mx0 + 1.6, y, min(y + 3.5, 7.5), T + 0.8, T + 0.85))
    Ls.append(("antenna", compound(ant), "gold"))
    pads = [box(mx0 + 8 + k * 1.27 - 0.35, mx0 + 8 + k * 1.27 + 0.35, s * 9 - 0.6 * (s > 0), s * 9 + 0.6 * (s < 0), T + 0.8, T + 0.85)
            for k in range(13) for s in (-1, 1)]
    Ls.append(("castellations", compound(pads), "gold"))
    Ls.append(("module_label", box(mx0 + 9.0, mx0 + 23.0, -6.0, 6.0, T + 3.1, T + 3.12), "label_silver"))
    # micro-USB at +X
    usb = box(L / 2 - 4.6, L / 2 + 1.0, -3.75, 3.75, T, T + 2.6).cut(box(L / 2 - 2.0, L / 2 + 1.1, -3.3, 3.3, T + 0.4, T + 2.2))
    Ls.append(("micro_usb", usb, "steel"))
    # EN / BOOT tact switches either side of the USB
    sw_b, sw_c = [], []
    for y in (-9.0, 9.0):
        sw_b.append(cbox(L / 2 - 4.5, y, T + 0.75, 4.2, 3.2, 1.5))
        sw_c.append(cylz(1.6, T + 1.5, T + 2.1, L / 2 - 4.5, y))
    Ls += [("switch_body", compound(sw_b), "steel"), ("switch_cap", compound(sw_c), "plastic_black")]
    # chips: CP2102 (QFN28 5x5), AMS1117 (SOT-223), passives, red power LED
    Ls.append(("cp2102", cbox(12.0, 1.5, T + 0.45, 5, 5, 0.9), "chip"))
    Ls.append(("ldo", cbox(6.0, -7.5, T + 0.8, 6.5, 3.5, 1.6), "chip"))
    Ls.append(("ldo_tab", cbox(6.0, -9.6, T + 0.1, 3.0, 1.2, 0.2), "tin"))
    smd = [cbox(x, y, T + 0.3, 1.6, 0.8, 0.6) for x, y in [(1, 4), (1, 7), (3, 4), (17, -4), (17, 6), (20, 0), (-1, -4), (8, 4), (15, -8)]]
    Ls.append(("passives", compound(smd), "smd_ceramic"))
    Ls.append(("led_power", cbox(20.0, -5.5, T + 0.35, 1.6, 0.8, 0.7), "led_red"))
    return Ls


def tmc2209_stepstick():
    W, L, T = 15.24, 20.32, 1.6
    Ls = [("pcb", box(-W / 2, W / 2, -L / 2, L / 2, 0, T), "pcb_purple")]
    pins, plast = [], []
    for xr in (-6.35, 6.35):
        plast.append(box(xr - 1.27, xr + 1.27, -L / 2, L / 2, -2.5, 0))
        for i in range(8):
            y = (i - 3.5) * 2.54
            pins.append(box(xr - 0.32, xr + 0.32, y - 0.32, y + 0.32, -8.5, T + 0.8))
    Ls += [("header_plastic", compound(plast), "plastic_black"), ("header_pins", compound(pins), "gold")]
    Ls.append(("thermal_pad", cbox(0, 0, T + 0.15, 9, 9, 0.3), "plastic_grey"))
    hs = box(-4.5, 4.5, -4.5, 4.5, T + 0.3, T + 5.3)
    for k in range(4):
        x = -3.6 + k * 2.4
        hs = hs.cut(box(x - 0.6, x + 0.6, -4.6, 4.6, T + 1.8, T + 5.4))
    Ls.append(("heatsink", hs, "alu_clear"))
    Ls.append(("tmc_chip", cbox(0, 0, -0.45, 5, 5, 0.9), "chip"))
    Ls.append(("pot", cbox(-3.8, 7.8, T + 0.6, 3.0, 3.0, 1.2), "plastic_white"))
    Ls.append(("pot_screw", cylz(1.8, T + 1.2, T + 1.5, -3.8, 7.8), "steel"))
    Ls.append(("passives", compound([cbox(x, y, T + 0.3, 1.0, 0.5, 0.5) for x, y in [(3, 7), (3, 8.6), (-3.5, -7.5), (0, -7.8), (3, -7.5)]]),
               "smd_ceramic"))
    return Ls


def _xt60_shell(x0, x1, W=15.6, H=8.1, ch=2.2):
    """XT60 housing along X, keyed: two 45 deg chamfers on the -Y side."""
    pts = [(-W / 2 + ch, -H / 2), (W / 2, -H / 2), (W / 2, H / 2), (-W / 2 + ch, H / 2), (-W / 2, H / 2 - ch), (-W / 2, -H / 2 + ch)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def xt60_pair(wire_len=25.0):
    """Mated XT60 (male plug -X, female +X), mating plane x=0, centred in Y/Z. 12 AWG leads leave along -X and +X;
    + (red) at y=+3.6, - (black) at y=-3.6."""
    Ls = []
    male = _xt60_shell(-16.0, 0.0).cut(box(-16.1, -15.0, -6.8, 6.8, -3.4, 3.4))
    fem = _xt60_shell(0.0, 15.0, W=16.2, H=8.6).faces(">X").edges().fillet(0.6)
    Ls += [("male_housing", male, "plastic_yellow"), ("female_housing", fem, "plastic_yellow")]
    cups, shrink, red, black = [], [], [], []
    for y, col in ((3.6, red), (-3.6, black)):
        for s in (-1, 1):
            xa = -16.0 if s < 0 else 15.0
            cups.append(cyl((xa, y, 0), 4.2, 3.0, (s, 0, 0)))
            shrink.append(cyl((xa + s * 3.0, y, 0), 5.6, 7.0, (s, 0, 0)))
            col.append(cyl((xa + s * 10.0, y, 0), 4.0, wire_len, (s, 0, 0)))
    Ls += [("solder_cups", compound(cups), "gold"), ("heat_shrink", compound(shrink), "plastic_black"),
           ("wire_pos", compound(red), "cable_red"), ("wire_neg", compound(black), "cable_black")]
    return Ls


def xt60_male(wire_len=25.0):
    """Single XT60 male plug: mating face x=0 (sockets visible), leads along -X."""
    Ls = []
    body = _xt60_shell(-16.0, 0.0)
    for y in (3.6, -3.6):
        body = body.cut(cyl((0.1, y, 0), 4.6, 9.0, (-1, 0, 0)))
    Ls.append(("housing", body, "plastic_yellow"))
    Ls.append(("pins", compound([cyl((-9.0, y, 0), 3.5, 8.5, (1, 0, 0)) for y in (3.6, -3.6)]), "gold"))
    Ls.append(("wire_pos", cyl((-16.0, 3.6, 0), 4.0, wire_len, (-1, 0, 0)), "cable_red"))
    Ls.append(("wire_neg", cyl((-16.0, -3.6, 0), 4.0, wire_len, (-1, 0, 0)), "cable_black"))
    return Ls


def relay_iso_mini():
    """ISO 280 mini relay 12 V 40 A: body 28.5 x 28.5 x 25.5 from z=0 (terminal face) up; blades down to z=-8."""
    Ls = [("body", box(-14.25, 14.25, -14.25, 14.25, 0, 25.5).edges(">Z").fillet(1.5).edges("|Z").fillet(1.0), "plastic_black")]
    Ls.append(("label", box(-10, 10, -14.45, -14.25, 4, 20), "label_white"))
    Ls.append(("label_print", box(-8, 2, -14.5, -14.45, 15, 17.5), "plastic_black"))
    blades = [cbox(0, 7.5, -4, 9.5, 1.2, 8), cbox(0, -7.5, -4, 9.5, 1.2, 8), cbox(8.5, 0, -4, 0.8, 6.3, 8), cbox(-8.5, 0, -4, 0.8, 6.3, 8)]
    Ls.append(("terminals", compound(blades), "tin"))
    return Ls


def relay_socket(wire_len=25.0):
    """ISO mini relay socket: bottom z=0, body 31 x 31 x 20, relay seats on z=20; mounting ear +X (hole x=+20.25);
    4 leads leave the -X face: 30 red, 87 yellow, 85 black, 86 blue."""
    b = box(-15.5, 15.5, -15.5, 15.5, 0, 20).edges("|Z").fillet(1.5)
    for c in [cbox(0, 7.5, 18.5, 10.5, 2.2, 4), cbox(0, -7.5, 18.5, 10.5, 2.2, 4), cbox(8.5, 0, 18.5, 1.8, 7.3, 4), cbox(-8.5, 0, 18.5, 1.8, 7.3, 4)]:
        b = b.cut(c)
    ear = box(15.0, 25.0, -5, 5, 0, 3).cut(cylz(3.4, -1, 4, 20.25, 0))
    Ls = [("body", b.union(ear), "plastic_black")]
    for y, m, d in ((-9, "cable_red", 3.6), (-3, "cable_yellow", 3.6), (3, "cable_black", 2.4), (9, "cable_blue", 2.4)):
        Ls.append((f"lead_{m}", cyl((-15.4, y, 5), d, wire_len, (-1, 0, 0)), m))
    return Ls


def atc_fuse_holder(wire_len=20.0, fuse_amps=15):
    """Inline ATC/ATO blade-fuse holder, waterproof type: centred, bottom z=0, long axis X, leads along +-X."""
    body = box(-23, 23, -10, 10, 0, 9).edges("|Z").fillet(4.0).edges(">Z").fillet(1.0)
    lid = box(-17, 17, -9, 9, 9, 13.5).edges("|Z").fillet(3.0).edges(">Z").fillet(1.5)
    for k in range(7):
        lid = lid.cut(box(-12 + k * 4 - 0.6, -12 + k * 4 + 0.6, -9.1, -7.6, 10, 13.6)).cut(box(-12 + k * 4 - 0.6, -12 + k * 4 + 0.6, 7.6, 9.1, 10, 13.6))
    boots = [cyl((s * 23, 0, 5), 8.0, 10.0, (s, 0, 0)) for s in (-1, 1)]
    Ls = [("body", body, "plastic_black"), ("lid", lid, "plastic_black"), ("boots", compound(boots), "rubber_black")]
    Ls.append(("rating_dot", cylz(4, 13.5, 13.7, 0, 0), {5: "plastic_yellow", 15: "plastic_blue", 10: "plastic_red"}.get(fuse_amps, "plastic_blue")))
    Ls.append(("leads", compound([cyl((s * 33, 0, 5), 3.6, wire_len, (s, 0, 0)) for s in (-1, 1)]), "cable_red"))
    return Ls


def estop_22mm():
    """22 mm panel e-stop, twist-release: panel FRONT face z=0, actuator along +Z, NC block behind (-Z).
    Legend ring (yellow) z 0..0.8, collar z 0..6, red mushroom z 6..15 (Ø40); panel <= 4 mm; block to z=-38."""
    Ls = [("legend_ring", ring(50, 23, 0, 0.8), "plastic_yellow")]
    Ls.append(("collar", ring(30, 10, 0.8, 6.0).faces(">Z").edges().fillet(0.8), "plastic_black"))
    mush = cylz(40, 6.0, 15.0).faces(">Z").edges().fillet(4.0).faces("<Z").edges().fillet(1.0)
    Ls.append(("mushroom", mush, "plastic_red"))
    Ls.append(("twist_arrows", compound([cbox(12 * math.cos(math.radians(a)), 12 * math.sin(math.radians(a)), 13.4, 1.2, 6, 0.6)
                                         for a in (0, 180)]), "plastic_white"))
    Ls.append(("thread_body", cylz(22, -12.0, 0.0), "plastic_black"))
    Ls.append(("panel_nut", ring(30, 22.2, -7.0, -4.0).cut(box(-16, 16, 13.0, 16, -8, -3)), "plastic_black"))
    blk = box(-13, 13, -14, 14, -38, -12).edges("|Z").fillet(1.0)
    Ls.append(("nc_block", blk, "plastic_grey"))
    Ls.append(("nc_label", box(-13.05, -12.9, -6, 6, -32, -18), "plastic_red"))
    Ls.append(("terminal_screws", compound([cyl((x, 14.0, -25), 5.5, 1.2, (0, 1, 0)) for x in (-6, 6)]), "steel"))
    return Ls


# ------------------------------------------------------------------ servos
def servo_dss_m15s(horn=True, lead_len=30.0):
    """DFRobot DSS-M15S / SER0044 (270 deg, metal gear, standard size). Datasheet: 40 x 20 x 40.5, tabs 54.5 x 18 x 2.5 at
    z 27.8, holes Ø4.5 on 49.5 x 10, spline 25T. Frame: shaft axis +Z at origin, body x -10..30, bottom z=0, horn top z=47.5
    (Ø20 metal disc horn) - identical envelope to head.servo_local()."""
    L, W, H, sx = 40.0, 20.0, 40.5, 10.0
    x0, x1 = -sx, L - sx
    lower = box(x0, x1, -W / 2, W / 2, 0, 9.5).edges("|Z").fillet(1.0)
    mid = box(x0, x1, -W / 2, W / 2, 10.0, 34.5).edges("|Z").fillet(1.0)
    top = box(x0, x1, -W / 2, W / 2, 35.0, H).edges("|Z").fillet(1.0).edges(">Z").fillet(1.0)
    seams = box(x0 + 0.3, x1 - 0.3, -W / 2 + 0.3, W / 2 - 0.3, 9.4, 35.1)
    for side in (-1, 1):                                               # label recesses on both long faces
        mid = mid.cut(box(x0 + 5, x1 - 5, (W / 2 - 0.4) if side > 0 else (-W / 2 - 0.1), (W / 2 + 0.1) if side > 0 else (-W / 2 + 0.4), 13, 26))
    tabs = box(x0 + L / 2 - 27.25, x0 + L / 2 + 27.25, -9, 9, 27.8, 30.3)
    for dx in (-24.75, 24.75):
        for dy in (-5, 5):
            tabs = tabs.cut(cylz(4.5, 27, 31, x0 + L / 2 + dx, dy))
        tabs = tabs.cut(box(x0 + L / 2 + dx + (1.0 if dx > 0 else -3.5), x0 + L / 2 + dx + (3.5 if dx > 0 else -1.0), -1.0, 1.0, 27, 31))
    Ls = [("case_lower", lower, "plastic_black"), ("case_mid", mid.union(tabs), "plastic_black"), ("case_top", top, "plastic_black"),
          ("seam", seams, "plastic_grey")]
    Ls.append(("labels", compound([box(x0 + 5.2, x1 - 5.2, W / 2 - 0.35, W / 2 - 0.15, 13.2, 25.8),
                                   box(x0 + 5.2, x1 - 5.2, -W / 2 + 0.15, -W / 2 + 0.35, 13.2, 25.8)]), "label_silver"))
    Ls.append(("boss", cylz(14.0, H, H + 1.5).union(cylz(9.0, H, H + 1.0, 9.0, 0)), "plastic_black"))
    Ls.append(("spline", cylz(5.9, H + 1.5, H + 4.0), "brass"))
    if horn:
        disc = cylz(20.0, H + 4.0, H + 7.0)
        for a in range(0, 360, 90):
            disc = disc.cut(cylz(2.0, H + 3.9, H + 7.1, 6.5 * math.cos(math.radians(a + 45)), 6.5 * math.sin(math.radians(a + 45))))
        disc = disc.cut(cylz(5.0, H + 6.0, H + 7.1))
        Ls.append(("horn", disc, "alu_clear"))
        Ls.append(("horn_screw", cylz(4.6, H + 6.0, H + 6.9).cut(box(-0.4, 0.4, -2.5, 2.5, H + 6.5, H + 7.0)), "steel_black"))
    Ls.append(("grommet", box(x1 - 0.5, x1 + 2.5, -4.5, 4.5, 2.0, 6.0), "rubber_black"))
    leads = [("brown", "cable_black", -3.0), ("red", "cable_red", -1.0), ("orange", "cable_yellow", 1.0), ("white", "cable_white", 3.0)]
    for nm, m, y in leads:
        Ls.append((f"lead_{nm}", cyl((x1 + 2.5, y, 4.0), 1.9, lead_len, (1, 0, 0)), m))
    return Ls


def mg90s(horn=True, lead_len=25.0):
    """TowerPro MG90S micro servo: 22.8 x 12.2 x 22.7 body, tabs 32.5 x 12.2 x 2.5 (top at z 18.4), holes Ø2 on 27.8,
    output 6.1 mm from the -X end. Frame: shaft axis +Z at origin, body toward +X, bottom z=0; spline top z=29.5."""
    L, W, sx = 22.8, 12.2, 6.1
    x0, x1 = -sx, L - sx
    body = box(x0, x1, -W / 2, W / 2, 0, 22.7).edges("|Z").fillet(0.6)
    for s in (-1, 1):
        body = body.cut(box(x0 + 2, x1 - 2, (W / 2 - 0.3) if s > 0 else (-W / 2 - 0.1), (W / 2 + 0.1) if s > 0 else (-W / 2 + 0.3), 3, 14))
    tabs = box(x0 + L / 2 - 16.25, x0 + L / 2 + 16.25, -W / 2, W / 2, 15.9, 18.4)
    for dx in (-13.9, 13.9):
        tabs = tabs.cut(cylz(2.0, 15, 19, x0 + L / 2 + dx, 0))
    Ls = [("case", body.union(tabs), "plastic_black")]
    Ls.append(("labels", compound([box(x0 + 2.2, x1 - 2.2, W / 2 - 0.25, W / 2 - 0.05, 3.2, 13.8),
                                   box(x0 + 2.2, x1 - 2.2, -W / 2 + 0.05, -W / 2 + 0.25, 3.2, 13.8)]), "label_white"))
    Ls.append(("gear_tower", cylz(11.8, 22.7, 26.7).union(cylz(5.0, 22.7, 25.2, 6.0, 0)), "plastic_black"))
    Ls.append(("spline", cylz(4.8, 26.7, 29.5), "brass"))
    if horn:
        arm = cq.Workplane("XY").circle(3.6).extrude(3.0).union(
            cq.Workplane("XY").polyline([(0, -3.0), (17, -1.8), (17, 1.8), (0, 3.0)]).close().extrude(1.6)).translate((0, 0, 27.0))
        arm = arm.union(cylz(3.6, 28.6, 30.0, 17, 0).cut(cylz(3.0, 28.5, 30.1, 17, 0)))
        for k in range(5):
            arm = arm.cut(cylz(1.0, 26.9, 30.1, 6 + k * 2.5, 0))
        Ls.append(("horn", arm, "nylon_white"))
    for nm, m, y in (("brown", "cable_black", -1.3), ("red", "cable_red", 0.0), ("orange", "cable_yellow", 1.3)):
        Ls.append((f"lead_{nm}", cyl((x1, y, 4.0), 1.2, lead_len, (1, 0, 0)), m))
    return Ls


# ------------------------------------------------------------------ cameras / lidar
def logitech_c270(clip=False, cable_len=30.0):
    """Logitech C270 HD webcam, clip removed (default): origin = body centre, optical axis +X, long axis (72) along Y,
    up +Z; body 30 (X) x 72 (Y) x 32 (Z) (same envelope as head.camera_local, which carries the long axis along Z);
    cable boot on the back face at y=+24."""
    D, Lg, Hh = 30.0, 72.0, 32.0
    body = box(-D / 2, D / 2, -Lg / 2, Lg / 2, -Hh / 2, Hh / 2).edges("|X").fillet(10.0).edges("|Y").fillet(3.0)
    Ls = [("shell", body, "plastic_black")]
    bezel = cq.Workplane("YZ").rect(Lg - 6, Hh - 6).extrude(0.4).edges("|X").fillet(7.0).translate((D / 2 - 0.05, 0, 0))
    Ls.append(("front_glass", bezel, "plastic_black_gloss"))
    Ls.append(("lens_ring", cyl((D / 2, 0, 0), 14.0, 1.0, (1, 0, 0)).cut(cyl((D / 2 - 0.1, 0, 0), 9.0, 1.2, (1, 0, 0))), "steel"))
    Ls.append(("lens_glass", cyl((D / 2, 0, 0), 9.0, 0.6, (1, 0, 0)), "glass_dark"))
    Ls.append(("lens_coat", cyl((D / 2 + 0.6, 0, 0), 4.0, 0.05, (1, 0, 0)), "lens_coat"))
    Ls.append(("led", cyl((D / 2 + 0.3, 22.0, 0), 1.6, 0.2, (1, 0, 0)), "led_blue"))
    Ls.append(("mic", cyl((D / 2 + 0.3, -22.0, 0), 1.2, 0.15, (1, 0, 0)), "steel_black"))
    Ls.append(("boot", cyl((-D / 2, 24.0, 0), 8.0, 12.0, (-1, 0, 0)), "rubber_black"))
    Ls.append(("cable", cyl((-D / 2 - 12.0, 24.0, 0), 4.0, cable_len, (-1, 0, 0)), "cable_black"))
    if clip:
        hinge = cyl((-6, -10, -Hh / 2 - 3), 6, 20, (0, 1, 0))
        arm = box(-10, 4, -10, 10, -Hh / 2 - 38, -Hh / 2 - 3)
        foot = box(-30, 4, -10, 10, -Hh / 2 - 41, -Hh / 2 - 38)
        Ls.append(("clip", hinge.union(arm).union(foot), "plastic_black"))
    return Ls


def usb_cam_38mm(lens_len=16.0, cable_len=30.0):
    """38 x 38 mm UVC USB board camera with M12 (S-mount) ~100 deg lens: PCB back face z=0, optical axis +Z, holes Ø2.2 at
    +-17 (34 mm square). Lens holder 20 x 20 x 5 + M12 barrel Ø16; lens top z ~ 1.6 + 5 + lens_len."""
    T = 1.6
    pcb = box(-19, 19, -19, 19, 0, T).edges("|Z").fillet(1.0)
    for x in (-17, 17):
        for y in (-17, 17):
            pcb = pcb.cut(cylz(2.2, -1, T + 1, x, y))
    Ls = [("pcb", pcb, "pcb_black")]
    Ls.append(("hole_pads", compound([ring(3.8, 2.2, T, T + 0.05, x, y) for x in (-17, 17) for y in (-17, 17)]), "gold"))
    holder = box(-10, 10, -10, 10, T, T + 5).edges("|Z").fillet(1.0).union(cylz(16, T + 5, T + 9))
    holder = holder.union(compound([cylz(4.0, T, T + 5, s * 10.5, -s * 10.5) for s in (-1, 1)]))
    Ls.append(("lens_holder", holder, "plastic_black"))
    Ls.append(("holder_screws", compound([cylz(3.2, T + 5, T + 6.2, s * 10.5, -s * 10.5) for s in (-1, 1)]), "steel"))
    barrel = cylz(14.0, T + 6, T + 5 + lens_len)
    for k in range(18):
        a = math.radians(k * 20)
        barrel = barrel.cut(cylz(1.2, T + 5 + lens_len - 4, T + 5 + lens_len + 0.1, 7.0 * math.cos(a), 7.0 * math.sin(a)))
    Ls.append(("lens_barrel", barrel, "plastic_black"))
    Ls.append(("lens_glass", cylz(8.5, T + 5 + lens_len, T + 5 + lens_len + 0.4), "lens_coat"))
    Ls.append(("lock_nut", ring(18, 14.2, T + 9, T + 11), "plastic_black"))
    Ls.append(("usb_bridge", cbox(4, 8, -0.5, 7, 7, 1.0), "chip"))
    Ls.append(("crystal", cbox(-6, 8, -0.6, 3.2, 2.5, 1.2), "steel"))
    Ls.append(("passives", compound([cbox(x, y, -0.3, 1.0, 0.5, 0.5) for x, y in [(-10, -6), (-8, -6), (8, -10), (10, 0), (-12, 4)]]), "smd_ceramic"))
    Ls.append(("jst_5p", cbox(0, -16.0, -2.5, 8.2, 4.5, 5.0), "plastic_white"))
    Ls.append(("cable", cyl((0, -18.3, -2.5), 3.5, cable_len, (0, -1, 0)), "cable_black"))
    return Ls


def rplidar_c1():
    """Slamtec RPLIDAR C1 (55.6 x 55.6 x 41.3, datasheet): bottom z=0, spin axis Z at origin, lead toward -X.
    Base 23.1 high (rounded square), rotating head Ø50 with dark optical window, 4x M2.5 bottom holes at +-21.5."""
    base = box(-27.8, 27.8, -27.8, 27.8, 0, 23.1).edges("|Z").fillet(11.0).edges(">Z").fillet(1.5).edges("<Z").fillet(1.0)
    for x in (-21.5, 21.5):
        for y in (-21.5, 21.5):
            base = base.cut(cylz(2.5, -0.1, 4.0, x, y))
    base = base.cut(ring(57, 54.2, 9.0, 9.6))                       # styling groove
    Ls = [("base", base, "plastic_black")]
    Ls.append(("skirt", ring(50.0, 30.0, 23.1, 24.5), "plastic_grey"))
    Ls.append(("head_lower", cylz(49.6, 24.5, 27.0), "plastic_black"))
    win = cylz(49.4, 27.0, 36.0)
    Ls.append(("window", win, "glass_dark"))
    Ls.append(("head_cap", cylz(49.6, 36.0, 41.3).faces(">Z").edges().fillet(3.0), "plastic_black"))
    Ls.append(("logo", box(-8, 8, -2.0, 2.0, 41.25, 41.32), "plastic_grey"))
    Ls.append(("connector", box(-33.8, -27.0, -6, 6, 3, 9), "plastic_white"))
    Ls.append(("lead", cyl((-33.8, 0, 6), 4.0, 25.0, (-1, 0, 0)), "cable_black"))
    return Ls


# ------------------------------------------------------------------ mechanical COTS
def caster_2in():
    """2-inch top-plate swivel caster (spec TERRAIN_REQ: 63.5 overall, 42 x 42 x 3 plate, Ø50 x 18 wheel, trail 20, M5 holes
    on 30 x 30): plate TOP z=0, swivel axis Z at origin, wheel trailing toward -Y, wheel bottom z=-63.5."""
    plate = box(-21, 21, -21, 21, -3, 0).edges("|Z").fillet(3.0)
    for x in (-15, 15):
        for y in (-15, 15):
            plate = plate.cut(cylz(5.5, -4, 1, x, y))
    Ls = [("plate", plate, "steel")]
    Ls.append(("race", ring(36, 10, -8, -3).faces("<Z").edges().fillet(1.0), "steel"))
    Ls.append(("kingpin", cylz(9, -9.5, 0.6), "steel_dark"))
    za = -63.5 + 25.0
    fork = box(-14, 14, -12, 12, -10.5, -8)
    for s in (-1, 1):
        leg = cq.Workplane("YZ").polyline([(-10, -10.5), (8, -10.5), (-12, za + 8), (-30, za + 8), (-30, za - 6), (-20, za - 6)]).close() \
            .extrude(2.5).translate((s * 11.25 - (2.5 if s > 0 else 0) + (0 if s > 0 else 0), 0, 0))
        fork = fork.union(leg)
    Ls.append(("fork", fork, "steel"))
    tire = cyl((-9, -20, za), 50.0, 18.0, (1, 0, 0)).edges().fillet(4.0).cut(cyl((-9.1, -20, za), 30, 18.2, (1, 0, 0)))
    Ls.append(("tyre", tire, "rubber_black"))
    hub = cyl((-8, -20, za), 30.5, 16.0, (1, 0, 0)).cut(cyl((-8.1, -20, za), 8.0, 16.2, (1, 0, 0)))
    for k in range(6):
        a = math.radians(k * 60)
        hub = hub.cut(cyl((-8.1, -20 + 9.5 * math.cos(a), za + 9.5 * math.sin(a)), 5.0, 3.0, (1, 0, 0)))
    Ls.append(("hub", hub, "plastic_grey"))
    Ls.append(("axle", cyl((-15.5, -20, za), 6.0, 31.0, (1, 0, 0)), "steel"))
    Ls.append(("axle_nut", cyl((12.0, -20, za), 9.0, 4.0, (1, 0, 0)), "steel"))
    return Ls


def gt2_pulley_20t(bore=5.0):
    """GT2 20T pulley, 6 mm belt, 5 mm bore: axis Z, hub end face z=0, hub Ø13 x 7, flanges Ø16 x 1, teeth Ø12.22, length 16."""
    hub = cylz(13, 0, 7)
    teeth = cylz(12.22, 8, 15)
    for k in range(20):
        a = math.radians(k * 18)
        teeth = teeth.cut(cylz(1.1, 7.9, 15.1, 6.36 * math.cos(a), 6.36 * math.sin(a)))
    body = hub.union(cylz(16, 7, 8)).union(teeth).union(cylz(16, 15, 16))
    body = body.cut(cylz(bore, -1, 17))
    for a in (0, 90):
        body = body.cut(cyl((0, 0, 3.5), 3.0, 7.0, (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)))
    Ls = [("body", body, "alu_raw")]
    Ls.append(("set_screws", compound([cyl((4.2 * math.cos(math.radians(a)), 4.2 * math.sin(math.radians(a)), 3.5), 2.8, 1.8,
                                          (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)) for a in (0, 90)]), "steel_black"))
    return Ls


def gt2_idler_20t(bore=5.0, toothed=False):
    """GT2 idler, 6 mm belt, 5 mm bore (2x 625ZZ inside): axis Z, z 0..8.5, flanges Ø18, running surface Ø12."""
    b = cylz(18, 0, 1).union(cylz(12, 1, 7.5)).union(cylz(18, 7.5, 8.5))
    b = b.cut(cylz(16, -1, 0.5)).cut(cylz(16, 8.0, 9.0))
    Ls = [("body", b.cut(cylz(bore, -1, 10)), "alu_raw")]
    Ls.append(("bearing_shields", compound([ring(15.0, 7.5, 0.45, 0.55), ring(15.0, 7.5, 7.95, 8.05)]), "steel_black"))
    Ls.append(("inner_rings", compound([ring(7.4, bore, 0.4, 0.6), ring(7.4, bore, 7.9, 8.1)]), "steel"))
    return Ls


def flex_coupler(d1=5.0, d2=8.0):
    """Aluminium helical-beam flexible coupler Ø19 x 25: axis Z, z 0..25, d1 bore at the bottom, d2 bore at the top,
    2x M4 set screws per end."""
    b = cylz(19, 0, 25).faces(">Z or <Z").edges().fillet(0.6)
    b = b.cut(cylz(d1, -1, 12.5)).cut(cylz(d2, 12.5, 26)).cut(cylz(min(d1, d2), 0, 25))
    slot = None
    try:
        helix = cq.Wire.makeHelix(pitch=3.0, height=9.0, r=9.6, center=cq.Vector(0, 0, 8.0))
        prof = cq.Workplane("XZ").center(9.6, 8.0).rect(6.0, 0.9)
        slot = prof.sweep(cq.Workplane().add(helix), isFrenet=True)
        b2 = b.cut(slot)
        if b2.val().isValid():
            b = b2
        else:
            slot = None
    except Exception:
        slot = None
    if slot is None:                                         # fallback: staggered beam slots
        for k in range(5):
            z = 9.0 + k * 1.8
            s = box(-10, 10, -10, 10, z, z + 0.8).cut(cylz(4, z - 1, z + 2, 0, (3 if k % 2 else -3)))
            b = b.cut(s.cut(box(-10, 10, (2 if k % 2 else -10), (10 if k % 2 else -2), z - 1, z + 2)))
    for z in (3.5, 21.5):
        for a in (0, 90):
            b = b.cut(cyl((0, 0, z), 3.4, 10.0, (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)))
    Ls = [("body", b, "alu_raw")]
    Ls.append(("set_screws", compound([cyl((7.6 * math.cos(math.radians(a)), 7.6 * math.sin(math.radians(a)), z), 3.2, 1.5,
                                          (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)) for z in (3.5, 21.5) for a in (0, 90)]),
               "steel_black"))
    return Ls


def bearing_608():
    """608-2RS deep-groove bearing 8 x 22 x 7: axis Z, centred (z -3.5..3.5)."""
    outer = ring(22, 19.2, -3.5, 3.5).edges().chamfer(0.3)
    inner = ring(11.8, 8, -3.5, 3.5).edges().chamfer(0.3)
    seal = compound([ring(19.3, 11.7, 3.0, 3.3), ring(19.3, 11.7, -3.3, -3.0)])
    return [("outer_ring", outer, "steel"), ("inner_ring", inner, "steel"), ("seals", seal, "rubber_black")]


def kfl08():
    """KFL08 two-bolt rhombic flange bearing (8 mm bore, zinc alloy): mounting (back) face z=0, axis +Z, bolt holes Ø5.5
    on 37 mm (along X); flange 48 x 27 x 5, centre boss Ø27 to z=11, insert Ø22 with grub-screw collar to z=14."""
    fl = cq.Workplane("XY").polyline([(-24, 0), (-17, -9), (0, -13.5), (17, -9), (24, 0), (17, 9), (0, 13.5), (-17, 9)]).close().extrude(5)
    fl = fl.edges("|Z").fillet(4.0)
    for x in (-18.5, 18.5):
        fl = fl.cut(cylz(5.5, -1, 6, x, 0))
    fl = fl.union(cylz(27, 0, 11).faces(">Z").edges().fillet(1.5)).cut(cylz(22, 3, 12))
    Ls = [("housing", fl, "zinc_cast")]
    Ls.append(("insert_outer", ring(22, 18.5, 3, 11), "steel"))
    Ls.append(("insert_seal", ring(18.5, 12.5, 10.5, 10.8), "rubber_black"))
    Ls.append(("insert_inner", ring(12.5, 8, 2, 14).union(ring(16, 8, 11, 14)), "steel"))
    Ls.append(("grub_screw", cyl((0, 8.0 - 0.5, 12.5), 2.8, 1.0, (0, 1, 0)), "steel_black"))
    return Ls


def v_wheel_solid():
    """OpenBuilds-style SOLID V-wheel (Delrin) Ø24.39 x 10.23 with 2x 625-2RS (5 x 16 x 5): axis Z, centred."""
    prof = [(8.0, -5.115), (9.9, -5.115), (12.195, -0.75), (12.195, 0.75), (9.9, 5.115), (8.0, 5.115)]
    w = revolve_z(prof)
    Ls = [("tread", w, "pom_black")]
    for s in (-1, 1):
        z0, z1 = (0.5, 5.0) if s > 0 else (-5.0, -0.5)
        Ls.append((f"bearing_outer_{s}", ring(16, 14.3, z0, z1), "steel"))
        Ls.append((f"bearing_shield_{s}", ring(14.3, 7.6, z1 - 0.35 if s > 0 else z0, z1 - 0.15 if s > 0 else z0 + 0.2), "steel_black"))
        Ls.append((f"bearing_inner_{s}", ring(7.6, 5.0, z0, z1), "steel"))
    Ls.append(("spacer_ring", ring(14.3, 7.6, -0.5, 0.5), "steel"))
    return Ls


# ------------------------------------------------------------------ vendor STEPs (already in cad/vendor/, colours kept)
VENDOR_FILES = {
    "nema17": "adafruit_324_nema17.step",
    "drv8871": "adafruit_3190_drv8871.step",
    "bno085": "adafruit_4754_bno085.step",
    "wheel_90x10": "pololu-wheel-90x10mm-white.step",
    "hub_6mm_m3": "pololu_hub_6mm_m3.step",
    "ball_caster_1in": "pololu_ball_caster_1in.step",
    "gearmotor_37d_131": "37d-gearmotor-100-131-150-encoder.step",
}


@functools.lru_cache(maxsize=None)
def _vendor_assy(name):
    return cq.Assembly.importStep(os.path.join(VENDOR, VENDOR_FILES[name]))


VENDOR_FALLBACK_MAT = {"wheel_90x10": "plastic_white", "hub_6mm_m3": "alu_raw", "ball_caster_1in": "steel",
                       "gearmotor_37d_131": "steel_dark"}


def _vendor_layers(name):
    import render_real as R
    out = []
    try:
        assy = _vendor_assy(name)
    except Exception:                       # single-body STEP without XCAF structure -> one layer, catalogue material
        w = cq.importers.importStep(os.path.join(VENDOR, VENDOR_FILES[name]))
        return [("body", w, VENDOR_FALLBACK_MAT.get(name, "steel_dark"))]
    for k, (shape, nm, loc, col) in enumerate(assy):
        sh = shape.moved(loc) if loc is not None else shape
        c = col.toTuple()[:3] if col is not None else (0.2, 0.2, 0.2)
        out.append((f"{k:03d}_{nm.split('/')[-1]}", cq.Workplane("XY").add(sh), R.xcaf_material(c)))
    return out


# ------------------------------------------------------------------ registry
BOARD = "PCB bottom z=0, PCB centred, components +Z, header pins to z=-8.5"
REGISTRY = {
    "esp32_devkitc": dict(fn=esp32_devkitc, frame=BOARD + "; long axis X, USB +X, antenna -X; 2x19 rows at y=+-12.7",
                          source="Espressif ESP32-DevKitC V4 user guide (54.4 x 27.94), WROOM-32 datasheet (25.5 x 18 x 3.1)",
                          material="pcb_black"),
    "tmc2209_stepstick": dict(fn=tmc2209_stepstick, frame=BOARD + "; 15.24 (X) x 20.32 (Y), 1x8 rows along Y at x=+-6.35, heatsink +Z",
                              source="Pololu/StepStick footprint 0.6 x 0.8 in; BTT TMC2209 V1.3 layout (chip under, 9x9 heatsink)",
                              material="pcb_purple"),
    "xt60_pair": dict(fn=xt60_pair, frame="mating plane x=0, male -X / female +X, centred Y/Z; + red at y=+3.6",
                      source="Amass XT60 drawing (15.6 x 8.1 x 16 housing, 7.2 pin pitch)", material="plastic_yellow"),
    "xt60_male": dict(fn=xt60_male, frame="mating face x=0, body and leads toward -X", source="Amass XT60", material="plastic_yellow"),
    "relay_iso_mini": dict(fn=relay_iso_mini, frame="terminal face z=0, body up to 25.5, blades to z=-8, centred",
                           source="ISO 280 mini relay 28.5 x 28.5 x 25.5 (Bosch 0332019150 class)", material="plastic_black"),
    "relay_socket": dict(fn=relay_socket, frame="bottom z=0, relay seat z=20, ear +X (hole x=+20.25), leads leave -X",
                         source="generic ISO mini relay socket with ear, ~31 x 31 x 20 (estimate)", material="plastic_black"),
    "atc_fuse_holder": dict(fn=atc_fuse_holder, frame="bottom z=0, centred, long axis X, leads +-X",
                            source="generic waterproof inline ATC holder ~46 x 20 x 13.5 (estimate)", material="plastic_black"),
    "estop_22mm": dict(fn=estop_22mm, frame="panel front face z=0, actuator +Z, NC block to z=-38, axis Z",
                       source="22 mm mushroom e-stop (Ø40 head, Ø22.3 panel hole, NC block) catalogue dims", material="plastic_red"),
    "servo_dss_m15s": dict(fn=servo_dss_m15s, frame="shaft axis +Z at origin, body x -10..30, bottom z=0, horn top z=47.5",
                           source="DFRobot SER0044 / DSS-M15S datasheet (40 x 20 x 40.5, tabs 54.5)", material="plastic_black"),
    "mg90s": dict(fn=mg90s, frame="shaft axis +Z at origin, body x -6.1..16.7, bottom z=0, spline top z=29.5",
                  source="TowerPro MG90S datasheet (22.8 x 12.2 x 28.5)", material="plastic_black"),
    "logitech_c270": dict(fn=logitech_c270, frame="body centre origin, optical axis +X, long axis Y, up +Z",
                          source="Logitech C270 (72.9 x 31.9 body; clip removed) - envelope matches head.camera_local",
                          material="plastic_black"),
    "usb_cam_38mm": dict(fn=usb_cam_38mm, frame="PCB back face z=0, optical axis +Z, holes at +-17",
                         source="generic 38 x 38 UVC board camera (ELP-style) with M12 100 deg lens", material="pcb_black"),
    "rplidar_c1": dict(fn=rplidar_c1, frame="bottom z=0, spin axis Z, lead -X, holes M2.5 at +-21.5",
                       source="Slamtec RPLIDAR C1 datasheet (55.6 x 55.6 x 41.3)", material="plastic_black"),
    "caster_2in": dict(fn=caster_2in, frame="plate top z=0, swivel axis Z, wheel trailing -Y, bottom z=-63.5",
                       source="spec TERRAIN_REQ 2 in caster (63.5 overall, 42 sq plate, Ø50 x 18 wheel)", material="steel"),
    "gt2_pulley_20t": dict(fn=gt2_pulley_20t, frame="axis Z, hub face z=0, length 16", source="GT2 20T 5 mm bore 6 mm belt", material="alu_raw"),
    "gt2_idler_20t": dict(fn=gt2_idler_20t, frame="axis Z, z 0..8.5", source="GT2 smooth idler Ø18 flange, 5 mm bore", material="alu_raw"),
    "flex_coupler_5x8": dict(fn=flex_coupler, frame="axis Z, z 0..25, 5 mm bore bottom, 8 mm bore top",
                             source="Ø19 x 25 helical coupler", material="alu_raw"),
    "bearing_608": dict(fn=bearing_608, frame="axis Z, centred", source="ISO 608-2RS 8 x 22 x 7", material="steel"),
    "kfl08": dict(fn=kfl08, frame="back face z=0, axis +Z, bolts on X at +-18.5", source="KFL08 catalogue (approx.)", material="zinc_cast"),
    "v_wheel_solid": dict(fn=v_wheel_solid, frame="axis Z, centred", source="OpenBuilds solid V-wheel Ø24.39 x 10.23 + 2x 625-2RS",
                          material="pom_black"),
}
for _n, _f in VENDOR_FILES.items():
    REGISTRY["vendor_" + _n] = dict(fn=functools.partial(_vendor_layers, _n), frame=f"as in cad/vendor/{_f}",
                                    source=f"cad/vendor/{_f} (pre-existing vendor STEP, XCAF colours kept)", material="xcaf")


def list_parts():
    return sorted(REGISTRY)


def info(name):
    r = REGISTRY[name]
    return dict(frame=r["frame"], source=r["source"], material=r["material"])


_LCACHE = {}


def load_layers(name, **kw):
    k = (name, tuple(sorted(kw.items())))
    if k not in _LCACHE:
        _LCACHE[k] = REGISTRY[name]["fn"](**kw)
    return _LCACHE[k]


def load_part(name, **kw):
    """-> (cq.Workplane holding ONE compound of all layers, dominant material tag)."""
    Ls = load_layers(name, **kw)
    vals = []
    for _, w, _m in Ls:
        vals += [v for v in w.vals() if isinstance(v, cq.Shape)]
    return cq.Workplane("XY").add(cq.Compound.makeCompound(vals)), REGISTRY[name]["material"]


def load_assembly(name, **kw):
    import render_real as R
    a = cq.Assembly(name=name)
    for ln, w, m in load_layers(name, **kw):
        mat = R._mat(m)
        a.add(w, name=ln, color=cq.Color(*mat.color))
    return a


def _place_shape(sh, rot, pos):
    for axis, deg in rot:
        sh = sh.rotate(cq.Vector(0, 0, 0), cq.Vector(*axis), deg)
    return sh.translate(cq.Vector(*pos))


def render_items(name, rot=(), pos=(0, 0, 0), prefix=None, post=None, **kw):
    """Placed multi-material RenderItems. rot = [(axis, deg), ...] about the origin, then translate pos (= common.placed).
    `post` (optional) = callable(cq.Shape) -> cq.Shape applied after rot/pos (for chained frames)."""
    import render_real as R
    out = []
    for ln, w, m in load_layers(name, **kw):
        vals = [v for v in w.vals() if isinstance(v, cq.Shape)]
        sh = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
        sh = _place_shape(sh, rot, pos)
        if post is not None:
            sh = post(sh)
        out.append(R.RenderItem(f"{prefix or name}/{ln}", sh, m))
    return out


# ------------------------------------------------------------------ swap placeholders in the integrated robot (render only)
def _swaps(pose):
    import base, mast, head
    z0 = base.TRAY_Z0 + base.TRAY_T
    S = {}
    S["base/esp32_devkitc_v4"] = lambda: render_items("esp32_devkitc", [((0, 0, 1), 90)], (base.ESP_C[0], base.ESP_C[1], base.ESP_Z),
                                                      "base/esp32_devkitc_v4")
    S["base/tmc2209_stepsticks_x2"] = lambda: sum([render_items("tmc2209_stepstick", (), (base.TMC_X, ty, base.ESP_Z), f"base/tmc2209_{i}")
                                                   for i, ty in enumerate(base.TMC_YS)], [])
    for i, (ox, oy) in enumerate(base.DRV_O):
        S[f"base/drv8871_{i}"] = (lambda ox=ox, oy=oy, i=i: render_items("vendor_drv8871", (), (ox, oy, z0 + 5.0), f"base/drv8871_{i}"))
    S["base/bno085"] = lambda: render_items("vendor_bno085", (), (base.BNO_C[0] - 12.7, base.BNO_C[1] - 11.43, z0 + 5.0), "base/bno085")
    S["base/rplidar_c1"] = lambda: render_items("rplidar_c1", (), (base.LIDAR_XY[0], base.LIDAR_XY[1], base.LIDAR_MOUNT_Z), "base/rplidar_c1")
    S["base/relay_iso_mini_40A"] = lambda: render_items("relay_iso_mini", (), (base.RELAY_C[0], base.RELAY_C[1], z0 + 20.0), "base/relay")
    S["base/relay_socket"] = lambda: render_items("relay_socket", (), (base.RELAY_C[0], base.RELAY_C[1], z0), "base/relay_socket", wire_len=12.0)
    for nm, f in (("fuse_holder_main", base.FUSE_MAIN), ("fuse_holder_acc", base.FUSE_ACC)):
        def _fz(f=f, nm=nm):
            cx, cy = (f[0] + f[1]) / 2, (f[2] + f[3]) / 2
            rot = [((0, 0, 1), 90)] if (f[3] - f[2]) > (f[1] - f[0]) else []
            return render_items("atc_fuse_holder", rot, (cx, cy, z0), f"base/{nm}", wire_len=6.0, fuse_amps=15 if "main" in nm else 5)
        S[f"base/{nm}"] = _fz
    S["mast/estop_mast"] = lambda: render_items("estop_22mm", [((1, 0, 0), 90)], (mast.ESTOP["x"], -191.0, mast.ESTOP["z"]), "mast/estop_mast")
    S["head/pan_servo_SER0044"] = lambda: render_items("servo_dss_m15s", (), (head.AX, head.AY, head.Z0 + head.SV_BASE_Z), "head/pan_servo",
                                                      lead_len=12.0)
    pan = head.pan_of(pose)

    def _cam_post(sh):
        sh = sh.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -head.TILT_FIXED_DEG).translate(cq.Vector(*head.CAM_C))
        sh = sh.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), pan)
        return sh.translate(cq.Vector(head.AX, head.AY, head.Z0))
    S["head/webcam_C270_PLACEHOLDER"] = lambda: render_items("logitech_c270", [((1, 0, 0), 90)], (0, 0, 0), "head/webcam_c270",
                                                            post=_cam_post, cable_len=10.0)
    return S


def swap_in_detailed(items, pose=None):
    """Replace known placeholder parts in a list of render_real.RenderItem (names 'subsystem/part') by the detailed models.
    Render-only: geometry checks keep using the subsystem envelopes. Unknown names pass through unchanged."""
    import spec
    S = _swaps(pose or spec.DEFAULT_POSE)
    out = []
    for it in items:
        f = S.get(it.name)
        if f is None:
            out.append(it)
            continue
        try:
            out += f()
        except Exception as e:                                   # keep the placeholder if a swap fails
            print(f"[parts_lib] swap {it.name} failed: {e}")
            out.append(it)
    return out


# ------------------------------------------------------------------ gallery
def render_gallery(out_png, names=None, tile=(520, 420), cols=5):
    import render_real as R
    import subprocess, tempfile
    names = names or [n for n in list_parts() if not n.startswith("vendor_")] + ["vendor_drv8871", "vendor_bno085", "vendor_nema17", "vendor_hub_6mm_m3"]
    tmp = tempfile.mkdtemp(prefix="gallery_", dir=os.path.dirname(out_png))
    files = []
    for k, n in enumerate(names):
        p = os.path.join(tmp, f"{k:02d}.png")
        R.render_assembly(render_items(n), p, view="hero", size=tile, ss=2, zoom=0.95)
        files.append(p)
        print("gallery", n, flush=True)
    while len(files) % cols:
        files.append(files[-1])
    rows = len(files) // cols
    lab = os.path.join(tmp, "labels.txt")
    inputs = sum([["-i", f] for f in files], [])
    fc = f"xstack=inputs={len(files)}:layout=" + "|".join(f"{(i % cols) * tile[0]}_{(i // cols) * tile[1]}" for i in range(len(files)))
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y"] + inputs + ["-filter_complex", fc, out_png], check=True)
    with open(os.path.splitext(out_png)[0] + "_index.txt", "w") as fh:
        for k, n in enumerate(names):
            fh.write(f"row {k // cols + 1} col {k % cols + 1}: {n}  ({REGISTRY[n]['source']})\n")
    return out_png


if __name__ == "__main__":
    for n in list_parts():
        try:
            w, m = load_part(n)
            bb = w.val().BoundingBox()
            print(f"{n:22s} {m:14s} x {bb.xmin:7.1f}..{bb.xmax:7.1f}  y {bb.ymin:7.1f}..{bb.ymax:7.1f}  z {bb.zmin:7.1f}..{bb.zmax:7.1f}")
        except Exception as e:
            print(f"{n:22s} FAILED {e}")

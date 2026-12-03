"""CadQuery concept geometry for the bimanual two-rail lift (simplified, real dimensions). Exports per pose:
  cad/out/bimanual/mesh/<pose>/<part>.stl   (world frame, mm)   + parts.json (material class per part)
  cad/out/bimanual/bimanual_<pose>.step     (concept frame + props, no SO-100)
  cad/out/bimanual/vtk/<pose>_{iso,front,right,top}.png  (quick VTK check renders incl. SO-100 meshes)
Reads poses.json (written by bim_poses.py). Run on gpu-4090 with the cadquery venv.
"""
import os, sys, json, math
import numpy as np
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "..", "src")))
import bim_model as M  # noqa: E402
from common import vslot  # noqa: E402

OUT = os.path.abspath(os.path.join(HERE, ".."))


def bx(x, y, z):
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0]).translate(((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2))


def cyl(r, z0, z1, x, y):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def cyl_axis(r, length, centre, axis):
    w = cq.Workplane("XY").circle(r).extrude(length).translate((0, 0, -length / 2))
    if axis == "x":
        w = w.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "y":
        w = w.rotate((0, 0, 0), (1, 0, 0), 90)
    return w.translate(centre)


def vwheel(centre, axis):
    core = cyl_axis(11.9, 5.0, (0, 0, 0), "z").union(cyl_axis(8.0, 10.2, (0, 0, 0), "z"))
    try:
        core = cq.Workplane("XY").circle(11.9).extrude(5.1).translate((0, 0, -5.1)).union(
            cq.Workplane("XY").circle(11.9).extrude(5.1)).edges("%CIRCLE").chamfer(2.5)
    except Exception:
        pass
    if axis == "x":
        core = core.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "y":
        core = core.rotate((0, 0, 0), (1, 0, 0), 90)
    return core.translate(centre)


def nema17(centre, shaft_dir):
    """42.3 sq x 40 body, 22 boss + 5 shaft along shaft_dir ('-z', '+z', '+y', '-y')."""
    b = cq.Workplane("XY").box(42.3, 42.3, 40).edges("|Z").chamfer(4)
    b = b.union(cq.Workplane("XY").circle(11).extrude(2).translate((0, 0, 20)))
    b = b.union(cq.Workplane("XY").circle(2.5).extrude(22).translate((0, 0, 22)))
    rot = {"+z": None, "-z": ((1, 0, 0), 180), "+y": ((1, 0, 0), -90), "-y": ((1, 0, 0), 90), "+x": ((0, 1, 0), 90), "-x": ((0, 1, 0), -90)}[shaft_dir]
    if rot:
        b = b.rotate((0, 0, 0), rot[0], rot[1])
    return b.translate(centre)


def vslot_y(profile, y0, y1, x, z):
    """Extrusion along Y (profile's 40 side along Z for 2040)."""
    L = y1 - y0
    p = vslot(profile, L).rotate((0, 0, 0), (1, 0, 0), -90)    # z->y
    return p.translate((x, y0, z))


def vslot_x(profile, x0, x1, y, z):
    L = x1 - x0
    p = vslot(profile, L).rotate((0, 0, 0), (0, 1, 0), 90)     # z->x
    if profile == "2040":
        p = p.rotate((0, 0, 0), (1, 0, 0), 90)
    return p.translate((x0, y, z))


# ------------------------------------------------------------------ concept parts
def frame_static():
    P = []
    for k, (y0, y1) in enumerate(M.MAST_Y):
        yc = (y0 + y1) / 2
        P.append(("mast_%d_2040x1000" % k, vslot("2040", M.MAST_Z[1] - M.MAST_Z[0]).translate((-185.0, yc, M.MAST_Z[0])), "alu"))
        # foot: 2 alu L-brackets onto the side-rail outer face + printed spacer
        P.append(("mast_%d_foot" % k, bx((-200, -175), (y0 - 8, y1 + 8), (70, 78)).union(bx((-177, -175), (y0 - 8, y1 + 8), (70, 112))), "steel_dark"))
        P.append(("mast_%d_gusset" % k, bx((-197, -193), (y0 - 30 if k == 0 else y1, y0 if k == 0 else y1 + 30), (70, 160)), "printed_dark"))
        # top block + motor (shaft down) + coupler + bearing block
        sx, sy = M.SCREW_XY[k]
        P.append(("lift_motor_%d_nema17" % k, nema17((sx, sy, (M.LIFT_MOTOR_Z[0] + M.LIFT_MOTOR_Z[1]) / 2), "-z"), "nema"))
        P.append(("lift_top_block_%d" % k, bx((-197, -160), (sy - 24, sy + 24), (1060, 1070)).union(bx((-197, -192), (sy - 24, sy + 24), (965, 1070)))
                  .union(bx((-197, -165), (sy - 18, sy + 18), (965, 978))), "printed"))
        P.append(("lift_coupler_%d" % k, cyl(9.5, 980, 1005, sx, sy), "steel"))
        P.append(("lift_screw_%d_TR8x8" % k, cyl(4.0, M.SCREW_Z[0], 980, sx, sy), "screw"))
    P.append(("top_crossbar_2020", vslot_y("2020", M.CROSSBAR["y"][0], M.CROSSBAR["y"][1], -185.0, 1080.0), "alu"))
    # fixed head (simplify C): printed riser + head shell tilted 40 deg down toward +X, C270 window
    yc = M.YC
    P.append(("head_riser", bx((-197, -173), (yc - 14, yc + 14), (1090, 1150)), "printed"))
    head = cq.Workplane("XY").box(44, 118, 40).edges("|X").fillet(12).edges("|Y").fillet(5)
    lens = cq.Workplane("YZ").circle(9).extrude(4).translate((22, 18, 2))
    led = cq.Workplane("YZ").circle(3).extrude(3).translate((22, -22, 2))
    head = head.rotate((0, 0, 0), (0, 1, 0), 40).translate((-168, yc, 1175))
    P.append(("head_shell", head, "printed"))
    P.append(("head_cam_lens", lens.rotate((0, 0, 0), (0, 1, 0), 40).translate((-168, yc, 1175)), "lens"))
    P.append(("head_cam_led", led.rotate((0, 0, 0), (0, 1, 0), 40).translate((-168, yc, 1175)), "lens"))
    return P


def bridge(z_s, xpA, xpB):
    P = []
    for k, (y0, y1) in enumerate(M.MAST_Y):
        yc = (y0 + y1) / 2
        pz = (z_s + M.PLATE_DZ[0], z_s + M.PLATE_DZ[1])
        P.append(("gantry_plate_%d" % k, bx(M.PLATE_X, (y0 - 32, y1 + 32), pz), "alu_raw"))
        for zz in (pz[0] + 18, pz[1] - 18):
            for yy in (y0 - 12, y1 + 12):
                P.append(("vwheel_%d_%d_%d" % (k, int(zz - z_s), int(yy)), vwheel((-185.0, yy, zz), "x"), "pom"))
        sx, sy = M.SCREW_XY[k]
        tab = bx((-197, -169), (sy - 15, sy + 15), (z_s - 40, z_s - 20))
        P.append(("nut_block_%d" % k, tab.cut(cyl(4.5, z_s - 41, z_s - 19, sx, sy)), "printed"))
        P.append(("lead_nut_%d" % k, cyl(11, z_s - 20, z_s - 16, sx, sy).union(cyl(5.1, z_s - 16, z_s + 2, sx, sy)).cut(cyl(4.1, z_s - 21, z_s + 3, sx, sy)), "brass"))
    P.append(("bridge_beam_2040", vslot_y("2040", M.BEAM_Y[0], M.BEAM_Y[1], -159.0, z_s - 20), "alu"))
    for k, ya in enumerate(M.SPINE_Y):
        P.append(("spine_%s_2020" % "AB"[k], vslot_x("2020", M.SPINE_X[0], M.SPINE_X[1], ya, z_s - 10), "alu"))
        P.append(("spine_%s_brackets" % "AB"[k], bx((-149, -129), (ya - 10, ya + 10), (z_s - 40, z_s - 20)).union(bx((-149, -145), (ya - 30, ya + 30), (z_s - 40, z_s))), "steel_dark"))
        P.append(("slider_%s_nema17" % "AB"[k], nema17((-128.0, ya, z_s - 41), "+y" if k == 0 else "-y"), "nema"))
        P.append(("slider_%s_belt" % "AB"[k], bx((-128, 190), (ya - 3, ya + 3), (z_s - 26, z_s - 20)), "belt"))
        P.append(("slider_%s_idler_cap" % "AB"[k], bx((185, 200), (ya - 12, ya + 12), (z_s - 34, z_s)), "printed"))
        xp = (xpA, xpB)[k]
        c0, c1 = xp + M.CARRIER_DX[0], xp + M.CARRIER_DX[1]
        car = bx((c0, c1), (ya - 22, ya + 22), (z_s - 30, z_s + M.BASE_ABOVE_SPINE - 8)).cut(bx((c0 - 1, c1 + 1), (ya - 11, ya + 11), (z_s - 31, z_s + 1)))
        P.append(("slider_%s_carrier" % "AB"[k], car.edges("|X").fillet(3), "printed"))
        deck = bx((c0, c1), (ya - 56, ya + 56), (z_s + M.BASE_ABOVE_SPINE - 8, z_s + M.BASE_ABOVE_SPINE)).edges("|Z").fillet(8)
        P.append(("slider_%s_deck" % "AB"[k], deck, "printed"))
        for dx in (c0 + 14, c1 - 14):
            for dy in (ya - 16, ya + 16):
                P.append(("slider_%s_wheel_%d_%d" % ("AB"[k], int(dx - xp), int(dy - ya)), vwheel((dx, dy, z_s - 24), "z"), "pom"))
        # bin hanger rail on the spine's inner face
        sgn = 1 if k == 0 else -1
        P.append(("bin_hanger_%s" % "AB"[k], bx((M.BIN["x"][0], M.BIN["x"][1]), tuple(sorted((ya + sgn * 10, ya + sgn * 22))), (z_s - 20, z_s - 2)), "printed"))
    # owned bin (rim = spine top)
    bxr, byr = M.BIN["x"], M.BIN["y"]
    b = cq.Workplane("XY").box(bxr[1] - bxr[0], byr[1] - byr[0], M.BIN["h"]).edges("|Z").fillet(12).faces(">Z").shell(-M.BIN["wall"])
    b = b.translate(((bxr[0] + bxr[1]) / 2, (byr[0] + byr[1]) / 2, z_s - M.BIN["h"] / 2))
    lip = cq.Workplane("XY").box(bxr[1] - bxr[0] + 10, byr[1] - byr[0] + 10, 3).edges("|Z").fillet(15).cut(
        cq.Workplane("XY").box(bxr[1] - bxr[0] - 4, byr[1] - byr[0] - 4, 4).edges("|Z").fillet(10))
    b = b.union(lip.translate(((bxr[0] + bxr[1]) / 2, (byr[0] + byr[1]) / 2, z_s - 1.5)))
    P.append(("basket_owned_bin", b, "bin"))
    return P


def props(pose, extra):
    P = []
    if pose in ("floor_pick", "high_pick"):
        xf = M.SHELF_FACE_X
        for top in (40.0, 420.0, 800.0, 1160.0):
            P.append(("shelf_board_%d" % int(top), bx((xf, xf + 300), (-320, 320), (top - 18, top)).edges("|Z").fillet(2), "wood"))
        for px in (xf + 2, xf + 298 - 25):
            for py in (-320, 295):
                P.append(("shelf_post_%d_%d" % (int(px), py), bx((px, px + 25), (py, py + 25), (0, 1178)), "rack"))
    if pose == "table_place":
        P.append(("table_top", bx((M.SHELF_FACE_X, M.SHELF_FACE_X + 700), (-450, 450), (735, 760)), "wood"))
    for i, it in enumerate(extra.get("items", [])):
        (x, y, z), (l, w, h), col = it["c"], it["size"], it.get("mat", "item_%d" % (i % 4))
        P.append(("item_%d" % i, bx((x - l / 2, x + l / 2), (y - w / 2, y + w / 2), (z - h / 2, z + h / 2)).edges().fillet(min(l, w, h) * 0.06), col))
    return P


def export(pose, parts, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    meta = []
    for name, wp, mat in parts:
        f = os.path.join(out_dir, name + ".stl")
        cq.exporters.export(wp, f, tolerance=0.08, angularTolerance=0.15)
        bb = wp.val().BoundingBox()
        meta.append(dict(name=name, file=name + ".stl", mat=mat, bbox=[[round(bb.xmin, 1), round(bb.ymin, 1), round(bb.zmin, 1)], [round(bb.xmax, 1), round(bb.ymax, 1), round(bb.zmax, 1)]]))
    json.dump(meta, open(os.path.join(out_dir, "parts.json"), "w"), indent=1)
    return meta


def main():
    poses = json.load(open(os.path.join(OUT, "poses.json")))
    static = frame_static()
    for pname, p in poses["poses"].items():
        parts = static + bridge(p["z_s"], p["arms"][0]["x_p"], p["arms"][1]["x_p"]) + props(pname, p)
        export(pname, parts, os.path.join(OUT, "mesh", pname))
        if pname == "stow_drive":
            assy = cq.Assembly(name="bimanual_concept_%s" % pname)
            for n, wp, mat in parts:
                assy.add(wp, name=n)
            assy.save(os.path.join(OUT, "bimanual_%s.step" % pname))
        print("POSE", pname, len(parts), "parts")


if __name__ == "__main__":
    main()

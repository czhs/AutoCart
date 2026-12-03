"""SKETCH (proposal only, not part of the build): fixed camera head = ONE printed part (head_mount_fixed).

Option C of cad/out/simplify/camera_head.md. Re-uses head.py rev3.5 geometry read-only so the C270 optical centre, tilt and
saddle are IDENTICAL to rev3.5 at pan 0 (the view study, the geometry.md s10 line-of-sight results and the URDF extrinsic
carry over 1:1). What goes: servo, horn, drum/skirt/pads, yaw stop (3 bolts, 3 TPU sleeves, 2 lugs), rim, USB twist loop,
XH-4, J6. What stays: 8.2 mm pad over 2 pressed 8x5x8 alu sleeves + 2x M5x20 into the mast top bores, keyed portrait saddle.

Run:  python3 cad/out/simplify/camera_head_sketch.py   -> prints mass / print time / bbox and renders PNGs next to this file.
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "src"))
import cadquery as cq
import head as H                      # read-only import (head.py has a __main__ guard)
import spec
from common import render, check_printable, vslot, C_PRINTED, C_BOUGHT

lip = H.PAD["lip"]
D2, W2, L2, c = H.CAM["D"] / 2, H.CAM["W"] / 2, H.CAM["L"] / 2, H.SAD["c"]
fb = H._cam_pt(H.SAD_N, 0, H.SAD_U0)          # front-bottom saddle edge (pan frame, pan 0)
bb = H._cam_pt(-H.SAD_N, 0, H.SAD_U0)         # back-bottom saddle edge
y0, y1 = H.CAM_Y - H.SAD_Y, H.CAM_Y + H.SAD_Y  # saddle band in y (clear of the mast bolts at y -25)


def make_fixed_mount():
    # pad over the mast (same socket, lip, sleeves as the rev3.5 cradle) extended +Y under the saddle
    pad = H._box(H.PAD["x"][0], H.PAD["x"][1], H.PAD["y"][0], y1, -lip, H.PAD["t"])
    # pedestal: a solid prism from the pad up to the tilted saddle underside (same web profile as make_bracket, but grounded)
    z0 = H.PAD["t"] - 0.5
    ped = H._xzprism([(bb[0], z0), (fb[0], z0), (fb[0], fb[2]), (bb[0], bb[2])], y0, y1)
    # hollow it: a 4 mm-wall tube (open at the bottom into the pad top, closed under the saddle) - prints without supports
    # because the saddle back plate bridges the 40 deg slope
    W = 4.0
    core = H._xzprism([(bb[0] + W, z0 - 0.1), (fb[0] - W, z0 - 0.1), (fb[0] - W, fb[2] - W), (bb[0] + W, bb[2] - W)], y0 + W, y1 - W)
    ped = ped.cut(core)
    saddle = H._cam_to_pan(H._saddle_cam())
    m = pad.union(ped).union(saddle)
    m = m.cut(H._cam_to_pan(H._box(-D2 - c, D2 + c, -W2 - c, W2 + c, -L2 - c, L2 + 30)))   # camera pocket stays clear
    # USB P-clip ear on the -X end of the pad (the lead drops straight into the mast +Y channel; no loop, nothing moves)
    m = m.union(H._box(H.PAD["x"][0] - 8.0, H.PAD["x"][0] + 0.01, -6.0, 6.0, -lip, 5.0))
    m = m.cut(H._cyl(spec.M3_CLEAR / 2, -5, 10, (H.PAD["x"][0] - 4.0, 0.0)))
    # mast socket (2 mm lip on the mast faces) + 2 press bores for the alu sleeves (M5 heads reachable from straight above)
    m = m.cut(H._box(H.MAST_SOCKET["x"][0], H.MAST_SOCKET["x"][1], H.MAST_SOCKET["y"][0], H.MAST_SOCKET["y"][1], -lip - 1, 0.0))
    for (bx, by) in H.BORES:
        m = m.cut(H._cyl(H.SLEEVE["bore"] / 2, -lip - 1, H.PAD["t"] + 1, (bx, by)))
    return m


def to_global(wp):
    return wp.translate((H.AX, H.AY, H.Z0))


if __name__ == "__main__":
    mount = make_fixed_mount()
    vol = mount.val().Volume()
    mass_g = vol * H.PETG * H.FILL
    hours = 0.3 + mass_g / 10.0
    cam = H._cam_to_pan(H.camera_local())
    # bolt head access: nothing of the part above the 2 M5 heads (vertical hex key)
    key = None
    for (bx, by) in H.BORES:
        k = H._cyl(3.0, H.PAD["t"] + 0.5, 250.0, (bx, by))
        clash = mount.intersect(k).val().Volume() if mount.intersect(k).vals() else 0.0
        key = max(key or 0.0, clash)
    clash_cam = mount.intersect(cam).val().Volume() if mount.intersect(cam).vals() else 0.0
    bbx = mount.val().BoundingBox()
    res = dict(part="head_mount_fixed (PETG, 4 walls, 30 % gyroid)", volume_mm3=round(vol), mass_g_est=round(mass_g, 1),
               print_h_est=round(hours, 1), bbox_local=[round(v, 1) for v in (bbx.xmin, bbx.xmax, bbx.ymin, bbx.ymax, bbx.zmin, bbx.zmax)],
               hex_key_path_clash_mm3=round(key, 2), camera_clash_mm3=round(clash_cam, 2),
               printable=check_printable("head_mount_fixed", mount),
               optical_centre_unchanged="rev3.5 CAM_C / TILT_FIXED_DEG reused: %s, tilt %.0f" % (tuple(round(v, 1) for v in H.CAM_C), H.TILT_FIXED_DEG),
               head_mass_kg_est=round((mass_g + 70 + 2 * 6 + 2 * 0.7 + 4 + 10) / 1000.0, 3))
    print(json.dumps(res, indent=1))
    json.dump(res, open(os.path.join(HERE, "camera_head_sketch.json"), "w"), indent=1)
    a = cq.Assembly(name="fixed_head")
    a.add(to_global(mount), name="head_mount_fixed", color=cq.Color(*C_PRINTED) if isinstance(C_PRINTED, tuple) else C_PRINTED)
    a.add(to_global(cam), name="C270", color=cq.Color(0.15, 0.15, 0.15))
    a.add(vslot("2040", 80.0).rotate((0, 0, 0), (0, 0, 1), 90).translate((H.MAST_AX, H.MAST_AY, H.Z0 - 80.0)), name="mast_top",
          color=cq.Color(0.85, 0.85, 0.87))
    for (bx, by) in H.BORES:
        a.add(to_global(H._m5_bolt((bx, by))), name="m5_%d" % bx, color=cq.Color(0.2, 0.2, 0.2))
    print(render(a, os.path.join(HERE, "camera_head_fixed"), views=("iso", "right", "top")))

"""AutoCart - build jigs and test coupons (2026-11-23, mech build review, SO-100 only).

Small printed helpers that take guesswork out of the hard mechanical steps. None of them is part of the robot and none
changes any robot geometry: each one is cut from (or positioned by) the same numbers as the real part, so it stays
correct when the CAD changes.  Run:  python3 cad/src/jigs.py   ->  cad/out/stl/jigs__*.stl + cad/out/jigs_report.json

  mast_wheel_coupon        20 mm slice of the REAL carriage_adapter through the lower wheel pair (both wheel stations,
                           full width across the mast).  Fit one concentric + one eccentric wheel with the real hardware and
                           slide it onto the mast: proves the 5.7 mm wheel offset, sleeve height and eccentric range before
                           the 7 h carriage print.  ~20 min.
  stage_strip_template_top / _bottom
                           Clamp-on drill template for the two 3 x 25 x 140 aluminium axle strips of the stage carrier.
                           Lies over the strip (lips on both long edges + an end stop at the REAR end); 3.0 mm guide holes
                           at the exact axle pitch (120 mm) for a centre punch / 3 mm pilot, then open up to 5.5 / 7.2 on
                           the drill press.  ~20 min each.  The top-strip 42 x 16 notch is NOT needed with the SO-100
                           (it was the elbow ribbon bridge; checked: no SO-100 part enters that space) - do not cut it.
  so100_deck_coupon        Top 3 mm of the so100_deck over the SO-100 base footprint: the 4 base-bolt holes exactly as in
                           the deck.  Bolt the real arm base to it before the 11.5 h deck print.  ~20 min.
"""
import json, os, sys
sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq
import spec
from common import STL_DIR, OUT

NAME = "jigs"


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def cyl_z(x, y, z0, z1, d):
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1)))


def to_bed(wp, rot=()):
    for ax, ang in rot:
        wp = wp.rotate((0, 0, 0), ax, ang)
    b = wp.val().BoundingBox()
    return wp.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


def engrave(wp, text, x, y, z_top, size=5.0, depth=0.6, mirror=False):
    """Engrave text into the face at z_top (reads correctly looking down -Z). Skipped silently if no font is available."""
    try:
        t = cq.Workplane("XY").workplane(offset=z_top - depth).center(x, y).text(text, size, depth + 0.2, kind="bold",
                                                                                     halign="center", valign="center")
        if mirror:
            t = t.mirror("YZ", (x, y, 0))
        return wp.cut(t)
    except Exception:
        return wp


# ------------------------------------------------------------------ 1. mast wheel-offset coupon
def mast_wheel_coupon():
    import mast
    z = spec.DEFAULT_POSE["z_arm"]
    car = mast.carriage_adapter(z)
    dz0, dz1 = -mast.CB_DZ, -mast.CB_DZ + 20.0                  # body bottom .. +20: the dz -80 wheel pair (c'bores +-7.8)
    s = car.intersect(box(-400, 400, -400, 400, z + dz0, z + dz1))
    return to_bed(s, mast.PRINT_ROT["carriage_adapter"]), dict(
        source="mast.carriage_adapter sliced z_arm %+.0f..%+.0f (lower wheel pair at dz %.0f)" % (dz0, dz1, mast.WH_DZS[0]),
        print="same orientation as the carriage (arm face on the bed), same walls / infill, PETG",
        use="press the 6 mm Al sleeve into the concentric bore, fit both wheels with the real M5x30 / fenders / eccentric "
            "spacer / nylocs at the real torques, slide onto the mast end. PASS: the concentric wheel sits in its V with the "
            "sleeve ~0.1 mm proud of the PETG floor (fingernail), and the eccentric reaches 'cannot spin by finger, rolls "
            "without binding' near the middle of its travel. FAIL: change mast.WH_FACE_OFF (or the eccentric seat) and re-run "
            "mast.py + jigs.py - never shim.")


# ------------------------------------------------------------------ 2. stage axle-strip drill templates
TPL_T, LIP_T, CLR = 3.0, 2.5, 0.2          # plate thickness, lip wall, clearance per side round the 25 x 3 strip
GUIDE_D = 3.0                              # guide hole for a centre punch / 3 mm pilot drill


def strip_holes(row):
    """(u from the strip's REAR (-X) end, v from its LOWER edge, finished diameter, kind) - straight from arm.py."""
    import arm as A
    z0, z1 = A.STRIP_Z[row]
    out = []
    for n, (ax, az, kind) in A.WHEELS.items():
        if (row == "top") == (az > A.ZS):
            out.append((ax - A.STRIP_X[0], az - z0, 5.5 if kind == "concentric" else A.ECC_HOLE, kind))
    return sorted(out), A.STRIP_X[1] - A.STRIP_X[0], A.STRIP_W     # real flat is 25 wide (the top strip is drawn 24.5 tall)


def strip_template(row):
    holes, L, W = strip_holes(row)
    # use orientation: strip lies at z 0..3 (u along X, v along Y); template plate on top z 3..6, lips down round it
    w_in = W + 2 * CLR
    t = box(-LIP_T, L, -CLR - LIP_T, W + CLR + LIP_T, 3.0, 3.0 + TPL_T)                   # plate
    t = t.union(box(-LIP_T, L, -CLR - LIP_T, -CLR, 0.0, 3.0))                              # lower-edge lip
    t = t.union(box(-LIP_T, L, W + CLR, W + CLR + LIP_T, 0.0, 3.0))                        # upper-edge lip
    t = t.union(box(-LIP_T, -CLR, -CLR - LIP_T, W + CLR + LIP_T, 0.0, 3.0))                # rear-end stop
    for u, v, d, kind in holes:
        t = t.cut(cyl_z(u, v, -1, 10, GUIDE_D))
        t = engrave(t, "%.1f" % d, u + (14 if u < L / 2 else -14), v, 3.0 + TPL_T, size=5.0)
    t = engrave(t, "%s  REAR END" % ("TOP" if row == "top" else "BOT"), L / 2, W / 2 + 4.5, 3.0 + TPL_T, size=4.5)
    t = engrave(t, "LOWER EDGE", L / 2, 3.5, 3.0 + TPL_T, size=4.0)
    info = dict(holes=[dict(from_rear_end_mm=round(u, 2), from_lower_edge_mm=round(v, 2), finished_d=d, kind=k) for u, v, d, k in holes],
                pitch_mm=round(holes[-1][0] - holes[0][0], 2), strip="3 x %.0f x %.0f aluminium flat" % (W, L),
                print="plate (lettered face) on the bed, lips up; PETG, 3 walls, 30 %; ~20 min",
                use="push the strip into the template: rear end against the stop, LOWER EDGE lip on the strip edge that faces "
                    "down on the carrier. Clamp both to the drill-press table, centre-punch (or 3 mm pilot) through both guide "
                    "holes, remove the template, drill 5.5 and 7.2 (step up 3 -> 5 -> 5.5 / 7.2), deburr. No notch.")
    # print: rotate 180 about X so the plate's top (lettered) face is on the bed
    return to_bed(t, [((1, 0, 0), 180)]), info


# ------------------------------------------------------------------ 3. SO-100 deck hole coupon
def so100_deck_coupon():
    import arm_so100 as S
    d = S.p_deck()
    xs = [p[0] for p in S.SO_HOLES]; ys = [p[1] for p in S.SO_HOLES]
    m = 10.0
    z1 = S.PL_Z[1]
    c = d.intersect(box(min(xs) - m, max(xs) + m, min(ys) - m, max(ys) + m, z1 - 3.0, z1))
    c = engrave(c, "DECK TOP", (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, z1, size=6.0)
    return to_bed(c, [((1, 0, 0), 180)]), dict(
        source="arm_so100.p_deck top 3 mm (z %.1f..%.1f) cropped to the 4 SO-100 base holes + 10 mm" % (z1 - 3.0, z1),
        base_bolt=S.BASE_BOLT, hole_d=S.BB["hole_d"],
        print="top face on the bed (as the deck); PETG; ~20 min",
        use="day-0 MEAS step 8: set the real SO-100 base on it and drop the 4 base bolts through. All 4 drop in freely = "
            "print the deck. Any hole off = fix SO_HOLES / spec.SO100_BASE_BOLT, re-run arm_so100.py + jigs.py, re-print "
            "the coupon (never the 11.5 h deck first).")


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    rep = dict(name=NAME, date="2026-11-23", parts={})
    jobs = [("mast_wheel_coupon", mast_wheel_coupon),
            ("stage_strip_template_top", lambda: strip_template("top")),
            ("stage_strip_template_bottom", lambda: strip_template("bottom")),
            ("so100_deck_coupon", so100_deck_coupon)]
    for name, fn in jobs:
        wp, info = fn()
        bb = wp.val().BoundingBox()
        info.update(valid=wp.val().isValid(), bbox_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                    volume_cm3=round(wp.val().Volume() / 1000.0, 2), stl="cad/out/stl/%s__%s.stl" % (NAME, name))
        cq.exporters.export(wp, os.path.join(STL_DIR, "%s__%s.stl" % (NAME, name)), tolerance=0.05, angularTolerance=0.2)
        rep["parts"][name] = info
        print("%-30s valid=%s bbox=%s vol=%.1f cm3" % (name, info["valid"], info["bbox_mm"], info["volume_cm3"]))
    with open(os.path.join(OUT, "jigs_report.json"), "w") as f:
        json.dump(rep, f, indent=1)


if __name__ == "__main__":
    main()

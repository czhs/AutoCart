"""Quick sketch + checks for cad/out/simplify/bottom_frame.md, option B ("one cross rail, no drawer").

READ-ONLY use of cad/src/base.py (nothing in cad/src is edited). Builds the rev H2 base, removes the spine
(members A/B, 2040 cross-member, mast stub, their 10 brackets, root plates, tray support bracket), the drawer
(sled + stop tab) and the cradle, then adds:
  * R      : one 2020 x 310 cross rail at y -120..-100, z 90..110 (exactly the old mast-stub top face, full width)
  * 4 cast brackets at the R ends (same pattern as the old stub's 2 at the left rail, mirrored on the right)
  * cradle : sketch of the rev H2 cradle with its ears moved onto a SADDLE on R (walls hug both R faces, 4 M5 up
             into R's bottom slot) + a stud post on the left wall for tray stud S3'
  * shelf  : the drawer sled stripped to a FIXED bin shelf (same plate z 110..114, same 3 ribs) + a 3 mm locating rim
Checks: interferences of the new parts, battery slide-out sweep under R, mast-cheek footprint on R, mass / CG delta.

v2 (2026-11-23, unload capability): the fixed bin shelf is REPLACED by a RAISED OPEN TRAY (env TRAY_FLOOR, default 210;
fence 40 mm) on two identical printed trestles (I-beams along Y at x 100 and x 165, 2 M5 feet each into rail top slots),
because the SO-100 cannot reach below TCP z ~225 at z_arm 300 (bottom_frame_reach.py). Stud S4' moved to (0, -110) (J3 clash).
Also reports the lidar arc blocked by the trestles (tray floor underside is above the 185 mm scan plane).

Run (from cad/):  python3 out/simplify/bottom_frame_sketch.py        -> bottom_frame_sketch.json + PNGs
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(CAD, "src"))
import cadquery as cq
import base as B
from common import vslot, placed, render, interferences, C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK

box = B.box
RHO_PETG = 1.27e-6

# ---------------------------------------------------------------- what option B removes / replaces
SPINE = {"member_A_2020x190_offcut", "member_B_2020x190_offcut", "member_X_2040x204_offcut", "mast_stub_2020x53_offcut",
         "member_root_plate_A", "member_root_plate_B", "tray_support_bracket"}
SPINE_BRACKETS = {f"corner_bracket_{i}" for i in range(6, 16)}          # brackets(): 0..5 = rectangle, 6..15 = spine + stub
DRAWER = {"drawer_sled", "drawer_stop_tab"}
CRADLE = {"battery_cradle"}
STUDS_MOVED = {"tray_stud_S3", "tray_nut_S3", "tray_stud_S4", "tray_nut_S4"}
REMOVED = SPINE | SPINE_BRACKETS | DRAWER | CRADLE | STUDS_MOVED | {"storage_bin"} | {f"basket_divider_{i}" for i in range(1, 4)}

R_Y = (-120.0, -100.0)                                                   # = old STUB y (mast cheek + mast inner strip sit on it)
R_Z = (90.0, 110.0)


def cross_rail():
    return placed(vslot("2020", 310.0), [((0, 1, 0), 90)], (-155.0, sum(R_Y) / 2, sum(R_Z) / 2))


def r_brackets():
    out = []
    for sx in (1, -1):                                                   # at each side-rail inner face (x = +-155)
        out.append(B.bracket_h(sx * 155.0, R_Y[1], -sx, 1))              # +Y face of R
        out.append(B.bracket_h(sx * 155.0, R_Y[0], -sx, -1))             # -Y face of R
    return out


def cradle_saddle():
    """Sketch: rev H2 cradle body (floor ring, side walls, front stop wall, rear runners) with the A/B ears replaced by a
    saddle on R. Walls x +-(77..80); saddle blocks x +-(80..104) wrap R (5 mm walls on both R faces, z 82..102) with 2 M5
    each up into R's bottom slot (x +-85, +-99). Stud post for tray S3' on the left wall top at (-78.5, -35)."""
    cx, cy, cz = B.BATT_C
    L, W, H = B.BATT_DIM
    y0, y1, z0 = cy - W / 2, cy + W / 2, cz - H / 2
    fz, pl = B.CRADLE_FLOOR_Z, B.BATT_PLAY
    xi, xo = L / 2 + pl, L / 2 + pl + 3.0
    yfi = y1 + B.BATT_STRAP_T + 1.0
    yfo = yfi + 5.0
    yr = R_Y[0] - 5.0                                                   # walls run back to the saddle's rear wall
    cr = box(-xo, xo, y0 - 2.0, yfo, fz, z0).cut(box(-60, 60, y0 + 10, y1 - 10, fz - 1, z0 + 1))
    for s in (1, -1):
        cr = cr.union(box(min(s * xi, s * xo), max(s * xi, s * xo), yr, yfo, fz, 88.0))      # side walls to z 88
        # saddle: block under R (z 82..90) + walls on both R faces (z 90..102), outboard of the battery path
        xa, xb = sorted((s * xi, s * 104.0))
        cr = cr.union(box(xa, xb, R_Y[0] - 5.0, R_Y[1] + 5.0, 82.0, 90.0))
        for yw0, yw1 in ((R_Y[0] - 5.0, R_Y[0] - 0.2), (R_Y[1] + 0.2, R_Y[1] + 5.0)):
            cr = cr.union(box(max(xa, -104) if s < 0 else 80.0, xb if s > 0 else -80.0, yw0, yw1, 90.0, 102.0))
        for x in (s * 85.0, s * 99.0):
            cr = B.m5_button_from_below(cr, x, sum(R_Y) / 2, 82.0, 90.0)
    cr = cr.union(box(-xi, xi, yfi, yfo, fz, z0 + 37.0))                                  # front stop wall
    for s in (1, -1):                                                                     # rear runners (as rev H2)
        cr = cr.union(box(min(s * 60.0, s * xi), max(s * 60.0, s * xi), B.RUNNER_Y_END, y0 - 2.0 + 0.01, fz, z0))
        cr = cr.union(box(min(s * xi, s * xo), max(s * xi, s * xo), B.RUNNER_Y_END, yr + 0.01, fz, z0 + B.RUNNER_UP_H))
    cr = cr.union(box(-xo, xo, B.RUNNER_Y_END, B.RUNNER_Y_END + 6.0, fz, z0))
    # tray stud post S3' on the left wall (captive nut pocket, no thread in plastic)
    post = box(-xo - 4.0, -xi + 4.0, -45.0, -25.0, 88.0, 110.0).cut(B.cylz(5.5, 87, 111, -78.5, -35.0)) \
        .cut(B.hexz(8.1, 96.0, 100.6, -78.5, -35.0))
    return cr.union(post)


def bin_shelf():
    """Drawer sled stripped: same plate (x 82..328, y -206..-30 -> -27 for the rim, z 110..114) and the same 3 ribs under
    the outboard part; no T-key, no detent ridges, no lips, no stop tab. 3 mm x 8 mm locating rim round the bin."""
    (x0, x1), (y0, y1), (z0, z1) = B.SLED["x"], (B.SLED["y"][0] + 3.0, B.SLED["y"][1] + 3.0), B.SLED["z"]
    s = box(x0, x1, y0, y1, z0, z1)
    for ry in B.SLED_RIBS_Y:
        s = s.union(box(B.SLED_RIB_X[0], B.SLED_RIB_X[1], ry - B.SLED_RIB_W / 2, ry + B.SLED_RIB_W / 2, B.SLED_RIB_Z0, z0))
    bx0, bx1 = B.BIN["x"]; by0, by1 = B.BIN["y"]
    rim = box(bx0 - 3.0, bx1 + 3.0, by0 - 3.0, by1 + 3.0, z1, z1 + 8.0).cut(box(bx0 - 0.5, bx1 + 0.5, by0 - 0.5, by1 + 0.5, z1 - 1, z1 + 9))
    s = s.union(rim)
    for x, y in ((165.0, -60.0), (165.0, -170.0), (100.0, -110.0), (100.0, -180.0)):   # 4 M5 into rail / R top slots
        s = s.cut(B.cylz(5.5, z0 - 1, z1 + 1, x, y)).cut(B.cylz(10.0, z1 - 3.0, z1 + 1, x, y))
    return s


TRAY_FLOOR = float(os.environ.get("TRAY_FLOOR", "210"))
TRAY_FENCE = 40.0
TRAY_IN = dict(x=(85.0, 325.0), y=(-200.0, -30.0))
TRESTLE_X = (100.0, 165.0)
TRESTLE_Y = (-196.0, -34.0)


def raised_tray():
    """Open tray: 3 mm floor (top = TRAY_FLOOR), 2.4 mm fence to TRAY_FLOOR + 40 on all 4 sides (the two long fences are the
    beams that carry the 160 mm outboard overhang), 2 locating ribs under the floor that sit between the trestle flanges."""
    (x0, x1), (y0, y1) = TRAY_IN["x"], TRAY_IN["y"]
    t, f = 2.4, TRAY_FLOOR
    tr = box(x0 - t, x1 + t, y0 - t, y1 + t, f - 3.0, f + TRAY_FENCE).cut(box(x0, x1, y0, y1, f, f + TRAY_FENCE + 1))
    for x in TRESTLE_X:                                                  # 4 M3 (2 per trestle) through the floor into nuts
        for y in (-180.0, -50.0):
            tr = tr.cut(B.cylz(3.4, f - 4, f + 1, x, y))
    return tr


def trestle(xc):
    """ONE STL used twice: printed I-beam along Y, foot z 110..118 (20 wide, 2 slotted M5 holes), web 6 mm, top flange
    z TRAY_FLOOR-11..TRAY_FLOOR-3 (20 wide) with 2 M3 captive-nut pockets. Lightening windows in the web."""
    y0, y1 = TRESTLE_Y
    ztop = TRAY_FLOOR - 3.0
    tb = box(xc - 10, xc + 10, y0, y1, 110.0, 118.0).union(box(xc - 3, xc + 3, y0, y1, 118.0, ztop - 8.0)) \
        .union(box(xc - 10, xc + 10, y0, y1, ztop - 8.0, ztop))
    for yc in (-150.0, -80.0):
        tb = tb.cut(box(xc - 4, xc + 4, yc - 25.0, yc + 25.0, 128.0, ztop - 18.0))
    return tb


def studs_new():
    out = []
    for tag, (x, y, z0) in {"S3p": (-78.5, -35.0, 100.6), "S4p": (0.0, -110.0, 104.5)}.items():
        out.append((f"tray_stud_{tag}", B.cylz(5.0, z0, z0 + 22.0, x, y)))
    return out


def main():
    import time; t0 = time.time(); log = lambda m: print(f"[{time.time()-t0:6.0f}s] {m}", flush=True)
    full = B._parts_full(); log("base built")
    keep = [(n, pv, w, src, m) for n, pv, w, src, m in full if n not in REMOVED]
    rem = [(n, pv, w, src, m) for n, pv, w, src, m in full if n in REMOVED]
    R = cross_rail()
    brs = r_brackets()
    cr = cradle_saddle()
    sh = raised_tray()
    trs = [trestle(x) for x in TRESTLE_X]
    new = [("cross_rail_R_2020x310", "bought", R), ("cradle_saddle_sketch", "printed", cr), ("raised_tray_sketch", "printed", sh)]
    new += [(f"trestle_{int(x)}", "printed", t) for x, t in zip(TRESTLE_X, trs)]
    new += [(f"R_bracket_{i}", "bought", b) for i, b in enumerate(brs)]
    new += [(n, "bought", w) for n, w in studs_new()]

    res = {}
    # 1) interferences: every new part vs every kept part (rails touch faces only -> volume ~0)
    VEND = {n for n, pv, _, _, _ in keep if pv == "vendor-model"}          # spline STEPs: bbox-only check (exact boolean too slow)
    named = [(n, w.val() if isinstance(w, cq.Workplane) else w) for n, pv, w, _, _ in keep if pv != "vendor-model"] + \
            [(n, w.val() if isinstance(w, cq.Workplane) else w) for n, _, w in new]
    newnames = {n for n, _, _ in new}
    hits = []
    for nn, nw in [(n, w) for n, w in named if n in newnames]:
        hits += [h for h in interferences([(nn, nw)] + [(n, w) for n, w in named if n != nn], min_vol=1.0) if nn in h[:2]]
    def _bb_overlap(a, b):
        A, Bb = a.BoundingBox(), b.BoundingBox()
        return not (A.xmax < Bb.xmin or Bb.xmax < A.xmin or A.ymax < Bb.ymin or Bb.ymax < A.ymin or A.zmax < Bb.zmin or Bb.zmax < A.zmin)
    res["bbox_overlaps_new_vs_vendor_models"] = [(nn, n) for nn, nw in [(n, w) for n, w in named if n in newnames]
                                                 for n, _, w, _, _ in keep if n in VEND and _bb_overlap(nw, w.val())]
    seen, uniq = set(), []
    for h in hits:
        k = frozenset(h[:2])
        if k not in seen:
            seen.add(k); uniq.append(h)
    res["interferences_new_parts_mm3"] = uniq; log("interferences done")

    # 2) battery slide-out sweep under R (20 mm steps, seated -> 340 mm out), vs R, R brackets, cradle saddle (excluding the
    #    floor/runner it rides on: only z > 88 parts of the cradle are checked)
    batt = [w for n, _, w, _, _ in full if n == "battery_EP1210"][0]
    upper = cr.intersect(box(-200, 200, -300, 100, 88.5, 120))
    obst = [("cross_rail_R", R), ("cradle_saddle_upper", upper)] + [(f"R_bracket_{i}", b) for i, b in enumerate(brs)] + \
           [(n, w) for n, _, w, _, _ in keep if n.startswith(("end_rail_B", "corner_caster_block", "caster_R", "side_rail"))]
    sweep = []
    for k in range(0, 18):
        b = batt.translate((0, -20.0 * k, 0))
        for on, ow in obst:
            try:
                v = b.intersect(ow).val().Volume()
            except Exception:
                v = 0.0
            if v > 1.0:
                sweep.append(dict(step_mm=20 * k, obstacle=on, vol_mm3=round(v, 1)))
    log("sweep done"); bb = batt.val().BoundingBox()
    res["battery_sweep"] = dict(hits=sweep, battery_top_z=round(bb.zmax, 2), R_bottom_z=R_Z[0],
                                headroom_under_R_mm=round(R_Z[0] - bb.zmax, 2), ok=not sweep)

    # 3) mast interface: the old stub top (x -155..-102, y -120..-100, z 110) is a subset of R's top face
    res["mast_interface"] = dict(stub_top=dict(x=(-155.0, -102.0), y=(-120.0, -100.0), z=110.0),
                                 R_top=dict(x=(-155.0, 155.0), y=R_Y, z=R_Z[1]),
                                 cheek_bolt_on_slot=abs(-110.0 - sum(R_Y) / 2) < 0.5,
                                 note="foot_cheek_px bolt (-129.5, -110) drops into R's top slot (slot runs along X at y -110): unchanged")

    # 4) mass / CG delta of the base (removed: report masses; added: CAD volume x density)
    def cg(w):
        c = (w.val() if isinstance(w, cq.Workplane) else w).Center()
        return (c.x, c.y, c.z)
    rem_m = sum(m for n, _, _, _, m in rem if m and n not in ("battery_cradle", "drawer_sled", "drawer_stop_tab", "member_root_plate_A",
                                                                "member_root_plate_B", "tray_support_bracket"))
    rep = json.load(open(os.path.join(CAD, "out", "base_report.json")))
    rep_mass = {p["name"].split("/", 1)[1]: p["mass_kg"] for p in rep["parts"]}
    items_rem = [(n, rep_mass.get(n, m or 0.0), cg(w)) for n, _, w, _, m in rem]
    items_add = [("cross_rail_R_2020x310", 0.31 * 0.5, cg(R))] + [(f"R_bracket_{i}", 0.010, cg(b)) for i, b in enumerate(brs)]
    # printed replacements: scale the report mass of the part they replace by CAD volume ratio
    vol = lambda w: (w.val() if isinstance(w, cq.Workplane) else w).Volume()
    old_cr = [w for n, _, w, _, _ in rem if n == "battery_cradle"][0]
    old_sl = [w for n, _, w, _, _ in rem if n == "drawer_sled"][0]
    items_add.append(("cradle_saddle_sketch", rep_mass["battery_cradle"] * vol(cr) / vol(old_cr), cg(cr)))
    items_add.append(("raised_tray_sketch", vol(sh) * RHO_PETG * 0.9, cg(sh)))
    items_add += [(f"trestle_{int(x)}", vol(t) * RHO_PETG * 0.6, cg(t)) for x, t in zip(TRESTLE_X, trs)]
    items_add += [(n, 0.003, cg(w)) for n, w in studs_new()] + [(n.replace("stud", "nut"), 0.003, cg(w)) for n, w in studs_new()]
    dm = sum(m for _, m, _ in items_add) - sum(m for _, m, _ in items_rem)
    dmy = sum(m * c[1] for _, m, c in items_add) - sum(m * c[1] for _, m, c in items_rem)
    dmz = sum(m * c[2] for _, m, c in items_add) - sum(m * c[2] for _, m, c in items_rem)
    dmx = sum(m * c[0] for _, m, c in items_add) - sum(m * c[0] for _, m, c in items_rem)
    res["mass_delta"] = dict(removed=[(n, round(m, 4), [round(v, 1) for v in c]) for n, m, c in items_rem],
                             added=[(n, round(m, 4), [round(v, 1) for v in c]) for n, m, c in items_add],
                             dm_kg=round(dm, 4), d_my_kgmm=round(dmy, 2), d_mx_kgmm=round(dmx, 2), d_mz_kgmm=round(dmz, 2))
    # robot-level tip scaling (rear edge = corner casters, y -170): F_tip ~ m * (cg_y - (-170))
    st = rep["stability_for_integrator"]["by_pose"]
    tip = {}
    for pose, d in st.items():
        m0, (x0, y0, z0) = d["mass_kg"], d["cg_mm"]
        m1 = m0 + dm
        y1 = (m0 * y0 + dmy) / m1
        r = (m1 * (y1 + 170.0)) / (m0 * (y0 + 170.0))
        tip[pose] = dict(mass_kg=(round(m0, 3), round(m1, 3)), cg_y=(round(y0, 2), round(y1, 2)),
                         rear_margin_mm=(round(y0 + 170.0, 1), round(y1 + 170.0, 1)), tip_force_ratio=round(r, 4),
                         tip_17p7N_becomes=round(17.7 * r, 2), tip_16p3N_becomes=round(16.3 * r, 2), mujoco_20p5N_becomes=round(20.5 * r, 2))
    res["tip_scaling_rear_edge"] = tip
    res["printable"] = {"cradle_saddle_bbox": [round(v, 1) for v in (cr.val().BoundingBox().xlen, cr.val().BoundingBox().ylen, cr.val().BoundingBox().zlen)],
                        "raised_tray_bbox": [round(v, 1) for v in (sh.val().BoundingBox().xlen, sh.val().BoundingBox().ylen, sh.val().BoundingBox().zlen)],
                        "trestle_bbox": [round(v, 1) for v in (trs[0].val().BoundingBox().xlen, trs[0].val().BoundingBox().ylen, trs[0].val().BoundingBox().zlen)],
                        "raised_tray_mass_kg": round(vol(sh) * RHO_PETG * 0.9, 3), "trestle_mass_kg_each": round(vol(trs[0]) * RHO_PETG * 0.6, 3),
                        "a1_bed": 256}
    # 4b) lidar: angular sectors blocked at the scan plane (z 185) by the trestles; the tray floor underside is at TRAY_FLOOR-3
    lx, ly = B.LIDAR_XY
    def _arc(x0, x1, y0, y1):
        a = [math.degrees(math.atan2(y - ly, x - lx)) for x in (x0, x1) for y in (y0, y1)]
        return (round(min(a), 1), round(max(a), 1))
    arcs = [_arc(x - 10, x + 10, *TRESTLE_Y) for x in TRESTLE_X]
    lo, hi = min(a[0] for a in arcs), max(a[1] for a in arcs)
    res["lidar"] = dict(tray_underside_z=TRAY_FLOOR - 3.0, scan_z=B.LIDAR_SCAN_Z, trestle_arcs_deg=arcs,
                        merged_trestle_arc_deg=(lo, hi), blocked_deg_trestles=round(hi - lo, 1),
                        old_bin_arc_deg=(-78.9, -39.1), mast_arc_deg=(-126.2, -106.4),
                        clear_deg_new=round(360.0 - (hi - lo) - (126.2 - 106.4), 1), clear_deg_old=300.4)
    with open(os.path.join(HERE, "bottom_frame_sketch.json"), "w") as f:
        json.dump(res, f, indent=1, default=str)

    # 5) renders (laptop hidden so the frame is visible)
    a = cq.Assembly()
    col = {"bought": C_BOUGHT, "owned": C_OWNED, "printed": C_PRINTED, "vendor-model": C_DARK}
    for n, pv, w, _, _ in keep:
        if n.startswith(("laptop_P1", "laptop_strap")):
            continue
        c = C_ALU if ("rail" in n or "bracket" in n and "motor" not in n) else col.get(pv, C_OWNED)
        a.add(w, name=n, color=c)
    hi = cq.Color(0.85, 0.15, 0.15)
    for n, pv, w in new:
        a.add(w, name=n, color=(hi if n.startswith(("cross_rail", "R_bracket")) else C_PRINTED))
    log("rendering"); render(a, os.path.join(HERE, "bottom_frame_B2"), views=("iso", "top", "rear_iso"))
    print(json.dumps({k: res[k] for k in ("interferences_new_parts_mm3", "battery_sweep", "mass_delta", "tip_scaling_rear_edge", "printable", "lidar")}, indent=1, default=str)[:6000])


if __name__ == "__main__":
    main()

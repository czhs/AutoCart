"""AutoCart BASE subsystem (rev H = rev G + close-out 2026-11-22): frame, FIT0185 drive, front 2" catch caster + two
rear CORNER casters, removable (slide-out) battery, ThinkPad P1 Gen 7 laptop on 4 corner clips, RPLIDAR C1 at 185 mm,
removable electronics tray unit and an owned bin on a pull-out drawer. All parts are placed in the GLOBAL frame of spec.py.

Rev H (team final feature set + sim_dynamics + elevator CR-E9) over rev G:
 * Rear centre caster, its saddle block and both anti-tip skids DELETED; two rear CORNER casters (4-pack: 3 used, 1 spare)
   at swivel axes (+-150, -190), contact (+-150, -170..-210) exactly as simulated (dynamics rev2, elevator rev B), on one
   PETG corner block per side (L = mirror STL) that wraps the rail corner from below; rear under-rail brackets deleted.
 * Battery REMOVABLE: lowered 10.5 mm (z 23..88) so it slides out rearward under the rear end rail; open-rear cradle with a
   front stop wall, one 25 mm strap wrapped front-to-back over the wall; root plates narrowed to x +-(80..104).
 * Basket: owned bin on a PULL-OUT DRAWER (T-key in the right rail top slot, rigid gravity-detent ridges in the rear rail
   top slot, rear lip = closed stop, bolt-on tab = open stop at 126 mm); bin moved to x 85..325 + 1 divider (x 160).
 * ToF mounts removed from the lidar stand (no nut slots, no wedge); tray connector register follows elec rev C2.

Run:  python3 src/base.py   (from the cad/ directory)
The base owns no joints, so DEFAULT / STOW / HIGH_REACH give identical geometry (out/base_joints.json lists no movers).

Rev G (guide review of rev F) over rev F:
 * NO HIGH-CENTERING: front caster is a pure catch wheel, FRONT_CASTER_LIFT = 11 mm, so the robot is a true wheels + rear
   caster tripod; wheel lift with either caster on a 13 mm threshold is computed in report terrain_checks.high_centering.
 * ONE caster-block design: caster_block(side) saddle under the front AND rear end rails (front caster moved to y = +180
   under the front rail; its outer wall is 4 mm tall so the lidar stand bolts to the rail face above it).
 * caster_spacer_F (5 jobs) split: lidar stand gets an L-foot (2 M5 into the rail face + 2 M5 into the rail top slot);
   the cliff ToF sits on its own 2-screw tof_wedge under the stand. Nothing depends on the caster hole pattern except
   the two caster blocks.
 * Rear anti-tip rollers (forks + rollers + 608 + M8) replaced by one fixed PETG skid per rear corner (R20 nose, z 20).
 * Front laptop clips lengthened to y 130..231 (bolts y 140/180, 40 mm apart) with a 6 mm crash horn + 10 mm foam on the
   end lip: the clips and frame take corner hits, not the laptop. Clip play 1.5 mm per side (stick-on felt).
 * Motor-face M3: 7.5 x 1.5 spot-faces so an M3 washer fits under each head (engagement stays 3.0 mm).
 * Caster screws and caster-block rail bolts are all M5x16 (M5x20/x25 deleted); tray studs get M5 nylocs (8 mm nut
   driver) instead of unlocked thumb nuts; tray-boundary signal connectors JST-XH (latching) per ELEC change request.
 * Outer bracket at each A/B root deleted (the root plates carry that joint): 18 of 20 cast brackets used, 2 spares.

Rev F (decision_base.md section 9) over rev D:
 * Member C and its 4 corner brackets deleted: the base uses exactly one 20-pack of cast brackets.
 * Rear caster moved to y = -180 under the rear end rail on a SADDLE block (walls hug both rail faces, 4 M5 rail bolts);
   front caster stays at y = +160, 2 mm lift; front spacer trimmed to y 137..190 (no member-C bolt). Caster M5 nuts sit in
   side-entry hex slots (re-capturable).
 * Anti-tip rollers: REAR pair only (+-165, -160, 40); lean prevention is in firmware (tilt interlock, speed cap).
 * Laptop = ThinkPad P1 Gen 7 (354.4 x 241.2 x 17.05, 1.95 kg) at y -16..225.2, z 120..137.05 on 4 corner pocket clips with
   10 mm plates (10 mm vent gap). 2 STLs: clip R (FR, and RL rotated 180 deg) and clip L (FL, RR).
 * Lidar moved to (0, 234), stand column y 229..264.8, 10 mm foam crash pad on its front face, rib under the tongue,
   ToF at (0, 252, 68).
 * Motor bracket: 6.5 x 1.0 spot-faces on the 6 M3 heads (3 mm engagement), 6 mm gussets, R5 fillets at the ear roots.
 * Base e-stop and its pedestal deleted (single mast e-stop via J7). Tray connectors follow elec rev C (J2/J3 encoder
   Dupont, J4M/J4H lift Dupont, J5/J6 2x8 IDC, J7/J12/J13 screw terminals); 2 TMC2209 (lift, arm).
 * Battery cradle pocket +1 mm per side. Basket = owned bin (not printed); the printed basket is a fallback STL only.
"""
import os, sys, math, json
sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq
import spec
from common import (vendor, vslot, bbox, placed, render, interferences, check_printable, export_subsystem,
                    C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK, OUT)

NAME = "base"
RHO_PLA = 1.24e-6                   # kg / mm^3
RHO_PETG = 1.27e-6
INFILL_NOMINAL = 0.55               # task rule
INFILL_THIN = 0.90                  # parts whose walls are <= 4 mm print ~solid (perimeters dominate)
THIN_WALL_PARTS = ("basket", "electronics_tray")
# PETG parts (review: load-bearing / warm parts), material + effective fill
PETG_PARTS = {"motor_bracket": 1.0, "battery_cradle": 0.9, "member_root_plate": 0.9, "tray_support_bracket": 1.0,
              "caster_block": 0.8, "corner_caster_block": 0.8, "drawer_sled": 0.6, "drawer_stop_tab": 0.8, "laptop_clip": 0.8,
              "lidar_stand": 0.6, "electronics_tray": 0.9}

# ------------------------------------------------------------------ layout constants (designed here)
X_RAIL = spec.SIDE_RAIL["x_centres"][1]        # 165
Y_RAIL = spec.SIDE_RAIL["y"][1]                # 190
Y_END = spec.END_RAIL["y_centres"][1]          # 180
MOTOR_FACE_X = 165.0                            # gearbox face; shaft tip at 187 (inside hub)
BODY_DZ = 5.0                                   # 37D body axis 5 mm above the output shaft (rotated gearbox, review)
BODY_DY = -math.sqrt(7.0 ** 2 - BODY_DZ ** 2)    # 4.9 mm REARWARD: with the body forward the vendor encoder header
                                                 # pins point down-rear to z~25; rearward they point fore/aft (z>=40)
MOTOR_PHI = math.degrees(math.atan2(BODY_DZ, BODY_DY))   # rotation of the vendor model about its own axis (134.4 deg)
MOTOR_LEN_BEHIND_FACE = 72.6                    # gearmotor_37d_131 STEP: face to encoder cap
# aluminium spine (rev F): A, B 2020x190, cross-member 2040x204, mast stub 2020x53. Member C DELETED (decision_base 2c/9.3).
X_MEMBER_A, X_MEMBER_B = 92.0, -92.0
MEMBERS = {"A": (X_MEMBER_A, -170.0, 190.0), "B": (X_MEMBER_B, -170.0, 190.0)}
XMEM_Y = (20.0, 60.0)                           # 2040 cross-member, flat (40 in Y, 20 in Z), x -102..102
XMEM_X = (X_MEMBER_B - 10.0, X_MEMBER_A + 10.0)
STUB = dict(x=(-155.0, X_MEMBER_B - 10.0), y=(-120.0, -100.0), z=(90.0, 110.0))
BATT_DIM = (152.0, 94.0, 66.0)                  # rev H2: EP1210 per sheet/parts.json 152x66x94, lying on its side (X, Y, Z)
CRADLE_FLOOR_Z = 18.0                            # rev H2 (review medium): 20 -> 18 so the 66 mm battery clears the rear rail by 3 mm
BATT_C = (0.0, -35.0, CRADLE_FLOOR_Z + 3.0 + BATT_DIM[2] / 2)   # z 21..87 (top 3 mm under the rear end rail, slides out rearward)
RUNNER_Y_END = -185.0                            # rev H2: cradle runners carry the battery to here (set down + push, no blind carry)
RUNNER_UP_H = 12.0                               # runner upstand (guide + bending web) above the floor top
BATT_STRAP_T = 1.5
BATT_POS_TAB_X = 55.0                           # + tab on the rear face at x=+55 (battery fitted so); - at -55
EAR_Y = (-65.0, -5.0)
BATT_PLAY = 1.0                                  # BD-02 +1 mm per side; rev H2: the 152 mm battery keeps the 77 mm wall line
LAPTOP_W, LAPTOP_D, LAPTOP_H, LAPTOP_M = spec.LAPTOP["w"], spec.LAPTOP["d"], spec.LAPTOP["h"], spec.LAPTOP["mass_kg"]
LAPTOP_X = LAPTOP_W / 2                           # 177.2
LAPTOP_Y = (-16.0, -16.0 + LAPTOP_D)              # -16 .. 225.2
LAPTOP_Z0 = 120.0                                # on 10 mm clip plates (10 mm vent gap)
LAPTOP_YC = sum(LAPTOP_Y) / 2                     # 104.6: diagonal clips are the same STL rotated 180 deg about (0, LAPTOP_YC)
CLIP_PLAY, CLIP_LIP_T, CLIP_LIP_H, CLIP_PLATE_T = 1.5, 4.0, 14.0, 10.0   # rev G: play 1.5 per side (+ stick-on felt)
SIDE_LIP_L, END_LIP_L, CLIP_LEN_Y, CLIP_X0 = 20.0, 20.0, 100.0, 145.0     # rev G: 100 long (front clip y 130.7..230.7)
CLIP_BOLT_Y = (140.0, 180.0)                     # rev G: 40 mm bolt spacing (was 166/178, 12 mm) in the x = 165 top slot
HORN_L, CLIP_FOAM_T = 6.0, 10.0                  # rev G: crash horn on the end lip + 10 mm foam -> front face y 246.7
CLIP_CBORE_D = 5.5                               # M5x12 SHCS head (5.0) sinks 0.5 below the plate top (laptop sits on it)
STRAP_W = 26.0
STRAP_Y = LAPTOP_Y[1] + CLIP_PLAY - 20.0 - STRAP_W / 2 - 6.0   # 187.7: strap ear centre on the front clips
LIDAR_XY = (0.0, 234.0)
LIDAR_SCAN_Z = 185.0
LIDAR_MOUNT_Z = LIDAR_SCAN_Z - 29.8
LIDAR_PLATE_T = 5.0
STAND_YF = 264.8
STAND_COL_Y0 = 229.0                            # column y 229..264.8 (3.8 mm clear of the laptop front)
FOAM_T = 10.0                                   # closed-cell crash foam on the stand front face
TRAY_X, TRAY_Y = (-122.0, 38.0), (-188.0, -20.0)          # front edge 4 mm behind the laptop (y -16)
TRAY_Z0, TRAY_T = 110.0, 3.0
# casters / skids (spec TERRAIN_REQ)
# rev H2 (review high #3): the caster is DATA. Fill these 4 lines from the listing drawing / a caliper on day 0; every
# caster block, the corner-fit check and the fallback (casters inboard) follow. Values below = spec TERRAIN_REQ ESTIMATES.
CASTER_H = 63.5                                  # floor to plate top (overall height)
CASTER_PLATE_XY = (42.0, 42.0)                   # top plate X x Y
CASTER_HOLE_PITCH = (30.0, 30.0)                 # rectangular M5 hole pattern X x Y (ESTIMATE)
CASTER_SWIVEL_R, CASTER_TRAIL = 45.0, 20.0
CASTER_PLATE = max(CASTER_PLATE_XY)
CASTER_HOLES = [(sx * CASTER_HOLE_PITCH[0] / 2, sy * CASTER_HOLE_PITCH[1] / 2) for sx in (-1, 1) for sy in (-1, 1)]
CC_BLOCK_A_MIN_T = 3.0                           # corner block under the side rail (z CASTER_H..70) must keep >= 3 mm
# rev G: front caster = CATCH wheel. 11 mm lift >= 0.8 x 13 mm threshold, so with the REAR caster on a 13 mm threshold the
# drive wheels stay down (contacts +160 / -200: zero wheel lift needs lift >= 13 x 360/200 - 13 = 10.4). 2 mm = fallback STL.
FRONT_CASTER_LIFT = 11.0
FRONT_CASTER_LIFT_FALLBACK = 2.0
CASTER_YF = 180.0                                # front caster under the front end rail (catch wheel)
CC_X, CC_Y = 150.0, -190.0                       # rev H: rear CORNER caster swivel axes (+-150, -190) = spec REAR_CORNER_CASTERS
CASTER_YB = CC_Y
CC_BLOCK_TOP_C = 98.0                            # corner block behind the rail ends stops 2 mm under the drawer lip (z 100)
CC_RAIL_BOLTS = ((115.0, -180.0), (147.0, -180.0))   # M5x16 up into the rear end-rail bottom slot (R side; L mirrored)
CASTER_PLATE_T, CASTER_SCREW_L = 3.0, 16.0       # caster top plate; M5x16 + washer from below into side-entry nut slots
RAIL_BOLT_GRIP = 10.0                            # caster-block rail bolts: M5x16, 10 mm grip, 6 mm into the drop-in T-nut
RAIL_BOLT_CB_TOP = 90.0 - RAIL_BOLT_GRIP         # counterbores from below stop at z 80
SADDLE_WALL_H = dict(inner=12.0, outer_rear=12.0, outer_front=4.0)   # front outer wall low: lidar stand plate sits above it


# ------------------------------------------------------------------ small geometry helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cylz(d, z0, z1, x, y):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def cylx(d, x0, x1, y, z):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def cyly(d, y0, y1, x, z):
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


def hexz(flats, z0, z1, x, y):
    return cq.Workplane("XY").polygon(6, flats / math.cos(math.radians(30))).extrude(z1 - z0).translate((x, y, z0))


def zmin_opt(wp):
    """Tight lowest z (OCC optimal box; the default box is loose on spline surfaces of vendor STEPs)."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box()
    shp = (wp.val() if isinstance(wp, cq.Workplane) else wp)
    BRepBndLib.AddOptimal_s(shp.wrapped, b, False, False)
    lo, hi = b.Get()[2], b.Get()[5]
    # refine by bisection on slab intersections (vendor spline faces still give a loose box)
    def solid_below(z):
        try:
            return shp.intersect(box(-1e4, 1e4, -1e4, 1e4, lo - 1, z).val()).Volume() > 1e-3
        except Exception:
            return True
    if solid_below(lo + 0.05):
        return lo
    a, c = lo, hi
    for _ in range(14):
        m = (a + c) / 2
        if solid_below(m):
            c = m
        else:
            a = m
    return a


def to_print(wp, rot=()):
    w = placed(wp, rot)
    b = w.val().BoundingBox()
    return w.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


def m5_button_from_below(part, x, y, z_bot, z_top):
    return part.cut(cylz(5.5, z_bot - 1, z_top + 1, x, y)).cut(cylz(10.5, z_bot - 1, z_bot + 3.5, x, y))


def _engrave(part, text, plane, origin, size=3.5, depth=0.6, xdir=None):
    try:
        if xdir is not None:
            pl = cq.Plane(origin=origin, xDir=xdir, normal=(0, 0, 1))
            t = cq.Workplane(pl).text(text, size, -depth, combine=False, halign="center", valign="center")
        else:
            t = cq.Workplane(plane, origin=origin).text(text, size, -depth, combine=False, halign="center", valign="center")
        return part.cut(t)
    except Exception:
        return part


# ------------------------------------------------------------------ frame
def frame_parts():
    P = []
    for s, tag in ((1, "R"), (-1, "L")):
        r = placed(vslot("2040", 380.0), [((1, 0, 0), -90)], (s * X_RAIL, -Y_RAIL, 90.0))
        P.append((f"side_rail_{tag}_2040x380", "bought", r, "V-slot 2040, 0.85 kg/m", 0.38 * 0.85))
    for s, tag in ((1, "F"), (-1, "B")):
        r = placed(vslot("2020", 310.0), [((0, 1, 0), 90)], (-155.0, s * Y_END, 100.0))
        P.append((f"end_rail_{tag}_2020x310", "bought", r, "V-slot 2020, 0.50 kg/m", 0.31 * 0.5))
    src = {"A": "team 2020 offcut cut to 190", "B": "team 2020 offcut 190"}
    for tag, (x, y0, L) in MEMBERS.items():
        r = placed(vslot("2020", L), [((1, 0, 0), -90)], (x, y0, 100.0))
        P.append((f"member_{tag}_2020x{int(L)}_offcut", "owned", r, src[tag], L / 1000 * 0.5))
    L = XMEM_X[1] - XMEM_X[0]
    r = placed(vslot("2040", L), [((0, 1, 0), 90)], (XMEM_X[0], sum(XMEM_Y) / 2, 100.0))
    P.append((f"member_X_2040x{int(L)}_offcut", "owned", r, "team 2040x240 offcut cut to 204 (spine cross-member)", L / 1000 * 0.85))
    L = STUB["x"][1] - STUB["x"][0]
    r = placed(vslot("2020", L), [((0, 1, 0), 90)], (STUB["x"][0], sum(STUB["y"]) / 2, 100.0))
    P.append((f"mast_stub_2020x{int(L)}_offcut", "owned", r, "rest of the 2020x170 offcut (mast-foot moment stub)", L / 1000 * 0.5))
    return P


def corner_bracket():
    t = 4.0
    L = box(0, 20, 0, t, 0, 20).union(box(0, t, 0, 20, 0, 20))
    web = cq.Workplane("XY").polyline([(t, t), (18, t), (t, 18)]).close().extrude(3).translate((0, 0, 8.5))
    L = L.union(web)
    L = L.cut(cyly(5.5, 0, t, 12, 10)).cut(cylx(5.5, 0, t, 12, 10))
    return L


def bracket_h(cx, cy, sx, sy, z0=90.0):
    b = corner_bracket()
    if sx < 0:
        b = b.mirror("YZ")
    if sy < 0:
        b = b.mirror("XZ")
    return b.translate((cx, cy, z0))


def bracket_under_end_rail(sx, sy):
    b = corner_bracket()
    b = placed(b, [((1, 0, 0), 90)])
    b = b.translate((0, 10, 0))
    b = placed(b, [((1, 0, 0), 180)])
    if sx > 0:
        b = b.mirror("YZ")
    return b.translate((sx * 155.0, sy * Y_END, 90.0))


def brackets():
    P = []
    i = 0
    for sx in (1, -1):
        for sy in (1, -1):
            P.append((f"corner_bracket_{i}", bracket_h(sx * 155.0, sy * 170.0, -sx, -sy))); i += 1
            if sy > 0:                                   # rev H: rear under-rail brackets replaced by the corner caster blocks
                P.append((f"corner_bracket_{i}", bracket_under_end_rail(sx, sy))); i += 1
    xa, xb = X_MEMBER_A, X_MEMBER_B
    y0 = XMEM_Y[0]
    joints = [  # A/B roots on the rear rail: INNER bracket only (rev G; the root plate carries the joint, outer brackets = spares)
        (xa - 10, -170, -1, 1), (xb + 10, -170, 1, 1),
        (xa - 10, y0, -1, -1), (xa + 10, y0, 1, -1), (xb - 10, y0, -1, -1), (xb + 10, y0, 1, -1),
        # mast stub: left-rail inner face and member B outer face, both sides
        (STUB["x"][0], STUB["y"][1], 1, 1), (STUB["x"][0], STUB["y"][0], 1, -1),
        (STUB["x"][1], STUB["y"][1], -1, 1), (STUB["x"][1], STUB["y"][0], -1, -1)]
    for (cx, cy, sx, sy) in joints:
        P.append((f"corner_bracket_{i}", bracket_h(cx, cy, sx, sy))); i += 1
    return [(n, "bought", w, "2020 cast corner bracket 20x20x20 (generic)", 0.010) for n, w in P]


def root_plate(xm):
    """Rev H: narrowed to xm +-12 so the battery (x +-75.5) slides out between the plates; ONE bolt into the end rail
    (xm, -180) + two into the member bottom slot. Symmetric: A and B are the same STL."""
    z = (82.0, 90.0)
    p = box(xm - 12, xm + 12, -188, -172, *z).union(box(xm - 10, xm + 10, -172, -128, *z))
    for x, y in ((xm, -180.0), (xm, -160.0), (xm, -140.0)):
        p = m5_button_from_below(p, x, y, *z)
    return p


def root_plates():
    return [(f"member_root_plate_{t}", "printed", root_plate(x), "designed (PETG)", None)
            for t, x in (("A", X_MEMBER_A), ("B", X_MEMBER_B))]


# ------------------------------------------------------------------ drive
def _motor_xform(p, side=1):
    """Map a point of the vendor gearmotor_37d_131 STEP to the global frame (right side; side=-1 mirrors in X)."""
    x, y, z = p[0] - 19.93, p[1] + 7.0, p[2] - 19.9
    c, s = math.cos(math.radians(MOTOR_PHI)), math.sin(math.radians(MOTOR_PHI))
    x, y = x * c - y * s, x * s + y * c
    x, z = z, -x
    return (side * (x + MOTOR_FACE_X), y, z + spec.AXLE_Z)


def motor_canonical():
    """37D gearmotor (131:1 stand-in): output shaft on +X from the origin (gearbox face at x=0), body axis rotated so it
    sits BODY_DZ above and BODY_DY forward of the shaft."""
    m = vendor("gearmotor_37d_131").translate((-19.93, 7.0, -19.9))
    return placed(m, [((0, 0, 1), MOTOR_PHI), ((0, 1, 0), 90)])


SPOTFACE_D, SPOTFACE_DEPTH = 7.5, 1.5             # rev G: M3 washer (OD 7 x 0.5) fits; M3x8 still engages 3.0 mm
M3_WASHER_T = 0.5
GUSSET_T = 6.0
GEARBOX_CLEAR_D = 38.4                            # rev H2: Ø37 gearbox + 0.7 mm radial, cut from the bracket inboard of the face
MOTOR_BRACKET_MAX_OVERLAP_MM3 = 20.0              # gearmotor vs its bracket: only the face-contact sliver may remain
FILLET_R = 5.0


def _concave_fillet(axis, a0, a1, c, r, sgn):
    """Solid that fills a concave 90 deg inner corner with radius r. axis 'x' or 'y' = edge direction, a0..a1 its extent;
    c = (u, v) corner in the two other coordinates (y,z for 'x'; x,z for 'y'); sgn = (su, sv) direction INTO the empty
    corner region (where the fillet material goes)."""
    (u, v), (su, sv) = c, sgn
    u0, u1 = sorted((u, u + su * r)); v0, v1 = sorted((v, v + sv * r))
    uc, vc = u + su * r, v + sv * r
    if axis == "x":
        return box(a0, a1, u0, u1, v0, v1).cut(cylx(2 * r, a0 - 1, a1 + 1, uc, vc))
    return box(u0, u1, a0, a1, v0, v1).cut(cyly(2 * r, a0 - 1, a1 + 1, uc, vc))


def motor_bracket_R():
    """PETG 6 mm plate on the gearbox face (z 30..70), two 8 mm ears under the 2040 either side of the motor body, a tab
    on the rail inner face, 6 mm gussets (rev F), R5 fillets at the ear roots (rev F), spot-faced M3 holes (rev F, BD-06).
    Holes from the vendor model's face pattern."""
    plate = box(165, 171, -28.4, 28.4, 30, 70)
    ears = box(149, 171, 15.5, 40, 62, 70).union(box(149, 171, -40, -25.4, 62, 70))
    tab = box(149, 155, -40, 40, 70, 92)
    b = plate.union(ears).union(tab)
    for y0 in (-28.4, 28.4 - GUSSET_T):               # outer faces stay at y = +-28.4; gearbox clearance cut below (rev H2)
        g = cq.Workplane("XZ").polyline([(149, 62), (165, 62), (165, 32)]).close().extrude(-GUSSET_T).translate((0, y0, 0))
        b = b.union(g)
    # R5 ear-root fillets: (1) ear underside to plate inner face (y 15.5..22.4, outside the gusset); (2) ear side faces to
    # the tab underside in the gap between the ears (edge along X, x 149..155). The ear-top/tab corner at (x155, z70) is
    # occupied by the rail edge and cannot carry a fillet (noted in the report).
    b = b.union(_concave_fillet("y", 15.5, 28.4 - GUSSET_T, (165.0, 62.0), FILLET_R, (-1, -1)))
    b = b.union(_concave_fillet("x", 149.0, 155.0, (15.5, 70.0), FILLET_R, (-1, -1)))
    b = b.union(_concave_fillet("x", 149.0, 155.0, (-25.4, 70.0), FILLET_R, (1, -1)))
    b = b.cut(cylx(13.0, 160, 175, 0, spec.AXLE_Z))
    # rev H2 (review high #1): BODY_DY = -4.9 puts the 37 mm gearbox at y -23.3..13.5, but the gussets stay symmetric about
    # y 0 (the rear one sat 0.9 mm inside the gearbox, 66 mm^3). Clear everything inboard of the face on the gearbox axis
    # (0.7 mm radial). The gusset is NOT moved outward: it would hit the M5 ear-bolt head at y -33.
    b = b.cut(cylx(GEARBOX_CLEAR_D, 148.0, MOTOR_FACE_X, BODY_DY, spec.AXLE_Z + BODY_DZ))
    for k in range(6):                                  # 6x M3 on 31 PCD at shaft-direction +-30, +-90, +-150 deg
        lx = 19.93 + 15.5 * math.cos(math.radians(k * 60))
        ly = 15.5 * math.sin(math.radians(k * 60))
        gx, gy, gz = _motor_xform((lx, ly, 19.9))
        b = b.cut(cylx(3.4, 160, 175, gy, gz))
        b = b.cut(cylx(SPOTFACE_D, 171.0 - SPOTFACE_DEPTH, 175.0, gy, gz))       # spot-face on the head (+X) side
    for y in (-33.0, 33.0):
        b = b.cut(cylz(5.5, 58, 75, X_RAIL, y))
    for y in (-28.0, 28.0):
        b = b.cut(cylx(5.5, 145, 160, y, 80.0))
    return b


def drive_parts():
    P = []
    m_can = motor_canonical()
    wheel = vendor("wheel_90x10")
    hub = vendor("hub_6mm_m3")
    brR = motor_bracket_R()
    for s, tag in ((1, "R"), (-1, "L")):
        if s > 0:
            mot = m_can.translate((MOTOR_FACE_X, 0, spec.AXLE_Z))
            wh = placed(wheel, [((0, 0, 1), 180)], (spec.WHEEL_CX, 0, spec.AXLE_Z))
            hb = placed(hub, [((0, 1, 0), -90)], (185.0, 0, spec.AXLE_Z))
            br = brR
        else:
            mot = m_can.translate((MOTOR_FACE_X, 0, spec.AXLE_Z)).mirror("YZ")
            wh = placed(wheel, [], (-spec.WHEEL_CX, 0, spec.AXLE_Z))
            hb = placed(hub, [((0, 1, 0), 90)], (-185.0, 0, spec.AXLE_Z))
            br = brR.mirror("YZ")
        P.append((f"gearmotor_{tag}", "vendor-model", mot,
                  "vendor/37d-gearmotor-100-131-150-encoder.step (stand-in for DFRobot FIT0185 131:1, spec TERRAIN_REQ)", 0.22))
        P.append((f"hub_{tag}", "vendor-model", hb, "vendor/pololu_hub_6mm_m3.step (Pololu #1999, 6 mm bore, M3 holes)", 0.006))
        P.append((f"wheel_{tag}", "vendor-model", wh, "vendor/pololu-wheel-90x10mm-white.step (Pololu #1435)", 0.025))
        P.append((f"motor_bracket_{tag}", "printed", br, "designed (PETG, 6 mm, 100 %)", None))
    return P


# ------------------------------------------------------------------ casters (2" swivel) & anti-tip skids
def caster_2in(x, y, z_top, trail_sign=-1):
    """2" top-plate swivel caster from spec TERRAIN_REQ: 63.5 overall, 42x42 plate, Ø50 x 18 wheel, trail 20
    (swivel radius ~45). Drawn trailing for forward travel (wheel behind the swivel axis)."""
    ya = y + trail_sign * CASTER_TRAIL
    za = z_top - CASTER_H + 25.0
    c = box(x - CASTER_PLATE_XY[0] / 2, x + CASTER_PLATE_XY[0] / 2, y - CASTER_PLATE_XY[1] / 2, y + CASTER_PLATE_XY[1] / 2, z_top - 3, z_top)
    for hx, hy in CASTER_HOLES:
        c = c.cut(cylz(5.5, z_top - 4, z_top + 1, x + hx, y + hy))
    c = c.union(cylz(38.0, z_top - 8, z_top - 3, x, y))
    yk = sorted((y - 14 * (-trail_sign), ya + trail_sign * 4))
    c = c.union(box(x - 12.5, x + 12.5, min(yk[0], y - 14), max(yk[1], y + 14), z_top - 11, z_top - 8))
    for s in (-1, 1):
        c = c.union(box(x + s * 9.5 if s > 0 else x - 12.5, x + 12.5 if s > 0 else x - 9.5,
                        min(y, ya) - 8, max(y, ya) + 8, za - 7, z_top - 11))
    c = c.union(cylx(50.0, x - 9, x + 9, ya, za))
    return c


def caster_nut_z(zb):
    """Nut pocket z-range for a spacer whose underside (= caster plate top) is zb: M5x25 + 1 mm washer from below the 3 mm
    caster plate puts the tip at zb + 21; the 4 mm nut pocket ends 3 mm below the tip (>= 2 threads proud)."""
    tip = zb - CASTER_PLATE_T - 1.0 + CASTER_SCREW_L
    return tip - 3.0 - 4.0, tip - 3.0, tip


def _caster_nut_pockets(sp, yc, zb, y_faces):
    """Caster M5 clearance holes + hex nut pockets with SIDE-ENTRY slots to the nearest Y face (re-capturable, no blind
    nuts). Screw M5x25 + washer from below; the tip passes the nut and stays below the block top (checked in the report)."""
    n0, n1, tip = caster_nut_z(zb)
    for hx, hy in CASTER_HOLES:
        y = yc + hy
        sp = sp.cut(cylz(5.5, zb - 1, tip + 1.5, hx, y)).cut(hexz(8.1, n0, n1, hx, y))
        yf = y_faces[0] if hy < 0 else y_faces[1]
        sp = sp.cut(box(hx - 4.15, hx + 4.15, yf - 1 if yf < y else y, yf + 1 if yf > y else y, n0, n1))
    return sp


def _rail_bolt_from_below(sp, x, y, zb):
    """M5x20 SHCS up into a drop-in T-nut in the rail bottom slot: clearance hole + Ø10 counterbore to z 76 (14 mm grip)."""
    return sp.cut(cylz(5.5, zb - 1, 91.0, x, y)).cut(cylz(10.0, zb - 1, RAIL_BOLT_CB_TOP, x, y))


def caster_block(side, lift=None):
    """Rev G: ONE saddle-block design for both casters (front side=+1, rear side=-1), centred under that end rail.
    Body x -50..50, y yc-21..yc+21, z (CASTER_H + lift)..90; two 5 mm walls hug both rail faces (0.2 mm clearance) and
    take the fore-aft caster load in bearing; 4 M5x16 rail bolts (x +-28, +-42) take the prying. The front block's OUTER
    wall is only 4 mm tall so the lidar stand's rear plate bolts to the rail face above it. Printed channel-up."""
    if lift is None:
        lift = FRONT_CASTER_LIFT if side > 0 else 0.0
    yc = side * Y_END
    zb, zt = CASTER_H + lift, 90.0
    y_in, y_out = yc - side * 10.0, yc + side * 10.0                          # rail inner / outer faces
    h_in, h_out = SADDLE_WALL_H["inner"], SADDLE_WALL_H["outer_front" if side > 0 else "outer_rear"]
    sp = box(-50, 50, yc - 21, yc + 21, zb, zt)
    walls = []
    for yf, h in ((y_in, h_in), (y_out, h_out)):
        d = 1.0 if yf > yc else -1.0                                          # wall material is beyond the face
        y0, y1 = sorted((yf + d * 0.2, yf + d * 5.2))
        sp = sp.union(box(-50, 50, y0, y1, zt, zt + h))
        walls.append((yf + d * 0.2, d, h))
    sp = _caster_nut_pockets(sp, yc, zb, (yc - 21.0, yc + 21.0))
    for x in (-42.0, -28.0, 28.0, 42.0):
        sp = _rail_bolt_from_below(sp, x, yc, zb)
    for yw, d, h in walls:                                                    # 1.5 mm lead-in chamfer on the wall tops
        if h < 3.0:
            continue
        pr = cq.Workplane("YZ").polyline([(0, 0), (d * 1.5, 0), (0, -1.5)]).close().extrude(102).translate((-51, yw, zt + h))
        sp = sp.cut(pr)
    return sp


# ------------------------------------------------------------------ rear CORNER casters (rev H)
def _cc_extents():
    """Rev H2: corner block extents follow the caster data (plate + 4 mm rim, never smaller than the rev H 42 mm block)."""
    hx, hy = CASTER_PLATE_XY[0] / 2, CASTER_PLATE_XY[1] / 2
    ry = max(25.0, hy + 4.0)
    return dict(x_in=min(108.0, CC_X - hx - 4.0), x_c_in=min(125.0, CC_X - hx - 4.0), x_out=max(175.0, CC_X + hx + 4.0),
                y_front=CC_Y + ry, y_rear=CC_Y - ry)


def corner_caster_fit():
    """Rev H2: does the measured caster fit the corner block as designed? If not -> FALLBACK: corner casters inboard
    (CC_X = 155 - plate/2 - 0, plate only under the end rail), re-check tip force (report stability.corner_fallback)."""
    a_t = 70.0 - CASTER_H
    e = _cc_extents()
    side_holes = [(CC_X + hx, CC_Y + hy) for hx, hy in CASTER_HOLES if CC_X + hx > 155.0 and CC_Y + hy > CC_Y]
    rail_hole_ok = all(abs(x - X_RAIL) < 0.5 for x, _ in side_holes)       # every hole under the side rail must hit its slot
    grip = CASTER_PLATE_T + 1.0 + a_t
    ok = a_t >= CC_BLOCK_A_MIN_T and rail_hole_ok and CASTER_SCREW_L - grip >= 4.0 and e["x_out"] <= 175.0
    return dict(caster_h=CASTER_H, plate_xy=list(CASTER_PLATE_XY), hole_pitch=list(CASTER_HOLE_PITCH),
                region_A_under_side_rail_mm=round(a_t, 1), min_required_mm=CC_BLOCK_A_MIN_T,
                side_rail_screw_into_tnut_mm=round(CASTER_SCREW_L - grip, 1), holes_under_side_rail=side_holes,
                side_rail_holes_on_slot=rail_hole_ok, block_outer_x=e["x_out"], ok=ok,
                fallback=("if not ok (caster taller than ~%.0f mm, plate wider than 42 mm, or hole pitch not 30 mm in X): set CC_X = %.0f "
                          "(plate only under the end rail, x <= 155), re-run base.py and accept only if stability.corner_fallback "
                          "tip margins stay >= the rev H values minus 15 %%; elevator sim assumes contact (+-150, -170)" % (70.0 - CC_BLOCK_A_MIN_T, 155.0 - CASTER_PLATE_XY[0] / 2)))


def corner_caster_block(sx=1):
    """Rev H (sim_dynamics + elevator CR-E9): rear corner caster block, R side (sx=+1); L = the mirror (sx=-1, own STL, it
    only fits its own corner). One solid PETG block wraps the rail corner from below (rev H2: extents from the caster data,
    shown here for the 42 mm plate):
      A  under the side rail     x 155..175, y -190..-165, z CASTER_H..70 (6.5 mm: the caster screw under the side-rail slot
                                                                         goes straight through it into a bottom-slot T-nut)
      B  under the end rail      x 108..155, y -190..-165, z CASTER_H..90 (2x M5x16 up into the end-rail bottom slot)
      C  behind both rail ends   x 125..175, y -215..-190, z CASTER_H..98 (front face bears on the end-rail rear face and the
                                                                         side-rail end face; top 98 < drawer lip 100)
    Swivel axis (CC_X, CC_Y). The vertical caster load goes UP into both rails in compression; bolts only take prying.
    Other caster screws: M5x16 + washer from below into side-entry nut slots."""
    zb = CASTER_H
    e = _cc_extents()
    b = box(e["x_in"], 155.0, CC_Y, e["y_front"], zb, 90.0)
    if 70.0 - zb > 0.5:
        b = b.union(box(155.0, e["x_out"], CC_Y, e["y_front"], zb, 70.0))
    b = b.union(box(e["x_c_in"], e["x_out"], e["y_rear"], CC_Y, zb, CC_BLOCK_TOP_C))
    n0, n1, tip = caster_nut_z(zb)
    for hx, hy in CASTER_HOLES:
        x, y = CC_X + hx, CC_Y + hy
        if x > 155.0 and y > CC_Y:                                        # under the side rail: straight into its T-nut
            b = b.cut(cylz(5.5, zb - 1, 71.0, x, y))
            continue
        b = b.cut(cylz(5.5, zb - 1, tip + 1.5, x, y)).cut(hexz(8.1, n0, n1, x, y))
        yf = e["y_front"] if hy > 0 else e["y_rear"]                     # side-entry slot to the nearest Y face
        b = b.cut(box(x - 4.15, x + 4.15, min(y, yf) - (1 if yf < y else 0), max(y, yf) + (1 if yf > y else 0), n0, n1))
    for x, y in CC_RAIL_BOLTS:                                           # M5x16 up into end-rail bottom-slot T-nuts
        b = _rail_bolt_from_below(b, x, y, zb)
    return b if sx > 0 else b.mirror("YZ")


def casters():
    cF = caster_2in(0.0, CASTER_YF, CASTER_H + FRONT_CASTER_LIFT)
    src = "2-inch top-plate swivel caster (spec TERRAIN_REQ: 63.5 overall, 42x42 plate, swivel r~45); hole pattern ESTIMATED 30x30 M5"
    P = [("caster_F", "bought", cF, src + "; FRONT = catch wheel, 11 mm off the floor", 0.07),
         ("caster_block_F", "printed", caster_block(+1), "designed (PETG saddle block, lift 11)", None)]
    for sx, tag in ((1, "R"), (-1, "L")):
        P.append((f"caster_R{tag}", "bought", caster_2in(sx * CC_X, CC_Y, CASTER_H),
                  src + "; REAR CORNER (rev H, 4-pack: 3 used + 1 spare)", 0.07))
        P.append((f"corner_caster_block_{tag}", "printed", corner_caster_block(sx),
                  "designed (PETG corner block, rev H; L is the mirror STL)", None))
    return P


# ------------------------------------------------------------------ battery (rev H: slides out REARWARD, under the rear end rail)
def battery_parts():
    """Rev H removable battery. The EP1210 lies 151 (X) x 94 (Y) x 65 (Z) between members A/B at z 23..88, so its top passes
    2 mm under the rear end rail (bottom z 90) and 4.5 mm inside the root plates (x +-80): unplug J1, open the strap at the
    battery's rear-top, slide it out rearward between the corner caster blocks. Cradle = floor ring (z 20..23, open centre),
    two side walls up to the member ears, a FRONT stop wall (positive stop for braking / front crashes) with a strap bar;
    no rear wall. One 25 mm hook-and-loop strap wraps the battery front-to-back (under, up the rear face between the two
    terminals, over the top) and round the front-wall bar: the battery cannot move rearward without the strap."""
    cx, cy, cz = BATT_C
    L, W, H = BATT_DIM
    x0, x1, y0, y1, z0, z1 = cx - L / 2, cx + L / 2, cy - W / 2, cy + W / 2, cz - H / 2, cz + H / 2
    batt = box(x0, x1, y0, y1, z0, z1)
    for x in (-BATT_POS_TAB_X, BATT_POS_TAB_X):                                   # terminal tabs on the rear face
        batt = batt.union(box(x - 3.2, x + 3.2, y0 - 8, y0, cz - 0.4, cz + 0.4))
    fz = CRADLE_FLOOR_Z
    zw = 88.0
    pl = BATT_PLAY
    xi, xo = L / 2 + pl, L / 2 + pl + 3.0                                          # wall inner 77, outer 80
    yr = y0 - 2.0                                                                  # floor/walls end 2 mm behind the battery
    yfi = y1 + BATT_STRAP_T + 1.0                                                  # front wall inner face (strap + 1 mm play)
    yfo = yfi + 5.0
    cr = box(-xo, xo, yr, yfo, fz, z0)                                             # floor ring
    cr = cr.cut(box(-60, 60, y0 + 10, y1 - 10, fz - 1, z0 + 1))
    for s_ in (1, -1):
        cr = cr.union(box(min(s_ * xi, s_ * xo), max(s_ * xi, s_ * xo), yr, yfo, fz, zw))
    cr = cr.union(box(-xi, xi, yfi, yfo, fz, z0 + 37.0))                           # front stop wall
    cr = cr.cut(box(-14.0, 14.0, yfi - 1, yfo + 1, z0 + 5.0, z0 + 8.5))             # low strap slot: the wall above it is the bar
    cr = cr.cut(box(-14.0, 14.0, yr - 1, yfi + 0.01, fz - 1, z0 + 0.01))              # strap channel through the floor ring
    for s_ in (1, -1):
        for ey in EAR_Y:
            xa, xb = sorted((s_ * xi, s_ * 102))
            ear = box(xa, xb, ey - 8, ey + 8, 82, 90)
            g = cq.Workplane("XZ").polyline([(xo, 82), (xo + 11, 82), (xo, 70)]).close().extrude(-16).translate((0, ey - 8, 0))
            if s_ < 0:
                g = g.mirror("YZ")
            cr = cr.union(ear).union(g)
            cr = m5_button_from_below(cr, s_ * 92.0, ey, 82, 90)
    # rev H2 (review medium): RUNNERS. The two floor side strips continue rearward to RUNNER_Y_END as L-section runners
    # (3 mm floor x 17 wide + 3 x RUNNER_UP_H upstand on the wall line), tied by a rear cross bar: the battery is SET DOWN on
    # the runners behind the robot and PUSHED in (no blind 100 mm fingertip carry). 45 deg ramp on the rear lip.
    ye = RUNNER_Y_END
    for s_ in (1, -1):
        cr = cr.union(box(min(s_ * 60.0, s_ * xi), max(s_ * 60.0, s_ * xi), ye, yr + 0.01, fz, z0))         # floor strip
        cr = cr.union(box(min(s_ * xi, s_ * xo), max(s_ * xi, s_ * xo), ye, yr + 0.01, fz, z0 + RUNNER_UP_H))  # upstand
    cr = cr.union(box(-xo, xo, ye, ye + 6.0, fz, z0 - 0.0))                                                 # rear tie bar
    ramp = cq.Workplane("YZ").polyline([(ye - 0.01, z0 + 0.01), (ye + 3.0, z0 + 0.01), (ye - 0.01, z0 - 3.0)]).close().extrude(2 * xi).translate((-xi, 0, 0))
    cr = cr.cut(ramp)                                                                                       # 45 deg x 3 ramp
    # 3 mm x 45 deg lead-in on the rear ends of the runner upstands (battery slides in from the rear)
    for s_ in (1, -1):
        pr = cq.Workplane("XY").polyline([(s_ * xi, ye), (s_ * (xi + 3.0), ye), (s_ * xi, ye + 3.0)]).close().extrude(RUNNER_UP_H + 3.0).translate((0, 0, fz))
        cr = cr.cut(pr)
    # zip-tie slot pairs on each runner upstand (battery lead + J1 tail parked here during a swap)
    for s_ in (1, -1):
        for yy in (-150.0, -142.0):
            cr = cr.cut(box(min(s_ * (xi - 1), s_ * (xo + 1)), max(s_ * (xi - 1), s_ * (xo + 1)), yy - 2.0, yy + 2.0, z0 + 4.0, z0 + 5.5))
    # 45 deg x 6 chamfer on the floor's front lower edge (rides over a threshold instead of catching)
    prism = cq.Workplane("YZ").polyline([(0, 0), (-6.0, 0), (0, 6.0)]).close().extrude(200).translate((-100, yfo, fz))
    cr = cr.cut(prism)
    return [("battery_EP1210", "bought", batt, "ExpertPower EP1210 12V 10Ah LiFePO4, 152x66x94 (sheet/parts.json), 1.2 kg", 1.2),
            ("battery_cradle", "printed", cr, "designed (PETG, 5 walls; rev H2 open-rear slide-out cradle with rear runners)", None),
            ("battery_strap", "owned", battery_strap(), "25 mm hook-and-loop strap ~450 mm, front-to-back wrap over the front wall and back through its low slot (team stock)", 0.01)]


def battery_strap():
    """Visual/check body of the strap: under the battery, up the rear face (between the terminals), over the top, down the
    outside of the front wall and back in through the two bar slots (modelled as the 4 straight runs)."""
    cx, cy, cz = BATT_C
    L, W, H = BATT_DIM
    y0, y1, z0, z1 = cy - W / 2, cy + W / 2, cz - H / 2, cz + H / 2
    t, w = BATT_STRAP_T, 12.5
    yfi = y1 + t + 1.0
    s = box(-w, w, y0 - t, yfi + 5.0 + t, z1, z1 + t)                              # top run (to the outside of the wall)
    s = s.union(box(-w, w, y0 - t, y0, z0 - t, z1 + t))                            # rear face run
    s = s.union(box(-w, w, y0 - t, y1, z0 - t, z0))                                # bottom run
    s = s.union(box(-w, w, y1, y1 + t, z0 - t, z0 + 8.5))                           # front face, into the lower slot
    s = s.union(box(-w, w, yfi + 5.0, yfi + 5.0 + t, z0 + 5.0, z1))                 # outside of the wall (round the bar)
    return s


# ------------------------------------------------------------------ laptop (ThinkPad P1 Gen 7) & 4 corner pocket clips
def laptop_clip_FR():
    """Front-right corner pocket clip (decision 4): 10 mm PETG base plate x 145..~182, 69 long in Y, on the right rail top
    (2x M5x12 into drop-in T-nuts in the x=165 top slot, Ø10 counterbores); 4 mm side lip and 4 mm end lip, both 14 high and
    20 long from the corner; 0.75 mm play per side; an outboard strap ear (26 mm slot) above the wheel. The FR STL rotated
    180 deg about (0, LAPTOP_YC) is the rear-left clip; its mirror is FL / rotated RR."""
    zp, zl = spec.DECK_Z, spec.DECK_Z + CLIP_PLATE_T
    xe, ye = LAPTOP_X, LAPTOP_Y[1]
    xi, yi = xe + CLIP_PLAY, ye + CLIP_PLAY                       # lip inner faces
    xo, yo = xi + CLIP_LIP_T, yi + CLIP_LIP_T                     # outer faces
    c = box(CLIP_X0, xo, yo - CLIP_LEN_Y, yo, zp, zl)
    c = c.union(box(xi, xo, yo - CLIP_LIP_T - SIDE_LIP_L, yo, zl, zl + CLIP_LIP_H))      # side lip
    c = c.union(box(xe - END_LIP_L, xo, yi, yo, zl, zl + CLIP_LIP_H))                     # end lip
    # rev G crash horn: end lip thickened forward by HORN_L (foam on its face) so the clip, not the laptop corner, is hit
    c = c.union(box(xe - END_LIP_L, xo, yo, yo + HORN_L, zl, zl + CLIP_LIP_H))
    pr = cq.Workplane("XY").polyline([(xo, yo + HORN_L), (xo - 4.0, yo + HORN_L), (xo, yo + HORN_L - 4.0)]).close() \
        .extrude(CLIP_LIP_H + 2).translate((0, 0, zl - 1))
    c = c.cut(pr)                                                                           # 4 mm chamfer, outer corner
    # 3 mm lead-in chamfers on the inner top edges of both lips (laptop drops in, never catches)
    pr = cq.Workplane("XZ").polyline([(xi, zl + CLIP_LIP_H), (xi + 3, zl + CLIP_LIP_H), (xi, zl + CLIP_LIP_H - 3)]).close() \
        .extrude(-(CLIP_LIP_T + SIDE_LIP_L + 2)).translate((0, yo - CLIP_LIP_T - SIDE_LIP_L - 1, 0))
    c = c.cut(pr)
    pr = cq.Workplane("YZ").polyline([(yi, zl + CLIP_LIP_H), (yi + 3, zl + CLIP_LIP_H), (yi, zl + CLIP_LIP_H - 3)]).close() \
        .extrude(END_LIP_L + CLIP_LIP_T + 2).translate((xe - END_LIP_L - 1, 0, 0))
    c = c.cut(pr)
    # strap ear outboard of the side lip (x xo..xo+9, z 110..120, 20 mm above the wheel tyre top z 90), 26 x 4 slot
    ys = STRAP_Y
    c = c.union(box(xo, xo + 9.0, ys - STRAP_W / 2 - 4, ys + STRAP_W / 2 + 4, zp, zl))
    c = c.cut(box(xo + 2.5, xo + 6.5, ys - STRAP_W / 2, ys + STRAP_W / 2, zp - 1, zl + 1))
    for y in CLIP_BOLT_Y:
        c = c.cut(cylz(5.5, zp - 1, zl + 1, X_RAIL, y)).cut(cylz(10.0, zl - CLIP_CBORE_D, zl + 1, X_RAIL, y))
    # 2 lightening windows in the plate (open frame, airflow under the laptop)
    c = c.cut(box(CLIP_X0 + 4, X_RAIL - 8, yo - CLIP_LEN_Y + 6, yo - CLIP_LIP_T - 6, zp - 1, zl + 1))
    return c


def _rot180_about_laptop(w):
    return w.rotate((0, LAPTOP_YC, 0), (0, LAPTOP_YC, 1), 180)


def laptop_clips():
    fr = laptop_clip_FR()
    fl = fr.mirror("YZ")
    return {"FR": fr, "FL": fl, "RL": _rot180_about_laptop(fr), "RR": _rot180_about_laptop(fl)}


def laptop_parts():
    lap = box(-LAPTOP_X, LAPTOP_X, LAPTOP_Y[0], LAPTOP_Y[1], LAPTOP_Z0, LAPTOP_Z0 + LAPTOP_H)
    P = [("laptop_P1_gen7", "owned", lap, "Lenovo ThinkPad P1 Gen 7 354.4x241.2x17.05 (PSREF), lid closed, hinge/exhaust edge +Y", LAPTOP_M)]
    for k, w in laptop_clips().items():
        P.append((f"laptop_clip_{k}", "printed", w, "designed (PETG corner pocket clip, 10 mm plate; R = FR/RL, L = FL/RR)", None))
    yo = LAPTOP_Y[1] + CLIP_PLAY + CLIP_LIP_T + HORN_L
    zl = spec.DECK_Z + CLIP_PLATE_T
    for sx, k in ((1, "FR"), (-1, "FL")):
        xa, xb = sorted((sx * (LAPTOP_X - END_LIP_L), sx * (LAPTOP_X + CLIP_PLAY + CLIP_LIP_T - 4.0)))
        P.append((f"clip_foam_{k}", "owned", box(xa, xb, yo, yo + CLIP_FOAM_T, zl + 1.0, zl + CLIP_LIP_H - 1.0),
                  "10 mm closed-cell foam, adhesive-backed, on the front clip horn (team stock)", 0.001))
    P.append(("laptop_strap", "owned", box(-LAPTOP_X - 9, LAPTOP_X + 9, STRAP_Y - 12.5, STRAP_Y + 12.5, LAPTOP_Z0 + LAPTOP_H, LAPTOP_Z0 + LAPTOP_H + 1.5),
              "25 mm hook-and-loop strap over the lid through the front clip ears (team stock)", 0.01))
    return P


# ------------------------------------------------------------------ lidar + drop-off ToF
def rplidar_c1():
    x, y = LIDAR_XY
    z0 = LIDAR_MOUNT_Z
    base = box(x - 27.8, x + 27.8, y - 27.8, y + 27.8, z0, z0 + 23.1)
    head = cylz(50.0, z0 + 23.1, z0 + 41.3, x, y)
    cable = box(x - 33.8, x - 27.8, y - 6, y + 6, z0 + 3, z0 + 9)
    return base.union(head).union(cable)


LIDAR_HOLES = [(LIDAR_XY[0] + dx, LIDAR_XY[1] + dy) for dx in (-21.5, 21.5) for dy in (-21.5, 21.5)]


STAND_REAR_Z0 = 90.0 + SADDLE_WALL_H["outer_front"] + 0.5     # rear plate sits 0.5 above the front caster block's low wall
STAND_FLANGE = (170.0, 196.0, 110.0, 118.0)                    # y0, y1, z0, z1 on the front end-rail top (laptop at z 120)


def lidar_stand():
    """Rev G: L-foot on the FRONT END RAIL only (independent of the caster): rear plate y 190..196 bolted with 2x M5 into
    the rail +Y face slot (from the front through Ø10 key tunnels) + top flange y 170..196, z 110..118 with 2x M5x12
    button heads into the rail TOP slot at x +-18. Base plate y 196..264.8, hollow column y 229..264.8 (3.8 mm clear of
    the laptop), lidar plate z 150.2..155.2 back over the laptop nose to y 206.2. Rev H: ToF nut slots removed (no cliff
    sensor). 'FWD' 0-deg mark engraved on the column front above the foam."""
    zt = LIDAR_MOUNT_Z
    zp = zt - LIDAR_PLATE_T
    X0, X1 = -27.8, 27.8
    c0 = STAND_COL_Y0
    fy0, fy1, fz0, fz1 = STAND_FLANGE
    s = box(X0, X1, 196, STAND_YF, 90, 100)
    s = s.union(box(X0, X1, 190, 196, STAND_REAR_Z0, fz1))
    s = s.union(box(X0, X1, fy0, fy1, fz0, fz1))
    s = s.union(box(X0, X1, 196, 206, 100, fz1))                    # web: rear plate to base plate (stiff L)
    s = s.union(box(X0, X1, c0, STAND_YF, 100, zp))
    s = s.union(box(X0, X1, LIDAR_XY[1] - 27.8, STAND_YF, zp, zt))
    s = s.cut(box(X0 + 3, X1 - 3, c0 + 4, STAND_YF - 4, 104, zp - 4))
    for x in (-18.0, 18.0):
        s = s.cut(cyly(5.5, 189, 197, x, 100.0)).cut(cyly(10.0, 196.5, STAND_YF + 1, x, 100.0))   # face bolts + key tunnels
        s = s.cut(cylz(5.5, fz0 - 1, fz1 + 1, x, Y_END)).cut(cylz(10.0, fz1 - 3.0, fz1 + 1, x, Y_END))   # top bolts, 5 mm grip
    for hx, hy in LIDAR_HOLES:
        s = s.cut(cylz(2.7, zp - 1, zt + 1, hx, hy))
        if hy > LIDAR_XY[1]:
            s = s.cut(cylz(6.0, 89, zp, hx, hy))
    s = s.cut(box(-27.9, -18, c0 + 7, c0 + 27, 100, zp - 4))          # cable window (lidar USB exits -X)
    try:
        t = cq.Workplane(cq.Plane(origin=(0, STAND_YF, 144.0), xDir=(-1, 0, 0), normal=(0, 1, 0))) \
            .text("FWD", 6.0, -0.8, combine=False, halign="center", valign="center")
        s = s.cut(t)
    except Exception:
        pass
    return s


def foam_pad():
    return box(-27.8, 27.8, STAND_YF, STAND_YF + FOAM_T, 95.0, 135.0)


# ------------------------------------------------------------------ electronics tray (one removable unit)
PERF_X, PERF_Y = (-114.0, -54.0), (-139.0, -39.0)          # perfboard 60 x 100 (cut from team stock)
PERF_HOLES = [(-110.0, -41.5), (-80.0, -135.5), (-57.5, -135.5), (-57.5, -42.5)]
PERF_Z = TRAY_Z0 + TRAY_T + 6.0                              # 119
HDR_X = -109.0                                               # top-entry header column (pins up)
ESP_C = (-86.0, -68.0)
TMC_X = -62.5
TMC_YS = (-58.0, -83.0)                                      # lift, arm (elec rev C: TMC #3 freed)
BNO_C = (-5.0, -38.0)
DRV_O = [(-50.0, -82.0), (-50.0, -112.0)]
BUCK_C = (-12.0, -125.0)
RELAY_C = (-86.0, -155.0)
RELAY_EAR = (RELAY_C[0] + 20.25, RELAY_C[1])
FUSE_MAIN = (-25.0, 35.0, -76.0, -54.0)                      # inline ATC holder, 15 A, in an open cradle
FUSE_ACC = (-60.0, 0.0, -164.0, -142.0)
NOTCH_MAIN = (24.0, 38.0, -90.0, -80.0)                      # open-edge notch: battery lead (fuse + XT60 slide out)
PASS_DRV = (4.0, 14.0, -144.0, -114.0)
MOTOR_LEAD_TIES = ((-40.0, -35.0), (30.0, -35.0), (-25.0, -95.0), (-40.0, -125.0))   # rev H2: zip-tie slot pairs (y +-5)
TRAY_STUDS = {"S1": (-110.0, -180.0, "rear end rail top slot (drop-in T-nut)"),
              "S2": (-12.0, -180.0, "rear end rail top slot (drop-in T-nut)"),
              "S3": (X_MEMBER_B, -28.0, "member B top slot (drop-in T-nut)"),
              "S4": (29.0, -98.0, "tray_support_bracket captive nut (member A)")}
STUD_Z0 = {"S1": 104.5, "S2": 104.5, "S3": 104.5, "S4": 102.5}
COMB_X, COMB_Y, COMB_ZTOP = (-122.0, -116.0), (-139.0, -22.4), 141.0
HDR_Z0 = PERF_Z + 1.6
# Connector register (elec rev C section 10): id, label, type/pins, centre (global), modelled mated size, where/how.
TERM_POCKET = (-78.0, -51.0, -37.2, -24.8)                   # J12 / J13 screw-terminal pocket (front of the tray, clear of stud S3)
CONNECTORS = [
    ("J1", "BATT", "XT60: female on the battery lead (after F1 on the + tab), male on the tray",
     (5.0, -92.25, 117.0), (26.0, 15.5, 8.0), "tray floor beside the right-edge battery notch; plug from +X"),
    ("J2", "ENC-L", "JST-XH 5-pin (latching, ELEC CR) on the tray: ENC_V, GND, A, B, NC", (22.5, -131.1, 119.2), (14.9, 5.8, 12.4),
     "drive bay; motor M+/M- go straight to the DRV8871 screw terminals (no plug)"),
    ("J3", "ENC-R", "JST-XH 5-pin (latching, ELEC CR) on the tray: ENC_V, GND, A, B, NC", (22.5, -113.1, 119.2), (14.9, 5.8, 12.4),
     "drive bay"),
    ("J4M", "LIFT-MOT", "JST-XH 4-pin (latching, ELEC CR) on the tray: 1A, 1B, 2A, 2B (lift NEMA17 at the mast foot)",
     (HDR_X, -128.0, HDR_Z0 + 8.0), (5.8, 12.4, 16.0), "bulkhead column x=-109, TOP ENTRY"),
    ("J4H", "LIFT-HOME", "JST-XH 2-pin (latching, ELEC CR) on the tray: HOME_C, HOME_NC", (HDR_X, -117.0, HDR_Z0 + 8.0), (5.8, 7.4, 16.0),
     "bulkhead column, TOP ENTRY"),
    ("J5", "ARM", "2x8 shrouded keyed box header + 16-way IDC, MAST-16 (arm column)",
     (HDR_X, -98.05, HDR_Z0 + 8.0), (8.9, 27.9, 16.0), "perfboard -X edge, TOP ENTRY"),
    ("J6", "HEAD", "polarized latching 4-pin (Micro-Fit 3.0 2x2 or GX12-4), female on the tray (elec rev C2): +5V_SERVO, GND_SERVO, PWM_PAN, PAN_FB",
     (HDR_X, -62.0, HDR_Z0 + 8.0), (10.0, 10.0, 16.0), "bulkhead column, TOP ENTRY"),
    ("J14", "ARM-MOT", "Dupont 2x2 female on the tray (elec rev C2): 1A, 1B / 2A, 2B (arm stepper phases)",
     (HDR_X, -76.0, HDR_Z0 + 8.0), (5.8, 5.8, 16.0), "bulkhead column, TOP ENTRY"),
    ("J7", "ESTOP", "2-way screw terminal: mast e-stop NC loop (the only e-stop) -> relay coil",
     (HDR_X, -47.25, HDR_Z0 + 5.0), (7.6, 10.2, 10.0), "bulkhead column, screw from above"),
    ("J12", "GRIP-PWR", "XT30 pigtail, female on the tray (elec rev C2): +5V_SERVO, GND_SERVO (20 AWG pair, gripper + elbow servos)",
     (-70.0, -31.0, 118.0), (10.2, 7.6, 10.0), "tray front pocket, XT30 pigtail lies in it"),
]
CONNECTORS_ONBOARD = [
    ("J9", "USB-ESP", "micro-USB on the ESP32-DevKitC -> laptop", (ESP_C[0], ESP_C[1] + 28.0, 136.0),
     "<= 0.5 m data cable, zip-tie anchor on the tray, routed along the RIGHT side rail to the laptop"),
    ("J10", "USB-LIDAR", "RPLIDAR C1 USB -> laptop (not via the tray)", (LIDAR_XY[0] - 31.0, LIDAR_XY[1], LIDAR_MOUNT_Z + 6.0),
     "lidar cable exits -X through the stand cable window, right-angle plug at the laptop"),
    ("J11", "USB-CAM", "head webcam USB -> laptop (not via the tray; down the mast +Y spine)", (-150.0, -40.0, 125.0),
     "passes through the harness drop zone"),
]
HARNESS_IDS = ("J4M", "J4H", "J5", "J6", "J14", "J7")


def tray():
    z0, z1 = TRAY_Z0, TRAY_Z0 + TRAY_T
    t = box(TRAY_X[0], TRAY_X[1], TRAY_Y[0], TRAY_Y[1], z0, z1)
    wall = box(TRAY_X[0], TRAY_X[1], TRAY_Y[0], TRAY_Y[1], z1, z1 + 6).cut(
        box(TRAY_X[0] + 2.4, TRAY_X[1] - 2.4, TRAY_Y[0] + 2.4, TRAY_Y[1] - 2.4, z1, z1 + 6))
    for _, (x, y, _) in TRAY_STUDS.items():                   # rim relief: Ø14 nut-driver socket (rev G: nylocs)
        wall = wall.cut(cylz(22.0, z1, z1 + 7, x, y))
    t = t.union(wall)
    zt = z1
    px0, px1, py0, py1 = TERM_POCKET                          # J12/J13 screw-terminal pocket (2.3 walls, 6 tall)
    t = t.union(box(px0, px1, py0, py1, z1, z1 + 6).cut(box(px0 + 2.3, px1 - 2.3, py0 + 2.3, py1 - 2.3, z1, z1 + 7)))
    for yy in (py0 - 1.5, py1 + 1.5):                         # zip-tie slots either side of the pocket
        t = t.cut(box((px0 + px1) / 2 - 2, (px0 + px1) / 2 + 2, yy - 0.75, yy + 0.75, z0 - 1, z1 + 1))

    def stand(x, y, d=5.5, h=5.0, pilot=2.2):
        return cylz(d, zt, zt + h, x, y).cut(cylz(pilot, zt, zt + h, x, y))
    # --- strain-relief comb (was the bulkhead): 6 mm wall, zip-tie slot pairs per harness, labels on the top edge
    comb = box(COMB_X[0], COMB_X[1], COMB_Y[0], COMB_Y[1], z1, COMB_ZTOP)
    for j, lab, _, (cx, cy, cz), (dx, dy, dz), _ in CONNECTORS:
        if j in HARNESS_IDS:
            for sy in (-1, 1):
                yy = cy + sy * (dy / 2 - 1.0)
                comb = comb.cut(box(COMB_X[0] - 1, COMB_X[1] + 1, yy - 1.0, yy + 1.0, COMB_ZTOP - 9, COMB_ZTOP - 5))
            comb = _engrave(comb, j, None, (sum(COMB_X) / 2, cy, COMB_ZTOP), size=3.0, xdir=(0, 1, 0))
    t = t.union(comb)
    # perfboard bosses Ø6.5 x 6, M3 through + captive nut pocket in the underside
    for x, y in PERF_HOLES:
        t = t.union(cylz(6.5, zt, PERF_Z, x, y))
        t = t.cut(cylz(3.4, z0 - 1, PERF_Z + 1, x, y)).cut(hexz(5.7, z0 - 0.1, z0 + 2.6, x, y))
    bx, by = BNO_C[0] - 12.7, BNO_C[1] - 11.43
    for hx, hy in ((2.54, 2.54), (2.54, 20.32), (22.86, 2.54), (22.86, 20.32)):
        t = t.union(stand(bx + hx, by + hy))
    for ox, oy in DRV_O:
        for hx, hy in ((2.54, 2.54), (17.78, 2.54)):
            t = t.union(stand(ox + hx, oy + hy))
    kx, ky = BUCK_C[0] - 13.65, BUCK_C[1] - 10.0
    for hx, hy in ((2.5, 2.5), (24.8, 17.5)):
        t = t.union(stand(kx + hx, ky + hy, pilot=1.8))
    # main fuse cradle: two 2.4 mm end walls (open top, holder lifts out) + zip-tie slots; accessory fuse zip-tie slots
    fx0, fx1, fy0, fy1 = FUSE_MAIN                    # right end is the tray wall
    t = t.union(box(fx0 - 2.4, fx0, fy0 - 2.4, fy1 + 2.4, z1, z1 + 8))
    t = t.union(box(fx0, fx1, fy0 - 2.4, fy0, z1, z1 + 6)).union(box(fx0, fx1, fy1, fy1 + 2.4, z1, z1 + 6))
    ax0, ax1, ay0, ay1 = FUSE_ACC
    for dx in (-22.0, 22.0):
        for yy in (ay0 - 1.5, ay1 + 1.5):
            t = t.cut(box((ax0 + ax1) / 2 + dx - 2, (ax0 + ax1) / 2 + dx + 2, yy - 0.75, yy + 0.75, z0 - 1, z1 + 1))
    for dx in (-15.0, 15.0):
        t = t.cut(box(5.0 + dx - 2, 5.0 + dx + 2, -101.5, -100.0, z0 - 1, z1 + 1))           # J1 zip-tie slots
    for yy in (-140.0, -122.1, -104.0):                                                      # rev G: J2/J3 cable tie-down slots
        t = t.cut(box(31.0, 35.0, yy - 0.75, yy + 0.75, z0 - 1, z1 + 1))
    # rev H2 (review medium): motor + encoder leads are zip-tied FLAT to the tray underside on their way to the drive
    # pass-through, so nothing hangs into the 21 mm battery tunnel (battery top z 87, tray underside z 110). Positions = the
    # free spots of a clash search (nothing on the tray top or under it within 4 x 7 mm).
    for x, y in MOTOR_LEAD_TIES:
        for yy in (y - 5.0, y + 5.0):
            t = t.cut(box(x - 2.0, x + 2.0, yy - 0.75, yy + 0.75, z0 - 1, z1 + 1))
    # relay-socket ear: M3 + nut pocket underneath
    t = t.cut(cylz(3.4, z0 - 1, z1 + 1, *RELAY_EAR)).cut(hexz(5.7, z0 - 0.1, z0 + 2.6, *RELAY_EAR))
    # cable openings: open-edge battery notch (right edge), drive pass-through
    nx0, nx1, ny0, ny1 = NOTCH_MAIN
    t = t.cut(box(nx0, nx1 + 1, ny0, ny1, z0 - 1, z1 + 7))
    t = t.cut(box(PASS_DRV[0], PASS_DRV[1], PASS_DRV[2], PASS_DRV[3], z0 - 1, z1 + 1))
    # 4 stud holes (Ø5.5): the tray drops over the locked studs, 4 M5 nylocs hold it (rev G)
    for _, (x, y, _) in TRAY_STUDS.items():
        t = t.cut(cylz(5.5, z0 - 1, z1 + 1, x, y))
    # labels
    t = _engrave(t, "J1 BATT", "XY", (5.0, -105.5, z1), size=3.0)
    t = _engrave(t, "POWER OFF BEFORE", "XY", (-38.0, -172.0, z1), size=3.0)
    t = _engrave(t, "UNPLUG J4M J5 J6", "XY", (-38.0, -178.5, z1), size=3.0)
    t = _engrave(t, "UNPLUG J1 WHEN DONE", "XY", (19.0, -180.0, z1), size=2.5)
    t = _engrave(t, "MAIN 15A", "XY", (-38.0, -50.0, z1), size=3.0)
    return t


def tray_support_bracket():
    """PETG L on member A's -X face (1 M5 into its z=100 slot) in the battery-free band y -112..-90.5; its 8 mm flange
    carries stud S4 (M5 set screw locked into a captive nut) under the tray's right edge."""
    y0, y1 = -112.0, -90.5
    xm = X_MEMBER_A - 10.0                                   # member A -X face, x = 82
    b = box(xm - 6, xm, y0, y1, 90, 110).union(box(20, xm, y0, y1, 102, 110))
    g = cq.Workplane("XZ").polyline([(xm - 6, 102), (xm - 26, 102), (xm - 6, 90)]).close().extrude(-(y1 - y0)).translate((0, y0, 0))
    b = b.union(g)
    b = b.cut(cylx(5.5, xm - 7, xm + 1, (y0 + y1) / 2, 100.0)).cut(cylx(10.0, xm - 7, xm - 3, (y0 + y1) / 2, 100.0))
    sx, sy, _ = TRAY_STUDS["S4"]
    b = b.cut(cylz(5.5, 101, 111, sx, sy)).cut(hexz(8.1, 101.9, 106.5, sx, sy))
    return b


def perfboard_assy():
    z = PERF_Z
    b = box(PERF_X[0], PERF_X[1], PERF_Y[0], PERF_Y[1], z, z + 1.6)
    for x, y in PERF_HOLES:
        b = b.cut(cylz(3.2, z - 1, z + 3, x, y))
    zs = z + 1.6
    ex, ey = ESP_C
    for dx in (-12.7, 12.7):
        b = b.union(box(ex + dx - 1.27, ex + dx + 1.27, ey - 24.13, ey + 24.13, zs, zs + 8.5))
    for ty in TMC_YS:
        for dx in (-6.35, 6.35):
            b = b.union(box(TMC_X + dx - 1.27, TMC_X + dx + 1.27, ty - 10.16, ty + 10.16, zs, zs + 8.5))
    return b


ESP_Z = PERF_Z + 1.6 + 8.5 + 2.5


def esp32_board():
    x, y = ESP_C
    zb = ESP_Z
    b = box(x - 13.97, x + 13.97, y - 27.15, y + 27.15, zb, zb + 1.6)
    b = b.union(box(x - 9, x + 9, y - 25.5, y + 2, zb + 1.6, zb + 4.7))
    b = b.union(box(x - 4, x + 4, y + 23, y + 28.5, zb + 1.6, zb + 4.6))
    for dx in (-12.7, 12.7):
        b = b.union(box(x + dx - 1.27, x + dx + 1.27, y - 24.1, y + 24.1, zb - 2.5, zb))
        b = b.union(box(x + dx - 0.4, x + dx + 0.4, y - 24.1, y + 24.1, zb - 8.5, zb - 2.5))
    return b


def tmc_sticks():
    zb = ESP_Z
    sticks = None
    for ty in TMC_YS:
        st = box(TMC_X - 7.62, TMC_X + 7.62, ty - 10.16, ty + 10.16, zb, zb + 1.6)
        for dx in (-6.35, 6.35):
            st = st.union(box(TMC_X + dx - 1.27, TMC_X + dx + 1.27, ty - 10.16, ty + 10.16, zb - 2.5, zb))
            st = st.union(box(TMC_X + dx - 0.4, TMC_X + dx + 0.4, ty - 10.16, ty + 10.16, zb - 8.5, zb - 2.5))
        st = st.union(box(TMC_X - 4.5, TMC_X + 4.5, ty - 4.5, ty + 4.5, zb + 1.6, zb + 6.6))
        sticks = st if sticks is None else sticks.union(st)
    return sticks


def connector_parts():
    out = []
    for j, lab, typ, (cx, cy, cz), (dx, dy, dz), where in CONNECTORS:
        w = box(cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, cz - dz / 2, cz + dz / 2)
        m = 0.008 if lab == "BATT" else (0.004 if "terminal" in typ else 0.003)
        out.append((f"conn_{j}_{lab}", "bought", w, f"{typ} (mated pair; team stock ASSUMED) - {where}", m))
    return out


def stud_parts():
    out = []
    for k, (x, y, into) in TRAY_STUDS.items():
        out.append((f"tray_stud_{k}", "owned", cylz(5.0, STUD_Z0[k], STUD_Z0[k] + 16.0, x, y),
                     f"M5x16 set screw locked (threadlocker) into {into}", 0.003))
        out.append((f"tray_nut_{k}", "owned", hexz(8.0, 113.0, 118.0, x, y).cut(cylz(5.0, 112, 119, x, y)),
                     "M5 nyloc nut (8 mm AF) + M5 washer, 8 mm nut driver (rev G: vibration-locked, no finger clearance needed)", 0.003))
    return out


TRAY_UNIT = ("electronics_tray", "perfboard_with_sockets", "esp32_devkitc_v4", "tmc2209_stepsticks_x2",
             "drv8871_0", "drv8871_1", "bno085", "buck_dfr1015", "relay_socket", "relay_iso_mini_40A", "fuse_holder_acc",
             "fuse_holder_main")


def electronics_parts():
    z0 = TRAY_Z0 + TRAY_T
    P = [("electronics_tray", "printed", tray(), "designed (tray + strain-relief comb; no e-stop pedestal, rev F)", None),
         ("tray_support_bracket", "printed", tray_support_bracket(), "designed (PETG, frame side, stays on the robot)", None)]
    P.append(("perfboard_with_sockets", "bought", perfboard_assy(),
              "FR4 perfboard 2.54 pitch cut to 60x100 + 2x19 and 6x 1x8 female headers (generic)", 0.022))
    P.append(("esp32_devkitc_v4", "bought", esp32_board(), "Espressif ESP32-DevKitC V4 27.94x54.3 (docs.espressif.com)", 0.010))
    P.append(("tmc2209_stepsticks_x2", "bought", tmc_sticks(), "TMC2209 StepStick 15.24x20.32 + heatsink (lift, arm)", 0.008))
    for i, (ox, oy) in enumerate(DRV_O):
        P.append((f"drv8871_{i}", "vendor-model", placed(vendor("drv8871"), [], (ox, oy, z0 + 5.0)),
                  "vendor/adafruit_3190_drv8871.step (rev G / ELEC CR: 75 kOhm fitted in parallel with ILIM on day 0 -> 2.99 A)", 0.004))
    P.append(("bno085", "vendor-model", placed(vendor("bno085"), [], (BNO_C[0] - 12.7, BNO_C[1] - 11.43, z0 + 5.0)),
              "vendor/adafruit_4754_bno085.step", 0.003))
    bk = box(BUCK_C[0] - 13.65, BUCK_C[0] + 13.65, BUCK_C[1] - 10, BUCK_C[1] + 10, z0 + 5, z0 + 6.6)
    bk = bk.union(box(BUCK_C[0] - 6, BUCK_C[0] + 6, BUCK_C[1] - 6, BUCK_C[1] + 6, z0 + 6.6, z0 + 11.6))
    for hx, hy in ((2.5, 2.5), (24.8, 17.5)):
        bk = bk.cut(cylz(2.0, z0, z0 + 8, BUCK_C[0] - 13.65 + hx, BUCK_C[1] - 10 + hy))
    P.append(("buck_dfr1015", "bought", bk, "DFRobot DFR1015 buck 27.3x20, 2x Ø2 holes", 0.005))
    rx, ry = RELAY_C
    sock = box(rx - 15.5, rx + 15.5, ry - 15.5, ry + 15.5, z0, z0 + 20)
    sock = sock.union(box(rx + 15.5, rx + 25, ry - 5, ry + 5, z0, z0 + 3)).cut(cylz(3.4, z0 - 1, z0 + 4, *RELAY_EAR))
    rel = box(rx - 14.25, rx + 14.25, ry - 14.25, ry + 14.25, z0 + 20, z0 + 45.5)
    P.append(("relay_socket", "bought", sock, "ISO mini relay socket with side mounting ear ~31x31x20 (estimate)", 0.015))
    P.append(("relay_iso_mini_40A", "bought", rel, "ISO mini 40 A relay 28.5x28.5x25.5", 0.025))
    a = FUSE_ACC
    P.append(("fuse_holder_acc", "bought", box(a[0], a[1], a[2], a[3], z0, z0 + 14),
              "inline ATC blade fuse holder ~60x22x14 (accessory branch, 5 A)", 0.015))
    f = FUSE_MAIN
    P.append(("fuse_holder_main", "bought", box(f[0] + 0.2, f[1] - 0.2, f[2] + 0.2, f[3] - 0.2, z0, z0 + 14),
              "inline ATC blade fuse holder ~60x22x14, 15 A main (in the battery + lead, sits in the tray cradle)", 0.015))
    P += connector_parts()
    P += stud_parts()
    return P




# ------------------------------------------------------------------ basket = owned bin on a pull-out DRAWER (rev H)
# Drawer: one printed PETG sled (printed upside down, no supports) on the rail tops, pulled out REARWARD by hand.
#  guide + anti-lift : T-key under the sled in the right side rail's TOP slot (x 165), slid in from the open rail end y -190;
#                      2.0 mm vertical play under the slot lips (lets the detent ridges lift out)
#  closed stop       : lip under the sled's rear overhang bears on the rail end faces (y -190)  -> positive, metal
#  detent            : two RIGID 90-deg ridges under the sled drop into the rear end rail's TOP slot V (y -180); to open,
#                      the sled must ride 1.5 mm up the V flank against its own + the load's weight (no spring, no wear part)
#  open stop         : bolt-on tab under the sled front hits the rear end rail's front face (y -170) after 126 mm
#  handle            : finger lip under the rear edge (y -206..-202)
# Rev H: bin moved 40 mm toward the arm side (x 85..325) so the arm's reachable drop span x 130..250 sits inside it with
# >= 42 mm to either wall (basket_sim: 0/300 items lost vs 17/300 at x 45..285); the robot's +X extent is set by the stowed
# arm spine (x 407), so the footprint does not grow.
BIN = dict(x=(85.0, 325.0), y=(-200.0, -30.0), z=(114.0, 204.0), wall=2.5)       # owned bin <= 240 x 170 x 90 (ASSUMED)
SLED = dict(x=(82.0, 328.0), y=(-206.0, -30.0), z=(110.0, 114.0))
SLED_RIBS_Y, SLED_RIB_X, SLED_RIB_W, SLED_RIB_Z0 = (-50.0, -115.0, -185.0), (178.0, 326.0), 6.0, 96.0   # ribs under the outboard part
LIP_STOP_Y, LIP_HANDLE_Y, LIP_Z0 = (-194.0, -190.0), (-206.0, -202.0), 100.0
KEY = dict(x=165.0, y=(-200.0, -34.0), neck_w=5.6, neck_z=(106.2, 110.0), flange_w=9.6, flange_z=(104.2, 106.2))
RIDGES_X, RIDGE_LEN, RIDGE_H, RIDGE_Y = (95.0, 135.0), 16.0, 1.5, -180.0
V_DEPTH = 1.5                                            # V-slot entry chamfer depth the ridge must climb (lift to open)
TAB = dict(x=(106.0, 122.0), y=(-44.0, -32.0), z=(96.0, 110.0), screws=((110.0, -38.0), (118.0, -38.0)))
DRAWER_TRAVEL = TAB["y"][0] + 170.0                     # 126 mm: tab rear face reaches the end rail front face
DIVIDERS_X = ()                                          # final close-out CR-MECH8: divider deleted (it sat under drop point 1, item x ~145);
                                                         # mechanisms.md rev B: 30/30 orders, 0 basket losses with no divider + drops 0.05/0.11/0.17
DIV_SCREW_DX, DIV_SCREW_Y, DIV_T, DIV_TOP = 6.0, (-60.0, -170.0), 2.4, 196.0
BIN_SCREWS = ((166.0, -60.0), (166.0, -170.0), (300.0, -60.0), (300.0, -170.0))   # 4x M3x8 + fender washer through the bin floor (CR-MECH8: the 2 ex-divider screws)


def drawer_sled():
    (x0, x1), (y0, y1), (z0, z1) = SLED["x"], SLED["y"], SLED["z"]
    s = box(x0, x1, y0, y1, z0, z1)
    kx = KEY["x"]
    for ya, yb in (LIP_STOP_Y, LIP_HANDLE_Y):                                          # stop lip + finger-pull lip
        s = s.union(box(x0, x1, ya, yb, LIP_Z0, z0).cut(box(kx - 4.0, kx + 4.0, ya - 1, yb + 1, LIP_Z0 - 1, z0)))
    for ry in SLED_RIBS_Y:                                                             # 6 x 14 ribs, outboard of the side rail
        s = s.union(box(SLED_RIB_X[0], SLED_RIB_X[1], ry - SLED_RIB_W / 2, ry + SLED_RIB_W / 2, SLED_RIB_Z0, z0))
    # T-key: neck through the 6.2 slot opening, flange with 45-deg shoulders (print overhang + seats under the lips)
    (ky0, ky1) = KEY["y"]
    s = s.union(box(kx - KEY["neck_w"] / 2, kx + KEY["neck_w"] / 2, ky0, ky1, KEY["flange_z"][1], z0))
    fz0, fz1 = KEY["flange_z"]
    fl = cq.Workplane("XZ").polyline([(kx - KEY["flange_w"] / 2, fz0), (kx + KEY["flange_w"] / 2, fz0),
                                      (kx + KEY["neck_w"] / 2, fz1), (kx - KEY["neck_w"] / 2, fz1)]).close() \
        .extrude(-(ky1 - 2.0 - (ky0 + 2.0))).translate((0, ky0 + 2.0, 0))
    s = s.union(fl).union(box(kx - KEY["neck_w"] / 2, kx + KEY["neck_w"] / 2, ky0, ky1, fz0, fz1))
    # rigid detent ridges (90 deg, apex 1.5 mm below the sled = the V-slot entry chamfer depth; climbing out lifts the sled 1.5 mm)
    for rx in RIDGES_X:
        r = cq.Workplane("YZ").polyline([(RIDGE_Y - RIDGE_H, z0), (RIDGE_Y + RIDGE_H, z0), (RIDGE_Y, z0 - RIDGE_H)]).close() \
            .extrude(RIDGE_LEN).translate((rx - RIDGE_LEN / 2, 0, 0))
        s = s.union(r)
    # stop-tab screws: M3 counterbored from the plate top (heads under the bin floor)
    for x, y in TAB["screws"]:
        s = s.cut(cylz(3.4, z0 - 1, z1 + 1, x, y)).cut(cylz(6.2, z1 - 2.0, z1 + 1, x, y))
    # divider + bin screws: M3 hex nuts dropped into pockets on the plate top (no through hole: an M3x8 ends at the pocket floor)
    for x, y in [(xd + DIV_SCREW_DX, y) for xd in DIVIDERS_X for y in DIV_SCREW_Y] + list(BIN_SCREWS):
        s = s.cut(hexz(5.7, z1 - 2.6, z1 + 1, x, y))
    return s


def drawer_stop_tab():
    (x0, x1), (y0, y1), (z0, z1) = TAB["x"], TAB["y"], TAB["z"]
    t = box(x0, x1, y0, y1, z0, z1)
    for x, y in TAB["screws"]:
        t = t.cut(cylz(3.4, z0 + 2.0, z1 + 1, x, y)).cut(hexz(5.7, z1 - 7.0, z1 - 4.4, x, y))
        t = t.cut(box(x - 2.85, x + 2.85, y, y1 + 1, z1 - 7.0, z1 - 4.4))          # side-entry nut slot (front face)
    return t


def basket_divider(xd):
    (by0, by1), bz0 = BIN["y"], BIN["z"][0] + BIN["wall"]
    w = BIN["wall"]
    d = box(xd - DIV_T / 2, xd + DIV_T / 2, by0 + w + 0.5, by1 - w - 0.5, bz0, DIV_TOP)
    d = d.union(box(xd - DIV_T / 2, xd + DIV_SCREW_DX + 5.0, by0 + w + 0.5, by1 - w - 0.5, bz0, bz0 + 3.0))
    for y in DIV_SCREW_Y:
        d = d.cut(cylz(3.4, bz0 - 1, bz0 + 4, xd + DIV_SCREW_DX, y))
    return d


def storage_bin():
    (x0, x1), (y0, y1), (z0, z1), w = BIN["x"], BIN["y"], BIN["z"], BIN["wall"]
    b = box(x0, x1, y0, y1, z0, z1).cut(box(x0 + w, x1 - w, y0 + w, y1 - w, z0 + w, z1 + 1))
    for x, y in [(xd + DIV_SCREW_DX, y) for xd in DIVIDERS_X for y in DIV_SCREW_Y] + list(BIN_SCREWS):
        b = b.cut(cylz(3.4, z0 - 1, z0 + w + 1, x, y))
    return b


DRAWER_NAMES = ("drawer_sled", "drawer_stop_tab", "storage_bin") + tuple(f"basket_divider_{i + 1}" for i in range(len(DIVIDERS_X)))


def drawer_parts(travel=0.0):
    """Moving drawer unit (sled, tab, bin, dividers) shifted by -travel in Y (0 = closed, DRAWER_TRAVEL = open)."""
    P = [("drawer_sled", "printed", drawer_sled(), "designed (PETG sled: T-key, rigid detent ridges, stop + finger lips, rev H)", None),
         ("drawer_stop_tab", "printed", drawer_stop_tab(), "designed (PETG, 2x M3x12 from the sled top, rev H)", None),
         ("storage_bin", "owned", storage_bin(), "owned plastic bin <= 240x170x90 (ASSUMED), 4 M3 holes drilled (2 via the divider foot, 2 with fender washers); NOT printed", 0.30)]
    for i, xd in enumerate(DIVIDERS_X):
        P.append((f"basket_divider_{i + 1}", "printed", basket_divider(xd), "designed (PLA divider, 2x M3x8 through the bin floor into sled nuts, rev H)", None))
    if travel:
        P = [(n, pv, w.translate((0, -travel, 0)), s_, m) for n, pv, w, s_, m in P]
    return P


# ------------------------------------------------------------------ assembly
def _all(pose=None):
    P = []
    P += frame_parts()
    P += brackets()
    P += root_plates()
    P += drive_parts()
    P += casters()
    P += battery_parts()
    P += laptop_parts()
    P.append(("rplidar_c1", "bought", rplidar_c1(), "Slamtec RPLIDAR C1 datasheet (55.6x55.6x41.3, 110 g)", 0.110))
    P.append(("lidar_stand", "printed", lidar_stand(), "designed (PETG, L-foot on the front end rail, rev G; ToF slots removed rev H)", None))
    P.append(("crash_foam_10mm", "owned", foam_pad(), "10 mm closed-cell foam strip, adhesive-backed (team stock)", 0.004))
    P += electronics_parts()
    P += drawer_parts(0.0)
    return P


_CACHE = {}


def _parts_full():
    if "p" not in _CACHE:
        _CACHE["p"] = _all()
    return _CACHE["p"]


def parts(pose=spec.DEFAULT_POSE):
    return [(n, prov, w) for n, prov, w, _, _ in _parts_full()]


COLORS = {"bought": C_BOUGHT, "owned": C_OWNED, "printed": C_PRINTED, "vendor-model": C_DARK}


def _is_alu(n):
    return ("rail" in n or (n.startswith("member_") and "plate" not in n) or "corner_bracket" in n or n.startswith("mast_stub"))


def build(pose=spec.DEFAULT_POSE):
    a = cq.Assembly(name=NAME)
    for n, prov, w, src, _ in _parts_full():
        a.add(w, name=f"{NAME}/{n}", color=C_ALU if _is_alu(n) else COLORS[prov])
    return a


# print orientation (rotation applied before dropping onto the bed) and STL de-duplication
PRINT_ROT = {
    "motor_bracket_R": [((0, 1, 0), 90)], "motor_bracket_L": [((0, 1, 0), -90)],
    "caster_block_F": [], "corner_caster_block_R": [], "corner_caster_block_L": [],
    "drawer_sled": [((1, 0, 0), 180)], "drawer_stop_tab": [((1, 0, 0), 180)], "basket_divider_1": [((0, 1, 0), 90)],
    "battery_cradle": [], "member_root_plate_A": [], "member_root_plate_B": [],
    "laptop_clip_FR": [], "laptop_clip_FL": [], "laptop_clip_RL": [], "laptop_clip_RR": [],
    "lidar_stand": [((0, 1, 0), 90)],
    "electronics_tray": [], "tray_support_bracket": [((1, 0, 0), 180)],
}
STL_COPIES = {"laptop_clip_RL": "laptop_clip_FR", "laptop_clip_RR": "laptop_clip_FL",
              "member_root_plate_B": "member_root_plate_A"}
PRINT_ORIENT_TXT = {
    "motor_bracket": "plate face DOWN (spot-faces on the bed), 100 % infill, 6 perimeters; never on edge",
    "caster_block": "as installed, body down / saddle walls up (channel up); nut slots bridge 8 mm; no supports",
    "battery_cradle": "floor down, 5 walls",
    "member_root_plate": "flat",
    "laptop_clip": "plate down (lips and horn up)",
    "lidar_stand": "on its -X side face (column, foot and plate print in-layer for front-crash bending)",
    "corner_caster_block": "as installed (caster face down on the bed); nut slots bridge 8 mm; no supports",
    "drawer_sled": "UPSIDE DOWN: plate top face on the bed, key / lips / ridges grow up (45-deg key shoulders); no supports. FIRST print a 25 mm key coupon (slicer cut of the key end) and try it in a V-slot offcut; write 'DO NOT LEAN' on the sled lip",
    "electronics_tray": "floor down",
    "tray_support_bracket": "flange down",
    "drawer_stop_tab": "screw face down; no supports",
    "basket_divider": "flat on its side (foot up); no supports",
}
PRINT_HOURS = {"motor_bracket": 1.6, "member_root_plate": 0.4, "battery_cradle": 5.0, "electronics_tray": 3.5,
               "tray_support_bracket": 0.3, "lidar_stand": 2.0, "laptop_clip": 1.1,
               "caster_block": 2.0, "corner_caster_block": 2.5, "drawer_sled": 4.5, "drawer_stop_tab": 0.3, "basket_divider": 1.2}
# rev G print order: motor bracket first (depends only on the 6x M3 / 31 PCD pattern), battery cradle only after a motor is
# offered up beside the battery, caster blocks after measuring the casters, skids last.
PRINT_QUEUE = ["motor_bracket", "member_root_plate", "electronics_tray", "tray_support_bracket", "lidar_stand",
               "laptop_clip", "battery_cradle", "corner_caster_block", "caster_block", "drawer_sled", "drawer_stop_tab", "basket_divider"]
SPARES = {"motor_bracket_R": 1, "motor_bracket_L": 1, "laptop_clip_FR": 1, "laptop_clip_FL": 1, "drawer_stop_tab": 1}


def _family(n):
    for k in PRINT_QUEUE:
        if n.startswith(k):
            return k
    return n


def material(n):
    for k, f in PETG_PARTS.items():
        if n.startswith(k):
            return "PETG", RHO_PETG, f
    return "PLA", RHO_PLA, (INFILL_THIN if n.startswith(THIN_WALL_PARTS) else INFILL_NOMINAL)


def infill(n):
    return material(n)[2]


def printed_dict():
    """Unique STLs only (diagonal clips and root plate B are copies of another STL)."""
    out = {}
    for n, prov, w, _, _ in _parts_full():
        if prov == "printed" and n not in STL_COPIES:
            out[n] = to_print(w, PRINT_ROT[n])
    return out


def _mass_and_cg(n, w, m, nominal=False):
    s = w.val()
    if m is None:
        _, rho, f = material(n)
        m = s.Volume() * rho * (INFILL_NOMINAL if nominal else f)
    try:
        c = cq.Shape.centerOfMass(s)
    except Exception:
        c = s.Center()
    return m, (c.x, c.y, c.z)


LUMPED = [("fasteners_tnuts_lumped", 0.22, (0.0, -10.0, 92.0), "estimate: ~55 M5 T-nut+SHCS sets @3 g + M3/M2.5 hardware + washers + 4 fender washers"),
          ("wiring_harness_lumped", 0.17, (-30.0, -100.0, 100.0), "estimate: 14/18/22 AWG power + signal wiring + IDC sockets")]


# ------------------------------------------------------------------ stability
def _dist_in(p, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    return (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / math.hypot(ex, ey)


def _upper_masses(pose):
    """Upper-body masses. Head and arm from their current reports when present; mast 1.4 kg (estimate); lift per
    decision_lift: carriage 0.40 kg at z_arm, lift NEMA17 0.28 kg fixed at the mast foot (-148, -157, 240)."""
    E = spec.MASS_EST
    z, reach = pose["z_arm"], pose["reach"]
    head_m, head_cg = E["head"], (-162.0, -137.7, 1170.4)
    arm_m, arm_cg_x0 = E["arm_carriage"] + E["arm_moving"], 65.7
    arm_reach0 = spec.DEFAULT_POSE["reach"]
    try:
        h = json.load(open(os.path.join(OUT, "head_report.json")))
        head_cg = tuple(h["cg_global_mm"]); head_m = max(float(h["total_mass_kg"]), 0.8)
    except Exception:
        pass
    try:
        a = json.load(open(os.path.join(OUT, "arm_report.json")))
        arm_cg_x0 = a["cg_global_mm"][0]; arm_m = max(float(a["total_mass_kg"]), arm_m)
    except Exception:
        pass
    m_mov = E["arm_moving"]
    arm_x = arm_cg_x0 + m_mov / arm_m * (reach - arm_reach0)
    tcp = (spec.TCP_RETRACTED_X + reach, spec.ARM_Y, z)
    return [("mast (2040 x 1000 + foot hardware + TR8 screw) 1.4 kg estimate", 1.4, (-165.0, -112.0, 560.0)),
            ("lift carriage 0.40 kg (decision_lift)", 0.40, (-150.0, -112.0, z)),
            ("lift NEMA17 at the mast foot 0.28 kg (decision_lift)", 0.28, (-148.0, -157.0, 240.0)),
            ("arm (fixed + moving)", arm_m, (arm_x, spec.ARM_Y, z)),
            ("payload 0.5 kg at TCP", E["payload"], tcp),
            ("head", head_m, head_cg)]


def _support_loads(M, cg):
    """Rev H static loads (N) on the 4-point stance: wheels (+-190, 0) + rear corner casters at their INWARD contact
    (+-150, -170); front caster 11 mm up. Fore-aft by moments about the wheel axis; left/right split with the same
    lateral ratio for both pairs (the stance is statically indeterminate; compliant tyres share it)."""
    W = M * 9.81
    yc = CC_Y + CASTER_TRAIL
    Fc = W * cg[1] / yc if cg[1] < 0 else 0.0
    Fw = W - Fc
    k = W * cg[0] / (spec.WHEEL_CX * Fw + CC_X * Fc)
    return dict(rear_caster_R_N=round(Fc * (1 + k) / 2, 1), rear_caster_L_N=round(Fc * (1 - k) / 2, 1),
                wheel_R_N=round(Fw * (1 + k) / 2, 1), wheel_L_N=round(Fw * (1 - k) / 2, 1),
                rear_caster_N=round(max(Fc * (1 + k) / 2, Fc * (1 - k) / 2), 1))


def stability(base_M, base_cg):
    yf, yb = CASTER_YF - CASTER_TRAIL, CC_Y + CASTER_TRAIL     # contacts pulled inward by the trail (worst case)
    wx = spec.WHEEL_CX
    poly = [(wx, 0.0), (0.0, yf), (-wx, 0.0), (-CC_X, yb), (CC_X, yb)]
    names = ["R wheel - front caster", "front caster - L wheel", "L wheel - L rear corner caster",
             "rear edge (corner casters)", "R rear corner caster - R wheel"]
    edges = [dict(edge=names[i], a=poly[i], b=poly[(i + 1) % 5]) for i in range(5)]
    out = dict(contacts_mm=dict(wheels=[[wx, 0, 0], [-wx, 0, 0]],
                                caster_swivel_axes=[[0, CASTER_YF, 0], [CC_X, CC_Y, 0], [-CC_X, CC_Y, 0]],
                                caster_contacts_used=[[0, yf, 0], [CC_X, yb, 0], [-CC_X, yb, 0]]),
               support_polygon=("PENTAGON of wheels + rear corner casters + front catch caster, casters at the INWARD trail "
                                "position (worst case). Statically the robot stands on 4 points (wheels + 2 rear corner "
                                "casters; ~1 mm of rock taken by the compliant tyres); the front caster is a catch wheel "
                                "%.0f mm off the floor (rock %.2f deg)." % (FRONT_CASTER_LIFT, math.degrees(math.atan2(FRONT_CASTER_LIFT, yf)))),
               edges=edges, base_only_cg_mm=base_cg, base_mass_kg=round(base_M, 3), by_pose={})
    for pname, pose in (("DEFAULT_POSE", spec.DEFAULT_POSE), ("POSE_STOW", spec.POSE_STOW), ("POSE_HIGH_REACH", spec.POSE_HIGH_REACH)):
        items = [("base (this report)", base_M, tuple(base_cg))] + _upper_masses(pose)
        M = sum(m for _, m, _ in items)
        cg = tuple(sum(m * c[k] for _, m, c in items) / M for k in range(3))
        margins = []
        for e in edges:
            d = _dist_in(cg[:2], e["a"], e["b"])
            margins.append(dict(edge=e["edge"], margin_mm=round(d, 1),
                                lateral_accel_to_tip_g=round(d / cg[2], 3) if d > 0 else 0.0,
                                equiv_tilt_deg=round(math.degrees(math.atan2(d, cg[2])), 1)))
        worst = min(margins, key=lambda m: m["margin_mm"])
        a_rock = -cg[1] / cg[2] if cg[1] < 0 else 0.0
        out["by_pose"][pname] = dict(mass_kg=round(M, 3), cg_mm=[round(v, 1) for v in cg], edge_margins=margins,
                                     rock_forward=dict(decel_to_lift_rear_casters_g=round(a_rock, 3),
                                                       decel_to_lift_rear_casters_m_s2=round(a_rock * 9.81, 2),
                                                       rock_angle_deg=round(math.degrees(math.atan2(FRONT_CASTER_LIFT, yf)), 2),
                                                       nav2_decel_cap_m_s2=0.5, ok=a_rock * 9.81 > 0.5),
                                     worst_edge=worst["edge"], worst_margin_mm=worst["margin_mm"],
                                     static_on_rear_casters=cg[1] < 0.0, support_loads=_support_loads(M, cg),
                                     items=[dict(name=n, kg=m, cg=[round(v, 1) for v in c]) for n, m, c in items])
    out["note"] = ("No counterweight, no skids (rev H): the rear corner casters ARE the rear support (sim_dynamics rev2: tip force "
                   "15.8 N empty / 18.0 N with 4 kg in the basket at high reach, 0/260 pushes tipped, same geometry as here). "
                   "Mast 1.4 kg (estimate), lift per decision_lift, head/arm from their current reports.")
    return out


def tip_forces(stab):
    """Rev H2 (review high #2): horizontal push AT THE TCP that tips the robot about each support edge, from the CAD masses:
    F = M g d / z_tcp (same closed form as dynamics rev2: 15.8 N at high reach, spec: no tip under 10 N at the TCP, any
    direction). The mast-top push (z 1166) is listed for information only (nothing pushes there in normal use)."""
    rows, mins = {}, []
    P_ = {"DEFAULT_POSE": spec.DEFAULT_POSE, "POSE_STOW": spec.POSE_STOW, "POSE_HIGH_REACH": spec.POSE_HIGH_REACH}
    for k, v in stab["by_pose"].items():
        M, zt = v["mass_kg"], P_[k]["z_arm"]
        per = {e["edge"]: round(M * 9.81 * e["margin_mm"] / zt, 1) for e in v["edge_margins"]}
        f_tcp = min(per.values())
        rows[k] = dict(worst_edge=v["worst_edge"], margin_mm=v["worst_margin_mm"], push_at_tcp_by_edge_N=per, push_at_tcp_min_N=f_tcp,
                       info_push_at_mast_top_N=round(M * 9.81 * v["worst_margin_mm"] / 1166.0, 1))
        mins.append(f_tcp)
    return dict(by_pose=rows, summary=dict(min_push_at_tcp_N=round(min(mins), 1), required_N=10.0, sim_design_value_N=15.8,
                                           ok=min(mins) >= 15.0, arm_push_cap_N=6.0))


def high_centering(M, cg):
    """Rev G (guide 'high' item): which 3 points carry the rigid chassis with one caster on an obstacle of height h.
    Contacts: wheels y 0; casters at swivel axis -/+ trail (forward travel: front 160, rear corner casters -210;
    reversing: 200 / -170). Both rear corner casters meet a square obstacle together (worst case).
    Front caster bottom is `lift` above the floor on level ground. Hand calculation, rigid chassis, no compliance."""
    g = 9.81
    W = M * g

    def case(h, lift, yF, yR, which):
        if which == "front":
            lift_w = max(0.0, (h - lift) * (0.0 - yR) / (yF - yR))
            frac = (cg[1] - yR) / (0.0 - yR)                     # CG rise share while pivoting about the rear contact
        else:
            z0 = h + (-lift - h) * (0.0 - yR) / (yF - yR)
            lift_w = max(0.0, z0)
            frac = (yF - cg[1]) / (yF - 0.0)
        E = W * lift_w / 1000.0 * frac
        v = math.sqrt(2 * E / M) if E > 0 else 0.0
        return dict(wheel_lift_mm=round(lift_w, 2), energy_to_coast_J=round(E, 3), min_coast_speed_m_s=round(v, 3))
    out = dict(method="rigid chassis, hand calc (not simulated); contacts per caster trail; energy = W x wheel lift x CG "
                      "share, KE = 0.5 m v^2", mass_kg=round(M, 2), cg_y_mm=round(cg[1], 1), by_lift={})
    for lift in (FRONT_CASTER_LIFT_FALLBACK, FRONT_CASTER_LIFT):
        cases = {}
        for direction, yF, yR in (("forward", CASTER_YF - CASTER_TRAIL, CASTER_YB - CASTER_TRAIL),
                                  ("reverse", CASTER_YF + CASTER_TRAIL, CASTER_YB + CASTER_TRAIL)):
            for name, h in (("threshold_13", spec.TERRAIN_REQ["threshold_mm"]), ("elevator_step_10", 10.0),
                            ("lip_6", spec.TERRAIN_REQ["vertical_lip_mm"])):
                for which in ("front", "rear"):
                    cases[f"{direction}/{which}_caster_on_{name}"] = case(h, lift, yF, yR, which)
        worst_fwd = max(v["wheel_lift_mm"] for k, v in cases.items() if k.startswith("forward"))
        out["by_lift"][f"lift_{lift:.0f}mm"] = dict(cases=cases, worst_forward_wheel_lift_mm=worst_fwd,
                                                    rear_on_13_zero_lift_needs_lift_mm=round(13.0 * (CASTER_YF - CASTER_TRAIL - (CASTER_YB - CASTER_TRAIL)) / (0 - (CASTER_YB - CASTER_TRAIL)) - 13.0, 1))
    sel = out["by_lift"][f"lift_{FRONT_CASTER_LIFT:.0f}mm"]["cases"]
    fwd_max_v = max(v["min_coast_speed_m_s"] for k, v in sel.items() if k.startswith("forward"))
    out["verdict"] = ("lift %.0f mm: forward crossings leave at most %.2f mm wheel lift (front caster on the 13 mm "
                      "threshold), carried by momentum above %.2f m/s; rear caster on 13 mm and every 10 / 6 mm case: wheels "
                      "stay down. REVERSING over a threshold still lifts the wheels (see reverse/* cases): Nav2 must cross "
                      "thresholds forward at the frozen 0.30 m/s (rev H2: one speed for thresholds, lips and the elevator), no turning within 0.3 m. Lift 2 mm (rev F) beached: see "
                      "lift_2mm." % (FRONT_CASTER_LIFT,
                                     max(v["wheel_lift_mm"] for k, v in sel.items() if k.startswith("forward")), fwd_max_v))
    out["test"] = "T2 on day 1 with the bare ballasted base: 10/10 forward crossings of a 13 mm bevel and a 10 mm step at 0.30 m/s + the elevator mock-up recipe. Fail -> first the 2 mm front caster block (fallback STL, print only then), then the Stretch layout (axle back to y ~ -110, single front caster)."
    return out


def tray_unit_names():
    return set(TRAY_UNIT) | {f"conn_{c[0]}_{c[1]}" for c in CONNECTORS} | {f"tray_nut_{k}" for k in TRAY_STUDS}


def tray_unit_assembly():
    names = tray_unit_names()
    a = cq.Assembly(name="base_tray_unit")
    for n, prov, w, src, _ in _parts_full():
        if n in names:
            a.add(w, name=f"{NAME}/{n}", color=COLORS[prov])
    return a


def subset_assembly(name, pred):
    a = cq.Assembly(name=name)
    for n, prov, w, src, _ in _parts_full():
        if pred(n, w):
            a.add(w, name=f"{NAME}/{n}", color=C_ALU if _is_alu(n) else COLORS[prov])
    return a


def joints_json(P):
    mx, my = spec.MAST_AXIS_XY
    return dict(
        subsystem=NAME, frame="global (spec.py): X right/arm side, Y forward, Z up, mm, origin on the floor under the axle",
        joints=dict(
            z_arm=dict(type="prismatic", axis=[0, 0, 1], origin=[spec.CARRIAGE_FACE_X, spec.ARM_Y, 0.0],
                       range=[spec.Z_ARM_MIN, spec.Z_ARM_MAX], parts=[]),
            reach=dict(type="prismatic", axis=[1, 0, 0], origin=[spec.TCP_RETRACTED_X, spec.ARM_Y, "z_arm"],
                       range=[0.0, spec.REACH_MAX], parent="z_arm", parts=[]),
            pan_deg=dict(type="revolute", axis=[0, 0, 1], origin=[mx, my, spec.HEAD_BASE_Z], range=list(spec.PAN_RANGE_DEG), parts=[]),
            tilt_deg=dict(type="revolute", axis=[0, 1, 0], origin="head subsystem (fixed tilt in the current head decision)",
                          parent="pan_deg", range=list(spec.TILT_RANGE_DEG), parts=[]),
            grip_open=dict(type="scalar 0..1", origin="arm subsystem", parent="reach", parts=[])),
        wheel_joints=dict(
            wheel_left_joint=dict(type="continuous", axis=[1, 0, 0], origin=[-spec.WHEEL_CX, 0.0, spec.AXLE_Z],
                                  radius_mm=spec.WHEEL_D / 2, parts=[f"{NAME}/wheel_L", f"{NAME}/hub_L"]),
            wheel_right_joint=dict(type="continuous", axis=[1, 0, 0], origin=[spec.WHEEL_CX, 0.0, spec.AXLE_Z],
                                   radius_mm=spec.WHEEL_D / 2, parts=[f"{NAME}/wheel_R", f"{NAME}/hub_R"]),
            note="driven wheels (CONTRACT: 2 wheel joints); separation 380 mm, radius 45 mm"),
        passive_joints=dict(
            caster_swivel_F=dict(type="revolute (free)", axis=[0, 0, 1], origin=[0.0, CASTER_YF, 0.0], parts=[f"{NAME}/caster_F"]),
            caster_swivel_RR=dict(type="revolute (free)", axis=[0, 0, 1], origin=[CC_X, CC_Y, 0.0], parts=[f"{NAME}/caster_RR"]),
            caster_swivel_RL=dict(type="revolute (free)", axis=[0, 0, 1], origin=[-CC_X, CC_Y, 0.0], parts=[f"{NAME}/caster_RL"]),
            drawer_slide=dict(type="prismatic (hand, passive)", axis=[0, -1, 0], origin=[KEY["x"], -190.0, 110.0], range=[0.0, DRAWER_TRAVEL],
                              parts=[f"{NAME}/{n}" for n in DRAWER_NAMES],
                              note="0 = closed (lip on the rail ends, ridges in the rear rail top slot), %.0f = open stop (tab on the rail front face). Robot stationary only." % DRAWER_TRAVEL),
            note="not driven; listed so the explorer can spin/slide them. Rev H: no skids; rear corner casters (+-150, -190). "
                 "Sim/URDF: the FRONT caster is NOT in contact on level ground (11 mm up) - model it as a contact that only "
                 "touches when pitched forward (forward rock mode, %.1f deg)." % math.degrees(math.atan2(FRONT_CASTER_LIFT, CASTER_YF - CASTER_TRAIL))),
        sensor_frames=dict(
            laser=dict(origin=[LIDAR_XY[0], LIDAR_XY[1], LIDAR_SCAN_Z], rpy_deg=[0, 0, 0],
                       note="RPLIDAR C1 scan plane; cable exits -X; 'FWD' mark on the stand front = +Y. laser_yaw to be measured (rotate the lidar so its 0-deg points at the FWD mark, or calibrate in bridge.yaml)"),
            imu_link=dict(origin=[BNO_C[0], BNO_C[1], TRAY_Z0 + TRAY_T + 5.0 + 1.6], rpy_deg=[0, 0, 0],
                          note="BNO085 board flat on the tray, board +X = robot +X (right), +Y = forward; chip axis vs board silkscreen to be confirmed on day 0")),
        static_parts=[f"{NAME}/{n}" for n, *_ in P],
        removable_units=dict(electronics_tray_unit=sorted(f"{NAME}/{n}" for n in tray_unit_names()),
                             battery=[f"{NAME}/battery_EP1210", f"{NAME}/battery_strap"],
                             laptop=[f"{NAME}/laptop_P1_gen7", f"{NAME}/laptop_strap"]),
        note="No base part moves with any robot joint. For an exploded/bench view, translate removable_units.electronics_tray_unit by +Z.")


# ------------------------------------------------------------------ robustness (ROBUSTNESS_REQ: SF >= 3, crash checks)
def robustness(stab, base_M):
    g = 9.81
    loads = {k: v["support_loads"] for k, v in stab["by_pose"].items()}
    Fw = max(max(v["wheel_R_N"], v["wheel_L_N"]) for v in loads.values())
    Fc = max(v["rear_caster_N"] for v in loads.values())
    M_hr = stab["by_pose"]["POSE_HIGH_REACH"]["mass_kg"]
    rows = []

    def row(path, load, part, mode, cap, sf, basis):
        rows.append(dict(load_path=path, load=load, part=part, failure_mode=mode, capacity=cap,
                         safety_factor=(round(sf, 1) if isinstance(sf, (int, float)) else sf), basis=basis,
                         meets_sf3=(sf >= 3.0) if isinstance(sf, (int, float)) else None))
    # 1 motor bracket plate (in-layer bending)
    Mb = 3 * Fw * 0.022
    Z = 56.8 * 6.0 ** 2 / 6
    sig = Mb * 1000 / Z
    row("wheel load -> motor bracket plate", f"3 g x {Fw:.0f} N at 22 mm = {Mb:.2f} N*m", "motor_bracket_L/R",
        "plate bending where it leaves the gearbox footprint (printed face down: in-layer)", f"{sig:.1f} MPa vs 45 MPa PETG in-layer",
        45.0 / sig, "calc (Z = 56.8 x 6^2 / 6)")
    Me = 3 * Fw * 0.025
    row("plate -> ears -> rail (BD-07)", f"{Me:.2f} N*m", "motor_bracket ear roots (cross-layer)",
        "ear-root crack across layers", "~5 MPa x Kt 1.2 (R5 fillets, 6 mm gussets) vs 20 MPa cross-layer", 20.0 / (5.0 * 1.2),
        "decision_base 1b (guide estimate 5 MPa); overnight loaded park (witness marks, camber) decides")
    row("gearbox face screws", "~25 N shear + 190 N tension each", "6x M3x8 + washer into FIT0185 face, 3.0 mm engagement (7.5 x 1.5 spot-face)",
        "thread strip in die-cast face / loosening", "~1.4 kN strip (ESTIMATE)", 7.0,
        "decision_base 1b; threadlocker in the female thread (toothpick, kept off the PETG), snug ~0.5 N*m, witness marks, overnight loaded park")
    stall = 2.3
    fb = stall / 0.066
    row("drive stall torque reaction (DRV8871 ILIM 2.99 A, crash into an obstacle)", f"{stall} N*m per motor",
        "motor bracket ear bolts (2x M5 at y +-33)", "T-nut pull-out", f"{fb:.0f} N per bolt vs ~1 kN", 1000.0 / fb,
        "calc; stall lasts <= 0.5 s (firmware stall watchdog)")
    row("bracket to rail", "< 0.3 kN", "4x M5x12 + PRE-LOADED roll-in T-nuts per bracket", "T-nut pull-out", ">= 1 kN (ESTIMATE)", 3.3,
        "decision_base 1b")
    # rear corner caster blocks (rev H)
    F = 3 * Fc
    row("rear corner caster vertical (3 g bump)", f"3 x {Fc:.0f} N", "corner_caster_block (PETG) -> both rail bottoms",
        "PETG compression (load goes UP into the rails, bolts only locate)", f"{F / 1440:.2f} MPa on ~1440 mm2 vs ~40 MPa", 40.0 / (F / 1440), "calc")
    Fh = 3 * 1.33 * Fc                                       # 2" wheel on a 10 mm step edge: F_h = F_v tan(53 deg)
    Mh = Fh * 0.080
    pb_r = Mh / 0.035 / 2
    row("rear corner caster pulled REARWARD (caster climbs a 10 mm step / leaves the sill gap, 3 g)", f"{Fh:.0f} N at the floor, {Mh:.1f} N*m about the block's rear edge",
        "2x M5x16 into the rear end-rail bottom slot (35 mm lever) + caster screw into the side rail", "prying T-nut pull-out",
        f"{pb_r:.0f} N per bolt vs ~1 kN", 1000.0 / pb_r, "calc")
    pb_f = Mh / 0.015 / 2
    row("rear corner caster pushed FORWARD (reversing into a step, 3 g)", f"{Fh:.0f} N; block front face bears on both rail END faces",
        "corner_caster_block region C (~800 mm2 bearing) + 2x M5 (15 mm lever)", "bearing / prying",
        f"bearing {Fh / 800:.2f} MPa; {pb_f:.0f} N per bolt vs ~1 kN", 1000.0 / pb_f, "calc")
    Wf = M_hr * g
    Msf = 3 * 0.5 * Wf * (90.0 - CASTER_H - FRONT_CASTER_LIFT + 25.0) / 1000.0
    perf = Msf / 0.010 / 4
    row("front catch caster lands after a forward rock / hits a lip (3 x half the robot weight)",
        f"{1.5 * Wf:.0f} N, {Msf:.1f} N*m prying", "caster_block_F saddle + 4x M5x16",
        "prying T-nut pull-out; outer wall only 4 mm tall (bearing on the rail face)",
        f"{perf:.0f} N per bolt vs ~1 kN; wall bearing {1.5 * Wf / (100 * SADDLE_WALL_H['outer_front']):.2f} MPa", 1000.0 / perf, "calc")
    # front crash
    v = 0.39
    E = 0.5 * M_hr * v ** 2
    Fcr = E / (FOAM_T / 1000.0)
    Fpk = 2 * Fcr
    Mst = Fpk * 0.015
    pb = Mst / 0.010 / 2
    row("front crash into a wall at 0.39 m/s (foam 10 mm, x2 for bottoming)", f"KE {E:.2f} J -> {Fcr:.0f} N avg, {Fpk:.0f} N peak at z 115",
        "lidar_stand L-foot: 2x M5 into the front end-rail face + 2x M5 into its top slot", "T-nut pull-out / plate bearing",
        f"{pb:.0f} N per face bolt (top bolts not counted) vs ~1 kN", 1000.0 / pb, "calc; foot bears on the rail face")
    Mh = Fpk * 0.017
    th = Mh / ((CLIP_BOLT_Y[1] - CLIP_BOLT_Y[0]) / 1000.0)
    th_old = Mh / 0.012
    row("off-centre front hit on a laptop-clip horn (rev G)", f"{Fpk:.0f} N peak at z 127 (17 mm above the rail top)",
        "laptop_clip_FR/FL horn + 2x M5x12 at y 140/180 (40 mm apart)", "clip prying off the rail / horn root",
        f"{th:.0f} N bolt tension vs ~1 kN (rev F 12 mm spacing: {th_old:.0f} N)", 1000.0 / th,
        "calc; clips are sacrificial wear parts (2 spares)")
    Fl = LAPTOP_M * Fcr / M_hr
    Ml = Fl * 0.007
    tl = CLIP_LIP_T + HORN_L
    sl = Ml * 1000 / (END_LIP_L * tl ** 2 / 6)
    row("laptop inertia in a front crash", f"{Fl:.1f} N on one end lip at 7 mm", f"laptop_clip end lip + horn ({tl:.0f} x 20, cross-layer)",
        "lip root crack", f"{sl:.2f} MPa vs 25 MPa cross-layer", 25.0 / sl, "calc (worst case: one lip takes it all)")
    row("laptop hop over a bump (ballistic at 0.39 m/s)", "1.6-1.9 mm hop", "laptop_clip 14 mm lips", "laptop walks out",
        "14 mm lip height", 14.0 / 1.9, "decision_base 1b; strap is extra")
    # battery (rev H: slide-out, front stop wall + strap)
    Fb = 3 * (1.2 + 0.3) * g / 4
    row("battery + cradle bump (3 g)", f"{Fb:.0f} N per ear", "battery_cradle ears + 4x M5 button into A/B T-nuts",
        "ear bending (in-layer) / T-nut pull-out", f"{Fb * 12 / (16 * 8 ** 2 / 6):.2f} MPa; T-nut ~1 kN", 1000.0 / Fb / 3,
        "calc, conservative (T-nut SF / 3)")
    Fbf = 3 * 1.2 * g
    sw = Fbf * 18.5 / (154 * 5.0 ** 2 / 6)
    row("battery FORWARD (braking / front crash, 3 g) into the front stop wall", f"{Fbf:.0f} N", "battery_cradle front wall 5 mm (cross-layer bending, 3 sides tied)",
        "wall root crack", f"{sw:.2f} MPa vs 20 MPa cross-layer (as a cantilever strip, conservative)", 20.0 / sw, "calc")
    row("battery REARWARD (reversing stop / hit from behind, 3 g)", f"{Fbf:.0f} N", "25 mm hook-and-loop strap round the front wall (2 runs)",
        "hook-and-loop shear in the 60 mm overlap", ">= 105 N (7 N/cm2 x 15 cm2, low end)", 105.0 / Fbf, "calc; webbing itself >= 500 N")
    # rev H2: cradle runners (L-section, cantilever from the cradle floor to RUNNER_Y_END), battery set down on their ends
    ya, yb, ht = 19.5, 21.0 + RUNNER_UP_H, RUNNER_UP_H + 3.0                     # flange z 18..21 (17 wide), upstand 3 x ht
    A1, z1c, A2, z2c = 17.0 * 3.0, 19.5, 3.0 * ht, 18.0 + ht / 2
    zn = (A1 * z1c + A2 * z2c) / (A1 + A2)
    Ir = 17.0 * 27.0 / 12 + A1 * (z1c - zn) ** 2 + 3.0 * ht ** 3 / 12 + A2 * (z2c - zn) ** 2
    Zr = Ir / (18.0 + ht - zn)
    Lr = (BATT_C[1] - BATT_DIM[1] / 2 - 2.0) - RUNNER_Y_END                   # cantilever length
    Mr = 3 * 1.2 * g / 2 * Lr / 1000.0                                          # whole battery set down on the ends, 3 g, per runner
    row("battery SET DOWN on the runner ends (3 g, all 1.2 kg on the tips) during a swap (rev H2)", f"{Mr:.2f} N*m per runner ({Lr:.0f} mm cantilever)",
        "battery_cradle runner L-section 17x3 + 3x%.0f (in-layer, printed floor down)" % ht, "runner bending",
        f"{Mr * 1000 / Zr:.1f} MPa vs 45 MPa in-layer (20 cross-layer)", 45.0 / (Mr * 1000 / Zr), "calc (Z = %.0f mm^3); rear tie bar makes it a frame (ignored)" % Zr)
    # drawer (rev H)
    Wd0 = (0.30 + 0.30 + 0.08) * g
    Wd4 = Wd0 + 4.0 * g
    lift = (115.0 - 30.0) / (180.0 - 30.0)
    hold0 = Wd0 * lift * (1 + 0.3) / (1 - 0.3)
    dem0 = (Wd0 / g) * (g * math.sin(math.radians(6.1)) + 0.5)
    row("drawer detent: rearward inertia + 6.1 deg elevator tilt (empty / 4 kg scale together)", f"{dem0:.2f} N empty, {dem0 * Wd4 / Wd0:.1f} N with 4 kg",
        "2 rigid 90-deg ridges in the rear rail top-slot V (gravity detent, 1.5 mm lift)", "drawer creeps open",
        f"hold {hold0:.1f} N empty / {hold0 * Wd4 / Wd0:.0f} N with 4 kg (45 deg flank, mu 0.3, pivot at the sled front)", hold0 / dem0,
        "calc; FORWARD loads go into the rear lip on the rail end faces (positive stop); bench gate in assembly step 20")
    lean = 50.0
    Mo = Wd4 * 0.051 + lean * 0.142
    up = Mo / 0.015
    row("drawer fully OPEN, 4 kg inside + 50 N hand on the handle", f"{Mo:.1f} N*m about the rail end; key uplift {up:.0f} N",
        "T-key neck 5.6 x ~30 mm engaged (cross-layer tension) + sled plate 4 mm at the rail end", "key neck / plate bending",
        f"neck {up / (5.6 * 30):.1f} MPa vs 20 cross-layer; plate {Mo * 1000 / (246 * 16 / 6):.1f} MPa vs 45 in-layer",
        min(20.0 / (up / (5.6 * 30)), 45.0 / (Mo * 1000 / (246 * 16 / 6))), "calc; robot stationary when open")
    Fst = 4.7 * 0.5 ** 2 / (2 * 0.002)
    Mt = Fst * 0.007
    row("drawer yanked open at 0.5 m/s into the stop tab (4 kg inside)", f"{Fst:.0f} N peak (2 mm stop)", "drawer_stop_tab 16 x 12 x 14 + 2x M3 into captive nuts",
        "tab root (cross-layer) / nut pull-through", f"{Mt * 1000 / (16 * 12 ** 2 / 6):.1f} MPa vs 20; {Mt / 0.006 / 2:.0f} N per nut vs ~800 N",
        min(20.0 / (Mt * 1000 / (16 * 12 ** 2 / 6)), 800.0 / (Mt / 0.006 / 2)), "calc; the tab is a 0.3 h spare part")
    Fl = 4.7 * 3 * g
    row("braking with 4 kg in the drawer (3 g) into the closed-stop lip", f"{Fl:.0f} N", "sled rear lip 4 x 10 x 246 on the rail end faces",
        "lip root (cross-layer)", f"{Fl * 5 / (246 * 16 / 6):.2f} MPa vs 20", 20.0 / (Fl * 5 / (246 * 16 / 6)), "calc")
    Mc = 0.62 * 4.0 * g * 0.075 + 50.0 * 0.150
    hr = 110.0 - SLED_RIB_Z0
    Ar, Ap = SLED_RIB_W * hr, 176 * 4.0
    zr, zp = SLED_RIB_Z0 + hr / 2, 112.0
    zna = (len(SLED_RIBS_Y) * Ar * zr + Ap * zp) / (len(SLED_RIBS_Y) * Ar + Ap)
    Ic = 176 * 4.0 ** 3 / 12 + Ap * (zp - zna) ** 2 + len(SLED_RIBS_Y) * (SLED_RIB_W * hr ** 3 / 12 + Ar * (zr - zna) ** 2)
    cfib = max(114.0 - zna, zna - SLED_RIB_Z0)
    row("bin overhang outboard of the right rail (62 % of 4 kg + 50 N on the outer edge)", f"{Mc:.1f} N*m at the rail edge (x 175)",
        "drawer_sled plate 4 mm + 3 ribs 6 x 14 (in-layer) and the T-key against roll", "plate bending / key pull-out",
        f"{Mc * 1000 * cfib / Ic:.1f} MPa vs 45 in-layer; key {Mc / 0.010:.0f} N over 166 mm of neck", 45.0 / (Mc * 1000 * cfib / Ic), "calc (T-section: plate + %d ribs %.0f x %.0f)" % (len(SLED_RIBS_Y), SLED_RIB_W, hr))
    row("item (0.5 kg, 3 g) hits a divider", "15 N at 80 mm", "basket_divider 2.4 mm PLA, printed flat, 2x M3 + both bin walls",
        "divider bending (in-layer)", f"{15 * 80 / (164 * 2.4 ** 2 / 6):.1f} MPa vs 50 (as a cantilever, ignores the bin walls)", 50.0 / (15 * 80 / (164 * 2.4 ** 2 / 6)), "calc")
    row("tray unit on 4 studs, 3 g any direction", f"{3 * 0.65 * g:.0f} N total", "4x M5 studs + M5 nylocs", "stud bending / nut back-off",
        ">> 100 N", 20.0, "calc; threadlocker on studs, nylocs cannot back off (rev G)")
    row("drive shaft radial load (wheel 25 mm from the face)", f"{Fw:.0f} N static, {3 * Fw:.0f} N at 3 g", "FIT0185 output shaft/bearing",
        "bearing play / shaft bending", "no vendor rating", "UNVERIFIED",
        "risk R1: watched in T2 and the overnight loaded park; the hub already sits at full engagement (shaft tip 0.5 mm from its outer face), so 20 mm needs a track change; fallback = outboard 608 (option D)")
    row("drive traction vs obstacles", "56 N worst (32 mm gap + 10 mm up)", "drive (DRV8871 2.99 A, 75 kOhm fitted day 0)", "stall on an elevator sill",
        "66 N (traction-limited) at 2.99 A", round(66.0 / 56.0, 2),
        "decision 1a: SF 3 is physically impossible (traction ceiling); T0 >= 60 N + T2 10/10 crossings are the acceptance")
    crash = [
        dict(case="front wall crash at the 0.39 m/s no-load speed", result="foam pad on the lidar stand takes it; L-foot face bolts SF %.0f (plus 2 top-slot bolts); laptop restrained by end lips (SF %.0f)" % (1000.0 / pb, 25.0 / sl)),
        dict(case="off-centre / corner hit", result="clip horn + foam (front face y %.1f) is hit before the laptop corner (y %.1f); clip bolts 40 mm apart SF %.1f" % (LAPTOP_Y[1] + CLIP_PLAY + CLIP_LIP_T + HORN_L + CLIP_FOAM_T, LAPTOP_Y[1], 1000.0 / th)),
        dict(case="low obstacle under the lidar's scan plane", result="no ToF wedge any more (rev H); the stand foam and the front clip horns take it; re-check lidar FWD after any front bump"),
        dict(case="drive stalled against an obstacle", result="DRV8871 current limit (2.99 A) caps torque at <= 2.3 N*m; ear bolts SF %.0f; firmware stall watchdog cuts after 0.5 s" % (1000.0 / fb)),
        dict(case="rear corner caster hits a step at speed", result="block bears on the rail end faces / bottoms; 2 end-rail bolts SF %.1f (pulled rearward) / %.1f (pushed forward) in prying" % (1000.0 / pb_r, 1000.0 / pb_f)),
        dict(case="forward rock onto the front catch caster (hard braking > rock threshold)", result="same saddle design, 4 bolts SF %.1f; Nav2/firmware decel cap 0.5 m/s^2 keeps it from happening" % (1000.0 / perf)),
        dict(case="tip toward a rear corner", result="the rear corner casters ARE the rear support (sim: 0/260 pushes tipped, tip force 15.8-18.0 N at high reach); firmware tilt interlock on top"),
        dict(case="battery in a crash", result="forward: front stop wall SF %.0f; rearward: strap SF %.1f" % (20.0 / sw, 105.0 / Fbf)),
        dict(case="drawer in a crash / yanked", result="forward into the rail ends (positive); rearward: gravity detent SF %.1f; yank into the tab SF %.1f" % (hold0 / dem0, min(20.0 / (Mt * 1000 / (16 * 12 ** 2 / 6)), 800.0 / (Mt / 0.006 / 2)))),
        dict(case="base hard stops", result="the base has no actuated axis and no hard stop of its own; the lift/arm hard-stop crashes load the mast foot (mast stream)"),
    ]
    return rows, crash


# ------------------------------------------------------------------ assembly sequence (drives the assembly videos)
def _fs(kind, size, length, qty, note=""):
    d = dict(type=kind, size=size, length_mm=length, qty=qty)
    if note:
        d["note"] = note
    return d


ASSEMBLY_SEQUENCE = [
    dict(step=1, title="Day 0: measure before printing", parts=["2in caster", "FIT0185 x2", "ThinkPad P1 Gen 7", "EP1210", "bin"],
         fasteners=[], tool="calipers, 2.5 mm pin / drill shank as a depth gauge", direction="-",
         warnings=["Caster hole pattern (30x30 assumed), plate (42x42) and height (63.5 assumed): the front caster block and the two corner caster blocks are printed after measuring. Nothing else depends on the caster.",
                   "Caster: fill CASTER_H / CASTER_PLATE_XY / CASTER_HOLE_PITCH in base.py from the listing drawing + calipers and re-run; report caster_mounts.corner_fit must say ok, else apply its fallback (corner casters inboard) BEFORE printing any caster block.", "EP1210: thickness must be <= 67 mm (modelled 66 per the listing: 3 mm under the rear end rail when it slides out). Bin: <= 240 x 170 x 90 outside (height is a HARD limit: cross_subsystem.elbow_lift_sweep_summary), floor flat where the 4 M3 holes go.",
                   "Gauge the FIT0185 face-thread depth: engagement (3.0 mm) must be <= depth - 0.5 mm. Depth < 3.5 mm: STOP, tell the base owner (SPOTFACE_DEPTH is a parameter). There is no spare motor.",
                   "Laptop: locate the exhaust grille and ports. Exhaust blocked by the 56 mm lidar column 3.8 mm in front of the hinge edge: turn the laptop 180 deg. A port within 22 mm of a laptop end: print that corner clip with SIDE_LIP_L = 10.",
                   "Set up SSH / remote desktop to the laptop on day 0 so it rarely has to come out of the clips.",
                   "ELEC: fit the 75 kOhm resistor in parallel with ILIM on BOTH DRV8871s now (2.99 A), from lab stock."]),
    dict(step=2, title="Frame rectangle", parts=["side_rail_L/R 2040x380", "end_rail_F/B 2020x310", "corner_bracket x6"],
         fasteners=[_fs("SHCS + kit T-nut", "M5", 8, 12)], tool="4 mm hex key, square, paint pen",
         direction="brackets on the 4 inner corners + under the FRONT end rail (2); the rear under-rail joints are made by the corner caster blocks (step 7)",
         warnings=["BEFORE closing the rectangle slide ROLL-IN / hammer-head T-nuts into the load-bearing slots: side-rail BOTTOM slots (2 motor-bracket ears + 1 corner-caster screw at y -175 each side), side-rail inner faces (2 motor tab bolts each side), FRONT end-rail bottom slot (4 caster-block bolts), REAR end-rail bottom slot (2 corner-block bolts each side at x +-115 / +-147 + 1 root-plate bolt each side at x +-92), front end-rail +Y face (2 lidar) and top slot (2 lidar foot).",
                   "KEEP EMPTY: the RIGHT side rail TOP slot from y -190 to y -30 (drawer key runs in it) and the REAR end rail TOP slot for x 60..140 (drawer detent ridges drop into it). Tray studs S1/S2 (x -110 / -12) are outside that band.",
                   "Snug only; square the frame (diagonals within 1 mm), then tighten. Paint-mark every tightened bolt."]),
    dict(step=3, title="Spine and mast stub", parts=["member_A/B 2020x190", "member_X 2040x204", "mast_stub 2020x53", "corner_bracket x10", "member_root_plate x2"],
         fasteners=[_fs("SHCS + kit T-nut", "M5", 8, 20), _fs("SHCS + pre-loaded T-nut", "M5", 12, 6, "root plates, from below: 1 into the rear rail + 2 into the member")],
         tool="4 mm hex key, paint pen", direction="members drop in from above; root plates bolt up from below into the rear rail and member bottom slots",
         warnings=["Rev H root plates are 24 mm wide (x +-80..104): the battery slides out between them. Same STL for A and B.",
                   "Pre-load roll-in T-nuts into member A/B bottom slots for the battery-cradle ears (2 each) before fitting the members.",
                   "Mast stub top face z 110 is the mast's bolting face: keep its top slot free for the mast team."]),
    dict(step=4, title="Motor brackets and drive motors", parts=["motor_bracket_L/R", "FIT0185 x2"],
         fasteners=[_fs("SHCS + M3 washer", "M3", 8, 12, "bag 'MOTOR FACE ONLY'; threadlocker into the FEMALE thread with a toothpick (keep it off the PETG); snug ~0.5 N*m"),
                    _fs("SHCS + pre-loaded T-nut", "M5", 12, 8, "2 tab bolts + 2 ear bolts per side")],
         tool="2.5 mm and 4 mm hex keys, toothpick, paint pen",
         direction="M3 from +X (outboard) through the spot-faced plate into the gearbox face; tab bolts horizontal from inboard into the rail inner-face slot; ear bolts vertical from below into the rail bottom slot",
         warnings=["Tab bolts FIRST so the tab seats hard against the rail inner face, THEN the ear bolts.",
                   "A 0.5 mm M3 washer goes under each head in its 7.5 x 1.5 spot-face. Never use a longer M3 than 8 mm.",
                   "Encoder header pins face fore/aft. Witness-mark all heads."]),
    dict(step=5, title="Hubs and wheels", parts=["Pololu #1999 hub x2", "Pololu 90x10 wheel x2"],
         fasteners=[_fs("set screw", "M3", 3, 4, "one seated ON the D flat, blue threadlocker on both"), _fs("hub screws", "M3", None, 8, "supplied with the hub")],
         tool="1.5 mm hex key, 2.5 mm hex key, paint pen",
         direction="hub slides outboard onto the 6 mm D shaft until the shaft tip is flush with its outer face (full ~9 mm engagement)",
         warnings=["Paint-pen witness marks across hub/shaft and wheel/hub; add 'hub set screws + witness marks' to the DAILY check list."]),
    dict(step=6, title="Battery cradle (battery goes in at step 18)", parts=["battery_cradle"],
         fasteners=[_fs("button head + pre-loaded T-nut", "M5", 12, 4, "ears up into the A/B bottom slots")], tool="4 mm hex key",
         direction="cradle bolts up from below; open end REARWARD, front stop wall forward",
         warnings=["Print the cradle only after a real motor has been offered up beside the battery (encoder end to cradle wall modelled 12.4 mm, encoder exit UNVERIFIED). If connector + cable bend need > 10 mm: CONTINGENCY = battery turned 90 deg (94 across, 152 fore-aft, ~41 mm per side), a parameter swap in battery_parts() (see report decision_implementation).",
                   "Dry-run the battery once now: set it on the runner ends behind the robot, push it in under the rear end rail (3 mm headroom) until it seats against the front wall.",
                   "Motor and encoder leads: zip-tie them flat to the tray underside tie points (never loose in the 21 mm battery tunnel)."]),
    dict(step=7, title="Rear corner caster blocks and corner casters", parts=["corner_caster_block_L/R", "caster_RL/RR"],
         fasteners=[_fs("SHCS + pre-loaded T-nut", "M5", 16, 4, "2 per block up into the rear end-rail bottom slot (x +-115, +-147), 10 mm grip"),
                    _fs("SHCS + washer + pre-loaded T-nut", "M5", 16, 2, "caster screw at (+-165, -175) straight through the 6.5 mm block into the side-rail bottom slot"),
                    _fs("SHCS + washer + hex nut", "M5", 16, 6, "other 3 caster screws per side, nuts slid into the side slots, blue threadlocker")],
         tool="4 mm hex key, 8 mm spanner to hold the nuts", direction="block pushed rearward-up into the rail corner (its front face bears on both rail end faces), 2 bolts up; then the caster from below",
         warnings=["L and R blocks are mirror STLs and only fit their own corner (6.5 mm step under the side rail).",
                   "Block bolts FIRST (the x +-147 bolt is under the caster plate), caster second. Every caster screw tip must pass fully through its nut."]),
    dict(step=8, title="Front caster saddle block (catch wheel) and front caster", parts=["caster_block_F", "caster_F"],
         fasteners=[_fs("SHCS + pre-loaded T-nut", "M5", 16, 4, "rail bolts x +-28, +-42"),
                    _fs("SHCS + washer + hex nut", "M5", 16, 4, "side-slot nuts, threadlocker")],
         tool="4 mm hex key, 8 mm spanner", direction="saddle under the front end rail; its LOW (4 mm) wall goes on the rail's +Y (front) face",
         warnings=["The front caster is a CATCH wheel: 11 mm off the floor on level ground (check with an 11 mm block). The 2 mm block (base__caster_block_F_lift2_FALLBACK.stl) is NOT printed unless T2 fails.",
                   "Fit this block BEFORE the lidar stand (the stand's rear plate sits above the low wall)."]),
    dict(step=9, title="Lidar stand, lidar, foam", parts=["lidar_stand", "RPLIDAR C1", "crash_foam_10mm"],
         fasteners=[_fs("SHCS + pre-loaded T-nut", "M5", 12, 2, "stand rear plate into the front end-rail +Y face slot"),
                    _fs("button head + pre-loaded T-nut", "M5", 12, 2, "stand foot into the front end-rail TOP slot at x +-18"),
                    _fs("screw", "M2.5", 6, 4, "lidar from below the stand plate (lidar's own threads)")],
         tool="2.5 / 4 mm hex keys, long 4 mm ball-end key", direction="face bolts from the FRONT (-Y) through the Ø10 key tunnels; foot bolts down from above",
         warnings=["Face bolts first (seats the plate on the rail face), then the foot bolts.",
                   "Lidar to the stand BEFORE the laptop goes in; lidar USB out of the -X window; align lidar 0-deg with the FWD mark. After any front bump re-check FWD against a wall.",
                   "Foam on the stand front face only (z 95..135). No ToF (removed, rev H)."]),
    dict(step=10, title="Tray support bracket and tray studs", parts=["tray_support_bracket", "M5 studs x4"],
         fasteners=[_fs("SHCS + drop-in T-nut", "M5", 12, 1, "bracket to member A -X face"),
                    _fs("set screw (stud)", "M5", 16, 4, "S1, S2 rear rail; S3 member B; S4 bracket captive nut; threadlocker")],
         tool="2.5 mm hex key", direction="studs vertical, screwed down into the T-nuts / captive nut",
         warnings=["Studs must stand 16 mm proud and not turn once the threadlocker cures."]),
    dict(step=11, title="Electronics tray unit (built on the bench in parallel)", parts=["electronics_tray", "perfboard", "ESP32", "TMC2209 x2", "DRV8871 x2", "BNO085", "DFR1015", "relay + socket", "fuse holders", "J-connectors"],
         fasteners=[_fs("SHCS + hex nut", "M3", 12, 5, "perfboard bosses + relay ear, nuts in the underside pockets"),
                    _fs("self-tapping", "M2.5", 6, 10, "BNO085, DRV8871, buck (never re-tightened)")],
         tool="2.5 mm hex key, small Phillips", direction="all from above",
         warnings=["Bench-test the whole tray from a current-limited supply into J1 before it goes on the robot.",
                   "Connectors per elec rev C2: J5 2x8 IDC, J6 polarized 4-pin, J14 2x2 Dupont, J4M/J4H/J2/J3 JST-XH, J12 XT30, J7 screw terminal; every cable zip-tied to the comb / tie-down slots.",
                   "The BNO085 board's +X must point to robot +X (right), +Y forward (imu_link)."]),
    dict(step=12, title="Tray onto the robot", parts=["electronics tray unit", "M5 nyloc + washer x4"],
         fasteners=[_fs("nyloc nut + washer", "M5", None, 4)], tool="8 mm nut driver", direction="tray drops straight down over the 4 studs",
         warnings=["The J1 lead (F1 holder + XT60, part of the battery) is NOT fixed to the tray: it rises through the right-edge notch, the F1 holder drops into its open cradle and the XT60 plugs into J1 from +X.", "Nylocs snug; they cannot vibrate off."]),
    dict(step=13, title="Base wiring", parts=["motor leads", "J2/J3 encoders", "J9 USB"], fasteners=[],
         tool="small flat screwdriver", direction="motor leads into the DRV8871 screw terminals; encoder JST-XH J2/J3",
         warnings=["100 nF across each motor's terminals.",
                   "J9 (ESP32) USB runs forward on the tray then along the RIGHT side rail INNER face lower slot (z 80) under the laptop (y > -16), clipped; nothing on the rail TOP (drawer key) and nothing behind y -30 on the right (drawer)."]),
    dict(step=14, title="Laptop corner clips", parts=["laptop_clip_FR/FL/RL/RR", "clip foam x2", "stick-on felt"],
         fasteners=[_fs("SHCS + drop-in T-nut", "M5", 12, 8, "into the side-rail top slots x = +-165, 40 mm apart per clip")], tool="4 mm hex key",
         direction="bolts down through the Ø10 counterbores",
         warnings=["R STL = FR and RL (rotated 180 deg); L STL = FL and RR. Front clips carry the crash horn forward; foam strip on the front horns only.",
                   "Right-rail top-slot T-nuts for the RR clip sit at y 29 / 69: in FRONT of the drawer key's travel (key front end at y -34 closed).",
                   "Stick ~0.75 mm felt on the lip inner faces (1.5 mm play per side). Heads below the plate top. 2 spare front clips."]),
    dict(step=15, title="Mast module joins the base (mast team)", parts=["mast + lift module"], fasteners=[],
         tool="per decision_lift", direction="mast foot onto the LEFT side rail top + stub top face",
         warnings=["Four spare cast brackets exist (rev H: 16 of 20 used)."]),
    dict(step=16, title="Drawer: sled in, stop tab on, bin", parts=["drawer_sled", "drawer_stop_tab", "owned bin"],
         fasteners=[_fs("button head + hex nut", "M3", 12, 2, "stop tab: from the sled top into nuts slid into the tab"),
                    _fs("button head + hex nut", "M3", 8, 4, "4x bin floor (with fender washers) into nuts dropped in the sled-top pockets (M3x8 ONLY: a longer screw scrapes the rail); no divider (CR-MECH8)")],
         tool="2 mm hex key, drill 3.4 mm for the bin floor (drill through the sled pockets as a template)",
         direction="sled key enters the RIGHT side rail top slot at its open rear end (y -190), slide forward until the rear lip touches the rail ends and the ridges click into the rear rail top slot; tab from the top through the bin area; then bin, screws",
         warnings=["The stop tab goes on AFTER the sled is in (it cannot pass the rear rail). To remove the drawer: bin out (4 screws), tab off (2 screws), slide out.",
                   "Check: closed, the drawer cannot be pushed further forward (lip on the rail ends) and needs a firm pull to start; open, it stops at 126 mm on the tab.",
                   "Open drawer = 30 mm of key engaged: never lean on it (SF 3.1 at a 50 N lean); robot stationary while open."]),
    dict(step=17, title="Mast harness plug-in", parts=["J4M", "J4H", "J5", "J6", "J14", "J7", "J12"], fasteners=[],
         tool="small flat screwdriver", direction="from ABOVE into the bulkhead column / tray front pocket; zip-tie each harness in its comb slot pair",
         warnings=["J1 unplugged and ESP32 USB unplugged before mating J4M/J5/J6/J14.", "Never mate with VM live."]),
    dict(step=18, title="Battery in (and every battery swap)", parts=["EP1210 with F1 + J1 lead", "25 mm hook-and-loop strap"], fasteners=[], tool="hands",
         direction="from BEHIND the robot: lay the strap in the floor channel and over the front wall, slide the battery in under the rear end rail (terminals to the rear) until it stops on the front wall, wrap the strap up the rear face (between the terminals) and over the top, close it; route the J1 lead up through the tray notch and plug J1",
         warnings=["SWAP = e-stop pressed, unplug J1 (top of the tray), open the strap at the battery's rear-top, slide the battery out rearward between the corner casters (pull the drawer first if it is in the way of your arm). ~1 minute, no tools.",
                   "The strap is the rearward retainer: never drive without it closed. Tab covers on both terminals.",
                   "Charge off the robot (elec rules)."]),
    dict(step=19, title="Laptop in, strap on", parts=["ThinkPad P1 Gen 7", "25 mm strap"], fasteners=[], tool="hands",
         direction="tilt nose-down ~4 deg, set the nose on the front clip plates, slide forward under the lidar plate into the front pockets, lower the rear into the rear pockets; strap over the lid through the front clip ears",
         warnings=["Hinge/exhaust edge faces FRONT (+Y) unless the day-0 exhaust check says turn it. Lid closed (clamshell).",
                   "Run a 20-minute YOLO load lid-closed on the clips before committing to this mount.",
                   "Right-angle USB plugs; cables must not push the laptop."]),
    dict(step=20, title="Day-1 proof tests (order matters)", parts=["whole base"], fasteners=[], tool="luggage scale, 13 mm bevel, 10 mm step, plywood sill mock-up (32 mm gap + 10 mm step), 11 mm gauge block, phone inclinometer",
         direction="-", warnings=["T0: drawbar pull >= 60 N with the 75 kOhm resistors fitted (5 min).",
                                  "T2: bare base ballasted to ~12 kg, 10/10 forward crossings of a 13 mm bevel and a 10 mm step at the frozen 0.30 m/s; then the elevator mock-up recipe (10 deg skew, 0.30 m/s, 10 each way) per elevator.md CR-E10 (30 min).",
                                  "Battery: 3 swaps, each < 2 min, no tool; strap closed after each (10 min).",
                                  "Drawer: closed, pull with a luggage scale on the finger lip: empty bin starts to move at >= 5 N (5 min).",
                                  "Overnight: park the loaded base on its wheels; in the morning look at the witness marks and wheel camber (no separate gate)."]),
]


def _vol_hits(P, region, skip=()):
    hits = []
    for n, _, w, _, _ in P:
        if n in skip:
            continue
        try:
            v = w.val().intersect(region.val()).Volume()
        except Exception:
            v = 0.0
        if v > 1.0:
            hits.append((n, round(v, 1)))
    return hits


SIM_RESULTS = dict(
    where="gpu-4090, MuJoCo 3.3.7 (conda env autocart), nice 10, <= 8 workers; scripts copied to cad/out/base_sim_*.py, run dirs ~/autocart/runs/base_h/",
    elevator_recipe_recheck=dict(
        model="sim/model/autocart.xml + 'cc+elbow180+soft+nocblk' (the elevator study's corner-caster base = this CAD's casters) + 'lowcrd' (rev H: battery box z 23..88, cradle bottom z 20, bin +4 mm, drawer sled 0.30 kg)",
        set="elevator.md rev B 'recheck' + 'seq': 0.30 m/s, skew +-5/10/15, 4 directions, mu 0.5 / 1.0, 0 and 4 kg, retry on; full in -> turn -> out sequences",
        result="168 / 168 pass (96 single crossings + 72 full sequences); min crossing speed 0.047 m/s; max tilt 5.8 deg; longest time at ILIM 0.41 s (< 1 s DRIVE_OVERLOAD)",
        command="ELEV_VARDIR=... python base_sim_elev_lowcrd.py run --set recheck,seq --out ~/autocart/runs/base_h/elev"),
    elevator_recipe_recheck_H2=dict(
        model="as elevator_recipe_recheck, 'lowcrd' with CRADLE_FLOOR_Z=18 (cradle box bottom z 18, 66 mm battery mass moved with it); scripts cad/out/base_sim_elev_lowcrd.py + base_sim_mkvar.py, runs ~/autocart/runs/base_h/elev18*, terrain18_*, diag18",
        nominal="168 / 168 pass (96 single + 72 full sequences), max tilt 5.8 deg, longest time at ILIM 0.39 s, every sequence reached its goal",
        low_voltage="ELEV_VEFF 11.0 V + ELEV_TAU 1.60 N*m (ILIM low tolerance) + ELEV_OVL_S 1.0 s: 168 / 168 pass, max tilt 5.82 deg, longest at ILIM 0.73 s (< 1 s DRIVE_OVERLOAD) -> 0.30 m/s frozen",
        terrain_set="dynamics 'terrain' at 18 mm: 61/64 empty (identical to 20 mm and to the stock-cradle reference), 53/64 with 4 kg (20 mm: 54/64). The one extra failure, elev_enter_yaw30_v0.39_mu0.5 (30 deg / 0.39 m/s / stock ILIM, outside the recipe), ALSO fails with the cradle made non-colliding and at 16 / 19 mm: it is the 4 kg + battery mass position on a marginal case (20 mm run: 0.89 s at ILIM), not ground clearance.",
        verdict="18 mm cradle floor changes no in-recipe outcome; the cradle never decides a crossing"),
    terrain_A_B=dict(
        set="dynamics_study 'terrain' (13 mm threshold, 6 mm lip, elevator in/out; yaw 0/30; 0.15-0.39 m/s; mu default/0.5; stock ILIM)",
        lowered_cradle="61/64 empty, 54/64 with 4 kg",
        stock_cradle_reference="60/64 empty, 54/64 with 4 kg (identical failures: the known 0.15 m/s crawls and 30-deg elevator entries outside the recipe)",
        verdict="the 20 mm battery cradle changes no outcome (one contact-chaotic case passed with it, failed without)"),
    basket_and_drawer=dict(
        script="cad/out/base_sim_basket.py (results cad/out/base_sim_basket_results.json)",
        model="bin + divider on a drawer sled (slide joint, 2 mm key play) with the real detent geometry (90-deg ridges in a 45-deg V flank); "
              "3 e2e items (tea box 50x70x80 0.15 kg, soup can 50x100 0.40 kg, juice can 50x100 0.50 kg) dropped from the stow gripper "
              "height (item bottom z 255-275) at x 130 / 190 / 250 +-10 mm, y -110 +-10, tilt +-4.6 deg, spin +-0.5 rad/s; after each drop "
              "a 2 m drive at 0.3 m/s / 0.4 m/s^2 + 0.6 m reverse; then elevator pitch +6.1 / -6.1 deg with a 10 mm drop jolt, a 0.39 m/s "
              "stop at 1.5 m/s^2 (abuse), a 0.3 m lateral swerve. Contacts: multiccd on (a cylinder-box wedge artefact without it).",
        detent_hold_N=dict(sim_empty=15.2, sim_4kg=86.4, hand_calc_conservative_empty=7.2, worst_rearward_demand_empty_N=1.05, worst_rearward_demand_4kg_N=7.0),
        drawer_opened_in_any_run_mm=0.0,
        final_layout="bin x 85..325, 1 divider x 160: 0 / 300 orders lost an item (no-divider: 8 / 300, 2 dividers: 9 / 300)",
        rev_G_position="bin x 45..285: 17 / 300 lost with 1 divider (juice can bounces over the right wall 32 mm from its drop point); single drop spot (rev G mission): 114 / 200",
        not_modelled="foam floor (MuJoCo soft contact is not a foam model; tried and discarded), item-item stacking from a fourth item, bin wall flex"),
)


def mechanism_checks(P):
    """Rev H: move every base mechanism through its range and check it against the static base parts.
    drawer (0..travel), battery removal path (strap off, battery slid out to y < -300), caster swivels (360 deg envelopes)."""
    static = [(n, w) for n, pv, w, _, _ in P if n not in DRAWER_NAMES]
    out = dict()
    # drawer travel: interference of the moving unit with static parts at 5 positions (key-in-slot flange overlap is the
    # simplified V-slot model: reported separately, must equal the closed value)
    rows = []
    for t in (0.0, 0.25 * DRAWER_TRAVEL, 0.5 * DRAWER_TRAVEL, 0.75 * DRAWER_TRAVEL, DRAWER_TRAVEL):
        hits = []
        for n, pv, w, _, _ in drawer_parts(t):
            wv = w.val()
            for sn, sw in static:
                if sn == "side_rail_R_2040x380" and n == "drawer_sled":
                    continue
                bb, sb = wv.BoundingBox(), sw.val().BoundingBox()
                if bb.xmax < sb.xmin or sb.xmax < bb.xmin or bb.ymax < sb.ymin or sb.ymax < bb.ymin or bb.zmax < sb.zmin or sb.zmax < bb.zmin:
                    continue
                v = wv.intersect(sw.val()).Volume()
                if v > 0.5:
                    hits.append((n, sn, round(v, 1)))
        key_v = drawer_parts(t)[0][2].val().intersect(dict(static)["side_rail_R_2040x380"].val()).Volume()
        rows.append(dict(travel_mm=round(t, 1), hits=hits, key_flange_in_simplified_slot_mm3=round(key_v, 1)))
    # stop contacts: tab rear face vs end-rail front face at full travel; lip vs rail end faces when closed
    out["drawer"] = dict(positions=rows, travel_mm=DRAWER_TRAVEL,
                         open_stop="tab rear face y %.1f meets the rear end rail front face y -170.0 at travel %.0f" % (TAB["y"][0] - DRAWER_TRAVEL + DRAWER_TRAVEL, DRAWER_TRAVEL),
                         closed_stop="sled lip y -194..-190 bears on the rail end faces at y -190 (x 82..175)",
                         bin_front_when_open_y=BIN["y"][1] - DRAWER_TRAVEL,
                         arm_rear_edge_y_over_basket=-150.0,
                         unload_note="open, the whole bin (y %.0f..%.0f) is behind the arm and gripper (y >= -150): items are picked straight up" % (BIN["y"][0] - DRAWER_TRAVEL, BIN["y"][1] - DRAWER_TRAVEL),
                         ok=all(not r["hits"] for r in rows))
    # battery path (strap removed, cradle stays): slide out in 20 mm steps until fully behind the robot
    batt = [w for n, _, w, _, _ in P if n == "battery_EP1210"][0]
    skipb = {"battery_EP1210", "battery_cradle", "battery_strap"} | set(DRAWER_NAMES)
    bh, tmin = [], 99.0
    for dy in range(0, 341, 20):
        bw = batt.translate((0, -dy, 0)).val()
        for sn, sw in static:
            if sn in skipb:
                continue
            bb, sb = bw.BoundingBox(), sw.val().BoundingBox()
            if bb.xmax < sb.xmin or sb.xmax < bb.xmin or bb.ymax < sb.ymin or sb.ymax < bb.ymin or bb.zmax < sb.zmin or sb.zmax < bb.zmin:
                continue
            v = bw.intersect(sw.val()).Volume()
            if v > 0.1:
                bh.append((dy, sn, round(v, 1)))
    # also with the drawer CLOSED and OPEN (the drawer is above z 100: must not matter)
    for t in (0.0, DRAWER_TRAVEL):
        for dy in range(0, 341, 20):
            bw = batt.translate((0, -dy, 0)).val()
            for n, _, w, _, _ in drawer_parts(t):
                if bw.BoundingBox().zmax < w.val().BoundingBox().zmin:
                    continue
                v = bw.intersect(w.val()).Volume()
                if v > 0.1:
                    bh.append((dy, f"{n}@{t:.0f}", round(v, 1)))
    out["battery_removal"] = dict(path="slide -Y in 20 mm steps from seated to fully behind the robot (340 mm)", hits=bh,
                                  headroom_under_rear_end_rail_mm=round(90.0 - (BATT_C[2] + BATT_DIM[2] / 2), 1),
                                  side_clear_to_root_plates_mm=round(80.0 - BATT_DIM[0] / 2, 1),
                                  side_clear_to_corner_blocks_mm=round(108.0 - BATT_DIM[0] / 2, 1),
                                  ok=not bh)
    # caster swivel envelopes (r 45 about each axis, floor to the plate)
    sw_hits = []
    for tag, xc, yc, zt, own in (("F", 0.0, CASTER_YF, CASTER_H + FRONT_CASTER_LIFT, "caster_block_F"),
                                 ("RR", CC_X, CC_Y, CASTER_H, "corner_caster_block_R"),
                                 ("RL", -CC_X, CC_Y, CASTER_H, "corner_caster_block_L")):
        env = cylz(2 * CASTER_SWIVEL_R, 0.0, zt - 3.2, xc, yc)
        sw_hits += [(f"caster_{tag}_swivel",) + h for h in _vol_hits(P, env, skip=(f"caster_{tag}", own))]
    out["caster_swivels"] = dict(radius_mm=CASTER_SWIVEL_R, hits=sw_hits, ok=not sw_hits,
                                 rear_reach_y_at_floor=CC_Y - CASTER_SWIVEL_R,
                                 note="corner casters flip during the elevator back-off: the swivel circles reach y %.0f at floor level (outside the frame, below z 60)" % (CC_Y - CASTER_SWIVEL_R))
    return out


def cross_subsystem_check():
    """Base parts that changed in rev H vs the mast (default pose) and the arm at stow and at its low hard stop."""
    res = dict()
    try:
        import mast
        import arm
        mine = [(n, w) for n, pv, w, _, _ in _parts_full() if n.startswith(("corner_caster_block", "caster_R", "drawer_", "storage_bin", "basket_divider", "battery", "member_root_plate"))]
        mine += [(f"{n}@open", w) for n, pv, w, _, _ in drawer_parts(DRAWER_TRAVEL)]
        # rev H2 (review high #2): the arm is swept through the WHOLE elbow range at the lift's low hard stop and low soft
        # stop (the bin moved 40 mm toward the arm and 4 mm up in rev H), plus the three drop reaches at elbow 180.
        cases = [("mast", mast, spec.DEFAULT_POSE), ("arm_stow", arm, spec.POSE_STOW)]
        for z in (spec.Z_STOP_LO, 300.0):
            for th in (0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0):
                cases.append((f"arm_z{z:.0f}_elbow{th:.0f}_r0", arm, dict(spec.POSE_STOW, z_arm=z, reach=0.0, elbow_deg=th)))
            for r in (60.0, 120.0):
                cases.append((f"arm_z{z:.0f}_elbow180_r{r:.0f}", arm, dict(spec.POSE_STOW, z_arm=z, reach=r, elbow_deg=180.0)))
        for tag, mod, pose in cases:
            hits, gap = [], 1e9
            for on, _pv, ow in mod.parts(pose):
                ob = ow.val().BoundingBox()
                for n, w in mine:
                    bb = w.val().BoundingBox()
                    if bb.xmax < ob.xmin or ob.xmax < bb.xmin or bb.ymax < ob.ymin or ob.ymax < bb.ymin or bb.zmax < ob.zmin or ob.zmax < bb.zmin:
                        if n.startswith(("storage_bin", "basket_divider")) and not n.endswith("@open") and ob.xmax > BIN["x"][0] and ob.xmin < BIN["x"][1] and ob.ymax > BIN["y"][0] and ob.ymin < BIN["y"][1]:
                            gap = min(gap, ob.zmin - bb.zmax)
                        continue
                    v = w.val().intersect(ow.val()).Volume()
                    if v > 0.5:
                        hits.append((n, on, round(v, 1)))
            res[tag] = dict(hits=hits, min_vertical_gap_bin_to_part_above_mm=(round(gap, 1) if gap < 1e8 else None))
        arm_rows = {k: v for k, v in res.items() if k.startswith("arm_z")}
        gaps = [v["min_vertical_gap_bin_to_part_above_mm"] for v in arm_rows.values() if v["min_vertical_gap_bin_to_part_above_mm"] is not None]
        res["elbow_lift_sweep_summary"] = dict(cases=len(arm_rows), clashes=sum(len(v["hits"]) for v in arm_rows.values()),
                                               min_bin_to_arm_gap_mm=min(gaps) if gaps else None,
                                               bin_height_limit_mm=round(BIN["z"][1] - BIN["z"][0] + (min(gaps) if gaps else 0.0), 1),
                                               note="gap = bin (or divider) top to the lowest arm part above it at the lift LOW HARD STOP; the owned bin must be <= bin_height_limit_mm tall (day-0 measurement)")
    except Exception as e:   # noqa: BLE001
        res["skipped"] = repr(e)[:300]
    return res


def cable_paths():
    """Rev H: base cables. The base has no actuated joint; its moving things are the drawer (no cable crosses it), the
    battery (unplugged at J1 before it moves) and the caster swivels (no cables). Lengths are routed 3-D estimates."""
    tab = (BATT_POS_TAB_X, BATT_C[1] - BATT_DIM[1] / 2 - 8.0, BATT_C[2])
    notch = ((NOTCH_MAIN[0] + NOTCH_MAIN[1]) / 2, (NOTCH_MAIN[2] + NOTCH_MAIN[3]) / 2, TRAY_Z0)
    j1 = CONNECTORS[0][3]
    d = lambda a, b: sum(abs(a[k] - b[k]) for k in range(3))          # manhattan = routed length along faces
    l_tab_notch = d(tab, notch)
    l_lead = l_tab_notch + 60.0 + d((notch[0], notch[1], 117.0), j1) + 40.0
    return [
        dict(cable="battery + lead (F1 15 A on the + tab -> 14 AWG -> J1 XT60)", moves_with="battery (removal only)",
             path="+ tab (x %.0f, y %.0f, z %.0f) up the rear face, forward over the cradle wall, up through the tray notch (x %.0f, y %.0f), across to J1 (x %.0f, y %.0f)" % (tab + notch[:2] + j1[:2]),
             length_mm=round(l_lead / 10) * 10, slack_rule="no slack loop near the drive: zip-tie to the cradle side-wall slot and the tray notch",
             at_extremes="seated: plugged, no tension (lead length = path + 40 mm); battery removal: J1 UNPLUGGED first, the F1 holder lifted out of its open tray cradle, lead + F1 + XT60 drop through the notch into the 22 mm gap between tray (z 110) and battery top (z 88) and leave with the battery"),
        dict(cable="drive motor leads M+/M- (x2) and encoders J2/J3 (x2)", moves_with="nothing (motors are fixed)",
             path="motor terminals (x +-92..165, y ~0, z 50) up the motor bracket inner face to the DRV8871 / J2/J3 on the tray (x 15..30, y -135..-110)",
             length_mm=300, at_extremes="static; P-clip at the motor bracket, then zip-tied FLAT to the tray underside at MOTOR_LEAD_TIES (rev H2) so the bundle stays >= 15 mm above the battery top (z 87) in the slide-out tunnel; battery swap never touches it"),
        dict(cable="J9 ESP32 USB -> laptop", moves_with="nothing", path="tray -> right side rail INNER face, lower slot (z 80), forward to y > -16 under the laptop",
             length_mm=500, at_extremes="static; stays below the drawer (z >= 96 only between x 106..122 and the key in the TOP slot) and in front of it (y > -30)"),
        dict(cable="J10 lidar USB", moves_with="nothing", path="stand cable window (-X) under the laptop to its left ports", length_mm=400, at_extremes="static"),
        dict(cable="mast harness J4M/J4H/J5/J6/J14/J7/J12", moves_with="lift/arm/elbow/pan (MAST + ARM streams own the moving loops)",
             path="harness drop zone x(-155,-122) y(-104,-24) z 110..160, top-entry at the tray bulkhead column x -109",
             length_mm=None, at_extremes="base end is fixed (comb zip-ties); the moving loops' lengths across 290-985 / 0-339 / 0-180 / +-135 are checked by the mast/arm/head reports"),
        dict(cable="drawer", moves_with="drawer 0..126 mm", path="NONE: no cable is attached to or passes under the drawer", length_mm=0,
             at_extremes="n/a (checked: the drawer sweep hits nothing)"),
    ]



# ------------------------------------------------------------------ rev H2: review resolution, trimmed bench gates, crossing speed
CROSSING_SPEED = dict(
    frozen_m_s=0.30,
    applies_to="every doorway threshold (<= 13 mm bevel), 6 mm lip and elevator sill (32 mm gap, <= 10 mm step); elevator at the 10 deg recipe skew, thresholds forward",
    why="the only speed every sim set passed at: elevator rev B 736/736 incl. 11.0 V sag + ILIM low tolerance + 1 s overload; base rev H2 re-run 168/168 nominal AND 168/168 at 11.0 V / 1.60 N*m / 1 s on the 18 mm cradle; 0.15-0.20 m/s is stuck on mu 0.5 (elevator.md)",
    low_voltage_check="ELEV_VEFF=11.0, ELEV_TAU=1.60, ELEV_OVL_S=1.0: 168/168, longest time at ILIM 0.73 s (< 1 s DRIVE_OVERLOAD)",
    replaces=["spec TERRAIN_REQ '0.20-0.25 m/s'", "plan/actuators.md R-D3 '0.20 m/s (+-0.02)'", "Nav2 0.25 m/s on threshold segments", "base rev G '>= 0.25 m/s'"],
    travel_max_vel_x="unchanged 0.25 m/s elsewhere; 0.20 m/s cap whenever the lift is raised / arm extended (spec interlock); crossings only in the stowed, retracted pose",
)

BENCH_GATES = dict(
    total_hands_on_min=65,
    keep=[
        dict(gate="day-0 measurements", what="FIT0185 face-thread depth (>= 3.5 mm), caster height / plate / hole pitch into base.py (corner_fit ok), battery thickness <= 67 mm, bin height <= the sweep limit (cross_subsystem.elbow_lift_sweep_summary), real motor offered up beside the cradle (connector exit, >= 10 mm or rotate the battery)", min=15),
        dict(gate="T0", what="drawbar pull >= 60 N with the 75 kOhm ILIM resistors", min=5),
        dict(gate="T2", what="ballasted bare base: 10/10 forward crossings of a 13 mm bevel and a 10 mm step at 0.30 m/s + elevator mock-up recipe (10 deg skew, 0.30 m/s, 10 each way)", min=30),
        dict(gate="battery swaps", what="3 swaps, each < 2 min, no tool, strap closed", min=10),
        dict(gate="drawer pull", what="closed drawer starts to move at >= 5 N on the finger lip (luggage scale)", min=5),
    ],
    folded_in=["T8 creep: no separate gate; park the loaded base on its wheels overnight and look at witness marks + camber in the morning"],
    dropped=["0.5 mm feeler under each corner caster (T2 shows any rock)", "printing the 2 mm front caster block before T2 (only if T2 fails)",
             "drawer 4 kg / 6 deg ramp hold (sim: 86 N hold vs 7 N demand, SF 12; T2 sill crossings with the drawer closed cover it)"],
)

REVIEW_RESOLUTION = [
    dict(priority="high", item="motor bracket rear gusset 0.9 mm inside the gearbox (66 mm^3), hidden by the skip list", status="FIXED",
         detail="motor_bracket_R() cuts a Ø38.4 clearance cylinder on the gearbox axis (y BODY_DY, z AXLE_Z + BODY_DZ) for x 148..165 (gusset NOT moved outward: M5 ear-bolt head at y -33). The pair stays on the skip list only for its face sliver; a new explicit check asserts gearmotor x bracket < 20 mm^3 (now 13.7 mm^3 = the 0.01 mm face-coincidence sliver, both sides). Plate bending row unchanged (the cut is inboard of the face)."),
    dict(priority="high", item="integration report stale (rev G) / bin-to-arm 2.5 mm at the low stop", status="DONE for the base side; CR for the integration owner",
         detail="cross_subsystem_check() now sweeps the arm through elbow 0/30/60/90/120/150/180 at lift 290 (hard stop) and 300 (soft stop), plus reach 60/120 at elbow 180, against the rev H2 base (bin, divider, drawer closed AND open, cradle, corner blocks): see cross_subsystem.elbow_lift_sweep_summary (clashes, min gap, bin height limit). Tip force from the CAD masses: stability_for_integrator.tip_force_from_cad_masses (push at the mast top). assembly.py / integration_report_final.md / URDF+MJCF are not base-owned -> CR-H2-1."),
    dict(priority="high", item="caster dimensions are estimates; corner block hard-coded", status="FIXED",
         detail="CASTER_H, CASTER_PLATE_XY, CASTER_HOLE_PITCH drive caster_2in(), caster_block() and corner_caster_block() (extents = plate + 4 mm rim; holes under the side rail go straight into its T-nut, others get side-entry nut slots). corner_caster_fit() reports region-A thickness (>= 3 mm), slot alignment and screw engagement with ok/fallback; fallback decided now: CC_X = 134 (plate only under the end rail), its tip margins precomputed in stability_for_integrator.corner_fallback. Nominal geometry is byte-identical to rev H (volume diff 0)."),
    dict(priority="medium", item="battery swap: blind 100 mm carry, 1 mm headroom with the 66 mm battery", status="FIXED",
         detail="BATT_DIM = 152 x 94 x 66 (parts.json); CRADLE_FLOOR_Z 20 -> 18 (battery z 21..87, 3 mm under the rear end rail); BATT_PLAY 1.0 keeps the 77 mm wall line (1 mm per side, BD-02). Cradle floor strips continue as L-section runners (17 x 3 + 3 x 12 upstand) to y -185 with a rear tie bar and a 45 deg x 3 ramp: set the battery on the runner ends, push. Runner SF in robustness. Cradle 204 x 204 mm fits the 250 bed. Elevator recipe re-run on the 18 mm cradle: 168/168 nominal and 168/168 at 11.0 V / ILIM low / 1 s overload. Motor + encoder leads: 4 zip-tie slot pairs (MOTOR_LEAD_TIES) under the tray, bundle flat to the underside."),
    dict(priority="medium", item="motor-to-cradle 12.4 mm, encoder connector exit unverified", status="DECIDED",
         detail="gate kept (cradle printed only after a real motor is offered up). Contingency checked in CAD now: battery turned 90 deg (BATT_DIM (94, 152, 66), centre y -64, front stop wall unchanged) gives 41.4 mm per side, zero interferences with every base part, slide-out path unchanged, CG shift ~3 mm rearward; terminal tabs then sit on the 94 mm face (BATT_POS_TAB_X from the real battery)."),
    dict(priority="medium", item="crossing speed given as 0.20 / 0.20-0.25 / 0.25 / 0.30 m/s", status="FROZEN at 0.30 m/s (base text) + CR-H2-2",
         detail="see crossing_speed; low-voltage set passed so 0.30 stands. Base T2, terrain verdict and interface text updated; spec / Nav2 / actuators.md / elevator behaviour are other owners -> CR-H2-2. interfaces.consumes interlock text now quotes spec: 2 deg tilt guard, 0.20 m/s when raised."),
    dict(priority="medium", item="trim the base bench gates to ~1 h", status="DONE", detail="see bench_gates (65 min hands-on); assembly_sequence step 7 feeler removed, step 20 rewritten, T8 folded into an overnight park."),
    dict(priority="low", item="drawer T-key 30 mm engaged when open", status="NOT CHANGED (sacrificial sled)",
         detail="SF 3.1 cross-layer with a 50 N lean; the sled is labelled 'do not lean' and a short key coupon is printed and tried in a V-slot offcut before the 4.5 h sled (print_list note). Moving the stop tab would shorten the 126 mm open travel that puts the whole bin behind the arm."),
    dict(priority="low", item="no spare wheels / hubs / FIT0185", status="CR", detail="CR-H2-3: add one Pololu wheel pair + hub pack to the team's out-of-budget order with the spare FIT0185 and DRV8871 (actuators.md R-E0)."),
]

CHANGE_REQUESTS_H2 = [
    dict(id="CR-H2-1", to="integration (cad/src/assembly.py, cad/out/integration_report_final.md, sw URDF / sim MJCF)",
         request="re-run assembly.py on base rev H2 once (checks, lift sweep, URDF/MJCF regeneration; no renders). assembly.py still reads rev G names (caster_B, antitip_skid, skid_contact_points_mm) and must use stability_for_integrator.contacts_mm (2 rear corner casters, no skids). MJCF: corner casters at (+-150, -190) swivel / 20 mm trail, battery cradle box bottom z 18, battery 152 x 94 x 66 at z 21..87, drawer sled 0.30 kg + bin top z 204."),
    dict(id="CR-H2-2", to="spec.py TERRAIN_REQ / SAFETY_INTERLOCKS, sw nav2.yaml, plan/actuators.md R-D3, sim elevator behaviour (CR-E1)",
         request="one crossing speed 0.30 m/s for thresholds, lips and elevator sills (elevator: 10 deg recipe skew); delete '0.20-0.25' and '0.20 +-0.02' for crossings; travel max_vel_x stays 0.25."),
    dict(id="CR-H2-3", to="sheet/parts.json (team out-of-budget order)", request="add 1 Pololu 90x10 wheel pair + 1 Pololu 6 mm hub pack as spares next to the spare FIT0185 / DRV8871."),
    dict(id="CR-H2-4", to="spec.py TERRAIN_REQ", request="battery cradle ground-clearance exception 20 -> 18 mm (base rev H2), sim-checked; and caster data (CASTER_H / plate / hole pitch) recorded from the real part on day 0."),
]

if __name__ == "__main__":
    import time, glob
    t0 = time.time()
    P = _parts_full()
    for pose in (spec.DEFAULT_POSE, spec.POSE_STOW, spec.POSE_HIGH_REACH):
        build(pose)
    PR = printed_dict()
    byname = {n: w for n, _, w, _, _ in P}

    # ---- mass / cg
    rows, M, mx, my, mz, M_nom, printed_M, printed_nom, tray_unit_M = [], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    tu_names = tray_unit_names()
    for n, prov, w, src, m in P:
        mm, c = _mass_and_cg(n, w, m)
        mn, _ = _mass_and_cg(n, w, m, nominal=True)
        row = dict(name=f"{NAME}/{n}", provenance=prov, source=src, mass_kg=round(mm, 4), bbox=bbox(w), cg_mm=[round(v, 1) for v in c])
        if prov == "printed":
            mat, _, f = material(n)
            row["material"] = mat; row["infill_factor"] = f
            printed_M += mm; printed_nom += mn
        if n in tu_names:
            tray_unit_M += mm
        rows.append(row)
        M += mm; M_nom += mn; mx += mm * c[0]; my += mm * c[1]; mz += mm * c[2]
    for n, m, c, src in LUMPED:
        rows.append(dict(name=f"{NAME}/{n}", provenance="bought", source=src, mass_kg=m, bbox=None, cg_mm=list(c)))
        M += m; M_nom += m; mx += m * c[0]; my += m * c[1]; mz += m * c[2]
    cg = [round(mx / M, 1), round(my / M, 1), round(mz / M, 1)]
    print("mass", round(M, 3), "printed", round(printed_M, 3), "cg", cg, "tray unit", round(tray_unit_M, 3))
    stab = stability(M, cg)
    for k, v in stab["by_pose"].items():
        print("stability", k, v["mass_kg"], v["cg_mm"], v["worst_edge"], v["worst_margin_mm"], v["support_loads"])
    print("edges", [e["edge"] for e in stab["edges"]])
    stab["tip_force_from_cad_masses"] = tip_forces(stab)
    print("tip force", stab["tip_force_from_cad_masses"]["summary"])
    _cc = CC_X
    globals()["CC_X"] = 155.0 - CASTER_PLATE_XY[0] / 2                      # fallback: corner casters inboard (plate under the end rail only)
    fb_st = stability(M, cg)
    stab["corner_fallback"] = dict(cc_x=CC_X, worst_margin_mm={k: v["worst_margin_mm"] for k, v in fb_st["by_pose"].items()},
                                   side_edge_margins_mm={k: [e["margin_mm"] for e in v["edge_margins"] if "rear corner caster" in e["edge"]] for k, v in fb_st["by_pose"].items()},
                                   tip_force=tip_forces(fb_st)["summary"],
                                   note="only if caster_mounts.corner_fit.ok is false; rev H values in by_pose / tip_force_from_cad_masses")
    globals()["CC_X"] = _cc
    print("corner fallback", stab["corner_fallback"])

    # ---- ground clearance (TERRAIN_REQ: everything but wheels / hubs / casters / rollers >= 30 mm)
    exempt = ("wheel_", "hub_", "caster_F", "caster_RL", "caster_RR")
    batt_exc = ("battery_cradle", "battery_strap", "battery_EP1210")            # rev H exception (slide-out battery): checked in terrain_checks
    gc = sorted((round(zmin_opt(w), 2), n) for n, _, w, _, _ in P if not n.startswith(exempt))
    gc_viol = [(n, z) for z, n in gc if z < spec.TERRAIN_REQ["min_ground_clearance_mm"] - 0.05 and n not in batt_exc]
    gc_batt = min(z for z, n in gc if n in batt_exc)
    print("lowest non-exempt parts", gc[:6], "violations", gc_viol)
    front_caster_low = zmin_opt(byname["caster_F"])
    print("battery cradle lowest", gc_batt, "front caster lowest", round(front_caster_low, 2))

    # ---- interferences
    intended = [
        ("gearmotor_R", "hub_R"), ("gearmotor_L", "hub_L"), ("hub_R", "wheel_R"), ("hub_L", "wheel_L"),
        ("gearmotor_R", "motor_bracket_R"), ("gearmotor_L", "motor_bracket_L"),
        ("esp32_devkitc_v4", "perfboard_with_sockets"), ("tmc2209_stepsticks_x2", "perfboard_with_sockets"),
        ("relay_socket", "relay_iso_mini_40A"), ("side_rail_R_2040x380", "drawer_sled"),
    ] + [(f"tray_stud_{k}", f"tray_nut_{k}") for k in TRAY_STUDS] \
      + [("tray_stud_S4", "tray_support_bracket")]
    skip = {frozenset(p) for p in intended}
    t1 = time.time()
    inter = interferences([(n, w) for n, _, w, _, _ in P], min_vol=1.0, skip=skip)
    print("interferences", inter, f"{time.time()-t1:.0f}s")
    # rev H2 (review high #1): the gearmotor/bracket pair is skipped above only for its face-contact sliver; check it
    # explicitly so a real clash (rev H: 79.8 mm^3, gusset 0.9 mm into the gearbox) can never hide behind the skip list.
    motor_overlap = {t: round(byname[f"gearmotor_{t}"].val().intersect(byname[f"motor_bracket_{t}"].val()).Volume(), 1) for t in "RL"}
    print("gearmotor vs bracket overlap mm^3", motor_overlap)
    assert max(motor_overlap.values()) < MOTOR_BRACKET_MAX_OVERLAP_MM3, motor_overlap

    mech = mechanism_checks(P)
    sw_hits = mech["caster_swivels"]["hits"]
    print("mechanisms: drawer ok", mech["drawer"]["ok"], [r["hits"] for r in mech["drawer"]["positions"]],
          "| battery path ok", mech["battery_removal"]["ok"], mech["battery_removal"]["hits"][:5], "| swivels", sw_hits)
    xsub = cross_subsystem_check()
    print("cross-subsystem", xsub)

    # ---- saddle walls vs rail faces, caster screw tips
    saddle = dict(design="front: caster_block(+1) saddle (rev G); rear: corner_caster_block R/L (rev H)", rail_faces_y=dict(front=[170.0, 190.0]),
                  clearance_mm=0.2, wall_height_mm=SADDLE_WALL_H, rail_bolts="4x M5x16 at x +-28, +-42, 10 mm grip, counterbores from below to z %.0f" % RAIL_BOLT_CB_TOP,
                  bolt_heads_outside_caster_plate=abs(28.0) - 4.25 > CASTER_PLATE / 2,
                  front_lift_mm=FRONT_CASTER_LIFT, front_caster_lowest_z=round(front_caster_low, 2),
                  fallback_stl="out/stl/base__caster_block_F_lift2_FALLBACK.stl (rev F 2 mm lift; only if T2 says so)")
    tips = {}
    for tag, zb in (("F", CASTER_H + FRONT_CASTER_LIFT), ("corner", CASTER_H)):
        n0, n1, tip = caster_nut_z(zb)
        tips[tag] = dict(spacer_underside_z=zb, nut_pocket_z=[n0, n1], screw_tip_z=tip, tip_past_nut_mm=round(tip - n1, 1),
                         tip_below_block_top_mm=round((90.0 if tag == "F" else CC_BLOCK_TOP_C) - tip, 1), ok=(tip - n1 >= 1.0 and 90.0 - tip >= 1.0))
    tips["corner_side_rail_screw"] = dict(at="(+-165, -175)", grip_mm=CASTER_PLATE_T + 1.0 + (70.0 - CASTER_H), into_slot_mm=round(CASTER_SCREW_L - (CASTER_PLATE_T + 1.0 + 70.0 - CASTER_H), 1),
                                          ok=CASTER_SCREW_L - (CASTER_PLATE_T + 1.0 + 70.0 - CASTER_H) >= 4.0)
    print("caster screws", tips)

    # ---- harness drop zone, header access column, thumb nuts
    hdz_hits = _vol_hits(P, box(-155.0, -122.0, -104.0, -24.0, 110.5, 160.0))
    above_hits = _vol_hits(P, box(-116.0, -96.0, -139.0, -39.0, HDR_Z0 + 16.0, 240.0))
    print("harness drop zone hits", hdz_hits, "header access column hits", above_hits)
    stud_clear = {}
    for k, (x, y, _) in TRAY_STUDS.items():
        best = 99.0
        for n, _, w, _, _ in P:
            if n in ("electronics_tray", f"tray_nut_{k}", f"tray_stud_{k}") or (n.startswith("tray_") and k not in n and ("stud" in n or "nut" in n)):
                continue
            bb = w.val().BoundingBox()
            if bb.zmax < 113.5 or bb.zmin > 140:
                continue
            dx = max(bb.xmin - x, 0, x - bb.xmax); dy = max(bb.ymin - y, 0, y - bb.ymax)
            best = min(best, math.hypot(dx, dy) - 7.0)
        stud_clear[k] = round(best, 1)
    print("nut-driver (Ø14 socket) clearance (bbox, mm)", stud_clear)

    # ---- laptop fit checks
    lp = bbox(byname["laptop_P1_gen7"]); ls = bbox(byname["lidar_stand"])
    stand_plate_underside = LIDAR_MOUNT_Z - LIDAR_PLATE_T
    tilt = math.radians(4.0)
    slide_top = LAPTOP_Z0 + LAPTOP_H * math.cos(tilt) + (LAPTOP_D - (LAPTOP_Y[1] - 200.0)) * 0.0 + 2.0
    laptop_fit = dict(
        laptop_bbox=lp, seated_top_z=round(LAPTOP_Z0 + LAPTOP_H, 2), lidar_plate_underside_z=stand_plate_underside,
        vertical_clearance_seated_mm=round(stand_plate_underside - LAPTOP_Z0 - LAPTOP_H, 2),
        gap_laptop_front_to_stand_column_mm=round(STAND_COL_Y0 - LAPTOP_Y[1], 2),
        vent_gap_under_laptop_mm=CLIP_PLATE_T, play_per_side_mm=CLIP_PLAY,
        insertion=("tilt nose-down ~4 deg, nose on the front clip plates near y 200, slide forward under the lidar plate "
                   "(underside z %.1f; laptop top <= ~139 during the slide, decision 4), drop the rear into the rear pockets, strap" % stand_plate_underside),
        overhang_past_rails_mm=round(LAPTOP_X - 175.0, 2), clear_of_wheels="laptop bottom z 120 vs wheel top z 90",
        front_clips_cantilever_past_frame_mm=round(LAPTOP_Y[1] + CLIP_PLAY + CLIP_LIP_T - Y_RAIL, 2))
    print("laptop fit", laptop_fit["vertical_clearance_seated_mm"], laptop_fit["gap_laptop_front_to_stand_column_mm"])

    # ---- printability
    probs = {}
    for n, w in PR.items():
        p = check_printable(n, w)
        b = w.val().BoundingBox()
        mat, rho, f = material(n)
        probs[n] = dict(print_bbox=[round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)], problems=p, material=mat,
                        mass_kg=round(w.val().Volume() * rho * f, 4), print_rotation=str(PRINT_ROT[n]))
    print("printability", {k: v["problems"] for k, v in probs.items() if v["problems"]})

    # ---- print list (unique STLs, quantities incl. spares, queue order)
    print_list = []
    for n in sorted(PR, key=lambda k: (PRINT_QUEUE.index(_family(k)), k)):
        fam = _family(n)
        qty = 1 + sum(1 for c, o in STL_COPIES.items() if o == n)
        sp_ = SPARES.get(n, 0)
        hrs = PRINT_HOURS.get(fam, PRINT_HOURS.get(n, 1.0))
        print_list.append(dict(part=n, stl=f"out/stl/{NAME}__{n}.stl", material=material(n)[0], infill=material(n)[2],
                               orientation=PRINT_ORIENT_TXT.get(fam, PRINT_ORIENT_TXT.get(n, "as modelled")),
                               qty=qty, spares=sp_, est_hours_each=hrs, est_hours_total=round(hrs * (qty + sp_), 1),
                               print_bbox_mm=probs[n]["print_bbox"], mass_each_kg=probs[n]["mass_kg"],
                               notes=("after measuring the casters (front = 11 mm lift catch wheel)" if fam == "caster_block" else
                                      "after a real FIT0185 is offered up beside the battery" if fam == "battery_cradle" else
                                      "after measuring the casters; L = mirror STL" if fam == "corner_caster_block" else
                                      "after the bin is in hand (drill its floor through the sled pockets)" if fam in ("drawer_sled", "basket_divider") else
                                      "FIRST print (depends only on the 6x M3 / 31 PCD face pattern)" if fam == "motor_bracket" else
                                      "after measuring the laptop (SIDE_LIP_L variant if a port is within 22 mm of an end)" if fam == "laptop_clip" else "")))
    print_list.append(dict(part="caster_block_F_lift2_FALLBACK", stl=f"out/stl/{NAME}__caster_block_F_lift2_FALLBACK.stl", material="PETG",
                           infill=0.8, orientation=PRINT_ORIENT_TXT["caster_block"], qty=0, spares=0, est_hours_each=2.3, est_hours_total=0.0,
                           notes="NOT printed unless T2 shows the 11 mm catch wheel misbehaves (rev F 2 mm lift)."))
    print_hours = round(sum(r["est_hours_total"] for r in print_list), 1)
    print("print hours", print_hours)

    # ---- lidar clear arc
    def arc_of(rect):
        (xa, xb), (ya, yb) = rect
        angs = [math.degrees(math.atan2(yy - LIDAR_XY[1], xx - LIDAR_XY[0])) for xx in (xa, xb) for yy in (ya, yb)]
        return min(angs), max(angs)
    blockers = {"storage bin (z 114-204, rev H x 85..325)": (BIN["x"], BIN["y"]),
                "mast keep-out x(-215,-125) y(-190,-60): mast, lift foot/motor, brace, carriage at its low stop": ((-215.0, -125.0), (-190.0, -60.0))}
    arcs = {k: [round(v, 1) for v in arc_of(r)] for k, r in blockers.items()}
    merged = []
    for a, b in sorted(arc_of(r) for r in blockers.values()):
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    blocked = sum(b - a for a, b in merged)
    print("lidar blocked", round(blocked, 1), "clear", round(360 - blocked, 1))

    caster_reach = CASTER_YF + CASTER_SWIVEL_R
    hc = high_centering(stab["by_pose"]["DEFAULT_POSE"]["mass_kg"], stab["by_pose"]["DEFAULT_POSE"]["cg_mm"])
    print("high centering", hc["verdict"])
    front_most = max(bbox(w)["y"][1] for n, _, w, _, _ in P)
    print("caster swept to y", caster_reach, "front-most y", front_most)

    # ---- terrain arithmetic
    def sink(D, g_):
        r = D / 2
        return r - math.sqrt(max(r * r - (g_ / 2) ** 2, 0.0))
    terrain = dict(
        high_centering=hc,
        gap_32mm_sink_depth_mm=dict(drive_wheel_90=round(sink(90, 32), 1), caster_wheel_50=round(sink(50, 32), 1),

                                    note="square-on crossing only: a skewed 18 mm caster wheel can drop into a 32 mm gap; no turning within 0.3 m"),
        drive_force=dict(stock_ilim_2_13A_pair_N=53, fitted_ilim_2_99A_pair_N_traction_limited=66, worst_case_needed_N=56,
                         T0_pass_N=60, note="rev G: 75 kOhm fitted on day 0 (ELEC CR) -> 66 N vs 56 N (SF 1.18, traction ceiling); Nav2 square steps > 10 mm = obstacles"),
        min_ground_clearance_mm=dict(required=spec.TERRAIN_REQ["min_ground_clearance_mm"], lowest_non_exempt=gc[0], violations=gc_viol,
                                     battery_cradle_exception=dict(
                                         lowest_mm=gc_batt, why="rev H slide-out battery: its top must pass under the rear end rail (z 90)",
                                         clearance_over_worst_obstacle_mm=dict(
                                             threshold_13_all_contacts_on_floor=round(gc_batt - 13.0, 1),
                                             elevator_cab_10_down_edge_behind_dropped_wheels=round(gc_batt - 10.0 * (1 - 28.3 / 190.0), 1),
                                             elevator_cab_10_up_edge_behind_raised_wheels=round(gc_batt + 10.0 * (1 - 28.3 / 190.0) - 10.0, 1),
                                             method="rigid chassis on wheels (y 0) + corner casters (y -190); the step edge sits >= 28 mm behind the axle once the wheel is past it (r 45, 10 mm step)"),
                                         simulated="MuJoCo 3.3.7 (gpu-4090), cradle box lowered to z 20 + drawer mass: elevator recipe re-check 168/168 pass (96 single crossings + 72 full sequences, 0 and 4 kg); terrain set identical to the stock-cradle reference (see simulation)")),
        rear_support="two rear corner casters (+-150, -190); no skids (rev H)",
        front_caster_lowest_mm=round(front_caster_low, 2),
        motor_body_z=[round(spec.AXLE_Z + BODY_DZ - 18.45, 1), round(spec.AXLE_Z + BODY_DZ + 18.45, 1)],
        motor_encoder_end_x=round(MOTOR_FACE_X - MOTOR_LEN_BEHIND_FACE, 1),
        encoder_end_to_cradle_wall_mm=round(MOTOR_FACE_X - MOTOR_LEN_BEHIND_FACE - (BATT_DIM[0] / 2 + BATT_PLAY + 3.0), 1),
        nav2_footprint_mm=dict(x=[-200.0, SLED["x"][1]], y=[-206.0, round(front_most, 1)], y_floor_level=round(CC_Y - CASTER_SWIVEL_R, 1),
                               note="base only: above 60 mm the rear edge is the drawer lip y -206 (closed); at floor level the corner caster swivel circles reach y %.0f; front = crash foam; +X = drawer sled to %.0f (the stowed arm spine reaches 407 anyway). Drawer open (+126 mm rearward) only when stationary." % (CC_Y - CASTER_SWIVEL_R, SLED["x"][1])))

    rob, crash = robustness(stab, M)
    print("robustness min SF", min(r["safety_factor"] for r in rob if isinstance(r["safety_factor"], (int, float))))

    conn_table = [dict(id=j, label=lab, type=typ, centre_global_mm=list(c), mated_size_mm=list(s_), part=f"{NAME}/conn_{j}_{lab}",
                       on_tray_unit=True, where=wh) for j, lab, typ, c, s_, wh in CONNECTORS]
    conn_table += [dict(id=j, label=lab, type=typ, centre_global_mm=[round(v, 1) for v in c], part=None,
                        on_tray_unit=j in ("J8", "J9"), where=wh) for j, lab, typ, c, wh in CONNECTORS_ONBOARD]
    tnuts = sum(f["qty"] for s_ in ASSEMBLY_SEQUENCE for f in s_["fasteners"] if "drop-in" in f["type"])
    tnuts_pre = sum(f["qty"] for s_ in ASSEMBLY_SEQUENCE for f in s_["fasteners"] if "pre-loaded" in f["type"])

    decision_impl = [
        dict(item="9.1 laptop P1 Gen 7 + 4 corner clips", status="DONE",
             detail="laptop x +-%.1f, y %.1f..%.1f, z %.1f..%.2f, 1.95 kg; clip plate 10 mm, 100 long, lips 14 x 4 x 20, play 1.5 (+felt), 6 mm crash horn + 10 mm foam on the front end lips, 2x M5x12 at y 140/180 in the x=165 top slot; 2 STLs (FR / FL), diagonals = rotated copies; strap ear (26 x 4 slot) outboard of the side lip." % (LAPTOP_X, LAPTOP_Y[0], LAPTOP_Y[1], LAPTOP_Z0, LAPTOP_Z0 + LAPTOP_H)),
        dict(item="9.2 lidar (0,234), stand to 264.8, ToF (0,252,68)", status="DONE (rev G: stand on its own L-foot, ToF on its own wedge)",
             detail="column y 229..264.8 (3.8 mm from the laptop), cable window 236..256, L-foot = rear plate (2 M5 into the rail face) + top flange y 170..196 z 110..118 (2 M5 button heads into the rail top slot), FWD 0-deg mark engraved on the column front, 10 mm foam pad z 95..135; tof_wedge with 2x M3x16 into side-slot nuts in the stand base plate."),
        dict(item="9.3 member C deleted, brackets, front spacer", status="DONE (rev G: front spacer replaced by caster_block_F)",
             detail="brackets: 8 frame + 6 A/B + 4 stub = %d (2 spares). Caster nuts in side-entry slots (re-capturable) at z %s (front) / %s (rear) so the M5x16 tip passes the nut." % (sum(1 for n, *_ in P if n.startswith("corner_bracket_")), list(caster_nut_z(CASTER_H + FRONT_CASTER_LIFT)[:2]), list(caster_nut_z(CASTER_H)[:2]))),
        dict(item="9.4 rear caster saddle block at y -180", status="DONE (rev G: same design now also used at the front)",
             detail="body x -50..50, y -201..-159, z 63.5..90; walls 5 mm, z 90..102, 0.2 mm off both rail faces, 1.5 mm lead-in chamfers; 4 rail bolts x +-28/+-42; caster pocket nuts moved to z %s (tip must pass the nut: decision's z 80..84 left 0.5 mm with a washer)." % list(caster_nut_z(CASTER_H)[:2])),
        dict(item="9.5 rollers rear only", status="SUPERSEDED (rev G)", detail="rollers replaced by fixed PETG skids at (+-165, -160), lowest z 20 (guide review)."),
        dict(item="9.6 motor bracket spot-face, 6 mm gussets, R5 fillets", status="DONE (fillet partial)",
             detail="6.5 x 1.0 spot-faces on all 6 M3; gussets y +-(22.4..28.4); R5 fillets added at the ear-underside/plate corner (y 15.5..22.4) and at both ear-side/tab-underside corners. The ear-top/tab corner at (x155, z70) is the rail's own edge and cannot carry a fillet."),
        dict(item="9.7 e-stop pedestal and base e-stop deleted", status="DONE", detail="J7 = 2-way screw terminal, mast e-stop NC loop only."),
        dict(item="9.8 battery pocket +1 mm per side", status="DONE", detail="pocket 154 x 97 (1.5 mm play per side), walls 3 mm (x +-77..80)."),
        dict(item="9.9 basket -> owned bin", status="DONE", detail="bin modelled 240 x 170 x 90 inside spec.BASKET; printed basket exported only as base__basket_FALLBACK.stl."),
        dict(item="9.10 re-run checks", status="DONE", detail="interferences, 30 mm clearance, swivel envelopes, printability, lidar arc, SF table: see the sections of this report."),
        dict(item="elec rev C tray (C4)", status="DONE (rev G: J2/J3/J4M/J4H -> JST-XH per change request)", detail="J2/J3 encoders, motor leads to DRV terminals, J4M/J4H Dupont, J5/J6 2x8, J7/J12/J13 screw terminals, 2 TMC2209."),
    ]

    guidance_resolution = [
        dict(item="HIGH: high-centering on thresholds (rigid 4-point diamond)", action="DONE",
             detail="FRONT_CASTER_LIFT 2 -> 11 mm (front caster is a catch wheel; robot = wheels + rear caster tripod). Used 11, not the guide's 10, because the front caster also moved to y +180 (contacts +160 / -200): zero wheel lift with the REAR caster on 13 mm needs >= 10.4 mm. New terrain_checks.high_centering computes every case: %s Decel cap 0.5 m/s^2 (rock threshold %.2f m/s^2 in HIGH_REACH), PWM ramp on software stops, forward crossings at the frozen 0.30 m/s (rev H2), no turning within 0.3 m, CG >= 30 mm behind the axle (now %.1f). T2 is the first day-1 test; the 2 mm block is exported as a fallback STL; Stretch layout noted as last resort." % (hc["verdict"], min(v["rock_forward"]["decel_to_lift_rear_casters_m_s2"] for v in stab["by_pose"].values()), -stab["by_pose"]["DEFAULT_POSE"]["cg_mm"][1])),
        dict(item="HIGH: drive force margin (fit 75 kOhm ILIM on day 0)", action="DONE in the base model + ELEC change request",
             detail="drive rows, DRV8871 notes, assembly step 1 and terrain_checks.drive_force now assume 2.99 A (66 N vs 56 N); T0 >= 60 N stays as acceptance. The resistor itself is an ELEC/pinmap change (change_requests)."),
        dict(item="HIGH: wheel/hub/motor-face fasteners", action="DONE (one part not possible)",
             detail="Spot-faces 7.5 x 1.5 so an M3 washer fits under each head (engagement still 3.0 mm); assembly: threadlocker into the female thread with a toothpick, snug ~0.5 N*m, witness marks; hub: one set screw on the D flat, threadlocker on both, daily check; overnight loaded park on day 1 (no separate gate, rev H2). NOT DONE: wheel mid-plane 20 mm from the gearbox face. The hub is already at full engagement (shaft tip 0.5 mm inside its outer face) and the Pololu wheel core is solid (moving the face to x 170 puts 93 mm^3 of shaft into the wheel), so 20 mm needs a 380 -> 370 track change in spec (WHEEL_CX), offered as a SPEC change request."),
        dict(item="HIGH: front crash path (laptop and lidar are the bumper)", action="DONE",
             detail="front clips 100 mm long (y 130.7..230.7), bolts at y 140/180 (40 mm apart: bolt tension down by 3.3x); 6 mm horn on each front end lip + 10 mm foam (front face y %.1f, laptop corner y %.1f); 2 spare front clips in the print list; 'recheck lidar FWD after any bump' in assembly step 9. Bin moved to y <= -30 so the rear (rotated) clip horns clear it." % (LAPTOP_Y[1] + CLIP_PLAY + CLIP_LIP_T + HORN_L + CLIP_FOAM_T, LAPTOP_Y[1])),
        dict(item="MED: split caster_spacer_F; one caster block design", action="DONE",
             detail="caster_block(side) is one parametric saddle for front and rear (front caster moved to y +180 under the front rail, lift 11, front outer wall 4 mm tall). Lidar stand has its own L-foot (2 M5 face + 2 M5 top slot); ToF on a separate 2-screw tof_wedge. Only the two caster blocks depend on the caster measurement."),
        dict(item="MED: anti-tip rollers -> fixed skids", action="DONE",
             detail="antitip_skid (R20 nose, lowest z 20, 2x M5x16 into the 2040 bottom slot, compression load) replaces 2 forks + 2 rollers + 2 608 + 2 M8x40; M8 is gone (M3/M5 only); the 608s are free for the lift. Last base print."),
        dict(item="MED: tray retention and boundary connectors", action="DONE in the base model + ELEC change request",
             detail="M5 nylocs + washers with an 8 mm nut driver (no finger clearance needed); J2/J3/J4M/J4H modelled as latching JST-XH; tie-down slots for J2/J3 added; the bulkhead comb already zip-ties J4M/J4H/J5/J6/J7. Connector choice belongs to ELEC (change_requests)."),
        dict(item="MED: frame fasteners and bracket count", action="DONE",
             detail="outer bracket at each A/B root deleted (root plates kept): 18 of 20 brackets used, 2 spares (offered to the mast foot). Load-bearing joints (motor brackets, caster blocks, skids, lidar foot, battery ears, root plates) use PRE-LOADED roll-in/hammer T-nuts placed before the frame closes (assembly step 2/3); paint-mark every bolt. Rev F's 'no pre-loading needed' note reversed."),
        dict(item="MED: laptop handling", action="DONE",
             detail="clip play 0.75 -> 1.5 mm per side with stick-on felt, strap kept; SSH/remote desktop on day 0; exhaust vs lidar column check and the 20-minute lid-closed YOLO test added to steps 1 and 19."),
        dict(item="LOW: unverified vendor geometry / print order", action="DONE",
             detail="print queue: motor bracket first, battery cradle only after a motor is offered up, caster blocks after measuring, skids last; measure-first gate kept."),
        dict(item="LOW: spec change requests", action="DONE", detail="added to interface_change_requests (FRONT_CASTER_LIFT, no-high-centering check, CASTER_Y, Nav2/URDF notes)."),
        dict(item="Part count", action="PARTLY",
             detail="unique printed DESIGNS 13 -> 10 (motor bracket, root plate, cradle, caster block, skid, laptop clip, lidar stand, ToF wedge, tray, tray support); unique STLs 13 (L/R mirrors, F/B block heights). Hardware: no 608 / M8; M5 SHCS lengths 8/12/16 + M5x12 button + M5x16 set screw."),
    ]

    report = dict(
        closeout_rev_H=[
            dict(item="rear corner casters (spec FINAL FEATURE SET, elevator CR-E9)", status="DONE",
                 detail="caster_RL/RR at swivel (+-150, -190) on corner_caster_block_L/R (one design, L mirrored); centre rear caster, its saddle block, both skids and both rear under-rail brackets deleted; swivel circles clear (mechanisms.caster_swivels); same geometry as the simulated 'cc' base."),
            dict(item="removable battery (videos #1)", status="DONE",
                 detail="rev H2: 152 x 94 x 66 battery at z 21..87 on an 18 mm cradle floor, open-rear cradle with rear runners to y -185 (set down + push), front stop wall, 1 strap; slides out rearward under the rear end rail with 3 mm headroom, 4 mm past the root plates (narrowed), 32 mm past the corner blocks; path checked in 20 mm steps (mechanisms.battery_removal). Cost: cradle clearance 18 mm (TERRAIN_REQ 30 -> exception CR), sim-checked (simulation.elevator_recipe_recheck_H2)."),
            dict(item="pull-out basket on rails with detent; items cannot bounce/fall out", status="DONE",
                 detail="drawer: T-key in the right rail top slot, gravity detent (rigid ridges in the rear rail top-slot V), lip = closed stop, tab = open stop at 126 mm; bin moved to x 85..325 + 1 divider; basket_sim 0/300 orders lost an item, drawer never opened (simulation.basket_and_drawer)."),
            dict(item="elevator change requests (CR-E9)", status="DONE", detail="casters modelled, one block design per side (mirror), no shims; swivel sweep clear of frame, cradle and drawer; elevator recipe re-run on the rev H geometry 168/168 (simulation)."),
            dict(item="remove ToF mounts", status="DONE", detail="lidar stand nut slots, ToF wedge/board/frame code deleted; nothing on the base references the VL53L4CD."),
            dict(item="elec rev C2 tray connectors", status="DONE", detail="J6 polarized 4-pin, J14 2x2, J12 XT30 in the connector register (was crosscheck FAIL 'doc drift C4')."),
        ],
        guidance_resolution=guidance_resolution,
        revision="H2 (review 2026-11-22: motor-bracket gearbox clearance + explicit overlap check, caster data-driven corner block with fit check + fallback, 66 mm battery on an 18 mm cradle floor with rear runners (3 mm headroom), motor-lead tie points on the tray, elbow x lift sweep vs the bin, tip force from CAD masses, one 0.30 m/s crossing speed, bench gates trimmed to ~1 h). H (close-out 2026-11-22: two rear CORNER casters on corner blocks (skids + centre caster deleted), slide-out battery (z 23..88, open-rear cradle, front stop wall + strap), owned bin on a pull-out DRAWER (T-key, gravity-detent ridges, stops) with 2 dividers, ToF mounts removed, tray connectors per elec rev C2). Rev G: 11 mm front catch caster, lidar L-foot, M5x16 caster hardware, nylocs on the tray.",
        parts=rows, total_mass_kg=round(M, 3), cg_global_mm=cg,
        mass_notes=dict(printed_rule="PLA 1.24 g/cc x 0.90 thin-wall (%s) / x 0.55 otherwise; PETG 1.27 g/cc x factor %s" % (", ".join(THIN_WALL_PARTS), PETG_PARTS),
                        printed_mass_kg=round(printed_M, 3), printed_mass_task_rule_kg=round(printed_nom, 3),
                        total_mass_task_rule_kg=round(M_nom, 3), mass_band_kg=[round(M * 0.9, 2), round(M * 1.1, 2)],
                        electronics_tray_unit_kg=round(tray_unit_M, 3)),
        stability_for_integrator=stab,
        robustness=dict(load_paths=rob, crash_checks=crash, requirement="ROBUSTNESS_REQ static_sf >= 3 on structure; drive force is traction-limited (see terrain_checks.drive_force)",
                        no_printed_gears=True, no_threads_in_plastic="all printed joints use captive/side-slot hex nuts or T-nuts; ToF/BNO/buck use self-tapping M2/M2.5 into pilots (never re-tightened)",
                        self_aligning="slotted/T-nut rail joints everywhere; saddle walls self-locate the rear block; motor bracket tab seats on the rail face"),
        assembly_sequence=ASSEMBLY_SEQUENCE,
        fastener_summary=dict(drop_in_m5_tnuts=tnuts, preloaded_rollin_m5_tnuts=tnuts_pre, total_m5_tnuts_with_spares=tnuts + tnuts_pre + 8,
                              m5_shcs_lengths_mm=[8, 12, 16], m5_button_mm=[12], m5_set_screw_mm=16, m5_nyloc=4, m3_lengths_mm=[8, 12, 16], m3_washers=12,
                              m8="none (rev G)", corner_brackets_used=sum(1 for n, *_ in P if n.startswith("corner_bracket_")), corner_brackets_spare=20 - sum(1 for n, *_ in P if n.startswith("corner_bracket_")),
                              note="M3x8 bagged 'MOTOR FACE ONLY'. Pre-loaded roll-in/hammer T-nuts on every load-bearing joint (rev G)."),
        print_list=print_list, print_hours_total_est=print_hours,
        terrain_checks=terrain,
        laptop_fit=laptop_fit,
        caster_mounts=dict(saddle=saddle, screws=tips, corner_fit=corner_caster_fit()),
        decision_implementation=decision_impl,
        interfaces=dict(
            provides={
                "frame": "2040 side rails x=+-165 (x +-155..175), y -190..190, z 70..110; 2020 end rails y=+-180, z 90..110; deck top z=110",
                "spine": "members A/B 2020 at x=+-92 (y -170..20), 2040 cross-member x -102..102 y 20..60, all z 90..110; member C DELETED (rev F)",
                "mast_foot_seat": "top face of LEFT side rail, x -175..-155, z=110; x(-215,-125) y(-190,-60) z>70 free EXCEPT the base's mast stub x -155..-102, y -120..-100, z 90..110 (top face z=110 is a mast bolting face, top slot y=-110)",
                "mast_brace_anchor": "REAR end rail top slot y=-180 free for x <= -122 (tray stud S1 at x=-110 nearest; drawer ridges use x 62..138); rear end-rail BOTTOM slot carries the corner-block bolts (x +-115, +-147) and root-plate bolts (x +-92)",
                "harness_drop_zone": "x(-155,-122) y(-104,-24) z(110,160) free of base parts (checked)",
                "harness_bulkhead": "TOP-ENTRY column x=-109 (elec rev C2): J4M JST-XH 4 y~-128, J4H JST-XH 2 y~-117, J5 2x8 IDC y -112..-84, J14 2x2 Dupont y~-76, J6 polarized 4-pin y~-62, J7 2-way terminal y~-47; J12 XT30 pigtail in the tray front pocket (x -75..-65, y -35..-27). Free column above to z 240.",
                "connectors": conn_table,
                "electronics_tray_unit": dict(parts=sorted(tu_names),
                                              studs={k: dict(xy=[x, y], into=s_, fastener="M5x16 set screw (locked) + M5 nyloc + washer (8 mm nut driver)") for k, (x, y, s_) in TRAY_STUDS.items()},
                                              removal="power OFF (unplug J1); unplug J2/J3, motor leads at the DRV terminals, J4M/J4H, J5/J6 (from above), J7/J12/J13 screws, J8, J9; lift the main fuse holder out and slide lead/fuse/XT60 out of the right-edge notch; remove 4 nylocs (8 mm nut driver); lift straight up.",
                                              mass_kg=round(tray_unit_M, 3)),
                "laptop": "ThinkPad P1 Gen 7 at x +-%.1f, y %.1f..%.1f, z %.1f..%.2f (lid closed, hinge/exhaust +Y) on 4 corner clips; USB to ESP32 (J9), lidar (J10), webcam (J11)" % (LAPTOP_X, LAPTOP_Y[0], LAPTOP_Y[1], LAPTOP_Z0, LAPTOP_Z0 + LAPTOP_H),
                "basket": "owned bin x 85..325, y -200..-30, z 114..204 (<= 240x170x90) screwed to the PULL-OUT drawer sled (z 110..114) with 4 M3x8 (2 through the divider foot, 2 with fender washers); 1 divider at x 160 -> bays x 87.5-158.8 / 161.2-322.5; drop points x 130 / 190 / 250 (arm 0 / 0.06 / 0.12 at elbow 180), >= 42 mm from every wall. Drawer slides -Y 0..%.0f mm by hand, robot stationary." % DRAWER_TRAVEL,
                "lidar": f"RPLIDAR C1 centre ({LIDAR_XY[0]},{LIDAR_XY[1]}), mounting face z={LIDAR_MOUNT_Z}, scan plane z={LIDAR_SCAN_Z} level; software mask {[[round(a, 1), round(b, 1)] for a, b in merged]} deg (from +X, CCW)",
                "dropoff_tof": "REMOVED (rev H, team 2026-11-22): no sensor, no wedge, no nut slots, no cliff_tof frame",
                "estop": "NONE on the base (rev F). J7 2-way screw terminal carries the mast e-stop NC loop; unplugged/open J7 drops the relay (fail-safe). Red-tagged bench jumper for wheels-off work only.",
                "electronics": f"tray x -122..38, y -188..-20, floor top z=113. Perfboard 60x100 x -114..-54, y -139..-39 (z 119). ESP32 {ESP_C}, TMC2209 x2 x={TMC_X} y {TMC_YS}. DRV8871 origins {DRV_O}. Buck {BUCK_C}. Relay {RELAY_C}. Main fuse {FUSE_MAIN}. Acc fuse {FUSE_ACC}. BNO085 {BNO_C}.",
                "imu": f"BNO085 at {BNO_C}, flat; board +X = robot +X, +Y = forward (imu_link in base_joints.json); chip axes vs silkscreen to confirm on day 0",
                "wheel_axle": "z=45, wheel mid-planes x=+-190 (track 380), radius 45; 37D gearbox face x=+-165",
                "casters": f"2\" swivel: FRONT catch wheel axis (0,{CASTER_YF}) plate top z={CASTER_H + FRONT_CASTER_LIFT} ({FRONT_CASTER_LIFT:.0f} mm off the floor, caster_block_F); REAR CORNER casters axes (+-{CC_X:.0f},{CC_Y:.0f}) plate top z={CASTER_H} on corner_caster_block_L/R, contact (+-150, -170 inward .. -210 trailing) = the sim's 'cc' geometry; swivel envelopes r=45 kept free",
                "anti_tip_skids": "NONE (rev H): the rear corner casters are the rear support",
                "battery": "EP1210 at x +-75.5, y -82..12, z 23..88, terminals -Y; slides out REARWARD under the rear end rail (2 mm headroom) after J1 is unplugged and the strap opened; positive front stop wall; strap = rearward retainer",
                "drawer": dict(slide="T-key in the RIGHT side-rail TOP slot, y -200..-34 closed (slot must stay free of T-nuts for y -190..-30)", closed_stop="rear lip on the rail end faces y -190", detent="2 ridges at x 70 / 130 in the REAR end-rail TOP slot (y -180), keep x 62..138 free", open_stop="tab on the rear end-rail front face at %.0f mm" % DRAWER_TRAVEL),
                "lidar_stand_foot": "front end rail: +Y face slot (2 M5 at x +-18, z 100) and TOP slot (2 M5 at x +-18, y 180), flange z 110..118 under the laptop (z 120)",
                "nav2_footprint": terrain["nav2_footprint_mm"],
                "power": "12.8 V LiFePO4 10 Ah. F1 on the + tab -> XT60 J1 -> relay (coil loop via J7, mast e-stop) -> DRV8871 x2 (ILIM 2.99 A: 75 kOhm fitted day 0, ELEC CR) screw terminals, TMC2209 x2 VM (EN cut by the e-stop), DFR1015 5 V -> J12/J13 servo pairs. Per elec rev C.",
            },
            consumes={
                "mast_harness": "lift J4M (1x4) + J4H (1x2) from the mast foot, J5 16-way IDC (arm/carriage loop), J6 16-way IDC (head), J7 e-stop pair, J12 gripper and J13 head servo pairs; all plug in from ABOVE at the bulkhead column / terminal pocket.",
                "safety_interlocks": "Per spec SAFETY_INTERLOCKS (rev H2 text synced): BNO085 tilt guard 2 deg (zeroed at ARM, elevator CR-E6), 0.20 m/s cap whenever the lift is raised / arm extended, no lift-down with reach > 50 (except place routine), drive accel <= 0.4 m/s^2. DECEL cap 0.5 m/s^2 in Nav2 AND firmware (PWM ramp-down on software stops; only the e-stop cuts hard). Thresholds, lips and elevator sills: ONE frozen crossing speed 0.30 m/s (elevator rev B recipe, passes at 11.0 V / ILIM low tolerance), arm stowed + retracted, forward, no turning within 0.3 m; elevator at a 10 deg skew per the recipe.",
            }),
        assumptions=[
            "FIT0185 modelled by the Pololu 37D 131:1 STEP (gearmotor_37d_131): face-to-encoder 72.6 mm, 22 mm shaft, encoder exit UNVERIFIED.",
            "2\" caster: 63.5 overall, 42x42 plate (3 mm), Ø50 wheel, trail 20, 30x30 M5 holes: ESTIMATES, measure before printing the spacers.",
            "ThinkPad P1 Gen 7 per spec.LAPTOP (PSREF 354.4 x 241.2 x 17.05, 1.95 kg as configured); modelled as a closed slab.",
            "Laptop clip bolts at y 166/178 (12-24 mm inside the rail end, not the decision's >= 30 mm): the 69 mm front clip only overlaps the rail for y 161..190. Drop-in T-nuts make the end distance irrelevant; flagged for the reviewer.",
            "Laptop clip counterbore 5.5 deep (decision: 4) so the M5x12 SHCS head sits 0.5 mm below the plate top under the laptop; grip 4.5 mm, 7.5 mm into the T-nut.",
            "Owned bin assumed 240 x 170 x 90 mm outside, 2.5 mm walls/floor; any bin <= 240 x 170 x 90 with a flat floor fits the drawer (bin top z 204 < arm lowest point z 222 at the low stop).",
            "Rev H V-slot detail (common.vslot models the slot as a plain 6.2 x 6 rectangle): real 20-series V-slot has a ~1.5 mm 45-deg entry chamfer and a T cavity under ~1.8 mm lips; the drawer T-key flange (9.6 wide, 2.0 thick, 2.0 vertical play) and the 1.5 mm detent ridges are sized to it. Print the key and test it in an offcut before the sled.",
            "Team stock: ~%d M5 drop-in + ~%d roll-in/hammer T-nuts (+8 spares), 25 mm straps x2, 10 mm foam, stick-on felt, M5 nylocs x4, M3 washers x12, fender washers x4, 2x8 box headers + IDC, JST-XH 2/4/5 housings, 5.08 2-way terminals x3, 75 kOhm resistors x2." % (tnuts, tnuts_pre),
            "Masses not given: caster 70 g, wheel 25 g, hub 6 g, RPLIDAR C1 110 g, relay 25 g + socket 15 g, fuse holder 15 g, XT60 8 g, terminal 4 g, Dupont/IDC 3 g, ESP32 10 g, perfboard 22 g, TMC2209 4 g each, bracket 10 g, bin 0.30 kg; fasteners 0.22 kg + wiring 0.17 kg lumped.",
            "Stability: mast 1.4 kg (estimate), lift carriage 0.40 kg + lift motor 0.28 kg at the mast foot (decision_lift), arm and head from their current (rev2) reports; caster contacts 20 mm inboard of the swivel axes; rear stance = 2 corner casters (static split of the 4-point stance by moments, compliant tyres).",
            "Renders: the base owns no joints, so DEFAULT_POSE, POSE_STOW and POSE_HIGH_REACH give identical base geometry; base_{iso,front,right,top,rear_iso}.png stand for all three poses (build() is exercised at all three).",
            "Robustness numbers marked ESTIMATE come from decision_base 1b hand calculations; PETG in-layer 45 MPa, cross-layer 20-25 MPa; M5 drop-in T-nut pull-out ~1 kN.",
        ],
        interference_results=dict(checked_parts=len(P), found=inter, intended_contacts_skipped=[list(p) for p in intended],
                                  gearmotor_vs_bracket_overlap_mm3=dict(motor_overlap, limit=MOTOR_BRACKET_MAX_OVERLAP_MM3,
                                                                       note="explicit check (rev H2): the pair is on the skip list only for its face-contact sliver; rev H had 79.8 mm^3 (rear gusset 0.9 mm into the gearbox)"),
                                  caster_swivel_envelope_hits=sw_hits, harness_drop_zone_hits=hdz_hits,
                                  drawer_key_note="side_rail_R x drawer_sled = the T-key flange inside the SIMPLIFIED rectangular slot model (expected, constant over the whole travel; see mechanisms.drawer)",
                                  header_access_column_hits=above_hits, nut_driver_clearance_mm=stud_clear,
                                  note="zero-volume face contacts (rails/brackets/clips/bin/tray on rails, cradle ears under members, spacers under rails, saddle walls 0.2 mm off the rail faces) are not reported by design"),
        printability_results=probs,
        lidar_clear_arc=dict(scan_plane_z=LIDAR_SCAN_Z, level=True, lidar_xy=list(LIDAR_XY), blockers_deg_from_plus_X=arcs,
                             merged_blocked_intervals_deg=[[round(a, 1), round(b, 1)] for a, b in merged],
                             blocked_deg=round(blocked, 1), clear_deg=round(360 - blocked, 1),
                             note="Base e-stop removed. Mast uses its FULL keep-out rectangle (conservative); arm (z>=290) and head are outside the scan plane; laptop top z 137 is below it."),
        interface_change_requests=[
            "SPEC (rev H): CASTER_Y -> front only (0, 180); REAR_CORNER_CASTERS_RECOMMENDED -> REAR_CORNER_CASTERS (now in CAD, swivel (+-150, -190), contact -170..-210); DELETE ANTI_TIP_SKIDS; BASE_ENVELOPE y -> (-235 at floor / -206 above 60 mm, %.0f); MASS_EST base -> %.1f kg." % (front_most, M),
            "SPEC TERRAIN_REQ (rev H): min_ground_clearance 30 mm keeps for everything EXCEPT the slide-out battery cradle (20 mm, strap 21.5 mm): needed so the battery passes under the rear end rail. Checked: 7 mm over a 13 mm threshold with all contacts on the floor, >= 11.5 mm over a 10 mm elevator step edge; MuJoCo elevator recipe 168/168 with the lowered cradle.",
            "SPEC BASKET (rev H): x (40, 290) z (110, 200) -> drawer sled x 82..328 z 110..114 + bin x 85..325 z 114..204 (moved 40 mm toward the arm side; footprint +X still set by the arm spine at 407); drawer travel 126 mm rearward (robot stationary); 1 divider at x 160; drop points x 130 / 190 / 250.",
            "MISSION / SW (e2e CR follow-up): drop the 3 items at arm 0 / 0.06 / 0.12 m with the elbow at 180 deg (TCP x 130 / 190 / 250), never two items at one spot; release at the stow height (z_arm 300). basket_sim (MuJoCo, 300 orders, +-10 mm drop error, drives + elevator + 1.5 m/s^2 stop): 0 items lost with this layout, 17 lost with the rev G bin position, 114/200 with one drop spot. Re-run the e2e Monte Carlo with the new basket (sim owner).",
            "SIM (dynamics/e2e twin): MJCF base -> battery box z 0.023..0.088 (cradle 0.020), storage_bin z +4 mm, + drawer sled 0.30 kg at (-0.115, -0.165, 0.112) ROS frame; corner casters already = 'cc'. The 'lowcrd' edit used for this check is in the base report (simulation).",
            "SW (Nav2 / footprint): rear edge -0.206 m above 60 mm, corner caster swivel circles to -0.235 m at the floor; drawer closed before any base motion (mission step, no sensor).",
            "ELEC (rev H): J1 lead from the battery (F1 on the + tab, 14 AWG, XT60) ~%s mm, NOT fixed to the tray: it must follow the battery out (unplug J1 first). Tray connector register in this report follows rev C2 (J6 4-pin, J12 XT30, J14 2x2); the base CAD no longer carries J8/J13." % ("{:.0f}".format(cable_paths()[0]["length_mm"])),
            "MAST: 4 spare cast corner brackets in the base's 20-pack (rev H uses 16). The rear end-rail TOP slot x 62..138 is used by the drawer detent ridges; the RIGHT side-rail TOP slot y -190..-30 by the drawer key.",
            "ARM: basket_top_z in arm_report is 200 -> 204 (bin raised 4 mm by the drawer sled); arm lowest point z 222 at the low stop leaves 18 mm.",
        ],
        open_questions=[
            "Measured FIT0185: face-thread depth (sets the spot-face), shaft length, encoder exit, stall current; T0 pull result.",
            "Real 2\" caster hole pattern / height (all 3 caster blocks printed after measuring).",
            "Real EP1210 height <= 66 mm (2 mm headroom under the rear end rail) and the owned bin's outside size / flat floor.",
            "Real V-slot entry chamfer depth (1.5 mm assumed) sets the drawer detent hold; bench gate: empty drawer needs >= 5 N to start opening.",
            "P1 Gen 7 exhaust and port positions (laptop orientation; SIDE_LIP_L = 10 variant).",
            "FIT0185 output bearing under 44 N at 25 mm overhang (R1): watched in T2 and the overnight loaded park; fallback outboard 608 (option D).",
            "e2e Monte Carlo with the 3-bay basket (sim owner) to confirm >= 90 % full-order reliability.",
        ],
        mechanisms=mech,
        cross_subsystem=xsub,
        review_resolution=REVIEW_RESOLUTION,
        bench_gates=BENCH_GATES,
        crossing_speed=CROSSING_SPEED,
        change_requests=CHANGE_REQUESTS_H2,
        cable_paths=cable_paths(),
        simulation=SIM_RESULTS,
    )
    for f in glob.glob(os.path.join(OUT, "stl", f"{NAME}__*.stl")):
        os.remove(f)                                            # stale rev D STLs (rollers F*, basket, e-stop...) of this subsystem
    export_subsystem(NAME, build(spec.DEFAULT_POSE), PR, report)
    cq.exporters.export(to_print(caster_block(+1, lift=FRONT_CASTER_LIFT_FALLBACK)), os.path.join(OUT, "stl", f"{NAME}__caster_block_F_lift2_FALLBACK.stl"),
                        tolerance=0.05, angularTolerance=0.2)
    with open(os.path.join(OUT, f"{NAME}_joints.json"), "w") as f:
        json.dump(joints_json(P), f, indent=1)
    import common
    paths = []
    if os.environ.get("BASE_RENDER", "0") == "1":              # rev H2: renders only on request (this pass: checks, no new renders)
        paths = render(build(spec.DEFAULT_POSE), os.path.join(OUT, NAME), views=("iso", "front", "right", "top", "rear_iso"))
        paths += render(subset_assembly("base_underside", lambda n, w: w.val().BoundingBox().zmin < 90.0),
                        os.path.join(OUT, NAME + "_underside"), views=("front", "right", "rear_iso"))
    for f in glob.glob(os.path.join(OUT, f"{NAME}_skid_*.png")) + glob.glob(os.path.join(OUT, f"{NAME}_rear_caster_*.png")):
        os.remove(f)                                            # rev H: skids and the rear centre caster no longer exist
    print("rendered", len(paths), f"total {time.time()-t0:.0f}s")

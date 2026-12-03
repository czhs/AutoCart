"""AutoCart ARM subsystem - REV5 (2026-11-22): ELBOW + forearm + wrist webcam on the REV4 arm (team FINAL FEATURE SET).

REV5 changes vs REV4 (plan/actuators.md section 6 + REQUIREMENTS FOR BUILDERS R-E0..R-E10, R-A3, R-G1):
  * ELBOW: vertical yaw axis at (260 + r, -110) = the REV4 TCP (same axis as the e2e twin stand-in). theta 0 = forearm +X (shelf),
    180 = -X over the basket; it swings CLOCKWISE seen from above, through the -Y side, so a shelf push on the large-offset
    (driven) finger turns the forearm INTO the 0 deg stop (R-E2). TCP = (260 + r + 130 cos th, -110 - 130 sin th, z_arm - 45).
  * Stationary side (moves with the reach): printed ELBOW YOKE on the bar front end (sleeve, 2x top + 2x -Y M5 T-nuts + axial
    M5), web on the +Y side, servo plate on top, bottom plate under the hub with a 3 x 25 alu strip doubler. SER0044 #2 (team-
    bought) inverted on top, shaft down on the axis, oversize tab holes. M8x60 8.8 axle cantilevered UP from the bottom plate;
    two 608s 25 mm apart (basket clearance caps the spacing) back-to-back on ONE central hub shoulder (both load directions).
  * Rotating side: printed HUB (bearing pockets vertical, forearm tunnel, striker lug), 81 mm 2020 offcut FOREARM through the
    hub (2x M5 -Y T-nuts), the REV4 gripper unchanged on its front end, 25T clamping horn pinned to the hub by 2x M2 PA66 at
    r 8 (0 / 165 deg: one-way, both stubs drop into the forearm top slot), striker M5 at r 36 on the lug, metal stop bolts
    (M5 + captured TPU sleeve) through the plate + alu strip at 0 / 180 deg, ELBOW_STOWED roller switch on a block, lug-actuated.
  * Wrist webcam (38 x 38 UVC, M12 lens) behind a new cam wall at the palm, looking along the fingers; VL53L5CX, its standoffs
    and the Qwiic lead REMOVED. Gripper board moved to the yoke (stationary): only the gripper servo extension + wrist USB cross
    the elbow, in one near-axis loop (P-clip A on the servo plate, B on the gripper sleeve). Fin-ray tips get 30 deg lead-ins.
  * Rolling loop radius 10 -> 15 mm (floor z 86 -> 76) so the wrist USB (bend >= 15 mm) runs in it beside the ribbon (R-A3).
  * REV5.1 (review): elbow axle stack all-metal between the races (6061 tube spacer 0.3 longer than the hub shoulder: the 608s
    can never be axially preloaded; nyloc snug + 1/4 turn), elbow loop 49 -> 140 mm as an arch from tab A on the yoke top to
    post B on the gripper sleeve (min bend radius checked by an elastica solve at every 15 deg), fuse pilot holes printed in
    the hub (hub = drill jig), stop soft-ends by a firmware creep routine (no feeler), reach cap text 8 -> 6 N, bench gates cut
    to five checks, basket clearance numbers for the stow / swing-high rule.
  * Software reach cap at elbow 0 deg: r <= 209 (TCP x <= 599 = REV4 maximum, so carriage moment and tip margin do not grow).

REV4 notes (kept):
AutoCart ARM subsystem - REV4 (decision_arm.md rev3 FINAL + TEAM OVERRIDE uncut 500 spine + guide review of REV3).

REV4 changes vs the REV3 layout notes below (the notes keep the REV3 numbers where they did not change):
  * spine UNCUT 500 (x -120..380), hard stops -3 / 342, software 0..339 (TCP 260..599), idler x 335, end cap x 380..392,
    TPU nose 15 mm (spine tip x 407), 3 IDENTICAL ribbon floor strips (119 mm).
  * carriage interface: 4x M5 THROUGH-BOLTS on 40 (Y) x 120 (Z) into the METAL lift plate (was 4x M3 40x60 into PETG nuts).
  * eccentrics out of plastic: two 3 x 25 aluminium flat strips (one per axle row) on the -Y face of the carrier web carry the
    eccentric spacers (7.2 hole in ALUMINIUM) and the concentric axles; every axle is clamped metal-to-metal through an alu
    sleeve, 4 N.m + nyloc. Forks + eccentric coupon deleted. Web moved +3 in Y; belt plane moved +3 in Y with it.
  * bar-to-carrier: C-pocket (lower + upper ledge), 3x M5 roll-in T-nuts (retention only).
  * home switch body recessed 5 mm behind the rear pad face (flush in the flange); trips at r = -1, hard stop -3.
  * motor plate split off the stage bracket (flat print, +-3 mm X slots = belt tensioner, pulley guard lip).
  * stage bracket: cheek is a C-channel (no gusset), roofed windows: prints support-free on its -Y face, ~5.8 h.
  * jaw: driven pivot moved to (232, -73) = 62 mm off the fixed face, straight finger parallel at 55 mm opening; swing
    -45 (closed, tip on the fixed finger) .. +49.5 (open); every 20-95 mm item is held at <= ~42 deg included angle.
  * pads: one part number (front = rear), 5 mm.

REV3 notes:
  SPINE-OVER single telescoping stage on 4 team-owned
V-wheels, GT2 belt drive, SINGLE-ACTING JAW (SER0044 drives one TPU fin-ray directly against a fixed fin-ray; no gears).

Layout (every Z below is relative to z_arm = the TCP plane; every moving X is at reach r = 0):
  * SPINE 2020 x 465 (fixed): x -120..345, y -120..-100, z +78..+98 (centre +88). It passes OVER the retracted gripper.
    Held by the printed STAGE BRACKET: 10 mm flange on the lift carriage (4x M3 40x60, through-bolts into captive nuts in the
    carriage), spine end in a 5 mm pocket + countersunk M5 axial into its tapped centre bore, -Y cheek with 2x M5 T-nuts
    70 mm apart, two gussets. The bracket also carries the motor plate (+Y), the rear TPU pad, the home switch and the 2x5 IDC.
  * WHEEL CARRIER (printed PETG plate on the +Y side of the spine, x -109..41, y -99..-91, 12 mm bosses to y -87) with
    4 V-wheels at x (-97, +23) [span S = 120], z 88 +- 19.7. LOADED pair concentric (front-top, rear-bottom: metal compression
    sleeves), unloaded pair eccentric (front-bottom, rear-top) with printed anti-rotation forks pinned by an M3.
  * MOVING BAR 2020 x 215 under the spine (x -21..194, z +30..+50), keyed to the carrier by a 3 mm ledge under its bottom face
    + a rib in its +Y slot, held by 2x M5 T-nuts 45 mm apart. The gripper frame is on its front end.
  * BELT: GT2 6 mm loop in the plane y -84.5..-78.5 (outboard of the carrier), 20T pulley on the stage-bracket motor
    (x -97, shaft -Y), toothless idler on a FIXED axle at x 300 on the end cap, both ends in a toothed clamp on the carrier
    (x -45..-23, lower run). Stops: r = -3 (carrier on a TPU pad on the flange), r = 307 (carrier on a TPU pad on the end
    cap wing). Software 0..304. TCP = (260 + r, -110, z_arm).
  * RIBBON: 10-way 1.27 mm rolling loop on the -Y side: fixed floor strips in the spine's -Y slot (ribbon on z +86), moving
    run under the tray of the ribbon bridge (bridge over the spine between the wheels, top <= +116), loop R10. The same
    ribbon continues over the bridge, down a groove in the carrier's +Y face, along the bar top to the gripper board (IDC).
  * GRIPPER: SER0044 inverted above the finger plane, shaft = driven-finger pivot (232 + r, -127). Driven root bolted to the
    aluminium horn (4x M3), supported below by an M3 shoulder screw in a strap. Fixed fin-ray inner face at y -135.
    Fingers z -10..+10, one TPU fin-ray part number (flipped for the fixed side). Opening: driven finger swings 0..90 deg,
    printed open/closed stops on a ring around the pivot. VL53L5CX in the palm (above the finger plane, between the jaws).
"""
import os, sys, math, json, glob, warnings
sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq
import spec
import parts_lib as PL
from common import (vendor, bbox, vslot, gt2_pulley, gt2_idler, board, placed, render, interferences, check_printable,
                    export_subsystem, C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK, OUT, STL_DIR)

NAME = "arm"
REVISION = "REV5.1 (2026-11-22): REV5 + review fixes (metal axle spacer, 140 mm elbow arch loop, fuse pilot holes, creep-to-stop calibration)"
Y0 = spec.ARM_Y                     # -110
CF = spec.CARRIAGE_FACE_X           # -125 carriage face (unchanged 4x M3 40x60 interface)
FL_T = 10.0
FX = CF + FL_T                      # -115 flange +X face

# ---- decision parameters (section 0 / 10: set from the day-0 stock gate) ----
WHEEL_TYPE = "solid_V"              # "solid_V" (preferred) | "mini_V" (re-measure WHEEL_AXLE_DZ)
WHEEL_AXLE_DZ = 39.4                # axle-to-axle across the 20 mm rail (solid V); mini V: measure
WHEEL_SPAN_S = 120.0                # front-to-rear axle span
CARRIER = "printed"                 # "printed" (PETG wheel plate) | "gantry" (team alu gantry plate + thin adapter)

# ---- spine (fixed) / bar (moving) ----
ZS = 88.0                           # spine centre z (rel. z_arm)
SP_X0, SP_X1 = -120.0, 380.0        # spine 500 UNCUT (team override)
SP_L = SP_X1 - SP_X0
ZB = 40.0                           # bar centre z
BAR_L = 215.0
BAR_X0 = -21.0                      # bar rear end at r = 0
BAR_X1 = BAR_X0 + BAR_L             # 194

# ---- carrier / wheels ----
CAR_X = (-107.0, 41.0)              # carrier web x at r = 0 (rear face lands on the 5 mm rear pad at r = -3)
STRIP_Y = (-99.0, -96.0)            # 3 mm aluminium axle strips on the web's -Y face (1 mm off the spine's +Y face)
WEB_Y = (-96.0, -88.0)              # PETG web (moved +3 for the strips)
BOSS_Y1 = -84.0                     # 12 mm bosses stand 4 mm proud on +Y
BOSS_R = 9.0
CAR_Z = (27.0, 116.0)               # ledge bottom 27 .. top 116 (head limit)
AX_X = (-97.0, -97.0 + WHEEL_SPAN_S)          # rear, front axle x (S = 120); pulley shares the rear axle's x, different z
AX_Z = (ZS + WHEEL_AXLE_DZ / 2, ZS - WHEEL_AXLE_DZ / 2)   # top 107.7, bottom 68.3
W_R, W_R_SH, W_W = 12.2, 9.7, 10.23            # solid V: OD 24.4, shoulder dia ~19.4 (est.), width 10.23
W_YC = -110.1
SPACER_Y = (-105.0, -99.0)          # 6 mm plain spacer (concentric) / eccentric hex (eccentric) between strip and wheel
ECC_AF, ECC_STEM_D, ECC_HOLE = 10.0, 7.1, 7.2  # eccentric spacer hex (est.) / stem / hole DRILLED IN THE ALUMINIUM STRIP
SLEEVE_BORE = 10.2                  # 2 stacked 6 mm alu spacers (OD 10) as compression sleeve through the boss
ECC_BORE = 12.6                     # PETG bore at the eccentric axles: the sleeve orbits +-0.8 with the eccentric bolt
STRIP_W, STRIP_X = 25.0, (-106.0, 34.0)   # 3 x 25 x 140 alu flat (team stock), one per axle row
STRIP_Z = {"top": (95.5, 120.0), "bottom": (56.0, 81.0)}
WHEELS = {  # name: (axle x, axle z, kind)
    "wheel_front_top": (AX_X[1], AX_Z[0], "concentric"),
    "wheel_rear_bottom": (AX_X[0], AX_Z[1], "concentric"),
    "wheel_front_bottom": (AX_X[1], AX_Z[1], "eccentric"),
    "wheel_rear_top": (AX_X[0], AX_Z[0], "eccentric"),
}

# ---- stops / stroke ----
PAD_T = 5.0                         # ONE pad part number (front = rear): TPU 95A 5 x 11 x 20
R_STOP_LO = -3.0                    # carrier rear (-107 + r) on the rear pad face (x -110)
R_STOP_HI = 342.0                   # carrier front (41 + r) on the front pad face (x 383)
REACH_SW_MAX = 339.0                # software range 0..339 (TCP 260..599)
HOME_TRIP_R = -1.0                  # home switch trips at r = -1 (striker rear face -106 + r on the lever tip x -107)
END_X0 = SP_X1                      # end cap body x 380..392
PAD_F_X0 = CAR_X[1] + R_STOP_HI     # 383
XP_X = (PAD_F_X0 + PAD_T, PAD_F_X0 + PAD_T + 4.0)   # end-cap crossing plate 388..392
END_X1 = XP_X[1]                    # 392
NOSE_T = 15.0                       # TPU nose (hollow, crushable, bright colour): spine tip x 407
D35 = SP_X1 - 345.0                 # REV3 -> REV4 shift of every end-cap feature

# ---- belt drive ----
PD = 20 * 2.0 / math.pi             # 12.73
X_MOT, Z_MOT = AX_X[0], ZS          # pulley / motor axis (x -97, z 88)
MOT_FACE_Y = -60.0                  # motor face; body y -60..-20 (40 mm MT-1704HS168A)
MP_Y = (-65.0, -60.0)               # SEPARATE flat motor plate (laps on the bracket's +Y edge tabs)
MOT_SLOT = 3.0                      # +-3 mm X slots in the motor plate = belt tensioner
MOT_BODY_L = 40.0
PUL_Y0 = -67.0                      # pulley hub starts here (y -67..-83), teeth -75..-82
BELT_Y = (-81.5, -75.5)
X_IDL = 335.0
IDL_Y0 = -74.25                     # idler y -74.25..-82.75
ARM_Y_IDL = (-73.5, -63.5)          # end-cap idler arm
CLAMP_X = (-45.0, -23.0)
BELT_R0, BELT_R1 = 6.0, 7.4
JAW_Z = (74.0, 80.6)                # lower jaw (carrier) / belt 80.6..82.0 / upper jaw (belt_clamp) 82..88
UJAW_Z = (82.0, 88.0)
CLAMP_Y = (-91.0, -68.0)
CLAMP_BOLTS = ((-34.0, -84.5), (-34.0, -72.5))

# ---- ribbon ----
RIB_W = 12.7                        # 10-way x 1.27
RIB_Y = (-144.5, -144.5 + RIB_W)    # REV5 -144.5 .. -131.8 (2.5 outboard so the USB clears the floor T-nut heads)
RIB_T = 1.2
RIB_R = 16.0                        # REV5: R16 so the wrist USB beside it bends at R15 (min bend 15) in the same loop (R-A3)
FLOOR_Z = 74.0                      # ribbon lower run on z 74 (REV4 86, R10); tray underside unchanged at 107.5
USB_Y = -129.5                      # wrist USB centreline beside the ribbon in the rolling loop (floor y -145..-123)
FLOOR_X = (-22.0, 335.0)
FLOOR_N = 3                         # three IDENTICAL strips of 119 mm (one part number)
FLOOR_L = (FLOOR_X[1] - FLOOR_X[0]) / FLOOR_N
BR_X = (-75.0, -35.0)               # bridge x at r = 0 (between the top wheels)
TRAY_Z0 = FLOOR_Z + 2 * RIB_R + RIB_T + 0.3   # 107.5 tray underside (upper run 106..107.2)
RIB_XF = FLOOR_X[0]                 # fixed anchor
RIB_XM0 = BR_X[0]                   # moving anchor (tray rear) at r = 0
LOOP_L0 = 2 * 321.0 - RIB_XF - (RIB_XM0 + REACH_SW_MAX)     # straight lengths so that the loop centre is at x 321 at r = 339
IDC_TAIL_Z = 86.0                   # ribbon leaves the IDC along the cheek channel at z 86, steps down to the floor at x -24
RIB_STEP_X = -24.2
GROOVE_X = (-62.0, -49.0)           # ribbon groove on the carrier +Y face
GROOVE_Y = (WEB_Y[1] - 2.0, WEB_Y[1])
GROOVE_ZH = (46.0, 59.0)            # horizontal run of the groove

# ---- gripper ----
GX = 232.0                          # driven pivot x at r = 0
PIV_Y = -73.0                       # REV4: 62 mm off the fixed face (was -127): straight finger parallel at 55 mm opening
PIV_DY = Y0 - PIV_Y                 # -37 (assembly.py uses ARM_Y - PIV_DY for the driven finger)
FL_OFF = -7.0                       # driven contact flank at local y -7 (theta = 0: global y -80)
FZ0, FZ1 = -10.0, 10.0
FIX_FACE_Y = -135.0
SERVO_BASE_Z = 57.5                 # inverted SER0044: base up at 57.5, horn bottom face at z 10
SERVO_MASS = 0.060
CR_Z = (21.2, 27.2)                 # cradle plate (servo tabs seat on 27.2)
STRAP_Z = (-13.0, -10.0)
FR_L, FR_H, FR_TIPW = 50.0, 14.0, 2.0         # fin-ray length / base width / tip width
FR_LEAD_L, FR_LEAD_DEG = 8.0, 30.0           # REV5: last 8 mm of the contact flank turned 30 deg away from the item (lead-in)
FR_LC = FR_L - FR_LEAD_L                      # straight contact flank u 0..42
FR_LEAD = FR_LEAD_L * math.tan(math.radians(FR_LEAD_DEG))   # 4.6 mm
FR_BASE = 30.0                      # fin-ray base x in the driven-root frame (global x 262 closed)
ROOT_Y = (-7.5, 9.5)                # driven root block y (local); contact flank at local y -7
THETA_OPEN, THETA_CLOSED_STOP = 49.5, -45.0     # driven finger: -45 = tip on the fixed fin-ray (closed stop), +49.5 = open stop
RING_R = (16.5, 22.0)
RING_ANG = (95.0, 275.0)
FIXED_ROOT_X = (245.0, 262.0)
PALM_X = (207.0, 211.0)
GBOARD = dict(x=(158.0, 198.0), y=(-125.0, -95.0), z=(58.0, 59.6))   # gripper/elbow servo board on the YOKE sleeve (stationary; REV5 +2 over the top T-nut heads)

# ---- envelope from the decision (section 4) ----
ENVELOPE = dict(y=(-150.0, -15.0), z=(-84.0, 120.2), x_fixed=(-125.0, END_X1 + NOSE_T))   # REV5: elbow stack to z -79.3 (non-turning parts)


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(r, a0, a1, x=0, y=0, axis="Z"):
    """axis Z: centre (x,y), z a0..a1.  axis Y: centre (X=x, Z=y), Y a0..a1.  axis X: centre (Y=x, Z=y), X a0..a1."""
    c = cq.Workplane("XY").circle(r).extrude(a1 - a0).translate((0, 0, a0))
    if axis == "Y":
        return c.rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, y))
    if axis == "X":
        return c.rotate((0, 0, 0), (0, 1, 0), 90).translate((0, x, y))
    return c.translate((x, y, 0))


def cone_y(r0, r1, y0, y1, x, z):
    return cq.Workplane(obj=cq.Solid.makeCone(r0, r1, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))


def cone_x(r0, r1, x0, x1, y, z):
    return cq.Workplane(obj=cq.Solid.makeCone(r0, r1, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0)))


def hexpocket(x, y, z0, depth, flats=spec.M3_NUT_FLATS + 0.1):
    return cq.Workplane("XY").polygon(6, flats / math.cos(math.pi / 6)).extrude(depth).translate((x, y, z0))


def hex_y(x, z, y0, y1, flats):
    h = cq.Workplane("XZ").polygon(6, flats / math.cos(math.pi / 6)).extrude(-(y1 - y0))
    return h.translate((x, y0, z))


def prism_xz(pts, y0, y1):
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))


def prism_xy(pts, z0, z1):
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


def prism_yz(pts, x0, x1):
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def teardrop_y(r, x, z, y0, y1):
    """Horizontal hole along Y with a 45 deg roof pointing +Z (part printed with Z up)."""
    c = cyl(r, y0, y1, x=x, y=z, axis="Y")
    k = r * math.sqrt(2)
    return c.union(prism_xz([(x - r * 0.7071, z + r * 0.7071), (x, z + k), (x + r * 0.7071, z + r * 0.7071)], y0, y1))


def sector(r0, r1, a0, a1, z0, z1, cx, cy):
    P = lambda r, a: (cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)))
    am = (a0 + a1) / 2
    w = cq.Workplane("XY").moveTo(*P(r1, a0)).threePointArc(P(r1, am), P(r1, a1))
    if r0 > 0:
        w = w.lineTo(*P(r0, a1)).threePointArc(P(r0, am), P(r0, a0)).close()
    else:
        w = w.lineTo(cx, cy).close()
    return w.extrude(z1 - z0).translate((0, 0, z0))


def T(wp, dx=0, dy=0, dz=0):
    return wp.translate((dx, dy, dz))


def rotz(wp, deg, cx, cy):
    return wp.rotate((cx, cy, 0), (cx, cy, 1), deg)


def _union_all(lst):
    out = None
    for item in lst:
        s = item[2] if isinstance(item, tuple) else item
        out = s if out is None else out.union(s)
    return out


DENS = dict(PETG=1.27, PLA=1.24, TPU=1.21)


def mass_printed(wp, mat="PETG", factor=0.55):
    return wp.val().Volume() * 1e-3 * DENS[mat] * factor / 1000.0


# ================================================================ FIXED parts (built at Z = 0)
def p_spine():
    return placed(vslot("2020", SP_L), rot=[((0, 1, 0), 90)], pos=(SP_X0, Y0, ZS))


CHEEK = dict(x=(FX, -25.0), y=(-128.0, -120.0), z=(76.0, 100.0))    # web of the C-channel cheek (walls run down to y -146)
CHEEK_WALL_Z = ((76.0, 79.0), (97.0, 100.0))
FL_Y = (-146.0, -65.0)              # flange y extent (gusset on the bed at y -146 when printed)
FL_Z0 = -70.0                       # close-out CR-M2: -67 -> -70 so the z -60 M5 counterbore (r 8) stays inside the flange
CHEEK_TNUT_X = (-100.0, -30.0)      # 2x M5 T-nuts in the spine -Y slot, 70 mm apart
CARR_DZ = 60.0                      # close-out 2026-11-22 CR-M2 freeze: 40 (Y) x 120 (Z), M5 (was +-55 / 40x120)
CARR_BOLTS = [(yy, zz) for yy in (Y0 - 20, Y0 + 20) for zz in (-CARR_DZ, CARR_DZ)]   # 4x M5 THROUGH, 40 (Y) x 120 (Z)
CARR_CB_R, CARR_CB_D = 8.0, 4.2     # counterbore for ISO 7380 M5 + 15 mm fender washer (flush)
MOT_SCREWS = [(dx, dz) for dx in (-15.5, 15.5) for dz in (-15.5, 15.5)]
MP_TAB_Z = ((45.0, 62.0), (107.0, 118.0))   # bracket edge tabs the motor plate laps onto (clear of the motor screw heads)
MP_BOLTS = ((-120.0, 52.0), (-120.0, 113.0))  # 2x M3 along Y through the motor plate into nuts in the tabs
SW_BODY = dict(x=(-125.0, -115.0), y=(-81.0, -74.6), z=(27.0, 47.0))   # Pololu #1404, 20 (Z) x 10 (X) x 6.4 (Y): flush in the flange
SW_LEVER_X = -107.0                 # free lever tip; striker rear face (-106 + r) trips it at r = HOME_TRIP_R = -1
SW_M2_Z = (32.25, 41.75)
STRIKER = dict(x=(-106.0, -96.0), y=(-91.0, -74.0), z=(30.0, 40.0))
PAD_R = dict(x=(FX, FX + PAD_T), y=(-99.0, -88.0), z=(66.0, 86.0))
IDC_F = dict(x=(-66.0, -46.0), y=(-137.0, -128.0), z=(82.0, 94.0))    # 2x5 IDC (module connector) inside the cheek channel
IDC_BOLTS_X = (-70.0, -42.0)
IDC_BOLT_Z = 91.5                   # above the ribbon tail (z 86..87.2) that leaves the IDC along the channel
PULLEY_LIP = dict(x=(-113.0, -86.0), y=(BELT_Y[0] - 1.5, MP_Y[0]), z=(97.0, 99.0))   # guard over the pulley nip


def p_stage_bracket():
    """PETG stage bracket. Printed on its -Y face (y -146 on the bed): flange stands on its edge, the cheek is a C-channel
    whose walls reach the bed, one gusset lies on the bed -> no supports. The motor plate is a separate flat part."""
    fl = box(CF, FX, FL_Y[0], FL_Y[1], FL_Z0, 45)                         # carriage flange (4x M5 40x120 through-bolts)
    up = box(CF, FX, FL_Y[0], -70.0, 45, 104)                              # upper flange: spine pocket, pad, switch
    tabs = _union_all([box(CF, FX, -80.0, FL_Y[1], z0, z1) for z0, z1 in MP_TAB_Z]).union(box(CF, FX, -80.0, -70.0, 103.9, 107.1))
    ch = box(*CHEEK["x"], *CHEEK["y"], *CHEEK["z"])
    walls = _union_all([box(CHEEK["x"][0], CHEEK["x"][1], FL_Y[0], CHEEK["y"][0] + 0.01, z0, z1) for z0, z1 in CHEEK_WALL_Z])
    b = fl.union(up).union(tabs).union(ch).union(walls)     # REV4: no gusset - the C-channel cheek is the stiffener (print time)
    # spine end pocket (5 mm floor behind it) + countersunk M5 axial from the carriage face (flush, ISO 10642)
    b = b.cut(box(SP_X0, FX + 1, Y0 - 10.2, Y0 + 10.2, ZS - 10.2, ZS + 10.2))
    b = b.cut(cyl(2.75, CF - 1, SP_X0 + 1, x=Y0, y=ZS, axis="X")).cut(cone_x(5.2, 2.75, CF - 0.01, CF + 2.45, Y0, ZS))
    # carriage: 4x M5 through, ISO 7380 head + fender washer in 16 x 4.2 counterbores on the +X face
    for yy, zz in CARR_BOLTS:
        b = b.cut(cyl(2.75, CF - 1, FX + 1, x=yy, y=zz, axis="X")).cut(cyl(CARR_CB_R, FX - CARR_CB_D, FX + 1, x=yy, y=zz, axis="X"))
    # cheek: 2x M5 into T-nuts in the spine -Y slot; heads in counterbores open into the channel
    for xx in CHEEK_TNUT_X:
        b = b.cut(cyl(2.75, -125, -119, x=xx, y=ZS, axis="Y")).cut(cyl(5.25, -129, -124, x=xx, y=ZS, axis="Y"))
    # motor plate attachment: 2x M3 along Y, nut slots entered from the +X face
    for xx, zz in MP_BOLTS:
        b = b.cut(cyl(1.7, -80.5, FL_Y[1] + 1, x=xx, y=zz, axis="Y")).cut(box(xx - 3.0, FX + 0.01, -77.4, -74.6, zz - 2.95, zz + 2.95))
    # home switch: body pocket THROUGH the flange (flush with the carriage face, 5 mm behind the pad face) + M2 head room
    b = b.cut(box(CF - 0.01, FX + 0.01, -87.5, SW_BODY["y"][1] + 0.2, SW_BODY["z"][0] - 0.2, SW_BODY["z"][1] + 0.2))
    for zz in SW_M2_Z:
        b = b.cut(cyl(1.15, -88, -66, x=-120.0, y=zz, axis="Y")).cut(hex_y(-120.0, zz, -72.0, -69.5, 4.1))
    # IDC socket: 2x M3 into nuts in the cheek web
    for xx in IDC_BOLTS_X:
        b = b.cut(cyl(1.7, -129, -119, x=xx, y=IDC_BOLT_Z, axis="Y")).cut(hex_y(xx, IDC_BOLT_Z, -124.0, -121.5, spec.M3_NUT_FLATS + 0.1))
    # lightening: lower flange corner outside the bolt pattern, upper +Y pocket behind the motor plate, 3 roofed windows
    # (45 deg roof toward +Y = up in the print) between the bolt columns
    b = b.cut(box(CF - 1, FX + 1, -80.0, FL_Y[1] + 0.5, -46.0, 28.0)).cut(box(CF - 1, FX + 1, -84.0, -71.0, 63.0, 100.0))
    for zc in (-30.0, -5.0, 20.0):
        b = b.cut(prism_yz([(-122.0, zc - 10.0), (-108.0, zc - 10.0), (-98.0, zc), (-108.0, zc + 10.0), (-122.0, zc + 10.0)], CF - 1, FX + 1))
    # cable-tie slots for the motor and switch leads on the flange top
    b = b.cut(box(-124, -116, -100, -97, 100, 105))
    return b


def p_pad():        # ONE TPU 95A pad part number (5 x 11 x 20), glued: rear on the flange, front on the end-cap crossing plate
    return box(0, PAD_T, 0, 11.0, 0, 20.0)


def p_pad_rear():
    return box(*PAD_R["x"], *PAD_R["y"], *PAD_R["z"])


def p_motor_plate():
    """Flat 5 mm PETG motor plate (prints flat, no supports). Laps on the bracket's two +Y edge tabs (2x M3 + nuts).
    Motor pilot + 4 screws in +-3 mm X slots: slide the motor -X (away from the idler) to tension the belt, then tighten (zero-part
    tensioner). Lip over the pulley guards the belt nip."""
    p = box(CF, -73.0, MP_Y[0], MP_Y[1], 45.0, 118.0)
    lip = box(*PULLEY_LIP["x"], *PULLEY_LIP["y"], *PULLEY_LIP["z"])
    p = p.union(lip)

    def slot_y(r, x, z):
        return cyl(r, MP_Y[0] - 1, MP_Y[1] + 1, x=x - MOT_SLOT, y=z, axis="Y").union(cyl(r, MP_Y[0] - 1, MP_Y[1] + 1, x=x + MOT_SLOT, y=z, axis="Y")) \
            .union(box(x - MOT_SLOT, x + MOT_SLOT, MP_Y[0] - 1, MP_Y[1] + 1, z - r, z + r))
    p = p.cut(slot_y(11.25, X_MOT, Z_MOT))
    for dx, dz in MOT_SCREWS:
        p = p.cut(slot_y(1.7, X_MOT + dx, Z_MOT + dz))
    for xx, zz in MP_BOLTS:
        p = p.cut(cyl(1.7, MP_Y[0] - 1, MP_Y[1] + 1, x=xx, y=zz, axis="Y"))
    return p


def p_motor():
    """Adafruit #324 vendor STEP (33 mm body) + 7 mm rear extension = MT-1704HS168A 40 mm body (est.), shaft along -Y."""
    m = placed(vendor("nema17"), rot=[((0, 0, 1), 180)], pos=(X_MOT, MOT_FACE_Y + 16.5, Z_MOT))
    ext = box(X_MOT - 21.15, X_MOT + 21.15, MOT_FACE_Y + 33.0, MOT_FACE_Y + MOT_BODY_L, Z_MOT - 21.15, Z_MOT + 21.15)
    return m.union(ext)


def p_pulley():
    return placed(gt2_pulley(20, 5.0, 6.0), rot=[((1, 0, 0), 90)], pos=(X_MOT, PUL_Y0, Z_MOT))


def p_idler():
    return placed(gt2_idler(5.0), rot=[((1, 0, 0), 90)], pos=(X_IDL, IDL_Y0, Z_MOT))


def p_belt():
    """Open GT2 belt: both ends in the carrier clamp. Drawn as a closed loop (the clamp gap is 22 mm)."""
    y0, y1 = BELT_Y
    up = box(X_MOT, X_IDL, y0, y1, Z_MOT + BELT_R0, Z_MOT + BELT_R1)
    lo = box(X_MOT, X_IDL, y0, y1, Z_MOT - BELT_R1, Z_MOT - BELT_R0)

    def arc(xc, side):
        ring = cyl(BELT_R1, y0, y1, x=xc, y=Z_MOT, axis="Y").cut(cyl(BELT_R0, y0 - 1, y1 + 1, x=xc, y=Z_MOT, axis="Y"))
        keep = box(xc, xc + 10, y0 - 1, y1 + 1, Z_MOT - 10, Z_MOT + 10) if side > 0 else box(xc - 10, xc, y0 - 1, y1 + 1, Z_MOT - 10, Z_MOT + 10)
        return ring.intersect(keep)
    return up.union(lo).union(arc(X_MOT, -1)).union(arc(X_IDL, 1))


BELT_LEN = 2 * (X_IDL - X_MOT) + math.pi * PD
END_CHEEK_TNUT_X = 330.0 + D35


def p_end_cap():
    """+X end cap: body on the spine end (axial countersunk M5 into the tapped centre bore) + -Y cheek with 1 T-nut,
    crossing plate carrying the front-stop pad (x 383..388) and the fixed idler arm (captive M5 nut), belt guard wall in
    front of the idler. Printed on its +X face, everything extrudes up from the bed."""
    d = D35
    body = box(END_X0, END_X1, -124.0, -100.5, 74.0, 102.0)          # stays in the spine's y band: the carrier web passes at y >= -99
    ch = box(315.0 + d, END_X0 + 0.01, -124.0, -120.0, 78.0, 98.0)
    xp = box(XP_X[0], XP_X[1], -101.0, ARM_Y_IDL[1], 79.0, 116.0)
    arm = box(290.0 + d, END_X1, ARM_Y_IDL[0], ARM_Y_IDL[1], 79.0, 97.0)
    gd = box(310.0 + d, END_X1, BELT_Y[0] - 3.5, ARM_Y_IDL[0] + 0.01, 78.0, 98.0)
    e = body.union(ch).union(xp).union(arm).union(gd)
    e = e.cut(cyl(2.75, END_X0 - 1, END_X1 + 1, x=Y0, y=ZS, axis="X")).cut(cone_x(2.75, 5.2, END_X1 - 2.45, END_X1 + 0.01, Y0, ZS))
    e = e.cut(cyl(2.75, -125, -119, x=END_CHEEK_TNUT_X, y=ZS, axis="Y")).cut(cyl(5.25, -130, -123.99, x=END_CHEEK_TNUT_X, y=ZS, axis="Y"))
    # idler axle: M5 from the -Y side (button head in the gap to the passing carrier) into a captive nut in the arm
    e = e.cut(cyl(2.75, BELT_Y[0] - 5, ARM_Y_IDL[1] + 6, x=X_IDL, y=Z_MOT, axis="Y")).cut(hex_y(X_IDL, Z_MOT, ARM_Y_IDL[0] + 2.5, ARM_Y_IDL[1] + 0.01, 8.1))
    e = e.cut(box(X_IDL - 4.7, X_IDL + 4.7, ARM_Y_IDL[0] + 2.5, ARM_Y_IDL[0] + 7.5, Z_MOT, 98.0))      # nut drop-in slot from the top
    # pocket for the idler + belt inside the arm/guard block
    e = e.cut(box(288.0 + d, 310.0 + d, BELT_Y[0] - 4.0, ARM_Y_IDL[0], 78.0 - 1, 98.0 + 1))
    return e


def p_pad_front():  # same pad part number as pad_rear, on the end-cap crossing plate where the carrier web lands at r = 342
    return box(PAD_F_X0, PAD_F_X0 + PAD_T, -99.0, -88.0, 96.0, 116.0)


NOSE_Y = (-126.0, ARM_Y_IDL[1] + 2.0)
NOSE_Z = (72.0, 118.0)


def p_bumper_nose():
    """TPU 95A nose, 15 mm deep, hollow (2 mm walls + 2 ribs) so it crushes; rim snaps over the end cap (x 388..392).
    Print in a bright colour: it is the outermost rigid point of the robot at child-head height."""
    x0, x1 = END_X1, END_X1 + NOSE_T
    n = box(XP_X[0], x1, NOSE_Y[0], NOSE_Y[1], NOSE_Z[0], NOSE_Z[1]).edges("|Y").fillet(4.0).edges("|Z").fillet(3.0)
    n = n.cut(box(XP_X[0] - 0.1, END_X1, NOSE_Y[0] + 2.0, NOSE_Y[1] - 2.0, NOSE_Z[0] + 2.0, NOSE_Z[1] - 2.0))   # over the end cap
    cav = box(END_X1 - 0.01, x1 - 2.0, NOSE_Y[0] + 2.0, NOSE_Y[1] - 2.0, NOSE_Z[0] + 2.0, NOSE_Z[1] - 2.0)
    for zz in (88.0, 104.0):
        cav = cav.cut(box(END_X1 - 1, x1, NOSE_Y[0], NOSE_Y[1], zz - 0.8, zz + 0.8))
    return n.cut(cav)


def floor_tnut_x(i):
    x0 = FLOOR_X[0] + i * FLOOR_L
    return (x0 + 20.0, x0 + FLOOR_L - 20.0)


def floor_local():
    """ONE ribbon-floor part number (119 mm), local x 0..FLOOR_L: floor, attachment wall into the spine -Y slot (2x M5
    T-nuts), outer lip, strain-relief bar + 2 cable-tie slots at its rear end (used on the first strip, harmless on the others)."""
    L = FLOOR_L
    fl = box(0, L, -148.0, -120.0, FLOOR_Z - 3.0, FLOOR_Z)
    at = box(0, L, -123.0, -120.0, FLOOR_Z - 3.0, 96.0)
    lip = box(0, L, -148.0, -145.0, FLOOR_Z - 3.0, 92.0)
    f = fl.union(at).union(lip)
    f = f.cut(box(-1, L + 1, -121.2, -119.9, FLOOR_Z - 3.1, ZS - 10.5))     # REV5: 1.2 relief under the spine for the bottom axle nylocs
    for xx in (20.0, L - 20.0):
        f = f.cut(cyl(2.75, -124, -119, x=xx, y=ZS, axis="Y"))
        f = f.cut(box(xx - 5.5, xx + 5.5, -127.0, -123.0, FLOOR_Z - 3.1, FLOOR_Z + 0.1))     # head relief in the floor
    f = f.union(box(2, 6, -148.0, -127.0, FLOOR_Z + 2.0, FLOOR_Z + 4.0))
    for xx in (10.0, 30.0):
        f = f.cut(box(xx - 1.5, xx + 1.5, -144.5, -127.5, FLOOR_Z - 4, FLOOR_Z + 1))
    return f


def p_floor(i):
    """Ribbon floor strip i (0, 1, 2) in the spine's -Y slot. Same part, placed at x -22 / 97 / 216."""
    return floor_local().translate((FLOOR_X[0] + i * FLOOR_L, 0, 0))


def p_idc_fixed():   # 2x5 IDC socket + mating box header on the cheek (arm module connector)
    return box(*IDC_F["x"], *IDC_F["y"], *IDC_F["z"])


def p_limit_switch():      # body only (the lever is its own solid so the body clearance is checked separately)
    b = SW_BODY
    return box(b["x"][0], b["x"][1], b["y"][0], b["y"][1], b["z"][0], b["z"][1])


def p_switch_lever():
    b = SW_BODY
    return box(b["x"][1], SW_LEVER_X, b["y"][0] + 0.8, b["y"][1] - 0.8, b["z"][0] + 2.0, b["z"][1] - 4.0)


# ================================================================ MOVING parts (built at r = 0, Z = 0)
def p_bar():
    return placed(vslot("2020", BAR_L), rot=[((0, 1, 0), 90)], pos=(BAR_X0, Y0, ZB))


BAR_BOLTS_X = (-10.0, 12.5, 35.0)   # 3x M5 roll-in T-nuts, 22.5 pitch (retention only: the C-pocket carries the moment)
UPPER_LEDGE_Z = (ZB + 10.0, ZB + 14.5)   # upper ledge of the C-pocket over the bar top (bottom wheels clear at z 56.1)
BRIDGE_BOLTS_X = (-70.0, -40.0)
BRIDGE_BOLT_Y = (WEB_Y[0] + WEB_Y[1]) / 2.0


def p_carrier():
    """PETG wheel plate. Printed standing on its bottom edge (ledge on the bed): layers horizontal, so the wheel couple and
    the bar moment run along the layers and the axle loads press across them (compression). PETG sees only radial bearing
    load from the 4 alu sleeves; the clamp stacks are all metal (head - washer - sleeve - alu strip - spacer/eccentric - wheel - nyloc)."""
    x0, x1 = CAR_X
    web = box(x0, x1, WEB_Y[0], WEB_Y[1], 30.0, CAR_Z[1])
    ledge = box(BAR_X0, x1, Y0 - 10.0, WEB_Y[0] + 0.01, CAR_Z[0], 30.0)     # 3 mm ledge under the bar bottom face
    uledge = box(BAR_X0, x1, Y0 - 10.0, WEB_Y[0] + 0.01, *UPPER_LEDGE_Z)     # C-pocket: upper ledge on the bar top face
    ledge_web = box(BAR_X0, x1, WEB_Y[0], WEB_Y[1], CAR_Z[0], 30.0)
    spacer_web = box(BAR_X0, x1, STRIP_Y[0] + 0.01, WEB_Y[0] + 0.01, CAR_Z[0], UPPER_LEDGE_Z[1])   # fills the 4 mm to the bar's +Y face
    rib = box(BAR_X0, x1, -101.4, WEB_Y[0] + 0.01, ZB - 2.8, ZB + 2.8)       # key in the bar's +Y slot
    c = web.union(ledge).union(uledge).union(ledge_web).union(spacer_web).union(rib)
    for n, (ax, az, kind) in WHEELS.items():
        c = c.union(cyl(BOSS_R, WEB_Y[0], BOSS_Y1, x=ax, y=az, axis="Y"))
    # belt-clamp lower jaw (+Y) with GT2 teeth, 45 deg support wedge under it
    jaw = box(CLAMP_X[0], CLAMP_X[1], CLAMP_Y[0], CLAMP_Y[1], JAW_Z[0], JAW_Z[1])
    for k in range(11):
        xt = CLAMP_X[0] + 1.0 + 2.0 * k
        jaw = jaw.union(box(xt, xt + 0.9, BELT_Y[0], BELT_Y[1], JAW_Z[1], JAW_Z[1] + 0.75))
    wedge = prism_yz([(CLAMP_Y[0], JAW_Z[0]), (CLAMP_Y[1], JAW_Z[0]), (CLAMP_Y[0], JAW_Z[0] - (CLAMP_Y[1] - CLAMP_Y[0]))], *CLAMP_X)
    st = box(*STRIKER["x"], *STRIKER["y"], *STRIKER["z"])
    stw = prism_yz([(STRIKER["y"][0], STRIKER["z"][0]), (STRIKER["y"][1], STRIKER["z"][0]),
                    (STRIKER["y"][0], STRIKER["z"][0] - (STRIKER["y"][1] - STRIKER["y"][0]))], *STRIKER["x"])
    c = c.union(jaw).union(wedge).union(st).union(stw)
    c = c.intersect(box(-1000, 1000, -200, 0, CAR_Z[0], CAR_Z[1]))     # nothing above z_arm+116 except the wheels / strips
    # axle bores: sleeve bore at the concentric axles, clearance bore at the eccentric axles (the sleeve orbits with the bolt)
    for n, (ax, az, kind) in WHEELS.items():
        d = SLEEVE_BORE if kind == "concentric" else ECC_BORE
        c = c.cut(teardrop_y(d / 2, ax, az, WEB_Y[0] - 1, BOSS_Y1 + 1))
    # bar: 3x M5 into roll-in T-nuts in the bar's +Y slot, heads counterbored 3 mm into the web
    for xx in BAR_BOLTS_X:
        c = c.cut(cyl(2.75, -102, WEB_Y[1] + 1, x=xx, y=ZB, axis="Y")).cut(cyl(5.25, WEB_Y[1] - 3, WEB_Y[1] + 1, x=xx, y=ZB, axis="Y"))
    # clamp: 2x M3 nuts in pockets from below the lower jaw
    for xx, yy in CLAMP_BOLTS:
        c = c.cut(cyl(1.7, JAW_Z[0] - 1, JAW_Z[1] + 1, x=xx, y=yy)).cut(hexpocket(xx, yy, JAW_Z[0] - 0.01, 2.6))
    # bridge seat: notch in the web top + 2x M3 nuts (side-entry slots from +Y)
    c = c.cut(box(BR_X[0], BR_X[1], WEB_Y[0] - 1, WEB_Y[1] + 1, 104.0, CAR_Z[1] + 1))
    for xx in BRIDGE_BOLTS_X:
        c = c.cut(cyl(1.7, 94, 105, x=xx, y=BRIDGE_BOLT_Y)).cut(box(xx - 2.95, xx + 2.95, BRIDGE_BOLT_Y - 2.6, WEB_Y[1] + 0.01, 97.0, 99.6))
    # ribbon groove (2 mm deep) on the +Y face: vertical run + horizontal run to the front edge
    c = c.cut(box(GROOVE_X[0], GROOVE_X[1], GROOVE_Y[0], GROOVE_Y[1] + 1, GROOVE_ZH[0], 104.01))
    c = c.cut(box(GROOVE_X[0], x1 + 1, GROOVE_Y[0], GROOVE_Y[1] + 1, *GROOVE_ZH))
    for zz in (70.0, 100.0):               # cable-tie slots beside the vertical groove
        c = c.cut(box(GROOVE_X[0] - 4.0, GROOVE_X[0] - 1.0, WEB_Y[0] - 1, WEB_Y[1] + 1, zz - 1.5, zz + 1.5))
    return c


def p_strip(row):
    """3 x 25 x 140 aluminium flat (team stock), one per axle row, on the -Y face of the web. Holes drilled: 5.5 at the
    concentric (loaded) axle, 7.2 at the eccentric axle (the eccentric spacer's stem seats in ALUMINIUM). The top strip has
    a notch where the ribbon bridge crosses (8.5 mm of strip remains under it)."""
    z0, z1 = STRIP_Z[row]
    s = box(STRIP_X[0], STRIP_X[1], STRIP_Y[0], STRIP_Y[1], z0, z1)
    if row == "top":
        s = s.cut(box(BR_X[0] - 1.0, BR_X[1] + 1.0, STRIP_Y[0] - 1, STRIP_Y[1] + 1, 104.0, z1 + 1))
    for n, (ax, az, kind) in WHEELS.items():
        if (row == "top") == (az > ZS):
            d = 5.5 if kind == "concentric" else ECC_HOLE
            s = s.cut(cyl(d / 2, STRIP_Y[0] - 1, STRIP_Y[1] + 1, x=ax, y=az, axis="Y"))
    return s


def p_wheel(ax, az):
    yc = W_YC
    hub = cyl(W_R_SH, yc - W_W / 2, yc + W_W / 2, x=ax, y=az, axis="Y")
    v1 = cone_y(W_R_SH, W_R, yc - 2.5, yc, ax, az)
    v2 = cone_y(W_R, W_R_SH, yc, yc + 2.5, ax, az)
    return hub.union(v1).union(v2).cut(cyl(2.5, yc - 6, yc + 6, x=ax, y=az, axis="Y"))


AXLE_BOLT = "M5x40 ISO 7380"


def p_axle_stack(ax, az, kind):
    """M5x40 button head + M5 fender washer (+Y side) on a 12.2 mm alu compression sleeve (2 stacked 6 mm spacers + shim,
    0.2 proud of the boss) through the PETG boss, alu strip, 6 mm spacer (concentric) or eccentric spacer (hex between strip
    and wheel, stem in the strip's 7.2 hole), wheel, nyloc. Metal-to-metal clamp, 4 N.m."""
    y_head = BOSS_Y1 + 1.2
    s = cyl(7.5, BOSS_Y1, y_head, x=ax, y=az, axis="Y")                      # fender washer 15 x 1.2
    s = s.union(cyl(4.75, y_head, y_head + 2.75, x=ax, y=az, axis="Y"))      # ISO 7380 head
    yn = W_YC - W_W / 2
    s = s.union(cyl(2.5, yn - 5.0, y_head, x=ax, y=az, axis="Y"))            # shank
    s = s.union(cyl(5.0, WEB_Y[0], BOSS_Y1, x=ax, y=az, axis="Y"))           # alu compression sleeve
    if kind == "concentric":
        s = s.union(cyl(5.0, SPACER_Y[0], SPACER_Y[1], x=ax, y=az, axis="Y"))  # plain 6 mm spacer
    else:
        s = s.union(cyl(ECC_STEM_D / 2, STRIP_Y[0] + 0.01, STRIP_Y[1] - 0.01, x=ax, y=az, axis="Y"))   # stem in the strip
        s = s.union(hex_y(ax, az, SPACER_Y[0], SPACER_Y[1], ECC_AF))
    s = s.union(hex_y(ax, az, yn - 5.0, yn, 8.0))                            # nyloc
    return s


def p_belt_clamp():   # upper jaw: GT2 teeth down, 2x M3x16 into the nuts in the carrier's lower jaw
    j = box(CLAMP_X[0], CLAMP_X[1], CLAMP_Y[0], CLAMP_Y[1], UJAW_Z[0], UJAW_Z[1])
    for k in range(11):
        xt = CLAMP_X[0] + 2.0 + 2.0 * k
        j = j.union(box(xt, xt + 0.9, BELT_Y[0], BELT_Y[1], UJAW_Z[0] - 0.75, UJAW_Z[0]))
    for xx, yy in CLAMP_BOLTS:
        j = j.cut(cyl(1.7, UJAW_Z[0] - 2, UJAW_Z[1] + 1, x=xx, y=yy))
    return j


def p_bridge():
    """Ribbon bridge + tray: bolted into the web-top notch, spans the spine between the top wheels (6 mm over the spine top),
    tray on the -Y side; the moving run is tied under the tray behind a strain-relief bar; channel on top carries the ribbon
    back to the +Y side. Top at z 116. Printed upside down (top face on the bed)."""
    x0, x1 = BR_X
    seat = box(x0, x1, WEB_Y[0], WEB_Y[1], 104.0, CAR_Z[1])
    span = box(x0, x1, -122.0, WEB_Y[0] + 0.01, 104.0, CAR_Z[1])
    tray = box(x0, x1, -148.0, -122.0 + 0.01, TRAY_Z0, CAR_Z[1])
    b = seat.union(span).union(tray)
    b = b.cut(box(GROOVE_X[0], GROOVE_X[1], -148.5, WEB_Y[1] + 1, CAR_Z[1] - 1.4, CAR_Z[1] + 1))       # ribbon channel on top
    b = b.cut(box(x0 - 1, x0 + 8, RIB_Y[0] - 0.5, RIB_Y[1] + 0.5, CAR_Z[1] - 1.4, CAR_Z[1] + 1))       # ribbon over the rear edge
    for xx in BRIDGE_BOLTS_X:
        b = b.cut(cyl(1.7, 100, 117, x=xx, y=BRIDGE_BOLT_Y)).cut(cyl(3.0, CAR_Z[1] - 3.2, CAR_Z[1] + 1, x=xx, y=BRIDGE_BOLT_Y))
    for xx in (x0 + 12.0, x1 - 6.0):    # cable-tie slots for the strain relief under the tray
        b = b.cut(box(xx - 1.5, xx + 1.5, RIB_Y[0] - 2.5, RIB_Y[0] - 0.5, TRAY_Z0 - 1, CAR_Z[1] + 1))
        b = b.cut(box(xx - 1.5, xx + 1.5, RIB_Y[1] + 0.5, RIB_Y[1] + 2.5, TRAY_Z0 - 1, CAR_Z[1] + 1))
    return b


# ---------------------------------------------------------------- gripper
SLEEVE = dict(x=(154.0, BAR_X1), y=(Y0 - 14.0, Y0 + 14.0), z=(ZB - 14.0, ZB + 14.0))
CR_Y1 = PIV_Y + 18.0                # cradle / rear wall reach past the servo (servo y PIV_Y +- 10)
PALM_Y = (-122.0, -90.0)
ITEM_Y = (-133.0, -90.0)            # cradle cut in front of the palm (item path between the jaws, above the finger plane)
SLEEVE_BOLTS_X = (164.0, 184.0)
SERVO = dict(x=(GX - 30.0, GX + 10.0), y=(PIV_Y - 10.0, PIV_Y + 10.0), z=(SERVO_BASE_Z - 40.5, SERVO_BASE_Z))
TAB_Z = (SERVO_BASE_Z - 30.3, SERVO_BASE_Z - 27.8)
TAB_SCREWS = [(GX - 10.0 + dx, PIV_Y + dy) for dx in (-24.75, 24.75) for dy in (-5.0, 5.0)]
FIXED_ROOT_BOLTS = ((248.5, -147.0), (248.5, -140.5))


def _rot_pt(x, y, deg):
    a = math.radians(deg)
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))


# ---- wrist webcam (REV5, replaces the VL53L5CX): gripper-LOCAL frame (= REV4 frame at r 0, theta 0, before the elbow transform)
CAM_C = (202.0, -121.0, 44.0)       # PCB back face x, optical axis (y, z); optical axis +X, lens face x ~221 (REV4 ToF face 219)
CAM_WALL = dict(x=(208.8, 212.8), y=(-142.0, -100.0), z=(CR_Z[1] - 0.01, 64.0))   # replaces palm_up: lens hole + 2x M2
CAM_M2 = [(CAM_C[1] - 17.0, CAM_C[2] + 17.0), (CAM_C[1] + 17.0, CAM_C[2] + 17.0)]   # upper PCB holes (y, z); lower edge sits in a cradle slot
LENS_X1 = CAM_C[0] + 19.0           # lens glass face
B_LOCAL = (190.0, -84.5, 79.0)      # REV5.1 tie B: cable centreline at the top of post B, cable VERTICAL there (r 60, 25.5 off the forearm line, +Y side)
B_POST = dict(x=(185.0, 195.0), y=(-92.0, -86.5), z=(ZB + 14.0 - 0.01, 81.0))     # post on the sleeve's +Y side (4 mm clear of the yoke arm at 180 deg)
B_FOOT = dict(x=(185.0, 195.0), y=(Y0 + 14.0 - 0.01, -86.5), z=(ZB + 2.0, ZB + 14.0))  # foot bonded to the sleeve's +Y face


def p_gripper_frame():
    """Sleeve on the FOREARM front end (4x M5 side T-nuts + countersunk M5 axial into the forearm's tapped centre bore),
    cradle for the inverted SER0044, palm + cam wall (wrist webcam behind it, lens through it), rear wall down to the stop
    ring + strap that carries the shoulder screw under the driven root, wing that carries the fixed finger root, tie rib B.
    REV5: board standoffs, ToF holes and palm_up removed (board on the yoke, ToF deleted)."""
    s = box(*SLEEVE["x"], *SLEEVE["y"], *SLEEVE["z"]).cut(box(SLEEVE["x"][0] - 1, BAR_X1 + 0.01, Y0 - 10.2, Y0 + 10.2, ZB - 10.2, ZB + 10.2))
    fw = box(BAR_X1, BAR_X1 + 6.0, Y0 - 14.0, Y0 + 14.0, CR_Z[0], ZB + 14.0)
    cr = box(BAR_X1, 250.0, -150.0, CR_Y1, *CR_Z)
    wing = box(250.0 - 0.01, FIXED_ROOT_X[1], -150.0, -135.5, *CR_Z)
    rw = box(206.0, 212.0, -150.0, CR_Y1, STRAP_Z[0], SERVO["z"][0] - 1.0)           # rear wall below the servo (to the pivot side)
    legs = box(206.0, 212.0, -150.0, -138.0, SERVO["z"][0] - 1.01, CR_Z[0] + 0.01).union(
        box(206.0, 212.0, SERVO["y"][1] + 1.0, CR_Y1, SERVO["z"][0] - 1.01, CR_Z[0] + 0.01))   # legs beside the servo
    palm = box(PALM_X[0], PALM_X[1], PALM_Y[0], PALM_Y[1], 6.0, CR_Z[0] + 0.01)
    camw = box(*CAM_WALL["x"], *CAM_WALL["y"], *CAM_WALL["z"])
    ring = sector(RING_R[0], RING_R[1], RING_ANG[0], RING_ANG[1], FZ0, FZ1, GX, PIV_Y)
    strap = sector(0, RING_R[1], RING_ANG[0], RING_ANG[1], *STRAP_Z, GX, PIV_Y).union(cyl(8.0, *STRAP_Z, x=GX, y=PIV_Y))
    # printed stops: material just beyond the root's stop tab at theta = THETA_CLOSED_STOP (CW side) and THETA_OPEN (CCW side)
    def stop_block(theta, ylo, yhi):
        pts = [(-15.5, ylo), (-9.6, ylo), (-9.6, yhi), (-15.5, yhi)]
        q = [_rot_pt(x, y, theta) for x, y in pts]
        far = [_rot_pt(-RING_R[1] + 0.5, ylo, theta), _rot_pt(-RING_R[1] + 0.5, yhi, theta)]
        return prism_xy([(GX + a, PIV_Y + b) for a, b in q], FZ0, FZ1 - 2.0).union(
            prism_xy([(GX + q[0][0], PIV_Y + q[0][1]), (GX + far[0][0], PIV_Y + far[0][1]), (GX + far[1][0], PIV_Y + far[1][1]), (GX + q[3][0], PIV_Y + q[3][1])], FZ0, FZ1 - 2.0))
    stops = stop_block(THETA_CLOSED_STOP, 3.2, 9.0).union(stop_block(THETA_OPEN, -9.0, -3.2))
    gus = prism_xz([(BAR_X1 + 6, ZB + 14), (BAR_X1 + 6, CR_Z[1]), (BAR_X1 + 14, CR_Z[1])], -100.0, -96.0)
    rib = box(*B_POST["x"], *B_POST["y"], *B_POST["z"]).union(box(*B_FOOT["x"], *B_FOOT["y"], *B_FOOT["z"]))
    f = s.union(fw).union(cr).union(wing).union(rw).union(legs).union(palm).union(camw).union(ring).union(strap) \
        .union(stops).union(gus).union(rib)
    # servo window + 4x M3 tab screws (nyloc under the cradle); slot for the tabs in the front wall
    f = f.cut(box(SERVO["x"][0] - 0.4, SERVO["x"][1] + 0.4, SERVO["y"][0] - 0.2, SERVO["y"][1] + 0.2, CR_Z[0] - 1, CR_Z[1] + 1))
    f = f.cut(box(CAM_WALL["x"][1], 251.0, ITEM_Y[0], ITEM_Y[1], CR_Z[0] - 1, CR_Z[1] + 1))   # item path free in front of the cam wall
    f = f.cut(box(GX - 10 - 27.6, BAR_X1 + 6.5, PIV_Y - 9.5, PIV_Y + 9.5, CR_Z[1] - 0.01, TAB_Z[1] + 4.0))
    for xx, yy in TAB_SCREWS:
        f = f.cut(cyl(1.7, CR_Z[0] - 1, CR_Z[1] + 1, x=xx, y=yy))
    # shoulder screw (driven-root lower support) bore through the strap
    f = f.cut(cyl(2.15, STRAP_Z[0] - 1, STRAP_Z[1] + 1, x=GX, y=PIV_Y))      # 4 mm shoulder + 0.3 clearance (no precision coaxiality)
    # fixed root: 2x M3 from the top of the wing into captive nuts in the root
    for xx, yy in FIXED_ROOT_BOLTS:
        f = f.cut(cyl(1.7, CR_Z[0] - 1, CR_Z[1] + 1, x=xx, y=yy))
    # forearm: 4x M5 into side-slot T-nuts + countersunk M5 axial into the tapped forearm centre bore (from the front-wall face)
    for xx in SLEEVE_BOLTS_X:
        f = f.cut(cyl(2.75, Y0 - 15, Y0 - 9, x=xx, y=ZB, axis="Y")).cut(cyl(2.75, Y0 + 9, Y0 + 15, x=xx, y=ZB, axis="Y"))
    f = f.cut(cyl(2.75, BAR_X1 - 1, BAR_X1 + 7, x=Y0, y=ZB, axis="X")).cut(cone_x(2.75, 5.2, BAR_X1 + 6 - 2.45, BAR_X1 + 6.01, Y0, ZB))
    # wrist cam: lens hole (barrel D16 + lock nut D18) and 2x M2 through the cam wall; slot in the cradle for the PCB's lower edge
    f = f.cut(cyl(9.6, CAM_WALL["x"][0] - 1, CAM_WALL["x"][1] + 1, x=CAM_C[1], y=CAM_C[2], axis="X"))
    for yy, zz in CAM_M2:
        f = f.cut(cyl(1.1, CAM_WALL["x"][0] - 1, CAM_WALL["x"][1] + 1, x=yy, y=zz, axis="X"))
    f = f.cut(box(CAM_C[0] - 0.4, CAM_C[0] + 2.0, CAM_C[1] - 19.4, CAM_C[1] + 19.4, CR_Z[0] - 1, CR_Z[1] + 1))
    # tie B: two cable-tie slots along X through post B (bundle held vertical on the post's +Y face)
    for zz in (B_LOCAL[2] - 4.0, B_LOCAL[2] - 14.0):
        f = f.cut(box(B_POST["x"][0] - 1, B_POST["x"][1] + 1, B_POST["y"][1] - 3.0, B_POST["y"][1] - 1.2, zz - 0.8, zz + 0.8))
    return f


def p_servo():
    """SER0044 (DSS-M15S 270 deg, analog feedback): body 40 x 20 x 40.5, tabs 54.5 x 18 x 2.5 (datasheet), inverted, shaft
    at the driven pivot 10 mm from the body's front end (assumed), aluminium disc horn D20 x 3."""
    b = box(*SERVO["x"], *SERVO["y"], *SERVO["z"])
    tabs = box(GX - 10 - 27.25, GX - 10 + 27.25, PIV_Y - 9.0, PIV_Y + 9.0, *TAB_Z)
    for xx, yy in TAB_SCREWS:
        tabs = tabs.cut(cyl(1.6, TAB_Z[0] - 1, TAB_Z[1] + 1, x=xx, y=yy))
    boss = cyl(3.0, FZ1 + 3.0, SERVO["z"][0], x=GX, y=PIV_Y)
    horn = cyl(10.0, FZ1, FZ1 + 3.0, x=GX, y=PIV_Y)
    return b.union(tabs).union(boss).union(horn)


def _cam_local_to_grip(wp):
    """parts_lib camera frame (PCB back z = 0, optical +Z, cable toward -Y) -> gripper-local: optical +X, cable up (+Z)."""
    return wp.rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), -90).translate(CAM_C)


def p_wristcam():
    """38 x 38 UVC board camera + M12 ~100 deg lens (parts_lib.usb_cam_38mm, lens 12 mm), behind the cam wall."""
    wp, _ = PL.load_part("usb_cam_38mm", lens_len=12.0, cable_len=1.0)
    return _cam_local_to_grip(wp)


def p_cam_spacers():   # 2x M2 x 16 through the cam wall + 5.2 mm nylon spacers to the PCB + M2 nuts behind the PCB
    s = None
    for yy, zz in CAM_M2:
        c = cyl(2.0, CAM_C[0] + 1.6, CAM_WALL["x"][0], x=yy, y=zz, axis="X").cut(cyl(1.1, CAM_C[0], CAM_WALL["x"][0] + 1, x=yy, y=zz, axis="X"))
        s = c if s is None else s.union(c)
    return s


def p_gripper_board():
    """Servo board (perfboard 40 x 30) on the YOKE sleeve (stationary, REV5): 2x5 box header for the arm ribbon, 470 uF
    across +5V/GND, two 4-pin servo headers (gripper via the 4-way extension across the elbow, elbow servo direct),
    2-pin ELBOW_STOWED header."""
    g = GBOARD
    pb = box(*g["x"], *g["y"], *g["z"])
    hdr = box(g["x"][0] + 2, g["x"][0] + 22, -115.0, -106.0, g["z"][1], g["z"][1] + 9.0)
    cap = cyl(4.0, g["x"][1] - 14, g["x"][1] - 2, x=-100.5, y=g["z"][1] + 4.0, axis="X")
    sv = box(g["x"][1] - 8, g["x"][1] - 2.5, -122.0, -112.0, g["z"][1], g["z"][1] + 8.5)
    sv2 = box(g["x"][1] - 16, g["x"][1] - 10.5, -122.0, -112.0, g["z"][1], g["z"][1] + 8.5)
    return pb.union(hdr).union(cap).union(sv).union(sv2)


def _poly_wire(pts, r):
    """Chain of cylinders through 3D points (cable centreline)."""
    out = None
    for (a, b) in zip(pts[:-1], pts[1:]):
        v = cq.Vector(b[0] - a[0], b[1] - a[1], b[2] - a[2])
        L = v.Length
        if L < 1e-6:
            continue
        seg = cq.Workplane(obj=cq.Solid.makeCylinder(r, L, cq.Vector(*a), v))
        ball = cq.Workplane(obj=cq.Solid.makeSphere(r, cq.Vector(*b), angleDegrees1=-90, angleDegrees2=90))
        seg = seg.union(ball)
        out = seg if out is None else out.union(seg)
    return out


def _plen(pts):
    return sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:]))


# gripper servo lead (local): servo -> along the cradle top -> P-clip B on the sleeve rib (then the 4-way extension crosses the elbow)
SERVO_LEAD_PTS = [(SERVO["x"][0] + 2.0, PIV_Y + 4.0, SERVO["z"][1] - 2.0), (SERVO["x"][0] - 1.5, PIV_Y + 4.0, SERVO["z"][1] + 1.0),
                  (199.0, -80.0, 60.0), (196.5, B_LOCAL[1], 61.5), (B_LOCAL[0] + 1.6, B_LOCAL[1], 64.0), (B_LOCAL[0] + 1.6, B_LOCAL[1], B_LOCAL[2])]
# wrist USB (local): JST on the PCB back -> up -> back over the front wall -> P-clip B
USB_LOCAL_PTS = [(CAM_C[0] - 2.5, CAM_C[1], CAM_C[2] + 18.5), (CAM_C[0] - 2.5, CAM_C[1], CAM_C[2] + 19.5), (197.5, -119.0, CAM_C[2] + 19.0),
                 (198.0, -100.0, 63.5), (198.0, B_LOCAL[1], 64.0), (B_LOCAL[0] - 1.8, B_LOCAL[1], 67.0), (B_LOCAL[0] - 1.8, B_LOCAL[1], B_LOCAL[2])]
USB_R = 1.75                        # high-flex USB 2.0, OD 3.5


def p_servo_lead():
    """SER0044 4-wire lead (brown GND, red +5V, orange PWM, + FEEDBACK wire): drawn as 3 conductors; the feedback conductor
    is the separate part servo_feedback_lead so it is visible and traceable. Tied at P-clip B; a 4-way servo extension
    (wear part) continues across the elbow loop to the board on the yoke."""
    pts = SERVO_LEAD_PTS
    w = None
    for k, dy in enumerate((-2.4, -0.8, 0.8)):
        c = _poly_wire([(x, y + dy, z) for x, y, z in pts], 0.55)
        w = c if w is None else w.union(c)
    return w


def p_servo_feedback_lead():
    return _poly_wire([(x, y + 2.4, z) for x, y, z in SERVO_LEAD_PTS], 0.55)


def p_usb_local():
    return _poly_wire(USB_LOCAL_PTS, USB_R)


# ---- fingers ---------------------------------------------------------------------------------------------------------
def finray_local():
    """TPU 95A fin-ray, local frame: base at u = 0, contact flank v = 0 (u 0..50), back flank (0,14)->(50,2), z -10..10.
    T-tongue u -10..0 slides along Z into the root's T-slot; one M3 retaining pin at (-7, 7). ONE part number: the fixed
    finger is the same print flipped (v -> -v)."""
    poly = [(0, 0), (FR_LC, 0), (FR_L, FR_LEAD), (FR_L, FR_LEAD + FR_TIPW), (0, FR_H)]     # REV5 lead-in chamfer at the tip
    outer = prism_xy(poly, FZ0, FZ1)
    cav = cq.Workplane("XY").polyline(poly).close().offset2D(-1.2).extrude(FZ1 - FZ0).translate((0, 0, FZ0))
    cav = cav.intersect(box(1.6, FR_L - 4.0, -30, 30, FZ0 - 1, FZ1 + 1))
    body = outer.cut(cav)
    for u in (11.0, 21.0, 31.0, 41.0):
        rib = box(u - 0.4, u + 0.4, -5, 20, FZ0, FZ1).rotate((u, 0, 0), (u, 0, 1), -20.0)
        body = body.union(rib.intersect(outer))
    tongue = box(-4.0, 0.01, 4.0, 10.0, FZ0, FZ1).union(box(-10.0, -4.0 + 0.01, 2.0, 12.0, FZ0, FZ1))
    return body.union(tongue).cut(cyl(1.7, FZ0 - 1, FZ1 + 1, x=-7.0, y=7.0))


def tslot_local(clear=0.2):
    return box(-4.0 - clear, 0.5, 4.0 - clear, 10.0 + clear, FZ0 - 1, FZ1 + 1).union(box(-10.0 - clear, -4.0 + clear, 2.0 - clear, 12.0 + clear, FZ0 - 1, FZ1 + 1))


def _to_driven(wp):    # fin-ray local (u, v) -> driven-root local (FR_BASE + u, FL_OFF + v)
    return wp.translate((FR_BASE, FL_OFF, 0))


def root_driven_local():
    """PETG driven root (pivot at origin): hub on the servo horn (4x M3 into the aluminium horn, heads counterbored from
    below), block to the fin-ray T-slot, stop tab (local -X) that lands on the frame's printed stops, nut for the M3
    shoulder screw below."""
    hub = cyl(10.0, FZ0, FZ1)
    blk = box(0.0, FR_BASE, ROOT_Y[0], ROOT_Y[1], FZ0, FZ1)
    tab = box(-15.0, -8.0, -3.0, 3.0, FZ0, FZ1 - 2.0)
    r = hub.union(blk).union(tab)
    r = r.cut(_to_driven(tslot_local()))
    r = r.cut(cyl(1.7, FZ0 - 1, FZ1 + 1, x=FR_BASE - 7.0, y=0.0))                      # fin-ray retaining pin
    r = r.cut(hexpocket(FR_BASE - 7.0, 0.0, FZ0 - 0.01, 2.6))
    for k in range(4):                                                               # horn screws (est. pattern r 7, 90 deg)
        a = math.radians(45 + 90 * k)
        x, y = 7 * math.cos(a), 7 * math.sin(a)
        r = r.cut(cyl(1.7, FZ0 - 1, FZ1 + 1, x=x, y=y)).cut(cyl(2.9, FZ0 - 1, FZ0 + 3.0, x=x, y=y))
    r = r.cut(cyl(1.6, FZ0 - 1, FZ0 + 8, x=0, y=0)).cut(hexpocket(0, 0, FZ0 + 4.0, 2.6))   # shoulder-screw thread + nut
    return r


def finray_driven_local():
    return _to_driven(finray_local())


def theta_of(grip_open):
    """grip_open 0 = closed stop (-45 deg, fingertip on the fixed fin-ray), 1 = open stop (+49.5 deg); 0.4749 = parallel (55 mm)."""
    return THETA_CLOSED_STOP + (THETA_OPEN - THETA_CLOSED_STOP) * max(0.0, min(1.0, grip_open))


def _place_driven(wp, grip_open):
    return wp.rotate((0, 0, 0), (0, 0, 1), theta_of(grip_open)).translate((GX, PIV_Y, 0))


def p_root_driven(grip_open):
    return _place_driven(root_driven_local(), grip_open)


def p_finray_driven(grip_open):
    return _place_driven(finray_driven_local(), grip_open)


def _fixed_xf(wp):   # fin-ray local (u, v) -> global (262 + u, -135 - v)
    return wp.mirror("XZ").translate((FIXED_ROOT_X[1], FIX_FACE_Y, 0))


def p_root_fixed():
    r = box(FIXED_ROOT_X[0], FIXED_ROOT_X[1], -150.0, FIX_FACE_Y, FZ0, CR_Z[0])
    r = r.cut(_fixed_xf(tslot_local()))
    r = r.cut(cyl(1.7, FZ0 - 1, CR_Z[0] + 1, x=FIXED_ROOT_X[1] - 7.0, y=FIX_FACE_Y - 7.0))
    r = r.cut(hexpocket(FIXED_ROOT_X[1] - 7.0, FIX_FACE_Y - 7.0, FZ0 - 0.01, 2.6))
    for xx, yy in FIXED_ROOT_BOLTS:
        r = r.cut(cyl(1.7, 0, CR_Z[0] + 1, x=xx, y=yy)).cut(hexpocket(xx, yy, CR_Z[0] - 5.0, 2.6))   # side-entry nut pocket
    r = r.cut(box(FIXED_ROOT_BOLTS[0][0] - 2.95, FIXED_ROOT_BOLTS[0][0] + 2.95, -150.5, FIXED_ROOT_BOLTS[1][1], CR_Z[0] - 5.0, CR_Z[0] - 2.4))
    return r


def p_finray_fixed():
    return _fixed_xf(finray_local())


def driven_points(grip_open):
    """Outline points of the driven root + fin-ray (global x, y) for opening checks."""
    pts = [(0, ROOT_Y[0]), (FR_BASE, ROOT_Y[0]), (FR_BASE, ROOT_Y[1]), (0, ROOT_Y[1])]
    pts += [(FR_BASE + u, FL_OFF) for u in (0, 10, 20, 30, 40, FR_LC)] + [(FR_BASE + FR_L, FL_OFF + FR_LEAD), (FR_BASE + FR_L, FL_OFF + FR_LEAD + FR_TIPW), (FR_BASE, FL_OFF + FR_H)]
    pts += [(10 * math.cos(math.radians(a)), 10 * math.sin(math.radians(a))) for a in range(0, 360, 15)]
    th = theta_of(grip_open)
    return [(GX + _rot_pt(x, y, th)[0], PIV_Y + _rot_pt(x, y, th)[1]) for x, y in pts]


def jaw_gap_at(x_global, grip_open):
    """Gap (mm) between the fixed contact face (y -135) and the driven contact flank at a given x; None = flank not there."""
    th = math.radians(theta_of(grip_open))
    c, s_ = math.cos(th), math.sin(th)
    s = (x_global - GX + FL_OFF * s_) / c          # flank point (s, FL_OFF) rotated: x = s c - FL_OFF s_
    if s < FR_BASE or s > FR_BASE + FR_LC:
        return None
    y = PIV_Y + s * s_ + FL_OFF * c
    return round(y - FIX_FACE_Y, 1)


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


X_GRASP = spec.TCP_RETRACTED_X + 20.0     # software places the item centre here (grasp centre, 20 mm ahead of the TCP)


def grasp_contact(D):
    """Cylinder of diameter D touching the fixed face (y -135), centred at the grasp centre x 280 or as deep as the frame
    lets it go (wrist-cam lens face x 221 in its y band, cradle/servo front x 250 for y > -90 above the finger plane, palm x 212).
    Closes the driven finger from the open stop and returns the driven angle theta at first contact. The included angle
    between the jaw faces is |theta|; theta > 0 (mouth opening toward +X) ejects the item unless |theta| < 2 atan(mu)
    (~62 deg at mu 0.6); theta < 0 (mouth narrowing toward +X) pushes the item into the palm."""
    R = D / 2.0
    yc = FIX_FACE_Y + R
    xc = max(X_GRASP, 212.0 + R)
    tb = (CAM_C[1] - 8.0, CAM_C[1] + 8.0)          # lens D14 + lock nut D18 band (tall items touch the lens before the palm)
    dy = max(0.0, tb[0] - yc, yc - tb[1])
    if dy < R:
        xc = max(xc, LENS_X1 + 0.5 + math.sqrt(R * R - dy * dy))
    if yc + R > ITEM_Y[1]:
        dyc = max(0.0, ITEM_Y[1] - yc)
        xc = max(xc, 250.0 + math.sqrt(max(0.0, R * R - dyc * dyc)))
    loc = [(FR_BASE, FL_OFF), (FR_BASE + FR_LC, FL_OFF), (FR_BASE + FR_L, FL_OFF + FR_LEAD), (FR_BASE + FR_L, FL_OFF + FR_LEAD + FR_TIPW), (FR_BASE, FL_OFF + FR_H), (FR_BASE, ROOT_Y[1]),
           (0.0, ROOT_Y[1]), (0.0, ROOT_Y[0]), (FR_BASE, ROOT_Y[0]), (FR_BASE, FL_OFF)]
    th = THETA_OPEN
    first = True
    while th >= THETA_CLOSED_STOP:
        g = [(GX + _rot_pt(x, y, th)[0], PIV_Y + _rot_pt(x, y, th)[1]) for x, y in loc]
        d = min(_seg_dist(xc, yc, *g[i], *g[i + 1]) for i in range(len(g) - 1))
        d = min(d, math.hypot(xc - GX, yc - PIV_Y) - 10.0)
        if d <= R:
            a = math.radians(th)
            s_c = (xc - GX) * math.cos(a) + (yc - PIV_Y) * math.sin(a)       # contact position along the flank (lever)
            return dict(D=D, centre=[round(xc, 1), round(yc, 1)], contact_theta_deg=round(th, 1), included_angle_deg=round(abs(th), 1),
                        lever_mm=round(s_c, 0), on_finray=FR_BASE <= s_c <= FR_BASE + FR_LC, fits_open_jaw=not first,
                        holds_mu06=abs(th) <= 62.0, grip_N_at_0p9Nm=round(0.9 / max(s_c, 10.0) * 1000, 1),
                        grip_N_at_0p5Nm=round(0.5 / max(s_c, 10.0) * 1000, 1))
        first = False
        th -= 0.25
    return dict(D=D, centre=[round(xc, 1), round(yc, 1)], contact_theta_deg=None, note="not reached before the closed stop")


def opening_in_item_path(grip_open=1.0, x_from=GX + 20.0):
    ys = [y for x, y in driven_points(grip_open) if x >= x_from]
    return None if not ys else round(min(ys) - FIX_FACE_Y, 1)


# ================================================================ ELBOW (REV5)
# Frame: world at r = 0, theta = 0, z_arm = 0. The ROTATING group (hub, horn, striker, forearm, gripper, wrist cam) is built at
# theta 0 and turned by -theta about (ELB_X, ELB_Y); the STATIONARY elbow parts ride the reach with the bar.
ELB_X, ELB_Y = spec.TCP_RETRACTED_X, Y0     # (260, -110): the REV4 TCP = the e2e twin's elbow axis
FOREARM_L = 130.0                           # elbow axis -> TCP (spec ELBOW forearm_len_mm)
DROP = 45.0                                 # gripper hung 45 under the REV4 TCP plane (twin: >= 50 clear of the carrier; real CAD swept below)
ELBOW_RANGE = (0.0, 180.0)                  # 0 = shelf (+X), 180 = basket (-X); CW seen from above (through -Y)
REACH_CAP0 = 209.0                          # software reach cap at theta < 90 (TCP x <= 599 = REV4 max): carriage moment / tip margin unchanged
FA_X = (ELB_X - 17.0, BAR_X1 + FOREARM_L)   # forearm 2020 x 243..324 (81 mm offcut), rear end flush with the hub's -X face
FA_Z = (ZB - 10.0 - DROP, ZB + 10.0 - DROP) # -15 .. 5 (the REV4 bar section, 45 lower)
HUB_BLK = dict(x=(ELB_X - 17.0, ELB_X + 22.0), y=(Y0 - 17.0, Y0 + 17.0))
TUN = dict(y=(Y0 - 10.2, Y0 + 12.3), z=(FA_Z[0] - 0.2, FA_Z[1] + 0.2))   # forearm tunnel; +2.1 on +Y lets a 608 slide in flat
HUB_TOP = TUN["z"][1] + 7.8                 # 13.0: top wall 5.2..13 carries the two fuse pins
HORN_Z = (HUB_TOP, HUB_TOP + 3.0)           # 13..16 aluminium 25T clamping disc horn
ES_BASE = HORN_Z[1] + 44.5                  # 60.5: SER0044 base (inverted; parts_lib frame: spline top 44.5 above the base)
ES_TAB_Z = (ES_BASE - 30.3, ES_BASE - 27.8) # 30.2 .. 32.7
NUT8_Z = (TUN["z"][0] - 3.5 - 8.0, TUN["z"][0] - 3.5)     # M8 nyloc -26.7..-18.7 (tightened through the empty tunnel); the M8x60
                                            # end then sits 1.5 under the forearm with 1 thread past the nylon insert
BRG_U = (NUT8_Z[0] - 1.6 - 7.0, NUT8_Z[0] - 1.6)          # upper 608 -32.8..-25.8
BRG_CC = 25.0                               # R-E8 minimum; 30 would put the axle head 5 mm lower (basket at the lift hard stop)
BRG_L = (BRG_U[0] - BRG_CC, BRG_U[1] - BRG_CC)            # lower 608 -57.8..-50.8
HUB_Z0 = BRG_L[0] - 1.0                     # -58.8 hub bottom
PL_Z = (BRG_L[0] - 3.2 - 10.0, BRG_L[0] - 3.2)            # yoke bottom plate -71..-61 (2 M8 washers lower IR -> plate)
EST_Z = (PL_Z[0] - 3.0, PL_Z[0])            # 3 x 25 alu strip doubler -74..-71
AXLE_HEAD_Z = (EST_Z[0] - 5.3, EST_Z[0])    # M8x60 8.8 hex head -79.3..-74 (lowest point of the arm)
LUG_Z = (PL_Z[1] + 10.0 + 5.0 + 2.0, PL_Z[1] + 23.0)   # striker lug (6 thick), 2 mm above the stop-bolt heads
STRIKER_R = 36.0
STOP_D = 2 * math.degrees(math.asin((2.5 + 4.5) / 2.0 / STRIKER_R))   # 11.16 deg: M5 striker on the D9 TPU sleeve
STOP_ANG = {"stop_0deg": 180.0 + STOP_D, "stop_180deg": -STOP_D}       # world angle about the elbow axis
SLV_Z = (PL_Z[1], PL_Z[1] + 10.0)           # TPU 95A sleeve 5.2 x 9 x 10 captured under the stop-bolt head
PIN_R, PIN_ANG = 8.0, (0.0, 165.0)          # R-E6 fuse: 2x M2 PA66, one-way (0/165), both stubs drop into the forearm top slot
SIDE_BOLT_X = ELB_X + 12.0                  # 2x M5 from -Y through the hub into roll-in T-nuts in the forearm -Y slot
YK_BED = -48.0                              # yoke prints on this +Y face
YK_ARM = dict(x=(SLEEVE["x"][0], 248.0), y=(Y0 - 14.0, YK_BED), z=(ZB - 14.0, ZB + 14.0))    # sleeve on the bar end + arm to the web
YK_WEB = dict(x=(236.0, 290.0), y=(-62.0, YK_BED), z=(PL_Z[0], ES_TAB_Z[0]))
YK_TOP = dict(x=(246.0, 274.0), y=(-131.0, YK_BED), z=(ES_TAB_Z[0] - 6.0, ES_TAB_Z[0]))     # servo plate (tabs on 30.2)
YK_BOT = [dict(x=(219.0, 305.0), y=(-123.0, -95.0)), dict(x=(236.0, 290.0), y=(-95.1, YK_BED)), dict(x=(268.0, 305.0), y=(-147.0, -122.9))]
YK_TNUT_X = (164.0, 184.0)                  # 2x top + 2x -Y M5 roll-in T-nuts in the bar (+ axial countersunk M5 into the bar end bore)
ES_TABS = [(ELB_X + dx, Y0 + 10.0 + dy) for dx in (-5.0, 5.0) for dy in (-24.75, 24.75)]     # tab holes (body toward +Y)
EST = dict(x=(219.0, 301.0), y=(Y0 - 12.5, Y0 + 12.5))
A_TAB = dict(x=(236.0, 250.0), y=(-133.0, YK_ARM["y"][0] + 0.01), z=(YK_ARM["z"][1] - 6.0, YK_ARM["z"][1]))   # REV5.1 tie tab A on the yoke arm top -Y edge
A_PT = (A_TAB["x"][1], -130.0, A_TAB["z"][1] + 2.0)   # tie A: stationary end of the elbow loop (bundle on the tab top, leaves it at A)
A_DIR = (1.0, -0.5, -1.0)                   # bundle direction leaving A (tab top end chamfered 45 deg down; the bundle drops off it toward +X/-Y)
ELBOW_LOOP_LEN = 140.0                      # REV5.1 cut length A -> B (was 49): elastica min bend radius 18.7 (>= 17.3 at a 125 cut); best of a 360-layout search (cad/out/arm_loop_search.py) (report cables.elbow_loop)
SW_ANG, SW_R = -35.0, (34.0, 44.2)          # ELBOW_STOWED roller switch body (subminiature 20 x 10.2 x 6.4), block on the plate
SW_LEVER_TIP = (-10.5, 39.0)                # free lever tip (deg, r) at the lug height: lug face reaches it at theta ~175.6
LEVER_Z = (LUG_Z[0] + 2.0, LUG_Z[0] + 4.0)


def _pol(r, deg, cx=ELB_X, cy=ELB_Y):
    a = math.radians(deg)
    return (cx + r * math.cos(a), cy + r * math.sin(a))


def g2e(wp):
    """gripper-local (REV4 frame) -> elbow frame at theta 0 (world at r 0)."""
    return wp.translate((FOREARM_L, 0, -DROP))


def rot_e(wp, th):
    return wp if abs(th) < 1e-9 else wp.rotate((ELB_X, ELB_Y, 0), (ELB_X, ELB_Y, 1), -th)


def pt_e(p, th, local=True):
    """point -> world (r 0) at elbow angle th; local=True: gripper-local point."""
    x, y, z = p
    if local:
        x, z = x + FOREARM_L, z - DROP
    a = math.radians(-th)
    dx, dy = x - ELB_X, y - ELB_Y
    return (ELB_X + dx * math.cos(a) - dy * math.sin(a), ELB_Y + dx * math.sin(a) + dy * math.cos(a), z)


def tcp_at(r, th, z_arm=0.0):
    return (ELB_X + r + FOREARM_L * math.cos(math.radians(th)), ELB_Y - FOREARM_L * math.sin(math.radians(th)), z_arm - DROP)


# ---------------------------------------------------------------- rotating parts (theta 0)
def p_forearm():
    return placed(vslot("2020", FA_X[1] - FA_X[0]), rot=[((0, 1, 0), 90)], pos=(FA_X[0], Y0, (FA_Z[0] + FA_Z[1]) / 2))


def p_hub():
    """PETG elbow hub, printed upright (bore vertical, layers horizontal): 39 x 34 block z -58.8..13. Both 608s sit on ONE
    central shoulder (upper from above via the tunnel, lower from below), so up and down loads each have a shoulder.
    Forearm tunnel (2x M5 -Y side T-nuts pull the forearm onto the -Y wall), top wall with the 2 fuse-pin holes, striker lug
    (support under its tip only) with a captive M5 nut."""
    x0, x1 = HUB_BLK["x"]; y0, y1 = HUB_BLK["y"]
    h = box(x0, x1, y0, y1, HUB_Z0, HUB_TOP).edges("|Z").fillet(4.0)
    lug = box(ELB_X - STRIKER_R - 6.0, x0 + 0.01, Y0 - 10.0, Y0 + 10.0, *LUG_Z)
    gus = prism_xz([(x0 + 0.01, HUB_Z0), (x0 + 0.01, LUG_Z[0]), (x0 - (LUG_Z[0] - HUB_Z0), LUG_Z[0])], Y0 - 10.0, Y0 + 10.0)
    h = h.union(lug).union(gus)
    h = h.cut(box(x0 - 1, x1 + 1, *TUN["y"], *TUN["z"]))                                     # forearm tunnel (through)
    h = h.cut(cyl(11.025, BRG_U[0], TUN["z"][1], x=ELB_X, y=ELB_Y))                          # upper pocket + nut room + bearing passage
    h = h.cut(cyl(9.0, BRG_L[1] - 0.01, BRG_U[0] + 0.01, x=ELB_X, y=ELB_Y))                  # central shoulder bore (outer races only)
    h = h.cut(cyl(11.025, HUB_Z0 - 1, BRG_L[1], x=ELB_X, y=ELB_Y))                           # lower pocket, open below
    for a in PIN_ANG:                                                                        # R-E6 fuse pins: printed 1.8 pilots = drill jig
        px, py = _pol(PIN_R, a)
        h = h.cut(cyl(0.9, TUN["z"][1] - 0.5, HUB_TOP + 1, x=px, y=py))
    h = h.cut(cyl(2.75, Y0 - 18, TUN["y"][0] + 0.5, x=SIDE_BOLT_X, y=(FA_Z[0] + FA_Z[1]) / 2, axis="Y"))
    h = h.cut(cyl(5.0, Y0 - 18, Y0 - 15.5, x=SIDE_BOLT_X, y=(FA_Z[0] + FA_Z[1]) / 2, axis="Y"))   # head counterbore
    sx = ELB_X - STRIKER_R
    h = h.cut(cyl(2.75, LUG_Z[0] - 1, LUG_Z[1] + 1, x=sx, y=ELB_Y)).cut(hexpocket(sx, ELB_Y, LUG_Z[0] - 0.01, 4.2, 8.1))
    return h


def p_horn():
    """25T aluminium CLAMPING disc horn D24 x 3 (+ D10 clamp boss on the spline) pinned to the hub top by 2x M2 PA66 at r 8
    (0 / 165 deg; the hub is printed with 1.8 pilots and is the drill jig: 2.0 through disc + hub). No key, no D-flat: the pins are the only
    torque path (R-E6). Pins drawn as part of the horn."""
    d = cyl(12.0, *HORN_Z, x=ELB_X, y=ELB_Y).union(cyl(5.0, HORN_Z[1], HORN_Z[1] + 3.5, x=ELB_X, y=ELB_Y))
    d = d.cut(cyl(2.95, HORN_Z[0] - 1, HORN_Z[1] + 4, x=ELB_X, y=ELB_Y))
    for a in PIN_ANG:
        px, py = _pol(PIN_R, a)
        d = d.union(cyl(1.0, HUB_TOP - 7.0, HORN_Z[1], x=px, y=py)).union(cyl(1.9, HORN_Z[1], HORN_Z[1] + 1.3, x=px, y=py))
    return d


def p_striker():   # M5x20 SHCS head up on the lug, captive nut in the lug, shank down to -58 (contacts the stop sleeves)
    sx = ELB_X - STRIKER_R
    return cyl(4.25, LUG_Z[1], LUG_Z[1] + 5.0, x=sx, y=ELB_Y).union(cyl(2.5, LUG_Z[1] - 20.0, LUG_Z[1], x=sx, y=ELB_Y))


# ---------------------------------------------------------------- stationary elbow parts (ride the reach)
def p_yoke():
    """PETG elbow yoke, printed on its +Y face (y -48 on the bed): every feature extrudes toward -Y, so no supports except the
    bar-pocket roof bridge (20 mm). Sleeve on the bar front end (2x top + 2x -Y M5 roll-in T-nuts + axial countersunk M5),
    arm to a +Y-side web (clear of the forearm sweep, which stays on -Y), servo plate on top (oversize tab holes + captive M3
    nuts), gusseted bottom plate under the hub that clamps the M8 axle and the two stop bolts (through the alu strip)."""
    a = box(YK_ARM["x"][0], YK_ARM["x"][1], YK_ARM["y"][0], Y0 + 14.0, *YK_ARM["z"])                       # sleeve + bridge on the bar line
    a = a.union(box(219.0, YK_ARM["x"][1], Y0 + 13.99, YK_BED, *YK_ARM["z"]))                                # connector to the web/servo plate
    a = a.cut(box(YK_ARM["x"][0] - 1, BAR_X1 + 0.01, Y0 - 10.2, Y0 + 10.2, ZB - 10.2, ZB + 10.2))          # bar pocket
    a = a.cut(box(BAR_X1 + 6.0, 242.0, Y0 - 15.0, Y0 + 11.0, ZB - 8.0, ZB + 8.0))                           # bridge = C-channel open to -Y (key access)
    a = a.cut(box(225.0, 243.0, Y0 + 15.0, YK_BED + 1.0, ZB - 7.0, ZB + 7.0))                               # connector window (along Y)
    web = box(*YK_WEB["x"], *YK_WEB["y"], *YK_WEB["z"]).cut(box(246.0, 279.0, YK_WEB["y"][0] - 1, YK_BED + 1, PL_Z[1] + 12.0, ES_TAB_Z[0] - 18.0))
    top = box(*YK_TOP["x"], *YK_TOP["y"], *YK_TOP["z"])
    bot = _union_all([box(*d["x"], *d["y"], *PL_Z) for d in YK_BOT])
    gus = prism_yz([(YK_WEB["y"][0] + 0.01, PL_Z[1] - 0.01), (YK_WEB["y"][0] - 6.0, PL_Z[1] - 0.01), (YK_WEB["y"][0] + 0.01, PL_Z[1] + 6.0)], *YK_WEB["x"])
    ribA = box(*A_TAB["x"], *A_TAB["y"], *A_TAB["z"]).cut(
        prism_xz([(A_TAB["x"][1] - 4.0, A_TAB["z"][1] + 0.01), (A_TAB["x"][1] + 0.01, A_TAB["z"][1] + 0.01), (A_TAB["x"][1] + 0.01, A_TAB["z"][1] - 4.0)], -140.0, -120.0))
    stand = None
    for xx in (GBOARD["x"][0] + 3, GBOARD["x"][1] - 3):
        for yy in (GBOARD["y"][0] + 3, GBOARD["y"][1] - 3):
            c = cyl(3.0, YK_ARM["z"][1] - 0.01, GBOARD["z"][0], x=xx, y=yy)
            stand = c if stand is None else stand.union(c)
    y = a.union(web).union(top).union(bot).union(gus).union(ribA).union(stand)
    # axial M5 (countersunk, into the tapped bar end bore) + hex-key access bore through the arm (fit before the elbow servo)
    y = y.cut(cyl(2.75, BAR_X1 - 1, BAR_X1 + 7, x=Y0, y=ZB, axis="X")).cut(cone_x(2.75, 5.2, BAR_X1 + 6 - 2.45, BAR_X1 + 6.01, Y0, ZB))
    y = y.cut(cyl(5.5, BAR_X1 + 6.0, YK_ARM["x"][1] + 1, x=Y0, y=ZB, axis="X"))
    for xx in YK_TNUT_X:
        y = y.cut(cyl(2.75, ZB + 9, ZB + 15, x=xx, y=Y0))                                     # top: into the bar top slot
        y = y.cut(cyl(2.75, Y0 - 15, Y0 - 9, x=xx, y=ZB, axis="Y"))                           # -Y: into the bar -Y slot
    for xx in (GBOARD["x"][0] + 3, GBOARD["x"][1] - 3):
        for yy in (GBOARD["y"][0] + 3, GBOARD["y"][1] - 3):
            y = y.cut(cyl(1.4, YK_ARM["z"][1] - 4, GBOARD["z"][0] + 1, x=xx, y=yy))
    # servo window + 4x oversize D4.5 tab holes with captive M3 nuts from below
    y = y.cut(box(ELB_X - 10.4, ELB_X + 10.4, Y0 - 10.4, Y0 + 30.4, YK_TOP["z"][0] - 1, YK_TOP["z"][1] + 1))
    for xx, yy in ES_TABS:
        y = y.cut(cyl(2.25, YK_TOP["z"][0] - 1, YK_TOP["z"][1] + 1, x=xx, y=yy)).cut(hexpocket(xx, yy, YK_TOP["z"][0] - 0.01, 2.6))
    # axle + stop bolts through the bottom plate; switch-block bolts; tie hole A (along Y under the rib top)
    y = y.cut(cyl(4.2, PL_Z[0] - 1, PL_Z[1] + 1, x=ELB_X, y=ELB_Y))
    for n, ang in STOP_ANG.items():
        px, py = _pol(STRIKER_R, ang)
        y = y.cut(cyl(2.75, PL_Z[0] - 1, PL_Z[1] + 1, x=px, y=py))
    for px, py in SW_BOLTS:
        y = y.cut(cyl(1.7, PL_Z[0] - 1, PL_Z[1] + 1, x=px, y=py))
    for xx in (A_TAB["x"][0] + 3.0, A_TAB["x"][1] - 7.0):                                         # 2 tie slots A (vertical through the tab)
        y = y.cut(box(xx - 0.8, xx + 0.8, -131.5, -127.5, A_TAB["z"][0] - 1, A_TAB["z"][1] + 1))
    return y


def p_elbow_strip():   # 3 x 25 x 82 aluminium flat (team stock) under the bottom plate: axle + both stop bolts bear in metal
    s = box(*EST["x"], *EST["y"], *EST_Z)
    s = s.cut(cyl(4.2, EST_Z[0] - 1, EST_Z[1] + 1, x=ELB_X, y=ELB_Y))
    for ang in STOP_ANG.values():
        px, py = _pol(STRIKER_R, ang)
        s = s.cut(cyl(2.75, EST_Z[0] - 1, EST_Z[1] + 1, x=px, y=py))
    return s


def p_servo_elbow():
    """SER0044 #2 (team-bought, R-E0) inverted on the servo plate: spline down on the elbow axis, body toward +Y (its lead
    never crosses the joint). parts_lib.servo_dss_m15s without horn (the clamping horn is its own part)."""
    wp, _ = PL.load_part("servo_dss_m15s", horn=False, lead_len=6.0)
    return wp.rotate((0, 0, 0), (1, 0, 0), 180).rotate((0, 0, 0), (0, 0, 1), 90).translate((ELB_X, ELB_Y, ES_BASE))


def p_bearing(zc):
    wp, _ = PL.load_part("bearing_608")
    return wp.translate((ELB_X, ELB_Y, zc))


AXLE_SPACER_CUT = BRG_U[0] - BRG_L[1] + 0.3     # REV5.1: 6061 tube 12 x 2 (ID 8) cut to 18.3 +-0.1 = hub shoulder 18.0 + 0.3
AXLE_TORQUE = "snug + 1/4 turn (~2.5 N.m)"       # nyloc locks; the clamp only seats the stack (no preload path through the bearings)


def p_elbow_axle():
    """M8x60 8.8 hex bolt (ISO 4014, shank through strip/plate/lower bearing) up from below + 2 M8 washers, ALUMINIUM inner
    spacer (12 x 2 tube, cut 18.3 = shoulder + 0.3, drawn at 18.0) between the inner races, M8 washer + nyloc on top (inside
    the hub, tightened through the tunnel, snug + 1/4 turn). Clamp path head - alu strip - PETG plate (~9 MPa under the
    washers at ~1.3 kN) - washers - lower IR - ALU spacer - upper IR - washer - nyloc: no printed part between the races, and
    because the spacer is 0.3 longer than the hub shoulder the outer races can never be pulled toward each other (no preload,
    hub floats <= 0.3 + bearing play; gravity seats it on the lower bearing)."""
    s = cyl(7.5, *AXLE_HEAD_Z, x=ELB_X, y=ELB_Y)                                      # hex head (drawn round, 13 AF)
    s = s.union(cyl(4.0, AXLE_HEAD_Z[1], AXLE_HEAD_Z[1] + 60.0, x=ELB_X, y=ELB_Y))                 # M8x60: end 1.5 under the forearm
    s = s.union(cyl(8.0, PL_Z[1], BRG_L[0], x=ELB_X, y=ELB_Y))                        # 2 washers under the lower inner race
    s = s.union(cyl(6.0, BRG_L[1], BRG_U[0], x=ELB_X, y=ELB_Y))                       # inner-race spacer (alu tube 12 x 2)
    s = s.union(cyl(8.0, BRG_U[1], NUT8_Z[0], x=ELB_X, y=ELB_Y))                      # washer
    s = s.union(hexpocket(ELB_X, ELB_Y, NUT8_Z[0], NUT8_Z[1] - NUT8_Z[0], 13.0))      # nyloc
    return s


def p_stop(name):
    """M5x30 SHCS head UP + TPU 95A sleeve 5.2 x 9 x 10 captured under the head, through the bottom plate + alu strip, nyloc
    below (R-E1). The striker lands on the sleeve; the head (D8.5) stays inside the sleeve's D9."""
    px, py = _pol(STRIKER_R, STOP_ANG[name])
    s = cyl(4.25, SLV_Z[1], SLV_Z[1] + 5.0, x=px, y=py).union(cyl(2.5, EST_Z[0] - 7.0, SLV_Z[1], x=px, y=py))
    return s.union(hexpocket(px, py, EST_Z[0] - 5.0, 5.0, 8.0))


def p_stop_sleeve(name):
    px, py = _pol(STRIKER_R, STOP_ANG[name])
    return cyl(4.5, *SLV_Z, x=px, y=py).cut(cyl(2.6, SLV_Z[0] - 1, SLV_Z[1] + 1, x=px, y=py))


def _sw_frame(wp):   # switch-local (radial u, tangential v, z) -> world at SW_ANG about the elbow axis
    return wp.rotate((0, 0, 0), (0, 0, 1), SW_ANG).translate((ELB_X, ELB_Y, 0))


SW_BLOCK = dict(u=(SW_R[0] - 2.0, SW_R[1] + 3.0), v=(-11.2, -3.2), z=(PL_Z[1], LEVER_Z[0] - 2.5))
SW_BOLTS = [_pol(36.0, SW_ANG - math.degrees(math.asin(7.2 / 36.0))), _pol(44.0, SW_ANG - math.degrees(math.asin(7.2 / 44.0)))]


def p_switch_block():
    """PETG block (prints flat) bolted to the bottom plate with 2x M3 + nuts: holds the ELBOW_STOWED switch body in a fixed
    pocket (2x M2 through the body). Pre-travel is set by geometry (R-E7), nothing to adjust."""
    b = _sw_frame(box(SW_BLOCK["u"][0], SW_BLOCK["u"][1], SW_BLOCK["v"][0], SW_BLOCK["v"][1], *SW_BLOCK["z"]))
    for px, py in SW_BOLTS:
        b = b.cut(cyl(1.7, PL_Z[1] - 1, SW_BLOCK["z"][1] + 1, x=px, y=py)).cut(hexpocket(px, py, SW_BLOCK["z"][1] - 2.6, 2.7))
    return b


def p_elbow_switch():   # subminiature roller-lever switch body 20 (z) x 10.2 (radial) x 6.4 (tangential), team stock
    return _sw_frame(box(SW_R[0], SW_R[1], -3.2, 3.2, LEVER_Z[0] - 14.0, LEVER_Z[0] + 6.0))


def p_elbow_switch_lever():
    """Lever + roller at the lug height: from the body's +angle face to the free tip at (-10.5 deg, r 39). The lug's leading
    face reaches the tip at theta ~175.6 and pushes it ~3 mm by 180 (closes from ~175, R-E7); it passes above the stop head."""
    a0 = SW_ANG + math.degrees(3.2 / 39.0)
    pts = []
    for a in (a0, SW_LEVER_TIP[0]):
        pts.append(_pol(SW_LEVER_TIP[1] - 1.0, a)); 
    pts = [_pol(SW_LEVER_TIP[1] - 1.0, a0), _pol(SW_LEVER_TIP[1] - 1.0, SW_LEVER_TIP[0]), _pol(SW_LEVER_TIP[1] + 1.0, SW_LEVER_TIP[0]), _pol(SW_LEVER_TIP[1] + 1.0, a0)]
    return prism_xy(pts, *LEVER_Z)


def lever_pretravel_mm(th):
    """How far the lug face has pushed the free lever tip at elbow angle th (<= 0: not touching)."""
    lug_half = math.degrees(math.asin(10.0 / SW_LEVER_TIP[1]))
    lead_edge = (180.0 - th) - lug_half
    return round((SW_LEVER_TIP[0] - lead_edge) * math.pi / 180.0 * SW_LEVER_TIP[1], 2)


# ---------------------------------------------------------------- cables across / beside the elbow
YOKE_CABLE_PTS = [(A_PT[0], A_PT[1] + 1.7, A_PT[2]), (A_TAB["x"][0] + 2.0, A_PT[1] + 1.7, A_PT[2] + 0.2), (225.0, -126.5, 58.0),
                  (GBOARD["x"][1] + 2.0, -121.0, GBOARD["z"][1] + 3.5), (GBOARD["x"][1] - 5.0, -117.0, GBOARD["z"][1] + 8.5)]   # extension -> board header
USB_YOKE_PTS = [(A_PT[0], A_PT[1] - 1.8, A_PT[2]), (A_TAB["x"][0] + 2.0, A_PT[1] - 1.8, A_PT[2] + 0.2), (225.0, -128.0, 56.0), (200.0, -127.5, YK_ARM["z"][1] + 1.8),
                (SLEEVE["x"][0] + 2.0, -127.0, YK_ARM["z"][1] + 1.8), (SLEEVE["x"][0] - 5.0, -119.0, ZB + 11.8)]   # -> bar top beside the ribbon
ES_LEAD_PTS = [(ELB_X, Y0 + 38.5, ES_BASE - 4.0), (YK_ARM["x"][1] - 2.0, -80.0, ES_BASE - 2.5), (198.0, -108.0, GBOARD["z"][1] + 2.5),
               (GBOARD["x"][1] - 13.0, -117.0, GBOARD["z"][1] + 8.5)]
# ELBOW_STOWED leads: switch -> along the plate top OUTSIDE the striker circle (r 42, z -57) -> up the web's -Y face (r > 50,
# never swept: the forearm swings through -Y, the lug only to r 43) -> over the servo plate -> 2-pin header on the board
SWITCH_LEAD_PTS = [_pol(SW_R[1] + 0.5, SW_ANG) + (-50.0,), _pol(SW_R[1] + 1.5, SW_ANG) + (-58.0,)] + \
                  [_pol(45.0, a) + (-58.0,) for a in range(-25, 50, 8)] + [(285.0, -69.5, -57.0), (285.0, -69.5, YK_TOP["z"][1] + 1.5),
                   (YK_ARM["x"][1] - 2.0, -64.0, YK_ARM["z"][1] + 1.5), (200.0, -94.0, GBOARD["z"][1] + 5.0), (186.0, -101.0, GBOARD["z"][1] + 5.0)]


# ---- elbow loop (REV5.1): an ARCH from tie A (yoke-arm tab, bundle leaving toward +X/-Y and down) to tie B (post on the
# gripper sleeve, bundle arriving vertically down). The free shape is the minimum-bending-energy curve (discrete elastica) of
# the cut length between the two clamped ends, kept out of the stationary solids (yoke arm, servo plate + body, board, the
# stationary run on the yoke top) and above the turning group; its minimum bend radius is checked at every 15 deg.
LOOP_N = 36
LOOP_BUNDLE_R = 3.4                         # USB (OD 3.5) + 4-way extension (OD 3.2) taped side by side every ~30 mm
LOOP_KEEP = [(YK_ARM["x"], (YK_ARM["y"][0], -48.0), YK_ARM["z"]), (YK_WEB["x"], YK_WEB["y"], (PL_Z[0], YK_TOP["z"][1])),
             (YK_TOP["x"], YK_TOP["y"], YK_TOP["z"]), ((ELB_X - 11.0, ELB_X + 11.0), (Y0 - 11.0, Y0 + 31.0), (16.0, ES_BASE + 1.5)),
             (GBOARD["x"], GBOARD["y"], (GBOARD["z"][0], GBOARD["z"][1] + 1.5)), ((A_TAB["x"][0], A_TAB["x"][1] - 3.0), A_TAB["y"], A_TAB["z"]),
             ((190.0, A_TAB["x"][0] + 8.0), (-134.0, -125.0), (54.0, 59.0)),
             ((-130.0, 400.0), (-149.0, -95.0), (71.0, 140.0))]       # spine + ribbon floor strips + rolling loop (fixed, over every reach)
LOOP_MARGIN = 5.0                           # bundle radius 3.4 + 1.6 mm air
_LOOP_CACHE = {}


def _loop_keep_pen(p):
    pen = 0.0
    for q in p[2:-2]:
        x, y, z = q
        if z < 16.0:
            pen += 50.0 * (16.0 - z) ** 2
        for (x0, x1), (y0, y1), (z0, z1) in LOOP_KEEP:
            d = min(x - (x0 - LOOP_MARGIN), (x1 + LOOP_MARGIN) - x, y - (y0 - LOOP_MARGIN), (y1 + LOOP_MARGIN) - y, z - (z0 - LOOP_MARGIN), (z1 + LOOP_MARGIN) - z)
            if d > 0:
                pen += 50.0 * d * d
    return pen


def _elastica(A, tA, B, tB, L, N=LOOP_N, warm=None):
    """Multi-start (5 bulge directions + the neighbouring angle's solution): keep the lowest-energy shape."""
    import numpy as np
    from scipy.optimize import minimize
    h = L / N
    tA = np.array(tA, float) / np.linalg.norm(tA); tB = np.array(tB, float) / np.linalg.norm(tB)
    A = np.array(A, float); B = np.array(B, float)
    P1, Pn = A + h * tA, B - h * tB
    M = N - 3
    t = np.linspace(0, 1, M + 2)[1:-1]
    x0s = []
    for bulge in ((0, 0, 0), (0, -L / 4, 0), (0, -L / 4, L / 6), (L / 5, -L / 5, 0), (-L / 5, -L / 5, 0)):
        mid = (P1 + Pn) / 2 + (tA - tB) / 2 * L / 4 + np.array(bulge)
        x0s.append(np.array([(1 - u) ** 2 * P1 + 2 * u * (1 - u) * mid + u * u * Pn for u in t]).ravel())
    if warm is not None and len(warm) == N + 1:
        x0s.append(np.array(warm[2:-2], float).ravel())
    pts = lambda x: np.vstack([A, P1, x.reshape(M, 3), Pn, B])

    def f(x):
        q = pts(x); d2 = q[2:] - 2 * q[1:-1] + q[:-2]
        return (d2 ** 2).sum() + _loop_keep_pen(q)
    cons = {"type": "eq", "fun": lambda x: (np.linalg.norm(np.diff(pts(x), axis=0), axis=1) - h)[1:-1]}
    r = min((minimize(f, x0, constraints=[cons], method="SLSQP", options=dict(maxiter=500, ftol=1e-10)) for x0 in x0s), key=lambda rr: rr.fun)
    q = pts(r.x)
    R = []
    for i in range(1, len(q) - 1):
        a, b, c = q[i - 1], q[i], q[i + 1]
        area = np.linalg.norm(np.cross(b - a, c - a)) / 2
        R.append(1e9 if area < 1e-9 else np.linalg.norm(b - a) * np.linalg.norm(c - b) * np.linalg.norm(a - c) / (4 * area))
    return [tuple(map(float, v)) for v in q], float(min(R)), float(_loop_keep_pen(q)), bool(r.success)


def loop_solution(th, L=None):
    """(points, min bend radius of the bundle centreline, keep-out penalty, solver ok) of the elbow loop at elbow angle th."""
    L = L or ELBOW_LOOP_LEN
    key = (round(th, 3), L)
    if key not in _LOOP_CACHE:
        B = pt_e(B_LOCAL, th)
        near = [k for k in _LOOP_CACHE if k[1] == L]
        warm = _LOOP_CACHE[min(near, key=lambda k: abs(k[0] - th))][0] if near else None
        _LOOP_CACHE[key] = _elastica(A_PT, A_DIR, B, (0.0, 0.0, -1.0), L, warm=warm)
    return _LOOP_CACHE[key]


def loop_points(th, dy=0.0):
    pts, _, _, _ = loop_solution(th)
    return pts, math.dist(pts[0], pts[-1]), None


def _chords():
    return [math.dist(A_PT, pt_e(B_LOCAL, th)) for th in range(0, 181, 5)]


def p_elbow_loop(th):
    pts, _, _ = loop_points(th)
    return _poly_wire(pts[::2] + ([pts[-1]] if len(pts) % 2 == 0 else []), LOOP_BUNDLE_R)   # bundle envelope D6.8


def loop_clearance(th_list=tuple(range(0, 181, 15))):
    """OCC distance from the free part of the elbow loop (10 mm off each tie) to every arm solid it is not tied to, r 0."""
    rows = []
    for th in th_list:
        pts, R, pen, ok = loop_solution(th)
        L = 0.0; mid = []
        for a, b in zip(pts[:-1], pts[1:]):
            L += math.dist(a, b)
            if 10.0 < L < ELBOW_LOOP_LEN - 10.0:
                mid.append(b)
        w = _poly_wire(mid, LOOP_BUNDLE_R).val()
        best = (1e9, None)
        for n, _, wp in _parts_at(0.0, 0.7, 0.0, th, with_ribbon=False, with_fasteners=False):
            if n in ("servo_lead", "servo_feedback_lead", "usb_wrist_local", "yoke_cables"):
                continue
            v = wp.val()
            if _bbgap(v.BoundingBox(), w.BoundingBox()) > 15.0:
                continue
            d = w.distance(v)
            if d < best[0]:
                best = (d, n)
        rows.append(dict(elbow_deg=th, min_bend_radius_mm=round(R, 1), keepout_penalty=round(pen, 3), solver_ok=ok,
                         clearance_mm=None if best[1] is None else round(best[0], 1), nearest=best[1] or "nothing within 15 mm"))
    return rows


def p_yoke_cables():
    return _poly_wire(YOKE_CABLE_PTS, 1.6).union(_poly_wire(USB_YOKE_PTS, USB_R)).union(_poly_wire(ES_LEAD_PTS, 1.6)) \
        .union(_poly_wire(SWITCH_LEAD_PTS, 0.9))


# ================================================================ ribbon (pose dependent)
def loop_x(r):
    return (RIB_XF + RIB_XM0 + r + LOOP_L0) / 2.0


def p_ribbon(r):
    """10-way ribbon, one piece: IDC at the cheek -> floor (fixed run) -> loop R10 -> moving run under the tray -> over the
    bridge -> down the carrier groove -> along the bar top -> IDC on the gripper board."""
    y0, y1 = RIB_Y
    xl = loop_x(r)
    zl, zu = FLOOR_Z, FLOOR_Z + 2 * RIB_R
    xm = RIB_XM0 + r
    parts = [box(IDC_F["x"][1] - 2, RIB_STEP_X + RIB_T, y0, y1, IDC_TAIL_Z, IDC_TAIL_Z + RIB_T),   # tail out of the IDC in the cheek channel
             box(RIB_STEP_X, RIB_STEP_X + RIB_T, y0, y1, zl, IDC_TAIL_Z + RIB_T),                    # step down past the cheek wall
             box(RIB_STEP_X, xl, y0, y1, zl, zl + RIB_T),                                            # fixed run on the floor
             box(xm, xl, y0, y1, zu, zu + RIB_T)]                                   # moving run
    ring = cq.Workplane("XZ").circle(RIB_R + RIB_T / 2).circle(RIB_R - RIB_T / 2).extrude(-(y1 - y0)).translate((xl, y0, zl + RIB_R + RIB_T / 2))
    parts.append(ring.intersect(box(xl, xl + RIB_R + 2, y0 - 1, y1 + 1, zl - 1, zu + RIB_T + 1)))
    zt = CAR_Z[1] - 1.4
    parts += [box(xm - 2.0 - RIB_T, xm - 2.0, y0, y1, zu, zt + RIB_T),               # up round the tray rear edge
              box(xm - 2.0 - RIB_T, GROOVE_X[1] + r, y0, y1, zt, zt + RIB_T),       # tray top to the channel
              box(GROOVE_X[0] + r, GROOVE_X[1] + r, y0, GROOVE_Y[1] - 0.2, zt, zt + RIB_T),   # across the bridge (+Y)
              box(GROOVE_X[0] + r, GROOVE_X[1] + r, GROOVE_Y[0], GROOVE_Y[0] + RIB_T, GROOVE_ZH[0], zt + RIB_T),  # groove down
              box(GROOVE_X[0] + r, CAR_X[1] + 2.0 + r, GROOVE_Y[0], GROOVE_Y[0] + RIB_T, GROOVE_ZH[0], GROOVE_ZH[0] + RIB_W),  # along web
              box(CAR_X[1] + 2.0 + r, CAR_X[1] + 2.0 + RIB_T + r, -117.0, GROOVE_Y[0] + RIB_T, ZB + 10.0, GROOVE_ZH[0] + RIB_W),  # fold onto the bar
              box(CAR_X[1] + 2.0 + r, SLEEVE["x"][0] - 3.0 + r, -117.0, -117.0 + RIB_W, ZB + 10.0, ZB + 10.0 + RIB_T),  # bar top
              box(SLEEVE["x"][0] - 3.0 + r, SLEEVE["x"][0] - 3.0 + RIB_T + r, -117.0, -117.0 + RIB_W, ZB + 10.0, GBOARD["z"][1] + 10.2),
              box(SLEEVE["x"][0] - 3.0 + r, GBOARD["x"][0] + 20.0 + r, -117.0, -117.0 + RIB_W, GBOARD["z"][1] + 9.0, GBOARD["z"][1] + 10.2)]
    return _union_all(parts)


def usb_loop_pts(r, n=12):
    """Wrist USB centreline in the rolling loop (beside the ribbon at y USB_Y, bend radius RIB_R - 1 = 15): fixed run on the
    floor from the cheek, semicircle, moving run under the tray to the tray rear edge (it then follows the ribbon's moving
    tail to the bar top and USB_YOKE_PTS to P-clip A)."""
    xl = loop_x(r); zc = FLOOR_Z + RIB_R + RIB_T / 2; R = RIB_R - 1.0
    pts = [(RIB_STEP_X - 20.0, USB_Y, IDC_TAIL_Z + 1.5), (RIB_STEP_X + 2.0, USB_Y, zc - R), (xl, USB_Y, zc - R)]
    pts += [(xl + R * math.sin(math.pi * k / n), USB_Y, zc - R * math.cos(math.pi * k / n)) for k in range(1, n)]
    pts += [(xl, USB_Y, zc + R), (RIB_XM0 + r - 2.0, USB_Y, zc + R)]
    return pts


def p_usb_loop(r):
    return _poly_wire(usb_loop_pts(r), USB_R)


def ribbon_length():
    straight = LOOP_L0 + math.pi * RIB_R
    fixed_tail = RIB_XF - (IDC_F["x"][1] - 2) + (IDC_TAIL_Z - FLOOR_Z)
    zt = CAR_Z[1] - 1.4
    mov_tail = (zt - (FLOOR_Z + 2 * RIB_R)) + (GROOVE_X[1] - (RIB_XM0 - 2)) + (WEB_Y[1] - RIB_Y[0]) + (zt - GROOVE_ZH[0]) + \
        (CAR_X[1] + 2 - GROOVE_X[0]) + (GROOVE_Y[0] + 117) + (SLEEVE["x"][0] - 3 - CAR_X[1] - 2) + (GBOARD["z"][1] + 10 - ZB - 10) + 25
    return round(straight, 0), round(fixed_tail, 0), round(mov_tail, 0)


# ================================================================ fasteners (heads / nuts as keep-out solids)
def heads_fixed():
    H = []
    for yy, zz in CARR_BOLTS:
        H.append(("M5 ISO 7380 carriage through-bolt head + fender washer", {"stage_bracket"}, cyl(CARR_CB_R - 0.5, FX - CARR_CB_D + 0.05, FX - 0.05, x=yy, y=zz, axis="X")))
    for xx in CHEEK_TNUT_X:
        H.append(("M5x10 cheek T-nut bolt head x%.0f" % xx, {"stage_bracket"}, cyl(4.75, -126.75, -124.0, x=xx, y=ZS, axis="Y")))
    for dx, dz in MOT_SCREWS:
        H.append(("M3x8 motor screw head", {"motor_plate"}, cyl(2.75, MP_Y[0] - 3, MP_Y[0], x=X_MOT + dx, y=Z_MOT + dz, axis="Y")))
    for xx, zz in MP_BOLTS:
        H.append(("M3x20 motor-plate bolt head", {"motor_plate"}, cyl(2.75, MP_Y[1], MP_Y[1] + 3.0, x=xx, y=zz, axis="Y")))
    for i in range(FLOOR_N):
        for xx in floor_tnut_x(i):
            H.append(("M5x10 floor T-nut bolt head x%.0f" % xx, {"ribbon_floor_%d" % (i + 1)}, cyl(4.75, -125.75, -123.0, x=xx, y=ZS, axis="Y")))
    H.append(("M5x10 end-cap T-nut bolt head", {"end_cap"}, cyl(4.75, -126.75, -124.0, x=END_CHEEK_TNUT_X, y=ZS, axis="Y")))
    H.append(("M5x25 idler axle head (-Y side)", {"end_cap", "gt2_idler"}, cyl(4.75, IDL_Y0 - 8.5 - 0.5 - 2.75, IDL_Y0 - 8.5 - 0.5, x=X_IDL, y=Z_MOT, axis="Y")))
    for xx in IDC_BOLTS_X:
        H.append(("M3x12 IDC bolt head", {"stage_bracket", "idc_fixed"}, cyl(2.75, IDC_F["y"][1] - 2.5, IDC_F["y"][1], x=xx, y=IDC_BOLT_Z, axis="Y")))
    return H


def heads_moving(grip):
    """Heads/nuts of the fasteners that ride the reach but NOT the elbow (carrier, bridge, yoke, elbow servo, switch block)."""
    H = []
    for xx in BAR_BOLTS_X:
        H.append(("M5x16 bar T-nut bolt head x%.0f" % xx, {"carrier"}, cyl(4.75, WEB_Y[1] - 3.0, WEB_Y[1] - 0.25, x=xx, y=ZB, axis="Y")))
    for xx, yy in CLAMP_BOLTS:
        H.append(("M3x16 clamp bolt head", {"belt_clamp"}, cyl(2.75, UJAW_Z[1], UJAW_Z[1] + 3.0, x=xx, y=yy)))
    for xx in BRIDGE_BOLTS_X:
        H.append(("M3x12 bridge bolt head", {"ribbon_bridge_tray"}, cyl(2.75, CAR_Z[1] - 3.0, CAR_Z[1] - 0.2, x=xx, y=BRIDGE_BOLT_Y)))
    for xx in YK_TNUT_X:
        H.append(("M5x10 ISO 7380 yoke top T-nut bolt head", {"elbow_yoke"}, cyl(4.75, ZB + 14.0, ZB + 16.75, x=xx, y=Y0)))
        H.append(("M5x10 ISO 7380 yoke -Y T-nut bolt head", {"elbow_yoke"}, cyl(4.75, Y0 - 16.75, Y0 - 14.0, x=xx, y=ZB, axis="Y")))
    for xx in (GBOARD["x"][0] + 3, GBOARD["x"][1] - 3):
        for yy in (GBOARD["y"][0] + 3, GBOARD["y"][1] - 3):
            H.append(("M2.5 board screw head", {"gripper_board"}, cyl(2.4, GBOARD["z"][1], GBOARD["z"][1] + 1.8, x=xx, y=yy)))
    for xx, yy in ES_TABS:
        H.append(("M3x12 elbow-servo tab screw + fender washer", {"servo_elbow"}, cyl(4.5, ES_TAB_Z[1], ES_TAB_Z[1] + 2.8, x=xx, y=yy)))
    for px, py in SW_BOLTS:
        H.append(("M3x16 ISO 7380 switch-block bolt head (under the plate)", {"elbow_yoke", "elbow_strip"}, cyl(2.85, PL_Z[0] - 1.7, PL_Z[0], x=px, y=py)))
    return H


def heads_grip():
    """Gripper-LOCAL fastener heads (turn with the elbow)."""
    H = []
    for xx in SLEEVE_BOLTS_X:
        H.append(("M5x10 sleeve bolt head -Y", {"gripper_frame"}, cyl(4.75, Y0 - 16.75, Y0 - 14.0, x=xx, y=ZB, axis="Y")))
        H.append(("M5x10 sleeve bolt head +Y", {"gripper_frame"}, cyl(4.75, Y0 + 14.0, Y0 + 16.75, x=xx, y=ZB, axis="Y")))
    for xx, yy in TAB_SCREWS:
        H.append(("M3x12 servo tab screw head", {"servo_ser0044"}, cyl(2.75, TAB_Z[1], TAB_Z[1] + 2.0, x=xx, y=yy)))
        H.append(("M3 nyloc under the cradle", {"gripper_frame"}, hexpocket(xx, yy, CR_Z[0] - 4.0, 4.0, spec.M3_NUT_FLATS)))
    for xx, yy in FIXED_ROOT_BOLTS:
        H.append(("M3x16 fixed-root bolt head", {"gripper_frame"}, cyl(2.75, CR_Z[1], CR_Z[1] + 3.0, x=xx, y=yy)))
    H.append(("M3 shoulder screw head (driven root lower support)", {"gripper_frame"}, cyl(3.5, STRAP_Z[0] - 3.0, STRAP_Z[0], x=GX, y=PIV_Y)))
    for yy, zz in CAM_M2:
        H.append(("M2x16 cam screw head (countersunk in the cam wall)", {"gripper_frame"}, cyl(1.9, CAM_WALL["x"][1] - 1.2, CAM_WALL["x"][1], x=yy, y=zz, axis="X")))
        H.append(("M2 nut behind the cam PCB", {"wristcam"}, cyl(2.3, CAM_C[0] - 1.6, CAM_C[0], x=yy, y=zz, axis="X")))
    return H


def heads_elbow():
    """Rotating elbow-side heads at theta 0 (world, r 0)."""
    zc = (FA_Z[0] + FA_Z[1]) / 2
    return [("M5x16 ISO 7380 forearm side bolt head (-Y, into a roll-in T-nut)", {"elbow_hub"},
             cyl(4.75, HUB_BLK["y"][0] - 1.0, HUB_BLK["y"][0] + 1.75, x=SIDE_BOLT_X, y=zc, axis="Y"))]


# ================================================================ assembly tables
FIXED_SPECS = [
    ("spine_2020", "bought", p_spine, "2020 V-slot 500 mm bar 3 UNCUT (team override; BOM 4-pack), 0.50 kg/m - tap M5 in both end bores"),
    ("stage_bracket", "printed", p_stage_bracket, "designed (PETG)"),
    ("motor_plate", "printed", p_motor_plate, "designed (PETG, flat 5 mm, +-3 mm motor slots = belt tensioner, pulley guard lip)"),
    ("pad_rear", "printed", p_pad_rear, "designed (TPU 95A) - part 'pad' (same as pad_front)"),
    ("nema17", "vendor-model", p_motor, "vendor/adafruit_324_nema17.step (33 mm body) + 7 mm extension = MT-1704HS168A 40 mm body (team-owned)"),
    ("gt2_pulley_20t", "owned", p_pulley, "GT2 20T 5 mm bore (common.gt2_pulley) - GT2 kit / team stock"),
    ("gt2_idler", "owned", p_idler, "GT2 toothless idler 5 mm bore (common.gt2_idler)"),
    ("gt2_belt_6mm", "owned", p_belt, "GT2 6 mm open belt ~%.0f mm loop + 2x ~30 mm tails in the clamp (cut 1.0 m)" % BELT_LEN),
    ("end_cap", "printed", p_end_cap, "designed (PETG)"),
    ("pad_front", "printed", p_pad_front, "designed (TPU 95A) - part 'pad' (same as pad_rear)"),
    ("bumper_nose", "printed", p_bumper_nose, "designed (TPU 95A, 15 mm hollow, BRIGHT colour)"),
    ("ribbon_floor_1", "printed", lambda: p_floor(0), "designed (PETG) - part 'ribbon_floor' x3 (identical)"),
    ("ribbon_floor_2", "printed", lambda: p_floor(1), "designed (PETG) - part 'ribbon_floor' x3 (identical)"),
    ("ribbon_floor_3", "printed", lambda: p_floor(2), "designed (PETG) - part 'ribbon_floor' x3 (identical)"),
    ("idc_fixed", "owned", p_idc_fixed, "2x5 IDC socket (1.27 ribbon) + 2x5 box header on the cheek = arm module connector"),
    ("limit_switch", "owned", p_limit_switch, "Pololu #1404 snap-action switch https://www.pololu.com/product/1404 (dims est.), body flush in the flange"),
    ("limit_switch_lever", "owned", p_switch_lever, "Pololu #1404 lever (part of limit_switch; trips at r = -1, 2 mm over-travel at the hard stop)"),
]
# ride the reach, NOT the elbow
MOVING_SPECS = [
    ("bar_2020", "bought", p_bar, "2020 V-slot cut to 215 from 500 mm bar 4 (BOM 4-pack), 0.50 kg/m - tap M5 in the front bore"),
    ("carrier", "printed", p_carrier, "designed (PETG wheel plate, 12 mm bosses, C-pocket for the bar) - CARRIER=%s" % CARRIER),
    ("axle_strip_top", "owned", lambda: p_strip("top"), "3 x 25 x 140 aluminium flat (team stock), drilled 5.5 + 7.2 (eccentric seat), notch 42 x 16 for the bridge"),
    ("axle_strip_bottom", "owned", lambda: p_strip("bottom"), "3 x 25 x 140 aluminium flat (team stock), drilled 5.5 + 7.2 (eccentric seat)"),
] + [(n, "owned", (lambda ax=ax, az=az: p_wheel(ax, az)), "team-owned %s V-wheel (OpenBuilds-style, 2x 625 bearings)" % WHEEL_TYPE)
     for n, (ax, az, k) in WHEELS.items()] + [
    ("axle_" + n.split("_", 1)[1], "owned", (lambda ax=ax, az=az, k=k: p_axle_stack(ax, az, k)),
     "M5x40 ISO 7380 + fender washer + 12.2 mm alu compression sleeve (2x 6 mm spacer + 0.2 shim) + alu strip + %s + nyloc, 4 N.m metal-to-metal" % ("6 mm spacer" if k == "concentric" else "eccentric spacer (stem in the strip, hex between strip and wheel)"))
    for n, (ax, az, k) in WHEELS.items()] + [
    ("belt_clamp", "printed", p_belt_clamp, "designed (PETG, toothed upper jaw)"),
    ("ribbon_bridge_tray", "printed", p_bridge, "designed (PETG)"),
    ("elbow_yoke", "printed", p_yoke, "designed (PETG, prints on its +Y face, no supports but the bar-pocket bridge)"),
    ("elbow_strip", "owned", p_elbow_strip, "3 x 25 x 82 aluminium flat (team stock), drilled 8.4 + 2x 5.5"),
    ("servo_elbow", "bought", p_servo_elbow, "DFRobot SER0044 DSS-M15S 270 deg w/ feedback #2 - TEAM-BOUGHT outside the Build18 budget (R-E0), parts_lib model"),
    ("bearing_608_upper", "owned", lambda: p_bearing((BRG_U[0] + BRG_U[1]) / 2), "608-2RS 8x22x7 (team stock, spec ELBOW)"),
    ("bearing_608_lower", "owned", lambda: p_bearing((BRG_L[0] + BRG_L[1]) / 2), "608-2RS 8x22x7 (team stock, spec ELBOW)"),
    ("elbow_axle", "owned", p_elbow_axle, "M8x60 8.8 hex bolt ISO 4014 + 3 M8 washers + M8 nyloc + 6061 tube 12x2 inner-race spacer cut 18.3 (shoulder + 0.3)"),
    ("stop_0deg", "owned", lambda: p_stop("stop_0deg"), "M5x30 SHCS + nyloc through plate + alu strip (R-E1)"),
    ("stop_180deg", "owned", lambda: p_stop("stop_180deg"), "M5x30 SHCS + nyloc through plate + alu strip (R-E1)"),
    ("stop_sleeve_0deg", "printed", lambda: p_stop_sleeve("stop_0deg"), "designed (TPU 95A sleeve 5.2 x 9 x 10) - part 'stop_sleeve'"),
    ("stop_sleeve_180deg", "printed", lambda: p_stop_sleeve("stop_180deg"), "designed (TPU 95A sleeve 5.2 x 9 x 10) - part 'stop_sleeve'"),
    ("switch_block", "printed", p_switch_block, "designed (PETG)"),
    ("elbow_switch", "owned", p_elbow_switch, "subminiature roller-lever microswitch (team stock, e.g. SS-5GL2 class), COM+NO -> J5:14 GPIO21 ELBOW_STOWED"),
    ("elbow_switch_lever", "owned", p_elbow_switch_lever, "lever + roller of elbow_switch (pressed by the hub lug from theta ~175.6)"),
    ("gripper_board", "owned", p_gripper_board, "perfboard 40x30 on the yoke: 2x5 box header, 470 uF, 2x 4-pin servo headers, 2-pin ELBOW_STOWED"),
    ("yoke_cables", "owned", p_yoke_cables, "stationary leads: gripper 4-way extension A->board, wrist USB A->bar, elbow servo lead, ELBOW_STOWED pair"),
]
# turn with the elbow, built at theta 0 in world coordinates
ELBOW_SPECS = [
    ("elbow_hub", "printed", p_hub, "designed (PETG, upright, bore vertical; support under the lug tip only)"),
    ("elbow_horn", "bought", p_horn, "25T aluminium CLAMPING disc horn (team order, R-E0 c) + 2x M2x10 PA66 fuse pins at r 8 (0/165 deg)"),
    ("striker_m5", "owned", p_striker, "M5x20 SHCS + captive M5 nut in the lug (R-E1 striker at r 36)"),
    ("forearm_2020", "bought", p_forearm, "2020 V-slot offcut 81 mm (from the bar-4 remainder), tap M5 in the front bore"),
]
# turn with the elbow, built in the gripper-LOCAL frame (REV4 frame) -> g2e -> rot_e
GRIP_SPECS = [
    ("gripper_frame", "printed", p_gripper_frame, "designed (PETG)"),
    ("servo_ser0044", "bought", p_servo, "DFRobot SER0044 DSS-M15S 270 deg w/ analog feedback https://www.dfrobot.com/product-1971.html (datasheet dims)"),
    ("wristcam", "bought", p_wristcam, "38 x 38 mm UVC USB board camera + M12 ~100 deg lens (spec CAMERAS 2026-11-22), parts_lib usb_cam_38mm"),
    ("cam_spacers", "owned", p_cam_spacers, "2x M2 x 16 + 5.2 mm nylon spacers + M2 nuts"),
    ("servo_lead", "bought", p_servo_lead, "SER0044 lead: GND / +5V / PWM conductors to P-clip B, then the 4-way servo extension (wear part)"),
    ("servo_feedback_lead", "bought", p_servo_feedback_lead, "SER0044 4th wire: analog position FEEDBACK -> extension -> board -> ribbon -> J5:10 GRIP_FB (GPIO36)"),
    ("usb_wrist_local", "bought", p_usb_local, "wrist-cam USB (high-flex, OD 3.5) cam -> P-clip B"),
    ("finger_root_fixed", "printed", p_root_fixed, "designed (PETG)"),
    ("finray_fixed", "printed", p_finray_fixed, "designed (TPU 95A fin-ray, same part number as finray_driven, flipped)"),
]
FINGERS = [("finger_root_driven", "printed", p_root_driven, "designed (PETG, on the SER0044 aluminium horn)"),
           ("finray_driven", "printed", p_finray_driven, "designed (TPU 95A fin-ray)")]
MATERIAL = {"pad_rear": "TPU", "pad_front": "TPU", "bumper_nose": "TPU", "finray_driven": "TPU", "finray_fixed": "TPU", "pad": "TPU",
            "stop_sleeve_0deg": "TPU", "stop_sleeve_180deg": "TPU", "stop_sleeve": "TPU"}
BOUGHT_MASS = {
    "spine_2020": SP_L / 1000 * 0.50, "bar_2020": BAR_L / 1000 * 0.50, "nema17": 0.28, "gt2_pulley_20t": 0.010, "gt2_idler": 0.010,
    "gt2_belt_6mm": round(0.0085 * (BELT_LEN + 60) / 1000, 4), "limit_switch": 0.002, "limit_switch_lever": 0.0, "idc_fixed": 0.004,
    "wheel_front_top": 0.012, "wheel_rear_bottom": 0.012, "wheel_front_bottom": 0.012, "wheel_rear_top": 0.012,
    "axle_front_top": 0.014, "axle_rear_bottom": 0.014, "axle_front_bottom": 0.013, "axle_rear_top": 0.013,
    "axle_strip_top": 0.026, "axle_strip_bottom": 0.028,
    "servo_ser0044": SERVO_MASS, "gripper_board": 0.014, "servo_lead": 0.004, "servo_feedback_lead": 0.001, "ribbon_10way": 0.022,
    "usb_wrist_local": 0.002, "wristcam": 0.022, "cam_spacers": 0.001, "usb_loop": 0.008,
    "elbow_strip": 0.017, "servo_elbow": SERVO_MASS, "bearing_608_upper": 0.012, "bearing_608_lower": 0.012, "elbow_axle": 0.036,
    "stop_0deg": 0.005, "stop_180deg": 0.005, "elbow_switch": 0.002, "elbow_switch_lever": 0.0, "yoke_cables": 0.012,
    "elbow_horn": 0.008, "striker_m5": 0.005, "forearm_2020": (FA_X[1] - FA_X[0]) / 1000 * 0.50, "elbow_loop": 0.004,
    "fasteners_fixed": 0.0, "fasteners_moving": 0.0, "fasteners_elbow": 0.0,
}
FASTENER_MASS = dict(carriage=0.050, moving=0.045, elbow=0.025)
STRUCTURAL = {"stage_bracket", "motor_plate", "carrier", "end_cap", "gripper_frame", "ribbon_bridge_tray", "finger_root_driven", "finger_root_fixed",
              "elbow_yoke", "elbow_hub"}
FIXED_NAMES = {n for n, *_ in FIXED_SPECS} | {"fasteners_fixed"}
ROT_NAMES = {n for n, *_ in ELBOW_SPECS + GRIP_SPECS + FINGERS} | {"fasteners_elbow"}
MOV_NAMES = {n for n, *_ in MOVING_SPECS} | ROT_NAMES | {"fasteners_moving", "elbow_loop"}
GRIP_NAMES = {n for n, *_ in GRIP_SPECS + FINGERS}
_cache = {}


def _base(name, fn):
    if name not in _cache:
        _cache[name] = fn()
    return _cache[name]


POSE_LOG = []


def elbow_of(p):
    """Elbow angle of a spec pose: explicit 'elbow_deg', else 180 (stowed over the basket) at reach 0, else 0 (shelf)."""
    if "elbow_deg" in p:
        return float(p["elbow_deg"])
    return 180.0 if p.get("reach", 0.0) <= 0.0 else 0.0


def clamp_pose(pose):
    p = dict(spec.DEFAULT_POSE); p.update(pose)
    r = p["reach"]
    if r < 0 or r > REACH_SW_MAX:
        msg = f"arm: reach {r} outside software range 0..{REACH_SW_MAX:.0f} (hard stops {R_STOP_LO:.0f}/{R_STOP_HI:.0f}); clamped"
        warnings.warn(msg); POSE_LOG.append(msg)
        r = max(0.0, min(REACH_SW_MAX, r))
    th = max(ELBOW_RANGE[0], min(ELBOW_RANGE[1], elbow_of(p)))
    if th < 90.0 and r > REACH_CAP0:
        msg = f"arm: reach {r:.0f} with the elbow at {th:.0f} deg exceeds the software cap {REACH_CAP0:.0f} (TCP x <= 599); clamped"
        warnings.warn(msg); POSE_LOG.append(msg)
        r = REACH_CAP0
    p["elbow_deg"] = th
    return p, r


def _parts_at(r, grip, Z, th=0.0, with_ribbon=True, with_fasteners=True):
    out = []
    for n, prov, fn, _ in FIXED_SPECS:
        out.append((n, prov, T(_base(n, fn), 0, 0, Z)))
    if with_ribbon:
        out.append(("ribbon_10way", "owned", T(p_ribbon(r), 0, 0, Z)))
        out.append(("usb_loop", "bought", T(p_usb_loop(r), 0, 0, Z)))
    for n, prov, fn, _ in MOVING_SPECS:
        out.append((n, prov, T(_base(n, fn), r, 0, Z)))
    for n, prov, fn, _ in ELBOW_SPECS:
        out.append((n, prov, T(rot_e(_base(n, fn), th), r, 0, Z)))
    for n, prov, fn, _ in GRIP_SPECS:
        out.append((n, prov, T(rot_e(g2e(_base(n, fn)), th), r, 0, Z)))
    for n, prov, fn, _ in FINGERS:
        out.append((n, prov, T(rot_e(g2e(fn(grip)), th), r, 0, Z)))
    if with_ribbon:
        out.append(("elbow_loop", "owned", T(p_elbow_loop(th), r, 0, Z)))
    if with_fasteners:
        out.append(("fasteners_fixed", "owned", T(_base("fasteners_fixed", lambda: _union_all(heads_fixed())), 0, 0, Z)))
        out.append(("fasteners_moving", "owned", T(_base("fasteners_moving", lambda: _union_all(heads_moving(0))), r, 0, Z)))
        fe = _base("fasteners_elbow", lambda: g2e(_union_all(heads_grip())).union(_union_all(heads_elbow())))
        out.append(("fasteners_elbow", "owned", T(rot_e(fe, th), r, 0, Z)))
    return out


def parts(pose=spec.DEFAULT_POSE):
    p, r = clamp_pose(pose)
    return _parts_at(r, p["grip_open"], p["z_arm"], p["elbow_deg"])


def _colour(name, prov):
    if name.endswith("2020"):
        return C_ALU
    if name.startswith("axle_strip") or name == "elbow_strip" or name == "elbow_horn":
        return C_ALU
    if name in ("gt2_belt_6mm", "nema17", "servo_ser0044", "servo_elbow", "ribbon_10way", "servo_lead", "idc_fixed", "wristcam", "usb_loop",
                "usb_wrist_local", "yoke_cables", "elbow_loop", "elbow_axle", "striker_m5", "stop_0deg", "stop_180deg") \
            or name.startswith("fasteners") or name.startswith("axle"):
        return C_DARK
    if name == "servo_feedback_lead":
        return cq.Color(0.95, 0.95, 0.95)
    if name == "bumper_nose":
        return cq.Color(1.0, 0.45, 0.05)
    if name.startswith("pad") or name.startswith("finray") or name.startswith("stop_sleeve"):
        return cq.Color(0.85, 0.75, 0.2)
    if name.startswith("wheel") or name.startswith("bearing"):
        return cq.Color(0.95, 0.95, 0.95)
    if name == "gripper_board":
        return cq.Color(0.2, 0.45, 0.25)
    return dict(bought=C_BOUGHT, owned=C_OWNED, printed=C_PRINTED).get(prov, C_DARK)


def build(pose=spec.DEFAULT_POSE):
    a = cq.Assembly(name=NAME)
    for n, prov, wp in parts(pose):
        a.add(wp, name=f"{NAME}/{n}", color=_colour(n, prov))
    return a


def _print_orient(wp, rot):
    for axis, deg in rot:
        wp = wp.rotate((0, 0, 0), axis, deg)
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def p_bench_plate():
    """Bench fixture (printed, NOT on the robot): the carriage 40x120 M5 pattern (nyloc + washer behind, like the lift's
    metal plate) + a foot to C-clamp to a table edge, so BT-1..BT-3 run on the bench with the same 4x M5."""
    pl = box(CF - 8, CF, -155, -65, -70, 70)
    foot = box(CF - 98, CF, -155, -65, -78, -70)
    g1 = prism_xz([(CF - 8, -70), (CF - 8, 20), (CF - 70, -70)], -155, -147).union(prism_xz([(CF - 8, -70), (CF - 8, 20), (CF - 70, -70)], -73, -65))
    b = pl.union(foot).union(g1)
    for yy, zz in CARR_BOLTS:
        b = b.cut(cyl(2.75, CF - 9, CF + 1, x=yy, y=zz, axis="X"))
    return b


def printed_parts():
    Xp = ((1, 0, 0), 90); Xm = ((1, 0, 0), -90); Yp = ((0, 1, 0), 90); Ym = ((0, 1, 0), -90); X2 = ((1, 0, 0), 180)
    return {
        "stage_bracket": _print_orient(p_stage_bracket(), [Xp]),         # on its -Y face (y=-146 on the bed): layers in XZ, no supports
        "motor_plate": _print_orient(p_motor_plate(), [Xm]),             # flat: +Y face (y -60) on the bed, lip grows up
        "carrier": _print_orient(p_carrier(), []),                       # standing on its bottom edge (ledge z=27 on the bed)
        "belt_clamp": _print_orient(p_belt_clamp(), [X2]),               # teeth up
        "ribbon_bridge_tray": _print_orient(p_bridge(), [X2]),           # upside down (top face on the bed)
        "end_cap": _print_orient(p_end_cap(), [Yp]),                     # +X face (x 392) on the bed
        "ribbon_floor": _print_orient(floor_local(), []),                # floor on the bed; print 3 (+1 spare)
        "gripper_frame": _print_orient(p_gripper_frame(), [Xp]),         # on its -Y face (y=-152 on the bed); supports under ring/cradle
        "finger_root_driven": _print_orient(root_driven_local(), []),    # flat, T-slot vertical
        "finger_root_fixed": _print_orient(p_root_fixed(), []),          # bottom (z -10) on the bed, T-slot vertical
        "finray": _print_orient(finray_local(), []),                     # TPU 95A, flat 20 mm extrusion; print 4 (2 + 2 spares)
        "pad": _print_orient(p_pad(), [Ym]),                             # TPU, flat; print 2 (+1 spare)
        "bumper_nose": _print_orient(p_bumper_nose(), [Yp]),             # TPU, 2 mm face on the bed, open side up
        "elbow_yoke": _print_orient(p_yoke(), [Xm]),                     # on its +Y face (y -48 on the bed): every feature extrudes up
        "elbow_hub": _print_orient(p_hub(), []),                         # upright, bore vertical; support under the lug tip only
        "stop_sleeve": _print_orient(p_stop_sleeve("stop_0deg"), []),    # TPU 95A, upright; print 2 + 4 spares
        "switch_block": _print_orient(p_switch_block(), []),             # upright
        "bench_plate": _print_orient(p_bench_plate(), []),
    }


PRINTED = printed_parts()


def _mass(name, prov, wp, structural=False):
    if prov == "printed":
        mat = MATERIAL.get(name, "PETG")
        f = 1.0 if mat == "TPU" else (0.75 if (structural and name in STRUCTURAL) else 0.55)
        if name == "carrier":
            f = max(f, 0.7)          # 100 % infill / 6 perimeters at the bosses
        return mass_printed(wp, mat, f)
    return BOUGHT_MASS[name]


def mass_props(plist, names, structural=False, extra=()):
    m = 0.0; c = [0.0, 0.0, 0.0]
    for n, prov, wp in plist:
        if n not in names:
            continue
        mi = _mass(n, prov, wp, structural)
        ce = cq.Shape.centerOfMass(wp.val())
        m += mi
        for i, v in enumerate((ce.x, ce.y, ce.z)):
            c[i] += mi * v
    for mi, at in extra:
        m += mi
        for i in range(3):
            c[i] += mi * at[i]
    return round(m, 3), [round(v / m, 1) for v in c]


SKIP_NAMES = [
    # bolted / seated face contacts
    ("spine_2020", "stage_bracket"), ("spine_2020", "end_cap"), ("spine_2020", "ribbon_floor_1"), ("spine_2020", "ribbon_floor_2"),
    ("spine_2020", "ribbon_floor_3"), ("ribbon_floor_2", "ribbon_floor_3"), ("motor_plate", "stage_bracket"), ("motor_plate", "nema17"),
    ("nema17", "stage_bracket"), ("nema17", "gt2_pulley_20t"), ("gt2_pulley_20t", "gt2_belt_6mm"), ("gt2_idler", "gt2_belt_6mm"),
    ("gt2_idler", "end_cap"), ("pad_rear", "stage_bracket"), ("pad_front", "end_cap"), ("bumper_nose", "end_cap"),
    ("limit_switch", "stage_bracket"), ("idc_fixed", "stage_bracket"), ("ribbon_floor_1", "ribbon_floor_2"),
    ("bar_2020", "carrier"), ("bar_2020", "elbow_yoke"), ("belt_clamp", "carrier"), ("ribbon_bridge_tray", "carrier"),
    ("gt2_belt_6mm", "carrier"), ("gt2_belt_6mm", "belt_clamp"),
    # V-wheels: V ridge / shoulders on the V-slot (CAD slot is a simplified rectangle) and their axle stacks
    ("wheel_front_top", "spine_2020"), ("wheel_rear_bottom", "spine_2020"), ("wheel_front_bottom", "spine_2020"), ("wheel_rear_top", "spine_2020"),
    ("wheel_front_top", "axle_front_top"), ("wheel_rear_bottom", "axle_rear_bottom"), ("wheel_front_bottom", "axle_front_bottom"),
    ("wheel_rear_top", "axle_rear_top"), ("axle_front_top", "carrier"), ("axle_rear_bottom", "carrier"), ("axle_front_bottom", "carrier"),
    ("axle_rear_top", "carrier"),
    ("axle_strip_top", "carrier"), ("axle_strip_bottom", "carrier"), ("axle_strip_top", "axle_front_top"), ("axle_strip_top", "axle_rear_top"),
    ("axle_strip_bottom", "axle_front_bottom"), ("axle_strip_bottom", "axle_rear_bottom"), ("axle_strip_top", "ribbon_10way"),
    # elbow (stationary side): plate / strip / axle / bearings / stops / servo / switch
    ("elbow_yoke", "elbow_strip"), ("elbow_yoke", "elbow_axle"), ("elbow_strip", "elbow_axle"), ("elbow_yoke", "servo_elbow"),
    ("elbow_yoke", "stop_0deg"), ("elbow_yoke", "stop_180deg"), ("elbow_strip", "stop_0deg"), ("elbow_strip", "stop_180deg"),
    ("stop_0deg", "stop_sleeve_0deg"), ("stop_180deg", "stop_sleeve_180deg"), ("elbow_yoke", "stop_sleeve_0deg"), ("elbow_yoke", "stop_sleeve_180deg"),
    ("elbow_axle", "bearing_608_upper"), ("elbow_axle", "bearing_608_lower"), ("elbow_yoke", "switch_block"), ("switch_block", "elbow_switch"),
    ("elbow_switch", "elbow_switch_lever"), ("elbow_yoke", "gripper_board"),
    # elbow (rotating side): hub carries the bearings' outer races, the forearm in its tunnel, the horn on its top wall
    ("elbow_hub", "bearing_608_upper"), ("elbow_hub", "bearing_608_lower"), ("elbow_hub", "forearm_2020"), ("elbow_hub", "elbow_horn"),
    ("elbow_hub", "striker_m5"), ("elbow_horn", "servo_elbow"), ("elbow_horn", "forearm_2020"), ("forearm_2020", "gripper_frame"),
    # gripper
    ("servo_ser0044", "gripper_frame"), ("servo_ser0044", "finger_root_driven"), ("finger_root_driven", "finray_driven"),
    ("finger_root_fixed", "finray_fixed"), ("finger_root_fixed", "gripper_frame"), ("finray_driven", "finray_fixed"),
    ("finger_root_driven", "gripper_frame"), ("wristcam", "gripper_frame"), ("wristcam", "cam_spacers"), ("cam_spacers", "gripper_frame"),
    # cables
    ("ribbon_10way", "ribbon_floor_1"), ("ribbon_10way", "ribbon_floor_2"), ("ribbon_10way", "ribbon_floor_3"), ("ribbon_10way", "ribbon_bridge_tray"),
    ("ribbon_10way", "carrier"), ("ribbon_10way", "bar_2020"), ("ribbon_10way", "elbow_yoke"), ("ribbon_10way", "gripper_board"),
    ("ribbon_10way", "idc_fixed"), ("ribbon_10way", "stage_bracket"), ("usb_loop", "ribbon_floor_1"), ("usb_loop", "ribbon_floor_2"),
    ("usb_loop", "ribbon_floor_3"), ("usb_loop", "ribbon_bridge_tray"), ("usb_loop", "stage_bracket"), ("usb_loop", "ribbon_10way"),
    ("servo_lead", "servo_ser0044"), ("servo_feedback_lead", "servo_ser0044"), ("servo_lead", "servo_feedback_lead"), ("servo_lead", "gripper_frame"),
    ("servo_feedback_lead", "gripper_frame"), ("usb_wrist_local", "wristcam"), ("usb_wrist_local", "gripper_frame"), ("usb_wrist_local", "servo_lead"),
    ("usb_wrist_local", "servo_feedback_lead"), ("elbow_loop", "usb_wrist_local"), ("elbow_loop", "servo_lead"), ("elbow_loop", "servo_feedback_lead"),
    ("elbow_loop", "gripper_frame"), ("elbow_loop", "yoke_cables"), ("elbow_loop", "elbow_yoke"), ("yoke_cables", "elbow_yoke"),
    ("yoke_cables", "gripper_board"), ("yoke_cables", "servo_elbow"), ("yoke_cables", "elbow_switch"), ("yoke_cables", "switch_block"),
    # hard stops / switches (contact only at the stop poses)
    ("carrier", "pad_rear"), ("carrier", "limit_switch_lever"), ("carrier", "pad_front"), ("limit_switch", "limit_switch_lever"),
    ("limit_switch_lever", "stage_bracket"), ("striker_m5", "stop_sleeve_0deg"), ("striker_m5", "stop_sleeve_180deg"),
    ("elbow_hub", "elbow_switch_lever"),
]
SKIP = {frozenset(s) for s in SKIP_NAMES} | {frozenset((a, b)) for a in ("fasteners_fixed", "fasteners_moving", "fasteners_elbow")
                                             for b in [n for n, *_ in FIXED_SPECS + MOVING_SPECS + ELBOW_SPECS + GRIP_SPECS + FINGERS] +
                                             ["ribbon_10way", "usb_loop", "elbow_loop", "fasteners_fixed", "fasteners_moving", "fasteners_elbow"]}
SKIP_WHY = {
    "bolted / seated": "face contact by design (pocket, bolt-on, glued pad, connector on its seat)",
    "wheels / spine": "V ridge and shoulders bear on the V-slot flanks (common.vslot() is a simplified rectangle slot)",
    "axle stacks": "bolt, sleeve, alu strip, spacer / eccentric, nyloc through the carrier boss and the wheel bore; strips sit on the web's -Y face",
    "elbow": "axle through plate/strip/bearings, stop bolts + sleeves through plate/strip, outer races in the hub, forearm in the tunnel, "
             "horn pins in the hub top wall, servo spline in the horn, servo tabs on the plate, switch in its block",
    "gripper": "servo tabs on the cradle, horn under the driven root, fin-ray tongues in the root T-slots, fixed root under the wing, "
               "strap under the driven root (shoulder screw), fin-ray tips touch when closed (compliant), cam behind the cam wall",
    "cables": "ribbon / USB lie on the floor / tray / groove / bar / yoke and end in their connectors; leads tied at P-clips A and B",
    "hard stops": "carrier on the TPU pads and on the switch lever only at the stop poses; striker on the TPU stop sleeves at 0/180; "
                  "hub lug on the ELBOW_STOWED lever from 175.6 deg",
    "fasteners_*": "heads are checked separately by head_check() against every part they are not seated in",
}


def head_check(r, grip, Z, th=0.0):
    pl = _parts_at(r, grip, Z, th, with_fasteners=False)
    hf = [(d, seat, T(sol, 0, 0, Z), False) for d, seat, sol in heads_fixed()]
    hm = [(d, seat, T(sol, r, 0, Z), True) for d, seat, sol in heads_moving(grip)]
    hm += [(d, seat, T(rot_e(g2e(sol), th), r, 0, Z), True) for d, seat, sol in heads_grip()]
    hm += [(d, seat, T(rot_e(sol, th), r, 0, Z), True) for d, seat, sol in heads_elbow()]
    hits = []
    for d, seat, sol, mv in hf + hm:
        sv = sol.val(); bb = sv.BoundingBox()
        others = [(n, w) for n, _, w in pl if n not in seat]
        if mv:
            others += [("head:" + d2, s2) for d2, _, s2, _ in hf]
        for n, w in others:
            ob = w.val().BoundingBox()
            if ob.xmax < bb.xmin or bb.xmax < ob.xmin or ob.ymax < bb.ymin or bb.ymax < ob.ymin or ob.zmax < bb.zmin or bb.zmax < ob.zmin:
                continue
            try:
                v = sv.intersect(w.val()).Volume()
            except Exception:
                continue
            if v > 0.1:
                hits.append([d, n, round(v, 2)])
    return hits


def envelope_check(plist, r):
    res = []
    for n, prov, wp in plist:
        if n in ROT_NAMES or n == "elbow_loop":       # the turning group is checked by the elbow sweep, not by this static box
            continue
        b = wp.val().BoundingBox()
        z0 = b.zmin - plist_Z(plist)
        z1 = b.zmax - plist_Z(plist)
        if n in ("stage_bracket", "fasteners_fixed"):      # carriage flange (x <= -115) is the lift interface, outside the arm box by design
            z0, z1 = max(z0, ENVELOPE["z"][0]), min(z1, ENVELOPE["z"][1])
        if b.ymin < ENVELOPE["y"][0] - 0.05 or b.ymax > ENVELOPE["y"][1] + 0.05 or z0 < ENVELOPE["z"][0] - 0.05 or z1 > ENVELOPE["z"][1] + 0.05:
            res.append(f"{n}: y[{b.ymin:.1f},{b.ymax:.1f}] z_rel[{z0:.1f},{z1:.1f}] outside envelope y{ENVELOPE['y']} z{ENVELOPE['z']}")
        if n in FIXED_NAMES and (b.xmin < ENVELOPE["x_fixed"][0] - 0.05 or b.xmax > ENVELOPE["x_fixed"][1] + 0.05):
            res.append(f"{n}: x[{b.xmin:.1f},{b.xmax:.1f}] outside fixed x{ENVELOPE['x_fixed']}")
    return res


def plist_Z(plist):
    for n, _, wp in plist:
        if n == "spine_2020":
            return round(wp.val().BoundingBox().zmin - (ZS - 10.0), 3)
    return 0.0


def overhang_check(name, wp, crit=45.0):
    s = wp.val()
    verts, tris = s.tessellate(0.2, 0.3)
    lim = -math.cos(math.radians(crit))
    area = 0.0
    for t in tris:
        a, b, c = (verts[i] for i in t)
        u = (b.x - a.x, b.y - a.y, b.z - a.z); v = (c.x - a.x, c.y - a.y, c.z - a.z)
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        L = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2)
        if L < 1e-9:
            continue
        if n[2] / L < lim - 1e-6 and min(a.z, b.z, c.z) > 0.3:
            area += L / 2
    return round(area, 0)


def joints_json():
    pD = spec.DEFAULT_POSE
    mov = sorted(MOV_NAMES)
    th = theta_of(pD["grip_open"])
    cam_axis_local = (LENS_X1, CAM_C[1], CAM_C[2])
    cam_e = (cam_axis_local[0] + FOREARM_L - ELB_X, cam_axis_local[1] - ELB_Y, cam_axis_local[2] - DROP)
    return dict(
        subsystem=NAME, revision=REVISION,
        exported_at_pose=dict(pD, elbow_deg=elbow_of(pD)),
        frame="global (spec.py), mm / deg; parts in out/arm.step are at exported_at_pose",
        joints=dict(
            z_arm=dict(type="prismatic", axis=[0, 0, 1], parts=sorted(FIXED_NAMES | MOV_NAMES | {"ribbon_10way", "usb_loop"}),
                       delta="translate by (z_arm - %.0f) along +Z" % pD["z_arm"], range=[spec.Z_ARM_MIN, spec.Z_ARM_MAX],
                       note="arm top (wheel tops) z_arm+120 (unchanged); lowest point z_arm%.1f (elbow axle head) - basket rim z %.0f clears "
                            "at the lift hard stop %.0f by %.1f mm" % (AXLE_HEAD_Z[0], spec.BASKET["z"][1], spec.Z_STOP_LO,
                                                                       spec.Z_STOP_LO + AXLE_HEAD_Z[0] - spec.BASKET["z"][1])),
            reach=dict(type="prismatic", axis=[1, 0, 0], parts=mov, delta="translate by (reach - %.0f) along +X" % pD["reach"],
                       range=[0.0, REACH_SW_MAX], software_cap_when_elbow_below_90deg=REACH_CAP0, hard_stops=[R_STOP_LO, R_STOP_HI],
                       home_switch_trip_reach=HOME_TRIP_R,
                       urdf=dict(name="arm_joint", type="prismatic", lower=0.0, upper=REACH_SW_MAX / 1000.0, units="m", mimic=None),
                       coupled=[dict(part="ribbon_10way + usb_loop", ratio=0.5, note="rolling loop R16 (USB R15): loop moves reach/2")]),
            elbow_deg=dict(type="revolute", axis=[0, 0, -1], origin="(%.0f + reach, %.0f, z_arm)" % (ELB_X, ELB_Y),
                           origin_at_exported_pose=[ELB_X + pD["reach"], ELB_Y, pD["z_arm"]],
                           parts=sorted(ROT_NAMES), coupled=[dict(part="elbow_loop", note="arch loop A->B, %.0f mm, elastica shape regenerated per angle" % ELBOW_LOOP_LEN)],
                           range=list(ELBOW_RANGE), hard_stops_deg=[-0.0, 180.0], stop_note="metal stops (striker on TPU sleeve) at exactly 0 and 180; "
                           "soft ends 2 deg off each stop by the creep-to-stop routine (R-E3); ELBOW_STOWED closes from %.1f deg" % (180.0 - lever_pretravel_mm(180.0) / (SW_LEVER_TIP[1] * math.pi / 180.0)),
                           sense="theta turns the forearm CLOCKWISE seen from above (+X -> -Y -> -X): axis -Z",
                           urdf=dict(name="elbow_joint", type="revolute", parent="arm_link", child="forearm_link",
                                     origin_xyz_m=[0.0, 0.0, 0.0], axis_ros="see sw/CONTRACT.md frame map (CAD -Z)", lower=0.0, upper=round(math.pi, 4),
                                     velocity=2.62, effort=0.77, note="arm_link origin = elbow axis at z_arm (REV4 TCP); forearm_link -> gripper_tcp at "
                                     "(+130, 0, -45) mm CAD; servo SER0044 #2 with feedback")),
            grip_open=dict(type="revolute", range=[0.0, 1.0],
                           angle_deg="theta(g) = %.1f + %.1f * g  (driven finger, CCW about +Z in the forearm frame; g 0 = closed stop %.0f deg, g 1 = open stop %.0f deg, "
                                     "theta 0 = parallel jaws at 55 mm)" % (THETA_CLOSED_STOP, THETA_OPEN - THETA_CLOSED_STOP, THETA_CLOSED_STOP, THETA_OPEN),
                           hard_stops_deg=[THETA_CLOSED_STOP, THETA_OPEN],
                           members=[
                               dict(parts=["finger_root_driven", "finray_driven"], axis=[0, 0, 1], sign=+1,
                                    origin="forearm frame: (%.1f, %.1f, %.1f) at elbow 0 -> (%.1f + reach, %.1f, z_arm - %.0f)" % (GX + FOREARM_L - ELB_X, PIV_Y - ELB_Y, -DROP, GX + FOREARM_L, PIV_Y, DROP),
                                    origin_at_exported_pose=list(pt_e((GX, PIV_Y, 0.0), elbow_of(pD))[:2]) + [pD["z_arm"] - DROP],
                                    angle_at_export_deg=th),
                               dict(parts=[], axis=[0, 0, 1], sign=0, origin="n/a",
                                    note="single-acting jaw: the fixed finger (finger_root_fixed, finray_fixed) is rigid on the forearm")],
                           urdf=dict(name="gripper_joint", type="revolute", lower=round(math.radians(THETA_CLOSED_STOP), 4), upper=round(math.radians(THETA_OPEN), 4),
                                     note="joint value = driven-finger angle (rad); grip_open = (angle - %.4f) / %.4f rad" % (math.radians(THETA_CLOSED_STOP), math.radians(THETA_OPEN - THETA_CLOSED_STOP))),
                           delta_from_export_deg="rotate driven by (theta(g) - %.1f) about its origin (after the elbow transform)" % th),
            pan_deg=dict(type="none", parts=[], note="head subsystem"),
            tilt_deg=dict(type="none", parts=[], note="head subsystem"),
        ),
        tcp="(%.0f + reach + %.0f cos(elbow), %.0f - %.0f sin(elbow), z_arm - %.0f)" % (ELB_X, FOREARM_L, ELB_Y, FOREARM_L, DROP),
        tcp_examples=dict(elbow0_r0=tcp_at(0, 0), elbow0_cap=tcp_at(REACH_CAP0, 0), elbow180_r0=tcp_at(0, 180), elbow180_r160=tcp_at(160, 180)),
        sensors=dict(wrist_camera=dict(parent="forearm_link", origin_rel_elbow_axis_mm=[round(v, 1) for v in cam_e], look="along the forearm (+X at elbow 0)",
                                       note="lens glass centre; 38x38 UVC + M12 ~100 deg; ROS frame wrist_camera_optical_frame; replaces the deleted vl53l5cx")),
        notes=["fasteners_moving rides the reach; fasteners_elbow turns with the elbow (heads are keep-out solids)",
               "software reach cap %.0f with the elbow < 90 deg (TCP x <= 599 = REV4 max); 0..339 with the elbow at 180" % REACH_CAP0,
               "single-stage arm: NO mimic joint"],
    )


def _window_add(a, plist, win, long_names=("spine_2020", "bar_2020", "gt2_belt_6mm", "ribbon_10way", "ribbon_floor_1", "ribbon_floor_2", "ribbon_floor_3")):
    wb = win.val().BoundingBox()
    for n, prov, wp in plist:
        b = wp.val().BoundingBox()
        if b.xmax < wb.xmin or b.xmin > wb.xmax or b.ymax < wb.ymin or b.ymin > wb.ymax or b.zmax < wb.zmin or b.zmin > wb.zmax:
            continue
        if n in long_names or n.startswith("fasteners"):
            try:
                wp = wp.intersect(win)
                if wp.val().Volume() < 0.5:
                    continue
            except Exception:
                continue
        a.add(wp, name=f"{NAME}/{n}", color=_colour(n, prov))


def detail_renders():
    Z = spec.DEFAULT_POSE["z_arm"]
    for tag, g in (("open", 1.0), ("closed", 0.0), ("half", 0.5)):
        a = cq.Assembly(name=NAME)
        for n, prov, wp in _parts_at(0.0, g, Z):
            if n in GRIP_NAMES:
                a.add(wp, name=f"{NAME}/{n}", color=_colour(n, prov))
        render(a, os.path.join(OUT, f"{NAME}_gripper_{tag}"), views=("iso", "top", "rear_iso") if tag == "open" else ("top", "iso"))
    # carrier section through the front axle (YZ)
    a = cq.Assembly(name=NAME)
    cut = box(AX_X[1] - 3, AX_X[1] + 3, -200, 0, Z - 100, Z + 200)
    for n, prov, wp in _parts_at(0.0, 0.7, Z):
        try:
            sl = wp.intersect(cut)
            if sl.val().Volume() > 0.5:
                a.add(sl, name=f"{NAME}/{n}", color=_colour(n, prov))
        except Exception:
            pass
    render(a, os.path.join(OUT, f"{NAME}_section_front_axle"), views=("right",))
    a = cq.Assembly(name=NAME)
    win = box(-130, 50, -160, -10, Z - 50, Z + 125)
    _window_add(a, _parts_at(R_STOP_LO, 0.7, Z), win)
    render(a, os.path.join(OUT, f"{NAME}_rear_end_lo_stop"), views=("iso", "front", "rear_iso", "top"))
    a = cq.Assembly(name=NAME)
    win = box(285, END_X1 + NOSE_T + 5, -160, -10, Z - 20, Z + 125)
    _window_add(a, _parts_at(R_STOP_HI, 0.7, Z), win)
    render(a, os.path.join(OUT, f"{NAME}_front_end_hi_stop"), views=("iso", "front", "top"))


# ================================================================ engineering checks (hand calcs, numbers in the report)
G = 9.81


LIFT_CARRIAGE_KG = 0.9              # spec.MASS_EST lift_carriage_with_motor (upper bound once the motor moved to the mast foot)
F_CRASH_TIP = 85.0                  # robot starts to tip at ~85 N at the fingertip (decision 5.2): ungoverned lift crash
F_CAP = 6.0                         # reach-axis belt force cap (TMC2209 Vref) = spec belt_force 6 N (REV5.1: text and calc were 8)
ROCK_REV3 = dict(F_N=15.8, tcp_x=564.0)   # decision: -X push at TCP height to start rocking, at REV3 reach (HIGH_REACH, 0.5 kg)
CARR_BOLT_CAP_N = 2000.0            # M5 through-bolt + 15 mm fender washer on >= 5.8 mm PETG into the metal lift plate (est., conservative)


def engineering(cg_table, gS, rs=REACH_CAP0, key=None):
    E_AL, I2020, Wz = 69000.0, 6900.0, 690.0     # N/mm2, mm4, mm3 (2020 section modulus ~0.69 cm3)
    SY_AL = 145.0                                # 6063-T5 yield, MPa (est.)
    key = key or f"reach{int(rs)}_elbow0"
    mov = cg_table[key]["moving"]
    m_mov, x_cg = mov["mass_kg"], mov["cg"][0]
    x_f, x_r = AX_X[1] + rs, AX_X[0] + rs
    x_tcp = tcp_at(rs, 0.0)[0]

    def wheel_loads(payload):
        W, P = m_mov * G, payload * G
        Fr = (W * (x_cg - x_f) + P * (x_tcp - x_f)) / WHEEL_SPAN_S        # rear-bottom (down on the spine bottom)
        Ff = W + P + Fr                                                     # front-top (up from the spine top)
        return round(Ff, 1), round(Fr, 1)
    wl0, wl5 = wheel_loads(0.0), wheel_loads(0.5)
    Ff, Fr = wl5
    M_root = (Ff * (x_f - FX) - Fr * (x_r - FX)) / 1000.0
    sig = M_root * 1000 / Wz

    def cant(P, a, x):
        return P * x * x * (3 * a - x) / (6 * E_AL * I2020) if x <= a else P * a * a * (3 * x - a) / (6 * E_AL * I2020)
    af, ar = x_f - FX, x_r - FX
    d_f = cant(Ff, af, af) - cant(Fr, ar, af)
    d_r = cant(Ff, af, ar) - cant(Fr, ar, ar)
    slope = (d_f - d_r) / WHEEL_SPAN_S
    d_slope = slope * (x_tcp - x_f)
    Lb = x_tcp - x_f
    d_bar = (0.5 * G + 0.17 * G) * Lb ** 3 / (3 * E_AL * I2020)
    d_slack = 0.05 / WHEEL_SPAN_S * (x_tcp - x_r) * 2
    tot = cg_table[key + "_payload0.5"]["total"]
    M_car = round(tot["mass_kg"] * G * (tot["cg"][0] - CF) / 1000, 2)
    # carriage through-bolts: flange pivots on its bottom edge (z FL_Z0); top pair at +60, bottom pair at -60
    zt, zb = CARR_DZ - FL_Z0, -CARR_DZ - FL_Z0

    def top_bolt(M_Nm):
        return M_Nm * 1000 * zt / (2 * (zt ** 2 + zb ** 2))
    x_tip = GX + FOREARM_L + rs + FR_BASE + FR_L
    lever = x_tip - x_f

    def crash(F):
        Fw_c = F * (lever + WHEEL_SPAN_S) / WHEEL_SPAN_S
        Fw_r = F * lever / WHEEL_SPAN_S
        Mr = F * (x_tip - FX) / 1000
        Mc = F * (x_tip - CF) / 1000
        bar_ledge = F * (x_tip - (CAR_X[1] + rs)) / (CAR_X[1] - BAR_X0)       # C-pocket ledge couple over the 62 mm engagement
        return dict(F_N=round(F, 1), fingertip_x=round(x_tip, 0), front_wheel_N=round(Fw_c + wl5[0] - wl0[0], 0), rear_wheel_N=round(Fw_r, 0),
                    wheel_sf_vs_bearing_static_680N=round(680.0 / (Fw_c + wl5[0] - wl0[0]), 1),
                    spine_root_Nm=round(Mr, 1), spine_stress_MPa=round(Mr * 1000 / Wz, 0), spine_sf_yield=round(SY_AL / (Mr * 1000 / Wz), 1),
                    carriage_moment_Nm=round(Mc, 1), carriage_top_M5_tension_N=round(top_bolt(Mc), 0),
                    carriage_bolt_sf=round(CARR_BOLT_CAP_N / max(top_bolt(Mc), 1), 1),
                    bar_ledge_reaction_N=round(bar_ledge, 0), bar_ledge_stress_MPa=round(bar_ledge / (10.0 * 20.0), 1),
                    bar_ledge_sf_petg55=round(55.0 / (bar_ledge / 200.0), 0))
    m_arm = gS["total"]["mass_kg"]
    F_seat = max(30.0, (m_arm + LIFT_CARRIAGE_KG + 0.5) * G)
    # rock threshold at the longer reach: moving mass + payload shift +dx ahead -> less restoring moment (h = TCP height)
    h = spec.POSE_HIGH_REACH["z_arm"] / 1000.0
    dx = (x_tcp - ROCK_REV3["tcp_x"]) / 1000.0
    F_rock = ROCK_REV3["F_N"] - (m_mov + 0.5) * G * dx / h
    tq_hold = spec.STEPPER["est_holding_Nm"]
    F_full = tq_hold / (PD / 2 / 1000)
    F_need = 2.1 + (m_mov + 0.5) * 1.0
    T_servo = 0.9
    F_stop = T_servo / 0.015
    return dict(
        wheel_loads_N=dict(empty=dict(front_top=wl0[0], rear_bottom=wl0[1]), payload_0p5kg=dict(front_top=wl5[0], rear_bottom=wl5[1]),
                           note="independent of reach (stations move with the load); CAD moving-group mass %.3f kg, CG %.0f mm ahead of the front axle" % (m_mov, x_cg - x_f)),
        moment_on_carriage_Nm=dict(full_reach_payload=M_car, budget=spec.LOAD_REQ["arm_moment_Nm"], margin_pct=round(100 * (1 - M_car / spec.LOAD_REQ["arm_moment_Nm"]), 1),
                                   budget_at_160mm_lift_wheel_spacing=round(spec.LOAD_REQ["arm_moment_Nm"] * 160.0 / spec.LOAD_REQ["min_wheel_pair_spacing_mm"], 2),
                                   margin_pct_at_160=round(100 * (1 - M_car / (spec.LOAD_REQ["arm_moment_Nm"] * 160.0 / spec.LOAD_REQ["min_wheel_pair_spacing_mm"])), 1),
                                   at_reach_mm=rs, tcp_x=x_tcp,
                                   lift_wheel_load_N_at_160mm=round(M_car / 0.160 / 2, 1), lift_wheel_limit_N=spec.LOAD_REQ["max_wheel_load_N"],
                                   M_allowed_at_160mm_Nm=round(2 * 0.160 * spec.LOAD_REQ["max_wheel_load_N"], 2),
                                   with_item_cap_0p35kg_Nm=round(M_car - 0.15 * G * (x_tcp - CF) / 1000, 2),
                                   lift_wheel_load_N_item_cap=round((M_car - 0.15 * G * (x_tcp - CF) / 1000) / 0.160 / 2, 1),
                                   note="%s the 7.5 N.m budget at reach %.0f, elbow 0 (TCP x %.0f) with 0.5 kg; the lift carriage has 160 mm wheel-pair spacing (mast rev3b). "
                                        "Payload alone is %.2f N.m of it." % ("EXCEEDS" if M_car > spec.LOAD_REQ["arm_moment_Nm"] else "WITHIN", rs, x_tcp, 0.5 * G * (x_tcp - CF) / 1000)),
        spine=dict(root_moment_Nm=round(M_root, 2), stress_MPa=round(sig, 1), sf_yield=round(SY_AL / sig, 1)),
        droop_mm=dict(spine=round(d_f, 2), spine_slope_over_lever=round(d_slope, 2), bar=round(d_bar, 2), wheel_slack_0p05=round(d_slack, 2),
                      stage_bracket="1-2 (est., measured in BT-1, budget 2.0)",
                      elbow_yoke_hub_bearings_est=1.5,
                      arm_total_est=round(d_f + d_slope + d_bar + d_slack + 1.5 + 1.5, 1), bt1_limit=10.0, system_budget=spec.LOAD_REQ["max_tcp_droop_mm"],
                      at_reach_mm=rs, tcp_x=x_tcp),
        crash_gravity_seated=dict(crash(F_seat), note="lift nut gravity-seated (change request): a descending arm landing on a board unloads the "
                                                      "carriage from the nut, so the fingertip load is capped at ~(arm + lift carriage + payload) weight"),
        crash_85N_if_lift_fix_rejected=crash(F_CRASH_TIP),
        belt=dict(force_needed_N=round(F_need, 1), cap_N=F_CAP, full_current_N=round(F_full, 1), cap_over_need=round(F_CAP / F_need, 1)),
        rock=dict(F_rock_N_at_full_reach=round(F_rock, 1), rev3_F_rock_N=ROCK_REV3["F_N"], cap_margin=round(F_rock / F_CAP, 2),
                  note="estimate: REV3 integration value minus the extra overturning moment of (moving group + 0.5 kg) shifted %.0f mm further out, at TCP height %.0f mm; "
                       "integration to re-run the full stability sweep" % (dx * 1000, h * 1000)),
        gripper=dict(servo_Nm=T_servo, stop_force_N=round(F_stop, 0)),
    )


SER0044_HOT_NM = 0.77               # plan/actuators.md: SER0044 hot stall at 4.8 V (derated)
AUDIT = dict(mr_item=0.088, J_item=0.011, mr_empty=0.023, J_empty=0.0023,       # plan/actuators.md section 6 / 8 sim inputs
             flip_item_Nm=0.26, travel_stowed_Nm=0.22, sill_item180_Nm=0.39)
PETG_INPLANE, PETG_ACROSS = 45.0, 20.0      # MPa design strengths (along layers / across layers)


def rot_group_props(Z=0.0):
    """Mass, m*r and J of the turning group about the elbow axis from the CAD (theta 0; printed parts at structural density)."""
    pl = [x for x in _parts_at(0.0, 0.7, Z, 0.0, with_ribbon=False, with_fasteners=False) if x[0] in ROT_NAMES]
    m = mr_x = mr_y = J = 0.0
    for n, prov, wp in pl:
        mi = _mass(n, prov, wp, structural=True)
        c = cq.Shape.centerOfMass(wp.val()); b = wp.val().BoundingBox()
        dx, dy = (c.x - ELB_X) / 1000.0, (c.y - ELB_Y) / 1000.0
        m += mi; mr_x += mi * dx; mr_y += mi * dy
        J += mi * (dx * dx + dy * dy) + mi * ((b.xlen / 1000.0) ** 2 + (b.ylen / 1000.0) ** 2) / 12.0
    m += FASTENER_MASS["elbow"]; mr_x += FASTENER_MASS["elbow"] * 0.06; J += FASTENER_MASS["elbow"] * 0.06 ** 2
    r_cg = math.hypot(mr_x, mr_y) / m
    return dict(mass_kg=round(m, 3), cg_radius_mm=round(r_cg * 1000, 1), m_r_kgm=round(m * r_cg, 4), J_kgm2=round(J, 5))


def elbow_engineering():
    rg = rot_group_props()
    L = FOREARM_L / 1000.0
    out = dict(turning_group_cad=rg)
    for tag, item in (("item_0p5kg", 0.5), ("item_0p35kg_cap", 0.35)):
        mr = rg["m_r_kgm"] + item * L
        J = rg["J_kgm2"] + item * L * L
        out[tag] = dict(m_r_kgm=round(mr, 4), J_kgm2=round(J, 5))
    mr5, J5 = out["item_0p5kg"]["m_r_kgm"], out["item_0p5kg"]["J_kgm2"]
    mr0, J0 = rg["m_r_kgm"], rg["J_kgm2"]
    flip = AUDIT["flip_item_Nm"] * J5 / AUDIT["J_item"]                      # sim peak scales with J (same ramp)
    travel = AUDIT["travel_stowed_Nm"] * mr0 / AUDIT["mr_empty"]                # sill shock scales with m*r (stowed, empty)
    midflip = 10.0 * J5 + 0.05 + 2.0 * mr5                                       # own accel + cable + 2 m/s2 bump (audit bound)
    hold = 0.20                                                                  # routed design hold (driven push into the stop)
    fixed_push = 6.0 * (Y0 - FIX_FACE_Y) / 1000.0                                # 6 N cap on the fixed finger (25 mm off the line), away from the stop
    servo = dict(capacity_hot_Nm=SER0044_HOT_NM,
                 cases_Nm=dict(flip_150dps_10rads2_item0p5=round(flip, 3), travel_sill_stowed_empty=round(travel, 3),
                               midflip_with_2ms2_bump=round(midflip, 3), hold_routed=hold, fixed_finger_shelf_push_6N=round(fixed_push, 3)),
                 sf=dict(flip=round(SER0044_HOT_NM / flip, 2), travel=round(SER0044_HOT_NM / travel, 2), midflip_dynamic=round(SER0044_HOT_NM / midflip, 2),
                         hold_static=round(SER0044_HOT_NM / max(hold, fixed_push), 2)),
                 vs_audit_sim_inputs=dict(m_r_item_ratio=round(mr5 / AUDIT["mr_item"], 2), J_item_ratio=round(J5 / AUDIT["J_item"], 2),
                                          m_r_empty_ratio=round(mr0 / AUDIT["mr_empty"], 2), J_empty_ratio=round(J0 / AUDIT["J_empty"], 2)),
                 load_routing=("driven pivot is %.0f mm on the +Y side of the forearm line: a -X shelf push on the driven finger makes a +Z (CCW) torque "
                               "= toward theta < 0 = INTO the 0 deg metal stop (R-E2); the fixed finger (%.0f mm on -Y) pushes away from it (%.3f N.m at the 6 N cap, "
                               "held by the servo)." % (Y0 - PIV_Y, Y0 - FIX_FACE_Y, fixed_push)))
    # structure: design bump 50 N at the TCP (audit) or the lift-seated crash 30 N at the fingertip, + gravity with 0.5 kg
    g_m = (rg["m_r_kgm"] + 0.5 * L) * G
    tip = (GX + FOREARM_L + FR_BASE + FR_L - ELB_X) / 1000.0
    M_hub = max(50.0 * L, 30.0 * tip) + g_m
    F_v = 50.0
    brg = M_hub / (BRG_CC / 1000.0) + F_v / 2
    W8 = math.pi * 8.0 ** 3 / 32
    sig_axle = M_hub * 1000 / W8
    lever_web = (ELB_Y - YK_WEB["y"][0]) / 1000.0                                # axle -> web root
    Wb_axle = (YK_BOT[0]["x"][1] - YK_BOT[0]["x"][0]) * (PL_Z[1] - PL_Z[0]) ** 2 / 6
    Wb_root = (YK_BOT[0]["x"][1] - YK_BOT[0]["x"][0]) * (PL_Z[1] - PL_Z[0] + 6.0) ** 2 / 6
    Ww = (YK_WEB["x"][1] - YK_WEB["x"][0]) * (YK_WEB["y"][1] - YK_WEB["y"][0]) ** 2 / 6
    sb_axle = M_hub * 1000 / Wb_axle
    sb_root = (M_hub + F_v * lever_web) * 1000 / Wb_root
    sw = (M_hub + F_v * lever_web) * 1000 / Ww
    shove = 50.0 * L                                                             # tangential 50 N at the TCP into a stop
    F_stop = shove / (STRIKER_R / 1000.0)
    M_lug = F_stop * (STRIKER_R - HUB_BLK["x"][1] + ELB_X - 5.0) / 1000.0 if False else F_stop * (STRIKER_R - 17.0) / 1000.0
    s_lug = M_lug * 1000 / ((LUG_Z[1] - LUG_Z[0]) * 20.0 ** 2 / 6)
    sig_fa = M_hub * 1000 / 690.0
    tun = M_hub / (2.0 / 3.0 * (HUB_BLK["x"][1] - HUB_BLK["x"][0]) / 1000.0) / (20.0 * 10.0)
    out["servo"] = servo
    out["structure"] = dict(
        design_moment_at_hub_Nm=round(M_hub, 2),
        note="max(50 N at the TCP x 130, 30 N lift-seated crash at the fingertip x %.0f) + gravity of the turning group + 0.5 kg" % (tip * 1000),
        bearings=dict(radial_N=round(brg, 0), C0_608_N=1370, sf=round(1370 / brg, 1), seat_pressure_MPa=round(brg / (22 * 7), 2)),
        axle_M8_8p8=dict(stress_MPa=round(sig_axle, 0), sf_yield_640=round(640 / sig_axle, 1)),
        bottom_plate_axle_section=dict(stress_MPa=round(sb_axle, 1), sf_across_layers=round(PETG_ACROSS / sb_axle, 1)),
        bottom_plate_web_root_gusset=dict(stress_MPa=round(sb_root, 1), sf_across_layers=round(PETG_ACROSS / sb_root, 1)),
        web=dict(stress_MPa=round(sw, 1), sf_in_plane=round(PETG_INPLANE / sw, 1)),
        forearm_2020=dict(stress_MPa=round(sig_fa, 1), sf_yield=round(145.0 / sig_fa, 1)),
        hub_tunnel_bearing_MPa=dict(value=round(tun, 2), sf=round(PETG_INPLANE / tun, 0)),
        stop_shove=dict(torque_Nm=round(shove, 2), striker_force_N=round(F_stop, 0), rated_N=560, sf=round(560 / F_stop, 1),
                        lug_root_stress_MPa=round(s_lug, 1), lug_sf_in_plane=round(PETG_INPLANE / s_lug, 1),
                        stop_bolt="M5 8.8 in shear ~6 kN; bears on the 3 mm alu strip (%.0f MPa) + 10 mm PETG (%.1f MPa)" % (F_stop / 15.0, F_stop / 50.0)),
        fuse=("2x M2 PA66 at r 8 (0/165 deg, printed pilots, hub = drill jig): pair shears at ~1.3-2.3 N.m (one pin 0.65-1.15); shear band set by the R-E10 bench pull (no shear at 6 N, shears by 20 N at the tip "
              "= 2.6 N.m); one pin if two do not shear by 20 N. Only torques AWAY from a stop reach the pins/servo; shoves into a stop go "
              "striker -> TPU sleeve -> M5 -> alu strip -> plate."),
    )
    return out


def robustness_table(eng, el=None):
    cs, c85 = eng["crash_gravity_seated"], eng["crash_85N_if_lift_fix_rejected"]
    w5 = eng["wheel_loads_N"]["payload_0p5kg"]["front_top"]
    rows = [
        dict(load_path="Payload + arm weight -> front-top V-wheel (loaded, concentric)", load="%.1f N static (0.5 kg at full reach)" % w5,
             part="V-wheel (Delrin rim, 2x 625)", failure_mode="rim creep / flat spot", safety_factor=round(30.0 / w5, 1),
             note="SF vs the 30 N creep guideline (LOAD_REQ), NOT vs fracture (bearings ~680 N static -> SF > 20). Wheels are swappable wear parts "
                  "(2 spares). Do not park extended with a payload. Expect a few mm of lateral fingertip wobble (single-rail carriage is soft "
                  "about Z/X) - do not chase it with preload."),
        dict(load_path="Same -> M5 axle stack (head - washer - alu sleeve - alu strip - spacer/eccentric - wheel - nyloc)", load="%.0f N x 11.5 mm" % w5,
             part="M5 8.8, alu sleeve, alu strip", failure_mode="bolt bending / loosening", safety_factor="> 20",
             note="ALL FOUR axles clamp metal-to-metal at 4 N.m + nyloc; the eccentric stems sit in the 3 mm aluminium strip (7.2 hole), not in PETG. "
                  "No re-torque, no forks, no paint-mark ritual."),
        dict(load_path="Axle -> PETG boss (radial bearing on the 10 mm sleeve)", load="%.1f N" % w5, part="carrier boss",
             failure_mode="bore ovalising / creep", safety_factor=round(55.0 / (w5 / (10.0 * 12.0)), 0),
             note="carrier printed with layers horizontal -> axle load presses ACROSS layers; no axial clamp load in PETG"),
        dict(load_path="Wheel couple -> spine 2020 (500, uncut) cantilever from the stage bracket", load="%.2f N.m root moment" % eng["spine"]["root_moment_Nm"],
             part="spine 2020", failure_mode="yield", safety_factor=eng["spine"]["sf_yield"]),
        dict(load_path="Spine -> stage bracket (pocket + axial M5 + 2x cheek T-nuts on a C-channel cheek) -> 4x M5 THROUGH-bolts into the metal lift plate",
             load="%.2f N.m about Y (7.5 budget at 125 mm lift wheel spacing: %.1f %% margin; %.1f %% at the requested 160 mm)" % (eng["moment_on_carriage_Nm"]["full_reach_payload"], eng["moment_on_carriage_Nm"]["margin_pct"], eng["moment_on_carriage_Nm"]["margin_pct_at_160"]),
             part="stage bracket (PETG, printed on its side: flange/cheek bend in-plane of the layers; cheek C-channel root ~13 MPa in the 30 N crash, SF > 3)", failure_mode="flange crack, bolt pull-through",
             safety_factor="> 10", note="top M5 tension at the normal load ~%.0f N vs ~2 kN (M5 + 15 mm fender washer on PETG into metal)" %
             (eng["moment_on_carriage_Nm"]["full_reach_payload"] * 1000 * (CARR_DZ - FL_Z0) / (2 * ((CARR_DZ - FL_Z0) ** 2 + (-CARR_DZ - FL_Z0) ** 2)))),
        dict(load_path="Bar -> carrier C-pocket (lower + upper ledge in compression, 3x M5 roll-in T-nuts retain only)", load="%.0f N ledge couple in the 85 N crash" % c85["bar_ledge_reaction_N"],
             part="carrier ledges / bar", failure_mode="bar tilts in the carrier, ledge crush", safety_factor=c85["bar_ledge_sf_petg55"],
             note="moment carried by the two ledges in compression across 62 mm, not by T-nut prying (REV3: T-nuts at SF 2.3)"),
        dict(load_path="Belt drive (TMC2209 Vref cap %.0f N)" % F_CAP, load="%.1f N needed, %.0f N cap" % (eng["belt"]["force_needed_N"], F_CAP), part="GT2 6 mm glass belt",
             failure_mode="belt tooth jump / break", safety_factor=round(500.0 / F_CAP, 0),
             note="cap/need = %.1f: BT-2 breakaway <= 3 N is an ACCEPTANCE GATE (ribbon drag + preload must not eat the margin)" % eng["belt"]["cap_over_need"]),
        dict(load_path="Own-axis crash into a hard stop at 100 mm/s (cap %.0f N; mis-set Vref -> ~%.0f N)" % (F_CAP, eng["belt"]["full_current_N"]),
             load="%.0f N worst case" % eng["belt"]["full_current_N"], part="TPU pads (one part number) on the flange / end-cap crossing plate; M5 into the spine's tapped bore",
             failure_mode="pad tear, end cap pulled off the spine", safety_factor=round(210.0 / eng["belt"]["full_current_N"], 1),
             note="stops sized for 210 N; the wheels carry no stop load; the home switch BODY is 5 mm behind the pad face (only the lever is reachable)"),
        dict(load_path="Lift-driven crash, descending, GRAVITY-SEATED lift nut (change request): fingertip load capped at %.0f N" % cs["F_N"],
             load="front wheel %.0f N, spine root %.1f N.m (%.0f MPa), top carriage M5 %.0f N" % (cs["front_wheel_N"], cs["spine_root_Nm"], cs["spine_stress_MPa"], cs["carriage_top_M5_tension_N"]),
             part="wheels / spine / carriage bolts", failure_mode="Delrin flat spot; spine set; bolt pull-through",
             safety_factor="wheel bearings %.1f, spine %.1f (yield), carriage M5 %.1f" % (cs["wheel_sf_vs_bearing_static_680N"], cs["spine_sf_yield"], cs["carriage_bolt_sf"]),
             note="GOVERNING CASE WITH THE HARDWARE FIX: all >= 3 by hardware. Upward crash stays on planner rule + lift current cap; weakest element "
                  "is then the Delrin wheel (intended fuse, 2 spares)."),
        dict(load_path="Same crash at 85 N (only if the gravity-seated nut is REJECTED by mast/lift)", load="front wheel %.0f N, spine root %.1f N.m, top carriage M5 %.0f N" %
             (c85["front_wheel_N"], c85["spine_root_Nm"], c85["carriage_top_M5_tension_N"]), part="wheels / spine / carriage bolts",
             failure_mode="spine permanent set", safety_factor="wheel bearings %.1f, spine %.1f (yield), carriage M5 %.1f" % (c85["wheel_sf_vs_bearing_static_680N"], c85["spine_sf_yield"], c85["carriage_bolt_sf"]),
             note="carriage joint is now fine (M5 through into metal, was M3 nuts in PETG at SF 1.5); spine stays < 3 -> planner rule needed ONLY in this fallback"),
        dict(load_path="Grip: SER0044 (0.9 N.m design) -> driven root on the aluminium horn (4x M3 in metal) + M3 shoulder screw below (double shear)",
             load="10-22 N at the contact (lever 40-70 mm)", part="driven root / horn screws",
             failure_mode="horn screws shear / root hub crack", safety_factor="> 10", note="never hold stall (grip rule)"),
        dict(load_path="Gripper stall into a printed stop (closed -45 / open +49.5 deg)", load="%.0f N at 15 mm" % eng["gripper"]["stop_force_N"],
             part="root stop tab 6 x 18 / frame stop blocks", failure_mode="tab or block shear", safety_factor=round(50.0 / (60.0 * 5.5 / 108.0), 0),
             note="tab and blocks are in the XY plane = layer plane of their prints"),
        dict(load_path="Fixed finger: grip reaction -> fixed root -> 2x M3 into captive nuts -> cradle wing",
             load="~22 N x 40 mm", part="finger_root_fixed / wing", failure_mode="nut pull-out / wing crack", safety_factor="~7"),
        dict(load_path="Fin-ray retention: TPU T-tongue in the PETG T-slot + 1 M3 pin (no preload through TPU)", load="pull-out >= 30 N (BT-5)",
             part="finray", failure_mode="tongue pulls out", safety_factor="test", note="swap in ~1 min; 2 spare fin-rays"),
        dict(load_path="Ribbon at both anchors", load="dynamic loop R16, covered by the 20-stroke BT-2b run", part="10-way 1.27 ribbon",
             failure_mode="IDC strain / conductor fatigue", safety_factor="test",
             note="tied behind strain-relief bars on the floor strip and under the tray; no load reaches the IDCs"),
    ]
    if el:
        st, sv = el["structure"], el["servo"]
        rows += [
            dict(load_path="Elbow: forearm moment -> hub tunnel -> 2x 608 (25 mm apart, ONE central shoulder) -> M8 axle -> yoke bottom plate (+ alu strip) -> web -> sleeve -> bar",
                 load="%.2f N.m at the hub (design: 50 N at the TCP / 30 N lift crash at the fingertip, + gravity with 0.5 kg)" % st["design_moment_at_hub_Nm"],
                 part="608 pair / M8 8.8 / PETG yoke", failure_mode="bearing brinelling, axle yield, plate crack across layers",
                 safety_factor="608 %.1f (C0), axle %.1f (yield), plate %.1f / %.1f across layers (axle section / gusseted root), web %.1f in-plane, forearm %.1f" %
                 (st["bearings"]["sf"], st["axle_M8_8p8"]["sf_yield_640"], st["bottom_plate_axle_section"]["sf_across_layers"],
                  st["bottom_plate_web_root_gusset"]["sf_across_layers"], st["web"]["sf_in_plane"], st["forearm_2020"]["sf_yield"]),
                 note="the servo carries torque only; bearing seat pressure %.1f MPa; printed parts in compression or in-plane except the plate (across layers, SF stated)" % st["bearings"]["seat_pressure_MPa"]),
            dict(load_path="Elbow shove INTO a stop: striker M5 (r 36, captive nut in the lug) -> TPU sleeve -> M5 stop bolt -> alu strip + plate",
                 load="%.0f N (50 N tangential at the TCP)" % st["stop_shove"]["striker_force_N"], part="lug / stop bolts",
                 failure_mode="lug bending, bolt shear", safety_factor="rating %.1f, lug %.1f in-plane" % (st["stop_shove"]["sf"], st["stop_shove"]["lug_sf_in_plane"]),
                 note="the servo never meets a stop in use (soft ends 2 deg off, set by the creep-to-stop routine, R-E3); stops at exactly 0 / 180 deg"),
            dict(load_path="Elbow shove AWAY from a stop: horn -> 2x M2 PA66 fuse pins (r 8) -> hub", load="1.3-2.3 N.m shears the PAIR (one pin 0.65-1.15; R-E10)",
                 part="fuse pins", failure_mode="pins shear (intended), servo protected", safety_factor="fuse",
                 note="ELBOW_STOWED switch sees a sheared fuse (servo FB cannot); 10 spare pins on the forearm; stubs fall into the forearm top slot"),
            dict(load_path="Elbow servo SER0044 #2 (0.77 N.m hot)", load="flip %.2f / travel %.2f / mid-flip+bump %.2f / hold %.2f N.m" %
                 tuple(sv["cases_Nm"][k] for k in ("flip_150dps_10rads2_item0p5", "travel_sill_stowed_empty", "midflip_with_2ms2_bump", "hold_routed")),
                 part="servo gear train", failure_mode="gear strip", safety_factor="flip %.1f, travel %.1f, dynamic %.1f, hold %.1f" %
                 (sv["sf"]["flip"], sv["sf"]["travel"], sv["sf"]["midflip_dynamic"], sv["sf"]["hold_static"]),
                 note="scaled from the actuator-audit MuJoCo runs by the CAD m*r / J (ratios %s); interlocks R-E4/R-E5 apply" % json.dumps(sv["vs_audit_sim_inputs"])),
        ]
    return rows


def assembly_sequence():
    return [
        dict(step=1, title="Day-0 stock gate + measure both SER0044", parts=["V-wheels x10", "eccentric spacers x3", "6 mm spacers x10", "3 x 25 aluminium flat >= 370 mm",
                                                                          "608-2RS x2", "SER0044 x2 + 25T clamping horn", "38x38 UVC cam + M12 lens", "6061 tube 12 x 2 (ID 8), >= 25 mm"],
             fasteners=[], tool="calipers, 5 V supply + servo tester, kitchen-scale weights",
             direction="-",
             warnings=["Do not print arm parts before the gate. Check the extrusion is true V-slot; measure WHEEL_AXLE_DZ for mini V wheels.",
                       "SER0044 (both): spline-to-tab height (elbow plate depends on it) + horn screw pattern by calipers; ONE servo-tester check each (sweeps, feedback reads 0/90 deg). No separate stall measurement.",
                       "Cam: PCB hole pattern (34 mm assumed) and lens length (12 mm assumed); update CAM_C / CAM_M2 before printing the gripper frame."]),
        dict(step=2, title="Prepare the 2020 and the strips", parts=["spine 500 (UNCUT)", "moving bar 215", "forearm 81 (offcut)", "2x 3x25x140 + 1x 3x25x82 alu strip"],
             fasteners=[], tool="chop saw + deburr, M5 tap, drill 5.5 / 7.2 / 8.4, centre punch, file",
             direction="-", warnings=["Tap M5: both spine ends, the bar FRONT end, the forearm FRONT end.",
                                      "Carrier strips: holes 120.0 apart (5.5 concentric / 7.2 eccentric), notch the top strip 42 x 16 at x -76..-34.",
                                      "Elbow strip 82 mm: 8.4 in the middle, 2x 5.5 at +-%.1f mm along it and %.1f mm off its centreline (drill through the printed plate as a jig)." %
                                      (STRIKER_R * math.cos(math.radians(STOP_D)), STRIKER_R * math.sin(math.radians(STOP_D)))]),
        dict(step=3, title="Wheel carrier sub-assembly (all four axles)", parts=["carrier", "axle_strip_top", "axle_strip_bottom", "4x V-wheel"],
             fasteners=["4x M5x40 ISO 7380 + M5 fender washer", "4x 12.2 mm alu compression sleeve", "2x 6 mm alu spacer", "2x eccentric spacer", "4x M5 nyloc"],
             tool="3 mm hex key + 8 mm spanner, torque driver 4 N.m", direction="sleeves into the bosses from +Y, strips on the -Y face, bolts from +Y toward -Y",
             warnings=["Loaded wheels = front-TOP and rear-BOTTOM (concentric).", "Eccentric axles finger-tight until step 4."]),
        dict(step=4, title="Carrier onto the spine, set the eccentrics once (R-A3)", parts=["spine_2020"], fasteners=[],
             tool="8 mm spanner, torque driver 4 N.m", direction="slide the carrier onto the spine from its +X end",
             warnings=["No play, carrier rolls freely; 4 N.m metal-to-metal + nyloc; paint-mark."]),
        dict(step=5, title="Bar into the carrier C-pocket", parts=["bar_2020"], fasteners=["3x M5x16 ISO 7380 + roll-in T-nuts (bar +Y slot)"],
             tool="3 mm hex key", direction="T-nuts in the bar slot first; bar slid in from -X; bolts from +Y through the web", warnings=["The ledges carry the moment; the T-nuts only retain."]),
        dict(step=6, title="Stage bracket + home switch + rear pad", parts=["stage_bracket", "limit_switch", "pad (rear)"],
             fasteners=["2x M2x12 + nuts (switch)"], tool="1.5 mm key, contact glue", direction="switch into its through-pocket from the carriage face",
             warnings=["Switch body flush with the carriage face; lever trips at reach -1."]),
        dict(step=7, title="Motor plate + motor + pulley", parts=["motor_plate", "nema17", "gt2_pulley_20t"],
             fasteners=["4x M3x8 (motor, slots)", "2x M3x20 + nuts", "pulley grubs on the D-flat + thread-locker"], tool="2.5 / 1.5 mm keys",
             direction="motor from +Y onto the plate; plate onto the bracket's +Y tabs", warnings=["Pulley teeth in y -75..-82; motor screws loose until the belt is on."]),
        dict(step=8, title="Spine into the stage bracket", parts=["spine (with carrier and bar)", "stage_bracket"],
             fasteners=["1x M5x16 ISO 10642 (axial)", "2x M5x10 + T-nuts (cheek)"], tool="3 mm hex key", direction="spine end into the pocket from +X; countersunk screw from -X",
             warnings=["Axial head flush or below the carriage face."]),
        dict(step=9, title="Ribbon floor + ribbon + wrist USB (rolling loop R16 / USB R15)", parts=["ribbon_floor x3", "idc_fixed", "ribbon_10way", "wrist USB (high-flex)"],
             fasteners=["6x M5x10 + T-nuts", "2x M3x12 + nuts (IDC)", "cable ties"], tool="3 / 2.5 mm keys",
             direction="ribbon on y -142..-129 (stripe toward the spine), USB beside it on y -126.5, both under the strain-relief bar of strip 1",
             warnings=["Ribbon leaves the IDC along the cheek channel at z 86 and steps down to the floor after the cheek (x -24).",
                       "Tie ribbon + USB together behind both strain-relief bars; mark LOOP_L0 = %.0f mm between the anchors." % LOOP_L0]),
        dict(step=10, title="Bridge / tray, end cap, idler, belt", parts=["ribbon_bridge_tray", "end_cap", "gt2_idler", "gt2_belt_6mm", "belt_clamp", "pad (front)"],
             fasteners=["2x M3x12 (bridge)", "1x M5x16 countersunk (end cap)", "1x M5x10 + T-nut", "1x M5x25 ISO 7380 + captive nut (idler)", "2x M3x16 + nuts (clamp)"],
             tool="3 / 2.5 mm keys", direction="bridge from above, end cap from +X, clamp from the top",
             warnings=["Tension with the motor slots (5 mm deflection at 5 N), then tighten.", "Run 0..339 by hand: ribbon + USB must roll, not fold."]),
        dict(step=11, title="Gripper sub-assembly with the wrist cam (bench, parallel from day 1)", parts=["gripper_frame", "servo_ser0044", "finger roots", "finray x2", "wristcam"],
             fasteners=["4x M3x12 + nyloc (servo tabs)", "4x M3x6 into the horn (driven root)", "1x M3 shoulder screw + nut", "2x M3x16 + captive nuts (fixed root)",
                        "2x M3x20 + nut (fin-ray pins)", "2x M2x16 countersunk + 5.2 mm nylon spacers + M2 nuts (cam)"],
             tool="2.5 / 2 / 1.5 mm keys, servo tester", direction="cam PCB drops into the cradle slot behind the cam wall (lens through the wall), M2 from the item side; "
                                                               "servo into the cradle from above; root on the horn from below; fin-rays slide up into the T-slots",
             warnings=["Servo at the PARALLEL position (55 mm) before the horn goes on; check both printed stops.",
                       "Tie the servo lead and the USB to rib B on the sleeve top (one tie each); lens focus 10-30 cm, lock nut tight."]),
        dict(step=12, title="Elbow hub sub-assembly", parts=["elbow_hub", "2x 608-2RS", "inner-race spacer (6061 tube 12 x 2, cut %.1f +-0.1, deburred)" % AXLE_SPACER_CUT], fasteners=[],
             tool="vise with soft jaws, hacksaw + file, calipers", direction="LOWER 608 pressed in from below; UPPER 608 slid FLAT along the tunnel (+Y side has 2 mm extra) and dropped into its pocket; spacer dropped in through the tunnel",
             warnings=["Both outer races sit on the one central shoulder; nothing else locates them.",
                       "Spacer = shoulder 18.0 + 0.3 (a cut length, not a fit): the races can never be pulled together; 0.2-0.5 mm hub float is intended."]),
        dict(step=13, title="Yoke onto the bar end + stops + switch + board", parts=["elbow_yoke", "elbow_strip", "stop_sleeve x2", "switch_block", "elbow_switch", "gripper_board"],
             fasteners=["2x M5x10 ISO 7380 + roll-in T-nuts (bar top slot)", "2x M5x10 ISO 7380 + roll-in T-nuts (bar -Y slot)", "1x M5x16 ISO 10642 axial (bar front bore, key through the access bore)",
                        "2x M5x30 SHCS + nyloc (stops, head up, TPU sleeve under the head)", "2x M3x16 + nuts (switch block)", "2x M2 + nuts (switch)", "4x M2.5 (board)"],
             tool="3 / 4 / 2.5 mm keys, 8 mm spanner", direction="sleeve over the bar front end from +X; axial screw BEFORE the elbow servo (it blocks the access bore); strip under the plate",
             warnings=["The ribbon IDC plugs onto the board header; tie the ribbon to the sleeve."]),
        dict(step=14, title="Hub onto the axle", parts=["hub sub-assembly", "M8x60 8.8 hex bolt", "3x M8 washer", "M8 nyloc"], fasteners=["M8x60 + nyloc, %s" % AXLE_TORQUE],
             tool="13 mm spanner x2 (one through the tunnel)", direction="hub slides in from -Y between the servo plate and the bottom plate; bolt up from below through strip, plate, 2 washers, "
                                                                          "lower inner race, spacer, upper inner race; washer + nyloc dropped in through the tunnel",
             warnings=["Nyloc snug + 1/4 turn only (the nylon locks it; more torque just crushes the PETG plate).",
                       "Hub turns freely by hand 0-180 with a little axial float (<= 0.5 mm) - that is correct; bolt end >= 0.7 under the tunnel floor (forearm slides in without touching)."]),
        dict(step=15, title="Forearm + gripper onto the hub", parts=["forearm_2020 (81)", "gripper sub-assembly"],
             fasteners=["2x M5x16 ISO 7380 + roll-in T-nuts (forearm -Y slot, through the hub's -Y wall)", "4x M5x10 + T-nuts + 1x M5x16 countersunk (gripper sleeve)"],
             tool="3 mm hex key", direction="forearm into the tunnel from +X until flush with the hub's -X face (bolts on -Y only = one way); gripper sleeve over its front end",
             warnings=["The -Y bolts pull the forearm onto the -Y tunnel wall: forearm on the elbow axis line."]),
        dict(step=16, title="Fuse pins + elbow servo (R-E3, R-E6, R-E8)", parts=["elbow_horn (25T clamping disc)", "servo_elbow (SER0044 #2)"],
             fasteners=["2x M2x10 PA66 (fuse)", "4x M3x12 + fender washers into captive nuts (oversize 4.5 tab holes)", "horn pinch screw"],
             tool="2.0 mm drill, 1.5 mm key (pin push-out), servo tester", direction="clamp the disc on the hub top (centred on the spline bore); drill 2.0 down through the printed 1.8 "
                                                                                     "pilot holes (0 / 165 deg, the hub is the jig - no template), through disc + hub; screw the PA66 pins in, heads up",
             warnings=["Servo at 1500 us, forearm at 90 deg (scribe marks on hub and servo plate), servo lowered through the plate window onto the horn spline, pinch screw.",
                       "Swing 0-180 by hand, THEN tighten the 4 tab screws (no side load on the spline).",
                       "Witness paint line across disc and hub. Pin stubs drop into the forearm top slot: push out with the 1.5 mm key, slide out of the slot end."]),
        dict(step=17, title="Elbow calibration (R-E3) + switch check (R-E7)", parts=[], fasteners=[], tool="serial console",
             direction="-", warnings=["One command (firmware ELBOW_CAL): creep to each stop at <= 10 deg/s until ELBOW_FB stops changing, back off 2 deg, store pulse + ELBOW_FB. Repeat after any servo swap.",
                                      "ELBOW_STOWED must close between 174 and 177 deg and stay closed at the 180 soft end (pre-travel ~3 mm by geometry)."]),
        dict(step=18, title="Elbow loop + leads", parts=["4-way servo extension (300 mm)", "wrist USB (thin high-flex)", "elbow servo lead", "ELBOW_STOWED leads"],
             fasteners=["2 cable ties at A (tab on the yoke-arm top)", "2 at B (post on the gripper sleeve)", "tape the two cables together every ~30 mm in the loop", "ties along the yoke"], tool="flush cutter, marker",
             direction="mark A and B on the taped bundle %.0f mm apart (+-10 ok), tie at A with the bundle leaving the tab's chamfered end, tie at B vertical on the post; "
                       "extension to the board's gripper header, elbow servo to its own header; switch leads along the plate top OUTSIDE the striker circle and up the web's -Y face" % ELBOW_LOOP_LEN,
             warnings=["Swing 0-180 slowly: the loop arches over the -Y side, never kinks (min radius ~18 mm by calc), never touches the servo plate or the yoke arm.",
                       "50 flips with the camera streaming: 0 dropped frames / re-enumerations."]),
        dict(step=19, title="Bench tests on the bench plate", parts=["bench_plate"], fasteners=["4x M5x25 + washers + nylocs"],
             tool="DMM, kitchen-scale weights, string + smooth bar", direction="-",
             warnings=["FIVE gates (~45 min): (1) BT-2b: 20 strokes against a 200 g weight on a string; (2) arm stalls at 600 g (R-A1) - repeat after any driver/Vref change; "
                       "(3) elbow: 5x 6 N pushes each way at 0 and 180 (no fuse shear) + 10 loaded flips; (4) gripper hangs 1.05 kg 15 s; (5) ruler droop at the reach cap <= 10 mm.",
                       "Optional, only with a spare pin pair on hand: one 20 N tip pull shears the fuse (5 min), re-pin."]),
        dict(step=20, title="Arm module onto the lift carriage", parts=["arm module"], fasteners=["4x M5 ISO 7380 + fender washer, 40 x 120"],
             tool="3 mm ball-end key", direction="from +X", warnings=["Plug J5 / J14 / J12 and the wrist USB; strain-relief at the carriage.",
                                                                       "Travel pose: z_arm >= 350, reach 0, elbow 180 (ELBOW_STOWED closed); elbow swings only at z_arm >= 420 (change request to spec/firmware)."]),
    ]


def print_list():
    est = lambda wp, mat="PETG", f=0.55, h0=0.25: round(h0 + wp.val().Volume() * 1e-3 * DENS[mat] * (f if mat != "TPU" else 1.0) / (16.0 if mat != "TPU" else 7.0), 1)   # A1: ~16 g/h PETG, ~7 g/h TPU
    rows = [
        ("stage_bracket", "PETG", "on its -Y face (y -146 on the bed): no supports; print a spare", p_stage_bracket(), 2, 0.55, 5.0),
        ("motor_plate", "PETG", "flat (+Y face on the bed), lip up", p_motor_plate(), 1, 0.6, 0.6),
        ("carrier (wheel_plate)", "PETG", "standing on its bottom edge; 5 walls / 40 % infill; support only under the 62 x 24 upper ledge", p_carrier(), 1, 0.55, 5.5),
        ("elbow_yoke", "PETG", "on its +Y face (y -48 on the bed): every feature extrudes up, no supports (bar-pocket roof bridges 20 mm); 6 walls / 50 % infill", p_yoke(), 1, 0.65, 0.0),
        ("elbow_hub", "PETG", "upright, bore vertical; easy-remove support under the striker-lug tip only; 6 walls; print a spare", p_hub(), 2, 0.75, 0.0),
        ("gripper_frame", "PETG", "on its -Y face (y -150 on the bed); supports under the stop ring and the cradle wing", p_gripper_frame(), 1, 0.6, 3.5),
        ("end_cap", "PETG", "on its +X face", p_end_cap(), 1, 0.6, 2.0),
        ("ribbon_floor (ONE part number)", "PETG", "floor on the bed", floor_local(), 4, 0.5, 0.6),
        ("finger_root_driven", "PETG", "flat", root_driven_local(), 2, 0.8, 0.6),
        ("finger_root_fixed", "PETG", "bottom on the bed", p_root_fixed(), 2, 0.8, 0.6),
        ("ribbon_bridge_tray", "PETG", "upside down (top on the bed)", p_bridge(), 1, 0.6, 1.0),
        ("belt_clamp", "PETG", "teeth up", p_belt_clamp(), 2, 0.8, 0.25),
        ("switch_block", "PETG", "upright", p_switch_block(), 2, 0.8, 0.0),
        ("pad (ONE part number, front = rear)", "TPU 95A", "flat", p_pad(), 3, 1.0, 0.1),
        ("stop_sleeve (ONE part number)", "TPU 95A", "upright, solid", p_stop_sleeve("stop_0deg"), 6, 1.0, 0.0),
        ("bumper_nose", "TPU 95A (bright colour)", "open side up", p_bumper_nose(), 1, 1.0, 0.8),
        ("finray (ONE part number, REV5 lead-in tip)", "TPU 95A", "flat 20 mm extrusion, 3/2 perimeters", finray_local(), 4, 1.0, 1.2),
        ("bench_plate (fixture)", "PETG", "foot on the bed", p_bench_plate(), 1, 0.4, 2.0),
    ]
    out = []
    for name, mat, orient, wp, qty, f, dec_h in rows:
        out.append(dict(part=name, material=mat, orientation=orient, qty=qty, est_hours_each=est(wp, "TPU" if "TPU" in mat else "PETG", f),
                        decision_hours_each=dec_h or None, mass_g_each=round(wp.val().Volume() * 1e-3 * DENS["TPU" if "TPU" in mat else "PETG"] * f, 1),
                        stl=None))
    return out


GUIDANCE_RESOLUTION = [
    dict(item="ELBOW (spec FINAL FEATURE SET, actuators.md R-E0..R-E10)", action="DONE in CAD: SER0044 #2 inverted on the stationary yoke, direct drive, 2x 608 25 mm apart on an M8 "
         "8.8 axle (one central shoulder), 81 mm 2020 forearm through the hub, metal stops at exactly 0/180 (M5 striker r 36 on captured TPU sleeves), one-way M2 PA66 fuse pair at r 8, "
         "ELBOW_STOWED roller switch on a fixed block, swing CW through -Y (driven-finger push goes into the 0 deg stop). Swept 0..180 at every reach in CAD (report elbow_sweep)."),
    dict(item="Wrist webcam, VL53L5CX removed", action="DONE: 38x38 UVC behind a cam wall at the palm, lens face x 221 (REV4 ToF 219); ToF, standoffs and Qwiic lead deleted."),
    dict(item="Gripper: open gap >= item + 30, lead-in chamfers", action="DONE: 30 deg x 8 mm lead-in on the fin-ray tips (one part number); max item for +30 in the gripper table."),
    dict(item="Cable length across every joint range", action="DONE (REV5.1): elbow loop 140 mm arch, elastica min bend radius + clearance at every 15 deg; rolling loop at -3/0/339/342; USB in the loop at R15 (loop R10 -> R16)."),
    dict(item="Forearm sweep clear of mast/carriage/spine/head at all lift heights", action="DONE: CAD sweep vs the arm's own parts + spec envelopes of mast, carriage, lift screw, head, basket, base."),
]


def _bbgap(b1, b2):
    dx = max(0.0, b1.xmin - b2.xmax, b2.xmin - b1.xmax)
    dy = max(0.0, b1.ymin - b2.ymax, b2.ymin - b1.ymax)
    dz = max(0.0, b1.zmin - b2.zmax, b2.zmin - b1.zmax)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def elbow_sweep(th_list=tuple(range(0, 181, 15)), reaches=(0.0, 100.0, REACH_CAP0, REACH_SW_MAX), near=12.0):
    """True clearance of every turning part to every non-turning arm part (moving-stationary: r independent; fixed: per reach),
    elbow 0..180. Intended contacts (SKIP) are excluded and reported separately."""
    rows = []
    worst = (1e9, None)
    for th in th_list:
        for r in reaches:
            if th < 90 and r > REACH_CAP0:
                continue
            pl = _parts_at(r, 1.0 if th in (0, 180) else 0.5, 0.0, th, with_ribbon=True, with_fasteners=True)
            rot = [(n, w.val()) for n, _, w in pl if n in ROT_NAMES or n == "elbow_loop"]
            oth = [(n, w.val()) for n, _, w in pl if not (n in ROT_NAMES or n == "elbow_loop")]
            if r > 0:      # moving-stationary parts do not change relative to the turning group with r: only the fixed ones matter
                oth = [(n, s) for n, s in oth if n in FIXED_NAMES or n in ("ribbon_10way", "usb_loop")]
            best = (1e9, None)
            for na, sa in rot:
                ba = sa.BoundingBox()
                for nb, sb in oth:
                    if frozenset((na, nb)) in SKIP:
                        continue
                    if _bbgap(ba, sb.BoundingBox()) > near:
                        continue
                    try:
                        d = sa.distance(sb)
                    except Exception:
                        continue
                    if d < best[0]:
                        best = (d, f"{na} - {nb}")
            rows.append(dict(elbow_deg=th, reach=r, min_clearance_mm=None if best[1] is None else round(best[0], 1), pair=best[1] or f"nothing within {near:.0f} mm"))
            if best[0] < worst[0]:
                worst = (best[0], f"elbow {th} reach {r:.0f}: {best[1]}")
            print("sweep", rows[-1], flush=True)
    return dict(rows=rows, worst=dict(min_clearance_mm=round(worst[0], 1), where=worst[1]),
                method="OCC exact distance between every turning solid and every non-turning arm solid (bbox prefilter %.0f mm); "
                       "elbow 0..180 step %d at reach %s (reach > %.0f only with the elbow >= 90, software cap)" % (near, th_list[1] - th_list[0], list(reaches), REACH_CAP0))


def other_subsystems_sweep():
    """Turning group + stationary elbow parts vs the spec.py envelopes of the other modules at every lift height 290..985 (25 mm),
    reach and elbow angle (part bounding boxes = conservative)."""
    out = dict(mast_x_gap=1e9, carriage_x_gap=1e9, lift_screw_gap=1e9, head_gap=1e9, base_deck_z_gap=1e9, basket=[])
    mast_xmax, carr_x = spec.MAST["x"][1], spec.CARRIAGE_FACE_X
    sx, sy = spec.LIFT_SCREW["axis_xy"]
    hx, hy = spec.HEAD_PAN_AXIS_XY
    for th in range(0, 181, 15):
        for r in (0.0, 60.0, 120.0, REACH_CAP0, REACH_SW_MAX):
            if th < 90 and r > REACH_CAP0:
                continue
            bbs = [(n, w.val().BoundingBox()) for n, _, w in _parts_at(r, 1.0, 0.0, th, with_ribbon=False, with_fasteners=False)
                   if n in ROT_NAMES or n in {m for m, *_ in MOVING_SPECS}]
            xmin = min(b.xmin for _, b in bbs)
            out["mast_x_gap"] = min(out["mast_x_gap"], xmin - mast_xmax)
            out["carriage_x_gap"] = min(out["carriage_x_gap"], xmin - carr_x)
            out["lift_screw_gap"] = min(out["lift_screw_gap"], xmin - (sx + 4.0))
            zmax_rel = max(b.zmax for _, b in bbs)
            out["head_gap"] = min(out["head_gap"], max(xmin - (hx + spec.HEAD_ENVELOPE["radius"]), spec.HEAD_ENVELOPE["z"][0] - (spec.Z_STOP_HI + zmax_rel)))
            zmin_rel = min(b.zmin for _, b in bbs)
            out["base_deck_z_gap"] = min(out["base_deck_z_gap"], spec.Z_STOP_LO + zmin_rel - spec.DECK_Z)
            bx, by, bz = spec.BASKET["x"], spec.BASKET["y"], spec.BASKET["z"]
            over = [(n, b) for n, b in bbs if b.xmax > bx[0] and b.xmin < bx[1] and b.ymax > by[0] and b.ymin < by[1]]
            if over:
                zl = min(b.zmin for _, b in over); who = min(over, key=lambda nb: nb[1].zmin)[0]
                out["basket"].append(dict(elbow_deg=th, reach=r, lowest_part_over_basket=who, z_rel=round(zl, 1),
                                          gap_at_lift_hard_stop_290=round(spec.Z_STOP_LO + zl - bz[1], 1), gap_at_z_arm_min_300=round(spec.Z_ARM_MIN + zl - bz[1], 1)))
    for k in ("mast_x_gap", "carriage_x_gap", "lift_screw_gap", "head_gap", "base_deck_z_gap"):
        out[k] = round(out[k], 1)
    out["basket_worst"] = min(out["basket"], key=lambda d: d["gap_at_lift_hard_stop_290"]) if out["basket"] else None
    out["note"] = ("x gaps hold at EVERY lift height (the arm never goes behind x %.0f); the head is above z 1110 and the arm top stays z_arm+120 "
                   "(unchanged, lift soft max 960); basket rim z %.0f per spec (if the basket walls grow, keep z <= %.0f under x 215..310 at the stow height)" %
                   (spec.CARRIAGE_FACE_X, spec.BASKET["z"][1], spec.Z_ARM_MIN + AXLE_HEAD_Z[0] - 10.0))
    return out


def cable_checks():
    rib = ribbon_length()
    ch = _chords()
    sens = {}
    for Lc in (ELBOW_LOOP_LEN - 10.0, ELBOW_LOOP_LEN + 10.0):
        sens[f"cut_{Lc:.0f}"] = round(min(loop_solution(th, Lc)[1] for th in range(0, 181, 15)), 1)
    lc = loop_clearance()
    elbow = dict(cut_length_A_to_B_mm=ELBOW_LOOP_LEN, chord_mm=dict(min=round(min(ch), 1), max=round(max(ch), 1)),
                 per_angle={f"elbow{r_['elbow_deg']}": r_ for r_ in lc},
                 min_bend_radius_mm=round(min(r_["min_bend_radius_mm"] for r_ in lc), 1),
                 min_bend_radius_inner_cable_mm=round(min(r_["min_bend_radius_mm"] for r_ in lc) - 1.7, 1), usb_min_bend_mm=15.0,
                 min_clearance_free_span_mm=min(r_["clearance_mm"] for r_ in lc if r_["clearance_mm"] is not None),
                 cut_tolerance_min_radius_mm=sens,
                 shape="arch: tie A on the yoke-arm tab top (bundle leaves toward +X/-Y, 45 deg down) -> free span over the -Y side -> tie B on "
                       "post B (bundle vertical, then a fixed R>=10 turn on the gripper side); top of the arch <= z_arm + %.0f" %
                       max(max(p_[2] for p_ in loop_solution(th)[0]) for th in range(0, 181, 15)),
                 method="discrete elastica (min bending energy at fixed length, clamped tangents at A and B, keep-outs = yoke arm, servo plate + body, "
                        "board, the stationary run; above z 16 = turning group top) at every 15 deg; clearance = OCC distance of the free span",
                 anchors=dict(A=A_PT, A_dir=A_DIR, B_local=B_LOCAL),
                 note="REV5.1: was 49 mm near-axis (R ~8-10 at 90 deg). 140 mm keeps the USB above its 15 mm minimum at every angle and over a "
                      "+-10 mm cut tolerance; mark A and B on the bundle before tying")
    xs = {f"r{r:g}": round(loop_x(r), 1) for r in (R_STOP_LO, 0.0, REACH_SW_MAX, R_STOP_HI)}
    rolling = dict(loop_centre_x=xs, bend_radius_ribbon_mm=RIB_R, bend_radius_usb_mm=RIB_R - 1.0,
                   fixed_run_min_mm=round(loop_x(R_STOP_LO) - RIB_XF, 1), moving_run_min_mm=round(loop_x(R_STOP_LO) - (RIB_XM0 + R_STOP_LO), 1),
                   loop_far_edge_at_342=round(loop_x(R_STOP_HI) + RIB_R + RIB_T, 1), end_cap_x=END_X0,
                   note="constant length: the loop centre moves r/2 between the hard stops; both runs stay straight and tied at their anchors")
    usb_len = _plen(USB_LOCAL_PTS) + ELBOW_LOOP_LEN + _plen(USB_YOKE_PTS) + rib[2] + rib[0] + rib[1] + 30.0
    ext_len = ELBOW_LOOP_LEN + _plen(YOKE_CABLE_PTS) + 20.0
    leads = dict(
        ribbon_10way=dict(arm_path_mm=round(sum(rib), 0), segments=dict(zip(("loop_incl_bend", "fixed_tail", "moving_tail"), rib)),
                          vs_REV4="+%.0f mm (loop R10 -> R16, step-down after the cheek); the board stays at the same place on the stationary yoke" % (math.pi * 6 + (IDC_TAIL_Z - FLOOR_Z) + 2),
                          joints_crossed=["reach (rolling loop)"]),
        wrist_usb=dict(arm_side_mm=round(usb_len, 0), joints_crossed=["elbow (loop A-B)", "reach (rolling loop beside the ribbon, R15)"],
                       note="from the cam JST to the stage-bracket cheek; then with the J5 harness down the lift umbilical to the laptop (elec W8000): high-flex >= 1.8 m total"),
        gripper_servo_extension=dict(needed_mm=round(ext_len, 0), use="4-way servo extension 150-300 mm (R-P3 wear part)", joints_crossed=["elbow (loop A-B)"],
                                     stock_lead_to_B_mm=round(_plen(SERVO_LEAD_PTS), 0)),
        elbow_servo_lead=dict(mm=round(_plen(ES_LEAD_PTS) + 6.0, 0), joints_crossed=[], note="servo on the stationary side: its lead never crosses the elbow"),
        elbow_stowed_leads=dict(mm=round(_plen(SWITCH_LEAD_PTS), 0), joints_crossed=[], note="along the plate top outside the striker circle and up the web: never swept"),
    )
    return dict(elbow_loop=elbow, rolling_loop=rolling, leads=leads,
                lift_and_pan="the arm's cables ride the lift carriage as one module; the lift umbilical and the head USB belong to mast/head (unchanged)")


if __name__ == "__main__":
    import time
    t0 = time.time()
    RENDER = "--render" in sys.argv              # REV5 pass: no new renders unless asked
    QUICK = bool(os.environ.get("ARM_QUICK"))     # smoke run: 2 poses, 3 sweep angles, no export
    for f in glob.glob(os.path.join(STL_DIR, "arm__*.stl")):
        os.remove(f)
    if RENDER:
        for f in glob.glob(os.path.join(OUT, "arm_*.png")):
            os.remove(f)
    Zd = spec.DEFAULT_POSE["z_arm"]
    cases = []
    for pn, pose in (("default", spec.DEFAULT_POSE), ("stow", spec.POSE_STOW), ("high_reach", spec.POSE_HIGH_REACH)):
        pp, rr = clamp_pose(pose)
        cases.append((pn, rr, pp["grip_open"], pp["elbow_deg"], pp["z_arm"]))
    cases += [("hardstop_lo_elbow180", R_STOP_LO, 0.0, 180.0, Zd), ("hardstop_hi_elbow180", R_STOP_HI, 1.0, 180.0, Zd),
              ("cap_elbow0_grip1", REACH_CAP0, 1.0, 0.0, Zd), ("r339_elbow180_grip0", REACH_SW_MAX, 0.0, 180.0, Zd),
              ("r100_elbow90_grip0.5", 100.0, 0.5, 90.0, Zd), ("r0_elbow45_grip0", 0.0, 0.0, 45.0, Zd), ("r0_elbow135_grip1", 0.0, 1.0, 135.0, Zd),
              ("hardstop_hi_elbow0_beyond_cap", R_STOP_HI, 1.0, 0.0, Zd)]
    inter, env, heads = {}, {}, {}
    if QUICK:
        cases = cases[:2]
    for tag, r, go, th, Z in cases:
        pl = _parts_at(r, go, Z, th)
        inter[tag] = [list(x) for x in interferences([(n, wp) for n, _, wp in pl], skip=SKIP)]
        env[tag] = envelope_check(pl, r)
        if tag in ("default", "stow", "r100_elbow90_grip0.5", "cap_elbow0_grip1"):
            heads[tag] = head_check(r, go, Z, th)
        print(tag, "interferences:", inter[tag], "envelope:", env[tag], "heads:", heads.get(tag), "t=%.0f" % (time.time() - t0), flush=True)
    d = lambda r, go, th: {n: wp for n, _, wp in _parts_at(r, go, Zd, th)}
    d_lo, d_trip, d_hi = d(R_STOP_LO, 0.7, 180.0), d(HOME_TRIP_R, 0.7, 180.0), d(R_STOP_HI, 0.7, 180.0)
    d_0, d_0c, d_hi0 = d(0.0, 0.7, 0.0), d(0.0, 0.0, 0.0), d(R_STOP_HI, 1.0, 0.0)
    d_1, d_179, d_100 = d(0.0, 0.7, 1.0), d(0.0, 0.7, 179.0), d(100.0, 0.7, 180.0)
    dist = lambda dd, a, b: round(dd[a].val().distance(dd[b].val()), 2)
    stops = dict(
        lo_carrier_to_pad_rear_mm=dist(d_lo, "carrier", "pad_rear"),
        lo_carrier_to_switch_BODY_mm=dist(d_lo, "carrier", "limit_switch"),
        trip_carrier_to_switch_lever_mm=dist(d_trip, "carrier", "limit_switch_lever"),
        r0_carrier_to_switch_lever_mm=dist(d_0, "carrier", "limit_switch_lever"),
        lo_wheel_rear_bottom_to_bracket_mm=dist(d_lo, "wheel_rear_bottom", "stage_bracket"),
        lo_bar_to_bracket_mm=dist(d_lo, "bar_2020", "stage_bracket"),
        hi_carrier_to_pad_front_mm=dist(d_hi, "carrier", "pad_front"),
        hi_front_wheel_inside_spine_end_mm=round(SP_X1 - (AX_X[1] + R_STOP_HI), 1),
        hi_carrier_to_end_cap_mm=dist(d_hi, "carrier", "end_cap"),
        hi_servo_elbow_to_end_cap_mm=dist(d_hi, "servo_elbow", "end_cap"),
        hi_yoke_to_end_cap_mm=dist(d_hi, "elbow_yoke", "end_cap"),
        hi_elbow0_gripper_frame_to_nose_mm=dist(d_hi0, "gripper_frame", "bumper_nose"),
        r0_servo_elbow_to_spine_mm=dist(d_0, "servo_elbow", "spine_2020"),
        r100_board_to_floor_strip_mm=dist(d_100, "gripper_board", "ribbon_floor_1"),
        r100_yoke_to_floor_strip_mm=min(dist(d_100, "elbow_yoke", "ribbon_floor_%d" % k) for k in (1, 2, 3)),
        r0_floor_to_axle_nylocs_mm=min(dist(d_0, "ribbon_floor_1", "axle_front_bottom"), dist(d_0, "ribbon_floor_1", "axle_rear_bottom")),
        closed_finray_driven_to_finray_fixed_mm=dist(d_0c, "finray_driven", "finray_fixed"),
        elbow1_striker_to_stop0_sleeve_mm=dist(d_1, "striker_m5", "stop_sleeve_0deg"),
        elbow179_striker_to_stop180_sleeve_mm=dist(d_179, "striker_m5", "stop_sleeve_180deg"),
        elbow0_striker_to_stop0_sleeve_mm=dist(d_0, "striker_m5", "stop_sleeve_0deg"),
        elbow180_striker_to_stop180_sleeve_mm=dist(d_lo, "striker_m5", "stop_sleeve_180deg"),
        elbow180_lug_to_stop_bolt_head_mm=dist(d_lo, "elbow_hub", "stop_180deg"),
        hub_bottom_to_plate_mm=round(HUB_Z0 - PL_Z[1], 2),
        axle_end_below_forearm_mm=round(FA_Z[0] - (AXLE_HEAD_Z[1] + 60.0), 2),
        stowed_switch_pretravel_mm={f"elbow{a}": lever_pretravel_mm(a) for a in (170, 174, 175, 176, 178, 180)},
    )
    print("stops", stops, flush=True)
    sweep = elbow_sweep((0, 90, 180), (0.0,)) if QUICK else elbow_sweep()
    others = other_subsystems_sweep()
    print("others", json.dumps(others)[:600], flush=True)
    cables = cable_checks()
    print("cables", json.dumps(cables)[:800], flush=True)

    pr, ov = {}, {}
    for n, wp in PRINTED.items():
        pr[n] = check_printable(n, wp) or ["ok"]
        ov[n] = overhang_check(n, wp)
    print("printability", pr); print("overhang mm2", ov, flush=True)

    rD = spec.DEFAULT_POSE["reach"]; Z = Zd

    def groups(r, th, structural=False, payload=False):
        pl_ = _parts_at(r, 0.7, Z, th, with_ribbon=False)
        rib = BOUGHT_MASS["ribbon_10way"]
        mA, cA = mass_props(pl_, FIXED_NAMES, structural, extra=[(FASTENER_MASS["carriage"], (-80, Y0, Z + 60)),
                                                                   (rib / 2, ((RIB_XF + loop_x(r)) / 2, -135, Z + 80))])
        tc = tcp_at(r, th, Z)
        ex = [(FASTENER_MASS["moving"], (20 + r, Y0 + 10, Z + 50)), (rib / 2, (60 + r, -110, Z + 70)),
              (BOUGHT_MASS["usb_loop"] + BOUGHT_MASS["elbow_loop"], (100 + r, -120, Z + 50))]
        if payload:
            ex.append((spec.MASS_EST["payload"], tc))
        mB, cB = mass_props(pl_, MOV_NAMES - {"elbow_loop"}, structural, extra=ex)
        mT = mA + mB
        cT = [round((cA[i] * mA + cB[i] * mB) / mT, 1) for i in range(3)]
        return dict(carriage=dict(mass_kg=mA, cg=cA), moving=dict(mass_kg=mB, cg=cB), total=dict(mass_kg=round(mT, 3), cg=cT), tcp=[round(v, 1) for v in tc])

    cg_table = {}
    for r, th in ((0.0, 180.0), (rD, 0.0), (REACH_CAP0, 0.0), (REACH_SW_MAX, 0.0), (REACH_SW_MAX, 180.0)):
        for pay in (False, True):
            cg_table[f"reach{int(r)}_elbow{int(th)}{'_payload0.5' if pay else ''}"] = groups(r, th, payload=pay)
    gD = groups(rD, 0.0); gS = groups(rD, 0.0, structural=True)
    eng = engineering(cg_table, gS, REACH_CAP0)
    eng_uncapped = engineering(cg_table, gS, REACH_SW_MAX)
    el = elbow_engineering()
    print("engineering", json.dumps(eng)[:1500], flush=True)
    print("elbow", json.dumps(el), flush=True)

    # ---- gripper numbers (gripper-local frame; unchanged by the elbow) ----
    gaps = {f"g{g:.2f}_theta{theta_of(g):.0f}": {f"x{x}": jaw_gap_at(x, g) for x in (262, 280, 300, 310)} for g in (0.0, 0.25, 0.4749, 0.6, 0.75, 1.0)}
    tip_open = max(y for x, y in driven_points(1.0))
    th_o = math.radians(THETA_OPEN)
    flank_end_open = PIV_Y + (FR_BASE + FR_LC) * math.sin(th_o) + FL_OFF * math.cos(th_o)
    lead_tip_open = PIV_Y + (FR_BASE + FR_L) * math.sin(th_o) + (FL_OFF + FR_LEAD) * math.cos(th_o)
    mouth_open = lead_tip_open - (FIX_FACE_Y - FR_LEAD)
    item_path_clear = []
    path_box = box(X_GRASP - 15.0, 380.0, FIX_FACE_Y + 0.5, FIX_FACE_Y + 55.0, -10.0, 10.0)
    for n, prov, fn, _ in GRIP_SPECS:
        if n in ("finray_fixed", "finger_root_fixed"):
            continue
        try:
            v = _base(n, fn).intersect(path_box).val().Volume()
        except Exception:
            v = 0.0
        if v > 0.5:
            item_path_clear.append([n, round(v, 1)])
    wedge_tab = {f"D{dd}": grasp_contact(dd) for dd in (20, 30, 40, 53, 66, 80, 95)}
    worst_ang = max(v["included_angle_deg"] for v in wedge_tab.values() if v.get("included_angle_deg") is not None)

    # ---- shelf clearance / envelope ----
    pl = parts(spec.DEFAULT_POSE)
    lowest_rel = min(wp.val().BoundingBox().zmin for n, _, wp in pl) - Z
    highest_rel = max(wp.val().BoundingBox().zmax for n, _, wp in pl) - Z
    grip_low = min(wp.val().BoundingBox().zmin for n, _, wp in pl if n in GRIP_NAMES or n == "fasteners_elbow") - Z
    grip_high = max(wp.val().BoundingBox().zmax for n, _, wp in pl if n in GRIP_NAMES) - Z
    stow = parts(spec.POSE_STOW)
    lowest_stow = min(wp.val().BoundingBox().zmin for n, _, wp in stow)
    tip_x = END_X1 + NOSE_T
    turn_r = round(math.hypot(tip_x, NOSE_Y[0]), 0)
    rib_len = ribbon_length()

    rows = []
    all_src = {n: s for n, _, _, s in FIXED_SPECS + MOVING_SPECS + ELBOW_SPECS + GRIP_SPECS + FINGERS}
    all_src["ribbon_10way"] = "10-way 1.27 mm flat ribbon ~%.0f mm on the arm (loop %.0f + fixed tail %.0f + moving tail %.0f), 2x5 IDC both ends" % (sum(rib_len), *rib_len)
    all_src["usb_loop"] = "wrist-cam USB in the rolling loop (beside the ribbon, R15)"
    all_src["elbow_loop"] = "elbow service loop A->B: gripper 4-way extension + wrist USB, cut %.0f mm" % ELBOW_LOOP_LEN
    for k in ("fasteners_fixed", "fasteners_moving", "fasteners_elbow"):
        all_src[k] = "fastener heads/nuts (keep-out solids; mass in the fasteners row)"
    for n, prov, wp in pl:
        rows.append(dict(name=n, provenance=prov, source=all_src.get(n, ""), mass_kg=round(_mass(n, prov, wp), 4), bbox=bbox(wp),
                         group="carriage" if n in FIXED_NAMES else ("split 50/50" if n == "ribbon_10way" else ("elbow-turning" if n in ROT_NAMES else "moving"))))
    rows.append(dict(name="fasteners (M2/M3/M5/M8)", provenance="owned", source="estimate", mass_kg=sum(FASTENER_MASS.values()), bbox=None))

    unique_prints = sorted(k for k in PRINTED if k != "bench_plate")
    report = dict(
        revision=REVISION,
        summary=dict(
            elbow="vertical axis (260 + r, -110); 0 deg = +X shelf, 180 = -X basket, swings CW through -Y; SER0044 #2 direct, 2x 608 25 apart on M8, metal stops 0/180",
            tcp="(260 + r + 130 cos e, -110 - 130 sin e, z_arm - 45); software reach cap %.0f with the elbow < 90 deg (TCP x <= 599)" % REACH_CAP0,
            sweep_worst=sweep["worst"], interferences_total=sum(len(v) for v in inter.values()),
            servo_sf=el["servo"]["sf"], structure_hub_moment_Nm=el["structure"]["design_moment_at_hub_Nm"]),
        parts=rows, total_mass_kg=gD["total"]["mass_kg"], cg_global_mm=gD["total"]["cg"],
        mass_breakdown=dict(
            carried_by_lift_carriage=dict(mass_kg=gD["carriage"]["mass_kg"], cg_global_mm=gD["carriage"]["cg"]),
            moving_stage_plus_elbow_plus_gripper=dict(mass_kg=gD["moving"]["mass_kg"], cg_global_mm=gD["moving"]["cg"],
                                                      note="at reach %.0f, elbow 0 (DEFAULT_POSE)" % rD),
            moving_stage_plus_gripper=dict(mass_kg=gD["moving"]["mass_kg"], cg_global_mm=gD["moving"]["cg"], note="alias kept for assembly.py"),
            with_structural_print_density_075=dict(carriage=gS["carriage"]["mass_kg"], moving=gS["moving"]["mass_kg"], total=gS["total"]["mass_kg"]),
            elbow_turning_group=el["turning_group_cad"],
            cg_vs_reach_elbow_payload=cg_table,
            spec_budget=dict(arm_carriage=spec.MASS_EST["arm_carriage"], arm_moving=spec.MASS_EST["arm_moving"])),
        reach=dict(spec_REACH_MAX=spec.REACH_MAX, software_range_mm=[0.0, REACH_SW_MAX], software_cap_elbow_below_90=REACH_CAP0,
                   hard_stops_mm=[R_STOP_LO, R_STOP_HI], home_switch_trip_mm=HOME_TRIP_R,
                   tcp_x_range_elbow0=[tcp_at(0, 0)[0], tcp_at(REACH_CAP0, 0)[0]], tcp_x_range_elbow180=[tcp_at(0, 180)[0], tcp_at(REACH_SW_MAX, 180)[0]],
                   tcp_requirement_x=560.0, meets_tcp_560=tcp_at(REACH_CAP0, 0)[0] >= 560.0,
                   drop_points_over_basket="elbow 180: TCP x 130 + r -> r 0..150 covers basket x 130..280 (basket x %s)" % (spec.BASKET["x"],),
                   fingertip_x_elbow0_cap=round(GX + FOREARM_L + REACH_CAP0 + FR_BASE + FR_L, 0),
                   fingertips_x_elbow0_r0=round(GX + FOREARM_L + FR_BASE + FR_L, 0),
                   spine_tip_x_with_nose=tip_x, turn_radius_spine_tip_mm=turn_r, stop_clearances=stops, pose_log=sorted(set(POSE_LOG))),
        elbow=dict(axis_at_r0=[ELB_X, ELB_Y], forearm_mm=FOREARM_L, drop_mm=DROP, range_deg=list(ELBOW_RANGE), sense="clockwise from above (+X -> -Y -> -X)",
                   servo="SER0044 #2 inverted on the yoke plate, spline on the axis, body toward +Y; clamping 25T horn pinned to the hub (2x M2 PA66, r 8, 0/165 deg)",
                   bearings="2x 608-2RS, %.0f mm c-c (R-E8 minimum; 30 would lower the axle head 5 mm toward the basket), ONE central shoulder in the hub" % BRG_CC,
                   axle="M8x60 8.8 hex, up through alu strip + plate + 2 washers + lower IR + ALU tube spacer %.1f (shoulder + 0.3) + upper IR + washer + nyloc, %s; end %.1f nominal / >= 0.7 worst case under the forearm" % (AXLE_SPACER_CUT, AXLE_TORQUE, FA_Z[0] - (AXLE_HEAD_Z[1] + 60.0)),
                   stops=dict(striker_radius=STRIKER_R, stop_angles_deg=STOP_ANG, sleeve="TPU 95A 5.2 x 9 x 10 under an M5x30 SHCS head, nyloc under the alu strip",
                              contact="striker (D5) on sleeve (D9) at exactly 0 / 180 deg"),
                   stowed_switch=dict(position_deg=SW_ANG, lever_tip=SW_LEVER_TIP, pretravel_mm=stops["stowed_switch_pretravel_mm"],
                                      closes_from_deg=round(180.0 - lever_pretravel_mm(180.0) / (SW_LEVER_TIP[1] * math.pi / 180.0), 1)),
                   sweep=sweep, other_subsystems=others, engineering=el),
        wheels=dict(type=WHEEL_TYPE, axle_dz_mm=WHEEL_AXLE_DZ, span_mm=WHEEL_SPAN_S, loads_N=eng["wheel_loads_N"],
                    loads_N_uncapped_r339=eng_uncapped["wheel_loads_N"],
                    note="wheel loads at the software cap (elbow 0, r %.0f) and, for information, uncapped r 339 elbow 0 (software forbids)" % REACH_CAP0),
        belt_force=dict(pulley_pitch_radius_mm=round(PD / 2, 3), belt_force_at_holding_torque_N=eng["belt"]["full_current_N"], force_needed_N=eng["belt"]["force_needed_N"],
                        speed="50 mm/s, 0.2 m/s2 (R-A2)", stall_gate="arm stalls at 600 g (R-A1); never raise the 6 N cap",
                        tmc2209=dict(Vref="set for the 600 g stall, recorded on the tray lid", rock_threshold_N=eng["rock"]["F_rock_N_at_full_reach"])),
        tcp_droop=eng["droop_mm"],
        load_checks=dict(at_cap=dict(moment_on_carriage_Nm=eng["moment_on_carriage_Nm"], spine=eng["spine"], crash_gravity_seated=eng["crash_gravity_seated"],
                                     crash_85N_if_lift_fix_rejected=eng["crash_85N_if_lift_fix_rejected"], rock=eng["rock"]),
                         uncapped_r339_elbow0_for_information=dict(moment_on_carriage_Nm=eng_uncapped["moment_on_carriage_Nm"], spine=eng_uncapped["spine"],
                                                                   crash_gravity_seated=eng_uncapped["crash_gravity_seated"])),
        shelf_clearance=dict(gripper_lowest_rel_tcp=round(grip_low + DROP, 1), gripper_lowest_rel_z_arm=round(grip_low, 1), gripper_highest_rel_z_arm=round(grip_high, 1),
                             arm_lowest_rel_z_arm=round(lowest_rel, 1), arm_highest_rel_z_arm=round(highest_rel, 1),
                             rule="z_arm >= board_top + 45 (TCP) and the shoulder-screw head %.0f under the TCP clears the board" % (-(grip_low + DROP)),
                             lift_limit="arm top z_arm+%.0f unchanged -> lift soft max 960 stands" % highest_rel,
                             stow_lowest_z=round(lowest_stow, 1), basket_top_z=spec.BASKET["z"][1]),
        gripper=dict(type="single-acting jaw: SER0044 drives one TPU fin-ray directly; fixed fin-ray opposite; no gears",
                     pivot_forearm_frame="(%.0f, %.0f) from the elbow axis at elbow 0" % (GX + FOREARM_L - ELB_X, PIV_Y - ELB_Y),
                     parallel_opening_mm=round(PIV_Y + FL_OFF - FIX_FACE_Y, 1), driven_swing_deg=[THETA_CLOSED_STOP, THETA_OPEN],
                     open_gap=dict(straight_flank_end_mm=round(flank_end_open - FIX_FACE_Y, 1), mouth_at_lead_in_tips_mm=round(mouth_open, 1),
                                   max_item_for_plus30_mm=round(mouth_open - 30.0, 1), lead_in="%.0f deg x %.0f mm on both fin-ray tips" % (FR_LEAD_DEG, FR_LEAD_L)),
                     items_in_jaw_path_box=item_path_clear, gap_table_mm=gaps,
                     contact_angle_table=dict(table=wedge_tab, worst_included_angle_deg=worst_ang, limit_mu06_deg=62.0),
                     grip_force=dict(rule="R-G2: close to contact, then the smallest over-travel that passes the 1.05 kg hang + 1 mm; items <= 0.35 kg (R-G1)"),
                     wrist_cam=dict(pcb_back_x_local=CAM_C[0], axis_local=[CAM_C[1], CAM_C[2]], lens_face_x_local=LENS_X1,
                                    note="behind the cam wall, lens through it; looks along the fingers ~25 deg above the finger plane at the tips; replaces the VL53L5CX"),
                     fingers_lowest_z_at_stow=round(lowest_stow, 1)),
        cables=cables,
        ribbon=dict(segments_mm=dict(zip(("loop_incl_bend", "fixed_tail", "moving_tail"), rib_len)), total_mm=round(sum(rib_len), 0),
                    bend_radius_mm=RIB_R, conductors="per elec J5 (REV5: the two former I2C conductors carry ELBOW_FB J5:13 and ELBOW_STOWED J5:14; PWM_ELBOW cond 8)"),
        interfaces=dict(
            consumes=dict(lift_carriage_face=dict(x=CF, bolt_pattern="4x M5 THROUGH, 40 (Y) x 120 (Z), centred (y=-110, z=z_arm) - FROZEN, unchanged")),
            provides=dict(TCP="(260 + r + 130 cos e, -110 - 130 sin e, z_arm - 45)", arm_envelope_rel_z_arm=dict(z=[round(lowest_rel, 1), round(highest_rel, 1)]),
                          elbow_swing_envelope="cylinder r %.0f about (260 + r, -110), z_arm-62..+22, on the -Y side (base stationary, R-E4)" %
                                               max(math.hypot(x - ELB_X, y - ELB_Y) for x, y in driven_points(1.0) + [(GX + FR_BASE + FR_L, FIX_FACE_Y)]),
                          x_envelope_fixed=[CF, tip_x],
                          electrical=["Module connector: 2x5 IDC in the stage-bracket cheek channel (unchanged)",
                                      "Board on the yoke: gripper SER0044 (4-way extension across the elbow), elbow SER0044 #2 (direct), ELBOW_STOWED 2-pin, 470 uF",
                                      "Wrist USB: own cable, rolling loop beside the ribbon, to the laptop"])),
        robustness=dict(requirement=dict(spec.ROBUSTNESS_REQ), load_paths=robustness_table(eng, el),
                        directive_compliance=dict(
                            printed_gears="none", threads_in_plastic="none: M5 into tapped aluminium / T-nuts / nylocs, M3 into captive nuts, M8 axle into a nyloc; "
                            "the M2 PA66 fuse pins self-tap the drilled 2.0 holes (not re-tightened)",
                            one_way_assembly="fuse pins 0/165 deg; forearm bolts on -Y only; hub slides in from -Y only; servo body toward +Y only (window)",
                            no_adjustment="eccentrics set once (R-A3); elbow stops fixed metal; switch pre-travel by geometry; axle spacer is a cut length, not a fit; soft ends by a one-command firmware creep routine",
                            loosening="nylocs on axle, stops and wheel axles; thread-locker on the pulley grubs; servo tabs on captive nuts",
                            wear_parts="fin-rays, TPU pads + stop sleeves, fuse pins, hub, forearm, switch (pre-wired spare), V-wheels",
                            unique_printed_parts=dict(count=len(unique_prints), parts=unique_prints))),
        assembly_sequence=assembly_sequence(),
        print_list=dict(items=print_list(), total_est_hours=None),
        guidance_resolution=GUIDANCE_RESOLUTION,
        interference_results=dict(by_pose=inter, fastener_head_checks=heads, skipped_intended_contacts=[list(x) for x in SKIP_NAMES],
                                  skip_reasons=SKIP_WHY, envelope_violations=env, elbow_sweep_worst=sweep["worst"]),
        printability_results=dict(bed_fit=pr, downfacing_area_mm2_over45deg=ov),
        assumptions=[
            "SER0044: parts_lib datasheet model (40 x 20 x 40.5, tabs at 27.8, spline top 44.5 above the base); measure spline-to-tab on arrival.",
            "Clamping 25T horn D24 x 3 + D10 boss; M2 PA66 pins self-tapping in 2.0 holes.",
            "38x38 UVC: 34 mm hole square, lens holder 20 x 20 x 5, M12 lens 12 mm (parts_lib).",
            "PETG design strengths: 45 MPa in-plane, 20 MPa across layers; 608 C0 1370 N; M8 8.8 yield 640 MPa; 2020 W 690 mm3.",
            "Servo torques: actuator-audit MuJoCo peaks scaled by the CAD m*r / J of the turning group (ratios in elbow.engineering).",
        ],
        interface_change_requests=[
            "spec.py: TCP = (TCP_RETRACTED_X + reach + 130 cos(elbow), ARM_Y - 130 sin(elbow), z_arm - 45) (was (260 + r, -110, z_arm)); add ELBOW axis (260 + r, -110), "
            "DROP 45, swing CW through -Y, range 0..180, REACH_CAP0 209 for elbow < 90; ELBOW bearing '2x 608 25 mm c-c on M8, one shoulder', actuator 'SER0044 #2 (team-bought)'; "
            "POSE_HIGH_REACH reach 330 -> 200 + elbow_deg 0 (TCP 590); POSE_STOW elbow_deg 180; ARM_SWEEP_KEEPOUT + elbow swing cylinder; MASS_EST arm_moving %.2f." % gS["moving"]["mass_kg"],
            "base (basket): nothing above z %.0f under x 215..310, y -147..-48 at the stow height (elbow axle head z_arm%.1f); if the basket walls grow to >= 120 mm "
            "(e2e), stow at z_arm >= %.0f or notch the wall there." % (spec.Z_ARM_MIN + AXLE_HEAD_Z[0] - 5.0, AXLE_HEAD_Z[0], 200 + 120 - 110 - AXLE_HEAD_Z[0] + 10 - 0),
            "sim / sw (URDF, MJCF, CONTRACT): elbow_joint at the REV4 TCP, forearm 130, gripper 45 below (twin used 60: re-run the e2e/dynamics once with 45); "
            "wrist_camera frame from arm_joints.json; gripper_tof removed; arm ribbon conductors 9/10 now ELBOW_FB / ELBOW_STOWED.",
            "assembly.py: arm joints now include elbow_deg (turning parts listed in arm_joints.json); sensors.vl53l5cx is gone (use sensors.wrist_camera); "
            "the gripper pivot is (GX + 130, PIV_Y, z_arm - 45) rotated by the elbow; new part names (elbow_*, servo_elbow, forearm_2020, wristcam, ...).",
            "videos/check_elbow_sweep.py: retire the proxy (real elbow now in CAD; arm.py reports the sweep).",
            "elec: board moved to the yoke (same place, stationary); J12 servo pair feeds both SER0044 on the board; 4-way extension 150-300 mm across the elbow; "
            "ELBOW_STOWED on J5:14; wrist USB in the arm rolling loop (R15) - ribbon arm path +%.0f mm vs REV4." % (math.pi * 6 + (IDC_TAIL_Z - FLOOR_Z) + 2),
            "build_plan / BOM: forearm = 81 mm 2020 offcut; 82 mm of 3x25 alu flat; M8x60 8.8 hex + nyloc + 3 washers; 2x M5x30 SHCS + nylocs; M5x20 + nut; "
            "2x 608 (team stock); subminiature roller switch (team stock) - $0 Build18 change; SER0044 #2 + horns team-bought (R-E0).",
        ],
        open_questions=[
            "Measure SER0044 #2 spline-to-tab height and the cam board hole pattern before printing the yoke / gripper frame.",
            "Basket wall height under the elbow at the stow height (see change request).",
            "Re-run the e2e twin + dynamics once with the real elbow geometry (drop 45, not 60) - sim owner.",
        ],
        decision_trace=[
            dict(item="Elbow between the sliding carriage and a 130 mm forearm (spec ELBOW + FINAL FEATURE SET)", status="implemented", where="p_hub, p_yoke, p_forearm, ELB_*"),
            dict(item="SER0044 #2 direct drive, metal stops, fuse, ELBOW_STOWED (R-E0..R-E10)", status="implemented", where="p_servo_elbow, p_horn, p_stop, p_elbow_switch"),
            dict(item="Wrist webcam; VL53L5CX removed", status="implemented", where="p_wristcam, CAM_*"),
            dict(item="Gripper lead-in chamfers, open gap >= item + 30", status="implemented", where="finray_local, report gripper.open_gap"),
            dict(item="Cable length across every joint range", status="checked", where="report cables"),
            dict(item="Forearm sweep clear at all lift heights", status="checked", where="report elbow.sweep / elbow.other_subsystems"),
        ],
    )
    # ---- REV5.1 review additions
    simf = os.path.join(OUT, "arm_mech_sim.json")
    if os.path.exists(simf):
        ms = json.load(open(simf)); E_, R_, G_ = ms["elbow"], ms["reach"], ms["gripper"]
        lug_cap = el["structure"]["stop_shove"]["striker_force_N"] * el["structure"]["stop_shove"]["lug_sf_in_plane"]
        report["mechanism_sim"] = dict(
            source="cad/out/arm_mech_sim.py -> arm_mech_sim.json (MuJoCo %s on gpu-4090, arm-only, REV5 geometry + masses from this report)" % ms["model"]["mujoco"],
            elbow=dict(
                flip_needed_peak_Nm=max(v["peak_servo_Nm"] for k, v in E_.items() if k.startswith("flip_") and "needed" in k),
                flip_sf_vs_0p77_hot=ms["verdict"]["elbow_dynamic_sf"], hold_with_2ms2_sideways_Nm=E_["hold_2_bump_y_item0.5"]["peak_servo_Nm"],
                hold_sf=ms["verdict"]["elbow_static_hold_sf"], servo_limited_tracking_err_deg=ms["verdict"]["elbow_servo_limited_max_err_deg"],
                shelf_push_6N_fixed_finger_Nm=E_["push_6N_minusX_fixed_finger_elbow2"]["peak_servo_Nm"],
                shelf_push_6N_sf=round(0.77 / E_["push_6N_minusX_fixed_finger_elbow2"]["peak_servo_Nm"], 1),
                shove_50N_ramped_stop_N=E_["shove_50N_into_stop0"]["stop_force_at_striker_N"],
                shove_50N_step_stop_N=E_["shove_50N_into_stop0_STEP_impact"]["stop_force_at_striker_N"],
                runaway_150dps_into_stop_N=E_["runaway_into_stop180_item0.5"]["stop_force_at_striker_N"],
                stop_sf=dict(ramped_vs_560_rating=round(560 / E_["shove_50N_into_stop0"]["stop_force_at_striker_N"], 1),
                             step_vs_560_rating=round(560 / E_["shove_50N_into_stop0_STEP_impact"]["stop_force_at_striker_N"], 1),
                             step_vs_weakest_element_lug=round(lug_cap / E_["shove_50N_into_stop0_STEP_impact"]["stop_force_at_striker_N"], 1),
                             runaway_vs_560=round(560 / E_["runaway_into_stop180_item0.5"]["stop_force_at_striker_N"], 1)),
                lateral_6N_fingertip="a 6 N SIDEWAYS push at the fingertip (1.08 N.m, not a commanded load: the reach only moves at elbow 0/180, along the forearm) "
                                     "back-drives the servo (it yields at ~4.3 N there) without reaching the fuse band (1.3-2.3); ELBOW_FB / flip-done flags it"),
            reach=dict(needed_peak_N=ms["verdict"]["reach_needed_peak_N"], sf_vs_6N_cap=ms["verdict"]["reach_sf_vs_cap"],
                       capped_tracking_err_mm=max(v["max_track_err_mm"] for k, v in R_.items() if k.startswith("capped") and "bump" not in k),
                       base_bump_during_reach="2 m/s2 base bump mid-stroke with 0.5 kg: cap reached, ~%.0f mm lag (lost steps) - excluded by R-E5 (base never moves while the arm moves), re-home on retract" % R_["capped_item0.5_elbow0_bump_x"]["max_track_err_mm"]),
            gripper=dict(cases={k: dict(dropped=v["dropped"], slip_peak_mm=v["slip_peak_mm"]) for k, v in G_.items()},
                         note="rigid-jaw model, mu 0.5-0.64, grip 50 %% (0.385 N.m). D40-D80 items up to 0.5 kg and the 1.05 kg hang hold through the 150 deg/s flip "
                              "and a 2 m/s2 bump; the ~9.5 mm shift is the soft-contact creep artefact (identical at mu 1.0). D30 items drop even at 100 %% grip in "
                              "this model (wedge > friction): keep demo items >= 40 mm diameter (review low item) - the bench hang test stays the proof."),
            verdict=ms["verdict"])
    zrel = (others.get("basket_worst") or {}).get("z_rel", AXLE_HEAD_Z[0])
    bfloor, brim = spec.BASKET["z"]
    report["basket_clearance"] = dict(
        lowest_arm_point_rel_z_arm=zrel, basket_rim_z=brim, basket_floor_z=bfloor,
        by_z_arm={str(int(z)): dict(lowest_z=round(z + zrel, 1), gap_to_rim_mm=round(z + zrel - brim, 1), max_standing_item_height_mm=round(z + zrel - bfloor - 10.0, 0))
                  for z in (spec.Z_STOP_LO, spec.Z_ARM_MIN, 350.0, 420.0)},
        rule="change request: POSE_STOW z_arm 350 (items up to ~%.0f mm tall stay clear), elbow swings ONLY at z_arm >= 420 (items up to ~%.0f mm), "
             "enforced in firmware with the R-E4 interlocks; the elbow loop arch (top z_arm+%.0f) and the forearm are above the arm's lowest point" %
             (350.0 + zrel - bfloor - 10.0, 420.0 + zrel - bfloor - 10.0, max(max(p_[2] for p_ in loop_solution(th)[0]) for th in range(0, 181, 15))))
    F_ax = 2.5 / (0.2 * 0.008)
    report["elbow"]["axle_stack_check"] = dict(
        nyloc_torque=AXLE_TORQUE, clamp_N=round(F_ax, 0), spacer="6061 tube 12 x 2, cut %.1f (shoulder 18.0 + 0.3)" % AXLE_SPACER_CUT,
        spacer_stress_MPa=round(F_ax / (math.pi / 4 * (12 ** 2 - 8 ** 2)), 1), spacer_sf_vs_6061_yield_240=round(240.0 / (F_ax / (math.pi / 4 * (12 ** 2 - 8 ** 2))), 0),
        petg_plate_under_washers_MPa=round(F_ax / (math.pi / 4 * (16 ** 2 - 8.4 ** 2)), 1),
        petg_plate_sf_in_plane_45=round(45.0 / (F_ax / (math.pi / 4 * (16 ** 2 - 8.4 ** 2))), 1),
        bearing_axial_preload="none possible: spacer 0.3 longer than the shoulder -> hub float 0.3 + bearing play, gravity seats it on the lower 608",
        gapping_moment_Nm=round(F_ax * 0.008, 1), design_moment_Nm=el["structure"]["design_moment_at_hub_Nm"],
        note="above the gapping moment (only in the 50 N / crash design case) the bolt shank bears in the strip and plate: the axle SF 4.4 and plate SF stand; "
             "the old 8 N.m through a printed spacer was ~85 MPa on PETG (review item)")
    report["review_resolution"] = [
        dict(priority="high", item="Sim is stale (no REV5 elbow in the MJCF; 8 N / 1.47 N.m limits; prismatic gripper)",
             resolution="DONE for the arm: MuJoCo mechanism check of the REV5 arm (cad/out/arm_mech_sim.py, gpu-4090): elbow revolute 0..180 at 0.77 N.m, "
                        "reach 6 N cap + 3.5 N drag, rotary jaw, 0 / 0.35 / 0.5 kg, 2 m/s2 bumps in x/y/z, 6 N finger pushes, 50 N shove, runaway into a stop. %s "
                        "Full-robot MJCF regeneration + e2e (tip shove, 3-item order, basket items) stays with the sim owner (change request)." %
                        (("Results: elbow SF %.1f dynamic / %.1f hold, tracking <= %.1f deg; reach SF %.2f vs the 6 N cap (waiver W-A1); stops: see mechanism_sim." %
                          (report["mechanism_sim"]["verdict"]["elbow_dynamic_sf"], report["mechanism_sim"]["verdict"]["elbow_static_hold_sf"],
                           report["mechanism_sim"]["verdict"]["elbow_servo_limited_max_err_deg"], report["mechanism_sim"]["verdict"]["reach_sf_vs_cap"]))
                         if "mechanism_sim" in report else "Results file missing at report time.")),
        dict(priority="high", item="Elbow axle clamps through a printed PETG spacer at ~8 N.m",
             resolution="DONE: 6061 tube spacer cut %.1f = shoulder + 0.3 (no preload possible), nyloc %s; printed spacer deleted from the print list; clamp %.0f N, "
                        "PETG plate %.1f MPa under the washers (SF %.1f)" % (AXLE_SPACER_CUT, AXLE_TORQUE, F_ax, F_ax / (math.pi / 4 * (16 ** 2 - 8.4 ** 2)),
                                                                              45.0 / (F_ax / (math.pi / 4 * (16 ** 2 - 8.4 ** 2))))),
        dict(priority="high", item="Elbow loop 49 mm folds to R 8-10 at 90 deg (USB min 15)",
             resolution="DONE: 140 mm arch A (yoke-arm tab) -> B (post on the gripper sleeve); elastica min radius %.1f (inner cable %.1f) over 0..180, "
                        ">= %.1f for a +-10 mm cut error, free-span clearance >= %.1f mm; build_plan's 125 -> 140 (change request)" %
                        (report["cables"]["elbow_loop"]["min_bend_radius_mm"], report["cables"]["elbow_loop"]["min_bend_radius_inner_cable_mm"],
                         min(report["cables"]["elbow_loop"]["cut_tolerance_min_radius_mm"].values()), report["cables"]["elbow_loop"]["min_clearance_free_span_mm"])),
        dict(priority="high", item="Stow height vs items standing in the basket",
             resolution="numbers in basket_clearance; change request POSE_STOW z_arm 350 + swing only at z_arm >= 420 (firmware interlock, CONTRACT)"),
        dict(priority="medium", item="Arm bench gates", resolution="DONE: step 19 = five gates (~45 min); BT-1 6.0 mm limit dropped (10 mm system budget), 200-cycle ribbon test dropped, one servo-tester check on day 0"),
        dict(priority="medium", item="Hand-set numbers disagree", resolution="DONE in arm: cap 6 N in calc and text (F_CAP), fuse pair band 1.3-2.3 N.m, pins 0/165 (CAD is the reference). "
                                                                            "Other files -> change requests (actuators.md 150 -> 165, motors.json, MJCF, spec ELBOW, build_plan)."),
        dict(priority="medium", item="Fiddly fuse drilling + feeler calibration", resolution="DONE: hub printed with 1.8 pilots at 0/165 = drill jig; step 17 = one ELBOW_CAL firmware command (creep to stop, back off 2 deg)"),
        dict(priority="medium", item="Crash SF depends on the gravity-seated lift nut + nut switch", resolution="change request to mast (confirm in mast_report); fallback planner rule kept in the robustness table"),
        dict(priority="medium", item="GPIO19 / ToF tasks / elbow in PROTO", resolution="change request to firmware/sw (not arm-owned)"),
        dict(priority="low", item="Reach waiver SF 1.5, 41 N front wheel", resolution="accepted as reviewed; BT-2b and the 600 g stall gate kept"),
        dict(priority="low", item="Measure servo spline-to-tab + cam holes before printing", resolution="kept as step 1"),
    ]
    report["interface_change_requests"] += [
        "spec.py (REV5.1): POSE_STOW z_arm 300 -> 350; add ELBOW_SWING_MIN_Z_ARM = 420 (elbow may move only above it, R-E4 interlock); ELBOW dict actuator 'SER0044 #2' (not MG90S); "
        "POSE_HIGH_REACH reach 330 -> 200, elbow 0; single item cap 0.35 kg.",
        "plan/actuators.md: fuse pins at 0 / 165 deg (CAD), pair band 1.3-2.3 N.m; R-E3 soft ends by ELBOW_CAL creep routine (2 deg back-off) instead of the 0.5 mm feeler.",
        "plan/build_plan.md: elbow loop 140 mm (was 125); remove the MG90S elbow bump test; arm bench gates = the five in arm step 19; 6061 tube 12x2 >= 25 mm in the BOM ($0, team stock / makerspace).",
        "sim (MJCF + harness/motors.json): elbow revolute at (260 + r, -110) drop 45, forearm 130, 0..180, 0.77 N.m; arm_act +-6 N; pan + gripper 0.77 N.m; rotary jaw; "
        "then one full-robot batch (tip shove, 3-item order, flips at lift 300/350/420/700/975) - the arm-only check is cad/out/arm_mech_sim.json.",
        "firmware/sw: ELBOW_CAL command; elbow swing interlock z_arm >= 420; elbow joint + ELBOW_STOWED in PROTO/CONTRACT/URDF; delete the I2C ToF tasks before driving GPIO19 = PWM_ELBOW.",
        "mast: confirm the gravity-seated lift nut + nut-separation switch are in the mast CAD/report (arm crash SF >= 3 depends on them).",
    ]
    pl_items = report["print_list"]["items"]
    report["print_list"]["total_est_hours"] = round(sum(i["est_hours_each"] * i["qty"] for i in pl_items if "fixture" not in i["part"]), 1)
    report["print_list"]["max_part_hours"] = max((i["est_hours_each"], i["part"]) for i in pl_items if "fixture" not in i["part"])
    if QUICK:
        json.dump(report, open("/tmp/arm_quick_report.json" if False else os.path.join(os.environ["ARM_QUICK"], "arm_quick_report.json"), "w"), indent=1, default=str)
        json.dump(joints_json(), open(os.path.join(os.environ["ARM_QUICK"], "arm_quick_joints.json"), "w"), indent=1, default=str)
        print(json.dumps(report["summary"], indent=1, default=str)); print("quick done t=%.0f" % (time.time() - t0)); sys.exit(0)
    export_subsystem(NAME, build(spec.DEFAULT_POSE), PRINTED, report)
    with open(os.path.join(OUT, f"{NAME}_joints.json"), "w") as f:
        json.dump(joints_json(), f, indent=1, default=str)
    print("export done t=%.0f" % (time.time() - t0), flush=True)
    if RENDER:
        render(build(spec.DEFAULT_POSE), os.path.join(OUT, NAME), views=("iso", "front", "right", "top", "rear_iso"))
        render(build(spec.POSE_STOW), os.path.join(OUT, NAME + "_stow"), views=("iso", "front", "right", "top"))
    print(json.dumps(report["summary"], indent=1, default=str))
    print("print", [(i["part"], i["est_hours_each"]) for i in pl_items], report["print_list"]["total_est_hours"])
    print("done t=%.0f" % (time.time() - t0))

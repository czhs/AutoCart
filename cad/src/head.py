"""AutoCart HEAD subsystem - REV3.6 (2026-12-05): pan actuator SER0044 (PWM, analog feedback, tabs) -> team-owned Feetech STS3215
7.4 V bus servo (ID 7, own 7.0 V bus; real geometry from the vendor STEP). Servo pocket + 4 seat posts (4x M2 self-tappers up into the
case bottom-face holes); horn top / rim / bracket / camera pose / drum / pads / yaw stop / module boundary / USB loop UNCHANGED.
Yaw stop is simply +-120 (the STS3215 has no internal end stop), soft +-117; J6 = 3-wire 7 V bus leg.
REV3.5 (2026-11-22): rev3.4 + review fixes (module-aware: END_EFFECTOR so100 | elbow; one striker/stop
bolt length M5x35; lobe-to-rim RIB; go/no-go checks; pan-repeatability gate; servo-travel-driven stop angle).
REV3.4: rev3.3 + CR-MECH1 metal yaw stop (the PETG lug contact is gone).
REV3.3: rev3.2 + review fixes (assemblable cable path, drum window, XH-4 outside the
drum, yaw stop +-120 / soft +-117, 0.5 mm tilt gap, captive mast bolts, rim index notch).
REV3.2: rev3.1 + CR-H1 pads + R-H2 external yaw stop + keyed C270 + iPhone provision.

What it is (the simplest robust head that meets the requirements):
  * ONE actuator: a Feetech STS3215 7.4 V bus servo (team-owned, SO-100 housing; 360 deg 12-bit magnetic encoder, position mode, NO
    internal end stop) DIRECT-DRIVES the pan stage: soft +-117 (software + the servo's angle-limit registers), EXTERNAL metal stop +-120
    (protects the camera USB loop if the servo is mis-commanded or mis-calibrated). No belt, no bearings, no homing switch, no tilt axis.
  * Pan stage = cam_bracket: a Ø78 RIM (on the stock Ø20 horn, 4x M3 on Ø14) + the portrait C270 saddle at fixed tilt -40.
  * CR-H1: the cradle is a DRUM - floor + skirt r 35..38 with 4 raised pads 1.0 mm under the rim. A tilt shove lands the rim on the pads
    after 0.8-1.1 deg (0.5 mm gap); the servo output never carries it.
  * CR-MECH1 (rev3.4) yaw stop = the R-E1 elbow stop: STRIKER = M5x35 SHCS hanging HEAD-DOWN from a 10 mm rim lobe at r 45 with a
    TPU 95A sleeve captured under its head; two STOP BOLTS = M5x35 SHCS head-up with the same TPU sleeve captured under the head, standing
    in PETG lugs (bolt in bearing, side-entry nyloc) at +-48.5 deg. Every contact is steel-TPU-steel (head-to-head never: 3.5 mm apart
    in z); the print only carries the bolts in bearing. A yaw shove at the end of travel goes striker -> stop bolt -> lug -> skirt -> mast.
  * Keyed C270 saddle (shell on, clip removed, portrait): boot slot in the back plate + key bar across the front window top.
  * iPhone provision: 2 M3 nut traps in the rim underside + centre tick; phone keep-in (landscape, -Y side, CG 11 mm off-axis) checked.
  * USB lead: bracket P-clip -> rim slot 18 x 10 (USB-A plug passes) -> free loop INSIDE the drum (no pinch points) -> floor P-clip
    -> floor NOTCH (open to the -X skirt window: the cable is laid in, no plug to thread) -> mast.
  * Skirt WINDOW at -X (160..207 deg, z 0..30): floor P-clip tightened and USB loop inspected with the bracket on.
  * Servo stock 3-pin bus lead -> -X end-wall slot -> floor notch -> JST-XH 4 mated BELOW the cradle (1 V+ 7.0 V, 2 GND, 3 DATA, 4 empty;
    "7.4 V HEAD ONLY - never on the 12 V arm bus"), reachable without touching the bracket.
  * No-servo fallback: one M3x20 through the hub into a captive nyloc pins the head at pan 0.

  * MODULE-NEUTRAL (rev3.5): nothing in the head changes between the SO-100 (default) and the elbow module (same 2x M5, J6 XH-4, USB);
    only the view-study targets and the step-9 check follow spec.END_EFFECTOR. With the SO-100 the head camera is the ONLY grasp sensor
    (look-then-reach), so pan REPEATABILITY is a day-0/1 gate (step 7); the M3x20 pin at pan 0 is its fallback.

Printed: head_cradle (PETG), cam_bracket (PETG, +1 spare), stop_sleeve_tpu x3 + 3 spares (TPU; same part as the elbow stop sleeves, but
printed with the head in EVERY module configuration - SO-100 bumper-nose batch). Module boundary: 2x M5x20 into the mast top bores
(captive in the pad sleeves, tightened through the rim access holes at pan 0) + ONE 4-way latching JST-XH (below the cradle; 3 wires
used: 7 V bus) + the webcam's own USB lead.

Head-local frame: origin on the pan axis (-165, -85) at the mast top face z = 1110; axes parallel to global. Pan 0 = optical axis +X,
+pan = CCW about +Z. Unreachable wedge (+-120 .. 180) is at +X for the striker (pan-frame -X) - that is where the stop bolts sit.
"""
import os, sys, math, json
import numpy as np
import cadquery as cq

sys.path.insert(0, os.path.dirname(__file__))
import spec
from common import (bbox, render, interferences, check_printable, export_subsystem, vslot,
                    C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK, OUT)

NAME = "head"
REV = "rev3.6 (pan servo SER0044 -> STS3215 7.4 V bus servo ID 7; stop simply +-120; camera pose unchanged), 2026-12-05"
MODULE = getattr(spec, "END_EFFECTOR", "elbow")             # "so100" (default) | "elbow" - head hardware is identical; targets/checks differ

# ---------------- interface / frame ----------------
MAST_AX, MAST_AY = spec.MAST_AXIS_XY                 # (-165, -110)
AX, AY = MAST_AX, MAST_AY + 25.0                     # DECIDED pan axis (decision_head.md s4): (-165, -85)
Z0 = spec.HEAD_BASE_Z                                # 1110 mast top face
BORES = [(x - AX, y - AY) for x, y in spec.MAST_TOP_BORES_XY]      # local (-10,-25), (10,-25)
MAST_LOC = dict(x=(spec.MAST["x"][0] - AX, spec.MAST["x"][1] - AX), y=(spec.MAST["y"][0] - AY, spec.MAST["y"][1] - AY))  # x -20..20, y -35..-15

# ---------------- pan servo: Feetech STS3215, 7.4 V version (team-owned; same housing as the 12 V SO-100 servos) ----------------
# rev3.6: geometry = vendor STEP cad/so100/vendor/step/STS3215_03a.step (TheRobotStudio SO-ARM100, Apache-2.0), measured 2026-12-05.
#   STEP frame: output axis +Z at (12.5, 0); case 45.4 x 24.8, z -15.9..15.9 over the covers (main body -14.4..14.4); Ø9 output boss
#   14.7..16.2; stock Ø20 x 2.5 disc horn 16.2..18.7, horn screw head to 20.2; 4 horn holes Ø2.5 (tapped M3) on Ø14 at 45/135/225/315;
#   rear passive horn Ø20 at -17.7..-15.6 (NOT fitted on the head: removed from the model); 2 bus connectors on the bottom face at
#   x -1.55 (pins vertical, to z -19.4); case holes Ø1.5 (M2 self-tapping) on the bottom face at (4.2, +-10.25) and (-20.3, +-10.25);
#   a 1.8 mm raised pad on the bottom face at x -17.4..-7.4, y +-9.2 (the far seat posts start 0.3 mm past it).
# Head-local: Rz 180 (body toward +X, as the SER0044 was) with the horn top on HORN_TOP 56.5 (UNCHANGED -> rim, pads, stop columns and
# the camera pose do not move). The shorter case sits higher: bottom face 21.9 on 4 printed seat posts, 4x M2 up into its bottom holes.
SV_STEP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "so100", "vendor", "step", "STS3215_03a.step")
SV = dict(L=45.4, W=24.8, shaft_x=10.2, step_shaft_x=12.5, step_horn_top=18.7, step_case_bot=-15.9, step_body_top=14.4,
          step_holes_x=(4.2, -20.3), hole_dy=10.25, step_bot_pad_x=(-17.4, -7.4), horn_r=10.0, horn_t=2.5, mass=0.055,
          stall_Nm=1.80, stall_hot_Nm=1.50)            # 7.4 V STS3215: 19.5 kg.cm at 7.4 V -> ~1.8 N.m at the 7.0 V bus (ESTIMATE), ~1.5 hot
HORN_TOP = 56.5                                      # horn top = rim underside (abs 1166.5), unchanged since rev3.2: keeps the camera pose
SV_DZ = HORN_TOP - SV["step_horn_top"]               # 37.8: STEP z -> head-local z
SV_BASE_Z = SV_DZ + SV["step_case_bot"]              # 21.9 case bottom face = seat-post tops
SV_TOP_Z = SV_DZ + SV["step_body_top"]               # 52.2 case top beside the output boss
SV_X0 = -SV["shaft_x"]                               # body spans x -10.2 .. +35.2 (shaft on the pan axis, body toward +X)
SV_HOLES = [(SV["step_shaft_x"] - hx, s * SV["hole_dy"]) for hx in SV["step_holes_x"] for s in (-1, 1)]   # local (8.3 | 32.8, +-10.25)
CLR = 0.4                                            # servo pocket clearance per side

# ---------------- cradle ----------------
WALL = 3.0
POCKET = dict(x=(SV_X0 - CLR, SV_X0 + SV["L"] + CLR), y=(-SV["W"] / 2 - CLR, SV["W"] / 2 + CLR))      # -10.6..35.6, +-12.8
CR_X = (POCKET["x"][0] - WALL, POCKET["x"][1] + WALL)  # -13.6 .. 38.6 servo block
CR_Y = (POCKET["y"][0] - WALL, POCKET["y"][1] + WALL)  # -15.8 .. 15.8
BLOCK_TOP = 40.0                                     # pocket walls guide the case z 21.9..40 (side walls stay low: USB loop room)
END_CAP_X0 = SV_X0 + SV["L"] - 4.0                   # 31.2: +X end cap to the skirt top - the servo tail (corner r 37.3) passes the skirt r 35
SEAT = dict(dx=3.0, y_in=6.0, plate=3.0, cb_d=4.2, hole_d=2.4, screw="M2x6 self-tapping (STS3215 / SO-100 kit case screws)")
LEAD_SLOT_W = 6.0                                    # -X end-wall slot (open top) for the stock 3-pin bus lead, laid in
PAD = dict(x=(-24.0, 24.0), y=(-38.0, -12.0), t=8.2, lip=2.0)    # pad over the mast only: 8.2 clamped PETG over 8.0 sleeves; 2 mm lip
MAST_SOCKET = dict(x=(MAST_LOC["x"][0] - 0.3, 60.0), y=(MAST_LOC["y"][0] - 0.3, MAST_LOC["y"][1] + 0.3))   # open to +X
STOP_GAP = 0.5                                       # rev3.3: nominal rim-to-pad gap, accept 0.3..0.8 (feeler), NO shimming
STOP_TOP = HORN_TOP - STOP_GAP                       # 55.5
# CR-H1 (robustness_power.md): tilt catch = a round SKIRT r 34..38 with 4 raised PADS at r 34..38 (8 mm wide, 45/135/225/315 deg),
# pad tops 0.5 mm under the pan-stage RIM (r 39). A shove lands the rim on the pads after ~0.8 deg - the servo output never carries it.
SKIRT = dict(r_in=35.0, r_out=38.0, top=STOP_TOP - 1.0)          # 3 mm wall; skirt top 55.0; pads raised 1 mm to 56.0
PADS = dict(w=8.0, ang=(45.0, 135.0, 225.0, 315.0), top=STOP_TOP)
FLOOR_T = 2.0                                        # drum floor z -2..0 (first layers), cable hole at -X/-Y
# rev3.3 (review H1/H2): floor NOTCH = the old cable hole opened through the floor + skirt bottom to the outside, under a skirt WINDOW.
# Cables are LAID IN from outside (no plug or XH housing has to pass a closed hole). Window between the 135 and 225 pads, 11.5 mm below
# the striker head (z 41.5) and on the far side from the stop bolts; it gives access to the floor P-clip and a view of the USB loop.
CABLE_NOTCH = dict(x=(-41.0, -25.0), y=(-14.0, -7.0))
WINDOW = dict(a=(160.0, 207.0), z=(0.0, 30.0))         # skirt cut-out, cradle frame (chord ~28 mm at r 35)
IDX_GROOVES = (0.0, 90.0)                             # 1 x 1 mm vertical grooves on the skirt outer face (pan 0 / +90 index marks)
# CR-MECH1 (rev3.4) external YAW STOP at +-120 deg (soft +-117; rev3.6: the STS3215 has no internal end stop) = the R-E1 elbow stop (plan/actuators.md):
#   STRIKER (pan stage, pan-frame 180 deg, r 45): M5x35 SHCS HEAD DOWN, TPU 95A sleeve 5.2 x 9 x 10 captured between the head and the
#     rim-lobe underside, up through the 10 mm lobe, DIN 125 + M5 nyloc on top.  Column z 41.5..56.5 (head 41.5..46.5, sleeve 46.5..56.5).
#   STOP BOLTS (cradle, +-STOP_ANG, r 45): M5x35 SHCS HEAD UP, the same TPU sleeve captured under the head, down through a PETG lug into
#     a side-entry M5 nyloc.  Column z 40..55 (sleeve 40..50, head 50..55; 1.5 mm under the lobe that passes over it at the stop).
#   First contact = sleeve on sleeve (c-c 9.0); then steel head on TPU on both sides; the two steel heads are 3.5 mm apart in z, so the
#   load is NEVER steel-steel and never on a print face.  r 45 (not the elbow's 35): a striker at r 35 would cut through the CR-H1 skirt
#   (r 35..38, z <= 55) on every pan; r 45 is outside it and lowers the stop force by 22 %.
#   BOLTS: class 12.9 (black alloy, the normal kit SHCS) - NOT A2 stainless (A2-70 yield 450 MPa fails the dynamic case).
#   rev3.5: ONE length for all three (M5x35): an M5x30 in a lug engages only ~2.5 mm of the nyloc (below the nylon ring) -> loose stop.
# rev3.6: the STS3215 turns 360 deg (magnetic encoder, position mode, no internal end stop) and its centre is set in software
# (head_calibrate), so there is no servo-travel / spline-clocking margin any more: the stop is simply +-120.
YAW_STOP_DEG = 120.0
SLV = dict(od=9.0, id=5.2, l=10.0)                                   # TPU 95A stop sleeve (same part as the elbow R-E1 sleeves)
STRIKER = dict(r=45.0, ang=180.0, bolt="M5x35", bolt_l=35.0, head_d=8.5, head_h=5.0, washer_t=1.0, nut_h=5.0, hole=5.5)
STOP = dict(r=45.0, bolt="M5x35", bolt_l=35.0, head_d=8.5, head_h=5.0, nut_af=8.0, nut_h=5.0, hole=5.5)
STOP_CC = SLV["od"]                                                   # first contact: sleeve on sleeve, centre-to-centre 9.0
STOP_ANG = 180.0 - YAW_STOP_DEG - 2 * math.degrees(math.asin(STOP_CC / 2 / STOP["r"]))      # 48.52 deg (stop-bolt axis, cradle frame)
STOP_HEAD_TOP = HORN_TOP - 1.5                                         # 55.0 = 1.5 mm under the rim/lobe underside (HORN_TOP 56.5)
LUG_TOP = STOP_HEAD_TOP - STOP["head_h"] - SLV["l"]                   # 40.0 lug top = stop-sleeve seat
LUG = dict(boss_r=7.0, r0=38.0 - 0.5, bore_z0=12.0, nut_z=(17.2, 22.7), slot_w=8.2)   # Ø14 boss + web to the skirt; nyloc slot opens radially out
HORN_RECESS_R = 11.5                                # clearance around the rotating Ø20 horn above the case top
NUT_SLOT = dict(w=5.9, h=4.2)                        # side-entry M3 nyloc slot (fallback pin)
SLEEVE = dict(od=8.0, id=5.0, l=8.0, bore=7.9)       # alu spacer pressed into the pad: M5 clamp is metal to metal
PCLIP_EAR = dict(x=(-31.0, -19.64), y=(-6.0, 6.0), z=(-PAD["lip"], 5.0))   # -X: USB P-clip (fixed end of the loop), nyloc pocket from below
PIN = dict(xy=(0.0, -18.0), boss_r=4.5, nut_z0=40.0, screw="M3x20 SHCS")   # no-servo fallback pin at pan 0 (rev3.6: y -17 -> -18, 1.9 mm to the wider pocket)
XH4 = dict(x=(-33.0, -27.0), y=(-16.7, -4.3), z=(-28.0, -8.0), mass=0.004)  # rev3.3: mated JST-XH 4 pair hanging BELOW the floor notch

# ---------------- camera: Logitech C270, shell ON, monitor clip removed (PLACEHOLDER body - caliper at T0) ----------------
CAM = dict(L=72.0, W=32.0, D=30.0, lens_d=14.0, lens_h=1.0, lens_off=(0.0, 0.0), cable_u=24.0, boot_d=8.0, boot_l=12.0,
           mass=0.070, name="Logitech C270 body, shell on, clip removed (PLACEHOLDER 72 x 32 x 30)")
SAD = dict(c=0.5, t=2.5, t_end=3.0, lip=3.0, top_u=32.0, zip_u=(-22.0, 12.0), zip_w=5.5, zip_d=1.2,
           boot_slot_w=9.0, boot_clr=1.0, key_bar_u=(25.0, 31.0))
# KEYED C270: (1) the cable boot only fits a slot in the BACK plate (open at the top) -> upside-down is impossible (boot hits the
# back plate); (2) a KEY BAR across the top of the front window, 1.5 mm in front of the lens face -> a camera put in backwards
# (boot to the front) is stopped by the bar before it seats. The bottom end stop alone sets the height (boot has 1 mm clearance).
TILT_FIXED_DEG = -40.0                               # view study below; T0 measures the real FOV before printing
CAM_Y = 30.0                                         # saddle +Y of the pan axis: 4 horn screws + pin reachable from above
XC = 25.0                                            # camera body centre forward of the pan axis (pan 0)
HUB = dict(r=39.0, t=5.0, centre_d=7.0, screw_r=7.0, screw_ang=(45.0, 135.0, 225.0, 315.0))  # hub = RIM r 39; screws = STS3215 horn holes (Ø14, 45 deg)
LOBE = dict(r_tip=STRIKER["r"] + 8.0, w=16.0, t=10.0)   # rim lobe that carries the striker (pan-frame 180 deg): 16 wide, 10 thick
                                                     # (rim 5 + 5 boss grown UP from the rim, so the bracket still prints rim-down)
# rev3.5 (review M1): the 10 mm boss continues inboard as a RIB to r 14 on the pan-frame y -8..+1 band (clear of the USB slot corner at
# y +1.6, the P-clip tab, the phone M3 hole at (-22,-10) and the horn screws at r 7) so the striker's offset moment does not enter the
# 5 mm rim plate next to the USB slot.  Intrudes into the optional phone-foot keep-in: notch the foot (later print).
RIB = dict(r_in=14.0, y=(-8.0, 1.0), t=15.0)          # 15 tall incl. the 5 mm rim (10 tall = SF 1.9 at the dynamic bound)
ACCESS_D = 11.0                                      # rim holes over the 2 mast M5 at pan 0 (head + DIN 125 washer pass)
# rev3.3 (review H1): USB-A plug overmould ~16 x 8 (ESTIMATE, caliper day 0) -> closed rim slot 18 x 10 so the plug passes; moved
# off the striker lobe (pan-frame 155 deg) so the lobe root keeps its full section. Built at 180 deg and rotated by SLOT_ANG - 180.
SLOT_ANG = 155.0
CABLE_SLOT = dict(r=(23.0, 33.0), w=18.0)           # radial 23..33 (10), tangential 18
CLIP_TAB = dict(r=(18.0, 23.0), w=9.0, h=16.0)       # USB P-clip tab just inboard of the slot; P-clip on its outer face over the slot
# iPhone provision (R-H1): 2 M3 nut traps (from the rim underside) for a printed clamp foot + engraved centre tick at x = 0.
PHONE = dict(nut_xy=((-22.0, -10.0), (22.0, -10.0)), nut_af=5.6, nut_depth=2.6, tick=dict(x=0.0, y=(-30.0, -21.0), w=1.0, d=0.6),
             keepin=dict(x=(-84.0, 84.0), y=(-17.0, -5.0), z=(69.0, 150.0)), foot=dict(x=(-30.0, 30.0), y=(-19.0, -3.0), z=(61.5, 69.0)),
             mass=0.230 + 0.040, cg_r_max=15.0)

PETG = 1.27e-3                                       # g/mm3
FILL = 0.70                                          # wall-dominated small parts, 4 walls / 30 % gyroid (planning)
PAN_MECH = YAW_STOP_DEG                               # external yaw stop (the servo itself has none)
PAN_SOFT = YAW_STOP_DEG - 3.0                       # 117 (rev3.3 review H3: 3 deg under the stop): fw PAN limit 2.042 rad
SLEW_DEG_S = 90.0                                    # contract default pan_vmax 1.57 rad/s, pan_accel 3 rad/s^2 (never raise)
ACC_RAD_S2 = 3.0

# camera-frame basis (pan 0): n = view direction, u = image up (= sensor LONG axis, portrait), Y = image left
_t = math.radians(TILT_FIXED_DEG)
N_VEC = np.array([math.cos(_t), 0.0, math.sin(_t)])
U_VEC = np.array([-math.sin(_t), 0.0, math.cos(_t)])
SAD_N = CAM["D"] / 2 + SAD["c"] + SAD["t"]           # saddle outer half-depth along n (back plate / lip planes)
SAD_Y = CAM["W"] / 2 + SAD["c"] + SAD["t"]           # saddle outer half-width
SAD_U0 = -CAM["L"] / 2 - SAD["c"] - SAD["t_end"]     # saddle bottom-end outer face along u
BASE_TOP = HORN_TOP + HUB["t"]
# body centre height: the saddle's lowest corner (front-bottom) sinks 1 mm into the base plate
ZC = BASE_TOP - 1.0 - (SAD_N * N_VEC[2] + SAD_U0 * U_VEC[2])
CAM_C = (XC, CAM_Y, ZC)

ASSUMPTIONS = [
    "STS3215 (7.4 V version) = the vendor STEP cad/so100/vendor/step/STS3215_03a.step (SO-ARM100 repo, Apache-2.0), imported as the bought "
    "body: case 45.4 x 24.8 x 31.8 (covers), output shaft 10.2 mm from the +X end, stock Ø20 x 2.5 horn on a Ø9 boss, horn top 34.6 above "
    "the case bottom face (sets the 0.5 mm rim-to-pad gap, accept 0.3-0.8 by feeler), 2 bus connectors on the bottom face 14 mm from the "
    "shaft. Fixing: 4x M2 self-tapping (the STS3215 / SO-100 kit case screws) up through the 3 mm seat-post tops into the bottom-face holes "
    "(8.3 | 32.8, +-10.25 head-local; Ø1.5 pilots). Rear passive horn NOT fitted. Mass 55 g.",
    "Horn: the STS3215's stock Ø20 aluminium disc horn, 4 holes Ø2.5 (tapped M3) on Ø14 -> 4x M3x8 + medium threadlocker (0.5 mm under the "
    "horn, 1.3 mm clear of the case). DAY-0 CHECK that the holes are threaded; if not, M3x8 self-tapping into the aluminium is NOT allowed - "
    "tap M3. The horn's clocking on the spline is free: pan 0 is set in software (head_calibrate), not by the spline.",
    "STS3215 7.4 V: 19.5 kg.cm stall at 7.4 V -> ~1.8 N.m at the 7.0 V head bus (ESTIMATE, linear), ~1.5 N.m hot = design; a 2.5 N.m yaw "
    "shove overloads it (overload protection / torque limit) - the stop bolts and the pads carry the abuse loads, not the servo.",
    "Camera: Logitech C270 with the shell ON and the monitor clip removed, PLACEHOLDER body 72 (long) x 32 x 30 deep, lens Ø14 centred on the "
    "front face, cable boot on the back face 24 mm from the centre toward one end, 70 g incl. 100 mm of lead. Caliper the real shell at T0 "
    "and edit CAM; the saddle has 0.5 mm clearance per side. No teardown.",
    "C270 FOV from Logitech's 55 deg DIAGONAL: 640x480 4:3 -> 45.3 x 34.7 deg; 1280x720 16:9 -> 48.8 x 28.6 deg. Mounted in PORTRAIT the "
    "45.3 deg axis is vertical. T0 measures the real FOV in the mode used (640x480 may be a scaled crop).",
    "Printed mass = volume x 1.27 g/cc (PETG) x 0.70; print time = 0.3 h + mass_g / 10 g/h (A1, 0.2 mm, 4 walls) - order of magnitude, "
    "conservative for chunky parts.",
    "Mast top: the 2 centre bores are TAPPED M5 by the team (spec interface), >= 12 mm deep. Nothing of the lift above z 1100 in the "
    "cradle footprint (lift_top_cap top 1100, e-stop body z <= 1084).",
    "Head harness (rev3.6): 3 conductors (V+ 7.0 V, GND, DATA) ~1.3 m tray -> head = the STS3215's own half-duplex bus from the tray "
    "bus-servo adapter (7.0 V buck), servo ID 7 alone on that bus; JST-XH 4 at the head (pin 4 empty). '7.4 V HEAD ONLY - never on the "
    "12 V arm bus' (label at the XH and at the tray).",
]


# ---------------- small geometry helpers ----------------
def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _cyl(r, z0, z1, xy=(0.0, 0.0)):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((xy[0], xy[1], z0))


def _xcyl(r, x0, x1, y=0.0, z=0.0):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


def _sector(r0, r1, a0, a1, z0, z1, n=24):
    """Annular sector r0..r1, angles a0..a1 deg (CCW from +X), z0..z1."""
    R = 2.0 * r1
    A = [math.radians(a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    wedge = cq.Workplane("XY").polyline([(0.0, 0.0)] + [(R * math.cos(t), R * math.sin(t)) for t in A]).close().extrude(z1 - z0 + 2)
    ann = _cyl(r1, z0, z1).cut(_cyl(r0, z0 - 1, z1 + 1))
    return ann.intersect(wedge.translate((0, 0, z0 - 1)))


def _xzprism(pts, y0, y1):
    """Polygon in the XZ plane (pts = (x, z)) extruded from y0 to y1."""
    w = cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0)      # XZ extrudes toward -Y
    return w.translate((0, y1, 0))


def _cam_to_pan(wp):
    """Camera frame (x = view n, y = global Y, z = image up u, origin = camera BODY centre) -> pan frame at pan 0."""
    return wp.rotate((0, 0, 0), (0, 1, 0), -TILT_FIXED_DEG).translate(CAM_C)


def _cam_pt(xc, yc, zc):
    return np.array(CAM_C) + xc * N_VEC + np.array([0, yc, 0]) + zc * U_VEC


# ---------------- parts ----------------
def servo_local():
    """STS3215 (vendor STEP, rear passive horn removed) incl. the stock Ø20 horn: shaft on the local origin, body toward +X, horn top on
    HORN_TOP (head-local). Falls back to a plain case + horn block if the STEP is missing."""
    if os.path.exists(SV_STEP):
        s = cq.importers.importStep(SV_STEP)
        passive = _cyl(SV["horn_r"] + 0.05, SV["step_case_bot"] - 4.0, SV["step_case_bot"] + 0.3, (SV["step_shaft_x"], 0.0))
        s = s.cut(passive)
    else:
        s = _box(-22.7, 22.7, -SV["W"] / 2, SV["W"] / 2, SV["step_case_bot"], SV["step_body_top"] + 1.5)
        s = s.union(_cyl(SV["horn_r"], SV["step_horn_top"] - SV["horn_t"], SV["step_horn_top"], (SV["step_shaft_x"], 0.0)))
    return s.rotate((0, 0, 0), (0, 0, 1), 180).translate((SV["step_shaft_x"], 0, SV_DZ))


def hub_screws():
    return [(HUB["screw_r"] * math.cos(math.radians(a)), HUB["screw_r"] * math.sin(math.radians(a))) for a in HUB["screw_ang"]]


def _stop_lug():
    """CR-MECH1 stop-bolt lug, built on +X (bolt axis at (STOP r, 0)) and rotated to +-STOP_ANG: Ø14 boss + web to the skirt, from the
    print bed (z -2) to LUG_TOP; Ø5.5 bore; side-entry M5 nyloc slot opening radially OUTWARD (nut slid in, bolt from the top)."""
    r, br = STOP["r"], LUG["boss_r"]
    da = math.degrees(br / r)
    lug = _cyl(br, -PAD["lip"], LUG_TOP, (r, 0.0)).union(_sector(LUG["r0"], r, -da, da, -PAD["lip"], LUG_TOP))
    lug = lug.cut(_cyl(STOP["hole"] / 2, LUG["bore_z0"], LUG_TOP + 1.0, (r, 0.0)))
    nz0, nz1 = LUG["nut_z"]
    lug = lug.cut(_box(r - 4.7, r + br + 1.0, -LUG["slot_w"] / 2, LUG["slot_w"] / 2, nz0, nz1))
    return lug


def make_cradle():
    """Fixed printed cradle (drum): pad (8.2 over 8.0 alu sleeves) with a 2 mm lip on the mast -X/-Y/+Y faces, STS3215 pocket (0.4/side,
    open bottom) with 4 seat posts (M2 counterbored from below) and a +X end cap round the servo tail, floor + skirt r 35..38 with 4 raised pads (CR-H1), 2 stop-bolt lugs (+X, CR-MECH1), fallback-pin boss,
    -X floor P-clip ear (nyloc pocket below), -X skirt window + floor notch open to it (rev3.3), index grooves at 0 / +90."""
    lip = PAD["lip"]
    c = _box(PAD["x"][0], PAD["x"][1], PAD["y"][0], PAD["y"][1], -lip, PAD["t"])                     # pad (bottom at -2)
    c = c.union(_box(CR_X[0], CR_X[1], CR_Y[0], CR_Y[1], -lip, BLOCK_TOP).edges("|Z").fillet(3.0))      # servo block (pocket walls)
    c = c.union(_box(END_CAP_X0, CR_X[1], CR_Y[0], CR_Y[1], -lip, SKIRT["top"]).edges("|Z").fillet(3.0))   # +X end cap = skirt round the servo tail
    # CR-H1 drum: floor + skirt + 4 raised pads (tilt catch) ; yaw-stop lugs on the skirt (+X wedge)
    c = c.union(_cyl(SKIRT["r_out"], -lip, -lip + FLOOR_T))                                           # floor (first layers)
    c = c.union(_cyl(SKIRT["r_out"], -lip, SKIRT["top"]).cut(_cyl(SKIRT["r_in"], -lip - 1, SKIRT["top"] + 1)))
    for a in PADS["ang"]:
        da = math.degrees(PADS["w"] / 2 / SKIRT["r_in"])
        c = c.union(_sector(SKIRT["r_in"] + 0.2, SKIRT["r_out"] - 0.2, a - da, a + da, SKIRT["top"] - 0.5, PADS["top"]))
    for sgn in (1, -1):                                                                              # CR-MECH1 stop-bolt lugs
        c = c.union(_stop_lug().rotate((0, 0, 0), (0, 0, 1), sgn * STOP_ANG))
    c = c.union(_cyl(PIN["boss_r"], -lip, STOP_TOP, PIN["xy"]))                                      # fallback-pin boss
    c = c.union(_box(PCLIP_EAR["x"][0], PCLIP_EAR["x"][1], PCLIP_EAR["y"][0], PCLIP_EAR["y"][1], PCLIP_EAR["z"][0], PCLIP_EAR["z"][1]))
    # mast socket cut AFTER the unions (close-out 2026-11-22, integration CR): the servo block / stop ring / pin boss start at
    # z = -lip and used to refill the socket, standing the cradle 2 mm proud on the mast top (124.6 mm^3 clash)
    c = c.cut(_box(MAST_SOCKET["x"][0], MAST_SOCKET["x"][1], MAST_SOCKET["y"][0], MAST_SOCKET["y"][1], -lip - 1, 0.0))   # mast socket
    # servo pocket (open bottom - the seat posts carry the servo, the walls guide it and take the yaw reaction) + horn recess
    c = c.cut(_box(POCKET["x"][0], POCKET["x"][1], POCKET["y"][0], POCKET["y"][1], -lip - 1, STOP_TOP + 1))
    c = c.cut(_cyl(HORN_RECESS_R, SV_TOP_Z - 0.5, STOP_TOP + 1))
    # rev3.6 seat: 4 posts from the bed to the case bottom face (z 21.9) under the 4 case holes; each counterbored from below (driver +
    # M2 head) with a 3 mm plate under the case; the bus connectors / plug sit between the +-6 mm post faces (x 11.3 .. 29.8)
    for (hx, hy) in SV_HOLES:
        ys = (SEAT["y_in"], POCKET["y"][1] + 0.01) if hy > 0 else (POCKET["y"][0] - 0.01, -SEAT["y_in"])
        x0 = hx - SEAT["dx"] if hx < 20.0 else max(hx - SEAT["dx"], SV["step_shaft_x"] - SV["step_bot_pad_x"][0] + 0.3)   # clear the bottom pad
        c = c.union(_box(x0, hx + SEAT["dx"], ys[0], ys[1], -lip, SV_BASE_Z))
        c = c.cut(_cyl(SEAT["cb_d"] / 2, -lip - 1, SV_BASE_Z - SEAT["plate"], (hx, hy)))
        c = c.cut(_cyl(SEAT["hole_d"] / 2, -lip - 1, SV_BASE_Z + 0.1, (hx, hy)))
    # servo bus lead exit: slot in the -X end wall, open at the top (lead laid in as the servo drops in), floor kept
    c = c.cut(_box(CR_X[0] - 1, POCKET["x"][0] + 0.5, -LEAD_SLOT_W / 2, LEAD_SLOT_W / 2, 0.0, BLOCK_TOP + 1))
    # mast M5: Ø7.9 press bores for the 8x5x8 alu sleeves (sleeve bottom on the mast, top 0.2 under the pad top)
    for (bx, by) in BORES:
        c = c.cut(_cyl(SLEEVE["bore"] / 2, -lip - 1, PAD["t"] + 1, (bx, by)))
    # fallback pin: M3 clearance down the boss + side-entry nyloc slot from -Y
    px, py = PIN["xy"]
    c = c.cut(_cyl(spec.M3_CLEAR / 2, PIN["nut_z0"] - 12, STOP_TOP + 1, PIN["xy"]))
    c = c.cut(_box(px - NUT_SLOT["w"] / 2, px + NUT_SLOT["w"] / 2, py - 10, py + 3.3, PIN["nut_z0"], PIN["nut_z0"] + NUT_SLOT["h"]))
    # P-clip ear: M3 vertical hole + nyloc hex pocket from below (pressed in before the head goes on the mast); anchor ear: zip slot
    ex = (PCLIP_EAR["x"][0] + PCLIP_EAR["x"][1]) / 2 - 1.0
    c = c.cut(_cyl(spec.M3_CLEAR / 2, -5, 10, (ex, 0)))
    c = c.cut(cq.Workplane("XY").polygon(6, 5.6 / math.cos(math.radians(30))).extrude(4.2).translate((ex, 0, -lip - 0.01)))
    # rev3.3: skirt window (-X) + floor notch open to it (USB down, servo bus lead down; both laid in from outside)
    c = c.cut(_sector(SKIRT["r_in"] - 1.0, SKIRT["r_out"] + 1.0, WINDOW["a"][0], WINDOW["a"][1], WINDOW["z"][0], WINDOW["z"][1]))
    c = c.cut(_box(CABLE_NOTCH["x"][0], CABLE_NOTCH["x"][1], CABLE_NOTCH["y"][0], CABLE_NOTCH["y"][1], -lip - 1, WINDOW["z"][0] + 0.5))
    # index grooves on the skirt outer face (pan 0 and +90): line up with the rim-edge notch for the horn check and the 2-point calibration
    for a in IDX_GROOVES:
        g = _box(SKIRT["r_out"] - 1.0, SKIRT["r_out"] + 1.0, -0.5, 0.5, SKIRT["top"] - 12.0, SKIRT["top"] + 1.0)
        c = c.cut(g.rotate((0, 0, 0), (0, 0, 1), a))
    return c


def _saddle_cam():
    """U-saddle in the camera frame (origin = body centre, x = n, y = Y, z = u): back plate, side walls, 3 mm front lip on the
    sides and bottom, bottom end stop; open at the top (camera slides in along -u); 2 zip-tie grooves."""
    c, t, te, lip = SAD["c"], SAD["t"], SAD["t_end"], SAD["lip"]
    D2, W2, L2 = CAM["D"] / 2, CAM["W"] / 2, CAM["L"] / 2
    top = SAD["top_u"]
    s = _box(-SAD_N, SAD_N, -SAD_Y, SAD_Y, SAD_U0, top)
    s = s.cut(_box(-D2 - c, D2 + c, -W2 - c, W2 + c, -L2 - c, top + 1))                    # body pocket (open top)
    s = s.cut(_box(D2 - 1, SAD_N + 1, -W2 + lip, W2 - lip, -L2 + lip, top + 1))           # front window (lip = 3 mm)
    for zu in SAD["zip_u"]:                                                               # zip-tie grooves all round
        band = _box(-SAD_N - 1, SAD_N + 1, -SAD_Y - 1, SAD_Y + 1, zu - SAD["zip_w"] / 2, zu + SAD["zip_w"] / 2)
        inner = _box(-SAD_N + SAD["zip_d"], SAD_N - SAD["zip_d"], -SAD_Y + SAD["zip_d"], SAD_Y - SAD["zip_d"], zu - 5, zu + 5)
        s = s.cut(band.cut(inner))
    # KEY 1: boot slot in the back plate, open at the top (boot rests 1 mm clear of its bottom; the end stop sets the height)
    s = s.cut(_box(-SAD_N - 1, -D2 + 0.01, -SAD["boot_slot_w"] / 2, SAD["boot_slot_w"] / 2,
                   CAM["cable_u"] - CAM["boot_d"] / 2 - SAD["boot_clr"], top + 1))
    # KEY 2: bar across the top of the front window, 1.5 mm in front of the lens face (lens and body pass behind it, a boot cannot)
    u0, u1 = SAD["key_bar_u"]
    n0 = D2 + CAM["lens_h"] + 1.5
    s = s.union(_box(n0, n0 + 3.0, -SAD_Y, SAD_Y, u0, u1))
    s = s.union(_box(D2 + c, n0 + 3.0, -SAD_Y, -W2 + lip, u0, u1)).union(_box(D2 + c, n0 + 3.0, W2 - lip, SAD_Y, u0, u1))
    return s


def make_bracket():
    """Pan bracket (one print, base plate down): Ø48 x 5 hub disc on the horn + base plate + solid web + portrait U-saddle tilted
    at TILT_FIXED_DEG + -X USB P-clip tab.  4x M3x8 into the tapped horn, all reachable from straight above (saddle is +Y)."""
    z0, z1 = HORN_TOP, BASE_TOP
    fb = _cam_pt(SAD_N, 0, SAD_U0)                       # front-bottom (lowest) saddle edge
    bb = _cam_pt(-SAD_N, 0, SAD_U0)                      # back-bottom saddle edge
    y0, y1 = CAM_Y - SAD_Y, CAM_Y + SAD_Y
    sx, sy = _striker_xy()
    zl = z0 + LOBE["t"]                                  # CR-MECH1: lobe 10 thick (5 mm boss grown up from the rim) - striker torsion
    lobe = _box(-STRIKER["r"], -HUB["r"] + 3.0, -LOBE["w"] / 2, LOBE["w"] / 2, z0, zl).union(_cyl(LOBE["w"] / 2, z0, zl, (sx, sy)))
    lobe = lobe.union(_box(-HUB["r"] + 3.0 - 0.01, -RIB["r_in"], RIB["y"][0], RIB["y"][1], z0, z0 + RIB["t"]))   # rev3.5 lobe-to-rim rib
    base = _cyl(HUB["r"], z0, z1).union(lobe).union(_box(bb[0] - 2.0, fb[0] + 2.0, 0.0, y1, z0, z1))
    web = _xzprism([(bb[0], z0 + 0.5), (fb[0], z0 + 0.5), (fb[0], fb[2]), (bb[0], bb[2])], y0, y1)
    saddle = _cam_to_pan(_saddle_cam())
    rot = SLOT_ANG - 180.0
    tab = _box(-CLIP_TAB["r"][1], -CLIP_TAB["r"][0], -CLIP_TAB["w"] / 2, CLIP_TAB["w"] / 2, z0, z0 + CLIP_TAB["h"]).rotate((0, 0, 0), (0, 0, 1), rot)
    b = base.union(web).union(saddle).union(tab)
    # web must not enter the body pocket
    D2, W2, L2, c = CAM["D"] / 2, CAM["W"] / 2, CAM["L"] / 2, SAD["c"]
    b = b.cut(_cam_to_pan(_box(-D2 - c, D2 + c, -W2 - c, W2 + c, -L2 - c, L2 + 30)))
    # hub: centre access hole (horn centre screw) + 4x M3 horn screws (heads on the hub top, no counterbore) + fallback pin hole
    b = b.cut(_cyl(HUB["centre_d"] / 2, z0 - 1, z1 + 1))
    for xy in hub_screws():
        b = b.cut(_cyl(spec.M3_CLEAR / 2, z0 - 1, z1 + 1, xy))
    b = b.cut(_cyl(spec.M3_CLEAR / 2, z0 - 1, z1 + 1, PIN["xy"]))
    # rim: 2 access holes over the mast M5 (pan 0), striker bolt hole, USB slot, iPhone nut traps (from below) + centre tick (top)
    for xy in BORES:
        b = b.cut(_cyl(ACCESS_D / 2, z0 - 1, z1 + 1, xy))
    sx, sy = STRIKER["r"] * math.cos(math.radians(STRIKER["ang"])), STRIKER["r"] * math.sin(math.radians(STRIKER["ang"]))
    b = b.cut(_cyl(STRIKER["hole"] / 2, z0 - 1, z0 + LOBE["t"] + 1, (sx, sy)))
    b = b.cut(_box(-CABLE_SLOT["r"][1], -CABLE_SLOT["r"][0], -CABLE_SLOT["w"] / 2, CABLE_SLOT["w"] / 2, z0 - 1, z1 + 1).rotate((0, 0, 0), (0, 0, 1), rot))
    # rim-edge index notch at pan-frame 0 (1 mm V-ish slot): notch on the skirt 0 groove = pan 0 when head_calibrate sets the centre
    b = b.cut(_box(HUB["r"] - 1.0, HUB["r"] + 1.0, -0.5, 0.5, z0 - 1, z1 + 1))
    for (nx, ny) in PHONE["nut_xy"]:
        b = b.cut(_cyl(spec.M3_CLEAR / 2, z0 - 1, z1 + 1, (nx, ny)))
        b = b.cut(cq.Workplane("XY").polygon(6, PHONE["nut_af"] / math.cos(math.radians(30))).extrude(PHONE["nut_depth"]).translate((nx, ny, z0 - 0.01)))
    tk = PHONE["tick"]
    b = b.cut(_box(tk["x"] - tk["w"] / 2, tk["x"] + tk["w"] / 2, tk["y"][0], tk["y"][1], z1 - tk["d"], z1 + 1))
    # P-clip hole through the clip tab (radial)
    b = b.cut(_xcyl(spec.M3_CLEAR / 2, -CLIP_TAB["r"][1] - 1, -CLIP_TAB["r"][0] + 1, 0.0, z0 + CLIP_TAB["h"] - 5.0).rotate((0, 0, 0), (0, 0, 1), rot))
    return b


def camera_local():
    """C270 shell (rounded block) in the camera frame: front face at n = +D/2, lens Ø14 proud 1 mm, cable boot on the back."""
    D2, W2, L2 = CAM["D"] / 2, CAM["W"] / 2, CAM["L"] / 2
    b = _box(-D2, D2, -W2, W2, -L2, L2).edges("|X").fillet(6.0)
    lo_u, lo_y = CAM["lens_off"]
    b = b.union(_xcyl(CAM["lens_d"] / 2, D2 - 0.01, D2 + CAM["lens_h"], lo_y, lo_u))
    b = b.union(_xcyl(CAM["boot_d"] / 2, -D2 - CAM["boot_l"], -D2 + 0.01, 0.0, CAM["cable_u"]))
    return b


def lens_local_x():
    return CAM["D"] / 2 + CAM["lens_h"]


def _m5_bolt(xy):
    head = _cyl(4.25, PAD["t"] + 1.0, PAD["t"] + 6.0, xy)
    washer = _cyl(5.0, PAD["t"], PAD["t"] + 1.0, xy).cut(_cyl(2.7, PAD["t"] - 1, PAD["t"] + 2, xy))
    shank = _cyl(2.45, PAD["t"] + 1.0 - 20.0, PAD["t"] + 1.0, xy)
    return head.union(washer).union(shank)


def _sleeve(xy):
    return _cyl(SLEEVE["od"] / 2, 0, SLEEVE["l"], xy).cut(_cyl(SLEEVE["id"] / 2, -1, SLEEVE["l"] + 1, xy))


def _striker_xy():
    a = math.radians(STRIKER["ang"])
    return (STRIKER["r"] * math.cos(a), STRIKER["r"] * math.sin(a))


def _striker_hw():
    """CR-MECH1 striker (head-local, pan 0): M5x35 SHCS HEAD DOWN under the TPU sleeve, shank up through the 10 mm lobe, DIN 125 + M5
    nyloc on the lobe top."""
    xy, S = _striker_xy(), STRIKER
    zh = HORN_TOP - SLV["l"]                                    # 46.5 head top = sleeve bottom
    zt = HORN_TOP + LOBE["t"]                                   # 66.5 lobe top
    hw = _cyl(S["head_d"] / 2, zh - S["head_h"], zh, xy).union(_cyl(2.45, zh - 0.01, zh + S["bolt_l"], xy))
    hw = hw.union(_cyl(5.0, zt, zt + S["washer_t"], xy)).union(_cyl(4.6, zt + S["washer_t"], zt + S["washer_t"] + S["nut_h"], xy))
    return hw


def _striker_sleeve():
    xy = _striker_xy()
    return _cyl(SLV["od"] / 2, HORN_TOP - SLV["l"], HORN_TOP, xy).cut(_cyl(SLV["id"] / 2, HORN_TOP - SLV["l"] - 1, HORN_TOP + 1, xy))


def _stop_xy(sgn):
    a = math.radians(sgn * STOP_ANG)
    return (STOP["r"] * math.cos(a), STOP["r"] * math.sin(a))


def _stop_hw(sgn):
    """CR-MECH1 stop bolt (cradle): M5x35 SHCS head up (z 50..55), shank down through the sleeve and lug, M5 nyloc in the side slot."""
    S, r = STOP, STOP["r"]
    zh = STOP_HEAD_TOP - S["head_h"]                            # 50.0 head underside = sleeve top
    hw = _cyl(S["head_d"] / 2, zh, STOP_HEAD_TOP, (r, 0)).union(_cyl(2.45, zh - S["bolt_l"], zh + 0.01, (r, 0)))
    nz0 = LUG["nut_z"][0] + 0.3
    nut = cq.Workplane("XY").polygon(6, S["nut_af"] / math.cos(math.radians(30))).extrude(S["nut_h"]).translate((r, 0, nz0))
    return hw.union(nut).rotate((0, 0, 0), (0, 0, 1), sgn * STOP_ANG)


def _stop_sleeve(sgn):
    r = STOP["r"]
    sl = _cyl(SLV["od"] / 2, LUG_TOP, LUG_TOP + SLV["l"], (r, 0)).cut(_cyl(SLV["id"] / 2, LUG_TOP - 1, LUG_TOP + SLV["l"] + 1, (r, 0)))
    return sl.rotate((0, 0, 0), (0, 0, 1), sgn * STOP_ANG)


def _xh4():
    return _box(XH4["x"][0], XH4["x"][1], XH4["y"][0], XH4["y"][1], XH4["z"][0], XH4["z"][1])


# ---------------- assembly ----------------
_CACHE = {}


def _local_parts():
    """[(name, prov, wp_local, stage, mass_kg or None, source)]; stage 'fixed' or 'pan'. Local = head frame at pan 0."""
    if "parts" in _CACHE:
        return _CACHE["parts"]
    P = [("head_cradle", "printed", make_cradle(), "fixed", None, "designed (PETG, 4 walls, 30 % gyroid)"),
         ("pan_servo_STS3215", "owned", servo_local(), "fixed", SV["mass"],
          "Feetech STS3215 7.4 V bus servo (team-owned, SO-100 housing), ID 7 on its own 7.0 V bus, stock Ø20 horn; vendor STEP "
          "STS3215_03a (rear passive horn not fitted); 4x M2x6 self-tapping up through the seat posts"),
         ("head_xh4_connector", "owned", _xh4(), "fixed", XH4["mass"],
          "JST-XH 4-way plug (servo bus lead, crimped) + housing (mast cable), mated BELOW the floor notch, zip-tied to the USB lead; "
          "1 V+ 7.0 V, 2 GND, 3 DATA, 4 empty - '7.4 V HEAD ONLY - never on the 12 V arm bus'")]
    for i, xy in enumerate(BORES):
        P.append((f"m5x20_shcs_mast_{i}", "bought", _m5_bolt(xy), "fixed", 0.006,
                  "ISO 4762 M5x20 + DIN 125 washer into the team-tapped 2040 top bore, 3 N.m + medium threadlocker"))
        P.append((f"mast_sleeve_8x5x8_{i}", "bought", _sleeve(xy), "fixed", 0.0007, "alu round spacer 8 OD x 5 ID x 8, pressed into the pad"))
    for sgn, tag in ((1, "p"), (-1, "n")):                       # CR-MECH1 stop bolts at +-STOP_ANG (cradle)
        P.append((f"yaw_stop_bolt_M5x35_{tag}", "bought", _stop_hw(sgn), "fixed", 0.010,
                  "ISO 4762 M5x35 12.9 head up + M5 nyloc (DIN 985, 5.0 high) in the lug side slot (CR-MECH1 stop bolt, R-E1 design)"))
        P.append((f"stop_sleeve_tpu_{tag}", "printed", _stop_sleeve(sgn), "fixed", 0.0006,
                  "TPU 95A sleeve 5.2 x 9 x 10 captured under the stop-bolt head - same part as the elbow stop sleeves (R-E1)"))
    P.append(("cam_bracket", "printed", make_bracket(), "pan", None, "designed (PETG, 4 walls, 30 % gyroid)"))
    P.append(("yaw_striker_M5x35", "bought", _striker_hw(), "pan", 0.009,
              "ISO 4762 M5x35 12.9 HEAD DOWN + DIN 125 + M5 nyloc (DIN 985) on the lobe top, pan-frame 180 deg, r 45 (CR-MECH1 striker; same bolt as the stop bolts)"))
    P.append(("striker_sleeve_tpu", "printed", _striker_sleeve(), "pan", 0.0006,
              "TPU 95A sleeve 5.2 x 9 x 10 captured under the striker head - same part as the elbow stop sleeves (R-E1)"))
    P.append(("webcam_C270_PLACEHOLDER", "bought", _cam_to_pan(camera_local()), "pan", CAM["mass"],
              "Logitech C270 (BOM line), shell on, clip removed - PLACEHOLDER body until T0 calipers it"))
    _CACHE["parts"] = P
    return P


def _place(wp, stage, pan):
    if stage == "pan":
        wp = wp.rotate((0, 0, 0), (0, 0, 1), pan)
    return wp.translate((AX, AY, Z0))


def pan_of(pose):
    """Pan used for a pose: spec pan_deg clamped to the mechanical range (tilt_deg is ignored: fixed tilt)."""
    return max(-PAN_MECH, min(PAN_MECH, float(pose.get("pan_deg", 0.0))))


def parts(pose=spec.DEFAULT_POSE):
    pan = pan_of(pose)
    return [(n, prov, _place(wp, st, pan)) for (n, prov, wp, st, m, s) in _local_parts()]


_COL = {"bought": C_BOUGHT, "owned": C_OWNED, "printed": C_PRINTED, "vendor-model": C_DARK}


def _color(n, prov):
    if n.startswith("webcam"):
        return cq.Color(0.12, 0.12, 0.14)
    if n.startswith("m5") or n.startswith("mast_sleeve") or n.startswith("yaw_st"):
        return C_ALU
    if n == "pan_servo_STS3215":
        return cq.Color(0.20, 0.25, 0.70)
    if n == "head_xh4_connector":
        return cq.Color(0.95, 0.95, 0.90)
    return _COL[prov]


def build(pose=spec.DEFAULT_POSE):
    a = cq.Assembly(name=NAME)
    for n, prov, wp in parts(pose):
        a.add(wp, name=f"{NAME}/{n}", color=_color(n, prov))
    return a


def _print_orient(wp, rot=None):
    if rot:
        wp = wp.rotate((0, 0, 0), rot[0], rot[1])
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def printed_parts():
    L = {n: wp for (n, prov, wp, st, m, s) in _local_parts()}
    return {
        "head_cradle": _print_orient(L["head_cradle"]),                       # pad down (socket ceiling bridges 20.6 mm)
        "cam_bracket": _print_orient(L["cam_bracket"]),                       # rim / base plate down, saddle leans 40 deg forward
        "stop_sleeve_tpu": _print_orient(L["striker_sleeve_tpu"]),            # TPU 95A, upright (x3: striker + 2 stop bolts)
    }


class _LazyPrinted(dict):
    def _f(self):
        if not dict.__len__(self):
            dict.update(self, printed_parts())
    def __getitem__(self, k): self._f(); return dict.__getitem__(self, k)
    def items(self): self._f(); return dict.items(self)
    def keys(self): self._f(); return dict.keys(self)
    def values(self): self._f(); return dict.values(self)
    def __iter__(self): self._f(); return dict.__iter__(self)
    def __len__(self): self._f(); return dict.__len__(self)


PRINTED = _LazyPrinted()


# ---------------- analysis ----------------
def _mass(prov, wp, m):
    return m if m is not None else wp.val().Volume() * PETG * FILL / 1000.0


def _centroid(wp):
    s = wp.val()
    try:
        c = cq.Shape.centerOfMass(s)
    except Exception:
        c = s.Center()
    return np.array([c.x, c.y, c.z])


def camera_pose(pan=0.0):
    """Optical centre (lens front) and view/up vectors in GLOBAL coordinates."""
    lo_u, lo_y = CAM["lens_off"]
    o = _cam_pt(lens_local_x(), lo_y, lo_u)
    a = math.radians(pan)
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return R @ o + np.array([AX, AY, Z0]), R @ N_VEC, R @ U_VEC


FOVS = {  # (horizontal, vertical) deg as mounted
    "C270_640x480_PORTRAIT (baseline)": (34.7, 45.3),
    "C270_640x480_landscape (rev3.0)": (45.3, 34.7),
    "C270_1280x720_portrait": (28.6, 48.8),
    "wide_UVC_100deg_portrait_720p": (55.0, 87.0),
}
BASELINE_FOV = "C270_640x480_PORTRAIT (baseline)"
TAG_MM = 60.0


def _targets(module=None):
    """View-study targets. rev3.5: module-aware (spec.END_EFFECTOR).
    so100: LOOK pose = lift 300, arm stowed, pan 0; the whole 60 mm tag (centre at board top + 60, on the item front face at depth
           50/100/150 behind the shelf face, item on the arm line y = ARM_Y) at both boards - cad/so100/B_final/geometry.md s10 (6/6 there,
           incl. arm occlusion, which this file does not model).  board_top_z is the board TOP (SO100_HIGH_PICK_Z_ARM = top - 50).
    elbow: the rev3.x targets (TCP at r 150 / item fronts; the gripper TAG FLAG is the in-hand check)."""
    s = spec.SHELF
    module = module or MODULE
    face, back = s["front_face_x"], s["front_face_x"] + s["depth"]
    y = spec.ARM_Y
    if module == "so100":
        lo_t, hi_t = s["board_top_z"]
        T = [("grasp", f"SO-100 LOOK: tag on item front, {b} board, depth {d}", (face + d, y, zb + 60.0))
             for b, zb in (("low", lo_t), ("high", hi_t)) for d in (50.0, 100.0, 150.0)]
        T += [("nice", "tall item (250) at the back of the top board", (back, y, hi_t + 250)),
              ("nice", "top board front edge", (face, y, hi_t)),
              ("nice", "low board front edge", (face, y, lo_t)),
              ("not_required", "basket centre", ((spec.BASKET["x"][0] + spec.BASKET["x"][1]) / 2, (spec.BASKET["y"][0] + spec.BASKET["y"][1]) / 2, spec.BASKET["z"][1]))]
        return T
    top, low = s["board_top_z"][1] + s["board_thk"], s["board_top_z"][0] + s["board_thk"]
    T = [
        ("grasp", "TCP at DEFAULT (z 600, r 150)", (spec.TCP_RETRACTED_X + 150, y, 600.0)),
        ("grasp", "TCP high-shelf grasp, arm r<=150 (z 880, r 150) - item localisation pose", (spec.TCP_RETRACTED_X + 150, y, 880.0)),
        ("grasp", "TCP low-shelf grasp, arm r<=150 (z 400, r 150)", (spec.TCP_RETRACTED_X + 150, y, 400.0)),
        ("grasp", "item front, top board (x 420, z top+40)", (face, y, top + 40)),
        ("grasp", "item 150 mm behind face, top board", (face + 150, y, top + 40)),
        ("grasp", "item front, low board (x 420, z low+40)", (face, y, low + 40)),
        ("grasp", "item 150 mm behind face, low board", (face + 150, y, low + 40)),
        ("nice", "TCP at HIGH_REACH full reach (z 880, r 304)", (spec.TCP_RETRACTED_X + 304, y, 880.0)),
        ("nice", "tall item (250) at the back of the top board", (back, y, top + 250)),
        ("nice", "top board front edge", (face, y, top)),
        ("nice", "low board front edge", (face, y, low)),
        ("not_required", "TCP at STOW (over the basket, z 300)", (spec.TCP_RETRACTED_X, y, 300.0)),
        ("not_required", "basket centre", ((spec.BASKET["x"][0] + spec.BASKET["x"][1]) / 2, (spec.BASKET["y"][0] + spec.BASKET["y"][1]) / 2, spec.BASKET["z"][1])),
    ]
    return T


def _angles(o, n, u, p):
    d = np.array(p, float) - o
    left = np.cross(u, n)                       # image-left (= +Y at pan 0)
    x, yl, zu = d @ n, d @ left, d @ u
    return math.degrees(math.atan2(zu, x)), math.degrees(math.atan2(yl, x)), float(np.linalg.norm(d))


def view_study():
    o, n, u = camera_pose(0.0)
    rows = []
    for pri, lbl, p in _targets():
        el, az, dist = _angles(o, n, u, p)
        d = np.array(p) - o
        elev_abs = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
        tag_half = math.degrees(math.atan2(TAG_MM / 2, dist))
        row = dict(priority=pri, target=lbl, xyz=[round(v, 1) for v in p], distance_mm=round(dist), elevation_from_horizontal_deg=round(elev_abs, 1),
                   vertical_from_optical_axis_deg=round(el, 1), horizontal_from_optical_axis_deg=round(az, 1),
                   tag60_half_angle_deg=round(tag_half, 1))
        row["in_frame_centre"] = {k: (abs(el) <= v[1] / 2 and abs(az) <= v[0] / 2) for k, v in FOVS.items()}
        row["whole_60mm_tag_in_frame"] = {k: (abs(el) + tag_half <= v[1] / 2 and abs(az) + tag_half <= v[0] / 2) for k, v in FOVS.items()}
        hf, vf = FOVS[BASELINE_FOV]
        row["baseline_margin_deg"] = dict(vertical=round(vf / 2 - abs(el) - tag_half, 1), horizontal=round(hf / 2 - abs(az) - tag_half, 1))
        rows.append(row)
    n_g = sum(1 for r in rows if r["priority"] == "grasp")
    n_n = sum(1 for r in rows if r["priority"] == "nice")
    summary = {}
    for k in FOVS:
        summary[k] = dict(grasp_whole_tag=f"{sum(1 for r in rows if r['priority'] == 'grasp' and r['whole_60mm_tag_in_frame'][k])}/{n_g}",
                          grasp_centre=f"{sum(1 for r in rows if r['priority'] == 'grasp' and r['in_frame_centre'][k])}/{n_g}",
                          nice_whole_tag=f"{sum(1 for r in rows if r['priority'] == 'nice' and r['whole_60mm_tag_in_frame'][k])}/{n_n}")
    g_rows = [r for r in rows if r["priority"] == "grasp"]
    worst = min(g_rows, key=lambda r: min(r["baseline_margin_deg"].values()))
    # best fixed tilt per FOV (maximise whole-tag grasp coverage, then 'nice'), using absolute elevations
    best = {}
    for k, (hf, vf) in FOVS.items():
        sc = []
        for t in range(-65, -5, 1):
            g = sum(1 for r in rows if r["priority"] == "grasp" and abs(r["elevation_from_horizontal_deg"] - t) + r["tag60_half_angle_deg"] <= vf / 2)
            nn = sum(1 for r in rows if r["priority"] == "nice" and abs(r["elevation_from_horizontal_deg"] - t) + r["tag60_half_angle_deg"] <= vf / 2)
            m = min(vf / 2 - abs(r["elevation_from_horizontal_deg"] - t) - r["tag60_half_angle_deg"] for r in g_rows)
            sc.append((g, nn, round(m, 1), t))
        g, nn, m, t = max(sc)
        best[k] = dict(best_tilt_deg=t, grasp_whole_tag=f"{g}/{n_g}", nice_whole_tag=f"{nn}/{n_n}", worst_grasp_margin_deg=m)
    # arm-wheel occlusion of the HIGH_REACH TCP line (decision_arm rev, front-top V-wheel x 312..336, z 976..1000, y -110 +- 6)
    tcp = np.array([spec.TCP_RETRACTED_X + 304, spec.ARM_Y, 880.0])
    f = (324.0 - o[0]) / (tcp[0] - o[0])
    pw = o + f * (tcp - o)
    wheel = dict(applies_to="elbow module only (informative)", line_at_wheel_x324=[round(float(v), 1) for v in pw], wheel_y_range=[-116.0, -104.0],
                 clearance_y_mm=round(float(pw[1] - (-104.0)), 1),
                 verdict=("CLEAR" if pw[1] > -104.0 else "OCCLUDED") + " - informative only: the arm is being redesigned; grasping relies on a "
                         "raised gripper TAG FLAG (change request to arm), not on this gap.")
    # driving / people view (pan +90)
    o90, n90, u90 = camera_pose(90.0)
    h = o90[2]
    drive = {}
    for k, (hf, vf) in FOVS.items():
        lo, hi = TILT_FIXED_DEG - vf / 2, TILT_FIXED_DEG + vf / 2
        near = h / math.tan(math.radians(-lo)) if lo < 0 else None
        far = h / math.tan(math.radians(-hi)) if hi < 0 else float("inf")
        drive[k] = dict(floor_visible_from_m=round(near / 1000, 2) if near else None,
                        to_m=("horizon" if far == float("inf") else round(far / 1000, 2)),
                        top_ray_deg_from_horizontal=round(hi, 1),
                        highest_point_seen_at_2m_m=round((h - 2000 * math.tan(math.radians(-hi))) / 1000, 2))
    # rev3.5 (review H1): with the SO-100 the head camera is the ONLY grasp sensor -> pan repeatability sets the lateral tag error
    far = max(r["distance_mm"] for r in g_rows)
    rep_ = dict(module=MODULE, farthest_grasp_tag_mm=far, lateral_mm_per_0p5deg=round(far * math.tan(math.radians(0.5)), 1),
                grasp_tolerance=("SO-100 jaws along X: +-9.5 mm in X (66 mm can, 85 mm jaw), about +-15 mm in Y (geometry.md s10)"
                                 if MODULE == "so100" else "elbow: wrist cam closes the loop (head error is coarse only)"),
                encoder="STS3215 12-bit magnetic encoder on the output: 0.088 deg/count = %.1f mm lateral per count at the farthest tag" % (far * math.tan(math.radians(360.0 / 4096))),
                gate=("G-PAN (day 0/1, before G-P): fixed 60 mm tag at 1 m on the bench, pan 0 -> +90 -> 0 twenty times, 0.5 s settle before each "
                      "image; PASS = tag-pose spread <= 3 mm lateral. FAIL -> do not debug: fit the M3x20 pin at pan 0 and unplug J6 for grasp "
                      "demos (pan is not needed to grasp; the +90 view only sees floor)."),
                software="LOOK image only after the pan has settled 0.5 s at its target")
    return dict(module=MODULE, pan_repeatability=rep_,
                camera_optical_centre_global_pan0=[round(float(v), 1) for v in o], view_dir=[round(float(v), 3) for v in n],
                tilt_fixed_deg=TILT_FIXED_DEG, mounting="PORTRAIT: sensor long axis along image-up u (vertical plane)",
                fovs_deg_h_v=FOVS, baseline=BASELINE_FOV, coverage_summary=summary,
                worst_grasp_target_baseline=dict(target=worst["target"], margin_deg=worst["baseline_margin_deg"]),
                targets=rows, best_fixed_tilt_per_fov=best,
                highreach_tcp_line_vs_arm_wheel=wheel, driving_view_pan_plus90=drive,
                pan_purpose=("At -40 deg fixed tilt the top ray is %.1f deg below horizontal: at 2 m the camera sees nothing above ~%.2f m "
                             "(shins/feet). People and obstacle safety is a LIDAR function (stop zone, optional leg detection). Pan +90 = floor/"
                             "cart-path view; pan 0 = all grasping. If the servo dies, pin the head at pan 0 (fallback pin) and the grasp demo runs."
                             % (TILT_FIXED_DEG + FOVS[BASELINE_FOV][1] / 2, drive[BASELINE_FOV]["highest_point_seen_at_2m_m"])),
                rule=("T0 (day 0, before printing the bracket): caliper the C270 shell (edit CAM) and measure H and V FOV in 640x480 with the "
                      "camera in PORTRAIT. Vertical FOV >= 43 -> keep -40 (all grasp targets incl. whole 60 mm tags). If it is a crop and "
                      "smaller, re-run this study and pick the tilt in best_fixed_tilt_per_fov; never add a tilt axis. Changing the angle = "
                      "edit TILT_FIXED_DEG and reprint cam_bracket."),
                software=("usb_cam at 640x480, then image_rotate (or a fixed 90 deg rotation node) BEFORE apriltag_ros; calibrate intrinsics "
                          "in the rotated orientation. Lock exposure (v4l2-ctl exposure_auto=1, short exposure_absolute) and take grasp images with "
                          "the base and the lift stopped (rolling shutter). Use 60 mm tag36h11 on items/shelves; a 40 mm tag at 1 m is ~30 px."))


def self_occlusion():
    """3-D frustum test at pan 0: is any fixed or moving head geometry inside the C270 image (baseline portrait FOV)?"""
    o, n, u = camera_pose(0.0)
    hf, vf = FOVS[BASELINE_FOV]
    loc = lambda p: np.array([p[0] + AX, p[1] + AY, p[2] + Z0])
    pts = {}
    for sgn, lbl in ((1, "+Y"), (-1, "-Y")):
        for dr in (-STOP["head_d"] / 2, 0.0, STOP["head_d"] / 2):
            r = STOP["r"] + dr
            pts[f"yaw-stop bolt head {lbl} top r{r:.0f}"] = (r * math.cos(math.radians(STOP_ANG)), sgn * r * math.sin(math.radians(STOP_ANG)), STOP_HEAD_TOP)
        r = STOP["r"] + LUG["boss_r"]
        pts[f"stop lug {lbl} outer top r{r:.0f}"] = (r * math.cos(math.radians(STOP_ANG)), sgn * r * math.sin(math.radians(STOP_ANG)), LUG_TOP)
    for a in range(-60, 61, 15):
        pts[f"skirt top r38 a{a}"] = (SKIRT["r_out"] * math.cos(math.radians(a)), SKIRT["r_out"] * math.sin(math.radians(a)), SKIRT["top"])
        pts[f"rim edge r39 a{a}"] = (HUB["r"] * math.cos(math.radians(a)), HUB["r"] * math.sin(math.radians(a)), BASE_TOP)
    fb = _cam_pt(SAD_N, 0, SAD_U0)
    pts["bracket front-bottom edge"] = (fb[0] + 2.0, CAM_Y, BASE_TOP)
    for yy in (-13.0, 0.0, 13.0):
        pts[f"key bar (front, y {yy:+.0f})"] = tuple(_cam_pt(CAM["D"] / 2 + CAM["lens_h"] + 1.5, yy, SAD["key_bar_u"][0]))
    pts["front lip bottom (centre)"] = tuple(_cam_pt(CAM["D"] / 2 + SAD["c"], 0, -CAM["L"] / 2 + SAD["lip"]))
    res, any_vis = {}, False
    for k, p in pts.items():
        d = loc(p) - o
        el, az, dist = _angles(o, n, u, loc(p))
        vis = bool(d @ n > 0 and abs(el) <= vf / 2 and abs(az) <= hf / 2)
        any_vis |= vis
        res[k] = dict(vertical_deg=round(el, 1), horizontal_deg=round(az, 1), in_front=bool(d @ n > 0), visible=vis)
    return dict(lens_global=[round(float(v), 1) for v in o], fov_deg_h_v=[hf, vf], checks=res, any_visible=any_vis,
                verdict="CLEAR - no head part in the image" if not any_vis else "OCCLUDED - see checks")


def envelope_sweep():
    rmax, worst, zmin, zmax = 0.0, None, 1e9, -1e9
    for pan in list(range(-int(PAN_MECH), int(PAN_MECH) + 1, 19)) + [int(PAN_MECH)]:
        for n, prov, wp in parts(dict(pan_deg=pan)):
            if n.startswith("m5x20"):
                continue
            bb = wp.val().BoundingBox()
            zmin, zmax = min(zmin, bb.zmin), max(zmax, bb.zmax)
            for v in wp.val().Vertices():
                r = math.hypot(v.X - MAST_AX, v.Y - MAST_AY)
                if r > rmax:
                    rmax, worst = r, f"{n} @ pan {pan}"
    return dict(max_r_about_mast_axis=rmax, worst=worst, z_min=zmin, z_max=zmax)


# ---------------- mechanism checks (stop, cable, phone, inertia) ----------------
def stop_check():
    """CR-MECH1 yaw stop: striker column (pan) vs stop columns (fixed) and cradle over the end of travel.
    PASS = sleeve-on-sleeve contact at +-YAW_STOP_DEG, >= 2 mm at the soft limit, steel never within 0.4 mm of steel or of the cradle,
    striker never within 0.4 mm of the cradle, bracket clear of the stop bolts."""
    L = {n: wp for (n, prov, wp, st, m, s) in _local_parts()}
    cradle = L["head_cradle"].val()
    stops = {tag: dict(bolt=L[f"yaw_stop_bolt_M5x35_{tag}"].val(), sleeve=L[f"stop_sleeve_tpu_{tag}"].val()) for tag in ("p", "n")}
    out = {}
    for pan in (-YAW_STOP_DEG - 0.4, -YAW_STOP_DEG, -PAN_SOFT, 0.0, PAN_SOFT, YAW_STOP_DEG, YAW_STOP_DEG + 0.4):
        rot = lambda n: L[n].rotate((0, 0, 0), (0, 0, 1), pan).val()
        sl, hw, br = rot("striker_sleeve_tpu"), rot("yaw_striker_M5x35"), rot("cam_bracket")
        d_contact = min(min(sl.distance(v["sleeve"]), sl.distance(v["bolt"]), hw.distance(v["sleeve"])) for v in stops.values())
        d_steel = min(hw.distance(v["bolt"]) for v in stops.values())
        d_br = min(br.distance(v["bolt"]) for v in stops.values())
        out[f"{pan:+.1f}"] = dict(striker_to_stop_mm=round(d_contact, 2), steel_to_steel_mm=round(d_steel, 2),
                                  striker_to_cradle_mm=round(min(sl.distance(cradle), hw.distance(cradle)), 2),
                                  bracket_to_stop_bolts_mm=round(d_br, 2), bracket_to_cradle_mm=round(br.distance(cradle), 2))
    s = out
    k = lambda a: f"{a:+.1f}"
    ok = (s[k(YAW_STOP_DEG)]["striker_to_stop_mm"] < 0.15 and s[k(-YAW_STOP_DEG)]["striker_to_stop_mm"] < 0.15
          and s[k(PAN_SOFT)]["striker_to_stop_mm"] > 2.0 and s[k(-PAN_SOFT)]["striker_to_stop_mm"] > 2.0
          and all(v["steel_to_steel_mm"] > 0.4 and v["striker_to_cradle_mm"] > 0.4 and v["bracket_to_stop_bolts_mm"] > 0.4 for v in s.values()))
    sep_soft = math.radians(YAW_STOP_DEG - PAN_SOFT) + 2 * math.asin(STOP_CC / 2 / STOP["r"])
    gap_soft = 2 * STOP["r"] * math.sin(sep_soft / 2) - STOP_CC
    return dict(stop_deg=YAW_STOP_DEG, servo_internal_stop="none (STS3215: 360 deg encoder, position mode)", soft_limit_deg=PAN_SOFT, stop_bolt_axis_deg=round(STOP_ANG, 2),
                stop_radius_mm=STOP["r"], design="CR-MECH1 / R-E1: M5x35 striker (head down, TPU sleeve) vs 2x M5x35 stop bolts (head up, TPU sleeve); one bolt length",
                distances=out, gap_at_soft_limit_mm=round(gap_soft, 2), rim_to_pad_gap_mm=STOP_GAP,
                verdict="PASS" if ok else "CHECK",
                note=("Sleeve meets sleeve at +-%.0f (distance ~0), then each steel head lands on the other column's TPU; the two steel heads are "
                      "%.1f mm apart in z, so steel never meets steel (min %.1f mm, incl. 0.4 deg of TPU overtravel). Soft limit +-%.0f: %.1f mm gap "
                      "(a 2 mm drill shank is the go-check). The lobe passes %.1f mm over the stop-bolt heads; the striker head passes %.1f mm over the lug tops."
                      % (YAW_STOP_DEG, STOP_HEAD_TOP - STOP["head_h"] - (HORN_TOP - SLV["l"]), min(v["steel_to_steel_mm"] for v in out.values()),
                         PAN_SOFT, gap_soft, HORN_TOP - STOP_HEAD_TOP, HORN_TOP - SLV["l"] - STRIKER["head_h"] - LUG_TOP)))


def servo_fit():
    """rev3.6: STS3215 (vendor STEP body) in the cradle pocket and under the bracket."""
    L = {n: wp for (n, prov, wp, st, m, s) in _local_parts()}
    sv, cr = L["pan_servo_STS3215"].val(), L["head_cradle"].val()
    above = cq.Workplane("XY").box(200, 200, 60, centered=(True, True, False)).translate((0, 0, SV_BASE_Z + 0.5)).val()
    rows = {}
    for pan in (-PAN_MECH, -90.0, 0.0, 90.0, PAN_MECH):
        b = L["cam_bracket"].rotate((0, 0, 0), (0, 0, 1), pan).val()
        rows[f"{pan:+.0f}"] = dict(bracket_to_servo_mm=round(b.distance(sv), 2), bracket_servo_overlap_mm3=round(b.intersect(sv).Volume(), 2))
    ov = sv.intersect(cr).Volume()
    gap = sv.distance(cr.intersect(above))
    bb = sv.BoundingBox()
    return dict(servo="STS3215 7.4 V, vendor STEP STS3215_03a (rear passive horn removed)", local_bbox_mm=[round(v, 1) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)],
                case_bottom_z=round(SV_BASE_Z, 2), case_top_z=round(SV_TOP_Z, 2), horn_top_z=HORN_TOP, servo_cradle_overlap_mm3=round(ov, 2),
                pocket_wall_gap_mm=round(gap, 2), seat="4 posts to z %.1f under the bottom-face holes %s, %s" % (SV_BASE_Z, [tuple(round(v, 2) for v in h) for h in SV_HOLES], SEAT["screw"]),
                bracket_vs_servo=rows, note="bracket-to-servo 0 = the rim seated on the horn top (face contact by design); the horn screw head passes the Ø7 hub hole",
                verdict="PASS" if ov < 0.5 and gap >= 0.3 and all(r["bracket_servo_overlap_mm3"] < 0.5 for r in rows.values()) else "FAIL")


USB_FREE_L = 100.0                                    # mm of USB lead between the rim-slot clip and the floor P-clip (mark it)


def cable_check():
    """USB lead across the pan joint: required length at every pan up to the external stop (+-PAN_MECH; the STS3215 has no internal
    stop, so the metal stop is the end of travel) vs the cut free length. Rim slot at pan-frame SLOT_ANG, floor P-clip fixed at cradle-frame 180 deg."""
    slot_r = (CABLE_SLOT["r"][0] + CABLE_SLOT["r"][1]) / 2               # 28 (P-clip loop centre over the slot)
    ex = (PCLIP_EAR["x"][0] + PCLIP_EAR["x"][1]) / 2 - 1.0
    clip_r, z_clip = -ex, PCLIP_EAR["z"][1] + 4.0                       # cable centre on top of the P-clip
    z_slot = HORN_TOP                                                   # rim underside
    dz = z_slot - z_clip
    r_obs = max(math.hypot(CR_X[0], CR_Y[1]), math.hypot(*PIN["xy"]) + PIN["boss_r"])    # block end corners / pin boss
    rows = []
    for pan in (-PAN_MECH, -PAN_SOFT, 0.0, 180.0 - SLOT_ANG, PAN_SOFT, PAN_MECH):
        sep = abs(((SLOT_ANG + pan) - 180.0 + 180.0) % 360.0 - 180.0)    # angle between the slot and the floor clip
        th = math.radians(sep)
        chord = math.sqrt(slot_r ** 2 + clip_r ** 2 - 2 * slot_r * clip_r * math.cos(th))
        straight = math.hypot(chord, dz)
        a1, a2 = math.acos(min(1.0, r_obs / slot_r)), math.acos(min(1.0, r_obs / clip_r))
        if th > a1 + a2:
            hor = math.sqrt(slot_r ** 2 - r_obs ** 2) + math.sqrt(clip_r ** 2 - r_obs ** 2) + r_obs * (th - a1 - a2)
        else:
            hor = chord
        geo = math.hypot(hor, dz)
        helix = math.hypot((slot_r + clip_r) / 2 * th, dz)
        rows.append(dict(pan_deg=pan, in_mech_range=abs(pan) <= PAN_MECH, slot_to_clip_deg=round(sep, 1), straight_mm=round(straight, 1),
                         shortest_around_servo_mm=round(geo, 1), helix_mm=round(helix, 1),
                         slack_vs_helix_mm=round(USB_FREE_L - helix, 1), tension=bool(USB_FREE_L < geo)))
    rows = [r for k, r in enumerate(rows) if r["pan_deg"] not in [q["pan_deg"] for q in rows[:k]]]
    # pan 0: excess stored as a loop; bend radius of a circular arc of length L over the straight distance
    d0 = [r for r in rows if r["pan_deg"] == 0.0][0]["straight_mm"]
    phi = 3.0
    for _ in range(60):
        f = USB_FREE_L * 2 * math.sin(phi / 2) / phi - d0
        phi -= f / (USB_FREE_L * (math.cos(phi / 2) / phi - 2 * math.sin(phi / 2) / phi ** 2))
    r_bend = USB_FREE_L / phi
    bulge = r_bend * (1 - math.cos(phi / 2))
    return dict(
        cables=[
            dict(cable="C270 USB (moving, crosses the pan joint)", route="saddle boot -> bracket P-clip (tab at pan-frame %.0f deg) -> down through "
                 "the 18 x 10 rim slot (r %.1f; the USB-A plug passes) -> FREE LOOP inside the drum -> floor P-clip on the -X ear (r %.1f, tightened "
                 "through the skirt window) -> floor notch (laid in from the window) -> zip tie with the 3-wire bus lead below the floor -> mast -X face -> "
                 "harness" % (SLOT_ANG, slot_r, clip_r), free_length_mm=USB_FREE_L, drop_mm=round(dz, 1), obstacle_radius_mm=round(r_obs, 1),
                 drum_radius_mm=SKIRT["r_in"], rows=rows,
                 pan0_loop=dict(bend_radius_mm=round(r_bend, 1), bulge_mm=round(bulge, 1),
                                note="the loop bulges tangentially round the drum (free); 5 x D = 20 mm minimum bend for a 4 mm lead"),
                 pinch_points=("none: the rim underside is 0.5 mm over the pads and pin boss and 1.5 mm over the skirt top (a 4 mm lead cannot enter); "
                               "the striker and the stop bolts are OUTSIDE the skirt; the servo horn is r <= 10 and the lead is held at r >= 23 by the slot; "
                               "the servo pocket side walls stop 16.5 mm under the rim (only the +X end cap reaches the skirt top, never under the slot); "
                               "the skirt window (z <= 30, 11.5 mm under the striker head) is below the rim and the loop is inspected through it in step 7."),
                 verdict="PASS" if all(not r["tension"] and r["slack_vs_helix_mm"] >= 10 for r in rows) else "FAIL"),
            dict(cable="Servo bus lead (3-wire: V+ 7.0 V, GND, DATA)", route="STS3215 stock 3-pin lead from a bottom-face bus connector -> "
                 "between the seat posts -> -X end-wall slot (open top, laid in) -> along the drum floor -> floor notch -> XH-4 mated BELOW the cradle "
                 "(z 1082..1102, local -28..-8), zip-tied to the USB lead -> 3-conductor mast harness (J6)",
                 free_length_mm=None, rows=[],
                 verdict="STATIC - does not cross the pan joint (the servo body is fixed); reachable without removing the bracket"),
            dict(cable="Head harness below the cradle (USB + 3-wire bus)", route="down the mast to the tray", verdict="STATIC (mast is fixed; lift "
                 "umbilical is the mast owner's)", free_length_mm=None, rows=[]),
        ])


def phone_check():
    """iPhone provision: keep-in volume (pan frame) vs the pan stage at pan 0, and vs the cradle/mast over the sweep."""
    kp, ft = PHONE["keepin"], PHONE["foot"]
    box = _box(kp["x"][0], kp["x"][1], kp["y"][0], kp["y"][1], kp["z"][0], kp["z"][1]).union(
        _box(ft["x"][0], ft["x"][1], ft["y"][0], ft["y"][1], ft["z"][0] + 0.01, ft["z"][1]))
    hits = []
    for (n, prov, wp, st, m, s) in _local_parts():
        if st == "pan":
            try:
                v = wp.val().intersect(box.val()).Volume()
            except Exception:
                v = 0.0
            if v > 0.5:
                hits.append((n, round(v, 1)))
    cg_y = (kp["y"][0] + kp["y"][1]) / 2
    r_max = max(math.hypot(x + 0.0, y) for x in kp["x"] for y in kp["y"])
    m = PHONE["mass"]
    I_phone = 0.230 * (0.165 ** 2 + 0.009 ** 2) / 12 + m * (cg_y / 1000) ** 2
    return dict(keepin_pan_frame=dict(phone=kp, clamp_foot=ft), clashes_with_pan_stage=hits, phone_cg_offset_mm=abs(cg_y),
                cg_rule=f"<= {PHONE['cg_r_max']:.0f} mm (R-H1)", cg_ok=abs(cg_y) <= PHONE["cg_r_max"],
                max_radius_about_mast_axis_mm=round(r_max + 25.0, 1), inertia_kgm2=round(I_phone, 6),
                interface="2x M3 x 10 down through the clamp foot (5 mm) + rim (5 mm) into nuts pressed into the rim underside traps at "
                          f"{PHONE['nut_xy']}; centre tick engraved on the rim top at x = 0 (pan axis) - line up the clamp's embossed centre line",
                note="phone in LANDSCAPE beside the C270 on the -Y side, screen toward -X, rear camera/LiDAR toward +X; outside the C270 view; "
                     "the clamp itself is a later print (not designed here). rev3.5: the lobe-to-rim RIB (x -36..-14, y -8..+1, 10 mm over the rim top) "
                     "sits in the clamp-foot keep-in by design - notch the foot over it when the clamp is designed (the cam_bracket clash listed here).")


def pan_stage_inertia():
    """Mass, CG and Izz about the pan axis of everything that pans (PETG x FILL density for prints, bought parts at their mass)."""
    m_tot, Izz, mom = 0.0, 0.0, np.zeros(3)
    for (n, prov, wp, st, m, s) in _local_parts():
        if st != "pan":
            continue
        sh = wp.val()
        V = sh.Volume()
        mk = _mass(prov, wp, m)
        rho = mk / V                                                    # kg/mm3
        c = _centroid(wp)
        I_cm = cq.Shape.matrixOfInertia(sh)[2][2] * rho                 # kg mm2
        Izz += I_cm + mk * (c[0] ** 2 + c[1] ** 2)
        m_tot += mk; mom += mk * c
    return dict(mass_kg=round(m_tot, 4), cg_local_mm=[round(float(v), 1) for v in mom / m_tot], Izz_kgm2=round(Izz * 1e-6, 7))


def _alpha_t(b, t):
    """St-Venant torsion coefficient: T = alpha * b * t^2 * tau for a b x t rectangle (b >= t)."""
    b, t = max(b, t), min(b, t)
    tab = [(1.0, 0.208), (1.5, 0.231), (2.0, 0.246), (3.0, 0.267), (4.0, 0.282), (6.0, 0.299), (10.0, 0.312), (1e9, 0.333)]
    q = b / t
    for (q0, a0), (q1, a1) in zip(tab, tab[1:]):
        if q <= q1:
            return a0 + (a1 - a0) * (q - q0) / (q1 - q0)
    return 0.333


def lobe_junction(F, z_c):
    """rev3.5 (review M1): the striker's tangential force F (pan-frame +-Y at x -45, z_c) checked at cuts x = const through the bracket
    between the lobe (r 36) and the rib end (r 14) and just inboard of it. Numeric section from the CAD solid (0.5 mm grid, rim + rib band
    z HORN_TOP .. HORN_TOP + RIB t). Torsion about the radial axis T = F * (section centroid z - z_c), summed St-Venant rectangles per
    constant-thickness run; in-plane bending M = F * (45 - |x|) on the section. 'no_rib' caps the rib band at the 5 mm rim (rev3.4)."""
    if "junction" in _CACHE:
        cols = _CACHE["junction"]
    else:
        br = [wp for (n, prov, wp, st, m, s_) in _local_parts() if n == "cam_bracket"][0].val()
        cols = {}
        z0 = HORN_TOP
        for xc in (-36.0, -33.0, -30.0, -27.0, -24.0, -20.0, -16.0, -12.0):
            ys = np.arange(-39.75, 39.76, 0.5)
            col = []
            for yv in ys:
                t = 0.0
                for k in range(int(round(max(LOBE["t"], RIB["t"]) / 0.5))):
                    zz = z0 + 0.25 + 0.5 * k
                    if br.isInside(cq.Vector(xc, float(yv), zz), 1e-3):
                        t += 0.5
                col.append(t)
            cols[xc] = (ys, np.array(col))
        _CACHE["junction"] = cols

    def props(ys, t):
        dy = 0.5
        A = float((t * dy).sum())
        if A <= 0:
            return None
        zc = HORN_TOP + float((t * t / 2 * dy).sum()) / A
        yc = float((t * ys * dy).sum()) / A
        on = t > 0
        Iz = float((t[on] * dy * (ys[on] - yc) ** 2).sum())
        ymax = float(np.abs(ys[on] - yc).max()) + dy / 2
        K, i = 0.0, 0
        while i < len(t):                                   # runs of constant thickness -> rectangles
            j = i
            while j + 1 < len(t) and t[j + 1] == t[i]:
                j += 1
            if t[i] > 0:
                w = (j - i + 1) * dy
                K += _alpha_t(w, t[i]) * max(w, t[i]) * min(w, t[i]) ** 2
            i = j + 1
        return A, zc, Iz / ymax, K

    rows = []
    for xc, (ys, t) in cols.items():
        out = {}
        for lbl, tt in (("rib", t), ("no_rib", np.where((ys >= RIB["y"][0]) & (ys <= RIB["y"][1]) & (xc > -HUB["r"] + 3.0) & (xc < -RIB["r_in"]), np.minimum(t, HUB["t"]), t))):
            pr = props(ys, tt)
            if pr is None:
                continue
            A, zc, Zb, K = pr
            T = F * (zc - z_c)
            tau = T / K
            sig = F * (STRIKER["r"] - abs(xc)) / Zb
            out[lbl] = dict(area_mm2=round(A, 0), centroid_z_local=round(zc, 2), torsion_Nmm=round(T, 0), tau_MPa=round(tau, 2),
                            sigma_inplane_MPa=round(sig, 2), sf=round(min(20.0 / tau, 40.0 / sig), 2))
        rows.append(dict(x_pan_frame=xc, **out))
    gov = min(rows, key=lambda r: r["rib"]["sf"])
    gov0 = min(rows, key=lambda r: r["no_rib"]["sf"])
    return dict(rows=rows, governing_rib=dict(x=gov["x_pan_frame"], sf=gov["rib"]["sf"]),
                governing_no_rib_rev3_4=dict(x=gov0["x_pan_frame"], sf=gov0["no_rib"]["sf"]))


def robustness(tot, cg):
    g = 9.81
    pi = pan_stage_inertia()
    m_pan = pi["mass_kg"]
    cg_pan = np.array(pi["cg_local_mm"]) + np.array([AX, AY, Z0])
    h_pan = cg_pan[2] - (Z0 + HORN_TOP)
    r_pan = math.hypot(cg_pan[0] - AX, cg_pan[1] - AY)
    top = max(wp.val().BoundingBox().zmax for n, p, wp in parts(spec.DEFAULT_POSE))
    lever_top = top - (Z0 + HORN_TOP)
    lever_cam = ZC - HORN_TOP
    F = 50.0
    M_top, M_cam = F * lever_top / 1000, F * lever_cam / 1000
    preload = 3.0 / (0.2 * 0.005)
    M_joint = F * (top - Z0) / 1000
    bolt_tension_for_M = M_joint / 0.010 / 2
    # CR-H1 pads
    r_pad = (SKIRT["r_in"] + SKIRT["r_out"]) / 2
    tilt_on_pad = math.degrees(STOP_GAP / r_pad)
    tilt_between = math.degrees(STOP_GAP / (r_pad * math.cos(math.radians(45))))
    F_pad = max(M_top / (r_pad / 1000), M_top / (2 * r_pad * math.cos(math.radians(45)) / 1000))
    A_pad = (SKIRT["r_out"] - SKIRT["r_in"] - 0.4) * PADS["w"]
    # yaw stop (CR-MECH1). Design load = the MuJoCo hand shove AT the stop (sim/reports/mechanisms.md s6: 5.64-6.35 N.m) -> 6.4 N.m static,
    # SF >= 3; dynamic = the lossless shove-energy bound (head_pan_sim.json), SF >= 2.  T_shove (2.5 N.m, 50 N at r 50) stays the
    # mid-travel shove for the horn screws (the servo backdrives there). At the stop the TORQUE never passes through the horn, but the
    # hand force and the one-sided stop reaction leave a net RADIAL force on the servo output shaft (computed below, unrated).
    T_shove = 2.5
    T_stop = 6.4
    F_stop = T_stop / (STOP["r"] / 1000)                               # 142 N at r 45
    F_servo_stop = SV["stall_Nm"] / (STOP["r"] / 1000)
    z_str0, z_stop1 = HORN_TOP - SLV["l"] - STRIKER["head_h"], STOP_HEAD_TOP   # striker column bottom 41.5, stop column top 55.0
    z_c = (z_str0 + z_stop1) / 2                                         # contact band 41.5..55.0 (TPU over all of it) -> centroid 48.25
    arm_str = HORN_TOP - z_c                                             # striker cantilever from the lobe underside: 8.25
    arm_stop = z_c - LUG_TOP                                             # stop bolt cantilever from the lug top: 8.25
    Z_m5 = math.pi * 4.019 ** 3 / 32                                     # threaded core d3 (both critical sections are on the thread)
    Y129, Y88 = 1080.0, 640.0                                            # ISO 898-1 Rp0.2 class 12.9 / 8.8
    sig_str = F_stop * arm_str / Z_m5
    sig_stopb = F_stop * arm_stop / Z_m5
    # stop lug: horizontal (layer-plane) section at the lug top, bending about the radial axis (tangential load) - numeric
    br, r_s = LUG["boss_r"], STOP["r"]
    da = br / r_s
    xs, ys = np.meshgrid(np.arange(LUG["r0"], r_s + br, 0.1), np.arange(-br, br, 0.1))
    xs, ys = xs.ravel() + 0.05, ys.ravel() + 0.05
    inside = ((xs - r_s) ** 2 + ys ** 2 <= br ** 2) | ((np.hypot(xs, ys) <= r_s) & (np.abs(np.arctan2(ys, xs)) <= da))
    inside &= (xs - r_s) ** 2 + ys ** 2 > (STOP["hole"] / 2) ** 2
    yy = ys[inside]
    Z_lug = float((yy ** 2).sum() * 0.01 / np.abs(yy).max())
    sig_lug = F_stop * arm_stop / Z_lug
    L_bear = LUG_TOP - LUG["nut_z"][1]                                   # bolt in the Ø5.5 bore from the nut slot to the lug top
    p_bear = F_stop / (STOP["hole"] - 0.5) / L_bear * (1 + 6 * arm_stop / L_bear)   # rigid pin in an elastic bore, moment + shear
    # rim lobe (bracket printed flat): in-plane bending at the rim edge + torsion from the hanging striker
    lt, lw = LOBE["t"], LOBE["w"]
    sig_lobe = F_stop * (STRIKER["r"] - HUB["r"]) / (lt * lw ** 2 / 6)
    alpha = 0.196 + (0.246 - 0.196) * (lw / lt - 1.5) / 0.5             # St-Venant torsion coefficient, b/t 1.5..2
    tau_lobe = F_stop * arm_str / (alpha * lw * lt ** 2)
    A_contact_tpu = SLV["od"] * 0.6 * (z_stop1 - z_str0)                 # flattened TPU strip over the contact band
    Z_full = math.pi * (SKIRT["r_out"] ** 4 - SKIRT["r_in"] ** 4) / (4 * SKIRT["r_out"])
    # rev3.3: the root section (z 0..30) has the -X window -> numeric section modulus of the C, worst axis
    pts = []
    for i in range(720):
        a = (i + 0.5) * 0.5
        if WINDOW["a"][0] <= a <= WINDOW["a"][1]:
            continue
        for j in range(6):
            r = SKIRT["r_in"] + (j + 0.5) * (SKIRT["r_out"] - SKIRT["r_in"]) / 6
            pts.append((r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), r * math.radians(0.5) * (SKIRT["r_out"] - SKIRT["r_in"]) / 6))
    P = np.array(pts); cxy = (P[:, :2] * P[:, 2:3]).sum(0) / P[:, 2].sum()
    Z_skirt = 1e12
    for k in range(36):
        nrm = np.array([math.cos(math.radians(k * 5)), math.sin(math.radians(k * 5))])
        d = (P[:, :2] - cxy) @ nrm
        Z_skirt = min(Z_skirt, float((P[:, 2] * d ** 2).sum() / np.abs(d).max()))
    sig_skirt = F_stop * (z_c + PAD["lip"]) / Z_skirt
    simf = os.path.join(OUT, "head_pan_sim.json")
    sim = json.load(open(simf)) if os.path.exists(simf) else None
    F_dyn = sim["verdict"]["peak_stop_force_N_sim"] if sim else 4 * F_stop
    F_bnd = sim["shove_energy_bound"]["peak_force_N_at_r45"] if sim else 2.3 * F_stop
    kb = F_bnd / F_stop                                                  # dynamic-bound / static-design ratio
    J = lobe_junction(F_stop, z_c)                                       # rev3.5 lobe-to-rim junction (with the rib)
    # net radial force on the servo shaft at the stop: hand pushes tangentially at a camera point (T_stop), stop reacts at the striker
    rad = []
    for lbl, pt in (("camera centre", (XC, CAM_Y)), ("camera top end", (XC + CAM["L"] / 2 * U_VEC[0], CAM_Y)),
                    ("camera front face", (XC + CAM["D"] / 2 * N_VEC[0], CAM_Y))):
        rh = math.hypot(*pt); th = math.atan2(pt[1], pt[0])
        Fh = T_stop / (rh / 1000)
        v = np.array([-math.sin(th), math.cos(th)]) * Fh + np.array([0.0, F_stop])     # hand CCW at the point + stop reaction at (-45, 0)
        rad.append((lbl, round(Fh), round(float(np.linalg.norm(v)))))
    F_rad = (min(r[2] for r in rad), max(r[2] for r in rad))
    # horn screws, cradle root, saddle, retention, holding
    F_screw = T_shove / (len(HUB["screw_ang"]) * HUB["screw_r"] / 1000)
    bearing_cap = 3.0 * HUB["t"] * 40.0
    Zr = ((CR_X[1] - CR_X[0]) * (CR_Y[1] - CR_Y[0]) ** 2 - (POCKET["x"][1] - POCKET["x"][0]) * (POCKET["y"][1] - POCKET["y"][0]) ** 2) / 6
    sig_root = M_joint * 1000 / Zr
    Wo, Do, t = 2 * SAD_Y, 2 * SAD_N, SAD["t"]
    I_y = 2 * (Do * t * (SAD_Y - t / 2) ** 2) + t * Wo ** 3 / 12
    sig_saddle = F * abs(SAD_U0) * 0.6 / (I_y / SAD_Y)
    zip_cap = 2 * 180.0
    I = pi["Izz_kgm2"]
    T_slew = I * ACC_RAD_S2 + 0.2 * math.radians(SLEW_DEG_S) + 0.05            # inertia + sim damping 0.2 N.m.s/rad + cable drag
    bump = m_pan * 2 * g * r_pan / 1000
    stall, hot = SV["stall_Nm"], SV["stall_hot_Nm"]
    L = [
        dict(load_path="Head -> mast: 2x M5x20 (8.8) on pressed alu sleeves into the tapped 2040 top bores; lip registers on the mast faces",
             load=f"{F:.0f} N shove at the head top ({top - Z0:.0f} mm above the joint) = {M_joint:.2f} N.m", part="M5x20 + sleeves",
             failure_mode="joint gapping / loosening", capacity=f"preload ~{preload / 1000:.1f} kN per bolt at 3 N.m; {bolt_tension_for_M:.0f} N needed to gap",
             safety_factor=round(preload / bolt_tension_for_M, 1)),
        dict(load_path="Cradle servo block (PETG) over the pad (the skirt adds section; ignored)", load=f"{M_joint:.2f} N.m", part="head_cradle block root",
             failure_mode="layer split at the pad", capacity="PETG interlayer ~20 MPa", stress_MPa=round(sig_root, 2), safety_factor=round(20 / sig_root, 1)),
        dict(load_path="TILT SHOVE (CR-H1): camera -> bracket -> rim lands on the 4 skirt pads after the %.1f mm gap closes -> skirt -> floor/pad -> M5" % STOP_GAP,
             load=f"{M_top:.2f} N.m (50 N at the camera top, {lever_top:.0f} mm over the horn); {M_cam:.2f} N.m at the camera centre",
             part="pads 3 x 8 mm at r 35..38 (PETG, compression, layer-normal)", failure_mode="pad crushing",
             capacity=f"{A_pad:.0f} mm2 x 45 MPa", stress_MPa=round(F_pad / A_pad, 1), safety_factor=round(A_pad * 45 / F_pad, 1),
             note=(f"Rim lands after {tilt_on_pad:.1f} deg over a pad / {tilt_between:.1f} deg between pads (robustness_power.md CR-H1: 1.6-2.3). "
                   f"Worst pad load {F_pad:.0f} N. The servo output only carries the moment that closes a {STOP_GAP} mm gap at r {r_pad:.1f} "
                   "(rev3.3: halved from 1.0 so the rim lands before the output takes most of the shove). Gap 0.5 nominal, 0.3-0.8 go/no-go by "
                   "feeler, never shimmed. T5 is a RAMP (feeler pinched by ~15 N at the camera top), not a straight 50 N hit.")),
        dict(load_path="YAW SHOVE at the stop (CR-MECH1): bracket lobe + rib -> striker M5x35 (head down, TPU sleeve) -> stop bolt M5x35 (TPU sleeve) -> PETG lug -> skirt -> floor/pad -> M5",
             load=f"{T_stop} N.m (MuJoCo hand shove at the stop) -> {F_stop:.0f} N at r {STOP['r']:.0f}; servo driving into it at stall {F_servo_stop:.0f} N",
             part="striker M5 12.9 in bending (lever %.2f mm from the lobe underside to the contact centroid z %.2f)" % (arm_str, z_c),
             failure_mode="bent striker", capacity="12.9: 1080 MPa yield (8.8: 640)", stress_MPa=round(sig_str, 1), safety_factor=round(Y129 / sig_str, 1),
             note=("class 8.8 would give SF %.1f static; A2-70 stainless %.1f static / %.1f at the dynamic bound. If only A2 is on hand on build "
                   "day: fit it and swap to 12.9 later (it bends under abuse but still stops the head) - it does not block the build."
                   % (Y88 / sig_str, 450 / sig_str, 450 / (sig_str * kb)))),
        dict(load_path="Stop bolt M5x35 12.9 in bending, cantilever from the lug top (sleeve under the head)", load=f"{F_stop:.0f} N at {arm_stop:.2f} mm",
             part="stop bolt (2 off)", failure_mode="bent stop bolt", capacity="12.9: 1080 MPa yield (8.8: 640)", stress_MPa=round(sig_stopb, 1),
             safety_factor=round(Y129 / sig_stopb, 1), note="the shank at the lug top is the plain Ø5 (core used: conservative); 8.8 gives SF %.1f" % (Y88 / sig_stopb)),
        dict(load_path="Stop lug (PETG, Ø%.0f boss + web to the skirt): layer-plane section at the lug top, moment from the stop column" % (2 * br),
             load=f"{F_stop:.0f} N x {arm_stop:.2f} mm = {F_stop * arm_stop / 1000:.2f} N.m", part="lug top section (Z %.0f mm3, numeric)" % Z_lug,
             failure_mode="layer split at the lug top", capacity="PETG interlayer ~20 MPa", stress_MPa=round(sig_lug, 2), safety_factor=round(20 / sig_lug, 1),
             note="the bolt preload (snug, sleeve not bulging) and the skirt below only add margin; ignored"),
        dict(load_path="Stop bolt bearing in the PETG lug bore (Ø5.5, %.1f mm from the nut slot to the lug top)" % L_bear,
             load=f"{F_stop:.0f} N + {F_stop * arm_stop / 1000:.2f} N.m", part="lug bore", failure_mode="bore ovalising -> stop creeps",
             capacity="PETG bearing ~50 MPa", stress_MPa=round(p_bear, 1), safety_factor=round(50 / p_bear, 1)),
        dict(load_path="TPU 95A sleeves (striker + stop, same part as the elbow R-E1 sleeves) over the %.1f mm contact band" % (z_stop1 - z_str0),
             load=f"{F_stop:.0f} N", part="stop_sleeve_tpu x3", failure_mode="TPU tearing / walking",
             capacity=f"~{A_contact_tpu:.0f} mm2 contact x ~10 MPa", safety_factor=round(A_contact_tpu * 10 / F_stop, 1),
             note="each sleeve captured under a bolt head: cannot fall off; swap in a minute (spares bagged with the elbow ones)"),
        dict(load_path="Rim LOBE root (bracket printed flat: in-plane bending, load in the layer plane), lobe %.0f wide x %.0f thick" % (lw, lt),
             load=f"{F_stop:.0f} N at r {STRIKER['r']:.0f}, {STRIKER['r'] - HUB['r']:.0f} mm off the rim edge", part="cam_bracket lobe",
             failure_mode="lobe snaps off the rim", capacity="PETG in-layer ~40 MPa", stress_MPa=round(sig_lobe, 1), safety_factor=round(40 / sig_lobe, 1)),
        dict(load_path="Rim LOBE torsion from the hanging striker (lever %.2f mm), lobe %.0f x %.0f" % (arm_str, lw, lt),
             load=f"{F_stop * arm_str / 1000:.2f} N.m", part="cam_bracket lobe", failure_mode="lobe twists off (interlayer shear)",
             capacity="PETG interlayer ~20 MPa", stress_MPa=round(tau_lobe, 2), safety_factor=round(20 / tau_lobe, 1),
             note="why the lobe is 10 thick: at the rev3.3 5 mm the same load gives SF %.1f" % (20 / (F_stop * arm_str / (0.27 * lw * 5.0 ** 2)))),
        dict(load_path="Lobe-to-rim JUNCTION (rev3.5 rib, review M1): striker offset moment + in-plane bending, numeric cuts x -36..-12 (pan frame)",
             load=f"{F_stop:.0f} N at z {z_c:.2f}; torsion about the radial axis up to {max(r['rib']['torsion_Nmm'] for r in J['rows']) / 1000:.2f} N.m",
             part="cam_bracket lobe/rib/rim plate (USB slot at pan-frame 155 deg in the section)", failure_mode="rim plate cracks at the lobe root / USB slot corner",
             capacity="PETG interlayer ~20 MPa (shear), in-layer ~40 MPa", stress_MPa=None, safety_factor=J["governing_rib"]["sf"],
             note=(f"governing cut x {J['governing_rib']['x']}: SF {J['governing_rib']['sf']} static, {J['governing_rib']['sf'] / kb:.1f} at the dynamic bound. "
                   f"rev3.4 without the rib: SF {J['governing_no_rib_rev3_4']['sf']} static / {J['governing_no_rib_rev3_4']['sf'] / kb:.1f} dynamic at x {J['governing_no_rib_rev3_4']['x']}. "
                   "Rectangle-sum torsion (rim + rib) is approximate; the spare bracket is the fuse.")),
        dict(load_path="YAW SHOVE, DYNAMIC: lossless shove-energy bound onto the stop (head_pan_sim.json; the softer CR-MECH1 stack only lowers it)",
             load=f"bound {F_bnd:.0f} N at r 45 ({kb:.2f} x static); sim peak {F_dyn:.0f} N", part="striker / stop bolts / lug / lobe / TPU",
             failure_mode="governing: bent striker or stop bolt (12.9)",
             capacity="12.9 1080 MPa; PETG interlayer 20, bearing 50, in-layer 40; TPU ~10 MPa",
             safety_factor=round(min(Y129 / (sig_str * kb), Y129 / (sig_stopb * kb), 20 / (sig_lug * kb), 50 / (p_bear * kb), 20 / (tau_lobe * kb),
                                     40 / (sig_lobe * kb), A_contact_tpu * 10 / F_bnd, J["governing_rib"]["sf"] / kb), 1),
             note=(f"at the bound: striker {Y129 / (sig_str * kb):.1f} (8.8: {Y88 / (sig_str * kb):.1f}), stop bolt {Y129 / (sig_stopb * kb):.1f}, "
                   f"lug section {20 / (sig_lug * kb):.1f}, lug bore {50 / (p_bear * kb):.1f}, lobe torsion {20 / (tau_lobe * kb):.1f}, lobe root "
                   f"{40 / (sig_lobe * kb):.1f}, lobe-to-rim junction {J['governing_rib']['sf'] / kb:.1f}, TPU {A_contact_tpu * 10 / F_bnd:.1f} (rule >= 2). "
                   "The bound ignores the servo's backdrive friction; head_pan_sim.json is the rev3.3 single-sleeve stop (the rev3.4 two-sleeve "
                   "stack is softer, so the bound is conservative).")),
        dict(load_path="Servo output shaft, RADIAL, at the stop: the stop takes the torque, but hand force + one-sided stop reaction do not cancel",
             load="hand at the camera making %.1f N.m + stop %.0f N at r 45 -> net radial %d-%d N on the shaft" % (T_stop, F_stop, F_rad[0], F_rad[1]),
             part="STS3215 output shaft / bearing (metal gear)", failure_mode="spline play / bearing damage", capacity="UNRATED (no radial rating published)",
             safety_factor=None, note=("not in the SF minimum (no rating exists). Check: after the T5 yaw shoves, no radial play at the horn by "
                                      "hand and G-PAN repeatability re-passes; else pin the head at pan 0 "
                                      "and unplug J6 (grasping does not need pan). Spotter rule: nobody grabs the camera. Cases: %s" % rad)),
        dict(load_path="Skirt tube (r 35..38, with the -X window: open C at the root) carries the lug load to the floor", load=f"{F_bnd:.0f} N (dynamic bound) at {z_c + PAD['lip']:.0f} mm",
             part="skirt bending (Z %.0f mm3 with the window vs %.0f full ring)" % (Z_skirt, Z_full), failure_mode="skirt crack at the floor", capacity="PETG interlayer ~20 MPa",
             stress_MPa=round(sig_skirt * kb, 2), safety_factor=round(20 / (sig_skirt * kb), 0)),
        dict(load_path="Pan torque before the stop: horn 4x M3x8 (r 7, tapped aluminium horn) -> PETG hub 5 mm",
             load=f"{T_shove} N.m yaw shove mid-travel (servo backdrives by design)", part="hub screw bores + M3",
             failure_mode="bore ovalising -> backlash", capacity=f"{bearing_cap:.0f} N bearing per screw; force {F_screw:.0f} N",
             safety_factor=round(bearing_cap / F_screw, 1)),
        dict(load_path="Saddle sleeve root, lateral shove at the camera", load=f"{F:.0f} N", part="saddle back plate + side walls (2.5 mm)",
             failure_mode="sleeve cracks at the web", stress_MPa=round(sig_saddle, 2), capacity="PETG interlayer ~20 MPa",
             safety_factor=round(20 / sig_saddle, 1)),
        dict(load_path="Camera retention: front lip + bottom stop + key bar (geometry) + 2 zip ties", load=f"{CAM['mass']} kg x 5 g = {CAM['mass'] * 5 * g:.1f} N",
             part="2x 4.8 mm nylon zip ties", failure_mode="camera slides out of the open top", capacity=f"{zip_cap:.0f} N loop tensile",
             safety_factor=round(zip_cap / (CAM["mass"] * 5 * g), 0)),
        dict(load_path="Pan slew at the contract limits (90 deg/s, 3 rad/s2) with sim damping 0.2 N.m.s/rad + 0.05 N.m cable drag",
             load=f"I {I:.2e} kg.m2 -> {T_slew:.3f} N.m", part=f"STS3215 7.4 V at 7.0 V (hot {hot} N.m)", failure_mode="lag / stall",
             capacity=f"{hot} N.m hot", safety_factor=round(min(hot / T_slew, sim["verdict"]["pan_dynamic_SF_min"] if sim else 9), 2),
             note="hand %.3f N.m; MuJoCo sweep peak %s N.m (cad/out/head_pan_sim.json); 120 deg/s, 10 rad/s2 would be SF %s - never raise the limits"
                  % (T_slew, sim["cases"][0]["peak_servo_Nm"] if sim else "n/a", sim["cases"][1]["servo_SF_hot"] if sim else "n/a")),
        dict(load_path="Servo output bearing, 2 g vertical bump with the pan stage", load=f"{bump:.3f} N.m ({m_pan * 1000:.0f} g, CG {r_pan:.0f} mm off-axis)",
             part="STS3215 output bearing", failure_mode="bearing/shaft damage", capacity="servo output ~1 N.m moment (ASSUMED, as rev3.5)",
             safety_factor=round(1.0 / bump, 1)),
        dict(load_path="Fallback pin (servo dead): M3x20 through the hub into the captive nyloc, pan 0",
             load=f"if the servo is wrongly powered: stall {stall} N.m -> {stall / 0.017:.0f} N at r 17", part="M3 shank in 5 mm PETG hub",
             failure_mode="hub bore crush", capacity=f"{bearing_cap:.0f} N bearing", safety_factor=round(bearing_cap / (stall / 0.017), 1),
             note="unplug the XH-4 (below the cradle, reachable) when pinned; the STS3215 also torque-limits / overload-trips"),
    ]
    crash = dict(
        pan=(f"External yaw stop at +-{YAW_STOP_DEG:.0f} (CR-MECH1: M5 striker vs M5 stop bolts, TPU 95A sleeves, steel never on steel). The "
             "STS3215 has NO internal end stop (360 deg encoder): the metal stop is the only end of travel and protects the camera USB loop if "
             f"the servo is mis-commanded or mis-calibrated. Soft limit +-{PAN_SOFT:.0f} (software + the servo's angle-limit registers, written "
             "by head_calibrate). The servo at stall pushes only %.0f N into the stop (%.0f N design). Follow-the-feedback rule (|cmd - present "
             "position| > 15 deg for 300 ms -> cmd = position, hold 1 s, ramp back, SERVO_DEFLECTED) stops it fighting a shove." % (F_servo_stop, F_stop)),
        tilt=f"No tilt axis. A knock lands the rim on the pads after {tilt_on_pad:.1f}-{tilt_between:.1f} deg (CR-H1, {STOP_GAP} mm gap).",
        lift_into_head=("Cradle lowest point z 1108 (lip/skirt floor and stop lugs); XH-4 z 1082..1102. Both arm modules: nothing inside the r 130 "
                        "head envelope above z 1080 (robot_b.py checks the SO-100; integration v4 the elbow). Mast parts near the head reach at most z 1103 at the "
                        "971.6 hard top (mast rev3e: carriage 8.4 mm under the cradle, 27.6 mm from the XH-4 - review). Lift stall (~170 N) cannot lift the head off the 2 M5 (~6 kN preload)."),
        verdict=("Every static load path SF >= 3 (servo output protected by the pads and the external stop); dynamic pan SF >= 2 at the contract "
                 "limits (sim); no printed gears, no machine threads in plastic (nylocs in traps, alu sleeves, tapped metal horn; the 4 M2 servo "
                 "case screws self-tap into the servo's own case holes), pan 0 set in software (rim notch on the skirt groove), no adjustment "
                 "(gaps are go/no-go checks)."))
    return dict(load_paths=L, crash_into_hard_stop=crash, pan_stage=pi, shaft_radial_N_at_stop=list(F_rad), lobe_junction=J, dyn_bound_ratio=round(kb, 3), pan_stage_cg_height_above_horn_mm=round(float(h_pan), 1),
                pan_stage_cg_radius_mm=round(r_pan, 1), camera_centre_above_horn_mm=round(float(lever_cam), 1), camera_centre_forward_mm=XC,
                min_static_sf=min(l["safety_factor"] for l in L if l["safety_factor"] is not None and "slew" not in l["load_path"] and "DYNAMIC" not in l["load_path"]),
                min_dynamic_sf=min(l["safety_factor"] for l in L if "slew" in l["load_path"] or "DYNAMIC" in l["load_path"]))


def assembly_sequence():
    W = lambda **k: k
    return [
        W(step=1, title="DAY-0 GATE - measure before printing anything (about 20 min, protects the head prints)",
          parts=["STS3215 7.4 V (head) with its stock horn", "C270", "calipers"], fasteners=[],
          tool="calipers, 7.0 V bench supply (>= 2 A), bus-servo adapter + laptop (autocart_so100 head_calibrate)",
          direction="n/a",
          warnings=["servo: on the bench with the 7.0 V supply set ID 7 and centre it with head_calibrate (it lives alone on the head bus); "
                    "confirm it is the 7.4 V version (label) - NEVER on the 12 V arm bus",
                    "servo: caliper case bottom face to horn top (STEP 34.6 mm: sets the 0.5 mm rim-to-pad gap), shaft 10.2 mm from the end, "
                    "horn holes Ø14 tapped M3; the 4 bottom-face corner holes must be free for M2 screws (if the case screws sit there: use 2 mm "
                    "longer M2 in their place through the seat posts); edit SV if different",
                    "C270: confirm the monitor clip comes off WITHOUT opening the shell; caliper the shell (CAM: L x W x D, boot position/diameter, "
                    "lens protrusion) - the key bar and boot slot follow CAM",
                    "C270 USB-A plug overmould: caliper it (estimate 16 x 8); the rim slot is 18 x 10 - if the plug is bigger, edit CABLE_SLOT to plug + 2 mm",
                    "if the camera is late: print the bracket with the key bar removed and SAD c = 1.0 (zip ties alone hold it, SF > 100)",
                    "M5 NYLOCS: must be DIN 985 (thin, 5.0 high) - the lug slot is 5.5; ISO 7040 (6.8 high) does not fit. Bolts: 3x M5x35 "
                    "black class 12.9 (one length for striker and stop bolts); A2 stainless only as a temporary fallback",
                    "then re-run head.py and print"]),
        W(step=2, title="Cradle prep: sleeves, nylocs, floor P-clip, CAPTIVE mast bolts, 2 YAW STOP BOLTS",
          parts=["head_cradle", "2x alu spacer 8x5x8", "P-clip 6-8 mm", "2x stop_sleeve_tpu"],
          fasteners=[dict(size="M3", qty=1, type="nyloc slid into the fallback-pin side slot"), dict(size="M3", qty=1, type="nyloc pressed into the -X ear pocket (from below)"),
                     dict(size="M3", length_mm=10, qty=1, type="SHCS: floor P-clip on the -X ear (leave loose, the cable goes in at step 6 through the window)"),
                     dict(size="M5", length_mm=20, qty=2, type="ISO 4762 SHCS + DIN 125 dropped into the pad sleeves NOW (one turn of masking tape on "
                          "each shank under the pad keeps them captive); tightened at step 8"),
                     dict(size="M5", length_mm=35, qty=2, type="ISO 4762 SHCS class 12.9 (black, NOT stainless) + TPU sleeve under the head, down "
                          "through each +X lug into an M5 nyloc slid into the lug's side slot (CR-MECH1 stop bolts)")],
          tool="vice with soft jaws, 2.5 mm hex, 4 mm hex, 8 mm spanner (holds the nyloc in its slot)", direction="sleeves pressed +Z from below until flush with the socket ceiling; M5 bolts -Z from inside the drum",
          warnings=["sleeves end 0.2 mm under the pad top", "nylocs and M5 bolts go in BEFORE the servo (reached from inside the open drum)",
                    "stop bolts: nyloc into the slot (flats to the slot walls), sleeve on the bolt, bolt down until the sleeve is clamped. "
                    "GO/NO-GO (no feel): sleeve OD 9.0-9.3 by caliper after tightening (over 9.3 = too tight, back off); both stop columns "
                    "identical - no left/right part; paint-mark both nylocs"]),
        W(step=3, title="Pan servo into the cradle", parts=["STS3215 7.4 V, ID 7 (step 1)", "its stock 3-pin bus lead (one end cut, XH-4 crimped: 1 V+, 2 GND, 3 DATA, 4 empty)"],
          fasteners=[dict(size="M2", length_mm=6, qty=4, type="self-tapping (STS3215 / SO-100 kit case screws), up through the seat-post counterbores into the case bottom-face holes")],
          tool="PH0/PH1 screwdriver from below (cradle on the bench)", direction="lead plugged into either bottom bus connector first; servo lowered -Z into the "
          "pocket, shaft UP at the -X end, lead laid into the -X end-wall slot, along the floor, out through the floor notch",
          warnings=["rear passive horn NOT fitted", "pocket 0.4 mm/side, open bottom: drops in, no filing; it sits on the 4 post tops - snug the 4 M2 "
                    "(self-tapping into plastic: stop at contact, no threadlocker)", "the servo must not rock; if it does, one layer of tape on the pocket wall"]),
        W(step=4, title="Horn (stock, already on the spline)", parts=["STS3215 stock Ø20 horn"], fasteners=[dict(size="M3 (kit)", qty=1, type="horn centre screw, medium threadlocker")],
          tool="PH1 screwdriver", direction="horn -Z onto the spline in any clocking (pan 0 is set in software at step 7)", warnings=["paint-mark horn to shaft"]),
        W(step=5, title="Bracket sub-assembly on the bench", parts=["cam_bracket", "C270", "stop_sleeve_tpu", "P-clip"],
          fasteners=[dict(size="M5", length_mm=35, qty=1, type="ISO 4762 SHCS class 12.9 (same bolt as the stop bolts): striker, HEAD DOWN - TPU sleeve on the bolt under the lobe, up "
                          "through the 10 mm lobe, DIN 125 + M5 nyloc on the lobe top (CR-MECH1)"),
                     dict(size="zip tie 4.8 mm", length_mm=200, qty=2, type="camera in the saddle grooves"),
                     dict(size="M3", length_mm=12, qty=1, type="SHCS from the slot side + nyloc on the inner face: USB P-clip on the tab")],
          tool="4 mm hex + 8 mm spanner, 5.5 mm spanner, flush cutters, calipers", direction="camera slides DOWN the saddle (boot to the back, into the boot slot) until it sits on the end stop",
          warnings=["KEYED: the boot only fits the back-plate slot; a reversed camera is stopped by the front key bar - if it does not slide in freely, it is the wrong way round",
                    "SEATING (pan repeatability): push the camera HARD down onto the bottom end stop and against the -Y side wall, hold it there "
                    "while cinching both zip ties; then it cannot shift in the 0.5 mm/side saddle clearance",
                    "striker: HEAD DOWN (sleeve between the head and the lobe underside). GO/NO-GO: sleeve OD 9.0-9.3 by caliper after tightening; "
                    "paint-mark the nyloc. Head-up is wrong: the shank would hang lower and hit the lug at the stop (step 7 card check finds it)",
                    "USB: plug end down through the 18 x 10 rim slot, P-clip on the tab; mark the lead %.0f mm below the rim underside (USB_FREE_L)" % USB_FREE_L]),
        W(step=6, title="Bracket onto the horn, then clip the USB loop through the window", parts=["bracket sub-assembly", "cradle"],
          fasteners=[dict(size="M3", length_mm=8, qty=4, type="SHCS into the tapped horn holes, medium threadlocker")],
          tool="2.5 mm hex from straight above; 2.5 mm L-key through the skirt window", direction="bracket lowered -Z onto the horn with the striker at -X "
          "(USB plug hanging inside the drum); pull the plug out through the -X window, put the mark in the floor P-clip and tighten it through the "
          "window; lay both leads into the floor notch",
          warnings=["go/no-go: 0.3-0.8 mm feeler between the rim and each pad; out of range = servo/horn not seated -> fix the cause, never shim",
                    "USB loop (C270 lead stiffness): with the floor clip tightened, look at the pan-0 loop through the -X window; if it bulges out of "
                    "the window, put one zip tie or a tape band across the window (outside). Do NOT shorten the loop (only 10-16 mm slack at the ends)",
                    "the rim goes on in any spline clocking - pan 0 is set at step 7 (rim notch on the skirt 0 groove)", "paint-mark the 4 screws"]),
        W(step=7, title="Calibrate, sweep and stop check (power on, bench)", parts=["bench lead XH-4 + USB"], fasteners=[],
          tool="7.0 V bench supply, bus-servo adapter + laptop (head_calibrate), 2 mm drill shank, spring scale, 0.05 mm feeler",
          direction="n/a",
          warnings=["head_calibrate (torque off): turn the rim by hand until its notch sits on the skirt 0 groove -> it writes the centre (pan 0 "
                    "= mid count) and the +-%.0f angle limits into ID 7; check +90 lands on the +90 groove; soft +-%.0f: the 2 mm shank must pass between the striker sleeve and the stop sleeve at both ends" % (PAN_SOFT, PAN_SOFT),
                    "by hand (torque off): the striker sleeve lands on the stop-bolt sleeve at +-%.0f on BOTH sides (no metal click); watch the USB loop through the window - never taut, never out of the window" % YAW_STOP_DEG,
                    "GO/NO-GO card: at +-%.0f a 1 mm card must pass between the striker head and each lug top (nominal 1.5; an under-run striker nut lets the head hang low onto the PETG lug)" % PAN_SOFT,
                    "G-PAN repeatability (before G-P; the SO-100 grasps from the head camera alone): 60 mm tag fixed at 1 m, pan 0 -> +90 -> 0 "
                    "x20, 0.5 s settle, image each time (the 12-bit output encoder, 0.09 deg/count, closes the loop). PASS: tag-pose spread <= 3 mm "
                    "lateral. FAIL: do not debug - fit the M3x20 pin at pan 0 (step 11) and unplug J6 for grasp demos. Re-run G-PAN after the T5 yaw shoves",
                    "T5 as a RAMP: push at the camera top with the spring scale; a 0.05 mm feeler on the nearest pad must be pinched by 15 N. If not: "
                    "STOP, find the gap cause; never go straight to 50 N. Then 10 yaw shoves at the ends (land on the stop bolts); paint marks unmoved, "
                    "sleeves not split, no radial play at the horn by hand (the stop leaves an unrated radial load on the shaft)"]),
        W(step=8, title="Mount the head on the mast top", parts=["head module", "mast"],
          fasteners=[dict(size="M5", length_mm=20, qty=2, type="the captive ISO 4762 SHCS + DIN 125 from step 2, 3 N.m, medium threadlocker")],
          tool="4 mm hex key straight down through the two Ø11 rim access holes (pan 0)", direction="head lowered -Z, the lip drops over the mast -X/-Y/+Y faces; peel the tape as the bolt tips enter the bores",
          warnings=["head at pan 0 (the access holes line up over the bores only there)", "both leads hang out of the floor notch at -X"]),
        W(step=9, title="Connect (below the cradle)", parts=["XH-4 to the mast 3-conductor cable (J6: 7 V bus leg)", "USB to the laptop"],
          fasteners=[dict(size="zip tie 2.5 mm", length_mm=100, qty=1, type="bus lead + XH-4 to the USB lead just under the notch (the floor P-clip takes the tug)"),
                     dict(size="zip tie 2.5 mm", length_mm=150, qty=1, type="XH-4 + USB bundle to the mast e-stop bracket TOP BAR (defined home: cannot dangle into the lift path or be pulled by an e-stop slap)")],
          tool="flush cutters", direction="XH-4 mated BELOW the floor notch, outside the drum, tied to the e-stop bracket top bar",
          warnings=[("T7 (SO-100): LOOK pose = lift 300, SO-100 stowed, pan 0: the whole 60 mm tag on an item at depth 50/100/150 is in the "
                     "frame at both boards (view_study 6/6; geometry.md s10)") if MODULE == "so100" else
                    "T7 (elbow): gripper tag flag in frame at pan 0 at z 400/600/880",
                    "label at the XH-4: '7.4 V HEAD ONLY - never on the 12 V arm bus'",
                    "the bundle must not cross the e-stop harness at the button (route it on the other side of the bar)"]),
        W(step=10, title="(Option) iPhone clamp", parts=["printed phone clamp (later)", "2x M3 nut"],
          fasteners=[dict(size="M3", length_mm=10, qty=2, type="SHCS down into the nuts in the rim underside traps")], tool="2.5 mm hex",
          direction="clamp foot on the -Y half of the rim, centre line on the rim tick", warnings=["phone CG <= 15 mm from the axis (R-H1)", "re-run T5 (ramp)"]),
        W(step=11, title="(Only if the servo dies) pin the head at pan 0", parts=["M3x20 SHCS"], fasteners=[dict(size="M3", length_mm=20, qty=1, type="through the hub pin hole into the captive nyloc")],
          tool="2.5 mm hex", direction="turn to pan 0 (torque off), screw -Z", warnings=["unplug the XH-4 below the cradle first; HELLO head_pan = 0"]),
    ]


def joints_json():
    pan_parts = [f"{NAME}/{n}" for (n, prov, wp, st, m, s) in _local_parts() if st == "pan"]
    fixed = [f"{NAME}/{n}" for (n, prov, wp, st, m, s) in _local_parts() if st == "fixed"]
    o, nv, uv = camera_pose(0.0)
    pitch = -TILT_FIXED_DEG     # URDF: rotation about +Y; camera looking down = positive pitch
    return dict(
        subsystem=NAME, rev=REV, frame="global mm (X right/arm side, Y forward, Z up)",
        exported_pose=dict(pan_deg=pan_of(spec.DEFAULT_POSE), tilt_deg=TILT_FIXED_DEG),
        note="out/head.step and the parts list are at DEFAULT_POSE (pan 0). Animate: p = T(origin) * Rz(pan) * T(-origin) * p_export. "
             "Tilt is FIXED (no joint motion); 'tilt_deg' is kept as a fixed joint with no parts for tool compatibility. All grasping at pan 0.",
        joints=dict(
            pan_deg=dict(type="revolute", urdf_name="head_pan_joint", axis=[0, 0, 1], origin=[AX, AY, Z0 + HORN_TOP],
                         range_spec_deg=list(spec.PAN_RANGE_DEG), range_soft_deg=[-PAN_SOFT, PAN_SOFT], range_mech_deg=[-PAN_MECH, PAN_MECH],
                         positive="CCW from above; pan 0 = optical axis +X; +90 = +Y (drive direction)", parent="fixed",
                         actuator="STS3215 7.4 V bus servo ID 7, direct drive, absolute 12-bit encoder - no homing; fallback: pinned at 0", vmax_deg_s=SLEW_DEG_S, parts=pan_parts),
            tilt_deg=dict(type="fixed", urdf_name="head_tilt_fixed", axis_at_pan0=[0, -1, 0], origin=[round(float(v), 2) for v in o],
                          value_deg=TILT_FIXED_DEG, range_mech_deg=[TILT_FIXED_DEG, TILT_FIXED_DEG], parent="pan_deg", parts=[]),
            z_arm=dict(parts=[]), reach=dict(parts=[]), grip_open=dict(parts=[])),
        urdf=dict(
            head_pan_link=dict(parent="base_link (via mast)", joint="head_pan_joint revolute about +Z", origin_m=[AX / 1000, AY / 1000, (Z0 + HORN_TOP) / 1000],
                               limit_rad=[-math.radians(PAN_SOFT), math.radians(PAN_SOFT)], velocity_rad_s=round(math.radians(SLEW_DEG_S), 2)),
            head_camera_link=dict(parent="head_pan_link", joint="fixed",
                                  xyz_m_in_head_pan_link=[round(float(o[0] - AX) / 1000, 4), round(float(o[1] - AY) / 1000, 4), round(float(o[2] - Z0 - HORN_TOP) / 1000, 4)],
                                  rpy_rad=[0.0, round(math.radians(pitch), 4), 0.0],
                                  note="REP-103 body frame (x forward along the optical axis, z = image up AFTER the 90 deg software rotation). "
                                       "PLACEHOLDER until T0; calibrate the extrinsic once against a chassis AprilTag."),
            head_camera_optical_frame="child of head_camera_link, rpy (-pi/2, 0, -pi/2) - for the ROTATED (portrait-corrected) image",
            camera_mounting="PORTRAIT. Raw sensor rows run along image-up. Rotate the raw image +90 deg (cable end up) or -90 deg (cable end down) "
                            "before apriltag_ros, or publish a raw optical frame = optical frame rotated about its z by the same angle."),
        fixed_parts=fixed)


def run():
    report = dict(rev=REV, parts=[], interfaces={}, assumptions=ASSUMPTIONS)
    tot, mom = 0.0, np.zeros(3)
    loc = {n: (prov, wp, st, m, s) for (n, prov, wp, st, m, s) in _local_parts()}
    for n, prov, wp in parts(spec.DEFAULT_POSE):
        _, wl, st, m, src = loc[n]
        mk = _mass(prov, wl, m)
        c = _centroid(wp)
        tot += mk; mom += mk * c
        report["parts"].append(dict(name=n, provenance=prov, stage=st, source=src, mass_kg=round(mk, 4), bbox=bbox(wp)))
    fast = 0.012
    fc = np.array([AX, AY, Z0 + 35])
    cable = 0.025
    report["parts"].append(dict(name="fasteners_lumped (4x M2x6 servo case, 4x M3x8 horn, M3x12 + M3x10 P-clips, 2x M3 nyloc, 2x P-clip, 3 zip ties; spare M3x20 pin)",
                                provenance="bought", source="team stock M3 kit", mass_kg=fast, bbox=None))
    report["parts"].append(dict(name="cables_lumped (USB U-loop, servo bus lead)", provenance="owned", source="", mass_kg=cable, bbox=None))
    tot += fast + cable; mom += fast * fc + cable * np.array([AX, AY, Z0 + 40])
    cg = mom / tot
    report["total_mass_kg"] = round(tot, 3)
    report["cg_global_mm"] = [round(float(v), 1) for v in cg]
    report["planning_mass"] = dict(mass_kg=round(tot, 3), cg_global_mm=[round(float(v), 1) for v in cg],
                                   basis="printed volume x 1.27 g/cc x 0.70 + 12 g fasteners + 25 g cable (same figure as total_mass_kg)",
                                   mass_height_product_kg_m=round(tot * cg[2] / 1000, 3),
                                   tip_over_note="head %.2f kg at z %.0f (rev2.1 was 0.89 kg): integrator re-run the tip check; MASS_EST['head'] 0.8 -> 0.3." % (tot, cg[2]))
    off = np.array([cg[0] - MAST_AX, cg[1] - MAST_AY])
    g = 9.81
    report["mast_top_load"] = dict(axial_N=round(tot * g, 2), cg_offset_from_mast_axis_xy_mm=[round(float(v), 1) for v in off],
                                   static_moment_Nm=round(float(tot * g * np.hypot(*off) / 1000), 3),
                                   bump_2g_moment_Nm=round(float(tot * 2 * g * (cg[2] - Z0) / 1000), 3))
    report["robustness"] = robustness(tot, cg)
    report["assembly_sequence"] = assembly_sequence()

    env = envelope_sweep()
    report["envelope_check"] = dict(spec=spec.HEAD_ENVELOPE, pan_swept_deg=[-PAN_MECH, PAN_MECH], max_radius_about_mast_axis_mm=round(env["max_r_about_mast_axis"], 1),
                                    worst=env["worst"], z_range_mm=[round(env["z_min"], 1), round(env["z_max"], 1)],
                                    inside=env["max_r_about_mast_axis"] <= spec.HEAD_ENVELOPE["radius"] and env["z_max"] <= spec.HEAD_ENVELOPE["z"][1],
                                    note="below z 1110 only: the M5 shanks/sleeves (in the mast), the 2 mm locating lip around the mast "
                                         "-X/-Y/+Y faces (z 1108), the P-clip ear (z 1108) and the mated XH-4 hanging under the -X floor notch "
                                         "(z 1082..1102, outside the mast footprint).")

    skip = {frozenset({"head_cradle", f"mast_sleeve_8x5x8_{i}"}) for i in range(2)} | \
           {frozenset({f"m5x20_shcs_mast_{i}", f"mast_sleeve_8x5x8_{i}"}) for i in range(2)}
    ir = {}
    tests = [("DEFAULT", spec.DEFAULT_POSE), ("STOW", spec.POSE_STOW), ("HIGH_REACH(spec pan %g)" % spec.POSE_HIGH_REACH["pan_deg"], spec.POSE_HIGH_REACH)] + \
            [(f"pan{p:+d}", dict(pan_deg=p)) for p in (-int(PAN_MECH), -90, -45, 45, 90, int(PAN_MECH))]
    for lbl, p in tests:
        ir[lbl] = [list(x) for x in interferences([(n, w) for n, _, w in parts(p)], min_vol=0.5, skip=skip)]
    report["interference_results"] = dict(results=ir, intended_contacts_skipped=sorted(" <-> ".join(sorted(s)) for s in skip),
                                          note="face contacts (horn/hub, camera/saddle 0.5 clearance, servo/pocket 0.4 clearance) are zero-volume by construction")
    pr = {}
    for n, wp in PRINTED.items():
        bb = wp.val().BoundingBox()
        pr[n] = dict(print_bbox_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)], problems=check_printable(n, wp))
    report["printability_results"] = pr
    vols = {n: wp.val().Volume() for n, wp in PRINTED.items()}
    hrs = {n: round(0.3 + v * PETG * FILL / 10.0, 1) for n, v in vols.items()}
    report["print_list"] = [
        dict(part="head_cradle", qty=1, material="PETG", settings="0.2 mm, 4 walls, 30 % gyroid, 5 mm brim",
             orientation="floor/pad down; skirt, stop lugs and pads grow straight up; stop-lug nyloc slots bridge 8.2 mm; mast socket ceiling bridges 20.6 mm; nut slots bridge 5.9 mm; no supports",
             est_hours=hrs["head_cradle"], est_g=round(vols["head_cradle"] * PETG * FILL, 0), note="DO NOT PRINT before the day-0 gate (step 1)"),
        dict(part="cam_bracket", qty=2, material="PETG", settings="0.2 mm, 4 walls, 30 % gyroid",
             orientation="rim / base plate down (flat rim face lands on the pads); saddle leans %.0f deg forward; key bar bridges 26 mm; no supports" % (-TILT_FIXED_DEG),
             est_hours=hrs["cam_bracket"], est_g=round(vols["cam_bracket"] * PETG * FILL, 0),
             note="1 spare: the bracket is the fuse. DO NOT PRINT before the day-0 gate (horn + C270 + USB plug measured, SV/CAM/CABLE_SLOT edited)"),
        dict(part="stop_sleeve_tpu", qty=6, material="TPU 95A", settings="0.2 mm, 100 %", orientation="upright",
             est_hours=0.6, est_g=3.0, note=("CR-MECH1: 3 fitted (striker + 2 stop bolts) + 3 spares, in EVERY module configuration; print them "
                                            "in the TPU batch with the SO-100 bumper nose (not with the elbow parts, which are not printed when "
                                            "the SO-100 is fitted). Same part as the elbow stop sleeves.")),
    ]
    report["print_list_total_hours_incl_spares"] = round(hrs["head_cradle"] + 2 * hrs["cam_bracket"] + 0.6, 1)

    report["view_study"] = view_study()
    report["self_occlusion"] = self_occlusion()
    report["stop_check"] = stop_check()
    report["servo_fit"] = servo_fit()
    report["cable_check"] = cable_check()
    report["phone_check"] = phone_check()
    simf = os.path.join(OUT, "head_pan_sim.json")
    report["pan_sim"] = json.load(open(simf)) if os.path.exists(simf) else "not run (cad/out/head_pan_sim.py on gpu-4090)"

    lug_r = STOP["r"] + LUG["boss_r"]
    cb = [w for n, _, w in parts(spec.DEFAULT_POSE) if n == "head_cradle"][0].val().BoundingBox()
    fp = dict(x=[round(cb.xmin, 1), round(cb.xmax, 1)], y=[round(cb.ymin, 1), round(cb.ymax, 1)])
    report["interfaces"] = dict(
        consumes=dict(mast_top=dict(face_z=Z0, bores_xy=spec.MAST_TOP_BORES_XY, fasteners="2x M5x20 + DIN 125 on 8x5x8 alu sleeves, 3 N.m + medium threadlocker",
                                    locating="2 mm printed lip over the mast -X, -Y and +Y faces (z 1108..1110); +X side open",
                                    keepout=("nothing of the mast/lift/arm above z 1105 inside the cradle footprint: a disc r %.0f round the pan axis "
                                             "(%.0f, %.0f) plus the 2 stop-bolt lugs to r %.0f at +-%.1f deg (global x %.0f..%.0f, y %.0f..%.0f). Checked: "
                                             "mast parts there reach z <= 1103 at the 971.6 hard top (mast rev3e C1: carriage 8.4 mm under the cradle)." % (SKIRT["r_out"], AX, AY, lug_r, STOP_ANG, fp["x"][0], fp["x"][1],
                                                                                                         fp["y"][0], fp["y"][1]))),
                      arm=dict(rule="nothing of either arm module (SO-100 or elbow) inside the r 130 head envelope above z 1080 "
                                    "(spec.HEAD_ENVELOPE; robot_b.py checks this box for the SO-100, integration v4 for the elbow)",
                               module=MODULE, head_change_on_swap="none (same 2x M5, J6 XH-4 3-wire 7 V bus, USB)")),
        provides=dict(pan_axis_xy=[AX, AY], horn_top_z=Z0 + HORN_TOP, pan_positive="CCW from above, 0 = +X", pan_range_soft_deg=[-PAN_SOFT, PAN_SOFT],
                      pan_range_mech_deg=[-YAW_STOP_DEG, YAW_STOP_DEG], pan_servo_internal_deg=None, tilt_fixed_deg=TILT_FIXED_DEG,
                      pan_servo="STS3215 7.4 V bus servo, ID 7 alone on the head bus (tray adapter, 7.0 V buck); 360 deg encoder, no internal stop",
                      camera_optical_centre_pan0=report["view_study"]["camera_optical_centre_global_pan0"], cradle_footprint_global=fp,
                      phone_provision="2x M3 nut traps in the rim underside at %s (pan frame) + centre tick at x 0" % (PHONE["nut_xy"],)),
        connector=dict(
            head_plug="ONE JST-XH 4-way (latching, polarised): 1 V+ 7.0 V, 2 GND, 3 DATA, 4 empty (STS3215 bus, servo ID 7), mated BELOW the cradle "
                      "at the -X floor notch (head-local x -33..-27, y -17..-4, z -28..-8), zip-tied to the USB lead (J6 = 3-wire 7 V bus leg). "
                      "Label: '7.4 V HEAD ONLY - never on the 12 V arm bus'.",
            usb=f"C270 lead: bracket P-clip -> 18 x 10 rim slot -> {USB_FREE_L:.0f} mm free loop inside the drum -> floor P-clip -> floor notch -> beside the mast -X face",
            rules=["only the camera USB crosses the pan joint", "no VM / 12 V at the head", "both cables leave through the one floor notch (-X)"]),
    )
    report["decision_conflicts"] = [
        "decision_head.md / rev3.1 said 'iPhone never on the pan servo'; spec FINAL FEATURE SET + actuators.md R-H1 allow it with CG <= 15 mm. "
        "Rev3.2 provides the clamp interface (nut traps + centre tick + checked keep-in), the clamp itself is not designed.",
        "rev3.1 had a 1.0 mm 'stop ring' at r 15.5-18.5 and NO yaw stop; replaced by CR-H1 (pads at r 35-38) and the R-H2 external yaw stop.",
        "actuators.md R-H2 asks for the stop at +-133 / soft +-130; the head uses +-120 / +-117 (review H3; rev3.6: kept as the USB-loop "
        "protection, the STS3215 itself has no end stop). Driving (+90) and grasping (0) unaffected.",
        "plan/actuators.md still describes the head pan as a SER0044 (PWM + PAN_FB); rev3.6 uses the STS3215 7.4 V bus servo (user 2026-12-05).",
    ]
    rb = report["robustness"]
    report["open_issues"] = [
        "Day-0 gate (assembly step 1) is the only open input: STS3215 case-bottom-to-horn-top (STEP 34.6) + free bottom-face holes + tapped "
        "horn holes, ID 7 / centre (head_calibrate, 7.0 V), C270 shell + clip removal, USB-A overmould size. All are parameters (SV, HUB, CAM, "
        "CABLE_SLOT); re-run head.py after editing, then print.",
        "Servo output moment before the rim lands on a pad (%.1f-%.1f deg with the 0.5 mm gap) is unrated by analysis; T5 as a ramp (feeler "
        "pinched by 15 N at the camera top) is the proof and is non-destructive." % (math.degrees(STOP_GAP / 36.5), math.degrees(STOP_GAP / (36.5 * math.cos(math.radians(45))))),
        "CLOSED (review, mast rev3e C1): XH-4 vs carriage - 27.6 mm clear at the 971.6 hard top, cradle 8.4 mm clear. XH-4 is modelled 0.3 mm "
        "from the e-stop bracket (top z 1103): it now has a defined home (zip-tied to the bracket top bar, step 9; mast change request).",
        "Renders (head_*.png) refreshed with rev3.5 geometry (head.py --render, 2026-11-22).",
        "CR-MECH1 bolts must be class 12.9 (or 8.8: static SF >= 3 but the dynamic energy-bound SF drops below 2 on the bolts); A2 stainless is not allowed. Check the kit before day -2.",
        "Pan-stop sim (head_pan_sim.json) is the rev3.3 single-sleeve stop; the rev3.4 stack is softer, so its 326 N bound is kept as a conservative input (optional re-run, not a gate).",
        "Bench-only (not provable in CAD): pan repeatability (G-PAN), STS3215 case-screw holes free / M2 bite, C270 lead stiffness at the window, kit bolt class, "
        "radial play after T5 (unrated %d-%d N on the shaft at the stop)." % tuple(report["robustness"]["shaft_radial_N_at_stop"]),
        "Head mass: %.3f kg at z %.0f - integrator re-runs the tip check (MASS_EST['head'])." % (report["total_mass_kg"], report["cg_global_mm"][2]),
    ]
    report["change_requests"] = [
        "rev3.6 elec (owner): J6 = 3-wire 7 V bus leg (V+ 7.0 V, GND, DATA; XH-4 pin 4 empty) from the tray bus-servo adapter / 7.0 V buck; "
        "+5V_SERVO / PWM_PAN / PAN_FB, the head 5 V rail and its R-P4 stall test are gone. Label both ends '7.4 V HEAD ONLY - never on the 12 V arm bus'.",
        "rev3.6 fw/sw (owner): head pan = STS3215 ID 7 on its own bus; soft +-117 (2.042 rad) in software and in the servo angle-limit "
        "registers (head_calibrate); external stop +-120 unchanged; no PAN_FB calibration, no servo-travel day-0 parameter.",
        "rev3.6 assembly.py / parts_lib.py: part renamed head/pan_servo_SER0044 -> head/pan_servo_STS3215 (assembly.py head_base list "
        "updated; parts_lib's DSS-M15S render swap no longer matches, so the STEP body renders).",
    ]
    report["change_requests_rev3_5"] = [
        "spec.py: MASS_EST['head'] -> %.2f; PAN_RANGE_DEG (-130, 130) -> (-117, 117); HEAD note 'pan soft +-117, external stop +-120 (servo +-135), "
        "CR-H1 pads 0.5 mm gap'." % report["total_mass_kg"],
        "fw: PAN soft limit 2.269 -> 2.042 rad (+-117); two-point PAN_FB calibration at pan 0 / +90 (rim notch on the skirt grooves); "
        "follow-the-feedback 15 deg / 300 ms (SERVO_DEFLECTED); no pan motion during sill/elevator crossings (elevator.md).",
        "URDF / sw/CONTRACT.md: head_pan_joint limit +-2.042 rad soft, +-2.094 mech (external stop); pan_vmax 1.57, pan_accel 3.0 (never raise). "
        "DELETE the stale rows: pan_pos soft limit +-2.967 (+-170 deg), pan_home_pos (+3.02), switch_bits bit2 pan home, HOME order 'lift, arm, pan' "
        "(pan is a servo: no homing) - actuators CR-ACT10.",
        "integration (assembly.py) + robot_b.py: re-run checks/pan sweep with head rev3.5 (rib on the bracket top r 14..36 at pan-frame 180, z 1166.5..1181.5; CR-MECH1: the PETG lugs at +-30..41 deg are gone; 2 stop-bolt "
        "lugs at +-48.5 deg, r 37.5..52, z 1108..1150 + stop columns to z 1165; rim lobe 10 thick, striker nyloc top z 1182.5, M5x35 tip z 1191.5 at pan-frame 180; -X skirt window; XH-4 below "
        "the cradle at local (-30,-10), z -28..-8) for BOTH END_EFFECTOR values.",
        "videos/checklists (step order): head steps 1-9 changed - day-0 gate before printing; M5 mast bolts captive at step 2; bracket on the horn "
        "BEFORE the floor P-clip (tightened through the window); XH-4 mated below the cradle; T5 as a ramp (15 N feeler check) not a 50 N hit.",
        "sheet/parts.json line 42: SER0044 is 'gripper + elbow + head pan' (qty per actuators R-E0); note the team-bought 25T aluminium clamp horns "
        "(x3, outside the budget) - the head assumes one of them.",
        "build_plan (NOT parts.json - BOM frozen), team-stock line: head yaw stop = 3x M5x35 ISO 4762 class 12.9 (black alloy; one length "
        "for striker + 2 stop bolts), 3x M5 nyloc DIN 985 (thin, 5.0 high; NOT ISO 7040), 1x DIN 125 M5; plus 1x M3x10 + 1 P-clip + 1 M3 nyloc "
        "(floor clip), 2x M3 nut (phone option). Check the kit TODAY: black 12.9 and DIN 985; if not, a bag is a few dollars (team purchase, "
        "plan note only). A2 on build day = fit and swap later (static SF %.1f), not a blocker." % (450.0 / [l for l in rb["load_paths"] if l["load_path"].startswith("YAW SHOVE at the stop")][0]["stress_MPa"]),
        "build_plan Day -3 TPU batch: the head needs stop_sleeve_tpu x3 + 3 spares in EVERY configuration - print them with the SO-100 "
        "bumper_nose_5 (the elbow TPU parts are not printed when END_EFFECTOR = so100); replace 'stop sleeves x6 (+1 head)'. "
        "Day -2: head_cradle after the day-0 gate (servo travel, nyloc height, horn, C270, USB plug). Day 1: G-PAN repeatability gate before G-P.",
        "spec.py / plan/crosscheck.md / plan/build_plan.md: head rev3.3 -> rev3.5 (rev3.4 CR-MECH1 + review); crosscheck FAIL 1 and build_plan "
        "R5 -> CLOSED in CAD (M5 striker + 2 M5 stop bolts, TPU 95A, +-120), the T5 yaw-shove bench check remains; T5 row 'per head rev3.3' -> rev3.5. "
        "spec PAN_RANGE_DEG comment: '+-117 soft, stop +-120 if the day-0 servo half-travel >= 128 (else half - 8)'.",
        "build_plan / spec R7 (SO-100 default): head camera is the ONLY grasp sensor -> add gate G-PAN (60 mm tag at 1 m, pan 0 -> +90 -> 0 x20 "
        "from the + side, 0.5 s settle, spread <= 3 mm lateral) on day 0/1 before G-P; FAIL = pin at pan 0, J6 unplugged for grasp demos.",
        "sw / fw (CONTRACT): LOOK image taken only after pan has settled 0.5 s at target, target always approached from the + side (overshoot "
        "+2 deg then return when coming from -); with END_EFFECTOR so100 the grasp pose comes from the head tag at pan 0 only.",
        "mast (owner) + build_plan: the head XH-4 + USB bundle is zip-tied to the e-stop bracket TOP BAR (or add a 3 x 1.5 tie slot there): "
        "modelled XH-4 is 0.3 mm from the bracket (top z 1103) and the bundle crosses the e-stop harness - route it on the far side of the button.",
        "sim (head_pan_sim.py / mechanisms.md s6 owner): optional re-run with the rev3.4 stop - contact at r 45, sleeve-on-sleeve first (two TPU "
        "95A sleeves in series over 46.5..50, single elsewhere): softer than the rev3.3 single sleeve, so the energy bound used here (326 N) is "
        "conservative; actuators.md line 233 / mechanisms.md CR-MECH1 text 'r ~35 mm' -> 'r 45 (outside the CR-H1 skirt), 142 N design'.",
        "plan/actuators.md R-E1 (elbow owner, FYI): the elbow striker hangs ~12 mm under its lug - check it in BENDING, not only shear "
        "(186 N x 12 mm on an M5 core = 350 MPa: SF 1.8 for 8.8, 3.1 for 12.9) -> specify class 12.9 there too.",
    ]
    sim = report["pan_sim"] if isinstance(report["pan_sim"], dict) else {}
    rb = report["robustness"]
    cab = report["cable_check"]["cables"][0]
    report["review_resolution_rev3_3_rev3_4"] = [
        dict(priority="high", item="USB plug cannot be threaded (rim slot 7x7, floor hole 6x7 closed)", status="fixed",
             change=f"Rim slot -> closed 18 x 10 at pan-frame {SLOT_ANG:.0f} deg (plug ~16 x 8 estimate + 2; moved off the striker lobe root, "
                    "which an open-to-edge slot at 180 would have cut); floor hole -> NOTCH open to the -X skirt window, so nothing is threaded "
                    "there. CABLE_SLOT is a day-0 parameter.", check=f"cable_check {cab['verdict']} at every pan incl. +-135 (min slack "
                    f"{min(r['slack_vs_helix_mm'] for r in cab['rows'])} mm); printability {[k for k, v in report['printability_results'].items() if v['problems']] or 'clean'}"),
        dict(priority="high", item="Drum sealed after the bracket goes on", status="fixed",
             change="(a) skirt window 160..207 deg, z 0..30 (10 mm under the striker nut, between the 135/225 pads, opposite the lugs): floor "
                    "P-clip tightened after the bracket is on, USB loop visible in the sweep. (b) XH-4 mated below the cradle at the notch; +Y "
                    "anchor ear deleted. Steps 6, 8, 9, 11 rewritten.", check="skirt SF %s with the window (numeric C-section); interference clean at "
                    "all poses" % [l["safety_factor"] for l in rb["load_paths"] if l["load_path"].startswith("Skirt")][0]),
        dict(priority="high", item="Yaw stop margin (2 deg) smaller than horn clocking (7.2 deg)", status="fixed",
             change="External stop +-120, soft +-117 (review said 115: 117 keeps the old 3 deg soft-to-stop gap, so the shove energy into the "
                    "stop and the dynamic SF do not grow; tracking error peak is 2.1 deg). 15 deg to the servo's own stop. Lugs at +-42..54 deg.",
             check=f"stop_check {report['stop_check']['verdict']}; MuJoCo re-run: stop holds {sim.get('verdict', {}).get('stop_holds')}, "
                   f"max |pan| {max((c['max_abs_pan_deg'] for c in sim.get('cases', [])), default='n/a')} deg (rev3.6: no servo stop behind it)"),
        dict(priority="high", item="Prints depend on unmeasured horn / servo / C270", status="fixed (process)",
             change="Assembly step 1 is a DAY-0 GATE (horn, tab-to-horn-top, C270 shell + clip, USB overmould); print_list says DO NOT PRINT before "
                    "it; late-camera fallback (no key bar, SAD c 1.0) documented.", check="n/a (procedure)"),
        dict(priority="medium", item="Tilt catch engages late; T5 destructive", status="fixed",
             change=f"Rim-to-pad gap 1.0 -> {STOP_GAP} mm (accept 0.3-0.8): rim lands after %.1f-%.1f deg. T5 is a ramp: 0.05 mm feeler pinched "
                    "by 15 N at the camera top, else stop. Step 3 checks the servo does not rock in its pocket." % (
                        math.degrees(STOP_GAP / 36.5), math.degrees(STOP_GAP / (36.5 * math.cos(math.radians(45))))),
             check="pad SF %s" % [l["safety_factor"] for l in rb["load_paths"] if l["load_path"].startswith("TILT")][0]),
        dict(priority="medium", item="Mast M5 bolts dropped blind through the rim", status="fixed",
             change="Bolts + washers go into the pad sleeves at step 2 (tape on the shank keeps them captive); step 8 only tightens them.", check="n/a"),
        dict(priority="low", item="Horn index", status="fixed (simple)",
             change="1 mm rim-edge notch at pan-frame 0 + skirt grooves at 0 / +90: index check at step 6 and the 2-point calibration marks.", check="n/a"),
        dict(priority="low", item="Doc drift (parts.json line 42, MASS_EST, CONTRACT pan rows)", status="change requests raised", change="see change_requests", check="n/a"),
        dict(priority="added", item="Rim lobe root (striker -> rim) was not in the load-path table", status="added",
             change="new DYNAMIC load path row (bound and sim)", check="SF %s" % [l["safety_factor"] for l in rb["load_paths"] if "LOBE" in l["load_path"]][0]),
        dict(priority="high (CR-MECH1)", item="Yaw stop was a PETG lug (designed for 2.5 N.m; a hand shove reaches the stop at 5.6-6.4 N.m)", status="fixed (rev3.4)",
             change="R-E1 stop: M5x30 striker HEAD DOWN with a TPU sleeve under the 10 mm rim lobe (r 45, pan-frame 180) vs 2x M5x35 stop bolts "
                    "head up with TPU sleeves in PETG lugs at +-%.1f deg (side-entry nylocs). Steel-TPU-steel everywhere, heads 3.5 mm apart in z. "
                    "r 45 instead of ~35: a striker at r 35 would cut the CR-H1 skirt (r 35..38) on every pan." % STOP_ANG,
             check="stop_check %s; design %.1f N.m static min SF %s, dynamic bound SF %s" % (report["stop_check"]["verdict"], 6.4,
                   min(l["safety_factor"] for l in rb["load_paths"] if "DYNAMIC" not in l["load_path"] and ("CR-MECH1" in l["load_path"] or "Stop " in l["load_path"] or "LOBE" in l["load_path"] or "TPU 95A sleeves" in l["load_path"])),
                   [l["safety_factor"] for l in rb["load_paths"] if l["load_path"].startswith("YAW SHOVE, DYNAMIC")][0])),
    ]
    vs_ = report["view_study"]
    J = rb["lobe_junction"]
    sc = report["stop_check"]
    stp = [l for l in rb["load_paths"] if l["load_path"].startswith("YAW SHOVE at the stop")][0]
    report["review_resolution"] = [
        dict(priority="high", item="SO-100 default: head camera is the only grasp sensor -> pan repeatability matters", status="fixed (gate + procedure)",
             change=("G-PAN gate in step 7 (60 mm tag at 1 m, pan 0 -> +90 -> 0 x20 from the + side, 0.5 s settle, spread <= 3 mm lateral; FAIL = "
                     "M3x20 pin at pan 0 + J6 unplugged, no debugging); camera seated hard on the bottom stop and -Y wall before cinching (step 5); "
                     "LOOK image after 0.5 s settle (sw/fw change request); re-run G-PAN after T5."),
             check="view_study.pan_repeatability: farthest %s grasp tag %d mm -> %.1f mm lateral per 0.5 deg; SO-100 LOOK targets %s whole-tag (baseline FOV)"
                   % (MODULE, vs_["pan_repeatability"]["farthest_grasp_tag_mm"], vs_["pan_repeatability"]["lateral_mm_per_0p5deg"],
                      vs_["coverage_summary"][BASELINE_FOV]["grasp_whole_tag"])),
        dict(priority="high", item="Head consumables tied to the elbow batch; bolt class unchecked", status="fixed in head.py + change request (build_plan)",
             change=("print_list: stop_sleeve_tpu x6 (3 + 3 spares) in every configuration, printed with the SO-100 bumper nose; team-stock line "
                     "3x M5x35 12.9 + 3x M5 nyloc DIN 985 + 1x DIN 125 (plan note only, BOM frozen); check the kit today; A2 = fit and swap later."),
             check="A2-70 striker static SF %.1f (fallback only); 12.9 static SF %s" % (450.0 / stp["stress_MPa"], stp["safety_factor"])),
        dict(priority="medium", item="Lobe-to-rim junction unchecked (5 mm rim plate next to the USB slot)", status="fixed (rib + new load-path row)",
             change=("Boss continued inboard as a RIB from r 36 to r 14 on pan-frame y -8..+1, 15 mm tall incl. the rim (10 mm gave SF 1.9 dynamic) (clear of the slot corner y +1.6, P-clip tab, "
                     "phone M3 hole, horn screws); still prints rim-down, no supports. New numeric load-path row (cuts x -36..-12)."),
             check="junction SF %.2f static / %.2f dynamic bound with the rib (rev3.4 without: %.2f / %.2f); printability %s; phone keep-in now "
                   "touched by the rib (notch the later foot)" % (J["governing_rib"]["sf"], J["governing_rib"]["sf"] / rb["dyn_bound_ratio"],
                   J["governing_no_rib_rev3_4"]["sf"], J["governing_no_rib_rev3_4"]["sf"] / rb["dyn_bound_ratio"],
                   report["printability_results"]["cam_bracket"]["problems"] or "clean")),
        dict(priority="medium", item="Two bolt lengths (M5x30 / M5x35) can be swapped silently", status="fixed",
             change="Striker is now M5x35 too: 3x identical M5x35 12.9. Optional hex pocket on the lobe top NOT done (it would cut the striker "
                    "bearing length 10 -> 7 mm in the lobe); the DIN 125 + nyloc stay.",
             check="stop_check %s; interference at all poses: %s" % (sc["verdict"], "clean" if all(not v for v in report["interference_results"]["results"].values()) else report["interference_results"]["results"])),
        dict(priority="medium", item="'Just clamped, must not bulge' is a feel adjustment", status="fixed (go/no-go)",
             change="Sleeve OD 9.0-9.3 by caliper after tightening (steps 2, 5); 1 mm card between striker head and each lug top at +-%.0f (step 7); "
                    "2 mm drill shank at +-%.0f (kept); paint-mark the three nylocs." % (PAN_SOFT, PAN_SOFT),
             check="nominal striker-head-to-lug-top 1.5 mm, soft-limit gap %.2f mm" % sc["gap_at_soft_limit_mm"]),
        dict(priority="medium", item="Day-0 gate missing servo travel, nyloc height, C270 lead stiffness", status="fixed",
             change=("Step 1: measure real half-travel -> SERVO_HALF_TRAVEL_DEG; YAW_STOP_DEG = min(120, half - 8) and PAN_SOFT = stop - 3 follow "
                     "automatically (re-run before the cradle prints). DIN 985 nylocs required (5.5 slot). Step 6: USB loop vs window -> zip tie / tape "
                     "band across the window if it bulges out; never shorten the loop."),
             check="rev3.6: superseded (STS3215: stop +-%.0f fixed, soft +-%.0f)" % (YAW_STOP_DEG, PAN_SOFT)),
        dict(priority="medium", item="XH-4 / bundle has no defined home (0.3 mm from the e-stop bracket, crosses the e-stop harness)", status="fixed (procedure) + change request (mast/build_plan)",
             change="Step 9: XH-4 + USB zip-tied to the e-stop bracket top bar, routed on the far side of the button. Open issue 'XH-4 vs carriage' closed (27.6 mm at the 971.6 hard top, cradle 8.4 mm; mast rev3e C1, per review).",
             check="n/a (mast geometry not owned here)"),
        dict(priority="low", item="head.py elbow-centric; stale text", status="fixed",
             change=("MODULE = spec.END_EFFECTOR switches the view-study targets (so100: LOOK pose, tag at board + 60, depth 50/100/150, both boards) "
                     "and the step-9 T7 check; interface rule -> 'nothing of either arm module inside the r 130 head envelope above z 1080'; "
                     "'1.0 mm gap' -> STOP_GAP; '985 top stop' -> 971.6 hard top; 'stop load never passes through the horn' reworded + new "
                     "radial-load row (unrated, %d-%d N, not in the SF minimum). Change requests: spec/crosscheck/build_plan head rev -> 3.5, FAIL 1 / R5 closed in CAD."
                     % tuple(rb["shaft_radial_N_at_stop"])),
             check="module %s; view study %s" % (MODULE, vs_["coverage_summary"][BASELINE_FOV])),
        dict(priority="low", item="head_pan_sim.json is the rev3.3 single-sleeve stop", status="not re-run (optional)",
             change="kept as a conservative input (the rev3.4 two-sleeve stack is softer); noted in the DYNAMIC row and open issues. Spotter rule kept.",
             check="dynamic min SF %s" % rb["min_dynamic_sf"]),
    ]
    report["rev3_6_changes"] = [
        "Pan servo SER0044 (PWM, analog PAN_FB, tabs, 5 V) -> Feetech STS3215 7.4 V bus servo (team-owned), ID 7 alone on a 7.0 V bus; body = "
        "vendor STEP STS3215_03a (rear passive horn removed), Rz 180 with the horn top on HORN_TOP 56.5 (unchanged): rim, bracket, pads, yaw "
        "stop and the camera optical centre do not move.",
        "Cradle: pocket 41.2 x 25.6 -> 46.2 x 25.6 (0.4/side), block x -13.6..38.6, y +-15.8 to z 40; tab shelf + 4 M3 nyloc slots deleted; "
        "4 seat posts to z 21.9 under the case bottom-face holes, 4x M2x6 self-tapping up through counterbores; +X end cap to the skirt top round "
        "the servo tail (corner r 37.3 > skirt r_in 35); -X end-wall lead slot (open top); P-clip ear fixed at x -31..-19.64 (unchanged clip position); "
        "fallback pin y -17 -> -18 (rim hole follows).",
        "cam_bracket: 4 horn screws M3x8 on Ø14 now at 45/135/225/315 (the STS3215 horn pattern as modelled); the horn's spline clocking is free (pan 0 in software).",
        "Yaw stop simply +-120 (SERVO_HALF_TRAVEL_DEG / 7.2 deg clocking logic deleted: no internal end stop), soft +-117; cable check to +-120.",
        "Steps 1/3/4/7/9 rewritten (ID 7 + head_calibrate on the 7.0 V bench supply; M2 case screws from below; no PWM/PAN_FB/5 V); J6 = 3-wire 7 V bus leg.",
    ]
    report["rev3_5_changes"] = [
        "Module-aware (spec.END_EFFECTOR = %s): view-study targets, step-9 T7 check and the arm interface rule; head hardware unchanged for either module." % MODULE,
        "Striker M5x30 -> M5x35 (one bolt length for all three yaw-stop bolts).",
        "cam_bracket: lobe-to-rim RIB r 36 -> 14, pan-frame y -8..+1, 15 tall incl. the rim (z HORN_TOP..+15); new numeric junction load-path row.",
        "SERVO_HALF_TRAVEL_DEG day-0 parameter drives YAW_STOP_DEG (min 120, half - 8) and PAN_SOFT (stop - 3) (removed in rev3.6).",
        "Go/no-go checks (sleeve OD 9.0-9.3, 1 mm card, 2 mm shank, paint marks), G-PAN repeatability gate, camera seating, USB-loop window band, "
        "XH-4 tied to the e-stop bracket; TPU sleeves x6 independent of the elbow batch; DIN 985 nylocs.",
        "Servo-shaft radial load at the stop reported (unrated); stale text fixed ('1.0 mm gap', '985', elbow-only rules).",
    ]
    report["rev3_4_changes"] = [
        "CR-MECH1: PETG yaw-stop lugs (+-30..41 deg, r 37.5..49) and their relief cuts deleted; 2 stop-bolt lugs at +-%.2f deg (Ø14 boss + web, "
        "z -2..40, Ø5.5 bore, side-entry M5 nyloc slot opening outward) carry M5x35 12.9 stop bolts head up with a TPU 95A sleeve (z 40..55)." % STOP_ANG,
        "Striker inverted: M5x30 12.9 HEAD DOWN, TPU sleeve under the lobe (z 41.5..56.5), DIN 125 + nyloc on the lobe top; rim lobe 12 x 5 -> "
        "16 wide x 10 thick (boss grown up from the rim, bracket still prints rim-down).",
        "Design load raised 2.5 -> 6.4 N.m at the stop (MuJoCo hand shove, mechanisms.md s6); load-path rows for striker, stop bolt, lug section, "
        "lug bore, TPU, lobe root and lobe torsion, static and dynamic bound; stop_check now checks steel-to-steel and striker-to-cradle distances.",
        "3 TPU sleeves (was 1); fasteners M5x30 + 2x M5x35 + 1 DIN 125 + 3 nyloc (team stock).",
    ]
    report["rev3_3_changes"] = [
        "Rim cable slot 7 x 7 at 180 deg -> 18 x 10 closed slot at pan-frame %.0f deg (USB-A plug passes; off the striker lobe root); P-clip tab moved inboard of it." % SLOT_ANG,
        "Floor cable hole (closed 6 x 7) -> floor NOTCH open to a -X skirt WINDOW (160..207 deg, z 0..30): leads are laid in, the floor P-clip is tightened and the loop inspected with the bracket on.",
        "XH-4 mate moved out of the drum to below the floor notch; +Y anchor ear deleted.",
        "Yaw stop +-133 -> +-120, soft +-130 -> +-117 (3 deg soft-to-stop gap kept, so the shove energy and its SF are unchanged) (15 deg margin to the servo's own stop > 7.2 deg spline clocking); lugs moved to +-42..54 deg.",
        "Rim-to-pad gap 1.0 (0.5-1.5) -> 0.5 (0.3-0.8): rim lands after 0.8-1.1 deg; T5 is a ramp.",
        "Index: 1 mm rim-edge notch at pan-frame 0 + skirt grooves at 0 / +90 (horn index check and 2-point calibration).",
        "Mast M5 bolts captive in the pad sleeves from step 2; day-0 measuring gate before any print.",
    ]
    report["rev3_2_changes"] = [
        "CR-H1: drum skirt r 35-38 with 4 raised pads (45/135/225/315), rim r 39 on the bracket, 1.0 mm gap -> tilt shove lands after 1.6-2.2 deg.",
        "R-H2: external yaw stop at +-133: M5x25 striker + TPU sleeve on a rim lobe (r 45, pan-frame -X) against two PETG lugs on the skirt (+X wedge).",
        "Keyed C270 saddle: boot slot in the back plate (upside-down impossible) + key bar across the front window top (backwards impossible).",
        "iPhone provision: 2 nut traps + centre tick on the rim; keep-in checked against the pan stage and the view.",
        "USB loop moved inside the drum (enclosed, no pinch points), free length %.0f mm." % USB_FREE_L,
        "SER0044 numbers 0.90 nominal / 0.77 hot; pan slew at the contract limits 90 deg/s, 3 rad/s2 (MuJoCo check).",
    ]
    return report


def _ctx_mast():
    m = vslot("2040", 80.0).rotate((0, 0, 0), (0, 0, 1), 90).translate((MAST_AX, MAST_AY, Z0 - 80.0))   # 40 along X (spec MAST)
    return m


def _render_rest():
    sw = cq.Assembly(name="sweep")
    for n, prov, wp in parts(dict(pan_deg=0)):
        sw.add(wp, name=f"p0/{n}", color=_color(n, prov))
    for pan in (-PAN_SOFT, PAN_SOFT):
        for n, prov, wp in parts(dict(pan_deg=pan)):
            if n in ("cam_bracket", "webcam_C270_PLACEHOLDER"):
                sw.add(wp, name=f"p{pan}/{n}", color=cq.Color(0.6, 0.75, 0.9, 0.5))
    sw.add(_ctx_mast(), name="ctx_mast_top", color=cq.Color(0.85, 0.85, 0.87))
    render(sw, os.path.join(OUT, f"{NAME}_pan_sweep"), views=("top", "iso"))
    ex = cq.Assembly(name="exploded")
    dz = {"head_cradle": 0, "pan_servo_STS3215": 70, "cam_bracket": 150, "webcam_C270_PLACEHOLDER": 150, "head_xh4_connector": -25,
          "yaw_striker_M5x35": 190, "striker_sleeve_tpu": 120, "stop_sleeve_tpu_p": 25, "stop_sleeve_tpu_n": 25,
          "yaw_stop_bolt_M5x35_p": 45, "yaw_stop_bolt_M5x35_n": 45}
    for n, prov, wp in parts(spec.DEFAULT_POSE):
        off = dz.get(n, 40 if n.startswith("m5x20") else 0)
        w2 = wp
        if n == "webcam_C270_PLACEHOLDER":
            w2 = wp.translate(tuple(float(v) for v in U_VEC * 70))
        ex.add(w2.translate((0, 0, off)), name=n, color=_color(n, prov))
    render(ex, os.path.join(OUT, f"{NAME}_exploded"), views=("iso",))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    # renders: DEFAULT / STOW / HIGH_REACH at the DECIDED pan 0 (spec HIGH_REACH pan 90 is a pending change request); opt-in (--render)
    DO_RENDER = "--render" in sys.argv
    for lbl, p in (("default", spec.DEFAULT_POSE), ("stow", spec.POSE_STOW), ("high_reach", dict(spec.POSE_HIGH_REACH, pan_deg=0.0))):
        if not DO_RENDER:
            break
        a = build(p)
        a.add(_ctx_mast(), name="ctx_mast_top", color=cq.Color(0.85, 0.85, 0.87, 0.6))
        pre = os.path.join(OUT, NAME if lbl == "default" else f"{NAME}_{lbl}")
        render(a, pre, views=("iso", "front", "right", "top") + (("rear_iso",) if lbl == "default" else ()))
    if DO_RENDER:
        _render_rest()
    rep = run()
    export_subsystem(NAME, build(spec.DEFAULT_POSE), PRINTED, rep)
    with open(os.path.join(OUT, f"{NAME}_joints.json"), "w") as f:
        json.dump(joints_json(), f, indent=1)
    keys = ("total_mass_kg", "cg_global_mm", "mast_top_load", "envelope_check", "interference_results", "printability_results",
            "print_list", "self_occlusion", "servo_fit", "stop_check", "cable_check", "phone_check")
    print(json.dumps({k: rep[k] for k in keys}, indent=1))
    vs = rep["view_study"]
    print(json.dumps([dict(lp=l["load_path"][:60], sf=l["safety_factor"]) for l in rep["robustness"]["load_paths"]], indent=0))
    print("min static SF", rep["robustness"]["min_static_sf"], "min dynamic SF", rep["robustness"]["min_dynamic_sf"], "| stop", rep["stop_check"]["verdict"], "| cable", rep["cable_check"]["cables"][0]["verdict"],
          "| servo fit", rep["servo_fit"]["verdict"], "| occlusion", rep["self_occlusion"]["verdict"], "| phone clashes", rep["phone_check"]["clashes_with_pan_stage"])
    sys.exit(0)



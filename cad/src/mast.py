"""AutoCart - MAST subsystem, rev3 (lead-screw lift per out/decision_lift.md rev B/C + decision_arm.md, 2026-11-21).

2026-11-23 LIFT SCREW: the screw type / lead / self-locking now come from spec.LIFT_SCREW / spec.LIFT_DRIVE
(spec.LIFT_SCREW_CHOICE: TR8x8 default = lead 8, 4-start, NOT self-locking; TR8x2 fallback = lead 2, single start,
self-locking).

2026-12-05 ELEC REV C9 (user decision: no hardware e-stop; TEXT ONLY, geometry and renders NOT regenerated): estop_mast,
estop_harness and estop_bracket are NOT FITTED (marked in the BOM text, the print list and the assembly step; their
geometry / masses / clearance checks still appear in the model until the next CAD regeneration). Stop = software STOP
or unplug J1 on the tray.

2026-11-23 ELEC REV C8 (user decision, demo: "just the thing working"; TEXT ONLY, geometry unchanged):
  * NO lift brake: the TR8x8 is held by its powered driver, whose VM is on the always-on bus (an e-stop no longer cuts it;
    the lift stays homed). On a power loss it back-drives; a TVS on the driver VM slows the drop to ~0.2 m/s (catch it).
  * The NUT-SEPARATION SWITCH (V-15 lever, nut_flag + flag_hw, its lead and the 3-point tie) is DELETED from the build:
    pinch force is accepted for the demo; the firmware relies on homing + soft limits + stall/timeout. The carriage pocket
    and the dia 4.5 Y-hole stay in the CAD as harmless empty features; nut_flag / nut_switch / nut_switch_lead are still
    modelled below (interference + mass history) but are NOT printed, bought or fitted. With the switch gone the
    lowering-onto-something load is the "switch failed" case already checked below (5 mm lost motion, then stall-limited). Geometry is identical for both (same Tr8
thread, same T8 brass flange nut). The "Tr8x2" text below in the rev3 history is kept as history.

What changed vs rev2b (the worm / omega-belt lift is gone):
  * LIFT DRIVE = Tr8 lead screw (rev3: Tr8x2; now LIFT_SCREW_NAME, see above) stainless screw, axis (x, y) = SCREW_XY, HANGING from a 608 in a
    printed top block on a 3 mm steel cross-pin + M8 washer (screw always in tension, never buckles).  The lift NEMA 17
    (MT-1704HS168A) is FIXED on the printed lift_foot at the mast base and only turns the screw through a 5->8 flexible
    coupler with a 2 mm axial gap (coupler and motor bearings carry torque only).
  * NUT = brass Tr8 flange nut, GRAVITY-SEATED under a printed wing of the carriage and captured by 2x M3x30 pins with
    lost motion (rev3b: 5 mm) (no runaway nut, max 25 N pinch for the first 5 mm when lowering onto something).
  * TOP HARD STOP = 5 mm EVA pad under the top block, coaxial with the screw: a crash closes the loop
    nut -> wing -> pad -> block floor -> 608 -> pin -> screw inside the printed block (all compression, no T-nut load).
    Top stop moved to z_arm 985 / software 975 (decision_arm: arm wheel tops at z_arm+120 must clear the head at z 1110).
  * CARRIAGE = ONE printed PETG part (the team gantry plate is dropped: in rev2b the wheels already sat on printed lugs, the
    plate carried no load and its -Y edge would have hit the fixed lift motor at the bottom stop).  4 team mini V-wheels at
    z_arm +-80 (160 mm pair spacing, decision_arm change request), concentric pair clamped metal-to-metal through a 6 mm
    aluminium spacer sleeve, eccentric pair on the +Y side.  Arm face x = -125, 4x M3 40x60 into captive nuts (unchanged).
  * Deleted: worm, worm wheel, drive housing + cap, omega belt, idlers, 625, 5 mm shaft, belt anchors/clamps, top stop block,
    lower_anchor + switch_bracket (merged into lift_foot), gantry plate + its 4 M5.
  * E-stop: the single mushroom stays on the mast (-X/-Y corner, faces -Y), raised 8 mm to z 1078 so its contact block keeps
    clearance to the new top block (rev3b: z 1082, 14 mm); 2-wire NC harness modelled down the +Y cable spine to the foot.

rev3b (guide review 2026-11-21, see report "guidance_resolution"):
  * screw hangs on a SET-SCREW COLLAR (the spare 5->8 coupler of the 2-pack, 8 mm end down, set screws in the thread
    groove + Loctite 243) instead of a cross-drilled dia 3 pin: no machining of the 304 screw; hang length set by sliding
    the collar.  lift_top_cap enlarged to bore 20.5 x 32 (top z 1086).
  * eccentric wheel pair clamped METAL-TO-METAL like the concentric pair (boss -> 3 mm Al spacer floating in a dia 12.5
    bore -> washer -> nyloc, 2.5 N*m; rev3d: 1.5 N*m); no PETG in any wheel clamp, no re-torque schedule.
  * carriage: through lightening windows deleted (back-face pocket only); 4 extra captive M3 at dz +-60 so the arm can use
    40x60 (unchanged) or 40x120.
  * nut lost motion 10 -> 5 mm (nyloc moved up, M3x25 pins); 1 mm EVA washer under the flange.
  * MAST FOOT: printed fore/aft plates replaced by 2x 25x25x3 aluminium angle; full 190 mm 2020 brace outboard of the
    mast -X face (plane x -189) from its own brace_foot on the side-rail -X face to its own brace_top block on the mast
    -Y face (x=-175 slot, z ~300); lift_foot shrunk to motor shelf + switch tower + bridge with 2x M5 into the mast only
    (no brace load through the motor mount, no tree supports).
  * e-stop raised to z 1082 (thin wide top bar): 14 mm vertical to the top block (elec C8).
  * plan B carriage (wheels in the +-X narrow-face slots) drawn as plan_b_parts() + render, gated by bench test T8.

rev3c (close-out 2026-11-22: "be certain it works", plan/actuators.md R-L1..R-L5, sim/reports/elevator.md):
  * TOP STOP re-placed: a dia 30 printed STOP BOSS under the top-block floor carries the 5 mm EVA pad down to z 1016.6, so the
    wing touches it at z_arm 966.6 and even a fully crushed pad stops the carriage at z_arm <= 971.6 (R-L4).  Soft max 960.
    Block, 608, collar and cap stay where they were (the true arm-to-cap distance is 6.55 mm LATERAL at every z_arm).
  * LOWERING STALL REMOVED BY CONSTRUCTION: the screw is now axially LOCKED at the top in both directions - a 2nd 608 under
    the floor + M8 washer + a bought 8 mm set-screw collar (pushed up by hand, tightened) take the upward screw thrust into the
    floor.  The coupler and the motor shaft never see axial load in any stall, either direction; no thrust plate, no feeler gap.
  * NUT-SEPARATION SWITCH (R-L3): printed nut_flag on the nut's 2 free flange holes; its chamfered tongue pushes a V-15 roller
    lever SIDEWAYS when the nut drops >= ~1-3 mm (carriage resting on something).  COM+NC = closed while seated (a broken wire /
    unplugged J5 reads "separated").  Sideways cam: no lever over-travel at the full 5 mm.  Fixed pocket in the carriage.
  * CARRIAGE UMBILICAL = two NESTED rolling loops on the +Y side (sig: J5 ribbon + wrist USB, R 16; pwr: J14 + J12 on a
    tape-measure blade, R 30): constant length by construction over 290..971.6, >= 10 mm ribbon/USB-to-motor-lead spacing.
  * home switch on FIXED holes (no slots); top stop / soft limits / joints JSON / URDF limits updated; lift mechanism
    simulation (lift_sim) added; robustness re-stated for the 0.6 A stall bracket 135-317 N with the loops rated >= 950 N.

rev3d (review of rev3c, 2026-11-22 - "be certain it works"; report "review_resolution"):
  * BOTTOM STOP made a true bounded stop like the top: 1 mm EVA (same sheet as the nut washer) on a taller printed stop block
    that SITS ON foot_cheek_px (compression to the base, the 2 T-nuts only locate).  Contact z_arm 290, crushed-to-zero bound
    289; checked by interference at 289 (with the nut dropped 5 mm, i.e. switch failed) - nothing touches.
  * coupler relief in the carriage opened to dia 27 (>= 4 mm round the D19 coupler; a D25 coupler still clears).
  * set screws (coupler screw side, both collars) on FILED FLATS (positions given from the screw ends); top block on slide-in
    T-nuts (mast top open until the head goes on).
  * one assembly order without hand-turning the screw; bench list cut to T1/T2/T3/T4(mid-stroke)/T8; T8 at 8.5 N*m, 10 min.
  * arm load = one value everywhere: arm 1.48 + elbow 0.15 + payload 0.5 = 2.13 kg, 8.4 N*m expected, 8.5 N*m design (= T8).

rev3e (2026-11-22, ARM MODULE DECISION: swappable end effector, DEFAULT SO-ARM100 on the stage, FALLBACK elbow REV5.1; mast C1 / CAD-2):
  * C1: the carriage grows UPWARD only - wheel pairs at dz -80 / +120 (200 mm apart, was +-80 / 160), body z_arm -88..+128
    (was +-88).  Same 4 wheels, same eccentrics, same arm face / 4x M5 40x120, same bottom (stops, Z_ARM_MIN) and top stops.
    At the crushed top bound 971.6 the upper wheel centre is z 1091.6 (wheel top 1099.2, body top 1099.6 < 1105 head interface).
  * Carriage moment / wheel loads re-checked for BOTH modules (ARM_MODULES; report lift.wheel_loads): T8 = 11 N*m (1.6 kg at 700 mm).
  * Wheel stations made a real axial (X) load path: the V-flank load of the arm moment went into the body only through the
    pressed concentric sleeve / a 0.5 mm hex gap (eccentric: no path toward +X at all).  Now every station is a COMPRESSION
    LIMITER: M5 x 15 fender washer on BOTH sides of a 5.9 mm (concentric) / 5.4 mm (eccentric) PETG flange, the metal stack
    (sleeve 6.0 / boss 2.5 + spacer 3.0) 0.1 mm longer than the PETG -> PETG never carries bolt preload, takes the +-X wheel
    load in bearing after <= 0.1 mm.  Concentric back side: the kit's 1 mm precision shim is replaced by an M5 x 15 x 1 fender.
  * Integration v4 CR 1 / crosscheck FAIL 2 (pwr loop 0.5 mm from the arm stage bracket) fixed ON THE MAST SIDE, valid for both
    modules (same stage bracket): loop centre x -156.5 -> -162 and the pwr band re-sized for the SO-100 J12 (4x 18 AWG twisted
    pairs + J14 4x 22 AWG, 16 x 4.5 mm on the 13 mm blade, R 30 -> 31.5 so ribbon/USB-to-motor-lead stays >= 10 (10.5 mm)): pwr moving
    run outer face x -128.25 = 3.25 mm from the x -125 interface plane at every z_arm; tab lower edges R 2 (no sharp edge for the
    bands), tab -X end -145 -> -152 to carry the moved sig strap; ribbon bracket shelf -X end -192 -> -199.
  * nut-switch lead no longer goes over the (taller) carriage top: crosses the body in a dia 4.5 Y-hole at dz 80.

rev3f (review of rev3e, 2026-11-22; report "review_resolution"; ONE carriage / umbilical for BOTH modules, END_EFFECTOR switch):
  * T8 = ONE number: 12 N*m (1.75 kg at 700 mm on the 40x120 dummy bar), droop <= 4 mm, no growth in 10 min, +-3 N sideways
    <= 3 mm.  It is a PROOF load (~32 N per wheel, above the 30 N creep guideline by intent).  Run at TWO loads on day -7:
    8.5 N*m (elbow) then 12 N*m (SO-100) -> day-0 module go/no-go (report lift.T8_gate).  Plan B is NOT a fallback any more.
    ARM_MODULES['so100'] refreshed from so100/B_final/loads.md rev 3 (0.25 kg front-row cap, x1.2 arm mass: 10.7-11.4 N*m;
    0.35 kg: 12.1).  Lifted masses are computed (carriage + module + item).
  * LIFT UMBILICAL sized ONCE for both modules (elec wiring_table REV C4.1 routes J14 4x22 + J12 2x16 + J16 4x18 AWG through the
    pwr loop permanently): TWO LAYERS on the same 13 mm blade (layer 1 J14 + J12 = 12.8 mm, layer 2 J16 = 9.6 mm), band 14 x 6.0,
    pwr R 31.5 -> 32, loop centre x -162 -> -163.5: pwr outer face x -128.5 (3.5 mm to the x -125 arm plane), ribbon/USB to
    the motor leads 10.25 mm.  A module swap never touches the rolling loops.  Sig loop: J5 ribbon + ONE USB-A extension (female
    at the stage-bracket panel J17: SO-100 isolator lead or the elbow wrist cam), any 3.5-4.5 mm cable.
  * sig static U-turn over a printed R 10.75 SADDLE on ribbon_bracket (teardrop drum on a side post): USB centreline R >= 15
    (was R ~8.5 -> "<= 3 mm USB" workaround deleted); ribbon_bracket now prints as installed (shelf underside on the bed).
  * fender c'bores: body top +128 -> +130 (2.2 mm wall over the dia 15.6 c'bores at dz +120; 1101.6 at the 971.6 bound
    < 1105); at the bottom (body -88 sets the stop) the c'bores at dz -80 open as U-slots through the bottom face (no 0.2 skin).
  * arm M5 nut pockets 8.1 -> 7.9 AF (light press; pulled home with a bolt + a drop of CA): the mast does NOT trap them.
  * crushed top bound 971.6 added to the mast's own interference poses; docstrings / steps / interlocks reconciled.

2026-11-23 (mech build review, SO-100 only): carriage arm M5 nuts in SIDE-ENTRY slots (cannot push out of the back; no CA);
  T8 = one load on the bare mast; umbilical pwr band one layer (J16 not built); wheel-offset coupon = jigs.py slice of this carriage.

Global frame of spec.py (X right/arm side, Y forward, Z up, mm).  dz below = z - z_arm.
"""
import math, os, sys, json
sys.path.insert(0, os.path.dirname(__file__))
import cadquery as cq
import spec
from common import (vendor, bbox, vslot, placed, render, interferences, check_printable, export_subsystem, OUT, STL_DIR,
                    C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK)

NAME = "mast"

# ------------------------------------------------------------------ key layout numbers
MX0, MX1 = spec.MAST["x"]; MY0, MY1 = spec.MAST["y"]; MZ0, MZ1 = spec.MAST["z"]
AX_X, AX_Y = spec.MAST_AXIS_XY
FACE_X = spec.CARRIAGE_FACE_X                        # -125 arm face
Z_STOP_LO = 290.0                                    # carriage on the bottom EVA (contact)
Z_STOP_LO_CRUSHED = 289.0                            # rev3d: 1 mm EVA crushed to ZERO -> hard bound (printed block on foot_cheek_px)
Z_STOP_HI = 966.6                                    # rev3c: wing touches the top EVA pad (uncompressed)
Z_STOP_HI_CRUSHED = 971.6                            # rev3c: pad crushed to ZERO thickness -> hard bound (R-L4 / videos #11: <= 971.6)
Z_SOFT = (spec.Z_ARM_MIN, 960.0)                     # rev3c: soft max 960 (R-L4), 6.6 mm before pad contact
Z_HOME_TRIP = 297.0                                  # home switch trips 3 mm below the lowest working position

# lead screw
SX, SY = -148.0, -159.0                              # screw axis (decision: (-148,-157); moved 2 mm -Y for motor/carriage gap)
# lead / starts / self-locking / power-off hold from spec (TR8x8 default, TR8x2 fallback). getattr fallbacks = the old
# TR8x2 numbers, used only if spec.py lacks a key (spec.LIFT_SCREW["lead"], ["starts"]; spec.LIFT_DRIVE["self_locking"],
# ["power_off_hold"], ["speed_mm_s"]; spec.LIFT_SCREW_CHOICE).
_LSCR = getattr(spec, "LIFT_SCREW", {}) or {}
_LDRV = getattr(spec, "LIFT_DRIVE", {}) or {}
LEAD = float(_LSCR.get("lead", _LDRV.get("lead_mm", 2.0)))
LIFT_STARTS = int(_LSCR.get("starts", 1))
LIFT_SELF_LOCKING = bool(_LDRV.get("self_locking", LEAD <= 2.0))
LIFT_SCREW_NAME = str(getattr(spec, "LIFT_SCREW_CHOICE", "TR8x%g" % LEAD))
LIFT_HOLD = _LDRV.get("power_off_hold", "screw self-lock" if LIFT_SELF_LOCKING else
                      "powered driver on the always-on bus (elec rev C8, no brake); power loss: TVS-braked drop ~0.2 m/s")
LIFT_CURRENT = _LSCR.get("current", "0.6 A RMS")
SCREW_DESC = "%s (LEAD %g mm, %s start%s, %sself-locking)" % (LIFT_SCREW_NAME, LEAD, "single" if LIFT_STARTS == 1 else str(LIFT_STARTS),
                                                            "" if LIFT_STARTS == 1 else "s", "" if LIFT_SELF_LOCKING else "NOT ")
D_SCREW = 8.0; D2_SCREW = 7.0
TOP_SHIFT = 25.0                                     # rev3b top stack kept as is (block, 608, collar, cap unchanged)
Z_FLOOR = (1040.0, 1047.0)                           # block floor (rev3c: dia 13 hole, neither inner ring touches it)
PAD_T = 5.0
Z_PAD = (Z_STOP_HI + 50.0, Z_STOP_HI + 50.0 + PAD_T) # rev3c: 1016.6..1021.6 EVA pad under the stop boss (wing top = z_arm + 50)
Z_BOSS = (Z_PAD[1], Z_FLOOR[0])                      # rev3c: printed dia 30 stop boss 1021.6..1040 (part of lift_top_block)
Z_608 = (Z_FLOOR[1], Z_FLOOR[1] + 7.0)               # 1047..1054
Z_WASHER = (Z_608[1], Z_608[1] + 1.6)                # 1054..1055.6 M8 DIN 433 washer
D_COLLAR, L_COLLAR, COLLAR_BORE8 = 19.0, 25.0, 12.5  # spare 5->8 coupler used as the hanging collar (8 mm end DOWN)
Z_COLLAR = (Z_WASHER[1], Z_WASHER[1] + L_COLLAR)     # 1055.6..1080.6 (sits on the washer on the 608 inner race)
Z_SCREW = (288.0, Z_COLLAR[0] + 12.0)                # 288 .. 1067.6 (12 mm into the collar's 8 mm half)
SCREW_L = Z_SCREW[1] - Z_SCREW[0]                    # ~780 mm, +-2 (the collar sets the hang length, not the cut)
Z_CAP = (Z_608[1], Z_608[1] + 32.0)                  # 1054..1086 (bore 20.5, ceiling 1082 = 1.4 mm over the collar)
# rev3c TOP AXIAL LOCK: 2nd 608 under the floor (pocket opens down into the boss) + M8 DIN 433 washer + bought 8 mm set-screw
# shaft collar D16 x 8 pushed up against it -> the screw cannot rise: upward thrust (lowering stall) goes into the floor.
Z_608B = (Z_FLOOR[0] - 7.0, Z_FLOOR[0])              # 1033..1040
Z_WASHER_B = (Z_608B[0] - 1.6, Z_608B[0])            # 1031.4..1033
D_COLLAR_B, L_COLLAR_B = 16.0, 8.0
Z_COLLAR_B = (Z_WASHER_B[0] - L_COLLAR_B, Z_WASHER_B[0])   # 1023.4..1031.4: 1.8 mm over the pad (pad hole 12 < 16: captive)
# foot: motor face up at z 262, coupler 274..299
Z_MFACE = 262.0; Z_SHELF = (262.0, 270.0); Z_COUP = (274.0, 299.0); D_COUP = 19.0
MOTOR_HOLE = 15.5; MOTOR_SQ = 42.3; MOTOR_LEN = 40.0  # MT-1704HS168A: 40 mm body (vendor STEP is the 34 mm Adafruit #324)

# carriage (printed, one part) - dz relative to z_arm
WH_X, WH_W, WH_D = -155.0, 8.8, 15.23                # mini V wheel mid-plane in the x=-155 slots
WH_FACE_OFF = 5.7                                    # wheel centre from the profile face (ESTIMATE, confirm on the mast)
WH_Y = (MY0 - WH_FACE_OFF, MY1 + WH_FACE_OFF)        # -125.7 (concentric), -94.3 (eccentric)
WH_DZS = (-80.0, 120.0)                              # rev3e C1: wheel pairs at dz -80 / +120 -> 200 mm (grown UPWARD only; was +-80)
WH_PAIR = WH_DZS[1] - WH_DZS[0]                      # 200 mm pair spacing
CB_X = (-143.6, FACE_X); CB_Y = (-135.0, -84.0)
CB_DZ = 88.0                                         # body BOTTOM below z_arm (unchanged: sets the bottom stop)
CB_DZ_HI = 130.0                                     # rev3f: body TOP above z_arm (rev3e 128 left a 0.2 mm skin over the dz +120 c'bore; was 88)
FEND = dict(d=15.0, t_back=1.0, t_front=1.2, cb=15.6)  # rev3e: M5 x 15 fender washers (back: 15 x 1.0 replaces the 1 mm shim; front: DIN 9021 15 x 1.2)
LIM_GAP = 0.1                                        # rev3e: metal stack 0.1 longer than the PETG flange (compression limiter)
SLV = (CB_X[0], CB_X[0] + 6.0)                       # 6 mm Al spacer used as a compression sleeve (concentric wheels)
CB_SEAT = SLV[1]                                     # -137.6: front fender seat (sleeve end; PETG floor 0.1 below at -137.7)
SP_X = (WH_X + WH_W / 2, CB_X[0])                    # -150.6..-143.6: 6 mm spacer + 1 mm shim (or eccentric spacer)
WB_HEAD = (WH_X - WH_W / 2 - 5.0, WH_X - WH_W / 2)   # M5 SHCS head on the wheel's -X side (-164.4..-159.4)
WING = dict(x=(-161.0, FACE_X), y=(-178.0, -134.0), dz=(38.0, 50.0))
COL = dict(x=(-134.5, FACE_X), y=(-178.0, -134.0), dz=(-10.0, 38.0))
CAMT = dict(x=(-166.0, -161.0), y=(-174.0, -166.0), dz=(6.0, 50.0), chamfer=3.0)
TAB = dict(x=(-153.5, FACE_X), y=(-86.0, -60.5), dz=(38.0, 50.0), r=2.0)   # rev3e: -X end -145 -> -152 (sig strap moved with LOOP_XC); R 2 lower edges
assert WING["dz"][1] == 50.0 and abs(Z_PAD[0] - (Z_STOP_HI + WING["dz"][1])) < 1e-9
# CLOSE-OUT 2026-11-22 (CR-M2, integration + robustness + videos G4): the arm interface is FROZEN at 4x M5 on 40 (Y) x 120 (Z),
# y = ARM_Y +- 20, z = z_arm +- 60 (spec.CARRIAGE_BOLT_PATTERN_YZ).  The 40x60 M3 row is deleted.  M5 nuts are captive in
# 8 mm AF pockets entered from the back face (flats facing +-Y, nut bears on the 6 mm front web = compression).
ARM_M5 = [(spec.ARM_Y + dy, dz) for dy in (-20.0, 20.0) for dz in (-60.0, 60.0)]
M5_NUT_AF = 7.9                                      # rev3f: light press (was 8.1 free fit - the mast does NOT trap them, see assembly)
# 2026-11-23: side-entry slots (see carriage_adapter): nut 4.0-4.7 thick sits x -135.4..-131 (seat 6 mm behind the arm face)
M5_SLOT_W = 8.1                                      # slot width in Z (nut flats facing +-Z; slides in along Y, cannot spin)
M5_SLOT_X = (FACE_X - 6.0 - 4.9, FACE_X - 6.0)       # -135.9 .. -131.0 (fits ISO 4032 4.7 and DIN 934 4.0)
PINS = [(SX - 8.0, SY), (SX + 8.0, SY)]              # capture pins on the nut's 16 PCD
NUT = dict(flange=(34.5, 38.0), body=(38.0, 49.5), d_fl=22.0, d_body=10.2)
EVA_RING = (37.0, 38.0)                              # 1 mm EVA washer (22 OD, 12 ID, 2 pin holes) between flange and wing
NUT["flange"] = (33.5, 37.0); NUT["body"] = (37.0, 48.5)
PIN_HEAD = (46.0, 49.0); PIN_WASH = (45.5, 46.0); PIN_NYL = (23.0, 27.5); PIN_TAIL = 21.0   # M3x25; washer 27..27.5 on the nyloc
PIN_CUSH = (27.5, 28.5)                              # rev3c: 1 mm EVA cushion (dia 7, punched) on each pin above its washer
LOST = NUT["flange"][0] - PIN_CUSH[1]                  # 5.0 mm lost motion (was 10)
ECC = dict(pad=-144.1, d_pad=12.4, seat=(-143.6, -141.1), bore=(-141.1, -138.2), sp=(-141.1, -138.1), d_bore=12.5)   # eccentric metal stack (x); rev3e: PETG floor 0.1 below the spacer end

# rev3c NUT-SEPARATION SWITCH (R-L3).  nut_flag = printed plate under the flange on the 2 FREE flange holes (+-Y; the pins use +-X),
# 2x M3x10 (heads on the flange in wing recesses, nylocs under the plate), arm to a tongue at x -138.5..-135.5.  The V-15 roller
# lever sits in a fixed pocket of the carriage BELOW the tongue: seated = roller free (COM+NC closed); nut dropped >= d_full = roller
# on the tongue's flat face (pressed sideways, open).  Sideways cam: the full 5 mm drop needs no lever over-travel.
FLAG_HOLES = [(SX, SY - 8.0), (SX, SY + 8.0)]
FLAG = dict(plate_x=(-152.0, -144.0), plate_y=(-171.0, -143.5), arm_x=(-144.5, -135.5), arm_y=(-144.0, -137.0), t=3.5,
            tongue_x=(-138.5, -135.5), tongue_y=(-143.0, -138.0), chamfer=2.0)
NSW = dict(body_x=(-162.4, -146.5), body_y=(-145.15, -134.85), body_dz=(-12.0, 15.8), roller_d=4.8, roller_w=3.0, roller_y=-140.5,
           roller_dz=14.0, press=1.5, holes_x=-157.3, wall=2.5)
NSW["roller_x_free"] = FLAG["tongue_x"][0] - NSW["roller_d"] / 2 + NSW["press"]        # -139.4
NSW["holes_dz"] = ((NSW["body_dz"][0] + NSW["body_dz"][1]) / 2 - 11.1, (NSW["body_dz"][0] + NSW["body_dz"][1]) / 2 + 11.1)


def _roller_clear(xr, zr, B):
    """min distance from the roller centre to the tongue outline (tongue bottom at dz B, 45 deg chamfer c on its -X bottom edge)."""
    xf, c, xe = FLAG["tongue_x"][0], FLAG["chamfer"], FLAG["tongue_x"][1]
    def dseg(p, a, b):
        ax, az = a; bx, bz = b; px, pz = p
        vx, vz = bx - ax, bz - az; L2 = vx * vx + vz * vz
        t = max(0.0, min(1.0, ((px - ax) * vx + (pz - az) * vz) / L2)) if L2 > 0 else 0.0
        return math.hypot(px - ax - t * vx, pz - az - t * vz)
    segs = [((xf, B + c), (xf, B + 60.0)), ((xf, B + c), (xf + c, B)), ((xf + c, B), (xe, B))]
    inside = (xr >= xf and zr >= B + c) or (xr >= xf + c and zr >= B) or (xr >= xf and zr >= B and (xr - xf) + (zr - B) >= c)
    d = min(dseg((xr, zr), a, b) for a, b in segs)
    return -d if inside else d


def roller_x(drop, B=None):
    """roller centre x for a nut drop (mm): free position unless the tongue pushes it toward -X (bisection on contact)."""
    B = FLAG_B if B is None else B
    r = NSW["roller_d"] / 2; zr = NSW["roller_dz"]; x0 = NSW["roller_x_free"]
    Bd = B - drop
    if _roller_clear(x0, zr, Bd) >= r:
        return x0
    lo, hi = x0 - 6.0, x0
    for _ in range(50):
        m = (lo + hi) / 2
        if _roller_clear(m, zr, Bd) >= r:
            lo = m
        else:
            hi = m
    return lo


# tongue bottom set so the SEATED roller clears the chamfer by 0.8 mm (bounce < 0.8 mm never touches it)
FLAG_B = NSW["roller_dz"]
while _roller_clear(NSW["roller_x_free"], NSW["roller_dz"], FLAG_B) < NSW["roller_d"] / 2 + 0.8:
    FLAG_B += 0.05
FLAG_B = round(FLAG_B, 2)


def switch_travel():
    """drop (mm) -> roller push (mm); first contact and full press (roller on the flat face)."""
    rows = [(round(d, 2), round(NSW["roller_x_free"] - roller_x(d), 3)) for d in [i * 0.25 for i in range(0, 21)]]
    first = next((d for d, p in rows if p > 1e-3), None)
    full = next((d for d, p in rows if p >= NSW["press"] - 0.02), None)
    return dict(table_drop_mm_vs_push_mm=rows, first_contact_drop_mm=first, full_press_drop_mm=full, press_mm=NSW["press"],
                tongue_bottom_dz=FLAG_B, roller_dz=NSW["roller_dz"])

# switch (Pololu #1404) on lift_foot, actuated sideways by the wing cam
SW = dict(x=(-181.2, -171.0), y=(-173.2, -166.8), z=(302.0, 322.0), roller_d=4.8, roller_y=-170.0)
SW["roller_z"] = Z_HOME_TRIP + CAMT["dz"][0] + CAMT["chamfer"] - 1.0       # 305
ROLLER_FREE_X = CAMT["x"][0] + 1.5 - SW["roller_d"] / 2                    # roller pressed 1.5 mm by the cam face

# brace: FULL 190 mm 2020 offcut in the plane x = -189 (outboard of the mast -X face, clear of the lift motor/foot),
# from brace_foot (side-rail -X face) to brace_top (own block, mast -Y face x=-175 slot) - end-face centres:
BR_X = -189.0
BR_BOT = (BR_X, -175.0, 92.0)
BR_TOP = (BR_X, -134.0, 92.0 + math.sqrt(190.0 ** 2 - 41.0 ** 2))      # z 277.5
BR_LEN = math.dist(BR_BOT, BR_TOP)
BR_U = tuple((BR_TOP[i] - BR_BOT[i]) / BR_LEN for i in range(3))

# rev3c CARRIAGE UMBILICAL = two NESTED rolling U-loops on the +Y side, common centre x LOOP_XC, both bends at the same height
# zb (half speed).  sig loop: J5 16-way ribbon (20.3 x 1.0, loop-inner face) + wrist-cam USB (dia <= 4.5) taped on its outer face,
# band R 16 (USB at R 16.5 >= 15, elec).  pwr loop: J14 arm motor 4x 22 AWG + J12 gripper 2x 20 AWG silicone, flat on a 13 mm
# tape-measure blade, R 30.  Ribbon/USB face to the J14 face = 10.25 mm (elec C7 >= 10).  Fixed ends clamped on ribbon_bracket
# (z RIB_ZF), moving ends on the carriage tab (z_arm + 38).  Each cable's length is constant by construction (rolling loop).
# rev3e: LOOP_XC -156.5 -> -162 and pwr R 30 -> 31.5 / band 16 x 4.5 (SO-100 J12 = 2 twisted pairs of 18 AWG + J14 4x 22 AWG):
# pwr moving run outer face x LOOP_XC + R + t/2 = -128.25 -> 3.25 mm to the arm stage bracket (x >= -125) for BOTH modules
# (integration v4 CR 1 was 0.5 mm); ribbon/USB to J14 = (R_pwr - t/2) - (R_sig + t/2) = 10.5 mm (elec C7 >= 10).
# rev3f: ONE umbilical for BOTH modules (elec wiring_table REV C4.1: J14, J12 AND J16 ride the pwr loop permanently, the unused
# module tail wears its dummy plug).  pwr = TWO layers on the 13 mm blade: layer 1 J14 4x 22 AWG (6.8) + J12 2x 16 AWG (6.0) =
# 12.8 mm, layer 2 J16 4x 18 AWG (doubled pair, 9.6 mm); t = 0.15 blade + 3.0 + 2.4 + lacing = 6.0.  LOOP_XC -163.5, pwr R 32:
# outer face x LOOP_XC + R + t/2 = -128.5 (3.5 mm to the arm plane), ribbon/USB to the motor-lead face (R - t/2) - (R_sig + t_sig/2)
# = 10.25 mm (elec C7 >= 10).  Each layer is its own constant-length rolling loop (length = RIB_LP + pi * r for every z_arm).
LOOP_XC = -163.5
LOOPS = dict(sig=dict(R=16.0, t=5.5, y=(-83.0, -62.7), cables={"J5 ribbon 16-way": 13.75, "USB-A extension (J17)": 16.5}, g_per_m=55.0,
                      note="J5 16-way ribbon (loop-inner face) + ONE USB 2.0 A-male/A-female extension (3.5-4.5 mm OD, taped on the ribbon's "
                           "outer face), female end at the stage-bracket panel J17: SO-100 isolator lead or the elbow wrist cam - nothing re-laced on a swap"),
             pwr=dict(R=32.0, t=6.0, y=(-79.75, -65.75), cables={"J14 arm motor 4x22AWG (layer 1)": 30.65, "J12 ARM-12V 2x16AWG (layer 1)": 30.65,
                                                                "J16 ARM-5V 4x18AWG (layer 2)": 33.35}, g_per_m=150.0,
                      note="13 mm tape-measure blade on the loop-inner face; layer 1 J14 4x 22 AWG + J12 2x 16 AWG flat side by side (12.8 mm), "
                           "layer 2 J16 4x 18 AWG flat (9.6 mm) on top; laced to the blade every 60 mm (both layers in one lacing)"))
PWR_OUTER_X = LOOP_XC + LOOPS["pwr"]["R"] + LOOPS["pwr"]["t"] / 2      # -128.5
RIB_ZF = 690.0; RIB_LP = 420.0                       # fixed clamp underside z; straight length (fixed + moving run) of each loop
RIB_XF, RIB_XM = LOOP_XC - LOOPS["sig"]["R"], LOOP_XC + LOOPS["sig"]["R"]     # -179.5 / -147.5 (sig runs)
RIB_R = LOOPS["sig"]["R"]
SPINE_Z = (300.0, 480.0, 860.0)
ESTOP = dict(x=-195.0, z=1082.0)                     # body z 1068..1096: 14 mm over the top block (1054)
HARNESS = [(-195.0, -150.0, 1074.0), (-195.0, -96.0, 1074.0), (-181.0, -91.0, 1064.0), (-181.0, -91.0, 128.0)]
# static arm runs (rev3c): sig (folded J5 ribbon + USB extension) in the +X half of the spine channel; J14/J12/J16 on the clip
# hooks off the mast -X face (>= 12 mm from the channel).  Both U-turn over the ribbon_bracket into the loops.
ARM_STATIC_SIG = dict(x=(-177.5, -172.0), y=(-95.0, -85.0), z=(140.0, RIB_ZF + 14.0))
ARM_STATIC_PWR = [(-190.0, -108.0, 160.0), (-190.0, -108.0, RIB_ZF + 10.0), (LOOP_XC - LOOPS["pwr"]["R"], -96.0, RIB_ZF + 24.0),   # rev3f: turn 6 mm lower and out to the fixed-run x first (>= 10 mm to the saddle bundle)
                  (LOOP_XC - LOOPS["pwr"]["R"], -73.0, RIB_ZF + 24.0), (LOOP_XC - LOOPS["pwr"]["R"], -73.0, RIB_ZF + 12.0)]
# rev3f SIG U-TURN SADDLE ("lightbulb" in the vertical plane through the channel exit A and the band entry B): the bundle (folded
# ribbon ~2 mm inner + USB 4.5 outer = 6.5 thick) goes up the channel, over a printed drum R SAD_R and down into the band slot.
# Top arc: bundle centreline R 14 (USB centreline 15, ribbon ~11.75); the two reverse (concave) bends: bundle centreline 16
# (USB on their inner side: 15).  Was R ~8.5 (needed a <= 3 mm USB).
SIG_A = ((ARM_STATIC_SIG["x"][0] + ARM_STATIC_SIG["x"][1]) / 2, -90.0)
SIG_B = (RIB_XF - 0.5, -73.0)
SIG_BUNDLE_T = 6.5
SAD = dict(Rc=14.0, Rf=16.0, z_f=RIB_ZF + 26.0, half_len=6.5, post_u=(-1.0, 6.0), post_n=(-10.5, -6.5), lip=1.5, lip_dR=4.0)
SAD_R = SAD["Rc"] - SIG_BUNDLE_T / 2                                   # 10.75 drum radius
SAD_MID = ((SIG_A[0] + SIG_B[0]) / 2, (SIG_A[1] + SIG_B[1]) / 2)
SAD_D = math.dist(SIG_A, SIG_B)
SAD_E = ((SIG_B[0] - SIG_A[0]) / SAD_D, (SIG_B[1] - SIG_A[1]) / SAD_D)      # in-plane direction A -> B (u)
SAD_THETA = math.degrees(math.atan2(SAD_E[1], SAD_E[0]))
SAD_N = (-SAD_E[1], SAD_E[0])                                          # plane normal (local +y after the rotation)
_hd = SAD_D / 2
SAD["dz"] = math.sqrt((SAD["Rc"] + SAD["Rf"]) ** 2 - (_hd + SAD["Rf"]) ** 2)
SAD["z_c"] = SAD["z_f"] + SAD["dz"]
USB_STATIC_R = dict(top_arc=SAD["Rc"] + 1.0, reverse_bends=SAD["Rf"] - 1.0, ribbon_top=SAD_R + 1.0)


def _sad_xyz(u, z):
    return (SAD_MID[0] + u * SAD_E[0], SAD_MID[1] + u * SAD_E[1], z)


def sig_turn_points(n_arc=10):
    """Centreline of the sig bundle over the saddle (A up-run -> reverse bend -> top arc -> reverse bend -> B down-run)."""
    hd, Rc, Rf, zf, zc = _hd, SAD["Rc"], SAD["Rf"], SAD["z_f"], SAD["z_c"]
    phi = math.atan2(SAD["dz"], hd + Rf)                                # tangent angle on the reverse bends
    pts = [(-hd, ARM_STATIC_SIG["z"][1] - 4.0), (-hd, zf)]
    for i in range(1, n_arc + 1):                                      # left reverse bend, centre (-hd-Rf, zf), angle 0 -> phi
        a = phi * i / n_arc; pts.append((-hd - Rf + Rf * math.cos(a), zf + Rf * math.sin(a)))
    a0, a1 = math.pi + phi, -phi                                       # top arc, centre (0, zc), over the top
    for i in range(1, 2 * n_arc + 1):
        a = a0 + (a1 - a0) * i / (2 * n_arc); pts.append((Rc * math.cos(a), zc + Rc * math.sin(a)))
    for i in range(1, n_arc + 1):                                      # right reverse bend, centre (hd+Rf, zf), angle pi-phi -> pi
        a = math.pi - phi + phi * i / n_arc; pts.append((hd + Rf + Rf * math.cos(a), zf + Rf * math.sin(a)))
    pts.append((hd, RIB_ZF + 12.0))
    return [_sad_xyz(u, z) for u, z in pts]


ARM_STATIC_SIG_TURN = sig_turn_points()

# stops
FOAM_LO_T = 1.0                                      # rev3d: 1 mm EVA (was 20 mm: crushed bound 278 hit the motor screws / coupler)
assert abs(Z_STOP_LO - FOAM_LO_T - Z_STOP_LO_CRUSHED) < 1e-9
STOP_LO = dict(z=(150.0, Z_STOP_LO - CB_DZ - FOAM_LO_T), bolts=(160.0, 172.0))    # block 150..201 SITS ON foot_cheek_px (top 150), EVA 201..202

PETG = 1.27e-3                                       # g/mm3
INFILL = {"default": 0.55, "carriage_adapter": 0.5, "lift_foot": 0.5, "lift_top_block": 0.8, "lift_top_cap": 0.5, "nut_flag": 1.0,
          "foot_tie_mx": 1.0, "foot_cheek_px": 1.0, "stop_bottom": 0.6, "brace_top": 0.6, "brace_foot": 0.6}
LIFT_SPEED = float(getattr(spec, "LIFT_SPEED_MM_S", _LDRV.get("speed_mm_s", 12.0)))   # ONE ship speed (mm/s): TR8x8 48 / TR8x2 12 (360 rpm)
LIFT_RPM = LIFT_SPEED / LEAD * 60.0                  # 360 rpm for both screws; no faster on 12 V (sim/reports/lift_tr8x8.md)
_LAM = math.atan(LEAD / (math.pi * 7.0)); _PHI20 = math.atan(0.20 / math.cos(math.radians(15.0)))
ETA_DESIGN = math.tan(_LAM) / math.tan(_LAM + _PHI20)  # raise efficiency at mu 0.20 (design): TR8x2 0.30, TR8x8 0.59


# ------------------------------------------------------------------ geometry helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def cyl(p, d, h, direction):
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(d / 2, h, cq.Vector(*p), cq.Vector(*direction)))


def hole_x(x0, x1, y, z, d):
    return cyl((x0, y, z), d, x1 - x0, (1, 0, 0))


def hole_y(y0, y1, x, z, d):
    return cyl((x, y0, z), d, y1 - y0, (0, 1, 0))


def hole_z(z0, z1, x, y, d):
    return cyl((x, y, z0), d, z1 - z0, (0, 0, 1))


def hex_x(x0, x1, y, z, af):
    return cq.Workplane("YZ").workplane(offset=x0).center(y, z).polygon(6, af / math.cos(math.pi / 6)).extrude(x1 - x0)


def hex_z(z0, z1, x, y, af):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0)


def prism_y(pts_xz, y0, y1):
    w = cq.Workplane("XY").polyline([(x, z) for x, z in pts_xz]).close().extrude(y1 - y0)
    return w.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1, 0))


def prism_x(pts_yz, x0, x1):
    return cq.Workplane("YZ").workplane(offset=x0).polyline(pts_yz).close().extrude(x1 - x0)


def along(wp, origin, u):
    ax = (-u[1], u[0], 0.0)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, u[2]))))
    if abs(ang) > 1e-9:
        wp = wp.rotate((0, 0, 0), ax, ang)
    return wp.translate(origin)


def seg(p0, p1, d):
    v = [p1[i] - p0[i] for i in range(3)]; L = math.sqrt(sum(c * c for c in v))
    return cyl(p0, d, L, tuple(c / L for c in v))


def union_all(items):
    s = items[0]
    for i in items[1:]:
        s = s.union(i)
    return s


# ------------------------------------------------------------------ bought / owned parts
def mast_extrusion():
    return placed(vslot("2040", spec.MAST["length"]), rot=[((0, 0, 1), 90)], pos=(AX_X, AX_Y, MZ0))


def brace_extrusion():
    return along(vslot("2020", BR_LEN), BR_BOT, BR_U)


def mini_v_wheel_local():
    """OpenBuilds mini V wheel stand-in: OD 15.23 at the V tip, 8.8 wide, 5 mm bore, axis +X centred at origin."""
    pts = [(-4.4, 2.5), (-4.4, 4.6), (-0.4, 7.615), (0.4, 7.615), (4.4, 4.6), (4.4, 2.5)]
    return cq.Workplane("XY").polyline(pts).close().revolve(360, (0, 0, 0), (1, 0, 0))


def wheels(z):
    return union_all([mini_v_wheel_local().translate((WH_X, y, z + dz)) for y in WH_Y for dz in WH_DZS])


def wheel_hardware(z):
    """Per wheel: M5x30 SHCS (head on the wheel's -X side).  rev3e: every station is a COMPRESSION LIMITER with a bearing face
    on BOTH sides of the PETG (the arm moment loads the wheels AXIALLY, +-X, so the body needs a positive path each way):
    concentric (-Y) pair: 6 mm spacer + M5 x 15 x 1.0 fender (replaces the kit's 1 mm shim; bears on the back face), 6 mm Al
    spacer pressed into the 10.2 bore as the sleeve, M5 x 15 x 1.2 fender (front, bears on the sleeve end and, 0.1 mm later, on
    the PETG floor) + nyloc (4 N*m).  Eccentric (+Y) pair: the eccentric spacer's HEX FACE now bears on a 0.5 mm printed pad
    (dia 12.4) round the seat (was a 0.5 mm air gap), seat depth = boss length (3.0), boss END on the 3 mm Al spacer,
    M5 x 15 x 1.2 fender + nyloc (1.5 N*m).  Metal stack 0.1 mm longer than the PETG flange in both: PETG never
    carries bolt preload (no creep), carries the +-30 N wheel load in bearing (0.3-0.8 MPa)."""
    out = []
    for k, y in enumerate(WH_Y):
        for dz in WH_DZS:
            zz = z + dz
            if k == 0:
                out.append(hole_x(SP_X[0], SP_X[1] - FEND["t_back"], y, zz, 10.0))                 # 6 mm spacer
                out.append(hole_x(SP_X[1] - FEND["t_back"], SP_X[1], y, zz, FEND["d"]))            # back fender 15 x 1.0
                out.append(hole_x(SLV[0], SLV[1], y, zz, 10.0))                                     # sleeve
                seat = CB_SEAT
            else:
                out.append(hex_x(SP_X[0], ECC["pad"], y, zz, 10.0).union(hole_x(ECC["pad"], ECC["seat"][1], y, zz, 7.1)))
                out.append(hole_x(ECC["sp"][0], ECC["sp"][1], y, zz, 10.0))                      # 3 mm Al spacer
                seat = ECC["sp"][1]
            out.append(hole_x(WB_HEAD[0], WB_HEAD[1], y, zz, 8.5))                 # head
            out.append(hole_x(WB_HEAD[1], WB_HEAD[1] + 30.0, y, zz, 5.0))          # M5x30 shank
            out.append(hole_x(seat, seat + FEND["t_front"], y, zz, FEND["d"]))     # front fender 15 x 1.2 on metal
            out.append(hex_x(seat + FEND["t_front"], seat + FEND["t_front"] + 5.0, y, zz, 8.0))   # nyloc
    return union_all(out)


def nema17_lift():
    """Vendor STEP (Adafruit #324, 34 mm body) placed shaft-up with its face at z 262, plus a 6 mm body extension to the
    real MT-1704HS168A 40 mm body (clearance checks use the real length)."""
    m = placed(vendor("nema17"), rot=[((1, 0, 0), 90)], pos=(SX, SY, Z_MFACE - 16.5))
    bb = m.val().BoundingBox()
    ext = box(SX - MOTOR_SQ / 2, SX + MOTOR_SQ / 2, SY - MOTOR_SQ / 2, SY + MOTOR_SQ / 2, Z_MFACE - MOTOR_LEN, bb.zmin + 0.01)
    return m.union(ext)


def coupler():
    c = hole_z(Z_COUP[0], Z_COUP[1], SX, SY, D_COUP)
    c = c.cut(hole_z(Z_COUP[0] - 0.1, Z_COUP[0] + 12.5, SX, SY, 5.0)).cut(hole_z(Z_COUP[0] + 12.5, Z_COUP[1] + 0.1, SX, SY, 8.0))
    return c


def lead_screw():
    return hole_z(Z_SCREW[0], Z_SCREW[1], SX, SY, D_SCREW)                          # plain cut end: no cross-hole


def lead_nut(z, drop=0.0):
    zz = z - drop
    f = hole_z(zz + NUT["flange"][0], zz + NUT["flange"][1], SX, SY, NUT["d_fl"])
    b = hole_z(zz + NUT["body"][0], zz + NUT["body"][1], SX, SY, NUT["d_body"])
    n = f.union(b).cut(hole_z(zz + NUT["flange"][0] - 0.1, zz + NUT["body"][1] + 0.1, SX, SY, D_SCREW))
    for a in range(4):
        x, y = SX + 8 * math.cos(math.pi / 2 * a), SY + 8 * math.sin(math.pi / 2 * a)
        n = n.cut(hole_z(zz + NUT["flange"][0] - 0.1, zz + NUT["flange"][1] + 0.1, x, y, 3.5))
    return n


def capture_pins(z):
    """2x M3x25 8.8 SHCS hanging from the wing (head + washer in a dia 8 counterbore, top 1 mm below the stop face),
    through the EVA washer and two flange holes; M3 nyloc + washer set 5 mm below the flange (5 mm spacer block)."""
    out = []
    for x, y in PINS:
        out.append(hole_z(z + PIN_WASH[0], z + PIN_WASH[1], x, y, 7.0))
        out.append(hole_z(z + PIN_HEAD[0], z + PIN_HEAD[1], x, y, 5.5))
        out.append(hole_z(z + PIN_TAIL, z + PIN_HEAD[0], x, y, 3.0))
        out.append(hex_z(z + PIN_NYL[0], z + PIN_NYL[1] - 0.5, x, y, 5.5))
        out.append(hole_z(z + PIN_NYL[1] - 0.5, z + PIN_NYL[1], x, y, 7.0))
        out.append(hole_z(z + PIN_CUSH[0], z + PIN_CUSH[1], x, y, 7.0).cut(hole_z(z + PIN_CUSH[0] - 0.1, z + PIN_CUSH[1] + 0.1, x, y, 3.2)))
    return union_all(out)


def eva_washer(z):
    w = hole_z(z + EVA_RING[0], z + EVA_RING[1], SX, SY, 22.0).cut(hole_z(z + EVA_RING[0] - 1, z + EVA_RING[1] + 1, SX, SY, 12.0))
    for x, y in PINS + FLAG_HOLES:
        w = w.cut(hole_z(z + EVA_RING[0] - 1, z + EVA_RING[1] + 1, x, y, 3.2))
    return w


def bearing_608():
    return hole_z(Z_608[0], Z_608[1], SX, SY, 22.0).cut(hole_z(Z_608[0] - 1, Z_608[1] + 1, SX, SY, 8.0))


def top_hw():
    """M8 DIN 433 washer (8.4 x 14 x 1.6) on the inner race + the HANGING COLLAR = spare 5->8 flexible coupler (D19 L25),
    8 mm end down on the washer, its 2 set screws on a filed flat of the screw (rev3d) + Loctite 243."""
    w = hole_z(Z_WASHER[0], Z_WASHER[1], SX, SY, 14.0).cut(hole_z(Z_WASHER[0] - 1, Z_WASHER[1] + 1, SX, SY, 8.4))
    c = hole_z(Z_COLLAR[0], Z_COLLAR[1], SX, SY, D_COLLAR)
    c = c.cut(hole_z(Z_COLLAR[0] - 0.1, Z_COLLAR[0] + COLLAR_BORE8, SX, SY, 8.0)).cut(hole_z(Z_COLLAR[0] + COLLAR_BORE8, Z_COLLAR[1] + 0.1, SX, SY, 5.0))
    return w.union(c)


def top_pad():
    return hole_z(Z_PAD[0], Z_PAD[1], SX, SY, 30.0).cut(hole_z(Z_PAD[0] - 1, Z_PAD[1] + 1, SX, SY, 12.0))


def bearing_608_lower():
    """rev3c: 2nd 608ZZ in the downward pocket under the floor: carries the UPWARD screw thrust (lowering stall) into the floor."""
    return hole_z(Z_608B[0], Z_608B[1], SX, SY, 22.0).cut(hole_z(Z_608B[0] - 1, Z_608B[1] + 1, SX, SY, 8.0))


def lower_lock():
    """rev3c: M8 DIN 433 washer (8.4 x 14 x 1.6) under the lower 608's inner ring + bought 8 mm set-screw shaft collar D16 x 8,
    pushed up by hand and tightened (set screw on a filed flat + Loctite 243, paint mark): zero axial play, no adjustment."""
    w = hole_z(Z_WASHER_B[0], Z_WASHER_B[1], SX, SY, 14.0).cut(hole_z(Z_WASHER_B[0] - 1, Z_WASHER_B[1] + 1, SX, SY, 8.4))
    c = hole_z(Z_COLLAR_B[0], Z_COLLAR_B[1], SX, SY, D_COLLAR_B).cut(hole_z(Z_COLLAR_B[0] - 1, Z_COLLAR_B[1] + 1, SX, SY, 8.0))
    return w.union(c)


def nut_flag(z, drop=0.0):
    """Printed PETG flag clamped under the nut flange (moves with the nut): plate on the 2 free flange holes (dia 10 clearance
    round the screw), arm toward +X, tongue hanging down with a 45 deg chamfer on its -X bottom edge (the cam face)."""
    zz = z - drop
    fz1 = zz + NUT["flange"][0]; fz0 = fz1 - FLAG["t"]
    p = box(FLAG["plate_x"][0], FLAG["plate_x"][1], FLAG["plate_y"][0], FLAG["plate_y"][1], fz0, fz1)
    p = p.union(box(FLAG["arm_x"][0], FLAG["arm_x"][1], FLAG["arm_y"][0], FLAG["arm_y"][1], fz0, fz1))
    t = box(FLAG["tongue_x"][0], FLAG["tongue_x"][1], FLAG["tongue_y"][0], FLAG["tongue_y"][1], zz + FLAG_B, fz0 + 0.01)
    c = FLAG["chamfer"]; x0 = FLAG["tongue_x"][0]
    t = t.cut(prism_y([(x0 - 0.1, zz + FLAG_B - 0.1), (x0 + c + 0.01, zz + FLAG_B - 0.1), (x0 - 0.1, zz + FLAG_B + c + 0.1)],
                      FLAG["tongue_y"][0] - 0.1, FLAG["tongue_y"][1] + 0.1))
    p = p.union(t)
    p = p.cut(hole_z(fz0 - 0.1, fz1 + 0.1, SX, SY, 10.0))
    for x, y in FLAG_HOLES:
        p = p.cut(hole_z(fz0 - 0.1, fz1 + 0.1, x, y, 3.4))
    # rev3d: the dia 10 screw hole splits the 8 mm plate into two pieces (the pin cushions at +-X leave no room to join them),
    # so the +Y piece (arm + tongue) would hang on ONE M3.  Anti-rotation: a 3 mm arc lip hugging the flange OD (r 11.2..12.6,
    # +-40 deg about +Y) - turning about the M3 drives one end of the arc into the flange either way.  The -Y piece is a plain
    # printed spacer under the other M3 (prints in the same job).
    p = p.union(_arc_lip(fz1, 11.2, 12.6, 40.0, 3.0))
    return p


def _arc_lip(z0, r0, r1, half_deg, h):
    """annular sector about the screw axis, centred on +Y, from z0 up h."""
    n = 24
    pts_o = [(SX + r1 * math.sin(math.radians(a)), SY + r1 * math.cos(math.radians(a))) for a in [-half_deg + 2 * half_deg * i / n for i in range(n + 1)]]
    pts_i = [(SX + r0 * math.sin(math.radians(a)), SY + r0 * math.cos(math.radians(a))) for a in [half_deg - 2 * half_deg * i / n for i in range(n + 1)]]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts_o + pts_i).close().extrude(h)


def flag_hw(z, drop=0.0):
    """2x M3x10 SHCS (heads on the flange top, in dia 7.5 recesses of the wing underside) + 2 nylocs under the flag plate."""
    zz = z - drop; out = []
    fz1 = zz + NUT["flange"][0]; fz0 = fz1 - FLAG["t"]
    for x, y in FLAG_HOLES:
        out.append(hole_z(zz + NUT["flange"][1], zz + NUT["flange"][1] + 3.0, x, y, 5.5))
        out.append(hole_z(fz0 - 4.0, zz + NUT["flange"][1], x, y, 3.0))
        out.append(hex_z(fz0 - 4.0, fz0, x, y, 5.5))
    return union_all(out)


def nut_switch(z, drop=0.0):
    """V-15 class roller-lever microswitch (team stock; 27.8 x 15.9 x 10.3, M3 holes on 22.2), body along Z, actuator face +X,
    terminals -X; lever pivots at the bottom end and carries the roller under the flag tongue.  Roller x follows the tongue."""
    bx, by, bz = NSW["body_x"], NSW["body_y"], NSW["body_dz"]
    body = box(bx[0], bx[1], by[0], by[1], z + bz[0], z + bz[1])
    for zz in NSW["holes_dz"]:
        body = body.cut(hole_y(by[0] - 0.1, by[1] + 0.1, NSW["holes_x"], z + zz, 3.1))
    term = box(bx[0] - 4.0, bx[0], by[0] + 2.0, by[1] - 2.0, z + bz[0] + 3.0, z + bz[0] + 20.0)        # 3 solder lugs (block)
    rx = roller_x(drop); ry = NSW["roller_y"]; rz = z + NSW["roller_dz"]
    lever = box(bx[1], bx[1] + 1.0, ry - 1.0, ry + 1.0, z + bz[0] + 1.0, rz - 2.0)
    arm = seg((bx[1] + 0.5, ry, rz - 2.0), (rx, ry, rz), 1.2)
    roller = hole_y(ry - NSW["roller_w"] / 2, ry + NSW["roller_w"] / 2, rx, rz, NSW["roller_d"])
    return body.union(term).union(lever).union(arm).union(roller)


NSW_X_CROSS, NSW_DZ_CROSS = -137.0, 80.0              # rev3e: the lead crosses the (taller) body in a Y-hole instead of over its top
NSW_LEAD = [(NSW["body_x"][0] - 3.0, -141.0, 0.0), (NSW["body_x"][0] - 3.0, -141.0, 53.0), (NSW_X_CROSS, -141.0, 53.0),
            (NSW_X_CROSS, -137.0, 53.0), (NSW_X_CROSS, -137.0, NSW_DZ_CROSS), (NSW_X_CROSS, -82.0, NSW_DZ_CROSS), (NSW_X_CROSS, -82.0, 52.0)]


def nut_switch_lead(z):
    """2-wire lead (24 AWG pair, ~0.3 m): terminals -> up past the wing's -X edge -> over the wing top (outside the top pad) ->
    up the carriage -Y face -> rev3e: through the body's dia 4.5 Y-hole at dz 80 -> down the +Y face to the tab = J5 pins 1-2.
    Rigid with the carriage (no joint in between); 3 zip ties (wing edge, -Y face, +Y face)."""
    pts = [(x, y, z + dz) for x, y, dz in NSW_LEAD]
    return union_all([seg(pts[i], pts[i + 1], 2.6) for i in range(len(pts) - 1)])


def limit_switch(z_arm):
    """Pololu #1404 (20 x 6.4 x 10.2): length along Z, top (lever) edge facing +X, roller axle along Y."""
    x0, x1 = SW["x"]; y0, y1 = SW["y"]; z0, z1 = SW["z"]
    body = box(x0, x1, y0, y1, z0, z1)
    cam_bottom = z_arm + CAMT["dz"][0] + CAMT["chamfer"]
    pressed = cam_bottom <= SW["roller_z"] + 1.0
    rx = (CAMT["x"][0] - SW["roller_d"] / 2) if pressed else ROLLER_FREE_X
    ry = SW["roller_y"]
    lever = box(x1, x1 + 0.8, ry - 1.6, ry + 1.6, SW["roller_z"] + 1.0, z1 - 1.0)
    fork = box(x1, max(x1 + 0.8, rx), ry - 1.6, ry + 1.6, SW["roller_z"] - 1.0, SW["roller_z"] + 1.0)
    roller = hole_y(ry - 1.5, ry + 1.5, rx, SW["roller_z"], SW["roller_d"])
    return body.union(lever).union(fork).union(roller)


def loop_geometry(z_arm):
    """Rolling-loop kinematics (both loops share zb): per cable path length = fixed run + moving run + pi * r (constant)."""
    z_tab = z_arm + TAB["dz"][0]
    zb = (RIB_ZF + z_tab - RIB_LP) / 2.0
    out = dict(z_arm=z_arm, z_tab=z_tab, zb=round(zb, 2), fixed_run=round(RIB_ZF - zb, 2), moving_run=round(z_tab - zb, 2), loops={})
    for k, L in LOOPS.items():
        out["loops"][k] = dict(bend_bottom_z=round(zb - L["R"] - L["t"] / 2, 2),
                               cable_lengths_mm={c: round((RIB_ZF - zb) + (z_tab - zb) + math.pi * r, 2) for c, r in L["cables"].items()})
    return out


def ribbon_parts(z_arm):
    """rev3c: the two nested rolling loops (sig R 16, pwr R 30) as solids: fixed runs, moving runs, U-bends."""
    z_tab = z_arm + TAB["dz"][0]
    zb = (RIB_ZF + z_tab - RIB_LP) / 2.0
    F, M, B = [], [], []
    for L in LOOPS.values():
        t = L["t"]; y0, y1 = L["y"]; R = L["R"]
        xf, xm = LOOP_XC - R, LOOP_XC + R
        F.append(box(xf - t / 2, xf + t / 2, y0, y1, zb, RIB_ZF))
        M.append(box(xm - t / 2, xm + t / 2, y0, y1, zb, z_tab))
        c = (LOOP_XC, zb); ro, ri = R + t / 2, R - t / 2
        B.append(cq.Workplane("XZ").workplane(offset=-y0).moveTo(c[0] - ro, c[1]).threePointArc((c[0], c[1] - ro), (c[0] + ro, c[1]))
                 .lineTo(c[0] + ri, c[1]).threePointArc((c[0], c[1] - ri), (c[0] - ri, c[1])).close().extrude(-(y1 - y0)))
    return dict(fixed=union_all(F), moving=union_all(M), bend=union_all(B), zb=zb)


def arm_static_runs():
    """rev3c static (fixed) parts of the carriage umbilical: sig = folded J5 ribbon + USB extension in the +X half of the spine
    channel from the foot exit (z 140) up to the ribbon bracket, rev3f: U-turn over the printed saddle (USB R >= 15) into the sig
    loop; pwr = J14 + J12 + J16 on the clip hooks off the mast -X face from z 160, U-turn (R ~18) over the bracket into the pwr loop."""
    sig = box(ARM_STATIC_SIG["x"][0], ARM_STATIC_SIG["x"][1], ARM_STATIC_SIG["y"][0], ARM_STATIC_SIG["y"][1], *ARM_STATIC_SIG["z"])
    sig = sig.union(union_all([seg(ARM_STATIC_SIG_TURN[i], ARM_STATIC_SIG_TURN[i + 1], SIG_BUNDLE_T) for i in range(len(ARM_STATIC_SIG_TURN) - 1)]))
    pwr = union_all([seg(ARM_STATIC_PWR[i], ARM_STATIC_PWR[i + 1], 4.0) for i in range(len(ARM_STATIC_PWR) - 1)])
    return sig, pwr


def estop():
    x, z = ESTOP["x"], ESTOP["z"]
    s = hole_y(-206.0, -197.0, x, z, 40.0)
    s = s.union(hole_y(-197.0, -191.0, x, z, 30.0))
    s = s.union(box(x - 14, x + 14, -187.0, -150.0, z - 14, z + 14))
    return s


def estop_harness():
    return union_all([seg(HARNESS[i], HARNESS[i + 1], 4.5) for i in range(len(HARNESS) - 1)])


# ------------------------------------------------------------------ printed parts (built in place)
def carriage_adapter(z):
    """ONE printed PETG part = the lift carriage.  Body (x -143.6..-125, y -135..-84, z_arm -88..+130, rev3e/3f) carries the 4
    wheels (dz -80 / +120) and the arm face (4x M5 on 40x120); a -Y column + 12 mm wing carries the nut (flange pushes up on the
    wing underside) and the switch cam."""
    a = box(CB_X[0], CB_X[1], CB_Y[0], CB_Y[1], z - CB_DZ, z + CB_DZ_HI).edges("|X").fillet(3.0)   # rev3e/3f: top +88 -> +130 (C1)
    a = a.union(box(COL["x"][0], COL["x"][1], COL["y"][0], COL["y"][1], z + COL["dz"][0], z + COL["dz"][1] + 0.01))
    wing = box(WING["x"][0], WING["x"][1], WING["y"][0], WING["y"][1], z + WING["dz"][0], z + WING["dz"][1]).edges("|Z").fillet(3.0)
    a = a.union(wing)
    # gussets under the wing root (outside the nut flange / pin area)
    for y0, y1 in ((WING["y"][0], WING["y"][0] + 4.0),):
        a = a.union(prism_y([(COL["x"][0] + 0.01, z + 38.01), (-152.0, z + 38.01), (COL["x"][0] + 0.01, z + 8.0)], y0, y1))
    # switch cam (hangs from the wing's -X edge), 45 deg lead-in at the bottom -X edge
    c = box(CAMT["x"][0], CAMT["x"][1] + 0.5, CAMT["y"][0], CAMT["y"][1], z + CAMT["dz"][0], z + CAMT["dz"][1])
    ch = CAMT["chamfer"]
    c = c.cut(prism_y([(CAMT["x"][0] - 0.1, z + CAMT["dz"][0] - 0.1), (CAMT["x"][0] + ch, z + CAMT["dz"][0] - 0.1),
                       (CAMT["x"][0] - 0.1, z + CAMT["dz"][0] + ch + 0.1)], CAMT["y"][0] - 0.1, CAMT["y"][1] + 0.1))
    a = a.union(c)
    # rev3e: tab -X end -152 (sig strap follows LOOP_XC), both lower edges along Y rounded R 2: the bands leave the tab over a
    # radius, never over a sharp printed edge
    tab = box(TAB["x"][0], TAB["x"][1], TAB["y"][0], TAB["y"][1], z + TAB["dz"][0], z + TAB["dz"][1])
    tab = tab.edges("|Y").edges("<Z").fillet(TAB["r"])
    a = a.union(tab)
    # loop ends: sig band strap (2x M3, captive nuts in the tab top) at y -85 / -61.5 either side of the 20.3 mm ribbon, on the
    # sig moving-run line; pwr band: 2 zip-tie holes (dia 2.8) beside the 16 mm band on its moving-run line
    x_sig = LOOP_XC + LOOPS["sig"]["R"]; x_pwr = LOOP_XC + LOOPS["pwr"]["R"]
    for x, y in ((x_sig, -85.0), (x_sig, -61.5)):
        a = a.cut(hole_z(z + TAB["dz"][0] - 0.1, z + TAB["dz"][1] + 0.1, x, y, spec.M3_CLEAR))
        a = a.cut(hex_z(z + TAB["dz"][1] - 2.6, z + TAB["dz"][1] + 0.1, x, y, 5.6))
    for y in (LOOPS["pwr"]["y"][0] - 1.7, LOOPS["pwr"]["y"][1] + 1.7):
        a = a.cut(hole_z(z + TAB["dz"][0] - 0.1, z + TAB["dz"][1] + 0.1, x_pwr, y, 2.8))
    # nut wing: dia 12 centre hole (nut body, +-0.9 float), 2x dia 4.5 pin holes, 2x dia 8 x 4.5 counterbores
    a = a.cut(hole_z(z + WING["dz"][0] - 0.1, z + WING["dz"][1] + 0.1, SX, SY, 12.0))
    for x, y in FLAG_HOLES:                                                 # rev3c: recesses for the flag M3 heads on the flange
        a = a.cut(hole_z(z + WING["dz"][0] - 0.1, z + WING["dz"][0] + 4.0, x, y, 7.5))
    for x, y in PINS:
        a = a.cut(hole_z(z + WING["dz"][0] - 0.1, z + WING["dz"][1] + 0.1, x, y, 4.5))
        a = a.cut(hole_z(z + PIN_WASH[0], z + WING["dz"][1] + 0.1, x, y, 8.0))
    # flange / nyloc relief in the column (flange float +-0.9, 5 mm lost motion below the wing)
    a = a.cut(hole_z(z + PIN_TAIL - 2.0, z + WING["dz"][0] + 0.01, SX, SY, 26.0))
    # arm interface (CR-M2 freeze): 4x M5 on 40x120, through, M5 nuts from the back face in 7.9 AF LIGHT-PRESS pockets (rev3f:
    # the pockets at y -130 / -90 are NOT closed by the mast (y -120..-100) - pull each nut home with a bolt + a drop of CA),
    # nut seat 6 mm behind the face, flats facing +-Y
    # 2026-11-23 (mech build review): SIDE-ENTRY nut slots replace the back-face press pockets. Each M5 nut slides in from the
    # nearest +-Y side face (flats facing +-Z, slot = AF 8.0 wide x 4.4 deep in X) and bears on 8 mm of PETG behind it, so
    # starting a bolt can never push it out of the back (the old pockets were open to the back face and held only by CA).
    # Removes material only (no new contact); nut seat stays 6 mm behind the arm face.
    for y, dz in ARM_M5:
        a = a.cut(hole_x(CB_X[0] - 0.1, CB_X[1] + 0.1, y, z + dz, spec.M5_CLEAR))
        y_face = CB_Y[0] - 0.1 if y < (CB_Y[0] + CB_Y[1]) / 2 else CB_Y[1] + 0.1
        a = a.cut(box(M5_SLOT_X[0], M5_SLOT_X[1], min(y, y_face), max(y, y_face), z + dz - M5_SLOT_W / 2, z + dz + M5_SLOT_W / 2))
        a = a.cut(cq.Workplane("YZ").workplane(offset=M5_SLOT_X[0]).center(y, z + dz)
                  .polygon(6, M5_SLOT_W / math.cos(math.pi / 6)).extrude(M5_SLOT_X[1] - M5_SLOT_X[0]))
    # wheel stations (rev3e: compression limiters - PETG flange 0.1 shorter than the metal stack, fender c'bore 15.6 in front)
    for k, y in enumerate(WH_Y):
        for dz in WH_DZS:
            zz = z + dz
            if k == 0:   # concentric: 10.2 bore for the pressed 6 mm Al sleeve; PETG floor 0.1 below the sleeve end; fender c'bore
                a = a.cut(hole_x(CB_X[0] - 0.1, CB_SEAT + 0.01, y, zz, 10.2))
                a = a.cut(hole_x(CB_SEAT - LIM_GAP, CB_X[1] + 0.1, y, zz, FEND["cb"]))
            else:        # eccentric: 0.5 pad for the hex face, 7.3 x 3.0 boss seat (locates), 12.5 bore for the 3 mm Al spacer,
                         # floor 0.1 below the spacer end (pad face -> floor 5.9 PETG vs boss 3.0 + spacer 3.0 metal)
                a = a.union(hole_x(ECC["pad"], CB_X[0] + 0.01, y, zz, ECC["d_pad"]))
                a = a.cut(hole_x(ECC["pad"] - 0.1, ECC["seat"][1] + 0.01, y, zz, 7.3))
                a = a.cut(hole_x(ECC["bore"][0], ECC["sp"][1] - LIM_GAP + 0.01, y, zz, ECC["d_bore"]))
                a = a.cut(hole_x(ECC["sp"][1] - LIM_GAP, CB_X[1] + 0.1, y, zz, FEND["cb"]))
            if dz < 0:   # rev3f: the dz -80 c'bores end 0.2 mm above the body bottom (-88, sets the stop): open them as U-slots
                a = a.cut(box(CB_SEAT - LIM_GAP if k == 0 else ECC["sp"][1] - LIM_GAP, CB_X[1] + 0.1, y - FEND["cb"] / 2, y + FEND["cb"] / 2,
                              z - CB_DZ - 0.1, zz))
    # back-face pocket only (rev3b: the two through windows in the bending path between arm bolts and wheels are deleted);
    # rev3e: NOT extended into the new upper section (solid between the upper arm bolts and the upper wheels)
    a = a.cut(box(CB_X[0] - 0.1, CB_X[0] + 10.6, -122.0, -98.0, z - 70.0, z + 70.0).edges("|X").fillet(4.0))
    # rev3e: nut-switch lead crossing (dia 4.5 along Y at x -137, dz 80: clear of the M5 nuts (dz 60 +-4.7) and the wheel c'bores)
    a = a.cut(hole_y(CB_Y[0] - 0.1, CB_Y[1] + 0.1, NSW_X_CROSS, z + NSW_DZ_CROSS, 4.5))
    # rev3c NUT-SWITCH POCKET (fixed holes, no slots): 2.5 mm walls + 2 mm floor round the V-15 body (open -X for the solder lugs,
    # open +X for the lever, open on top), joined to the column and the body by a block that stays below the dropped tongue.
    bx, by, bz = NSW["body_x"], NSW["body_y"], NSW["body_dz"]; w = NSW["wall"]
    py0, py1 = by[0] - w, by[1] + w
    pk = box(bx[0] - 1.6, bx[1] + 0.01, py0, py1, z + bz[0] - 2.0, z + bz[1] + 1.2)
    pk = pk.cut(box(bx[0] - 1.7, bx[1] + 0.1, by[0] - 0.05, by[1] + 0.05, z + bz[0], z + bz[1] + 1.3))
    blk = box(bx[1] + 1.5, COL["x"][0] + 0.01, py0, CB_Y[0] + 1.0, z + bz[0] - 2.0, z + FLAG_B - LOST - 1.0)
    a = a.union(pk).union(blk)
    # rev3d: the pocket was a SEPARATE solid in rev3c (1.5 mm gap to blk, left open for the lever).  Bridge it: floor under the
    # lever (dz -14..-12, lever starts at -11) and the +Y wall carried to blk (the lever is at y -141.5..-139.5, clear of both)
    a = a.union(box(bx[1] - 0.01, bx[1] + 1.51, py0, py1, z + bz[0] - 2.0, z + bz[0]))
    a = a.union(box(bx[1] - 0.01, bx[1] + 1.51, by[1] + 0.05, py1, z + bz[0] - 2.0, z + bz[1] + 1.2))
    for zz in NSW["holes_dz"]:                                              # M3x16 countersunk from -Y (flush), nut on the +Y side
        a = a.cut(hole_y(py0 - 0.1, py1 + 0.1, NSW["holes_x"], z + zz, 3.4))
        a = a.cut(cq.Workplane("XY").add(cq.Solid.makeCone(3.1, 1.7, 1.9, cq.Vector(NSW["holes_x"], py0 - 0.01, z + zz), cq.Vector(0, 1, 0))))
    # rev3d: COUPLER RELIEF dia 27 round the screw axis over the coupler band at the lowest bound (z_arm 289: coupler 274..299
    # = dz -15..+10), carried up to the dia 26 flange relief (dz 19) so no thin wall is left over the coupler top:
    # >= 4 mm round the D19 coupler, a D25 coupler still clears by 1 mm (switch body 13.85 from the axis)
    a = a.cut(hole_z(z - 16.0, z + PIN_TAIL - 2.0 + 0.01, SX, SY, 27.0))
    return a


LF = dict(x0=-186.0, xt=-171.2, y0=-185.0, yt=SW["y"][0] - 0.2, shelf_x0=-168.5, bridge_z=(328.0, 366.0), bolts_z=(338.0, 356.0))


def lift_foot():
    """Printed, rev3b = motor shelf + switch tower + bridge, 2x M5 into the mast -Y face x=-175 slot ABOVE the brace
    (z 338/356) and nothing else: no brace pocket, no motor pocket, no tree supports.  Shelf 8 mm (motor hangs face-up
    below it, 4x M3x12 down into the motor), rear strip + tower + bridge + a 4 mm web carry it.  Everything x <= -168.5
    below z 300 so the brace / brace_top (x <= -169.5) pass beside it; everything x <= -171.2 above the shelf (cam path)."""
    x0, xt, y0, yt = LF["x0"], LF["xt"], LF["y0"], LF["yt"]
    shelf = box(LF["shelf_x0"], -126.5, y0, -137.5, Z_SHELF[0], Z_SHELF[1])
    strip = box(x0, LF["shelf_x0"] + 0.01, y0, yt, Z_SHELF[0], Z_SHELF[1])
    tower = box(x0, xt, y0, yt, Z_SHELF[1] - 0.01, LF["bridge_z"][1])
    bridge = box(x0, xt, yt - 0.01, MY0, LF["bridge_z"][0], LF["bridge_z"][1])
    web = prism_y([(xt - 0.01, Z_SHELF[1] - 0.01), (-133.0, Z_SHELF[1] - 0.01), (xt - 0.01, LF["bridge_z"][0] - 6.0)], y0, y0 + 4.0)
    f = union_all([shelf, strip, tower, bridge, web])
    # mast bolts (M5x10 into drop-in T-nuts), heads in deep c'bores from the -Y face (long 4 mm hex key)
    for zz in LF["bolts_z"]:
        f = f.cut(hole_y(y0 - 0.1, MY0 + 0.1, -175.0, zz, spec.M5_CLEAR)).cut(hole_y(y0 - 0.1, MY0 - 8.0, -175.0, zz, 9.5))
    # motor shelf: pilot for the 22 mm boss (+0.6), 4x dia 4.0 (+-0.3 adjust) for M3x12
    f = f.cut(hole_z(Z_SHELF[0] - 0.1, Z_SHELF[1] + 0.1, SX, SY, 22.6))
    for dx in (-MOTOR_HOLE, MOTOR_HOLE):
        for dy in (-MOTOR_HOLE, MOTOR_HOLE):
            f = f.cut(hole_z(Z_SHELF[0] - 0.1, Z_SHELF[1] + 0.1, SX + dx, SY + dy, 4.0))
    # switch: 2x M2 on FIXED holes (rev3c: no slots - homing DEFINES z_arm 297, so the trip height needs no adjustment)
    for zc in (SW["z"][0] + 5.25, SW["z"][0] + 14.75):
        f = f.cut(hole_y(y0 - 0.1, SW["y"][0] + 0.1, -176.1, zc, 2.2))
    # cable comb: 2 zip-tie slots through the rear strip (motor + switch leads strain-relieved before J4M / J4H)
    for x in (-183.0, -176.5):
        f = f.cut(box(x - 1.0, x + 1.0, -182.5, -178.5, Z_SHELF[0] - 0.1, Z_SHELF[1] + 0.1))
    return f


def lift_top_block():
    """Printed. L-shaped: foot on the mast -Y face (x -183..-167, 2x M5x10 into the x=-175 slot) + floor/bearing block over
    the screw.  Floor z 1040..1047 (dia 13 hole), 608 pocket 22.05 x 7 on top (hang + top crash), captive nuts for the cap.
    rev3c: dia 30 STOP BOSS under the floor to z 1021.6 (EVA pad under it -> contact z_arm 966.6, <= 971.6 crushed); 2nd 608
    pocket opening downward (upward screw thrust of a lowering stall -> floor); dia 17 bore for the M8 washer + D16 collar and a
    dia 6 radial window for its set screw."""
    foot = box(-183.0, -167.0, -146.0, MY0, Z_FLOOR[0] - 14.0, Z_608[1])
    blk = box(-183.0, -132.0, -175.0, -143.0, Z_FLOOR[0], Z_608[1]).edges("|Z").fillet(3.0)
    boss = hole_z(Z_BOSS[0], Z_FLOOR[0] + 0.01, SX, SY, 30.0)                 # rev3c stop boss (pad glued under it)
    b = foot.union(blk).union(boss)
    b = b.cut(hole_z(Z_FLOOR[0] - 0.1, Z_FLOOR[1] + 0.01, SX, SY, 13.0))
    b = b.cut(hole_z(Z_608[0], Z_608[1] + 0.1, SX, SY, 22.05))
    b = b.cut(hole_z(Z_608B[0], Z_608B[1] + 0.001, SX, SY, 22.05))             # lower 608 pocket, opens downward
    b = b.cut(hole_z(Z_BOSS[0] - 0.1, Z_608B[0] + 0.01, SX, SY, 17.0))         # washer + D16 collar bore
    b = b.cut(hole_x(SX, SX + 16.0, SY, (Z_COLLAR_B[0] + Z_COLLAR_B[1]) / 2, 6.0))   # set-screw window (+X, 2 mm hex key)
    for zz in (Z_FLOOR[0] - 7.0, Z_608[0] + 0.5):
        b = b.cut(hole_y(-175.1, MY0 + 0.1, -175.0, zz, spec.M5_CLEAR)).cut(hole_y(-175.1, MY0 - 8.0, -175.0, zz, 9.5))
    for (x, y), (dx, dy) in zip(CAP_BOLTS, ((0, -1), (1, 0))):
        b = b.cut(hole_z(Z_FLOOR[0] + 1.0, Z_608[1] + 0.1, x, y, spec.M3_CLEAR))
        # nut slot opening to the nearest outside face
        zc0, zc1 = Z_FLOOR[0] + 3.4, Z_FLOOR[0] + 6.2
        if dy:
            b = b.cut(box(x - 2.95, x + 2.95, -175.1, y + 3.3, zc0, zc1))
        else:
            b = b.cut(box(x - 3.3, -131.9, y - 2.95, y + 2.95, zc0, zc1))
    return b


CAP_BOLTS = [(SX - 12.0, SY - 12.0), (SX + 12.0, SY + 12.0)]


def lift_top_cap():
    """Printed cup over the collar/washer: guards fingers/hair from the turning collar, holds the 608 outer ring down
    (bore 20.5 over the D19 collar, 1.4 mm over its top).  2x M3x16 into the block's captive nuts."""
    c = hole_z(Z_CAP[0], Z_CAP[1], SX, SY, 30.0)
    for x, y in CAP_BOLTS:
        c = c.union(hole_z(Z_CAP[0], Z_CAP[0] + 5.0, x, y, 9.0))
    c = c.cut(hole_z(Z_CAP[0] - 0.1, Z_CAP[1] - 4.0, SX, SY, 20.5))
    for x, y in CAP_BOLTS:
        c = c.cut(hole_z(Z_CAP[0] - 0.1, Z_CAP[0] + 5.1, x, y, spec.M3_CLEAR))
    return c


def _brace_pocket(clear=0.2, extra=0.0, s0=0.0, s1=None):
    w = 10.0 + clear
    s1 = BR_LEN + clear + extra if s1 is None else s1
    return along(box(-w, w, -w, w, s0, s1), BR_BOT, BR_U)


def _pt(s):
    return tuple(BR_BOT[i] + BR_U[i] * s for i in range(3))


BF = dict(x=(-201.0, -175.0), y=(-190.0, -146.0), z=(72.0, 112.0), rail_bolts=((-155.0, 80.0), (-155.0, 100.0)))


def brace_foot():
    """Printed. Hangs on the left side-rail -X face (2x M5x12 into T-nuts in its z 80/100 slots at y -157) + a lip on the
    rail top; the square-cut brace bottom sits in a pocket; axial M5x25 from below into the tapped brace end."""
    f = box(BF["x"][0], BF["x"][1], BF["y"][0], BF["y"][1], BF["z"][0], BF["z"][1])
    f = f.union(box(BF["x"][1] - 0.01, -165.0, -170.0, BF["y"][1], 110.0, 116.0))           # lip on the rail top (+X of rail face)
    f = f.cut(_brace_pocket(0.2, 0.0, s0=0.0, s1=40.0))
    neg = tuple(-c for c in BR_U)
    f = f.cut(cyl(_pt(0.5), spec.M5_CLEAR, 40, neg))
    f = f.cut(cyl(_pt(-6.0), 9.5, 40, neg))
    for y, zz in BF["rail_bolts"]:
        f = f.cut(hole_x(BF["x"][0] - 0.1, BF["x"][1] + 0.1, y, zz, spec.M5_CLEAR)).cut(hole_x(BF["x"][0] - 0.1, -184.0, y, zz, 9.5))
    return f


BT = dict(x=(-205.0, -169.5), y=(-154.0, MY0), z=(238.0, 320.0), flange_x0=-177.0, mast_bolts_z=(298.0, 312.0))


def brace_top():
    """Printed, the brace's OWN anchor (decoupled from the motor mount): lower part wraps the top 30 mm of the brace
    (x <= -177), upper part sits on the mast -Y face over the x=-175 slot (2x M5x10, z 298/312, above the brace end).
    Brace compression -> block above the brace end -> M5 shear; tension -> 2x M5 cross bolts into T-nuts in the brace's
    -X slot.  Motor (x >= -169.2) and shelf (x >= -168.5) pass beside it."""
    lo = box(BT["x"][0], BT["flange_x0"], BT["y"][0], BT["y"][1], BT["z"][0], BT["z"][1])
    hi = box(BT["flange_x0"] - 0.01, BT["x"][1], -150.0, BT["y"][1], 282.0, BT["z"][1])
    b = lo.union(hi)
    b = b.cut(_brace_pocket(0.2, 0.0, s0=150.0))
    for s_ in (BR_LEN - 8.0, BR_LEN - 22.0):
        q = _pt(s_)
        b = b.cut(hole_x(BT["x"][0] - 0.1, q[0], q[1], q[2], spec.M5_CLEAR)).cut(hole_x(BT["x"][0] - 0.1, BT["x"][0] + 3.0, q[1], q[2], 9.5))
    for zz in BT["mast_bolts_z"]:
        b = b.cut(hole_y(BT["y"][0] - 0.1, MY0 + 0.1, -175.0, zz, spec.M5_CLEAR)).cut(hole_y(BT["y"][0] - 0.1, MY0 - 8.0, -175.0, zz, 9.5))
    return b


def foot_angle(side):
    """25x25x3 aluminium angle, 40 long (x -185..-145): vertical leg on the mast +-Y face (2x M5x10, slots x -175/-155,
    z 125), horizontal leg on the side-rail top (1x M5x10, slot x -165, y -84 front / -137 rear)."""
    if side > 0:
        v = box(MX0, MX1, MY1, MY1 + 3.0, 110.0, 135.0); h = box(MX0, MX1, MY1, MY1 + 25.0, 110.0, 113.0); yb = -84.0
        a = v.union(h)
        for x in (-175.0, -155.0):
            a = a.cut(hole_y(MY1 - 0.1, MY1 + 3.1, x, 125.0, spec.M5_CLEAR))
    else:
        v = box(MX0, MX1, MY0 - 3.0, MY0, 110.0, 135.0); h = box(MX0, MX1, MY0 - 25.0, MY0, 110.0, 113.0); yb = -137.0
        a = v.union(h)
        for x in (-175.0, -155.0):
            a = a.cut(hole_y(MY0 - 3.1, MY0 + 0.1, x, 125.0, spec.M5_CLEAR))
    return a.cut(hole_z(109.9, 113.1, -165.0, yb, spec.M5_CLEAR))


def foot_tie_mx():
    t = box(-195.0, -175.0, MY0, MY1, 70.0, 110.0)
    t = t.union(box(-195.0, MX0, MY0, MY1, 110.0, 150.0))
    for zz in (80.0, 100.0):
        t = t.cut(hole_x(-195.1, -174.9, spec.ARM_Y, zz, spec.M5_CLEAR)).cut(hole_x(-195.1, -187.0, spec.ARM_Y, zz, 9.5))
    for zz in (120.0, 136.0):
        t = t.cut(hole_x(-195.1, MX0 + 0.1, spec.ARM_Y, zz, spec.M5_CLEAR)).cut(hole_x(-195.1, -191.0, spec.ARM_Y, zz, 9.5))
    return t


CHEEK_FOOT_X = (-135.0, -124.0)
CHEEK_FOOT_BOLT = (-129.5, spec.ARM_Y)


def foot_cheek_px():
    """L bracket: upright on the mast +X face (2x M5 at z 122/140) + 7 mm foot on the base mast-stub top (1x M5)."""
    c = box(MX1, -135.0, MY0, MY1, 110.0, 150.0)
    c = c.union(box(CHEEK_FOOT_X[0], CHEEK_FOOT_X[1], MY0, MY1, 110.0, 117.0))
    for y0, y1 in ((MY0, MY0 + 4.0), (MY1 - 4.0, MY1)):
        c = c.union(prism_y([(-135.0, 117.0), (-126.0, 117.0), (-135.0, 135.0)], y0, y1))
    for zz in (122.0, 140.0):
        c = c.cut(hole_x(MX1 - 0.1, -134.9, spec.ARM_Y, zz, spec.M5_CLEAR)).cut(hole_x(-139.0, -126.0, spec.ARM_Y, zz, 9.5))
    c = c.cut(hole_z(109.9, 117.1, CHEEK_FOOT_BOLT[0], CHEEK_FOOT_BOLT[1], spec.M5_CLEAR))
    return c


def stop_block():
    """Bottom hard stop on the mast +X face (slot y=-110): printed block + slot tongue, 2x M5x10 into T-nuts (heads deep in
    a 14 mm counterbore).  The carriage body (z_arm-88) lands on 1 mm EVA at z_arm 290 (bound 289 crushed).  rev3d: the block
    stands ON foot_cheek_px (top z 150): stop load goes in compression to the base, the 2 M5 only locate it."""
    x0, x1, y0, y1 = MX1, -127.0, -119.0, -101.0
    d = STOP_LO
    s = box(x0, x1, y0, y1, d["z"][0], d["z"][1])
    s = s.union(box(x0 - 1.8, x0 + 0.01, spec.ARM_Y - 2.9, spec.ARM_Y + 2.9, d["z"][0], d["z"][1]))
    for zz in d["bolts"]:
        s = s.cut(hole_x(x0 - 2.0, x1 + 0.1, spec.ARM_Y, zz, spec.M5_CLEAR)).cut(hole_x(x0 + 4.0, x1 + 0.1, spec.ARM_Y, zz, 9.5))
    return s


def spine_clip(zc, h=10.0):
    """+Y face slot x=-175: M5 (head in the channel), 12.5 x 12 cable channel (e-stop pair, J6 head harness + head USB, rev3c:
    folded J5 ribbon + USB extension static run) + a hook off the mast -X face for the static J14/J12/J16 run."""
    c = box(-186.0, -168.5, MY1, -96.0, zc - h / 2, zc + h / 2)
    c = c.union(box(-186.0, -183.5, -96.0, -84.0, zc - h / 2, zc + h / 2))
    c = c.union(box(-171.0, -168.5, -96.0, -84.0, zc - h / 2, zc + h / 2))
    c = c.union(box(-186.0, -178.0, -86.0, -84.0, zc - h / 2, zc + h / 2))
    c = c.cut(hole_y(MY1 - 0.1, -95.9, -175.0, zc, spec.M5_CLEAR))
    # rev3c: hook off the mast -X face for the static J14/J12 run (x -190, y -108; >= 12 mm from the channel), zip-tie slot
    c = c.union(box(-188.0, -185.99, -112.0, -95.99, zc - h / 2, zc + h / 2))
    c = c.cut(box(-188.1, -185.9, -106.0, -104.0, zc - 1.6, zc + 1.6))
    return c


def sig_saddle():
    """rev3f: printed SADDLE for the sig static U-turn, one piece with ribbon_bracket.  Teardrop drum (R SAD_R on top, 45 deg
    below the 34 deg contact limit, so it prints without supports) with its axis along the plane normal, a 1.5 mm lip at the
    free end, carried by a post on the +X side of the bundle that stands on the shelf (x <= -167)."""
    R, hl = SAD_R, SAD["half_len"]
    def tear(r, y0, y1):
        k = r * math.sqrt(2.0)
        prof = (cq.Workplane("XZ").moveTo(-r * math.cos(math.pi / 4), -r * math.sin(math.pi / 4))
                .threePointArc((0.0, r), (r * math.cos(math.pi / 4), -r * math.sin(math.pi / 4))).lineTo(0.0, -k).close())
        return prof.extrude(-(y1 - y0)).translate((0, y0, 0))       # XZ extrudes along -Y: shift so it spans y0..y1
    drum = tear(R, SAD["post_n"][1] - 1.0, hl).union(tear(R + SAD["lip_dR"], hl, hl + SAD["lip"]))
    pu, pn = SAD["post_u"], SAD["post_n"]
    post = box(pu[0], pu[1], pn[0], pn[1], RIB_ZF + 12.0 - 0.01, SAD["z_c"] + 2.0)
    s_ = drum.translate((0, 0, SAD["z_c"])).union(post)
    return s_.rotate((0, 0, 0), (0, 0, 1), SAD_THETA).translate((SAD_MID[0], SAD_MID[1], 0))


def ribbon_bracket():
    """rev3c fixed anchor of BOTH loops at z RIB_ZF: spine clip (+Y slot x=-175) + a 12 mm shelf over y -86..-60.5 with one slot
    per band; each band is clamped in its slot by a printed wedge strap (2x M3 + captive nuts) - strain relief, no load on any
    connector.  Everything x <= -166 so the carriage tab (x >= -153.5) and both moving runs (x >= -150.25) pass at any z_arm.
    rev3f: the sig static run U-turns over the printed saddle (USB R >= 15); pwr static run U-turns over the shelf (R ~18)."""
    z = RIB_ZF
    b = spine_clip(z + 7.0, 14.0)
    b = b.union(box(-202.0, -166.0, -86.0, -60.5, z, z + 12.0))           # rev3f: -X end -199 -> -202 (pwr fixed run x -198.5..-192.5)
    b = b.union(sig_saddle())
    for k, L in LOOPS.items():
        xf = LOOP_XC - L["R"]; t = L["t"]
        b = b.cut(box(xf - t / 2 - 0.4, xf + t / 2 + 0.4, L["y"][0] - 0.4, L["y"][1] + 0.4, z - 0.1, z + 12.1))
    for x, y in ((-185.5, -64.0), (-174.0, -84.0)):                        # strap screws (sig wedge), either side of the sig slot (rev3f: moved with LOOP_XC, clear of the saddle post)
        b = b.cut(hole_z(z - 0.1, z + 12.1, x, y, spec.M3_CLEAR))
    return b


def estop_bracket():
    """-X face slot (2x M5x10) -> 6 mm wide top bar (z 1097..1103) -> panel facing -Y with the 22.5 mm hole + anti-rotation
    slot; zip-tie slot for the harness strain relief on the top bar.  Everything <= z 1103 (head interface 1105).
    rev3b: e-stop centre z 1082 so the NC block (z >= 1068) is 14 mm over the top block (elec C8)."""
    x, z = ESTOP["x"], ESTOP["z"]
    b = box(-191.0, MX0, -118.0, -102.0, z - 26.0, 1103.0)
    b = b.union(box(-214.0, MX0, -191.0, -102.0, 1097.0, 1103.0))              # 6 mm top bar, 29-38 mm wide (wide, not tall)
    b = b.union(box(MX0 - 0.01, -176.0, -191.0, MY0 - 1.0, 1097.0, 1103.0))
    b = b.union(box(-191.0, -185.0, -150.0, -102.0, 1085.0, 1097.01))           # rib under the bar, beside the NC block
    b = b.union(box(-214.0, -176.0, -191.0, -187.0, z - 24.0, 1103.0))
    b = b.cut(hole_y(-191.1, -186.9, x, z, 22.5))
    b = b.cut(box(-198.0, -192.0, -191.1, -186.9, z + 10.5, z + 12.5))
    b = b.cut(box(-203.0, -199.0, -112.0, -108.0, 1096.9, 1103.1))                 # harness zip-tie slot
    for zz in (z - 14.0, z + 10.0):
        b = b.cut(hole_x(-191.1, MX0 + 0.1, spec.ARM_Y, zz, spec.M5_CLEAR)).cut(hole_x(-191.1, -188.0, spec.ARM_Y, zz, 9.5))
    return b


# ------------------------------------------------------------------ fasteners (heads, for mass / interference)
def fixed_hw():
    H = []
    hx = lambda x, s, y, z, d=8.5, h=5.0: cyl((x, y, z), d, h, (s, 0, 0))
    hy = lambda y, s, x, z, d=8.5, h=5.0: cyl((x, y, z), d, h, (0, s, 0))
    for zz in (80.0, 100.0):
        H.append(hx(-187.0, -1, spec.ARM_Y, zz))
    for y, zz in BF["rail_bolts"]:                                                 # brace_foot -> rail -X face
        H.append(hx(-184.0, -1, y, zz))
    for zz in BT["mast_bolts_z"]:                                                  # brace_top -> mast
        H.append(hy(MY0 - 8.0, -1, -175.0, zz))
    for s_ in (BR_LEN - 8.0, BR_LEN - 22.0):                                       # brace_top cross bolts
        q = _pt(s_); H.append(hx(BT["x"][0] + 3.0, -1, q[1], q[2]))
    H.append(cyl(_pt(-6.0), 8.5, 5.0, tuple(-c for c in BR_U)))                    # brace axial M5 head
    for sgn, y0 in ((1, MY1 + 3.0), (-1, MY0 - 3.0)):                              # foot angles: heads
        for x in (-175.0, -155.0):
            H.append(hy(y0, sgn, x, 125.0, 8.5, 3.0))
    for yb in (-84.0, -137.0):
        H.append(cyl((-165.0, yb, 113.0), 8.5, 3.0, (0, 0, 1)))
    H.append(cyl((CHEEK_FOOT_BOLT[0], CHEEK_FOOT_BOLT[1], 117.0), 8.5, 5.0, (0, 0, 1)))
    for zz in (120.0, 136.0):
        H.append(hx(-191.0, -1, spec.ARM_Y, zz))
    for zz in (122.0, 140.0):
        H.append(hx(-139.0, 1, spec.ARM_Y, zz))
    for zz in STOP_LO["bolts"]:
        H.append(hx(MX1 + 4.0, 1, spec.ARM_Y, zz))
    for zz in LF["bolts_z"]:                                                       # lift_foot -> mast
        H.append(hy(MY0 - 8.0, -1, -175.0, zz))
    for zz in (Z_FLOOR[0] - 7.0, Z_608[0] + 0.5):                                  # top block -> mast
        H.append(hy(MY0 - 8.0, -1, -175.0, zz))
    for zz in (ESTOP["z"] - 14.0, ESTOP["z"] + 10.0):
        H.append(hx(-188.0, -1, spec.ARM_Y, zz))
    for dx in (-MOTOR_HOLE, MOTOR_HOLE):                                           # motor M3x12 heads on the shelf
        for dy in (-MOTOR_HOLE, MOTOR_HOLE):
            H.append(cyl((SX + dx, SY + dy, Z_SHELF[1]), 5.5, 3.0, (0, 0, 1)))
    for x, y in CAP_BOLTS:                                                         # cap M3x16 heads
        H.append(cyl((x, y, Z_CAP[0] + 5.0), 5.5, 3.0, (0, 0, 1)))
    return union_all(H)


# ------------------------------------------------------------------ parts / build
SRC = {
    "mast_2040x1000": "V-slot 2040 x 1000 (bought), 0.85 kg/m",
    "brace_2020": "2020 offcut B (base-reserved 2020x190) used FULL LENGTH ({BRL} mm): 2 drop-in T-nuts in the -X slot at the top, bottom end tapped M5",
    "foot_angle_front": "25x25x3 aluminium angle x 40 mm (shop stock; ~$0, else ~$6 for 1 m at a hardware store), 3x M5x10 + drop-in T-nuts",
    "foot_angle_rear": "25x25x3 aluminium angle x 40 mm (same bar), 3x M5x10 + drop-in T-nuts",
    "eva_washer": "1 mm EVA / craft-foam washer 22 OD x 12 ID with 2 pin holes punched (under the nut flange; spares)",
    "v_wheels": "4x OpenBuilds mini V-wheel (15.23 x 8.8, 5 mm bore, Delrin) - team-owned",
    "wheel_hardware": "4x M5x30 SHCS + DIN125 + nyloc; concentric pair: 6 mm Al spacer + 1 mm shim + 6 mm Al spacer as compression sleeve (4 N*m); eccentric pair: OpenBuilds eccentric spacer + 3 mm Al spacer (or 3x M5 DIN125 steel washers) floating in a dia 12.5 bore (1.5 N*m) - all clamps metal-to-metal",
    "nema17_lift": "MT-1704HS168A (team-owned; 40 mm body) - modelled with vendor/adafruit_324_nema17.step + 6 mm body extension",
    "lead_screw": SCREW_DESC + " 304 SS lead screw, bought 1000 mm, cut to {SL} mm +-2 (no drilling; the collar sets the hang length)",
    "lead_nut": "brass %s flange nut (comes with the screw): flange 22 x 3.5, body 10.2 x 11.5, 4x 3.5 on 16 PCD" % LIFT_SCREW_NAME,
    "capture_pins": "2x M3x25 8.8 SHCS + 4x M3 DIN125 washer + 2x M3 nyloc + 2x 1 mm EVA cushions (5 mm lost motion, set with a 5 mm spacer block)",
    "coupler": "5->8 mm flexible (helical) coupler D19 L25 (bought 2-pack; the other one is the hanging collar; carriage relief clears up to D25) - motor-side set screw on the shaft flat, screw-side on a filed flat, Loctite 243",
    "bearing_608": "608ZZ 8x22x7 (skate / shop stock)",
    "top_hw": "M8 DIN 433 washer 8.4x14x1.6 + hanging COLLAR = 2nd coupler of the 2-pack (8 mm end down, 2 set screws on a filed flat + Loctite 243, paint mark). Fallback: commercial 8 mm shaft collar (~$3) or the old dia 3 cross-pin",
    "top_pad": "5 mm EVA / rubber, dia 30 with dia 12 hole, glued under the rev3c stop boss (2 spares); contact z_arm 966.6, crushed bound 971.6",
    "bearing_608_lower": "608ZZ 8x22x7 (team stock, 2nd one on the lift): takes the upward screw thrust of a lowering stall into the block floor",
    "lower_lock": "M8 DIN 433 washer + 8 mm bore set-screw shaft collar D16 x 8 (BUY ~$2-3; pushed up by hand, set screw on a filed flat + Loctite 243)",
    "nut_switch": "DELETED rev C8 (not fitted). Was: V-15 class roller-lever microswitch (team stock, M3 holes on 22.2), wired COM + NC (closed while the nut is seated), 2x M3x16 countersunk + nuts",
    "nut_switch_lead": "DELETED rev C8 (not fitted). Was: 24 AWG twisted pair ~0.3 m to J5 pins 1-2 at the carriage end (3 zip ties)",
    "flag_hw": "DELETED rev C8 (not fitted). Was: 2x M3x10 SHCS + 2x M3 nyloc (nut_flag to the nut flange, free +-Y holes)",
    "arm_static_sig": "static run of the sig loop: folded J5 16-way ribbon + USB-A extension in the spine channel (foot exit z 140 -> bracket), U-turn over the R 10.75 saddle into the loop",
    "arm_static_pwr": "static run of the pwr loop: J14 4x22 + J12 2x16 + J16 4x18 AWG (elec REV C4.1, both modules) on the clip hooks (mast -X face) from z 160 -> bracket, U-turn into the loop",
    "limit_switch_home": "Pololu #1404 snap-action, 16.3 mm roller lever, wired NC; 2x M2x10 + nuts in +-3 mm slots",
    "foam_stop_low": "1 mm EVA 18 x 18 (same sheet as the nut washer / pin cushions), glued on the stop block",
    "ribbon_fixed_run": "arm umbilical: 10-way 1.27 mm ribbon (arm NEMA 4 + HOME + I2C/3V3/GND) + separate 22 AWG servo pair",
    "ribbon_moving_run": "same ribbon",
    "ribbon_bend": "same ribbon (rolling bend, backed by a 0.3-0.5 mm PETG strip / tape-measure blade)",
    "estop_mast": "NOT FITTED (rev C9, 2026-12-05: no hardware e-stop; stop = software STOP or unplug J1). Was: 22 mm mushroom e-stop with NC block, faces -Y",
    "estop_harness": "NOT FITTED (rev C9: no e-stop, J7 deleted). Was: 22 AWG twisted pair ~1.4 m, NC block -> +Y spine channel -> foot -> J7 (tray)",
    "fasteners_fixed": "M5/M3 heads of the fixed hardware (modelled heads)",
}
OTHER_MASS = {"mast_2040x1000": 0.85, "brace_2020": 0.5 * BR_LEN / 1000, "v_wheels": 4 * 0.006, "wheel_hardware": 4 * 0.014,
              "nema17_lift": 0.28, "lead_screw": math.pi * 4.0 ** 2 * SCREW_L * 7.9e-6 * 0.85, "lead_nut": 0.022,
              "capture_pins": 0.007, "coupler": 0.020, "bearing_608": 0.012, "top_hw": 0.023, "top_pad": 0.001,
              "foot_angle_front": 0.016, "foot_angle_rear": 0.016, "eva_washer": 0.0005,
              "limit_switch_home": 0.003, "foam_stop_low": 0.004, "estop_mast": 0.09, "estop_harness": 0.025,
              "fasteners_fixed": 0.08, "bearing_608_lower": 0.012, "lower_lock": 0.012, "nut_switch": 0.006, "nut_switch_lead": 0.003,
              "flag_hw": 0.003, "arm_static_sig": 0.035, "arm_static_pwr": 0.025}
CARRIAGE = ["carriage_adapter", "v_wheels", "wheel_hardware", "lead_nut", "capture_pins", "eva_washer", "nut_flag", "flag_hw",
            "nut_switch", "nut_switch_lead"]
NUT_MOVES = ["lead_nut", "nut_flag", "flag_hw"]          # follow the nut's lost motion (pose key nut_drop)
ROTATING = ["lead_screw", "coupler"]


def parts(pose=spec.DEFAULT_POSE):
    z = pose["z_arm"]; drop = pose.get("nut_drop", 0.0)
    r = ribbon_parts(z)
    P = [
        ("mast_2040x1000", "bought", mast_extrusion()),
        ("brace_2020", "owned", brace_extrusion()),
        ("v_wheels", "owned", wheels(z)),
        ("wheel_hardware", "owned", wheel_hardware(z)),
        ("nema17_lift", "vendor-model", nema17_lift()),
        ("coupler", "bought", coupler()),
        ("lead_screw", "bought", lead_screw()),
        ("lead_nut", "bought", lead_nut(z, drop)),
        ("capture_pins", "owned", capture_pins(z)),
        ("eva_washer", "owned", eva_washer(z)),
        ("bearing_608", "owned", bearing_608()),
        ("bearing_608_lower", "owned", bearing_608_lower()),
        ("top_hw", "owned", top_hw()),
        ("lower_lock", "bought", lower_lock()),
        ("top_pad", "owned", top_pad()),
        ("nut_flag", "printed", nut_flag(z, drop)),
        ("flag_hw", "owned", flag_hw(z, drop)),
        ("nut_switch", "owned", nut_switch(z, drop)),
        ("nut_switch_lead", "owned", nut_switch_lead(z)),
        ("arm_static_sig", "owned", arm_static_runs()[0]),
        ("arm_static_pwr", "owned", arm_static_runs()[1]),
        ("limit_switch_home", "bought", limit_switch(z)),
        ("foam_stop_low", "bought", box(MX1, -127.0, -119.0, -101.0, STOP_LO["z"][1], STOP_LO["z"][1] + FOAM_LO_T)),
        ("ribbon_fixed_run", "bought", r["fixed"]),
        ("ribbon_moving_run", "bought", r["moving"]),
        ("ribbon_bend", "bought", r["bend"]),
        ("estop_mast", "bought", estop()),
        ("estop_harness", "owned", estop_harness()),
        ("fasteners_fixed", "bought", fixed_hw()),
        ("carriage_adapter", "printed", carriage_adapter(z)),
        ("lift_foot", "printed", lift_foot()),
        ("lift_top_block", "printed", lift_top_block()),
        ("lift_top_cap", "printed", lift_top_cap()),
        ("stop_bottom", "printed", stop_block()),
        ("foot_tie_mx", "printed", foot_tie_mx()),
        ("foot_cheek_px", "printed", foot_cheek_px()),
        ("foot_angle_front", "owned", foot_angle(+1)),
        ("foot_angle_rear", "owned", foot_angle(-1)),
        ("brace_foot", "printed", brace_foot()),
        ("brace_top", "printed", brace_top()),
        ("ribbon_bracket", "printed", ribbon_bracket()),
        ("estop_bracket", "printed", estop_bracket()),
    ]
    for i, zc in enumerate(SPINE_Z):
        P.append((f"spine_clip_{i}", "printed", spine_clip(zc)))
    return P


def colour(name, prov):
    if name.startswith(("mast_2040", "brace_2020", "bearing", "top_hw", "coupler", "foot_angle")):
        return C_ALU
    if name == "lead_screw":
        return cq.Color(0.70, 0.72, 0.75)
    if name == "lead_nut":
        return cq.Color(0.80, 0.62, 0.20)
    if name.startswith(("nema17", "foam", "ribbon", "fasteners", "wheel_hardware", "capture_pins", "top_pad", "flag_hw",
                         "nut_switch", "arm_static", "lower_lock")):
        return C_DARK
    if name.startswith("v_wheels"):
        return cq.Color(0.12, 0.12, 0.14)
    if name.startswith("estop_mast"):
        return cq.Color(0.85, 0.1, 0.1)
    if name == "estop_harness":
        return cq.Color(0.75, 0.15, 0.15)
    if name == "lift_top_cap":
        return cq.Color(0.30, 0.70, 0.62)
    return {"bought": C_BOUGHT, "owned": C_OWNED, "printed": C_PRINTED, "vendor-model": C_DARK}.get(prov, C_DARK)


def build(pose=spec.DEFAULT_POSE, only=None, clip=None, context=False, hide=()):
    a = cq.Assembly(name=NAME)
    for n, prov, wp in parts(pose):
        if (only and not only(n)) or n in hide:
            continue
        if clip is not None:
            bb = wp.val().BoundingBox()
            if bb.zmax < clip[0] or bb.zmin > clip[1]:
                continue
            if bb.zmin < clip[0] - 1 or bb.zmax > clip[1] + 1:
                try:
                    wp = wp.intersect(box(-400, 200, -400, 200, clip[0], clip[1]))
                    if wp.val().Volume() < 1e-3:
                        continue
                except Exception:
                    continue
        a.add(wp, name=f"{NAME}/{n}", color=colour(n, prov))
    if context:
        cz = clip if clip is not None else (0, 2000)
        if cz[0] < 110:
            a.add(placed(vslot("2040", 380.0), rot=[((1, 0, 0), 90)], pos=(-165.0, 190.0, 90.0))
                  .intersect(box(-400, 200, -400, 200, cz[0], cz[1])), name="context/base_side_rail_L", color=cq.Color(0.9, 0.9, 0.9, 0.5))
            a.add(placed(vslot("2020", 310.0), rot=[((0, 1, 0), 90)], pos=(-155.0, -180.0, 100.0))
                  .intersect(box(-400, 200, -400, 200, cz[0], cz[1])), name="context/base_end_rail_B", color=cq.Color(0.9, 0.9, 0.9, 0.5))
    return a


def mrender(assy, png_prefix, views=("iso", "front", "right", "top"), size=(1200, 900), zoom=1.15):
    """common.render with an explicit zoom (the 1 m mast needs < 1.15 in the full iso views so the top is not clipped)."""
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    from common import VIEWS
    for v in views:
        ren = toVTK(assy, tolerance=0.3, angularTolerance=0.3)
        ren.SetBackground(1, 1, 1)
        win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
        cam = ren.GetActiveCamera(); d, up = VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
        if v not in ("iso", "rear_iso"):
            cam.ParallelProjectionOn()
        ren.ResetCamera(); cam.Zoom(zoom)
        win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
        w = vtk.vtkPNGWriter(); w.SetFileName(f"{png_prefix}_{v}.png"); w.SetInputConnection(f.GetOutputPort()); w.Write()


def to_print(wp, rot=()):
    w = placed(wp, rot=rot)
    b = w.val().BoundingBox()
    return w.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


PRINT_ROT = {
    "carriage_adapter": [((0, 1, 0), 90)], "lift_foot": [((1, 0, 0), 90)], "lift_top_block": [((1, 0, 0), 180)],
    "lift_top_cap": [((1, 0, 0), 180)], "stop_bottom": [((0, 1, 0), -90)], "foot_tie_mx": [((1, 0, 0), 90)],
    "foot_cheek_px": [((1, 0, 0), 90)], "brace_foot": [((0, 1, 0), -90)], "brace_top": [((0, 1, 0), -90)],
    "ribbon_bracket": [], "estop_bracket": [((1, 0, 0), -90)], "spine_clip": [], "nut_flag": [((0, 1, 0), 90)],
}
PRINT_NOTES = {
    "carriage_adapter": "arm face (x=-125) on the bed: wheel c'bores open on the bed, sleeve/spacer bores open upward, the 4 arm-nut side-entry slots print as short horizontal tunnels (8 mm bridge); wing pin holes print as short horizontal holes (bridge). Wheel clamps are metal-to-metal (PETG not clamped); arm bolts load the PETG in compression across layers. 6 walls, 40 % gyroid (50 % mass factor). PRINT 2 (one spare).",
    "lift_foot": "-Y face (y=-185) on the bed: shelf, strip, tower, bridge and web all stand on it (no supports); shelf/web bending runs in the layer plane; motor holes are horizontal (dia 22.6 bridges); mast-bolt c'bores are vertical. 6 walls, 40 %.",
    "brace_top": "-X face (x=-205) on the bed: brace pocket and cross-bolt holes print vertical/45 deg (no supports); mast-bolt holes are horizontal dia 5.5 (bridge). 6 walls, 50 %.",
    "lift_top_block": "top face (z=1054) on the bed: upper 608 pocket opens on the bed, floor bridges it (22 mm), stop boss + lower 608 pocket + collar bore print upward with no supports; dia 6 window horizontal. Crash and lowering-stall loads are compression across layers. 6 walls, 60 %.",
    "nut_flag": "rev3d: on its +X end (tongue + arm end faces flat on the bed), tree supports under the anti-rotation lip ends; the -Y spacer piece prints beside it in the same job; 100 % infill (tiny part). PRINT 2 sets (one spare).",
    "lift_top_cap": "top face down; 3 walls, 20 %.",
    "stop_bottom": "mast-side face down", "foot_tie_mx": "y face down, 100 %", "foot_cheek_px": "y face down, 100 %",
    "brace_foot": "-X face (x=-201) down; pocket opens at 45 deg (no supports)", "ribbon_bracket": "rev3f: AS INSTALLED, shelf + clip underside (z 690) on the bed: saddle post and teardrop drum print upward, no supports (~0.6 h)", "estop_bracket": "NOT FITTED, do not print (rev C9: no hardware e-stop). Was: panel face (y=-191) down",
    "spine_clip": "z face down (print 3)",
}


def _printed():
    z = spec.DEFAULT_POSE["z_arm"]
    src = {"carriage_adapter": carriage_adapter(z), "lift_foot": lift_foot(), "lift_top_block": lift_top_block(),
           "lift_top_cap": lift_top_cap(), "stop_bottom": stop_block(), "foot_tie_mx": foot_tie_mx(),
           "foot_cheek_px": foot_cheek_px(), "brace_foot": brace_foot(), "brace_top": brace_top(), "ribbon_bracket": ribbon_bracket(), "estop_bracket": estop_bracket(),
           "spine_clip": spine_clip(SPINE_Z[0]), "nut_flag": nut_flag(z)}
    return {k: to_print(v, PRINT_ROT[k]) for k, v in src.items()}


PRINTED = _printed()
PRINT_QTY = {"spine_clip": 3}
PRINT_SPARES = {"carriage_adapter": 1, "nut_flag": 1}


# ------------------------------------------------------------------ analysis
SEC_2040 = dict(A=315.0, I_strong=4.5e4, I_weak=1.4e4,
                src="catalogue-class 20x40 V-slot: I ~4.5e4 mm4 about the 20 mm axis (bending in X here), ~1.4e4 weak (bending in Y). Verify.")
E_AL = 69000.0
ARM_DESIGN = dict(mass_with_payload_kg=2.13, moment_full_reach_Nm=8.4, moment_spec_Nm=max(8.5, spec.LOAD_REQ["arm_moment_Nm"]),
                  tcp_x_full_reach=564.0,
                  src="rev3d: ONE value everywhere = arm 1.48 + elbow 0.15 (~470 mm) + payload 0.5 = 2.13 kg (plan/actuators.md section 2, same as lift_sim); "
                      "8.4 N*m expected at the carriage (review of rev3c); design case 8.5 N*m (= T8 load; spec LOAD_REQ 7.5). arm_report.json is older than arm.py - CR to the arm owner")
WL_EXP = "expected 8.4 N*m (arm + elbow + payload, full reach)"
WL_DES = "design 8.5 N*m (T8 load; spec LOAD_REQ 7.5)"
# rev3e (ARM MODULE DECISION 2026-11-22): the end effector is a swappable module on the same stage / carriage face.  Moments are
# about the carriage face x -125 (robot_b.carriage_moment convention); masses are what hangs on the 4x M5 face (+ item).
T8_NM = 12.0                                          # rev3f: ONE value everywhere = 1.75 kg at 700 mm (12.0 N*m) - SO-100 loads.md rev 3 section 4
T8_KG, T8_LEVER_M = 1.75, 0.70
T12_KG = 9.0                                          # rev3f: lift bench T1/T2 dummy = 3 x the ~3.0 kg lifted with the SO-100 (was 7.5)
T8_ELBOW_NM, T8_ELBOW_KG = 8.5, 1.25                  # rev3f: first T8 load = the elbow fallback's design case (1.25 kg at 700 mm)
SO100_X12_KG = 0.16                                   # SO-100 URDF 0.81 kg x 0.2 (loads.md: mass x1.2 carried in the headline)
ARM_MODULES = {
    "so100": dict(label="DEFAULT: SO-ARM100 (12 V STS3215) upright on the stage deck", arm_kg=2.25 + SO100_X12_KG, item_kg=0.25, item_design_kg=0.35,
                  cases_Nm={"in-rule 0.25 kg (<= 100 mm deep), x1.2 mass, best shelf pose": 10.7,
                            "in-rule 0.25 kg (<= 100 mm deep), x1.2 mass, worst shelf pose": 11.4,
                            "0.35 kg x1.2 mass (outside the R5 item rule)": 12.1,
                            "design = T8": T8_NM,
                            "fault: outstretched envelope, 0.35 kg (not a verified chain)": 12.35},
                  src="cad/so100/B_final/loads.md rev 3 (R5 cap 0.25 kg front row / 0.05 kg deep row, R8 re-dock -10..+5 mm, mass x1.2): carriage moment <= 11.4 N*m at 0.25 kg, 12.1 at 0.35 kg; section 4 'T8 gate 12 N*m'"),
    "elbow": dict(label="FALLBACK: elbow + forearm + SER0044 gripper (arm.py REV5.1)", arm_kg=1.63, item_kg=0.35, item_design_kg=0.5,
                  cases_Nm={"expected (arm + elbow + 0.5 kg, full reach)": ARM_DESIGN["moment_full_reach_Nm"],
                            "design = T8 first load": T8_ELBOW_NM, "design = T8": T8_NM},
                  src=ARM_DESIGN["src"]),
}
SO100_IN_RULE = "in-rule 0.25 kg (<= 100 mm deep), x1.2 mass, worst shelf pose"


def printed_mass(name, wp):
    return wp.val().Volume() * PETG * INFILL.get(name, INFILL["default"]) / 1000.0


def mass_of(name, prov, wp):
    if prov == "printed":
        return printed_mass(name, wp)
    if name.startswith("ribbon"):
        return 0.0
    return OTHER_MASS[name]


def cog(name, wp):
    if name == "nema17_lift":
        return wp.val().BoundingBox().center
    try:
        return cq.Shape.centerOfMass(wp.val())
    except Exception:
        return wp.val().BoundingBox().center


def carriage_mass_props(z):
    P = {n: (prov, wp) for n, prov, wp in parts(dict(spec.DEFAULT_POSE, z_arm=z))}
    tot = 0.0; mom = [0, 0, 0]; rows = {}
    for n in CARRIAGE:
        prov, wp = P[n]
        m = mass_of(n, prov, wp); c = cog(n, wp)
        rows[n] = round(m, 4); tot += m
        for i, v in enumerate((c.x, c.y, c.z)):
            mom[i] += m * v
    extra = 0.015                                            # arm M5 nuts, ribbon moving half, tab screws
    return tot + extra, [mom[i] / tot for i in range(3)], rows, extra


def screw_analysis(m_car):
    g = 9.81
    lam = math.atan(LEAD / (math.pi * D2_SCREW))
    W = (m_car + ARM_DESIGN["mass_with_payload_kg"]) * g
    W_design, drag = 25.0, 5.0
    rows = []
    for mu in (0.06, 0.088, 0.10, 0.12, 0.15, 0.20):
        phi = math.atan(mu / math.cos(math.radians(15.0)))
        eta = math.tan(lam) / math.tan(lam + phi)
        T = (W_design + drag) * LEAD / 1000.0 / (2 * math.pi * eta)
        T_back = max(0.0, W_design * LEAD / 1000.0 / (2 * math.pi) * (math.tan(lam - phi) / math.tan(lam) if phi < lam else 0.0))
        rows.append(dict(mu=mu, friction_angle_deg=round(math.degrees(phi), 2), self_lock_ratio=round(math.tan(phi) / math.tan(lam), 2),
                         self_locking=phi > lam, efficiency_raise=round(eta, 3), lift_torque_Nm=round(T, 4),
                         backdrive_torque_Nm=round(T_back, 4)))
    hold_per_A = spec.STEPPER["est_holding_Nm"] / spec.STEPPER["rated_A"]   # N*m per A RMS (TMC RMS ~ rated)
    I_set = (0.40, 0.55, 0.60)
    stall = {f"{i:.2f}A": round(2 * math.pi * hold_per_A * i * 0.56 * 0.30 / (LEAD / 1000.0), 0) for i in I_set}
    stall_static = {f"{i:.2f}A": round(2 * math.pi * hold_per_A * i * 0.42 / (LEAD / 1000.0), 0) for i in I_set}
    # whip: pinned-pinned, root dia 5.5
    d_r = 5.5; I = math.pi * d_r ** 4 / 64; A = math.pi * d_r ** 2 / 4
    span = Z_SCREW[1] - 8.0 - (Z_COUP[0] + 12.5)                              # coupler shaft side -> 608 (pin) ~ span
    rho = 7.9e-9                                                              # t/mm3
    n_c = (math.pi / span) ** 2 * math.sqrt(E_ST * I / (rho * A)) / (2 * math.pi) * 60.0
    return dict(
        screw=dict(type=SCREW_DESC + ", 304 SS", d_pitch=D2_SCREW, lead_mm=LEAD, lead_angle_deg=round(math.degrees(lam), 2),
                   length_mm=SCREW_L, z=list(Z_SCREW), axis_xy=[SX, SY],
                   hangs_from="rev3c TOP AXIAL LOCK: upper collar (spare coupler) + M8 washer on the upper 608 (down loads) and a bought D16 collar + M8 washer under the lower 608 (up loads), both 608s seated on the block floor",
                   bottom="5->8 flexible coupler, ~2 mm axial gap to the motor shaft: TORQUE ONLY BY CONSTRUCTION (the screw cannot move axially)"),
        load=dict(carried_kg=round(m_car + ARM_DESIGN["mass_with_payload_kg"], 3), W_N=round(W, 1), design_N=W_design, wheel_drag_N=drag,
                  src=ARM_DESIGN["src"]),
        friction_table=rows,
        self_lock_note=("thread friction alone holds above mu 0.088; the motor detent (10-20 mN*m) + wheel drag (~5 N) are the second barrier (backdrive torque at mu 0.06 is ~2.5 mN*m). Lithium/white grease or dry only; NO PTFE grease / oil."
                        if LIFT_SELF_LOCKING else
                        "NOT self-locking at any mu in the table (lead angle %.1f deg): the screw back-drives. Power-off hold = %s (sim/reports/lift_tr8x8.md: creep 1.3-1.7 mm/s at mu 0.10, a cut while lowering at 48 mm/s stops in < 10 ms). Lithium/white grease or dry only; NO PTFE grease / oil." % (math.degrees(lam), LIFT_HOLD)),
        motor=dict(model=spec.STEPPER["model"], est_hold_Nm_at_rated=spec.STEPPER["est_holding_Nm"], run_current="%s (plan/actuators.md R-L1); T2 = 3 full strokes at 3x load, end error <= 0.1 mm" % LIFT_CURRENT,
                   torque_needed_Nm_worst=max(r["lift_torque_Nm"] for r in rows[1:]),
                   torque_available_Nm_at_0p40A_pullout=round(hold_per_A * 0.40 * 0.56, 3),
                   torque_SF_at_set_current=">= 3.2 by construction ((3W+drag)/(W+drag) x 1.2)"),
        stall_thrust_N_running=stall, stall_thrust_N_static_eta042=stall_static,
        design_crash_force_N=F_BRACKET[1], stall_thrust_bracket_N_at_0p6A=list(F_BRACKET), rated_loop_N=F_RATED,
        speed=dict(ship_mm_s=LIFT_SPEED, stretch_mm_s=None, steps_per_mm=round(1600.0 / LEAD), step_rate_kHz=round(LIFT_SPEED * 1600.0 / LEAD / 1000.0, 1),
                   full_stroke_s=round((Z_SOFT[1] - Z_SOFT[0]) / LIFT_SPEED, 0)),
        whip=dict(model="pinned-pinned, root dia 5.5, steel", span_mm=round(span), first_critical_rpm=round(n_c),
                  rpm_at_ship=round(LIFT_RPM), rpm_600=600, ratio_ship=round(LIFT_RPM / n_c, 2), ratio_600=round(600 / n_c, 2),
                  verdict="%.0f mm/s (%.0f rpm) is < 50 %% of the first critical speed; ship it only (no faster on 12 V: 600 rpm runs out of voltage, sim/reports/lift_tr8x8.md)" % (LIFT_SPEED, LIFT_RPM)),
    )


E_ST = 193000.0
# plan/actuators.md section 2 (rev 3): 0.6 A RMS -> stall thrust bracket 135 N (eta 0.30, rms) .. 317 N (eta 0.50, peak convention);
# every crash / stall loop is rated >= 3 x 317 = 950 N.  Pull-out at 360 rpm (12 mm/s) 0.114 N*m -> 107 N at eta 0.30.
# 2026-11-23: kept at the TR8x2 lead (0.002) on purpose = the conservative envelope for both screws (the TR8x8 stall thrust is
# ~2x lower at the same current); spec keeps the stall loop rated >= 950 N.
F_BRACKET = (round(2 * math.pi * 0.30 * 0.143 / 0.002, 1), round(2 * math.pi * 0.50 * 0.202 / 0.002, 1))
F_RUN_MIN = round(2 * math.pi * 0.30 * 0.114 / 0.002, 1)
F_RATED = 950.0


def module_wheel_loads(m_car, cg_car, spacing_mm=None):
    """rev3e: per-wheel loads for BOTH arm modules at every listed carriage moment, 200 mm pairs (and the old 160 for reference).
    M_y about the nut line = M_face + W_arm x (x_face - x_nut) + carriage own; axial (V-flank) per wheel = M_y / s / 2;
    M_x from the nut offset (y -159 vs loads at y -110) -> radial on one wheel per level = M_x / s."""
    g = 9.81; s = (spacing_mm or WH_PAIR) / 1000.0
    out = {}
    for mod, D in ARM_MODULES.items():
        rows = {}
        for case, M_face in D["cases_Nm"].items():
            m_arm = D["arm_kg"] + D["item_design_kg"]
            M_y = M_face + m_arm * g * (FACE_X - SX) / 1000.0 + m_car * g * (cg_car[0] - SX) / 1000.0
            M_x = (m_car + m_arm) * g * abs(SY - spec.ARM_Y) / 1000.0
            ax = M_y / s / 2.0; rad = M_x / s; comb = math.hypot(ax, rad)
            rows[case] = dict(M_face_Nm=M_face, M_about_nut_line_Nm=round(M_y, 2), per_wheel_axial_N=round(ax, 1),
                              radial_one_wheel_N=round(rad, 1), combined_N=round(comb, 1),
                              guideline_30N="OK" if comb <= spec.LOAD_REQ["max_wheel_load_N"] + 0.05 else "OVER (creep guideline, not strength)",
                              sf_on_30N_creep_guideline=round(spec.LOAD_REQ["max_wheel_load_N"] / comb, 2),
                              sf_static_wheel_bearing_340N=round(340.0 / comb, 1))
        out[mod] = dict(label=D["label"], pair_spacing_mm=round(s * 1000.0), cases=rows, source=D["src"])
    return out


def wheel_loads(m_car, cg_car):
    """Moment about Y (arm out along +X) -> axial (flank) loads on all 4 wheels; moment about X from the nut offset
    (nut at y SY, loads at y ~-110) -> radial loads on one wheel per level."""
    g = 9.81; s = WH_PAIR / 1000.0
    out = {}
    W = (m_car + ARM_DESIGN["mass_with_payload_kg"]) * g
    for tag, M_face in ((WL_EXP, ARM_DESIGN["moment_full_reach_Nm"]), (WL_DES, ARM_DESIGN["moment_spec_Nm"])):
        M_y = M_face + ARM_DESIGN["mass_with_payload_kg"] * g * (FACE_X - SX) / 1000.0 + m_car * g * (cg_car[0] - SX) / 1000.0
        M_x = W * abs(SY - spec.ARM_Y) / 1000.0
        ax = M_y / s / 2.0; rad = M_x / s
        out[tag] = dict(moment_about_nut_line_Nm=round(M_y, 2), moment_about_X_from_nut_offset_Nm=round(M_x, 2),
                        pair_spacing_mm=WH_PAIR, per_wheel_axial_N=round(ax, 1), radial_on_one_wheel_per_level_N=round(rad, 1),
                        combined_N=round(math.hypot(ax, rad), 1), limit_N=spec.LOAD_REQ["max_wheel_load_N"],
                        sf_on_guideline=round(spec.LOAD_REQ["max_wheel_load_N"] / math.hypot(ax, rad), 2))
    out["by_module_200mm"] = module_wheel_loads(m_car, cg_car)
    out["by_module_160mm_reference"] = {k: {c: v["combined_N"] for c, v in d["cases"].items()} for k, d in module_wheel_loads(m_car, cg_car, 160.0).items()}
    t8 = out["by_module_200mm"]["so100"]["cases"]["design = T8"]
    out["T8"] = dict(load="%.2f kg at 700 mm on a dummy bar on the 40x120 M5 pattern = %.1f N*m about the face" % (T8_KG, T8_KG * 9.81 * T8_LEVER_M), moment_Nm=T8_NM,
                     covers="SO-100 in-rule (0.25 kg, x1.2 mass) 10.7-11.4 N*m and 0.35 kg x1.2 12.1 (= T8 within 1 %%); elbow module 8.4-8.5 with margin",
                     proof_load="12 N*m is a PROOF load: %.1f N combined on the most-loaded wheel, ABOVE the 30 N Delrin creep guideline on purpose (10 min hold, not a service load); in service the SO-100 in-rule worst is %.1f N" % (
                         t8["combined_N"], out["by_module_200mm"]["so100"]["cases"][SO100_IN_RULE]["combined_N"]),
                     pass_criteria="droop <= 4 mm at the bar tip, no growth over a 10 min hold; +-3 N sideways at 700 mm <= 3 mm each way, no clunk",
                     two_loads="run 8.5 N*m (1.25 kg, elbow) first, then 12 N*m (1.75 kg, SO-100): see lift.T8_gate")
    return out


def carriage_stiffness():
    """rev3b (guide item 1): pitch (droop) AND yaw of the one-plane V-wheel carriage.  All 4 wheels sit at x = -155, so both
    the arm's gravity moment (about Y, lever = wheel-pair spacing 200 since rev3e) and a sideways TCP load (about Z, lever = the 31.4 mm
    between the two wheel rows) are reacted AXIALLY on the Delrin V-flanks.  Hand estimates - T8 measures the real thing."""
    g = 9.81
    tcp_x = 599.0                                                    # arm decision: uncut 500 spine, TCP ~599 at full reach
    lever_tcp = tcp_x - WH_X                                         # 754 mm from the wheel plane
    y_row = WH_Y[1] - WH_Y[0]                                        # 31.4 mm
    F_side = 1.0
    ax_yaw = F_side * lever_tcp / y_row / 2.0                        # per wheel, 2 wheels per row
    slip = 0.1
    wag = 2 * slip / y_row * lever_tcp
    ax_pitch = T8_NM * 1000.0 / WH_PAIR / 2.0
    droop_per_0p1 = 2 * 0.1 / WH_PAIR * lever_tcp
    return dict(
        pitch=dict(moment_Nm=T8_NM, lever_mm=WH_PAIR, axial_per_wheel_N=round(ax_pitch, 1),
                   tcp_droop_per_0p1mm_flank_give_mm=round(droop_per_0p1, 2),
                   vs_160mm=dict(axial_per_wheel_N_at_T8=round(T8_NM * 1000.0 / 160.0 / 2.0, 1), droop_per_0p1_mm=round(2 * 0.1 / 160.0 * lever_tcp, 2)),
                   axial_path="rev3e: compression-limiter stations - fender washers bear on PETG both sides (0.3-0.8 MPa at 30 N), the sleeve / boss+spacer stack 0.1 mm longer than the PETG"),
        yaw=dict(tcp_x=tcp_x, lever_to_wheel_plane_mm=lever_tcp, wheel_row_spacing_mm=y_row,
                 axial_per_wheel_per_N_at_TCP=round(ax_yaw, 1), amplification=round(lever_tcp / y_row, 1),
                 tcp_wag_per_0p1mm_flank_slip_per_side_mm=round(wag, 1),
                 note="a V-flank resists axial load only while preload > wedge-out force: yaw stiffness depends on eccentric preload, which is now held metal-to-metal (no creep), but it is still a friction/preload-set stiffness"),
        braking=dict(case="0.5 g base braking, arm stowed", per_wheel_axial_N="~30 (review estimate); sill shocks several times that",
                     risk="wobble / Delrin creep, not breakage; the MuJoCo runs model the lift as a rigid slider, so only T8 settles it"),
        verdict="NOT proven by calculation.  ONE gate = bench test T8 on day -7 (before the arm exists, ~25 min) at TWO loads on the 700 mm bar: 1.25 kg (8.5 N*m, elbow) then 1.75 kg (12 N*m, SO-100): droop <= 4 mm and no growth over a 10 min hold each; +-3 N sideways at 700 mm -> <= 3 mm each way, no clunk.  The result picks the module on day 0 (lift.T8_gate).  Sideways marginal -> do NOT tune eccentrics: printed stow fork on the base (base CR).  Plan B is NOT a fallback (47-61 N radial per wheel at 11-12 N*m, 8 fixed parts move).",
        targets=dict(tcp_lateral_stiffness_N_per_mm=">= 1", droop_at_T8_mm="<= 4 at the bar tip at 8.5 and at 12 N*m"))


def plan_b():
    """Fallback carriage if T8 fails (guide): standard OpenBuilds orientation.  Plate on the mast's -Y WIDE face, wheels in
    the +-X NARROW-face slots (y = -110) with axles along Y; arm moment taken RADIALLY in the plate plane."""
    wx = (MX1 + WH_FACE_OFF, MX0 - WH_FACE_OFF)                      # -139.3, -190.7
    g = 9.81; M = T8_NM
    rows = {}
    for sp in (200.0, 240.0):
        rows[f"spacing_{sp:.0f}"] = dict(radial_on_diagonal_wheel_N=round(M * 1000.0 / sp + 1.0, 1),
                                         ok_vs_30N=M * 1000.0 / sp + 1.0 <= 30.0)
    return dict(
        layout=dict(wheel_x=[round(v, 1) for v in wx], wheel_y=spec.ARM_Y, axles="along Y", plate_inner_face_y=round(MY0 - 1.4, 1),
                    plate="12 mm printed PETG or the team's metal gantry plate (if its hole pattern reaches 51.4 mm wheel track) + 6 mm spacer + 1 mm shim",
                    nut="short lug off the same plate (screw 37.6 mm from the plate face), same wing/pins/EVA stack",
                    arm_face="printed L presents the unchanged x = -125 face, 4x M5 on 40x120 (CR-M2 freeze)"),
        wheel_load=rows, yaw_lever_mm=round(wx[0] - wx[1], 1),
        recommended="rev3f: NOT a fallback. At 11-12 N*m plan B puts 47-61 N radial on a wheel (200/240 mm) and moves 8 fixed parts. If T8 fails at 12 N*m: fit the elbow module, or the SO-100 with a stage-reach / item cap (lift.T8_gate). Kept drawn for reference only.",
        conflicts_with_plan_A_fixed_parts="computed in plan_b_conflicts (report); these fixed parts would have to move: see list",
        cost="$0 if the team kit has 4 more mini V-wheels + spacers; else 4 wheels ~$12")


def plan_b_parts(z):
    wx = (MX1 + WH_FACE_OFF, MX0 - WH_FACE_OFF)
    out = []
    for x in wx:
        for dz in WH_DZS:
            out.append(mini_v_wheel_local().rotate((0, 0, 0), (0, 0, 1), 90).translate((x, spec.ARM_Y, z + dz)))
    plate = box(-200.0, -130.0, MY0 - 13.4, MY0 - 1.4, z - 95.0, z + 135.0)
    lug = box(-161.0, -135.0, -178.0, MY0 - 13.4, z + 38.0, z + 50.0).cut(hole_z(z + 37.0, z + 51.0, SX, SY, 12.0))
    ell = box(-130.5, FACE_X, MY0 - 13.4, -84.0, z - 50.0, z + 50.0)            # printed L: plate edge -> x=-125 arm face
    return dict(wheels=union_all(out), plate=plate.union(lug), ell=ell)


def plan_b_conflicts():
    fixed = {n: w for n, _, w in parts(spec.DEFAULT_POSE) if n not in CARRIAGE and not n.startswith(("ribbon", "lead_screw", "coupler"))}
    hits = set()
    for z in (Z_STOP_LO, 450.0, 600.0, 800.0, Z_STOP_HI):
        B = plan_b_parts(z)
        for bn, bw in B.items():
            for fn, fw in fixed.items():
                if fn in ("mast_2040x1000",):
                    continue
                r = interferences([(bn, bw), (fn, fw)])
                if r:
                    hits.add(fn)
    return sorted(hits)


def mast_sway():
    """Rough first bending mode in the drive direction (weak axis, I 1.4e4) with the head on top: cantilever above the
    brace_top anchor (z ~300) with a rigid foot, and from the deck (z 110) as the soft bound.  Hand estimate."""
    I = SEC_2040["I_weak"]; out = {}
    for tag, L in (("anchored_at_brace_top_z300", MZ1 - 300.0), ("soft_bound_from_deck_z110", MZ1 - MZ0)):
        k = 3 * E_AL * I / L ** 3 * 1000.0                          # N/m
        for mt, m in (("head_0.8kg", 0.8), ("head_with_iPhone_1.03kg", 1.03)):
            m_eff = m + 0.2 + 0.24 * 0.85 * L / 1000.0              # head + top block/e-stop + 0.24 x mast mass
            out[f"{tag}/{mt}"] = round(math.sqrt(k / m_eff) / (2 * math.pi), 1)
    return dict(first_mode_Hz=out, note="carriage + arm high on the mast lowers these further (~1 Hz); foot joint compliance lowers the deck-anchored value.",
                gate="no bench test (T9 dropped in rev3d): software ALWAYS waits 0.5 s after the base stops before AprilTag capture; if the camera image still shakes in the T0 demo run, add the +Y strut (base CR)")


def mast_bending(m_car):
    """Mast as a cantilever from the foot (z 110): the carriage couple (M about Y) acts over z 110..z_arm; the screw load
    enters at the top block (W at the nut-line offset)."""
    I = SEC_2040["I_strong"]; g = 9.81
    out = {}
    for z_arm, M_face in ((880.0, ARM_DESIGN["moment_full_reach_Nm"]), (Z_SOFT[1], ARM_DESIGN["moment_full_reach_Nm"]),
                          (Z_STOP_HI_CRUSHED, ARM_DESIGN["moment_spec_Nm"])):
        W = (m_car + ARM_DESIGN["mass_with_payload_kg"]) * g
        M = (M_face + ARM_DESIGN["mass_with_payload_kg"] * g * (FACE_X - AX_X) / 1000.0) * 1000.0   # N*mm about the mast axis
        a = z_arm - MZ0
        slope = M * a / (E_AL * I)
        lever = ARM_DESIGN["tcp_x_full_reach"] - AX_X
        sigma = M / (I / 20.0)
        out[f"z_arm={z_arm:.0f}, M_face={M_face}"] = dict(moment_at_foot_Nm=round(M / 1000, 2), mast_slope_at_carriage_deg=round(math.degrees(slope), 3),
                                                          tcp_drop_from_mast_slope_mm=round(slope * lever, 2),
                                                          mast_bending_stress_MPa=round(sigma, 1), sf_vs_6063T5_yield_145=round(145.0 / sigma, 0),
                                                          axial_load_from_screw_N=round(W, 1))
    return out


def robustness(m_car, sa, wl, mb):
    W = 25.0; F_crash = F_BRACKET[1]; Fr = F_RATED
    wl_spec = wl[WL_DES]; wl_exp = wl[WL_EXP]
    _bm = wl["by_module_200mm"]
    wl_t8 = _bm["so100"]["cases"]["design = T8"]; wl_so = _bm["so100"]["cases"][SO100_IN_RULE]
    wl_el = _bm["elbow"]["cases"]["expected (arm + elbow + 0.5 kg, full reach)"]
    wl_fault = _bm["so100"]["cases"]["fault: outstretched envelope, 0.35 kg (not a verified chain)"]
    A_boss = math.pi / 4 * (30.0 ** 2 - 22.05 ** 2)
    rows = [
        dict(load_path="carriage weight + arm + payload -> wing -> EVA washer -> nut -> screw (tension) -> upper collar set screws -> collar -> M8 washer -> upper 608 -> block floor -> 2x M5 T-nuts -> mast",
             load=f"{W} N static (W = {sa['load']['W_N']} N)", part="upper collar: 2 set screws on a FILED FLAT of the screw + Loctite 243",
             failure_mode="axial slip", safety_factor=round(2 * 900.0 / W, 0), note="rev3d: M3 cup-point set screw ~900 N axial each on a flat (a cup point on Tr crests is NOT a positive key - the groove is ~1 mm wide - so the flat is filed)."),
        dict(load_path="TOP CRASH (lost count, fault-only): nut -> wing -> EVA pad -> stop boss -> floor -> upper 608 -> washer -> upper collar -> screw (closed loop inside the block)",
             load=f"{F_crash} N = top of the 0.6 A stall bracket (rated loop {Fr:.0f} N)", part="upper collar set screws (axial)",
             failure_mode="slip", safety_factor=round(2 * 900.0 / F_crash, 1), note="paint mark collar-to-screw; T3 checks it after the crashes"),
        dict(load_path="top crash", load=f"{F_crash} N", part="upper 608ZZ axial (ISO 76: P0 = 0.5 Fa, C0 = 1.37 kN)", failure_mode="brinelling",
             safety_factor=round(1370.0 / (0.5 * F_crash), 1), note=f"s0 = {1370.0 / (0.5 * Fr):.1f} at the {Fr:.0f} N rating; rule-of-thumb axial limit 0.5 C0 = 685 N gives {685.0 / F_crash:.1f} (serviceability: a brinelled 608 runs rough, it does not let go)"),
        dict(load_path="top crash", load=f"{F_crash} N", part="screw root section (dia 5.5, 23.8 mm2)", failure_mode="tensile yield",
             safety_factor=round(205.0 / (F_crash / 23.8), 0)),
        dict(load_path="top crash", load=f"{F_crash} N", part=f"printed stop boss (dia 30 over the dia 22.05 lower-608 pocket = {A_boss:.0f} mm2) / pad / floor, coaxial compression across layers",
             failure_mode="crushing", safety_factor=round(50.0 / (F_crash / A_boss), 0), note=f"{Fr / A_boss:.1f} MPa at the {Fr:.0f} N rating vs ~50 MPa PETG; 2x M5 T-nuts carry none of it"),
        dict(load_path="top crash", load=f"{F_crash} N", part="brass nut thread", failure_mode="thread shear", safety_factor=">30",
             note="~11 kN capacity, 10 mm engagement"),
        dict(load_path="normal lift / non-coaxial stall (e.g. arm hits a board above while raising)", load=f"{F_crash} N at the nut, 13 mm from the wing root",
             part="carriage wing 12 mm x 44 mm root (bending, layers across the root: printed arm-face down)",
             failure_mode="interlayer peel", safety_factor=round(20.0 / (F_crash * 13.0 / (44.0 * 12.0 ** 2 / 6.0)), 1),
             note="interlayer strength ~20 MPa; gusset under the -Y edge adds margin"),
        dict(load_path="LOWERING STALL (carriage resting on something, nut keeps going; switch failed / overridden): pins pull the carriage down; reaction pushes the screw UP -> lower collar -> M8 washer -> lower 608 -> block floor (compression) -> 2x M5 T-nuts -> mast",
             load=f"{F_crash} N (top of the bracket)", part="2x M5 SLIDE-IN T-nuts of the top block (rev3d; slip ~700 N each at 4 N*m, est.)", failure_mode="slip",
             safety_factor=round(1400.0 / F_crash, 1), note="rev3d: slide-in T-nuts (the mast top is open until the head goes on) bear on both slot lips; drop-in nuts loaded along the slot were the SF 3.15 member. Fault-only (nut switch stops it at ~2-3 mm of separation); paint mark kept"),
        dict(load_path="lowering stall", load=f"{F_crash} N", part="lower collar: 1 set screw (M4 cup point) on a FILED FLAT + Loctite 243", failure_mode="axial slip",
             safety_factor=round(1300.0 / F_crash, 1), note="~1.3 kN for an M4 cup point on a flat; paint mark"),
        dict(load_path="lowering stall", load=f"{F_crash} N", part="lower 608ZZ axial (ISO 76)", failure_mode="brinelling", safety_factor=round(1370.0 / (0.5 * F_crash), 1)),
        dict(load_path="lowering stall", load=f"{F_crash} N", part="block floor under the lower 608 outer ring (dia 22 / dia 13 annulus, compression)", failure_mode="crushing",
             safety_factor=round(50.0 / (F_crash / (math.pi / 4 * (22.0 ** 2 - 13.0 ** 2))), 0)),
        dict(load_path="lowering stall", load=f"{F_crash} N", part="coupler + motor shaft / bearings", failure_mode="axial pull-out (rev3b: SF 0.05-0.12)",
             safety_factor="no axial load path (BY CONSTRUCTION)", note="the screw is axially fixed at the top in both directions; the coupler only transmits torque"),
        dict(load_path="lowering stall", load=f"{F_crash / 2:.0f} N per pin", part="2x M3x25 8.8 capture pins in tension + DIN125 washer on the PETG wing counterbore", failure_mode="pin yield / washer crushing the PETG",
             safety_factor=round(50.0 / (F_crash / 2 / (math.pi / 4 * (7.0 ** 2 - 3.4 ** 2))), 1), note="M3 8.8 proof ~2.9 kN (SF 18); the washer bearing on PETG is the limit"),
        dict(load_path="hanging block on the mast", load=f"{W} N", part="2x M5 slide-in T-nuts (top block)", failure_mode="slip/pull-out",
             safety_factor=round(2 * 700.0 / W, 0), note="T-nut slip ~700 N each at 4 N*m (est.)"),
        dict(load_path="motor torque -> coupler -> screw", load="stall 0.202 N*m (0.6 A, peak convention)", part="helical coupler D19 L25 (~1 N*m)",
             failure_mode="slip / fatigue", safety_factor=round(1.0 / 0.202, 1), note="set screws on the motor-shaft flat / on a filed flat 5 mm from the screw bottom end + Loctite 243, paint mark"),
        dict(load_path="nut switch: roller lever force on the flag tongue", load="< 2 N sideways", part="nut_flag (PETG, 2x M3 clamp to the flange)", failure_mode="bending",
             safety_factor=">50", note="the flag carries no lift load; the switch pocket carries only the lever force"),
        dict(load_path="bottom landing", load="25 N (only the carriage weight for the first ~2 mm: the nut switch stops the lowering; 5 mm lost motion behind it)", part="1 mm EVA + stop block standing on foot_cheek_px",
             failure_mode="none", safety_factor=">20"),
        dict(load_path="BOTTOM STALL, switch failed / overridden (S6): pins pull the carriage onto the stop -> 1 mm EVA -> stop block -> foot_cheek_px upright top (10 x 18 mm, compression) -> cheek foot on the base mast stub; screw thrust UP into the top lock",
             load=f"{F_crash} N", part="stop block / cheek top (PETG, 180 mm2 compression)", failure_mode="crushing",
             safety_factor=round(50.0 / (F_crash / 180.0), 0), note="rev3d: bound z_arm 289 (EVA crushed to zero), interference-checked at 289 with the nut dropped 5 mm; the stop's 2 M5 T-nuts only locate it"),
        dict(load_path="eccentric wheel clamp: nyloc 1.5 N*m -> washer -> 3 mm Al spacer -> eccentric boss end (crescent ~19 mm2)", load="~1.5 kN bolt preload",
             part="aluminium boss / spacer contact", failure_mode="bearing yield (creep-free: no PETG in the clamp)", safety_factor=round(240.0 / (1500.0 / 19.0), 1),
             note="rev3d: 2.5 N*m gave SF 1.8 -> 1.5 N*m on the eccentric pair (clamp 1.5 kN still holds the eccentric: friction torque ~0.9 N*m vs ~0.03 N*m from a 30 N wheel load at 0.8 mm eccentricity); concentric sleeve 4 N*m on 59 mm2 = SF 3.5"),
        dict(load_path="mast foot, drive direction: mast moment -> 2x 25x25x3 Al angle (M5 into mast +-Y slots + rail top) + brace couple",
             load="0.8 kg head at 1.1 m, 0.5 g braking -> ~4.5 N*m at the deck", part="M5 8.8 + drop-in T-nuts (slip ~500 N each)",
             failure_mode="T-nut slip", safety_factor=round(500.0 / (4.5 * 1000.0 / 70.0), 1), note="70 mm effective lever (brace couple ~67 mm); metal angles replace the 5 mm PETG plates"),
        dict(load_path="brace (190 mm 2020): compression -> brace_top block above the brace end -> 2x M5 shear into the mast; tension -> 2 cross bolts (brace -X slot T-nuts)",
             load="~70 N (4.5 N*m / 67 mm lever) x 3 for a bump", part="brace_top PETG + 2x M5 T-nuts", failure_mode="T-nut slip / PETG bearing",
             safety_factor=round(2 * 500.0 / 210.0, 1), note="decoupled from the motor mount (lift_foot has its own 2 M5 at z 338/356)"),
        dict(load_path="arm moment -> 4x M5 (40 x 120, CR-M2 freeze) -> captive M5 nuts in the carriage", load=f"{T8_NM} N*m (T8, both modules); fault 12.35 (SO-100 outstretched)",
             part="M5 8.8 + captive 8 mm AF nut bearing on 6 mm PETG (compression)", failure_mode="nut pull-through",
             safety_factor=round(800.0 / (12.35 * 1000.0 / 120.0 / 2.0), 1), note="pull-through ~800 N per M5 nut on a 6 mm PETG web (est., bench T8 confirms); lever 120 mm; SF at T8 %.1f" % (800.0 / (T8_NM * 1000.0 / 120.0 / 2.0))),
        dict(load_path="arm moment -> carriage body -> V-wheel flanks (rev3e: 200 mm pairs)", load=f"{wl_t8['combined_N']} N per wheel at the T8 PROOF load {T8_NM} N*m (SO-100 in-rule {wl_so['combined_N']} N; elbow {wl_el['combined_N']} N)",
             part="Delrin mini V-wheel (creep guideline 30 N)", failure_mode="creep / flat spot",
             safety_factor=wl_t8["sf_on_30N_creep_guideline"], note="SF on a CREEP guideline, not on fracture (wheel bearing static ~340 N each -> SF %.0f); wheels are the designed wear part, 2 spares; T8 is the gate" % wl_t8["sf_static_wheel_bearing_340N"]),
        dict(load_path="wheel axial load -> station -> carriage body (rev3e compression limiter)", load=f"{wl_fault['per_wheel_axial_N']} N axial (SO-100 fault 12.35 N*m)",
             part="PETG under the M5 x 15 fender (annulus 10.2..15, ~95 mm2) / eccentric pad + floor (~60 mm2)", failure_mode="bearing / creep",
             safety_factor=round(50.0 / (wl_fault["per_wheel_axial_N"] / 60.0), 0), note="no bolt preload on PETG by construction (metal stack 0.1 longer); was: pressed sleeve friction (concentric) and nothing toward +X (eccentric)"),
        dict(load_path="carriage body bending between the upper arm bolts (dz 60) and the upper wheels (dz 120)", load=f"2 x {wl_t8['per_wheel_axial_N']} N at 60 mm",
             part="PETG body 18.6 (x) x 51 (y), solid above dz 70, stress along the layers (arm face on the bed)", failure_mode="bending",
             safety_factor=round(45.0 / (2 * wl_t8["per_wheel_axial_N"] * 60.0 / (51.0 * 18.6 ** 2 / 6.0)), 0), note="in-plane PETG ~45 MPa"),
        dict(load_path="wheel axle", load=f"{wl_spec['combined_N']} N", part="M5x30 8.8 axle, single shear at the sleeve face",
             failure_mode="bending/shear", safety_factor=round(0.6 * 640 * 14.2 / wl_spec["combined_N"], 0)),
        dict(load_path="mast bending (arm moment at the foot)", load=f"{mb[list(mb)[-1]]['moment_at_foot_Nm']} N*m",
             part="2040 extrusion", failure_mode="yield", safety_factor=mb[list(mb)[-1]]["sf_vs_6063T5_yield_145"]),
        dict(load_path="mast e-stop push (30 N at z 1078, a bystander slapping it)", load="30 N, 32 mm lever to the -X face slot",
             part="estop_bracket 2x M5 T-nuts + printed bracket", failure_mode="bracket bending", safety_factor=">5 (est.)",
             note="the robot tips before the bracket fails (~25 N*m vs ~14 N*m restoring) - base bench test T3"),
        dict(load_path="UPWARD crash with the arm extended into a shelf board (worst realistic case)", load=f"{F_crash} N at 0.3-0.6 m lever = 60-120 N*m",
             part="carriage / wheels / mast / tipping", failure_mode="robot tips before parts fail (~85 N at the TCP lifts the base)",
             safety_factor="< 3 (hardware); held by the planner rule (no Z move with reach > 100 mm within 150 mm of a board) + reduced current; T7 go/no-go",
             note="R3 in decision_lift.md - the one load case the hardware alone does not meet"),
    ]
    crash = dict(
        top=dict(speed_mm_s=LIFT_SPEED, rotor_energy_J=0.011, force=f"stall-limited {F_BRACKET[0]:.0f}-{F_BRACKET[1]:.0f} N at 0.6 A (loop rated {F_RATED:.0f} N)",
                 stop=f"pad contact z_arm {Z_STOP_HI}, pad crushed to zero = {Z_STOP_HI_CRUSHED} (bound); sim: see lift.simulation",
                 path="coaxial compression loop inside lift_top_block (wing -> pad -> boss -> floor -> upper 608 -> washer -> upper collar -> screw); no T-nut, coupler or motor-bearing load",
                 verdict="survives indefinitely (bench T3)"),
        bottom=dict(force=f"rev C8 (no nut switch): <= 25 N for the first 5 mm (lost motion), then <= {F_BRACKET[1]:.0f} N stall-limited, screw thrust into the TOP LOCK",
                    stop=f"EVA contact z_arm {Z_STOP_LO}, crushed-to-zero bound {Z_STOP_LO_CRUSHED} (rev3d; was 278 with 20 mm foam)",
                    verdict="survives by construction; nothing touches down to the bound (interference pose hard_stop_low_crushed_z289_nut_dropped_5); carriage re-seats on the next up move"),
        pinch="carriage lowering onto a hand/shelf: <= 25 N (carriage weight) for the first 5 mm, then stall-limited (rev C8: no nut switch, accepted for the demo); planner rule kept: never command > 4 mm below expected contact",
        hang_up="if the carriage hangs on its wheels while lowering, it drops at most 5 mm onto the nut",
        free_fall=("impossible: nut captured (5 mm), screw self-locking (mu > 0.088), detent + drag as second barrier" if LIFT_SELF_LOCKING else
                   "rev C8 (no brake): %s back-drives. E-stop: the lift driver stays powered (always-on bus) and holds, the lift stays homed. Power loss (J1 out / F3 blown): the motor pumps its VM into the TVS (1.5KE22A, ~22 V), which brakes the drop to ~0.2 m/s (sim/lift8/tvs_clamp.py); nut captured (5 mm); catch it by hand" % LIFT_SCREW_NAME),
    )
    return dict(load_paths=rows, hard_stop_crash=crash, min_sf_hardware=3.0,
                carriage_stiffness=carriage_stiffness(),
                summary="Every static strength path SF >= 3 except the upward crash with the arm extended (planner rule + T7). The real carriage risk is STIFFNESS / CREEP, not strength: arm droop and yaw are both reacted axially on the V-flanks. rev3f 200 mm pairs: %.1f N combined per wheel at the T8 proof load %.0f N*m (SO-100 in-rule %.1f N, elbow %.1f N; 160 mm pairs would give %.1f N at T8); ~%.0f N per wheel per 1 N sideways at the TCP. Gate = bench test T8 at 8.5 then 12 N*m on day -7 -> day-0 module choice (lift.T8_gate); plan B is not a fallback." % (wl_t8["combined_N"], T8_NM, wl_so["combined_N"], wl_el["combined_N"], wl["by_module_160mm_reference"]["so100"]["design = T8"], carriage_stiffness()["yaw"]["axial_per_wheel_per_N_at_TCP"]))


def assembly_sequence():
    """rev3d: ONE order, dry-run once; nothing needs the 780 mm screw turned by hand for more than a fraction of a turn."""
    S = []
    def st(title, parts_, fasteners, tool, direction, warnings=(), who="mast builder"):
        S.append(dict(step=len(S) + 1, title=title, parts=parts_, fasteners=fasteners, tool=tool, direction=direction,
                      warnings=list(warnings), who=who))
    up_ss = Z_SCREW[1] - (Z_COLLAR[0] + COLLAR_BORE8 / 2)                  # upper collar set screws from the screw top
    lo_ss = Z_SCREW[1] - (Z_COLLAR_B[0] + L_COLLAR_B / 2)                  # lower collar set screw from the screw top
    cp_ss = (Z_COUP[0] + 12.5 + Z_COUP[1]) / 2 - Z_SCREW[0]                 # coupler screw-side set screw from the screw bottom
    st("MEASURE ON ARRIVAL (before printing carriage_adapter: 7 h, the print most likely to be repeated)", ["coupler", "v_wheels + eccentric spacer"], [],
       "calipers, 10-min test coupon",
       "(1) coupler OD <= 25 (the carriage relief is dia 27: D19 clears by 4 mm, D25 by 1 mm); (2) [rev C8: no V-15 nut switch, nothing to measure]; (3) wheel-centre offset 5.7 mm from the profile face and the eccentric boss length, on the 10-min coupon = cad/out/stl/jigs__mast_wheel_coupon.stl (a 20 mm slice of the real carriage through the lower wheel pair, cad/src/jigs.py): fit 1 concentric + 1 eccentric wheel with the real hardware, slide it onto the mast: preload reachable with the eccentric near mid-travel = print the carriage x2",
       ["these are the only guessed dimensions where a wrong guess costs a reprint - change the CAD number and re-run mast.py, never shim"])
    st("Check, cut and flat the lead screw", ["lead_screw (1000 mm %s)" % LIFT_SCREW_NAME], [],
       "tape measure, TechSpark chop saw / bandsaw (not a hacksaw), file, marker",
       "one turn of the nut = %g mm (lead check), roll on a table (runout <= 0.5 mm); cut to %.0f mm +-2, deburr + chamfer both ends; FILE ONE FLAT (~4 mm wide, down to the thread root, all on the same side) at %.0f mm and %.0f mm from the TOP end (upper / lower collar set screws) and %.0f mm from the BOTTOM end (coupler screw-side set screw)" % (LEAD, SCREW_L, up_ss, lo_ss, cp_ss),
       ["a cup point on the Tr crests is not a key (the groove is ~1 mm wide): the flats are what makes these joints positive", "wipe off filings before the nut ever goes on", "2026-11-23 PREFERRED (team purchase, plan/MECH_BUILD_GUIDE.md): an 8 mm two-piece CLAMP collar (OD <= 19, width <= 10) as the UPPER collar (screw top 0-5 mm above it) and a CLAMP-style 5->8 coupler (D20 x L25): then only the LOWER D16 set-screw collar needs a flat (a clamp collar does not fit the 17 mm boss bore / key window)", "if the set-screw parts are used: assemble the top block dry, mark each flat THROUGH its set-screw hole with a fine marker, take it apart, file there - never measure from the ends"])
    st("Fit the lift motor to lift_foot (bench)", ["nema17_lift", "lift_foot"], ["4x M3x12 SHCS + M3 washers (into the motor's metal threads)"],
       "2.5 mm hex key", "motor from BELOW, face up against the shelf; boss in the dia 22.6 pilot; screws from ABOVE (-Z)",
       ["leave the 4 screws snug, NOT tight (aligned later)", "motor leads exit toward -X; zip-tie them in the 2 comb slots of the rear strip"])
    st("Fit the home switch to lift_foot", ["limit_switch_home (Pololu #1404)"], ["2x M2x10 + M2 nuts (the one allowed M2 exception)"], "1.5 mm hex key + pliers",
       "switch on the +Y face of the tower, lever edge facing +X, roller lowest; screws along +Y through the fixed holes",
       ["wire NC (COM + NC), 24 AWG silicone, solder + heat-shrink, strain relief in the comb", "FIXED holes - nothing to set; homing defines z_arm 297 at the trip"])
    st("Clamp the coupler on the motor shaft", ["coupler"], ["2 set screws (supplied)"], "2 mm hex key",
       "slide down over the shaft (shaft fully home), motor-side set screw on the shaft flat", ["Loctite 243 on the motor-side set screws now"])
    st("Mast foot: two aluminium angles", ["foot_angle_front", "foot_angle_rear", "foot_tie_mx", "foot_cheek_px", "mast_2040x1000 (standing on the side rail)"],
       ["per angle: 2x M5x10 SHCS + drop-in T-nuts into the mast +-Y face slots (x -175/-155, z 125), 1x M5x10 + T-nut into the side-rail top slot (y -84 front / -137 rear)"],
       "4 mm hex key, square", "angles from +Y and -Y, vertical leg on the mast face, horizontal leg on the rail top; with foot_tie_mx (-X) and foot_cheek_px (+X) as in rev3",
       ["cut the angles from 25x25x3 Al bar (40 mm), drill 3x 5.5, deburr", "square the mast to the deck before tightening (4 N*m)"])
    st("Brace: brace_foot + full 190 mm 2020 + brace_top", ["brace_foot", "brace_2020 (190 mm, bottom end tapped M5)", "brace_top"],
       ["brace_foot -> side-rail -X face: 2x M5x12 + T-nuts (z 80/100, y -155)", "brace bottom: 1x M5x25 axial from below into the tapped end",
        "brace top: 2x M5x12 cross bolts from -X into 2 T-nuts in the brace -X slot", "brace_top -> mast -Y face x=-175 slot: 2x M5x10 + T-nuts (z 298/312)"],
       "M5 tap + 4 mm hex key (long)", "brace_foot onto the rail from -X; brace down into its pocket; brace_top over the brace top and against the mast -Y face from -Y",
       ["tighten brace_top to the mast LAST so the brace is neither pushing nor pulling the mast out of plumb", "the brace passes OUTBOARD of the mast -X face (x -199..-179), beside the lift motor"])
    st("Bolt lift_foot (with motor + switch) to the mast", ["lift_foot assembly"],
       ["2x M5x10 SHCS + drop-in T-nuts in the mast -Y face x=-175 slot at z 338 and 356 (deep c'bores)"],
       "4 mm LONG hex key (ball end)", "lift_foot from -Y onto the mast face above brace_top; motor hangs beside the brace",
       ["snug only - tightened after alignment", "this is the ONLY connection of the motor mount: no brace load goes through it"])
    st("Bolt the bottom stop ON the foot cheek", ["stop_bottom", "foam_stop_low (1 mm EVA, 18 x 18)"], ["2x M5x10 SHCS + drop-in T-nuts (mast +X slot, z 160 / 172)"], "4 mm long hex key",
       "tongue into the +X slot, push the block DOWN until it stands on the top of foot_cheek_px (z 150), then tighten; glue the 1 mm EVA square on its top face",
       ["the stop load goes into the cheek in compression - the 2 bolts only locate it", "contact z_arm 290, crushed bound 289: nothing on the carriage reaches the motor screws / coupler"])
    st("Prepare the carriage (bench)", ["carriage_adapter", "v_wheels", "wheel_hardware"],
       ["4 M5 hex nuts SLID IN from the +-Y side faces (2026-11-23 side-entry slots, flats up/down; no press, no glue): push each one in until the 5.5 hole lines up (look through from the arm face; a 4 mm hex key through the hole centres it). They cannot push out the back (arm pattern 4x M5 on 40x120, CR-M2 freeze; check with the shared printed 40x120 gauge)",
        "concentric (-Y) pair, wheels at dz -80 / +120: M5x30 from the wheel side, 6 mm spacer + M5 x 15 x 1.0 fender (replaces the kit's 1 mm shim; on the back face), 6 mm Al spacer pressed into the 10.2 bore as sleeve, M5 x 15 x 1.2 fender + M5 nyloc",
        "eccentric (+Y) pair: M5x30, eccentric spacer hex face onto the printed 0.5 mm pad, boss into the 7.3 x 3.0 seat, 3 mm Al spacer (or 3x M5 DIN125 steel washers) into the 12.5 bore, M5 x 15 x 1.2 fender + nyloc"],
       "4 mm hex key + 8 mm socket + torque screwdriver", "bolts along +X from the wheel side; nylocs in the arm-face counterbores",
       ["concentric nylocs 4 N*m; eccentric nylocs 1.5 N*m - BOTH metal-to-metal, no re-torque schedule", "rev3e: the sleeve / 3 mm spacer stands ~0.1 mm proud of the PETG floor (fingernail): the fender then bears on PETG only under wheel load; if the PETG is proud instead, torque anyway - it settles onto the metal (compression limiter)",
        "the 6 fender washers are team-stock M5 x 15 (same as the arm flange); NOT on the Build18 list"])
    st("[DELETED rev C8: skip] Fit the nut-separation switch into the carriage (bench)", ["nut_switch (V-15 roller lever)", "carriage_adapter", "nut_switch_lead"],
       ["2x M3x16 countersunk from -Y (flush) + 2x M3 nuts on the +Y side"], "2 mm hex key + 5.5 mm spanner, soldering iron",
       "solder the 24 AWG pair to COM + NC FIRST (closed when the roller is free = nut seated; GPIO18 via J5:1-2), heat-shrink; drop the switch into its fixed pocket (lugs toward -X, roller under the tongue path), screws along +Y; route the lead up past the wing's -X edge, over the wing top (outside the dia 30 pad), up the -Y face to dz 80, THROUGH the dia 4.5 Y-hole across the body (rev3e: it no longer goes over the taller carriage top) and down the +Y face to the tab",
       ["TIE the lead flat at 3 points (wing -X edge, wing top corner, -Y face at the Y-hole entry): at pad contact it passes 1.4-2.3 mm from lift_top_block and must not wander into the stop zone",
        "check with a meter: closed with the roller free, open with the roller pushed 1.5 mm"])
    st("[DELETED rev C8: skip] Fit the nut flag to the nut (bench)", ["lead_nut", "nut_flag", "flag_hw"], ["2x M3x10 SHCS (heads UP on the flange) + 2x M3 nyloc under the flag"],
       "2.5 mm hex key + 5.5 mm spanner", "flag (+Y piece: arm, tongue, arc lip) under the flange on the +Y FREE hole with its arc lip hugging the flange edge, the printed -Y spacer under the -Y free hole (the +-X pair is for the capture pins); tongue pointing down, arm toward +X; tighten the nylocs",
       ["the flag only fits one way: lip against the flange OD, arm toward +X; the lip stops it turning about its single M3", "print 2 sets (one spare)"])
    st("Fit the carriage to the mast", ["carriage_adapter assembly"], [], "4 mm hex key + 10 mm spanner (eccentric hex)",
       "slide down onto the mast FROM THE TOP (head not fitted yet) with the eccentrics turned out; set preload: wheels cannot be spun by finger but roll without binding; re-torque the eccentric nylocs to 1.5 N*m; let it rest on the bottom stop",
       ["the arm M5 nuts sit in side-entry slots (2026-11-23): a bolt pushes them against 8 mm of PETG, never out of the back; a strip of tape over the 4 slot mouths keeps them in until the arm is bolted on",
        "the lower +Y eccentric (dz -80) later sits behind the sig ribbon's moving run: push the ribbon aside to reach it",
        "removing the carriage later means taking off the head and the top block: do T8 and the wheel-offset coupon BEFORE the head goes on"])
    st("Top block + screw as ONE bench sub-assembly (top axial lock)", ["lift_top_block", "bearing_608", "bearing_608_lower", "top_hw (M8 washer + upper collar = spare coupler)", "lower_lock (M8 washer + bought D16 collar)", "top_pad", "lead_screw (flats filed)"],
       ["2x M3 nuts into the side slots (for the cap)", "2x M5 SLIDE-IN T-nuts loose on the 2 block M5x10 (block foot)", "upper collar: 2 set screws + Loctite 243", "lower collar: 1 set screw + Loctite 243"], "2 mm hex key",
       "press the upper 608 into the top pocket and the lower 608 into the downward pocket; hold the lower M8 washer + D16 collar in the boss bore from below; push the screw DOWN from the top (top-end flats first) through upper 608, floor, lower 608, washer and collar; drop the upper M8 washer + upper collar (8 mm end down) onto the upper 608, screw top 12 mm inside the collar's 8 mm half (screw top z 1067.6), set screws ON the flat; then push the lower collar UP by hand until the washer touches the lower 608 and tighten its set screw ON the flat; glue the 5 mm EVA pad under the boss LAST (it captures the collar)",
       ["zero axial play is automatic (hand push), nothing to measure; paint-mark both collars to the screw", "the screw now cannot move up or down in the block: the coupler/motor never see axial load"])
    st("Hang the block 30 mm high, screw through the wing", ["top block + screw sub-assembly", "carriage (on the mast)"], [], "a 60 mm spacer block (any offcut), ruler",
       "prop the carriage on the 60 mm spacer on the bottom stop (z_arm ~350); hold the block above the open mast top and lower the screw beside the mast -Y face, its end DOWN THROUGH THE WING HOLE (dia 12); slide the block's 2 slide-in T-nuts into the -Y face x=-175 slot from the top and slide the block down until its top face is 26 mm below the mast top (30 mm above final): the screw end (~z 318) now hangs free 20 mm above the coupler",
       ["block bolts finger-tight so it can still slide", "nothing turned yet"])
    st("Nut on, carriage onto the nut, capture pins", ["eva_washer", "lead_nut + nut_flag", "capture_pins (+ 2 EVA pin cushions)"],
       ["2x M3x25 8.8 SHCS + 4x M3 washers + 2x M3 nyloc + 2x 1 mm EVA cushions (dia 7, punched)"], "2.5 mm hex key + 5.5 mm spanner, 5 mm spacer block, ruler",
       "slide the EVA washer up onto the screw end, then thread the nut on from below (body UP, flange DOWN so the washer rests on the flange; flag under the flange, tongue toward +X); hold the upper collar and spin the nut up until the flange underside is 45 mm above the screw end (~22 turns of the NUT, not the screw); remove the prop and let the carriage down onto the nut (body in the wing hole) - turn the screw a fraction of a turn at the collar to line the 2 free flange holes up with the wing pin holes; pins down (-Z) through the wing c'bores, the EVA washer and the flange; EVA cushion + washer + nyloc on each tail with the 5 mm spacer block between flange and cushion, then remove the block",
       ["pin heads >= 1 mm below the wing top (stop face)", "lost motion = 5 mm (pinch rule uses 4 mm)", "the tongue must sit beside the switch roller, not on it: meter reads CLOSED"])
    st("Slide the block to its final height", ["top block + screw + carriage"], ["2x M5x10 into the slide-in T-nuts"], "4 mm long hex key, ruler",
       "slide the block down the last 30 mm (the carriage rides down on the nut to z_arm ~300); guide the screw end into the coupler's 8 mm bore (flat toward the set screw); block top face 56 mm below the mast top (+-1 mm); bolts snug; screw-side coupler set screw ON the flat, tightened temporarily",
       ["the 56 mm sets the pad contact at z_arm 966.6 +-1 (soft max 960, bound 971.6: margin either way)"])
    st("Align (set once, by procedure - not by print tolerance)", ["whole lift"], [], "4 mm + 2.5 mm hex keys, bench supply at low current",
       "drive to z_arm 960 -> tighten the top-block M5s (4 N*m); drive to z_arm 300 -> tighten the 4 motor screws and the 2 lift_foot M5s; LAST: loosen the screw-side coupler set screw (the top lock holds the screw), check a 1-3 mm gap to the motor shaft through the coupler slots, re-tighten ON the flat with Loctite 243",
       ["the coupler must be neither stretched nor squashed", "turn the screw by hand at 300 and 960: no tight spots"])
    st("Fit the cap", ["lift_top_cap"], ["2x M3x16 SHCS into the captive nuts"], "2.5 mm hex key", "cap down (-Z) over the collar and washer",
       ["paint-mark: top block M5s, motor screws, coupler + collar set screws, every nyloc"])
    st("Check the home trip (no adjustment)", ["limit_switch_home"], [], "ruler", "jog down at 2 mm/s with the switch monitored: it must trip with >= 5 mm between the carriage body and the bottom EVA (fixed holes put it at z_arm 297 +-1)",
       ["the cam over-travels the roller freely below the trip point"])
    st("Route the carriage umbilical (two nested rolling loops)", ["ribbon_bracket", "arm_static_sig", "arm_static_pwr", "ribbon_fixed_run", "ribbon_moving_run", "ribbon_bend"],
       ["sig strap: 2x M3 into the tab captive nuts; bracket wedge strap 2x M3", "pwr: 2 zip ties at the tab, tape-measure blade 13 mm (~520 mm, ends taped)"], "2.5 mm hex key, tape",
       "carriage at z_arm 600. sig: folded J5 ribbon + the USB-A extension (any normal 3.5-4.5 mm cable, female end at J17 on the stage-bracket panel) up the +X half of the spine channel, OVER THE PRINTED SADDLE (ribbon inside, USB outside: USB R >= 15) and down the sig slot, mark 420 + 43 mm (ribbon) of free length to the tab strap, USB taped to the ribbon's outer face; pwr: ONE layer on the 13 mm blade (2026-11-23: J16 / layer 2 is NOT built, the elbow is dropped) - J14 (4x 22) + J12 (2x 16) side by side, one lacing every 60 mm - from the -X face hooks over the bracket (R >= 18) down its slot, 420 + 101 mm to the tab; strap both.  The SO-100 leads stay in the loops for good: the module unplugs only at the stage-bracket panel (J12S / J17 / J18 / J15, elec rev C7)",
       ["jog 300 -> 960 -> 300 watching both bends: no tension at 960, bends stay >= 20 mm from both clamps, nothing touches the screw (>= 70 mm away)", "J14 / J12 / J16 never in the spine channel (>= 10 mm from the ribbon / USB everywhere)", "BEFORE printing ribbon_bracket: mock both loops on the BARE mast with the real blade and the real cables (bench, 20 min): one layer, bands roll without twisting"])
    st("Fit the spine clips (rev C9, 2026-12-05: the e-stop, estop_bracket and estop_harness are NOT FITTED - no hardware e-stop)", ["spine_clip x3", "ribbon_bracket"],
       ["spine clips + ribbon bracket: 1x M5x10 + T-nut each (+Y face x=-175 slot)"],
       "4 mm hex key",
       "spine clips on the +Y face slot; the -X half of the spine channel (the old e-stop pair) stays empty",
       ["stop = software STOP on the order page, or unplug J1 on the tray (rev C9)"])
    st("Bench test T8 - THE carriage gate (2026-11-23: run it on the BARE mast right after 'Fit the carriage', before the screw, top block, head or cables; ~15 min)", ["carriage on the bare mast, resting on a wood block on the bottom stop", "700 mm 2020 dummy bar on the 40x120 M5 pattern", "1.75 kg weight (incl. bar share)", "luggage scale", "ruler + scribe"],
       ["4x M5 into the arm captive nuts"], "3 mm hex key",
       "2026-11-23 (elbow dropped): ONE load, 1.75 kg at 700 mm (12 N*m, SO-100 proof load, ~32 N per wheel): tip droop <= 4 mm, no growth over a 10 min hold; (b) at 1.75 kg pull the tip +-Y at 3 N: <= 3 mm each way, no clunk on reversal",
       ["FAIL -> fit the spare carriage (printed with the first) or re-check the wheel-offset coupon / eccentric preload; a pass on the bare mast means the carriage never has to come off again. Plan B is NOT a fallback",
        "(b) marginal -> do NOT tune eccentrics: printed stow fork on the base that the retracted spine drops into at z_arm 300 (base CR)",
        "12 N*m sits above the 30 N wheel creep guideline by design: hold it 10 min once, never park the bar loaded", "scribe +-3 mm marks for the daily wiggle check"])
    st("Fit the arm module", ["arm module"], ["4x M5 ISO 7380 + fender washers on 40x120 (CR-M2 freeze); nuts are 6 mm behind the face - from the arm side"], "3 mm hex key",
       "arm flange against the x=-125 face, bolts along -X into the captive nuts; umbilical from the carriage tab into the rolling loops (fixed ends on the ribbon bracket at z 690)",
       ["flange must stay within z_arm +-70 so the wheel nylocs at dz -80 / +120 stay reachable (wheel swap in place); same rule for both arm modules (shared stage bracket)", "loops stay on the +Y side, >= 70 mm from the screw", "removal = 4 screws + 1 IDC connector"], who="arm builder + mast builder")
    st("Lift bench tests (rev3d short list, ~1 h total)", ["whole lift"], [], "scale, %.0f kg dummy on the 40x120 M5 pattern, a board" % T12_KG,
       (("T1 self-lock with the REAL grease: %.0f kg dummy (rev3f: 3x the ~3.0 kg the SO-100 module lifts) parked mid-stroke, motor unpowered, 10 min + taps, creep 0; T2 = 0.6 A, 3 full strokes 300-960 at 3x load (%.0f kg), end error <= 0.1 mm; " % (T12_KG, T12_KG))
        if LIFT_SELF_LOCKING else
        ("T1 BRAKE CREEP (the %s back-drives; the coil-short brake holds it): e-stopped (relays de-energised, phases shorted), 3 kg then %.0f kg dummy parked mid-stroke, creep <= 3 mm/s (bench gate < 5 mm/s) or stop, then lower by hand: slow and even; T2 at %.0f mm/s, 3 full strokes 300-960 at 3x load (%.0f kg), end error <= 0.1 mm (run current: %s); " % (LIFT_SCREW_NAME, T12_KG, LIFT_SPEED, T12_KG, LIFT_CURRENT)))
       + "T3 top crash: 1-2 crashes at %.0f mm/s past 960 (service 'lift limit off'), carriage stops <= 971.6 (ruler at the wing), paint marks unchanged; T4: lower onto a board MID-STROKE (z_arm ~600) - 2x with the switch active (trips, force = carriage weight) and 2x with OVERRIDE NUT_SEATED (stalls, collar paint marks + coupler gap unchanged); unplug J5 -> lowering refused; T8 already done" % LIFT_SPEED,
       ["dropped (rev3d): T5 whip above the ship speed (ship %.0f mm/s = %.0f rpm; no faster on 12 V), T6 endurance as a separate test (T2 + the demo runs cover it), T9 sway at 240 fps (software waits 0.5 s before AprilTag capture), T4d 20-descent run" % (LIFT_SPEED, LIFT_RPM),
        "write the run current on the driver (label) and do NOT raise the lift speed above %.0f mm/s (fw cap 50 mm/s): pull-out SF at the ship speed with the SO-100 is in lift.screw.by_module" % LIFT_SPEED, "safety brief: exposed rotating screw (tie back hair, no lanyards), crush zone at the top", "always park at stow before power-off"])
    return S


def print_list():
    out = []
    for n, w in PRINTED.items():
        v = w.val().Volume() / 1000.0
        fill = INFILL.get(n, INFILL["default"])
        hours = 0.25 + v * (0.30 + 0.70 * fill) / 16.0        # A1 PETG ~16 cm3/h effective incl. walls/travel (estimate)
        q = PRINT_QTY.get(n, 1) + PRINT_SPARES.get(n, 0)
        out.append(dict(part=n, qty=PRINT_QTY.get(n, 1), spares=PRINT_SPARES.get(n, 0), material="PETG", infill_mass_factor=fill, volume_cm3=round(v, 1),
                        orientation=PRINT_NOTES.get(n, ""), est_hours_each=round(hours, 1),
                        est_hours_total=round(hours * q, 1),
                        over_6h_guideline=hours > spec.SIMPLICITY_REQ["max_print_hours_per_part"]))
    return out


def joints_json(z0):
    rib = ribbon_parts(z0)
    return dict(
        subsystem=NAME, frame="spec.py global (mm)", exported_pose=spec.DEFAULT_POSE,
        joints=dict(
            z_arm=dict(type="prismatic", axis=[0, 0, 1], origin=[AX_X, AX_Y, 0.0], reference_value=z0,
                       range=[Z_STOP_LO, Z_STOP_HI_CRUSHED], top_pad_contact=Z_STOP_HI,
                       range_note="upper end = top EVA pad crushed to zero (physical bound); the pad is touched at top_pad_contact",
                       software_range=list(Z_SOFT), home_switch_trip=Z_HOME_TRIP,
                       rigid_parts=[f"{NAME}/{n}" for n in CARRIAGE], translate="dz = z_arm - reference_value",
                       stretch_parts=[
                           dict(part=f"{NAME}/ribbon_fixed_run", axis=[0, 0, 1], fixed_end_z=RIB_ZF, moving_end_z_at_ref=rib["zb"],
                                moving_end_follows="z_arm / 2 (rolling loop)"),
                           dict(part=f"{NAME}/ribbon_moving_run", note="rigid with z_arm at its top; its bottom follows the bend (z_arm/2)", top_follows="z_arm", bottom_follows="z_arm / 2")],
                       half_speed_parts=[f"{NAME}/ribbon_bend"],
                       coupled_rotations=[
                           dict(parts=[f"{NAME}/{n}" for n in ROTATING], axis=[0, 0, 1], origin=[SX, SY, 0.0], moves_with="z_arm",
                                deg_per_mm=360.0 / LEAD, note="right-hand %s: +Z carriage motion = screw turning clockwise seen from above (-%.0f deg/mm about +Z); sign cosmetic" % (LIFT_SCREW_NAME, 360.0 / LEAD)),
                           dict(parts=[f"{NAME}/v_wheels"], axis=[1, 0, 0], note="4 wheels at (x -155, y -125.7/-94.3, z_arm -80/+120 (rev3e C1: 200 mm pairs)), each about its own X axis", moves_with="z_arm", deg_per_mm=360.0 / (math.pi * 12.0))],
                       lost_motion=dict(part=f"{NAME}/lead_nut", parts=[f"{NAME}/{n}" for n in NUT_MOVES], note="the nut + nut_flag + flag_hw (EVA washer stays on the wing) can sit up to 5 mm BELOW the seat (carriage resting on something while the screw keeps lowering): pose key nut_drop 0..5; the nut switch roller is pushed from the drop in nut_switch.first_contact_drop_mm", range_mm=[0.0, LOST]),
                       nut_switch=dict(part=f"{NAME}/nut_switch", contacts="COM + NC, closed while seated", **{k: v for k, v in switch_travel().items() if k != "table_drop_mm_vs_push_mm"}),
                       switch=dict(part=f"{NAME}/limit_switch_home", pressed_when=f"z_arm <= {Z_HOME_TRIP}")),
            reach=dict(parts=[], note="arm subsystem"), pan_deg=dict(parts=[], note="head subsystem"),
            tilt_deg=dict(parts=[], note="head subsystem"), grip_open=dict(parts=[], note="arm subsystem"),
        ),
        static_parts=[f"{NAME}/{n}" for n, _, _ in parts(spec.DEFAULT_POSE)
                      if n not in CARRIAGE and n not in ROTATING and not n.startswith("ribbon") and n != "limit_switch_home"]
                     + [f"{NAME}/limit_switch_home (lever moves, body static)"],
        urdf=dict(lift_joint=dict(parent="base_link", child="lift_carriage_link", type="prismatic", axis=[0, 0, 1],
                                  origin_xyz_m=[AX_X / 1000, AX_Y / 1000, 0.0], limit_m=[Z_SOFT[0] / 1000, Z_SOFT[1] / 1000],
                                  velocity_m_s=LIFT_SPEED / 1000.0, velocity_stretch_m_s=0.020, effort_N=170.0,
                                  note="joint value = z_arm in m (arm stage centreline height); arm_joint frame starts at the carriage face x=-0.125")),
        children_on_carriage=dict(note="the arm subsystem's parts ride on the carriage: they translate with z_arm as well", attach_face_x=FACE_X))


def cross_check(poses):
    res = {}
    try:
        import arm as arm_mod
    except Exception as e:
        return {"error": f"arm import failed: {e}"}
    mine = set(CARRIAGE) | {"ribbon_moving_run", "ribbon_bend", "ribbon_fixed_run", "lift_top_block", "lift_top_cap", "lead_screw",
                            "limit_switch_home", "stop_bottom", "foam_stop_low", "ribbon_bracket", "estop_mast", "estop_bracket",
                            "lift_foot", "nema17_lift", "coupler", "top_pad", "lower_lock", "fasteners_fixed", "arm_static_sig", "arm_static_pwr"}
    for k, pose in poses.items():
        try:
            A = [(f"arm/{n}", w) for n, _, w in arm_mod.parts(pose)]
        except Exception as e:
            res[k] = f"arm.parts failed: {e}"; continue
        M = [(f"mast/{n}", w) for n, _, w in parts(pose) if n in mine]
        hits = []
        for na, wa in A:
            for nm, wm in M:
                r = interferences([(na, wa), (nm, wm)])
                if r:
                    hits.append(list(r[0]))
        res[k] = hits
        print("cross", k, hits, flush=True)
    return res


def clearances(pose):
    """Minimum distances for the pairs the decision asked to check."""
    P = {n: w for n, _, w in parts(pose)}
    def d(a, b):
        try:
            return round(P[a].val().distance(P[b].val()), 2)
        except Exception as e:
            return f"err {e}"
    return dict(motor_vs_carriage=d("nema17_lift", "carriage_adapter"), lift_foot_vs_carriage=d("lift_foot", "carriage_adapter"),
                top_block_vs_estop=d("lift_top_block", "estop_mast"), top_block_vs_estop_bracket=d("lift_top_block", "estop_bracket"),
                top_block_vs_carriage=d("lift_top_block", "carriage_adapter"), top_block_vs_wheels=d("lift_top_block", "v_wheels"),
                top_block_vs_wheel_hw=d("lift_top_block", "wheel_hardware"),
                pins_vs_coupler=d("capture_pins", "coupler"), pins_vs_top_pad=d("capture_pins", "top_pad"),
                screw_vs_ribbon=d("lead_screw", "ribbon_moving_run"), wheels_vs_lift_foot=d("v_wheels", "lift_foot"),
                wheel_hw_vs_lift_foot=d("wheel_hardware", "lift_foot"), carriage_vs_coupler=d("carriage_adapter", "coupler"),
                cam_vs_switch=d("carriage_adapter", "limit_switch_home"), carriage_vs_motor_screws=d("carriage_adapter", "fasteners_fixed"),
                nut_switch_vs_fixed_hw=d("nut_switch", "fasteners_fixed"), flag_hw_vs_coupler=d("flag_hw", "coupler"), carriage_vs_stop=d("carriage_adapter", "stop_bottom"), brace_vs_motor=d("brace_2020", "nema17_lift"),
                brace_vs_lift_foot=d("brace_2020", "lift_foot"), brace_top_vs_lift_foot=d("brace_top", "lift_foot"),
                brace_top_vs_motor=d("brace_top", "nema17_lift"), cap_vs_estop=d("lift_top_cap", "estop_mast"),
                brace_top_vs_carriage=d("brace_top", "carriage_adapter"), brace_top_vs_wheel_hw=d("brace_top", "wheel_hardware"),
                coupler_vs_switch=d("coupler", "nut_switch"), flag_vs_carriage=d("nut_flag", "carriage_adapter"), flag_vs_switch=d("nut_flag", "nut_switch"),
                flag_vs_capture_pins=d("nut_flag", "capture_pins"), loops_vs_screw=d("lead_screw", "ribbon_bend"), loops_vs_wheels=d("ribbon_moving_run", "v_wheels"),
                bend_vs_foot_angle=d("ribbon_bend", "foot_angle_front"), tab_vs_bracket=d("carriage_adapter", "ribbon_bracket"),
                fixed_run_vs_tab=d("ribbon_fixed_run", "carriage_adapter"), top_pad_vs_wing=d("top_pad", "carriage_adapter"),
                lower_lock_vs_block=d("lower_lock", "lift_top_block"), switch_lead_vs_top_block=d("nut_switch_lead", "lift_top_block"),
                sig_static_vs_mast=d("arm_static_sig", "mast_2040x1000"), sig_static_vs_pwr_static=d("arm_static_sig", "arm_static_pwr"),
                bracket_vs_moving_runs=d("ribbon_bracket", "ribbon_moving_run"), bracket_vs_carriage=d("ribbon_bracket", "carriage_adapter"),
                pwr_bend_vs_lift_foot=d("ribbon_bend", "lift_foot"), carriage_vs_estop_bracket=d("carriage_adapter", "estop_bracket"))


SKIP_PAIRS = [
    ("mast_2040x1000", "v_wheels", "V-wheel tips ride in the x=-155 slots (V on the slot chamfers; simplified slot)"),
    ("mast_2040x1000", "stop_bottom", "printed tongue in the +X face slot"), ("stop_bottom", "foot_cheek_px", "rev3d: stop block stands on the cheek top (z 150)"),
    ("stop_bottom", "foam_stop_low", "EVA glued on the stop"), ("foam_stop_low", "carriage_adapter", "carriage lands on the 1 mm EVA (crushed to zero in the z 289 bound pose)"),
    ("brace_2020", "brace_foot", "brace end in pocket"), ("brace_2020", "lift_foot", "brace top in pocket"),
    ("v_wheels", "wheel_hardware", "bolt through the wheel bore"), ("carriage_adapter", "wheel_hardware", "sleeve / eccentric boss / bolt in the carriage"),
    ("nema17_lift", "coupler", "motor shaft in the coupler bore"), ("lead_screw", "coupler", "screw end in the coupler bore"),
    ("lead_screw", "lead_nut", "screw in the nut thread"),
    ("lead_screw", "bearing_608", "screw in the bearing bore"), ("lift_top_block", "bearing_608", "608 in its pocket"),
    ("nema17_lift", "lift_foot", "22 mm boss in the shelf pilot / motor face on the shelf"),
    ("lift_foot", "fasteners_fixed", "screw heads in c'bores"), ("lift_top_block", "fasteners_fixed", "screw heads in c'bores"),
    ("lift_top_cap", "fasteners_fixed", "cap screw heads"), ("limit_switch_home", "lift_foot", "switch on its tower"),
    ("carriage_adapter", "limit_switch_home", "cam presses the roller (z_arm <= trip)"),
    ("carriage_adapter", "capture_pins", "pin heads in the wing c'bores"), ("carriage_adapter", "lead_nut", "nut body in the wing hole"),
    ("lead_nut", "capture_pins", "pins through the flange holes"),
    ("top_pad", "lift_top_block", "pad glued under the floor"), ("estop_mast", "estop_bracket", "e-stop in its panel hole"),
    ("estop_harness", "estop_mast", "harness leaves the NC block"), ("estop_harness", "estop_bracket", "harness tied to the top bar"),
    ("estop_harness", "spine_clip_0", "harness in the clip channel"), ("estop_harness", "spine_clip_1", "harness in the clip channel"),
    ("estop_harness", "spine_clip_2", "harness in the clip channel"), ("estop_harness", "ribbon_bracket", "harness in the clip channel"),
    ("lead_screw", "top_hw", "screw in the collar's 8 mm bore"), ("capture_pins", "eva_washer", "pins through the EVA washer"),
    ("carriage_adapter", "eva_washer", "EVA washer pressed under the wing"), ("lead_nut", "eva_washer", "EVA washer on the flange"),
    ("brace_2020", "brace_top", "brace end in its pocket"), ("brace_2020", "fasteners_fixed", "cross / axial bolts into the brace"),
    ("brace_foot", "fasteners_fixed", "screw heads in c'bores"), ("brace_top", "fasteners_fixed", "screw heads in c'bores"),
    ("lead_screw", "bearing_608_lower", "screw in the bearing bore"), ("lift_top_block", "bearing_608_lower", "608 in its downward pocket"),
    ("lead_screw", "lower_lock", "screw in the collar / washer bore"),
    ("nut_flag", "flag_hw", "M3 through the flag"), ("lead_nut", "flag_hw", "M3 through the free flange holes"),
    ("eva_washer", "flag_hw", "M3 through the EVA washer"), ("carriage_adapter", "flag_hw", "M3 heads in the wing recesses (seated)"),
    ("lead_nut", "nut_flag", "flag clamped under the flange"),
    ("carriage_adapter", "nut_switch", "switch body in its fixed pocket"), ("carriage_adapter", "nut_switch_lead", "lead tied to the carriage"),
    ("nut_switch", "nut_switch_lead", "lead soldered to the lugs"),
    ("arm_static_sig", "spine_clip_0", "static run in the clip channel"), ("arm_static_sig", "spine_clip_1", "static run in the clip channel"),
    ("arm_static_sig", "spine_clip_2", "static run in the clip channel"), ("arm_static_sig", "ribbon_bracket", "static run in the bracket channel / clamp"),
    ("arm_static_pwr", "ribbon_bracket", "static run over / in the bracket clamp"),
    ("arm_static_sig", "ribbon_fixed_run", "static run continues into the fixed run"), ("arm_static_pwr", "ribbon_fixed_run", "static run continues into the fixed run"),
    ("ribbon_fixed_run", "ribbon_bracket", "bands clamped in the bracket slots"), ("ribbon_moving_run", "carriage_adapter", "bands strapped to the tab"),
    ("arm_static_sig", "arm_static_pwr", "both U-turns end in the bracket (cable-to-cable)"),
]



# ------------------------------------------------------------------ rev3c: lift mechanism simulation (1-D, time-stepped)
SIM = dict(m_kg=2.53, drag_N=5.0, k_seat=(1.3e6, 0.6e-3, 2.0e7), k_pin=1.0e7, A_pad_mm2=math.pi / 4 * (30.0 ** 2 - 12.0 ** 2),
           A_foam_mm2=18.0 * 18.0, k_obs=1.0e5, zeta=0.3, debounce_s=0.025, a_mm_s2=100.0,
           src="m 2.53 kg = carriage + adapter 0.40 + arm 1.48 + elbow 0.15 + payload 0.5 (plan/actuators.md section 2); drag 5 N Coulomb; "
               "seat = 1 mm EVA washer (1.3 N/um to 0.6 mm, then PETG 20 N/um); pins: 1 mm EVA cushion, same law as the seat; top pad 5 mm EVA E 1-5 MPa on 593 mm2 "
               "(densifies above 60 % strain); bottom pad 1 mm EVA E 1 MPa on 18x18 then the printed stop (rev3d); shelf board / arm 100 N/mm; contact damping zeta 0.3")


def _sim(z0, target, F_ceil, t_end, dt=2e-5, switch=True, z_obs=None, obs_above=False, E_pad=2.0e6, base_acc=None, v=LIFT_SPEED,
         second_target=None, record_drop_over=None):
    g = 9.81; m = SIM["m_kg"]
    zc = z0 / 1000.0; vc = 0.0; zth = z0 / 1000.0                         # carriage, motor/nut seat position (m)
    k1, knee, k2 = SIM["k_seat"]; kp = SIM["k_pin"]
    A_pad = SIM["A_pad_mm2"] * 1e-6; k_pad = E_pad * A_pad / (PAD_T / 1000.0); pad_knee = 0.6 * PAD_T / 1000.0
    k_foam = 1.0e6 * SIM["A_foam_mm2"] * 1e-6 / (FOAM_LO_T / 1000.0); foam_knee = 0.6 * FOAM_LO_T / 1000.0
    zpad = Z_STOP_HI / 1000.0; zlo = Z_STOP_LO / 1000.0; lost = LOST / 1000.0
    d_op = (switch_travel()["full_press_drop_mm"] or LOST) / 1000.0
    c_of = lambda k: 2 * SIM["zeta"] * math.sqrt(k * m)
    tgt = target / 1000.0; vmax = v / 1000.0; acc = SIM["a_mm_s2"] / 1000.0
    vcmd = 0.0; stopped_by_switch = None; sw_timer = 0.0; lost_steps = 0.0
    R = dict(z_max=zc, z_min=zc, F_seat_max=0.0, F_pin_max=0.0, F_pad_max=0.0, F_obs_max=0.0, F_foam_max=0.0, drop_max=0.0,
             seat_min_N=1e9, F_drive_max=0.0, t_drop_over=0.0)
    t = 0.0; t_contact = None
    while t < t_end:
        ab = base_acc(t) if base_acc else 0.0
        # motor command: trapezoid toward tgt (stops on a switch trip)
        if stopped_by_switch is None:
            d = tgt - zth; sgn = 1.0 if d > 0 else -1.0
            vstop = math.sqrt(max(0.0, 2 * acc * abs(d)))
            vdes = sgn * min(vmax, vstop) if abs(d) > 1e-7 else 0.0
            vcmd += max(-acc * dt, min(acc * dt, vdes - vcmd))
        else:
            vcmd = 0.0
            if second_target is not None and t > stopped_by_switch + 0.5:
                tgt = second_target / 1000.0; stopped_by_switch = None; second_target = None
        # nut-carriage interface (force ON the carriage, + up)
        sep = zc - zth                                                          # > 0: nut below its seat (drop)
        if sep < 0:
            pen = -sep
            F_sn = (k1 * pen if pen < knee else k1 * knee + k2 * (pen - knee)) - c_of(k1) * vc * (1 if vc < 0 else 0.3)
            F_sn = max(F_sn, 0.0)
        elif sep > lost:                                                        # rev3c: 1 mm EVA cushion on each pin
            pen = sep - lost
            F_sn = -(k1 * pen if pen < knee else k1 * knee + k2 * (pen - knee)) - c_of(k1) * max(vc, 0.0)
            F_sn = min(F_sn, 0.0)
        else:
            F_sn = 0.0
        # stall: the nut cannot deliver more than F_ceil against its motion (powered stepper = position source: the screw is
        # never back-driven while VM is on; the TR8x8 back-drives only with VM off, held then by the coil-short brake)
        dz = vcmd * dt
        if (dz > 0 and F_sn >= F_ceil) or (dz < 0 and -F_sn >= F_ceil):
            lost_steps += abs(dz); dz = 0.0
        zth += dz
        F = F_sn - m * (g + ab) - SIM["drag_N"] * math.tanh(vc / 0.001)
        if zc > zpad:
            dpz = zc - zpad
            Fp = k_pad * dpz if dpz < pad_knee else k_pad * pad_knee + 2.0e7 * (dpz - pad_knee)
            Fp = max(0.0, Fp + c_of(k_pad) * vc)
            F -= Fp; R["F_pad_max"] = max(R["F_pad_max"], Fp)
        if zc < zlo:
            dl = zlo - zc
            Ff = k_foam * dl if dl < foam_knee else k_foam * foam_knee + 2.0e7 * (dl - foam_knee)
            Ff = max(0.0, Ff - c_of(k_foam) * vc)
            F += Ff; R["F_foam_max"] = max(R["F_foam_max"], Ff)
        if z_obs is not None:
            zo = z_obs / 1000.0
            if (not obs_above and zc < zo) or (obs_above and zc > zo):
                pen = (zo - zc) if not obs_above else (zc - zo)
                Fo = max(0.0, SIM["k_obs"] * pen - c_of(SIM["k_obs"]) * vc * (1 if not obs_above else -1))
                F += Fo if not obs_above else -Fo
                R["F_obs_max"] = max(R["F_obs_max"], Fo)
                if t_contact is None:
                    t_contact = t
        vc += F / m * dt; zc += vc * dt; t += dt
        drop = zc - zth
        if switch and stopped_by_switch is None and vcmd < 0:
            sw_timer = sw_timer + dt if drop >= d_op else 0.0
            if sw_timer >= SIM["debounce_s"]:
                stopped_by_switch = t
        if record_drop_over is not None and drop >= record_drop_over / 1000.0:
            R["t_drop_over"] += dt
        R["z_max"] = max(R["z_max"], zc); R["z_min"] = min(R["z_min"], zc)
        R["F_seat_max"] = max(R["F_seat_max"], F_sn); R["F_pin_max"] = max(R["F_pin_max"], -F_sn)
        R["drop_max"] = max(R["drop_max"], drop)
        if abs(vcmd) < 1e-9 and t > 0.05:
            R["seat_min_N"] = min(R["seat_min_N"], F_sn)
    out = {k: (round(v * 1000.0, 2) if k in ("z_max", "z_min", "drop_max") else round(v, 3) if k == "t_drop_over" else round(v, 1)) for k, v in R.items()}
    out.update(lost_motion_steps_mm=round(lost_steps * 1000.0, 2), z_final=round(zc * 1000.0, 2), nut_final=round(zth * 1000.0, 2),
               switch_trip_t_s=None if stopped_by_switch is None else round(stopped_by_switch, 3),
               t_contact_s=None if t_contact is None else round(t_contact, 3))
    if out["seat_min_N"] > 1e8:
        out["seat_min_N"] = None
    return out


def lift_sim():
    """Time-stepped 1-D model of the lift mechanism (semi-implicit Euler).  The stepper is a position source with a thrust
    ceiling (steps are lost above it); the powered screw is never back-driven (TR8x8 power-off = coil-short brake, not modelled here); the carriage sits on the gravity-seated nut
    (1 mm EVA seat) with 5 mm lost motion to the capture pins; the top EVA pad on the stop boss, the 20 mm bottom foam, an optional
    shelf board, V-wheel Coulomb drag and the nut switch (trip at the full-press drop, 25 ms debounce, lowering only) are modelled.
    Screw axial force = nut force: downward -> upper 608 / collar, upward -> TOP LOCK (lower 608 / collar); the coupler never sees it."""
    Fhi, Flo = F_BRACKET[1], F_BRACKET[0]
    hs = lambda A, t0, T: (lambda t: A * 9.81 * math.sin(math.pi * (t - t0) / T) if t0 <= t <= t0 + T else 0.0)
    shocks = [hs(+1.5, 0.30, 0.02), hs(-1.5, 0.60, 0.02), hs(-3.0, 0.90, 0.02), hs(+3.0, 1.20, 0.02), hs(-1.0, 1.50, 0.10)]
    sc = {}
    r = _sim(300.0, Z_SOFT[1], F_RUN_MIN, (Z_SOFT[1] - 300.0) / LIFT_SPEED + 1.5, dt=2e-4)
    r["thrust_SF"] = round(F_RUN_MIN / r["F_seat_max"], 2)
    r["verdict"] = "PASS" if r["lost_motion_steps_mm"] == 0.0 and r["thrust_SF"] >= 3.0 else "FAIL"
    sc["S1_full_stroke_300_to_960_at_12mm_s_0p6A_low_bracket"] = dict(ceiling_N=F_RUN_MIN, **r,
        criterion="no lost steps; ceiling / peak seat force >= 3 (pull-out at 360 rpm, eta 0.30)")
    for E in (1.0e6, 5.0e6):
        r = _sim(950.0, 990.0, Fhi, 4.0, E_pad=E)
        r["verdict"] = "PASS" if r["z_max"] <= Z_STOP_HI_CRUSHED and r["F_pad_max"] <= F_RATED else "FAIL"
        sc[f"S2_top_crash_lost_count_E{E / 1e6:.0f}MPa"] = dict(ceiling_N=Fhi, **r,
            criterion=f"carriage z_max <= {Z_STOP_HI_CRUSHED} (arm never reaches the cap); pad/loop force <= {F_RATED:.0f} N rating")
    r = _sim(650.0, 560.0, Fhi, 10.0, z_obs=600.0)
    r["verdict"] = "PASS" if r["switch_trip_t_s"] and r["F_pin_max"] == 0.0 and r["F_obs_max"] <= 1.5 * SIM["m_kg"] * 9.81 + 5 else "FAIL"
    sc["S3_lower_onto_shelf_board_switch_active"] = dict(ceiling_N=Fhi, **r,
        criterion="switch trips before the pins engage; force on the board <= carriage weight x 1.5 (no stall pinch)")
    r = _sim(650.0, 560.0, Fhi, 10.0, z_obs=600.0, switch=False)
    r["screw_upward_thrust_into_top_lock_N"] = r["F_pin_max"]; r["coupler_axial_N"] = 0.0
    r["dynamic_SF_vs_rated_loop"] = round(F_RATED / r["F_pin_max"], 2); r["SF_top_block_Tnut_slip"] = round(1400.0 / r["F_pin_max"], 2)
    r["verdict"] = "PASS (structure)" if r["F_pin_max"] <= F_RATED / 2.0 else "FAIL"
    sc["S4_lower_onto_shelf_board_switch_FAILED"] = dict(ceiling_N=Fhi, **r,
        criterion=f"double fault: screw thrust goes to the top lock with dynamic SF >= 2 on the {F_RATED:.0f} N rating; coupler/motor axial = 0 by construction; the board / arm see the stall pinch -> switch + planner rule")
    r = _sim(315.0, 270.0, Fhi, 8.0)
    r["verdict"] = "PASS" if r["switch_trip_t_s"] and r["F_pin_max"] == 0.0 else "FAIL"
    sc["S5_bottom_landing_lost_count_switch_active"] = dict(ceiling_N=Fhi, **r, criterion="switch trips on the foam before the pins engage")
    r = _sim(315.0, 270.0, Fhi, 8.0, switch=False)
    r["dynamic_SF_vs_rated_loop"] = round(F_RATED / r["F_pin_max"], 2); r["SF_top_block_Tnut_slip"] = round(1400.0 / r["F_pin_max"], 2)
    r["verdict"] = "PASS (structure)" if r["F_pin_max"] <= F_RATED / 2.0 and r["z_min"] >= Z_STOP_LO_CRUSHED - 0.05 else "FAIL"
    sc["S6_bottom_landing_switch_FAILED"] = dict(ceiling_N=Fhi, **r, criterion=f"pins pull the carriage onto the bottom stop; z_min >= {Z_STOP_LO_CRUSHED} (bound, interference-checked in CAD); screw thrust into the top lock with dynamic SF >= 2 on the rating")
    d_first = switch_travel()["first_contact_drop_mm"] or LOST
    r = _sim(600.0, 600.0, Fhi, 2.0, base_acc=lambda t: sum(f(t) for f in shocks), record_drop_over=d_first)
    r["verdict"] = "PASS" if max(r["F_seat_max"], r["F_pin_max"]) <= F_RATED / 2.0 else "FAIL"
    sc["S7_travel_shocks_parked_z600_synthetic"] = dict(base_pulses="half-sine 20 ms: +1.5 g, -1.5 g, -3 g, +3 g; 100 ms -1 g",
        **r, switch_first_contact_drop_mm=d_first,
        criterion="seat re-landing / pin-cushion impact <= rating / 2 (dynamic SF >= 2); the switch may chatter while parked - firmware acts on it only during LOWERING moves (R-L3)")
    # S9: the robot-level MuJoCo runs (plan/robustness_power_data/sim_autocart/*/timeseries.csv, 10 ms samples) replayed on this model:
    # the carriage's vertical load there = m_c (g + a_z), so a_z(t) = F_lift(t) / m_c - g with m_c from the settled median.
    base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "plan", "robustness_power_data", "sim_autocart")
    replay = {}
    for name in ("threshold_13mm_yaw15", "threshold_13mm_yaw30", "threshold_13mm_fast", "lip_6mm_yaw30", "lip_6mm_fast",
                 "elevator_enter", "elevator_enter_fast", "elevator_exit", "drive_estop_raised", "turn_high_reach"):
        f = os.path.join(base, name, "timeseries.csv")
        if not os.path.exists(f):
            continue
        import csv
        rows = [(float(x["t"]), float(x["lift_joint_force"])) for x in csv.DictReader(open(f))]
        rows = [x for x in rows if x[0] > 0.5]
        med = sorted(b for a, b in rows)[len(rows) // 2]
        ts = [a for a, b in rows]; az = [b / (med / 9.81) - 9.81 for a, b in rows]
        def acc(t, ts=ts, az=az, t0=ts[0]):
            t += t0
            if t <= ts[0] or t >= ts[-1]:
                return 0.0
            i = min(len(ts) - 2, max(0, int((t - ts[0]) / (ts[1] - ts[0]))))
            u = (t - ts[i]) / (ts[i + 1] - ts[i])
            return az[i] * (1 - u) + az[i + 1] * u
        rr = _sim(600.0, 600.0, Fhi, ts[-1] - ts[0], dt=5e-5, base_acc=acc, record_drop_over=d_first)
        replay[name] = dict(a_z_min_g=round(min(az) / 9.81, 2), a_z_max_g=round(max(az) / 9.81, 2), drop_max_mm=rr["drop_max"],
                            time_above_switch_first_contact_s=rr["t_drop_over"], seat_max_N=rr["F_seat_max"], pin_max_N=rr["F_pin_max"],
                            pins_touched=rr["drop_max"] >= LOST, dynamic_SF=round(F_RATED / max(rr["F_seat_max"], rr["F_pin_max"], 1.0), 2),
                            verdict="PASS" if max(rr["F_seat_max"], rr["F_pin_max"]) <= F_RATED / 2.0 else "FAIL")
    if replay:
        sc["S9_robot_sim_replay_parked_carriage"] = dict(source="plan/robustness_power_data/sim_autocart/*/timeseries.csv (MuJoCo 3.3.7 robot runs, rigid tyres, 10 ms samples)",
            runs=replay, verdict="PASS" if all(v["verdict"] == "PASS" for v in replay.values()) else "FAIL",
            criterion="re-landing on the seat and any pin (cushion) impact <= rating / 2 (dynamic SF >= 2) in every recorded crossing; yaw-30 crossings are outside the approach rule (<= 15 deg) and still pass; the nut switch may chatter while parked (ignored outside lowering moves)")
    r = _sim(650.0, 720.0, Fhi, 8.0, z_obs=700.0, obs_above=True)
    r["verdict"] = "KNOWN LIMIT (planner rule)"
    sc["S8_raise_into_board_above_arm_extended"] = dict(ceiling_N=Fhi, **r,
        criterion="the stall pushes the board with up to the bracket: held by the planner rule (no Z move with reach > 100 mm within 150 mm of a board) - unchanged open item")
    return dict(model=SIM["src"], method="semi-implicit Euler, dt 20 us (S1 200 us), contact damping zeta 0.3", scenarios=sc,
                summary=dict(all_pass=all(str(v["verdict"]).startswith(("PASS", "KNOWN")) for v in sc.values())))


def cable_checks():
    """WIRING requirement: every moving cable routed as 3-D geometry and its length checked over the full lift range."""
    zs = [Z_STOP_LO, Z_SOFT[0], 450.0, 600.0, 800.0, Z_SOFT[1], Z_STOP_HI, Z_STOP_HI_CRUSHED]
    rows = [loop_geometry(z) for z in zs]
    lengths = {}
    for k, L in LOOPS.items():
        for c in L["cables"]:
            v = [r["loops"][k]["cable_lengths_mm"][c] for r in rows]
            lengths[c] = dict(loop_length_mm=v[0], spread_over_range_mm=round(max(v) - min(v), 6), bend_radius_mm=L["cables"][c])
    min_fixed = min(r["fixed_run"] for r in rows); min_moving = min(r["moving_run"] for r in rows)
    lowest_bend = min(r["loops"]["pwr"]["bend_bottom_z"] for r in rows)
    sep = (LOOPS["pwr"]["R"] - LOOPS["pwr"]["t"] / 2) - (LOOPS["sig"]["R"] + LOOPS["sig"]["t"] / 2)
    sig_turn_len = sum(math.dist(ARM_STATIC_SIG_TURN[i], ARM_STATIC_SIG_TURN[i + 1]) for i in range(len(ARM_STATIC_SIG_TURN) - 1))
    pwr_turn_R = math.dist(ARM_STATIC_PWR[1][:2], ARM_STATIC_PWR[-1][:2]) / 2
    static = {"sig (J5 ribbon + USB extension)": round((ARM_STATIC_SIG["z"][1] - 4.0 - ARM_STATIC_SIG["z"][0]) + sig_turn_len + 15.0, 0),
              "pwr (J14 + J12 + J16)": round(sum(math.dist(ARM_STATIC_PWR[i], ARM_STATIC_PWR[i + 1]) for i in range(len(ARM_STATIC_PWR) - 1)), 0)}
    total = {"J5 ribbon (foot exit z 140 -> tab)": round(static["sig (J5 ribbon + USB extension)"] + lengths["J5 ribbon 16-way"]["loop_length_mm"], 0),
             "USB-A extension (foot exit z 140 -> tab)": round(static["sig (J5 ribbon + USB extension)"] + lengths["USB-A extension (J17)"]["loop_length_mm"], 0)}
    for c in LOOPS["pwr"]["cables"]:
        total[c.split(" ")[0] + " (foot exit z 160 -> tab)"] = round(static["pwr (J14 + J12 + J16)"] + lengths[c]["loop_length_mm"], 0)
    total["note"] = "rev3f: sig static run now goes over the R 10.75 saddle (+~45 mm vs rev3e); pwr loop R 32, layer 2 (J16) +8.5 mm vs layer 1 - cut lengths +15 mm, confirm on the jog test"
    # rev3f: static sig bundle vs static pwr run (elec C7 >= 10 mm ribbon/USB to motor leads, also at the bracket)
    try:
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        _s, _p = arm_static_runs()
        _d = BRepExtrema_DistShapeShape(_s.val().wrapped, _p.val().wrapped); _d.Perform()
        static_sep = round(_d.Value(), 2)
    except Exception as e:
        static_sep = f"err {e}"
    checks = dict(
        constant_length=all(v["spread_over_range_mm"] < 1e-6 for v in lengths.values()),
        min_fixed_run_mm=min_fixed, min_moving_run_mm=min_moving, straight_runs_ge_20=min(min_fixed, min_moving) >= 20.0,
        lowest_bend_z=lowest_bend, bend_above_foot_parts=lowest_bend > 140.0,
        ribbon_usb_to_motor_lead_mm=round(sep, 2), separation_ge_10=sep >= 10.0,
        usb_dynamic_bend_R_mm=LOOPS["sig"]["cables"]["USB-A extension (J17)"], usb_bend_ge_15=LOOPS["sig"]["cables"]["USB-A extension (J17)"] >= 15.0,
        static_U_turn_R_mm=dict(sig_usb_top_arc=USB_STATIC_R["top_arc"], sig_usb_reverse_bends=USB_STATIC_R["reverse_bends"],
                                ribbon_on_saddle=USB_STATIC_R["ribbon_top"], saddle_R=SAD_R, pwr=round(pwr_turn_R, 1)),
        usb_static_bend_ge_15=min(USB_STATIC_R["top_arc"], USB_STATIC_R["reverse_bends"]) >= 15.0,
        static_sig_to_pwr_min_mm=static_sep, static_separation_ge_10=isinstance(static_sep, float) and static_sep >= 10.0,
        loops_to_screw_axis_min_mm=round(min(L["y"][0] for L in LOOPS.values()) - SY, 1), screw_clear_ge_40=min(L["y"][0] for L in LOOPS.values()) - SY >= 40.0,
        loops_inside_mast_keepout=dict(x=[round(LOOP_XC - LOOPS["pwr"]["R"] - LOOPS["pwr"]["t"] / 2, 2), round(PWR_OUTER_X, 2)], y=[-83.0, -62.7], ok=PWR_OUTER_X <= FACE_X - 3.0 and LOOP_XC - LOOPS["pwr"]["R"] - LOOPS["pwr"]["t"] / 2 >= -215.0 and -62.7 <= -60.0),
        pwr_band_layers=dict(layer1_mm=12.8, layer2_mm=9.6, blade_mm=13.0, fits_blade=12.8 <= 13.0, thickness_mm=LOOPS["pwr"]["t"],
                             note="elec REV C4.1: J14 4x22 (6.8) + J12 2x16 (6.0) on the blade, J16 4x18 (9.6) on top; one band for both modules"),
        pwr_band_to_arm_interface_plane_mm=round(FACE_X - PWR_OUTER_X, 2), band_to_interface_ge_3=FACE_X - PWR_OUTER_X >= 3.0,
    )
    verdict = "PASS" if all(checks[k] for k in ("constant_length", "straight_runs_ge_20", "bend_above_foot_parts", "separation_ge_10", "usb_bend_ge_15", "screw_clear_ge_40", "band_to_interface_ge_3",
                                                                      "usb_static_bend_ge_15", "static_separation_ge_10")) and checks["loops_inside_mast_keepout"]["ok"] else "FAIL"
    return dict(per_z=rows, loop_lengths=lengths, static_runs_mm=static, totals_mm=total, checks=checks, verdict=verdict,
                other_cables=dict(nut_switch_lead="rigid with the carriage (switch and J5 carriage end both on the carriage): %.0f mm + 50 mm slack, 3 zip ties" % sum(math.dist(NSW_LEAD[i], NSW_LEAD[i + 1]) for i in range(len(NSW_LEAD) - 1)),
                                  lift_motor_and_home="fixed at the foot (no joint): J4M / J4H ~0.5 m from the lift_foot comb",
                                  estop_pair_head_J6_head_usb="static, spine channel foot -> top (~1.0 m above the foot exit); the pan loop belongs to the head",
                                  arm_reach_elbow_pan="owned by arm / head (their own loops)"),
                note="rolling loop: cable length = fixed run + moving run + pi*r = RIB_LP + pi*r for every z_arm (the bend moves at half speed), so no tension and no slack change at any lift position; both straight runs stay >= 20 mm so the bend never reaches a clamp")


def arm_top_gaps():
    """True (mesh) distance arm stage bracket / arm parts vs the mast top block, cap, boss, pad at the soft max, the pad
    contact and the crushed bound - the videos #11 question answered with the current CAD."""
    try:
        import arm as arm_mod
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    except Exception as e:
        return {"error": str(e)}
    out = {}
    for z in (Z_SOFT[1], Z_STOP_HI, Z_STOP_HI_CRUSHED):
        A = {n: (w.val() if hasattr(w, "val") else w) for n, _, w in arm_mod.parts(dict(spec.DEFAULT_POSE, z_arm=z, reach=0.0))}
        M = {n: w.val() for n, _, w in parts(dict(spec.DEFAULT_POSE, z_arm=z))
             if n in ("lift_top_cap", "lift_top_block", "top_pad", "fasteners_fixed", "estop_bracket", "top_hw", "lower_lock")}
        best = None
        for an, sa in A.items():
            for mn, sm in M.items():
                d = BRepExtrema_DistShapeShape(sa.wrapped, sm.wrapped); d.Perform()
                if best is None or d.Value() < best[0]:
                    p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
                    best = (round(d.Value(), 2), an, mn, [round(p1.X(), 1), round(p1.Y(), 1), round(p1.Z(), 1)], [round(p2.X(), 1), round(p2.Y(), 1), round(p2.Z(), 1)])
        out[f"z_arm_{z}"] = dict(min_mm=best[0], arm_part=best[1], mast_part=best[2], arm_point=best[3], mast_point=best[4])
    out["note"] = "the closest pair is LATERAL (arm bracket x -125 vs the cap bolt boss x -131.5), constant with z_arm: the bracket never reaches the cap vertically"
    return out


CRUSHED_PAD_SKIP = {frozenset(("top_pad", "carriage_adapter")), frozenset(("top_pad", "capture_pins"))}   # wing / pin heads inside the (crushed-to-zero) pad volume only


def main():
    poses = {"default": spec.DEFAULT_POSE, "stow": spec.POSE_STOW, "high": spec.POSE_HIGH_REACH,
             "hard_stop_low_z290": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_LO),
             "hard_stop_low_z290_nut_dropped_5": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_LO, nut_drop=LOST),
             "hard_stop_low_crushed_z289": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_LO_CRUSHED),
             "hard_stop_low_crushed_z289_nut_dropped_5": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_LO_CRUSHED, nut_drop=LOST),
             "top_pad_contact_z966.6": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI),
             "top_pad_contact_nut_dropped_5": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI, nut_drop=LOST),
             "soft_max_z960": dict(spec.DEFAULT_POSE, z_arm=Z_SOFT[1]),
             "top_pad_crushed_bound_z971.6": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI_CRUSHED),
             "top_pad_crushed_bound_z971.6_nut_dropped_5": dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI_CRUSHED, nut_drop=LOST),
             "soft_min_z300_nut_dropped_2": dict(spec.DEFAULT_POSE, z_arm=Z_SOFT[0], nut_drop=2.0),
             "mid_z600_nut_dropped_1": dict(spec.DEFAULT_POSE, z_arm=600.0, nut_drop=1.0),
             "mid_z600_nut_dropped_2p5": dict(spec.DEFAULT_POSE, z_arm=600.0, nut_drop=2.5),
             "mid_z600_nut_dropped_5": dict(spec.DEFAULT_POSE, z_arm=600.0, nut_drop=LOST)}
    skip = {frozenset(p[:2]) for p in SKIP_PAIRS}
    inter = {}
    for k, pose in poses.items():
        P = parts(pose)
        sk = skip | CRUSHED_PAD_SKIP if "crushed_bound" in k else skip      # rev3f: at 971.6 the 5 mm pad is crushed to ZERO (modelled uncrushed)
        inter[k] = [list(t) for t in interferences([(n, w) for n, _, w in P], skip=sk)]
        print(k, "interferences:", inter[k], flush=True)
    clr = {k: clearances(poses[k]) for k in ("hard_stop_low_z290", "hard_stop_low_crushed_z289_nut_dropped_5", "top_pad_contact_z966.6", "top_pad_crushed_bound_z971.6", "default")}
    pbc = plan_b_conflicts()
    print("plan B conflicts:", pbc, flush=True)
    print("clearances:", json.dumps(clr), flush=True)
    pr = {}
    for n, w in PRINTED.items():
        probs = check_printable(n, w)
        b = w.val().BoundingBox()
        pr[n] = dict(print_bbox=[round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)], ok=not probs, problems=probs,
                     orientation=PRINT_NOTES.get(n, ""))
    print("printability:", {k: v["ok"] for k, v in pr.items()}, flush=True)
    cpos = {k: poses[k] for k in ("default", "stow", "high", "hard_stop_low_z290", "soft_max_z960", "top_pad_contact_z966.6")}
    cpos["top_pad_crushed_bound_z971.6"] = dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI_CRUSHED)
    cross = cross_check(cpos) if os.environ.get("MAST_CROSS", "1") == "1" else {"skipped": True}
    arm_gap = arm_top_gaps() if os.environ.get("MAST_CROSS", "1") == "1" else {"skipped": True}
    sim = lift_sim()
    cab = cable_checks()
    print("sim:", json.dumps({k: v.get("verdict") for k, v in sim["scenarios"].items()}), flush=True)
    print("cables:", json.dumps(cab["verdict"]), flush=True)

    P = parts(spec.DEFAULT_POSE)
    rows = []; tot = 0.0; mom = [0.0, 0.0, 0.0]
    for n, prov, wp in P:
        m = mass_of(n, prov, wp)
        if n == "ribbon_bend":
            m = sum(L["g_per_m"] * (RIB_LP + math.pi * L["R"]) / 1e6 for L in LOOPS.values())
        src = (f"designed, printed PETG ({INFILL.get(n, INFILL['default']):.2f} x 1.27 g/cc)" if prov == "printed"
               else SRC.get(n, "").replace("{BRL}", f"{BR_LEN:.1f}").replace("{SL}", f"{SCREW_L:.0f}"))
        c = cog(n, wp)
        tot += m
        for i, v in enumerate((c.x, c.y, c.z)):
            mom[i] += m * v
        rows.append(dict(name=n, provenance=prov, source=src, mass_kg=round(m, 4), cg_mm=[round(c.x, 1), round(c.y, 1), round(c.z, 1)], bbox=bbox(wp)))
    cg = [round(v / tot, 1) for v in mom]
    m_car, cg_car, car_rows, car_extra = carriage_mass_props(spec.DEFAULT_POSE["z_arm"])
    sa = screw_analysis(m_car)
    eta_d = ETA_DESIGN                                    # raise efficiency at mu 0.20: TR8x2 0.30, TR8x8 0.59
    sa["by_module"] = {k: {f"{kg:.2f} kg lifted": dict(thrust_N=round(kg * 9.81 + 6.8, 1), eta_design=round(eta_d, 3), torque_Nm=round((kg * 9.81 + 6.8) * LEAD / 1000.0 / (2 * math.pi * eta_d), 4),
                                                       sf_pullout_0p114Nm_360rpm=round(0.114 / ((kg * 9.81 + 6.8) * LEAD / 1000.0 / (2 * math.pi * eta_d)), 2))
                           for kg in (round(m_car + D["arm_kg"] + D["item_kg"], 2), round(m_car + D["arm_kg"] + D["item_design_kg"], 2))} for k, D in ARM_MODULES.items()}
    lifted_max = max(m_car + D["arm_kg"] + D["item_design_kg"] for D in ARM_MODULES.values())
    sa["bench_T1_T2"] = dict(dummy_kg=T12_KG, three_x_max_lifted_kg=round(3 * lifted_max, 2), ok=T12_KG >= 3 * max(m_car + D["arm_kg"] + D["item_kg"] for D in ARM_MODULES.values()) - 0.05,
                             note="rev3f: 3 x the in-rule lifted mass of the heavier module (SO-100, x1.2 arm mass); 0.6 A written on the driver, speed never raised")
    sa["by_module"]["note"] = "carriage (this report) + module (SO-100 x1.2 arm mass) + item (in-rule / design) on the nut, drag 6.8 N, eta %.2f (%s at mu 0.20), pull-out 0.114 N*m at 360 rpm (%.0f mm/s) and 0.6 A (TR8x2: SF ~3.0; TR8x8: SF ~1.4-1.5 -> bench T2 sets the current, %s); speed never raised" % (eta_d, LIFT_SCREW_NAME, LIFT_SPEED, LIFT_CURRENT)
    wl = wheel_loads(m_car, cg_car)
    mb = mast_bending(m_car)
    rob = robustness(m_car, sa, wl, mb)
    fixed_m = sum(r["mass_kg"] for r in rows if r["name"] not in CARRIAGE and not r["name"].startswith("ribbon"))
    rep = dict(
        revision="rev3f (review of rev3e: T8 = 12 N*m everywhere + 2-load gate -> day-0 module choice; ONE umbilical for both modules: pwr loop 2 layers J14+J12 / J16 on the 13 mm blade, R 32, loop centre -163.5, 3.5 mm to the arm plane; sig static turn over an R 10.75 saddle (USB R >= 15); fender c'bore skins removed (top +130, bottom U-slots); M5 nut pockets 7.9 AF press; 971.6 pose) on rev3e (C1: 200 mm wheel pairs grown upward, both arm modules, compression-limiter wheel stations) on rev3d (bounded bottom stop 290/289, coupler relief dia 27, filed flats + slide-in T-nuts, one assembly order, short bench list) on rev3c (top stop on a printed boss 966.6 / 971.6 / soft 960, screw axially locked at the top, V-15 nut-separation switch, nested rolling loops, home switch on fixed holes, lift simulation)",
        parts=rows, total_mass_kg=round(tot, 3), cg_global_mm=cg,
        mass_split=dict(fixed_kg=round(fixed_m, 3), carriage_kg=round(m_car, 3),
                        note="the lift motor (0.28 kg) is now FIXED at the mast foot (z ~240); spec MASS_EST.lift_carriage_with_motor 0.9 -> lift_carriage %.2f" % m_car),
        carriage=dict(mass_kg=round(m_car, 3), cg_at_default_pose=[round(v, 1) for v in cg_car], breakdown_kg=car_rows, misc_kg=car_extra,
                      wheel_pair_spacing_mm=WH_PAIR, wheel_dz=list(WH_DZS), body_dz=[-CB_DZ, CB_DZ_HI], gantry_plate="DROPPED (see assumptions)"),
        lift=dict(z_arm_hard_stops=[Z_STOP_LO, Z_STOP_HI], top_pad_crushed_bound=Z_STOP_HI_CRUSHED, bottom_pad_crushed_bound=Z_STOP_LO_CRUSHED, software_range=list(Z_SOFT), travel_mm=Z_SOFT[1] - Z_SOFT[0],
                  simulation=sim, cables=cab, nut_switch=switch_travel(), arm_top_gaps=arm_gap,
                  home_switch_trip_z_arm=Z_HOME_TRIP, screw=sa, wheel_loads=wl, mast_bending=mb,
                  top_stack_z=dict(pad=list(Z_PAD), stop_boss=list(Z_BOSS), lower_collar=list(Z_COLLAR_B), lower_washer=list(Z_WASHER_B), bearing_608_lower=list(Z_608B),
                                   floor=list(Z_FLOOR), bearing_608=list(Z_608), washer=list(Z_WASHER), collar=list(Z_COLLAR),
                                   screw_top=Z_SCREW[1], cap=list(Z_CAP), note="rev3c: block / upper 608 / collar / cap unchanged from rev3b; stop boss + pad moved the stop down 18.4 mm; lower 608 + collar lock the screw axially"),
                  speed=dict(ship_mm_s=LIFT_SPEED, stretch_mm_s=None, shelf_350_to_850_s=round(500 / LIFT_SPEED), full_home_s=round((Z_SOFT[1] - Z_SOFT[0] + 10) / LIFT_SPEED + 5),
                             note="ONE ship speed (%.0f mm/s, %s at %.0f rpm) for report, elec contract and decision_lift: order demo picks by height, park at stow before power-off; no faster on 12 V (fw cap 50 mm/s; 600 rpm runs out of voltage, sim/reports/lift_tr8x8.md)" % (LIFT_SPEED, LIFT_SCREW_NAME, LIFT_RPM)),
                  carriage_stiffness=carriage_stiffness(), plan_b=dict(plan_b(), fixed_parts_that_would_move=pbc),
                  T8_gate=dict(day=-7, before="the arm modules and the head (removing the carriage later means taking off the head and the top block)",
                               loads=[dict(kg=T8_ELBOW_KG, lever_m=T8_LEVER_M, Nm=round(T8_ELBOW_KG * 9.81 * T8_LEVER_M, 1), covers="elbow module (8.4-8.5 N*m)"),
                                      dict(kg=T8_KG, lever_m=T8_LEVER_M, Nm=round(T8_KG * 9.81 * T8_LEVER_M, 1), covers="SO-100 module (in-rule 10.7-11.4, 0.35 kg 12.1 N*m); PROOF load %.1f N per wheel" % wl["by_module_200mm"]["so100"]["cases"]["design = T8"]["combined_N"])],
                               pass_criteria="each: droop <= 4 mm at the bar tip, no growth over 10 min; +-3 N sideways <= 3 mm at 1.75 kg, no clunk",
                               decision={"both pass": "SO-100 (default)", "only 8.5 N*m passes": "fit the elbow module, or the SO-100 with a stage-reach / item cap (team call on day 0)",
                                         "8.5 N*m fails": "carriage problem (wheel offset coupon / eccentric preload / reprint) before any module"},
                               not_a_fallback="plan B (47-61 N radial per wheel at 11-12 N*m, 8 fixed parts move)"),
                  mast_sway=mast_sway(),
                  step_loss_check=dict(rule="every return to stow (z_arm 300): dip to 296, the home switch must trip within +-0.5 mm (+-400 steps) of the expected count (297), then return to 300; mismatch -> re-home + log",
                                       cost="~1 s per pick cycle, no hardware", catches="a stall into a shelf board or the top pad within one pick cycle"),
                  software_interlocks=["base may drive only with reach <= 50 mm", "no Z move with reach > 100 mm within 150 mm of a shelf board",
                                       "never park extended with payload > 30 s (wheel creep): firmware AUTO-RETRACT extended_with_payload_max_s = 30 for BOTH modules (SO-100: back to its stow pose; elbow: reach 0)",
                                       "park RETRACTED between runs and before power-off, both modules (SO-100 stow: 3.3 N*m, ~10 N per wheel)",
                                       "after any lift move or SO-100 / arm move, wait 0.5 s before the head AprilTag docking measurement (R8 band -10..+5 mm; the head sits on the mast the arm shakes)", "pinch rule: never command > 4 mm below expected contact (5 mm lost motion)",
                                       "LIFT_NUT_SEPARATED (GPIO18, COM+NC closed = seated, 20-30 ms debounce, lowering only) stops the lift; OVERRIDE NUT_SEATED per power cycle, logged",
                                       "lift soft max 960 (pad contact 966.6)",
                                       "daily check: wiggle the arm tip by hand against the scribed +-3 mm mark"],
                  nut_stack_dz=dict(wing=list(WING["dz"]), flange=list(NUT["flange"]), body=list(NUT["body"]), pin_heads=list(PIN_HEAD),
                                    nyloc=list(PIN_NYL), pin_cushion=list(PIN_CUSH), pin_tail=PIN_TAIL, eva_washer=list(EVA_RING), lost_motion_mm=LOST,
                                    nut_flag_plate=[NUT["flange"][0] - FLAG["t"], NUT["flange"][0]], flag_tongue_bottom=FLAG_B),
                  foot_stack_z=dict(motor_body=[Z_MFACE - MOTOR_LEN, Z_MFACE], shelf=list(Z_SHELF), coupler=list(Z_COUP), screw_bottom=Z_SCREW[0],
                                    axial_gap_mm=2.0)),
        robustness=rob,
        assembly_sequence=assembly_sequence(),
        print_list=print_list(),
        print_total_hours=round(sum(p["est_hours_total"] for p in print_list()), 1),
        interfaces=dict(
            provides=dict(
                carriage_face=dict(plane_x=FACE_X, y=[CB_Y[0], CB_Y[1]], z="z_arm -88..+130 (body, rev3e C1 / rev3f); -Y column/wing y -178..-134 at z_arm -10..+50; wheel nylocs (front fenders) at dz -80 / +120 open on the face",
                                   arm_modules="ONE face for both modules (SO-100 default / elbow fallback): same 4x M5 40x120, same stage bracket; the carriage body never crosses x -125",
                                   bolts="4x M5 on 40 (Y) x 120 (Z) centred (y=-110, z_arm) [CR-M2 freeze 2026-11-22]: dia 5.5 through + 8 mm AF captive nuts from the back face, nut seat 6 mm behind the arm face",
                                   keep_clear="nothing of the mast beyond x=-125 at any z_arm (the arm owns x > -125 up to z_arm+120)"),
                mast_top=dict(top_face_z=MZ1, bores=list(spec.MAST_TOP_BORES_XY), highest_mast_part_z=1103.0,
                              note="top block + cap <= 1075, e-stop bracket <= 1103; nothing of the mast in z 1105..1110"),
                cable_spine=dict(slot="mast +Y face slot x=-175: clips at z " + ", ".join(f"{v:.0f}" for v in SPINE_Z) + f" and the ribbon bracket at {RIB_ZF:.0f}; channel x -183.5..-171, y -96..-84; clip hooks off the -X face at (x -190, y -108)",
                                 carries="channel: e-stop NC pair (-X half), J6 head harness + head USB (head module), folded J5 ribbon + USB-A extension static run (+X half); hooks: J14 + J12 + J16 static run (>= 12 mm from the channel)"),
                carriage_umbilical=dict(type="two nested rolling U-loops (see lift.cables), ONE harness for BOTH modules (elec REV C4.1): sig = J5 16-way ribbon + one USB-A extension (female at J17 on the stage-bracket panel; 3.5-4.5 mm OD) (R 16), pwr = 13 mm tape-measure blade + layer 1 J14 4x22 + J12 2x16 AWG, layer 2 J16 4x18 AWG (R 32, band 14 x 6.0)",
                                        plane="+Y side, sig y -83..-62.7, pwr y %.2f..%.2f; fixed runs x %.1f / %.1f, moving runs x %.1f / %.1f (pwr outer face %.2f: %.2f mm to the x -125 arm plane)" % (LOOPS["pwr"]["y"][0], LOOPS["pwr"]["y"][1], RIB_XF, LOOP_XC - LOOPS["pwr"]["R"], RIB_XM, LOOP_XC + LOOPS["pwr"]["R"], PWR_OUTER_X, FACE_X - PWR_OUTER_X),
                                        fixed_end=[RIB_XF, -73.0, RIB_ZF], moving_end=f"carriage tab x {TAB['x'][0]:.1f}..-125, y -86..-60.5, underside z_arm+{TAB['dz'][0]:.0f} (R 2 lower edges): sig strap 2x M3 at x {RIB_XM:.1f}, y -85/-61.5; pwr 2 zip ties at x {LOOP_XC + LOOPS['pwr']['R']:.1f}, y {LOOPS['pwr']['y'][0] - 1.7:.2f} / {LOOPS['pwr']['y'][1] + 1.7:.2f}",
                                        screw_clearance_mm=">= 70", note="lift motor + home switch are fixed wiring at the foot; the nut switch lead rides on the carriage to J5 pins 1-2"),
                lift_fixed_wiring=dict(motor="J4M 1x4 Dupont, ~0.5 m from lift_foot comb", home="J4H 1x2, NC, ~0.5 m from lift_foot comb"),
                estop=dict(type="22 mm mushroom, faces -Y (rear)", centre=[ESTOP["x"], -201.5, ESTOP["z"]], harness="2-wire NC loop to J7 (tray)",
                           harness_path=HARNESS),
                lift_z_arm_range=[Z_STOP_LO, Z_STOP_HI_CRUSHED]),
            consumes=dict(
                base_left_side_rail=dict(top_slot_x=-165, tnuts_y=[-84, -137], outer_face_slots_z=[80, 100], outer_tnuts_y=[-110, -155],
                                         note="rev3b: foot angles use top T-nuts y -84/-137; brace_foot uses outer-face T-nuts y -155 (old -176 pair and the rear end-rail top T-nut are no longer used)"),
                base_mast_stub_top=dict(bolt=list(CHEEK_FOOT_BOLT)),
                arm=dict(mass_with_payload_kg=ARM_DESIGN["mass_with_payload_kg"], moment_Nm=ARM_DESIGN["moment_full_reach_Nm"], source=ARM_DESIGN["src"])),
            keepouts_used=dict(x=[-214.0, -125.0], y=[-206.0, -62.3], z=[70.0, 1103.0],
                               note="e-stop panel x -214, mushroom y -206 (1 mm past BASE_ENVELOPE -205, as rev1); ribbon guide y -62.3; lift motor now x -169..-127 at z 222..262 (inside the base keep-out); rev3b brace x -199..-179 / brace_top x -205..-169.5 / brace_foot x -201..-165, all y <= -120")),
        interference_results=dict(by_pose=inter, intended_contacts_skipped=[dict(pair=list(p[:2]), why=p[2]) for p in SKIP_PAIRS] + [dict(pair=sorted(p), why="971.6 bound poses only: the 5 mm EVA pad is crushed to zero there (modelled at full thickness); nothing reaches the stop boss / top block") for p in CRUSHED_PAD_SKIP],
                                  clearances_mm=clr, cross_subsystem_vs_arm=cross),
        printability_results=pr,
    )
    pl = {p_["part"]: p_ for p_ in rep["print_list"]}
    rep.update(notes(pl["carriage_adapter"]["est_hours_each"], pl["lift_foot"]["volume_cm3"]))
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(STL_DIR):
        if f.startswith(NAME + "__") and f[len(NAME) + 2:-4] not in PRINTED:
            os.remove(os.path.join(STL_DIR, f))
    for f in os.listdir(OUT):
        if f.startswith(NAME + "_") and f.endswith(".png"):
            os.remove(os.path.join(OUT, f))
    export_subsystem(NAME, build(spec.DEFAULT_POSE), PRINTED, rep)
    with open(os.path.join(OUT, f"{NAME}_joints.json"), "w") as f:
        json.dump(joints_json(spec.DEFAULT_POSE["z_arm"]), f, indent=1)
    for tag, pose in (("", spec.DEFAULT_POSE), ("_stow", spec.POSE_STOW), ("_high", spec.POSE_HIGH_REACH)):
        mrender(build(pose), os.path.join(OUT, NAME + tag), views=("iso", "front", "right", "top"), zoom=0.95)
    render(build(spec.DEFAULT_POSE, clip=(500, 700)), os.path.join(OUT, NAME + "_carriage"), views=("iso", "rear_iso", "top", "front"))
    render(build(spec.DEFAULT_POSE, clip=(500, 700), hide=("mast_2040x1000",)), os.path.join(OUT, NAME + "_carriage_nomast"), views=("rear_iso", "iso"))
    render(build(dict(spec.DEFAULT_POSE, z_arm=Z_STOP_LO), clip=(60, 400), context=True), os.path.join(OUT, NAME + "_foot_z290"), views=("iso", "rear_iso", "right", "front"))
    render(build(dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI), clip=(940, 1115)), os.path.join(OUT, NAME + "_top_stop"), views=("iso", "rear_iso", "front"))
    render(build(dict(spec.DEFAULT_POSE, z_arm=Z_STOP_HI), clip=(1000, 1115), hide=("lift_top_cap", "estop_bracket", "estop_mast")), os.path.join(OUT, NAME + "_top_collar"), views=("rear_iso",))
    with open(os.path.join(OUT, f"{NAME}_sim.json"), "w") as f:
        json.dump(dict(simulation=sim, cables=cab, nut_switch=switch_travel()), f, indent=1)
    pb = cq.Assembly(name="planB")
    for n, prov, wp in parts(spec.DEFAULT_POSE):
        if n in ("mast_2040x1000", "lead_screw"):
            pb.add(wp.intersect(box(-400, 200, -400, 200, 480, 720)), name=n, color=colour(n, prov))
    for n, wp in plan_b_parts(600.0).items():
        pb.add(wp, name="planB/" + n, color=cq.Color(0.95, 0.55, 0.1) if n != "wheels" else cq.Color(0.12, 0.12, 0.14))
    render(pb, os.path.join(OUT, NAME + "_planB"), views=("iso", "top", "rear_iso"))
    print(json.dumps(dict(total_mass_kg=rep["total_mass_kg"], carriage=rep["carriage"], wheel_loads=wl, whip=sa["whip"],
                          print_h=rep["print_total_hours"]), indent=1))


REVIEW_RESOLUTION = [
    dict(priority="high", item="T8 has three values (8.5 / 11 / 12 N*m) and SO-100 cases on the withdrawn 0.30 kg rule",
         done="T8_NM = 12.0 everywhere in mast.py (1.75 kg at 700 mm on the 40x120 dummy bar; droop <= 4 mm, no growth in 10 min, +-3 N sideways <= 3 mm). ARM_MODULES['so100'] refreshed from loads.md rev 3: 0.25 kg cap, arm mass x1.2 (2.41 kg), cases 10.7 / 11.4 (in-rule) / 12.1 (0.35 kg) / 12.35 (fault). Report lift.wheel_loads.T8.proof_load states it: 12 N*m = 32.4 N on the most-loaded wheel, ABOVE the 30 N creep guideline by intent (10 min once). build_plan.md R2 + T8 row (8.5 / 1.25 kg / droop 10 / 7.0 h / plan B) and spec.py: change requests (not my files)."),
    dict(priority="high", item="T8 at two loads feeding the day-0 go/no-go; plan B is not a fallback",
         done="New report block lift.T8_gate and assembly step 'Bench test T8' (day -7, before arm and head): (a1) 1.25 kg = 8.5 N*m, (a2) 1.75 kg = 12 N*m. Both pass -> SO-100; only 8.5 -> elbow module or SO-100 with a stage-reach / item cap; 8.5 fails -> carriage problem first. plan_b.recommended / carriage_stiffness.verdict now say plan B is NOT a fallback (47-61 N radial per wheel at 11-12 N*m, 8 fixed parts move - re-confirmed: arm_static_pwr, brace_2020, brace_top, estop_bracket, estop_harness, fasteners_fixed, lift_foot, lift_top_block). Build-plan wording -> change request."),
    dict(priority="high", item="Lift power loop sized either/or (16 x 4.5 on a 13 mm blade) vs elec REV C4.1 J14 + J12 + J16 permanently",
         done="Chose the option that needs NO elec change and NO new blade: TWO layers on the same 13 mm blade - layer 1 J14 4x22 (6.8) + J12 2x16 (6.0) = 12.8 mm, layer 2 J16 4x18 (9.6 mm); band 14 x 6.0; R re-derived 31.5 -> 32 and loop centre -162 -> -163.5. Re-checked: pwr outer face x -128.5 = 3.5 mm to the x -125 arm/stage-bracket plane (was 3.25), ribbon/USB to motor leads 10.25 mm (>= 10), constant length per layer (layer 2 at R 33.35: +8.5 mm cut length), lowest bend z 264 (> 140, 47 mm from lift_foot), tab zip-tie holes now y -81.45 / -64.05 inside the tab (-86..-60.5) and clear of the body (y <= -84), bracket slots re-cut from LOOPS, shelf -X end -199 -> -202, tab -X end -152 -> -153.5 (sig strap nut wall). Sig loop = J5 ribbon + ONE USB-A extension ending female at J17 on the stage-bracket panel (SO-100 isolator lead or wrist cam). Assembly step: mock both loops on the real blade + cables before printing carriage_adapter / ribbon_bracket. lift.cables verdict PASS."),
    dict(priority="high", item="Integration predates rev3e/3f",
         done="mast-side re-runs done here: all 18 mast interference poses incl. NEW top_pad_crushed_bound_z971.6 (+ nut dropped 5) - clean (the only overlaps there are the wing / pin heads inside the 5 mm pad volume, which is crushed to zero at that bound by definition: listed as intended); cross-check vs arm.py REV5.1 (elbow) at 7 poses incl. 971.6 - 0 interferences; arm-to-cap 6.55 mm lateral at 960 / 966.6 / 971.6. The full assembly.py integration (both END_EFFECTOR values, 16-combination cable table with LOOP_XC -163.5 / R 32 / t 6, SO-100 chains, head rev3.3 near z 1099-1110) is the integration owner's: change request, before any carriage print."),
    dict(priority="medium", item="0.2 mm skin at the fender counterbores",
         done="Top: body +128 -> +130 (2.2 mm over the dz +120 c'bores; body top 1101.6 at the 971.6 bound < 1105). Bottom (body -88 sets the stop, not moved): the dz -80 c'bores open as U-slots through the bottom face, c'bore floor kept. Carriage still one solid; carriage_vs_stop 1.0 mm (EVA) at 290, 0 at the 289 bound as before."),
    dict(priority="medium", item="Arm M5 nuts not retained by the mast", done="Pockets 8.1 -> 7.9 AF (light press), nuts pulled home with a bolt + washer and a drop of CA (prepare-carriage step); 'nuts trapped against the mast face' note replaced by the correct one (not trapped - check flush)."),
    dict(priority="medium", item="USB U-turn at the ribbon bracket R ~8.5", done="Printed saddle on ribbon_bracket: teardrop drum R 10.75 on a side post (x <= -167), lip at the free end; bundle (ribbon inside, USB outside) goes over it - USB centreline R 15 on the top arc and on both reverse bends, ribbon R 11.75. Static sig bundle 2.07 mm from the mast +Y face and 10.25 mm from the static J14/J12/J16 run (the pwr static turn was lowered 6 mm and routed out to its fixed-run x first). ribbon_bracket now prints as installed (no supports, ~1.0 h est.). Any normal 3.5-4.5 mm USB works; the '<= 3 mm USB' workaround is deleted."),
    dict(priority="medium", item="Document reconcile", done="mast.py: step 11 lead route (Y-hole at dz 80), carriage_adapter / plan_b docstrings (z_arm -88..+130, 4x M5 40x120), software_interlocks now state the 30 s auto-retract (extended_with_payload_max_s = 30) and park-retracted for BOTH modules and the 0.5 s settle before the AprilTag docking measurement. spec.py (LIFT comment / min_wheel_pair_spacing 200 / T8_NM 12 / SO100_ITEM_MAX_KG 0.25 / 0.05 / dock band -10..+5) -> change request."),
    dict(priority="medium", item="Scale lift bench loads to the heavier module", done="T1 / T2 dummy 7.5 -> 9 kg (3 x 2.93 kg in-rule SO-100 lifted = 8.8; 3 x 3.03 design = 9.1, report lift.screw.bench_T1_T2). Pull-out SF at 12 mm/s: SO-100 2.94-3.02, elbow 3.54-3.72 (lift.screw.by_module). Step: write 0.6 A on the driver, never raise the speed."),
    dict(priority="low", item="Settle wait, eccentric access, carriage removal order", done="Interlock: 0.5 s after any lift or SO-100 / arm move before the head docking measurement. Carriage step notes: lower +Y eccentric sits behind the sig ribbon's moving run (push it aside); removing the carriage needs the head and top block off -> T8 and the wheel-offset coupon BEFORE the head goes on (also in lift.T8_gate)."),
    dict(priority="found while re-checking", item="In-service SO-100 wheel load in the mast model", done="With x1.2 arm mass, the arm weight on the 23 mm face-to-nut lever and the nut-offset radial, the SO-100 in-rule worst is 31.0 N (best pose 29.3) - ON/just over the 30 N creep guideline (loads.md's simpler model: 26.8-28.2 N). Not a strength issue (bearing SF ~11); handled by the 12 N*m T8 proof, 30 s auto-retract, park retracted, daily wiggle check. Elbow: 23.0 N."),
]


REVIEW_RESOLUTION_REV3D = [
    dict(priority="high", item="Bottom stop is not a hard stop (20 mm EVA, crushed bound 278 reached motor screws / lift_foot / coupler)",
         done="EVA 20 -> 1 mm (same sheet as the nut washer), stop block 150..201 STANDS ON foot_cheek_px (compression to the base; the 2 T-nuts only locate). Contact 290, crushed-to-zero bound 289. New interference poses hard_stop_low_crushed_z289 and ..._nut_dropped_5 (switch failed): no interference; clearances at 289 + 5 mm drop: carriage-motor screws 2.0, nut switch-motor screws 4.0, carriage-coupler 4.0, carriage-lift_foot 2.5 (lateral). Sim S6 (switch failed, 317 N stall) now has a rigid stop: z_min 289.4 >= 289 PASS. A 5 mm EVA (review suggestion) would have a 285 bound = 0 mm to the motor-screw heads, so 1 mm was chosen; landing speed is 12 mm/s with a 25 N force, no cushioning needed."),
    dict(priority="high", item="Build documents contradict the CAD", done="Owner-limited: mast.py/report are consistent (COM+NC, GPIO18, J5:1-2; no thrust plate; 966.6/971.6/960; lengths). Change requests list the exact edits for plan/actuators.md, plan/build_plan.md, spec.py and sheet/parts.json (D16 collar, total 497.87 <= 500)."),
    dict(priority="high", item="T8 short and representative", done="T8 = 1.25 kg at 700 mm (8.5 N*m incl. elbow), droop <= 4 mm, no growth over a 10 min hold, +-3 N sideways <= 3 mm no clunk; 24 h repeat and 'after T6' dropped. Sideways marginal -> stow fork on the base (base CR), plan B only if droop fails. Arm load set to ONE value everywhere (2.13 kg, 8.4 N*m expected, 8.5 design)."),
    dict(priority="medium", item="Cut the lift bench list", done="Keep T1 (real grease, 10 min + taps), T2 (0.6 A, 3 strokes at 3x), T3 (1-2 top crashes), T4 (2 + 2 stalls MID-STROKE onto a board), T8. Dropped T5 / 20 mm/s (ship 12 mm/s only), T6, T9 (0.5 s settle wait in software), T4d."),
    dict(priority="medium", item="Assembly steps 13-15 ambiguous / stale notes", done="Re-written as one order: top block + screw (bench) -> carriage on the mast -> block hung 30 mm high on slide-in T-nuts with the screw through the wing (carriage propped 60 mm) -> EVA washer + nut spun on from below (~22 turns of the NUT) -> carriage onto the nut, pins with the 5 mm block -> block slid the last 30 mm, screw into the coupler. No hand-turning of the screw. 'arm M3 nuts' -> M5, 'turn by hand at 975' -> 960. Dry-run once (no CAD tool can prove a hand sequence)."),
    dict(priority="medium", item="Measure coupler OD / V-15 lever / wheel offset before printing the carriage", done="New step 1 'MEASURE ON ARRIVAL'. Carriage coupler relief opened to dia 27 (4.0 mm round the D19 coupler at the 289 bound; a D25 coupler clears by 1.0 mm)."),
    dict(priority="medium", item="Friction-only joints in the lift load path", done="Filed flats on the screw under the upper collar (2 set screws), lower collar and coupler screw-side set screw, positions given from the screw ends in the cut step; top block on SLIDE-IN T-nuts (est. slip ~700 N each, lowering-stall SF 3.15 -> ~4.4). Paint marks kept."),
    dict(priority="low", item="Nut-switch lead near the top stop zone", done="Assembly step: tie the lead flat at 3 points (wing -X edge, wing top corner, carriage top). Thin (<= 3 mm OD) wrist USB kept as stated."),
    dict(priority="low", item="Arm report stale / two arm masses in the report", done="screw.load / wheel_loads / mast_bending / robustness now use the same 2.13 kg (2.53 kg on the nut with the carriage, as the sim); CR to the arm owner to re-run arm_report.json."),
    dict(priority="found while re-checking", item="Eccentric wheel clamp at SF 1.8 (2.5 N*m on a 19 mm2 aluminium crescent)", done="Eccentric nylocs 1.5 N*m -> SF 3.0; the clamp still holds the eccentric ~30x over the wheel-load torque."),
    dict(priority="found while re-checking", item="Two printed parts were 2 disconnected solids in rev3c", done="carriage_adapter: the nut-switch pocket floated 1.5 mm from the body (a loose piece in the print) -> bridged by a floor under the lever and the +Y wall (lever clear at drops 0/2.5/5). nut_flag: the dia 10 screw hole split the 8 mm plate, so the arm + tongue hung on ONE M3 -> arc lip hugging the flange OD stops it turning (the -Y piece is a plain spacer). All printed parts re-checked: carriage one solid."),
]


def notes(car_h=0.0, lf_vol=0.0):
    return dict(
        assumptions=[
            "rev3f ARM MODULES: SO-100 default (arm 2.25 kg x1.2-mass bound 2.41 kg on the face + item; carriage moments about x -125 from cad/so100/B_final/loads.md rev 3: in-rule 0.25 kg 10.7-11.4 N*m, 0.35 kg 12.1) and the elbow REV5.1 fallback (2.13 kg incl. 0.5 kg payload, 8.4-8.5 N*m). T8 = 12 N*m (proof) covers both; first T8 load 8.5 N*m separates the two modules.",
            "rev3e fender washers: M5 x 15 x 1.0 (back, concentric pair; replaces the kit's 1 mm precision shim so the wheel plane does not move) and M5 x 15 x 1.2 (front, all 4) - team stock (same washers as the arm flange). If only 1.2 mm backs are available, use them on the concentric pair and add 0.2 mm to the eccentric pad (one CAD number, ECC['pad']).",
            "Arm load (rev3d, one value everywhere): arm 1.48 + elbow 0.15 + payload 0.5 = 2.13 kg, 8.4 N*m expected at the carriage, 8.5 N*m design case (= T8 load); carriage 0.40 kg -> 2.53 kg on the nut (same as lift_sim). TCP ~599 with the uncut 500 spine.",
            "MT-1704HS168A: ~0.40 N*m hold at 1.68 A (spec ESTIMATE), 40 mm body, 5 mm shaft ~24 mm; modelled with the Adafruit #324 STEP (34 mm body, 22 mm shaft) + a 6 mm body extension.",
            "Mini V wheel: OD 15.23, 8.8 wide, 5 mm bore; centre 5.7 mm from the profile face (ESTIMATE - print a 10-min test coupon before the carriage); creep guideline 30 N (spec).",
            "OpenBuilds eccentric spacer: hex 6.5 + boss dia 7.1 x 3.0 (ESTIMATE): the 7.3 seat is 2.5 deep so the boss END (not the hex face) lands on the 3 mm Al spacer -> measure the boss length and set seat depth = boss - 0.5.",
            "Tr8 flange nut: flange 22 x 3.5, body 10.2, 15 long, 4x 3.5 holes on 16 PCD (typical listing - measure the one delivered).",
            "Spare 5->8 coupler as collar: D19 L25, 8 mm bore 12.5 deep, 2 set screws per hub (M3 assumed). Set screw axial hold ~900 N each on a flat - rev3d files that flat (a cup point on Tr crests is not a key).",
            "Brass-on-steel mu 0.10-0.20 with lithium/white grease; self-lock limit mu 0.088 (ratio 1.14 at mu 0.10: thin - T1 with the real lubricant is mandatory). Whip: pinned-pinned, root dia 5.5, E 193 GPa.",
            "2040 section I 4.5e4 / 1.4e4 mm4 (catalogue class); 6063-T5 yield 145 MPa. Yaw / droop / sway numbers are hand estimates (not simulated) - T8 measures droop/yaw; sway is handled by the 0.5 s settle wait.",
            "Printed mass = volume x 1.27 g/cc x mass factor (walls + infill). Print hours = 0.25 h + effective volume / 16 cm3/h (A1, PETG, 0.2 mm) - estimate.",
            "GANTRY PLATE DROPPED in plan A (see rev3); it may come back as the plan B wheel carrier.",
            "Screw axis (-148, -159) as rev3. rev3c: top stack position unchanged; the stop boss moves the pad contact to z_arm 966.6 (crushed bound 971.6), soft max 960.",
            "rev3c: V-15 class roller-lever switch 27.8 x 15.9 x 10.3, M3 holes 22.2 apart 5.1 mm from the lug edge, roller dia 4.8 (typical Omron V-15-1C25 class geometry; MEASURE the team-stock switch before printing the carriage). EVA top pad E 1-5 MPa (sim brackets both).",
            "rev3c: lower collar = bought 8 mm bore set-screw shaft collar D16 x 8 (M4 set screw); upper collar = spare coupler as before. 2nd 608 from team stock (4 in total with the elbow).",
            "E-stop centre z 1082 (body 1068..1096): 14 mm vertical to the top block (elec C8 asked 14 mm; decision_lift asked it horizontally, which the L-shaped block cannot give). Mushroom top 1102 < 1105 head interface. Top block vs e-stop bracket is 3.46 mm (two fixed printed parts, bolted - acceptable).",
            "Foot angles: 25x25x3 aluminium angle assumed in shop stock ($0); otherwise a ~$6 team purchase (Build18 list frozen at $494.87).",
            "Brace in the plane x = -189 (outboard of the mast -X face, x -199..-179): inside the mast keep-out x >= -215, clear of the drive wheel (y -45..45).",
        ],
        change_requests=[
            "rev3f SPEC (spec.py): LIFT comment '2 wheel pairs 160 mm apart' -> '200 mm apart (dz -80 / +120, grown upward, mast rev3e C1)'; LOAD_REQ min_wheel_pair_spacing_mm 160 -> 200; add T8_NM = 12.0 (1.75 kg at 700 mm; first load 8.5 N*m = 1.25 kg); SO100_ITEM_MAX_KG = 0.25 (<= 100 mm deep) / 0.05 (100-150 mm); docking re-dock band -10..+5 mm; SAFETY_INTERLOCKS extended_with_payload_max_s = 30 and park_retracted = True for BOTH modules; settle_before_tag_s = 0.5 after any lift or arm move; MASS_EST lift_carriage -> mast_report carriage.mass_kg.",
            "rev3f ARM (arm.py + so100 deck, both modules share the stage bracket): keep the stage bracket flange within z_arm +-70 and nothing of the arm at x < -125 (the carriage now reaches z_arm +130); the pwr band passes the bracket -X face at 3.5 mm (outer face x -128.5); the carriage tab spans x -153.5..-125, y -86..-60.5 (dz 38..50). Stage-bracket panel takes J12S / J16S / J17 (USB-A female, end of the one sig-loop USB extension) / J15: the module swap happens there only.",
            "rev3f SO-100 study (robot_b.py env box 'lift carriage + adapter'): z_arm -90..+90 -> z_arm -90..+132 and re-run paths_b / poses_b; so100_on_stage.md: T8 = 12 N*m two-load gate (8.5 then 12) feeds the day-0 module go/no-go; the lift-carriage wheel line -> mast rev3f lift.wheel_loads.by_module_200mm.",
            "rev3f ELEC (wiring_table REV C4.1 / elec C7): NO wiring change needed - pwr loop = 13 mm blade + layer 1 J14 4x 22 + J12 2x 16 AWG, layer 2 J16 4x 18 AWG (doubled pair), R 32 (layer 2 at R 33.35), band 14 x 6.0; sig loop = J5 ribbon + ONE USB-A extension (A-male at the laptop end, female at J17 on the stage bracket; 3.5-4.5 mm OD OK, dynamic R 16.5, static R >= 15 over the saddle); cut lengths from the mast foot exit in lift.cables.totals_mm (+15 mm vs rev3e). Optional (not required): J16 single 18 AWG per leg would make layer 2 4.8 mm.",
            "rev3f BUILD PLAN (plan/build_plan.md; team stock / team purchases, NOT Build18 - BOM frozen at $494.87): R2 and the T8 row -> T8 = 8.5 N*m (1.25 kg) THEN 12 N*m (1.75 kg) at 700 mm, droop <= 4 mm, no growth in 10 min, +-3 N sideways <= 3 mm, on day -7 before the head; result = day-0 module go/no-go (both pass: SO-100; only 8.5: elbow, or SO-100 with a reach/item cap); delete 'plan B' as the R2 fallback; carriage_adapter print ~8.7 h estimate (not 7.0; body now -88..+130); T1/T2 dummy 9 kg (was 7.5); 6x M5 x 15 fender washers (team stock); one USB 2.0 A-male/A-female extension ~1.3 m (team purchase / stock, the same W8010 / J17 cable for both modules); mock both loops on the real blade + cables before printing carriage_adapter and ribbon_bracket; write 0.6 A on the lift driver.",
            "rev3f INTEGRATION (assembly.py / URDF, integration owner; BEFORE any carriage print): re-run the full integration on mast rev3f for BOTH END_EFFECTOR values ('so100' | 'elbow'): interference sweep lift x reach, SO-100 stowed / pick / place chains, elbow 0-180, incl. z_arm 971.6; the 16-combination cable table with the moved loops (LOOP_XC -163.5, pwr R 32, t 6.0) and the SO-100 service loop; head rev3.3 parts near z 1099-1110 (carriage body top 1101.6 at the 971.6 bound); lift carriage link geometry z_arm -88..+130, wheel joints dz -80 / +120.",
            "DOCS RECONCILE (review, high): (1) plan/actuators.md R-L2, CR-ACT6, sections 2 and 9: the top axial lock (2nd 608 + M8 washer + D16 collar, hand-pushed) replaces the CR-M1 thrust plate; (2) nut switch ONE way everywhere: V-15, COM+NC closed when seated, GPIO18, J5:1-2; (3) plan/build_plan.md: see the rev3f BUILD PLAN item (T8 12 N*m two-load gate, 9 kg T1/T2, umbilical lengths from lift.cables.totals_mm, 0.6 A RMS); (4) spec.py: see the rev3f SPEC item; (5) sheet/parts.json is FROZEN ($494.87): the D16 x 8 shaft collar (~$2-3) is a team purchase noted in the build plan, not a list change.",
            "BASE (low cost, only if T8 (b) is marginal): a printed stow fork on the base deck that the retracted arm spine drops into at z_arm 300 - takes drive-direction yaw during travel. Not needed if T8 passes.",
            "ARM OWNER: re-run cad/out/arm_report.json (05:40, older than arm.py 12:36) so the carriage mass / moment include the elbow, forearm and wrist camera; the mast now uses 2.13 kg / 8.4 N*m (8.5 design) - please confirm or send the real number.",
            "SPEC (spec.py): Z_STOP_HI 985 -> 966.6 (pad contact; crushed bound 971.6), Z_ARM_MAX 975 -> 960, SAFETY_INTERLOCKS lift_soft_max_mm stays 960; LIFT_SCREW top_bearing -> '2x 608 on the block floor, upper collar (spare coupler) + lower bought D16 collar: screw axially locked'; add LIFT_NUT_SWITCH = dict(type='V-15 roller lever, COM+NC closed when seated', gpio=18, j5=(1, 2), trip_drop_mm='~1-3', debounce_ms=(20, 30)).",
            "ACTUATOR AUDIT (plan/actuators.md R-L2 / CR-M1 / T4 / CR-ACT6): REPLACE the CR-M1 thrust plate (42x42x3 + 4 standoffs + feeler 0.10/0.30 + 350 N pull test) by the rev3c TOP AXIAL LOCK (2nd 608 + M8 washer + D16 collar under the block floor, hand-pushed, no gap to set). Reason: the plate at z ~300 collides with the carriage column/pins at the bottom stop and needs a feeler adjustment; the lock removes the axial load path to the coupler/motor completely. T4 becomes 5 + 5 stalls checking paint marks only. R-L3 kept (switch = pinch limiter); R-L4 met (contact 966.6, bound 971.6).",
            "SHEET: NO change (Build18 list frozen at $494.87). The 8 mm bore set-screw shaft collar (D16 x 8, ~$2-3) and the USB-A extension are team purchases recorded in the build plan.",
            "ELEC (elec/electrical_design.md C7): carriage moving loop = TWO nested rolling loops: sig = J5 16-way ribbon + one USB-A extension (dynamic R 16.5, static R >= 15 over the printed saddle - any normal 3.5-4.5 mm cable), pwr = J14 + J12 + J16 in two layers on the blade (R 32); static J14/J12/J16 run on the mast -X face hooks, >= 10 mm from the signal bundle (lift.cables.checks.static_sig_to_pwr_min_mm). Nut switch on J5:1-2 wired COM + NC (closed when seated).",
            "FIRMWARE: lift soft max 960 (unchanged), LIFT_NUT_SEPARATED on GPIO18 (lowering only, 20-30 ms debounce, logged OVERRIDE NUT_SEATED); T3 needs a one-off 'lift limit off' service command to crash-test the stop; homing down-only onto the fixed-hole switch (trip = z_arm 297 by definition).; rev3f: extended_with_payload_max_s = 30 -> auto-retract and park-retracted for BOTH modules (END_EFFECTOR = so100 | elbow), 0.5 s settle after any lift / arm move before the head AprilTag docking measurement.",
            "ARM (both modules): the umbilical leaves the carriage tab (x -153.5..-125, y -86..-60.5, dz 38..50) toward +X under the stage bracket: sig band y -83..-62.7 (strap at y -85 / -61.5), pwr band x -131.5..-128.5 at its tab end, y -79.75..-65.75 - keep a pass-through under the stage bracket there. Arm-to-cap distance 6.55 mm LATERAL at every z_arm.",
            "INTEGRATION (assembly.py / URDF): lift joint hard range 290..971.6 (pad contact 966.6), soft 300..960 from mast_joints.json; new carriage parts nut_flag / flag_hw (follow nut_drop) and nut_switch / nut_switch_lead (rigid); new fixed parts bearing_608_lower, lower_lock, arm_static_sig, arm_static_pwr. videos #11 can be closed: the -3.4 mm 'vertical' clash does not exist in the current CAD (the gap is lateral and constant).",
            "BASE: the mast's +Y umbilical uses y up to -60.5 (tab) / -60.5 (bracket shelf) and the pwr loop's fixed run at x -187.5..-185.5 from z ~268 up: inside the mast keep-out (x -215..-125, y -190..-60); cables leave the mast at the foot (sig channel z 140, pwr hooks z 160) toward the tray.",
        ],
        open_issues=[
            "rev3f: at the T8 PROOF load (12 N*m) the most-loaded wheel sees ~32 N combined (axial + nut-offset radial), above the 30 N Delrin CREEP guideline by design (10 min once; bearing static SF ~10); in service the SO-100 in-rule worst is 29-31 N in this (conservative: x1.2 arm mass + arm weight on the 23 mm face-to-nut lever + nut-offset radial) model, i.e. ON the guideline (loads.md's own model: 26.8-28.2 N), the elbow module ~23 N. 200 mm is the most the mast allows (body top 1101.6 at the 971.6 bound vs head interface 1105). Mitigation for both modules: 30 s auto-retract, park retracted (3.3 N*m, ~10 N per wheel), daily wiggle check.",
            "rev3f: SO-100 0.35 kg x1.2 (12.1 N*m) is outside the R5 item rule (0.25 kg) and equals the T8 proof load; G1 weigh-in (<= 0.98 kg) still gates the x1.2 assumption.",
            "CARRIAGE STIFFNESS (biggest mechanical risk): arm droop and yaw are reacted axially on the V-flanks; gate = T8 at 8.5 then 12 N*m on day -7 -> day-0 module choice. No real carriage fallback for the SO-100 if 12 N*m fails: the elbow module or a stage-reach / item cap (plan B is not one).",
            "Nut switch geometry depends on the team-stock V-15 lever: measure its free/operating positions before printing the carriage (one CAD number, NSW['press']); the sim trips at the full-press drop (worst case) and still stops before the pins.",
            "Lowering-stall loop member closest to 3: the top block's 2 M5 slide-in T-nuts in slip (SF ~4.4 est. at 317 N; drop-in nuts were 3.15) - fault-only (switch first), visible on the paint mark.",
            "Upward crash with the arm extended into a board above (S8): the stall bracket pushes the board with up to ~317 N - still held by the planner rule (no Z move with reach > 100 mm within 150 mm of a board), not by hardware.",
            "The lower collar is a ~$2-3 TEAM purchase (Build18 list frozen); fallback if it cannot be bought in time: the old dia 3 cross-pin through the screw under the lower 608 washer (drill after the upper collar is set).",
            "rev3f: sig static U-turn now over the printed R 10.75 saddle (USB centreline R 15 on the top arc and the reverse bends): any normal 3.5-4.5 mm USB works. The two loops still need a 20-min bench mock-up on the real blade and cables before printing carriage_adapter / ribbon_bracket (two-layer pwr band thickness <= 6 mm).",
            "Mast sway: no bench test (rev3d); software waits 0.5 s after stopping before AprilTag capture. Screw guard decision unchanged from rev3b.",
            "Carriage stiffness under travel shocks: 0.5 g braking with the arm stowed ~30 N per wheel axially, sill shocks several times that (wobble / creep risk, not breakage); the MuJoCo runs treat the lift as a rigid slider, so T8 is the only evidence. Fallback order: stow fork on the base, then the elbow module.",
        ],
        review_resolution=REVIEW_RESOLUTION,
        rev3d_review_resolution=REVIEW_RESOLUTION_REV3D,
        rev3c_resolution=[
            dict(item="Top stop: arm bracket never hits the top cap, compressed stop <= 971.6", done="Stop boss under the floor carries the 5 mm pad: contact 966.6, zero-thickness bound 971.6, soft max 960; sim S2 (lift.simulation) stops the carriage below 971.6 at the 317 N stall for pad E 1 and 5 MPa; true arm-to-cap distance 6.55 mm lateral, constant." ),
            dict(item="Lift lowering-stall risk removed by construction", done="Screw axially locked at the top (2x 608 on the floor + 2 collars, hand-pushed): any stall in either direction closes inside the top block, coupler/motor axial load = 0 (sim S4/S6). The V-15 switch limits the pinch to the carriage weight (sim S3/S5)."),
            dict(item="Cable path up the mast, length checked across the joint range", done="Two nested rolling loops + static runs modelled as 3-D solids; per-cable length constant over 290..971.6, straight runs >= 20 mm, ribbon/USB to J14 10.25 mm, USB dynamic R 16.5, screw >= 70 mm; interference-checked in every pose."),
            dict(item="No finicky adjustments", done="Home switch on fixed holes; nut switch in a fixed pocket; CR-M1 feeler gap deleted; top-lock play set by a hand push."),
        ],
    )

if __name__ == "__main__":
    main()

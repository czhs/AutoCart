"""AutoCart ARM - SO-ARM100 END-EFFECTOR MODULE (DEFAULT), rev 3 (2026-11-23: wrist camera; rev 2 2026-11-22 late = rev 1 + review fixes, see report review_resolution). Same contract as arm.py (parts / build / PRINTED /
joints json / report incl. robustness, assembly_sequence, print_list). arm.py REV5.1 (elbow + forearm + SER0044 gripper) stays the
FALLBACK module and is NOT modified: this file imports it read-only and reuses its telescoping stage.

    cd cad && python3 src/arm_so100.py              # full run: checks, 26 verified chains, renders, STEP/STL/report/joints
    ARM_SO100_QUICK=1 python3 src/arm_so100.py      # smoke run (no chains, no renders, no export)

MODULE SWITCH: spec.END_EFFECTOR = "so100" | "elbow" (spec.py decision block appended 2026-11-22 night).

WHAT IS SHARED BY BOTH MODULES (one stage, built once):
  * arm.py fixed stage: uncut 500 2020 spine, stage bracket (4x M5 40x120 carriage interface), motor plate, NEMA 17 + GT2 belt, idler,
    end cap, TPU pads, home switch. 4 V-wheels on alu axle strips, metal axle stacks, belt clamp. Belt drive, homing and the
    stops r -3 / 342 (software 0..339) are unchanged.
  * UNIVERSAL CARRIER (p_carrier_u, printed once): the REV5.1 carrier UNCHANGED (C-pocket + 3x M5 for the elbow module's bar, web
    notch + 2x M3 side-entry nuts for the elbow module's bridge tray, home-switch striker) PLUS one front deck boss on the +Y face
    (x -21..14, y -88..-68, z_arm +100..+116) with 2x M5 captive nuts for bolts along Y. The elbow module ignores the boss.
    NOTE: B_final cut the carrier below z_arm + 52; that also removed the HOME-SWITCH STRIKER (z +30..+40). Not done here.
  * NOT shared: the stage-FIXED cable kit differs per module. SO-100 stage kit = loop_anchor (under the x -30 cheek M5, M5x35) +
    fixed P-clip + bumper_nose_5; elbow stage kit = 3 ribbon floors + IDC + ribbon + USB loop + original cheek bolt + 15 mm nose.
    The two kits overlap (checked: report checks.module_swap), so a swap is a KIT swap of ~30-45 min + TCP check / recalibration
    (spec.MODULE_SWAP_MIN): a day-0 decision, not a mid-demo swap.
SO-100 MODULE PARTS (this file):
  * so100_deck (PETG, printed top-down, no supports): 169 x 120 x 12 plate at z_arm +120..+132 with a relief channel over the top
    wheels AND the whole top axle strip (channel to y -95.5; the deck seats only on the printed web + boss top), a TONGUE that drops into the carrier web notch (same notch + same 2x M3 as the elbow module's bridge tray: x/y
    location + rear hold-down), a FOOT on the web top + boss, and a SKIRT that bolts to the boss with 2x M5 along Y (heads on the
    +Y side: reachable with the SO-100 fitted; 5.2 mm close-fit skirt holes + washers). Assembles one way (asymmetric notch + boss).
    Tongue M3x30 heads seat at z +126 (6 mm of PETG under the head) on a 0.3 mm sacrificial bridge layer (poke through).
  * SO-100 base: 4 countersunk bolts through its OWN 4 flange holes into side-entry captive nuts in the deck. Vendor Base.stl
    holes at base-frame (+-27.7, -62.2) and (+-31.8, 7.5): ~4.9 mm ROUND bore with a teardrop tip (6.0 mm is the teardrop LENGTH,
    not the diameter), countersink ~10-11 mm. Primary bolt = M4 ISO 10642 (spec.SO100_BASE_BOLT; 4.5 mm deck holes, 7.3 x 3.5 nut
    slots); M5 only if day-0 calipers show an M5 flat head drops through (then set "M5" and reprint: one constant). Nothing is
    drilled into the SO-100. This REPLACES the B_final clamp bars (CAD-1). Day-0 MEAS confirms the holes BEFORE the deck print.
  * so100_rest (PETG post + SO100_STOWED lever switch): the stowed arm's upper-arm knuckle RESTS ON the post pad (contact; stow
    command presses 0.01 rad further at the stowed torque limit, spec.SO100_STOW_CMD_Q_RAD). The roller lever stands 5 mm over the
    pad in a slot and closes at ~3.5 mm -> >= 3 mm overtravel; firmware debounce 150 ms. With the torque off the gripper swings onto
    the deck front edge.
  * Waveshare bus adapter: flat on the deck -Y overhang, VHB + ONE cable tie whose strap runs in a 2 mm groove recessed into the deck
    underside (nothing below the deck plane: the deck passes 2 mm over the motor plate / bracket near r 0); lock head on top.
  * bumper_nose_5 (TPU, 5 mm deep, tip x 397) snaps on the end cap in place of the elbow module's 15 mm nose.
  * loop_anchor (PETG) under the existing x -30 cheek M5 (longer bolt) carries the fixed P-clip; the moving P-clip hangs under the
    deck -Y overhang. 330 mm flat-laced free service loop (B_final geometry rev 2).
  * bin_funnel_clip (PETG, 2 identical halves) on the bin -Y rim, envelope y -215..-200, z 204..219 (CAD-3; base.py untouched).
  * so100_wristcam_housing (PETG, rev 3): printed cup for the 38 x 38 UVC wrist camera on the fixed jaw's -z face (SO-ARM100 optional
    wrist-camera position, looking down the fingers, 25 deg toward the jaw gap); VHB + one cable tie around the fixed-finger root, nothing
    drilled. Its points are appended to the 'gripper' link (mesh_points + patch_robot_b), so every pose / limp / chain / verify_chains_cad
    check sees it. Cable: own clips beside every SO-100 joint, cut lengths from the full-range chord sweep (report checks.wrist_camera).
  * SO-100 link meshes: TheRobotStudio SO-ARM100 (Apache-2.0), cad/so100/vendor/so100_sim (+ LICENSE in cad/so100/vendor/), URDF
    kinematics via cad/so100/B_final/so100_kin.py (read-only). Meshes are decimated for the STEP only.
"""
import os, sys, math, json, glob, time, warnings
warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, ".."))
B_FINAL = os.path.join(CAD, "so100", "B_final")
VEND = os.path.join(CAD, "so100", "vendor", "so100_sim")
LICENSE_FILES = [os.path.join(CAD, "so100", "vendor", f) for f in ("LICENSE.txt", "LICENSE_SO-ARM100.txt")]
sys.path.insert(0, HERE)
if B_FINAL not in sys.path:
    sys.path.append(B_FINAL)
import numpy as np
import cadquery as cq
import spec
import arm as A                                   # READ-ONLY reuse of the REV5.1 stage (arm.py is not modified)
import so100_kin as K                             # pure numpy URDF kinematics (B_final, read-only)
from common import OUT, STL_DIR, C_BOUGHT, C_OWNED, C_PRINTED, C_ALU, C_DARK, render, interferences, check_printable, export_subsystem

NAME = "arm_so100"
REVISION = ("rev 3 (2026-11-23): SO-100 WRIST CAMERA back (user decision: user-owned USB hub frees a laptop port) - printed cup on the fixed "
            "jaw (-z face, 25 deg tilt), in every clearance / chain check as part of the gripper link, cable length over every SO-100 joint's "
            "full range, real mass in the servo SF. "
            "rev 2 (2026-11-22 late): review fixes - M4 countersunk base bolts (one constant), deck seats off the axle strip, raised M3 seats, "
            "5.0 mm M5 nut slots, knuckle-on-pad stow (3 mm lever overtravel), honest kit swap + extended swap check, rev-3 item caps / dock band, "
            "-Y tipping case, close-fit skirt holes, recessed adapter tie. rev 1: SO-ARM100 module on the universal carrier")
box, cyl, T = A.box, A.cyl, A.T
Y0 = spec.ARM_Y
MNT = spec.SO100_MOUNT
PAN_X0 = MNT["pan_axis_x0"]                 # 41: pan axis x at r = 0 (= carrier front face)
ZB_OFF = MNT["base_bottom_z_rel"]           # 132
PL_Z = MNT["deck_plate_z_rel"]              # (120, 132)
STOW_Q = tuple(spec.SO100_STOW_Q_RAD)
R_STOP_LO, R_STOP_HI, R_SOFT = A.R_STOP_LO, A.R_STOP_HI, A.REACH_SW_MAX
JOINTS = list(spec.SO100_JOINTS)            # so100_shoulder_pan ... so100_gripper
KJ = K.JOINTS                               # URDF names: shoulder_pan ... gripper

# ------------------------------------------------------------------ interface geometry (local: r = 0, z relative to z_arm)
BOSS = dict(x=(-21.0, 14.0), y=(-88.0, -68.0), z=(100.0, 116.0))   # universal-carrier deck boss on the web +Y face
BOSS_BOLT_X, BOSS_BOLT_Z = (-12.0, 5.0), 108.0                      # 2x M5 along Y (heads on the deck skirt, +Y side)
BOSS_NUT_Y = (-80.5, -75.5)                                         # vertical drop-in nut slots 5.0 thick (ISO 4032 M5 4.4-4.7 or DIN 934 4.0), covered by the deck foot
NOTCH_X = A.BR_X                                                    # (-75, -35) web-top notch (bridge seat) = deck tongue seat
NOTCH_BOLTS_X, NOTCH_BOLT_Y = A.BRIDGE_BOLTS_X, A.BRIDGE_BOLT_Y     # (-70, -40), -92: existing M3 side-entry nuts
DECK = dict(x=(-95.0, 74.0), y=(-170.0, -50.0))
DECK_Y_SEAT = A.STRIP_Y[1] + 0.5                                    # -95.5: tongue / foot start 0.5 mm +Y of the top strip (y -99..-96)
CHAN = dict(y=(-117.5, DECK_Y_SEAT), z=(PL_Z[0] - 1.0, PL_Z[0] + 3.0))   # relief over top wheels (z +119.9) and the WHOLE top strip (z +120)
TONGUE = dict(x=(NOTCH_X[0] + 0.4, NOTCH_X[1] - 0.4), y=(DECK_Y_SEAT, A.WEB_Y[1] - 0.1), z=(104.3, PL_Z[0]))
FOOT = dict(x=(TONGUE["x"][1], BOSS["x"][1]), y=(DECK_Y_SEAT, BOSS["y"][1]), z=(A.CAR_Z[1], PL_Z[0]))
M3_SEAT_Z, M3_BRIDGE = PL_Z[0] + 6.0, 0.3                           # tongue M3x30 head seat z +126 (6 mm under the head), 0.3 sacrificial bridge
SKIRT_HOLE_D = 5.2                                                  # close-fit skirt holes (rev 1: 5.5) -> <= 0.4 deg rock if the bolts relax
SKIRT = dict(x=BOSS["x"], y=(BOSS["y"][1], BOSS["y"][1] + 6.0), z=(BOSS["z"][0], PL_Z[0]))
# SO-100 base holes: vendor Base.stl ~4.9 mm round bore + teardrop tip (6.0 long), countersink ~10-11 mm, at base-frame
# (x_b, y_b) = (+-27.7, -62.2), (+-31.8, 7.5) -> world (-4.2 - y_b, -110 + x_b)
SO_HOLES = [tuple(p) for p in MNT["base_bolt_holes_xy_r0"]]
BOLTS = dict(   # hole d, nut AF, nut slot width / height / z, countersunk head dk (ISO 10642 max) + head height
    M4=dict(hole_d=4.5, af=7.0, slot_w=7.3, slot_h=3.5, slot_z=(124.5, 128.0), dk=8.96, k=2.48, len=20),
    M5=dict(hole_d=5.5, af=8.0, slot_w=8.3, slot_h=5.0, slot_z=(123.5, 128.5), dk=11.2, k=3.1, len=25))
BASE_BOLT = getattr(spec, "SO100_BASE_BOLT", "M4")
BB = BOLTS[BASE_BOLT]
NUT_Z = BB["slot_z"]                                                # base-bolt side-entry nut slots (plate above the nut = 132 - slot top)
NUT_Z_M5 = BOLTS["M5"]["slot_z"]                                    # rest-ear M5 nut slots (5.0 high: ISO 4032 and DIN 934 both fit)
FLANGE_TOP = ZB_OFF + 16.0                                          # SO-100 base flange top (mesh: 148)
# rest post (knuckle pad) + SO100_STOWED switch
KNUCKLE_GAP = 0.0                                                   # rev 2: knuckle RESTS on the pad (rev 1 hovered 6 mm, ~1 mm switch margin)
CHAIN_PAD_DROP = 6.0                                                # chains (5 mm link rule) see the pad 6 mm lower; departure checked separately
REST = dict(x=(-64.0, -44.0), y=(-118.0, -86.0))
REST_EARS = [dict(x=(-60.0, -48.0), y=(-128.0, -118.0), bolt=(-54.0, -122.75)), dict(x=(-56.0, -44.0), y=(-86.0, -76.0), bolt=(-50.0, -81.25))]
# rev 2: ear bolts 0.75 mm outboard -> the M5 head (d 8.5) clears the post wall by 0.5 mm (rev 1: 0.25 mm overlap, hidden by a SKIP pair)
EAR_Z = (ZB_OFF, ZB_OFF + 8.0)
SW = dict(x=(-59.1, -48.9), y=(-105.2, -98.8), h=20.0)              # subminiature roller lever switch body 10.2 x 6.4 x 20 (ex ELBOW_STOWED part)
LEVER_FREE, LEVER_OP = 5.0, 3.5                                     # roller top above the pad: free 5.0, operates at ~3.5; knuckle at 0 -> 3.5 overtravel
ADAPTER = dict(x=(-94.0, -62.0), y=(-154.0, -122.0), z=(ZB_OFF + 0.5, ZB_OFF + 14.5))   # Waveshare Bus Servo Adapter (A), est. 32 x 32 x 14, flat on the deck -Y overhang (VHB + 1 tie)
ADAPTER_TIE_SLOTS = ((-78.0, -156.5), (-78.0, -120.0))
TIE_GROOVE = dict(w=4.5, depth=2.0)                                 # strap recessed in the deck underside between the 2 slots
# P-clips / service loop
PCLIP_MOV = (-88.0, -160.0, PL_Z[0] - 8.0)                          # under the deck -Y overhang (moves with r)
ANCHOR = dict(x=(-36.0, -24.0), y_in=(-144.0, -128.2), y_tab=(-164.0, -144.0), z=(79.4, 96.6))   # in the stage-bracket cheek channel
PCLIP_FIX = (-17.0, -157.0, 74.0)                                   # P-clip on the anchor tab +X face (bundle 18 wide in Y: y -166..-148, bracket face -146)
LEAD_L, LEAD_R = 330.0, 9.0
NOSE5_TIP = 397.0
# bin funnel clip (base frame; mounted on the owned bin, moves with the drawer)
BIN = dict(x=(85.0, 325.0), wall_y=(-200.0, -197.5), top=204.0)
CLIP_HALVES = ((85.5, 204.5), (205.5, 324.5))


# ================================================================ geometry
_C = {}


def p_carrier_u():
    """UNIVERSAL CARRIER = arm.py REV5.1 carrier (unchanged: C-pocket, bar bolts, bridge notch + M3 nut slots, belt jaw, striker,
    ribbon groove) + the front deck boss on the web +Y face. Printed on its bottom edge like REV5.1: the boss grows with the layers,
    the M5 bolts run along Y (in the layer plane), the nuts drop in from the top and are covered by the deck foot."""
    c = A.p_carrier()
    b = box(BOSS["x"][0], BOSS["x"][1], BOSS["y"][0] - 0.01, BOSS["y"][1], BOSS["z"][0], BOSS["z"][1])   # flat underside at z +100: 2 mm over the
    c = c.union(b)                                                     # end cap / idler at r 342, 4.6 mm over the belt; print with support under it
    for bx in BOSS_BOLT_X:
        c = c.cut(A.teardrop_y(2.75, bx, BOSS_BOLT_Z, -86.0, BOSS["y"][1] + 1.0))
        c = c.cut(box(bx - 4.15, bx + 4.15, BOSS_NUT_Y[0], BOSS_NUT_Y[1], BOSS_BOLT_Z - 4.85, BOSS["z"][1] + 1.0))
    return c


def p_deck():
    """Printed PETG deck, printed upside down (top on the bed): plate z +120..+132, relief channel, tongue, foot, skirt."""
    (x0, x1), (y0, y1) = DECK["x"], DECK["y"]
    d = box(x0, x1, y0, y1, PL_Z[0], PL_Z[1]).edges("|Z").fillet(6.0)
    d = d.cut(box(x0 - 1, x1 + 1, CHAN["y"][0], CHAN["y"][1], CHAN["z"][0], CHAN["z"][1]))
    d = d.union(box(*TONGUE["x"], *TONGUE["y"], TONGUE["z"][0], TONGUE["z"][1] + 0.01))
    d = d.union(box(FOOT["x"][0] - 0.01, FOOT["x"][1], *FOOT["y"], FOOT["z"][0], FOOT["z"][1] + 0.01))
    d = d.union(box(*SKIRT["x"], SKIRT["y"][0], SKIRT["y"][1], SKIRT["z"][0], SKIRT["z"][1] + 0.01))
    d = d.union(box(SKIRT["x"][0], SKIRT["x"][1], SKIRT["y"][0], SKIRT["y"][1] + 6.0, SKIRT["z"][1] - 6.0, SKIRT["z"][1] + 0.01)
                .cut(A.prism_yz([(SKIRT["y"][1], SKIRT["z"][1] - 6.0), (SKIRT["y"][1] + 6.0, SKIRT["z"][1] - 6.0),
                                 (SKIRT["y"][1] + 6.0, SKIRT["z"][1])], SKIRT["x"][0] - 1, SKIRT["x"][1] + 1)))   # 45 deg fillet skirt -> plate
    # tongue: 2x M3 x 30 into the carrier's existing side-entry nuts (same nuts as the elbow module's bridge tray). rev 2: head seat
    # raised to z +126 (6 mm of PETG under the head, rev 1 seated on a 1 mm ledge beside the channel wall); the deck prints upside down,
    # so the seat is printed over the counterbore void: a 0.3 mm sacrificial bridge layer is modelled (poke through with the bolt / 3 mm drill)
    for xx in NOTCH_BOLTS_X:
        d = d.cut(cyl(1.7, TONGUE["z"][0] - 1, M3_SEAT_Z - M3_BRIDGE, x=xx, y=NOTCH_BOLT_Y)).cut(cyl(3.2, M3_SEAT_Z, PL_Z[1] + 1, x=xx, y=NOTCH_BOLT_Y))
    # skirt: 2x M5 x 20 along Y into the boss nuts; close-fit 5.2 mm holes + washers (rev 1: 5.5 -> ~1 deg rock if the bolts relax)
    for bx in BOSS_BOLT_X:
        d = d.cut(cyl(SKIRT_HOLE_D / 2.0, SKIRT["y"][0] - 1, SKIRT["y"][1] + 7, x=bx, y=BOSS_BOLT_Z, axis="Y"))
    # SO-100 base: 4x countersunk (spec.SO100_BASE_BOLT), side-entry nut slots to the nearest Y edge
    hw, hc = BB["slot_w"] / 2.0, BB["af"] / math.sqrt(3.0) + 0.4          # slot half width, nut half across-corners + 0.4 (slot end)
    for (hx, hy) in SO_HOLES:
        d = d.cut(cyl(BB["hole_d"] / 2.0, PL_Z[0] - 1, PL_Z[1] + 1, x=hx, y=hy))
        if hy > -110.0:
            d = d.cut(box(hx - hw, hx + hw, hy - hc, y1 + 1, *NUT_Z))
        else:
            d = d.cut(box(hx - hw, hx + hw, y0 - 1, hy + hc, *NUT_Z))
    # rest post: 2x M5 x 20 from the ear tops into side-entry nuts (5.0 high slots)
    for e in REST_EARS:
        hx, hy = e["bolt"]
        d = d.cut(cyl(2.75, PL_Z[0] - 1, PL_Z[1] + 1, x=hx, y=hy))
        d = d.cut(box(hx - 4.15, hx + 4.15, y0 - 1, hy + 4.75, *NUT_Z_M5) if hy < -110 else box(hx - 4.15, hx + 4.15, hy - 4.75, y1 + 1, *NUT_Z_M5))
    # moving P-clip: M5 through, nyloc under the clip
    d = d.cut(cyl(2.75, PL_Z[0] - 1, PL_Z[1] + 1, x=PCLIP_MOV[0], y=PCLIP_MOV[1]))
    # bus adapter: VHB + ONE cable tie through 2 slots; the strap runs in a 2 mm groove RECESSED into the deck underside (nothing
    # below the deck plane), lock head on top beside the adapter
    for (tx, ty) in ADAPTER_TIE_SLOTS:
        d = d.cut(box(tx - 1.5, tx + 1.5, ty - 0.8, ty + 0.8, PL_Z[0] - 1, PL_Z[1] + 1))
    (tx, ta), (_, tb) = ADAPTER_TIE_SLOTS
    d = d.cut(box(tx - TIE_GROOVE["w"] / 2, tx + TIE_GROOVE["w"] / 2, ta - 0.8, tb + 0.8, PL_Z[0] - 1, PL_Z[0] + TIE_GROOVE["depth"]))
    return d


def rest_pad_z():
    """Knuckle underside at the stow (contact) pose (mesh) minus the gap (rev 2: 0 -> the knuckle rests on the pad). Rounded down
    to 0.1 mm so the pad never sits above the knuckle."""
    if "zp" in _C:
        return _C["zp"]
    pts = so_points_world(STOW_Q, 0.0, 0.0, stride=1, links=["upper_arm", "lower_arm"])
    U = np.vstack(list(pts.values()))
    s = U[(U[:, 0] > REST["x"][0]) & (U[:, 0] < REST["x"][1]) & (U[:, 1] > REST["y"][0]) & (U[:, 1] < REST["y"][1])]
    _C["zp"] = math.floor((float(s[:, 2].min()) - KNUCKLE_GAP) * 10.0) / 10.0
    return _C["zp"]


def p_rest(pad_drop=0.0):
    """Rest post (PETG, printed lying on its +Y face: bending in the layer plane). Pad top = knuckle underside (contact). Switch
    pocket from the top + a lever slot through the pad so the roller can be pressed flush; switch lead groove down the -Y face.
    pad_drop > 0 only for the chain model (5 mm link rule): the departure from the pad is checked separately (rest_departure)."""
    zp = rest_pad_z() - pad_drop
    p = box(REST["x"][0], REST["x"][1], REST["y"][0], REST["y"][1], ZB_OFF, zp).edges("|Z").fillet(3.0)
    for e in REST_EARS:
        ear = box(*e["x"], *e["y"], *EAR_Z)
        p = p.union(ear).cut(cyl(2.75, EAR_Z[0] - 1, EAR_Z[1] + 1, x=e["bolt"][0], y=e["bolt"][1]))
    p = p.cut(box(SW["x"][0], SW["x"][1], SW["y"][0], SW["y"][1], zp - SW["h"] - LEVER_FREE, zp + 1))     # switch pocket (body top 1 + 5 mm under the pad)
    zs = zp - SW["h"] - LEVER_FREE                                                                        # switch body bottom
    p = p.cut(box(-63.5, SW["x"][0] + 2.0, REST["y"][0] - 1, SW["y"][0] + 0.01, zs - 3, zs + 1))          # lead exit to -Y
    p = p.cut(box(-63.5, -60.5, REST["y"][0] - 1, REST["y"][0] + 2.0, ZB_OFF - 1, zs + 1))                # lead groove down the -Y face (beside the ear)
    for xx in (SW["x"][0] + 2.5, SW["x"][1] - 2.5):                                                       # 2x M2 x 12 through the switch body holes
        p = p.cut(cyl(1.0, REST["y"][0] - 1, REST["y"][1] + 1, x=xx, y=zs + 15.0, axis="Y"))
    return p


def p_switch():
    zs = rest_pad_z() - SW["h"] - LEVER_FREE
    return box(SW["x"][0] + 0.1, SW["x"][1] - 0.1, SW["y"][0] + 0.1, SW["y"][1] - 0.1, zs, zs + SW["h"] - 0.1)


def p_lever():
    """Hinge roller lever, FREE position (roller top LEVER_FREE over the pad). Pressed flush by the resting knuckle."""
    zp = rest_pad_z()
    return box(-57.5, -50.5, -103.0, -101.0, zp - LEVER_FREE - 1.0, zp + LEVER_FREE)


def p_adapter():
    return box(*ADAPTER["x"], *ADAPTER["y"], *ADAPTER["z"])


def p_nose5():
    """TPU 95A nose, 5 mm deep (tip x 397), same snap rim over the end cap as arm.p_bumper_nose; 2 mm walls, hollow, one rib."""
    x1 = A.END_X1 + 5.0
    n = box(A.XP_X[0], x1, A.NOSE_Y[0], A.NOSE_Y[1], A.NOSE_Z[0], A.NOSE_Z[1]).edges("|Y").fillet(2.5).edges("|Z").fillet(2.0)
    n = n.cut(box(A.XP_X[0] - 0.1, A.END_X1, A.NOSE_Y[0] + 2.0, A.NOSE_Y[1] - 2.0, A.NOSE_Z[0] + 2.0, A.NOSE_Z[1] - 2.0))
    cav = box(A.END_X1 - 0.01, x1 - 2.0, A.NOSE_Y[0] + 2.0, A.NOSE_Y[1] - 2.0, A.NOSE_Z[0] + 2.0, A.NOSE_Z[1] - 2.0)
    cav = cav.cut(box(A.END_X1 - 1, x1, A.NOSE_Y[0], A.NOSE_Y[1], 95.2, 96.8))
    return n.cut(cav)


def p_anchor():
    """Fixed loop anchor (PETG): block in the stage-bracket cheek channel (between the channel walls z 79..97), clamped by the
    EXISTING x -30 cheek M5 (replace it by M5 x 35), tab outside the channel carries the fixed P-clip (M5 along X + nyloc)."""
    a = box(ANCHOR["x"][0], ANCHOR["x"][1], ANCHOR["y_in"][0], ANCHOR["y_in"][1], *ANCHOR["z"])
    a = a.union(box(ANCHOR["x"][0], ANCHOR["x"][1], ANCHOR["y_tab"][0], ANCHOR["y_tab"][1] + 0.01, *ANCHOR["z"]))
    a = a.cut(cyl(2.75, ANCHOR["y_tab"][0] - 1, ANCHOR["y_in"][1] + 1, x=-30.0, y=88.0, axis="Y"))
    a = a.cut(cyl(4.6, ANCHOR["y_tab"][0] - 1, ANCHOR["y_in"][0] + 4.0, x=-30.0, y=88.0, axis="Y"))          # head counterbore (hex key from -Y)
    a = a.cut(cyl(2.75, ANCHOR["x"][0] - 1, ANCHOR["x"][1] + 1, x=PCLIP_FIX[1], y=88.0, axis="X"))          # P-clip bolt along X
    return a


def p_pclip(c, axis="X"):
    """Nylon P-clip around the 18 x 6 flat bundle (shown as a ring r 7..9.5) + tab."""
    x, y, z = c
    if axis == "X":
        ring = cyl(9.5, x - 6.0, x + 6.0, x=y, y=z, axis="X").cut(cyl(7.0, x - 7, x + 7, x=y, y=z, axis="X"))
        tab = box(x - 6.0, x + 6.0, y - 1.0, y + 1.0, z + 7.0, PL_Z[0])
        return ring.union(tab)
    ring = cyl(9.5, y - 6.0, y + 6.0, x=x, y=z, axis="Y").cut(cyl(7.0, y - 7, y + 7, x=x, y=z, axis="Y"))
    return ring


def p_pclip_fixed():
    x, y, z = PCLIP_FIX
    ring = cyl(9.5, x - 6.0, x + 6.0, x=y, y=z, axis="X").cut(cyl(7.0, x - 7, x + 7, x=y, y=z, axis="X"))
    tab = box(ANCHOR["x"][1], ANCHOR["x"][1] + 1.5, y - 6.0, y + 6.0, z + 7.0, 92.0)
    return ring.union(tab)


def p_funnel_half(xa, xb):
    """Bin funnel clip half (PETG, printed on its end): U over the bin -Y wall + outboard flare rising to (y -215, z 219).
    2x M3 x 12 + nyloc through the outer leg, the wall (drilled 3.4) and the inner leg."""
    wy0, wy1 = BIN["wall_y"]; zt = BIN["top"]
    inner = box(xa, xb, wy1 + 0.1, wy1 + 2.1, zt - 12.0, zt + 2.0)
    cap = box(xa, xb, wy0 - 2.3, wy1 + 2.1, zt + 0.1, zt + 2.1)
    outer = box(xa, xb, wy0 - 2.3, wy0 - 0.1, zt - 12.0, zt + 2.1)
    flare = A.prism_yz([(wy0 - 0.1, zt + 0.1), (-215.0, 216.6), (-215.0, 219.0), (wy0 - 0.1, zt + 2.5)], xa, xb)
    f = inner.union(cap).union(outer).union(flare)
    for xx in (xa + 20.0, xb - 20.0):
        f = f.cut(cyl(1.7, wy0 - 3.0, wy1 + 3.0, x=xx, y=zt - 6.0, axis="Y"))
    return f


def _catenary(P1, P2, L, n=40):
    from scipy.optimize import brentq
    P1, P2 = np.asarray(P1, float), np.asarray(P2, float)
    d = P2[:2] - P1[:2]; h = max(float(np.linalg.norm(d)), 0.5); e = d / h if np.linalg.norm(d) > 1e-9 else np.array([1.0, 0.0])
    v = float(P2[2] - P1[2]); k = math.sqrt(max(L * L - v * v, (h * 1.0001) ** 2))
    la = brentq(lambda la: 2 * math.exp(la) * math.sinh(h / (2 * math.exp(la))) - k, math.log(h / 2 / 700.0), math.log(1e6))
    a = math.exp(la)
    u0 = h / 2 - a * math.asinh(v / (2 * a * math.sinh(h / (2 * a))))
    c = P1[2] - a * math.cosh(-u0 / a)
    u = np.linspace(0, h, n)
    return np.c_[P1[0] + e[0] * u, P1[1] + e[1] * u, a * np.cosh((u - u0) / a) + c]


def loop_points(r, n=40):
    return _catenary(PCLIP_FIX, np.array(PCLIP_MOV) + [r, 0, 0], LEAD_L, n)


def p_loop(r, rad=4.5):
    """Service-loop centreline as a compound of short cylinders + spheres (no booleans: robust for any reach)."""
    P = loop_points(r, 30)
    sol = []
    for a, b in zip(P[:-1], P[1:]):
        v = cq.Vector(*(b - a))
        if v.Length > 1e-6:
            sol.append(cq.Solid.makeCylinder(rad, v.Length, cq.Vector(*a), v))
        sol.append(cq.Solid.makeSphere(rad, cq.Vector(*b), angleDegrees1=-90, angleDegrees2=90))
    return cq.Workplane(obj=cq.Compound.makeCompound(sol))


def heads_so100():
    """Fastener heads (keep-out solids) that ride the reach: [(label, host set, solid)]."""
    H = []
    for xx in NOTCH_BOLTS_X:
        H.append(("M3x30 SHCS deck tongue (seat z +126 in the counterbore)", {"so100_deck"}, cyl(2.75, M3_SEAT_Z + 0.02, M3_SEAT_Z + 3.0, x=xx, y=NOTCH_BOLT_Y)))
    for bx in BOSS_BOLT_X:
        H.append(("M5x20 SHCS + washer, deck skirt -> boss", {"so100_deck"}, cyl(5.0, SKIRT["y"][1], SKIRT["y"][1] + 6.0, x=bx, y=BOSS_BOLT_Z, axis="Y")))
    for hx, hy in SO_HOLES:   # ISO 10642 countersunk, seated in the base's own 90 deg countersinks (vendor mesh), top <= flange + 0.4
        H.append(("%sx%d ISO 10642 countersunk SO-100 base -> deck nut" % (BASE_BOLT, BB["len"]), {"so100_link_base"},
                  cq.Workplane(obj=cq.Solid.makeCone(BB["dk"] / 2.0 - BB["k"], BB["dk"] / 2.0, BB["k"], cq.Vector(hx, hy, FLANGE_TOP + 0.4 - BB["k"])))))
    for e in REST_EARS:
        H.append(("M5x20 SHCS rest ear", {"so100_rest"}, cyl(4.25, EAR_Z[1] + 0.02, EAR_Z[1] + 5.0, x=e["bolt"][0], y=e["bolt"][1])))
    H.append(("M5x20 SHCS moving P-clip", {"so100_deck"}, cyl(4.25, PL_Z[1] + 0.02, PL_Z[1] + 5.0, x=PCLIP_MOV[0], y=PCLIP_MOV[1])))
    return H


# ================================================================ SO-100 kinematics + meshes
_Rz90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
PAN_IN_BASE = np.array([0.0, -45.2, 0.0])


def q_dict(q):
    q = list(q) + [0.0] * (6 - len(q))
    return {n: float(v) for n, v in zip(KJ, q)}


def mount_T(r, z_arm):
    o = np.array([PAN_X0 + r, Y0, z_arm + ZB_OFF]) - _Rz90 @ PAN_IN_BASE
    M = np.eye(4); M[:3, :3] = _Rz90 * 1000.0; M[:3, 3] = o
    return M


def link_T(q, r, z_arm):
    M = mount_T(r, z_arm)
    return {k: M @ v for k, v in K.fk(q_dict(q)).items()}


TCP_GRIP = np.array([-0.017, -0.088, 0.0])     # robot_b / so100_kin TCP (grasp point 88 mm along the fingers)


def tcp(q, r, z_arm):
    return (link_T(q, r, z_arm)["gripper"] @ np.r_[TCP_GRIP, 1.0])[:3]


_MESH = {}


def mesh_points(link):
    if link not in _MESH:
        import vtk
        from vtk.util.numpy_support import vtk_to_numpy
        P = []
        for m in K.LINKS[link]["meshes"]:
            rd = vtk.vtkSTLReader(); rd.SetFileName(os.path.join(VEND, m)); rd.Update()
            P.append(vtk_to_numpy(rd.GetOutput().GetPoints().GetData()).astype(float))
        if link == "gripper" and WRIST_CAM:     # rev 3: wrist-camera housing + board + lens are part of the gripper link
            P.append(wristcam_points_m())
        _MESH[link] = np.vstack(P)
    return _MESH[link]


MOVING_LINKS = ["shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]


def so_points_world(q, r, z_arm, stride=2, links=None):
    Tw = link_T(q, r, z_arm)
    out = {}
    for ln in (links or list(K.LINKS)):
        P = mesh_points(ln)[::stride]
        out[ln] = (Tw[ln][:3, :3] @ P.T).T + Tw[ln][:3, 3]
    return out


_DEC = {}


def _decimated_shape(mesh, reduction=0.85):
    """Vendor STL -> decimated triangle shell as a cq.Shape (for STEP / renders only; checks use the full mesh)."""
    if mesh not in _DEC:
        import vtk
        from OCP.StlAPI import StlAPI_Reader
        from OCP.TopoDS import TopoDS_Shape
        cache = os.path.join(OUT, "arm_so100_meshes")
        os.makedirs(cache, exist_ok=True)
        fn = os.path.join(cache, os.path.basename(mesh).replace(".stl", "_dec.stl"))
        if not os.path.exists(fn):
            rd = vtk.vtkSTLReader(); rd.SetFileName(os.path.join(VEND, mesh))
            dec = vtk.vtkQuadricDecimation(); dec.SetInputConnection(rd.GetOutputPort()); dec.SetTargetReduction(reduction); dec.Update()
            w = vtk.vtkSTLWriter(); w.SetFileName(fn); w.SetInputConnection(dec.GetOutputPort()); w.SetFileTypeToBinary(); w.Write()
        s = TopoDS_Shape(); StlAPI_Reader().Read(s, fn)
        _DEC[mesh] = cq.Shape.cast(s)
    return _DEC[mesh]


def so100_shapes(q, r, z_arm):
    Tw = link_T(q, r, z_arm)
    out = []
    for ln, L in K.LINKS.items():
        for m in L["meshes"]:
            Tm = Tw[ln]
            sh = _decimated_shape(m).transformGeometry(cq.Matrix([list(Tm[0]), list(Tm[1]), list(Tm[2])]))
            out.append(("so100_link_%s%s" % (ln, "_motor" if "Motor" in m else ""), "owned", cq.Workplane(obj=sh)))
    if WRIST_CAM:
        Tg = Tw["gripper"].copy(); Tg[:3, :3] /= 1000.0          # link_T carries the vendor m->mm scale; this geometry is in mm
        Mg = cq.Matrix([list(Tg[0]), list(Tg[1]), list(Tg[2])])
        out.append(("so100_wristcam_housing", "printed", cq.Workplane(obj=p_wristcam_housing().val().transformGeometry(Mg))))
        out.append(("so100_wristcam", "owned", cq.Workplane(obj=p_wristcam_board().val().transformGeometry(Mg))))
    return out


# ================================================================ SO-100 WRIST CAMERA (rev 3, user decision 2026-11-23)
# The 38 x 38 UVC board + M12 ~100 deg lens (frozen-BOM line, $35; the same board the elbow module carries) comes back on the
# SO-100 gripper. Position = the SO-ARM100 repo's optional wrist-camera position (Optional/Wrist_Cam_Mount_32x32_UVC_Module:
# camera on the FIXED jaw at the wrist end, looking down the fingers), re-done as a printed cup for the 38 mm board because the
# stock mount is a 32 x 32 part. Frame = URDF 'gripper' link (mm): fingers along -y, fixed-jaw pad face x +7.9, moving-jaw pivot
# (-20.2, -24.4) about z, wrist_roll axis = y (the wrist link never reaches y > -2.5 of this frame... it lives at y >= -2.5).
#  * cup: board 38 x 38 in a 1.6 mm wall cup, open at the back (cable exit, JST on the PCB back), front wall 2 mm with the D16.5
#    lens hole; the M12 holder (14 mm) bears on the front wall, the PCB is held by 2x M2x6 into 2 corner posts (34 mm pitch).
#  * tilted WC_TILT about the gripper x axis so the axis points down the fingers AND toward the jaw gap (TCP ~18 deg off-axis).
#  * saddle plate on the fixed jaw's flat +z top face (x -9..16.5, z 24.0) with 1 mm VHB (pad only x -6..15: NEVER over the
#    moving-jaw clevis, which reaches z 24.1 at x < -9: the plate is relieved to z 26.5 there) + a tongue over the fixed-finger root
#    with ONE cable tie around that root (x 13..35 at y -44..-48; the moving jaw stays at x <= -4.6 in that band over its whole
#    range). Nothing is drilled into the SO-100 (same rule as the base bolts).
WRIST_CAM = bool(getattr(spec, "SO100_WRIST_CAM", True))
WC = dict(board=38.0, pcb_t=1.6, pitch=34.0, holder=14.0, lens_d=16.5, lens_len=10.0, wall=1.6, front=2.0, depth=20.0, clr=0.4,
          tilt_deg=25.0, x_c=-4.0, y_rear=-6.0, plate_z=(25.0, 27.5), plate_x=(-25.4, 17.0), plate_y=(-36.0, -6.0),
          relief_x=-8.0, relief_z=26.5, tongue_x=(6.0, 40.0), tongue_y=(-54.0, -36.0), tie_x=(9.5, 37.0), tie_y=(-48.0, -44.5),
          board_kg=0.022, misc_kg=0.003, side=-1)   # side: +1 = on the gripper +z face, -1 = mirrored onto the -z face
WC_TILT = math.radians(WC["tilt_deg"])
WC_HALF = WC["board"] / 2.0 + WC["clr"] + WC["wall"]                 # 21.0: cup half width / half height (outer)
WC_YF = WC["y_rear"] - WC["depth"] * math.cos(WC_TILT)               # front-bottom edge y (pivot), rear-bottom corner at y_rear
WC_ZF = WC["plate_z"][1]


def wc_to_grip(pc):
    """cup-local (x across, y toward the wrist, z up; front-bottom edge on the x axis) -> gripper frame (mm)."""
    pc = np.asarray(pc, float)
    c, s = math.cos(WC_TILT), math.sin(WC_TILT)
    return np.array([WC["x_c"] + pc[0], WC_YF + c * pc[1] - s * pc[2], WC["side"] * (WC_ZF + s * pc[1] + c * pc[2])])


def _wc_place(wp):
    return wp.rotate((0, 0, 0), (1, 0, 0), WC["tilt_deg"]).translate((WC["x_c"], WC_YF, WC_ZF))


def _wc_side(wp):
    return wp if WC["side"] > 0 else wp.mirror("XY")


WC_LENS_C = wc_to_grip((0.0, 0.0, WC_HALF))                                  # lens centre on the cup front face
WC_AXIS = np.array([0.0, -math.cos(WC_TILT), -WC["side"] * math.sin(WC_TILT)])            # optical axis (gripper frame)
WC_OPTICAL = WC_LENS_C + WC_AXIS * 6.0                                        # ~ entrance pupil, 6 mm in front of the cup face


def p_wristcam_housing():
    """Printed PETG wrist-camera cup + saddle + tongue (gripper frame, mm). One part."""
    if "wc_housing" in _C:
        return _C["wc_housing"]
    h, w, f, d = WC_HALF, WC["wall"], WC["front"], WC["depth"]
    cup = box(-h, h, 0.0, d, 0.0, 2 * h).cut(box(-h + w, h - w, f, d + 1.0, w, 2 * h - w))
    cup = cup.cut(cyl(WC["lens_d"] / 2.0, -1.0, f + 1.0, x=0.0, y=h, axis="Y"))
    pb = WC["pitch"] / 2.0
    for sx, sz in ((-1, -1), (1, 1)):                                          # 2 diagonal corner posts, M2 tap holes (D1.6)
        post = cyl(2.6, f, f + WC["holder"], x=sx * pb, y=h + sz * pb, axis="Y")
        cup = cup.union(post).cut(cyl(0.8, f, f + WC["holder"] + 0.1, x=sx * pb, y=h + sz * pb, axis="Y"))
    cup = cup.cut(box(-h + 4.0, h - 4.0, d - 7.0, d + 1.0, -1.0, w + 0.1))     # cable / JST relief in the bottom wall at the back
    cup = _wc_place(cup)
    # gussets: cup bottom (tilted) -> saddle plate, 3 ribs (x edges + centre)
    c, s = math.cos(WC_TILT), math.sin(WC_TILT)
    zr = WC_ZF + s * d                                                       # rear-bottom corner height
    rib_pts = [(WC_YF, WC_ZF), (WC["y_rear"], WC_ZF), (WC["y_rear"], zr)]
    ribs = None
    for xr in (WC["x_c"] - h, WC["x_c"] - 1.0, WC["x_c"] + h - 2.0):
        r = cq.Workplane("YZ").polyline(rib_pts).close().extrude(2.0).translate((xr, 0, 0))
        ribs = r if ribs is None else ribs.union(r)
    px, py, pz = WC["plate_x"], WC["plate_y"], WC["plate_z"]
    plate = box(px[0], px[1], py[0], py[1], pz[0], pz[1]).cut(box(px[0] - 1, WC["relief_x"], py[0] - 1, py[1] + 1, pz[0] - 1, WC["relief_z"]))
    tx, ty = WC["tongue_x"], WC["tongue_y"]
    tongue = box(tx[0], tx[1], ty[0], ty[1] + 0.01, pz[0], pz[1])
    for xs in WC["tie_x"]:                                                   # 2 slots 4.5 x 3: one tie around the fixed-finger root
        tongue = tongue.cut(box(xs - 1.5, xs + 1.5, WC["tie_y"][0] + 0.5, WC["tie_y"][1] - 0.5, pz[0] - 1, pz[1] + 1))
    rear_tie = box(WC["x_c"] - 6.0, WC["x_c"] + 6.0, py[1] - 4.0, py[1] - 1.0, pz[0] - 1, pz[1] + 1)   # cable-tie slot = gripper-side cable anchor
    part = _wc_side(cup.union(ribs).union(plate.cut(rear_tie)).union(tongue))
    _C["wc_housing"] = part
    return part


def p_wristcam_board():
    """Owned 38 x 38 UVC board + M12 holder + lens (simplified solids, gripper frame), for the STEP / mass / clearance only."""
    if "wc_board" in _C:
        return _C["wc_board"]
    h, f = WC_HALF, WC["front"]
    b2 = WC["board"] / 2.0
    y_pcb = f + WC["holder"]
    pcb = box(-b2, b2, y_pcb, y_pcb + WC["pcb_t"], h - b2, h + b2)
    holder = box(-8.0, 8.0, f, y_pcb, h - 8.0, h + 8.0)
    lens = cyl(7.0, -WC["lens_len"], f, x=0.0, y=h, axis="Y")
    jst = box(-5.0, 5.0, y_pcb + WC["pcb_t"], y_pcb + WC["pcb_t"] + 6.0, h - 12.0, h - 6.0)
    part = _wc_side(_wc_place(pcb.union(holder).union(lens).union(jst)))
    _C["wc_board"] = part
    return part


def _surface_points(shape, step_mm2=1.2, seed=7):
    """Area-weighted random samples of a CQ solid's surface (mm), shuffled so any stride keeps an even coverage."""
    vs, tr = shape.tessellate(0.2, 0.2)
    V = np.array([[v.x, v.y, v.z] for v in vs]); Tt = np.array(tr)
    a, b, c = V[Tt[:, 0]], V[Tt[:, 1]], V[Tt[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    rng = np.random.default_rng(seed)
    n = int(area.sum() / step_mm2)
    idx = rng.choice(len(Tt), size=n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    m = u + v > 1.0; u[m], v[m] = 1 - u[m], 1 - v[m]
    P = a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx])
    return np.vstack([V, P])[rng.permutation(len(V) + n)]


def wristcam_points_m():
    """Housing + board + lens surface samples in the gripper frame, METRES (vendor mesh units), appended to mesh_points('gripper')."""
    if "wc_pts" not in _C:
        _C["wc_pts"] = np.vstack([_surface_points(p_wristcam_housing().val()), _surface_points(p_wristcam_board().val())]) / 1000.0
    return _C["wc_pts"]


def wristcam_mass():
    """(kg, CoM in the gripper frame mm): printed cup (PETG, 0.8 fill: thin walls are mostly perimeters) + board/lens + screws/tie/VHB."""
    hp = p_wristcam_housing().val()
    m_h = A.mass_printed(p_wristcam_housing(), "PETG", 0.8)
    ch = cq.Shape.centerOfMass(hp); cb = cq.Shape.centerOfMass(p_wristcam_board().val())
    m_b, m_m = WC["board_kg"], WC["misc_kg"]
    M = m_h + m_b + m_m
    com = (m_h * np.array([ch.x, ch.y, ch.z]) + m_b * np.array([cb.x, cb.y, cb.z]) + m_m * np.array([cb.x, cb.y, cb.z])) / M
    return dict(total_kg=round(M, 4), housing_kg=round(m_h, 4), board_kg=m_b, misc_kg=m_m, com_gripper_mm=[round(float(v), 1) for v in com])


def _link_pts_mm(link):
    """vendor mesh vertices of a link, mm, WITHOUT the wrist-camera points."""
    P = mesh_points(link) * 1000.0
    if link == "gripper" and WRIST_CAM:
        P = P[: len(P) - len(wristcam_points_m())]
    return P


def _rel_T(jname, q):
    """4x4 child-in-parent transform of one URDF joint at angle q (mm)."""
    j = next(j for j in K.JOINTS_DEF if j["name"] == jname)
    return K.H(K._rpy(*j["rpy"]), np.array(j["xyz"]) * 1000.0) @ K.H(K._axis_angle(j["axis"], q))


def wristcam_self_clearance(n=37):
    """Housing + board vs the SO-100's own links over the FULL joint ranges that can bring them together:
    jaw (gripper joint), wrist link (wrist_roll), lower arm (wrist_flex x wrist_roll grid), upper arm (elbow_flex x wrist_flex at roll 0 / pi)."""
    from scipy.spatial import cKDTree
    H = wristcam_points_m() * 1000.0
    lim = {j["name"]: (j["lo"], j["hi"]) for j in K.JOINTS_DEF}
    out = {}
    # jaw: jaw points into the gripper frame over the gripper range
    tj = cKDTree(H); dmin = (1e9, None)
    for q in np.linspace(*lim["gripper"], n):
        Tm = _rel_T("gripper", q); J = (Tm[:3, :3] @ _link_pts_mm("jaw").T).T + Tm[:3, 3]
        d = float(tj.query(J)[0].min()); dmin = min(dmin, (d, round(float(q), 3)))
    out["moving_jaw_full_range"] = dict(min_mm=round(dmin[0], 1), at_q=dmin[1])
    # wrist link: housing into the wrist frame over the roll range
    tw = cKDTree(_link_pts_mm("wrist")); dmin = (1e9, None)
    for q in np.linspace(*lim["wrist_roll"], 2 * n):
        Tm = _rel_T("wrist_roll", q); P = (Tm[:3, :3] @ H.T).T + Tm[:3, 3]
        d = float(tw.query(P)[0].min()); dmin = min(dmin, (d, round(float(q), 3)))
    out["wrist_link_full_roll"] = dict(min_mm=round(dmin[0], 1), at_roll=dmin[1])
    # lower arm: wrist_flex x wrist_roll grid
    tl = cKDTree(_link_pts_mm("lower_arm")); grid = []
    for qf in np.linspace(*lim["wrist_flex"], n):
        for qr in np.linspace(*lim["wrist_roll"], n):
            Tm = _rel_T("wrist_flex", qf) @ _rel_T("wrist_roll", qr); P = (Tm[:3, :3] @ H.T).T + Tm[:3, 3]
            grid.append((float(tl.query(P[::3])[0].min()), round(float(qf), 3), round(float(qr), 3)))
    grid.sort()
    contact = [g for g in grid if g[0] < 3.0]
    out["lower_arm_wrist_flex_x_roll"] = dict(min_mm=round(grid[0][0], 1), at=grid[0][1:], n_grid=len(grid), n_below_3mm=len(contact),
                                             wrist_flex_range_below_3mm=[min(g[1] for g in contact), max(g[1] for g in contact)] if contact else None)
    # vendor links themselves at the same grid (is the contact zone ours or the arm's own fold limit?)
    tg = cKDTree(_link_pts_mm("gripper")[::2]); own = []
    for qf, qr in [(g[1], g[2]) for g in contact[:40]]:
        Tm = _rel_T("wrist_flex", qf) @ _rel_T("wrist_roll", qr); P = (Tm[:3, :3] @ _link_pts_mm("gripper")[::4].T).T + Tm[:3, 3]
        own.append(float(tl.query(P)[0].min()))
    out["lower_arm_wrist_flex_x_roll"]["vendor_gripper_vs_lower_arm_at_those_samples_min_mm"] = round(min(own), 1) if own else None
    return out


# ---------------------------------------------------------------- wrist-camera cable: length over every SO-100 joint's FULL range
WC_CABLE = dict(od_mm=3.5, min_bend_R_mm=15.0, margin_mm=15.0, route_factor=1.2,
                note="thin high-flex USB 2.0 (the camera's own JST-1.25 5-pin -> USB-A lead, or a high-flex replacement), spiral-wrapped "
                     "with the stock 3-pin servo leads; one cable tie at every clip")
# clip positions: target points (link frame, mm), each snapped to the nearest vendor-mesh vertex of that link (a clip sits ON the part)
WC_CLIP_TARGETS = [   # (link, target mm in that link's frame, what)
    ("gripper", None, "housing rear tie slot (on the saddle plate, behind the cup)"),
    ("wrist", "roll_side", "wrist link, beside the roll joint"),
    ("wrist", "flex_side", "wrist link, beside the wrist_flex axis"),
    ("lower_arm", "flex_side", "lower arm, beside the wrist_flex axis"),
    ("lower_arm", "elbow_side", "lower arm, beside the elbow_flex axis"),
    ("upper_arm", "elbow_side", "upper arm, beside the elbow_flex axis"),
    ("upper_arm", "lift_side", "upper arm, beside the shoulder_lift axis"),
    ("shoulder", "lift_side", "shoulder, beside the shoulder_lift axis"),
    ("shoulder", "pan_side", "shoulder, beside the pan axis"),
    ("base", "pan_side", "base, beside the pan axis"),
]


def _snap(link, p, rmin=None, axis=None, origin=None):
    P = _link_pts_mm(link)
    if rmin is not None:   # keep the clip off the servo horn: radial distance from the joint axis >= rmin
        v = P - origin; r = np.linalg.norm(v - np.outer(v @ axis, axis), axis=1)
        P = P[r >= rmin]
    i = int(np.argmin(np.linalg.norm(P - p, axis=1)))
    return P[i], float(np.linalg.norm(P[i] - p))


def wristcam_cable(n=181):
    """Each joint is crossed between a clip on the parent link and a clip on the child link, both placed on the joint's SIDE face
    (the +axis side, nearest mesh vertex >= 14 mm from the axis, so the cable crosses close to the axis). The chord between the two
    clips depends only on that joint: it is swept over the joint's FULL URDF range. Segment cut length = max chord + margin; the
    slack at the min chord must allow the min bend radius (loop excess >= (pi - 2) R, i.e. a U-loop can form)."""
    joints = ["wrist_roll", "wrist_flex", "elbow_flex", "shoulder_lift", "shoulder_pan"]
    jd = {j["name"]: j for j in K.JOINTS_DEF}
    clips = {}
    # gripper-side clip = the housing rear tie slot centre
    clips[("gripper", "out")] = np.array([WC["x_c"], WC["plate_y"][1] - 2.5, WC["side"] * WC["plate_z"][1]])
    seg = []
    for jn in joints:
        j = jd[jn]
        a = np.asarray(j["axis"], float); a /= np.linalg.norm(a)
        Tpre = K.H(K._rpy(*j["rpy"]), np.array(j["xyz"]) * 1000.0)
        o_p, a_p = Tpre[:3, 3], Tpre[:3, :3] @ a                         # joint origin / axis in the PARENT frame
        Pp = _link_pts_mm(j["parent"]); Pc = _link_pts_mm(j["child"])
        if jn == "wrist_roll":
            # parent (wrist) clip near the roll axis on the gripper's +z side, a few mm behind the roll interface
            c_child = clips[("gripper", "out")]
            tgt_c = c_child
            tgt_p_in_child = np.array([0.0, 8.0, WC["side"] * 22.0])
            pc = c_child; dc = 0.0
            tgt_p = (Tpre @ np.r_[tgt_p_in_child, 1.0])[:3]
            pp, dp = _snap(j["parent"], tgt_p, 14.0, a_p, o_p)
        else:
            def side(P, o, ax):
                v = P - o; s = v @ ax; r = np.linalg.norm(v - np.outer(s, ax), axis=1)
                near = (r < 40.0) & (r >= 14.0)
                return o + ax * float(s[near].max()) + 0.0, near
            sp, _ = side(Pp, o_p, a_p)
            pp, dp = _snap(j["parent"], sp + 0.0, 14.0, a_p, o_p)
            sc, _ = side(Pc, np.zeros(3), a)
            pc, dc = _snap(j["child"], sc, 14.0, a, np.zeros(3))
        ch = []
        for q in np.linspace(j["lo"], j["hi"], n):
            Tc = Tpre @ K.H(K._axis_angle(a, q))
            ch.append(float(np.linalg.norm(pp - (Tc @ np.r_[pc, 1.0])[:3])))
        cmax, cmin = max(ch), min(ch)
        L = math.ceil((cmax + WC_CABLE["margin_mm"]) / 5.0) * 5.0
        excess = L - cmin
        sag = math.sqrt(3.0 * max(cmin, 1.0) * excess / 8.0)
        seg.append(dict(joint=jn, range_rad=[j["lo"], j["hi"]], parent_clip=[j["parent"], [round(float(v), 1) for v in pp], round(dp, 1)],
                        child_clip=[j["child"], [round(float(v), 1) for v in pc], round(dc, 1)], chord_mm=[round(cmin, 1), round(cmax, 1)],
                        cut_length_mm=L, slack_at_max_chord_mm=round(L - cmax, 1), loop_excess_at_min_chord_mm=round(excess, 1),
                        loop_bulge_est_mm=round(sag, 1), never_taut=bool(L - cmax >= 10.0),
                        bend_ok=bool(excess >= (math.pi - 2.0) * WC_CABLE["min_bend_R_mm"] or cmin < 2 * WC_CABLE["min_bend_R_mm"])))
        clips[(j["parent"], jn)] = pp; clips[(j["child"], jn)] = pc
    # runs ALONG a link between its two clips (straight distance x route factor)
    runs = []
    for link, ja, jb in (("wrist", "wrist_roll", "wrist_flex"), ("lower_arm", "wrist_flex", "elbow_flex"),
                         ("upper_arm", "elbow_flex", "shoulder_lift"), ("shoulder", "shoulder_lift", "shoulder_pan")):
        dd = float(np.linalg.norm(clips[(link, ja)] - clips[(link, jb)]))
        runs.append(dict(link=link, straight_mm=round(dd, 1), routed_mm=round(dd * WC_CABLE["route_factor"], 1)))
    # base clip -> deck USB socket (beside the isolator on the deck -Y overhang), in the base frame -> world at r 0
    Mb = mount_T(0.0, 0.0); pb = (Mb @ np.r_[clips[("base", "shoulder_pan")] / 1000.0, 1.0])[:3]
    deck_sock = np.array([-70.0, -150.0, ZB_OFF + 6.0])
    d_deck = float(np.linalg.norm(pb - deck_sock)) * WC_CABLE["route_factor"] + 40.0   # + down / along the deck edge
    cam_lead = 60.0                                                                  # JST on the PCB back -> housing rear tie slot
    arm_len = cam_lead + sum(s["cut_length_mm"] for s in seg) + sum(r["routed_mm"] for r in runs) + d_deck
    return dict(cable=WC_CABLE, segments=seg, link_runs=runs, deck_run_mm=round(d_deck, 1), cam_to_first_clip_mm=cam_lead,
                camera_lead_needed_mm=round(arm_len, 0), camera_lead_buy_m=round(math.ceil(arm_len / 100.0 + 1.5) / 10.0, 1),
                all_never_taut=all(s["never_taut"] for s in seg), all_bend_ok=all(s["bend_ok"] for s in seg),
                stage_and_lift="deck socket -> 0.6 m A-M/A-F extension in the 330 mm stage service loop (same bundle, now 2 USB cables) -> J18 -> "
                               "3 m extension W8020 in the lift umbilical beside W8010 (same loop lengths as the existing rows)")


def wristcam_frame():
    """ROS wrist_camera_link in the so100_gripper frame: x = optical axis, z = away from the gripper body; metres + rpy (URDF)."""
    x = WC_AXIS / np.linalg.norm(WC_AXIS)
    z0 = np.array([0.0, 0.0, float(WC["side"])]); z = z0 - (z0 @ x) * x; z /= np.linalg.norm(z); y = np.cross(z, x)
    R = np.c_[x, y, z]
    roll, pitch, yaw = math.atan2(R[2, 1], R[2, 2]), math.asin(-R[2, 0]), math.atan2(R[1, 0], R[0, 0])
    return dict(parent="so100_gripper", xyz_m=[round(float(v) / 1000.0, 4) for v in WC_OPTICAL], rpy=[round(roll, 4), round(pitch, 4), round(yaw, 4)],
                optical_axis_in_gripper=[round(float(v), 4) for v in WC_AXIS], optical_frame_rpy_from_link=[-1.5708, 0.0, -1.5708],
                lens="M12 ~100 deg (diagonal)", tcp_off_axis_deg=round(float(np.degrees(np.arccos(
                    ((np.array([-17.0, -88.0, 0.0]) - WC_OPTICAL) @ WC_AXIS) / np.linalg.norm(np.array([-17.0, -88.0, 0.0]) - WC_OPTICAL)))), 1))


def wristcam_servo_sf(ms):
    """Servo SF with the real wrist-camera mass / CoM (cad/so100/B_final/wristcam_sf.py, loads_tol.py model, own process:
    loads_b imports the OTHER so100_kin module)."""
    import subprocess
    cmd = [sys.executable, "-I", os.path.join(B_FINAL, "wristcam_sf.py"), str(ms["total_kg"])] + [str(v) for v in ms["com_gripper_mm"]]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=300, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
        return json.loads(out.stdout.strip().splitlines()[-1])
    except Exception as e:   # pragma: no cover
        return dict(error=repr(e))


def wristcam_report():
    ms = wristcam_mass()
    hb = p_wristcam_housing().val().BoundingBox()
    return dict(enabled=WRIST_CAM, side="gripper %sz face (fixed jaw top, mirrored from +z: +z hit the deck on the drop leg L6 in all 30 chains)" % ("+" if WC["side"] > 0 else "-"),
                position="SO-ARM100 optional wrist-camera position (fixed jaw, wrist end, looking down the fingers); printed cup for the 38 x 38 board",
                fixing="saddle on the fixed-jaw flat face + 1 mm VHB (x -6..15 only) + ONE cable tie around the fixed-finger root; 2x M2x6 board screws; nothing drilled",
                housing_bbox_gripper_mm=[round(v, 1) for v in (hb.xmin, hb.xmax, hb.ymin, hb.ymax, hb.zmin, hb.zmax)],
                tilt_deg=WC["tilt_deg"], frame=wristcam_frame(), mass=ms, self_clearance=wristcam_self_clearance(), cable=wristcam_cable(),
                servo_sf=wristcam_servo_sf(ms))


# ================================================================ parts / build
KEEP_FIXED = ["spine_2020", "stage_bracket", "motor_plate", "pad_rear", "nema17", "gt2_pulley_20t", "gt2_idler", "gt2_belt_6mm",
              "end_cap", "pad_front", "limit_switch", "limit_switch_lever"]
KEEP_MOVING = ["axle_strip_top", "axle_strip_bottom", "wheel_front_top", "wheel_rear_bottom", "wheel_front_bottom", "wheel_rear_top",
               "axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "belt_clamp"]
ELBOW_ONLY = ["bar_2020", "ribbon_floor_1..3 (2x M5 T-nut each, come off in SO-100 mode)", "idc_fixed", "ribbon_10way", "usb_loop", "ribbon_bridge_tray", "elbow_* (yoke, strip, servo, 608s, axle, "
              "stops, sleeves, switch block/switch, hub, horn, striker)", "forearm_2020", "gripper_frame", "servo_ser0044", "wristcam", "finger roots + "
              "fin-rays", "gripper_board", "leads/loops", "bumper_nose (15 mm)"]


def _c(name, fn):
    if name not in _C:
        _C[name] = fn()
    return _C[name]


def _arm_base():
    """arm.py stage parts at r = 0, Z = 0 (cached): {name: (prov, wp)}."""
    if "arm0" not in _C:
        _C["arm0"] = {n: (prov, wp) for n, prov, wp in A._parts_at(0.0, 0.7, 0.0, 0.0, with_ribbon=False, with_fasteners=False)}
    return _C["arm0"]


def stage_local():
    """[(name, prov, wp_local, moving)] of the SO-100 module's stage + module parts at r = 0, Z = 0 (no SO-100 links)."""
    if "stage" not in _C:
        a0 = _arm_base()
        out = [(n, a0[n][0], a0[n][1], False) for n in KEEP_FIXED]
        out += [("bumper_nose_5", "printed", p_nose5(), False), ("loop_anchor", "printed", p_anchor(), False),
                ("pclip_fixed", "owned", p_pclip_fixed(), False)]
        out += [("carrier_u", "printed", p_carrier_u(), True)] + [(n, a0[n][0], a0[n][1], True) for n in KEEP_MOVING]
        out += [("so100_deck", "printed", p_deck(), True), ("so100_rest", "printed", p_rest(), True), ("so100_stowed_switch", "owned", p_switch(), True),
                ("so100_stowed_lever", "owned", p_lever(), True), ("bus_adapter", "owned", p_adapter(), True),
                ("pclip_moving", "owned", p_pclip(PCLIP_MOV), True),
                ("fasteners_so100", "owned", A._union_all(heads_so100()), True)]
        _C["stage"] = out
    return _C["stage"]


def pose_of(pose=None):
    p = dict(z_arm=spec.DEFAULT_POSE["z_arm"], reach=spec.DEFAULT_POSE["reach"], so100_q=STOW_Q, drawer=0.0)
    if pose:
        p.update({k: v for k, v in pose.items() if k in p})
    r = float(p["reach"])
    if r < 0 or r > R_SOFT:
        warnings.warn(f"arm_so100: reach {r} outside 0..{R_SOFT:.0f}; clamped")
        r = max(0.0, min(R_SOFT, r))
    q = list(p["so100_q"]) + [0.0] * (6 - len(p["so100_q"]))
    lim = [(j["lo"], j["hi"]) for j in K.JOINTS_DEF]
    q = [max(lo, min(hi, v)) for v, (lo, hi) in zip(q, lim)]
    return float(p["z_arm"]), r, q


def parts(pose=None, with_so100=True, with_loop=True, with_clip=True):
    """Global-frame parts [(name, prov, wp)]. pose: z_arm, reach, so100_q (6 rad, URDF order); default = DEFAULT_POSE z/reach, stowed."""
    Z, r, q = pose_of(pose)
    out = [(n, prov, T(wp, r if mv else 0.0, 0, Z)) for n, prov, wp, mv in stage_local()]
    if with_loop:
        out.append(("stage_service_loop", "owned", T(p_loop(r), 0, 0, Z)))
    if with_so100:
        out += so100_shapes(q, r, Z)
    if with_clip:
        for i, (xa, xb) in enumerate(CLIP_HALVES):
            out.append((f"bin_funnel_clip_{'ab'[i]}", "printed", _c(f"clip{i}", lambda xa=xa, xb=xb: p_funnel_half(xa, xb))))
    return out


def _colour(name, prov):
    if name.startswith("so100_link"):
        return C_DARK if name.endswith("_motor") else cq.Color(0.95, 0.95, 0.93)
    if name == "so100_deck":
        return cq.Color(0.10, 0.45, 0.80)
    if name == "carrier_u":
        return cq.Color(0.25, 0.65, 0.45)
    if name in ("bumper_nose_5",):
        return cq.Color(1.0, 0.45, 0.05)
    if name == "bus_adapter":
        return cq.Color(0.15, 0.35, 0.65)
    if name.startswith("bin_funnel"):
        return cq.Color(0.95, 0.75, 0.15)
    if name in ("stage_service_loop", "pclip_moving", "pclip_fixed", "so100_stowed_switch", "fasteners_so100"):
        return C_DARK
    return A._colour(name, prov)


def build(pose=None):
    a = cq.Assembly(name=NAME)
    for n, prov, wp in parts(pose):
        a.add(wp, name=f"{NAME}/{n}", color=_colour(n, prov))
    return a


def _orient(wp, rot):
    return A._print_orient(wp, rot)


def printed_parts():
    Xp = ((1, 0, 0), 90); Xm = ((1, 0, 0), -90); X2 = ((1, 0, 0), 180); Yp = ((0, 1, 0), 90)
    return {
        "carrier_u": _orient(p_carrier_u(), []),                 # standing on its bottom edge like REV5.1 (ledge z +27 on the bed)
        "so100_deck": _orient(p_deck(), [X2]),                   # upside down: plate top on the bed, tongue / foot / skirt grow up
        "so100_rest": _orient(p_rest(), [Xm]),                   # on its +Y face: the post bends in the layer plane
        "bumper_nose_5": _orient(p_nose5(), [Yp]),               # TPU, front face on the bed
        "loop_anchor": _orient(p_anchor(), []),
        "bin_funnel_clip": _orient(p_funnel_half(*CLIP_HALVES[0]), [Yp]),   # on its end (YZ profile on the bed); print 2 (+1 spare)
        **({"so100_wristcam_housing": _orient(p_wristcam_housing(), [((0, 1, 0), -90)])} if WRIST_CAM else {}),   # rev 3: on its -X side wall
    }


PRINTED = printed_parts()


# ================================================================ mass properties
OWNED_MASS = dict(bus_adapter=0.030, so100_stowed_switch=0.004, so100_stowed_lever=0.0, pclip_moving=0.004, pclip_fixed=0.004,
                  fasteners_so100=0.035, stage_service_loop=0.060)
SO_BASE_MASS, SO_BASE_COM = 0.150, np.array([0.0, -0.025, 0.035])   # URDF base 1.0 kg is a placeholder (B_final: printed base + motor)
PRINT_F = dict(carrier_u=0.70, so100_deck=0.60, so100_rest=0.50, bumper_nose_5=1.0, loop_anchor=0.6)
MAT = dict(bumper_nose_5="TPU")


def part_mass(n, prov, wp):
    if n in OWNED_MASS:
        return OWNED_MASS[n]
    if prov == "printed":
        return A.mass_printed(wp, MAT.get(n, "PETG"), PRINT_F.get(n, 0.55))
    return A._mass(n, prov, wp)


def so_mass_items(q, r, z_arm, payload=0.0):
    Tw = link_T(q, r, z_arm)
    it = []
    for ln, L in K.LINKS.items():
        m, c = (SO_BASE_MASS, SO_BASE_COM) if ln == "base" else (L["mass"], np.array(L["com"]))
        it.append(("so100/" + ln, m, (Tw[ln] @ np.r_[c, 1.0])[:3]))
    it.append(("so100/cables", 0.030, (Tw["lower_arm"] @ np.r_[0, 0, 0.05, 1.0])[:3]))
    if WRIST_CAM:   # rev 3: wrist camera (board + printed cup + screws/tie/VHB) at its CoM on the gripper link
        ms = _c("wc_mass", wristcam_mass)
        it.append(("so100/wrist camera + housing", ms["total_kg"], (Tw["gripper"] @ np.r_[np.array(ms["com_gripper_mm"]) / 1000.0, 1.0])[:3]))
    if payload:
        it.append(("payload", payload, tcp(q, r, z_arm)))
    return it


def mass_groups(q, r, z_arm, payload=0.0):
    fixed, mov = [], []
    for n, prov, wp, mv in stage_local():
        m = part_mass(n, prov, wp)
        c = cq.Shape.centerOfMass(wp.val())
        (mov if mv else fixed).append((n, m, np.array([c.x + (r if mv else 0.0), c.y, c.z + z_arm])))
    fixed.append(("fasteners fixed (arm.py lumped)", A.FASTENER_MASS["carriage"], np.array([-80.0, Y0, z_arm + 60.0])))
    fixed.append(("service loop half (fixed side)", 0.03, np.array([-40.0, -155.0, z_arm + 40.0])))
    mov.append(("fasteners moving (axles etc., lumped)", 0.030, np.array([-30.0 + r, Y0, z_arm + 90.0])))
    mov.append(("service loop half (moving side)", 0.03, np.array([-60.0 + r, -158.0, z_arm + 60.0])))
    mov += so_mass_items(q, r, z_arm, payload)

    def cg(items):
        M = sum(i[1] for i in items)
        return round(M, 3), [round(float(v), 1) for v in np.sum([i[1] * np.asarray(i[2]) for i in items], axis=0) / M]
    mA, cA = cg(fixed); mB, cB = cg(mov); mT, cT = cg(fixed + mov)
    return dict(carriage=dict(mass_kg=mA, cg=cA), moving=dict(mass_kg=mB, cg=cB), total=dict(mass_kg=mT, cg=cT),
                tcp=[round(float(v), 1) for v in tcp(q, r, z_arm)], items=mov)


def carrier_wheel_loads(g, r):
    """arm.py convention: front-top W (S + d)/S, rear-bottom W d/S, d = moving CG ahead of the front axle (x 23 + r)."""
    W = g["moving"]["mass_kg"] * 9.81
    S = A.WHEEL_SPAN_S; d = g["moving"]["cg"][0] - (A.AX_X[1] + r)
    Mx = sum(m * 9.81 * (c[1] - Y0) / 1000.0 for _, m, c in g["items"])
    return dict(W_N=round(W, 1), d_mm=round(d, 1), front_top_N=round(W * (S + d) / S, 1), rear_bottom_N=round(W * d / S, 1),
                torsion_Nm=round(Mx, 2), lateral_per_wheel_N=round(abs(Mx) / (A.WHEEL_AXLE_DZ / 1000.0) / 2, 1))


def carriage_moment(g):
    M = g["total"]["mass_kg"] * 9.81 * (g["total"]["cg"][0] - spec.CARRIAGE_FACE_X) / 1000.0
    return dict(M_Nm=round(M, 2), lift_wheel_N_at_160=round(M / 0.160 / 2, 1), lift_wheel_N_at_200_C1=round(M / 0.200 / 2, 1))


# ================================================================ checks
_IMP = {}


def _implicit(key, wp):
    if key not in _IMP:
        import vtk
        from vtk.util.numpy_support import numpy_to_vtk
        sh = wp.val() if isinstance(wp, cq.Workplane) else wp
        vs, tr = sh.tessellate(0.3, 0.3)
        poly = vtk.vtkPolyData(); vp = vtk.vtkPoints()
        vp.SetData(numpy_to_vtk(np.array([[v.x, v.y, v.z] for v in vs]), deep=True)); poly.SetPoints(vp)
        ca = vtk.vtkCellArray()
        for t in tr:
            ca.InsertNextCell(3); [ca.InsertCellPoint(i) for i in t]
        poly.SetPolys(ca)
        imp = vtk.vtkImplicitPolyDataDistance(); imp.SetInput(poly)
        bb = sh.BoundingBox()
        _IMP[key] = (imp, np.array([bb.xmin, bb.ymin, bb.zmin]), np.array([bb.xmax, bb.ymax, bb.zmax]))
    return _IMP[key]


def _dist(imp, P):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
    out = vtk.vtkDoubleArray()
    imp.FunctionValue(numpy_to_vtk(np.ascontiguousarray(P, dtype=float), deep=True), out)
    return vtk_to_numpy(out)


def link_clearance(q, r, z_arm, links=MOVING_LINKS, stride=2, skip=(), extra=()):
    """Signed min distance of SO-100 link mesh vertices to every module / stage part (VTK implicit on tessellated CQ solids, real
    meshes). Lever excluded (it is meant to be pressed). Returns sorted [(mm, link, part)]."""
    pts = so_points_world(q, r, z_arm, stride=stride, links=list(links))
    res = []
    cand = [(n, wp, np.array([r if mv else 0.0, 0.0, z_arm])) for n, prov, wp, mv in stage_local() if n not in ("so100_stowed_lever",) + tuple(skip)]
    cand += list(extra)
    for n, wp, off in cand:
        imp, lo, hi = _implicit(n, wp)
        for ln, P in pts.items():
            Pl = P - off
            sel = Pl[np.all((Pl > lo - 40) & (Pl < hi + 40), axis=1)]
            if len(sel):
                res.append((round(float(_dist(imp, sel).min()), 1), ln, n))
    res.sort()
    return res


def base_vs_heads():
    """SO-100 base mesh (static link) vs the 4 bolt heads + deck top: the heads must sit on the flange, clear of the base walls."""
    P = so_points_world(STOW_Q, 0.0, 0.0, stride=1, links=["base"])["base"]
    out = []
    for hx, hy in SO_HOLES:
        sel = P[(P[:, 2] > FLANGE_TOP + 0.3) & (P[:, 2] < FLANGE_TOP + 5.0)]
        d = np.hypot(sel[:, 0] - hx, sel[:, 1] - hy).min() if len(sel) else 99.0
        out.append(dict(hole=[hx, hy], head="%s ISO 10642 countersunk in the vendor 90 deg countersink (top <= flange + 0.4)" % BASE_BOLT,
                        nearest_base_wall_from_axis_mm=round(float(d), 1), clear=bool(d > BB["dk"] / 2.0 + 0.4)))
    bores = []
    for hx, hy in SO_HOLES:   # round bore of the flange hole (min radial distance of the bore wall, below the countersink)
        sel = P[(np.hypot(P[:, 0] - hx, P[:, 1] - hy) < 4.0) & (P[:, 2] > ZB_OFF + 1.0) & (P[:, 2] < FLANGE_TOP - 3.5)]
        bores.append(round(2.0 * float(np.hypot(sel[:, 0] - hx, sel[:, 1] - hy).min()), 2) if len(sel) else None)
    bolt_d = float(BASE_BOLT[1:])
    flat = P[P[:, 2] < ZB_OFF + 0.05]
    return dict(heads=out, base_bolt=BASE_BOLT, bore_d_mesh_mm=bores,
                bolt_passes_bore=bool(all(b is not None and b >= bolt_d + 0.4 for b in bores)),
                note="vendor bore ~4.8-4.9 mm round + teardrop tip (6.0 long): M4 passes with ~0.8 mm, M5 does not -> M4 primary; day-0 calipers", base_bottom_z=round(float(P[:, 2].min()), 2), base_footprint_x=[round(float(P[:, 0].min()), 1), round(float(P[:, 0].max()), 1)],
                base_footprint_y=[round(float(P[:, 1].min()), 1), round(float(P[:, 1].max()), 1)],
                base_on_deck_inside=bool(P[:, 0].min() > DECK["x"][0] and P[:, 0].max() < DECK["x"][1] and P[:, 1].min() > DECK["y"][0] and P[:, 1].max() < DECK["y"][1]),
                n_bottom_vertices=int(len(flat)))


SKIP_SO = {frozenset(s) for s in [
    ("carrier_u", "so100_deck"), ("so100_deck", "fasteners_so100"), ("so100_rest", "so100_deck"), ("so100_rest", "so100_stowed_switch"),
    ("so100_rest", "so100_stowed_lever"), ("so100_stowed_switch", "so100_stowed_lever"), ("so100_rest", "bus_adapter"),
    ("so100_deck", "pclip_moving"), ("pclip_moving", "fasteners_so100"), ("loop_anchor", "pclip_fixed"), ("loop_anchor", "stage_bracket"),
    ("carrier_u", "axle_strip_top"), ("carrier_u", "axle_strip_bottom"), ("carrier_u", "belt_clamp"), ("stage_service_loop", "pclip_moving"),
    ("stage_service_loop", "pclip_fixed"), ("stage_service_loop", "loop_anchor"), ("bumper_nose_5", "end_cap"), ("bus_adapter", "so100_deck")]} | A.SKIP | {
    frozenset(("carrier_u", n)) for n in ("axle_front_top", "axle_rear_bottom", "axle_front_bottom", "axle_rear_top", "pad_rear", "pad_front",
                                          "gt2_belt_6mm", "limit_switch_lever")}


def so100_interferences(r, Z=600.0):
    pl = [(n, wp) for n, prov, wp in parts(dict(z_arm=Z, reach=max(0.0, min(R_SOFT, r))), with_so100=False, with_clip=False)]
    if r < 0 or r > R_SOFT:                                   # hard stops: rebuild moving parts at the exact r
        pl = [(n, T(wp, r if mv else 0.0, 0, Z)) for n, prov, wp, mv in stage_local()] + [("stage_service_loop", T(p_loop(r), 0, 0, Z))]
    return [list(x) for x in interferences(pl, skip=SKIP_SO)]


def moving_vs_fixed_gaps(r_list=(-3.0, 0.0, 100.0, 200.0, 300.0, 339.0, 342.0)):
    """Minimum gap of every NEW moving part (universal-carrier boss region, deck, rest, switch, adapter, P-clip, heads) to every
    fixed stage part, across the reach range incl. both hard stops (OCC exact distance)."""
    new = ["carrier_u", "so100_deck", "so100_rest", "bus_adapter", "pclip_moving", "fasteners_so100"]
    st = stage_local()
    fixed = [(n, wp) for n, prov, wp, mv in st if not mv]
    out = {}
    for r in r_list:
        best = (1e9, None, None)
        for n, prov, wp, mv in st:
            if not mv or n not in new:
                continue
            s = T(wp, r, 0, 0).val()
            for fn, fw in fixed:
                if frozenset((n, fn)) in SKIP_SO and n == "carrier_u":
                    continue
                d = s.distance(fw.val())
                if d < best[0]:
                    best = (round(d, 2), n, fn)
        out[f"r{r:g}"] = best
    return out


def deck_vs_carrier_gaps():
    """Deck vs universal carrier (+ strips, wheels, axle heads, belt clamp, belt) at r = 0: the designed contacts are tongue-in-notch,
    foot on the web/boss top and skirt on the boss face; everything else must clear."""
    st = {n: wp for n, prov, wp, mv in stage_local()}
    d = st["so100_deck"].val()
    out = {}
    for n in ("axle_strip_top", "wheel_front_top", "wheel_rear_top", "axle_front_top", "axle_rear_top", "belt_clamp", "gt2_belt_6mm", "spine_2020"):
        out[n] = round(d.distance(st[n].val()), 2)
    inter = d.intersect(st["carrier_u"].val()).Volume()
    out["carrier_u_overlap_mm3"] = round(inter, 2)
    return out


def _bb_overlap(a, b, m=0.0):
    return not (a.xmax + m < b.xmin or b.xmax + m < a.xmin or a.ymax + m < b.ymin or b.ymax + m < a.ymin or a.zmax + m < b.zmin or b.zmax + m < a.zmin)


def elbow_on_universal_carrier():
    """FALLBACK CHECK: the elbow module (arm.py REV5.1, unchanged) on the universal carrier. Interference of the carrier with every
    elbow-module part at the arm.py check poses, with the REV5.1 carrier and with carrier_u (pass = no new pair, no larger volume),
    plus the min gap of the new boss to every elbow-module / stage part."""
    cases = [("default", 150.0, 0.7, 0.0, 600.0), ("stow", 0.0, 1.0, 180.0, 350.0), ("high_reach", 209.0, 0.4, 0.0, 945.0),
             ("hardstop_lo_elbow180", -3.0, 0.0, 180.0, 600.0), ("hardstop_hi_elbow180", 342.0, 1.0, 180.0, 600.0),
             ("cap_elbow0_grip1", 209.0, 1.0, 0.0, 600.0), ("r100_elbow90", 100.0, 0.5, 90.0, 600.0), ("r0_elbow45", 0.0, 0.0, 45.0, 600.0)]
    cu = p_carrier_u()
    bossl = box(BOSS["x"][0], BOSS["x"][1], BOSS["y"][0], BOSS["y"][1], BOSS["z"][0], BOSS["z"][1])
    out = {}
    for tag, r, go, th, Z in cases:
        pl = A._parts_at(r, go, Z, th)
        cs = {"rev51": [wp for n, prov, wp in pl if n == "carrier"][0].val(), "universal": T(cu, r, 0, Z).val()}
        boss = T(bossl, r, 0, Z).val(); bb_boss = boss.BoundingBox()
        res = {k: {} for k in cs}; gap = (1e9, None)
        for n, prov, wp in pl:
            if n == "carrier":
                continue
            sh = wp.val(); bb = sh.BoundingBox()
            for k, c in cs.items():
                if frozenset(("carrier", n)) in A.SKIP or not _bb_overlap(c.BoundingBox(), bb):
                    continue
                try:
                    v = c.intersect(sh).Volume()
                except Exception:
                    continue
                if v > 1.0:
                    res[k][n] = round(v, 1)
            if _bb_overlap(bb_boss, bb, 15.0):
                dd = boss.distance(sh)
                if dd < gap[0]:
                    gap = (round(dd, 2), n)
        old_p, new_p = res["rev51"], res["universal"]
        out[tag] = dict(rev51_carrier_pairs=old_p, universal_carrier_pairs=new_p, new_pairs=sorted(set(new_p) - set(old_p)),
                        boss_min_gap_mm=list(gap) if gap[1] else "> 15 mm to every part",
                        ok=set(new_p) <= set(old_p) and all(new_p[k] <= old_p.get(k, 0) + 1.0 for k in new_p))
    return out


def module_swap_check():
    """rev 2 (review): test the 'both modules on one stage' claim part by part, not only the carrier.
    (a) parts that STAY fitted in both modes (carrier_u, bin funnel clips) vs every elbow-module part at the arm.py check poses;
    (b) the SO-100 STAGE KIT (anchor, fixed P-clip, 5 mm nose, service loop) vs the elbow parts -> overlaps = must come off for the elbow;
    (c) the ELBOW STAGE KIT (ribbon floors, IDC, ribbon, USB loop, 15 mm nose) vs the SO-100 mode parts (stage kit, deck, loop) and the
        SO-100 links at stow / place_basket -> overlaps / close gaps = must come off for the SO-100."""
    cases = [("default", 150.0, 0.7, 0.0, 600.0), ("stow", 0.0, 1.0, 180.0, 350.0), ("hardstop_lo_elbow180", -3.0, 0.0, 180.0, 600.0),
             ("hardstop_hi_elbow180", 342.0, 1.0, 180.0, 600.0), ("r100_elbow90", 100.0, 0.5, 90.0, 600.0)]
    so_kit = [("loop_anchor", p_anchor()), ("pclip_fixed", p_pclip_fixed()), ("bumper_nose_5", p_nose5())]
    el_kit_names = ("ribbon_floor_1", "ribbon_floor_2", "ribbon_floor_3", "idc_fixed", "ribbon_10way", "usb_loop", "bumper_nose")
    clips = [(f"bin_funnel_clip_{'ab'[i]}", p_funnel_half(xa, xb)) for i, (xa, xb) in enumerate(CLIP_HALVES)]
    cu = p_carrier_u()

    def ov(a, b):
        sa, sb = a.val(), b.val()
        if not _bb_overlap(sa.BoundingBox(), sb.BoundingBox()):
            return 0.0
        try:
            return sa.intersect(sb).Volume()
        except Exception:
            return -1.0
    stays, so_vs_el = {}, {}
    for tag, r, go, th, Z in cases:
        pl = [(n, wp) for n, prov, wp in A._parts_at(r, go, Z, th) if n != "carrier"]
        st = {}
        for n, wp in pl:
            if frozenset(("carrier", n)) in A.SKIP:
                continue
            v = ov(T(cu, r, 0, Z), wp)
            if v > 1.0:
                st[f"carrier_u x {n}"] = round(v, 1)
            for cn, cw in clips:
                v = ov(cw, wp)
                if v > 0.0:
                    st[f"{cn} x {n}"] = round(v, 1)
        stays[tag] = st
        ks = {}
        loop = T(p_loop(max(-3.0, min(342.0, r))), 0, 0, Z)
        for kn, kw in so_kit + [("stage_service_loop", None)]:
            kwz = loop if kw is None else T(kw, 0, 0, Z)
            for n, wp in pl:
                if n in ("bumper_nose",) and kn == "bumper_nose_5":
                    continue          # the 5 mm nose REPLACES the 15 mm nose (same snap rim)
                v = ov(kwz, wp)
                if v > 1.0:
                    ks[f"{kn} x {n}"] = round(v, 1)
        so_vs_el[tag] = ks
    # (c) elbow stage kit vs SO-100 mode
    el_vs_so = {}
    for k in ("stow", "place_basket"):
        P = spec.SO100_POSES[k]; r, Z = P["reach"], P["z_arm"]
        el = {n: wp for n, prov, wp in A._parts_at(r, 0.7, Z, 0.0) if n in el_kit_names}
        so = [(n, wp) for n, prov, wp in parts(dict(z_arm=Z, reach=r, so100_q=P["q"]), with_so100=False, with_clip=False)
              if n in ("loop_anchor", "pclip_fixed", "stage_service_loop", "so100_deck", "so100_rest", "bus_adapter", "pclip_moving", "bumper_nose_5")]
        hits = {}
        for en, ew in el.items():
            for sn, sw in so:
                if en == "bumper_nose" and sn == "bumper_nose_5":
                    continue
                v = ov(ew, sw)
                if v > 1.0:
                    hits[f"{en} x {sn}"] = round(v, 1)
        lc = link_clearance(list(P["q"]), r, Z, links=MOVING_LINKS, extra=[(f"elbowkit_{en}_{k}", ew, np.zeros(3)) for en, ew in el.items()])
        lc = [x for x in lc if x[2].startswith("elbowkit_")]
        if lc and lc[0][0] < 5.0:
            hits[f"so100 links x {lc[0][2]}"] = lc[0][0]
        el_vs_so[k] = dict(overlaps_mm3=hits, so100_links_min=list(lc[0]) if lc else None)
    so_overlap = sorted({k.split(" x ")[0] for v in so_vs_el.values() for k in v})
    el_overlap = sorted({k.split(" x ")[0] for v in el_vs_so.values() for k in v["overlaps_mm3"]})
    return dict(stays_fitted_both_modes=["carrier_u", "bin_funnel_clip_a", "bin_funnel_clip_b"],
                stays_vs_elbow_parts=stays, stays_ok=all(not v for v in stays.values()),
                so100_kit_vs_elbow_parts=so_vs_el, so100_kit_parts_that_must_come_off_for_elbow=so_overlap,
                elbow_kit_vs_so100_mode=el_vs_so, elbow_kit_parts_that_must_come_off_for_so100=el_overlap,
                kits=dict(so100=SO_KIT, elbow=ELBOW_KIT),
                verdict="carrier_u + funnel clips are shared; the stage-fixed cable parts are per-module kits (swap ~30-45 min + TCP check)")


def lever_and_heads_check():
    """rev 2: (1) knuckle height over the lever footprint at the stow (contact) pose and the commanded preload pose -> lever press /
    overtravel; (2) M3 tongue heads vs the rest post (rev 1 hid this pair in SKIP)."""
    zp = rest_pad_z()
    out = {}
    for tag, q in (("stow_contact", STOW_Q), ("stow_cmd_preload", tuple(getattr(spec, "SO100_STOW_CMD_Q_RAD", STOW_Q)))):
        U = np.vstack(list(so_points_world(q, 0.0, 0.0, stride=1, links=["upper_arm", "lower_arm"]).values()))
        s = U[(U[:, 0] > -57.5) & (U[:, 0] < -50.5) & (U[:, 1] > -103.0) & (U[:, 1] < -101.0)]
        w = U[(U[:, 0] > REST["x"][0]) & (U[:, 0] < REST["x"][1]) & (U[:, 1] > REST["y"][0]) & (U[:, 1] < REST["y"][1])]
        zk = float(s[:, 2].min()) - zp if len(s) else None
        out[tag] = dict(knuckle_over_lever_above_pad_mm=None if zk is None else round(zk, 2),
                        knuckle_min_above_pad_mm=round(float(w[:, 2].min()) - zp, 2),
                        lever_overtravel_past_operate_mm=None if zk is None else round(LEVER_OP - max(zk, 0.0), 2))
    out["ok_overtravel_ge_3mm"] = bool(out["stow_contact"]["lever_overtravel_past_operate_mm"] is not None and out["stow_contact"]["lever_overtravel_past_operate_mm"] >= 3.0)
    rest = p_rest().val()
    heads = [h for h in heads_so100() if h[0].startswith("M3x30")]
    out["m3_heads_vs_rest_mm"] = [round(rest.distance(h[2].val()), 2) for h in heads]
    out["m3_counterbore_vs_rest_mm"] = [round(rest.distance(cyl(3.2, M3_SEAT_Z, PL_Z[1], x=xx, y=NOTCH_BOLT_Y).val()), 2) for xx in NOTCH_BOLTS_X]
    post = box(REST["x"][0], REST["x"][1], REST["y"][0], REST["y"][1], ZB_OFF, rest_pad_z()).val()     # post body without the ears
    out["rest_ear_heads_vs_post_wall_mm"] = [round(post.distance(h[2].val()), 2) for h in heads_so100() if h[0].startswith("M5x20 SHCS rest ear")]
    return out


# ---------------------------------------------------------------- robot_b reuse (box model + verified chains), patched to THIS geometry
def patch_robot_b():
    """Point cad/so100/B_final/robot_b.py (read-only file, patched in memory) at this module's geometry: universal carrier (striker
    kept, no B_final cut), new deck (no gusset / lip), rest post, adapter, P-clips, 5 mm nose, loop anchor; service-loop anchors."""
    import robot_b as B
    B._ST.clear()
    B._IMP.clear() if hasattr(B, "_IMP") else None

    def stage_parts0():   # rev 2: the knuckle RESTS on the pad -> the chains (5 mm link rule) see the pad CHAIN_PAD_DROP lower;
        # leaving / reaching the pad is checked against the real pad by rest_departure() for every chain's IN3a / U3 joint move
        if "chain_rest" not in _C:
            _C["chain_rest"] = p_rest(CHAIN_PAD_DROP)
        return [(n, prov, _C["chain_rest"] if n == "so100_rest" else wp, mv) for n, prov, wp, mv in stage_local()
                if n not in ("so100_stowed_lever", "fasteners_so100")]
    B.stage_parts0 = stage_parts0
    B.LEAD_FIX = np.array(PCLIP_FIX, float)
    B.LEAD_MOV0 = np.array(PCLIP_MOV, float)
    B.LEAD_L = LEAD_L
    B.NOSE_TIP_X = NOSE5_TIP
    if WRIST_CAM:   # rev 3: the wrist-camera housing + board ride the gripper link in EVERY B_final / verify_chains_cad check
        B._MESH["gripper"] = mesh_points("gripper")
    assert abs(B.PAN_X0 - PAN_X0) < 1e-9 and abs(B.ZB_OFF - ZB_OFF) < 1e-9 and abs(B.Y0 - Y0) < 1e-9
    return B


def _chain_worker_init():
    patch_robot_b()


def _chain_case(a):
    import paths_b as P
    sh, d, x, z, s = a
    C = P.pick_chain(sh, d, x, z, s, list(STOW_Q[:5]))
    S = C.summary()
    S.update(shelf=sh, depth=d, x_drop=x, shift=s, release=getattr(C, "release", None), roll_family=getattr(C, "roll_family", None))
    dep = {}
    for sg in S.get("segments", []):
        if sg.get("kind") == "joint" and (sg["seg"].startswith("IN3a") or sg["seg"].startswith("U3")):
            a0, a1 = (sg["frm"], sg["to"]) if sg["seg"].startswith("IN3a") else (sg["to"], sg["frm"])   # always stow -> away
            dep[sg["seg"].split()[0]] = rest_departure(a0, a1)
    S["rest_departure"] = dep
    if dep and not all(v["ok"] for v in dep.values()) and S["ok"]:
        S["ok"] = False; S["fail"] = dict(seg="rest departure", why=[k for k, v in dep.items() if not v["ok"]])
    return S


RESTING = ("upper_arm", "lower_arm")


def rest_departure(q_stow, q_away, n=40, link_min=5.0):
    """Joint move between the stow (knuckle ON the pad) and q_away, against the REAL pad: the resting links (upper/lower arm) must
    leave the pad monotonically (distance never drops by > 0.3 mm before it reaches link_min) and every other link keeps >= link_min
    from the rest post the whole way. Relative geometry only (rest and arm ride the same carrier): r = 0, z_arm = 0."""
    imp, lo, hi = _implicit("so100_rest_real", p_rest())
    q0 = np.array(list(q_stow) + [0.0] * (6 - len(q_stow)), float); q1 = np.array(list(q_away) + [0.0] * (6 - len(q_away)), float)
    rest_d, other_d, mono = [], [], True
    for k in range(n + 1):
        q = q0 + (q1 - q0) * k / n
        pts = so_points_world(q, 0.0, 0.0, stride=2, links=MOVING_LINKS)
        dr, do = 1e9, 1e9
        for ln, P in pts.items():
            sel = P[np.all((P > lo - 30) & (P < hi + 30), axis=1)]
            if not len(sel):
                continue
            dd = float(_dist(imp, sel).min())
            if ln in RESTING:
                dr = min(dr, dd)
            else:
                do = min(do, dd)
        if rest_d and rest_d[-1] < link_min and dr < rest_d[-1] - 0.3:
            mono = False
        rest_d.append(dr); other_d.append(do)
    k5 = next((i for i, v in enumerate(rest_d) if v >= link_min), None)
    return dict(ok=bool(mono and k5 is not None and min(other_d) >= link_min), monotonic=mono, start_mm=round(rest_d[0], 2),
                clear_5mm_at_fraction=None if k5 is None else round(k5 / n, 3),
                min_other_links_mm=None if min(other_d) > 1e8 else round(min(other_d), 1))


def run_chains(workers=6, quick=False):
    from concurrent.futures import ProcessPoolExecutor
    cases = [(sh, d, x, 0.0) for sh in ("low", "high") for d in (50.0, 100.0, 150.0) for x in (150.0, 220.0, 290.0)]
    cases += [(sh, d, 220.0, s) for sh in ("low", "high") for d in (50.0, 150.0) for s in (-10.0, 10.0, 15.0)]   # rev 2: +15 = band +5 + 10 mm tag error
    if quick:
        cases = [("low", 100.0, 220.0, 0.0)]
    z_hi = spec.SO100_HIGH_PICK_Z_ARM
    with ProcessPoolExecutor(max_workers=workers, initializer=_chain_worker_init) as ex:
        res = list(ex.map(_chain_case, [(sh, d, x, z_hi, s) for sh, d, x, s in cases]))
    for S in res:
        S.pop("segments", None)
    return res


def stow_lift_sweep(z_list=(300.0, 450.0, 600.0, 750.0, 900.0, 960.0), r_list=(0.0, 75.0, spec.SO100_STOW_R_MAX)):
    """Stowed arm carried through the lift range at r <= SO100_STOW_R_MAX: real meshes vs base / mast / head (robot_b.robot_clearance,
    patched stage) and vs this module's parts (link_clearance)."""
    B = patch_robot_b()
    out = []
    for z in z_list:
        for r in r_list:
            rc = B.robot_clearance(B.q_from(list(STOW_Q[:5])), r, z, stride=3, top=3)
            out.append(dict(z_arm=z, r=r, min=list(rc[0]) if rc else None))
    return out


# ================================================================ engineering / robustness
G = 9.81


PAY = float(spec.SO100_ITEM_MAX_KG["front_row_le_100mm"])   # rev 2: 0.25 kg (so100_on_stage.md rev 3; rev 1 used the withdrawn 0.30)
PK = "_payload%.2f" % PAY


def engineering():
    pk = spec.SO100_POSES
    qs = {k: list(v["q"]) for k, v in pk.items()}
    g = {}
    for k in ("stow", "pick_low", "pick_high", "place_basket"):
        P = pk[k]
        for pay in (0.0, PAY):
            g[f"{k}{'_payload%.2f' % PAY if pay else ''}"] = mass_groups(qs[k], P["reach"], P["z_arm"], pay)
    wl = {k: carrier_wheel_loads(v, pk[k.split("_payload")[0]]["reach"]) for k, v in g.items()}
    cm = {k: carriage_moment(v) for k, v in g.items()}
    # deck interface: overturning of (SO-100 + payload) about the deck foot front edge (x 14 + r), rear hold-down = 2x M3 at x -55 + r
    def deck_M(key, dyn=2.0, push_N=30.0):
        P = pk[key.split("_payload")[0]]
        r = P["reach"]
        it = [i for i in g[key]["items"] if i[0].startswith(("so100", "payload"))]
        Ms = sum(m * G * (c[0] - (BOSS["x"][1] + r)) / 1000.0 for _, m, c in it)
        tc = g[key]["tcp"]
        return round(Ms, 3), round(Ms * dyn + push_N * max(0.0, (tc[0] - (BOSS["x"][1] + r))) / 1000.0, 3)
    Mstat, Mdes = deck_M("pick_low" + PK)
    lever_rear = (BOSS["x"][1] - np.mean(NOTCH_BOLTS_X)) / 1000.0
    t_m3 = Mdes / lever_rear / 2
    m3_capacity = 2 * 4.4 * 8.0 * 8.0          # shear plug above the side-entry nut: 2 faces x 4.4 x 8 mm, 8 MPa interlayer (conservative)
    # LATERAL about X (rev 2: both directions, signed; rev 1 used abs(Mx) about the +Y edge only).
    # (a) toward +Y: pivot = foot +Y edge (y -68); only a push can drive it (the arm hangs to -Y); held by the rear M3 pair (y -92).
    # (b) toward -Y (basket side): pivot = foot -Y edge (y DECK_Y_SEAT); the SO-100 (y -110) and the drop line (y -160 / -260) are
    #     OUTSIDE the foot -> held by the 2 skirt M5 (y ~ -65) in vertical shear; the M3 pair (3.5 mm lever) is ignored.
    lat = {}
    y_skirt = (SKIRT["y"][0] + SKIRT["y"][1]) / 2.0
    for key in ("place_basket" + PK, "pick_low" + PK, "stow"):
        it = [i for i in g[key]["items"] if i[0].startswith(("so100", "payload"))]
        tc = g[key]["tcp"]; z_piv = pk[key.split("_payload")[0]]["z_arm"] + A.CAR_Z[1]
        M_neg = sum(m * G * (DECK_Y_SEAT - c[1]) / 1000.0 for _, m, c in it)          # > 0 = tips toward -Y
        push = max(30.0 * abs(tc[2] - z_piv), 30.0 * max(0.0, DECK_Y_SEAT - tc[1])) / 1000.0   # 30 N stall push at the TCP: sideways or down
        Md = 2.0 * max(0.0, M_neg) + push
        F_sk = Md / ((y_skirt - DECK_Y_SEAT) / 1000.0) / 2.0
        M_pos = push + 2.0 * max(0.0, sum(m * G * (c[1] - BOSS["y"][1]) / 1000.0 for _, m, c in it))   # about the +Y edge: gravity restores
        t_m3p = M_pos / ((BOSS["y"][1] - NOTCH_BOLT_Y) / 1000.0) / 2.0
        lat[key] = dict(M_static_toward_minusY_Nm=round(M_neg, 3), M_design_toward_minusY_Nm=round(Md, 3),
                        skirt_bolt_vertical_shear_each_N=round(F_sk, 1), skirt_bearing_MPa=round(F_sk / (5.0 * 6.0), 2),
                        skirt_sf=round(25.0 / (F_sk / 30.0), 1),
                        M_design_toward_plusY_Nm=round(M_pos, 3), rear_M3_tension_each_N=round(t_m3p, 1), rear_M3_sf=round(m3_capacity / max(t_m3p, 1e-6), 1))
    lat_w = max(lat, key=lambda k: lat[k]["skirt_bolt_vertical_shear_each_N"])
    rock_deg = math.degrees((SKIRT_HOLE_D - 5.0) / (y_skirt - DECK_Y_SEAT))
    # SO-100 base bolts: 7.5 N.m (30 N stall push at 250 mm) over the 69.7 mm front-rear bolt spacing, 2 bolts per side
    so_t = 7.5 / ((SO_HOLES[0][0] - SO_HOLES[2][0]) / 1000.0) / 2
    so_cap = 0.67 * 6 * (BB["af"] / math.sqrt(3.0)) * (PL_Z[1] - NUT_Z[1]) * 12.0   # punching plug: 2/3 of the hex perimeter x plate above the nut x 12 MPa
    # deck plate cantilever: front base bolts 44 mm ahead of the foot front, 12 mm plate, 120 wide
    sig_plate = 6 * Mdes * 1000.0 / (120.0 * 12.0 ** 2)
    # skirt bolts: bearing of M5 on the 14 mm boss and on the 6 mm skirt under the reversed moment + vertical inertia
    F_skirt = (Mdes / lever_rear + 2 * 1.2 * G) / 2
    # rest post: 0.5 kg x 3 g lateral at 85 mm, 20 x 32 section, printed on its side (bending in the layer plane)
    zp = rest_pad_z(); h_post = (zp - ZB_OFF) / 1000.0
    Mpost = 0.5 * 3 * G * h_post
    sig_post = 6 * Mpost * 1000.0 / (32.0 * 20.0 ** 2)
    # stage hard-stop crash with the SO-100 module: pad stiffness ~ 1 mm crush at 0.2 m/s (stall-speed upper bound)
    m_mov = g["stow"]["moving"]["mass_kg"]; E = 0.5 * m_mov * 0.2 ** 2; F_crash = 2 * E / 0.001
    return dict(groups={k: dict(carriage=v["carriage"], moving=v["moving"], total=v["total"], tcp=v["tcp"]) for k, v in g.items()},
                carrier_wheel_loads_N=wl, lift_carriage_moment=cm,
                deck=dict(M_static_Nm=Mstat, M_design_Nm=Mdes, design_case="pick_low, %.2f kg: 2 x static + 30 N servo push at the TCP" % PAY,
                          rear_M3_tension_each_N=round(t_m3, 1), rear_M3_capacity_N=round(m3_capacity), rear_M3_sf=round(m3_capacity / t_m3, 1),
                          lateral=lat, lateral_worst=lat_w, skirt_hole_d_mm=SKIRT_HOLE_D,
                          skirt_rock_if_loose_deg=round(rock_deg, 2),
                          plate_bending_MPa=round(sig_plate, 2), plate_sf=round(20.0 / sig_plate, 1),
                          skirt_bolt_shear_each_N=round(F_skirt, 1), skirt_bearing_MPa=round(F_skirt / (5.0 * 6.0), 2), skirt_sf=round(25.0 / (F_skirt / 30.0), 1)),
                so100_base_bolts=dict(bolt=BASE_BOLT, tension_each_N=round(so_t, 1), capacity_N=round(so_cap), sf=round(so_cap / so_t, 1),
                                      plate_above_nut_mm=round(PL_Z[1] - NUT_Z[1], 2)),
                rest_post=dict(height_mm=round(h_post * 1000, 1), M_Nm=round(Mpost, 2), stress_MPa=round(sig_post, 2), sf=round(15.0 / sig_post, 1)),
                crash=dict(moving_mass_kg=m_mov, energy_J=round(E, 4), pad_force_N=round(F_crash, 0),
                           tongue_shear_MPa=round(F_crash / (2 * 8.0 * 15.7), 2), tongue_sf=round(8.0 / (F_crash / (2 * 8.0 * 15.7)), 1)))


def robustness_table(eng):
    d, sb, rp, cr = eng["deck"], eng["so100_base_bolts"], eng["rest_post"], eng["crash"]
    wl = eng["carrier_wheel_loads_N"]
    ft = max(v["front_top_N"] for v in wl.values()); ftk = max(wl, key=lambda k: wl[k]["front_top_N"])
    lc = eng["lift_carriage_moment"]
    lw200 = max(v["lift_wheel_N_at_200_C1"] for v in lc.values())
    L = d["lateral"][d["lateral_worst"]]
    Lp = max(d["lateral"].values(), key=lambda v: v["rear_M3_tension_each_N"])
    cap = spec.SO100_ITEM_MAX_KG
    return [
        dict(load_path="Item + SO-100 links -> 6x STS3215 (12 V, 11 V hot: 2.29 N.m design capability)",
             load="%.2f kg <= 100 mm deep at true docking +15 mm (re-dock band %s + 10 mm tag error), arm mass x1.2" % (cap["front_row_le_100mm"], list(spec.SO100_DOCK_BAND_MM)),
             part="STS3215 (owned)", failure_mode="servo stall / sag", safety_factor="static ~3.14 / dynamic ~2.90 at 0.25 kg (+15 mm); 0.05 kg deep row static 3.04 (+20 mm)",
             note="cad/so100/B_final/so100_on_stage.md rev 3 s3 (not recomputed here). rev 2.1's 0.30 kg / +-10 mm rule is WITHDRAWN; caps spec.SO100_ITEM_MAX_KG "
                  "(0.25 front / 0.05 deep, 0.20 deep only if dynamic SF 2 is accepted)"),
        dict(load_path="SO-100 base -> 4x %s ISO 10642 countersunk through its own flange holes (~4.9 mm bore) -> side-entry nuts in the deck plate" % sb["bolt"],
             load="%.0f N per bolt (30 N stall push at 250 mm)" % sb["tension_each_N"],
             part="so100_deck plate (12 mm, printed flat)", failure_mode="nut punch-through", safety_factor=sb["sf"],
             note="nut under %.1f mm of plate, clamped between nut and flange; the base's own countersunk holes self-centre the heads; nothing drilled into the SO-100. "
                  "Bolt size = spec.SO100_BASE_BOLT (day-0 calipers)" % sb["plate_above_nut_mm"]),
        dict(load_path="Deck overturning toward +X (SO-100 + %.2f kg at pick_low) -> foot bearing on the web/boss top + rear 2x M3 in the web-notch nuts" % PAY,
             load="%.2f N.m design (%.2f static) -> %.0f N per M3" % (d["M_design_Nm"], d["M_static_Nm"], d["rear_M3_tension_each_N"]),
             part="carrier_u web (existing bridge nut slots)", failure_mode="nut shear-out of the web", safety_factor=d["rear_M3_sf"],
             note="the same 2 nuts that hold the elbow module's bridge tray; front side in compression on the web/boss top"),
        dict(load_path="Deck tipping toward -Y (basket side; SO-100 at y -110 and the drop line are OUTSIDE the foot y %.1f..-68) -> 2 skirt M5 in vertical shear" % DECK_Y_SEAT,
             load="%.2f N.m design (%.2f static, %s) -> %.0f N per bolt, %.1f MPa bearing" % (L["M_design_toward_minusY_Nm"], L["M_static_toward_minusY_Nm"], d["lateral_worst"],
                                                                                          L["skirt_bolt_vertical_shear_each_N"], L["skirt_bearing_MPa"]),
             part="deck skirt (6 mm) / boss", failure_mode="hole bearing / rock if the bolts relax", safety_factor=L["skirt_sf"],
             note="rev 2: close-fit %.1f mm skirt holes (rock <= %.2f deg if loose, rev 1 5.5 mm ~1 deg) + washers + paint mark on both heads; "
                  "the M3 pair has a 3.5 mm lever in this direction and is not counted" % (d["skirt_hole_d_mm"], d["skirt_rock_if_loose_deg"])),
        dict(load_path="Deck tipping toward +Y (push only: gravity restores) -> pivot at the foot +Y edge, rear M3 pair",
             load="%.2f N.m -> %.0f N per M3" % (Lp["M_design_toward_plusY_Nm"], Lp["rear_M3_tension_each_N"]), part="carrier_u web nuts",
             failure_mode="nut shear-out", safety_factor=Lp["rear_M3_sf"]),
        dict(load_path="Deck skirt -> 2x M5x20 along Y -> captive nuts in the universal-carrier boss (reversed +X moment + vertical inertia)",
             load="%.0f N shear per bolt" % d["skirt_bolt_shear_each_N"],
             part="skirt (6 mm) / boss (14 mm engagement)", failure_mode="hole bearing", safety_factor=d["skirt_sf"],
             note="bolts load the PETG in bearing in the layer plane; heads reachable from +Y with the SO-100 fitted"),
        dict(load_path="Deck plate cantilever: SO-100 front bolts 44 mm ahead of the foot", load="%.2f N.m" % d["M_design_Nm"], part="so100_deck",
             failure_mode="bending crack", safety_factor=d["plate_sf"], note="%.1f MPa in the layer plane vs 20 MPa (PETG at 60 %% infill, derated)" % d["plate_bending_MPa"]),
        dict(load_path="Moving group (carrier + deck + SO-100 + item) -> front-top V-wheel", load="%.1f N static (%s), no dynamic factor" % (ft, ftk), part="V-wheel (Delrin)",
             failure_mode="rim creep / flat spot", safety_factor="CREEP GUIDELINE ONLY: %.2f vs 30 N (NOT a SF-3 strength check)" % (30.0 / ft),
             note="accepted as a creep limit with a written rule: park retracted and unloaded (stow at r 0), check the eccentrics daily; B_final 22.6-27.8 N"),
        dict(load_path="Whole arm + SO-100 + item -> lift-carriage V-wheels (moment about the carriage face)",
             load="%.1f N per wheel (200 mm pairs, mast.py rev3e C1)" % lw200, part="lift carriage V-wheels",
             failure_mode="rim creep", safety_factor="CREEP GUIDELINE ONLY: %.2f vs 30 N" % (30.0 / lw200),
             note="C1 is already in mast.py rev3e (wheel pairs 200 mm); T8 gate 12 N.m (so100_on_stage.md rev 3)"),
        dict(load_path="Stowed arm resting on the rest post during driving (3 g sill shock, 0.5 kg)", load="%.2f N.m at the post root" % rp["M_Nm"], part="so100_rest",
             failure_mode="post crack", safety_factor=rp["sf"], note="printed on its side (bending in the layer plane); rev 2: the knuckle rests ON the pad (stowed torque limit)"),
        dict(load_path="Stage hard-stop crash with the SO-100 module (0.2 m/s, 1 mm TPU pad)", load="%.0f N" % cr["pad_force_N"], part="deck tongue in the web notch",
             failure_mode="tongue shear", safety_factor=cr["tongue_sf"], note="moving mass %.2f kg; stage software speed 50 mm/s gives 1/16 of this energy" % cr["moving_mass_kg"]),
        dict(load_path="SO-100 driving itself into the shelf / robot (self-tipping)", load="SO-100 can push 13-30+ N", part="whole robot",
             failure_mode="robot tips", safety_factor="by rule", note="spec SO100_LIMITS: pan Max_Torque_Limit 35 %, 50 % torque when empty, tilt guard, R9 lift interlock (FW2)"),
        dict(load_path="Item dropped on the bin rim -> funnel clip", load="%.2f kg from 20 mm" % PAY, part="bin_funnel_clip", failure_mode="clip pops off",
             safety_factor="> 10", note="2x M3 + nyloc through the wall per half; flare rises outboard so the item slides in"),
    ]


SO_KIT = ["loop_anchor (under the x -30 cheek M5)", "M5x35 cheek bolt (replaces the original M5)", "pclip_fixed", "bumper_nose_5 (5 mm)",
          "stage service loop (J12 + USB-C + SO100_STOWED pair, 330 mm)"]
ELBOW_KIT = ["ribbon_floor_1..3 (2x M5 T-nut each)", "idc_fixed", "ribbon_10way", "usb_loop", "original x -30 cheek M5 (arm.py length)", "bumper_nose (15 mm)"]


def assembly_sequence():
    nut = "%s nut x4 (ISO 4032 or DIN 934)" % BASE_BOLT
    return [
        dict(step=0, title="Day-0 gate (SO-100 go/no-go, ~3 h; cad/so100/B_final/so100_on_stage.md section 8) - BEFORE the 11.5 h deck print",
             parts=["SO-100 follower", "Waveshare Bus Servo Adapter (A)"], fasteners=[], tool="bench supply 7.0 V, laptop, calipers, luggage scale",
             direction="-", warnings=["ID / G1-G4 / SHELF gates first.",
                                      "MEAS base holes: vendor Base.stl shows a ~4.9 mm ROUND bore with a teardrop tip (6.0 mm is the teardrop LENGTH), countersink ~10-11 mm, at "
                                      "base-frame (+-27.7, -62.2) and (+-31.8, 7.5) mm. Try an M5 flat head: only if it DROPS THROUGH freely set spec.SO100_BASE_BOLT = 'M5'; "
                                      "otherwise keep 'M4' (default). Re-run arm_so100.py and print the deck from that run.",
                                      "MEAS the bus adapter outline (32 x 32 x 14 assumed) and the stowed lever switch travel (needs >= 5 mm total travel, operate ~1.5 mm).",
                                      "WOBBLE: bolt the arm to a scrap plate clamped on the extended stage (r 339) and push the gripper sideways by hand. If the tip moves more than "
                                      "a few mm under a light push, slow the pan moves or fit the elbow module.",
                                      "If day 0 fails, fit the elbow module (arm.py REV5.1); the universal carrier and the stage are the same."]),
        dict(step=1, title="Print + prepare (once, for BOTH modules)", parts=["carrier_u (REPLACES the REV5.1 carrier - print only this one)", "so100_deck", "so100_rest",
                                                                              "bumper_nose_5", "loop_anchor", "bin_funnel_clip x2"],
             fasteners=[], tool="A1, PETG / TPU", direction="-",
             warnings=["carrier_u is the REV5.1 carrier + the deck boss: print it INSTEAD of the REV5.1 carrier (same orientation, support under the boss underside and the C-pocket ledge). "
                       "A REV5.1 carrier printed by mistake costs 7 h and blocks the SO-100.",
                       "Deck: poke the 2 sacrificial 0.3 mm layers over the M3 seats through with a 3 mm drill by hand.",
                       "Drill the owned bin -Y wall 2x 3.4 mm per clip half (use the clip as the jig)."]),
        dict(step=2, title="Stage as arm.py steps 2-4 with carrier_u (wheels, strips, eccentrics set once)", parts=["carrier_u", "strips", "4 V-wheels", "spine"], fasteners=["as arm.py"],
             tool="as arm.py", direction="as arm.py", warnings=["Drop the 2 M5 nuts into the boss slots (from the top) before the deck goes on; the deck foot covers them."]),
        dict(step=3, title="Rest post + switch + bus adapter onto the deck (bench)", parts=["so100_rest", "SO100_STOWED lever switch (ex ELBOW_STOWED)", "bus adapter", "470 uF/35 V"],
             fasteners=["2x M5x20 SHCS (ears)", "2x M5 nut (side-entry into the deck)", "2x M2x12 + nut (switch)", "VHB + 1 cable tie (adapter)"],
             tool="4 mm hex key, 1.5 mm hex key", direction="nuts slide in from the deck -Y / +Y edges; bolts from the ear tops; switch from the pad top into its pocket",
             warnings=["Ears are offset (x -54 / -50): the post fits one way only.", "Switch roller stands 5 mm over the pad (pocket depth sets it, no adjustment).",
                       "Adapter tie: strap through the 2 slots and along the 2 mm groove in the deck underside; lock head ON TOP beside the adapter (nothing below the deck)."]),
        dict(step=4, title="SO-100 onto the deck (bench)", parts=["SO-100 follower"], fasteners=["4x %sx%d ISO 10642 countersunk (hex socket)" % (BASE_BOLT, BB["len"]), nut],
             tool="%s mm hex key (straight)" % ("2.5" if BASE_BOLT == "M4" else "3"),
             direction="bolts from the flange top down into the deck nuts", warnings=["The 4 holes form a trapezoid (55.4 front / 63.6 rear): one way only, pan 0 toward +X.",
                                                                                      "COUNTERSUNK heads only (the shoulder turns 2.6 mm above the flange over the front pair).",
                                                                                      "Nothing drilled into the SO-100; it goes back to the bench in 4 bolts."]),
        dict(step=4.5, title="Wrist camera onto the SO-100 gripper (bench, rev 3)", parts=["so100_wristcam_housing", "38 x 38 UVC board + M12 lens (Build18 line)",
                                                                                    "camera USB lead >= 1.0 m (JST-1.25 5-pin -> USB-A)"],
             fasteners=["2x M2x6 (board -> corner posts)", "1 mm VHB pad 20 x 20", "1 cable tie 2.5 mm (fixed-finger root)", "cable ties at every arm clip (report cable)"],
             tool="1.5 mm hex / PH0, side cutters", direction="housing saddle onto the fixed jaw -z face, tongue over the fixed-finger root; tie from the tongue slots round the root",
             warnings=["VHB ONLY on the fixed-jaw face x -6..15 (the moving-jaw clevis reaches the same height at x < -9: the plate is relieved there; never glue the jaw).",
                       "Cycle the gripper by hand over its full range: the tie and the cup must not touch the moving jaw (CAD min 2.4 mm vertical).",
                       "Route the lead with the stock servo leads; one tie at each clip; cut-to-length loops per report checks.wrist_camera.cable (every joint swept over its "
                       "FULL range, never taut). Rotate wrist_roll by hand -180..+180 and wrist_flex end to end: no tension, no snag.",
                       "Plug the lead into the deck USB socket (W5331 end of the stage loop); /dev/autocart_wristcam must appear."]),
        dict(step=5, title="Deck module onto the stage", parts=["deck + SO-100 + rest (one unit)"],
             fasteners=["2x M3x30 SHCS (tongue, existing web-notch nuts, heads at z +126)", "2x M5x20 SHCS + washer (skirt -> boss, along Y)"],
             tool="2.5 + 4 mm hex keys", direction="tongue down into the web notch, foot on the web/boss top, skirt against the boss +Y face; M3 from the top, M5 from +Y",
             warnings=["The deck must sit on the web/boss top, NOT on the aluminium axle strip (relief channel to y -95.5): check it does not rock before torquing.",
                       "Lift the (limp) arm off the rest to reach the M3 heads beside the post; the 4 deck bolts are otherwise reachable with the SO-100 fitted.",
                       "Washers under both skirt M5 heads, then a paint mark across head and skirt (check daily).",
                       "Fit bumper_nose_5 (snap over the end cap) - the 15 mm nose belongs to the elbow kit."]),
        dict(step=6, title="Stage cable service loop (SO-100 stage kit)", parts=["loop_anchor", "2 P-clips", "J12 4x 18 AWG + USB-C + ladder-B pair, flat-laced 18 x 6, 330 mm loop"],
             fasteners=["M5x35 replaces the x -30 cheek M5 (anchor clamped under its head)", "M5x16 + nyloc (fixed P-clip, along X)", "M5x20 + nyloc (moving P-clip)"],
             tool="4 mm hex key, 8 mm spanner", direction="-",
             warnings=["Elbow stage kit (3 ribbon floors, IDC, ribbon, USB loop) must be OFF: the anchor / fixed P-clip occupy the same space (report checks.module_swap).",
                       "Loop length 330 mm between the clips (mark the bundle). Cycle the stage -3..342 by hand: no tension at 342, no contact at -3."]),
        dict(step=7, title="Bin funnel clip (stays fitted in both modes)", parts=["bin_funnel_clip x2"], fasteners=["4x M3x12 + nyloc"], tool="2.5 mm hex key, 5.5 mm spanner",
             direction="U over the bin -Y wall, flare outboard", warnings=["Only the flare side faces out; the inner leg is the short one."]),
        dict(step=8, title="Bring-up + gates", parts=[], fasteners=[], tool="laptop", direction="-",
             warnings=["Stage HOME (striker kept on carrier_u). Stow: command spec.SO100_STOW_CMD_Q_RAD at the stowed torque limit -> knuckle RESTS on the pad, lever pressed "
                       "flush (>= 3 mm past its operate point); SO100_STOWED debounce %d ms." % getattr(spec, "SO100_STOWED_DEBOUNCE_MS", 150),
                       "E-stop limp test: the gripper swings onto the deck front edge.", "BT-2b drag, G-P, G5, M1 as so100_on_stage.md section 8."]),
        dict(step=9, title="Module swap = KIT swap (either direction, ~%d-%d min + post-mount TCP check / recalibration; day-0 decision, NOT a mid-demo swap)" % tuple(getattr(spec, "MODULE_SWAP_MIN", (30, 45))),
             parts=[], fasteners=[], tool="2.5 + 4 mm hex keys, 8 mm spanner", direction="-",
             warnings=["SO-100 -> elbow: unplug at the deck; OFF: deck unit (2x M3 + 2x M5), moving P-clip, then the SO-100 STAGE KIT: " + "; ".join(SO_KIT) + ". "
                       "ON: the ELBOW STAGE KIT: " + "; ".join(ELBOW_KIT) + "; then the bar (3x M5) + bridge tray (same 2x M3); set spec.END_EFFECTOR = 'elbow'. The boss nuts stay in the carrier.",
                       "elbow -> SO-100: the reverse; then step 8 (stow / SO100_STOWED / TCP check against the rest pad + deck front edge datums).",
                       "Only carrier_u and the bin funnel clip stay fitted in both modes (verified: report checks.module_swap)."]),
    ]


def print_list():
    est = lambda wp, mat, f: round(0.25 + wp.val().Volume() * 1e-3 * A.DENS[mat] * (f if mat != "TPU" else 1.0) / (16.0 if mat != "TPU" else 7.0), 1)
    rows = [("carrier_u (universal carrier, replaces the REV5.1 carrier)", "PETG", "standing on its bottom edge, 5 walls / 40 % infill, support only under the C-pocket upper ledge",
             p_carrier_u(), 1, 0.70),
            ("so100_deck", "PETG", "upside down (plate top on the bed): no supports; 5 walls / 40 %", p_deck(), 1, 0.60),
            ("so100_rest", "PETG", "on its +Y face; 4 walls", p_rest(), 1, 0.50),
            ("bumper_nose_5", "TPU 95A (bright colour)", "front face on the bed", p_nose5(), 1, 1.0),
            ("loop_anchor", "PETG", "flat", p_anchor(), 1, 0.6),
            ("bin_funnel_clip (ONE part number)", "PETG", "on its end", p_funnel_half(*CLIP_HALVES[0]), 3, 0.6)]
    if WRIST_CAM:
        rows.append(("so100_wristcam_housing (rev 3)", "PETG", "on its -X side wall (cup profile in the layer plane), 4 walls / 40 %, no support; "
                     "drill the 2 M2 tap holes to 1.6 mm by hand", p_wristcam_housing(), 1, 0.8))
    out = []
    for name, mat, orient, wp, qty, f in rows:
        m = "TPU" if "TPU" in mat else "PETG"
        out.append(dict(part=name, material=mat, orientation=orient, qty=qty, est_hours_each=est(wp, m, f),
                        mass_g_each=round(wp.val().Volume() * 1e-3 * A.DENS[m] * (f if m != "TPU" else 1.0), 1)))
    return out


def joints_json(pose=None):
    Z, r, q = pose_of(pose)
    Tw = link_T(q, r, Z)
    jf, _ = K.joint_frames(q_dict(q))
    M = mount_T(r, Z)
    mov = [n for n, prov, wp, mv in stage_local() if mv] + ["stage_service_loop (regenerated per reach)"]
    links_of = {}
    child = {j["name"]: j["child"] for j in K.JOINTS_DEF}
    downstream = {"shoulder_pan": MOVING_LINKS, "shoulder_lift": MOVING_LINKS[1:], "elbow_flex": MOVING_LINKS[2:], "wrist_flex": MOVING_LINKS[3:],
                  "wrist_roll": MOVING_LINKS[4:], "gripper": ["jaw"]}
    J = dict(
        z_arm=dict(type="prismatic", axis=[0, 0, 1], parts="every part of this module except bin_funnel_clip_* (base frame)", range=[spec.Z_ARM_MIN, spec.Z_ARM_MAX],
                   delta="translate by (z_arm - %.0f) along +Z" % Z, rule="the lift moves only with reach <= %.0f (SO100_LIFT_ONLY_AT_R_MAX)" % spec.SO100_LIFT_ONLY_AT_R_MAX),
        reach=dict(type="prismatic", axis=[1, 0, 0], parts=mov + ["so100_link_* (all)"], delta="translate by (reach - %.0f) along +X" % r, range=[0.0, R_SOFT],
                   hard_stops=[R_STOP_LO, R_STOP_HI], home_switch_trip_reach=A.HOME_TRIP_R,
                   urdf=dict(name="arm_joint", type="prismatic", lower=0.0, upper=R_SOFT / 1000.0, units="m"),
                   coupled=[dict(part="stage_service_loop", note="free-hanging 330 mm catenary between pclip_fixed %s and pclip_moving %s + reach" % (list(PCLIP_FIX), list(PCLIP_MOV)))],
                   rule="stowed arm only for reach <= %.0f" % spec.SO100_STOW_R_MAX),
        so100_mount=dict(type="fixed", parent="arm_link (reach origin = carrier at r 0)", child="so100_base", xyz_mm=list(MNT["urdf_fixed_joint"]["xyz_mm"]),
                         rpy=list(MNT["urdf_fixed_joint"]["rpy"]), parts=["so100_link_base", "so100_link_base_motor"],
                         note="SO-100 base frame: its -Y = world +X; base bottom = deck top = z_arm + %.0f" % ZB_OFF))
    for jd, jn in zip(K.JOINTS_DEF, JOINTS):
        p0, a0 = jf[jd["name"]]
        pw = (M @ np.r_[p0, 1.0])[:3]; aw = _Rz90 @ a0; aw = aw / np.linalg.norm(aw)
        J[jn] = dict(type="revolute", urdf_joint=jd["name"], parent=jd["parent"], child=jd["child"],
                     origin_at_exported_pose_mm=[round(float(v), 2) for v in pw], axis_at_exported_pose=[round(float(v), 4) for v in aw],
                     origin_in_parent_urdf_m=jd["xyz"], rpy_in_parent_urdf=jd["rpy"], axis_urdf=jd["axis"],
                     range_rad=[jd["lo"], jd["hi"]], value_at_export_rad=round(q[KJ.index(jd["name"])], 4),
                     parts=["so100_link_%s%s" % (l, s) for l in downstream[jd["name"]] for s in ("", "_motor") if any(("Motor" in m) == bool(s) for m in K.LINKS[l]["meshes"])],
                     actuator="Feetech STS3215 12 V (ID %d)" % (KJ.index(jd["name"]) + 1),
                     delta="rotate the listed parts about axis_at_exported_pose through origin_at_exported_pose by (q - value_at_export); apply joints base->tip")
    J["pan_deg"] = dict(type="none", parts=[], note="head subsystem")
    return dict(subsystem=NAME, revision=REVISION, end_effector_switch="spec.END_EFFECTOR (this module when 'so100')",
                exported_at_pose=dict(z_arm=Z, reach=r, so100_q_rad=[round(v, 4) for v in q]),
                frame="global (spec.py), mm; parts in out/arm_so100.step are at exported_at_pose", joints=J,
                tcp=dict(definition="so100_kin.TCP_IN_GRIPPER: (-17, -88, 0) mm in the URDF 'gripper' frame (88 mm along the fingers)",
                         at_export=[round(float(v), 1) for v in tcp(q, r, Z)]),
                poses=spec.SO100_POSES,
                sensors=dict(so100_stowed=dict(part="so100_stowed_switch", closes="roller lever free 5.0 mm over the pad, operates ~3.5 mm; the stowed knuckle rests ON the pad (>= 3 mm overtravel)",
                                              input="SO100_STOWED (ladder B 4.7k, ex ELBOW_STOWED)", debounce_ms=getattr(spec, "SO100_STOWED_DEBOUNCE_MS", 150)),
                             **({"wrist_camera": dict(part="so100_wristcam (38 x 38 UVC + M12) in so100_wristcam_housing", ros_frame="wrist_camera_link / wrist_camera_optical_frame",
                                                      **wristcam_frame())} if WRIST_CAM else {})),
                mesh_source=dict(path=os.path.relpath(VEND, CAD), license="Apache-2.0 (TheRobotStudio/SO-ARM100)", license_files=[os.path.relpath(p, CAD) for p in LICENSE_FILES]))


OPEN_ISSUES = [
    "SO-100 base holes: vendor mesh bore ~4.9 mm round + teardrop tip, countersink ~10-11 mm -> M4 ISO 10642 primary (spec.SO100_BASE_BOLT); day-0 calipers before the deck print.",
    "Bus adapter outline (32 x 32 x 14) is an estimate; MEAS on day 0 (fixing = VHB + 1 tie in a recessed underside groove).",
    "SO100_STOWED lever: roller 5.0 mm over the pad, operates ~3.5, knuckle rests at 0 -> >= 3 mm overtravel IF the switch's total travel is >= 5 mm; bench-check the real switch "
    "(ex ELBOW_STOWED part) and the ladder-B bands on day 0.",
    "The stowed arm may ride the stage only for reach <= 150 (at r 339 the hanging gripper is 2-3 mm over the nose): chains already stow at r 0; firmware/bridge must enforce it.",
    "carrier_u boss underside (z_arm + 100, 20 x 35 mm overhang) prints with an easy-remove support (REV5.1 carrier already needs one under its C-pocket ledge).",
    "Module swap is a KIT swap (~30-45 min + TCP check): the SO-100 stage kit (anchor, M5x35 cheek bolt, fixed P-clip, 5 mm nose) and the elbow stage kit (3 ribbon floors, IDC, "
    "ribbon, USB loop, original cheek bolt, 15 mm nose) overlap. Optional later: a shared anchor position so the cheek bolt is not disturbed at each swap.",
    "Front-top carrier V-wheel and lift-carriage wheels are checked against the 30 N CREEP guideline only (not SF 3): park retracted, check eccentrics daily.",
    "Upright arm on a 339 mm cantilevered 2020 on V-wheels: stiffness not modelled; day-0 hand-push wobble check (step 0).",
    "Statics only for the SO-100 (B_final loads.md rev 3); MuJoCo tip-over gate M1 with the SO-100 mass model still to run (sim owner).",
    "Waveshare adapter USB single point of failure, 12 V surface-charge rule, open-loop grasp gate G-P: unchanged from so100_on_stage.md section 9.",
    "rev 3 wrist camera: 38 x 38 board hole pitch (34 mm assumed), holder height (14) and lead length (>= 1.0 m needed) are MEAS items on day 0; "
    "the cup is 37 g with the board (loads_b booked 25 g): SF re-checked (checks.wrist_camera.servo_sf). The camera can strike the deck front "
    "edge in an e-stop fold only if the limp check below says so (checks.limp_wrist_vs_parts includes the housing).",
]
CHANGE_REQUESTS = [
    dict(id="CR-SO-2", to="arm (arm.py owner) / build plan", change="Print the carrier ONCE as arm_so100.p_carrier_u (universal: REV5.1 carrier + deck boss) for BOTH modules. "
         "arm.py's print_list still lists the REV5.1 carrier: replace that row by carrier_u (note: support under the boss underside) so only one carrier is ever printed. "
         "arm.py geometry is otherwise untouched and verified on carrier_u (report checks.elbow_module_on_universal_carrier, checks.module_swap)."),
    dict(id="CR-SO-3", to="build plan / team purchases", change="KEEP the team-bought elbow SER0044 #3 until the SO-100 passes day 0: the elbow module is the live fallback (B_final s6.2 'cancel' is withdrawn while both modules are kept)."),
    dict(id="CR-SO-4", to="integration (assembly.py)", change="Select the arm module by spec.END_EFFECTOR: 'so100' -> import arm_so100 (parts/build, out/arm_so100_report.json mass_breakdown keys carried_by_lift_carriage + "
         "moving_stage_plus_gripper, out/arm_so100_joints.json incl. 6 SO-100 axes and the so100_mount fixed joint); 'elbow' -> arm.py as today. Poses from spec.SO100_POSES; stow = spec.SO100_STOW_Q_RAD "
         "(contact pose; command spec.SO100_STOW_CMD_Q_RAD)."),
    dict(id="CR-SO-5", to="elec", change="B_final E1-E6 (F7 10 A -> J12 ARM 12V, delete PWM_GRIP/GRIP_FB/PWM_ELBOW + gripper board in SO-100 mode, SO100_STOWED on ladder B, TB4 #2 = ARM USB, "
         "budget, 330 mm service loop). The stage-fixed cable parts are PER-MODULE KITS (they overlap): SO-100 kit = J12 + USB-C + ladder-B pair in the 330 mm loop from loop_anchor; "
         "elbow kit = ribbon/IDC + USB loop. Name the connectors so the swap is plug-for-plug at the stage bracket."),
    dict(id="CR-SO-6", to="fw", change="B_final FW1/FW2 + this module: base drive only with SO100_STOWED closed, debounced spec.SO100_STOWED_DEBOUNCE_MS (150 ms); stowed arm only at reach <= "
         "spec.SO100_STOW_R_MAX; lift only at reach <= 150; R9; module feature flag from END_EFFECTOR (HELLO grip/elbow features 0 in SO-100 mode)."),
    dict(id="CR-SO-7", to="sw", change="B_final SW1-SW4 (so100_driver, CONTRACT v1.3, xacro end_effector:=so100, missions). Stow: command spec.SO100_STOW_CMD_Q_RAD (0.01 rad past knuckle contact) at the "
         "stowed torque limit (30 %), so the knuckle RESTS on the pad (no hover). Re-dock band spec.SO100_DOCK_BAND_MM (-10..+5); item caps spec.SO100_ITEM_MAX_KG (0.25 / 0.05). "
         "Calibration jig step uses the rest pad (knuckle) + deck front edge as datums. Chains: out/arm_so100_report.json checks.chains."),
    dict(id="CR-SO-8", to="sim", change="B_final SIM1 (gate M1: tip-over with the SO-100 mass model, >= 15 N) using out/arm_so100_report.json mass_breakdown.by_pose (0.25 kg payload rows)."),
    dict(id="CR-SO-9", to="base (base.py) / build plan", change="Bin funnel clip (2 halves) on the bin -Y rim: drill the owned bin wall 2x 3.4 mm per half; the flare sits 10 mm behind the base outline "
         "(y -215 vs -205) at z 204..219 - accept or shorten the flare to y -208 (then re-run the drop chains)."),
    dict(id="CR-SO-10", to="cad/so100/B_final owner (so100_on_stage.md + module_swap_check.py)", change="Update so100_on_stage.md s7 CAD-1 and the comparison table to the interface ACTUALLY BUILT: "
         "boss x -21..14, y -88..-68, z_arm +100..+116 with 2x M5 along Y (heads on the +Y skirt); deck tongue in the web notch with 2x M3x30 (existing bridge nuts); SO-100 base by 4 countersunk "
         "bolts through its own flange holes (M4 primary, ~4.9 mm bore); NO clamp bars, NO 4x M5 vertical boss, NO rear lip. Swap time 30-45 min (kit swap). Re-run module_swap_check.py against "
         "arm_so100.p_carrier_u / p_deck. Info: B_final defects fixed here: the carrier cut below z_arm + 52 removed the home-switch striker; the deck front gusset hits pad_front at r 342."),
    dict(id="CR-SO-11", to="sheet (notes only, no line change)", change="Build18 list unchanged ($494.87). Notes: carrier printed as carrier_u; SER0044 #2 = elbow-module gripper (fallback) / spare in SO-100 mode; "
         "4x M4x20 ISO 10642 countersunk + 4 M4 nuts (or M5x25 if day 0 says so), 2x M3x30 SHCS from lab stock."),
]


def review_resolution(bh, dvc, lh, swap, eng, chains):
    d = eng["deck"]; L = d["lateral"][d["lateral_worst"]]
    wl = max(v["front_top_N"] for v in eng["carrier_wheel_loads_N"].values())
    dep_ok = all(v["ok"] for S in chains for v in S.get("rest_departure", {}).values()) if chains else None
    return [
        dict(priority="high", item="Base holes are ~4.9 mm round (6.0 = teardrop length); M4 fallback did not fit the M5 nut slots",
             resolution="fixed", action="Mesh re-measured (bore %s mm). One constant spec.SO100_BASE_BOLT = 'M4' (primary) | 'M5' drives the deck holes (4.5 / 5.5), nut slots "
                                          "(7.3 x 3.5 / 8.3 x 5.0), head keep-outs, punch capacity, assembly text and BOM. Docstring, day-0 MEAS step, interface text corrected."
                                          % bh.get("bore_d_mesh_mm"),
             verified="checks.so100_base: bolt_passes_bore=%s; base-bolt punch SF %s" % (bh.get("bolt_passes_bore"), eng["so100_base_bolts"]["sf"])),
        dict(priority="high", item="Deck details: strip contact, 1 mm M3 ledge, M5 nut slot height", resolution="fixed",
             action="(a) relief channel to y -95.5 and tongue / foot start at y -95.5 (strip y -99..-96): deck seats only on web + boss top; (b) M3x30, head seat raised to "
                    "z +126 (6 mm under the head) with a modelled 0.3 mm sacrificial bridge; (c) every M5 nut slot 5.0 mm (boss slots y -80.5..-75.5, rest-ear slots z 123.5..128.5).",
             verified="deck_vs_carrier axle_strip_top = %s mm (rev 1: 0.0), carrier overlap %s mm3; interferences 0" % (dvc.get("axle_strip_top"), dvc.get("carrier_u_overlap_mm3"))),
        dict(priority="high", item="Stowed switch had ~1 mm margin (knuckle hovering 6 mm)", resolution="fixed",
             action="Knuckle RESTS on the pad (KNUCKLE_GAP 0, pad z generated from contact); lever free 5.0 / operate ~3.5 over the pad; stow command spec.SO100_STOW_CMD_Q_RAD "
                    "presses 0.01 rad (~1.2 mm) further at the stowed torque limit; firmware debounce 150 ms requested (CR-SO-6). Chains see the pad 6 mm lower and every chain's "
                    "IN3a / U3 joint move is checked against the real pad (monotonic departure, other links >= 5 mm).",
             verified="lever overtravel past operate %s mm at contact (ok_overtravel_ge_3mm=%s); chain departures all ok=%s" % (
                 lh["stow_contact"]["lever_overtravel_past_operate_mm"], lh["ok_overtravel_ge_3mm"], dep_ok)),
        dict(priority="high", item="'One harness, 10-minute swap' not delivered", resolution="fixed (stated honestly + tested)",
             action="Step 9 rewritten as two explicit stage kits (SO_KIT / ELBOW_KIT), 30-45 min + TCP check, day-0 decision not mid-demo (spec.MODULE_SWAP_MIN). New "
                    "module_swap_check(): parts that stay in both modes vs every elbow part at 5 poses; SO-100 kit vs elbow parts; elbow kit vs SO-100 mode incl. links.",
             verified="stays_ok=%s; SO-100 kit off for elbow: %s; elbow kit off for SO-100: %s" % (swap.get("stays_ok"), swap.get("so100_kit_parts_that_must_come_off_for_elbow"),
                                                                                                swap.get("elbow_kit_parts_that_must_come_off_for_so100"))),
        dict(priority="high", item="spec.py / this file behind so100_on_stage.md rev 3", resolution="fixed here; doc side = CR-SO-10",
             action="New spec.py block appended (append-only): SO100_ITEM_MAX_KG 0.25 / 0.05 (0.20 deep if dynamic SF 2), SO100_DOCK_BAND_MM (-10, +5), ITEM_MAX_KG_ACTIVE, "
                    "SO100_BASE_BOLT, stow contact + command poses, debounce, MODULE_SWAP_MIN. engineering() payload 0.25 kg; robustness row quotes rev 3 (3.14 / 2.90 at +15 mm). "
                    "Chains add a +15 mm docking shift (band +5 + 10 mm tag error). Doc / module_swap_check.py update requested (CR-SO-10).",
             verified="report summary item_caps_kg / dock_band_mm; chains %s" % ("%d/%d" % (sum(1 for S in chains if S["ok"]), len(chains)) if chains else "not run")),
        dict(priority="medium", item="Missing -Y (basket side) tipping case", resolution="fixed",
             action="engineering(): signed moments about both foot edges for place_basket / pick_low / stow; -Y carried by the 2 skirt M5 in vertical shear; close-fit 5.2 mm "
                    "skirt holes, washers + paint mark (assembly step 5).",
             verified="worst %s: %.0f N per bolt, %.1f MPa, SF %s; rock if loose %.2f deg" % (d["lateral_worst"], L["skirt_bolt_vertical_shear_each_N"], L["skirt_bearing_MPa"],
                                                                                         L["skirt_sf"], d["skirt_rock_if_loose_deg"])),
        dict(priority="medium", item="Only one carrier must be printed", resolution="change request (arm.py not owned) + build text",
             action="CR-SO-2 asks the arm.py owner to replace the REV5.1 carrier row by carrier_u; print_list / step 1 say 'print only this one'.", verified="-"),
        dict(priority="medium", item="Bus-adapter tie under the deck in the 2 mm gap; docstring vs code", resolution="fixed",
             action="Strap now runs in a 2 mm groove recessed into the deck underside (nothing below z +120); lock head on top; docstring matches the code.",
             verified="moving_vs_fixed_min_gap / interferences unchanged"),
        dict(priority="medium", item="Front-top wheel labelled SF; stale C1 issue / CR-SO-1", resolution="fixed",
             action="Robustness rows say 'CREEP GUIDELINE ONLY' (%.1f N vs 30 N = %.2f, not SF 3) with the written parking / eccentric rule; C1 open issue and CR-SO-1 "
                    "removed (mast.py rev3e has 200 mm pairs); only the 200 mm figure is quoted." % (wl, 30.0 / wl), verified="robustness.load_paths"),
        dict(priority="low", item="Clean-ups", resolution="fixed",
             action="Interface text says countersunk; redundant NUT_Z term removed from the punch formula; so100_rest vs fasteners_so100 un-skipped (this exposed the rest-ear "
                    "M5 heads overlapping the post wall by 0.25 mm -> ear bolts moved 0.75 mm outboard) + explicit M3-head check; step 5 notes lifting the limp arm.",
             verified="lever_and_heads: M3 heads vs rest %s mm, ear heads vs post wall %s mm" % (lh["m3_heads_vs_rest_mm"], lh["rest_ear_heads_vs_post_wall_mm"])),
        dict(priority="low", item="Day-0 wobble check", resolution="added", action="Assembly step 0: hand-push wobble test on the extended stage before committing.", verified="-"),
    ]


# ================================================================ main
if __name__ == "__main__":
    t0 = time.time()
    QUICK = bool(os.environ.get("ARM_SO100_QUICK"))
    RENDER = not QUICK and "--no-render" not in sys.argv
    log = lambda *a: print("[%4.0fs]" % (time.time() - t0), *a, flush=True)
    for f in glob.glob(os.path.join(STL_DIR, f"{NAME}__*.stl")):
        os.remove(f)
    if RENDER:
        for f in glob.glob(os.path.join(OUT, f"{NAME}_*.png")):
            os.remove(f)

    # ---- interferences (CQ solids, SO-100 mode) across the reach incl. both hard stops
    inter = {}
    for r in ((0.0, 342.0) if QUICK else (-3.0, 0.0, 150.0, 339.0, 342.0)):
        inter[f"r{r:g}"] = so100_interferences(r)
        log("interferences r", r, inter[f"r{r:g}"])
    gaps = moving_vs_fixed_gaps((-3.0, 342.0) if QUICK else (-3.0, 0.0, 100.0, 200.0, 300.0, 339.0, 342.0))
    log("moving vs fixed", gaps)
    dvc = deck_vs_carrier_gaps(); log("deck vs carrier", dvc)
    bh = base_vs_heads(); log("base vs heads", bh)

    # ---- SO-100 links vs module/stage parts (real meshes) at the named poses
    pk = spec.SO100_POSES
    pose_clear = {}
    for k, P in pk.items():
        lc = link_clearance(list(P["q"]), P["reach"], P["z_arm"])
        pose_clear[k] = lc[:4]
    for r in (0.0, spec.SO100_STOW_R_MAX):   # knuckle ON the pad by design: resting links vs so100_rest reported in rest_pad, not here
        pose_clear[f"stow_r{r:g}"] = [x for x in link_clearance(list(STOW_Q), r, 600.0) if not (x[1] in RESTING and x[2] == "so100_rest")][:4]
    pose_clear["stow"] = [x for x in link_clearance(list(STOW_Q), 0.0, 300.0) if not (x[1] in RESTING and x[2] == "so100_rest")][:4]
    # limp check: knuckle on the pad (q2 -> knuckle contact), gripper swings to the deck front
    limp = {}
    for q4 in (STOW_Q[3], 1.04, 1.08, 1.12, 1.16, 1.2):
        qq = list(STOW_Q); qq[3] = q4
        lc = link_clearance(qq, 0.0, 600.0, links=["gripper", "jaw", "wrist"])
        limp[f"wrist_flex_{q4:.2f}"] = lc[0]
    rest_lc = link_clearance(list(STOW_Q), 0.0, 600.0, links=["upper_arm", "lower_arm"])
    zp = rest_pad_z()
    log("pose clearances", json.dumps(pose_clear)[:900])
    log("limp", limp, "rest", rest_lc[:2], "pad z", zp)

    lh = lever_and_heads_check(); log("lever / heads", lh)
    wc = wristcam_report() if WRIST_CAM else dict(enabled=False)
    log("wrist camera", json.dumps({k: wc.get(k) for k in ("mass", "self_clearance", "servo_sf")}, default=str)[:1500])
    log("wrist camera cable", json.dumps({k: wc.get("cable", {}).get(k) for k in ("camera_lead_needed_mm", "all_never_taut", "all_bend_ok")}))
    dep_named = {k: rest_departure(STOW_Q, P["q"]) for k, P in pk.items() if k != "stow"}
    log("rest departure (named poses)", dep_named)
    # ---- elbow module on the universal carrier + kit-swap check
    elbow = elbow_on_universal_carrier() if not QUICK else {}
    swap = module_swap_check() if not QUICK else {}
    log("module swap", json.dumps({k: swap.get(k) for k in ("stays_ok", "so100_kit_parts_that_must_come_off_for_elbow", "elbow_kit_parts_that_must_come_off_for_so100")}))
    log("elbow on carrier_u", json.dumps({k: (v["ok"], v["new_pairs"], v["boss_min_gap_mm"]) for k, v in elbow.items()}))

    # ---- engineering
    eng = engineering()
    log("eng deck", eng["deck"], "base bolts", eng["so100_base_bolts"], "rest", eng["rest_post"])
    log("wheels", {k: v["front_top_N"] for k, v in eng["carrier_wheel_loads_N"].items()})
    log("lift moment", eng["lift_carriage_moment"])

    # ---- verified chains (B_final paths_b, patched to this geometry + this stow) and stowed lift sweep
    chains, sweep = [], []
    if not QUICK:
        chains = run_chains(workers=8)
        for S in chains:
            log("chain", S["name"], "OK" if S["ok"] else "FAIL %s" % S["fail"], "link", S["min_link"], "item", S["min_item"], "stage", S["min_stage_shelf"])
        sweep = stow_lift_sweep()
        log("stow lift sweep min", min((s["min"][0], s["z_arm"], s["r"], s["min"][1:]) for s in sweep if s["min"]))

    pr = {n: (check_printable(n, wp) or ["ok"]) for n, wp in PRINTED.items()}
    pl_items = print_list()
    g_exp = mass_groups(list(STOW_Q), spec.DEFAULT_POSE["reach"], spec.DEFAULT_POSE["z_arm"])
    rows = []
    for n, prov, wp, mv in stage_local():
        rows.append(dict(name=n, provenance=prov, moving=mv, mass_kg=round(part_mass(n, prov, wp), 4),
                         bbox_local_r0_z0=A.bbox(wp) if hasattr(A, "bbox") else None))
    for ln, L in K.LINKS.items():
        rows.append(dict(name="so100_link_" + ln, provenance="owned", moving=True, mass_kg=SO_BASE_MASS if ln == "base" else L["mass"],
                         source="vendor URDF/STL (Apache-2.0)"))
    ok_chains = sum(1 for S in chains if S["ok"])
    report = dict(
        revision=REVISION,
        summary=dict(
            module="SO-ARM100 (team-owned, 12 V STS3215) on a printed deck on the UNIVERSAL carrier; DEFAULT end effector (spec.END_EFFECTOR = 'so100')",
            fallback="arm.py REV5.1 elbow module fits the same carrier_u unchanged (elbow_on_universal_carrier); stage-fixed cable parts are per-module kits (module_swap)",
            interferences_total=sum(len(v) for v in inter.values()),
            chains_pass="%d/%d" % (ok_chains, len(chains)) if chains else "not run (quick)",
            min_chain_link_mm=min((S["min_link"] for S in chains), default=None), min_chain_item_mm=min((S["min_item"] for S in chains if S["min_item"] is not None), default=None),
            min_chain_stage_shelf_mm=min((S["min_stage_shelf"] for S in chains), default=None),
            stow_lift_sweep_min=min(((s["min"][0], s["z_arm"], s["r"], s["min"][1], s["min"][2]) for s in sweep if s["min"]), default=None),
            rest_pad_z_rel=zp, stow_q_rad=list(STOW_Q),
            item_caps_kg=spec.SO100_ITEM_MAX_KG, dock_band_mm=spec.SO100_DOCK_BAND_MM, base_bolt=BASE_BOLT,
            wrist_camera=(dict(mass_kg=wc["mass"]["total_kg"], self_clearance_min_mm=min(v["min_mm"] for v in wc["self_clearance"].values()),
                               cable_all_joints_never_taut=wc["cable"]["all_never_taut"], camera_lead_needed_mm=wc["cable"]["camera_lead_needed_mm"],
                               servo_sf_front_row_0p25=wc["servo_sf"].get("front_row_0p25kg_le100mm_band")) if WRIST_CAM else "off")),
        interface=dict(
            carriage="UNCHANGED: stage bracket 4x M5 on 40 (Y) x 120 (Z) at the lift-carriage face x -125 (spec CARRIAGE_*)",
            carrier_universal=dict(boss=BOSS, boss_bolts="2x M5x20 along Y at x %s, z_arm + %.0f; nuts drop into slots from the boss top" % (list(BOSS_BOLT_X), BOSS_BOLT_Z),
                                   notch="web notch x %s (arm.py BR_X) + 2x M3 side-entry nuts at x %s, y %.0f (arm.py bridge nuts)" % (list(NOTCH_X), list(NOTCH_BOLTS_X), NOTCH_BOLT_Y),
                                   unchanged=["C-pocket + 3x M5 bar bolts (elbow module)", "belt jaw + belt clamp", "home-switch striker", "wheel bosses / axle bores", "ribbon groove"],
                                   b_final_bug_fixed="B_final 'cut below z_arm + 52' removed the home-switch striker (z +30..+40) - not done here"),
            deck=dict(plate_z_rel=PL_Z, x=DECK["x"], y=DECK["y"], tongue=TONGUE, foot=FOOT, skirt=SKIRT,
                      b_final_bug_fixed="B_final front gusset (x 41..49, z +86..+124) would hit pad_front (x 383..388, z +96..+116) at the r 342 hard stop: deleted"),
            so100_base=dict(holes_xy_r0=SO_HOLES, bolts="4x %sx%d ISO 10642 COUNTERSUNK (spec.SO100_BASE_BOLT), side-entry nuts at z_arm + %.1f..%.1f" % ((BASE_BOLT, BB["len"]) + tuple(NUT_Z)),
                            vendor_hole="~4.9 mm round bore + teardrop tip (6.0 = teardrop length), countersink ~10-11 mm", check=bh),
            module_connector="the stage service loop (J12 ARM 12V XT30 + USB-C + SO100_STOWED pair) ends at the deck; the stage-fixed cable parts are a per-module KIT (checks.module_swap)",
            module_swap="kit swap ~30-45 min + post-mount TCP check / recalibration (spec.MODULE_SWAP_MIN): day-0 decision, not a mid-demo swap",
            nose=dict(so100="bumper_nose_5 tip x %.0f" % NOSE5_TIP, elbow="bumper_nose 15 mm tip x 407 (arm.py)")),
        parts=rows, total_mass_kg=g_exp["total"]["mass_kg"], cg_global_mm=g_exp["total"]["cg"],
        mass_breakdown=dict(carried_by_lift_carriage=dict(mass_kg=g_exp["carriage"]["mass_kg"], cg_global_mm=g_exp["carriage"]["cg"]),
                            moving_stage_plus_gripper=dict(mass_kg=g_exp["moving"]["mass_kg"], cg_global_mm=g_exp["moving"]["cg"],
                                                          note="key kept for assembly.py: moving = carrier_u + wheels + deck + rest + SO-100 (stowed) at DEFAULT_POSE reach"),
                            by_pose=eng["groups"]),
        checks=dict(interferences=inter, moving_vs_fixed_min_gap=gaps, deck_vs_carrier=dvc, so100_links_vs_parts=pose_clear,
                    limp_wrist_vs_parts=limp, rest_pad=dict(z_rel=zp, knuckle_gap_mm=KNUCKLE_GAP, knuckle_vs_rest=rest_lc[:3], lever_free_above_pad_mm=LEVER_FREE,
                                                                     lever_operate_above_pad_mm=LEVER_OP, lever_and_heads=lh, departure_named_poses=dep_named,
                                                                     chain_model="chains see the pad %.0f mm lower (5 mm link rule); departure vs the real pad in chains[*].rest_departure" % CHAIN_PAD_DROP),
                    wrist_camera=wc, elbow_module_on_universal_carrier=elbow, module_swap=swap, stow_lift_sweep=sweep, printability=pr,
                    chains=dict(source="cad/so100/B_final/paths_b.py pick_chain (read-only), robot_b patched in memory to this geometry and stow",
                                thresholds=dict(link_mm=5.0, item_mm=10.0, stage_shelf_mm=10.0, cable_swing_mm=25.0), results=chains)),
        engineering=eng,
        robustness=dict(requirement=dict(spec.ROBUSTNESS_REQ), load_paths=robustness_table(eng)),
        assembly_sequence=assembly_sequence(),
        print_list=dict(items=pl_items, total_est_hours=round(sum(i["est_hours_each"] * i["qty"] for i in pl_items), 1),
                        max_part_hours=max((i["est_hours_each"], i["part"]) for i in pl_items)),
        elbow_only_parts_not_fitted=ELBOW_ONLY,
        bom=dict(build18="NO CHANGE ($494.87 frozen). Uses list/owned stock only.",
                 hardware_from_stock=["4x %sx%d ISO 10642 countersunk + 4 nuts (SO-100 base)" % (BASE_BOLT, BB["len"]), "2x M5x20 SHCS + washers (skirt)", "2x M3x30 SHCS (tongue)", "2x M5x20 SHCS + 2 nuts (rest)",
                                      "1x M5x35 (replaces the x -30 cheek bolt)", "2 nylon P-clips 3/4\"", "M5x16/20 + nylocs for the clips", "4x M3x12 + nylocs (funnel clip)",
                                      "lever microswitch (the ELBOW_STOWED part), 2x M2x12", "cable ties"],
                 team_side="see so100_on_stage.md section 6.2 (USB-C 2.0 data cable; cancel elbow SER0044 #3 only if the SO-100 passes day 0 - the fallback needs it)"),
        license=dict(so100_meshes="TheRobotStudio SO-ARM100, Apache-2.0; LICENSE kept at " + ", ".join(os.path.relpath(p, CAD) for p in LICENSE_FILES),
                     derived="decimated copies for the STEP in out/arm_so100_meshes/ (Apache-2.0, attribution as above)"),
        open_issues=OPEN_ISSUES, interface_change_requests=CHANGE_REQUESTS)
    report["review_resolution"] = review_resolution(bh, dvc, lh, swap, eng, chains)
    if QUICK:
        print(json.dumps(report["review_resolution"], indent=1, default=str)[:3000]); log("quick done"); sys.exit(0)
    export_subsystem(NAME, build(), PRINTED, report)
    with open(os.path.join(OUT, f"{NAME}_joints.json"), "w") as f:
        json.dump(joints_json(), f, indent=1, default=str)
    if RENDER:
        render(build(), os.path.join(OUT, NAME), views=("iso", "front", "right", "top", "rear_iso"))
        P = pk["pick_high"]; render(build(dict(z_arm=P["z_arm"], reach=P["reach"], so100_q=P["q"])), os.path.join(OUT, NAME + "_pick_high"), views=("iso", "right"))
        P = pk["place_basket"]; render(build(dict(z_arm=P["z_arm"], reach=P["reach"], so100_q=P["q"])), os.path.join(OUT, NAME + "_place_basket"), views=("iso", "top"))
        # interface detail: universal carrier + deck (no SO-100), and the elbow module on carrier_u
        a = cq.Assembly(name="so100_interface")
        for n, prov, wp in parts(dict(z_arm=600.0, reach=0.0), with_so100=False, with_clip=False, with_loop=False):
            if n in ("carrier_u", "so100_deck", "so100_rest", "spine_2020", "axle_strip_top", "wheel_front_top", "wheel_rear_top", "belt_clamp", "gt2_belt_6mm", "fasteners_so100", "bus_adapter", "so100_stowed_switch"):
                a.add(wp, name=n, color=_colour(n, prov))
        render(a, os.path.join(OUT, NAME + "_interface"), views=("iso", "rear_iso", "front"))
        e = cq.Assembly(name="elbow_on_carrier_u")
        for n, prov, wp in A._parts_at(150.0, 0.7, 600.0, 0.0):
            e.add(T(p_carrier_u(), 150.0, 0, 600.0) if n == "carrier" else wp, name=n, color=cq.Color(0.25, 0.65, 0.45) if n == "carrier" else A._colour(n, prov))
        render(e, os.path.join(OUT, NAME + "_elbow_on_carrier_u"), views=("iso",))
    log("done")
    print(json.dumps(report["summary"], indent=1, default=str))
    print("print", [(i["part"], i["est_hours_each"], i["qty"]) for i in pl_items], report["print_list"]["total_est_hours"])

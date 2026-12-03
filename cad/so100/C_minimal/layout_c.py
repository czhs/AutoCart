"""Variant C (minimal SO-100 robot) layout constants. Robot frame = spec.py frame (mm): X right (shelf side), Y forward, Z up.

Concept "SO-100 on the end of the existing fixed spine":
  * base, mast + Tr8x2 lift, head, drawer bin: UNCHANGED (as-built modules imported read-only from cad/src);
  * arm REV4: keep ONLY the stage bracket (4x M5 on the frozen 40 x 120 carriage pattern) and the uncut 500 mm 2020 spine
    (x -120..380 at z_arm + 88, y -110). DELETE the V-wheel carrier, moving 215 bar, NEMA 17 + GT2 belt/pulleys/idler,
    belt clamp, ribbon run, limit switch, elbow (servo, yoke, 608s, hub, stops, switch), forearm, gripper (SER0044, fin-rays),
    end cap / bumper nose;
  * ONE new printed part: an adapter plate on the spine tip that carries the SO-100 follower base (pan axis at x 325, y -110).
No telescoping stage, no elbow, no gripper servo, no arm stepper/belt.
"""
import math, os, sys
import numpy as np
SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)
import spec  # noqa: E402  (read-only)

SPINE = dict(x=spec.ARM_FIXED["x"], y=(spec.ARM_Y - 10.0, spec.ARM_Y + 10.0), dz=(spec.ARM_FIXED["z_offset"] - 10.0, spec.ARM_FIXED["z_offset"] + 10.0))
STAGE_BRACKET = dict(x=(-125.0, -25.0), y=(-146.0, -65.0), dz=(-70.0, 118.0))          # arm_report bbox at z_arm 600
ADAPTER_T = 6.0                                                                    # printed PETG seat plate on the spine top
ADAPTER = dict(x=(262.0, 392.0), y=(-185.0, -79.0), dz=(SPINE["dz"][1], SPINE["dz"][1] + ADAPTER_T))   # + 12 mm lip down over the spine end
ADAPTER_LIP = dict(x=(380.0, 392.0), y=(-124.0, -96.0), dz=(SPINE["dz"][0] - 4.0, SPINE["dz"][1]))
SO_BASE_ROT_DEG = 180.0                    # SO-100 base frame about Z: arm 'forward' (base -y) at pan 0 -> robot +Y
PAN_AXIS_XY = (325.0, spec.ARM_Y)          # (325, -110), on the spine centreline, 55 mm inboard of the spine end
SO_BASE_ORIGIN_XY = (PAN_AXIS_XY[0], PAN_AXIS_XY[1] - 45.2)   # vendor Base.stl footprint -> x 269.5..380.5, y -180.2..-84.2
PLATE_TOP_DZ = ADAPTER["dz"][1]            # SO-100 base z = 0 at z_arm + 104

BIN = dict(x=(85.0, 325.0), y=(-200.0, -30.0), z=(114.0, 204.0))   # base.py BIN (as built, unchanged)
DROP_POINTS = [(140.0, -165.0), (200.0, -165.0), (140.0, -55.0), (230.0, -55.0)]   # beside the spine (spine y -120..-100)
DROP_Z = 290.0                              # TCP height at release: 86 mm over the bin rim (204), item hangs below

SHELF_FACE_X = spec.SHELF["front_face_x"]  # 420 (unchanged docking)
BOARDS = spec.SHELF["board_top_z"]; BOARD_T = spec.SHELF["board_thk"]
ITEM_DEPTHS = (50.0, 150.0)                # grasp centre behind the face (requirement)
GRASP_DZ = 50.0                            # grasp centre height above the board top
Z_ARM_RANGE = (spec.Z_ARM_MIN, spec.SAFETY_INTERLOCKS["lift_soft_max_mm"])   # 300 .. 960


def Rz(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def T_robot_from_sobase(z_arm):
    T = np.eye(4); T[:3, :3] = Rz(SO_BASE_ROT_DEG)
    T[:3, 3] = (SO_BASE_ORIGIN_XY[0], SO_BASE_ORIGIN_XY[1], z_arm + PLATE_TOP_DZ)
    return T


def zbox(b, z_arm):
    return (b["x"], b["y"], (z_arm + b["dz"][0], z_arm + b["dz"][1]))

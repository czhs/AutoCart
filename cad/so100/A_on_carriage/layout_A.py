"""Variant A layout constants + world placement of the SO-100 (shared by analysis_A.py and build_A.py).

Variant A = SO-ARM100 follower on the LIFT CARRIAGE (replaces the 500 mm telescoping stage + V-wheel carrier + arm NEMA 17 / belt
+ elbow + forearm + SER0044 gripper). Mast stays at x -165 (see report.md section 2 for why the mast is NOT moved), and the
arm base is carried by a RIGID 2020 boom (the team's uncut-500 spine, cut to BOOM_LEN) bolted to the frozen carriage interface
(4x M5 on 40 (Y) x 120 (Z) at x = -125, centred (y -110, z_arm)).

Frames: AutoCart global frame (spec.py): X right (shelf side), Y forward, Z up, mm, origin on the floor under the axle.
The SO-100 URDF base frame B is placed with NO rotation (B axes = world axes), so: pan axis vertical, pan = 0 points the arm
to -Y (rear), pan = +90 deg points it to +X (shelf), pan = -90 deg to -X (back over the robot / basket).
"""
import os, sys, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SO = os.path.abspath(os.path.join(HERE, ".."))
SRC = os.path.abspath(os.path.join(HERE, "..", "..", "src"))
for p in (SRC, HERE):
    if p not in sys.path:
        sys.path.insert(0, p)
import so100_kin as K      # noqa: E402

# ---------------- chosen layout (report section 2/3) ----------------
CARRIAGE_FACE_X = -125.0          # spec.CARRIAGE_FACE_X (frozen interface, unchanged)
ARM_Y = -110.0                    # spec.ARM_Y
PAN_X = 260.0                     # SO-100 pan axis x (chosen; sweep 200..300 in analysis_A.py)
PAN_Y = ARM_Y
ROOT = dict(x=(-125.0, -103.0), y=(-135.0, -85.0), dz=(-72.0, 72.0))   # printed PETG root bracket on the 4x M5 pattern
BOOM_Z_OFF = 0.0                  # boom (2020) centreline at z_arm
BOOM_X = (-103.0, PAN_X + 45.0)   # 2020 boom, butts the root bracket; length = 408 mm -> cut from the 500 spine
PLATE_T = 8.0                     # printed SO-100 mount plate on the boom top (2x M5 roll-in T-nuts + 4x M3 into the base tabs)
MOUNT_DZ = BOOM_Z_OFF + 10.0 + PLATE_T     # SO-100 base mounting face z = z_arm + 18
PAN_IN_B = np.array([0.0, -45.2, 0.0])     # pan axis in the URDF base frame (shoulder_pan joint origin xy)
B_ORIGIN_XY = np.array([PAN_X, PAN_Y]) - PAN_IN_B[:2]   # URDF base origin in world xy

SHELF_FACE_X = 420.0              # spec.SHELF (docking contract kept: 92 mm clear of the bin, 59 mm of the SO-100 base)
ITEM_DEPTHS = (50.0, 100.0, 150.0)
BOARD_TOPS = (350.0, 850.0)
GRASP_DZ = 60.0                   # grasp centre above the board top (mid-height of a 120 mm item)
BIN = dict(x=(85.0, 325.0), y=(-200.0, -30.0), z=(114.0, 204.0))   # base rev H owned bin
Z_ARM = (300.0, 975.0)            # lift soft range (spec); 960 firmware soft max until the top stop is re-placed


def base_T(z_arm):
    """4x4: URDF base frame -> world, at lift height z_arm."""
    M = np.eye(4)
    M[:3, 3] = [B_ORIGIN_XY[0], B_ORIGIN_XY[1], z_arm + MOUNT_DZ]
    return M


def to_B(p_world, z_arm):
    return (np.linalg.inv(base_T(z_arm)) @ np.r_[np.asarray(p_world, float), 1.0])[:3]


def to_W(p_b, z_arm):
    return (base_T(z_arm) @ np.r_[np.asarray(p_b, float), 1.0])[:3]


def dir_B(d_world):
    return np.asarray(d_world, float)          # no rotation between B and world


# ---------------- named poses (filled by analysis_A.py -> poses_A.json; these are the defaults it starts from) -------------
POSE_NAMES = ("pick_low", "pick_high", "place_basket", "stow")

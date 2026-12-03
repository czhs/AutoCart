"""basket_feet study (2026-11-23): shared model. Owned bin raised on printed feet; current SO-100 module geometry
(arm_so100.patch_robot_b, rev 3: universal carrier, rest post, P-clips, 5 mm nose, wrist camera on the gripper link).
READ-ONLY use of cad/src and cad/so100/B_final; writes only into cad/out/basket_feet/."""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(CAD, "src")); sys.path.insert(0, os.path.join(CAD, "so100", "B_final"))
sys.path.insert(0, os.path.join(CAD, "out", "simplify"))
import numpy as np
import arm_so100 as A
B = A.patch_robot_b()

# owned bin (inner cavity as robot_b.BASKET: x 85..325, y -200..-30; floor top 114, rim 204 today; 3 mm walls, 4 mm floor)
BIN_IN = dict(x=(85.0, 325.0), y=(-200.0, -30.0))
BIN_FLOOR_TODAY, BIN_DEPTH, BIN_WALL, BIN_FLOOR_T = 114.0, 90.0, 3.0, 4.0


def bin_boxes(F, with_floor=True, depth=None):
    x0, x1 = BIN_IN["x"]; y0, y1 = BIN_IN["y"]; t = BIN_WALL; zt = F + (BIN_DEPTH if depth is None else depth); zb = F - BIN_FLOOR_T
    out = [("bin wall -X", (x0 - t, x0, y0 - t, y1 + t, zb, zt)), ("bin wall +X", (x1, x1 + t, y0 - t, y1 + t, zb, zt)),
           ("bin wall -Y", (x0, x1, y0 - t, y0, zb, zt)), ("bin wall +Y", (x0, x1, y1, y1 + t, zb, zt))]
    if with_floor:
        out.append(("bin floor", (x0, x1, y0, y1, zb, F)))
    return out


def loop_boxes(r, z_arm, swing=None):
    """Stage service loop as small boxes around its centreline points, inflated by the bundle half-width + swing allowance."""
    sw = B.LEAD_SWING if swing is None else swing
    P = B.bus_lead_points(r, z_arm, 40); m = B.LEAD_R + sw
    return [("stage cable loop", (p[0] - m, p[0] + m, p[1] - m, p[1] + m, p[2] - m, p[2] + m)) for p in P]


def loop_low_over(r, z_arm, xlo=82.0):
    P = B.bus_lead_points(r, z_arm, 80)
    s = P[P[:, 0] >= xlo]
    return None if len(s) == 0 else float(s[:, 2].min())


# PROPOSED stage service-loop re-route (this study): the free-hanging loop moves from the -Y face (plane y -158.5, which sags
# over the raised bin and hits its -X wall at r ~230, z_arm 300) to the +Y side, plane y +12, same x, same heights, same
# length -> exactly today's sag, but outside the bin (+Y wall outer face y -27: 39 mm lateral, 30 mm after the bundle half-width).
LEAD_FIX_OLD, LEAD_MOV0_OLD = B.LEAD_FIX.copy(), B.LEAD_MOV0.copy()
LOOP_Y_NEW = 12.0
if os.environ.get("LOOP", "new") == "new":
    B.LEAD_FIX = np.array([LEAD_FIX_OLD[0], LOOP_Y_NEW, LEAD_FIX_OLD[2]])
    B.LEAD_MOV0 = np.array([LEAD_MOV0_OLD[0], LOOP_Y_NEW, LEAD_MOV0_OLD[2]])

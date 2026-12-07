"""CONCEPT 3 shared model (floor_reach/low_base_alt, 2026-11-24). Two mounts are modelled; MOUNT env var picks one:

  MOUNT=side (default, the RECOMMENDED concept 3): "SIDE-SADDLE DROP DECK". The SO-100 stays UPRIGHT and stays on the stage carrier,
      but on a printed saddle that hangs off the carrier's +Y face (existing deck boss, 4x M5 along Y) so the base sits BESIDE the
      spine instead of on top of it: pan axis (45 + r, Y_SIDE), base bottom at z_arm + SIDE_DZ (today: (41 + r, -110), z_arm + 132).
      The spine no longer lies in the arm's own vertical plane, so the base can drop below the spine level.
  MOUNT=hang (rejected, kept as evidence): SO-100 upside-down under the carrier (mount face z_arm + 17).

Everything else stays: stage (500 mm spine, belt, r 0..339), lift (z_arm 300..960), base, owned bin at floor z 114 (no feet),
docking face x 420. READ-ONLY reuse of cad/src/arm_so100.patch_robot_b() + cad/so100/B_final/robot_b.py via
cad/out/basket_feet/bfmodel.py (LOOP=old: today's -Y service loop). In-memory patches only (robot_b._Rz90, ZB_OFF, PAN_X0, Y0).
Box model: SO-100 link mesh points (stride 6) vs boxes. Nothing outside this folder is written.
"""
import os, sys, math
os.environ.setdefault("LOOP", "old")
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(CAD, "out", "basket_feet"))
sys.path.insert(0, os.path.join(CAD, "out", "simplify"))
import numpy as np
import bfmodel as M
B = M.B
import unload_reach_study as U
assert U.B is B

MOUNT = os.environ.get("MOUNT", "side")
CARRIER_BOTTOM = 27.0            # carrier_u underside, z_arm + 27
PAN_X0 = 45.0                    # pan x at r 0 (+4 vs today: base rear x -25 clears the stage bracket face at r 0)
SIDE_DZ = float(os.environ.get("SIDE_DZ", "-45"))     # side saddle: base bottom = z_arm + SIDE_DZ
Y_SIDE = float(os.environ.get("Y_SIDE", "-1"))        # side saddle: pan y (base y -59.5..+51.5; carrier +Y face -68, web -68..-60)
HANG_DZ = CARRIER_BOTTOM - 10.0  # hang: mount face z_arm + 17
R_UP = B._Rz90.copy()
R_INV = np.diag([1.0, -1.0, -1.0]) @ R_UP
Y0_TODAY = B.Y0


def set_mount(mount=MOUNT):
    global MOUNT
    MOUNT = mount
    B.PAN_X0 = PAN_X0
    if mount == "hang":
        B._Rz90 = R_INV.copy(); B.ZB_OFF = HANG_DZ; B.Y0 = Y0_TODAY
    elif mount == "side":
        B._Rz90 = R_UP.copy(); B.ZB_OFF = SIDE_DZ; B.Y0 = Y_SIDE
    elif mount == "today":
        B._Rz90 = R_UP.copy(); B.ZB_OFF = 132.0; B.Y0 = Y0_TODAY; B.PAN_X0 = 41.0


set_mount(MOUNT)

STALL = 2.29                     # N*m, loads.md basis (12 V, hot, 11 V)
DYN_OVER_STATIC = 2.85 / 3.09    # spec wrist-cam block: front-row dynamic / static SF ratio (estimate, not a dynamics run)


def sf(q, r, z, m):
    t0 = B.joint_torques(q, r, z, 0.0); t = B.joint_torques(q, r, z, m)
    w = max(abs(t[k] + 0.2 * t0[k]) for k in ("shoulder_lift", "elbow_flex", "wrist_flex"))
    return STALL / max(w, 1e-6)


_BB = {}


def base_box(r, z):
    key = (MOUNT, B.Y0, B.ZB_OFF)
    if key not in _BB:
        P = B.so_points_world(B.q_from([0, 0, 0, 0, 0]), 0.0, 0.0, stride=1, links=["base"])["base"]
        _BB[key] = (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), P[:, 2].max())
    b = _BB[key]
    return (b[0] + r, b[1] + r, b[2], b[3], b[4] + z, b[5] + z)


DROP = {"stage/so100_deck", "stage/so100_rest", "stage/so100_stowed_switch", "stage/bus_adapter"}


def saddle_boxes(r, z):
    """Printed side saddle: web on the carrier +Y face from the deck boss (z +103..+116) down to the plate; plate under the base."""
    bb = base_box(r, z)
    zb = z + SIDE_DZ
    return [("saddle web (+Y of carrier)", (-35.0 + r, 12.0 + r, -68.0, -58.0, zb - 8.0, z + 116.0)),
            ("saddle plate", (bb[0] - 5.0, bb[1] + 5.0, -68.0, bb[3] + 5.0, zb - 8.0, zb)),
            ("so100 base (lower 30 mm)", (bb[0], bb[1], bb[2], bb[3], zb, zb + 30.0)),
            ("bus adapter (on the plate, est.)", (bb[0] - 3.0, bb[0] + 29.0, bb[3] - 40.0, bb[3] - 8.0, zb + 0.0, zb + 14.0))]


def robot_boxes(r, z, loop=True):
    out = [(n, b) for n, b in B.robot_boxes(r, z) if n not in DROP and not n.startswith("head pan")]
    if MOUNT == "side":
        out += saddle_boxes(r, z)
    elif MOUNT == "hang":
        bb = base_box(r, z)
        out.append(("hanger plate", (min(bb[0], -107.0 + r) - 3.0, bb[1] + 5.0, bb[2] - 5.0, bb[3] + 5.0, z + HANG_DZ, z + CARRIER_BOTTOM)))
        out.append(("so100 base (top 30 mm)", (bb[0], bb[1], bb[2], bb[3], z + HANG_DZ - 30.0, z + HANG_DZ)))
    if loop:
        out += M.loop_boxes(r, z)
    return out


SKIP_ADJ = {("shoulder", "hanger plate"), ("shoulder", "so100 base (top 30 mm)"), ("shoulder", "saddle plate"),
            ("shoulder", "so100 base (lower 30 mm)"), ("shoulder", "bus adapter (on the plate, est.)")}


def clearance(q, r, z, boxes, soft=()):
    P = B.so_points_world(B.q_from(q), r, z, stride=6, links=B.MOVING_LINKS)
    w = (1e9, None); ws = (1e9, None)
    for n, b in boxes:
        for ln, pts in P.items():
            if (ln, n) in SKIP_ADJ:
                continue
            d = float(B._box_sd(pts, b).min())
            if d < w[0]:
                w = (d, f"{ln} vs {n}")
    for n, b in soft:
        for ln, pts in P.items():
            d = float(B._box_sd(pts, b).min())
            if d < ws[0]:
                ws = (d, f"{ln} vs {n}")
    return w, ws


def points(q, r, z, links=None, stride=3):
    P = B.so_points_world(B.q_from(q), r, z, stride=stride, links=links or (["base"] + B.MOVING_LINKS))
    return np.vstack(list(P.values()))


rng = np.random.default_rng(7)
LO = np.array([l for l, h in B.LIM]); HI = np.array([h for l, h in B.LIM])
SEEDS = list(U.SEEDS)[:12] + [tuple(LO + (HI - LO) * rng.random(5)) for _ in range(8)]


def ik(target, approach, r, z, seeds=None):
    return U.ik(target, approach, r, z, seeds or SEEDS)

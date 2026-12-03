"""CONCEPT 1 "LIFT TO THE FLOOR" (2026-11-24) - shared box model.  Study only: READ-ONLY use of cad/src (spec, arm_so100),
cad/so100/B_final (robot_b FK + meshes + stage part boxes, loads_b / loads_tol servo model) and cad/out/simplify
(bottom_frame_reach.solve).  Writes nothing outside cad/out/floor_reach/lift_to_floor/.

Geometry of the concept as modelled here (see REPORT.md):
  * The REV5 telescoping stage + SO-100 deck are kept UNCHANGED in their own frame, but the whole stage is hung LOWER on the
    lift carriage by a new stage bracket: stage reference z_ref = z_arm - DROP (robot_b's "z_arm" argument is z_ref, so the
    SO-100 base bottom = z_ref + 132).
      C1a  DROP 180, lift motor stays at the mast foot, z_arm 300..960      -> z_ref 120..780 (base bottom 252..912)
      C1b  DROP 120, lift motor moved to the mast TOP, z_arm 240..960       -> z_ref 120..840 (base bottom 252..972)
  * SO-100-only carrier: carrier_u cut at z_ref + 52 (B_final rev-2 cut; stage home switch + striker re-placed 40 mm higher).
  * Free stage cable service loop -> DELETED, replaced by a 10x15 mm plastic drag chain on the spine -Y side
    (band y -152..-127, z_ref + 50..+100); its moving end on the deck underside.
  * Owned bin stays on the drawer (floor top z 114), walls CUT to 40 mm (rim 154); funnel lip deleted (items are placed).
Obstacles are axis-aligned boxes; SO-100 links are vendor-mesh point clouds (robot_b.so_points_world, wrist camera on the
gripper link via arm_so100.patch_robot_b).  This is a BOX MODEL study (no VTK real-mesh distances).
"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
for p in (os.path.join(CAD, "src"), os.path.join(CAD, "so100", "B_final"), os.path.join(CAD, "out", "simplify")):
    if p not in sys.path:
        sys.path.insert(0, p)
import numpy as np
import arm_so100 as A
B = A.patch_robot_b()
import bottom_frame_reach as R          # solve(): least squares over 5 SO-100 joints + stage r (+ z_ref)
_kin_bf = sys.modules.pop("so100_kin", None)      # robot_b uses B_final/so100_kin; loads_b needs cad/so100/so100_kin
sys.path.insert(0, os.path.join(CAD, "so100"))
import loads_tol as LT                  # 11 V hot capability, SO-100 mass x1.2, static + dynamic (3 rad/s^2) definitions
sys.path.remove(os.path.join(CAD, "so100"))
if _kin_bf is not None:
    sys.modules["so100_kin"] = _kin_bf
import spec

VARIANTS = {"C1a": dict(drop=180.0, z_arm=(300.0, 960.0)), "C1b": dict(drop=120.0, z_arm=(240.0, 960.0))}
VAR = os.environ.get("C1VAR", "C1a")
DROP = VARIANTS[VAR]["drop"]
ZREF_MIN = 120.0                         # stage root (motor plate z_ref+45) >= 5 mm over the electronics tray (+parts, z 160)
CARRIER_CUT = 52.0
BIN_FLOOR, BIN_WALL_H = 114.0, 40.0      # rim 154
CHAIN = dict(y=(-152.0, -127.0), dz=(50.0, 100.0))
SHELF_D = 300.0

# ---------------------------------------------------------------- SF (loads_tol definitions + real wrist camera, as wristcam_sf.py)
_L = LT.L; _K = _L.K
_ORIG = _L.so_torques
_CAM_KG = spec.SO100_WRIST_CAM_SPEC["mass_kg"]; _CAM_P = np.array(spec.SO100_WRIST_CAM_SPEC["com_gripper_mm"], float)


def _so_torques_cam(q, payload, wristcam=True):
    t = _ORIG(q, payload, wristcam=False)
    F = _K.fk(q); p = (F["gripper"] @ np.r_[_CAM_P, 1.0])[:3]
    for jn, o, ax in _K.joint_axes_world(q)[:5]:
        t[jn] += float(np.dot(np.cross((p - o) / 1000.0, np.array([0, 0, -_CAM_KG * _L.G])), ax))
    return t


_L.so_torques = _so_torques_cam


def sf(q5, payload):
    """dict(static, dyn, ...) at 11 V hot, SO-100 mass x1.2, real wrist camera."""
    return LT.sfs(list(q5) + [0.0], payload, 1.2, LT.CAP["11V"])


# ---------------------------------------------------------------- obstacles
def bin_boxes():
    x0, x1 = 85.0, 325.0; y0, y1 = -200.0, -30.0; t = 3.0; zb = BIN_FLOOR - 4.0; zt = BIN_FLOOR + BIN_WALL_H
    return [("bin wall -X", (x0 - t, x0, y0 - t, y1 + t, zb, zt)), ("bin wall +X", (x1, x1 + t, y0 - t, y1 + t, zb, zt)),
            ("bin wall -Y", (x0, x1, y0 - t, y0, zb, zt)), ("bin wall +Y", (x0, x1, y1, y1 + t, zb, zt)),
            ("bin floor", (x0, x1, y0, y1, zb, BIN_FLOOR))]


def stage_boxes(r, zr):
    """Stage parts (robot_b boxes at (r, z_ref)) with the concept changes applied."""
    out = []
    for n, b in B.robot_boxes(r, zr):
        if not n.startswith("stage/"):
            continue
        if n in ("stage/pclip_fixed", "stage/pclip_moving", "stage/loop_anchor", "stage/stage_bracket"):
            continue                                            # free loop deleted; bracket replaced below
        if n == "stage/carrier_u":
            b = (b[0], b[1], b[2], b[3], zr + CARRIER_CUT, b[5])
        if n in ("stage/limit_switch", "stage/limit_switch_lever"):
            b = (b[0], b[1], b[2], b[3], b[4] + 40.0, b[5] + 40.0)
        out.append((n, b))
    xm = -88.0 + r
    out.append(("stage drag chain", (min(-88.0, xm) - 5.0, max(-40.0, xm) + 25.0, CHAIN["y"][0], CHAIN["y"][1], zr + CHAIN["dz"][0], zr + CHAIN["dz"][1])))
    out.append(("stage root (new bracket)", (-125.0, -25.0, -146.0, -65.0, zr + 45.0, zr + 118.0)))
    return out


def fixed_boxes(zr):
    za = zr + DROP
    return [("mast column", (-185.0, -145.0, -120.0, -100.0, 110.0, 1110.0)),
            ("head envelope", (-295.0, -35.0, -215.0, 45.0, 1080.0, 1300.0)),
            ("lift carriage", (-190.0, -125.0, -180.0, -60.0, za - 90.0, za + 130.0)),
            ("stage hanger (new bracket)", (-125.0, -95.0, -146.0, -65.0, zr + 45.0, za + 70.0)),
            ("electronics tray (+parts)", (-122.0, 38.0, -188.0, -20.0, 0.0, 160.0)),
            ("laptop + clips", (-180.0, 180.0, -16.0, 231.0, 0.0, 140.0)),
            ("base frame / wheels / casters", (-200.0, 200.0, -205.0, 245.0, 0.0, 110.0)),
            ("lidar stand + lidar", (-30.0, 30.0, 205.0, 265.0, 0.0, 200.0))]


def shelf_boxes(face, low_top=None, high_top=None, mid_top=None):
    out = [("shelf upright -Y", (face, face + SHELF_D, -500.0, -482.0, 0.0, 1100.0)),
           ("shelf upright +Y", (face, face + SHELF_D, 282.0, 300.0, 0.0, 1100.0)),
           ("shelf back", (face + SHELF_D - 6.0, face + SHELF_D, -482.0, 282.0, 0.0, 1100.0)),
           ("floor", (-2000.0, 2000.0, -2000.0, 2000.0, -100.0, 0.0))]
    for nm, zt in (("low board", low_top), ("mid board", mid_top), ("high board", high_top)):
        if zt is not None:
            out.append((nm, (face, face + SHELF_D, -482.0, 282.0, zt - 18.0, zt)))
    return out


def content_boxes(face, tops, item_max=120.0, margin=10.0):
    """Other items standing on each board (anywhere on it): the STAGE and the SO-100 BASE must not pass over them."""
    return [(f"items on board {int(t)}", (face, face + SHELF_D, -482.0, 282.0, t, t + item_max + margin)) for t in tops if t is not None]


def link_limit(name):
    if name == "bin floor" or name == "floor":
        return 2.0
    if name.startswith("bin") or name.endswith("board"):
        return 3.0
    return 5.0


def clearance(q5, r, zr, boxes, stride=4):
    pts = B.so_points_world(B.q_from(q5), r, zr, stride=stride, links=B.MOVING_LINKS)
    allP = np.vstack(list(pts.values()))
    worst = (1e9, None, None)
    for n, b in boxes:
        d = float(B._box_sd(allP, b).min())
        m = d - link_limit(n)
        if m < worst[0]:
            worst = (m, n, round(d, 1))
    return worst


def stage_vs(boxes_other, r, zr):
    """Stage parts + SO-100 base box vs other boxes (e.g. shelf): min signed box distance."""
    parts = stage_boxes(r, zr) + [("so100 base", B._so_base_box(r, zr))]
    best = (1e9, None, None)
    for pn, pb in parts:
        for sn, sb in boxes_other:
            if sn == "floor":
                continue
            d = R._bb_dist(pb, sb) if hasattr(R, "_bb_dist") else B._bb_dist(pb, sb)
            if d < best[0]:
                best = (round(d, 1), pn, sn)
    return best


def stage_vs_robot(r, zr):
    """Stage parts vs the fixed robot boxes (bin, tray, laptop, frame...)."""
    fx = [(n, b) for n, b in fixed_boxes(zr) if n not in ("lift carriage", "stage hanger (new bracket)", "mast column", "head envelope")]
    return stage_vs(fx + bin_boxes(), r, zr)


def zarm_of(zr, var=None):
    return zr + VARIANTS[var or VAR]["drop"]


def zref_range(var=None):
    v = VARIANTS[var or VAR]
    return max(ZREF_MIN, v["z_arm"][0] - v["drop"]), v["z_arm"][1] - v["drop"]

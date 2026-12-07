"""floor_reach / CONCEPT 3 "LOW HELPER ARM" (2026-11-24) - shared box model.

Idea: leave the whole verified main system (lift, stage, main SO-100, deck, loop) UNCHANGED and bolt the team-owned BACKUP
SO-ARM100 ("helper") low on the shelf (+X) side of the base, on a 2020 outrigger in FRONT of the bin (y > -30). The helper does
ONLY the low board (25-50 mm) <-> basket moves; the main arm keeps high board / table / basket as today.

Helper mount (parameters H): pan axis at (xp, yp), base bottom at zb, base yaw (pan-zero direction, deg from +X).
Outrigger as modelled: 2020 beam along +X bolted to the +X side-rail outer face (x 175, z 90..110, 2 cast corner brackets),
a vertical 2020 post (inboard end of the base, 20 x 20) from the beam top (z 110) to the plate, 8 mm printed plate under the base.

READ-ONLY reuse: ../arm_reach_down/armodel.py (robot_b FK + vendor meshes via arm_so100.patch_robot_b, loads_tol servo model:
11 V hot 2.29 N.m, arm mass x1.2, wrist camera 37 g, dynamic = + J x 3 rad/s^2), cad/so100/B_final/robot_b.py stage boxes.
robot_b.mount_T is replaced by a dispatcher: WHO['w'] = 'helper' (this mount) or 'main' (today's main-arm mount).
BOX MODEL: SO-100 links are vendor-mesh point clouds (stride 6 for search, 3 for the verify pass), obstacles are boxes.
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__))
FR = os.path.dirname(HERE)
CAD = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(FR, "arm_reach_down"))
import numpy as np
from scipy.optimize import least_squares
import armodel as AM
B = AM.B
AM.set_mount("up")
_MAIN_T = AM.mount_T

H = dict(xp=340.0, yp=60.0, zb=200.0, yaw=0.0, main_z=300.0)   # main_z: main lift z_arm while the helper works (main arm stowed)
WHO = dict(w="helper")
LEAD_FIX_OLD, LEAD_MOV0_OLD = B.LEAD_FIX.copy(), B.LEAD_MOV0.copy()


def set_helper(**kw):
    H.update(main_z=300.0)
    H.update({k: float(v) for k, v in kw.items()})
    _CACHE.clear()


def R_h():
    c, s = math.cos(math.radians(H["yaw"])), math.sin(math.radians(H["yaw"]))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ AM.RZ90


def mount_T(r, z_arm):
    if WHO["w"] == "main":
        return _MAIN_T(r, z_arm)
    R = R_h()
    o = np.array([H["xp"], H["yp"], H["zb"]]) - R @ B.PAN_IN_BASE
    T = np.eye(4); T[:3, :3] = R * 1000.0; T[:3, 3] = o
    return T


B.mount_T = mount_T

_CACHE = {}
LO = np.array([l for l, h in B.LIM]); HI = np.array([h for l, h in B.LIM])
STOW_Q = (0.0, 0.10, 0.0, 0.96, 0.0)


def tcp(q):
    return B.tcp_world(B.q_from(q), 0.0, 0.0)


def pts(q, stride=6, links=None):
    return B.so_points_world(B.q_from(q), 0.0, 0.0, stride=stride, links=links or B.MOVING_LINKS)


def main_pts(q, r, z, stride=6, links=None):
    WHO["w"] = "main"
    try:
        return B.so_points_world(B.q_from(q), r, z, stride=stride, links=links or B.MOVING_LINKS)
    finally:
        WHO["w"] = "helper"


def base_box():
    if "bb" not in _CACHE:
        P = B.so_points_world(B.q_from([0, 0, 0, 0, 0]), 0.0, 0.0, stride=1, links=["base"])["base"]
        _CACHE["bb"] = tuple(float(v) for v in (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), P[:, 2].max()))
    return _CACHE["bb"]


def helper_hw():
    """Helper mount hardware boxes (static)."""
    bb = base_box(); zb = H["zb"]; yp = H["yp"]
    out = [("helper base (lower 30 mm)", (bb[0], bb[1], bb[2], bb[3], zb, zb + 30.0)),
           ("helper plate 8 mm", (bb[0] - 5.0, bb[1], bb[2] - 5.0, bb[3] + 5.0, zb - 8.0, zb))]      # flush with the base front
    if zb - 8.0 > 112.0:
        out.append(("helper post 2020", (bb[0], bb[0] + 20.0, yp - 10.0, yp + 10.0, 110.0, zb - 8.0)))
        out.append(("helper beam 2020", (175.0, bb[0] + 20.0, yp - 10.0, yp + 10.0, 90.0, 110.0)))
    else:                                   # base plate straight on the beam (beam in the rail's upper or lower face slot)
        out.append(("helper beam 2020", (175.0, bb[1], yp - 10.0, yp + 10.0, zb - 28.0, zb - 8.0)))
    return out


TRAY = dict(x=(310.0, 398.0), y=(-24.0, 58.0), floor=230.0, wall=35.0)   # transfer tray (outer), 3 mm walls, 4 mm floor


def tray_boxes():
    (x0, x1), (y0, y1), F, t = TRAY["x"], TRAY["y"], TRAY["floor"], 3.0; zt = F + TRAY["wall"]; zb = F - 4.0
    return [("bin tray wall -X", (x0, x0 + t, y0, y1, zb, zt)), ("bin tray wall +X", (x1 - t, x1, y0, y1, zb, zt)),
            ("bin tray wall -Y", (x0, x1, y0, y0 + t, zb, zt)), ("bin tray wall +Y", (x0, x1, y1 - t, y1, zb, zt)),
            ("bin floor (tray)", (x0, x1, y0, y1, zb, F))]


def bin_boxes(mode):
    if mode == "tray":                       # helper transfer tray; the basket stays as today (solid to the rim)
        return tray_boxes() + [("basket today (solid to rim 204)", (82.0, 328.0, -206.0, -30.0, 0.0, 204.0))]
    if mode == "today":
        return AM.bin_boxes(114.0, 90.0)
    # basket_feet PROPOSED: floor 230, walls cut to 40 (rim 270), 4 corner feet 30x30 on the sled (sled top ~110)
    b = AM.bin_boxes(230.0, 40.0)
    b = [x for x in b if not x[0].startswith("drawer sled")]
    b.append(("drawer sled", (82.0, 328.0, -206.0, -30.0, 0.0, 110.0)))
    for x in (82.0, 298.0):
        for y in (-206.0, -60.0):
            b.append(("bin foot", (x, x + 30.0, y, y + 30.0, 110.0, 226.0)))
    return b


def bin_floor(mode):
    return {"today": 114.0, "feet": 230.0, "tray": TRAY["floor"]}[mode]


def bin_rim(mode):
    return {"today": 204.0, "feet": 270.0, "tray": TRAY["floor"] + TRAY["wall"]}[mode]


def loop_boxes(r, z, mode):
    if mode in ("today", "tray"):
        B.LEAD_FIX, B.LEAD_MOV0 = LEAD_FIX_OLD.copy(), LEAD_MOV0_OLD.copy()
    else:
        B.LEAD_FIX = np.array([LEAD_FIX_OLD[0], 12.0, LEAD_FIX_OLD[2]]); B.LEAD_MOV0 = np.array([LEAD_MOV0_OLD[0], 12.0, LEAD_MOV0_OLD[2]])
    P = B.bus_lead_points(r, z, 40); m = B.LEAD_R + B.LEAD_SWING
    return [("stage cable loop", (p[0] - m, p[0] + m, p[1] - m, p[1] + m, p[2] - m, p[2] + m)) for p in P]


def main_stow_boxes(r=0.0, z=300.0):
    P = main_pts(STOW_Q, r, z, stride=3, links=["base"] + B.MOVING_LINKS)
    return [(f"main so100 {ln} (stowed)", (p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max()))
            for ln, p in P.items()]


def robot_static(mode):
    """Everything on the robot that is NOT the helper's moving links, main arm stowed (r 0, z_arm H[main_z])."""
    zm = H["main_z"]
    out = [(n, b) for n, b in B.robot_boxes(0.0, zm) if n.startswith("stage/") or n in ("mast column", "lift carriage + adapter")]
    out += [("+X wheel (d 90)", (178.0, 202.0, -48.0, 48.0, 0.0, 92.0)), ("+X side rail 2040", (155.0, 175.0, -190.0, 190.0, 70.0, 110.0)),
            ("laptop + clips", (-183.0, 183.0, -16.0, 247.0, 0.0, 140.0)), ("lidar + stand", (-40.0, 40.0, 229.0, 275.0, 0.0, 215.0)),
            ("electronics tray (+parts)", (-122.0, 38.0, -188.0, -20.0, 0.0, 160.0)), ("base frame", (-200.0, 200.0, -205.0, 245.0, 0.0, 60.0))]
    out += main_stow_boxes(0.0, zm)
    out += loop_boxes(0.0, zm, mode)
    out += helper_hw()
    return out


SKIP = {("shoulder", "helper base (lower 30 mm)"), ("shoulder", "helper plate 8 mm")}


def clearance(q, boxes, stride=6, P=None):
    P = P or pts(q, stride)
    best = (1e9, None)
    for n, b in boxes:
        for ln, p in P.items():
            if (ln, n) in SKIP:
                continue
            d = float(B._box_sd(p, b).min())
            if d < best[0]:
                best = (d, f"{ln} vs {n}")
    return best


def item_box(p, h, w=60.0):
    """Held item (w x w x h) hanging under the TCP: item top 20 mm over the TCP."""
    return (p[0] - w / 2, p[0] + w / 2, p[1] - w / 2, p[1] + w / 2, p[2] + 20.0 - h, p[2] + 20.0)


def bb_dist(a, b):
    return B._bb_dist(a, b)


SEEDS = AM.SEEDS + [(-1.0, 2.0, -1.5, 0.0, 0.0), (1.0, 2.0, -1.5, 0.0, 0.0), (-1.6, 1.4, -1.6, 0.8, 0.0), (-0.8, 1.0, -2.2, 1.2, 0.0)]


def ik(target, approach, seeds=None):
    target = np.asarray(target, float); a_t = np.asarray(approach, float); a_t = a_t / np.linalg.norm(a_t)

    def res(v):
        p, a, j = tcp(v)
        return np.r_[p - target, 150.0 * (a - a_t)]
    out = []
    for s in (seeds or SEEDS):
        s = np.clip(np.asarray(s, float)[:5], LO + 1e-3, HI - 1e-3)
        try:
            R = least_squares(res, s, bounds=(LO, HI), xtol=1e-8, ftol=1e-8, max_nfev=400)
        except Exception:
            continue
        p, a, j = tcp(R.x)
        if np.linalg.norm(p - target) < 1.5 and math.degrees(math.acos(max(-1.0, min(1.0, float(a @ a_t))))) < 3.0:
            if all(np.max(np.abs(R.x - o)) > 0.05 for o in out):
                out.append(R.x.copy())
    return out


def sf(q, kg):
    return AM.sf(q, kg)


def tilt_dirs(max_tilt=30.0):
    return AM.tilt_dirs(max_tilt)

"""floor_reach / CONCEPT 2 (arm reaches down from a low mount), shared model. 2026-11-24.

READ-ONLY reuse of cad/so100/B_final/robot_b.py (FK, vendor meshes, IK helpers) patched in memory by cad/src/arm_so100.patch_robot_b()
(current module geometry: wrist camera on the gripper link) and of cad/so100/so100_kin.py via B_final/loads_b.py (servo SF model of
loads_tol.py: 11 V hot 2.29 N.m, SO-100 mass x1.2, real wrist camera 37 g at the spec CoM, dynamic = + J x 3 rad/s^2).
Nothing outside cad/out/floor_reach/arm_reach_down/ is written.

MOUNTS (the SO-100 rides the stage carrier, so pan x = 41 + r + DX; lift z_arm 300..960; stage r 0..339):
  'up'   today: upright base, base bottom at z_arm + 132 (printed deck on top of the carrier)            -> reference
  'inv'  INVERTED: base bolted UPSIDE DOWN under a printed C-hanger that wraps the carrier (top plate on the 4x M5 deck boss,
         two side cheeks, bottom plate); base mounting face (vendor base bottom) at z_arm + ZF_INV facing down; pan +X kept.
  'drop' UPRIGHT on a drop bracket: base bottom at z_arm + 132 - D, pan line moved sideways by DY so the raised links miss the spine.
  'gal'  INVERTED BESIDE THE STAGE: base upside down under a plate cantilevered to +Y from the carrier's +Y deck-boss face
         (riser plate y -58..-50), pan at (41 + r + DX, -110 + DY), base face at z_arm + ZF (ZF may be above the carrier top since the
         base sits beside the stage, DY >= ~116 so base y >= -50 clears carrier / end cap / nose y <= -61.5). Stage loop: old -Y route.
  'side'/'sidef' (flipped 180 deg about the pan axis: base body BELOW the pan point, shoulder ABOVE it) SIDE-MOUNTED ("wall mount"): base face vertical on a printed/aluminium plate hanging under the carrier, pan axis
         horizontal pointing +X (toward the shelf); pan point (face centre) at (41 + r + DX, -110, z_arm + ZS). At pan 0 the arm
         works in the vertical X-Z plane (shoulder-lift sweeps from pointing down, through +X, to up), so it reaches below AND above.
Gravity enters the servo model as g expressed in the SO-100 BASE frame (inverted: +Z base).
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(CAD, "src")); sys.path.insert(0, os.path.join(CAD, "so100", "B_final"))
sys.path.insert(0, os.path.join(CAD, "out", "basket_feet"))
import numpy as np
from scipy.optimize import least_squares
import arm_so100 as A
B = A.patch_robot_b()
import importlib.util
_kin_b = sys.modules["so100_kin"]          # B_final/so100_kin (robot_b's)
_spec = importlib.util.spec_from_file_location("so100_kin", os.path.join(CAD, "so100", "so100_kin.py"))
_kin_l = importlib.util.module_from_spec(_spec); sys.modules["so100_kin"] = _kin_l; _spec.loader.exec_module(_kin_l)
import loads_b as L                       # cad/so100/so100_kin.py as L.K (servo model)
sys.modules["so100_kin"] = _kin_b
import spec

KS = L.K
PAN_X0, Y0 = B.PAN_X0, B.Y0
RZ90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
RX180 = np.diag([1.0, -1.0, -1.0])
RY90 = np.array([[0, 0, 1.0], [0, 1.0, 0], [-1.0, 0, 0]])
CAP = 30.0 * 11.0 / 12.0 * L.KGCM * L.HOT          # 2.29 N.m
CAM_KG, CAM_COM = spec.SO100_WRIST_CAM_SPEC["mass_kg"], np.array(spec.SO100_WRIST_CAM_SPEC["com_gripper_mm"])
JN = ("shoulder_lift", "elbow_flex", "wrist_flex")

ZF_INV = 11.0        # inverted base face = underside of the hanger bottom plate (8 mm) under the carrier underside z_arm + 27 (4 mm gap... 27-8-8)
DX_INV = 15.0        # pan moved +15 mm so the hanging base clears the stage bracket (x <= -25, down to z_arm - 70) at r = 0

MOUNT = dict(kind="up", D=0.0, DY=0.0, DX=0.0, ZF=ZF_INV, ZS=0.0, flip=False)
RZ180 = np.diag([-1.0, -1.0, 1.0])


def set_mount(kind, D=0.0, DY=0.0, DX=None, ZF=None, ZS=0.0, flip=False):
    MOUNT.update(kind=kind, D=float(D), DY=float(DY), DX=float(DX if DX is not None else (DX_INV if kind == "inv" else 0.0)),
                 ZF=float(ZF if ZF is not None else ZF_INV), ZS=float(ZS), flip=bool(flip))


def R_mount():
    if MOUNT["kind"] == "gal":
        return RX180 @ RZ90
    if MOUNT["kind"] == "side":   # flip: base turned 180 deg about the pan axis -> base body below the pan point, pan-0 arm points UP
        return RY90 @ RZ90 @ RZ180 if MOUNT["flip"] else RY90 @ RZ90
    return RX180 @ RZ90 if MOUNT["kind"] == "inv" else RZ90


def face_z(z_arm):
    k = MOUNT["kind"]
    if k == "gal":
        return z_arm + MOUNT["ZF"]
    if k == "side":
        return z_arm + MOUNT["ZS"]
    if k == "inv":
        return z_arm + MOUNT["ZF"]
    if k == "drop":
        return z_arm + 132.0 - MOUNT["D"]
    return z_arm + 132.0


def pan_xy(r):
    return np.array([PAN_X0 + r + MOUNT["DX"], Y0 + MOUNT["DY"]])


def mount_T(r, z_arm):
    R = R_mount()
    o = np.r_[pan_xy(r), face_z(z_arm)] - R @ B.PAN_IN_BASE
    T = np.eye(4); T[:3, :3] = R * 1000.0; T[:3, 3] = o
    return T


B.mount_T = mount_T          # every robot_b FK / mesh / tcp call now uses this mount


def g_base():
    return R_mount().T @ np.array([0.0, 0.0, -1.0])


# ------------------------------------------------------------------ servo SF (loads_tol definitions, any mount orientation)
def demand(q6, pl, scale=1.2):
    masses = {ln: L.SO_EXTRA.get(ln, KS.LD[ln]["mass"]) * scale for ln in KS.CHAIN}
    gb = g_base()
    t = KS.static_torques(q6, pl, g_dir=tuple(gb), masses=masses)
    F = KS.fk(q6); p = (F["gripper"] @ np.r_[CAM_COM, 1.0])[:3]
    for jn, o, ax in KS.joint_axes_world(q6)[:5]:
        t[jn] += float(np.dot(np.cross((p - o) / 1000.0, gb * CAM_KG * L.G * scale), ax))
    st = {j: abs(t[j]) for j in JN}
    dy = {j: st[j] + L.so_inertia_about(q6, j, pl) * scale * L.ALPHA for j in JN}
    return st, dy


def sf(q5, pl):
    q6 = [float(x) for x in list(q5)[:5]] + [0.0]
    st, dy = demand(q6, pl)
    js = max(JN, key=lambda j: st[j]); jd = max(JN, key=lambda j: dy[j])
    return dict(static=round(CAP / st[js], 2), sj=js, dyn=round(CAP / dy[jd], 2), dj=jd)


# ------------------------------------------------------------------ obstacles (box model)
SHELF_FACE = spec.SHELF["front_face_x"]          # 420 (docking standoff)
SH_D, SH_Y = spec.SHELF["depth"], spec.SHELF["y"]
BIN_X, BIN_Y = (85.0, 325.0), (-200.0, -30.0)


def shelf_boxes(low_top=None, high_top=None, mid_top=None, face=SHELF_FACE):
    x0, x1 = face, face + SH_D; y0, y1 = SH_Y
    out = [("shelf upright -Y", (x0, x1, y0, y0 + 18, 0, 1100)), ("shelf upright +Y", (x0, x1, y1 - 18, y1, 0, 1100)),
           ("shelf back", (x1 - 6, x1, y0 + 18, y1 - 18, 0, 1100))]
    if low_top is not None:     # floor-level bottom board on a plinth (solid to the floor)
        out.append(("low board", (x0, x1, y0 + 18, y1 - 18, 0.0, low_top)))
    if mid_top is not None:
        out.append(("mid board", (x0, x1, y0 + 18, y1 - 18, mid_top - 18.0, mid_top)))
    if high_top is not None:
        out.append(("high board", (x0, x1, y0 + 18, y1 - 18, high_top - 18.0, high_top)))
    return out


def bin_boxes(F=114.0, depth=90.0):
    x0, x1 = BIN_X; y0, y1 = BIN_Y; t = 3.0; zt = F + depth; zb = F - 4.0
    return [("bin wall -X", (x0 - t, x0, y0 - t, y1 + t, zb, zt)), ("bin wall +X", (x1, x1 + t, y0 - t, y1 + t, zb, zt)),
            ("bin wall -Y", (x0, x1, y0 - t, y0, zb, zt)), ("bin wall +Y", (x0, x1, y1, y1 + t, zb, zt)),
            ("bin floor", (x0, x1, y0, y1, zb, F)), ("drawer sled under the bin", (x0 - 3, x1 + 3, y0 - 3, y1 + 3, 0.0, zb))]


DROP_DECK = ("so100_deck", "so100_rest", "so100_stowed_switch", "bus_adapter", "pclip_moving")


def mount_boxes(r, z_arm):
    """The new mount hardware (moves with r)."""
    k = MOUNT["kind"]; px, py = pan_xy(r)
    if k == "inv":   # C-hanger: top plate (deck footprint) + 2 cheeks outside the carrier + bottom plate holding the base
        zt = z_arm
        return [("hanger top plate", (-95.0 + r, 74.0 + r, -170.0, -50.0, zt + 124.0, zt + 132.0)),
                ("hanger cheek -Y", (px - 75.0, px + 31.0, -170.0, -162.0, zt + ZF_INV, zt + 132.0)),
                ("hanger cheek +Y", (px - 75.0, px + 31.0, -58.0, -50.0, zt + ZF_INV, zt + 132.0)),
                ("hanger bottom plate", (px - 75.0, px + 31.0, -170.0, -50.0, zt + ZF_INV, zt + ZF_INV + 8.0))]
    if k == "gal":
        fz = face_z(z_arm)
        return [("gal plate", (px - 75.0, px + 31.0, py - 60.0, py + 60.0, fz, fz + 8.0)),
                ("gal riser", (px - 75.0, px + 31.0, -58.0, -50.0, min(z_arm + 52.0, fz), max(z_arm + 132.0, fz + 8.0)))]
    if k == "side":   # vertical plate behind the base face, from under the base up to the carrier underside (bolted to the deck boss)
        pz = face_z(z_arm)
        zlo = pz - (74.0 if MOUNT["flip"] else 30.0); zhi = max(z_arm + 52.0, pz + (30.0 if MOUNT["flip"] else 74.0))
        return [("side plate", (px - 8.0, px, -170.0, -50.0, zlo, zhi)),
                ("side plate gusset to carrier", (px - 60.0, px, -170.0, -150.0, z_arm + 27.0, z_arm + 52.0))]
    if k == "drop":
        fz = face_z(z_arm)
        return [("drop plate", (px - 75.0, px + 31.0, py - 60.0, py + 60.0, fz - 8.0, fz)),
                ("drop 2020 post", (px - 60.0, px - 40.0, min(py, -110.0) - 10.0, max(py, -110.0) + 10.0, fz - 8.0, z_arm + 27.0))]
    return []


def robot_boxes(r, z_arm, loop=True):
    out = [(n, b) for n, b in B.robot_boxes(r, z_arm) if not n.startswith("base electronics")
           and not (MOUNT["kind"] != "up" and n.split("/")[-1] in DROP_DECK)]
    out += [("electronics tray (+parts)", (-122.0, 38.0, -188.0, -20.0, 0.0, 160.0)), ("laptop + clips", (-180.0, 180.0, -16.0, 231.0, 0.0, 140.0)),
            ("base frame (side rail to x 200, under the tray)", (-200.0, 200.0, -205.0, 245.0, 0.0, 60.0))]
    out += mount_boxes(r, z_arm)
    if loop:
        import bfmodel as C
        out += C.loop_boxes(r, z_arm)
    return out


def so_base_box(r, z_arm):
    P = B.so_points_world(B.q_from([0, 0, 0, 0, 0]), r, z_arm, stride=1, links=["base"])["base"]
    return (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), P[:, 2].max())


def clearance(q5, r, z_arm, boxes, stride=6, skip=()):
    """min signed distance of the moving SO-100 links (mesh points) to every box; returns (d, label)."""
    P = B.so_points_world(B.q_from(q5), r, z_arm, stride=stride, links=B.MOVING_LINKS)
    best = (1e9, None)
    for n, b in boxes:
        for ln, pts in P.items():
            if ln == "shoulder" and (n.startswith("hanger") or n.startswith("drop plate") or n.startswith("side plate") or n.startswith("gal") or n == "stage/so100_deck"):
                continue
            if (ln, n) in skip:
                continue
            d = float(B._box_sd(pts, b).min())
            if d < best[0]:
                best = (d, f"{ln} vs {n}")
    return best


def static_clear(r, z_arm, boxes):
    """SO-100 base + mount hardware vs the given (env) boxes, bounding boxes."""
    parts = [("so100 base", so_base_box(r, z_arm))] + mount_boxes(r, z_arm)
    best = (1e9, None)
    for pn, pb in parts:
        for sn, sb in boxes:
            d = B._bb_dist(pb, sb)
            if d < best[0]:
                best = (round(d, 1), f"{pn} vs {sn}")
    return best


# ------------------------------------------------------------------ IK with r and z_arm as extra variables
LIM5 = [(l, h) for l, h in B.LIM]


def solve(target, approach, r_rng=(0.0, 339.0), z_rng=(300.0, 960.0), seeds=None, r_seeds=(0.0, 170.0, 339.0), z_seeds=None,
          jaw_axis=None):
    target = np.asarray(target, float); a_t = np.asarray(approach, float); a_t = a_t / np.linalg.norm(a_t)
    lo = np.array([l for l, h in LIM5] + [r_rng[0], z_rng[0]]); hi = np.array([h for l, h in LIM5] + [r_rng[1], z_rng[1]])
    hi = np.maximum(hi, lo + 1e-3)

    def res(v):
        p, a, j = B.tcp_world(B.q_from(v[:5]), v[5], v[6])
        out = [*(p - target), *(150.0 * (a - a_t))]
        if jaw_axis is not None:
            out.append(60.0 * (1.0 - abs(float(np.dot(j, jaw_axis)))))
        return np.array(out)
    sols = []
    for s in (seeds or SEEDS):
        for rs in r_seeds:
            for zs in (z_seeds or [sum(z_rng) / 2]):
                v0 = np.clip(np.array(list(s) + [rs, zs], float), lo + 1e-4, hi - 1e-4)
                try:
                    R = least_squares(res, v0, bounds=(lo, hi), xtol=1e-8, ftol=1e-8, max_nfev=500)
                except Exception:
                    continue
                p, a, j = B.tcp_world(B.q_from(R.x[:5]), R.x[5], R.x[6])
                if np.linalg.norm(p - target) < 1.5 and math.degrees(math.acos(max(-1, min(1, float(a @ a_t))))) < 3.0:
                    sols.append(R.x.copy())
    # dedupe
    out = []
    for s in sols:
        if all(np.max(np.abs(s[:5] - o[:5])) > 0.05 or abs(s[5] - o[5]) > 5 or abs(s[6] - o[6]) > 5 for o in out):
            out.append(s)
    return out


SEEDS = [(0, 2.0, -1.5, 0.0, 0.0), (0, 1.2, -2.0, 0.5, 0.0), (0, 2.6, -1.0, -0.5, 1.5), (0, 1.6, -2.6, 1.0, 0.0),
         (0, 0.6, -1.0, -1.0, 0.0), (0, 2.6, -1.0, -1.5, 0.0), (0, 3.0, -0.6, -1.5, 0.0), (0, 0.8, -2.8, 0.8, 0.0),
         (0, 1.0, -0.5, 1.0, 1.57), (0, 0.3, -2.0, 1.0, 0.0), (0, 2.2, -0.6, -1.6, 0.0), (0.6, 2.0, -1.5, 0.0, 0.0),
         (-0.6, 2.0, -1.5, 0.0, 0.0), (0, 1.5, -1.0, -1.2, 1.57)]


def tilt_dirs(max_tilt, radial_xy=None, azimuths=8):
    out = [("top-down", np.array([0.0, 0.0, -1.0]))]
    for t in (15.0, 30.0, 45.0):
        if t > max_tilt:
            break
        for k in range(azimuths):
            az = 2 * math.pi * k / azimuths
            out.append((f"tilt{int(t)}@{int(math.degrees(az))}", np.array([math.sin(math.radians(t)) * math.cos(az),
                                                                         math.sin(math.radians(t)) * math.sin(az), -math.cos(math.radians(t))])))
    return out

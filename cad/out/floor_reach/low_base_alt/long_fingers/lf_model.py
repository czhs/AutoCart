"""CONCEPT 3b "LONG FINGERS" (2026-11-24) - box model patch on top of ../../arm_reach_down/armodel.py (mount 'up' = TODAY's
platform: upright SO-100 on the stage deck, base bottom z_arm + 132, lift 300..960, stage r 0..339).  Nothing else changes on
the robot: the two SO-100 jaws get printed EXTENSION fingers (bolted to / reprinted from the vendor jaw STEP) that lengthen
both fingers by E mm along the approach (-Y of the gripper link).  Writes nothing outside this folder.

Model (env LF_E, LF_T, LF_KG):
  * TCP moves E along the approach: robot_b.TCP_GRIP (metres, B_final frame) and so100_kin.TCP_IN_GRIPPER (mm, servo model).
  * Finger bars in the gripper frame, added to the gripper-link point cloud at FULL density (not strided):
      fixed finger  x  7.9 .. 7.9+T,   y -(106.4+E) .. -60, z -9..9   (inner face = vendor fixed-jaw pad face)
      moving finger x -62-T .. -62,    y -(106.4+E) .. -60, z -9..9   (inner face 20 mm open on a 50 mm item; conservative)
  * Finger mass LF_KG at the bar centroid (both bars), into gravity torque and the dynamic inertia term (x1.2 like the links).
  * Everything else = armodel / loads_tol definitions (11 V hot 2.29 N.m, SO-100 x1.2, 37 g wrist camera, 3 rad/s^2).
BOX MODEL: vendor-mesh link points vs axis-aligned boxes. No VTK real-mesh distances, no MuJoCo.
"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "arm_reach_down"))
import numpy as np
import armodel as M

B, KS, L = M.B, M.KS, M.L
E = float(os.environ.get("LF_E", "220"))
FT = float(os.environ.get("LF_T", "10"))
FKG = float(os.environ.get("LF_KG", "0.06"))
TIP_Y = 106.4 + E

TCP_MM = np.array([-17.0, -88.0 - E, 0.0])
B.TCP_GRIP = TCP_MM / 1000.0
KS.TCP_IN_GRIPPER = TCP_MM.copy()
FCOM_MM = np.array([-17.0, -(60.0 + TIP_Y) / 2.0, 0.0])


def _bar(x0, x1, y0, y1, z0, z1, h=2.0):
    xs = np.linspace(x0, x1, max(2, int(abs(x1 - x0) / h) + 1)); ys = np.linspace(y0, y1, max(2, int(abs(y1 - y0) / h) + 1))
    zs = np.linspace(z0, z1, max(2, int(abs(z1 - z0) / h) + 1))
    P = []
    for X, Y, Z in ((xs, ys, [z0, z1]), (xs, [y0, y1], zs), ([x0, x1], ys, zs)):
        g = np.array(np.meshgrid(X, Y, Z, indexing="ij")).reshape(3, -1).T
        P.append(g)
    return np.unique(np.vstack(P).round(3), axis=0)


FP_MM = np.vstack([_bar(7.9, 7.9 + FT, -TIP_Y, -60.0, -9.0, 9.0), _bar(-62.0 - FT, -62.0, -TIP_Y, -60.0, -9.0, 9.0)])
FP = FP_MM / 1000.0                     # B_final gripper frame is in metres (mount_T scales x1000)
_spw = B.so_points_world


def so_points_world(q, r, z_arm, stride=2, links=None):
    out = _spw(q, r, z_arm, stride=stride, links=links)
    if "gripper" in out:
        T = B.link_T_world(q, r, z_arm)["gripper"]
        out["gripper"] = np.vstack([out["gripper"], (T[:3, :3] @ FP.T).T + T[:3, 3]])
    return out


B.so_points_world = so_points_world


def demand(q6, pl, scale=1.2):
    masses = {ln: L.SO_EXTRA.get(ln, KS.LD[ln]["mass"]) * scale for ln in KS.CHAIN}
    gb = M.g_base()
    t = KS.static_torques(q6, pl, g_dir=tuple(gb), masses=masses)
    F = KS.fk(q6)
    pc = (F["gripper"] @ np.r_[M.CAM_COM, 1.0])[:3]; pf = (F["gripper"] @ np.r_[FCOM_MM, 1.0])[:3]
    axes = KS.joint_axes_world(q6)[:5]
    for jn, o, ax in axes:
        for m_, p_ in ((M.CAM_KG, pc), (FKG, pf)):
            t[jn] += float(np.dot(np.cross((p_ - o) / 1000.0, gb * m_ * L.G * scale), ax))
    st = {j: abs(t[j]) for j in M.JN}
    dy = {}
    for j in M.JN:
        o, a = [(o_, a_) for jn, o_, a_ in axes if jn == j][0]
        d = pf - o; d = d - np.dot(d, a) * a
        Jf = FKG * scale * (np.linalg.norm(d) / 1000.0) ** 2
        dy[j] = st[j] + (L.so_inertia_about(q6, j, pl) * scale + Jf) * L.ALPHA
    return st, dy


M.demand = demand


def grip_force_ratio():
    """Moving-jaw lever: pivot (URDF joint 'gripper') at (-20.2, -24.4) in the gripper frame; contact normal along x at the TCP
    depth -> lever = |y_tcp - y_pivot|. Returns (lever_today, lever_long, ratio)."""
    lt = abs(-88.0 + 24.4); ll = abs(-88.0 - E + 24.4)
    return lt, ll, lt / ll

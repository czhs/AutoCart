"""SO-100 kinematics on the AutoCart telescoping stage. Pure numpy + xml (no ROS, no scipy).

Port of cad/so100/B_final/so100_kin.py + robot_b.py (mount_T, tcp_world, ik residual, joint_torques). The vendor URDF
(TheRobotStudio/SO-ARM100 Simulation/SO100/so100.urdf, Apache-2.0) is shipped in urdf/so100_vendor.urdf and parsed here,
so the numbers (including the 1.57079 rpy values) are exactly the ones the B_final chains were verified with.

Frames
  * CAD world (mm): X right = shelf side, Y forward, Z up (cad/src/spec.py). Every chain number is in this frame.
  * ROS base_footprint (m): x = Y/1000, y = -X/1000, z = Z/1000 (CONTRACT 2.4).
  * SO-100 base frame (URDF 'base', m): axes equal the ROS base axes (CAD Rz(+90) then CAD->ROS = identity).
Mount (B_final 1.1): pan axis at CAD (41 + r, -110), base bottom at z_arm + 132, pan 0 = arm toward +X (shelf).
Joint vector order: JOINTS = shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper (rad, URDF).
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
ARM5 = JOINTS[:5]
ROS_PREFIX = 'so100_'
ROS_JOINTS = tuple(ROS_PREFIX + j for j in JOINTS)

# ---- B_final mount and TCP (robot_b.py)
PAN_X0 = 41.0                               # pan axis CAD x at stage r = 0 (mm)
Y0 = -110.0                                 # arm centreline CAD y (spec.ARM_Y)
ZB_OFF = 132.0                              # SO-100 base bottom = z_arm + 132
PAN_IN_BASE = np.array([0.0, -45.2, 0.0])   # pan axis in the SO-100 base frame (mm)
TCP_GRIP = np.array([-0.017, -0.088, 0.0])  # TCP in the URDF 'gripper' link (m): 88 along the fingers, 17 to the jaw
APPROACH_GRIP = np.array([0.0, -1.0, 0.0])
JAWAXIS_GRIP = np.array([0.0, 0.0, 1.0])
_RZ90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])   # SO-100 base frame -> CAD world
G = 9.81
SO_BASE_MASS = 0.150                        # URDF base 1.0 kg is a placeholder (robot_b)

HERE = os.path.dirname(os.path.abspath(__file__))


def default_urdf():
    """Vendor URDF: package share (installed) or the source tree (tests)."""
    cands = [os.path.join(HERE, '..', 'urdf', 'so100_vendor.urdf')]
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.insert(0, os.path.join(get_package_share_directory('autocart_so100'), 'urdf', 'so100_vendor.urdf'))
    except Exception:  # noqa: BLE001 - no ROS (unit tests)
        pass
    for c in cands:
        if os.path.exists(c):
            return os.path.abspath(c)
    raise FileNotFoundError('so100_vendor.urdf not found in %s' % cands)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(a, t):
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _H(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


class So100Kinematics:
    def __init__(self, urdf=None):
        self.urdf = urdf or default_urdf()
        root = ET.parse(self.urdf).getroot()
        self.links = {}
        for L in root.findall('link'):
            inn = L.find('inertial')
            m = float(inn.find('mass').get('value')) if inn is not None else 0.0
            com = [float(x) for x in inn.find('origin').get('xyz').split()] if inn is not None else [0, 0, 0]
            self.links[L.get('name')] = dict(mass=m, com=np.array(com))
        self.links['base']['mass'] = SO_BASE_MASS
        self.links['base']['com'] = np.array([0.0, -0.025, 0.035])
        self.joints = []
        for J in root.findall('joint'):
            o, lim = J.find('origin'), J.find('limit')
            xyz = [float(x) for x in o.get('xyz').split()]
            rpy = [float(x) for x in o.get('rpy').split()]
            self.joints.append(dict(name=J.get('name'), parent=J.find('parent').get('link'),
                                    child=J.find('child').get('link'), T0=_H(_rpy(*rpy), xyz),
                                    axis=np.array([float(x) for x in J.find('axis').get('xyz').split()]),
                                    lo=float(lim.get('lower')), hi=float(lim.get('upper'))))
        names = [j['name'] for j in self.joints]
        if tuple(names) != JOINTS:
            raise ValueError('unexpected SO-100 joint order %s' % names)
        self.limits = {j['name']: (j['lo'], j['hi']) for j in self.joints}
        # links moved by each joint (for gravity torques)
        self.down = {}
        for j in self.joints:
            out, todo = [], [j['child']]
            while todo:
                ln = todo.pop()
                out.append(ln)
                todo += [k['child'] for k in self.joints if k['parent'] == ln]
            self.down[j['name']] = out

    # ------------------------------------------------------------------ forward kinematics
    @staticmethod
    def qdict(q):
        if isinstance(q, dict):
            return {n: float(q.get(n, 0.0)) for n in JOINTS}
        q = list(q) + [0.0] * (6 - len(q))
        return {n: float(v) for n, v in zip(JOINTS, q)}

    def fk(self, q):
        """{link: 4x4} in the SO-100 base frame (m)."""
        q = self.qdict(q)
        T = {'base': np.eye(4)}
        for j in self.joints:
            T[j['child']] = T[j['parent']] @ j['T0'] @ _H(_axis_angle(j['axis'], q[j['name']]))
        return T

    def joint_frames(self, q):
        """{joint: (position m, axis)} in the base frame."""
        q = self.qdict(q)
        T = {'base': np.eye(4)}
        out = {}
        for j in self.joints:
            Tpre = T[j['parent']] @ j['T0']
            out[j['name']] = (Tpre[:3, 3].copy(), Tpre[:3, :3] @ j['axis'])
            T[j['child']] = Tpre @ _H(_axis_angle(j['axis'], q[j['name']]))
        return out

    @staticmethod
    def mount_T(r, z_arm):
        """SO-100 base frame (m) -> CAD world (mm), stage r and lift z_arm in mm."""
        o = np.array([PAN_X0 + r, Y0, z_arm + ZB_OFF]) - _RZ90 @ PAN_IN_BASE
        T = np.eye(4)
        T[:3, :3] = _RZ90 * 1000.0
        T[:3, 3] = o
        return T

    def link_T_world(self, q, r, z_arm):
        M = self.mount_T(r, z_arm)
        return {k: M @ v for k, v in self.fk(q).items()}

    def tcp_world(self, q, r, z_arm):
        """-> (TCP position mm, approach unit vector, jaw-axis unit vector) in the CAD world."""
        Tg = self.mount_T(r, z_arm) @ self.fk(q)['gripper']
        p = (Tg @ np.r_[TCP_GRIP, 1.0])[:3]
        a = Tg[:3, :3] @ APPROACH_GRIP
        j = Tg[:3, :3] @ JAWAXIS_GRIP
        return p, a / np.linalg.norm(a), j / np.linalg.norm(j)

    def tcp_base(self, q):
        """TCP in the SO-100 base frame (m)."""
        return (self.fk(q)['gripper'] @ np.r_[TCP_GRIP, 1.0])[:3]

    def shoulder_tcp_horizontal_mm(self, q):
        """R1: horizontal distance shoulder-lift axis -> TCP (mm)."""
        jf = self.joint_frames(q)
        d = self.tcp_base(q) - jf['shoulder_lift'][0]
        return 1000.0 * math.hypot(d[0], d[1])

    # ------------------------------------------------------------------ statics (robot_b.joint_torques, world gravity -Z)
    def gravity_torques(self, q, payload=0.0):
        """Static gravity torque (N.m) about each joint axis; base frame z is world up (arm upright)."""
        q = self.qdict(q)
        T = self.fk(q)
        jf = self.joint_frames(q)
        p_tcp = self.tcp_base(q)
        g = np.array([0.0, 0.0, -G])
        out = {}
        for jn in JOINTS:
            pj, aj = jf[jn]
            aj = aj / np.linalg.norm(aj)
            tau = np.zeros(3)
            for ln in self.down[jn]:
                L = self.links[ln]
                c = (T[ln] @ np.r_[L['com'], 1.0])[:3]
                tau += np.cross(c - pj, L['mass'] * g)
            if payload and jn != 'gripper':
                tau += np.cross(p_tcp - pj, payload * g)
            out[jn] = float(np.dot(tau, aj))
        return out

    # ------------------------------------------------------------------ inverse kinematics (5 DOF, stage + lift fixed)
    def ik(self, target, approach, r, z_arm, seed, jaw_axis=None, w_dir=150.0, w_jaw=60.0, iters=80):
        """Damped least squares on the residual of robot_b.ik (mm + weighted direction + jaw), joint-limit clamped.
        Returns dict(q (5,), pos_err_mm, dir_err_deg). Converges to the solution nearest `seed` (continuity)."""
        target = np.asarray(target, float)
        approach = np.asarray(approach, float)
        approach = approach / np.linalg.norm(approach)
        lo = np.array([self.limits[n][0] for n in ARM5]) + 1e-3
        hi = np.array([self.limits[n][1] for n in ARM5]) - 1e-3
        x = np.clip(np.asarray(seed, float)[:5], lo, hi)

        def res(v):
            p, a, j = self.tcp_world(v, r, z_arm)
            out = list(p - target) + list(w_dir * (a - approach))
            if jaw_axis is not None:
                out.append(w_jaw * (1.0 - abs(float(np.dot(j, jaw_axis)))))
            return np.array(out)
        lam = 1e-2
        f = res(x)
        cost = float(f @ f)
        for _ in range(iters):
            J = np.empty((len(f), 5))
            h = 1e-6
            for k in range(5):
                xx = x.copy()
                xx[k] += h
                J[:, k] = (res(xx) - f) / h
            A = J.T @ J
            gvec = J.T @ f
            improved = False
            for _t in range(8):
                dx = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), gvec)
                xn = np.clip(x + dx, lo, hi)
                fn = res(xn)
                cn = float(fn @ fn)
                if cn < cost:
                    x, f, cost = xn, fn, cn
                    lam = max(lam / 3.0, 1e-7)
                    improved = True
                    break
                lam *= 4.0
            if not improved or cost < 1e-10 or float(np.max(np.abs(dx))) < 1e-10:
                break
        p, a, _ = self.tcp_world(x, r, z_arm)
        return dict(q=x, pos_err_mm=float(np.linalg.norm(p - target)),
                    dir_err_deg=math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, approach)))))))


# ---------------------------------------------------------------------------------------------------- frame helpers
def ros_to_cad(xyz_m):
    """base_footprint (m) -> CAD world (mm)."""
    x, y, z = xyz_m
    return np.array([-y * 1000.0, x * 1000.0, z * 1000.0])


def cad_to_ros(xyz_mm):
    X, Y, Z = xyz_mm
    return np.array([Y / 1000.0, -X / 1000.0, Z / 1000.0])


def so100_base_in_arm_link():
    """Fixed joint arm_link -> so100_base (ROS, m) for the URDF. arm_link (CAD URDF) is at CAD (260 + r, -110, z_arm)
    with ROS-aligned axes; the SO-100 base frame is at CAD (-4.2 + r, -110, z_arm + 132) with ROS-aligned axes."""
    o = So100Kinematics.mount_T(0.0, 0.0)[:3, 3]           # CAD mm at r = 0, z_arm = 0
    d_cad = o - np.array([260.0, Y0, 0.0])
    return tuple(float(v) for v in cad_to_ros(d_cad)), (0.0, 0.0, 0.0)

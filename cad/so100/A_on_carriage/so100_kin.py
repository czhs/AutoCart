"""SO-ARM100 (follower) kinematics from the vendor URDF (TheRobotStudio/SO-ARM100, Simulation/SO100/so100.urdf, Apache-2.0).

Units: this module works in MILLIMETRES (the URDF is in metres). Frames:
  arm base frame B = the URDF 'base' link frame: z up (= the shoulder-pan axis direction), mounting face at z = 0,
  pan axis at (0, -45.2) in B.  World placement is done by the caller with a 4x4 matrix.
Joint order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper (rad, URDF conventions/limits).
"""
import os, math
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "vendor", "so_arm100_repo")   # copy kept inside A_on_carriage (shared so100/ is used by other studies)
URDF = os.path.join(REPO, "Simulation", "SO100", "so100.urdf")
ASSETS = os.path.join(REPO, "Simulation", "SO100", "assets")
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle(ax, a):
    ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def T(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p
    return M


def _parse():
    root = ET.parse(URDF).getroot()
    J, L = {}, {}
    for j in root.findall("joint"):
        o = j.find("origin"); a = j.find("axis"); lim = j.find("limit")
        J[j.get("name")] = dict(parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                                xyz=np.array([float(v) for v in o.get("xyz").split()]) * 1000.0,
                                rpy=[float(v) for v in o.get("rpy").split()],
                                axis=np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.array([0, 0, 1.0]),
                                lim=(float(lim.get("lower")), float(lim.get("upper"))))
    for l in root.findall("link"):
        inert = l.find("inertial")
        m = float(inert.find("mass").get("value")) if inert is not None else 0.0
        com = np.array([float(v) for v in inert.find("origin").get("xyz").split()]) * 1000.0 if inert is not None else np.zeros(3)
        meshes = [v.find("geometry/mesh").get("filename").split("/")[-1] for v in l.findall("visual")]
        L[l.get("name")] = dict(mass=m, com=com, meshes=meshes)
    return J, L


JD, LD = _parse()
LIMITS = [JD[n]["lim"] for n in JOINTS]
CHAIN = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]

# TCP in the 'gripper' link frame (measured from the Fixed_Jaw / Moving_Jaw meshes): fixed-jaw pad inner face x = +7.9,
# fixed-jaw tip y = -106.4, pads overlap y -70..-106 -> grasp depth y = -88. TCP = centre of a 50 mm wide item held
# against the fixed jaw: x = 7.9 - 25 = -17. Jaw opening at gripper q = 1.0 rad ~ 85 mm.
TCP_IN_GRIPPER = np.array([-17.0, -88.0, 0.0])
APPROACH_IN_GRIPPER = np.array([0.0, -1.0, 0.0])      # fingers point along -y of the gripper link


def fk(q):
    """Return dict link -> 4x4 transform in the arm base frame (mm), plus 'tcp' and approach vector."""
    q = list(q) + [0.0] * (6 - len(q))
    out = {"base": np.eye(4)}
    for i, jn in enumerate(JOINTS):
        j = JD[jn]
        Tj = out[j["parent"]] @ T(rpy_m(*j["rpy"]), j["xyz"]) @ T(axis_angle(j["axis"], q[i]))
        out[j["child"]] = Tj
    G = out["gripper"]
    out["tcp"] = G @ T(p=TCP_IN_GRIPPER)
    out["approach"] = G[:3, :3] @ APPROACH_IN_GRIPPER
    return out


def tcp(q):
    return fk(q)["tcp"][:3, 3]


# URDF base mass is a placeholder (1.0 kg, "approximate"); the SO-101 URDF gives 0.147 kg for the printed base + motor 1.
MASS_OVERRIDE = {"base": 0.15}


def com_and_mass(q, payload_kg=0.0, extra=()):
    """Mass-weighted CG of the moving + base links in the arm base frame. extra = [(kg, xyz_in_base)]."""
    F = fk(q)
    m_tot, mc = 0.0, np.zeros(3)
    for ln in CHAIN:
        m = MASS_OVERRIDE.get(ln, LD[ln]["mass"])
        c = (F[ln] @ np.r_[LD[ln]["com"], 1.0])[:3]
        m_tot += m; mc += m * c
    if payload_kg:
        p = F["tcp"][:3, 3]; m_tot += payload_kg; mc += payload_kg * p
    for m, c in extra:
        m_tot += m; mc += m * np.asarray(c)
    return m_tot, mc / m_tot


def joint_axes_world(q):
    """(origin, axis) of every joint in the base frame, for static torque."""
    q = list(q) + [0.0] * (6 - len(q))
    out = {"base": np.eye(4)}; res = []
    for i, jn in enumerate(JOINTS):
        j = JD[jn]
        Tp = out[j["parent"]] @ T(rpy_m(*j["rpy"]), j["xyz"])
        res.append((jn, Tp[:3, 3].copy(), Tp[:3, :3] @ (j["axis"] / np.linalg.norm(j["axis"]))))
        out[j["child"]] = Tp @ T(axis_angle(j["axis"], q[i]))
    return res


def static_torques(q, payload_kg=0.0, g_dir=(0, 0, -1), masses=None):
    """Gravity torque (N*m) at each joint, links + payload at the TCP. g_dir in the BASE frame."""
    F = fk(q)
    g = np.asarray(g_dir, float) * 9.81
    pts = []
    for ln in CHAIN:
        m = (masses or {}).get(ln, LD[ln]["mass"])
        pts.append((ln, m, (F[ln] @ np.r_[LD[ln]["com"], 1.0])[:3]))
    if payload_kg:
        pts.append(("payload", payload_kg, F["tcp"][:3, 3]))
    order = {ln: k for k, ln in enumerate(CHAIN)}
    res = {}
    for k, (jn, o, ax) in enumerate(joint_axes_world(q)):
        child_idx = k + 1                                  # links downstream of joint k
        tau = 0.0
        for ln, m, c in pts:
            if ln == "payload" or order[ln] >= child_idx:
                tau += np.dot(np.cross((c - o) / 1000.0, m * g), ax)
        res[jn] = tau
    return res


def ik(target, approach=None, q0=None, roll=None, w_dir=150.0, limits=True):
    """Least-squares IK for the 5-DOF arm: TCP position (mm) + optional approach direction. Returns (q, pos_err_mm, dir_err_deg)."""
    from scipy.optimize import least_squares
    target = np.asarray(target, float)
    a = None if approach is None else np.asarray(approach, float) / np.linalg.norm(approach)
    def res(x):
        q = list(x[:4]) + [roll if roll is not None else 0.0, 0.0]
        F = fk(q); r = list(F["tcp"][:3, 3] - target)
        if a is not None:
            r += list(w_dir * (F["approach"] - a))
        return r
    lo = [LIMITS[i][0] for i in range(4)]; hi = [LIMITS[i][1] for i in range(4)]
    best = None
    seeds = [q0] if q0 is not None else []
    seeds += [[0, 1.0, -1.5, 0.3], [0, 2.0, -1.5, -0.5], [0, 1.5, -0.5, -1.0], [0.5, 2.5, -2.5, 0.5], [-0.5, 1.2, -2.0, 1.0],
              [0, 0.5, -0.3, -0.2], [0, 3.0, -2.8, -1.5], [1.5, 1.5, -1.5, 0], [-1.5, 1.5, -1.5, 0]]
    for s in seeds:
        s = np.clip(np.asarray(s[:4], float), np.array(lo) + 1e-3, np.array(hi) - 1e-3)
        r = least_squares(res, s, bounds=(lo, hi) if limits else (-np.inf, np.inf), xtol=1e-10, ftol=1e-10)
        if best is None or r.cost < best.cost:
            best = r
    q = list(best.x) + [roll if roll is not None else 0.0, 0.0]
    F = fk(q)
    pe = float(np.linalg.norm(F["tcp"][:3, 3] - target))
    de = 0.0 if a is None else math.degrees(math.acos(max(-1, min(1, float(np.dot(F["approach"], a))))))
    return q, pe, de


def link_meshes():
    """{link: [(mesh_file, kind)]}; kind 'printed' or 'servo'."""
    return {ln: [(m, "servo" if "Motor" in m else "printed") for m in LD[ln]["meshes"]] for ln in CHAIN}


if __name__ == "__main__":
    for q in ([0] * 6, [0, 1.6, -1.6, 0, 0, 0]):
        F = fk(q)
        print(q, "tcp", F["tcp"][:3, 3].round(1), "approach", F["approach"].round(3))
        for ln in CHAIN:
            print("  ", ln, F[ln][:3, 3].round(1))
    print("masses", {k: v["mass"] for k, v in LD.items()}, sum(v["mass"] for v in LD.values()))

"""SO-100 (SO-ARM100 follower) kinematics from the vendor URDF (TheRobotStudio/SO-ARM100, Simulation/SO100/so100.urdf).

All lengths in the URDF are metres; this module works in MILLIMETRES.  Frames:
  base frame = URDF 'base' link: z up (table plane z = 0), pan axis at (0, -45.2) mm.
Joint angles are URDF radians (q = 0 is the URDF zero pose; LeRobot calibration offsets differ, see report).
"""
import os, math
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "..", "vendor", "so100_urdf", "so100.urdf")
ASSETS = os.path.join(HERE, "..", "vendor", "so100_urdf", "assets")


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle(ax, a):
    ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def H(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t; return M


def _parse():
    root = ET.parse(URDF).getroot()
    links = {}
    for l in root.findall("link"):
        vis = []
        for v in l.findall("visual"):
            m = v.find("geometry/mesh")
            mat = v.find("material")
            vis.append((m.get("filename").split("/")[-1], mat.get("name") if mat is not None else ""))
        inert = l.find("inertial")
        mass = float(inert.find("mass").get("value")) if inert is not None else 0.0
        com = [float(c) * 1000 for c in inert.find("origin").get("xyz").split()] if inert is not None else [0, 0, 0]
        links[l.get("name")] = dict(visuals=vis, mass=mass, com=np.array(com))
    joints = []
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(c) * 1000 for c in o.get("xyz").split()]
        rpy = [float(c) for c in o.get("rpy").split()]
        lim = j.find("limit")
        joints.append(dict(name=j.get("name"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                           T=H(rpy_mat(*rpy), xyz), axis=np.array([float(c) for c in j.find("axis").get("xyz").split()]),
                           lo=float(lim.get("lower")), hi=float(lim.get("upper"))))
    return links, joints


LINKS, JOINTS = _parse()
JN = [j["name"] for j in JOINTS]            # shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper
LIMITS = {j["name"]: (j["lo"], j["hi"]) for j in JOINTS}

# Tool centre point in the 'gripper' link frame (mm): between the jaws, ~21 mm back from the fixed-jaw tip
# (fixed jaw tip at y = -106.4 in Fixed_Jaw.stl); approach direction = -y of the gripper frame.
TCP_IN_GRIPPER = np.array([0.0, -85.0, 0.0])
APPROACH_IN_GRIPPER = np.array([0.0, -1.0, 0.0])
TIP_IN_GRIPPER = np.array([8.0, -106.4, 0.0])


def fk(q):
    """q: dict joint->rad (missing = 0). Returns dict link -> 4x4 (base frame, mm)."""
    T = {"base": np.eye(4)}
    for j in JOINTS:
        a = q.get(j["name"], 0.0)
        T[j["child"]] = T[j["parent"]] @ j["T"] @ H(axis_angle(j["axis"], a))
    return T


def tcp(q, pt=TCP_IN_GRIPPER):
    T = fk(q)["gripper"]
    return (T @ np.r_[pt, 1])[:3], T[:3, :3] @ APPROACH_IN_GRIPPER


def joint_origins(q):
    """Positions (base frame) of each joint axis origin + the axis direction."""
    T = {"base": np.eye(4)}; out = {}
    for j in JOINTS:
        Tj = T[j["parent"]] @ j["T"]
        out[j["name"]] = (Tj[:3, 3].copy(), Tj[:3, :3] @ j["axis"])
        T[j["child"]] = Tj @ H(axis_angle(j["axis"], q.get(j["name"], 0.0)))
    return out


def gravity_torques(q, payload_kg=0.0, g_dir=np.array([0, 0, -1.0]), link_masses=None):
    """Static joint torques (N*m) about each joint axis from link masses (URDF) + payload at the TCP.
    g_dir is gravity in the BASE frame."""
    T = fk(q); jo = joint_origins(q)
    masses = link_masses or {n: (LINKS[n]["mass"], LINKS[n]["com"]) for n in LINKS if n != "base"}
    pts = [((T[n] @ np.r_[c, 1])[:3], m) for n, (m, c) in masses.items()]
    p_tcp, _ = tcp(q)
    if payload_kg:
        pts.append((p_tcp, payload_kg))
    order = [j["child"] for j in JOINTS]
    tau = {}
    for k, j in enumerate(JOINTS):
        o, ax = jo[j["name"]]
        downstream = set(order[k:])
        t = 0.0
        for (p, m), name in zip(pts, list(masses.keys()) + (["payload"] if payload_kg else [])):
            if name in downstream or name == "payload":
                F = m * 9.81 * g_dir
                t += np.dot(np.cross((p - o) / 1000.0, F), ax)
        tau[j["name"]] = t
    return tau

"""SO-100 kinematics from the vendor URDF (TheRobotStudio/SO-ARM100 Simulation/SO100/so100.urdf, Apache-2.0).
Pure numpy + xml; no code from the vendor folder is executed. Units: metres inside, mm at the API.
"""
import os, math, xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VEND = os.path.abspath(os.path.join(HERE, "..", "vendor", "so100_sim"))
URDF = os.path.join(VEND, "so100.urdf")
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(a, t):
    a = np.asarray(a, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def H(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p; return M


def load():
    root = ET.parse(URDF).getroot()
    links = {}
    for L in root.findall("link"):
        vis = [v.find("geometry/mesh").get("filename") for v in L.findall("visual")]
        inn = L.find("inertial")
        m = float(inn.find("mass").get("value")) if inn is not None else 0.0
        com = [float(x) for x in inn.find("origin").get("xyz").split()] if inn is not None else [0, 0, 0]
        links[L.get("name")] = dict(meshes=vis, mass=m, com=com)
    joints = []
    for J in root.findall("joint"):
        o = J.find("origin")
        lim = J.find("limit")
        joints.append(dict(name=J.get("name"), parent=J.find("parent").get("link"), child=J.find("child").get("link"),
                           xyz=[float(x) for x in o.get("xyz").split()], rpy=[float(x) for x in o.get("rpy").split()],
                           axis=[float(x) for x in J.find("axis").get("xyz").split()],
                           lo=float(lim.get("lower")), hi=float(lim.get("upper")), effort=float(lim.get("effort"))))
    return links, joints


LINKS, JOINTS_DEF = load()


def fk(q):
    """q: dict joint->rad. Returns {link: 4x4 in the SO-100 base frame (metres)}."""
    T = {"base": np.eye(4)}
    for j in JOINTS_DEF:
        Tj = T[j["parent"]] @ H(_rpy(*j["rpy"]), j["xyz"]) @ H(_axis_angle(j["axis"], q.get(j["name"], 0.0)))
        T[j["child"]] = Tj
    return T


def joint_frames(q):
    """World position (m) and world axis of every joint at configuration q."""
    T = {"base": np.eye(4)}; out = {}
    for j in JOINTS_DEF:
        Tpre = T[j["parent"]] @ H(_rpy(*j["rpy"]), j["xyz"])
        out[j["name"]] = (Tpre[:3, 3].copy(), Tpre[:3, :3] @ np.asarray(j["axis"], float))
        T[j["child"]] = Tpre @ H(_axis_angle(j["axis"], q.get(j["name"], 0.0)))
    return out, T

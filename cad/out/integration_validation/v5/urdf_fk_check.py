"""integration v5: URDF forward kinematics check (pure python, no ROS): gripper_tcp of the generated URDF vs the CAD TCP
(robot.json tcp_check) at every integration pose; + structure (one root, every joint's links exist, no duplicate names).
    python3 urdf_fk_check.py <proj> [so100|elbow]"""
import json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np

PROJ = sys.argv[1]
EE = sys.argv[2] if len(sys.argv) > 2 else "so100"


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def axis_R(a, t):
    a = np.asarray(a, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def load(path):
    root = ET.parse(path).getroot()
    links = [l.get("name") for l in root.findall("link")]
    J = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        ax = j.find("axis")
        J[j.find("child").get("link")] = dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                                              xyz=[float(v) for v in (o.get("xyz") or "0 0 0").split()], rpy=[float(v) for v in (o.get("rpy") or "0 0 0").split()],
                                              axis=[float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0])
    return links, J


def fk(J, link, q):
    T = np.eye(4)
    chain = []
    while link in J:
        chain.append(J[link]); link = J[link]["parent"]
    for j in reversed(chain):
        M = np.eye(4); M[:3, :3] = rpy_R(*j["rpy"]); M[:3, 3] = j["xyz"]
        T = T @ M
        v = q.get(j["name"], 0.0)
        D = np.eye(4)
        if j["type"] in ("revolute", "continuous"):
            D[:3, :3] = axis_R(j["axis"], v)
        elif j["type"] == "prismatic":
            D[:3, 3] = np.asarray(j["axis"], float) / np.linalg.norm(j["axis"]) * v
        T = T @ D
    return T, link


urdf = os.path.join(PROJ, "sw", "ws", "src", "autocart_description", "urdf", "autocart_so100.urdf" if EE == "so100" else "autocart.urdf")
links, J = load(urdf)
roots = [l for l in links if l not in J]
out = dict(urdf=os.path.relpath(urdf, PROJ), n_links=len(links), n_joints=len(J), roots=roots, duplicate_links=len(links) - len(set(links)),
           missing_parent=[j["name"] for j in J.values() if j["parent"] not in links])
if EE == "so100":
    R = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "robot.json")))["robot"]
    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    err = {}
    for k, P in R["tcp_check"].items():
        q = dict(lift_joint=P["lift_joint"], arm_joint=P["arm_joint"])
        q.update({f"so100_{n}": v for n, v in zip(names, P["so100"])})
        T, root = fk(J, "gripper_tcp", q)
        err[k] = dict(urdf=[round(float(v), 5) for v in T[:3, 3]], cad=P["tcp_ros"], err_mm=round(1000 * float(np.linalg.norm(T[:3, 3] - np.array(P["tcp_ros"]))), 3), root=root)
    out["tcp"] = err
    out["ok"] = bool(len(roots) == 1 and not out["missing_parent"] and all(v["err_mm"] < 0.5 for v in err.values()))
else:
    sys.path.insert(0, os.path.join(PROJ, "cad", "src"))
    err = {}
    for tag, (z, r, e) in dict(stow=(350.0, 0.0, 180.0), default=(600.0, 150.0, 0.0), high_reach=(945.0, 209.0, 0.0), elbow_drop=(450.0, 60.0, 180.0)).items():
        t = (260.0 + r + 130.0 * math.cos(math.radians(e)), -110.0 - 130.0 * math.sin(math.radians(e)), z - 45.0)      # arm.tcp_at
        T, root = fk(J, "gripper_tcp", dict(lift_joint=z / 1000, arm_joint=r / 1000, elbow_joint=math.radians(e)))
        cad = np.array([t[1] / 1000, -t[0] / 1000, t[2] / 1000])
        err[tag] = dict(urdf=[round(float(v), 5) for v in T[:3, 3]], cad=[round(float(v), 5) for v in cad], err_mm=round(1000 * float(np.linalg.norm(T[:3, 3] - cad)), 3))
    out["tcp"] = err
    out["ok"] = bool(len(roots) == 1 and not out["missing_parent"] and all(v["err_mm"] < 0.5 for v in err.values()))
print(json.dumps(out, indent=1))
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), f"urdf_fk_{EE}.json"), "w"), indent=1)

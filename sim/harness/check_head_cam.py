"""Robot-camera AprilTag visibility check (headless on gpu-4090):

  LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu python harness/check_head_cam.py OUT_DIR [--robot model/autocart.xml]

Parks the robot at the arm's docking distance (shelf face 0.405 m from the axle, CAD x 405) in front of shelf unit A,
then for each board (0.35 / 0.85) renders the robot's own cameras and runs the tag36h11 detector (cv2.aruco):
  head_camera     fixed tilt on the pan servo (mast top), pan swept -40..+40 deg about 'facing the shelf';
                  C270 640x480 PORTRAIT (h 34.7 / v 45.3 deg) and 1280x720 portrait (h 28.6 / v 48.8 deg)
  carriage_camera (if the model has it) = the guide's alternative: the same webcam on the lift carriage looking along
                  the arm, lift at the board's tag height; no pan, no tilt axis
Reports per board: tag ids detected (of the 4 on that board), and the tag size in pixels (side of the black square).
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render  # noqa: E402,F401  (EGL via mjgl first)
import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import loader  # noqa: E402
from robot import Robot  # noqa: E402
from scenarios import DOCK, ITEMS, SHELF_FACE_Y  # noqa: E402

RES = {"C270_640x480_portrait": (480, 640, 45.3), "C270_1280x720_portrait": (720, 1280, 48.8)}


def detect(det, img):
    corners, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
    out = {}
    if ids is not None:
        for c, i in zip(corners, ids.flatten()):
            c = c.reshape(4, 2)
            out[int(i)] = round(float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])), 1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--robot", default=None)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    unit_x = 1.5
    res = dict(dock_m=DOCK, boards={})
    for board, z_board in ((0, 0.35), (1, 0.85)):
        want = sorted(it["tag_id"] for it in ITEMS.values() if it["unit"] == "A" and it["board"] == board)
        tag_z = float(np.mean([it["tag_center"][2] for it in ITEMS.values()
                               if it["unit"] == "A" and it["board"] == board]))
        m, d, info = loader.build(a.robot, spawn=(unit_x + 0.055, SHELF_FACE_Y + DOCK, 0.0))
        m.vis.global_.offwidth = max(m.vis.global_.offwidth, 1280)
        m.vis.global_.offheight = max(m.vis.global_.offheight, 1280)
        R = Robot(m, d, info["root"])
        R.set_initial_joints(lift_joint=min(max(tag_z, 0.30), R.joint_range("lift_joint")[1] - 0.01), arm_joint=0.0,
                             gripper_joint=0.03, head_pan_joint=0.0)
        for _ in range(300):
            R.apply(0.002)
            mujoco.mj_step(m, d)
        b = dict(tag_ids_on_board=want, tag_centre_z=round(tag_z, 3), head_camera={}, carriage_camera={})
        cam_h = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "robot/head_camera")
        cam_c = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "robot/carriage_camera")
        pan_adr = m.jnt_qposadr[R.jid["head_pan_joint"]] if "head_pan_joint" in R.jid else None
        for rname, (W, H, fovy) in RES.items():
            rr = mujoco.Renderer(m, H, W)
            per_pan, union = {}, {}
            for pan_deg in range(-40, 41, 10):
                if pan_adr is not None:
                    d.qpos[pan_adr] = math.radians(pan_deg)
                    mujoco.mj_forward(m, d)
                if cam_h >= 0:
                    m.cam_fovy[cam_h] = fovy
                    rr.update_scene(d, cam_h)
                    img = rr.render()
                    found = {k: v for k, v in detect(det, img).items() if k in want}
                    per_pan[pan_deg] = found
                    for k, v in found.items():
                        union[k] = max(union.get(k, 0), v)
                    if pan_deg == 0:
                        cv2.imwrite(os.path.join(a.out, f"head_{rname}_board{board}_pan0.png"),
                                    cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            b["head_camera"][rname] = dict(detected_any_pan=sorted(union), tag_px_max=union,
                                           per_pan={str(k): v for k, v in per_pan.items()},
                                           n=f"{len(union)}/{len(want)}")
            if pan_adr is not None:
                d.qpos[pan_adr] = 0.0
                mujoco.mj_forward(m, d)
            if cam_c >= 0:
                m.cam_fovy[cam_c] = fovy
                rr.update_scene(d, cam_c)
                img = rr.render()
                found = {k: v for k, v in detect(det, img).items() if k in want}
                b["carriage_camera"][rname] = dict(detected=sorted(found), tag_px=found, n=f"{len(found)}/{len(want)}")
                cv2.imwrite(os.path.join(a.out, f"carriage_{rname}_board{board}.png"),
                            cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            rr.close()
        res["boards"][f"board{board}_z{z_board}"] = b
    with open(os.path.join(a.out, "head_cam_check.json"), "w") as fh:
        json.dump(res, fh, indent=1)
    for k, b in res["boards"].items():
        print(k, "head:", {r: v["n"] for r, v in b["head_camera"].items()},
              "carriage:", {r: v["n"] for r, v in b["carriage_camera"].items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""World self-check: render every item's AprilTag head-on and from the aisle camera, detect with cv2.aruco
(DICT_APRILTAG_36h11) and confirm id + that the tile is not mirrored. Headless on gpu-4090:
  LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu python harness/check_tags.py OUT_DIR
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render  # noqa: E402  (imports mjgl first)
import cv2  # noqa: E402
import mujoco  # noqa: E402

import loader  # noqa: E402


def main(out):
    os.makedirs(out, exist_ok=True)
    m, d, info = loader.build(spawn=(-2.5, -2.0, 0.0))
    for _ in range(200):                                  # let items settle on the boards
        mujoco.mj_step(m, d)
    r = mujoco.Renderer(m, 720, 1280)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    res = dict(per_item={}, aisle_cam_ids=[])
    ok = 0
    for it in info["world_meta"]["items"]:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = it["tag_center"]
        cam.distance, cam.azimuth, cam.elevation = 0.45, -90.0, -5.0
        r.update_scene(d, cam)
        img = r.render()
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = det.detectMarkers(gray)
        found = [] if ids is None else ids.flatten().tolist()
        hit = it["tag_id"] in found
        ok += hit
        res["per_item"][it["name"]] = dict(tag_id=it["tag_id"], detected=found)
        if it["tag_id"] in (0, 9):
            cv2.imwrite(os.path.join(out, f"tag_closeup_{it['tag_id']:03d}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    for cname in ("cam_aisle", "cam_shelf_side", "cam_overview", "cam_threshold", "cam_lip", "cam_elevator",
                  "cam_elevator_wide", "cam_elevator_cab", "cam_spawn"):
        r.update_scene(d, cname)
        img = r.render()
        cv2.imwrite(os.path.join(out, f"world_{cname}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        if cname == "cam_aisle":
            _, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
            res["aisle_cam_ids"] = [] if ids is None else sorted(ids.flatten().tolist())
    res["closeup_detected"] = f"{ok}/{len(info['world_meta']['items'])}"
    with open(os.path.join(out, "tag_check.json"), "w") as fh:
        json.dump(res, fh, indent=1)
    print("closeup detected", res["closeup_detected"], "aisle cam ids", res["aisle_cam_ids"])
    return ok == len(info["world_meta"]["items"])


if __name__ == "__main__":
    sys.exit(0 if main(sys.argv[1] if len(sys.argv) > 1 else "out/world_check") else 1)

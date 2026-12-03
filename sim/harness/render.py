"""Headless rendering + MP4 writing. Importing this module first sets up EGL on gpu-4090 (mjgl) when available."""
import os
import shutil
import subprocess
import sys

for _p in (os.path.expanduser("~/autocart"),):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.append(_p)
try:
    import mjgl  # noqa: F401  (gpu-4090: NVIDIA EGL via the default display)
except Exception:                                   # Mac / other machines: let MuJoCo pick its default GL
    pass
import mujoco  # noqa: E402
import numpy as np  # noqa: E402


class VideoWriter:
    """Pipes RGB frames into ffmpeg (libx264, yuv420p)."""

    def __init__(self, path, w, h, fps=30):
        ff = shutil.which("ffmpeg")
        if ff is None:
            raise RuntimeError("ffmpeg not found")
        self.p = subprocess.Popen(
            [ff, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
             "-i", "-", "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", "-preset", "veryfast", path],
            stdin=subprocess.PIPE)

    def write(self, frame):
        self.p.stdin.write(np.ascontiguousarray(frame).tobytes())

    def close(self):
        self.p.stdin.close()
        self.p.wait()


class MultiCam:
    """Renders a row of named cameras (fixed world cameras, or 'follow' = free camera tracking the robot) into one
    tiled frame, with a small text overlay drawn by cv2 when available."""

    def __init__(self, model, cams, tile_w=640, tile_h=360):
        self.m = model
        self.cams = cams
        self.r = mujoco.Renderer(model, tile_h, tile_w)
        self.W, self.H = tile_w * len(cams), tile_h
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = [1, 1, 1, 0, 1, 1]        # hide group 3 (lidar puck stand-in) - keeps views clean
        self.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 0
        try:
            import cv2
            self.cv2 = cv2
        except Exception:
            self.cv2 = None

    def frame(self, data, root_body_id, text=None):
        tiles = []
        for c in self.cams:
            if c == "follow":
                cam = mujoco.MjvCamera()
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = data.xpos[root_body_id] + np.array([0, 0, 0.45])
                cam.distance, cam.azimuth, cam.elevation = 2.6, -135.0, -22.0
                self.r.update_scene(data, cam, scene_option=self.opt)
            else:
                self.r.update_scene(data, c, scene_option=self.opt)
            img = self.r.render().copy()
            if self.cv2 is not None:
                self.cv2.putText(img, c, (8, 20), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            tiles.append(img)
        img = np.concatenate(tiles, axis=1)
        if text and self.cv2 is not None:
            for k, line in enumerate(text.split("\n")):
                y = self.H - 12 - 22 * k
                self.cv2.putText(img, line, (8, y), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
                self.cv2.putText(img, line, (8, y), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 80), 1)
        return img

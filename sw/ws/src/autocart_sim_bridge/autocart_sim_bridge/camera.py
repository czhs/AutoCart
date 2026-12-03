"""CameraSim: head camera rendering on the GPU (headless EGL) in its own thread with its own MjData copy.

Publishes, on node `head_camera` (hardware node name):
  /head_camera/image_raw     rgb8; mono (W x H) or side-by-side stereo (2W x H, left | right) like a raw UVC stereo
                             module frame. Perception owns splitting it (CONTRACT 2.3).
  /head_camera/camera_info   intrinsics of the left camera, width = the published frame width.
  /head_camera/depth/image_raw + /head_camera/depth/camera_info  (optional, `depth:=true`): 32FC1 metres from the
                             left camera's z-buffer = ideal stereo depth (the optional iPhone RGB-D upgrade path).
"""
import array
import math
import threading
import time

import mujoco
import numpy as np

from sensor_msgs.msg import CameraInfo, Image


def _u8(a):
    """Humble's uint8[] setter iterates over bytes (~90 ms for a 1280x480 RGB frame); array('B') is taken as is."""
    out = array.array('B')
    out.frombytes(np.ascontiguousarray(a).tobytes())
    return out


class CameraSim:
    def __init__(self, node, world, lock, width=640, height=480, fps=15.0, stereo=True, depth=False,
                 frame_id='head_camera_optical_frame', log=None):
        self.node, self.w, self.lock = node, world, lock
        self.W, self.H, self.fps, self.stereo, self.depth = width, height, fps, stereo, depth
        self.frame_id = frame_id
        self.log = log or (lambda s: None)
        self.pub_img = node.create_publisher(Image, '/head_camera/image_raw', 5)
        self.pub_info = node.create_publisher(CameraInfo, '/head_camera/camera_info', 5)
        if depth:
            self.pub_depth = node.create_publisher(Image, '/head_camera/depth/image_raw', 5)
            self.pub_dinfo = node.create_publisher(CameraInfo, '/head_camera/depth/camera_info', 5)
        fovy = float(world.m.cam_fovy[mujoco.mj_name2id(world.m, mujoco.mjtObj.mjOBJ_CAMERA, 'head_cam_left')])
        self.f = (height / 2.0) / math.tan(math.radians(fovy) / 2.0)
        self.frames = 0
        self.error = None
        self._stop = threading.Event()
        self.th = threading.Thread(target=self._run, name='camera', daemon=True)

    def start(self):
        self.th.start()

    def stop(self):
        self._stop.set()
        self.th.join(timeout=2.0)

    def _info(self, stamp, width):
        ci = CameraInfo()
        ci.header.stamp = stamp
        ci.header.frame_id = self.frame_id
        ci.width, ci.height = width, self.H
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        cx, cy = (self.W - 1) / 2.0, (self.H - 1) / 2.0
        ci.k = [self.f, 0.0, cx, 0.0, self.f, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [self.f, 0.0, cx, 0.0, 0.0, self.f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def _run(self):
        try:
            r = mujoco.Renderer(self.w.m, self.H, self.W)
        except Exception as e:  # noqa: BLE001
            self.error = 'renderer unavailable: %r' % e
            self.log(self.error)
            return
        rd = mujoco.MjData(self.w.m)
        period = 1.0 / self.fps
        next_sim_t = 0.0
        while not self._stop.is_set():
            with self.lock:
                t = self.w.d.time
                if t >= next_sim_t:
                    rd.qpos[:] = self.w.d.qpos
                    rd.mocap_pos[:] = self.w.d.mocap_pos
                    rd.mocap_quat[:] = self.w.d.mocap_quat
                    rd.time = t
            if t < next_sim_t:
                time.sleep(0.002)
                continue
            next_sim_t = t + period
            mujoco.mj_forward(self.w.m, rd)
            stamp = self._stamp(t)
            r.update_scene(rd, camera='head_cam_left')
            left = r.render()
            img = left
            if self.stereo:
                r.update_scene(rd, camera='head_cam_right')
                img = np.concatenate([left, r.render()], axis=1)
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.height, msg.width = img.shape[0], img.shape[1]
            msg.encoding = 'rgb8'
            msg.step = img.shape[1] * 3
            msg.data = _u8(img)
            try:
                self.pub_img.publish(msg)
                self.pub_info.publish(self._info(stamp, img.shape[1]))
            except Exception:  # noqa: BLE001  shutting down
                break
            if self.depth:
                r.enable_depth_rendering()
                r.update_scene(rd, camera='head_cam_left')
                dep = r.render().astype(np.float32)
                r.disable_depth_rendering()
                dep[dep > 20.0] = np.nan
                dm = Image()
                dm.header.stamp = stamp
                dm.header.frame_id = self.frame_id
                dm.height, dm.width = dep.shape
                dm.encoding = '32FC1'
                dm.step = dep.shape[1] * 4
                dm.data = _u8(dep)
                self.pub_depth.publish(dm)
                self.pub_dinfo.publish(self._info(stamp, self.W))
            self.frames += 1
        r.close()

    @staticmethod
    def _stamp(t):
        from builtin_interfaces.msg import Time
        s = Time()
        ns = int(round(t * 1e9))     # E2E fix: no 1 s jump back at a rounding boundary
        s.sec, s.nanosec = ns // 1000000000, ns % 1000000000
        return s

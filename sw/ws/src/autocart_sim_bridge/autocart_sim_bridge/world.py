"""SimWorld: one mjModel/mjData plus every simulated sensor and the low-level actuator models. No ROS.

Two ways to drive it:
  * emulator mode: `MujocoHardware` (the autocart_hw_bridge.emulator Hardware interface) sets joint position targets
    and wheel velocity targets directly (velocity servo, no PI emulation);
  * firmware-in-the-loop: `sim_hal.HalSimEndpoint` applies PWM duties (DC motor model), STEP counts (step deltas
    move the joint) and servo pulse widths, exactly what the ESP32 pins would do.
"""
import math

import mujoco
import numpy as np

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import Hardware, Sensors, ladder_mv

from .model import build_mjcf

TRIP = {P.AX_LIFT: 0.297, P.AX_ARM: -0.003, P.AX_PAN: 3.02}    # physical switch trip points (CONTRACT 1.8)
GROUP_MASK_LIDAR = np.array([1, 1, 1, 0, 1, 1], dtype=np.uint8)  # ignore the lidar puck (group 3)
GROUP_MASK_ALL = np.array([1, 1, 1, 1, 1, 1], dtype=np.uint8)


def _mat_from_ypr_deg(q):
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


class SimWorld:
    def __init__(self, world='store_mock', dt=0.002, x0=0.0, y0=0.0, yaw0=0.0, tilt_fitted=True,
                 stereo_baseline=0.06, cam_fovy=34.7, lidar_meta=None, seed=0, init=None,
                 wheel_counts_per_rev=8384.0, cliff_noise_mm=1.0, lidar_noise=0.01, gap_max=0.074):
        self.xml = build_mjcf(world, x0, y0, yaw0, dt, tilt_fitted, stereo_baseline, cam_fovy)
        self.m = mujoco.MjModel.from_xml_string(self.xml)
        self.d = mujoco.MjData(self.m)
        self.tilt_fitted = tilt_fitted
        self.rng = np.random.default_rng(seed)
        self.cpr = wheel_counts_per_rev
        self.cliff_noise_mm, self.lidar_noise = cliff_noise_mm, lidar_noise
        self.gap_max = gap_max
        self.init = dict(init or {'lift_joint': 0.330, 'arm_joint': 0.010, 'head_pan_joint': 2.90,
                                  'head_tilt_joint': -0.35, 'gap': 0.040})
        self.init.setdefault('elbow_joint', math.pi)      # stowed
        m = self.m
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)   # noqa: E731
        self.jq = {}
        self.jv = {}
        for n in ('left_wheel_joint', 'right_wheel_joint', 'lift_joint', 'arm_joint', 'head_pan_joint',
                  'left_finger_joint', 'right_finger_joint', 'base_free', 'elbow_joint') + (('head_tilt_joint',) if tilt_fitted
                                                                             else ()):
            j = jid(n)
            self.jq[n] = m.jnt_qposadr[j]
            self.jv[n] = m.jnt_dofadr[j]
        aid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)   # noqa: E731
        self.act = {n: aid(n) for n in ('left_wheel_motor', 'right_wheel_motor', 'lift_act', 'arm_act', 'pan_act',
                                        'grip_act', 'elbow_act') + (('tilt_act',) if tilt_fitted else ())}
        sid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)   # noqa: E731
        self.site = {n: sid(n) for n in ('laser', 'imu', 'cliff_tof', 'gripper_tof', 'thermal', 'gripper_tcp')}
        self.base_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base_footprint')
        self.arm_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'arm_link')
        self.robot_bodies = set()
        for b in range(m.nbody):
            r = b
            while r != 0 and r != self.base_body:
                r = m.body_parentid[r]
            if r == self.base_body:
                self.robot_bodies.add(b)
        self.finger_geoms = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ('left_finger',
                                                                                          'right_finger')}
        self.person_bodies = {b for b in range(m.nbody) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or
                                                            '').startswith('person')}
        # lidar
        meta = lidar_meta or {}
        self.lidar_n = int(meta.get('n', 500))
        self.lidar_angle_min = float(meta.get('angle_min', -math.pi))
        self.lidar_inc = float(meta.get('angle_increment', 2 * math.pi / self.lidar_n))
        self.lidar_range_min = float(meta.get('range_min', 0.05))
        self.lidar_range_max = float(meta.get('range_max', 12.0))
        self.laser_yaw = float(meta.get('laser_yaw', 0.0))
        a = self.lidar_angle_min + self.laser_yaw + np.arange(self.lidar_n) * self.lidar_inc
        self.lidar_dirs_local = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], axis=1)
        self._ray_geomid = np.zeros(4096, dtype=np.int32)
        self._ray_dist = np.zeros(4096, dtype=np.float64)
        # zone ray tables (optical frame: x right, y down, z forward)
        self.tof_dirs = self._grid_dirs(8, math.radians(45.0), 1)
        self.thermal_dirs = self._grid_dirs(8, math.radians(60.0), 3)
        self.estop = False      # elec rev C9: = battery J1 unplugged (/sim/estop; no hardware e-stop any more)
        self.vsw_mV = 12600
        self.cache = {'cliff_mm': 67, 'tof': [0] * 64, 'thermal': (25.0, [22.0] * 64)}
        self.reset()

    # ------------------------------------------------------------------ setup
    @staticmethod
    def _grid_dirs(n, fov, sub):
        dirs = []
        for r in range(n):
            for c in range(n):
                for sr in range(sub):
                    for sc in range(sub):
                        ax = ((c + (sc + 0.5) / sub) / n - 0.5) * fov
                        ay = ((r + (sr + 0.5) / sub) / n - 0.5) * fov
                        v = np.array([math.tan(ax), math.tan(ay), 1.0])
                        dirs.append(v / np.linalg.norm(v))
        return np.array(dirs)

    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        for n in ('lift_joint', 'arm_joint', 'head_pan_joint', 'elbow_joint') + (('head_tilt_joint',) if self.tilt_fitted else ()):
            d.qpos[self.jq[n]] = self.init[n]
        d.qpos[self.jq['left_finger_joint']] = d.qpos[self.jq['right_finger_joint']] = self.init['gap'] / 2
        self.ctrl_target = {'lift': self.init['lift_joint'], 'arm': self.init['arm_joint'],
                            'pan': self.init['head_pan_joint'], 'tilt': self.init.get('head_tilt_joint', -0.35),
                            'grip': self.init['gap'], 'elbow': self.init['elbow_joint']}
        self.wheel_mode = 'vel'      # 'vel' (emulator velocity servo) | 'duty' (FIL DC motor model)
        self.wheel_cmd = [0.0, 0.0]
        self.wheel_on = False
        self.servo_on = True
        mujoco.mj_forward(m, d)
        self._apply_ctrl()

    # ------------------------------------------------------------------ joints
    def q(self, name):
        return float(self.d.qpos[self.jq[name]])

    def qd(self, name):
        return float(self.d.qvel[self.jv[name]])

    def gap(self):
        return self.q('left_finger_joint') + self.q('right_finger_joint')

    def switches(self):
        return (self.q('lift_joint') <= TRIP[P.AX_LIFT], self.q('arm_joint') <= TRIP[P.AX_ARM],
                self.q('head_pan_joint') >= TRIP[P.AX_PAN])

    def encoders(self):
        k = self.cpr / (2 * math.pi)
        return int(math.floor(self.q('left_wheel_joint') * k)), int(math.floor(self.q('right_wheel_joint') * k))

    def ypr_deg(self):
        q = self.d.xquat[self.base_body]
        return _mat_from_ypr_deg(q)

    def base_pose(self):
        a = self.jq['base_free']
        x, y, z = self.d.qpos[a:a + 3]
        yaw, pitch, roll = self.ypr_deg()
        return float(x), float(y), float(z), math.radians(yaw)

    def base_twist(self):
        v = self.jv['base_free']
        lin = self.d.qvel[v:v + 3]
        ang = self.d.qvel[v + 3:v + 6]
        _, _, _, yaw = self.base_pose()
        vx = lin[0] * math.cos(yaw) + lin[1] * math.sin(yaw)
        return float(vx), float(ang[2])

    def grip_contact(self):
        d = self.d
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if g1 in self.finger_geoms or g2 in self.finger_geoms:
                other = g2 if g1 in self.finger_geoms else g1
                if self.m.geom_bodyid[other] not in self.robot_bodies:
                    return True
        return False

    # ------------------------------------------------------------------ actuation
    def _apply_ctrl(self):
        d, a, t = self.d, self.act, self.ctrl_target
        d.ctrl[a['lift_act']] = t['lift']
        d.ctrl[a['arm_act']] = t['arm']
        d.ctrl[a['pan_act']] = t['pan']
        if self.tilt_fitted:
            d.ctrl[a['tilt_act']] = t['tilt']
        # elbow servo: holds its last pulse (firmware keeps it through DISARMED); limp only when never driven
        d.ctrl[a['elbow_act']] = t['elbow']
        d.ctrl[a['grip_act']] = (t['grip'] / 2) if self.servo_on else self.q('left_finger_joint')

    def _wheel_torques(self):
        powered = self.wheel_on and not self.estop
        out = []
        for i, n in enumerate(('left_wheel_joint', 'right_wheel_joint')):
            w = self.qd(n)
            if not powered:
                out.append(0.0)
            elif self.wheel_mode == 'vel':
                out.append(max(-4.0, min(4.0, 2.0 * (self.wheel_cmd[i] - w))))
            else:   # FIL: DRV8871 + FIT0185 131:1 lumped DC model, duty in -1..1 at VSW
                duty = max(-1.0, min(1.0, self.wheel_cmd[i])) * (self.vsw_mV / 12000.0)
                stall, w_nl = 3.0, 8.7
                out.append(max(-stall, min(stall, stall * (duty - w / w_nl))))
        return out

    def step(self):
        d, a = self.d, self.act
        tl, tr = self._wheel_torques()
        d.ctrl[a['left_wheel_motor']] = tl
        d.ctrl[a['right_wheel_motor']] = tr
        self._apply_ctrl()
        mujoco.mj_step(self.m, d)

    # ------------------------------------------------------------------ rays
    def _rays(self, site, dirs_local, group=GROUP_MASK_LIDAR, cutoff=50.0, bodyexclude=-1):
        d = self.d
        pnt = d.site_xpos[self.site[site]].copy()
        R = d.site_xmat[self.site[site]].reshape(3, 3)
        vec = (dirs_local @ R.T).reshape(-1)
        n = dirs_local.shape[0]
        gid = self._ray_geomid[:n]
        dist = self._ray_dist[:n]
        mujoco.mj_multiRay(self.m, d, pnt, vec, group, 1, bodyexclude, gid, dist, n, cutoff)
        return dist.copy(), gid.copy()

    def lidar_scan(self):
        dist, _ = self._rays('laser', self.lidar_dirs_local, cutoff=self.lidar_range_max + 1)
        r = dist + self.rng.normal(0.0, self.lidar_noise, dist.shape)
        r[(dist < 0) | (r > self.lidar_range_max)] = np.inf
        return r

    def update_cliff(self):
        # E2E fix 2026-11-22: mj_multiRay culls geoms by their distance from the ray origin against `cutoff`, and the
        # floor PLANE's centre is the world origin -> with cutoff 2.0 the floor vanished > 2 m from the origin, the
        # cliff sample became invalid and the ESP32 emulator latched CLIFF_STALE (no forward drive). Same for the ToF.
        dist, _ = self._rays('cliff_tof', np.array([[0.0, 0.0, 1.0]]), group=GROUP_MASK_LIDAR, cutoff=1000.0)
        if dist[0] < 0 or dist[0] > 1.3:
            self.cache['cliff_mm'] = None
        else:
            self.cache['cliff_mm'] = int(round(dist[0] * 1000 + self.rng.normal(0.0, self.cliff_noise_mm)))
        return self.cache['cliff_mm']

    def update_tof(self):
        # E2E fix 2026-11-22: the gripper_tof site sits INSIDE the arm_moving_stage box, so every ray hit the arm's
        # own stage within a few mm (56/64 zones = "fingers" at preflight, never a target). The sensor looks out of
        # the gripper; exclude the arm_link body it is mounted on (the finger bodies stay visible, as on the robot).
        dist, _ = self._rays('gripper_tof', self.tof_dirs, cutoff=1000.0, bodyexclude=self.arm_body)
        mm = []
        for v in dist:
            mm.append(0 if v < 0.02 or v > 4.0 else int(round(v * 1000)))
        self.cache['tof'] = mm
        return mm

    def update_thermal(self, ambient=22.0, body=34.0):
        dist, gid = self._rays('thermal', self.thermal_dirs, group=GROUP_MASK_ALL, cutoff=1000.0)
        hits = np.array([gid[i] >= 0 and self.m.geom_bodyid[gid[i]] in self.person_bodies
                         for i in range(len(gid))])
        frac = hits.reshape(64, 9).mean(axis=1)
        pix = ambient + frac * (body - ambient) + self.rng.normal(0.0, 0.25, 64)
        self.cache['thermal'] = (25.0, [float(p) for p in pix])
        return self.cache['thermal']

    def set_person(self, x, y):
        bid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, 'person')
        if bid < 0:
            return False                      # world without a person (e.g. empty)
        self.d.mocap_pos[self.m.body_mocapid[bid]][:2] = (x, y)
        return True


class MujocoHardware(Hardware):
    """emulator.Hardware on top of SimWorld (emulator mode)."""

    def __init__(self, world, pan_servo=False):
        self.w = world
        self.pan_servo = pan_servo
        self.offset = {P.AX_LIFT: 0.0, P.AX_ARM: 0.0, P.AX_PAN: 0.0}
        self.names = {P.AX_LIFT: 'lift_joint', P.AX_ARM: 'arm_joint', P.AX_PAN: 'head_pan_joint'}
        for ax in self.offset:
            self.rebase(ax)

    def now_us(self):
        return int(round(self.w.d.time * 1e6)) + 1

    def rebase(self, axis):
        if axis in self.names:
            # the counter restarts at 0 wherever the commanded (= physical, for a stepper) position is
            key = {P.AX_LIFT: 'lift', P.AX_ARM: 'arm', P.AX_PAN: 'pan'}[axis]
            self.offset[axis] = self.w.ctrl_target[key]

    def read(self):
        w = self.w
        el, er = w.encoders()
        return Sensors(el, er, 0 if w.estop else w.vsw_mV, w.switches(), w.ypr_deg(), w.cache['cliff_mm'],
                       w.gap(), w.grip_contact(), w.q('head_pan_joint'),
                       elbow_stowed=w.q('elbow_joint') >= 3.054)   # ELBOW_STOWED roller lever closes from ~175 deg

    def apply(self, powered, wheel_l, wheel_r, raw, servo):
        w = self.w
        w.wheel_mode = 'vel'
        w.wheel_on = powered
        w.wheel_cmd = [wheel_l, wheel_r]
        t = w.ctrl_target
        for ax, v in raw.items():
            key = {P.AX_LIFT: 'lift', P.AX_ARM: 'arm', P.AX_PAN: 'pan'}[ax]
            t[key] = v + self.offset[ax]
        w.servo_on = powered
        if powered:
            if P.AX_ELBOW in servo:
                t['elbow'] = servo[P.AX_ELBOW]
            if P.AX_GRIP in servo:
                t['grip'] = min(w.gap_max, max(0.0, servo[P.AX_GRIP]))
            if P.AX_PAN in servo:
                t['pan'] = servo[P.AX_PAN]

    def tof(self):
        return self.w.cache['tof']

    def thermal(self):
        return self.w.cache['thermal']


def ladder_for(world):
    s = world.switches()
    return ladder_mv(s[0], s[1])

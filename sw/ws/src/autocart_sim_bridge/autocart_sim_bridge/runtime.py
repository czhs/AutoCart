"""The single autocart_sim process (CONTRACT 3): one mjModel/mjData, one stepping thread, one /clock.

Nodes (hardware names): `sim` (/clock, /sim/*), `lidar` (/scan), `head_camera` (/head_camera/*).
Robot state does NOT come from here: the ESP32 side is either the Python emulator (mode:=emulator) or the
firmware's native build over the sim HAL (mode:=fil), and in both cases the unmodified autocart bridge reads the
pty /tmp/autocart_esp32_sim exactly like /dev/autocart_esp32.
"""
import math
import os
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import SetBool, Trigger
from builtin_interfaces.msg import Time

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import Esp32Emulator
from autocart_hw_bridge.pty_link import PtyLink

from .world import MujocoHardware, SimWorld


def stamp_of(t):
    s = Time()
    ns = int(round(t * 1e9))     # E2E fix: t=19.9999999996 used to give 19.000 (/clock jumped back 1 s)
    s.sec, s.nanosec = ns // 1000000000, ns % 1000000000
    return s


class AutocartSim:
    def __init__(self, gl_info=''):
        self.sim = Node('sim')
        self.lidar = Node('lidar')
        self.cam_node = Node('head_camera')
        dp = self.sim.declare_parameter
        share = get_package_share_directory('autocart_sim_bridge')
        self.mode = dp('mode', 'emulator').value                      # emulator | fil
        world = dp('world', 'store_mock').value
        self.port = dp('port', '/tmp/autocart_esp32_sim').value
        default_dt = 0.001 if self.mode == 'fil' else 0.002
        dt = float(dp('physics_dt', default_dt).value)
        self.rtf = float(dp('realtime_factor', 1.0).value)
        x0, y0, yaw0 = (float(dp(n, 0.0).value) for n in ('x0', 'y0', 'yaw0'))
        # defaults = spec baseline (head override 2026-11-21): pan servo, no tilt; AMG8833 removed (no thermal)
        self.tilt_fitted = bool(dp('tilt_fitted', False).value)
        self.pan_servo = bool(dp('pan_servo', True).value)
        # elec rev C10 (emulator mode): HELLO bit5, the head_driver (fake:=true, sim.launch.py) owns head_pan_joint; the
        # MuJoCo pan follows its /joint_states so the head camera view matches the TF
        self.c10 = bool(dp('c10', True).value) and self.mode == 'emulator'
        self.thermal_fitted = False
        arm_max = float(dp('arm_max', 0.339).value)
        meta_file = dp('lidar_meta_file', os.path.join(share, 'config', 'c1_scan_meta.yaml')).value
        with open(meta_file) as f:
            meta = yaml.safe_load(f)
        meta = meta.get('lidar', meta)
        self.meta = meta
        self.world = SimWorld(world=world, dt=dt, x0=x0, y0=y0, yaw0=yaw0, tilt_fitted=self.tilt_fitted,
                              stereo_baseline=float(dp('stereo_baseline', 0.06).value),
                              cam_fovy=float(dp('camera_fovy', 34.7).value), lidar_meta=meta,
                              seed=int(dp('seed', 0).value))
        self.world.set_person(float(dp('person_x', 1.5).value), float(dp('person_y', 1.5).value))
        self.lock = threading.RLock()
        self.link = PtyLink(self.port)
        self.log = self.sim.get_logger()
        self.emu = self.hal = None
        if self.mode == 'emulator':
            self.hw = MujocoHardware(self.world, pan_servo=self.pan_servo)
            self.emu = Esp32Emulator(self.hw, self.link.write, arm_max=arm_max, elbow_fitted=True,
                                     pan_servo=self.pan_servo, pan_limit=2.0420 if self.pan_servo else 2.967, thermal_fitted=self.thermal_fitted,
                                     log=lambda s: self.log.info('[emulator] ' + s), c10=self.c10)
        elif self.mode == 'fil':
            from .sim_hal import HalSimEndpoint
            cmd = dp('firmware_cmd', 'python3 -m autocart_sim_bridge.fil_standin').value
            extra = ' --arm-max %.4f' % arm_max + \
                (' --pan-servo' if self.pan_servo else '')
            if bool(dp('firmware_feature_args', True).value):
                cmd += extra
            self.hal = HalSimEndpoint(self.world, self.link.write, cmd,
                                      dp('rtc_file', '/tmp/autocart_fil_rtc_%d.json' % os.getpid()).value,
                                      log=lambda s: self.log.info(s), pan_servo=self.pan_servo)
        else:
            raise ValueError('mode must be emulator or fil')

        self.pub_clock = self.sim.create_publisher(Clock, '/clock', 10)
        self.pub_gt = self.sim.create_publisher(Odometry, '/sim/ground_truth', 10)
        self.pub_scan = self.lidar.create_publisher(LaserScan, '/scan', 10)
        self.sim.create_service(SetBool, '/sim/estop', self._srv_estop)
        self.sim.create_service(Trigger, '/sim/reset', self._srv_reset)
        if self.c10:
            self.sim.create_subscription(JointState, '/joint_states', self._on_js, 10)

        self.camera = None
        if bool(dp('camera', True).value):
            from .camera import CameraSim
            self.camera = CameraSim(self.cam_node, self.world, self.lock,
                                    width=int(dp('camera_width', 640).value),
                                    height=int(dp('camera_height', 480).value),
                                    fps=float(dp('camera_fps', 15.0).value), stereo=bool(dp('stereo', True).value),
                                    depth=bool(dp('depth', False).value), log=lambda s: self.log.error(s))
        self._running = True
        self.stats = {'steps': 0, 'overruns': 0}
        self._rtf_mark = (time.monotonic(), 0.0)
        self.sim.create_timer(10.0, self._report_rtf)
        self.th = threading.Thread(target=self._physics, name='physics', daemon=True)
        self.log.info('autocart_sim: world=%s mode=%s dt=%.4f pty %s -> %s, GL: %s'
                      % (world, self.mode, dt, self.port, self.link.slave_name, gl_info))

    def nodes(self):
        return [self.sim, self.lidar, self.cam_node]

    def start(self):
        self.th.start()
        if self.camera is not None:
            self.camera.start()

    def _on_js(self, m):
        if 'head_pan_joint' in m.name:
            with self.lock:
                self.world.ctrl_target['pan'] = float(m.position[list(m.name).index('head_pan_joint')])

    # ------------------------------------------------------------------ services
    def _srv_estop(self, req, res):
        self.world.estop = bool(req.data)
        res.success = True
        # elec rev C9: no hardware e-stop; /sim/estop (name kept) now simulates the battery plug J1 pulled
        res.message = 'battery J1 %s' % ('unplugged (every actuator unpowered)' if req.data else 'plugged back')
        self.log.warning('/sim/estop: ' + res.message)
        return res

    def _srv_reset(self, req, res):
        with self.lock:
            self.world.reset()
            self.world.estop = False
            if self.emu is not None:
                self.emu.rtc_lift = None
                self.emu.power_on(P.RESET_POWERON)
            else:
                self.hal.spawn(P.RESET_POWERON)
        res.success, res.message = True, 'world reset, ESP32 power-cycled'
        self.log.warning('/sim/reset')
        return res

    def _report_rtf(self):
        now, t = time.monotonic(), self.world.d.time
        w0, t0 = self._rtf_mark
        self._rtf_mark = (now, t)
        rtf = (t - t0) / max(1e-6, now - w0)
        msg = 'real-time factor %.2f, overruns %d' % (rtf, self.stats['overruns'])
        if rtf < 0.9 * self.rtf:
            self.log.warning(msg + ' (CPU contention? lower camera_fps or set camera:=false)')
        else:
            self.log.info(msg)

    # ------------------------------------------------------------------ physics thread
    def _scan_msg(self, ranges, t):
        m = self.meta
        n = self.world.lidar_n
        msg = LaserScan()
        msg.header.stamp = stamp_of(t)
        msg.header.frame_id = 'laser'
        msg.angle_min = self.world.lidar_angle_min
        msg.angle_increment = self.world.lidar_inc
        msg.angle_max = msg.angle_min + (n - 1) * msg.angle_increment
        msg.scan_time = float(m.get('scan_time', 0.1))
        msg.time_increment = msg.scan_time / n
        msg.range_min = self.world.lidar_range_min
        msg.range_max = self.world.lidar_range_max
        msg.ranges = [float(r) for r in ranges]
        msg.intensities = [47.0 if math.isfinite(r) else 0.0 for r in msg.ranges]
        return msg

    def _gt_msg(self, t):
        x, y, z, yaw = self.world.base_pose()
        vx, wz = self.world.base_twist()
        o = Odometry()
        o.header.stamp = stamp_of(t)
        o.header.frame_id = 'sim_world'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
        o.pose.pose.orientation.z = math.sin(yaw / 2)
        o.pose.pose.orientation.w = math.cos(yaw / 2)
        o.twist.twist.linear.x = vx
        o.twist.twist.angular.z = wz
        return o

    def _physics(self):
        w = self.world
        dt = w.m.opt.timestep
        nxt = {'cliff': 0.0, 'tof': 0.0, 'thermal': 0.0, 'lidar': 0.0, 'clock': 0.0, 'gt': 0.0}
        rx = b''
        wall0, sim0 = time.monotonic(), w.d.time
        while self._running:
            target = sim0 + (time.monotonic() - wall0) * self.rtf
            if w.d.time >= target:
                time.sleep(min(0.0005, max(0.0, (w.d.time - target) / self.rtf)))
                continue
            if target - w.d.time > 0.25:               # fell behind (CPU contention): drop the debt, count it
                self.stats['overruns'] += 1
                wall0, sim0 = time.monotonic(), w.d.time
            pub = []
            with self.lock:
                data = self.link.read()
                t = w.d.time
                if t >= nxt['cliff']:
                    nxt['cliff'] = t + 0.01
                    w.update_cliff()
                if t >= nxt['tof']:
                    nxt['tof'] = t + 1.0 / 15.0
                    w.update_tof()
                    if self.hal is not None:
                        self.hal.send_tof()
                if self.thermal_fitted and t >= nxt['thermal']:
                    nxt['thermal'] = t + 0.1
                    w.update_thermal()
                    if self.hal is not None:
                        self.hal.send_thermal()
                if self.emu is not None:
                    if data:
                        self.emu.feed(data)
                    self.emu.tick()
                else:
                    if data:
                        frames, rx = P.split_frames(rx + data)
                        self.hal.from_bridge(frames)
                    self.hal.check_alive()
                    self.hal.poll()
                    self.hal.apply()
                w.step()
                if self.hal is not None:
                    self.hal.send_sensors()
                self.stats['steps'] += 1
                t = w.d.time
                if t >= nxt['lidar']:
                    nxt['lidar'] = t + float(self.meta.get('scan_time', 0.1))
                    pub.append((self.pub_scan, self._scan_msg(w.lidar_scan(), t)))
                if t >= nxt['gt']:
                    nxt['gt'] = t + 0.02
                    pub.append((self.pub_gt, self._gt_msg(t)))
                if t >= nxt['clock']:
                    nxt['clock'] = t + 0.002 - 1e-9
                    c = Clock()
                    c.clock = stamp_of(t)
                    pub.append((self.pub_clock, c))
            try:
                for p, msg in pub:
                    p.publish(msg)
            except Exception:  # noqa: BLE001  context shut down under us (Ctrl-C / launch SIGINT)
                if not rclpy.ok():
                    return
                raise

    def shutdown(self):
        self._running = False
        self.th.join(timeout=2.0)
        if self.camera is not None:
            self.camera.stop()
        if self.hal is not None:
            self.hal.kill()
        self.link.close()

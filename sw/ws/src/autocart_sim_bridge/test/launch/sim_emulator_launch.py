"""Launch test: autocart_sim (MuJoCo, ESP32 emulator, GPU camera) + the unmodified hardware bridge, headless.

Team baseline joint set (spec 2026-11-21 head override): servo pan on the ESP32 (pre-C10 path, c10:=false), no tilt axis. Checks the same ROS
interface as the hardware bridge plus sensor fidelity against the sim ground truth.
"""
import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import numpy as np
import pytest
import rclpy

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus
from autocart_hw_bridge.constants_gen import C as _C

PORT = '/tmp/autocart_esp32_simtest_%d' % os.getpid()
SIM_SECTORS = [(141.7, 162.7), (-174.5, -128.7)]     # mast keep-out, basket (laser frame, deg)


@pytest.mark.launch_test
def generate_test_description():
    sim = get_package_share_directory('autocart_sim_bridge')
    hw = get_package_share_directory('autocart_hw_bridge')
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'sim_world.launch.py')),
                                 launch_arguments={'port': PORT, 'depth': 'true', 'camera': 'true',
                                                   'c10': 'false'}.items()),
        TimerAction(period=1.5, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(hw, 'launch', 'bridge.launch.py')),
            launch_arguments={'port': PORT, 'use_sim_time': 'true'}.items())]),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(o):
    q = o.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def in_sector(a, s, e):
    return (a - s) % 360.0 <= (e - s) % 360.0


class TestSimBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        from autocart_hw_bridge.testing import Client
        cls.c = Client('sim_bridge_test')

    @classmethod
    def tearDownClass(cls):
        cls.c.close()
        rclpy.shutdown()

    def test_full_sequence(self):
        c = self.c
        R = MoveJoints.Result
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok, 40.0), c.status()
        assert c.wait_for(lambda: c.count['/scan'] > 5 and c.count['/scan_filtered'] > 5 and
                          c.count['/head_camera/image_raw'] > 3 and c.count['/gripper/tof/depth'] > 5, 20.0), \
            c.count

        # ---- lidar: beam count/frame and the real blocked sectors
        scan = c.last['/scan']
        assert scan.header.frame_id == 'laser' and len(scan.ranges) == 500
        r = np.array(scan.ranges)
        ang = np.degrees(scan.angle_min + np.arange(len(r)) * scan.angle_increment)
        inner = np.array([any(in_sector(a, s + 2, e - 2) for s, e in SIM_SECTORS) for a in ang])
        outer = np.array([any(in_sector(a, s - 2, e + 2) for s, e in SIM_SECTORS) for a in ang])
        assert (r[inner] < 0.6).mean() > 0.9, ang[inner & (r >= 0.6)]
        assert (r[~outer] >= 0.6).mean() > 0.97
        filt = np.array(c.last['/scan_filtered'].ranges)
        assert np.isnan(filt[inner]).all()
        assert (np.isfinite(filt) | np.isinf(filt))[~outer].mean() > 0.97

        # ---- ESP32-side sensors through the bridge
        js = c.last['/joint_states']
        assert 'head_tilt_joint' not in js.name and 'head_pan_joint' in js.name and 'elbow_joint' in js.name
        st = c.status()
        assert st.imu_ok and st.firmware.startswith('1.3')

        # ---- camera (GPU render): side-by-side stereo raw frame + depth
        im = c.last['/head_camera/image_raw']
        assert im.height == 480 and im.width in (640, 1280) and im.encoding == 'rgb8', (im.width, im.height)  # C270 mono baseline (stereo optional)
        px = np.frombuffer(bytes(im.data), dtype=np.uint8)
        assert px.std() > 5.0
        assert c.wait_for(lambda: c.count.get('/head_camera/depth/image_raw', 0) > 2, 10.0)
        dm = c.last['/head_camera/depth/image_raw']
        dep = np.frombuffer(bytes(dm.data), dtype=np.float32)
        assert dm.encoding == '32FC1' and np.isfinite(dep).mean() > 0.5 and 0.2 < np.nanmedian(dep) < 15.0

        # ---- arm, home, joints
        c.bring_up(home_timeout=60.0)
        res = c.move_joints(['lift_joint', 'arm_joint', 'gripper_joint'], [0.60, 0.10, 0.06], timeout=60.0)
        assert res.error_code == R.SUCCESS, res.message
        pos = dict(zip(c.last['/joint_states'].name, c.last['/joint_states'].position))
        assert abs(pos['lift_joint'] - 0.60) < 0.002 and abs(pos['arm_joint'] - 0.10) < 0.002
        assert abs(pos['gripper_joint'] - 0.06) < 0.004, pos['gripper_joint']

        # ---- head pan servo: towards the person (1.5, 1.5), then away (AMG8833 removed: no thermal path)
        assert 'thermal' not in ' '.join(n for n, _ in c.get_topic_names_and_types())
        pan_to_person = wrap(math.atan2(1.5 - 0.165, 1.5 + 0.110) + math.pi / 2)
        pan_to_person = min(pan_to_person, 2.0)      # 2.263 rad is past the +-117 deg soft limit (constants pan.limit 2.042)
        assert c.move_joints(['head_pan_joint'], [pan_to_person], timeout=15.0).error_code == R.SUCCESS
        assert c.move_joints(['head_pan_joint'], [-1.2], timeout=15.0).error_code == R.SUCCESS
        assert c.move_joints(['head_tilt_joint'], [-0.5], timeout=5.0).error_code == R.INVALID_JOINT
        # ---- elbow (PROTO 1.2) in MuJoCo: out and back with the arm retracted above the swing height
        assert c.move_joints(['arm_joint'], [0.0], timeout=30.0).error_code == R.SUCCESS
        assert c.move_joints(['elbow_joint'], [0.0], timeout=10.0).error_code == R.SUCCESS
        time.sleep(0.5)
        assert abs(dict(zip(c.last['/joint_states'].name, c.last['/joint_states'].position))['elbow_joint']) < 0.01
        assert c.move_joints(['elbow_joint'], [3.14159], timeout=10.0).error_code == R.SUCCESS
        c.move_joints(['lift_joint', 'arm_joint'], [0.40, 0.0], timeout=60.0)

        # ---- drive: odometry (bridge) vs ground truth (sim)
        o0, g0 = c.last['/odom'], c.last['/sim/ground_truth']
        c.drive(0.2, 0.0, 2.0)
        time.sleep(1.0)
        o1, g1 = c.last['/odom'], c.last['/sim/ground_truth']
        do = math.hypot(o1.pose.pose.position.x - o0.pose.pose.position.x,
                        o1.pose.pose.position.y - o0.pose.pose.position.y)
        dg = math.hypot(g1.pose.pose.position.x - g0.pose.pose.position.x,
                        g1.pose.pose.position.y - g0.pose.pose.position.y)
        assert dg > 0.15 and abs(do - dg) / dg < 0.05, (do, dg)   # dg depends on the real-time factor
        c.drive(0.0, 0.8, 2.5)
        time.sleep(1.0)
        o2, g2 = c.last['/odom'], c.last['/sim/ground_truth']
        d_odom = wrap(yaw_of(o2) - yaw_of(o1))
        d_gt = wrap(yaw_of(g2) - yaw_of(g1))
        assert abs(d_gt) > 1.0 and abs(wrap(d_odom - d_gt)) < math.radians(3.0), (d_odom, d_gt)

        # battery J1 unplugged: drivers silent -> F_DRIVER, lift + arm un-homed (elec rev C9)
        assert c.set_bool('/sim/estop', True).success   # elec rev C9: = battery unplugged (no hardware e-stop)
        assert c.wait_for(lambda: 'DRIVER' in c.status().active_faults, 2.0)
        assert c.status().mode != RobotStatus.MODE_ESTOP
        assert c.set_bool('/sim/estop', False).success
        time.sleep(0.2)
        c.trigger('/autocart/clear_fault')
        assert c.wait_for(lambda: c.status().mode == RobotStatus.MODE_DISARMED, 2.0)
        st = c.status()
        assert 'lift_joint' not in st.homed_joints and 'arm_joint' not in st.homed_joints, st.homed_joints

        # ---- /sim/reset: world + ESP32 power cycle; bridge keeps the link
        assert c.trigger('/sim/reset').success
        time.sleep(1.0)
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok and
                          'lift_joint' not in c.status().homed_joints, 10.0), c.status()
        assert c.status().rx_crc_errors_host < 5


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        for info in proc_info:
            assert info.returncode in (0, -2, -15, 1, 2), (info.process_name, info.returncode)

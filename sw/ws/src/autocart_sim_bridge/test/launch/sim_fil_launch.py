"""Launch test: firmware-in-the-loop. autocart_sim (mode:=fil) spawns the firmware stand-in on the sim HAL
(stdin/stdout, PWM duty / STEP counts / servo pulses / raw sensors), the bridge talks to it through the sim pty.
Contract v1.1 joint set (NEMA 17 pan with home switch, tilt servo), no camera. When the firmware's native build
exists, run the same test with firmware_cmd pointing at it.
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
import pytest
import rclpy

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus
from autocart_hw_bridge.constants_gen import C as _C

PORT = '/tmp/autocart_esp32_filtest_%d' % os.getpid()
FW = os.environ.get('AUTOCART_FIL_FIRMWARE', '')    # empty = python stand-in


@pytest.mark.launch_test
def generate_test_description():
    sim = get_package_share_directory('autocart_sim_bridge')
    hw = get_package_share_directory('autocart_hw_bridge')
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'sim_world.launch.py')),
                                 launch_arguments={'port': PORT, 'mode': 'fil', 'firmware_cmd': FW,
                                                   'camera': 'false', 'tilt': 'false', 'pan_servo': 'false',
                                                   'world': 'empty'}.items()),
        TimerAction(period=1.5, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(hw, 'launch', 'bridge.launch.py')),
            launch_arguments={'port': PORT, 'use_sim_time': 'true'}.items())]),
        launch_testing.actions.ReadyToTest(),
    ])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(o):
    q = o.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestFil(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        from autocart_hw_bridge.testing import Client
        cls.c = Client('sim_fil_test')

    @classmethod
    def tearDownClass(cls):
        cls.c.close()
        rclpy.shutdown()

    def test_fil_sequence(self):
        c = self.c
        R = MoveJoints.Result
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok, 40.0), c.status()
        js = c.last['/joint_states']
        assert 'elbow_joint' in js.name and 'head_tilt_joint' not in js.name
        # homing only succeeds if STEP deltas really move the joints onto the simulated switches
        c.bring_up(home_timeout=60.0)
        st = c.status()
        assert {'lift_joint', 'arm_joint', 'head_pan_joint'} <= set(st.homed_joints)
        res = c.move_joints(['lift_joint', 'head_pan_joint', 'gripper_joint'], [0.46, 0.5, 0.05], timeout=60.0)
        assert res.error_code == R.SUCCESS, res.message
        assert c.move_joints(['elbow_joint'], [0.0], timeout=10.0).error_code == R.SUCCESS
        assert c.move_joints(['arm_joint'], [0.12], timeout=30.0).error_code == R.SUCCESS
        assert c.move_joints(['arm_joint'], [0.0], timeout=30.0).error_code == R.SUCCESS
        assert c.move_joints(['elbow_joint'], [3.14159], timeout=10.0).error_code == R.SUCCESS
        # wheel PI -> PWM duty -> DC motor model: odometry agrees with ground truth
        o0, g0 = c.last['/odom'], c.last['/sim/ground_truth']
        c.drive(0.25, 0.0, 2.0)
        time.sleep(1.0)
        o1, g1 = c.last['/odom'], c.last['/sim/ground_truth']
        do = math.hypot(o1.pose.pose.position.x - o0.pose.pose.position.x,
                        o1.pose.pose.position.y - o0.pose.pose.position.y)
        dg = math.hypot(g1.pose.pose.position.x - g0.pose.pose.position.x,
                        g1.pose.pose.position.y - g0.pose.pose.position.y)
        assert dg > 0.2 and abs(do - dg) / dg < 0.05, (do, dg)
        v_peak = max(abs(o1.twist.twist.linear.x), 0.0)
        assert v_peak < 0.05     # stopped again after the twist went stale
        c.drive(0.0, 1.0, 2.0)
        time.sleep(1.0)
        o2, g2 = c.last['/odom'], c.last['/sim/ground_truth']
        assert abs(wrap((yaw_of(o2) - yaw_of(o1)) - (yaw_of(g2) - yaw_of(g1)))) < math.radians(3.0)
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
        # power cycle via /sim/reset respawns the firmware with POWERON; the bridge re-sends CONFIG
        assert c.trigger('/sim/reset').success
        time.sleep(1.0)
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok and
                          'lift_joint' not in c.status().homed_joints, 10.0), c.status()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        for info in proc_info:
            assert info.returncode in (0, -2, -15, 1, 2), (info.process_name, info.returncode)

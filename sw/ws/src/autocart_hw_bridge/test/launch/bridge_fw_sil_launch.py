"""Launch test: the UNMODIFIED bridge against the REAL firmware (fw/ native SIL build: the same C++ robot logic as the
ESP32 image, built-in SimHal plant, PROTO 1.1 on a pty). This is the test that catches a contract misreading shared
by bridge.py and emulator.py. Binary: $AUTOCART_FW_SIL, else fw/.pio/build/sil/program (or native/program) found above this package
(test_launch_tests.py skips this file when neither exists).

Config values marked MEASURE in bridge.yaml are set to the SIL plant's calibration (as a real robot's would be).
PROTO 1.3: this test runs the ELBOW module (plant --module elbow, CONFIG 26 = 1), the gripper/elbow behaviour it was
written for; bridge_fw_sil_so100_launch.py runs the SO-100 module (the default).
"""
import math
import os
import signal
import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy

from geometry_msgs.msg import Twist

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus

LINK = '/tmp/autocart_esp32_fwsil_%d' % os.getpid()
FW = os.environ.get('AUTOCART_FW_SIL', '')
SIL_CAL = {'config.end_effector': 1.0, 'config.cliff_floor_mm': 30.0, 'config.grip_us_open': 2200.0, 'config.grip_us_closed': 900.0,
           'config.grip_fb_open_mV': 1300.0, 'config.grip_fb_closed_mV': 500.0}


@pytest.mark.launch_test
def generate_test_description():
    fw = launch.actions.ExecuteProcess(cmd=[FW, '--port', LINK, '--speed', '1.0', '--module', 'elbow'], output='screen',
                                       name='fw_sil')
    bridge = launch_ros.actions.Node(package='autocart_hw_bridge', executable='bridge', name='bridge',
                                     output='screen', parameters=[dict(SIL_CAL, port=LINK)])
    return launch.LaunchDescription([fw, launch.actions.TimerAction(period=1.0, actions=[bridge]),
                                     launch_testing.actions.ReadyToTest()]), {'fw': fw, 'bridge': bridge}


def joints(c):
    js = c.last['/joint_states']
    return dict(zip(js.name, js.position))


class TestBridgeFirmwareSil(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        from autocart_hw_bridge.testing import Client
        cls.c = Client('fw_sil_test')

    @classmethod
    def tearDownClass(cls):
        cls.c.close()
        rclpy.shutdown()

    def test_bridge_vs_firmware(self, proc_info, fw, bridge):
        c = self.c
        R = MoveJoints.Result
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok, 30.0), c.status()
        st = c.status()
        assert st.mode == RobotStatus.MODE_DISARMED, st.mode
        assert st.firmware.startswith('1.3 '), st.firmware
        assert c.wait_for(lambda: c.count['/joint_states'] > 20 and c.count['/odom'] > 20, 5.0)
        names = set(c.last['/joint_states'].name)
        assert 'head_tilt_joint' not in names and {'lift_joint', 'arm_joint', 'head_pan_joint',
                                                     'gripper_joint'} <= names, names
        time.sleep(1.0)
        st = c.status()
        assert st.rx_crc_errors_esp == 0 and st.rx_crc_errors_host == 0, st
        assert st.link_rtt_ms < 30.0, st.link_rtt_ms

        # ARM + HOME through the bridge services, exactly as on the robot
        c.bring_up(home_timeout=150.0)
        assert c.move_joints(['lift_joint', 'arm_joint', 'head_pan_joint'], [0.40, 0.10, 0.5],
                             timeout=60).error_code == R.SUCCESS
        p = joints(c)
        assert abs(p['lift_joint'] - 0.40) < 0.002 and abs(p['arm_joint'] - 0.10) < 0.002, p
        assert abs(p['head_pan_joint'] - 0.5) < 0.02, p
        res = c.move_joints(['gripper_joint'], [0.03], timeout=20)
        assert res.error_code in (R.SUCCESS, R.GRIP_CONTACT), res.message

        # NaN twist: the bridge must not drive
        x0 = c.last['/odom'].pose.pose.position.x
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            m = Twist()
            m.linear.x = float('nan')
            c.pub_cmd.publish(m)
            time.sleep(0.05)
        assert abs(c.last['/odom'].pose.pose.position.x - x0) < 0.002
        time.sleep(0.6)

        # drive forward: firmware wheel PI + encoders -> bridge odometry
        x0 = c.last['/odom'].pose.pose.position.x
        c.drive(0.08, 0.0, 2.0)
        time.sleep(0.8)
        dx = c.last['/odom'].pose.pose.position.x - x0
        assert 0.06 < dx < 0.30, dx
        assert 'HEARTBEAT' not in c.status().active_faults

        # DISARM -> goals refused
        assert c.set_bool('/autocart/arm', False).success
        assert c.wait_for(lambda: c.status().mode == RobotStatus.MODE_DISARMED, 2.0)
        assert c.move_joints(['lift_joint'], [0.5], timeout=5).error_code == R.NOT_ARMED

        # firmware dies -> LINK_LOST
        os.kill(proc_info[fw].pid, signal.SIGKILL)
        assert c.wait_for(lambda: c.status().mode == RobotStatus.MODE_LINK_LOST, 1.0)
        assert math.isfinite(c.last['/odom'].pose.pose.position.x)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_bridge_exit(self, proc_info, bridge):
        launch_testing.asserts.assertExitCodes(proc_info, process=bridge, allowable_exit_codes=[0, -2, -15, 1])

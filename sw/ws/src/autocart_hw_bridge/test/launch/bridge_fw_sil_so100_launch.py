"""Launch test: the bridge against the REAL firmware SIL in the SO-100 module (PROTO 1.3 default, END_EFFECTOR so100):
CONFIG 26 = 0 from bridge.yaml, HELLO features 0x04 (no elbow / gripper), ARM + HOME with the arm seated on its rest
(plant default), lift + stage moves inside FW2 (lift only at r <= 0.150), and the FW2 hold: with the stage at 0.30 a
lift goal does not move the lift. Binary as in bridge_fw_sil_launch.py.
"""
import os
import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus

LINK = '/tmp/autocart_esp32_fwsil_so100_%d' % os.getpid()
FW = os.environ.get('AUTOCART_FW_SIL', '')
SIL_CAL = {'config.end_effector': 0.0, 'config.cliff_floor_mm': 30.0}


@pytest.mark.launch_test
def generate_test_description():
    fw = launch.actions.ExecuteProcess(cmd=[FW, '--port', LINK, '--speed', '1.0', '--module', 'so100'],
                                       output='screen', name='fw_sil')
    bridge = launch_ros.actions.Node(package='autocart_hw_bridge', executable='bridge', name='bridge',
                                     output='screen', parameters=[dict(SIL_CAL, port=LINK,
                                                                 so100_seated_interlock=False)])   # rev C8: no so100 driver here
    return launch.LaunchDescription([fw, launch.actions.TimerAction(period=1.0, actions=[bridge]),
                                     launch_testing.actions.ReadyToTest()]), {'fw': fw, 'bridge': bridge}


def joints(c):
    js = c.last['/joint_states']
    return dict(zip(js.name, js.position))


class TestBridgeFirmwareSilSo100(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        from autocart_hw_bridge.testing import Client
        cls.c = Client('fw_sil_so100_test')

    @classmethod
    def tearDownClass(cls):
        cls.c.close()
        rclpy.shutdown()

    def test_so100_module(self, proc_info, fw, bridge):
        c = self.c
        R = MoveJoints.Result
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok, 30.0), c.status()
        st = c.status()
        assert st.mode == RobotStatus.MODE_DISARMED and st.firmware.startswith('1.3 '), st
        assert c.wait_for(lambda: c.count['/joint_states'] > 20, 5.0)
        assert 'elbow_joint' not in set(c.last['/joint_states'].name)
        c.bring_up(home_timeout=150.0)
        assert c.move_joints(['lift_joint'], [0.45], timeout=60).error_code == R.SUCCESS
        assert c.move_joints(['arm_joint'], [0.30], timeout=30).error_code == R.SUCCESS
        p = joints(c)
        assert abs(p['lift_joint'] - 0.45) < 0.002 and abs(p['arm_joint'] - 0.30) < 0.002, p
        # FW2: the lift never moves with the stage beyond 0.150 (held, non-latching)
        res = c.move_joints(['lift_joint'], [0.50], timeout=30)          # held -> the bridge goal times out
        assert res.error_code != R.SUCCESS, res.message
        assert abs(joints(c)['lift_joint'] - 0.45) < 0.003
        assert c.move_joints(['arm_joint'], [0.10], timeout=30).error_code == R.SUCCESS
        time.sleep(0.5)
        assert c.move_joints(['lift_joint'], [0.50], timeout=60).error_code == R.SUCCESS


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_bridge_exit(self, proc_info, bridge):
        launch_testing.asserts.assertExitCodes(proc_info, process=bridge, allowable_exit_codes=[0, -2, -15, 1])

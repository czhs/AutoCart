"""Launch test: the hardware bridge started headless against fake_esp32 (ESP32 emulator on a pty).

Covers contract section 6 items 4a (bridge killed -> wheels stop is in test_emulator), 5 (e-stop), 6 (concurrent
goals), 7 (teleop latch), the CONFIG gate, homing, odometry, cliff override (+ re-enable cooldown), NaN twist,
partial-overlap preemption, live parameters and link-loss detection. fake_esp32 runs the spec baseline head
(SER0044 pan servo, no tilt, no thermal).
"""
import math
import os
import signal
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

from autocart_interfaces.action import MoveJoints
from autocart_interfaces.msg import RobotStatus
from autocart_hw_bridge.constants_gen import C as _C

LINK = '/tmp/autocart_esp32_test_%d' % os.getpid()


@pytest.mark.launch_test
def generate_test_description():
    fake = launch_ros.actions.Node(package='autocart_hw_bridge', executable='fake_esp32', name='fake_esp32',
                                   arguments=['--link', LINK], output='screen')
    bridge = launch_ros.actions.Node(package='autocart_hw_bridge', executable='bridge', name='bridge',
                                     output='screen', parameters=[{'port': LINK}])
    mask = launch_ros.actions.Node(package='autocart_hw_bridge', executable='scan_mask', name='scan_mask',
                                   output='screen')
    return launch.LaunchDescription([fake, bridge, mask, launch_testing.actions.ReadyToTest()]), \
        {'fake': fake, 'bridge': bridge}


def set_param(c, name, value):
    cli = c.create_client(SetParameters, '/bridge/set_parameters')
    assert cli.wait_for_service(timeout_sec=5.0)
    pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)) \
        if isinstance(value, float) else ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
    fut = cli.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=pv)]))
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 5.0:
        time.sleep(0.01)
    return fut.result().results[0]


class TestHwBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        from autocart_hw_bridge.testing import Client
        cls.c = Client('hw_bridge_test')

    @classmethod
    def tearDownClass(cls):
        cls.c.close()
        rclpy.shutdown()

    def test_full_sequence(self, proc_info, fake, bridge):
        c = self.c
        R = MoveJoints.Result
        # --- link, HELLO, CONFIG gate, topics alive
        assert c.wait_for(lambda: c.status().link_ok and c.status().config_ok, 30.0), c.status()
        st = c.status()
        assert st.mode == RobotStatus.MODE_DISARMED, st.mode
        assert st.firmware.startswith('1.3 ')
        assert c.wait_for(lambda: c.count['/joint_states'] > 20 and c.count['/odom'] > 20, 5.0)
        js = c.last['/joint_states']
        assert set(js.name) == {'lift_joint', 'arm_joint', 'head_pan_joint', 'elbow_joint', 'gripper_joint',
                                'left_wheel_joint', 'right_wheel_joint'}      # PROTO 1.2: elbow on axis 3
        assert c.status().last_refusal == ''

        # --- live parameters: calibration params apply, others are refused (not silently ignored)
        r = set_param(c, 'wheel_radius', 0.045)
        assert r.successful, r.reason
        r = set_param(c, 'port', '/dev/null')
        assert not r.successful and 'restart' in r.reason, r.reason

        # --- not armed: goals refused
        assert c.move_joints(['lift_joint'], [0.5], timeout=5).error_code == R.NOT_ARMED
        # --- arm + home
        c.bring_up(home_timeout=30.0)
        assert 'HEARTBEAT' not in c.status().active_faults
        js = c.last['/joint_states']
        pos = dict(zip(js.name, js.position))
        assert abs(pos['lift_joint'] - 0.300) < 1e-3 and abs(pos['arm_joint']) < 1e-3

        # --- validation errors
        assert c.move_joints(['nope'], [0.1], timeout=5).error_code == R.INVALID_JOINT
        assert c.move_joints(['lift_joint'], [1.5], timeout=5).error_code == R.OUT_OF_LIMITS

        # --- contract test 6: pan goals streamed at 10 Hz while a lift move runs -> lift SUCCESS
        _, lift_res = c.send_goal(['lift_joint'], [0.330])
        pan_results = []
        for i in range(25):
            # pan servo slews at 1.57 rad/s: alternate +-1 rad so each goal is still running when the next arrives
            _, f = c.send_goal(['head_pan_joint'], [1.0 if i % 2 else -1.0])
            pan_results.append(f)
            time.sleep(0.1)
        res = c.wait_result(lift_res, 20.0)
        assert res.error_code == R.SUCCESS, res.message
        assert abs(res.final_positions[0] - 0.330) <= 0.001
        codes = [c.wait_result(f, 10.0).error_code for f in pan_results]
        assert codes[-1] == R.SUCCESS and R.PREEMPTED in codes[:-1], codes

        # --- arm + gripper together
        res = c.move_joints(['arm_joint', 'gripper_joint'], [0.10, 0.02], timeout=20)
        assert res.error_code == R.SUCCESS, res.message
        assert c.move_joints(['head_tilt_joint'], [-0.5], timeout=5).error_code == R.INVALID_JOINT
        # --- elbow (PROTO 1.2): swings only with the arm retracted and the lift >= swing height
        res = c.move_joints(['arm_joint', 'gripper_joint'], [0.0, 0.10], timeout=20)
        assert res.error_code == R.SUCCESS, (res.error_code, res.message)
        res = c.move_joints(['lift_joint'], [0.50], timeout=40)
        assert res.error_code == R.SUCCESS, (res.error_code, res.message)
        res = c.move_joints(['elbow_joint'], [0.0], timeout=10)
        assert res.error_code == R.SUCCESS and abs(res.final_positions[0]) < 0.01, res.message
        res = c.move_joints(['elbow_joint'], [3.14159], timeout=10)
        assert res.error_code == R.SUCCESS, res.message
        assert c.move_joints(['lift_joint'], [0.330], timeout=40).error_code == R.SUCCESS

        # --- partial-overlap preemption: goal {lift, arm} preempted by {arm} -> the lift is held, not left running
        _, fa = c.send_goal(['lift_joint', 'arm_joint'], [0.60, 0.20])
        time.sleep(0.6)
        res_b = c.move_joints(['arm_joint'], [0.05], timeout=20)
        assert res_b.error_code == R.SUCCESS, res_b.message
        assert c.wait_result(fa, 5.0).error_code == R.PREEMPTED
        time.sleep(0.5)
        lift1 = dict(zip(c.last['/joint_states'].name, c.last['/joint_states'].position))['lift_joint']
        time.sleep(1.0)
        lift2 = dict(zip(c.last['/joint_states'].name, c.last['/joint_states'].position))['lift_joint']
        assert abs(lift2 - lift1) < 0.001 and lift2 < 0.40, (lift1, lift2)
        assert 'lift_joint' not in c.status().moving_joints

        # --- NaN twist must not drive (min(0.35, nan) == 0.35 bug)
        x0 = c.last['/odom'].pose.pose.position.x
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            m = Twist()
            m.linear.x = float('nan')
            c.pub_cmd.publish(m)
            time.sleep(0.05)
        assert abs(c.last['/odom'].pose.pose.position.x - x0) < 0.002
        time.sleep(0.6)

        # --- drive: nav /cmd_vel moves the odometry forward
        x0 = c.last['/odom'].pose.pose.position.x
        c.drive(0.2, 0.0, 1.5)
        time.sleep(0.6)
        dx = c.last['/odom'].pose.pose.position.x - x0
        assert 0.25 < dx < 0.5, dx   # 1.5 s at 0.2 m/s + 0.5 s twist hold - ramps

        # --- contract test 7: one zero teleop twist latches TELEOP for 3 s while nav keeps publishing
        t_end = time.monotonic() + 3.6
        c.drive(0.0, 0.0, 0.05, teleop=True)
        t_teleop = time.monotonic()
        sources = []
        x0 = c.last['/odom'].pose.pose.position.x
        while time.monotonic() < t_end:
            c.drive(0.2, 0.0, 0.1)
            sources.append((time.monotonic() - t_teleop, c.status().drive_source,
                            c.last['/odom'].pose.pose.position.x - x0))
        early = [s for s in sources if 0.3 < s[0] < 2.9]
        assert all(s[1] == RobotStatus.DRIVE_TELEOP for s in early), early
        assert all(abs(s[2] - early[0][2]) < 0.002 for s in early), early   # stopped (after the ramp-down)
        assert sources[-1][1] == RobotStatus.DRIVE_NAV, sources[-1]

        # --- no cliff sensor (removed 2026-11-22): a 'drop' reading must NOT clamp the base (elevator CR-E7)
        time.sleep(1.2)
        os.kill(proc_info[fake].pid, signal.SIGUSR2)
        time.sleep(0.3)
        assert 'CLIFF' not in c.status().active_faults
        x0 = c.last['/odom'].pose.pose.position.x
        c.drive(0.3, 0.0, 1.0)
        assert c.last['/odom'].pose.pose.position.x - x0 > 0.1
        os.kill(proc_info[fake].pid, signal.SIGUSR2)
        time.sleep(1.2)

        # --- contract test 5: e-stop aborts goals; arm un-homed, pan kept; lift kept only with a self-locking screw
        _, f = c.send_goal(['lift_joint'], [0.6])
        time.sleep(0.5)
        os.kill(proc_info[fake].pid, signal.SIGUSR1)
        t0 = time.monotonic()
        res = c.wait_result(f, 2.0)
        assert res.error_code == R.ESTOP, res.message
        assert time.monotonic() - t0 < 0.5
        assert c.wait_for(lambda: c.last['/estop'].data, 1.0)
        os.kill(proc_info[fake].pid, signal.SIGUSR1)
        assert c.wait_for(lambda: c.status().mode == RobotStatus.MODE_DISARMED, 2.0)
        assert c.wait_for(lambda: not c.last['/estop'].data, 2.0)
        assert c.set_bool('/autocart/arm', True).success
        st = c.status()
        # pan is a servo (always "homed" while powered); the arm is un-homed; the lift is un-homed by every e-stop with
        # the TR8x8 (not self-locking, CONTRACT 11) and kept with the TR8x2 fallback
        assert ('lift_joint' in st.homed_joints) == bool(_C['lift']['self_locking']) \
            and 'arm_joint' not in st.homed_joints and 'head_pan_joint' in st.homed_joints, st.homed_joints
        assert c.move_joints(['arm_joint'], [0.05], timeout=5).error_code == R.NOT_HOMED
        assert c.status().link_rtt_ms < 30.0

        # --- link loss: kill the fake ESP32 -> LINK_LOST within 300 ms
        os.kill(proc_info[fake].pid, signal.SIGKILL)
        assert c.wait_for(lambda: c.status().mode == RobotStatus.MODE_LINK_LOST and not c.status().link_ok, 1.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_bridge_exit(self, proc_info, bridge):
        launch_testing.asserts.assertExitCodes(proc_info, process=bridge,
                                               allowable_exit_codes=[0, -2, -15, 1])

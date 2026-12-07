"""Bench: the real bridge against fake_esp32 (kinematic emulator on a pty) + the head_driver on its simulated bus
(elec rev C10: head_pan_joint is not the ESP32's). No robot, no MuJoCo."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('autocart_hw_bridge')
    link = LaunchConfiguration('link')
    return LaunchDescription([
        DeclareLaunchArgument('link', default_value='/tmp/autocart_esp32_fake'),
        ExecuteProcess(cmd=['ros2', 'run', 'autocart_hw_bridge', 'fake_esp32', '--link', link, '--c10'], output='screen',
                       name='fake_esp32'),
        ExecuteProcess(cmd=['ros2', 'run', 'autocart_so100', 'head_driver', '--ros-args', '-p', 'fake:=true'],
                       output='screen', name='head_driver'),
        TimerAction(period=1.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bridge.launch.py')),
            launch_arguments={'port': link}.items())]),
    ])

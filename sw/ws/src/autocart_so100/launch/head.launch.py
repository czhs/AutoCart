"""head_driver (CONTRACT 15, elec rev C10): head pan STS3215 ID 7 on /dev/autocart_head, or fake:=true (simulated bus).

  ros2 launch autocart_so100 head.launch.py [fake:=true] [port:=/dev/autocart_head]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('autocart_so100')
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/autocart_head'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'head.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='autocart_so100', executable='head_driver', name='head_driver', output='screen',
             respawn=True, respawn_delay=3.0,
             parameters=[LaunchConfiguration('params'),
                         {'fake': ParameterValue(LaunchConfiguration('fake'), value_type=bool),
                          'port': LaunchConfiguration('port'),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])

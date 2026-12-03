"""so100_driver (CONTRACT 10). Real arm on /dev/autocart_so100, or fake:=true (simulated bus, no calibration needed).

  ros2 launch autocart_so100 so100.launch.py [fake:=true] [port:=/dev/autocart_so100] [calib:=<so100_calib.json>]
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
        DeclareLaunchArgument('port', default_value='/dev/autocart_so100'),
        DeclareLaunchArgument('calib', default_value=os.path.join(share, 'config', 'so100_calib.json')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'so100.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='autocart_so100', executable='so100_driver', name='so100_driver', output='screen',
             respawn=True, respawn_delay=3.0,
             parameters=[LaunchConfiguration('params'),
                         {'fake': ParameterValue(LaunchConfiguration('fake'), value_type=bool),
                          'port': LaunchConfiguration('port'),
                          'calib_file': LaunchConfiguration('calib'),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])

"""Start the mission node (order page on :8080). Needs the bridge (robot.launch.py / sim.launch.py), and for
navigation:=nav2 also slam (localization) + nav launches, plus apriltag_ros on the head camera."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('autocart_mission')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'mission.yaml')),
        DeclareLaunchArgument('shelves', default_value=os.path.join(share, 'config', 'shelves.yaml')),
        DeclareLaunchArgument('navigation', default_value='nav2'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='autocart_mission', executable='mission', name='mission', output='screen',
             parameters=[LaunchConfiguration('params'),
                         {'shelves_file': LaunchConfiguration('shelves'),
                          'navigation': LaunchConfiguration('navigation'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])

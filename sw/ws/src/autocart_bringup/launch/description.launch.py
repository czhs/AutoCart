"""CONTRACT 4 description.launch.py (core): robot_state_publisher with the AutoCart xacro. Thin wrapper over
autocart_description so apps only ever include autocart_bringup launches."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from description_default import end_effector_default  # noqa: E402

ARGS = {'tilt': 'false', 'head_tilt_fixed': '-0.698', 'head_cam_x_up': 'false', 'arm_two_stage': 'false',
        'pan_limit': '2.269', 'arm_max': '0.339', 'use_sim_time': 'false', 'urdf_source': 'xacro'}   # close-out 2026-11-22


def generate_launch_description():
    desc = os.path.join(get_package_share_directory('autocart_description'), 'launch', 'description.launch.py')
    args = dict(ARGS, end_effector=end_effector_default())
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(desc),
                                     launch_arguments={k: LaunchConfiguration(k) for k in args}.items())])

"""CONTRACT 4 robot.launch.py: description + hardware sensors (lidar, webcam; respawn) + bridge
(port /dev/autocart_esp32) + scan_mask (autocart_hw_bridge, contract 2.8) -> /scan_filtered
+ END_EFFECTOR so100 (default, sw/constants.yaml): so100_driver on /dev/autocart_so100 (CONTRACT 10)
+ head_driver (autocart_so100, elec rev C10): head pan STS3215 ID 7 on its own bus /dev/autocart_head (CONTRACT 15).
The laser_filters alternative was removed (guide rev: one masking path, one thing to get right)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from description_default import end_effector_arg, resolve_end_effector  # noqa: E402  (launch/ dir is on sys.path)


def _module(context):
    """Description + (so100) the driver for the GENERATED module only (no end_effector override, CONTRACT 10)."""
    bringup = get_package_share_directory('autocart_bringup')
    ee = resolve_end_effector(context)
    out = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'description.launch.py')),
        launch_arguments={'use_sim_time': 'false', 'urdf_source': 'cad', 'end_effector': ee}.items())]
    if ee == 'so100':
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('autocart_so100'), 'launch',
                                                       'so100.launch.py')),
            launch_arguments={'port': LaunchConfiguration('so100_port'), 'fake': 'false'}.items()))
    return out


def generate_launch_description():
    bringup = get_package_share_directory('autocart_bringup')
    bridge_share = get_package_share_directory('autocart_hw_bridge')
    L = lambda f: PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', f))  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/autocart_esp32'),
        DeclareLaunchArgument('sensors', default_value='true'),
        end_effector_arg(),
        DeclareLaunchArgument('so100_port', default_value='/dev/autocart_so100'),
        DeclareLaunchArgument('head_port', default_value='/dev/autocart_head'),
        OpaqueFunction(function=_module),                     # close-out: CAD URDF on hw
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('autocart_so100'), 'launch',
                                                       'head.launch.py')),
            launch_arguments={'port': LaunchConfiguration('head_port'), 'fake': 'false'}.items()),
        IncludeLaunchDescription(L('hardware_sensors.launch.py'), condition=IfCondition(LaunchConfiguration('sensors'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bridge_share, 'launch', 'bridge.launch.py')),
            launch_arguments={'port': LaunchConfiguration('port'), 'use_sim_time': 'false',
                              'scan_mask_config': os.path.join(bringup, 'config', 'scan_mask.yaml')}.items()),
    ])

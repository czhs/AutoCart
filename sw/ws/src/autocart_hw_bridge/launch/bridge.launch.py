"""CONTRACT 4 bridge.launch.py (core): autocart bridge node `bridge` + `scan_mask` node. Same file on hw and sim.

Config homes (one each, so a calibration is never edited in the wrong file):
  bridge.yaml     -> autocart_hw_bridge/config/bridge.yaml (the only copy)
  scan_mask.yaml  -> autocart_bringup/config/scan_mask.yaml (the only copy); if autocart_bringup is not installed
                     the scan_mask node runs on its built-in defaults (the same CAD-derived sectors).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_scan_mask():
    try:
        f = os.path.join(get_package_share_directory('autocart_bringup'), 'config', 'scan_mask.yaml')
        return f if os.path.exists(f) else ''
    except PackageNotFoundError:
        return ''


def _nodes(context):
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    mask_file = LaunchConfiguration('scan_mask_config').perform(context)
    return [
        Node(package='autocart_hw_bridge', executable='bridge', name='bridge', output='screen',
             parameters=[LaunchConfiguration('bridge_config').perform(context),
                         {'port': LaunchConfiguration('port').perform(context),
                          'baud': int(LaunchConfiguration('baud').perform(context)),
                          'use_sim_time': sim_time}]),
        Node(package='autocart_hw_bridge', executable='scan_mask', name='scan_mask', output='screen',
             parameters=([mask_file] if mask_file else []) + [{'use_sim_time': sim_time}]),
    ]


def generate_launch_description():
    share = get_package_share_directory('autocart_hw_bridge')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/autocart_esp32'),
        DeclareLaunchArgument('baud', default_value='921600'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('bridge_config', default_value=os.path.join(share, 'config', 'bridge.yaml')),
        DeclareLaunchArgument('scan_mask_config', default_value=_default_scan_mask()),
        OpaqueFunction(function=_nodes),
    ])

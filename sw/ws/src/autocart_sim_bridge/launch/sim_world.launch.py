"""CONTRACT 4 sim_world.launch.py: the single autocart_sim process (nodes sim, lidar, head_camera; /clock)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _sim(context):
    g = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    share = get_package_share_directory('autocart_sim_bridge')
    params = [os.path.join(share, 'config', 'sim.yaml'), {
        'world': g('world'), 'mode': g('mode'), 'port': g('port'),
        'camera': g('camera').lower() == 'true', 'depth': g('depth').lower() == 'true',
        'stereo': g('stereo').lower() == 'true', 'tilt_fitted': g('tilt').lower() == 'true',
        'pan_servo': g('pan_servo').lower() == 'true', 'c10': g('c10').lower() == 'true', 'use_sim_time': False}]
    if g('firmware_cmd'):
        params[1]['firmware_cmd'] = g('firmware_cmd')
    env = {}
    libdir = g('gl_libdir')
    if libdir and os.path.isdir(libdir) and g('camera').lower() == 'true':
        env['LD_LIBRARY_PATH'] = libdir        # system glvnd + NVIDIA libEGL for headless rendering (ENV.md)
    # no `name=`: a __node remap would rename all three nodes (sim, lidar, head_camera) of the process
    return [Node(package='autocart_sim_bridge', executable='autocart_sim', output='screen',
                 parameters=params, additional_env=env)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='store_mock'),
        DeclareLaunchArgument('headless', default_value='true', description='always headless (no viewer)'),
        DeclareLaunchArgument('mode', default_value='emulator', description='emulator | fil'),
        DeclareLaunchArgument('firmware_cmd', default_value='',
                              description='fil: native firmware command (default: the Python stand-in)'),
        DeclareLaunchArgument('port', default_value='/tmp/autocart_esp32_sim'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('depth', default_value='false'),
        DeclareLaunchArgument('stereo', default_value='false'),
        DeclareLaunchArgument('tilt', default_value='false', description='head tilt axis fitted (spec: no)'),
        DeclareLaunchArgument('pan_servo', default_value='true', description='servo pan (spec baseline)'),
        DeclareLaunchArgument('c10', default_value='true',
                              description='elec rev C10: pan on the head_driver (start it fake:=true), not the ESP32'),
        DeclareLaunchArgument('gl_libdir', default_value='/usr/lib/x86_64-linux-gnu'),
        OpaqueFunction(function=_sim),
    ])

"""CONTRACT 4 sim.launch.py: description + the single simulator process + the UNMODIFIED bridge on the sim pty,
everything with use_sim_time:=true.

The simulator package is written by the sim stream (default `autocart_sim_bridge`, launch `sim_world.launch.py`, which
must start nodes `sim`, `lidar`, `head_camera` and /clock and create /tmp/autocart_esp32_sim). Until it exists this
launch falls back to `stub:=true` behaviour: fake_esp32 (kinematic emulator, autocart_hw_bridge) + the bridge +
autocart_perception/scan_stub (ray-cast a rectangular room from odom -> /scan) so SLAM and Nav2 can be exercised
without MuJoCo. The stub runs on wall time (no /clock).
END_EFFECTOR so100 (default): so100_driver fake:=true (simulated STS bus) publishes the so100_* joints; the MuJoCo model
has no SO-100 yet (SIM2), so the arm is kinematic only.
Elec rev C10: head_driver fake:=true is the ONE head_pan_joint source (the sim emulator / fake_esp32 run as C10 firmware,
HELLO bit5); the MuJoCo head follows its /joint_states."""
import os
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from description_default import end_effector_arg, resolve_end_effector  # noqa: E402


def _sim_launch_path(context):
    pkg = LaunchConfiguration('sim_package').perform(context)
    f = LaunchConfiguration('sim_launch').perform(context)
    try:
        p = os.path.join(get_package_share_directory(pkg), 'launch', f)
    except PackageNotFoundError:
        return None
    return p if os.path.isfile(p) else None


def _so100(context, sim_time):
    if resolve_end_effector(context) != 'so100':
        return []
    so = get_package_share_directory('autocart_so100')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(so, 'launch', 'so100.launch.py')),
                                     launch_arguments={'fake': 'true', 'use_sim_time': sim_time}.items())]


def _head(sim_time):
    so = get_package_share_directory('autocart_so100')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(so, 'launch', 'head.launch.py')),
                                     launch_arguments={'fake': 'true', 'use_sim_time': sim_time}.items())]


def _setup(context):
    bringup = get_package_share_directory('autocart_bringup')
    ee = resolve_end_effector(context)
    bridge_share = get_package_share_directory('autocart_hw_bridge')
    tilt = LaunchConfiguration('tilt').perform(context)
    stub = LaunchConfiguration('stub').perform(context) == 'true'
    sim_path = None if stub else _sim_launch_path(context)
    actions = []
    if sim_path:
        actions += [
            LogInfo(msg='[autocart sim] simulator: ' + sim_path),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, 'launch',
                                                                                'description.launch.py')),
                                     launch_arguments={'tilt': tilt, 'use_sim_time': 'true',
                                                       'end_effector': ee}.items()),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_path),
                                     launch_arguments={'world': LaunchConfiguration('world'),
                                                       'headless': LaunchConfiguration('headless')}.items()),
            TimerAction(period=2.0, actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bridge_share, 'launch', 'bridge.launch.py')),
                launch_arguments={'port': '/tmp/autocart_esp32_sim', 'use_sim_time': 'true',
                                  'scan_mask_config': os.path.join(bringup, 'config', 'scan_mask.yaml')}.items())]),
        ]
    else:
        link = '/tmp/autocart_esp32_fake'
        actions += [
            LogInfo(msg='[autocart sim] simulator package not found (or stub:=true): using the fake_esp32 + '
                        'scan_stub bench (wall time).'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, 'launch',
                                                                                'description.launch.py')),
                                     launch_arguments={'tilt': tilt, 'use_sim_time': 'false',
                                                       'end_effector': ee}.items()),
            # fake_esp32 + bridge (same as autocart_hw_bridge/fake_robot.launch.py, with the port resolved here so
            # this works inside scoped groups)
            ExecuteProcess(cmd=['ros2', 'run', 'autocart_hw_bridge', 'fake_esp32', '--link', link, '--c10'],
                           output='screen', name='fake_esp32'),
            TimerAction(period=1.0, actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bridge_share, 'launch', 'bridge.launch.py')),
                launch_arguments={'port': link, 'use_sim_time': 'false',
                                  'scan_mask_config': os.path.join(bringup, 'config', 'scan_mask.yaml')}.items())]),
            Node(package='autocart_perception', executable='scan_stub', name='lidar', output='screen',
                 parameters=[{'room': [-2.0, 6.0, -2.5, 2.5]}]),
        ]
    sim_time = 'true' if sim_path else 'false'
    return actions + _so100(context, sim_time) + _head(sim_time)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tilt', default_value='false'),
        DeclareLaunchArgument('world', default_value='store_mock'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('sim_package', default_value='autocart_sim_bridge'),
        DeclareLaunchArgument('sim_launch', default_value='sim_world.launch.py'),
        DeclareLaunchArgument('stub', default_value='false'),
        end_effector_arg(),
        OpaqueFunction(function=_setup),
    ])

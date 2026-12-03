"""CONTRACT 4 demo.launch.py: robot (or sim) + slam (localization if map:= given, else mapping) + nav + perception.
Apps (autocart_apps) are started separately by their owner.

The 3 s / 5 s timers only stagger start-up (Nav2's lifecycle manager waits for TF anyway). stack_check.py prints ONE
line, 'AUTOCART STACK READY', when Nav2 is active, map->base_footprint exists and /scan_filtered has data.
Args: sim, stub, map, cliff_guard (default false: the cliff ToF was removed from the robot)."""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context):
    b = os.path.join(get_package_share_directory('autocart_bringup'), 'launch')
    p = os.path.join(get_package_share_directory('autocart_perception'), 'launch')
    check = os.path.join(get_package_prefix('autocart_bringup'), 'lib', 'autocart_bringup', 'stack_check.py')
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    m = LaunchConfiguration('map').perform(context)
    st = 'true' if sim and LaunchConfiguration('stub').perform(context) != 'true' else 'false'
    # each include in its own scoped group so launch arguments (use_sim_time, ...) cannot leak between them
    inc = lambda path, **a: GroupAction([IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(path), launch_arguments=a.items())], scoped=True)
    base = (inc(os.path.join(b, 'sim.launch.py'), stub=LaunchConfiguration('stub').perform(context)) if sim
            else inc(os.path.join(b, 'robot.launch.py')))
    slam = inc(os.path.join(b, 'slam.launch.py'), mode='localization' if m else 'mapping', map=m, use_sim_time=st)
    return [base,
            TimerAction(period=3.0, actions=[slam]),
            TimerAction(period=5.0, actions=[inc(os.path.join(b, 'nav.launch.py'), use_sim_time=st)]),
            TimerAction(period=3.0, actions=[inc(os.path.join(p, 'perception.launch.py'), use_sim_time=st,
                                                 camera=('false' if sim and st == 'false' else 'true'),
                                                 cliff_guard=LaunchConfiguration('cliff_guard').perform(context))]),
            TimerAction(period=6.0, actions=[ExecuteProcess(
                cmd=['python3', check, 'ready', '--timeout', '120', '--ros-args', '-r', '__node:=autocart_ready',
                     '-p', 'use_sim_time:=%s' % st], output='screen', name='stack_ready')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('stub', default_value='false'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('cliff_guard', default_value='false'),
        OpaqueFunction(function=_setup),
    ])

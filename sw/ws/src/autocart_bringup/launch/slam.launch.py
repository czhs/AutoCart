"""CONTRACT 4 slam.launch.py: slam_toolbox online_async on /scan_filtered, base frame base_footprint.

mode:=mapping (default)  -> builds /map; save with
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/store'}"
    ros2 run nav2_map_server map_saver_cli -f $HOME/maps/store      (occupancy PNG/YAML for viewing)
mode:=localization map:=$HOME/maps/store  -> slam_toolbox localization against the serialized pose graph.
One params file (config/slam.yaml); this launch sets `mode` and `map_file_name`. Keep a copy of the venue map (pose graph
.posegraph/.data AND the pgm/yaml) in autocart_bringup/maps/; remap the venue the night before."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    cfg = os.path.join(get_package_share_directory('autocart_bringup'), 'config')
    mode = LaunchConfiguration('mode').perform(context)
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    params = [os.path.join(cfg, 'slam.yaml'), {'use_sim_time': sim, 'mode': mode}]
    if mode == 'localization':
        m = os.path.expanduser(LaunchConfiguration('map').perform(context))
        if not m:
            raise RuntimeError('slam.launch.py mode:=localization needs map:=<serialized pose graph, no extension>')
        # E2E fix 2026-11-22: localization_slam_toolbox_node ignores map_start_at_dock ("Starting localization at first
        # node (dock) is correctly not supported") -> give the start pose explicitly (the dock = map origin).
        sp = [float(v) for v in LaunchConfiguration('start_pose').perform(context).split(',')]
        params.append({'map_file_name': m, 'map_start_pose': sp})
        exe = 'localization_slam_toolbox_node'
    else:
        exe = 'async_slam_toolbox_node'
    return [Node(package='slam_toolbox', executable=exe, name='slam_toolbox', output='screen', parameters=params)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_pose', default_value='0.0,0.0,0.0',
                              description='localization: x,y,yaw of the robot in the map at start (dock = 0,0,0)'),
        OpaqueFunction(function=_setup),
    ])

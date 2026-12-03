"""CONTRACT 4 nav.launch.py: Nav2 (Humble) with config/nav2.yaml, the no-reverse BTs and a collision monitor.

Velocity chain:  controller_server / behavior_server --cmd_vel_nav--> velocity_smoother --cmd_vel_smoothed-->
                 collision_monitor --/cmd_vel--> bridge (NAV priority; teleop on /teleop/cmd_vel overrides, CONTRACT 2.3)
The speed governor (autocart_perception) publishes /speed_limit, read by controller_server.
Needs map->odom from slam_toolbox (slam.launch.py) and odom->base_footprint from the bridge."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

# collision_monitor is LAST in the same manager: by the time the manager reaches it, its lifecycle services are
# discovered. (A separate manager started together with it lost the configure response ~1 run in 2 under FastDDS on a
# loaded machine -> collision_monitor stayed unconfigured -> no /cmd_vel at all.)
# smoother_server and waypoint_follower removed (guide rev): SmoothPath is not in the BTs, the mission sends single goals.
LIFECYCLE = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother',
             'collision_monitor']


def generate_launch_description():
    share = get_package_share_directory('autocart_bringup')
    sim_time = LaunchConfiguration('use_sim_time')
    params = RewrittenYaml(
        source_file=LaunchConfiguration('nav_params_file'), root_key='', convert_types=True,
        param_rewrites={
            'use_sim_time': sim_time,
            'default_nav_to_pose_bt_xml': os.path.join(share, 'behavior_trees', 'navigate_to_pose_no_reverse.xml'),
            'default_nav_through_poses_bt_xml': os.path.join(share, 'behavior_trees',
                                                             'navigate_through_poses_no_reverse.xml'),
        })
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    log = LaunchConfiguration('log_level')

    def n(pkg, exe, name=None, remaps=()):
        return Node(package=pkg, executable=exe, name=name or exe, output='screen', respawn=False,
                    parameters=[params], arguments=['--ros-args', '--log-level', log],
                    remappings=remap_tf + list(remaps))

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('nav_params_file', default_value=os.path.join(share, 'config', 'nav2.yaml')),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        n('nav2_controller', 'controller_server', remaps=[('cmd_vel', 'cmd_vel_nav')]),
        n('nav2_planner', 'planner_server'),
        n('nav2_behaviors', 'behavior_server', remaps=[('cmd_vel', 'cmd_vel_nav')]),
        n('nav2_bt_navigator', 'bt_navigator'),
        n('nav2_velocity_smoother', 'velocity_smoother',
          remaps=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')]),
        # started 3 s AFTER the servers (rev3 smoke test: a manager started together with them sent configure before
        # FastDDS had matched its response reader -> 'failed to send response to /controller_server/change_state' ->
        # the manager waited forever with everything unconfigured)
        # (values resolved NOW: the timer fires after the including scoped group has popped its launch configurations)
        OpaqueFunction(function=lambda ctx: [TimerAction(period=3.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'use_sim_time': sim_time.perform(ctx) == 'true',
                         'autostart': LaunchConfiguration('autostart').perform(ctx) == 'true',
                         'node_names': LIFECYCLE, 'bond_timeout': 10.0}]),
            # finishes the bring-up if FastDDS lost a change_state response and the manager hangs (mechanisms rev B:
            # 1 in 5 solo launches); does nothing when Nav2 comes up normally
            Node(package='autocart_bringup', executable='nav2_bringup_guard.py', name='nav2_bringup_guard',
                 output='screen', parameters=[{'node_names': LIFECYCLE, 'grace_s': 15.0}])])]),
        # always on: it is the last stage before /cmd_vel (fail-safe: if it is not active the robot does not move)
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             output='screen', parameters=[params], remappings=remap_tf),
    ])

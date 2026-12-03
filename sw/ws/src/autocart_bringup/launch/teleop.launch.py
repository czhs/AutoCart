"""CONTRACT 4 teleop.launch.py: joystick (deadman enable_button) or keyboard -> /teleop/cmd_vel (bridge mux, TELEOP
priority, 3 s latch). device:=joy (default, demo) | keyboard (bench). Needs joy + teleop_twist_joy on the laptop."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='joy', choices=['joy', 'keyboard']),
        Node(package='joy', executable='joy_node', name='joy', condition=LaunchConfigurationEquals('device', 'joy'),
             parameters=[{'deadzone': 0.08, 'autorepeat_rate': 20.0}]),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy',
             condition=LaunchConfigurationEquals('device', 'joy'),
             parameters=[{'enable_button': 4, 'enable_turbo_button': -1, 'axis_linear.x': 1, 'axis_angular.yaw': 0,
                          'scale_linear.x': 0.25, 'scale_angular.yaw': 1.0, 'require_enable_button': True}],
             remappings=[('cmd_vel', '/teleop/cmd_vel')]),
        Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard', name='teleop_keyboard',
             condition=LaunchConfigurationEquals('device', 'keyboard'), prefix='xterm -e', output='screen',
             parameters=[{'speed': 0.2, 'turn': 0.8}], remappings=[('cmd_vel', '/teleop/cmd_vel')]),
    ])

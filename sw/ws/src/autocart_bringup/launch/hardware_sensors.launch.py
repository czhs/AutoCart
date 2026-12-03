"""CONTRACT 4 hardware_sensors.launch.py (hw only): RPLIDAR C1 as node `lidar` -> /scan (frame laser) and the
C270 webcam as node `head_camera` -> /head_camera/image_raw + camera_info. Needs sllidar_ros2 and v4l2_camera on the
laptop (apt / source); they are absent from the RoboStack dev env, so this file is never used in sim.
Both respawn (2 s) so a USB hiccup does not end the demo. Device names come from autocart_bringup/udev/99-autocart.rules
(by-path: plug each device into its LABELLED laptop port).
The wrist camera (`wrist_camera` -> /wrist_camera/image_raw, frame wrist_camera_optical_frame) is OPTIONAL in both modules
(rev C6 / spec SO-100 WRIST CAMERA 2026-11-23: back on the SO-100 gripper, USB via the user-owned hub). Its defaults (on/off,
device /dev/autocart_wristcam, 640x480 @ 15 fps) come from the generated autocart_description/config/end_effector.yaml
(sw/constants.yaml wrist_camera). Nothing in the mission waits for it: it respawns every 5 s while unplugged, and the pick
falls back to the head-camera tag + R7 sag offset. wrist_camera:=false drops it."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from description_default import wrist_camera_defaults  # noqa: E402


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('autocart_bringup'), 'config')
    W = wrist_camera_defaults()
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/autocart_lidar'),
        DeclareLaunchArgument('camera_device', default_value='/dev/autocart_cam'),
        DeclareLaunchArgument('wrist_camera', default_value=W['enabled']),
        DeclareLaunchArgument('wrist_camera_device', default_value=W['device']),
        Node(package='sllidar_ros2', executable='sllidar_node', name='lidar', output='screen', respawn=True,
             respawn_delay=2.0,
             condition=IfCondition(LaunchConfiguration('lidar')),
             parameters=[os.path.join(cfg, 'lidar.yaml'), {'serial_port': LaunchConfiguration('lidar_port')}],
             remappings=[('scan', '/scan')]),
        Node(package='v4l2_camera', executable='v4l2_camera_node', name='head_camera', output='screen', respawn=True,
             respawn_delay=2.0,
             condition=IfCondition(LaunchConfiguration('camera')),
             parameters=[os.path.join(cfg, 'camera.yaml'),
                         {'video_device': LaunchConfiguration('camera_device'),
                          'camera_info_url': 'file://' + os.path.join(cfg, 'head_camera_info.yaml')}],
             remappings=[('image_raw', '/head_camera/image_raw'), ('camera_info', '/head_camera/camera_info'),
                         ('image_raw/compressed', '/head_camera/image_raw/compressed')]),
        Node(package='v4l2_camera', executable='v4l2_camera_node', name='wrist_camera', output='screen', respawn=True,
             respawn_delay=5.0,
             condition=IfCondition(LaunchConfiguration('wrist_camera')),
             parameters=[{'video_device': LaunchConfiguration('wrist_camera_device'), 'image_size': W['image_size'],
                          'time_per_frame': [1, W['fps']], 'output_encoding': 'rgb8',
                          'camera_frame_id': 'wrist_camera_optical_frame'}],
             remappings=[('image_raw', '/wrist_camera/image_raw'), ('camera_info', '/wrist_camera/camera_info'),
                         ('image_raw/compressed', '/wrist_camera/image_raw/compressed')]),
    ])

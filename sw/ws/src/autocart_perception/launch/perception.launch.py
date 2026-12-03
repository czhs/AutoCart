"""autocart_perception bringup: tag_targets (camera:=true), speed_governor (lidar corridor = primary person SLOW/HOLD).
The gripper ToF (tof_align) and the cliff ToF (cliff_guard) were REMOVED from the robot: cliff_guard stays available
only as cliff_guard:=true for a refit; tof_align is not launched.
Optional nodes (YOLO, depth points, apriltag_ros backend) were cut for the demo (see parked/README.md)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('autocart_perception'), 'config', 'perception.yaml')
    sim_time = LaunchConfiguration('use_sim_time')
    P = [LaunchConfiguration('perception_params_file'), {'use_sim_time': sim_time}]

    def node(exe, condition=None, extra=None):
        return Node(package='autocart_perception', executable=exe, name=exe, output='screen',
                    parameters=P + ([extra] if extra else []), condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('perception_params_file', default_value=cfg),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('cliff_guard', default_value='false',
                              description='VL53L4CD cliff sensor REMOVED from the robot: leave false'),
        node('speed_governor'),
        node('cliff_guard', condition=IfCondition(LaunchConfiguration('cliff_guard'))),
        # the sim camera is ideal (D = 0), so only the real robot insists on a calibration file
        node('tag_targets', condition=IfCondition(LaunchConfiguration('camera')),
             extra={'require_calibration': PythonExpression(["'", sim_time, "' != 'true'"])}),
    ])

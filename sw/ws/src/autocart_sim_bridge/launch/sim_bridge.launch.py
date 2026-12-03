"""Full simulated robot: sim_world + the unmodified hardware bridge on the sim pty (+ description if present).

    ros2 launch autocart_sim_bridge sim_bridge.launch.py                 # Python ESP32 emulator
    ros2 launch autocart_sim_bridge sim_bridge.launch.py mode:=fil \
        firmware_cmd:=/path/to/.pio/build/native/program                 # firmware-in-the-loop
CONTRACT 4's autocart_bringup/sim.launch.py should include this file (or the same three pieces).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory('autocart_sim_bridge')
    hw_share = get_package_share_directory('autocart_hw_bridge')
    args = ['world', 'mode', 'firmware_cmd', 'port', 'camera', 'depth', 'stereo', 'tilt', 'pan_servo', 'gl_libdir']
    defaults = {'world': 'store_mock', 'mode': 'emulator', 'firmware_cmd': '', 'port': '/tmp/autocart_esp32_sim',
                'camera': 'true', 'depth': 'false', 'stereo': 'false', 'tilt': 'false', 'pan_servo': 'true',
                'gl_libdir': '/usr/lib/x86_64-linux-gnu'}
    ld = [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args]
    ld.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim_world.launch.py')),
        launch_arguments={a: LaunchConfiguration(a) for a in args}.items()))
    ld.append(TimerAction(period=1.5, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(hw_share, 'launch', 'bridge.launch.py')),
        launch_arguments={'port': LaunchConfiguration('port'), 'use_sim_time': 'true'}.items())]))
    try:
        desc = get_package_share_directory('autocart_description')
        ld.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'description.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'tilt': LaunchConfiguration('tilt')}.items()))
    except PackageNotFoundError:
        ld.append(LogInfo(msg='autocart_description not built: no robot_state_publisher (TF has odom only)'))
    return LaunchDescription(ld)

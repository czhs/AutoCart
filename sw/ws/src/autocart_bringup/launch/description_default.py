"""Helper for the bringup launch files (not a launch file): the generated END_EFFECTOR default."""
import os

from ament_index_python.packages import get_package_share_directory


def end_effector_default():
    """sw/constants.yaml end_effector, generated into autocart_description/config/end_effector.yaml (so100 | elbow)."""
    try:
        p = os.path.join(get_package_share_directory('autocart_description'), 'config', 'end_effector.yaml')
        with open(p) as f:
            for line in f:
                if line.startswith('end_effector:'):
                    return line.split(':', 1)[1].split('#')[0].strip().strip('\'"')
    except (OSError, LookupError):
        pass
    return 'so100'


def wrist_camera_defaults():
    """Generated wrist-camera settings of the fitted module (end_effector.yaml): dict(enabled, device, image_size, fps).
    The camera is OPTIONAL: nothing in the mission waits for it (head-camera tag + R7 sag offset without it)."""
    out = dict(enabled='true', device='/dev/autocart_wristcam', image_size=[640, 480], fps=15)
    try:
        p = os.path.join(get_package_share_directory('autocart_description'), 'config', 'end_effector.yaml')
        with open(p) as f:
            for line in f:
                k, _, v = line.partition(':')
                v = v.split('#')[0].strip()
                if k == 'wrist_camera':
                    out['enabled'] = v
                elif k == 'wrist_camera_device':
                    out['device'] = v
                elif k == 'wrist_camera_image_size':
                    out['image_size'] = [int(x) for x in v.strip('[]').split(',')]
                elif k == 'wrist_camera_fps':
                    out['fps'] = int(v)
    except (OSError, LookupError, ValueError):
        pass
    return out


def end_effector_arg():
    """`end_effector` launch argument of robot / sim launch files: NO override. Default '' = the generated module; any
    other value must equal it (a launch-only override would leave the mission and the bridge CONFIG 26 on the other
    module). Switch with sw/tools/switch_module.sh so100|elbow."""
    from launch.actions import DeclareLaunchArgument
    return DeclareLaunchArgument('end_effector', default_value='',
                                 description='leave empty (generated: %s); switch modules with sw/tools/switch_module.sh'
                                 % end_effector_default())


def resolve_end_effector(context):
    """-> the generated module; raises if end_effector:= asks for another one."""
    from launch.substitutions import LaunchConfiguration
    gen = end_effector_default()
    asked = LaunchConfiguration('end_effector').perform(context).strip()
    if asked and asked != gen:
        raise RuntimeError('end_effector:=%s but the robot is generated for %s (sw/constants.yaml). A launch override '
                           'would leave the mission and the bridge on %s: run sw/tools/switch_module.sh %s instead.'
                           % (asked, gen, gen, asked))
    return gen

"""E2E digital twin: the real AutoCart ROS 2 Humble stack on the store_e2e world.

  ros2 launch e2e.launch.py slam_mode:=mapping                       # map the store
  ros2 launch e2e.launch.py slam_mode:=localization map:=<posegraph>  mission:=true web_port:=8091

Same pieces as autocart_bringup demo.launch.py sim:=true (description, sim, UNMODIFIED bridge + scan_mask on the sim
pty, slam_toolbox, Nav2, perception) + the mission node; differences: the sim process is sim/e2e/e2e_sim.py (the
autocart_sim_bridge runtime with the store_e2e world and test instruments), perception and mission read the
GENERATED store_e2e targets / shelves files, and every pty / web port is per-run so several twins run in parallel
(each in its own ROS_DOMAIN_ID). mode:=fil_udp firmware_cmd:=<fw/.pio/build/native/program> runs the native
firmware build (firmware-in-the-loop over its --plant-udp SIL interface) instead of the Python ESP32 emulator.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))


def _setup(ctx):
    g = lambda n: LaunchConfiguration(n).perform(ctx)    # noqa: E731
    out = g('out')
    os.makedirs(out, exist_ok=True)
    import sys
    sys.path.insert(0, HERE)
    import e2e_world
    targets = os.path.join(out, 'targets_e2e.yaml')
    shelves = os.path.join(out, 'shelves_e2e.yaml')
    open(targets, 'w').write(e2e_world.targets_yaml())
    open(shelves, 'w').write(e2e_world.shelves_yaml())
    port = g('port')
    bringup = os.path.join(get_package_share_directory('autocart_bringup'), 'launch')
    simshare = get_package_share_directory('autocart_sim_bridge')
    bridge_share = get_package_share_directory('autocart_hw_bridge')
    perc_share = get_package_share_directory('autocart_perception')
    mission_share = get_package_share_directory('autocart_mission')
    inc = lambda path, **a: GroupAction([IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(path), launch_arguments=a.items())], scoped=True)
    px, py = e2e_world.PERSON_PARK
    fil_udp = g('mode') == 'fil_udp'
    # ---- ONE source of interface constants (limits.yaml) -> sim, bridge yaml, mission params
    import yaml
    lim_file = g('limits') or os.path.join(HERE, 'limits.yaml')
    lim = yaml.safe_load(open(lim_file))
    so100 = g('robot') == 'so100'
    rev3 = g('robot') in ('rev3', 'so100')
    bcfg = yaml.safe_load(open(os.path.join(bridge_share, 'config', 'bridge.yaml')))
    bp = bcfg['bridge']['ros__parameters']
    mission_over = {}
    if rev3:
        bp.update(gripper_gap_max=float(lim['grip_gap_max']), arm_max_fallback=float(lim['arm_max']),
                  lift_min=float(lim['lift_min']), lift_max=float(lim['lift_max']), vmax_lift=float(lim['lift_vmax']))
        for k_ in ('lift_accel', 'lift_steps_per_m'):     # lift8: TR8x8 screw constants
            if k_ in lim:
                bp['config'][k_] = float(lim[k_])
        # lateral aim: the item centre on the open-gap centre (fixed jaw) -> the mission's TCP x is shifted by it
        aim_dx = lim['grip_fixed_face_x'] + (lim['grip_gap_max'] / 2 if lim.get('aim', 'gap_centre') == 'gap_centre'
                                             else 0.010 + 0.025)
        mission_over = {'geometry.grip_max': float(lim['grip_gap_max']), 'geometry.arm_max': float(lim['arm_max']),
                        'geometry.lift_min': float(lim['lift_min']), 'geometry.lift_max': float(lim['lift_max']),
                        'geometry.tcp_x': round(-0.110 + aim_dx, 4), 'vmax.lift': float(lim['lift_vmax']),
                        'mission.insert': round(-float(lim['grasp_centre_beyond_tcp']), 4)}
        if so100:     # SO-100 module: TCP line = arm centreline x -0.110 (CAD y -110), no elbow-module aim / insert
            mission_over = {'geometry.arm_max': float(lim['arm_max']), 'geometry.lift_min': float(lim['lift_min']),
                            'geometry.lift_max': float(lim['lift_max']), 'vmax.lift': float(lim['lift_vmax']),
                            'geometry.tcp_x': -0.110, 'end_effector': 'so100'}
        if lim.get('elbow') and os.environ.get('E2E_STANDIN_ELBOW', '0') == '1' and not so100:
            mission_over['geometry.tcp_y0'] = round(-0.260 - float(lim['elbow']['L']), 4)
            mission_over['mission.tag_correction'] = [0.0, 0.0, float(lim['elbow']['drop'])]
    if fil_udp:
        # the native firmware's SimHal plant IS the hardware here: its servo / feedback curves are the fw CFG_SPEC
        # defaults (sim_hal.cpp), so the bridge's two-point gripper calibration (CONFIG 15-18) must be that plant's,
        # as it would be measured on the real servo. bridge.yaml carries different placeholders (1000-2000 us,
        # 500-2500 mV): with them the plant opened to 0.0905 of 0.107 m and every gripper move timed out.
        bp['config'].update(grip_us_open=2200.0, grip_us_closed=900.0, grip_fb_open_mV=1300.0, grip_fb_closed_mV=500.0)
    # mechanisms-pass scratch hook: extra mission / perception parameter overrides (json in env)
    import json as _j
    mission_over.update(_j.loads(os.environ.get('E2E_MISSION_OVER', '{}')))
    perc_over = _j.loads(os.environ.get('E2E_PERC_OVER', '{}'))
    bridge_yaml = os.path.join(out, 'bridge_e2e.yaml')
    with open(bridge_yaml, 'w') as f:
        f.write('# GENERATED by sim/e2e/e2e.launch.py from autocart_hw_bridge bridge.yaml + %s\n' % lim_file)
        yaml.safe_dump(bcfg, f, sort_keys=False)
    with open(os.path.join(out, 'interface_constants.json'), 'w') as f:
        import json
        json.dump(dict(limits=lim, bridge={k: bp[k] for k in ('gripper_gap_max', 'arm_max_fallback', 'lift_min',
                                                               'lift_max', 'vmax_lift')},
                       mission=mission_over, perception=perc_over, robot=g('robot')), f, indent=1)
    sim_env = {'LD_LIBRARY_PATH': '/usr/lib/x86_64-linux-gnu', 'E2E_LIMITS': lim_file, 'E2E_ROBOT': g('robot'),
               'E2E_PERSON': g('person'), 'E2E_PERT': g('pert')}
    so_port = port + '_so100'
    so_env = {}
    if so100:
        sim_env['E2E_SO100_PORT'] = so_port
        if os.environ.get('E2E_SO100_MJCF'):
            sim_env['E2E_SO100_MJCF'] = os.environ['E2E_SO100_MJCF']
        if os.environ.get('E2E_SO100_OVERLAY'):        # scratch overlay of autocart_so100 (the gap-aim fix variant)
            so_env['PYTHONPATH'] = os.environ['E2E_SO100_OVERLAY'] + ':' + os.environ.get('PYTHONPATH', '')
    if fil_udp:     # the native firmware owns the bridge's pty; the sim's own (unused) pty gets another name
        sim_env.update(E2E_FIL_PROGRAM=g('firmware_cmd'), E2E_FIL_PORT=port, E2E_FIL_LOG=os.path.join(out, 'fw.log'),
                       E2E_FIL_UDP=str(47000 + int(os.environ.get('ROS_DOMAIN_ID', '0'))))
    sim_cmd = ['python3', os.path.join(HERE, 'e2e_sim.py'), '--ros-args',
               '--params-file', os.path.join(simshare, 'config', 'sim.yaml'),
               '-p', 'world:=store_e2e', '-p', 'port:=' + (port + '_unused' if fil_udp else port),
               '-p', 'mode:=' + ('emulator' if fil_udp else g('mode')),
               '-p', 'stereo:=false', '-p', 'camera:=true', '-p', 'person_x:=%.2f' % px, '-p', 'person_y:=%.2f' % py,
               '-p', 'rtc_file:=' + os.path.join(out, 'fil_rtc.json'), '-p', 'arm_max:=%.4f' % float(lim['arm_max'])]
    if g('spawn'):
        x0, y0, yaw0 = (float(v) for v in g('spawn').split(','))
        sim_cmd += ['-p', 'x0:=%.4f' % x0, '-p', 'y0:=%.4f' % y0, '-p', 'yaw0:=%.4f' % yaw0]
    if g('firmware_cmd') and not fil_udp:
        sim_cmd += ['-p', 'firmware_cmd:=' + g('firmware_cmd'), '-p', 'firmware_feature_args:=false']
    actions = [
        inc(os.path.join(bringup, 'description.launch.py'), use_sim_time='true', tilt='false'),
        ExecuteProcess(cmd=sim_cmd, output='screen', name='autocart_sim', additional_env=sim_env),
        TimerAction(period=2.0, actions=[inc(os.path.join(bridge_share, 'launch', 'bridge.launch.py'), port=port,
                                             use_sim_time='true', bridge_config=bridge_yaml,
                                             scan_mask_config=os.path.join(
                                                 get_package_share_directory('autocart_bringup'), 'config',
                                                 'scan_mask.yaml'))]),
        TimerAction(period=3.0, actions=[inc(os.path.join(bringup, 'slam.launch.py'), mode=g('slam_mode'),
                                             map=g('map'), use_sim_time='true')]),
        TimerAction(period=5.0, actions=[inc(os.path.join(bringup, 'nav.launch.py'), use_sim_time='true')]),
        TimerAction(period=3.0, actions=[Node(
            package='autocart_perception', executable=exe, name=exe, output='screen',
            parameters=[os.path.join(perc_share, 'config', 'perception.yaml'),
                        {'use_sim_time': True, 'targets_file': targets, 'require_calibration': False}, perc_over])
            for exe in ('tof_align', 'speed_governor', 'tag_targets')]),
    ]
    if so100:
        import json as _js
        calib = os.path.join(out, 'so100_calib_e2e.json')
        stow = (0.0, 0.10, 0.0, 0.96, 0.0, 0.0)
        names = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
        _js.dump({'joints': {n: dict(id=k + 1, raw_A=2048.0, q_A=stow[k], sign=1, raw_min=0, raw_max=4095,
                                     scale_err_deg=0.0) for k, n in enumerate(names)},
                  'calibrated': True, 'date': 'e2e twin', 'note': 'twin bus: raw 2048 = stow contact pose',
                  'jig': {}, 'lerobot_range': {}}, open(calib, 'w'), indent=1)
        so_share = get_package_share_directory('autocart_so100')
        actions.append(TimerAction(period=4.0, actions=[Node(
            package='autocart_so100', executable='so100_driver', name='so100_driver', output='screen',
            respawn=True, respawn_delay=3.0, additional_env=so_env,
            parameters=[os.path.join(so_share, 'config', 'so100.yaml'),
                        {'fake': False, 'port': so_port, 'calib_file': calib, 'use_sim_time': True}])]))
    if g('mission') == 'true':
        actions.append(TimerAction(period=8.0, actions=[Node(
            package='autocart_mission', executable='mission', name='mission', output='screen', additional_env=so_env,
            parameters=[os.path.join(mission_share, 'config', 'mission.yaml'),
                        {'shelves_file': shelves, 'navigation': 'nav2', 'use_sim_time': True,
                         'web_port': int(g('web_port')),
                         'mission.pick_log_csv': os.path.join(out, 'picks.csv')}, mission_over])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('slam_mode', default_value='mapping'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('web_port', default_value='8090'),
        DeclareLaunchArgument('port', default_value='/tmp/autocart_esp32_e2e'),
        DeclareLaunchArgument('mode', default_value='emulator'),
        DeclareLaunchArgument('firmware_cmd', default_value=''),
        DeclareLaunchArgument('out', default_value='/tmp/autocart_e2e'),
        DeclareLaunchArgument('spawn', default_value='', description='x,y,yaw sim spawn (debug jobs, Monte Carlo)'),
        DeclareLaunchArgument('robot', default_value='rev3', choices=['rev3', 'rev2', 'so100']),
        DeclareLaunchArgument('limits', default_value='', description='interface constants (default limits.yaml)'),
        DeclareLaunchArgument('pert', default_value='', description='Monte Carlo perturbation json (e2e_run --seed)'),
        DeclareLaunchArgument('person', default_value='ideal', choices=['ideal', 'lag', 'off']),
        OpaqueFunction(function=_setup),
    ])

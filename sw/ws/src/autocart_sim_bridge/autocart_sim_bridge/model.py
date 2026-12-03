"""MJCF for the AutoCart sim, generated from the rev2 numbers (cad/src/spec.py converted to ROS with CONTRACT 2.1:
x_ros = Y/1000, y_ros = -X/1000, z_ros = Z/1000) and the CONTRACT 2.4 frame offsets.

Simplified collision geometry, but everything that matters for the sensors is at its CAD place: the mast, its foot
keep-out (mast foot hardware, brace, lift carriage at its low stop) and the basket stand in the lidar scan plane
(z = 0.185) and so produce the real blocked sectors; the lidar puck itself is in geom group 3, which the lidar rays
ignore. Geom groups: 0 world, 1 robot, 2 people (thermal sources), 3 lidar puck.
Robot geoms collide with the world but not with each other (contype 2 / conaffinity 1).
"""
from autocart_hw_bridge.constants_gen import C

ROBOT_DEFAULTS = dict(
    wheel_radius=0.045, wheel_y=0.190, axle_z=0.045,
    laser=(0.234, 0.0, 0.185), imu=(-0.038, 0.005, 0.120), cliff=(0.230, 0.0, 0.067),
    lift_origin=(-0.110, 0.125), arm_offset_y=-0.385, head=(-0.085, 0.165, 1.110),
    # E2E fix 2026-11-22: head pan axis, laser x and the camera mount now equal the xacro (head rev3.1: pan axis
    # (-0.085, 0.165, 1.110), camera at (0.0373, 0.030, 0.092) in head_pan_link, printed tilt -40 deg, C270 PORTRAIT
    # with image x = down). Before, the rendered image came from a different pose than the TF that perception uses.
    head_cam=(0.0373, 0.030, 0.092),
)


def _robot(x0, y0, yaw0, tilt_fitted=True, stereo_baseline=0.06, cam_fovy=34.7, head_tilt_fixed=-0.698):
    r = ROBOT_DEFAULTS
    E = C['elbow']
    lx, ly, lz = r['laser']
    ix, iy, iz = r['imu']
    cx, cy, cz = r['cliff']
    lfx, lfy = r['lift_origin']
    hx, hy, hz = r['head']
    cmx, cmy, cmz = r['head_cam']
    tilt_joint = ('<joint name="head_tilt_joint" type="hinge" axis="0 -1 0" range="-1.06 0.36" armature="0.005" '
                  'damping="0.05"/>' if tilt_fitted else '')
    b2 = stereo_baseline / 2
    # no tilt axis: the head is fixed at head_tilt_fixed (+ = look up, rotation about -y), like the xacro
    tilt_fixed_attr = '' if tilt_fitted else ' axisangle="0 -1 0 %.4f"' % head_tilt_fixed
    return f"""
    <body name="base_footprint" pos="{x0} {y0} 0" euler="0 0 {yaw0}">
      <freejoint name="base_free"/>
      <geom name="chassis" class="robot" type="box" pos="0.020 0 0.090" size="0.225 0.175 0.020" mass="6.5"/>
      <geom name="laptop" class="robot" type="box" pos="0.050 0.0 0.125" size="0.12 0.17 0.009" mass="1.95"/>
      <!-- swivel casters: frictionless (priority 1 so the floor's condim/friction do not override), soft contact
           (solref 0.03) standing in for frame/tyre compliance so the drive wheels keep most of the load -->
      <geom name="caster_f" class="caster" pos="0.160 0 0.025" size="0.025" mass="0.1"/>
      <geom name="caster_r" class="caster" pos="-0.160 0 0.025" size="0.025" mass="0.1"/>
      <geom name="mast" class="robot" type="box" pos="-0.110 0.165 0.610" size="0.010 0.020 0.500" mass="1.2"/>
      <geom name="mast_foot_keepout" class="robot" type="box" pos="-0.125 0.170 0.200" size="0.065 0.045 0.090"
            mass="0.4"/>
      <geom name="basket_floor" class="robot" type="box" pos="-0.110 -0.165 0.112" size="0.090 0.125 0.002"
            mass="0.1"/>
      <geom name="basket_wall_f" class="robot" type="box" pos="-0.022 -0.165 0.155" size="0.002 0.125 0.045"
            mass="0.05"/>
      <geom name="basket_wall_b" class="robot" type="box" pos="-0.198 -0.165 0.155" size="0.002 0.125 0.045"
            mass="0.05"/>
      <geom name="basket_wall_l" class="robot" type="box" pos="-0.110 -0.042 0.155" size="0.090 0.002 0.045"
            mass="0.05"/>
      <geom name="basket_wall_r" class="robot" type="box" pos="-0.110 -0.288 0.155" size="0.090 0.002 0.045"
            mass="0.05"/>
      <geom name="lidar_puck" class="robot" group="3" type="cylinder" pos="{lx} {ly} {lz - 0.012}"
            size="0.028 0.012" mass="0.1"/>
      <site name="laser" pos="{lx} {ly} {lz}"/>
      <site name="imu" pos="{ix} {iy} {iz}"/>
      <site name="cliff_tof" pos="{cx} {cy} {cz}" zaxis="0 0 -1"/>
      <body name="left_wheel_link" pos="0 {r['wheel_y']} {r['axle_z']}">
        <joint name="left_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" frictionloss="0.02" armature="0.02"/>
        <geom name="left_wheel" class="wheel" zaxis="0 1 0" size="{r['wheel_radius']} 0.005"/>
      </body>
      <body name="right_wheel_link" pos="0 {-r['wheel_y']} {r['axle_z']}">
        <joint name="right_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" frictionloss="0.02" armature="0.02"/>
        <geom name="right_wheel" class="wheel" zaxis="0 1 0" size="{r['wheel_radius']} 0.005"/>
      </body>
      <body name="lift_link" pos="{lfx} {lfy} 0" gravcomp="1">
        <joint name="lift_joint" type="slide" axis="0 0 1" range="0.290 1.005" damping="400" armature="5"/>
        <geom name="carriage" class="robot" type="box" pos="0 0.010 0" size="0.035 0.025 0.060" mass="0.9"/>
        <geom name="arm_fixed_stage" class="robot" type="box" pos="0 -0.165 0" size="0.010 0.165 0.010"
              mass="0.6"/>
        <body name="arm_link" pos="0 {r['arm_offset_y']} 0" gravcomp="1">
          <joint name="arm_joint" type="slide" axis="0 -1 0" range="-0.006 0.335" damping="60" armature="1"/>
          <geom name="arm_moving_stage" class="robot" type="box" pos="0 0.170 0.020" size="0.010 0.150 0.010"
                mass="0.45"/>
          <!-- ELBOW (PROTO 1.2, sw/constants.yaml): vertical axis {E['forearm']} m behind the TCP, gripper hung
               {E['tcp_drop']} m under the arm centreline; 0 = forearm along the reach, pi = back over the basket.
               SER0044 position servo: forcerange = hot stall 0.77 N*m (actuators section 6). -->
          <body name="forearm_link" pos="0 {E['forearm']} 0" gravcomp="1">
            <joint name="elbow_joint" type="hinge" axis="0 0 {E['axis_sign']}" range="-0.02 3.16" armature="0.002"
                   damping="0.05"/>
            <geom name="forearm" class="robot" type="box" pos="0 {-E['forearm'] / 2} {-E['tcp_drop'] / 2}"
                  size="0.010 {E['forearm'] / 2} 0.010" mass="0.06"/>
            <body name="gripper_mount" pos="0 {-E['forearm']} {-E['tcp_drop']}" gravcomp="1">
              <geom name="gripper_body" class="robot" type="box" pos="0 0.060 0" size="0.045 0.012 0.020"
                    mass="0.15"/>
              <site name="gripper_tcp" pos="0 0 0"/>
              <site name="gripper_tof" pos="0 0.040 0.025" xyaxes="-1 0 0 0 0 -1"/>
              <camera name="wrist_cam" pos="0 0.050 0.030" xyaxes="1 0 0 0 0 1" fovy="70"/>
              <body name="left_finger_link" pos="0 0 0" gravcomp="1">
                <joint name="left_finger_joint" type="slide" axis="1 0 0" range="0 0.038" damping="4"
                       armature="0.02"/>
                <geom name="left_finger" class="finger" pos="0.004 0.024 0" size="0.004 0.026 0.012"/>
              </body>
              <body name="right_finger_link" pos="0 0 0" gravcomp="1">
                <joint name="right_finger_joint" type="slide" axis="-1 0 0" range="0 0.038" damping="4"
                       armature="0.02"/>
                <geom name="right_finger" class="finger" pos="-0.004 0.024 0" size="0.004 0.026 0.012"/>
              </body>
            </body>
          </body>
        </body>
      </body>
      <body name="head_pan_link" pos="{hx} {hy} {hz}" euler="0 0 -1.5707963" gravcomp="1">
        <joint name="head_pan_joint" type="hinge" axis="0 0 1" range="-3.05 3.08" armature="0.01" damping="0.2"/>
        <geom name="head_base" class="robot" type="cylinder" pos="0 0 0.05" size="0.04 0.05" mass="0.3"/>
        <body name="head_tilt_link" pos="{cmx} {cmy} {cmz}" gravcomp="1"{tilt_fixed_attr}>
          {tilt_joint}
          <geom name="head_box" class="robot" type="box" pos="-0.032 0 0" size="0.025 0.04 0.03" mass="0.3"/>
          <!-- = head_camera_optical_frame (URDF: rpy 0 pi/2 0 in head_camera_link): image x = down, y = right -->
          <camera name="head_cam_left" pos="0 0 0" xyaxes="0 0 -1 0 -1 0" fovy="{cam_fovy}"/>
          <camera name="head_cam_right" pos="0 {-2 * b2} 0" xyaxes="0 0 -1 0 -1 0" fovy="{cam_fovy}"/>
          <site name="thermal" pos="0.020 0.093 -0.006" xyaxes="0 -1 0 0 0 -1"/>
        </body>
      </body>
    </body>"""


def _world():
    items = []
    k = 0
    for i, x in enumerate((-0.35, -0.15, 0.05, 0.20)):
        for z in (0.359, 0.859):
            k += 1
            rgba = ('0.85 0.25 0.2 1', '0.2 0.55 0.85 1', '0.95 0.75 0.2 1', '0.3 0.7 0.35 1')[i]
            items.append(f"""
    <body name="item{k}" pos="{x} -0.52 {z + 0.04}">
      <freejoint/>
      <geom type="box" size="0.025 0.025 0.04" mass="0.08" rgba="{rgba}" friction="1.0 0.01 0.001"/>
    </body>""")
    walls = []
    for name, pos, size in (('wall_n', '4 0 0.5', '0.05 4 0.5'), ('wall_s', '-4 0 0.5', '0.05 4 0.5'),
                            ('wall_e', '0 -4 0.5', '4 0.05 0.5'), ('wall_w', '0 4 0.5', '4 0.05 0.5'),
                            ('pillar', '2.0 -1.5 0.5', '0.15 0.15 0.5'), ('crate', '-1.5 1.8 0.25', '0.3 0.2 0.25')):
        walls.append(f'<geom name="{name}" type="box" pos="{pos}" size="{size}" rgba="0.75 0.75 0.72 1"/>')
    # Shelf: SHELF front_face_x=420 depth 300 y(-500,300) boards top 350 / 850 (18 mm) -> ROS y -0.42..-0.72
    shelf = """
    <body name="shelf" pos="0 0 0">
      <geom name="shelf_board_lo" type="box" pos="-0.10 -0.57 0.341" size="0.40 0.15 0.009" rgba="0.6 0.45 0.3 1"/>
      <geom name="shelf_board_hi" type="box" pos="-0.10 -0.57 0.841" size="0.40 0.15 0.009" rgba="0.6 0.45 0.3 1"/>
      <geom name="shelf_side_a" type="box" pos="-0.51 -0.57 0.5" size="0.009 0.15 0.5" rgba="0.6 0.45 0.3 1"/>
      <geom name="shelf_side_b" type="box" pos="0.31 -0.57 0.5" size="0.009 0.15 0.5" rgba="0.6 0.45 0.3 1"/>
      <geom name="shelf_back" type="box" pos="-0.10 -0.725 0.5" size="0.40 0.005 0.5" rgba="0.6 0.45 0.3 1"/>
    </body>"""
    person = """
    <body name="person" mocap="true" pos="1.5 1.5 0">
      <geom name="person_torso" type="capsule" group="2" fromto="0 0 0.35 0 0 1.35" size="0.18"
            rgba="0.85 0.65 0.55 1" contype="1" conaffinity="1"/>
      <geom name="person_head" type="sphere" group="2" pos="0 0 1.62" size="0.11" rgba="0.85 0.65 0.55 1"/>
      <geom name="person_leg_l" type="capsule" group="2" fromto="0 0.09 0 0 0.09 0.4" size="0.07"
            rgba="0.2 0.2 0.4 1"/>
      <geom name="person_leg_r" type="capsule" group="2" fromto="0 -0.09 0 0 -0.09 0.4" size="0.07"
            rgba="0.2 0.2 0.4 1"/>
    </body>"""
    return '\n    '.join(walls) + shelf + ''.join(items) + person


def build_mjcf(world='store_mock', x0=0.0, y0=0.0, yaw0=0.0, dt=0.002, tilt_fitted=True, stereo_baseline=0.06,
               cam_fovy=34.7, head_tilt_fixed=-0.698):
    """Initial joint values are set by SimWorld.reset (no keyframe: item free joints precede the robot)."""
    if world not in ('store_mock', 'empty'):
        raise ValueError('unknown world %s' % world)
    body = _world() if world == 'store_mock' else ''
    robot = _robot(x0, y0, yaw0, tilt_fitted, stereo_baseline, cam_fovy, head_tilt_fixed)
    return f"""<mujoco model="autocart_{world}">
  <compiler angle="radian" autolimits="true"/>
  <!-- E2E fix 2026-11-22: noslip_iterations - without it soft contacts let a gripped item creep down the pads
       (5 mm of a 10 mm lift-off) and fall out on the way to the basket -->
  <option timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="5" noslip_iterations="4"/>
  <visual>
    <global offwidth="1920" offheight="1080"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.6 0.6 0.6"/>
  </visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" width="512" height="512" rgb1="0.55 0.55 0.52"
             rgb2="0.45 0.45 0.43"/>
    <material name="floor" texture="grid" texrepeat="8 8"/>
  </asset>
  <default>
    <geom friction="0.9 0.01 0.001" solref="0.004 1"/>
    <default class="robot">
      <geom group="1" contype="2" conaffinity="1" rgba="0.3 0.32 0.36 1"/>
      <default class="wheel">
        <geom type="cylinder" mass="0.25" friction="1.2 0.02 0.001" rgba="0.1 0.1 0.1 1"/>
      </default>
      <default class="caster">
        <geom type="sphere" condim="1" priority="1" friction="0 0 0" solref="0.03 1" rgba="0.5 0.5 0.5 1"/>
      </default>
      <default class="finger">
        <!-- E2E fix 2026-11-22: condim 4 (torsional friction). A box pad touches a can in ONE point per finger, so
             with condim 3 the can pivoted about the finger-finger axis and swung out during the retract. Real
             rubber pads have a contact patch, i.e. torsional friction. -->
        <geom type="box" mass="0.02" condim="4" friction="1.5 0.03 0.001" rgba="0.9 0.5 0.1 1"/>
      </default>
    </default>
  </default>
  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" diffuse="0.6 0.6 0.6"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="floor"/>
    {body}
    {robot}
  </worldbody>
  <equality>
    <joint joint1="left_finger_joint" joint2="right_finger_joint" polycoef="0 1 0 0 0" solref="0.005 1"/>
  </equality>
  <actuator>
    <motor name="left_wheel_motor" joint="left_wheel_joint" ctrlrange="-6 6"/>
    <motor name="right_wheel_motor" joint="right_wheel_joint" ctrlrange="-6 6"/>
    <position name="lift_act" joint="lift_joint" kp="60000" forcerange="-400 400" ctrlrange="0.28 1.01"/>
    <position name="arm_act" joint="arm_joint" kp="8000" forcerange="-60 60" ctrlrange="-0.01 0.34"/>
    <position name="pan_act" joint="head_pan_joint" kp="40" forcerange="-2 2" ctrlrange="-3.1 3.1"/>
    <position name="elbow_act" joint="elbow_joint" kp="6" kv="0.15" forcerange="-0.77 0.77" ctrlrange="0 3.1416"/>
    {'<position name="tilt_act" joint="head_tilt_joint" kp="20" forcerange="-1.5 1.5" ctrlrange="-1.1 0.4"/>'
     if tilt_fitted else ''}
    <!-- E2E fix 2026-11-22: kp 300 -> 3000 N/m. The firmware/emulator hold a contact with a 3 mm squeeze
         (grip_hold_squeeze); at 300 N/m that was 0.45 N per finger and every 150 g item slid out on lift-off. A
         SER0044 at the finger reaches its stall force within ~2 mm, so 3000 N/m (4.5 N at the squeeze) is closer. -->
    <position name="grip_act" joint="left_finger_joint" kp="3000" forcerange="-12 12" ctrlrange="0 0.038"/>
  </actuator>
</mujoco>
"""


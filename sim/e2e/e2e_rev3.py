"""Rev3 robot for the e2e twin (replaces the rev2 inline robot of autocart_sim_bridge/model.py, which stays untouched).

What changes against the rev2 inline robot (numbers from sim/model/autocart.xml = cad/src/assembly.py, base G / mast
rev3b / arm REV4 / head rev3.1, and from sim/e2e/limits.yaml):
  * LIFT: TR8x8 lead screw (lead 8 mm, 4-start, NOT self-locking; 2026-11-23, sim/reports/lift_tr8x8.md), range
    0.290..0.985, thrust cap 170 N, NO gravcomp. Elec rev C8 (2026-11-23, DEFAULT): the lift TMC2209 VM is on the
    always-on bus, so on e-stop the lift actuator stays ON and HOLDS its last target (the lift stays homed); only the
    stage, gripper and elbow go limp. What-if E2E_LIFT_ESTOP_HOLD=0 (= the pre-C8 relay cutting the lift VM, or a power
    loss): k_lock = mu*sec(15 deg) / tan(lead angle) is 0.29-0.57 for the TR8x8 (< 1: back-drives); with
    E2E_LIFT_BRAKE=1 the rev C5 coil-short brake model (V-wheel drag 5 N + reflected rotor inertia J/(p^2 eta_b) +
    linear damping ke^2/R/(p^2 eta_b), sim/lift8/liftmodel.py constants) makes it creep ~1-2 mm/s; with
    E2E_LIFT_BRAKE=0 (rev C8 hardware) it falls (the TVS clamp, ~0.2 m/s, is not modelled here: sim/lift8/tvs_clamp.py).
    Switches (env):
      E2E_LIFT_LEAD_MM = 8 (TR8x8, default) | 2 (TR8x2 fallback: self-locking, frictionloss = k_lock * W, W = weight on
                         the nut, mu sampled per seed; k_lock > 1 holds)
      E2E_LIFT_ESTOP_HOLD = 1 (rev C8, default: lift powered through the e-stop, holds) | 0 (lift unpowered on e-stop)
      E2E_LIFT_BRAKE   = 0 (rev C8 default: no brake) | 1 (rev C5 coil-short brake model; only used with HOLD=0)
    Both are models (motor constants are estimates), not proofs: bench test T1 (brake creep, <= 3 mm/s at full load).
  * ARM: 500 mm spine (CAD spine box above the stage), range -0.003..0.342, belt force cap 8 N (TMC Vref), no
    gravcomp. Unpowered on e-stop (detent ~3 N through the 20T pulley).
  * GRIPPER: ONE FIXED jaw (inner face at x = grip_fixed_face_x from the TCP) + ONE driven jaw; gripper_joint = gap
    0..grip_gap_max (0.107). The fixed jaw does not centre the item: the mission must aim the item at the open-gap
    centre (or the fixed jaw hits it). Finger pads 20 mm tall (CAD), friction = pad_mu (sampled per seed).
    The joint names stay left_finger_joint / right_finger_joint (SimWorld API): right = fixed (equality-locked at 0),
    left = the whole gap (actuator gear 0.5, because SimWorld commands gap/2).
  * Base / mast / head / laser / camera stay = the xacro (E2E fix 3): perception's TF must match the render.
  * ELBOW (limits.yaml `elbow`): 180 deg yaw + 130 mm forearm hanging 60 mm under the carriage, carrying the gripper.
    No elbow joint exists in the URDF, bridge, firmware or mission yet, so the TWIN drives it from the mission phase
    (class Elbow: out for REACH..RETRACT, back over the basket otherwise) and the mission is told the elbow-out
    geometry through its parameters (geometry.tcp_y0 - L, tag_correction z + drop). A stand-in, not the real interface.
NOT modelled: the wrist camera (the sw stack still uses the gripper ToF, which rides on the forearm tip here).
"""
import math

import os

# lift screw switch (2026-11-23, sim/lift8/e2e_lift8 ported): E2E_LIFT_LEAD_MM = 8 (TR8x8, 4-start, back-drives,
# DEFAULT) | 2 (TR8x2 fallback, self-locking). E2E_LIFT_ESTOP_HOLD = 1 (default, elec rev C8): the lift stays powered on
# e-stop and holds. E2E_LIFT_BRAKE = 0 (default, rev C8: no brake) | 1 (rev C5 coil-short brake; matters only with HOLD=0).
LEAD_MM = float(os.environ.get('E2E_LIFT_LEAD_MM', '8'))
LIFT_BRAKE = os.environ.get('E2E_LIFT_BRAKE', '0') == '1'
LIFT_ESTOP_HOLD = os.environ.get('E2E_LIFT_ESTOP_HOLD', '1') == '1'
TAN_LEAD = LEAD_MM / 1000.0 / (math.pi * 0.007)   # pitch diameter ~7 mm: TR8x2 5.2 deg, TR8x8 20.0 deg
SEC_FLANK = 1.0 / math.cos(math.radians(15.0))


def backdrive(mu):
    """TR8x8 back-drive constants (sim/lift8/liftmodel.py): -> (eta_b, p, reflected rotor inertia kg,
    linear coil-short damping N s/m). eta_b <= 0 = self-locking."""
    p = LEAD_MM / 1000.0 / (2 * math.pi)
    lam = math.atan(TAN_LEAD)
    rho = math.atan(mu * SEC_FLANK)
    eta_b = math.tan(lam - rho) / math.tan(lam)
    if eta_b <= 0:
        return eta_b, p, 0.0, 0.0
    J, ke, R = 7.9e-6, 0.168, 1.75
    return eta_b, p, J / (p * p * eta_b), ke * ke / R / (p * p * eta_b)


def k_lock(mu):
    """Self-lock ratio: back-driving the nut needs this multiple of the axial load (> 1 holds, < 1 slips)."""
    return mu * SEC_FLANK / TAN_LEAD


def robot_xml(x0, y0, yaw0, lim, pert=None, cam_fovy=34.7, head_tilt_fixed=-0.698):
    p = pert or {}
    # the axle height follows the tyre radius (a smaller tyre lowers the chassis onto its casters). Keeping the axle at
    # 0.045 with a 2 % smaller tyre lifted the wheels 0.9 mm off the floor: they spun, the base slid, slam_toolbox
    # lost the robot (first Monte Carlo batch, seeds 1 and 5) - a harness bug, not a robot finding.
    wr = 0.045 * (1.0 + p.get('wheel_radius_err', 0.0))
    wy = 0.190 * (1.0 + p.get('track_err', 0.0))
    wheel_mu = p.get('wheel_mu', 1.2)
    pad_mu = p.get('pad_mu', 1.0)
    ff = lim['grip_fixed_face_x']
    gmax = lim['grip_gap_max']
    # the sensor that ALIGN centres on sits on the open-gap centre line (see limits.yaml `aim`)
    tof_x = ff + gmax / 2.0 if lim.get('aim', 'gap_centre') == 'gap_centre' else ff + 0.010 + 0.025
    lx, ly, lz = 0.234, 0.0, 0.185
    el = lim.get('elbow')
    if el:
        # ELBOW stand-in (spec ELBOW): vertical axis on the carriage tip, forearm L hanging `drop` below the carriage
        # (elbow_sweep.py: 0.05-0.07 m clears carrier / spine / bin over the whole lift x arm x 0-180 deg grid).
        # theta 0 = forearm out to the shelf, pi = back over the basket. The gripper (palm, jaws, TCP, ToF) rides on
        # the forearm tip body `gripper_link`.
        L, dz = float(el['L']), float(el['drop'])
        elbow_open = (f'<body name="forearm" pos="0 0 {-dz:.4f}"><joint name="elbow_joint" type="hinge" axis="0 0 -1" '
                      f'range="-0.02 3.16" damping="0.05" armature="0.002"/>'
                      f'<geom name="forearm_bar" class="robot" type="box" pos="0 {-(L - 0.010) / 2 + 0.005:.4f} 0.010" '
                      f'size="0.010 {(L + 0.010) / 2:.4f} 0.010" mass="0.12"/>'
                      f'<geom name="elbow_block" class="robot" type="cylinder" pos="0 0 0.025" size="0.022 0.025" '
                      f'mass="0.05"/><body name="gripper_link" pos="0 {-L:.4f} 0">')
        elbow_close = '</body></body>'
    else:
        elbow_open = elbow_close = ''
    return f"""
    <body name="base_footprint" pos="{x0} {y0} 0" euler="0 0 {yaw0}">
      <freejoint name="base_free"/>
      <geom name="chassis" class="robot" type="box" pos="0.020 0 0.090" size="0.225 0.175 0.020" mass="6.5"/>
      <geom name="laptop" class="robot" type="box" pos="0.050 0.0 0.125" size="0.12 0.17 0.009" mass="1.95"/>
      <geom name="caster_f" class="caster" pos="0.160 0 0.025" size="0.025" mass="0.1"/>
      <geom name="caster_r" class="caster" pos="-0.160 0 0.025" size="0.025" mass="0.1"/>
      <geom name="mast" class="robot" type="box" pos="-0.110 0.165 0.610" size="0.010 0.020 0.500" mass="1.2"/>
      <geom name="mast_foot_keepout" class="robot" type="box" pos="-0.125 0.170 0.200" size="0.065 0.045 0.090"
            mass="0.4"/>
      <!-- basket = the printed CAD storage_bin (autocart.xml: x -0.206..-0.030, y -0.082..-0.328), mechanisms rev B -->
      <geom name="basket_floor" class="robot" type="box" pos="-0.118 -0.205 0.112" size="0.088 0.123 0.002" mass="0.1"/>
      <geom name="basket_wall_f" class="robot" type="box" pos="-0.030 -0.205 0.155" size="0.002 0.123 0.045" mass="0.05"/>
      <geom name="basket_wall_b" class="robot" type="box" pos="-0.206 -0.205 0.155" size="0.002 0.123 0.045" mass="0.05"/>
      <geom name="basket_wall_l" class="robot" type="box" pos="-0.118 -0.082 0.155" size="0.088 0.002 0.045" mass="0.05"/>
      <geom name="basket_wall_r" class="robot" type="box" pos="-0.118 -0.328 0.155" size="0.088 0.002 0.045" mass="0.05"/>
      <geom name="lidar_puck" class="robot" group="3" type="cylinder" pos="{lx} {ly} {lz - 0.012}" size="0.028 0.012"
            mass="0.1"/>
      <site name="laser" pos="{lx} {ly} {lz}"/>
      <site name="imu" pos="-0.038 0.005 0.120"/>
      <site name="cliff_tof" pos="0.230 0.0 0.067" zaxis="0 0 -1"/>
      <body name="left_wheel_link" pos="0 {wy} {wr:.5f}">
        <joint name="left_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" frictionloss="0.02" armature="0.02"/>
        <geom name="left_wheel" class="wheel" zaxis="0 1 0" size="{wr} 0.005" friction="{wheel_mu} 0.02 0.001"/>
      </body>
      <body name="right_wheel_link" pos="0 {-wy} {wr:.5f}">
        <joint name="right_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" frictionloss="0.02" armature="0.02"/>
        <geom name="right_wheel" class="wheel" zaxis="0 1 0" size="{wr} 0.005" friction="{wheel_mu} 0.02 0.001"/>
      </body>
      <body name="lift_link" pos="-0.110 0.125 0">
        <joint name="lift_joint" type="slide" axis="0 0 1" range="0.290 0.985" damping="400" armature="5"
               frictionloss="1"/>
        <geom name="carriage" class="robot" type="box" pos="-0.011 -0.0295 0.015" size="0.057 0.0705 0.103" mass="0.9"/>
        <geom name="arm_spine" class="robot" type="box" pos="0.01625 -0.2685 0.095" size="0.03225 0.2635 0.023"
              mass="0.55"/>
        <body name="arm_link" pos="0 -0.385 0">
          <joint name="arm_joint" type="slide" axis="0 -1 0" range="-0.003 0.342" damping="5" armature="0.13"/>
          <geom name="arm_moving_stage" class="robot" type="box" pos="0.002 0.2176 0.0735" size="0.04 0.1516 0.0465"
                mass="0.35"/>
          {elbow_open}
          <geom name="gripper_body" class="robot" type="box" pos="0.0095 0.052 0.0268" size="0.0495 0.054 0.0398"
                mass="0.2"/>
          <site name="gripper_tcp" pos="0 0 0"/>
          <site name="grasp_centre" pos="0 -{lim['grasp_centre_beyond_tcp']} 0"/>
          <site name="gripper_tof" pos="{tof_x:.4f} 0.040 0.025" xyaxes="-1 0 0 0 0 -1"/>
          <body name="right_finger_link" pos="0 0 0">
            <joint name="right_finger_joint" type="slide" axis="1 0 0" range="-0.001 0.001" damping="4" armature="0.02"/>
            <geom name="right_finger" class="finger" pos="{ff - 0.0075:.4f} -0.0185 0.0056" size="0.0075 0.0335 0.0156"
                  friction="{pad_mu} 0.03 0.001"/>
          </body>
          <body name="left_finger_link" pos="{ff + 0.010:.4f} 0 0">
            <joint name="left_finger_joint" type="slide" axis="1 0 0" range="0 {gmax}" damping="2" armature="0.05"/>
            <geom name="left_finger" class="finger" pos="0 -0.0325 0" size="0.010 0.0475 0.010"
                  friction="{pad_mu} 0.03 0.001"/>
          </body>
          {elbow_close}
        </body>
      </body>
      <body name="head_pan_link" pos="-0.085 0.165 1.110" euler="0 0 -1.5707963" gravcomp="1">
        <joint name="head_pan_joint" type="hinge" axis="0 0 1" range="-3.05 3.08" armature="0.01" damping="0.2"/>
        <geom name="head_base" class="robot" type="cylinder" pos="0 0 0.05" size="0.04 0.05" mass="0.3"/>
        <body name="head_tilt_link" pos="0.0373 0.030 0.092" gravcomp="1" axisangle="0 -1 0 {head_tilt_fixed:.4f}">
          <geom name="head_box" class="robot" type="box" pos="-0.032 0 0" size="0.025 0.04 0.03" mass="0.3"/>
          <camera name="head_cam_left" pos="0 0 0" xyaxes="0 0 -1 0 -1 0" fovy="{cam_fovy}"/>
          <camera name="head_cam_right" pos="0 -0.06 0" xyaxes="0 0 -1 0 -1 0" fovy="{cam_fovy}"/>
          <site name="thermal" pos="0.020 0.093 -0.006" xyaxes="0 -1 0 0 0 -1"/>
        </body>
      </body>
    </body>"""


def patch_mjcf(xml, x0, y0, yaw0, lim, pert, cam_fovy):
    """Swap the robot body, the finger equality and the lift / arm / gripper actuators in model.build_mjcf output."""
    a = xml.index('<body name="base_footprint"')
    b = xml.index('</worldbody>')
    xml = xml[:a] + robot_xml(x0, y0, yaw0, lim, pert, cam_fovy).strip() + '\n  ' + xml[b:]
    old_eq = '<joint joint1="left_finger_joint" joint2="right_finger_joint" polycoef="0 1 0 0 0" solref="0.005 1"/>'
    assert old_eq in xml
    xml = xml.replace(old_eq, '<joint joint1="right_finger_joint" polycoef="0 0 0 0 0" solref="0.005 1"/>')
    reps = [
        ('<position name="lift_act" joint="lift_joint" kp="60000" forcerange="-400 400" ctrlrange="0.28 1.01"/>',
         '<position name="lift_act" joint="lift_joint" kp="60000" forcerange="-170 170" ctrlrange="0.28 1.01"/>'),
        ('<position name="arm_act" joint="arm_joint" kp="8000" forcerange="-60 60" ctrlrange="-0.01 0.34"/>',
         '<position name="arm_act" joint="arm_joint" kp="8000" kv="40" forcerange="-8 8" ctrlrange="-0.01 0.34"/>'),
        ('<position name="grip_act" joint="left_finger_joint" kp="3000" forcerange="-12 12" ctrlrange="0 0.038"/>',
         # gear 0.5: SimWorld commands gap/2; joint stiffness kp*gear^2 = 3000 N/m, joint force cap 18 N (CAD SER0044)
         '<position name="grip_act" joint="left_finger_joint" gear="0.5" kp="12000" forcerange="-36 36" '
         'ctrlrange="0 %.4f"/>' % (lim['grip_gap_max'] / 2)),
    ]
    for o, n in reps:
        assert o in xml, o
        xml = xml.replace(o, n)
    # mechanisms pass: the stack model already has elbow_act (SER0044, 0.77 N*m) driven by the real mission/emulator
    return xml


class Elbow:
    """Drives the elbow stand-in from the mission phase (no elbow in URDF / bridge / firmware / mission yet):
    0 (out to the shelf) from LIFT to RETRACT, pi (over the basket) otherwise. The flip back happens in LOWER, after
    RETRACT has pulled the arm in. Rate-limited to `vmax` rad/s (servo speed with load).
    Flipping out only at REACH was too late: with the forearm the pre-grasp reach is ~0.03 m, REACH ends in ~0.5 s,
    and ALIGN read the gripper ToF while the forearm was still swinging (a 29 mm 'lateral error' that sent the base
    the wrong way). A real elbow needs the mission to WAIT for it (the MG90S has no position feedback: fixed wait or
    an end-stop switch)."""
    OUT_PHASES = ('LIFT', 'REACH', 'ALIGN', 'GRIP', 'VERIFY', 'RETRACT')

    def __init__(self, world, vmax=3.0, min_lift=0.0):
        import mujoco
        m = world.m
        self.w = world
        self.aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'elbow_act')
        self.q = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'elbow_joint')]
        self.vmax = vmax
        self.target = math.pi
        self.cmd = math.pi
        world.d.qpos[self.q] = math.pi
        self.phase = ''
        self.flips = 0
        # swing OUT only with the lift at least this high (gripper above the items piled in the basket); 0 = off.
        # Mission change request (d): the default run swings at drop_lift and knocks items out of the basket.
        self.min_lift = min_lift

    def set_phase(self, phase):
        tgt = 0.0 if phase in self.OUT_PHASES else math.pi
        if tgt == 0.0 and self.target != 0.0 and self.w.q('lift_joint') < self.min_lift:
            tgt = math.pi
        if tgt != self.target:
            self.flips += 1
        self.target = tgt
        self.phase = phase

    def update(self, dt):
        step = self.vmax * dt
        self.cmd += max(-step, min(step, self.target - self.cmd))
        self.w.d.ctrl[self.aid] = self.cmd

    def angle(self):
        return float(self.w.d.qpos[self.q])


class Rev3Power:
    """E-stop (elec rev C8): the relay cuts the stage stepper and the servo 5 V: arm (stage) and gripper go limp, the arm
    held by the stepper detent. The LIFT stays powered and holds its last target (E2E_LIFT_ESTOP_HOLD=1, default). With
    HOLD=0 the lift goes limp too and is held by the TR8x2 self-lock (frictionloss), the rev C5 brake model
    (E2E_LIFT_BRAKE=1) or nothing (falls)."""

    def __init__(self, world, mu_screw, log=print):
        import mujoco
        self.w, self.mujoco, self.log = world, mujoco, log
        m = world.m
        self.aid = {n: world.act[n] for n in ('lift_act', 'arm_act', 'grip_act')}
        eid = mujoco.mj_name2id(world.m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'elbow_act')
        if eid >= 0:
            self.aid['elbow_act'] = eid
        self.gain = {n: (m.actuator_gainprm[i].copy(), m.actuator_biasprm[i].copy()) for n, i in self.aid.items()}
        self.dof_lift = world.jv['lift_joint']
        self.dof_arm = world.jv['arm_joint']
        self.fl0 = (m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm])
        self.dam0 = (m.dof_damping[self.dof_lift], m.dof_armature[self.dof_lift])
        lift_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'lift_link')
        self.lift_mass = float(m.body_subtreemass[lift_body])
        self.mu = mu_screw
        self.k = k_lock(mu_screw)
        self.cut = False
        self.events = []

    def update(self):
        """Call before every mj_step (under the sim lock)."""
        w, m = self.w, self.w.m
        if w.estop and not self.cut:
            self.cut = True
            for n, i in self.aid.items():
                if n == 'lift_act' and LIFT_ESTOP_HOLD:
                    continue                            # rev C8: lift VM on the always-on bus: it holds
                m.actuator_gainprm[i][:] = 0
                m.actuator_biasprm[i][:] = 0
            # weight on the nut now = subtree mass incl. anything in the gripper (contacts are not in subtreemass:
            # add 0.5 kg payload as the worst case of LOAD_REQ)
            W = (self.lift_mass + 0.5) * 9.81
            if LIFT_ESTOP_HOLD:
                how = 'lift powered (rev C8, always-on bus): holding its target'
            elif self.k >= 1.0:   # TR8x2 fallback: self-locking screw
                m.dof_frictionloss[self.dof_lift] = self.k * W
                how = 'self-lock holds %.0f N' % (self.k * W)
            else:               # TR8x8: back-drives; V-wheel drag + rotor inertia (+ coil-short brake damping)
                eta_b, p, m_ref, c_brk = backdrive(self.mu)
                m.dof_frictionloss[self.dof_lift] = 5.0
                m.dof_armature[self.dof_lift] = m_ref
                m.dof_damping[self.dof_lift] = c_brk if LIFT_BRAKE else 0.0
                how = ('coil-short brake %.0f N s/m, eta_b %.2f -> creeps' % (c_brk, eta_b) if LIFT_BRAKE
                       else 'NO brake (E2E_LIFT_BRAKE=0) -> falls')
            m.dof_frictionloss[self.dof_arm] = 3.0
            self.events.append(dict(t=w.d.time, ev='cut', W=round(W, 1), k_lock=round(self.k, 2), lead_mm=LEAD_MM,
                                    brake=LIFT_BRAKE, lift_hold=LIFT_ESTOP_HOLD, hold=how))
            self.log('rev3 power: E-STOP -> arm/grip limp, lead %.0f mm k_lock=%.2f (mu %.3f): %s, %.0f N load'
                     % (LEAD_MM, self.k, self.mu, how, W))
        elif not w.estop and self.cut:
            self.cut = False
            for n, i in self.aid.items():
                g, b = self.gain[n]
                m.actuator_gainprm[i][:] = g
                m.actuator_biasprm[i][:] = b
            m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm] = self.fl0
            m.dof_damping[self.dof_lift], m.dof_armature[self.dof_lift] = self.dam0
            # (a lift that drifted while limp is driven back to the emulator's step count on re-power: the real
            # firmware would instead believe the old position; the drift check in e2e_run catches either case)
            self.events.append(dict(t=w.d.time, ev='repower'))
            self.log('rev3 power: e-stop released -> actuators re-powered at their current positions')

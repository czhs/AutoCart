"""Robot interface used by the scenarios: finds the contract joints/actuators inside the attached robot (prefix robot/),
classifies each actuator (position / velocity / torque) and drives it, so it works unchanged for the placeholder and
for the integration-stage autocart.xml.

Contract joint names (sw/CONTRACT.md 2.2): left_wheel_joint, right_wheel_joint, lift_joint, arm_joint, head_pan_joint,
gripper_joint (optional: head_tilt_joint). Sites: laser, gripper_tcp.
"""
import json
import math
import os

import mujoco
import numpy as np

from loader import PREFIX

JOINTS = ("left_wheel_joint", "right_wheel_joint", "lift_joint", "arm_joint", "head_pan_joint", "gripper_joint",
          "head_tilt_joint")
# CONTRACT 2.2 default vmax (lift 0.012 m/s default, 0.020 firmware cap); per-instance copy in Robot.vmax
VMAX_DEFAULT = dict(lift_joint=0.012, arm_joint=0.100, head_pan_joint=1.57, gripper_joint=0.10, head_tilt_joint=1.0)
VMAX_CAP = dict(lift_joint=0.020, arm_joint=0.100)
# setpoint acceleration limits (elec rev C2: lift accel 50 mm/s^2; others ESTIMATE). Without them a position servo on
# the lift's 53 kg reflected rotor inertia sees a fictitious force spike at every start.
AMAX_DEFAULT = dict(lift_joint=0.050, arm_joint=0.5, head_pan_joint=6.0, gripper_joint=1.0, head_tilt_joint=6.0)
HERE = os.path.dirname(os.path.abspath(__file__))


def derate(table, rpm):
    """Linear interpolation in a [[rpm, factor], ...] table (clamped at the ends)."""
    if not table:
        return 1.0
    if rpm <= table[0][0]:
        return table[0][1]
    for (r0, f0), (r1, f1) in zip(table, table[1:]):
        if rpm <= r1:
            return f0 + (f1 - f0) * (rpm - r0) / (r1 - r0)
    return table[-1][1]


def _name(m, objtype, i):
    return mujoco.mj_id2name(m, objtype, i) or ""


class Robot:
    def __init__(self, m, d, root_name):
        self.m, self.d = m, d
        self.root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, root_name)
        assert self.root > 0, root_name
        self.free_dof = int(m.jnt_dofadr[m.body_jntadr[self.root]])   # the root's free joint (first joint)
        self.robot_bodies = {b for b in range(m.nbody) if m.body_rootid[b] == self.root}
        self.jid, self.act, self.kind = {}, {}, {}
        for jn in JOINTS:
            j = self._find(mujoco.mjtObj.mjOBJ_JOINT, m.njnt, jn)
            if j < 0:
                continue
            self.jid[jn] = j
            for a in range(m.nu):
                if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and m.actuator_trnid[a, 0] == j:
                    self.act[jn] = a
                    self.kind[jn] = self._classify(a)
                    break
        self.missing = [j for j in JOINTS[:6] if j not in self.jid]
        # start every robot joint inside its range (a slide joint at q=0 below its lower limit would explode)
        for j in range(m.njnt):
            if m.body_rootid[m.jnt_bodyid[j]] == self.root and m.jnt_limited[j] and m.jnt_type[j] in (
                    mujoco.mjtJoint.mjJNT_SLIDE, mujoco.mjtJoint.mjJNT_HINGE):
                a = m.jnt_qposadr[j]
                d.qpos[a] = min(m.jnt_range[j, 1], max(m.jnt_range[j, 0], d.qpos[a]))
        mujoco.mj_forward(m, d)
        self.unactuated = [j for j in self.jid if j not in self.act]
        self.site = {s: self._find(mujoco.mjtObj.mjOBJ_SITE, m.nsite, s) for s in ("laser", "gripper_tcp", "imu", "grasp_centre")}
        # wheel geometry from the model
        self.wheel_r, self.track = 0.045, 0.38
        if "left_wheel_joint" in self.jid and "right_wheel_joint" in self.jid:
            bl = m.jnt_bodyid[self.jid["left_wheel_joint"]]
            br = m.jnt_bodyid[self.jid["right_wheel_joint"]]
            mujoco.mj_kinematics(m, d)
            R = d.xmat[self.root].reshape(3, 3)
            pl = R.T @ (d.xpos[bl] - d.xpos[self.root])
            pr = R.T @ (d.xpos[br] - d.xpos[self.root])
            self.track = float(abs(pl[1] - pr[1]))
            rs = [m.geom_size[g, 0] for g in range(m.ngeom) if m.geom_bodyid[g] == bl and
                  m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_SPHERE,
                                     mujoco.mjtGeom.mjGEOM_ELLIPSOID)]
            rs += [m.geom_rbound[g] for g in range(m.ngeom) if m.geom_bodyid[g] == bl and
                   m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_contype[g] | m.geom_conaffinity[g]]
            if rs:
                self.wheel_r = float(max(rs))
        # command state
        self.v_ref = self.w_ref = 0.0          # requested
        self.v_cmd = self.w_cmd = 0.0          # after accel limits
        self.a_lin, self.a_ang = 0.5, 2.0      # m/s^2, rad/s^2 (CONTRACT-ish defaults)
        self.wheel_brake_torque = None
        self.wheel_int = {"left_wheel_joint": 0.0, "right_wheel_joint": 0.0}
        self.kp_w, self.ki_w = 1.5, 15.0
        self.setpoint, self.target = {}, {}
        for jn in ("lift_joint", "arm_joint", "head_pan_joint", "gripper_joint", "head_tilt_joint"):
            if jn in self.jid:
                q = float(d.qpos[m.jnt_qposadr[self.jid[jn]]])
                self.setpoint[jn] = self.target[jn] = q
        self.payload_kg = 0.0
        self.push_N = np.zeros(3)              # extra world-frame force at the TCP (shelf_push)
        self.vmax = dict(VMAX_DEFAULT)
        self.amax = dict(AMAX_DEFAULT)
        self.sp_vel = {}
        self.estop_mode = None
        # stepper stall model (motors.json): force cap = speed-derated available thrust; lost steps when saturated
        with open(os.path.join(HERE, "motors.json")) as fh:
            self.mot = json.load(fh)
        self.stepper_eff_key = "eff"           # 'eff_crash' for the hard-stop crash scenarios (higher thrust)
        self.stall = {}                        # jn -> dict(t, lost_m)
        self.rigid_axes = set()                # axes held rigid by a test fixture (shelf_push measures the robot)
        # 'locked' e-stop: wheel joint damping (N*m*s/rad). 5 already gives > 40 N*m at cruise speed, i.e. far more than
        # the ~2-3 N*m traction limit, so the wheel stops in a few ms and skids; much larger values blow up numerically.
        self.lock_damping = 5.0
        self.sat_t = {}
        self.f_avail = {}
        self.t = 0.0

    # ------------------------------------------------------------------ discovery helpers
    def _find(self, objtype, n, short):
        i = mujoco.mj_name2id(self.m, objtype, PREFIX + short)
        if i >= 0:
            return i
        for k in range(n):                       # tolerate an extra namespace in the integration MJCF
            if _name(self.m, objtype, k).endswith("/" + short):
                return k
        return -1

    def _classify(self, a):
        m = self.m
        if m.actuator_biastype[a] == mujoco.mjtBias.mjBIAS_AFFINE:
            if m.actuator_biasprm[a, 1] < 0:
                return "position"
            if m.actuator_biasprm[a, 2] < 0:
                return "velocity"
        return "torque"

    def describe(self):
        return dict(joints={j: dict(actuator=_name(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, self.act[j]) if j in self.act
                                    else None, kind=self.kind.get(j)) for j in self.jid},
                    missing_joints=self.missing, unactuated=self.unactuated, wheel_radius=self.wheel_r,
                    track=self.track, sites={k: v >= 0 for k, v in self.site.items()},
                    mass_kg=float(self.m.body_subtreemass[self.root]))

    # ------------------------------------------------------------------ state
    def q(self, jn):
        return float(self.d.qpos[self.m.jnt_qposadr[self.jid[jn]]])

    def qd(self, jn):
        return float(self.d.qvel[self.m.jnt_dofadr[self.jid[jn]]])

    def pose2d(self):
        p = self.d.xpos[self.root]
        R = self.d.xmat[self.root].reshape(3, 3)
        return float(p[0]), float(p[1]), float(math.atan2(R[1, 0], R[0, 0]))

    def tilt_deg(self):
        return float(math.degrees(math.acos(max(-1.0, min(1.0, self.d.xmat[self.root][8])))))

    def body_vel(self):
        """Forward speed (m/s) and yaw rate in the base frame."""
        R = self.d.xmat[self.root].reshape(3, 3)
        qv = self.d.qvel[self.free_dof:self.free_dof + 6]          # free joint: world linear, local angular
        return float((R.T @ qv[:3])[0]), float(qv[5])

    # ------------------------------------------------------------------ commands
    def set_initial_joints(self, **q):
        for jn, val in q.items():
            if jn in self.jid:
                self.d.qpos[self.m.jnt_qposadr[self.jid[jn]]] = val
                self.setpoint[jn] = self.target[jn] = val
        mujoco.mj_forward(self.m, self.d)

    def cmd_vel(self, v, w=0.0):
        self.v_ref, self.w_ref = v, w
        self.wheel_brake_torque = None

    def hard_stop(self):
        """E-stop-like: zero velocity reference immediately (no ramp); the wheel loop brakes at the torque limit."""
        self.v_ref = self.w_ref = self.v_cmd = self.w_cmd = 0.0

    def move_joint(self, jn, target, vmax=None):
        if jn in self.jid:
            self.target[jn] = target
            if vmax:
                self.vmax[jn] = vmax

    def joint_range(self, jn):
        j = self.jid[jn]
        return float(self.m.jnt_range[j, 0]), float(self.m.jnt_range[j, 1])

    def estop(self, mode):
        """Real e-stop behaviours (the mushroom opens the relay, CONTRACT/elec rev C2):
        'active'    : firmware zero-velocity with active braking at ILIM (the old 'hard_stop'; NOT what the relay does)
        'power_cut' : VM cut - DRV8871 outputs off, wheels COAST against gearbox drag (frictionloss 0.3 N*m at the
                      wheel, ESTIMATE); lift holds (Tr8x2 self-locks); arm stepper unpowered (free, 1 N drag); pan/grip hold
        'locked'    : worst case for tipping - both 131:1 gearboxes lock (wheel joints heavily damped -> wheels skid)"""
        m = self.m
        self.estop_mode = mode
        self.v_ref = self.w_ref = self.v_cmd = self.w_cmd = 0.0
        if mode == "active":
            return
        for jn in ("left_wheel_joint", "right_wheel_joint"):
            if jn in self.jid:
                dof = m.jnt_dofadr[self.jid[jn]]
                if mode == "power_cut":
                    m.dof_frictionloss[dof] = 0.3
                else:
                    m.dof_damping[dof] = self.lock_damping
        for jn in list(self.target):
            if jn == "arm_joint" and jn in self.act:
                a = self.act[jn]
                m.actuator_gainprm[a, 0] = 0.0
                m.actuator_biasprm[a, 1] = m.actuator_biasprm[a, 2] = 0.0
                m.dof_frictionloss[m.jnt_dofadr[self.jid[jn]]] = 1.0
            else:
                self.target[jn] = self.setpoint[jn] = self.q(jn)

    def commanded_moving(self, jn):
        return jn in self.target and abs(self.target[jn] - self.setpoint[jn]) > 1e-6

    def at_target(self, jn, tol=2e-3):
        return jn not in self.jid or abs(self.q(jn) - self.target[jn]) < tol

    def _stepper_limits(self, dt):
        """Clamp each stepper's position-servo force to the thrust the motor can give at its current speed; a
        saturated axis that lags > 0.5 mm for > 20 ms has LOST STEPS: from then on it only makes 10 % of that thrust
        (a desynchronised stepper buzzes) and the loss is recorded."""
        m = self.m
        for jn, s in self.mot.get("steppers", {}).items():
            if jn not in self.act or self.kind.get(jn) != "position" or self.estop_mode not in (None, "active"):
                continue
            a = self.act[jn]
            if jn in self.rigid_axes:
                m.actuator_forcerange[a] = (-1e4, 1e4)
                continue
            v = abs(self.qd(jn))
            if s["transmission"] == "screw":
                rpm = v / s["lead_m"] * 60.0
                ratio = 2 * math.pi * s.get(self.stepper_eff_key, s["eff"]) / s["lead_m"]
            else:
                rpm = v / (2 * math.pi * s["pulley_r_m"]) * 60.0
                ratio = s.get(self.stepper_eff_key, s["eff"]) / s["pulley_r_m"]
            moving = self.commanded_moving(jn)
            ia = s["run_A"] if moving else s["hold_A"]
            T = s["hold_Nm_at_rated"] * ia / s["rated_A"] * derate(s.get("torque_derate_vs_rpm"), rpm)
            F = T * ratio
            cap = s.get("force_cap_crash_N" if self.stepper_eff_key == "eff_crash" else "force_cap_N")
            if cap:
                F = min(F, cap)
            if jn in self.stall:
                F *= 0.1
            self.f_avail[jn] = F
            m.actuator_forcerange[a] = (-F, F)
            sat = abs(float(self.d.actuator_force[a])) >= 0.98 * F
            lag = abs(self.setpoint[jn] - self.q(jn))
            self.sat_t[jn] = (self.sat_t.get(jn, 0.0) + dt) if (sat and lag > 5e-4) else 0.0
            if self.sat_t[jn] > 0.02 and jn not in self.stall:
                self.stall[jn] = dict(t=round(self.t, 3), q=round(self.q(jn), 4), setpoint=round(self.setpoint[jn], 4))
            if jn in self.stall:
                st = self.stall[jn]
                if s.get("self_locking"):
                    # a stalled lead screw does not back-drive: the carriage stays where it stopped and the firmware's
                    # step count is wrong by the lag at the stall (it would keep stepping; we stop the setpoint here)
                    if "lost_m" not in st:
                        st["lost_m"] = round(self.setpoint[jn] - self.q(jn), 4)
                        st["target_was"] = round(self.target[jn], 4)
                    self.setpoint[jn] = self.target[jn] = self.q(jn)
                    self.sp_vel[jn] = 0.0
                else:
                    st["lost_m"] = round(self.setpoint[jn] - self.q(jn), 4)

    def apply(self, dt):
        m, d = self.m, self.d
        self.t += dt
        self._stepper_limits(dt)
        # base: accel-limited cmd -> wheel speed refs
        def ramp(cur, ref, a):
            return cur + max(-a * dt, min(a * dt, ref - cur))
        self.v_cmd = ramp(self.v_cmd, self.v_ref, self.a_lin)
        self.w_cmd = ramp(self.w_cmd, self.w_ref, self.a_ang)
        wl = (self.v_cmd - self.w_cmd * self.track / 2) / self.wheel_r
        wr = (self.v_cmd + self.w_cmd * self.track / 2) / self.wheel_r
        for jn, wref in (("left_wheel_joint", wl), ("right_wheel_joint", wr)):
            if jn not in self.act:
                continue
            a = self.act[jn]
            if self.estop_mode in ("power_cut", "locked"):
                d.ctrl[a] = 0.0                                   # relay open: no drive at all
                continue
            if self.kind[jn] == "velocity":
                d.ctrl[a] = wref
            elif self.kind[jn] == "position":
                d.ctrl[a] = self.q(jn) + wref * dt
            else:
                err = wref - self.qd(jn)
                lo, hi = m.actuator_ctrlrange[a] if m.actuator_ctrllimited[a] else (-1e9, 1e9)
                u = self.kp_w * err + self.ki_w * self.wheel_int[jn]
                if lo < u < hi:                                   # anti-windup
                    self.wheel_int[jn] += err * dt
                d.ctrl[a] = min(hi, max(lo, u))
        # rate-limited joint setpoints
        for jn, tgt in self.target.items():
            sp = self.setpoint[jn]
            err = tgt - sp
            vm, am = self.vmax.get(jn, 0.1), self.amax.get(jn, 1.0)
            v_des = math.copysign(min(vm, math.sqrt(2 * am * abs(err))), err)     # trapezoid: brake in time
            sv = self.sp_vel.get(jn, 0.0)
            sv += max(-am * dt, min(am * dt, v_des - sv))
            nxt = sp + sv * dt
            if abs(err) < 1e-9 or (tgt - nxt) * err <= 0:             # arrived (or would overshoot)
                nxt, sv = tgt, 0.0
            sp = nxt
            self.sp_vel[jn] = sv
            self.setpoint[jn] = sp
            if jn not in self.act:
                continue
            a = self.act[jn]
            if self.kind[jn] == "position":
                d.ctrl[a] = sp
            elif self.kind[jn] == "velocity":
                d.ctrl[a] = 5.0 * (sp - self.q(jn))
            else:
                d.ctrl[a] = 200.0 * (sp - self.q(jn)) - 10.0 * self.qd(jn)
        # payload as an external force at the TCP (0.5 kg = LOAD_REQ payload)
        if self.site["gripper_tcp"] >= 0:
            b = m.site_bodyid[self.site["gripper_tcp"]]
            d.xfrc_applied[b] = 0.0
            F = np.array([0, 0, -9.81 * self.payload_kg]) + self.push_N
            if F.any():
                r = d.site_xpos[self.site["gripper_tcp"]] - d.xipos[b]
                d.xfrc_applied[b, :3] = F
                d.xfrc_applied[b, 3:] = np.cross(r, F)

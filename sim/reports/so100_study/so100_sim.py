"""SO-100 module (END_EFFECTOR = so100) mechanism check on sim/model/autocart_so100.xml (integration v5).

What runs: the REAL so100 driver core (sw/ws/src/autocart_so100/autocart_so100/driver.py, pure Python) and the REAL chain
generator (chains.ChainBuilder) on a simulated STS3215 bus (`MjBus`) whose servos are physics in MuJoCo:
  * servo = STS internal motion profile (Acceleration register, max speed) -> PD on the profile (model kp 40 N*m/rad,
    kd 1 N*m*s/rad) -> output torque limited by the PWM duty cap Torque_Limit (and Max_Torque_Limit) with back-EMF:
    motoring |tau| <= stall * (TL - |w| / w0), braking |tau| <= stall * (TL + |w| / w0); stall 2.94 N*m at 12 V
    (x V/12, x 0.85 hot), w0 4.72 rad/s; STS overload protection modelled (duty > Overload_Torque 80 % for
    Protection_Time 2 s -> output capped at Protective_Torque 20 %);
  * Present_Position / Present_Speed / Present_Load (= duty) / Present_Voltage read back from the physics;
  * torque off = only the joint frictionloss (unpowered gearbox back-drive, swept).
Stage / lift: firmware trapezoids (arm 50 mm/s 0.2 m/s^2, lift 12 mm/s 0.05 m/s^2), demand logged against the ratings.
Model changes made HERE only (change requests for the generator): the so100_deck bbox geom is split into the deck plate
+ the rest pad (CAD so100_rest), finger pads added (vendor meshes have no collision on the jaws), the solid storage_bin
box replaced by the CAD bin floor + walls + funnel lip, SO-100 links collide with the deck / rest / carrier / spine / base.
Usage: python so100_sim.py <autocart_so100.xml> <out.json> [workers] [name filter]
"""
import json
import math
import os
import re
import sys
import traceback
from multiprocessing import Pool

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(HERE, '..', '..', 'model', 'autocart_so100.xml')
SW = os.environ.get('SO100_SW', os.path.abspath(os.path.join(HERE, '..', '..', '..', 'sw', 'ws', 'src', 'autocart_so100')))
sys.path.insert(0, SW)
from autocart_so100 import driver as D  # noqa: E402
from autocart_so100 import sts  # noqa: E402
from autocart_so100.calib import Calibration  # noqa: E402
from autocart_so100.chains import ChainBuilder, PickRequest  # noqa: E402
from autocart_so100.kinematics import ARM5, JOINTS  # noqa: E402

DEG = math.pi / 180
# ---------------- ratings ----------------
STALL12 = 2.94          # N*m, STS3215 12 V stall (30 kg*cm)
CAP = 2.29              # N*m, design capability for SF (30 kg*cm x 11/12 x 0.85 hot), loads.md / spec so100_capability_Nm
W0 = 4.72               # rad/s no-load at 12 V (0.222 s / 60 deg)
KP, KD = 40.0, 1.0      # servo PD (model actuators)
RATE = dict(lift_dyn=107.0, lift_hold=135.0, arm_dyn=5.8, arm_cap=6.0)
KT, R_, KE, I0, VB = 0.664, 1.71, 1.31, 0.35, 12.0      # FIT0185 (drive hold loop, as mech_sim)
TAU_ILIM = 1.75
SJ = ['so100_' + j for j in JOINTS]
AIM_FIX = 12.0          # mm, open-gap aim (CR-SO100-SIM1) used wherever a scenario needs a successful grasp


def jid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
def bid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
def gid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
def aid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
def sid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)


# ======================================================================================== model
def build(item=None, basket_kg=0.0, shelf=True, face=0.420, pad_mu=0.64, terrain='flat', slope_deg=0.0,
          arm_mass_scale=1.0, payload_point=0.0, slope_dir=0.0):
    s = open(SRC).read()
    s = s.replace('meshdir="meshes_so100"', 'meshdir="%s"' % os.path.join(os.path.dirname(SRC), 'meshes_so100'))
    s = s.replace('impratio="10"', 'impratio="10" noslip_iterations="10"')
    s = re.sub(r'\s*<geom name="[^"]*_vis" class="visual"[^>]*/>', '', s)
    s = re.sub(r'\s*<geom name="lidar_puck"[^>]*/>', '', s)
    s = re.sub(r'\s*<mesh name="(?!so100_)[^"]*"[^>]*/>', '', s)
    for cl in ('wheel', 'caster_wheel'):     # compliant tyres (mechanisms rev B)
        s = s.replace('<default class="%s"><geom ' % cl, '<default class="%s"><geom solimp="0.3 0.9 0.004" ' % cl, 1)
    s = s.replace('rgba="0.1 0.1 0.1 1" solref="0.004 1"', 'rgba="0.1 0.1 0.1 1" solref="0.02 1"')
    s = s.replace('rgba="0.6 0.6 0.6 1" solref="0.004 1"', 'rgba="0.6 0.6 0.6 1" solref="0.02 1"')
    s = s.replace('ctrlrange="0.290 0.972"', 'ctrlrange="0.2 1.1"').replace('ctrlrange="-0.003 0.342"', 'ctrlrange="-0.05 0.4"')
    for w in ('left', 'right'):
        s = s.replace('<motor name="%s_wheel_motor" joint="%s_wheel_joint" ctrlrange="-1.75 1.75"/>' % (w, w),
                      '<motor name="%s_wheel_motor" joint="%s_wheel_joint" ctrlrange="-5 5"/>' % (w, w))
    # robot geoms (not SO-100 links) get contype bit 16 so the SO-100 link hulls (conaffinity 1|16) can hit them
    s = s.replace('<geom contype="2" conaffinity="1" group="1"', '<geom contype="18" conaffinity="1" group="1"', 1)
    s = re.sub(r'(<geom name="so100_[a-z_]*_col" type="mesh")', r'\1 contype="2" conaffinity="17"', s)
    # deck bbox (deck + rest, z_arm +100..+222.5) -> deck plate (+100..+132) + rest post/pad (CAD so100_rest)
    old_deck = '<geom name="so100_deck" type="box" pos="0 0.2705 0.16125" size="0.06 0.0845 0.06125"/>'
    assert old_deck in s
    s = s.replace(old_deck, '<geom name="so100_deck" type="box" pos="0 0.2705 0.116" size="0.06 0.0845 0.016"/>\n'
                  '            <geom name="so100_rest" type="box" pos="0.008 0.314 0.17725" size="0.026 0.010 0.04525"/>')
    # finger pads (vendor jaws have no collision geometry): fixed pad on so100_gripper, moving pad on so100_jaw
    pad = 'contype="8" conaffinity="1" condim="4" friction="%.3f 0.01 0.0001" rgba="0.2 0.2 0.9 1"' % pad_mu
    s = s.replace('<site name="grasp_point" pos="-0.017 -0.088 0" size="0.004"/>',
                  '<site name="grasp_point" pos="-0.017 -0.088 0" size="0.004"/>\n'
                  '                        <geom name="pad_fixed" type="box" pos="0.01475 -0.086 0" size="0.00525 0.020 0.008" %s/>' % pad)
    s = re.sub(r'(<joint name="so100_gripper" [^>]*/>)', r'\1\n                          <geom name="pad_moving" type="box" '
               r'pos="-0.007 -0.072 0" size="0.005 0.012 0.007" %s/>' % pad, s)
    # storage bin = CAD printed bin: floor (top z 0.114 above the floor) + walls to 0.204 + funnel lip on the rear rim
    old_bin = '<geom name="storage_bin" type="box" pos="-0.118 -0.205 0.105" size="0.088 0.123 0.054"/>'
    assert old_bin in s
    s = s.replace(old_bin, '\n'.join([
        '<geom name="bin_floor" type="box" pos="-0.118 -0.205 0.066" size="0.088 0.123 0.003"/>',
        '<geom name="bin_wall_f" type="box" pos="-0.032 -0.205 0.114" size="0.002 0.123 0.045"/>',
        '<geom name="bin_wall_b" type="box" pos="-0.204 -0.205 0.114" size="0.002 0.123 0.045"/>',
        '<geom name="bin_wall_l" type="box" pos="-0.118 -0.084 0.114" size="0.088 0.002 0.045"/>',
        '<geom name="bin_wall_r" type="box" pos="-0.118 -0.326 0.114" size="0.088 0.002 0.045"/>',
        '<geom name="bin_lip" type="box" pos="-0.2075 -0.205 0.1665" size="0.0075 0.123 0.0075"/>']))
    if basket_kg > 0:
        s = s.replace('<geom name="battery"', '<geom name="basket_load" class="mass" type="box" pos="-0.118 -0.205 0.136" '
                      'size="0.08 0.11 0.04" mass="%.3f"/>\n      <geom name="battery"' % basket_kg, 1)
    s = s.replace('<body name="base_footprint" pos="0 0 0"', '<body name="base_footprint" pos="0 0 0.002"')
    W = ['<worldbody>', '<light pos="0 0 3" dir="0 0 -1"/>']
    fl = 'friction="1.0 0.005 0.0001"'
    W.append('<geom name="g0" type="box" pos="0 0 -0.025" size="15 15 0.025" %s/>' % fl)
    if terrain == 'bevel13':
        a = math.atan(0.5); h = 0.013; run = 0.026; L = math.hypot(run, h); t = 0.01
        for nm, x0_, sg in (('bv1', 0.8, 1), ('bv2', 0.8 + run + 0.020, -1)):
            mx, mz = x0_ + run / 2, h / 2
            nx, nz = -sg * math.sin(a), math.cos(a)
            W.append('<geom name="%s" type="box" pos="%.5f 0 %.5f" size="%.5f 3 %.4f" euler="0 %.5f 0" %s/>'
                     % (nm, mx - nx * t, mz - nz * t, L / 2, t, -sg * a, fl))
        W.append('<geom name="bvt" type="box" pos="%.4f 0 %.4f" size="0.010 3 %.4f" %s/>' % (0.8 + run + 0.010, h / 2, h / 2, fl))
    elif terrain == 'square13':
        W.append('<geom name="sill" type="box" pos="0.82 0 0.0065" size="0.02 3 0.0065" %s/>' % fl)
    if shelf:   # shelf unit in front of the arm (robot -y): boards top 0.35 / 0.85 (18 mm), top 1.25, face at y = -face
        wood = 'friction="0.4 0.005 0.0001" rgba="0.62 0.47 0.32 1"'
        yc = -(face + 0.15)
        for i, top in enumerate((0.35, 0.85, 1.25)):
            W.append('<geom name="board%d" type="box" pos="-0.11 %.4f %.4f" size="0.40 0.15 0.009" %s/>' % (i, yc, top - 0.009, wood))
        W.append('<geom name="sh_back" type="box" pos="-0.11 %.4f 0.625" size="0.40 0.005 0.625" %s/>' % (yc - 0.155, wood))
        W.append('<geom name="sh_skirt" type="box" pos="-0.11 %.4f 0.125" size="0.40 0.005 0.125" %s/>' % (-(face + 0.005), wood))
    if item:
        w, d_, h = item['size']
        W.append('<body name="item" pos="%.4f %.4f %.4f"><freejoint name="item_free"/>'
                 '<geom name="item" type="box" size="%.4f %.4f %.4f" mass="%.4f" contype="1" conaffinity="3" '
                 'friction="0.4 0.005 0.0001" condim="4" rgba="0.9 0.2 0.2 1"/></body>'
                 % (item['pos'][0], item['pos'][1], item['pos'][2], w / 2, d_ / 2, h / 2, item['kg']))
    s = s.replace('<worldbody>', '\n'.join(W), 1)
    if slope_deg:
        g = 9.81
        s = s.replace('<option ', '<option gravity="%.5f %.5f %.5f" ' % (
            g * math.sin(slope_deg * DEG) * math.cos(slope_dir), g * math.sin(slope_deg * DEG) * math.sin(slope_dir),
            -g * math.cos(slope_deg * DEG)), 1)
    m = mujoco.MjModel.from_xml_string(s)
    if arm_mass_scale != 1.0:
        for n in ('so100_shoulder', 'so100_upper_arm', 'so100_lower_arm', 'so100_wrist', 'so100_gripper', 'so100_jaw',
                  'so100_base'):
            b = bid(m, n)
            m.body_mass[b] *= arm_mass_scale
            m.body_inertia[b] *= arm_mass_scale
    if payload_point:    # point mass at the TCP (push / tip tests: no grasp dynamics needed)
        b = bid(m, 'so100_gripper')
        tcp = np.array([-0.017, -0.088, 0.0])
        m0, c0 = m.body_mass[b], m.body_ipos[b].copy()
        mt = m0 + payload_point
        m.body_ipos[b] = (m0 * c0 + payload_point * tcp) / mt
        m.body_mass[b] = mt
    return m


# ======================================================================================== STS3215 bus on MuJoCo
class MjServo:
    def __init__(self, sid, joint, dof, qadr, jcal):
        self.id, self.joint, self.dof, self.qadr, self.cal = sid, joint, dof, qadr, jcal
        self.reg = bytearray(80)
        for n, v in (('Model_Number', 777), ('ID', sid), ('Max_Position_Limit', 4095), ('Max_Voltage_Limit', 140),
                     ('Min_Voltage_Limit', 45), ('Max_Torque_Limit', 1000), ('Torque_Limit', 1000),
                     ('Protective_Torque', 20), ('Protection_Time', 200), ('Overload_Torque', 80), ('Lock', 1)):
            self.set(n, v)
        self.sp = None
        self.spv = 0.0
        self.over_t = 0.0
        self.protect = False
        self.protect_clear_t = 0.0
        self.trips = 0
        self.tau = 0.0
        self.duty = 0.0
        self.sat = False

    def set(self, name, value):
        a, n = sts.CT[name]
        self.reg[a:a + n] = bytes(sts.le(sts.encode_sign(name, value), n))

    def get(self, name):
        a, n = sts.CT[name]
        return sts.decode_sign(name, sts.from_le(self.reg[a:a + n]))


class MjBus:
    """Same API as sts.FakeBus; the physics is stepped by Sim (call physics() before every mj_step)."""

    def __init__(self, sim, cal, volt=12.0, hot=False, fric_off=None, demand=False):
        self.sim = sim
        m = sim.m
        self.servos = {}
        for j, jn in zip(JOINTS, SJ):
            J = jid(m, jn)
            self.servos[cal.joints[j].id] = MjServo(cal.joints[j].id, j, m.jnt_dofadr[J], m.jnt_qposadr[J], cal.joints[j])
        self.volt = volt
        self.stall = STALL12 * volt / 12.0 * (0.85 if hot else 1.0)
        self.w0 = W0 * volt / 12.0
        self.demand = demand
        self.dead = False
        self.fric_on = {s.dof: float(m.dof_frictionloss[s.dof]) for s in self.servos.values()}
        self.fric_off = fric_off
        for s in self.servos.values():
            s.sp = float(sim.d.qpos[s.qadr])
            self._feedback(s)

    def _feedback(self, s):
        d = self.sim.d
        q, w = float(d.qpos[s.qadr]), float(d.qvel[s.dof])
        raw = s.cal.raw_A + s.cal.sign * (q - s.cal.q_A) * sts.STEPS / (2 * math.pi)
        s.set('Present_Position', int(round(min(4095, max(0, raw)))))
        s.set('Present_Speed', int(round(max(-32000, min(32000, s.cal.sign * w / sts.RAD_PER_STEP)))))
        s.set('Present_Load', int(max(-1000, min(1000, round(1000 * s.cal.sign * s.duty)))))
        s.reg[62] = int(round(self.volt * 10)) & 0xFF
        s.reg[63] = 35
        s.set('Moving', 1 if abs(w) > 0.02 else 0)

    def physics(self, dt):
        m, d = self.sim.m, self.sim.d
        for s in self.servos.values():
            q, w = float(d.qpos[s.qadr]), float(d.qvel[s.dof])
            on = bool(s.reg[40]) and not self.dead
            if not on:
                s.sp, s.spv, s.tau, s.duty, s.sat = q, 0.0, 0.0, 0.0, False
                d.qfrc_applied[s.dof] = 0.0
                if self.fric_off is not None:
                    m.dof_frictionloss[s.dof] = self.fric_off
                self._feedback(s)
                continue
            if self.fric_off is not None:
                m.dof_frictionloss[s.dof] = self.fric_on[s.dof]
            goal = s.cal.to_q(s.get('Goal_Position'))
            acc = s.get('Acceleration') * 100.0 * sts.RAD_PER_STEP or 1e6
            gs = s.get('Goal_Speed')
            vmax = self.w0 if gs == 0 else min(self.w0, abs(gs) * sts.RAD_PER_STEP)
            err = goal - s.sp
            vd = math.copysign(min(vmax, math.sqrt(2 * acc * abs(err)), abs(err) / dt), err)
            s.spv += max(-acc * dt, min(acc * dt, vd - s.spv))
            s.sp += s.spv * dt
            tau = KP * (s.sp - q) + KD * (s.spv - w)
            tl = min(s.get('Torque_Limit'), s.get('Max_Torque_Limit')) / 1000.0
            if s.protect:
                tl = min(tl, s.get('Protective_Torque') / 100.0)
            if self.demand:
                lim_hi = lim_lo = 1e3
            else:
                mot = self.stall * max(0.0, tl - abs(w) / self.w0)
                brk = self.stall * (tl + abs(w) / self.w0)
                lim_hi = mot if w >= 0 else brk        # positive torque: motoring when w >= 0
                lim_lo = brk if w > 0 else mot
            tc = max(-lim_lo, min(lim_hi, tau))
            s.sat = abs(tc - tau) > 1e-9
            s.tau = tc
            s.duty = tc / self.stall + w / self.w0
            # STS overload protection
            if abs(s.duty) * 100 > s.get('Overload_Torque'):
                s.over_t += dt
                if not s.protect and s.over_t > s.get('Protection_Time') * 0.01:
                    s.protect, s.trips = True, s.trips + 1
            else:
                s.over_t = 0.0
            if s.protect:
                s.protect_clear_t = s.protect_clear_t + dt if abs(tau) < self.stall * s.get('Protective_Torque') / 100.0 else 0.0
                if s.protect_clear_t > 0.5:
                    s.protect, s.protect_clear_t = False, 0.0
            d.qfrc_applied[s.dof] = tc
            self._feedback(s)

    # ---- bus API (driver)
    def _alive(self, sid):
        return not self.dead and sid in self.servos

    def ping(self, sid):
        return self._alive(sid)

    def read(self, sid, addr, size):
        if not self._alive(sid):
            raise sts.BusError('read timeout id %d' % sid)
        return bytes(self.servos[sid].reg[addr:addr + size]), 0

    def _write(self, sid, addr, data):
        s = self.servos[sid]
        if addr <= sts.EEPROM_MAX_ADDR and s.reg[55]:
            return
        s.reg[addr:addr + len(data)] = bytes(data)
        if addr <= 42 < addr + len(data):
            s.reg[40] = 1

    def write(self, sid, addr, data, ack=True):
        if not self._alive(sid):
            if ack:
                raise sts.BusError('write timeout id %d' % sid)
            return 0
        self._write(sid, addr, data)
        return 0

    def sync_write(self, addr, size, values):
        if self.dead:
            return
        for k, v in values.items():
            if self._alive(k):
                self._write(k, addr, v)

    def sync_read(self, addr, size, ids):
        return {k: (bytes(self.servos[k].reg[addr:addr + size]), 0) for k in ids if self._alive(k)}

    def close(self):
        pass


def calibration():
    cal = Calibration.template()
    cal.calibrated = True
    return cal


# ======================================================================================== trapezoid
def trap(q0, q1, vmax, amax, t):
    dd = q1 - q0; Dd = abs(dd)
    if Dd < 1e-12:
        return q1
    sg = 1 if dd > 0 else -1
    ta = vmax / amax
    if Dd < vmax * ta:
        ta = math.sqrt(Dd / amax); vmax = amax * ta
    tc = (Dd - vmax * ta) / vmax; T = 2 * ta + tc
    if t <= 0: return q0
    if t >= T: return q1
    if t < ta: x = 0.5 * amax * t * t
    elif t < ta + tc: x = 0.5 * amax * ta * ta + vmax * (t - ta)
    else: u = T - t; x = Dd - 0.5 * amax * u * u
    return q0 + sg * x


def trap_T(Dd, vmax, amax):
    ta = vmax / amax
    if Dd < vmax * ta:
        return 2 * math.sqrt(Dd / amax)
    return 2 * ta + (Dd - vmax * ta) / vmax


# ======================================================================================== sim
class Sim:
    def __init__(self, name, q5=None, grip=0.0, lift=0.30, reach=0.0, item=None, basket_kg=0.0, face=0.420,
                 pad_mu=0.64, volt=12.0, hot=False, demand=False, fric_off=None, arm_mass_scale=1.0, drag=2.6,
                 terrain='flat', slope_deg=0.0, payload_point=0.0, lift_demand=True, shelf=True, settle=0.6, slope_dir=0.0):
        self.name = name
        m = self.m = build(item, basket_kg, shelf, face, pad_mu, terrain, slope_deg, arm_mass_scale, payload_point, slope_dir)
        d = self.d = mujoco.MjData(m)
        self.dt = m.opt.timestep
        self.qa = {n: m.jnt_qposadr[jid(m, n)] for n in SJ + ['lift_joint', 'arm_joint', 'left_wheel_joint',
                                                              'right_wheel_joint', 'base_free']}
        self.va = {n: m.jnt_dofadr[jid(m, n)] for n in SJ + ['lift_joint', 'arm_joint', 'left_wheel_joint',
                                                             'right_wheel_joint', 'base_free']}
        self.A = {n: aid(m, n) for n in ('lift_act', 'arm_act', 'pan_act', 'left_wheel_motor', 'right_wheel_motor')}
        for n in SJ:     # servo torque comes from MjBus through qfrc_applied: zero the model's position/velocity actuators
            for suf in ('_act', '_vel'):
                a = aid(m, n + suf)
                m.actuator_gainprm[a][:] = 0
                m.actuator_biasprm[a][:] = 0
        m.dof_frictionloss[self.va['arm_joint']] = drag
        if lift_demand:
            m.actuator_forcerange[self.A['lift_act']] = [-5000, 5000]
            m.actuator_forcerange[self.A['arm_act']] = [-500, 500]
        q5 = list(q5 if q5 is not None else D.CG.STOW_Q[:5])
        for n, v in zip(SJ[:5], q5):
            d.qpos[self.qa[n]] = v
        d.qpos[self.qa['so100_gripper']] = grip
        d.qpos[self.qa['lift_joint']] = lift
        d.qpos[self.qa['arm_joint']] = reach
        self.cmd = dict(lift=lift, arm=reach, v=0.0, w=0.0, yaw=0.0, coast=False)
        self.cal = calibration()
        mujoco.mj_forward(m, d)
        self.bus = MjBus(self, self.cal, volt, hot, fric_off, demand)
        self.drv = D.So100Driver(self.bus, self.cal, D.DriverConfig(), clock=lambda: self.d.time, log=self._log)
        self.drv.set_robot_state(True)
        self.logs = []
        self.base = bid(m, 'base_footprint'); self.grip_b = bid(m, 'so100_gripper')
        self.tcp = sid(m, 'gripper_tcp')
        self.item = bid(m, 'item') if item else -1
        self.e_int = [0.0, 0.0]
        self.fx = None
        self.tick_n = 0
        self.reset_logs()
        # settle on casters, servos limp until enabled -> enable at present pose (snap-free) and hold
        self.drv.set_lift(lift)
        self.drv.tick()
        ok, msg = self.drv.enable(True)
        if not ok:
            raise RuntimeError('enable: %s' % msg)
        self.run(settle, rec=False)
        self.reset_logs()

    def _log(self, level, msg):
        self.logs.append('%.2f %s %s' % (self.d.time, level, msg))

    # ---------------- logs
    def reset_logs(self):
        self.pk = {j: 0.0 for j in JOINTS}; self.ss = {j: 0.0 for j in JOINTS}
        self.st = {j: 0.0 for j in JOINTS}           # quasi-static max |tau| (all arm joints < 0.05 rad/s)
        self.sat_t = {j: 0.0 for j in JOINTS}
        self.trk = {j: 0.0 for j in JOINTS}
        self.n = 0
        self.lift_pk = 0.0; self.lift_ss = 0.0; self.arm_pk = 0.0; self.arm_ss = 0.0; self.arm_n = 0
        self.tilt_pk = 0.0
        self.seg_pk = {}

    def tilt(self):
        q = self.d.qpos[self.qa['base_free'] + 3:self.qa['base_free'] + 7]
        return math.degrees(2 * math.asin(min(1.0, math.sqrt(q[1] ** 2 + q[2] ** 2))))

    def yaw(self):
        q = self.d.qpos[self.qa['base_free'] + 3:self.qa['base_free'] + 7]
        return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))

    def q(self, n):
        return float(self.d.qpos[self.qa[n]])

    def step(self, rec=True, seg=None):
        m, d, c = self.m, self.d, self.cmd
        d.ctrl[self.A['lift_act']] = c['lift']
        d.ctrl[self.A['arm_act']] = c['arm']
        # drive: wheel PI hold (parked base)
        w_cmd = c['w'] + (2.5 * math.remainder(c['yaw'] - self.yaw(), 2 * math.pi) if c['w'] == 0 else 0.0)
        for i, (jn, an, sg) in enumerate((('left_wheel_joint', 'left_wheel_motor', -1), ('right_wheel_joint', 'right_wheel_motor', 1))):
            om = d.qvel[self.va[jn]]
            wr = (c['v'] + sg * w_cmd * 0.19) / 0.045
            e = wr - om
            self.e_int[i] = max(-3, min(3, self.e_int[i] + e * self.dt))
            tau = 0.8 * e + 4.0 * self.e_int[i]
            if c['coast']:
                tau = 0.0
            capv = max(0.0, min(TAU_ILIM, KT * ((VB - KE * abs(om)) / R_ - I0))) if tau * om > 0 else TAU_ILIM
            d.ctrl[self.A[an]] = max(-capv, min(capv, tau))
        if self.tick_n % 10 == 0:          # driver at 50 Hz (sim time)
            self.drv.set_lift(self.q('lift_joint'))
            self.drv.tick()
        self.tick_n += 1
        self.bus.physics(self.dt)
        d.xfrc_applied[:] = 0
        if self.fx:
            self.fx(self)
        mujoco.mj_step(m, d)
        if rec:
            static = all(abs(d.qvel[self.va[n]]) < 0.05 for n in SJ[:5])
            for j in JOINTS:
                s = self.bus.servos[self.cal.joints[j].id]
                t = abs(s.tau)
                self.pk[j] = max(self.pk[j], t); self.ss[j] += t * t
                if static:
                    self.st[j] = max(self.st[j], t)
                if s.sat:
                    self.sat_t[j] += self.dt
                if s.reg[40]:
                    self.trk[j] = max(self.trk[j], abs(s.sp - d.qpos[s.qadr]))
                if seg:
                    k = (seg, j)
                    self.seg_pk[k] = max(self.seg_pk.get(k, 0.0), t)
            self.n += 1
            fl = abs(d.actuator_force[self.A['lift_act']]); fa = abs(d.actuator_force[self.A['arm_act']])
            self.lift_pk = max(self.lift_pk, fl); self.lift_ss += fl * fl
            self.arm_pk = max(self.arm_pk, fa)
            if abs(d.qvel[self.va['arm_joint']]) > 0.02:
                self.arm_ss += fa * fa; self.arm_n += 1
            if self.n % 10 == 0:
                self.tilt_pk = max(self.tilt_pk, self.tilt())

    def run(self, T, fn=None, rec=True, seg=None):
        n = int(round(T / self.dt)); t0 = self.d.time
        for _ in range(n):
            if fn:
                fn(self.d.time - t0)
            self.step(rec, seg)

    # ---------------- motion primitives
    def stage_to(self, r, seg=None, v=0.05, a=0.2):
        r0 = self.cmd['arm']
        T = trap_T(abs(r - r0), v, a)
        self.run(T + 0.4, lambda t: self.cmd.__setitem__('arm', trap(r0, r, v, a, t)), seg=seg)

    def lift_to(self, z, seg=None, v=0.012, a=0.05):
        z0 = self.cmd['lift']
        T = trap_T(abs(z - z0), v, a)
        self.run(T + 0.4, lambda t: self.cmd.__setitem__('lift', trap(z0, z, v, a, t)), seg=seg)

    def path(self, names, pts, seg=None, timeout=None, label=''):
        ok, code, msg = self.drv.start_path(names, pts, 1.0, label)
        if not ok:
            raise RuntimeError('path %s refused: %s %s' % (label, code, msg))
        span = max(abs(b - a) for p0, p1 in zip(pts[:-1], pts[1:]) for a, b in zip(p0, p1)) if len(pts) > 1 else 0.5
        to = timeout or (5.0 + 0.25 * len(pts) + 3.0 * span / 0.5 + 10.0)
        t0 = self.d.time
        while self.drv.motion is not None and self.d.time - t0 < to:
            self.step(True, seg)
        if self.drv.motion is not None:
            self.drv.cancel('harness timeout')
        return self.drv.last_result or {}

    def grip(self, what, seg=None):
        t = {'open': 1.2, 'close': -0.15, 'stow': 0.0}[what]
        return self.path(['gripper'], [[t]], seg, label='grip ' + what)

    # ---------------- item
    def item_rel(self):
        R = self.d.xmat[self.grip_b].reshape(3, 3)
        return R.T @ (self.d.xpos[self.item] - self.d.xpos[self.grip_b])

    def item_world(self):
        return self.d.xpos[self.item].copy()

    def item_in_basket(self):
        """item centre in the CAD bin (base frame, mechanisms rev B in_basket) and below its rim."""
        p = self.item_world() - self.d.xpos[self.base]
        R = self.d.xmat[self.base].reshape(3, 3)
        b = R.T @ p
        return bool(-0.206 < b[0] < -0.030 and -0.328 < b[1] < -0.082 and b[2] < 0.30)

    def result(self, **extra):
        n = max(1, self.n)
        r = dict(name=self.name,
                 tau_peak={j: round(v, 3) for j, v in self.pk.items()},
                 tau_rms={j: round(math.sqrt(self.ss[j] / n), 3) for j in JOINTS},
                 tau_static={j: round(v, 3) for j, v in self.st.items()},
                 sf_static={j: round(CAP / max(self.st[j], 1e-6), 2) for j in ARM5},
                 sf_dynamic={j: round(CAP / max(self.pk[j], 1e-6), 2) for j in ARM5},
                 sat_s={j: round(v, 2) for j, v in self.sat_t.items() if v > 0},
                 protect_trips={j: self.bus.servos[self.cal.joints[j].id].trips for j in JOINTS
                                if self.bus.servos[self.cal.joints[j].id].trips},
                 track_err_deg={j: round(v / DEG, 2) for j, v in self.trk.items()},
                 lift_peak_N=round(self.lift_pk, 1), lift_rms_N=round(math.sqrt(self.lift_ss / n), 1),
                 belt_peak_N=round(self.arm_pk, 2), belt_moving_rms_N=round(math.sqrt(self.arm_ss / max(1, self.arm_n)), 2),
                 tilt_peak_deg=round(self.tilt_pk, 2), sim_s=round(self.d.time, 1),
                 driver_log=[l for l in self.logs if ' warn ' in l or ' error ' in l][:12])
        r.update(extra)
        return r


# ======================================================================================== scenarios
ITEM_FRONT = dict(size=(0.060, 0.050, 0.100))          # w (across, robot x) 60, d (jaw axis, robot y) 50, h 100


class AimRequest(PickRequest):
    """GAP AIM (change request CR-SO100-SIM1): the jaws close along the gripper-local x axis (moving jaw hinge = local z),
    which the runtime IK lays along CAD Y; the TCP (local x -0.017) sits 26.5 mm from the fixed pad face but ~16 mm off
    the centre of the open gap (local x ~ -0.033). aim > 0 moves the descend target `aim` mm toward CAD -Y so the OPEN
    GAP centre, not the TCP, is over the item centre (B_final's TCP = item centre AFTER the close for a ~50 mm item)."""
    aim: float = 0.0

    def grasp(self):
        g = PickRequest.grasp(self)
        g[1] -= self.aim
        return g


def make_request(aim=0.0, **kw):
    r = AimRequest(**kw)
    r.aim = aim
    return r


def chain_run(shelf='low', depth=100.0, kg=0.30, x_drop=220.0, shift=0.0, size=(0.060, 0.050, 0.100), pad_mu=0.64,
              volt=12.0, hot=False, demand=False, arm_mass_scale=1.0, true_err=0.0, tag='', aim=0.0, lat_err=0.0):
    """Full verified chain (ChainBuilder, as the mission builds it) with a physical item: stow -> pick -> basket -> stow.
    shift = measured docking shift (chain input), true_err = extra item depth the chain does NOT know (tag error)."""
    board = 350.0 if shelf == 'low' else 850.0
    w, dd, h = size
    req = make_request(aim, board_top=board, depth=depth, x_drop=x_drop, shift=shift, lateral=0.0, height=1000 * h,
                       along_jaw=1000 * dd, across=1000 * w, sag_empty=0.0, sag_loaded=10.0)
    ch = ChainBuilder().build(req)
    face = (420.0 + shift) / 1000.0
    ipos = (-0.110 + lat_err / 1000.0, -(face + (depth + true_err) / 1000.0), board / 1000.0 + h / 2 + 0.0005)
    name = 'chain_%s_d%.0f_%.2fkg_x%.0f%s%s' % (shelf, depth, kg, x_drop, '_aim%.0f' % aim if aim else '', tag)
    s = Sim(name, item=dict(size=size, kg=kg, pos=ipos), face=face, pad_mu=pad_mu, volt=volt, hot=hot, demand=demand,
            arm_mass_scale=arm_mass_scale)
    ev = []
    grasp_rel = None
    held_min = None
    lost_at = None
    for st in ch.steps:
        if st.kind == 'stage':
            s.stage_to(st.target, st.seg)
        elif st.kind == 'lift':
            s.lift_to(st.target, st.seg)
        elif st.kind == 'grip':
            res = s.grip(st.target, st.seg)
            ev.append((st.seg, 'grip ' + st.target, res.get('code'), round(s.q('so100_gripper'), 3)))
            if st.target == 'close':
                s.run(0.3, seg=st.seg)
                grasp_rel = s.item_rel()
        else:
            res = s.path(list(ARM5), st.target, st.seg, label=st.label)
            if res.get('code') not in (0, None):
                ev.append((st.seg, 'arm', res.get('code'), res.get('message')))
        if grasp_rel is not None and st.seg not in ('R', 'U1', 'U2', 'U3') and lost_at is None:
            dev = float(np.linalg.norm(s.item_rel() - grasp_rel)) * 1000
            held_min = dev if held_min is None else max(held_min, dev)
            if dev > 30:
                lost_at = st.seg
    s.run(1.5, seg='end')
    seated = all(abs(s.q(n) - D.CG.STOW_Q[k]) < 0.08 for k, n in enumerate(SJ[:5]))
    segs = {}
    for (sg, j), v in s.seg_pk.items():
        key = sg.rstrip('0123456789abc') if sg else sg
        segs.setdefault(key, {})[j] = round(max(v, segs.get(key, {}).get(j, 0.0)), 3)
    return s.result(case='chain %s shelf, item %.0f mm deep (+%.0f depth / %+.0f lateral true error), %.2f kg, %s (w x d x h), drop x %.0f, shift %+.0f, pad mu %.2f, %.1f V%s%s, arm mass x%.1f, aim %s'
                    % (shelf, depth, true_err, lat_err, kg, 'x'.join('%.0f' % (1000 * v) for v in size), x_drop, shift, pad_mu, volt,
                       ' hot' if hot else '', ' DEMAND (no cap)' if demand else '', arm_mass_scale,
                       'TCP on the item (as shipped)' if not aim else 'open-gap centre on the item (TCP %.0f mm to CAD -Y)' % aim),
                    kg=kg, depth=depth, shelf=shelf, steps=len(ch.steps), events=ev,
                    item_slip_max_mm=None if held_min is None else round(held_min, 1), item_lost_at=lost_at,
                    item_in_basket=s.item_in_basket(), item_final=[round(v, 3) for v in s.item_world()],
                    seated_at_end=seated, grip_q_closed=next((e[3] for e in ev if e[1] == 'grip close'), None),
                    seg_peak=segs, drv_fault=s.drv.fault)


def power_off(where, fric, kg=0.30, tag=''):
    """Torque off on all six servos (e-stop cuts BUS_SW; category 0) at a pose; lift held by the screw self-lock
    (k 1.14 x the static load), stage by the stepper detent (3 N), wheels coast. Where does the arm end up?"""
    board = 350.0 if 'low' in where or where in ('stow', 'drop') else 850.0
    size = (0.060, 0.050, 0.100)
    req = make_request(AIM_FIX, board_top=board, depth=100.0, x_drop=220.0, height=100.0, along_jaw=50.0, across=60.0)
    ch = ChainBuilder().build(req)
    face = 0.420
    ipos = (-0.110, -(face + 0.100), board / 1000.0 + size[2] / 2 + 0.0005)
    item = dict(size=size, kg=kg, pos=ipos) if kg else None
    s = Sim('power_off_%s_fric%.2f%s' % (where, fric, tag), item=item, fric_off=fric)
    # drive to the pose through the real chain
    stop_after = {'stow': None, 'hover_high': 'IN3a', 'grasp_low': 'L1liftoff', 'grasp_high': 'L1liftoff',
                  'carry_high': 'L2', 'drop': 'L5'}[where]
    if stop_after:
        reached = False
        for st in ch.steps:
            if st.kind == 'stage':
                s.stage_to(st.target)
            elif st.kind == 'lift':
                s.lift_to(st.target)
            elif st.kind == 'grip':
                s.grip(st.target)
            else:
                s.path(list(ARM5), st.target, label=st.label)
            if st.seg == stop_after:
                reached = True
            elif reached:
                break
    s.run(0.5, rec=False)
    s.reset_logs()
    pose0 = {j: round(s.q('so100_' + j), 3) for j in JOINTS}
    tcp0 = s.d.site_xpos[s.tcp].copy()
    item0 = s.item_world() if kg else None
    # ---- cut
    s.bus.dead = True
    m = s.m
    W = (m.body_subtreemass[bid(m, 'lift_link')] + (kg or 0)) * 9.81
    a = s.A['lift_act']; m.actuator_gainprm[a][0] = 0; m.actuator_biasprm[a][1:3] = 0
    m.dof_frictionloss[s.va['lift_joint']] = 1.14 * W
    a = s.A['arm_act']; m.actuator_gainprm[a][0] = 0; m.actuator_biasprm[a][1:3] = 0
    m.dof_frictionloss[s.va['arm_joint']] = 3.0
    s.cmd['coast'] = True
    vmax = 0.0
    cont = {}
    f6 = np.zeros(6)
    so_bodies = {bid(m, n) for n in ('so100_shoulder', 'so100_upper_arm', 'so100_lower_arm', 'so100_wrist', 'so100_gripper', 'so100_jaw')}
    fpk = 0.0
    for k in range(int(3.0 / s.dt)):
        s.step(True)
        if k % 5 == 0:
            vmax = max(vmax, float(np.linalg.norm(s.d.cvel[s.grip_b][3:])))
            for i in range(s.d.ncon):
                c = s.d.contact[i]
                b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                if (b1 in so_bodies) != (b2 in so_bodies):
                    g_other = c.geom2 if b1 in so_bodies else c.geom1
                    g_arm = c.geom1 if b1 in so_bodies else c.geom2
                    mujoco.mj_contactForce(m, s.d, i, f6)
                    nm = '%s->%s' % (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g_arm), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g_other))
                    cont[nm] = max(cont.get(nm, 0.0), abs(f6[0]))
                    fpk = max(fpk, abs(f6[0]))
    pose1 = {j: round(s.q('so100_' + j), 3) for j in JOINTS}
    seated = all(abs(s.q(n) - D.CG.STOW_Q[k]) < 0.08 for k, n in enumerate(SJ[:5]))
    out = dict(case='POWER OFF (all servos limp, unpowered back-drive friction %.2f N*m) at %s, item %s kg' % (fric, where, kg),
               pose_before=pose0, pose_after=pose1, tcp_drop_mm=round(1000 * (tcp0[2] - s.d.site_xpos[s.tcp][2]), 1),
               gripper_speed_peak_mps=round(vmax, 2), contacts_N={k: round(v, 1) for k, v in sorted(cont.items(), key=lambda x: -x[1])[:8]},
               contact_peak_N=round(fpk, 1), seated_after=seated, lift_drift_mm=round(1000 * (s.q('lift_joint') - s.cmd['lift']), 2),
               tilt_peak_deg=round(s.tilt_pk, 2))
    if kg:
        p = s.item_world()
        out.update(item_before=[round(v, 3) for v in item0], item_after=[round(v, 3) for v in p], item_in_basket=s.item_in_basket(),
                   item_still_in_jaws=bool(np.linalg.norm(p - s.d.site_xpos[s.tcp]) < 0.04))
    return out


def stow_seat_check():
    """Seated at stow with the driver's seated torque policy (30 %): contact on the rest pad, gap to the stowed-switch
    lever (closes at <= 3.5 mm over the pad), and the SO-100 position error."""
    s = Sim('stow_seat', shelf=False)
    s.run(2.0)
    m, d = s.m, s.d
    rest = gid(m, 'so100_rest'); ua = gid(m, 'so100_upper_arm_col')
    fromto = np.zeros(6)
    dist = mujoco.mj_geomDistance(m, d, rest, ua, 0.05, fromto)
    f6 = np.zeros(6); fr = 0.0
    for i in range(d.ncon):
        c = d.contact[i]
        if {c.geom1, c.geom2} == {rest, ua}:
            mujoco.mj_contactForce(m, d, i, f6); fr += abs(f6[0])
    return s.result(case='seated at stow (driver seated torque 30 %), 2 s', rest_gap_mm=round(1000 * dist, 2),
                    rest_contact_N=round(fr, 2), torque_limit_pct=dict(s.drv._tl_written),
                    q={j: round(s.q('so100_' + j), 4) for j in JOINTS})


def lift_stroke(with_item):
    """Lift 0.30 -> 0.80 -> 0.30 (12 mm/s, 0.05 m/s^2) with the heavier module: SO-100 seated at r 150 (IN2), or holding
    0.30 kg at the L3 carry pose (r_c, after a high pick)."""
    if not with_item:
        s = Sim('lift_stroke_stowed_r150', reach=0.150, shelf=False)
        s.lift_to(0.80); s.run(1.0); s.lift_to(0.30)
        return s.result(case='lift 0.30->0.80->0.30 at 12 mm/s, SO-100 seated, stage r 150', sf_lift_dyn=round(RATE['lift_dyn'] / s.lift_pk, 2),
                        sf_lift_hold=round(RATE['lift_hold'] / s.lift_pk, 2))
    r = chain_lift_carry()
    return r


def chain_lift_carry(kg=0.30):
    req = make_request(AIM_FIX, board_top=850.0, depth=100.0, x_drop=290.0, height=100.0, along_jaw=50.0, across=60.0)
    ch = ChainBuilder().build(req)
    ipos = (-0.110, -(0.420 + 0.100), 0.85 + 0.05 + 0.0005)
    s = Sim('lift_carry_0.30', item=dict(size=(0.06, 0.05, 0.1), kg=kg, pos=ipos))
    for st in ch.steps:
        if st.seg == 'L3':
            s.reset_logs()
            s.lift_to(st.target, 'L3')
            res = s.result(case='lift 0.80 -> 0.30 carrying %.2f kg at the L3 pose (r_c %.0f mm, after a high pick)' % (kg, ch.r_c),
                           sf_lift_dyn=round(RATE['lift_dyn'] / s.lift_pk, 2), sf_lift_hold=round(RATE['lift_hold'] / s.lift_pk, 2))
            return res
        if st.kind == 'stage':
            s.stage_to(st.target)
        elif st.kind == 'lift':
            s.lift_to(st.target)
        elif st.kind == 'grip':
            s.grip(st.target)
        else:
            s.path(list(ARM5), st.target, label=st.label)


def stage_stroke(drag, kg=0.0, shelf='high'):
    """Stage 0 -> 339 -> 0 at 50 mm/s / 0.2 m/s^2 with the SO-100 in the pre-grasp pose (IN3b), belt force vs 5.8 N."""
    board = 850.0 if shelf == 'high' else 350.0
    req = PickRequest(board_top=board, depth=150.0, x_drop=220.0, height=100.0, along_jaw=50.0, across=60.0)
    ch = ChainBuilder().build(req)
    s = Sim('stage_stroke_%s_drag%.1f' % (shelf, drag), drag=drag, lift=0.30, shelf=False, payload_point=kg)
    for st in ch.steps:
        if st.seg == 'IN3b':
            break
        if st.kind == 'stage':
            s.stage_to(st.target)
        elif st.kind == 'lift':
            s.lift_to(st.target)
        elif st.kind == 'grip':
            s.grip(st.target)
        else:
            s.path(list(ARM5), st.target, label=st.label)
    s.stage_to(0.0); s.reset_logs()
    s.stage_to(0.339); s.run(0.5); s.stage_to(0.0)
    return s.result(case='stage 0->339->0, 50 mm/s 0.2 m/s^2, SO-100 in the pre-grasp pose (%s shelf), drag %.1f N, payload %.2f kg' % (shelf, drag, kg),
                    sf_belt_moving_rms=round(RATE['arm_dyn'] / max(math.sqrt(s.arm_ss / max(1, s.arm_n)), 1e-6), 2),
                    sf_belt_peak=round(RATE['arm_dyn'] / max(s.arm_pk, 1e-6), 2))


def lift_power_off_top(k_lock=1.14):
    s = Sim('lift_power_off_top', reach=0.150, lift=0.80, shelf=False)
    m = s.m
    W = m.body_subtreemass[bid(m, 'lift_link')] * 9.81
    a = s.A['lift_act']; m.actuator_gainprm[a][0] = 0; m.actuator_biasprm[a][1:3] = 0
    m.dof_frictionloss[s.va['lift_joint']] = k_lock * W
    z0 = s.q('lift_joint'); s.run(5.0)
    return dict(name='lift_power_off_top', case='lift power cut at 0.80 with the SO-100 module (r 150), self-lock k %.2f' % k_lock,
                static_load_N=round(W, 1), drift_mm=round(1000 * (s.q('lift_joint') - z0), 3))


def push(dir_deg, basket, F=10.0, ramp=False, kg=0.30, slope=0.0):
    """Horizontal force at the TCP, direction in the base frame (0 = forward +x, 90 = left, 270 = right = shelf side),
    SO-100 at the HIGH-shelf grasp (lift 0.80, stage r 339, 100 mm deep row) holding kg (point mass at the TCP),
    servos holding with the shipped torque limits, base parked on the wheel loop. ramp: 0 -> 40 N over 8 s."""
    req = make_request(AIM_FIX, board_top=850.0, depth=100.0, x_drop=220.0, height=100.0, along_jaw=50.0, across=60.0)
    ch = ChainBuilder().build(req)
    s = Sim('push_%d_b%d_%s%s' % (dir_deg, basket, 'ramp' if ramp else '%.0fN' % F, '_slope%.0f' % slope if slope else ''),
            q5=ch.q_grasp, grip=0.6, lift=0.80, reach=ch.r_g / 1000.0, basket_kg=basket, shelf=False, payload_point=kg,
            slope_deg=slope, slope_dir=dir_deg * DEG, settle=1.0)
    s.drv.holding = True
    s.run(0.5, rec=False); s.reset_logs()
    t0 = s.d.time
    th = dir_deg * DEG
    st = {'F2': None, 'Ftip': None, 'F': 0.0}
    bx0, by0 = s.d.qpos[s.qa['base_free']], s.d.qpos[s.qa['base_free'] + 1]

    def fx(sim):
        t = sim.d.time - t0
        f = (40.0 * t / 8.0) if ramp else (F if t > 0.2 else F * t / 0.2)
        st['F'] = f
        dv = np.array([math.cos(th), math.sin(th), 0.0]) * f
        p = sim.d.site_xpos[sim.tcp]
        sim.d.xfrc_applied[sim.grip_b, :3] = dv
        sim.d.xfrc_applied[sim.grip_b, 3:] = np.cross(p - sim.d.xipos[sim.grip_b], dv)
    s.fx = fx
    T = 8.0 if ramp else 3.0
    defl = 0.0
    p0 = s.d.site_xpos[s.tcp].copy()
    for _ in range(int(T / s.dt)):
        s.step()
        tl = s.tilt()
        defl = max(defl, float(np.linalg.norm(s.d.site_xpos[s.tcp] - p0)))
        if st['F2'] is None and tl > 2.0:
            st['F2'] = round(st['F'], 1)
        if st['Ftip'] is None and tl > 12.0:
            st['Ftip'] = round(st['F'], 1)
            break
    return s.result(case='%s at the TCP, dir %d deg, SO-100 high-shelf grasp pose (lift 0.80, r %.0f), %.2f kg, basket %d kg%s'
                    % ('ramp 0-40 N' if ramp else '%.0f N' % F, dir_deg, ch.r_g, kg, basket, ', floor slope %.0f deg toward the push' % slope if slope else ''),
                    F_at_2deg_N=st['F2'], F_tip_N=st['Ftip'], tcp_deflection_mm=round(1000 * defl, 1),
                    base_slid_mm=round(1000 * math.hypot(s.d.qpos[s.qa['base_free']] - bx0, s.d.qpos[s.qa['base_free'] + 1] - by0), 1))


def drive_sill(terrain, v=0.25, basket=4.0):
    """Drive stowed over a 13 mm sill: does the SO-100 stay seated on its rest (30 % seated torque)?"""
    s = Sim('drive_%s_%.2f' % (terrain, v), shelf=False, terrain=terrain, basket_kg=basket, settle=1.0)
    s.run(0.5, rec=False); s.reset_logs()
    m, d = s.m, s.d
    rest = gid(m, 'so100_rest'); ua = gid(m, 'so100_upper_arm_col')
    gap_max = 0.0
    fromto = np.zeros(6)
    t = 0.0; x0 = d.qpos[s.qa['base_free']]
    while t < 8.0 and d.qpos[s.qa['base_free']] - x0 < 1.6:
        s.cmd['v'] = min(v, 0.4 * t)
        s.step(); t += s.dt
        if s.n % 10 == 0:
            gap_max = max(gap_max, mujoco.mj_geomDistance(m, d, rest, ua, 0.05, fromto))
    s.run(2.0, lambda tt: s.cmd.__setitem__('v', max(0.0, v - 0.4 * tt)))
    seated = all(abs(s.q(n) - D.CG.STOW_Q[k]) < 0.08 for k, n in enumerate(SJ[:5]))
    return s.result(case='drive stowed over %s at %.2f m/s, basket %.0f kg, SO-100 at the 30 %% seated torque' % (terrain, v, basket),
                    crossed=bool(d.qpos[s.qa['base_free']] - x0 >= 1.5), knuckle_lift_off_rest_max_mm=round(1000 * gap_max, 2),
                    seated_after=seated)


# ======================================================================================== jobs
def JOBS():
    J = [(stow_seat_check, ())]
    A = AIM_FIX
    for shelf in ('low', 'high'):
        # as shipped (TCP on the item centre): grasp check with the 0.30 kg / 60 mm-wide item and a 50 mm item
        J += [(chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=220.0, tag='_shipped')),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=220.0, size=(0.050, 0.050, 0.100), tag='_shipped_w50'))]
        # open-gap aim: the torque / grip / basket battery
        J += [(chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=150.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=220.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=290.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.25, x_drop=220.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=60.0, kg=0.30, x_drop=220.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=150.0, kg=0.08, x_drop=220.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=150.0, kg=0.05, x_drop=220.0, aim=A)),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.30, x_drop=220.0, aim=A, demand=True, tag='_demand')),
              (chain_run, dict(shelf=shelf, depth=100.0, kg=0.25, x_drop=220.0, aim=A, demand=True, tag='_demand')),
              (chain_run, dict(shelf=shelf, depth=150.0, kg=0.08, x_drop=220.0, aim=A, demand=True, tag='_demand'))]
    # worst stack: 11 V hot (2.29 N*m stall), arm mass x1.2; docking / tag errors; pad mu; item size; lateral error
    J += [(chain_run, dict(shelf='high', depth=100.0, kg=0.30, hot=True, volt=11.0, arm_mass_scale=1.2, aim=A, tag='_hot11V_x1.2')),
          (chain_run, dict(shelf='high', depth=100.0, kg=0.25, hot=True, volt=11.0, arm_mass_scale=1.2, aim=A, tag='_hot11V_x1.2')),
          (chain_run, dict(shelf='high', depth=150.0, kg=0.08, hot=True, volt=11.0, arm_mass_scale=1.2, aim=A, tag='_hot11V_x1.2')),
          (chain_run, dict(shelf='high', depth=150.0, kg=0.05, hot=True, volt=11.0, arm_mass_scale=1.2, aim=A, tag='_hot11V_x1.2')),
          (chain_run, dict(shelf='high', depth=100.0, kg=0.30, arm_mass_scale=1.2, aim=A, demand=True, tag='_x1.2_demand')),
          (chain_run, dict(shelf='high', depth=100.0, kg=0.25, arm_mass_scale=1.2, aim=A, demand=True, tag='_x1.2_demand')),
          (chain_run, dict(shelf='high', depth=150.0, kg=0.08, arm_mass_scale=1.2, aim=A, demand=True, tag='_x1.2_demand')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, shift=5.0, true_err=10.0, aim=A, tag='_shift+5_err+10')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, shift=-10.0, true_err=-10.0, aim=A, tag='_shift-10_err-10')),
          (chain_run, dict(shelf='low', depth=150.0, kg=0.08, shift=5.0, true_err=10.0, aim=A, tag='_shift+5_err+10')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, pad_mu=0.40, aim=A, tag='_padmu0.40')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, pad_mu=0.30, aim=A, tag='_padmu0.30')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, size=(0.060, 0.060, 0.110), aim=A, tag='_60x60x110')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, size=(0.080, 0.050, 0.100), aim=A, tag='_w80')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, lat_err=10.0, aim=A, tag='_lat+10')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, lat_err=-10.0, aim=A, tag='_lat-10')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, lat_err=5.0, size=(0.050, 0.050, 0.100), tag='_shipped_w50_lat+5')),
          (chain_run, dict(shelf='low', depth=100.0, kg=0.30, lat_err=-5.0, size=(0.050, 0.050, 0.100), tag='_shipped_w50_lat-5'))]
    for where in ('stow', 'hover_high', 'grasp_low', 'grasp_high', 'carry_high', 'drop'):
        for fr in (0.05, 0.30):
            J.append((power_off, dict(where=where, fric=fr, kg=0.0 if where in ('stow', 'hover_high') else 0.30)))
    J += [(lift_stroke, (False,)), (chain_lift_carry, ()), (stage_stroke, (2.6,)), (stage_stroke, (3.5,)),
          (stage_stroke, (2.6, 0.30, 'low')), (lift_power_off_top, ())]
    for b in (0, 4):
        for dd in (0, 45, 90, 135, 180, 225, 270, 315):
            J.append((push, (dd, b)))
        for dd in (0, 90, 180, 270):
            J.append((push, (dd, b, 10.0, True)))
    J += [(push, (0, 0, 10.0, True, 0.30, 1.0)), (push, (270, 0, 10.0, True, 0.30, 1.0))]
    J += [(drive_sill, ('bevel13',)), (drive_sill, ('square13',)), (drive_sill, ('bevel13', 0.39, 0.0))]
    return J


def capture(aim, w, lat, shelf='low'):
    """Grasp capture band: item w (along the closing axis = CAD Y = robot x) placed lat mm off the planned line."""
    r = chain_run(shelf=shelf, depth=80.0, kg=0.25, x_drop=220.0, size=(w, 0.050, 0.100), aim=aim, lat_err=lat,
                  tag='_cap_w%.0f_lat%+.0f' % (1000 * w, lat))
    keep = ('name', 'case', 'item_in_basket', 'item_lost_at', 'item_slip_max_mm', 'grip_q_closed', 'events', 'error')
    return {k: r[k] for k in keep if k in r}


def JOBS_CAPTURE():
    return [(capture, (aim, w, lat)) for aim in (0.0, 8.0, 12.0, 16.0, 20.0) for w in (0.050, 0.060, 0.066)
            for lat in (-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0)]


def _name(job):
    fn, a = job
    return fn.__name__ + (json.dumps(a, sort_keys=True) if isinstance(a, dict) else str(a))


def _run(job):
    fn, a = job
    try:
        return fn(**a) if isinstance(a, dict) else fn(*a)
    except Exception:  # noqa: BLE001
        return dict(name=_name(job), error=traceback.format_exc())


if __name__ == '__main__':
    out = sys.argv[2] if len(sys.argv) > 2 else 'so100.json'
    nw = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    sel = sys.argv[4] if len(sys.argv) > 4 else ''
    jobs = JOBS_CAPTURE() if sel == 'CAPTURE' else [j for j in JOBS() if sel in _name(j)]
    with Pool(nw) as p:
        res = p.map(_run, jobs, chunksize=1)
    json.dump(res, open(out, 'w'), indent=1, default=str)
    for r in res:
        print(json.dumps(r, default=str)[:600])

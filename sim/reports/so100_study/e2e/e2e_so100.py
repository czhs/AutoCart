"""SO-100 module for the e2e twin (END_EFFECTOR = so100). Scratch copy for sim/reports/so100.md; sim/e2e is untouched.

  * robot: the rev3 twin (e2e_rev3.robot_xml, no elbow) with the gripper box / fingers replaced by the SO-100 module of
    sim/model/autocart_so100.xml (integration v5): deck plate + rest pad (CAD so100_rest) on arm_link, the SO-100 subtree
    (vendor meshes, CAD masses), finger pads (vendor jaws have no collision). Dummy elbow / finger joints keep the
    SimWorld API (they carry nothing and touch nothing).
  * StsPtyBus: a Feetech STS3215 bus on a pty (instruction packets PING / READ / WRITE / SYNC_READ / SYNC_WRITE) so the
    REAL so100_driver (fake:=false, its own SerialBus) talks to MuJoCo exactly as to /dev/autocart_so100. Servo physics as
    sim/reports/so100_study/so100_sim.py (STS profile, PD, Torque_Limit duty cap with back-EMF, overload protection).
    Bus power (elec rev C8, default): ALWAYS-ON bus (F7 on BUS_AO): an e-stop does not cut it, the servos keep torque and
    hold (the so100_driver stops commanding). E2E_SO100_BUS=sw reproduces the pre-C8 relay bus (e-stop -> limp).
  * Rev C8: there is no SO100_STOWED lever any more (stowed = the driver's encoder flag). The block below still feeds the
    emulator's ELBOW_STOWED slot for the legacy elbow-path tests only; nothing gates on it for the SO-100.
"""
import math
import os
import re
import threading
import termios
import tty
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STS_PATH_ENV = 'E2E_SO100_PORT'
STALL12, W0, KP, KD = 2.94, 4.72, 40.0, 1.0
BUS_ON_RELAY = os.environ.get('E2E_SO100_BUS', 'ao') == 'sw'     # rev C8 default: the SO-100 bus is always-on
STEPS = 4096
RAD = 2 * math.pi / STEPS
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
STOW_Q = (0.0, 0.10, 0.0, 0.96, 0.0, 0.0)
CT = {'Torque_Enable': (40, 1), 'Acceleration': (41, 1), 'Goal_Position': (42, 2), 'Goal_Speed': (46, 2),
      'Torque_Limit': (48, 2), 'Lock': (55, 1), 'Present_Position': (56, 2), 'Present_Speed': (58, 2),
      'Present_Load': (60, 2), 'Max_Torque_Limit': (16, 2), 'Protective_Torque': (34, 1), 'Protection_Time': (35, 1),
      'Overload_Torque': (36, 1), 'Model_Number': (3, 2), 'ID': (5, 1), 'Max_Position_Limit': (11, 2),
      'Max_Voltage_Limit': (14, 1), 'Min_Voltage_Limit': (15, 1), 'Moving': (66, 1)}
SIGN = {'Present_Load': 10, 'Present_Speed': 15, 'Goal_Speed': 15}


def so100_src():
    return os.environ.get('E2E_SO100_MJCF', os.path.join(HERE, '..', '..', '..', 'model', 'autocart_so100.xml'))


# ============================================================================================ robot XML
def _module_xml(pad_mu):
    """-> (assets xml, arm_link children xml, contact xml) from autocart_so100.xml."""
    src = os.path.abspath(so100_src())
    mdir = os.path.join(os.path.dirname(src), 'meshes_so100')
    s = open(src).read()
    root = ET.fromstring(s)
    assets = []
    for me in root.iter('mesh'):
        if me.get('name', '').startswith('so100_'):
            assets.append('<mesh name="%s" file="%s"/>' % (me.get('name'), os.path.join(mdir, me.get('file'))))
    mats = {m.get('name'): m.get('rgba') for m in root.iter('material')}
    base = next(b for b in root.iter('body') if b.get('name') == 'so100_base')
    for g in list(base.iter('geom')):
        if g.get('class') == 'visual':
            g.attrib.pop('class')
            g.set('contype', '0'); g.set('conaffinity', '0'); g.set('group', '2'); g.set('mass', '0')
            g.set('rgba', mats.get(g.attrib.pop('material', ''), '0.8 0.8 0.8 1'))
        elif g.get('name', '').endswith('_col'):
            g.set('contype', '2'); g.set('conaffinity', '17'); g.set('group', '3'); g.set('mass', '0')
            g.set('rgba', '0.9 0.8 0.1 0.3')
    for j in base.iter('joint'):
        j.attrib.pop('actuatorfrcrange', None)
    pad = dict(type='box', contype='8', conaffinity='1', condim='4', friction='%.3f 0.01 0.0001' % pad_mu,
               rgba='0.2 0.2 0.9 1', mass='0', group='1')
    for b in base.iter('body'):
        if b.get('name') == 'so100_gripper':
            ET.SubElement(b, 'geom', dict(pad, name='pad_fixed', pos='0.01475 -0.086 0', size='0.00525 0.020 0.008'))
        if b.get('name') == 'so100_jaw':
            ET.SubElement(b, 'geom', dict(pad, name='pad_moving', pos='-0.007 -0.072 0', size='0.005 0.012 0.007'))
    sub = ET.tostring(base, encoding='unicode')
    children = '\n'.join([
        '<geom name="so100_deck" class="robot" contype="18" type="box" pos="0 0.2705 0.116" size="0.06 0.0845 0.016" mass="0.18"/>',
        '<geom name="so100_rest" class="robot" contype="18" type="box" pos="0.008 0.314 0.17725" size="0.026 0.010 0.04525" mass="0.036"/>',
        sub,
        # dummies for the SimWorld / emulator API (elbow module joints): massless-ish, never collide, hidden
        '<site name="gripper_tof" pos="0 0.30 0.30" xyaxes="-1 0 0 0 0 -1"/>',
        '<body name="elbow_dummy" pos="0 0.30 0.25"><joint name="elbow_joint" type="hinge" axis="0 0 1" range="-0.02 3.16" damping="0.05"/>'
        '<geom name="elbow_dummy_g" type="sphere" size="0.003" mass="0.001" contype="0" conaffinity="0" group="4"/></body>',
        '<body name="right_finger_link" pos="0 0.30 0.25"><joint name="right_finger_joint" type="slide" axis="1 0 0" range="-0.001 0.001" damping="4"/>'
        '<geom name="right_finger" type="sphere" size="0.003" mass="0.001" contype="0" conaffinity="0" group="4"/></body>',
        '<body name="left_finger_link" pos="0 0.30 0.25"><joint name="left_finger_joint" type="slide" axis="1 0 0" range="0 0.107" damping="2"/>'
        '<geom name="left_finger" type="sphere" size="0.003" mass="0.001" contype="0" conaffinity="0" group="4"/></body>'])
    contact = '<contact>%s</contact>' % ''.join(
        '<exclude body1="%s" body2="%s"/>' % (e.get('body1'), e.get('body2')) for e in root.iter('exclude'))
    return '\n'.join(assets), children, contact


def patch_mjcf(xml, x0, y0, yaw0, lim, pert, cam_fovy):
    """rev3 twin (no elbow) -> SO-100 module on arm_link."""
    import e2e_rev3
    lim2 = dict(lim)
    lim2.pop('elbow', None)
    xml = e2e_rev3.patch_mjcf(xml, x0, y0, yaw0, lim2, pert, cam_fovy)
    pad_mu = (pert or {}).get('pad_mu', 0.64)
    assets, children, contact = _module_xml(pad_mu)
    # the rev3 twin's moving-stage box is the elbow module's moving 2020 bar (NOT fitted with the SO-100 module): the
    # SO-100 rides on the universal carrier only (CAD autocart_so100.xml arm_link geom `carrier`)
    i0 = xml.index('<geom name="arm_moving_stage"')
    i1 = xml.index('/>', i0) + 2
    xml = xml[:i0] + ('<geom name="carrier" class="robot" contype="18" type="box" pos="0.015893 0.2941 0.0735" '
                      'size="0.026107 0.0751 0.0465" mass="0.25"/>') + xml[i1:]
    a = xml.index('<geom name="gripper_body"')
    b = xml.index('</body>', xml.index('<body name="left_finger_link"')) + len('</body>')
    xml = xml[:a] + children + xml[b:]
    xml = xml.replace('</asset>', assets + '\n  </asset>', 1)
    xml = xml.replace('</equality>', '</equality>\n  ' + contact, 1)
    # robot structure the SO-100 links may hit: carrier / spine / chassis / basket get the contype 16 bit
    for g in ('arm_spine', 'carriage', 'chassis', 'basket_floor', 'basket_wall_f', 'basket_wall_b',
              'basket_wall_l', 'basket_wall_r', 'mast'):
        xml = xml.replace('<geom name="%s" class="robot"' % g, '<geom name="%s" class="robot" contype="18"' % g, 1)
    # funnel lip on the basket rear rim (CAD bin_funnel_clip, z 204..219)
    xml = xml.replace('<geom name="basket_wall_b"', '<geom name="basket_lip" class="robot" contype="18" type="box" '
                      'pos="-0.2075 -0.205 0.2115" size="0.0075 0.123 0.0075" mass="0.01"/>\n      <geom name="basket_wall_b"', 1)
    return xml


# ============================================================================================ STS bus on MuJoCo
def _le(v, n):
    v = int(v)
    return bytes([v & 0xFF]) if n == 1 else bytes([v & 0xFF, (v >> 8) & 0xFF])


def _enc(name, v):
    bit = SIGN.get(name)
    if bit is None:
        return int(v)
    v = int(v)
    return (abs(v) & ((1 << bit) - 1)) | ((1 << bit) if v < 0 else 0)


def _dec(name, raw):
    bit = SIGN.get(name)
    if bit is None:
        return raw
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


class Servo:
    def __init__(self, sid, joint, qadr, dof, q_A):
        self.id, self.joint, self.qadr, self.dof, self.q_A = sid, joint, qadr, dof, q_A
        self.reg = bytearray(80)
        for n, v in (('Model_Number', 777), ('ID', sid), ('Max_Position_Limit', 4095), ('Max_Voltage_Limit', 140),
                     ('Min_Voltage_Limit', 45), ('Max_Torque_Limit', 1000), ('Protective_Torque', 20),
                     ('Protection_Time', 200), ('Overload_Torque', 80), ('Lock', 1)):
            self.set(n, v)
        self.set('Torque_Limit', 1000)
        self.sp, self.spv, self.tau, self.duty = None, 0.0, 0.0, 0.0
        self.over_t, self.protect, self.clear_t, self.trips = 0.0, False, 0.0, 0
        self.tau_pk = 0.0

    def set(self, name, v):
        a, n = CT[name]
        self.reg[a:a + n] = _le(_enc(name, v), n)

    def get(self, name):
        a, n = CT[name]
        raw = self.reg[a] | ((self.reg[a + 1] << 8) if n == 2 else 0)
        return _dec(name, raw)

    def to_q(self, raw):
        return self.q_A + (raw - 2048) * RAD

    def to_raw(self, q):
        return int(round(min(4095, max(0, 2048 + (q - self.q_A) / RAD))))


class StsPtyBus:
    """STS3215 x 6 on a pty, physics in MuJoCo. physics() is called by the sim thread before every mj_step."""

    def __init__(self, world, path, log=print):
        import mujoco
        self.w, self.m, self.d, self.log = world, world.m, world.d, log
        self.lock = threading.Lock()
        self.servos = {}
        for k, j in enumerate(JOINTS):
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, 'so100_' + j)
            self.servos[k + 1] = Servo(k + 1, j, self.m.jnt_qposadr[jid], self.m.jnt_dofadr[jid], STOW_Q[k])
        # the arm starts seated on its rest (stow contact pose), jaw closed
        for s in self.servos.values():
            self.d.qpos[s.qadr] = s.q_A
            s.sp = s.q_A
        mujoco.mj_forward(self.m, self.d)
        self.rest = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, 'so100_rest')
        self.ua = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, 'so100_upper_arm_col')
        self.mj = mujoco
        self.fromto = np.zeros(6)
        self.seated = True
        self.n = 0
        self.powered = True
        self.packets = 0
        self.master, slave = os.openpty()
        tty.setraw(slave)
        attr = termios.tcgetattr(slave)
        attr[3] &= ~termios.ECHO
        termios.tcsetattr(slave, termios.TCSANOW, attr)
        self.slave_name = os.ttyname(slave)
        self._slave_fd = slave
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        os.symlink(self.slave_name, path)
        self.path = path
        threading.Thread(target=self._serve, daemon=True, name='sts_pty').start()
        log('so100 STS bus: %s -> %s (6 servos, physics in MuJoCo)' % (path, self.slave_name))

    # ---------------- physics (sim thread)
    def physics(self, dt):
        d = self.d
        powered = (not self.w.estop) if BUS_ON_RELAY else True       # rev C8: bus on BUS_AO (power loss not modelled)
        if not self.w.estop:
            self._v_bat = max(0.0, self.w.vsw_mV / 1000.0)              # vsw reads the pack while the relay is closed
        volt = getattr(self, '_v_bat', 12.6) if powered else 0.0
        stall = STALL12 * volt / 12.0
        w0 = W0 * max(volt, 1.0) / 12.0
        with self.lock:
            if not powered and self.powered:
                for s in self.servos.values():       # bus power cut: torque off, RAM registers lost
                    s.reg[40] = 0
                    s.set('Torque_Limit', s.get('Max_Torque_Limit'))
            self.powered = powered
            for s in self.servos.values():
                q, w = float(d.qpos[s.qadr]), float(d.qvel[s.dof])
                if not (powered and s.reg[40]):
                    s.sp, s.spv, s.tau, s.duty = q, 0.0, 0.0, 0.0
                    d.qfrc_applied[s.dof] = 0.0
                else:
                    goal = s.to_q(s.get('Goal_Position'))
                    acc = s.get('Acceleration') * 100.0 * RAD or 1e6
                    gs = s.get('Goal_Speed')
                    vmax = w0 if gs == 0 else min(w0, abs(gs) * RAD)
                    err = goal - s.sp
                    vd = math.copysign(min(vmax, math.sqrt(2 * acc * abs(err)), abs(err) / dt), err)
                    s.spv += max(-acc * dt, min(acc * dt, vd - s.spv))
                    s.sp += s.spv * dt
                    tau = KP * (s.sp - q) + KD * (s.spv - w)
                    tl = min(s.get('Torque_Limit'), s.get('Max_Torque_Limit')) / 1000.0
                    if s.protect:
                        tl = min(tl, s.get('Protective_Torque') / 100.0)
                    mot = stall * max(0.0, tl - abs(w) / w0)
                    brk = stall * (tl + abs(w) / w0)
                    hi = mot if w >= 0 else brk
                    lo = brk if w > 0 else mot
                    tc = max(-lo, min(hi, tau))
                    s.tau = tc
                    s.tau_pk = max(s.tau_pk, abs(tc))
                    s.duty = tc / max(stall, 1e-6) + w / w0
                    if abs(s.duty) * 100 > s.get('Overload_Torque'):
                        s.over_t += dt
                        if not s.protect and s.over_t > s.get('Protection_Time') * 0.01:
                            s.protect, s.trips = True, s.trips + 1
                            self.log('so100 STS: servo %d (%s) overload protection -> %d %%' % (
                                s.id, s.joint, s.get('Protective_Torque')))
                    else:
                        s.over_t = 0.0
                    if s.protect:
                        s.clear_t = s.clear_t + dt if abs(tau) < stall * s.get('Protective_Torque') / 100.0 else 0.0
                        if s.clear_t > 0.5:
                            s.protect, s.clear_t = False, 0.0
                    d.qfrc_applied[s.dof] = tc
                s.set('Present_Position', s.to_raw(q))
                s.set('Present_Speed', int(round(max(-32000, min(32000, w / RAD)))))
                s.set('Present_Load', int(max(-1000, min(1000, round(1000 * s.duty)))))
                s.reg[62] = int(round(volt * 10)) & 0xFF
                s.reg[63] = 35
                s.set('Moving', 1 if abs(w) > 0.02 else 0)
        self.n += 1
        if self.n % 25 == 0:                         # SO100_STOWED lever (closes <= 3.5 mm over the pad; 3 mm used)
            dist = self.mj.mj_geomDistance(self.m, d, self.rest, self.ua, 0.05, self.fromto)
            self.seated = dist < 0.003

    # ---------------- pty server
    def _reply(self, sid, params=b'', err=0):
        body = bytes([sid, len(params) + 2, err]) + bytes(params)
        os.write(self.master, b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF]))

    def _handle(self, sid, ins, p):
        if not self.powered:
            return
        self.packets += 1
        with self.lock:
            if ins == 0x01 and sid in self.servos:
                self._reply(sid)
            elif ins == 0x02 and sid in self.servos:
                a, n = p[0], p[1]
                self._reply(sid, self.servos[sid].reg[a:a + n])
            elif ins == 0x03:
                a, data = p[0], p[1:]
                for s in ([self.servos[sid]] if sid in self.servos else list(self.servos.values()) if sid == 0xFE else []):
                    self._write(s, a, data)
                if sid in self.servos:
                    self._reply(sid)
            elif ins == 0x83:
                a, n = p[0], p[1]
                k = 2
                while k + 1 + n <= len(p):
                    s = self.servos.get(p[k])
                    if s is not None:
                        self._write(s, a, p[k + 1:k + 1 + n])
                    k += 1 + n
            elif ins == 0x82:
                a, n = p[0], p[1]
                for i in p[2:]:
                    if i in self.servos:
                        self._reply(i, self.servos[i].reg[a:a + n])

    @staticmethod
    def _write(s, a, data):
        if a <= 39 and s.reg[55]:
            return
        s.reg[a:a + len(data)] = bytes(data)
        if a <= 42 < a + len(data):
            s.reg[40] = 1

    def _serve(self):
        buf = b''
        while True:
            try:
                chunk = os.read(self.master, 512)
            except OSError:
                return
            buf += chunk
            while True:
                i = buf.find(b'\xff\xff')
                if i < 0:
                    buf = buf[-1:]
                    break
                while i + 2 < len(buf) and buf[i + 2] == 0xFF:
                    i += 1
                if len(buf) < i + 4:
                    buf = buf[i:]
                    break
                sid, ln = buf[i + 2], buf[i + 3]
                end = i + 4 + ln
                if len(buf) < end:
                    buf = buf[i:]
                    break
                body = buf[i + 2:end - 1]
                if (~sum(body)) & 0xFF == buf[end - 1] and ln >= 2:
                    self._handle(sid, buf[i + 4], buf[i + 5:end - 1])
                buf = buf[end:]

    def summary(self):
        return {s.joint: dict(tau_peak=round(s.tau_pk, 3), trips=s.trips) for s in self.servos.values()}

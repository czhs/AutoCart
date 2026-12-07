"""SO-100 driver core (no ROS): bus I/O, safety gate, joint-path execution, load / voltage / comm watchdogs.

The rclpy node (driver_node.py) only wires this to topics, services and the action. Hard rules (B_final loads.md 7 and
elec_sw.md 5, applied identically to teleop and missions):
  * NO write at all while the bus is not answering ("powered" false) or the gate is closed at enable time; enabling is
    snap-free: Torque_Limit + Acceleration first, Goal_Position = Present_Position, then Torque_Enable = 1.
  * Gate = ESP32 ARMED, no e-stop (elec rev C9: there is no hardware e-stop any more, the flag stays false), 10.5 V < V_bus < 13.8 V (surface charge: wait), calibrated (real bus).
  * Gate closes while enabled (DISARMED / FAULT / tilt): one freeze write (goal = present), the running path is aborted.
    A freeze never relaxes a grip: while the last gripper command was a close, the gripper keeps its close goal (only the
    five arm joints are frozen), so a people-HOLD / cancel / stop with an item in the jaws keeps the squeeze.
    Software stop (DISARM / STOP; elec rev C9: no hardware e-stop): the SO-100 12 V bus is on the ALWAYS-ON battery bus
    (F7): the gate closes, the running path is aborted with one freeze write (goal = present) and the torque STAYS ON:
    the arm holds its pose (and the item) instead of folding. No further goal is written until the gate re-opens.
    Unplugging the battery (J1) or F7 blown silences the servos -> comm lost -> no writes until they answer again, then
    the next enable re-runs the snap-free sequence (the arm goes limp: support it before pulling J1 with it raised).
  * Stowed (rev C8: the SO100_STOWED lever switch is deleted): `is_seated()` = every arm joint within stow_tol of
    stow_q, from the encoders. Published as `stowed` (and `seated`) in /so100/status; the bridge uses it for the base
    interlock and R9 (TCP_CLEAR), the mission before every drive and stage HOME.
  * R1 workspace: every commanded point keeps the TCP <= 230 mm horizontally from the shoulder-lift axis and <= 1050 mm
    above the floor. A path that leaves it is REJECTED (error WORKSPACE), never silently clamped.
  * R3: Present_Load above the gravity model by > load_trip_pct of stall for > load_trip_s -> load_trip_action:
    'warn' (default until the day-1 load log sets the threshold: log + status only) or 'freeze' (freeze + OVERLOAD, latched;
    torque stays on, the mission asks the operator, Resume re-enables). Present_Load is drive DUTY, not torque (it rises
    with speed), so a joint is only evaluated while |speed| < load_speed_gate.
    Torque_Limit 50 % on shoulder_lift / elbow_flex / wrist_flex unless the gripper reports a grasp; 30 % on every joint
    while the arm is seated at the stow pose and idle (driving); gripper grip_hold_torque_limit (25 %) once a close stalled
    on an item (deterministic hold, independent of the EEPROM overload registers), back to its close limit for the next close.
  * R4: Acceleration register ~20 on every joint; shoulder_pan Torque_Limit 35 %, wrist_roll 50 %.
  * Ground-fault guard: |Present_Voltage - ESP32 battery voltage| > 1 V while moving -> relax + fault. Elec rev C9: the
    ESP32 no longer measures the battery (vbus_ref None), so this guard is skipped; undervoltage (v_min_run) stays.
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import constants_gen as CG
from . import sts
from .calib import Calibration
from .kinematics import ARM5, JOINTS, So100Kinematics

# result codes (= autocart_interfaces/FollowJointPath)
SUCCESS, INVALID_JOINT, OUT_OF_LIMITS, NOT_ENABLED, ESTOP, TIMEOUT, PREEMPTED, FAULT, GRIP_CONTACT, OVERLOAD, \
    WORKSPACE = 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11


@dataclass
class DriverConfig:
    rate_hz: float = 50.0
    vmax: dict = field(default_factory=lambda: {'shoulder_pan': 1.2, 'shoulder_lift': 1.2, 'elbow_flex': 1.4,
                                                'wrist_flex': 1.8, 'wrist_roll': 2.0, 'gripper': 2.0})
    accel_reg: int = 20                 # x 100 steps/s^2 = 3.07 rad/s^2 (R4)
    ramp_s: float = 0.5                 # path speed ramp in / out (= vmax / servo acceleration)
    torque_limit: dict = field(default_factory=lambda: {'shoulder_pan': 35.0, 'shoulder_lift': 100.0,
                                                        'elbow_flex': 100.0, 'wrist_flex': 100.0,
                                                        'wrist_roll': 50.0, 'gripper': 50.0})
    empty_torque_limit: float = 50.0    # R3: shoulder_lift / elbow_flex / wrist_flex while no grasp is reported
    seated_torque_limit: float = 30.0   # every joint while seated at the stow pose and idle (driving)
    grip_hold_torque_limit: float = CG.GRIP_HOLD_TORQUE_PCT   # gripper while holding an item (after the close stalled)
    stow_q: tuple = CG.STOW_Q           # contact pose on the deck rest (spec SO100_STOW_Q_RAD)
    stow_tol: float = 0.08              # rad, every arm joint within this of stow_q = seated
    v_enable: tuple = (10.5, 13.8)      # torque gate (elec_sw 4: no torque above 13.8 V surface charge)
    v_min_run: float = 10.0             # brown-out while enabled -> relax + fault
    v_ground_diff: float = 1.0          # |V_servo - V_battery(ESP32)| while moving -> relax + fault
    stall_nm: float = 2.94              # STS3215 12 V stall (30 kg.cm) = 100 % load
    load_trip_pct: float = 30.0         # R3
    load_trip_s: float = 0.2
    load_trip_action: str = 'warn'      # warn | freeze (set the threshold from the day-1 load log first)
    load_speed_gate: float = 0.2        # rad/s: Present_Load (duty) is only compared with the model below this speed
    payload_kg: float = CG.ITEM_MAX_KG_FRONT   # gravity model while holding (item cap, front row)
    settle_tol: float = 0.06            # rad, path end reached
    settle_timeout: float = 2.0
    grip_open: float = 1.2              # rad (URDF gripper joint), jaw ~85 mm
    release_ok: float = 0.9             # rad: an OPEN counts as done from here (jaw touching the item / bin wall
                                        # cannot reach grip_open; close-out CR-SO100-SIM7, sim e2e saw a 2 s timeout abort)
    grip_close: float = -0.15           # close target: past the closed stop, so the jaw always stalls (item or stop)
    grip_stow: float = 0.0
    grip_hold_min: float = 0.25         # gripper angle above this after a close = holding (torque policy only)
    grip_stall_s: float = 0.25          # no progress for this long while closing = contact / stop
    r1_max_mm: float = 230.0
    tcp_z_max_mm: float = 1050.0
    lift_stale_s: float = 1.0           # R1 z check: lift_joint older than this = unknown
    comm_fail_n: int = 3
    require_calibrated: bool = True


class So100Driver:
    def __init__(self, bus, calib: Calibration, cfg: DriverConfig = None, kin: So100Kinematics = None,
                 clock=time.monotonic, log=None):
        self.bus = bus
        self.cal = calib
        self.cfg = cfg or DriverConfig()
        self.K = kin or So100Kinematics()
        self.clock = clock
        self.log = log or (lambda level, msg: None)
        self.ids = calib.ids()
        self.id2j = calib.id_to_joint()
        self.q = {}                       # joint -> rad (latest read)
        self.speed = {}
        self.load = {}                    # joint -> % of stall (signed)
        self.volt = float('nan')
        self.temp = {}
        self.powered = False              # all servos answered within the last comm_fail_n ticks
        self.enabled = False              # torque on (we turned it on and the bus never dropped since)
        self.want_enabled = False
        self.armed = False                # ESP32 mode ARMED
        self.estop = False
        self.tilt = False
        self.vbus_ref = None              # ESP32 battery voltage (V) or None
        self.z_arm_mm = None              # lift_joint (mm) for the R1 z check
        self.z_arm_t = None               # clock() of that value
        self.load_model = {}              # joint -> gravity model (% of stall)
        self.load_over_max = {}           # joint -> max (|load| - model) seen while below the speed gate (day-1 log)
        self.load_warnings = 0
        self._load_warn_t = -1e9
        self.fault = ''                   # latched (OVERLOAD, undervoltage, ground fault); cleared by enable(True)
        self._fails = 0
        self._over = {}
        self._uv_t = None
        self.motion = None
        self.last_result = None
        self._goal = {}                   # joint -> last written goal (rad)
        self._tl_written = {}
        self._grip_cmd = 'unknown'        # last gripper command: open | close | stow
        self.holding = False
        self._mid = 0                     # motion id (action goal <-> result)

    # ------------------------------------------------------------------ inputs from the node
    def set_robot_state(self, armed, estop=False, tilt=False, vbus_ref=None):
        self.armed, self.estop, self.tilt = bool(armed), bool(estop), bool(tilt)
        self.vbus_ref = vbus_ref

    def set_lift(self, z_arm_m):
        self.z_arm_mm = None if z_arm_m is None else 1000.0 * float(z_arm_m)
        self.z_arm_t = None if z_arm_m is None else self.clock()

    def lift_mm(self):
        """lift_joint (mm) if fresh, else None."""
        if self.z_arm_mm is None or self.z_arm_t is None or self.clock() - self.z_arm_t > self.cfg.lift_stale_s:
            return None
        return self.z_arm_mm

    def gate_ok(self):
        return self.armed and not self.estop and not self.tilt

    def gate_reason(self):
        if self.estop:
            return 'e-stop'
        if not self.armed:
            return 'robot not ARMED'
        if self.tilt:
            return 'tilt fault'
        return ''

    # ------------------------------------------------------------------ bus helpers
    def _read_feedback(self):
        ids = [self.ids[j] for j in JOINTS]
        try:
            r = self.bus.sync_read(sts.FEEDBACK_ADDR, sts.FEEDBACK_LEN, ids)
        except sts.BusError:
            r = {}
        if len(r) != len(ids):
            self._fails += 1
            if self._fails >= self.cfg.comm_fail_n and self.powered:
                self._comm_lost('servos %s not answering' % sorted(set(ids) - set(r)))
            return False
        self._fails = 0
        vs = []
        for sid, (data, err) in r.items():
            j = self.id2j[sid]
            raw = sts.from_le(data[0:2])
            self.q[j] = self.cal.joints[j].to_q(raw)
            sign = self.cal.joints[j].sign
            self.speed[j] = sign * sts.decode_sign('Present_Speed', sts.from_le(data[2:4])) * sts.RAD_PER_STEP
            self.load[j] = sign * sts.decode_sign('Present_Load', sts.from_le(data[4:6])) / 10.0
            vs.append(data[6] / 10.0)
            self.temp[j] = data[7]
        self.volt = float(np.mean(vs))
        if not self.powered:
            self.powered = True
            self.log('info', 'SO-100 bus answering (%.1f V)' % self.volt)
        return True

    def _comm_lost(self, why):
        self.powered = False
        self.enabled = False                      # servos may have lost power: torque state unknown
        self._goal = {}
        self._tl_written = {}
        self.log('warn', 'SO-100 comm lost (%s): no writes until it answers again' % why)
        self._abort(FAULT, 'comm lost: %s' % why)

    def _write_goals(self, qd):
        vals = {}
        for j, v in qd.items():
            vals[self.ids[j]] = sts.le(self.cal.joints[j].to_raw(v), 2)
            self._goal[j] = v
        if vals:
            self.bus.sync_write(sts.CT['Goal_Position'][0], 2, vals)

    def _write_reg(self, name, per_joint):
        a, n = sts.CT[name]
        self.bus.sync_write(a, n, {self.ids[j]: sts.le(sts.encode_sign(name, v), n) for j, v in per_joint.items()})

    def _torque_policy(self):
        """R3/R4 torque limits (0.1 % units) for the current state."""
        c = self.cfg
        seated = self.motion is None and self.is_seated()
        out = {}
        for j in JOINTS:
            pct = c.torque_limit[j]
            if j in ('shoulder_lift', 'elbow_flex', 'wrist_flex') and not self.holding:
                pct = min(pct, c.empty_torque_limit)
            if j == 'gripper' and self.holding and self._grip_cmd == 'close':
                pct = min(pct, c.grip_hold_torque_limit)
            if seated:
                pct = min(pct, c.seated_torque_limit)
            out[j] = int(round(10.0 * pct))
        return out

    def _apply_torque_policy(self):
        tl = self._torque_policy()
        changed = {j: v for j, v in tl.items() if self._tl_written.get(j) != v}
        if changed:
            self._write_reg('Torque_Limit', changed)
            self._tl_written.update(changed)

    # ------------------------------------------------------------------ state queries
    def is_seated(self):
        if not self.q:
            return False
        return all(abs(self.q[j] - self.cfg.stow_q[k]) <= self.cfg.stow_tol for k, j in enumerate(ARM5))

    def positions(self):
        return dict(self.q)

    def status(self):
        return dict(powered=self.powered, enabled=self.enabled, want_enabled=self.want_enabled, gate=self.gate_ok(),
                    gate_reason=self.gate_reason(), fault=self.fault, volt=None if math.isnan(self.volt) else
                    round(self.volt, 2), seated=self.is_seated(), stowed=self.is_seated(), holding=self.holding,
                    calibrated=self.cal.calibrated, moving=self.motion is not None,
                    speed={j: round(v, 3) for j, v in self.speed.items()},
                    load_model_pct={j: round(v, 1) for j, v in self.load_model.items()},
                    load_over_max_pct={j: round(v, 1) for j, v in self.load_over_max.items()},
                    load_trip_action=self.cfg.load_trip_action, load_warnings=self.load_warnings,
                    label=self.motion['label'] if self.motion else '',
                    load_pct={j: round(v, 1) for j, v in self.load.items()},
                    temp_c=dict(self.temp), torque_limit_pct={j: v / 10.0 for j, v in self._tl_written.items()})

    # ------------------------------------------------------------------ enable / relax
    def enable(self, on):
        """-> (ok, message). on=True also clears a latched fault (operator action)."""
        if not on:
            self.want_enabled = False
            self._abort(PREEMPTED, 'relaxed')
            if self.powered:
                try:
                    self._write_reg('Torque_Enable', {j: 0 for j in JOINTS})
                except sts.BusError:
                    pass
            self.enabled = False
            return True, 'torque off'
        self.want_enabled = True
        self.fault = ''
        return self._try_enable()

    def _try_enable(self):
        c = self.cfg
        if self.enabled:
            return True, 'already enabled'
        if not self.powered and not self._read_feedback():
            return False, 'SO-100 bus not answering (bus power / USB)'
        if c.require_calibrated and not self.cal.calibrated:
            return False, 'so100_calib.json is a template: run so100_calibrate (jig step) first'
        if c.require_calibrated and any(abs(self.cal.joints[j].q_A - c.stow_q[k]) > 1e-3 for k, j in enumerate(ARM5)):
            return False, ('so100_calib.json pose A %s != the stow contact pose %s (rev 3 rest pad): re-run the jig step' %
                           ([round(self.cal.joints[j].q_A, 3) for j in ARM5], [round(v, 3) for v in c.stow_q[:5]]))
        if not self.gate_ok():
            return False, 'gate closed: %s' % self.gate_reason()
        if not (c.v_enable[0] < self.volt < c.v_enable[1]):
            return False, 'bus voltage %.1f V outside %.1f..%.1f (surface charge: wait)' % (self.volt, *c.v_enable)
        if self.fault:
            return False, 'fault latched: %s' % self.fault
        try:
            self._tl_written = {}
            self._apply_torque_policy()
            self._write_reg('Acceleration', {j: c.accel_reg for j in JOINTS})
            self._write_reg('Goal_Speed', {j: 0 for j in JOINTS})
            self._read_feedback()
            self._write_goals(dict(self.q))                      # goal = present: no snap
            self._write_reg('Torque_Enable', {j: 1 for j in JOINTS})
        except sts.BusError as e:
            return False, 'bus error while enabling: %s' % e
        self.enabled = True
        self.log('info', 'SO-100 torque on at present position (%.1f V)' % self.volt)
        return True, 'enabled'

    def _freeze(self):
        """goal = present for the arm; the gripper keeps a close goal (never relax a grip on a freeze)."""
        if self.enabled and self.powered and self.q:
            goals = {j: v for j, v in self.q.items() if not (j == 'gripper' and self._grip_cmd == 'close')}
            try:
                self._write_goals(goals)
            except sts.BusError:
                pass

    def _relax(self, why):
        self.log('error', 'SO-100 relaxed: %s' % why)
        self.fault = why
        self._abort(FAULT, why)
        try:
            self._write_reg('Torque_Enable', {j: 0 for j in JOINTS})
        except sts.BusError:
            pass
        self.enabled = False

    # ------------------------------------------------------------------ commands
    def check_points(self, names, points):
        """Validate a path. -> (code, message). names: subset of JOINTS; points: N x len(names) (rad)."""
        if not names or len(set(names)) != len(names) or any(n not in JOINTS for n in names):
            return INVALID_JOINT, 'joint names %s' % names
        if not points or any(len(p) != len(names) for p in points):
            return INVALID_JOINT, 'points must be N x %d' % len(names)
        base = {j: self._goal.get(j, self.q.get(j, 0.0)) for j in JOINTS}
        for i, p in enumerate(points):
            qd = dict(base)
            for n, v in zip(names, p):
                if not math.isfinite(v):
                    return OUT_OF_LIMITS, 'point %d: non-finite' % i
                lo, hi = self.K.limits[n]
                if not (lo - 1e-6 <= v <= hi + 1e-6) or not self.cal.joints[n].raw_in_range(v):
                    return OUT_OF_LIMITS, 'point %d: %s %.3f outside %.3f..%.3f / calibrated raw range' % (
                        i, n, v, lo, hi)
                qd[n] = v
            if any(n in ARM5 for n in names):
                h = self.K.shoulder_tcp_horizontal_mm(qd)
                if h > self.cfg.r1_max_mm + 1e-6:
                    return WORKSPACE, 'point %d: TCP %.0f mm from the shoulder > %.0f (R1)' % (i, h, self.cfg.r1_max_mm)
                z_arm = self.lift_mm()
                if z_arm is None:
                    return WORKSPACE, 'lift_joint position unknown or stale (> %.1f s, /joint_states from the bridge): ' \
                        'R1 z check' % self.cfg.lift_stale_s
                z = z_arm + 132.0 + 1000.0 * self.K.tcp_base(qd)[2]
                if z > self.cfg.tcp_z_max_mm + 1e-6:
                    return WORKSPACE, 'point %d: TCP z %.0f mm > %.0f (R1)' % (i, z, self.cfg.tcp_z_max_mm)
            base = qd
        return SUCCESS, ''

    def start_path(self, names, points, speed_scale=1.0, label=''):
        """-> (accepted, code, message). Replaces (preempts) a running path."""
        if not self.enabled or not self.powered:
            return False, NOT_ENABLED, 'SO-100 torque is off (%s)' % (self.fault or self.gate_reason() or 'not enabled')
        if not self.gate_ok():
            return False, NOT_ENABLED, 'gate closed: %s' % self.gate_reason()
        if self.fault:
            return False, FAULT, 'fault latched: %s' % self.fault
        code, msg = self.check_points(names, points)
        if code != SUCCESS:
            return False, code, msg
        if self.motion is not None:
            self._abort(PREEMPTED, 'preempted by %s' % label)
        names = list(names)
        start = [self._goal.get(n, self.q[n]) for n in names]
        pts = np.array([start] + [list(p) for p in points], float)
        s = max(0.05, min(1.0, speed_scale or 1.0))
        vmax = np.array([self.cfg.vmax[n] * s for n in names])
        dts = [max(0.02, float(np.max(np.abs(pts[i + 1] - pts[i]) / vmax))) for i in range(len(pts) - 1)]
        cum = np.concatenate([[0.0], np.cumsum(dts)])
        gi = names.index('gripper') if 'gripper' in names else None
        closing = gi is not None and pts[-1][gi] < pts[0][gi] - 1e-3
        if gi is not None:
            g = pts[-1][gi]
            self._grip_cmd = 'close' if g <= self.cfg.grip_close + 0.05 else (
                'open' if g >= self.cfg.grip_open - 0.05 else 'stow')
            if self._grip_cmd != 'close':
                self.holding = False
        self._mid += 1
        self.motion = dict(id=self._mid, names=names, pts=pts, cum=cum, T=float(cum[-1]), tau=0.0, t0=self.clock(),
                           t_last=self.clock(), label=label, phase='run', t_end=None, gi=gi, closing=closing,
                           g_best=None, g_t=None, index=0)
        self.last_result = None
        self._apply_torque_policy()
        return True, SUCCESS, 'accepted %d points' % len(points)

    def cancel(self, why='cancelled'):
        if self.motion is not None:
            self._freeze()
            self._abort(PREEMPTED, why)

    def _abort(self, code, msg):
        if self.motion is None:
            return
        m = self.motion
        self.motion = None
        self.last_result = dict(id=m['id'], code=code, message=msg, label=m['label'], index=m['index'],
                                final={n: self.q.get(n, float('nan')) for n in m['names']})
        if code != SUCCESS:
            self.log('warn', 'SO-100 path "%s" ended: %d %s' % (m['label'], code, msg))

    def _finish(self, code, msg):
        m = self.motion
        self.motion = None
        self.last_result = dict(id=m['id'], code=code, message=msg, label=m['label'], index=len(m['pts']) - 1,
                                final={n: self.q.get(n, float('nan')) for n in m['names']})
        if m['gi'] is not None and self._grip_cmd == 'close':
            self.holding = self.q.get('gripper', -1.0) > self.cfg.grip_hold_min

    # ------------------------------------------------------------------ periodic
    def tick(self):
        now = self.clock()
        ok = self._read_feedback()
        if not ok:
            return
        if not self.enabled:
            if self.want_enabled and self.gate_ok() and not self.fault:
                self._try_enable()                # gate re-opened (re-ARM after a stop): snap-free sequence
            return
        c = self.cfg
        # gate closed while enabled: freeze once, abort the path
        if not self.gate_ok():
            if self.motion is not None:
                self._freeze()
                self._abort(ESTOP if self.estop else NOT_ENABLED, 'gate closed: %s' % self.gate_reason())
            return
        # voltage
        if self.volt < c.v_min_run:
            self._uv_t = self._uv_t or now
            if now - self._uv_t > 0.5:
                return self._relax('undervoltage %.1f V' % self.volt)
        else:
            self._uv_t = None
        if self.motion is not None and self.vbus_ref is not None and math.isfinite(self.vbus_ref) and \
                abs(self.volt - self.vbus_ref) > c.v_ground_diff:
            return self._relax('ground fault: servo %.1f V vs battery %.1f V' % (self.volt, self.vbus_ref))
        # load watchdog (R3): Present_Load is drive duty -> only near standstill; warn (log) or freeze (latched OVERLOAD)
        exp = self.K.gravity_torques(self.q, c.payload_kg if self.holding else 0.0)
        for j in ARM5:
            model = 100.0 * abs(exp[j]) / c.stall_nm
            self.load_model[j] = model
            if abs(self.speed.get(j, 0.0)) >= c.load_speed_gate:
                self._over.pop(j, None)
                continue
            over = abs(self.load.get(j, 0.0)) - model
            self.load_over_max[j] = max(self.load_over_max.get(j, -1e9), over)
            if over > c.load_trip_pct:
                self._over.setdefault(j, now)
                if now - self._over[j] > c.load_trip_s:
                    msg = 'OVERLOAD %s (load %.0f %%, model %.0f %%, speed %.2f rad/s)' % (
                        j, self.load[j], model, self.speed.get(j, 0.0))
                    if c.load_trip_action != 'freeze':
                        self._over.pop(j, None)
                        self.load_warnings += 1
                        if now - self._load_warn_t > 1.0:
                            self._load_warn_t = now
                            self.log('warn', 'SO-100 %s: WARN only (load_trip_action warn)' % msg)
                        continue
                    self._freeze()
                    self.fault = msg
                    self.log('error', 'SO-100 %s: frozen (torque on; operator: check the arm, then Resume)' % msg)
                    self._abort(OVERLOAD, self.fault)
                    return
            else:
                self._over.pop(j, None)
        self._step_motion(now)
        self._apply_torque_policy()

    def _step_motion(self, now):
        m = self.motion
        if m is None:
            return
        c = self.cfg
        dt = now - m['t_last']
        m['t_last'] = now
        if m['phase'] == 'run':
            el = now - m['t0']
            rem = m['T'] - m['tau']
            v = min(1.0, 0.15 + el / c.ramp_s)
            if rem < c.ramp_s / 2.0:
                v = min(v, max(0.12, math.sqrt(2.0 * rem / c.ramp_s)))
            m['tau'] = min(m['T'], m['tau'] + v * dt)
            k = int(np.searchsorted(m['cum'], m['tau'], side='right')) - 1
            k = max(0, min(k, len(m['pts']) - 2))
            f = (m['tau'] - m['cum'][k]) / max(1e-9, m['cum'][k + 1] - m['cum'][k])
            q = m['pts'][k] + (m['pts'][k + 1] - m['pts'][k]) * min(1.0, f)
            m['index'] = k + (1 if f >= 1.0 else 0)
            self._write_goals(dict(zip(m['names'], q)))
            if m['tau'] >= m['T'] - 1e-9:
                m['phase'], m['t_end'] = 'settle', now
        if m['closing']:                          # gripper: stalled on an item or the closed stop?
            g = self.q.get('gripper')
            lagging = self._goal.get('gripper', g) < g - 0.08          # commanded well past where the jaw is
            if m['g_best'] is None or g < m['g_best'] - 0.01 or not lagging:
                m['g_best'], m['g_t'] = g, now
            elif now - m['g_t'] > c.grip_stall_s and g > m['pts'][-1][m['gi']] + 0.05:
                arm_done = all(abs(self.q[n] - m['pts'][-1][i]) <= c.settle_tol
                               for i, n in enumerate(m['names']) if n != 'gripper')
                if m['phase'] == 'settle' or arm_done:
                    self._finish(GRIP_CONTACT, 'gripper stopped at %.3f rad' % g)
                    return
        if m['phase'] == 'settle':
            done = all(abs(self.q[n] - m['pts'][-1][i]) <= c.settle_tol for i, n in enumerate(m['names'])
                       if not (n == 'gripper' and m['closing']))
            if done and not m['closing']:
                return self._finish(SUCCESS, 'reached')
            if now - m['t_end'] > c.settle_timeout:
                err = {n: round(self.q[n] - m['pts'][-1][i], 3) for i, n in enumerate(m['names'])}
                if m['closing']:
                    return self._finish(GRIP_CONTACT, 'gripper at %.3f rad' % self.q.get('gripper', float('nan')))
                # close-out CR-SO100-SIM7: an OPEN whose jaw rests on the item / bin wall short of grip_open is a release
                if (m['gi'] is not None and self._grip_cmd == 'open' and self.q.get('gripper', 0.0) >= c.release_ok and
                        all(abs(self.q[n] - m['pts'][-1][i]) <= c.settle_tol for i, n in enumerate(m['names'])
                            if n != 'gripper')):
                    return self._finish(SUCCESS, 'released (gripper %.3f rad >= %.2f, open blocked)' % (
                        self.q['gripper'], c.release_ok))
                return self._finish(TIMEOUT, 'not settled: %s' % err)

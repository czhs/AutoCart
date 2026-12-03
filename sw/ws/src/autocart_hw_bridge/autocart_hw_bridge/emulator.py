"""ESP32 firmware emulator (CONTRACT section 3, point 3): capped-fidelity copy of the firmware's link and
safety behaviour, speaking PROTO 1.2 bytes. 1.2: axis 3 is the ELBOW servo (ramp <= 150 deg/s, 10 rad/s^2; moves only
with base/lift/arm/pan still, lift >= swing height, arm retracted; base only with the elbow stowed and no item held),
ladder B (ELBOW_STOWED, legacy elbow module). Elec rev C8: no LIFT_NUT_SEATED / SO100_STOWED switches (OVERRIDE answers
BAD_ARG), the lift driver is on the always-on bus (a stationary lift stays homed through an e-stop).
No ROS, no MuJoCo: the physical world is behind `Hardware`.

Implemented: 1.4 mode machine, heartbeat, e-stop via VSW, CONFIG/config_ok, HELLO/HELLO_REQ, ACK, homing against
switches at the 1.8 trip points (approach, back-off, slow re-approach, retreat to the soft limit), soft limits,
trapezoidal position control of lift/arm/pan with vmax and accel, velocity-servo wheels with wheel_accel ramp,
cliff (3 samples) and cliff override, UNEXPECTED_SWITCH, homed-state rules across ESTOP and resets (lift RTC rule),
REBOOT, TOF and (optional) THERMAL frames, FAULT edges, LOG lines.
Not implemented (as the contract allows): wheel PI, drive stall/overload, ladder wiring faults.

Hardware coordinate model: the emulator owns a raw step counter per stepper axis in joint units (`raw`). The joint
position it reports is raw + zero[axis]; homing sets zero. The hardware maps raw to the physical joint with its own
offset captured when the counter (re)starts (`Hardware.rebase`), exactly like a real step counter after a reset.
"""
import math

from . import protocol as P
from .constants_gen import C

STEPPERS = (P.AX_LIFT, P.AX_ARM, P.AX_PAN)


class Sensors:
    __slots__ = ('enc_l', 'enc_r', 'vsw_mV', 'switches', 'ypr_deg', 'cliff_mm', 'grip_gap', 'grip_contact',
                 'pan_servo_pos', 'elbow_stowed')

    def __init__(self, enc_l=0, enc_r=0, vsw_mV=12600, switches=(False, False, False), ypr_deg=(0.0, 0.0, 0.0),
                 cliff_mm=67, grip_gap=0.0, grip_contact=False, pan_servo_pos=0.0, elbow_stowed=None):
        self.enc_l, self.enc_r, self.vsw_mV, self.switches = enc_l, enc_r, vsw_mV, switches
        self.ypr_deg, self.cliff_mm, self.grip_gap, self.grip_contact = ypr_deg, cliff_mm, grip_gap, grip_contact
        self.pan_servo_pos = pan_servo_pos
        self.elbow_stowed = elbow_stowed    # None = derive from the commanded elbow angle (ideal forearm)


class Hardware:
    """Interface the emulator drives. Times in microseconds of the simulated ESP clock."""

    def now_us(self):
        raise NotImplementedError

    def read(self):
        """-> Sensors. ypr_deg None = IMU stale; cliff_mm None = invalid sample."""
        raise NotImplementedError

    def apply(self, powered, wheel_l, wheel_r, raw, servo):
        """powered: drivers enabled. wheel_*: rad/s velocity targets (already ramped/clamped).
        raw: {axis: raw counter value in joint units} for lift/arm/(pan if stepper).
        servo: {axis: commanded position} for tilt, grip and pan when pan is a servo."""
        raise NotImplementedError

    def rebase(self, axis):
        """The step counter of `axis` restarts at 0 at the current physical position."""

    def tof(self):
        """-> 64 ranges in mm (0 invalid) or None."""
        return None

    def thermal(self):
        """-> (thermistor degC, 64 pixel degC) or None."""
        return None


ELBOW_MAX = C['elbow']['max']
ELBOW_VMAX = C['elbow']['vmax']
ELBOW_ACCEL = C['elbow']['accel']


def ladder_mv(lift_pressed, arm_pressed):
    """elec/pinmap.json home_switch_ladder: 3V3 -10k- node -[2.2k||LIFT NC]-[4.7k||ARM NC]- 1.0k - GND."""
    r = 1000.0 + (2200.0 if lift_pressed else 0.0) + (4700.0 if arm_pressed else 0.0)
    return int(round(3300.0 * r / (10000.0 + r)))


class Esp32Emulator:
    TICK_STATE_US = 20000
    TICK_TOF_US = 66667
    TICK_THERMAL_US = 100000

    def __init__(self, hw, write, git_hash=0x51A0E1A7, arm_max=C['arm']['max'], elbow_fitted=True, pan_servo=False,
                 thermal_fitted=False, arm_two_stage=False, pan_limit=2.967, gap_max=C['gripper']['gap_max'],
                 pan_steps_per_rad=1273.24, log=None, cliff_fitted=False):
        self.hw, self.write = hw, write
        self.cliff_fitted = cliff_fitted       # VL53L4CD removed 2026-11-22 (firmware CLIFF_FITTED_DEFAULT = false)
        self.git_hash, self.arm_max = git_hash, arm_max
        self.elbow_fitted, self.pan_servo, self.thermal_fitted = elbow_fitted, pan_servo, thermal_fitted
        self.arm_two_stage, self.pan_limit, self.gap_max = arm_two_stage, pan_limit, gap_max
        self.pan_steps_per_rad = pan_steps_per_rad
        self.hostlog = log or (lambda s: None)
        self.features = ((P.FEAT_ELBOW if elbow_fitted else 0) | P.FEAT_GRIP_FB |
                         (P.FEAT_PAN_SERVO if pan_servo else 0) | (P.FEAT_ARM_TWO_STAGE if arm_two_stage else 0) |
                         (P.FEAT_THERMAL if thermal_fitted else 0))
        self.dec = P.FrameDecoder(accept={P.CMD, P.ACTION, P.CONFIG})
        self.rtc_lift = None        # (raw, zero) retained across SW/PANIC/WDT resets with the lift stationary
        self.boots = 0
        self.power_on(P.RESET_POWERON)

    # ------------------------------------------------------------------ boot
    def power_on(self, reset_reason):
        keep_lift = (reset_reason in (P.RESET_SW, P.RESET_PANIC, P.RESET_TASK_WDT, P.RESET_INT_WDT, P.RESET_WDT)
                     and self.rtc_lift is not None)
        self.reset_reason = reset_reason
        self.boots += 1
        self.tx_seq = 0
        self.dec = P.FrameDecoder(accept={P.CMD, P.ACTION, P.CONFIG})
        self.mode = P.MODE_BOOT
        self.cfg = {k: v[1] for k, v in P.CONFIG_KEYS.items()}
        self.cfg_rx = set()
        self.raw = [0.0] * 5        # stepper raw counters (joint units); servo axes use pos directly
        self.zero = [0.0] * 5
        self.vel = [0.0] * 5
        self.homed = [False] * 5
        for ax in STEPPERS:
            if ax == P.AX_LIFT and keep_lift:
                self.raw[ax], self.zero[ax] = self.rtc_lift
                self.homed[ax] = True
            else:
                self.hw.rebase(ax)
        if not keep_lift:
            self.hw.rebase(P.AX_LIFT)
            self.rtc_lift = None
        s = self.hw.read()
        self.servo_pos = {P.AX_ELBOW: ELBOW_MAX, P.AX_GRIP: s.grip_gap, P.AX_PAN: s.pan_servo_pos}
        self.elbow_vel = 0.0
        self.elbow_target = ELBOW_MAX
        self.elbow_moving = False
        self.elbow_settle_us = None
        self.elbow_stowed_sw = True
        self.elbow_known = False    # firmware: no elbow pulse until an ARM with ELBOW_STOWED closed (no position feedback)
        self.drive_blocked = False
        self.cmd = None
        self.cmd_seq = 0
        self.t_last_cmd = None
        self.first_cmd = False
        self.wheel = [0.0, 0.0]
        self.fault_bits = 0
        self.prev_fault_bits = 0
        self.latched = 0
        self.soft_limit_pulse = False
        self.sw_state = [False, False, False]
        self.sw_count = [0, 0, 0]
        self.sw_raw_prev = [None, None, None]
        self.vsw_ok_since = None
        self.vsw_hist = []
        self.cliff_hist = []
        self.cliff_last_valid_us = None
        self.cliff_mm = 0xFFFF
        self.imu_last_us = None
        self.ypr = (0, 0, 0)
        self.thermal_enabled = False
        self.tof_ok = True
        self.homing = None
        self.grip_flags = 0
        self.rx_crc_err = 0
        self.overruns = 0
        now = self.hw.now_us()
        self.t_prev = now
        self.t_next_state = now
        self.t_next_tof = now
        self.t_next_thermal = now
        self.t_next_hello = now
        self.hello_at_boot = True          # HELLO is always sent at boot, then 1 Hz until the first valid CMD
        self.unexpected = [False] * 5
        self.mode = P.MODE_DISARMED
        self.hostlog('emulator boot, reset_reason %d, lift %s' % (reset_reason, 'retained' if keep_lift else 'cleared'))

    def reboot(self, reset_reason):
        # RTC rule: lift counter retained if stationary
        if abs(self.vel[P.AX_LIFT]) < 1e-9 and self.homed[P.AX_LIFT]:
            self.rtc_lift = (self.raw[P.AX_LIFT], self.zero[P.AX_LIFT])
        else:
            self.rtc_lift = None
        self.power_on(reset_reason)

    # ------------------------------------------------------------------ tx helpers
    def _send(self, t, payload):
        self.write(P.encode_frame(t, self.tx_seq, payload))
        self.tx_seq = (self.tx_seq + 1) & 0xFF

    def log(self, level, text):
        self._send(P.LOG, P.pack_payload(P.LOG, level, text))

    def _ack(self, seq, t, result, detail=0):
        self._send(P.ACK, P.pack_payload(P.ACK, seq, t, result, detail))

    def _hello(self):
        self._send(P.HELLO, P.pack_payload(P.HELLO, P.PROTO_MAJOR, P.PROTO_MINOR, self.git_hash, self.reset_reason,
                                           self.features, self.arm_max, self.cfg[19], self.pan_steps_per_rad))

    # ------------------------------------------------------------------ positions
    def pos(self, ax):
        if ax in STEPPERS and not (ax == P.AX_PAN and self.pan_servo):
            return self.raw[ax] + self.zero[ax]
        return self.servo_pos[ax]

    def is_stepper(self, ax):
        return ax in (P.AX_LIFT, P.AX_ARM) or (ax == P.AX_PAN and not self.pan_servo)

    def limits(self, ax):
        if ax == P.AX_LIFT:
            return self.cfg[12] + 0.003, C['lift']['max']
        if ax == P.AX_ARM:
            return max(0.0, self.cfg[13] + 0.003), self.arm_max
        if ax == P.AX_PAN:
            if self.pan_servo:
                return -self.pan_limit, self.pan_limit
            return -self.pan_limit, min(self.pan_limit, self.cfg[14] - 0.05)
        if ax == P.AX_ELBOW:
            return C['elbow']['min'], ELBOW_MAX
        return 0.0, self.gap_max

    def _homed_mask(self):
        m = 0
        for ax in range(5):
            if self.homed[ax] or not self.is_stepper(ax):   # servos report homed whenever powered
                m |= 1 << ax
        if not self.elbow_fitted or not self.elbow_known:   # firmware: J_ELBOW only once the angle is known
            m &= ~(1 << P.AX_ELBOW)
        return m

    # ------------------------------------------------------------------ rx
    def feed(self, data):
        for t, seq, msg in self.dec.feed(data):
            if t == P.CMD:
                if not all(math.isfinite(v) for v in msg[:10]):
                    # firmware rule: a CMD with a NaN/inf float is dropped whole (no heartbeat credit either)
                    self.log(P.LOG_WARN, 'CMD %d dropped: non-finite float' % seq)
                    continue
                self.cmd = msg
                self.cmd_seq = seq
                self.t_last_cmd = self.hw.now_us()
                self.first_cmd = True
            elif t == P.ACTION:
                self._action(seq, msg)
            elif t == P.CONFIG:
                self._config(seq, msg)
        self.rx_crc_err = self.dec.crc_errors

    def _config(self, seq, msg):
        if msg.key not in P.CONFIG_KEYS:
            return self._ack(seq, P.CONFIG, P.ACK_UNKNOWN_KEY)
        _, _, lo, hi = P.CONFIG_KEYS[msg.key]
        if not (lo <= msg.value <= hi) or math.isnan(msg.value):
            return self._ack(seq, P.CONFIG, P.ACK_BAD_ARG)
        self.cfg[msg.key] = float(msg.value)
        self.cfg_rx.add(msg.key)
        self._ack(seq, P.CONFIG, P.ACK_OK)

    def config_ok(self):
        return all(k in self.cfg_rx for k in P.CONFIG_REQUIRED)

    def _action(self, seq, a):
        op, arg = a.op, a.arg
        if op == P.OP_ARM:
            if self.mode != P.MODE_DISARMED:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 4 if self.mode != P.MODE_FAULT else 5)
            if self.vsw_ok_since is None:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 1)
            if not self.config_ok():
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 2)
            if self.latched & (1 << P.F_BATTERY_LOW):
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 3)
            if self.latched:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 5)
            if self.elbow_fitted and not self.elbow_known:
                if not self.elbow_stowed_sw:    # ARMR_ELBOW: operator swings the unpowered forearm to the stow by hand
                    return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 6)
                self.servo_pos[P.AX_ELBOW] = self.elbow_target = ELBOW_MAX
                self.elbow_vel, self.elbow_moving = 0.0, False
                self.elbow_known = True
            s = self.hw.read()
            self.servo_pos[P.AX_GRIP] = s.grip_gap      # gripper commanded to its measured position first
            for ax in STEPPERS:
                self.vel[ax] = 0.0
            self.mode = P.MODE_ARMED
            self.log(P.LOG_INFO, 'ARMED')
            return self._ack(seq, P.ACTION, P.ACK_OK)
        if op == P.OP_DISARM:
            self._enter_disarmed('DISARM')
            return self._ack(seq, P.ACTION, P.ACK_OK)
        if op == P.OP_HOME:
            if self.mode != P.MODE_ARMED:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 4)
            mask = arg if arg else 0x07
            axes = [ax for ax in STEPPERS if mask & (1 << ax) and self.is_stepper(ax)]
            self.homing = {'axes': axes, 'i': 0, 'phase': None, 't0': self.hw.now_us()}
            self.mode = P.MODE_HOMING
            self.log(P.LOG_INFO, 'HOMING %s' % ','.join(P.JOINT_NAMES[a] for a in axes))
            return self._ack(seq, P.ACTION, P.ACK_OK)
        if op == P.OP_CLEAR_FAULT:
            if self.mode != P.MODE_FAULT:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE)
            if self.latched & (1 << P.F_BATTERY_LOW) and self._vsw_mean() < 12.0:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE)
            self.latched = 0
            self._enter_disarmed('CLEAR_FAULT')
            return self._ack(seq, P.ACTION, P.ACK_OK)
        if op == P.OP_THERMAL:
            if not self.thermal_fitted or arg > 1:
                return self._ack(seq, P.ACTION, P.ACK_BAD_ARG)
            self.thermal_enabled = bool(arg)
            return self._ack(seq, P.ACTION, P.ACK_OK)
        if op == P.OP_REBOOT:
            if arg != P.REBOOT_MAGIC:
                return self._ack(seq, P.ACTION, P.ACK_BAD_ARG)
            if self.mode != P.MODE_DISARMED:
                return self._ack(seq, P.ACTION, P.ACK_REFUSED_STATE, 4)
            self._ack(seq, P.ACTION, P.ACK_OK)
            self.reboot(P.RESET_SW)
            self._hello()
            return
        if op == P.OP_HELLO_REQ:
            self._ack(seq, P.ACTION, P.ACK_OK)
            self._hello()
            return
        # OP_OVERRIDE (rev C8): the nut-separation switch is gone -> ACK_BAD_ARG like any unknown op
        self._ack(seq, P.ACTION, P.ACK_BAD_ARG)

    def _enter_disarmed(self, why):
        if self.mode in (P.MODE_ESTOP,):
            return
        if self.mode == P.MODE_FAULT and self.latched:
            return
        if self.mode != P.MODE_DISARMED:
            self.log(P.LOG_INFO, 'DISARMED (%s)' % why)
        self.mode = P.MODE_DISARMED
        self.homing = None
        self.vel = [0.0] * 5
        self.wheel = [0.0, 0.0]

    def _fault_event(self, code, axis, active, data=0):
        self._send(P.FAULT, P.pack_payload(P.FAULT, code, axis, 1 if active else 0, int(data)))

    def _latch(self, code, axis=0, data=0):
        self.latched |= 1 << code
        self.mode = P.MODE_FAULT
        self.homing = None
        self.vel = [0.0] * 5
        self.wheel = [0.0, 0.0]
        self._fault_event(code, axis, True, data)
        self.log(P.LOG_ERROR, 'FAULT %s' % P.FAULT_NAMES[code])

    def _vsw_mean(self):
        if not self.vsw_hist:
            return 12.6
        return sum(v for _, v in self.vsw_hist) / len(self.vsw_hist)

    # ------------------------------------------------------------------ motion
    def _move_axis(self, ax, target, vmax, accel, dt):
        """Trapezoidal step generator on the raw counter. Returns True while moving."""
        cur = self.pos(ax)
        err = target - cur
        v = self.vel[ax]
        if abs(err) < 1e-6 and abs(v) < 1e-6:
            self.vel[ax] = 0.0
            return False
        v_des = math.copysign(min(vmax, math.sqrt(2.0 * accel * abs(err))), err)
        dv = accel * dt
        v = min(v + dv, v_des) if v < v_des else max(v - dv, v_des)
        step = v * dt
        if abs(step) >= abs(err) and (abs(v) <= math.sqrt(2 * accel * abs(err)) + dv):
            step, v = err, 0.0
        self.raw[ax] += step
        self.vel[ax] = v
        return True

    def _stop_axis(self, ax, accel, dt):
        v = self.vel[ax]
        if v == 0.0:
            return False
        nv = max(0.0, abs(v) - accel * dt) * (1 if v > 0 else -1)
        self.raw[ax] += 0.5 * (v + nv) * dt
        self.vel[ax] = nv
        return nv != 0.0

    def _vmax(self, ax):
        c = self.cmd
        if ax == P.AX_LIFT:
            v = (c.lift_vmax if c and c.lift_vmax > 0 else C['lift']['vmax'])
            return min(v, C['lift']['vmax_cap'])
        if ax == P.AX_ARM:
            return min(c.arm_vmax if c and c.arm_vmax > 0 else C['arm']['vmax'], C['arm']['vmax_cap'])
        return min(c.pan_vmax if c and c.pan_vmax > 0 else C['pan']['vmax'], C['pan']['vmax_cap'])

    def _accel(self, ax):
        return {P.AX_LIFT: self.cfg[4], P.AX_ARM: self.cfg[5], P.AX_PAN: self.cfg[6]}[ax]

    def _elbow_may_start(self):
        c = self.cmd
        return (self.homed[P.AX_LIFT] and self.homed[P.AX_ARM] and abs(self.vel[P.AX_LIFT]) < 1e-9 and
                abs(self.vel[P.AX_ARM]) < 1e-9 and abs(self.wheel[0]) < 0.01 and abs(self.wheel[1]) < 0.01 and
                not (c and c.flags & P.FLAG_DRIVE_ENABLE and (abs(c.wheel_l) > 0.01 or abs(c.wheel_r) > 0.01)) and
                self.pos(P.AX_LIFT) >= C['elbow']['swing_lift_min'] - 0.002 and
                self.pos(P.AX_ARM) <= C['interlocks']['travel_reach_max'])

    def _elbow_step(self, c, hb_ok, dt, now):
        """Firmware elbowTick: a flip starts only when allowed, then runs to its end (ramp + settle)."""
        if not self.elbow_fitted:
            return
        if c is not None and hb_ok and c.joint_mask & (1 << P.AX_ELBOW) and not self.elbow_moving:
            lo, hi = self.limits(P.AX_ELBOW)
            t = min(hi, max(lo, c.elbow_pos))
            if abs(t - self.servo_pos[P.AX_ELBOW]) > 1e-3 and self._elbow_may_start():
                self.elbow_target, self.elbow_moving, self.elbow_settle_us = t, True, None
                self.log(P.LOG_INFO, 'elbow %.2f -> %.2f rad' % (self.servo_pos[P.AX_ELBOW], t))
        if not self.elbow_moving:
            return
        cur, v = self.servo_pos[P.AX_ELBOW], self.elbow_vel
        err = self.elbow_target - cur
        if abs(err) < 1e-4:
            self.servo_pos[P.AX_ELBOW], self.elbow_vel = self.elbow_target, 0.0
            if self.elbow_settle_us is None:
                self.elbow_settle_us = now
            if now - self.elbow_settle_us >= C['elbow']['settle_s'] * 1e6:
                self.elbow_moving = False
            return
        vmax = min(self.cfg[11], ELBOW_VMAX)
        vdes = math.copysign(min(vmax, math.sqrt(2.0 * ELBOW_ACCEL * abs(err))), err)
        v += max(-ELBOW_ACCEL * dt, min(ELBOW_ACCEL * dt, vdes - v))
        step = v * dt
        if abs(step) >= abs(err) and (step > 0) == (err > 0):
            self.servo_pos[P.AX_ELBOW], self.elbow_vel = self.elbow_target, 0.0
        else:
            self.servo_pos[P.AX_ELBOW], self.elbow_vel = cur + step, v

    def _homing_step(self, dt, now):
        h = self.homing
        if h['i'] >= len(h['axes']):
            self.homing = None
            self.mode = P.MODE_ARMED
            self.log(P.LOG_INFO, 'HOMING done')
            return
        ax = h['axes'][h['i']]
        sw_idx = {P.AX_LIFT: 0, P.AX_ARM: 1, P.AX_PAN: 2}[ax]
        dirn = 1.0 if ax == P.AX_PAN else -1.0
        home_key = {P.AX_LIFT: 12, P.AX_ARM: 13, P.AX_PAN: 14}[ax]
        fast = {P.AX_LIFT: C['lift']['home_fast'], P.AX_ARM: 0.040, P.AX_PAN: 1.57}[ax]   # = fw G::LIFT_HOME_FAST
        slow = 0.1 if ax == P.AX_PAN else 0.002
        backoff = 0.05 if ax == P.AX_PAN else 0.003
        stroke = {P.AX_LIFT: 0.700, P.AX_ARM: self.arm_max, P.AX_PAN: 2 * math.pi}[ax]
        budget_us = ((stroke + (0.17 if ax == P.AX_PAN else 0.010)) / fast + 5.0) * 1e6
        if h['phase'] is None:
            h.update(phase='approach', t_axis=now)
            self.homed[ax] = False
        if now - h['t_axis'] > budget_us:
            self._latch(P.F_HOMING_TIMEOUT, ax + 1)
            return
        pressed = self.sw_state[sw_idx]
        ph = h['phase']
        if ph == 'approach':
            if pressed:
                h['phase'], h['mark'] = 'backoff', self.raw[ax]
                self.vel[ax] = 0.0
            else:
                self.raw[ax] += dirn * fast * dt
        elif ph == 'backoff':
            self.raw[ax] -= dirn * fast * dt
            if abs(self.raw[ax] - h['mark']) >= backoff and not pressed:
                h['phase'] = 'slow'
        elif ph == 'slow':
            if pressed:
                old = self.pos(ax)
                self.zero[ax] = self.cfg[home_key] - self.raw[ax]
                self.homed[ax] = True
                drift_um = (old - self.cfg[home_key]) * 1e6
                self.log(P.LOG_INFO, '%s HOME tripped, data %d um' % (P.JOINT_NAMES[ax], int(drift_um)))
                if self.unexpected[ax]:
                    self.unexpected[ax] = False
                    self._fault_event(P.F_UNEXPECTED_SWITCH, ax + 1, False)
                h['phase'] = 'retreat'
            else:
                self.raw[ax] += dirn * slow * dt
        elif ph == 'retreat':
            lo, hi = self.limits(ax)
            tgt = hi if ax == P.AX_PAN else lo
            if not self._move_axis(ax, tgt, fast, self._accel(ax), dt):
                h['i'] += 1
                h['phase'] = None

    # ------------------------------------------------------------------ main tick
    def tick(self):
        now = self.hw.now_us()
        dt = max(0.0, (now - self.t_prev) * 1e-6)
        self.t_prev = now
        s = self.hw.read()
        cfg = self.cfg

        # --- VSW / e-stop (1 ms tick semantics)
        vsw = s.vsw_mV / 1000.0
        if vsw > 10.0:
            self.vsw_hist.append((now, vsw))
        while self.vsw_hist and now - self.vsw_hist[0][0] > 5e6:
            self.vsw_hist.pop(0)
        if vsw < 10.0:
            self.vsw_ok_since = None
            if self.mode != P.MODE_ESTOP:
                lift_moving = abs(self.vel[P.AX_LIFT]) > 1e-6
                self.mode = P.MODE_ESTOP
                self.homing = None
                self.vel = [0.0] * 5
                self.wheel = [0.0, 0.0]
                self.homed[P.AX_ARM] = False
                if lift_moving:
                    # elec rev C8: the lift driver is on the always-on bus and holds through the e-stop; only a lift
                    # stopped dead while stepping is un-homed (fw robot.cpp setMode, ESTOP_LIFT_UNHOME_MS)
                    self.homed[P.AX_LIFT] = False
                self.elbow_known = False        # servo power cut: the forearm may be pushed anywhere
                if not self.pan_servo:
                    self.homed[P.AX_PAN] = False
                self.log(P.LOG_WARN, 'ESTOP (VSW %.1f V)' % vsw)
        elif vsw > 11.0:
            if self.vsw_ok_since is None:
                self.vsw_ok_since = now
            if self.mode == P.MODE_ESTOP and now - self.vsw_ok_since >= 20000:
                self.mode = P.MODE_DISARMED
                self.log(P.LOG_INFO, 'ESTOP released -> DISARMED')
        mean = self._vsw_mean()
        if self.mode not in (P.MODE_ESTOP,) and vsw > 10.0 and len(self.vsw_hist) > 10:
            if mean < 12.0 and not self.latched & (1 << P.F_BATTERY_LOW) and \
                    now - self.vsw_hist[0][0] > 4.9e6:
                if self.mode in (P.MODE_ARMED, P.MODE_HOMING):
                    self._latch(P.F_BATTERY_LOW)
                else:
                    self.latched |= 1 << P.F_BATTERY_LOW

        # --- switches: 5-sample debounce
        for i in range(3):
            r = bool(s.switches[i])
            if r != self.sw_state[i]:
                self.sw_count[i] += 1
                if self.sw_count[i] >= 5:
                    self.sw_state[i] = r
                    self.sw_count[i] = 0
            else:
                self.sw_count[i] = 0

        # --- ladder B (legacy elbow module: ELBOW_STOWED only; rev C8 deleted the nut switch)
        stow_raw = s.elbow_stowed if s.elbow_stowed is not None else \
            self.servo_pos[P.AX_ELBOW] >= ELBOW_MAX - C['elbow']['stow_tol'] - 0.0335   # switch closes from ~175 deg
        self.elbow_stowed_sw = bool(stow_raw)

        # --- IMU / cliff
        if s.ypr_deg is not None:
            self.imu_last_us = now
            self.ypr = tuple(int(round(v * 100)) for v in s.ypr_deg)
        imu_ok = self.imu_last_us is not None and now - self.imu_last_us <= 50000
        if s.cliff_mm is not None:
            self.cliff_last_valid_us = now
            self.cliff_mm = int(s.cliff_mm)
        else:
            self.cliff_mm = 0xFFFF
        cliff_age_us = (now - self.cliff_last_valid_us) if self.cliff_last_valid_us is not None else 10 ** 9
        cliff_stale = cliff_age_us > 150000 and self.cliff_fitted
        if now >= self.t_next_state - 1:   # sample the cliff logic at the STATE rate (50 Hz)
            drop = (s.cliff_mm is not None and s.cliff_mm - cfg[10] > cfg[9])
            self.cliff_hist = (self.cliff_hist + [drop])[-3:]
        cliff = len(self.cliff_hist) == 3 and all(self.cliff_hist) and self.cliff_fitted

        # --- heartbeat
        hb_ok = self.t_last_cmd is not None and now - self.t_last_cmd <= cfg[7] * 1000.0
        override = bool(self.cmd and self.cmd.flags & P.FLAG_CLIFF_OVERRIDE and hb_ok)

        powered = self.mode in (P.MODE_ARMED, P.MODE_HOMING)
        soft = False
        moving = 0

        # --- unexpected switch (outside homing)
        if self.mode != P.MODE_HOMING:
            for i, ax in enumerate((P.AX_LIFT, P.AX_ARM, P.AX_PAN)):
                if ax == P.AX_PAN and self.pan_servo:
                    continue
                if self.sw_state[i] and self.homed[ax] and not self.unexpected[ax]:
                    self.homed[ax] = False
                    self.vel[ax] = 0.0
                    self.unexpected[ax] = True
                    self._fault_event(P.F_UNEXPECTED_SWITCH, ax + 1, True, int(self.pos(ax) * 1e6))
                    self.log(P.LOG_WARN, 'UNEXPECTED_SWITCH on %s' % P.JOINT_NAMES[ax])

        # --- joints
        c = self.cmd
        if self.mode == P.MODE_HOMING:
            self._homing_step(dt, now)
            if self.homing is not None:
                moving |= 1 << self.homing['axes'][min(self.homing['i'], len(self.homing['axes']) - 1)]
        if self.mode == P.MODE_ARMED:
            self._elbow_step(c, hb_ok, dt, now)
            if self.elbow_moving:
                moving |= 1 << P.AX_ELBOW
            for ax in (P.AX_LIFT, P.AX_ARM, P.AX_PAN):
                if not self.is_stepper(ax):
                    continue
                track = c is not None and hb_ok and c.joint_mask & (1 << ax) and self.homed[ax] and \
                    not self.elbow_moving
                if track:
                    tgt = (c.lift_pos, c.arm_pos, c.pan_pos)[ax]
                    lo, hi = self.limits(ax)
                    if tgt < lo or tgt > hi:
                        soft = True
                        tgt = min(hi, max(lo, tgt))
                    if self._move_axis(ax, tgt, self._vmax(ax), self._accel(ax), dt):
                        moving |= 1 << ax
                else:
                    if self._stop_axis(ax, self._accel(ax), dt):
                        moving |= 1 << ax
            # servos: grip follows, pan servo ramps at pan_vmax (the elbow has its own ramp above); both wait for a flip
            servo_axes = [P.AX_GRIP] + ([P.AX_PAN] if self.pan_servo else [])
            for ax in servo_axes:
                if c is None or not hb_ok or not c.joint_mask & (1 << ax) or self.elbow_moving:
                    continue
                tgt = {P.AX_GRIP: c.grip_gap, P.AX_PAN: c.pan_pos}[ax]
                lo, hi = self.limits(ax)
                if tgt < lo or tgt > hi:
                    soft = True
                    tgt = min(hi, max(lo, tgt))
                if ax == P.AX_GRIP:
                    if s.grip_contact and tgt < s.grip_gap:
                        tgt = max(tgt, s.grip_gap - cfg[8])
                    rate = 0.15
                else:
                    rate = self._vmax(P.AX_PAN)
                cur = self.servo_pos[ax]
                d = max(-rate * dt, min(rate * dt, tgt - cur))
                self.servo_pos[ax] = cur + d
                if abs(tgt - self.servo_pos[ax]) > 1e-4:
                    moving |= 1 << ax
        elif self.mode != P.MODE_HOMING:
            self.vel = [0.0] * 5
        self.grip_flags = (1 if s.grip_contact else 0) | (2 if s.grip_contact and powered else 0)
        if not powered:
            self.servo_pos[P.AX_GRIP] = s.grip_gap

        # --- wheels (velocity servo, ramped)
        wl = wr = 0.0
        if self.mode == P.MODE_ARMED and c is not None and hb_ok and c.flags & P.FLAG_DRIVE_ENABLE:
            wl = max(-8.0, min(8.0, c.wheel_l))
            wr = max(-8.0, min(8.0, c.wheel_r))
            if override:
                wl = max(-3.33, min(3.33, wl))
                wr = max(-3.33, min(3.33, wr))
            elif cliff or cliff_stale:
                v, d = 0.5 * (wl + wr), 0.5 * (wr - wl)
                v = min(v, 0.0)
                wl, wr = v - d, v + d
                if cliff_stale:
                    cap = 0.2 / 0.045
                    wl = max(-cap, min(cap, wl))
                    wr = max(-cap, min(cap, wr))
        # R-E5 / R-E7: base only with the elbow stowed (commanded + switch) and no item in the gripper
        stowed = (not self.elbow_fitted) or (not self.elbow_moving and self.elbow_stowed_sw and
                                             self.servo_pos[P.AX_ELBOW] >= ELBOW_MAX - C['elbow']['stow_tol'])
        self.drive_blocked = not stowed or bool(self.grip_flags & 2)
        if self.drive_blocked:
            wl = wr = 0.0
        if powered:
            acc = cfg[3] * dt
            self.wheel = [w + max(-acc, min(acc, t - w)) for w, t in zip(self.wheel, (wl, wr))]
        else:
            self.wheel = [0.0, 0.0]

        raw = {ax: self.raw[ax] for ax in STEPPERS if self.is_stepper(ax)}
        servo = {P.AX_GRIP: self.servo_pos[P.AX_GRIP]}
        if self.elbow_fitted:
            servo[P.AX_ELBOW] = self.servo_pos[P.AX_ELBOW]
        if self.pan_servo:
            servo[P.AX_PAN] = self.servo_pos[P.AX_PAN]
        self.hw.apply(powered, self.wheel[0], self.wheel[1], raw, servo)

        # --- fault bits
        fb = self.latched
        if self.mode in (P.MODE_ARMED, P.MODE_HOMING) and not hb_ok:
            fb |= 1 << P.F_HEARTBEAT
        if self.mode == P.MODE_ESTOP:
            fb |= 1 << P.F_ESTOP
        if mean < 12.4:
            fb |= 1 << P.F_BATTERY_WARN
        if cliff:
            fb |= 1 << P.F_CLIFF
        if cliff_stale:
            fb |= 1 << P.F_CLIFF_STALE
        if not imu_ok:
            fb |= 1 << P.F_IMU_STALE
        if soft or self.soft_limit_pulse:
            fb |= 1 << P.F_SOFT_LIMIT
        if any(self.unexpected):
            fb |= 1 << P.F_UNEXPECTED_SWITCH
        self.soft_limit_pulse = False
        edge = fb ^ self.prev_fault_bits
        for b in range(16):
            if edge & (1 << b) and b not in P.LATCHING_FAULTS and b != P.F_UNEXPECTED_SWITCH:
                self._fault_event(b, 0, bool(fb & (1 << b)))
        self.prev_fault_bits = fb
        self.fault_bits = fb

        # --- periodic tx
        if self.hello_at_boot or (not self.first_cmd and now >= self.t_next_hello):
            self.hello_at_boot = False
            self._hello()
            self.t_next_hello = now + 1000000
        if now >= self.t_next_state:
            self.t_next_state += self.TICK_STATE_US
            if self.t_next_state < now:
                self.t_next_state = now + self.TICK_STATE_US
            if soft:
                self.soft_limit_pulse = False
            sw_bits = (1 if self.sw_state[0] else 0) | (2 if self.sw_state[1] else 0) | \
                (P.SW_ELBOW_STOWED if self.elbow_stowed_sw else 0)
            health = ((P.HEALTH_HEARTBEAT if hb_ok else 0) | (P.HEALTH_IMU if imu_ok else 0) |
                      (P.HEALTH_CLIFF if not cliff_stale else 0) |
                      (P.HEALTH_THERMAL if self.thermal_fitted and self.thermal_enabled else 0) |
                      (P.HEALTH_THERMAL_EN if self.thermal_enabled else 0) |
                      (P.HEALTH_CONFIG if self.config_ok() else 0) | (P.HEALTH_OVERRIDE if override else 0))
            gap_mv = P.gap_to_mv(s.grip_gap, self.gap_max, cfg[17], cfg[18])
            grip_rep = P.mv_to_gap(gap_mv, self.gap_max, cfg[17], cfg[18])
            payload = P.pack_payload(
                P.STATE, now & 0xFFFFFFFF, self.cmd_seq, self.mode, fb, int(s.enc_l), int(s.enc_r),
                self.pos(P.AX_LIFT), self.pos(P.AX_ARM), self.pos(P.AX_PAN), self.servo_pos[P.AX_ELBOW], grip_rep,
                *self.ypr, self._homed_mask(), moving, sw_bits, self.grip_flags,
                max(0, min(65535, int(s.vsw_mV))), ladder_mv(self.sw_state[0], self.sw_state[1]),
                int(max(0, min(3300, gap_mv))), ladder_mv(False, not self.elbow_stowed_sw),
                int(min(255, cliff_age_us / 1000)), health, self.dec.crc_errors & 0xFFFF, 0, 0,
                self.reset_reason, self.overruns)
            self._send(P.STATE, payload)
        if now >= self.t_next_tof:
            self.t_next_tof = max(self.t_next_tof + self.TICK_TOF_US, now)
            r = self.hw.tof()
            self.tof_ok = r is not None
            if r is not None:
                self._send(P.TOF, P.pack_payload(P.TOF, now & 0xFFFFFFFF, r))
        if self.thermal_fitted and self.thermal_enabled and now >= self.t_next_thermal:
            self.t_next_thermal = max(self.t_next_thermal + self.TICK_THERMAL_US, now)
            th = self.hw.thermal()
            if th is not None:
                therm, pix = th
                self._send(P.THERMAL, P.pack_payload(P.THERMAL, now & 0xFFFFFFFF, int(round(therm / 0.0625)),
                                                     [int(round(p / 0.25)) for p in pix]))


class KinematicHardware(Hardware):
    """Ideal world for the bench fake and unit tests: joints follow commands exactly, the base integrates the
    wheel speeds, switches trip at the contract trip points, the floor is flat (cliff 67 mm)."""

    def __init__(self, clock_us, wheel_radius=0.045, track=0.380, cpr=8384.0, init=None, vsw_mV=12600):
        self.clock_us = clock_us
        self.r, self.track, self.cpr = wheel_radius, track, cpr
        self.phys = dict(init or {P.AX_LIFT: 0.330, P.AX_ARM: 0.010, P.AX_PAN: 2.90})
        self.offset = dict(self.phys)
        self.servo = {P.AX_ELBOW: ELBOW_MAX, P.AX_GRIP: 0.040, P.AX_PAN: 0.0}
        self.wheel_angle = [0.0, 0.0]
        self.x = self.y = self.yaw = 0.0
        self.vsw_mV = vsw_mV
        self.trip = {P.AX_LIFT: 0.297, P.AX_ARM: -0.003, P.AX_PAN: 3.02}
        self.hard = {P.AX_LIFT: (0.290, 1.005), P.AX_ARM: (-0.006, 0.335), P.AX_PAN: (-3.05, 3.08)}
        self.cliff_mm = 67
        self.grip_object_gap = None     # scripted object between the fingers (m) or None
        self.t_last = clock_us()

    def now_us(self):
        return int(self.clock_us())

    def rebase(self, axis):
        self.offset[axis] = self.phys[axis]

    def read(self):
        sw = (self.phys[P.AX_LIFT] <= self.trip[P.AX_LIFT], self.phys[P.AX_ARM] <= self.trip[P.AX_ARM],
              self.phys[P.AX_PAN] >= self.trip[P.AX_PAN])
        k = self.cpr / (2 * math.pi)
        contact = self.grip_object_gap is not None and self.servo[P.AX_GRIP] <= self.grip_object_gap + 1e-4
        return Sensors(int(self.wheel_angle[0] * k), int(self.wheel_angle[1] * k), self.vsw_mV, sw,
                       (math.degrees(self.yaw), 0.0, 0.0), self.cliff_mm, self.servo[P.AX_GRIP], contact,
                       self.servo[P.AX_PAN],
                       elbow_stowed=self.servo[P.AX_ELBOW] >= ELBOW_MAX - C['elbow']['stow_tol'] - 0.0335)

    def apply(self, powered, wheel_l, wheel_r, raw, servo):
        now = self.now_us()
        dt = max(0.0, (now - self.t_last) * 1e-6)
        self.t_last = now
        for ax, v in raw.items():
            lo, hi = self.hard[ax]
            self.phys[ax] = min(hi, max(lo, v + self.offset[ax]))
        if powered:
            for ax, v in servo.items():
                if ax == P.AX_GRIP and self.grip_object_gap is not None:
                    v = max(v, self.grip_object_gap)
                self.servo[ax] = v
        self.wheel_angle[0] += wheel_l * dt
        self.wheel_angle[1] += wheel_r * dt
        v = 0.5 * (wheel_l + wheel_r) * self.r
        w = (wheel_r - wheel_l) * self.r / self.track
        self.x += v * math.cos(self.yaw + 0.5 * w * dt) * dt
        self.y += v * math.sin(self.yaw + 0.5 * w * dt) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

    def tof(self):
        return [500] * 64

    def thermal(self):
        return 25.0, [22.0] * 64

"""Head pan driver core (no ROS), elec rev C10: head_pan_joint = ONE Feetech STS3215 (7.4 V version), ID 7, on its own
bus (the backup arm's Waveshare adapter, 7.0 V buck, /dev/autocart_head). Reuses sts.py (SerialBus / FakeBus).

  * position mode; joint rad (URDF, +z = CCW from above) <-> ticks: ticks = center + direction * q / RAD_PER_STEP
  * targets clamped to +-limit (soft); Goal_Speed from vmax, Acceleration register accel_reg, Torque_Limit from %
  * torque on at the present position when the bus answers (no snap), relaxed on shutdown
  * supply window: Present_Voltage outside supply_v -> relax + fault (re-enabled when back inside); anything above the
    window is also reported as `overvolt` (latched in the status: the 7.4 V servo must never see the 12 V rail)
  * comm loss: no writes, `comm` false; the last position is kept (the head holds where it is)
"""
import math
import time
from dataclasses import dataclass

from . import sts


@dataclass
class HeadConfig:
    servo_id: int = 7
    limit: float = 2.042                 # rad, soft (+-117 deg)
    vmax: float = 1.57                   # rad/s -> Goal_Speed
    accel_reg: int = 30                  # STS Acceleration register (x100 steps/s^2)
    center_ticks: int = 2048             # ticks at head_pan_joint = 0
    direction: int = 1                   # +1: +ticks = +rad
    torque_limit_pct: float = 30.0
    supply_v: tuple = (6.0, 7.6)
    comm_fail_n: int = 5                 # consecutive missed reads -> comm lost


def rad_to_ticks(q, cfg):
    return int(round(cfg.center_ticks + cfg.direction * q / sts.RAD_PER_STEP))


def ticks_to_rad(t, cfg):
    return cfg.direction * (t - cfg.center_ticks) * sts.RAD_PER_STEP


def clamp(q, cfg):
    return max(-cfg.limit, min(cfg.limit, q))


class HeadDriver:
    def __init__(self, bus, cfg=None, clock=time.monotonic, log=None):
        self.bus, self.cfg, self.clock = bus, cfg or HeadConfig(), clock
        self.log = log or (lambda level, msg: None)
        self.q = None                    # last measured position (rad), kept through a comm loss
        self.speed = 0.0
        self.volt = float('nan')
        self.max_volt = 0.0
        self.overvolt = False            # latched: the servo ever saw more than supply_v[1]
        self.temp = None
        self.comm = False
        self.enabled = False
        self.want_enabled = True         # torque on as soon as the bus answers inside the supply window
        self.fault = ''
        self.target = None
        self._written = None
        self._fails = 0

    # ------------------------------------------------------------------ bus helpers
    def _w(self, name, value):
        a, n = sts.CT[name]
        self.bus.write(self.cfg.servo_id, a, sts.le(sts.encode_sign(name, value), n))

    def _read(self):
        try:
            data, _ = self.bus.read(self.cfg.servo_id, sts.FEEDBACK_ADDR, sts.FEEDBACK_LEN)
        except sts.BusError:
            self._fails += 1
            if self.comm and self._fails >= self.cfg.comm_fail_n:
                self.comm_lost('servo %d not answering' % self.cfg.servo_id)
            return False
        self._fails = 0
        self.q = ticks_to_rad(sts.from_le(data[0:2]), self.cfg)
        self.speed = self.cfg.direction * sts.decode_sign('Present_Speed', sts.from_le(data[2:4])) * sts.RAD_PER_STEP
        self.volt = data[6] / 10.0
        self.temp = data[7]
        self.max_volt = max(self.max_volt, self.volt)
        if not self.comm:
            self.comm = True
            self.log('info', 'head servo %d answering (%.1f V, %.3f rad)' % (self.cfg.servo_id, self.volt, self.q))
        return True

    def comm_lost(self, why):
        if self.comm:
            self.log('warn', 'head comm lost (%s): head stays where it is' % why)
        self.comm = False
        self.enabled = False             # power may have gone: torque state unknown, re-enable on return
        self._written = None

    def _enable(self):
        c = self.cfg
        try:
            self._w('Torque_Limit', int(round(10.0 * c.torque_limit_pct)))
            self._w('Acceleration', int(c.accel_reg))
            self._w('Goal_Speed', max(1, int(round(c.vmax / sts.RAD_PER_STEP))))
            self._w('Goal_Position', rad_to_ticks(self.q, c))             # goal = present: no snap
            self._w('Torque_Enable', 1)
        except sts.BusError as e:
            self.log('warn', 'head enable failed: %s' % e)
            return False
        self.enabled = True
        self._written = self.q
        self.log('info', 'head torque on at %.3f rad (%.1f V)' % (self.q, self.volt))
        return True

    def relax(self, why=''):
        try:
            self._w('Torque_Enable', 0)
        except sts.BusError:
            pass
        self.enabled = False
        self._written = None
        if why:
            self.log('info', 'head relaxed: %s' % why)

    # ------------------------------------------------------------------ commands
    def set_target(self, q):
        """Clamp to +-limit; written on the next tick. Returns the clamped target."""
        if q is None or not math.isfinite(q):
            return self.target
        t = clamp(float(q), self.cfg)
        if t != q:
            self.log('warn', 'head target %.3f clamped to %.3f' % (q, t))
        self.target = t
        return t

    # ------------------------------------------------------------------ periodic
    def tick(self):
        if not self._read():
            return
        lo, hi = self.cfg.supply_v
        if not lo <= self.volt <= hi:
            if self.volt > hi and not self.overvolt:
                self.overvolt = True
                self.log('error', 'head servo supply %.1f V > %.1f V: OVERVOLTAGE on the 7.4 V servo (check the buck / '
                         'that the head adapter is not on 12 V)' % (self.volt, hi))
            why = 'supply %.1f V outside %.1f..%.1f V' % (self.volt, lo, hi)
            if self.fault != why:
                self.fault = why
                self.log('error', 'head: ' + why + ' -> torque off')
            if self.enabled:
                self.relax()
            return
        if self.fault:
            self.log('info', 'head supply back to %.1f V' % self.volt)
            self.fault = ''
        if not self.enabled:
            if not self.want_enabled or not self._enable():
                return
        if self.target is not None and self.target != self._written:
            try:
                self._w('Goal_Position', rad_to_ticks(self.target, self.cfg))
                self._written = self.target
            except sts.BusError:
                pass                     # retried next tick

    def moving(self):
        return abs(self.speed) > 0.02

    def status(self):
        r = lambda v, n=3: None if v is None or not math.isfinite(v) else round(v, n)  # noqa: E731
        return dict(ok=self.comm and self.enabled and not self.fault, comm=self.comm, enabled=self.enabled,
                    fault=self.fault, q=r(self.q, 4), target=r(self.target, 4), moving=self.moving(),
                    volt=r(self.volt, 1), max_volt=r(self.max_volt, 1), overvolt=self.overvolt, temp=self.temp)

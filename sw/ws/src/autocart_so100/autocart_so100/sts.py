"""Minimal Feetech STS3215 bus (SCS/STS protocol 0, little-endian) over pyserial, plus a simulated bus.

No vendor SDK needed: ping / read / write / sync read / sync write are all the driver uses. Control table = STS3215
(same addresses as LeRobot's feetech tables and the Feetech SMS_STS memory map).

Packet:  FF FF ID LEN INSTR P1..Pn CHK      LEN = n + 2, CHK = ~(ID + LEN + INSTR + sum(P)) & 0xFF
Status:  FF FF ID LEN ERR   P1..Pn CHK
"""
import math
import threading
import time

# ---- instructions
PING, READ, WRITE, REG_WRITE, ACTION, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x04, 0x05, 0x82, 0x83
BROADCAST = 0xFE

# ---- control table: name -> (address, size)
CT = {
    'Firmware_Major': (0, 1), 'Firmware_Minor': (1, 1), 'Model_Number': (3, 2), 'ID': (5, 1), 'Baud_Rate': (6, 1),
    'Return_Delay_Time': (7, 1), 'Response_Status_Level': (8, 1), 'Min_Position_Limit': (9, 2),
    'Max_Position_Limit': (11, 2), 'Max_Temperature_Limit': (13, 1), 'Max_Voltage_Limit': (14, 1),
    'Min_Voltage_Limit': (15, 1), 'Max_Torque_Limit': (16, 2), 'Phase': (18, 1), 'Unloading_Condition': (19, 1),
    'LED_Alarm_Condition': (20, 1), 'P_Coefficient': (21, 1), 'D_Coefficient': (22, 1), 'I_Coefficient': (23, 1),
    'Minimum_Startup_Force': (24, 2), 'CW_Dead_Zone': (26, 1), 'CCW_Dead_Zone': (27, 1), 'Protection_Current': (28, 2),
    'Angular_Resolution': (30, 1), 'Homing_Offset': (31, 2), 'Operating_Mode': (33, 1), 'Protective_Torque': (34, 1),
    'Protection_Time': (35, 1), 'Overload_Torque': (36, 1),
    # SRAM
    'Torque_Enable': (40, 1), 'Acceleration': (41, 1), 'Goal_Position': (42, 2), 'Goal_Time': (44, 2),
    'Goal_Speed': (46, 2), 'Torque_Limit': (48, 2), 'Lock': (55, 1), 'Present_Position': (56, 2),
    'Present_Speed': (58, 2), 'Present_Load': (60, 2), 'Present_Voltage': (62, 1), 'Present_Temperature': (63, 1),
    'Status': (65, 1), 'Moving': (66, 1), 'Present_Current': (69, 2),
}
EEPROM_MAX_ADDR = 39
# sign-magnitude encodings (bit index of the sign)
SIGN_BIT = {'Present_Load': 10, 'Present_Speed': 15, 'Goal_Speed': 15, 'Homing_Offset': 11}
STEPS = 4096
RAD_PER_STEP = 2.0 * math.pi / STEPS
ERR_BITS = {0: 'voltage', 1: 'angle_sensor', 2: 'overheat', 3: 'overcurrent', 5: 'overload'}

# block read covering position, speed, load, voltage, temperature (56..63)
FEEDBACK_ADDR, FEEDBACK_LEN = 56, 8


class BusError(Exception):
    pass


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, instr, params=()):
    params = list(params)
    body = [sid & 0xFF, len(params) + 2, instr & 0xFF] + [p & 0xFF for p in params]
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


def le(value, size):
    value = int(value)
    return [value & 0xFF] if size == 1 else [value & 0xFF, (value >> 8) & 0xFF]


def from_le(data):
    v = 0
    for i, b in enumerate(data):
        v |= b << (8 * i)
    return v


def decode_sign(name, raw):
    bit = SIGN_BIT.get(name)
    if bit is None:
        return raw
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


def encode_sign(name, value):
    bit = SIGN_BIT.get(name)
    if bit is None:
        return int(value)
    v = int(value)
    return (abs(v) & ((1 << bit) - 1)) | ((1 << bit) if v < 0 else 0)


def parse_status(buf):
    """Find one status packet in buf. Returns (sid, err, params, rest) or None if incomplete. Raises BusError on a
    checksum error (after resynchronising on the next header)."""
    i = buf.find(b'\xff\xff')
    while i >= 0 and i + 1 < len(buf) and len(buf) > i + 2 and buf[i + 2] == 0xFF:
        i += 1                                   # FF FF FF ...: slide to the last FF FF before the id
    if i < 0 or len(buf) < i + 5:
        return None
    sid, ln = buf[i + 2], buf[i + 3]
    end = i + 4 + ln
    if ln < 2 or len(buf) < end:
        return None
    body = buf[i + 2:end - 1]
    if checksum(body) != buf[end - 1]:
        raise BusError('checksum error id %d' % sid)
    err = buf[i + 4]
    return sid, err, bytes(buf[i + 5:end - 1]), buf[end:]


def err_names(err):
    return [n for b, n in ERR_BITS.items() if err & (1 << b)]


class SerialBus:
    """pyserial transport. Thread-safe (one lock per transaction)."""

    def __init__(self, port, baud=1000000, timeout=0.02):
        import serial                            # python3-serial
        self.ser = serial.Serial(port, baudrate=baud, timeout=0)
        self.timeout = timeout
        self.lock = threading.Lock()

    def close(self):
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass

    def _rx(self, n_packets, timeout):
        buf = b''
        out = []
        t0 = time.monotonic()
        while len(out) < n_packets and time.monotonic() - t0 < timeout:
            chunk = self.ser.read(256)
            if chunk:
                buf += chunk
            while True:
                try:
                    r = parse_status(buf)
                except BusError:
                    buf = buf[2:]
                    continue
                if r is None:
                    break
                sid, err, params, buf = r
                out.append((sid, err, params))
            if not chunk:
                time.sleep(0.0005)
        return out

    def _txrx(self, pkt, n_packets, timeout=None):
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(pkt)
            if n_packets == 0:
                return []
            return self._rx(n_packets, timeout or self.timeout)

    def ping(self, sid):
        r = self._txrx(packet(sid, PING), 1)
        return bool(r) and r[0][0] == sid

    def read(self, sid, addr, size):
        r = self._txrx(packet(sid, READ, [addr, size]), 1)
        if not r or r[0][0] != sid or len(r[0][2]) != size:
            raise BusError('read timeout id %d addr %d' % (sid, addr))
        return r[0][2], r[0][1]

    def write(self, sid, addr, data, ack=True):
        r = self._txrx(packet(sid, WRITE, [addr] + list(data)), 1 if ack and sid != BROADCAST else 0)
        if ack and sid != BROADCAST and not r:
            raise BusError('write timeout id %d addr %d' % (sid, addr))
        return r[0][1] if r else 0

    def sync_write(self, addr, size, values):
        """values: {id: [bytes]} (each len == size). No reply."""
        params = [addr, size]
        for sid, data in values.items():
            params += [sid] + list(data)
        self._txrx(packet(BROADCAST, SYNC_WRITE, params), 0)

    def sync_read(self, addr, size, ids):
        """-> {id: (bytes, err)} for the servos that answered."""
        r = self._txrx(packet(BROADCAST, SYNC_READ, [addr, size] + list(ids)), len(ids),
                       timeout=self.timeout + 0.0005 * len(ids))
        return {sid: (params, err) for sid, err, params in r if len(params) == size}


# ---------------------------------------------------------------------------------------------------- simulated servos
class FakeServo:
    def __init__(self, sid, pos=2048):
        self.id = sid
        self.reg = bytearray(80)
        self.set('Model_Number', 777)
        self.set('ID', sid)
        self.set('Max_Position_Limit', 4095)
        self.set('Max_Voltage_Limit', 140)
        self.set('Min_Voltage_Limit', 45)
        self.set('Max_Torque_Limit', 1000)
        self.set('Torque_Limit', 1000)
        self.set('Protective_Torque', 20)
        self.set('Protection_Time', 200)
        self.set('Overload_Torque', 80)
        self.set('Acceleration', 0)
        self.set('Lock', 1)
        self.pos = float(pos)
        self.vel = 0.0
        self.set('Present_Position', int(pos))
        self.set('Goal_Position', int(pos))
        self.obstacle = None        # (lo, hi): positions the servo cannot enter (an item between the jaws)
        self.ext_load = 0.0         # extra load in 0.1 % (external push)
        self.max_speed = 3400.0     # steps/s (STS3215 ~ 50 rpm at 12 V)

    def set(self, name, value):
        a, n = CT[name]
        self.reg[a:a + n] = bytes(le(encode_sign(name, value), n))

    def get(self, name):
        a, n = CT[name]
        return decode_sign(name, from_le(self.reg[a:a + n]))

    def step(self, dt):
        if self.get('Torque_Enable'):
            goal = float(self.get('Goal_Position'))
            acc = self.get('Acceleration') * 100.0 or 1e6
            err = goal - self.pos
            gs = abs(self.get('Goal_Speed'))         # 0 = full speed (Feetech)
            cap = min(self.max_speed, gs) if gs else self.max_speed
            vmax = min(cap, math.sqrt(2 * acc * abs(err)) if acc < 1e6 else cap)
            vdes = math.copysign(min(vmax, abs(err) / max(dt, 1e-3)), err)
            dv = max(-acc * dt, min(acc * dt, vdes - self.vel))
            self.vel += dv
            newp = self.pos + self.vel * dt
            if self.obstacle is not None:
                lo, hi = self.obstacle
                if self.pos >= hi and newp < hi:
                    newp, self.vel = hi, 0.0
                elif self.pos <= lo and newp > lo:
                    newp, self.vel = lo, 0.0
            self.pos = max(0.0, min(4095.0, newp))
            stall = self.obstacle is not None and abs(goal - self.pos) > 20 and abs(self.vel) < 1.0
            lim = self.get('Torque_Limit')
            load = (min(lim, 1000.0 * min(1.0, abs(goal - self.pos) / 60.0)) if stall else
                    min(lim, abs(self.vel) / self.max_speed * 150.0)) * (1 if goal >= self.pos else -1)
        else:
            self.vel = 0.0
            load = 0.0
        load += self.ext_load
        self.set('Present_Position', int(round(self.pos)))
        self.set('Present_Speed', int(round(self.vel)))
        self.set('Present_Load', int(max(-1000, min(1000, load))))
        self.set('Moving', 1 if abs(self.vel) > 5 else 0)


class FakeBus:
    """In-process STS bus: same API as SerialBus. Servos move toward Goal_Position with Acceleration while
    Torque_Enable is 1 (a Goal_Position write sets Torque_Enable, as on the real servo). Time from `clock`."""

    def __init__(self, ids, positions=None, clock=time.monotonic, voltage=12.6):
        self.clock = clock
        self.servos = {i: FakeServo(i, (positions or {}).get(i, 2048)) for i in ids}
        self.voltage = voltage
        self.t = clock()
        self.offline = set()        # ids that do not answer
        self.dead = False           # whole bus (USB pulled / bus power off)
        self.writes = []            # (sid, name or addr, value) log

    def _advance(self):
        now = self.clock()
        dt = now - self.t
        self.t = now
        while dt > 1e-9:
            h = min(dt, 0.005)
            for s in self.servos.values():
                s.step(h)
            dt -= h
        for s in self.servos.values():
            s.reg[62] = int(round(self.voltage * 10)) & 0xFF
            s.reg[63] = 35

    def _alive(self, sid):
        if self.dead or sid in self.offline or sid not in self.servos:
            return False
        return True

    def ping(self, sid):
        return self._alive(sid)

    def read(self, sid, addr, size):
        self._advance()
        if not self._alive(sid):
            raise BusError('read timeout id %d' % sid)
        return bytes(self.servos[sid].reg[addr:addr + size]), 0

    def _write(self, sid, addr, data):
        s = self.servos[sid]
        if addr <= EEPROM_MAX_ADDR and s.reg[55]:
            return                              # EEPROM locked
        s.reg[addr:addr + len(data)] = bytes(data)
        if addr <= 42 < addr + len(data):        # Goal_Position write enables torque (Feetech behaviour)
            s.reg[40] = 1
        self.writes.append((sid, addr, list(data)))

    def write(self, sid, addr, data, ack=True):
        self._advance()
        if not self._alive(sid):
            if ack:
                raise BusError('write timeout id %d' % sid)
            return 0
        self._write(sid, addr, data)
        return 0

    def sync_write(self, addr, size, values):
        self._advance()
        if self.dead:
            return
        for sid, data in values.items():
            if self._alive(sid):
                self._write(sid, addr, data)

    def sync_read(self, addr, size, ids):
        self._advance()
        return {sid: (bytes(self.servos[sid].reg[addr:addr + size]), 0) for sid in ids if self._alive(sid)}

    def close(self):
        pass

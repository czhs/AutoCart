"""AutoCart laptop <-> ESP32 serial protocol, PROTO 1.3 (sw/CONTRACT.md section 1, section 10).

1.3 (2026-11-22, swappable end-effector module, fw/include/autocart_protocol.h): CONFIG 26 end_effector (0 = SO-100
module, DEFAULT; 1 = elbow + gripper) is REQUIRED for config_ok; ARM refusal detail 7 = CONFIG 26 disagrees with the
fitted module; switch_bits bit3 = SO100_STOWED in the SO-100 module (detail 6 = seat the arm on its rest); CMD flag 0x04
TCP_CLEAR (R9; the verified chains never need it). Additive: frame sizes and every 1.2 field unchanged.

1.2 (2026-11-22): axis 3 = ELBOW (was head tilt, never fitted): CMD/STATE elbow_pos, J bit 3, HELLO bit0 FEAT_ELBOW,
CONFIG 11 elbow_rate (+ optional 20-25); STATE cliff_mm -> ladder_b_mV; fault bits 11/12 -> NUT_SEPARATED / ELBOW;
ACTION 8 OVERRIDE (arg 1 = NUT_SEATED). Frame sizes unchanged.

Elec rev C8 (2026-11-23, no wire change): the SO100_STOWED and LIFT_NUT_SEATED switches are deleted. SO-100 module:
switch_bits bits 2/3 stay 0, detail 6 is never sent, F_NUT_SEPARATED never set, OVERRIDE answers BAD_ARG. "Seated" comes
from the so100 driver (joint encoders); the bridge sets TCP_CLEAR while it is seated (R9: the firmware moves the lift UP
only with it) and holds the wheels while it is not (so100_gate.py). The lift stays homed through an e-stop.

Elec rev C9 (2026-12-05, no wire change): the hardware e-stop (button, relay, GPIO35 sense) is deleted. MODE_ESTOP,
F_ESTOP, F_BATTERY_WARN / F_BATTERY_LOW and ARM details 1 / 3 are never sent; STATE vsw_mV = 0 (no battery sense).
F_DRIVER code 9 (welded relay) is gone. Battery J1 unplugged = both TMC2209 silent = F_DRIVER code 1 (ARM detail 8).
Stop = software DISARM / STOP, heartbeat timeout, or unplug the battery.

Elec rev C10 (2026-12-05, no wire change): HELLO bit5 FEAT_PAN_EXTERNAL = head_pan_joint is an STS3215 on the laptop's
head bus (autocart_so100 head_driver): the ESP32 ignores CMD pan_pos / pan_vmax / joint_mask bit2, STATE pan_pos = 0,
CONFIG pan keys accepted and ignored. STATE vsw_mV is the measured battery again (GPIO35 divider; 0 or < 9000 = not
sensed / J1 out) and F_BATTERY_WARN / F_BATTERY_LOW are sent again.

Pure Python, no ROS imports: shared by the bridge, the ESP32 emulator, the sim and the tests.
Frame on the wire: COBS(raw) + 0x00, raw = type:u8 | seq:u8 | payload | crc16:u16le,
CRC-16/CCITT-FALSE over type, seq, payload.
"""
from collections import namedtuple
import struct

from .constants_gen import C as _C

PROTO_MAJOR = 1
PROTO_MINOR = 3
MAX_RAW = 254

# ---------------------------------------------------------------- message types
STATE = 0x01
TOF = 0x03
THERMAL = 0x04      # RESERVED: AMG8833 removed (spec head override 2026-11-21); bridge ignores it
ACK = 0x05
HELLO = 0x06
LOG = 0x7E
FAULT = 0x7F
CMD = 0x10
ACTION = 0x11
CONFIG = 0x12

# (name, struct format, field names). LOG is variable length and handled separately.
MESSAGES = {
    STATE: ('STATE', '<IBBHii5f3hBBBBHHHHBBHHHBB', (
        't_us', 'cmd_seq', 'mode', 'fault_bits', 'enc_l', 'enc_r',
        'lift_pos', 'arm_pos', 'pan_pos', 'elbow_pos', 'grip_gap',
        'yaw', 'pitch', 'roll', 'homed_mask', 'moving_mask', 'switch_bits', 'grip_flags',
        'vsw_mV', 'ladder_mV', 'grip_fb_mV', 'ladder_b_mV', 'cliff_age', 'health',
        'rx_crc_err', 'amg_err', 'tof_err', 'reset_reason', 'overruns')),
    TOF: ('TOF', '<IB64H', None),          # t_us, n, ranges[64]
    THERMAL: ('THERMAL', '<Ih64h', None),  # t_us, thermistor, pixels[64]
    ACK: ('ACK', '<BBBB', ('acked_seq', 'acked_type', 'result', 'detail')),
    HELLO: ('HELLO', '<BBIBB3f', ('proto_major', 'proto_minor', 'git_hash', 'reset_reason', 'features',
                                  'arm_max', 'lift_steps_per_m', 'pan_steps_per_rad')),
    FAULT: ('FAULT', '<HBBi', ('code', 'axis', 'active', 'data')),
    CMD: ('CMD', '<10fBB', ('wheel_l', 'wheel_r', 'lift_pos', 'arm_pos', 'pan_pos', 'elbow_pos', 'grip_gap',
                            'lift_vmax', 'arm_vmax', 'pan_vmax', 'joint_mask', 'flags')),
    ACTION: ('ACTION', '<BB', ('op', 'arg')),
    CONFIG: ('CONFIG', '<Hf', ('key', 'value')),
}
SIZES = {t: struct.calcsize(f) for t, (_, f, _) in MESSAGES.items()}
assert SIZES[STATE] == 64 and SIZES[TOF] == 133 and SIZES[THERMAL] == 134 and SIZES[ACK] == 4
assert SIZES[HELLO] == 20 and SIZES[FAULT] == 8 and SIZES[CMD] == 42 and SIZES[ACTION] == 2 and SIZES[CONFIG] == 6

State = namedtuple('State', MESSAGES[STATE][2])
Ack = namedtuple('Ack', MESSAGES[ACK][2])
Hello = namedtuple('Hello', MESSAGES[HELLO][2])
Fault = namedtuple('Fault', MESSAGES[FAULT][2])
Cmd = namedtuple('Cmd', MESSAGES[CMD][2])
Action = namedtuple('Action', MESSAGES[ACTION][2])
Config = namedtuple('Config', MESSAGES[CONFIG][2])
Tof = namedtuple('Tof', ('t_us', 'n', 'ranges'))
Thermal = namedtuple('Thermal', ('t_us', 'thermistor', 'pixels'))
Log = namedtuple('Log', ('level', 'text'))
_TUPLES = {STATE: State, ACK: Ack, HELLO: Hello, FAULT: Fault, CMD: Cmd, ACTION: Action, CONFIG: Config}

# ---------------------------------------------------------------- enums
MODE_BOOT, MODE_DISARMED, MODE_HOMING, MODE_ARMED, MODE_ESTOP, MODE_FAULT = range(6)
MODE_LINK_LOST = 255
MODE_NAMES = {0: 'BOOT', 1: 'DISARMED', 2: 'HOMING', 3: 'ARMED', 4: 'ESTOP', 5: 'FAULT', 255: 'LINK_LOST'}

FAULT_NAMES = ('HEARTBEAT', 'ESTOP', 'DRIVE_STALL', 'DRIVE_OVERLOAD', 'HOMING_TIMEOUT', 'LADDER_FAULT',
               'BATTERY_WARN', 'BATTERY_LOW', 'CLIFF', 'CLIFF_STALE', 'IMU_STALE', 'NUT_SEPARATED', 'ELBOW',
               'SOFT_LIMIT', 'UNEXPECTED_SWITCH', 'DRIVER')
F_HEARTBEAT, F_ESTOP, F_DRIVE_STALL, F_DRIVE_OVERLOAD, F_HOMING_TIMEOUT, F_LADDER_FAULT, F_BATTERY_WARN, \
    F_BATTERY_LOW, F_CLIFF, F_CLIFF_STALE, F_IMU_STALE, F_NUT_SEPARATED, F_ELBOW, F_SOFT_LIMIT, \
    F_UNEXPECTED_SWITCH, F_DRIVER = range(16)
F_RESERVED = F_DRIVER                                     # pre-rev-C7 name of bit 15
F_TOF_ERR, F_THERMAL_ERR = F_NUT_SEPARATED, F_ELBOW      # PROTO 1.1 names of bits 11/12 (sensors removed)
LATCHING_FAULTS = (F_DRIVE_STALL, F_HOMING_TIMEOUT, F_LADDER_FAULT, F_BATTERY_LOW, F_ELBOW, F_DRIVER)
# elec rev C7: TMC2209 over UART. FAULT DRIVER data = code, axis = lift / arm (0 = bus-wide)
DRIVER_FAULT_DETAIL = {1: 'no reply (carrier unseated, UART wire, address strap)', 2: 'wrong chip or straps (MS1/MS2/SPREAD/EN)',
                       3: 'UART write lost', 4: 'register read-back mismatch', 5: 'driver reset (VM dip): re-configured',
                       6: 'over-temperature', 7: 'short to GND / VS (motor wiring)', 8: 'charge-pump undervoltage'}
# (code 9, the welded e-stop relay, was deleted with the relay in elec rev C9; code 1 on both drivers = battery out)
ELBOW_FAULT_DETAIL = {1: 'stow not confirmed by ELBOW_STOWED (fuse sheared?)', 2: 'ELBOW_STOWED opened while stowed'}

# axis indices: joint_mask / homed_mask bit order
AX_LIFT, AX_ARM, AX_PAN, AX_ELBOW, AX_GRIP = range(5)
AX_TILT = AX_ELBOW                                         # PROTO 1.1 name of axis 3
JOINT_NAMES = ('lift_joint', 'arm_joint', 'head_pan_joint', 'elbow_joint', 'gripper_joint')
# FAULT.axis numbering (1.3): 0 none, 1 lift ... 5 grip, 6 left wheel, 7 right wheel
FAULT_AXIS_JOINT = ('', 'lift_joint', 'arm_joint', 'head_pan_joint', 'elbow_joint', 'gripper_joint',
                    'left_wheel_joint', 'right_wheel_joint')

FLAG_DRIVE_ENABLE = 0x01
FLAG_CLIFF_OVERRIDE = 0x02
FLAG_TCP_CLEAR = 0x04      # 1.3, SO-100 only: TCP outside every shelf bay (R9). Rev C8: set by the bridge while the
                           # so100 driver reports the arm seated (so100_gate.py); the firmware lifts UP only with it.

HEALTH_HEARTBEAT, HEALTH_IMU, HEALTH_CLIFF, HEALTH_OVERRIDE_NUT, HEALTH_THERMAL, HEALTH_THERMAL_EN, HEALTH_CONFIG, \
    HEALTH_OVERRIDE = (1 << i for i in range(8))
HEALTH_TOF = HEALTH_OVERRIDE_NUT                           # PROTO 1.1 name of bit 3

# STATE.switch_bits (1.2)
SW_LIFT_HOME, SW_ARM_HOME, SW_NUT_SEATED, SW_ELBOW_STOWED = 0x01, 0x02, 0x04, 0x08
SW_SO100_STOWED = SW_ELBOW_STOWED   # 1.3 name; rev C8: the lever is deleted, never set (seated = so100 encoders)
SW_LADDER_B_BAD, SW_LADDER_A_BAD = 0x40, 0x80

FEAT_ELBOW, FEAT_GRIP_FB, FEAT_PAN_SERVO, FEAT_ARM_TWO_STAGE, FEAT_THERMAL = (1 << i for i in range(5))
FEAT_TILT = FEAT_ELBOW                                     # PROTO 1.1 name of bit 0
FEAT_PAN_EXTERNAL = 1 << 5   # elec rev C10: pan is the laptop head_driver's STS3215 (CMD pan ignored, STATE pan_pos 0)

OP_ARM, OP_DISARM, OP_HOME, OP_CLEAR_FAULT, OP_THERMAL, OP_REBOOT, OP_HELLO_REQ, OP_OVERRIDE = range(1, 9)
OVERRIDE_NUT_SEATED = 1
REBOOT_MAGIC = 0xA5
ACK_OK, ACK_BAD_ARG, ACK_REFUSED_STATE, ACK_BUSY, ACK_UNKNOWN_KEY = range(5)
ACK_RESULT_NAMES = ('OK', 'BAD_ARG', 'REFUSED_STATE', 'BUSY', 'UNKNOWN_KEY')
ARM_REFUSE_DETAIL = {1: 'VSW low (pre-rev-C9 firmware only)', 2: 'CONFIG incomplete', 3: 'BATTERY_LOW (pre-rev-C9 only)',
                     4: 'not DISARMED', 5: 'latched fault',
                     6: 'elbow position unknown and ELBOW_STOWED open: swing the forearm to the stow by hand '
                        '(legacy elbow module only; never sent with the SO-100 since elec rev C8)',
                     7: 'CONFIG 26 end_effector disagrees with the module on the carrier (END_EFFECTOR switch)',
                     8: 'stepper drivers not configured over UART yet (battery J1 unplugged? they re-configure '
                        'within ~2 s of plugging it in) or a DRIVER fault (see its detail)'}

LOG_DEBUG, LOG_INFO, LOG_WARN, LOG_ERROR = 10, 20, 30, 40

# CONFIG keys (1.3): key -> (name, default, lo, hi). 1-19 required for ARM; 20-25 optional calibrations (1.2).
CONFIG_KEYS = {
    1: ('wheel_kp', 0.08, 0.0, 1.0),
    2: ('wheel_ki', 0.8, 0.0, 10.0),
    3: ('wheel_accel', 12.0, 1.0, 40.0),
    4: ('lift_accel', _C['lift']['accel'], 0.01, 0.2),          # sw/constants.yaml lift_screws[lift_screw]
    5: ('arm_accel', 0.30, 0.05, 1.0),
    6: ('pan_accel', 3.0, 0.5, 10.0),
    7: ('heartbeat_timeout_ms', 250.0, 100.0, 1000.0),
    8: ('grip_hold_squeeze', 0.003, 0.0, 0.01),
    9: ('cliff_drop_mm', 80.0, 30.0, 200.0),
    10: ('cliff_floor_mm', 67.0, 20.0, 400.0),
    11: ('elbow_rate', 2.618, 0.2, 2.62),       # hi above 2.618 so the f32 round trip of the default passes
    12: ('lift_home_pos', 0.297, 0.25, 0.35),
    13: ('arm_home_pos', -0.003, -0.02, 0.0),
    14: ('pan_home_pos', 3.02, 2.9, 3.14),
    15: ('grip_us_open', 2000.0, 500.0, 2500.0),
    16: ('grip_us_closed', 1000.0, 500.0, 2500.0),
    17: ('grip_fb_open_mV', 2500.0, 0.0, 3300.0),
    18: ('grip_fb_closed_mV', 500.0, 0.0, 3300.0),
    19: ('lift_steps_per_m', float(_C['lift']['steps_per_m']), 1e5, 2e6),   # TR8x8 200000 / TR8x2 800000
    20: ('pan_us_neg90', 833.0, 500.0, 2500.0),
    21: ('pan_us_pos90', 2167.0, 500.0, 2500.0),
    22: ('pan_fb_neg90_mV', 275.0, 0.0, 3300.0),
    23: ('pan_fb_pos90_mV', 1375.0, 0.0, 3300.0),
    24: ('elbow_us_0', _C['elbow']['us_at_min'], 500.0, 2500.0),     # sw/constants.yaml (3 deg inside the stops)
    25: ('elbow_us_180', _C['elbow']['us_at_max'], 500.0, 2500.0),
    26: ('end_effector', 0.0 if _C.get('end_effector', 'so100') == 'so100' else 1.0, 0.0, 1.0),   # 1.3, REQUIRED
}
EE_SO100, EE_ELBOW = 0, 1
CONFIG_REQUIRED = tuple(range(1, 20)) + (26,)
CONFIG_KEY_BY_NAME = {v[0]: k for k, v in CONFIG_KEYS.items()}

# ESP-IDF esp_reset_reason_t
RESET_POWERON, RESET_EXT, RESET_SW, RESET_PANIC, RESET_INT_WDT, RESET_TASK_WDT, RESET_WDT = 1, 2, 3, 4, 5, 6, 7
RESET_BROWNOUT = 9


# ---------------------------------------------------------------- CRC + COBS
def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0)."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out = bytearray(b'\x00')
    code_idx, code = 0, 1
    last = len(data) - 1
    for i, b in enumerate(data):
        if b == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF and i != last:   # canonical: no empty trailing block after a full one
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data):
    """Decode one COBS block (without the trailing 0x00). Raises ValueError on a malformed block."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ValueError('zero byte inside COBS block')
        i += 1
        end = i + code - 1
        if end > n:
            raise ValueError('COBS block truncated')
        chunk = data[i:end]
        if 0 in chunk:
            raise ValueError('zero byte inside COBS block')
        out += chunk
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


# ---------------------------------------------------------------- pack / unpack
def build_raw(msg_type, seq, payload):
    body = bytes((msg_type & 0xFF, seq & 0xFF)) + payload
    if len(body) + 2 > MAX_RAW:
        raise ValueError('raw frame too long: %d' % (len(body) + 2))
    return body + struct.pack('<H', crc16(body))


def encode_frame(msg_type, seq, payload):
    return cobs_encode(build_raw(msg_type, seq, payload)) + b'\x00'


def pack_payload(msg_type, *args, **kw):
    """pack_payload(CMD, wheel_l=..., ...) or positional. TOF/THERMAL: (t_us, values...) ; LOG: (level, text)."""
    if msg_type == LOG:
        level, text = (args + (kw.get('level'), kw.get('text')))[:2] if args else (kw['level'], kw['text'])
        tb = text.encode('utf-8')[:120]
        return struct.pack('<B', level) + tb
    if msg_type == TOF:
        t_us, ranges = (args[0], args[1]) if args else (kw['t_us'], kw['ranges'])
        return struct.pack('<IB64H', t_us & 0xFFFFFFFF, 64, *[max(0, min(0xFFFF, int(r))) for r in ranges])
    if msg_type == THERMAL:
        t_us, therm, pix = (args[0], args[1], args[2]) if args else (kw['t_us'], kw['thermistor'], kw['pixels'])
        return struct.pack('<Ih64h', t_us & 0xFFFFFFFF, int(therm), *[int(p) for p in pix])
    name, fmt, fields = MESSAGES[msg_type]
    if kw:
        args = tuple(kw[f] for f in fields)
    return struct.pack(fmt, *args)


def unpack_payload(msg_type, payload):
    """Return a namedtuple, or raise ValueError (unknown type / wrong length)."""
    if msg_type == LOG:
        if not 1 <= len(payload) <= 121:
            raise ValueError('bad LOG length')
        return Log(payload[0], payload[1:].decode('utf-8', 'replace'))
    if msg_type not in MESSAGES:
        raise ValueError('unknown type 0x%02x' % msg_type)
    if len(payload) != SIZES[msg_type]:
        raise ValueError('bad length for type 0x%02x: %d' % (msg_type, len(payload)))
    vals = struct.unpack(MESSAGES[msg_type][1], payload)
    if msg_type == TOF:
        return Tof(vals[0], vals[1], vals[2:])
    if msg_type == THERMAL:
        return Thermal(vals[0], vals[1], vals[2:])
    return _TUPLES[msg_type](*vals)


def parse_raw(raw, extra_types=None):
    """raw (decoded COBS) -> (type, seq, payload bytes). Raises ValueError on CRC/length errors."""
    if len(raw) < 4:
        raise ValueError('frame too short')
    if crc16(raw[:-2]) != struct.unpack('<H', raw[-2:])[0]:
        raise ValueError('CRC mismatch')
    return raw[0], raw[1], raw[2:-2]


class FrameDecoder:
    """Stream decoder. feed(bytes) -> list of (type, seq, msg). Invalid frames are dropped and counted.

    accept: set of message types this side accepts (others count as errors). decode_types: types decoded to
    namedtuples; other accepted types are returned with the raw payload bytes (used for the sim HAL).
    """

    def __init__(self, accept=None, on_raw_text=None, max_buffer=4096):
        self.accept = set(accept) if accept is not None else set(MESSAGES) | {LOG}
        self.on_raw_text = on_raw_text
        self.buf = bytearray()
        self.max_buffer = max_buffer
        self.crc_errors = 0       # COBS / CRC / length / unknown type
        self.seq_gaps = 0
        self.frames = 0
        self._last_seq = None

    def reset_seq(self):
        self._last_seq = None

    def _rescue(self, chunk):
        if not self.on_raw_text:
            return
        run = bytearray()
        for b in bytes(chunk) + b'\x00':
            if 32 <= b < 127 or b in (9,):
                run.append(b)
            else:
                if len(run) >= 16:
                    self.on_raw_text(run.decode('ascii', 'replace'))
                run = bytearray()

    def feed(self, data):
        out = []
        self.buf += data
        while True:
            idx = self.buf.find(0)
            if idx < 0:
                if len(self.buf) > self.max_buffer:       # garbage without delimiter: drop
                    self._rescue(self.buf)
                    self.buf.clear()
                    self.crc_errors += 1
                break
            chunk = bytes(self.buf[:idx])
            del self.buf[:idx + 1]
            if not chunk:
                continue
            try:
                raw = cobs_decode(chunk)
                t, seq, payload = parse_raw(raw)
                if t not in self.accept:
                    raise ValueError('type not accepted')
                msg = unpack_payload(t, payload) if (t in MESSAGES or t == LOG) else payload
            except (ValueError, struct.error):
                self.crc_errors += 1
                self._rescue(chunk)
                continue
            if self._last_seq is not None:
                gap = (seq - self._last_seq - 1) & 0xFF
                if gap and gap < 128:
                    self.seq_gaps += gap
            self._last_seq = seq
            self.frames += 1
            out.append((t, seq, msg))
        return out


def split_frames(buf):
    """Split a byte buffer on 0x00 delimiters. Returns (list of complete frames incl. delimiter, remainder)."""
    frames = []
    start = 0
    while True:
        idx = buf.find(b'\x00', start)
        if idx < 0:
            break
        frames.append(bytes(buf[start:idx + 1]))
        start = idx + 1
    return frames, bytes(buf[start:])


def frame_type(frame):
    """Best-effort type of an encoded frame (without validating), or None."""
    try:
        raw = cobs_decode(frame.rstrip(b'\x00'))
        return raw[0] if raw else None
    except ValueError:
        return None


# ---------------------------------------------------------------- helpers
def gap_to_mv(gap, gap_max, fb_open, fb_closed):
    return fb_closed + (fb_open - fb_closed) * (gap / gap_max if gap_max > 0 else 0.0)


def mv_to_gap(mv, gap_max, fb_open, fb_closed):
    span = fb_open - fb_closed
    return 0.0 if span == 0 else (mv - fb_closed) / span * gap_max


def fault_names(bits):
    return [FAULT_NAMES[i] for i in range(16) if bits & (1 << i)]


def make_test_vectors():
    """Deterministic vectors for every message type (contract 1.1: shared with the firmware native tests)."""
    vec = {'crc_check': {'ascii': '123456789', 'crc16': '0x%04X' % crc16(b'123456789')}, 'frames': []}

    def add(name, t, seq, payload):
        raw = build_raw(t, seq, payload)
        vec['frames'].append({'name': name, 'type': t, 'seq': seq, 'payload_hex': payload.hex(),
                              'raw_hex': raw.hex(), 'encoded_hex': (cobs_encode(raw) + b'\x00').hex()})

    add('STATE', STATE, 7, pack_payload(STATE, 123456789, 5, MODE_ARMED, 0x2001, 1000, -2000, 0.5, 0.1, 1.2,
                                         -0.35, 0.05, 9000, -150, 30, 0x1F, 0x01, 0x00, 0x02, 12600, 300, 1500,
                                         67, 3, 0x4F, 0, 0, 0, RESET_POWERON, 0))
    add('TOF', TOF, 8, pack_payload(TOF, 42, [i * 10 for i in range(64)]))
    add('THERMAL', THERMAL, 9, pack_payload(THERMAL, 43, 400, [88 + i for i in range(64)]))
    add('ACK', ACK, 10, pack_payload(ACK, 3, ACTION, ACK_REFUSED_STATE, 2))
    add('HELLO', HELLO, 0, pack_payload(HELLO, PROTO_MAJOR, PROTO_MINOR, 0xA1B2C3D4, RESET_POWERON,
                                        FEAT_ELBOW | FEAT_GRIP_FB, 0.163, 800000.0, 1273.24))
    add('LOG', LOG, 11, pack_payload(LOG, LOG_INFO, 'lift home drift 42 um'))
    add('FAULT', FAULT, 12, pack_payload(FAULT, F_UNEXPECTED_SWITCH, 2, 1, -42))
    add('CMD', CMD, 0, pack_payload(CMD, 1.0, -1.0, 0.6, 0.15, 0.0, -0.35, 0.05, 0.0, 0.0, 0.0, 0x1F,
                                     FLAG_DRIVE_ENABLE))
    add('CMD_zeros', CMD, 0, pack_payload(CMD, *([0.0] * 10), 0, 0))
    add('ACTION', ACTION, 1, pack_payload(ACTION, OP_ARM, 0))
    add('CONFIG', CONFIG, 2, pack_payload(CONFIG, 19, 800000.0))
    add('LOG_max', LOG, 255, pack_payload(LOG, LOG_ERROR, 'x' * 120))
    # COBS edge cases (not protocol frames): runs of zeros and a 254-byte block
    vec['cobs'] = []
    for data in (b'', b'\x00', b'\x00\x00', b'\x11\x22\x00\x33', bytes(range(1, 255)), bytes(254),
                 bytes((i % 255) + 1 for i in range(254))):
        vec['cobs'].append({'raw_hex': data.hex(), 'encoded_hex': cobs_encode(data).hex()})
    return vec

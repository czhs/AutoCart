"""Firmware-in-the-loop (FIL) link between autocart_sim and the firmware's native build.

PROPOSED CONTRACT ADDITION (sim HAL v1, see change request in the bridge report). The sim launches the native
firmware as a child process:

    <firmware_cmd> --reset-reason N --rtc-file PATH

and talks to it over the child's stdin/stdout with the same framing as UART0 (COBS + 0x00, CRC-16/CCITT-FALSE,
type | seq | payload | crc). One byte stream carries two kinds of frames:

  * types 0x40-0x4F = sim HAL (below), between the sim's "physics" and the firmware's pins;
  * every other frame = UART0 traffic. The sim forwards it unchanged, frame by frame, between the child and the
    pty /tmp/autocart_esp32_sim that the bridge opens. Undecodable runs (panic text) are forwarded too, so the
    bridge's raw-text rescue still shows them.

The sim is the clock master: each HAL_SENSORS carries t_us (sim time); the firmware uses the latest one as
esp_timer_get_time() and runs one control tick per HAL_SENSORS (1 kHz at the default 1 ms physics step). Steppers
are open loop: the sim moves each joint by the DELTA of the firmware's cumulative step counter, so restored (RTC)
counters never jump the mechanism. RTC_NOINIT memory = the --rtc-file (deleted by the sim on power-on).
Exit codes: 0 or 3 = software reset (REBOOT, respawned with reset reason SW), anything else = PANIC (respawned with
reason PANIC). `/sim/reset` kills the child and respawns it with POWERON.

  0x40 HAL_SENSORS  sim->fw  every tick  '<IiiHHBHHhhhBH' t_us, enc_l, enc_r, vsw_mV, ladder_mV, switch_bits(raw:
                                          bit0 lift, bit1 arm, bit2 pan), grip_fb_mV, pan_fb_mV, yaw, pitch, roll
                                          (0.01 deg, ROS sense), imu_valid, cliff_mm (0xFFFF invalid)
  0x41 HAL_ACT      fw->sim  every tick  '<ffiiiHHHB' duty_l, duty_r (-1..1, + = forward), lift_steps, arm_steps,
                                          pan_steps (cumulative, + = + joint), elbow_us (1.1: tilt_us), grip_us, pan_us (0 = PWM low),
                                          enable (bit0 wheel drivers, bit1 stepper EN, bit2 servo PWM)
  0x42 HAL_TOF      sim->fw  15 Hz       '<I64H'  t_us, VL53L5CX ranges mm (0 invalid)
  0x43 HAL_THERMAL  sim->fw  10 Hz       '<Ih64h' t_us, thermistor (0.0625 degC), pixels (0.25 degC)

Servo pulse mapping (sim "truth", mirrored by CONFIG 15-16 for the gripper): elbow angle = (us - 833) / 1334 * pi;
pan servo angle = (us - 1500) * (3*pi/4) / 1000 (SER0044 270 deg); gripper gap = linear between grip_us_closed (0) and
grip_us_open (gap_max). Feedback: grip_fb_mV linear between grip_fb_closed_mV and grip_fb_open_mV.
"""
import math
import os
import shlex
import struct
import subprocess

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import ladder_mv

HAL_SENSORS, HAL_ACT, HAL_TOF, HAL_THERMAL = 0x40, 0x41, 0x42, 0x43
FMT = {HAL_SENSORS: '<IiiHHBHHhhhBH', HAL_ACT: '<ffiiiHHHB', HAL_TOF: '<I64H', HAL_THERMAL: '<Ih64h'}
SIZE = {k: struct.calcsize(v) for k, v in FMT.items()}
HAL_TYPES = set(FMT)


def is_hal(t):
    return 0x40 <= t <= 0x4F


class SimTruth:
    """Physical constants the firmware does not know (it gets them from CONFIG / compile-time defaults)."""
    lift_steps_per_m = 800000.0
    arm_steps_per_m = 40000.0
    pan_steps_per_rad = 1273.24
    grip_us_open, grip_us_closed = 2000.0, 1000.0
    grip_fb_open_mV, grip_fb_closed_mV = 2500.0, 500.0
    pan_fb_mV_per_rad = 3300.0 / (1.5 * math.pi)


class HalSimEndpoint:
    """Sim side of FIL: owns the child process and maps HAL frames to SimWorld."""

    def __init__(self, world, uart_write, firmware_cmd, rtc_file, log=print, pan_servo=False, truth=None):
        self.w, self.uart_write, self.log = world, uart_write, log
        self.cmd = shlex.split(firmware_cmd)
        self.rtc_file = rtc_file
        self.pan_servo = pan_servo
        self.truth = truth or SimTruth()
        self.proc = None
        self.rx = b''
        self.seq = 0
        self.prev_steps = None
        self.act = None
        self.respawns = 0
        self.uart_frames = 0
        self.spawn(P.RESET_POWERON)

    # ------------------------------------------------------------------ process
    def spawn(self, reset_reason):
        self.kill()
        if reset_reason in (P.RESET_POWERON, P.RESET_BROWNOUT, P.RESET_EXT):
            try:
                os.unlink(self.rtc_file)
            except OSError:
                pass
        cmd = self.cmd + ['--reset-reason', str(reset_reason), '--rtc-file', self.rtc_file]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(self.proc.stdout.fileno(), False)
        self.rx = b''
        self.prev_steps = None
        self.act = None
        self.log('FIL: started %s (reset_reason %d, pid %d)' % (' '.join(cmd), reset_reason, self.proc.pid))

    def kill(self):
        p, self.proc = self.proc, None
        if p is not None and p.poll() is None:
            p.kill()
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass

    def check_alive(self):
        if self.proc is None:
            return
        rc = self.proc.poll()
        if rc is not None:
            reason = P.RESET_SW if rc in (0, 3) else P.RESET_PANIC
            self.respawns += 1
            self.log('FIL: firmware exited with %d -> respawn (reset_reason %d)' % (rc, reason))
            self.spawn(reason)

    # ------------------------------------------------------------------ io
    def _send(self, t, payload):
        if self.proc is None:
            return
        try:
            self.proc.stdin.write(P.encode_frame(t, self.seq, payload))
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError):
            return
        self.seq = (self.seq + 1) & 0xFF

    def from_bridge(self, frames):
        """Complete UART frames from the pty (bridge -> ESP), forwarded unchanged."""
        if self.proc is None or not frames:
            return
        try:
            self.proc.stdin.write(b''.join(frames))
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError):
            pass

    def poll(self):
        """Read the child's stdout: HAL frames are consumed, UART frames go to the bridge."""
        if self.proc is None:
            return
        try:
            data = self.proc.stdout.read(65536)
        except (BlockingIOError, OSError):
            data = None
        if not data:
            return
        frames, self.rx = P.split_frames(self.rx + data)
        out = []
        for fr in frames:
            t = P.frame_type(fr)
            if t is not None and is_hal(t):
                try:
                    tt, _, payload = P.parse_raw(P.cobs_decode(fr[:-1]))
                except ValueError:
                    continue
                if tt == HAL_ACT and len(payload) == SIZE[HAL_ACT]:
                    self.act = struct.unpack(FMT[HAL_ACT], payload)
            else:
                out.append(fr)
        if out:
            self.uart_frames += len(out)
            self.uart_write(b''.join(out))

    # ------------------------------------------------------------------ physics mapping
    def apply(self):
        """Apply the latest HAL_ACT to the world (called before every physics step)."""
        w, tr = self.w, self.truth
        a = self.act
        if a is None:
            w.wheel_on = False
            return
        duty_l, duty_r, ls, as_, ps, tilt_us, grip_us, pan_us, en = a
        powered = not w.estop
        w.wheel_mode = 'duty'
        w.wheel_on = bool(en & 1) and powered
        w.wheel_cmd = [duty_l, duty_r]
        steps = (ls, as_, ps)
        if self.prev_steps is not None and powered and en & 2:
            dl, da, dp = ((s - p + 2 ** 31) % 2 ** 32 - 2 ** 31 for s, p in zip(steps, self.prev_steps))
            t = w.ctrl_target
            t['lift'] = min(1.01, max(0.28, t['lift'] + dl / tr.lift_steps_per_m))
            t['arm'] = min(0.34, max(-0.01, t['arm'] + da / tr.arm_steps_per_m))
            if not self.pan_servo:
                t['pan'] = min(3.1, max(-3.1, t['pan'] + dp / tr.pan_steps_per_rad))
        self.prev_steps = steps
        w.servo_on = bool(en & 4) and powered
        if w.servo_on:
            t = w.ctrl_target
            if tilt_us:      # PROTO 1.2: elbow pulse (833 us = 0, 2167 us = pi; CONFIG 24/25 defaults)
                t['elbow'] = min(math.pi, max(0.0, (tilt_us - 833.0) / (2167.0 - 833.0) * math.pi))
            if grip_us:
                f = (grip_us - tr.grip_us_closed) / (tr.grip_us_open - tr.grip_us_closed)
                t['grip'] = min(w.gap_max, max(0.0, f * w.gap_max))
            if self.pan_servo and pan_us:
                t['pan'] = (pan_us - 1500.0) * (0.75 * math.pi) / 1000.0

    def send_sensors(self):
        w, tr = self.w, self.truth
        el, er = w.encoders()
        sw = w.switches()
        bits = (1 if sw[0] else 0) | (2 if sw[1] else 0) | (4 if sw[2] else 0)
        gap = w.gap()
        fb = tr.grip_fb_closed_mV + (tr.grip_fb_open_mV - tr.grip_fb_closed_mV) * gap / w.gap_max
        pan_fb = 1650.0 + w.q('head_pan_joint') * tr.pan_fb_mV_per_rad
        yaw, pitch, roll = w.ypr_deg()
        cl = w.cache['cliff_mm']
        t_us = int(round(w.d.time * 1e6)) + 1
        payload = struct.pack(FMT[HAL_SENSORS], t_us & 0xFFFFFFFF, el, er, 0 if w.estop else w.vsw_mV,
                              ladder_mv(sw[0], sw[1]), bits, int(fb), int(max(0, min(3300, pan_fb))),
                              int(round(yaw * 100)), int(round(pitch * 100)), int(round(roll * 100)), 1,
                              0xFFFF if cl is None else max(0, min(0xFFFE, cl)))
        self._send(HAL_SENSORS, payload)

    def send_tof(self):
        t_us = int(round(self.w.d.time * 1e6)) + 1
        self._send(HAL_TOF, struct.pack(FMT[HAL_TOF], t_us & 0xFFFFFFFF, *self.w.cache['tof']))

    def send_thermal(self):
        t_us = int(round(self.w.d.time * 1e6)) + 1
        th, pix = self.w.cache['thermal']
        self._send(HAL_THERMAL, struct.pack(FMT[HAL_THERMAL], t_us & 0xFFFFFFFF, int(round(th / 0.0625)),
                                            *[int(round(p / 0.25)) for p in pix]))

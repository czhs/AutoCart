"""fil_standin: a stand-in for the firmware's native build on the sim HAL link (sim_hal.py docstring).

It runs the ESP32 emulator logic, but against HAL pins instead of joint targets: wheel PI -> PWM duty, step counters
-> STEP pulses, servo angles -> pulse widths, feedback mV -> gripper gap, raw switch bits, the cliff/ToF/thermal
frames. It exercises the whole FIL path (process spawn, stdin/stdout demux, step deltas, DC motor model, REBOOT
with the lift RTC file) until `pio run -e native` produces the real thing; the sim then only changes
`firmware_cmd`.
"""
import argparse
import json
import math
import os
import struct
import sys

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import Esp32Emulator, Hardware, Sensors

from .sim_hal import FMT, HAL_ACT, HAL_SENSORS, HAL_THERMAL, HAL_TOF, SIZE, is_hal

ELBOW_US0, ELBOW_US180 = 833.0, 2167.0   # = CONFIG 24/25 defaults (sw/constants.yaml)
ARM_STEPS_PER_M = 40000.0
PAN_STEPS_PER_RAD = 1273.24


class HalHardware(Hardware):
    def __init__(self, out, gap_max=0.074, pan_servo=False):
        self.out = out
        self.gap_max, self.pan_servo = gap_max, pan_servo
        self.s = None             # last HAL_SENSORS tuple
        self.t_us = 1
        self.tof_frame = None
        self.tof_t = None
        self.thermal_frame = None
        self.cfg = {k: v[1] for k, v in P.CONFIG_KEYS.items()}
        self.prev_enc = None
        self.w_meas = [0.0, 0.0]
        self.integ = [0.0, 0.0]
        self.grip_cmd = None
        self.grip_mismatch_us = 0
        self.seq = 0

    def now_us(self):
        return self.t_us

    def on_sensors(self, s):
        t_prev = self.t_us
        self.s = s
        self.t_us = s[0]
        enc = (s[1], s[2])
        if self.prev_enc is not None and self.t_us > t_prev:
            dt = (self.t_us - t_prev) * 1e-6
            k = 2 * math.pi / 8384.0
            for i in range(2):
                w = (enc[i] - self.prev_enc[i]) * k / dt
                self.w_meas[i] += 0.2 * (w - self.w_meas[i])      # ~5 ms low-pass at 1 kHz
        self.prev_enc = enc

    def read(self):
        s = self.s
        if s is None:
            return Sensors()
        (t_us, el, er, vsw, ladder, bits, grip_fb, pan_fb, yaw, pitch, roll, imu_valid, cliff) = s
        cfg = self.cfg
        gap = P.mv_to_gap(grip_fb, self.gap_max, cfg[17], cfg[18])
        contact = self.grip_mismatch_us > 200000
        pan = (pan_fb - 1650.0) / (3300.0 / (1.5 * math.pi))
        return Sensors(el, er, vsw, (bool(bits & 1), bool(bits & 2), bool(bits & 4)),
                       (yaw / 100.0, pitch / 100.0, roll / 100.0) if imu_valid else None,
                       None if cliff == 0xFFFF else cliff, gap, contact, pan)

    def apply(self, powered, wheel_l, wheel_r, raw, servo):
        cfg = self.cfg
        duty = [0.0, 0.0]
        vsw = max(1.0, (self.s[3] if self.s else 12600) / 1000.0)
        for i, wt in enumerate((wheel_l, wheel_r)):
            if powered:
                err = wt - self.w_meas[i]
                self.integ[i] = max(-0.5, min(0.5, self.integ[i] + cfg[2] * err * 1e-3))
                duty[i] = max(-1.0, min(1.0, wt / 8.7 * (12.0 / vsw) + cfg[1] * err + self.integ[i]))
            else:
                self.integ[i] = 0.0
        steps = [int(round(raw.get(P.AX_LIFT, 0.0) * cfg[19])), int(round(raw.get(P.AX_ARM, 0.0) * ARM_STEPS_PER_M)),
                 int(round(raw.get(P.AX_PAN, 0.0) * PAN_STEPS_PER_RAD))]
        tilt_us = grip_us = pan_us = 0
        if powered:
            if P.AX_ELBOW in servo:      # PROTO 1.2: the 1.1 tilt_us slot carries the elbow pulse
                tilt_us = int(round(ELBOW_US0 + servo[P.AX_ELBOW] / math.pi * (ELBOW_US180 - ELBOW_US0)))
            if P.AX_GRIP in servo:
                g = servo[P.AX_GRIP]
                grip_us = int(round(cfg[16] + (cfg[15] - cfg[16]) * g / self.gap_max))
                meas = self.read().grip_gap
                self.grip_mismatch_us = (self.grip_mismatch_us + 1000) if g < meas - 0.004 else 0
            if P.AX_PAN in servo:
                pan_us = int(round(1500 + servo[P.AX_PAN] * 1000.0 / (0.75 * math.pi)))
        en = 7 if powered else 2          # steppers stay enabled (holding) while DISARMED
        payload = struct.pack(FMT[HAL_ACT], duty[0], duty[1], steps[0], steps[1], steps[2], tilt_us, grip_us, pan_us,
                              en)
        self.out(P.encode_frame(HAL_ACT, self.seq, payload))
        self.seq = (self.seq + 1) & 0xFF

    def tof(self):
        if self.tof_frame is None or self.t_us - self.tof_t > 500000:
            return None
        return self.tof_frame

    def thermal(self):
        if self.thermal_frame is None:
            return None
        th, pix = self.thermal_frame
        return th * 0.0625, [p * 0.25 for p in pix]


class StandinEmulator(Esp32Emulator):
    def __init__(self, *a, rtc_file=None, **kw):
        self.rtc_file = rtc_file
        super().__init__(*a, **kw)

    def reboot(self, reset_reason):
        # persist the lift counter like RTC_NOINIT memory, then "reset" = exit; the sim respawns us
        if abs(self.vel[P.AX_LIFT]) < 1e-9 and self.homed[P.AX_LIFT] and self.rtc_file:
            with open(self.rtc_file, 'w') as f:
                json.dump({'raw': self.raw[P.AX_LIFT], 'zero': self.zero[P.AX_LIFT]}, f)
        sys.stdout.flush()
        os._exit(3)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--reset-reason', type=int, default=P.RESET_POWERON)
    ap.add_argument('--rtc-file', default='')
    ap.add_argument('--arm-max', type=float, default=0.330)
    ap.add_argument('--no-tilt', action='store_true')   # ignored (PROTO 1.2: axis 3 is the elbow, always fitted)
    ap.add_argument('--pan-servo', action='store_true')
    ap.add_argument('--thermal', action='store_true')
    args, _ = ap.parse_known_args(argv)

    out_fd = sys.stdout.fileno()

    def out(b):
        while b:
            try:
                n = os.write(out_fd, b)
            except BlockingIOError:
                continue
            b = b[n:]

    hw = HalHardware(out, pan_servo=args.pan_servo)
    emu = StandinEmulator(hw, out, rtc_file=args.rtc_file, arm_max=args.arm_max, elbow_fitted=True,
                          pan_servo=args.pan_servo, thermal_fitted=args.thermal,
                          pan_limit=2.0420 if args.pan_servo else 2.967,
                          log=lambda s: sys.stderr.write('[fil_standin] %s\n' % s))
    hw.cfg = emu.cfg
    # boot with the reset reason the sim gave us; restore the lift from the RTC file if the rule allows
    if args.rtc_file and os.path.exists(args.rtc_file):
        try:
            with open(args.rtc_file) as f:
                r = json.load(f)
            emu.rtc_lift = (float(r['raw']), float(r['zero']))
        except (OSError, ValueError, KeyError):
            emu.rtc_lift = None
    booted = False
    buf = b''
    while True:
        try:
            data = os.read(0, 65536)
        except OSError:
            break
        if not data:
            break
        frames, buf = P.split_frames(buf + data)
        uart = []
        for fr in frames:
            t = P.frame_type(fr)
            if t is None or not is_hal(t):
                uart.append(fr)
                continue
            try:
                tt, _, payload = P.parse_raw(P.cobs_decode(fr[:-1]))
            except ValueError:
                continue
            if tt == HAL_SENSORS and len(payload) == SIZE[HAL_SENSORS]:
                hw.on_sensors(struct.unpack(FMT[HAL_SENSORS], payload))
                if not booted:
                    booted = True
                    emu.power_on(args.reset_reason)    # now that the clock is known
                if uart:
                    emu.feed(b''.join(uart))
                    uart = []
                emu.tick()
            elif tt == HAL_TOF and len(payload) == SIZE[HAL_TOF]:
                v = struct.unpack(FMT[HAL_TOF], payload)
                hw.tof_frame, hw.tof_t = list(v[1:]), v[0]
            elif tt == HAL_THERMAL and len(payload) == SIZE[HAL_THERMAL]:
                v = struct.unpack(FMT[HAL_THERMAL], payload)
                hw.thermal_frame = (v[1], list(v[2:]))
        if uart and booted:
            emu.feed(b''.join(uart))
    return 0


if __name__ == '__main__':
    sys.exit(main())

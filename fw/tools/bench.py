#!/usr/bin/env python3
"""Bench bring-up REPL for the AutoCart ESP32 (PROTO 1.3). Talks to the real board or the SIL pty.

  python3 tools/bench.py --port /dev/ttyUSB0            (pyserial; DTR/RTS deasserted, so opening must not reset)
  python3 tools/bench.py --port /tmp/autocart_esp32_fw_sil

A 50 Hz CMD stream (the heartbeat) runs whenever `hb on` (default). The current CMD is what `jog`/`pan`/`grip`/
`drive` set; `stop` clears the masks and DRIVE_ENABLE (also opens the firmware's ARM gate). STATE is printed at 5 Hz
while `watch on`. Commands (type `help`):
  config [file.yaml]   send CONFIG 1-26 (defaults, overridden by `name: value` lines; `end_effector: 1` = elbow module)
  set <key|name> <value>           one CONFIG key, e.g. `set elbow_us_180 2140` (elbow feeler calibration, R-E3)
  arm | disarm | clear | hello | reboot
  arm base                         BENCH ONLY: ARM the wheels alone (build guide step 6, before the mast / SO-100 / a
                                   working stepper UART). Steppers and servos are never commanded, HOME is refused,
                                   driver errors only log. The ROS bridge never sends this (it always ARMs with arg 0).
  hang                             BENCH ONLY (esp32_hangtest build): hang the control task (bring-up B11)
  home [lift|arm|all]
  jog lift|arm <pos_m> [vmax]      track a joint target (needs homed)
  pan <rad> | grip <gap_m> | elbow <rad>   (pan: ignored since elec rev C10, the head servo is on the laptop; elbow: 0 = out along the reach, 3.1416 = stowed; needs lift >= 0.45)
  drive <wl> <wr> [override]       rad/s; `drive 0 0` keeps DRIVE_ENABLE set with zero speed
  stop                             joint_mask 0, DRIVE_ENABLE clear
  hb on|off | watch on|off | logs [n] | faults | quit
Order of bring-up (README): bare board -> perfboard passives (ladder 4 states) -> one axis at a time.
"""
import argparse
import os
import re
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_vectors import FORMATS, decode_frame, encode_frame  # noqa: E402
from sil_smoke import STATE_FIELDS  # noqa: E402

CFG_NAMES = ["", "wheel_kp", "wheel_ki", "wheel_accel", "lift_accel", "arm_accel", "pan_accel",
             "heartbeat_timeout_ms", "grip_hold_squeeze", "cliff_drop_mm", "cliff_floor_mm", "tilt_rate",
             "lift_home_pos", "arm_home_pos", "pan_home_pos", "grip_us_open", "grip_us_closed", "grip_fb_open_mV",
             "grip_fb_closed_mV", "lift_steps_per_m", "pan_us_neg90", "pan_us_pos90", "pan_fb_neg90_mV",
             "pan_fb_pos90_mV", "elbow_us_0", "elbow_us_180", "end_effector"]


def _gen(name, default):
    """Generated constants (sw/constants.yaml -> params_gen.h), so the bench never drifts from the firmware."""
    try:
        txt = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "lib", "core", "src", "params_gen.h")).read()
        m = re.search(r"%s = ([-0-9.e]+)f?;" % name, txt)
        return float(m.group(1)) if m else default
    except OSError:
        return default


CFG_DEFAULTS = [0, 0.08, 0.8, 12.0, 0.05, 0.20, 3.0, 250, 0.003, 80, 30, _gen("ELBOW_VMAX", 2.618), 0.297, -0.003, 3.02,
                2200, 900, 1300, 500, 800000, 833, 2167, 275, 1375, _gen("ELBOW_US_AT_MIN", 855.0),
                _gen("ELBOW_US_AT_MAX", 2145.0), 0]  # 26 end_effector: 0 = SO-100 (default), 1 = elbow module
FAULTS = ["HEARTBEAT", "ESTOP", "DRIVE_STALL", "DRIVE_OVERLOAD", "HOMING_TIMEOUT", "LADDER_FAULT", "BATTERY_WARN",
          "BATTERY_LOW", "CLIFF", "CLIFF_STALE", "IMU_STALE", "NUT_SEPARATED", "ELBOW", "SOFT_LIMIT",
          "UNEXPECTED_SWITCH", "15"]
MODES = ["BOOT", "DISARMED", "HOMING", "ARMED", "ESTOP", "FAULT"]
J_LIFT, J_ARM, J_PAN, J_ELBOW, J_GRIP = 0x01, 0x02, 0x04, 0x08, 0x10
ARM_BASE_BENCH = 0xB5  # ACTION ARM arg: bench-only base ARM (autocart_protocol.h)


class Board:
    def __init__(self, port, baud):
        self.ser = None
        if port.startswith("/dev/"):
            import serial  # pip install pyserial
            self.ser = serial.Serial()
            self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0.02
            self.ser.dtr = False
            self.ser.rts = False
            self.ser.open()
        else:
            import tty
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
            tty.setraw(self.fd)
        self.lock = threading.Lock()
        self.seq = 0
        self.state, self.hello = None, None
        self.logs, self.acks, self.fault_events = [], [], []
        self.cmd = dict(wl=0.0, wr=0.0, lift=0.0, arm=0.0, pan=0.0, elbow=3.14159, grip=0.0, lv=0.0, av=0.0, mask=0, flags=0)
        self.hb = True
        self.watch = True
        self.alive = True

    def write(self, b):
        if self.ser:
            self.ser.write(b)
        else:
            os.write(self.fd, b)

    def read(self):
        if self.ser:
            return self.ser.read(4096)
        import select
        r, _, _ = select.select([self.fd], [], [], 0.02)
        return os.read(self.fd, 4096) if r else b""

    def send(self, t, payload):
        with self.lock:
            self.write(encode_frame(t, self.seq & 0xFF, payload))
            self.seq += 1

    def action(self, op, arg=0):
        self.send(0x11, bytes([op, arg]))

    def config(self, key, value):
        self.send(0x12, struct.pack("<Hf", key, float(value)))

    def rx_loop(self):
        buf = b""
        while self.alive:
            buf += self.read()
            while b"\x00" in buf:
                blk, buf = buf.split(b"\x00", 1)
                f = decode_frame(blk) if blk else None
                if not f:
                    continue
                t, _, p = f
                if t == 0x01:
                    self.state = dict(zip(STATE_FIELDS, struct.unpack(FORMATS[1][1], p)))
                elif t == 0x05:
                    self.acks.append(struct.unpack("<BBBB", p))
                    print(f"  ACK seq={p[0]} type={p[1]:#x} result={p[2]} detail={p[3]}")
                elif t == 0x06:
                    self.hello = struct.unpack("<BBIBB3f", p)
                    print(f"  HELLO proto {self.hello[0]}.{self.hello[1]} git {self.hello[2]:08x} "
                          f"reset_reason {self.hello[3]} features {self.hello[4]:#x}")
                elif t == 0x7E:
                    line = f"[L{p[0]}] " + p[1:].decode(errors="replace")
                    self.logs.append(line)
                    print("  " + line)
                elif t == 0x7F:
                    code, axis, active, data = struct.unpack("<HBBi", p)
                    name = FAULTS[code] if code < 16 else str(code)
                    self.fault_events.append((time.time(), name, active, axis, data))
                    if code != 0:  # HEARTBEAT edges are noisy while idle
                        print(f"  FAULT {name} {'SET' if active else 'clear'} axis={axis} data={data}")

    def tx_loop(self):
        nxt = time.monotonic()
        last_print = 0.0
        while self.alive:
            if self.hb:
                c = self.cmd
                self.send(0x10, struct.pack("<10fBB", c["wl"], c["wr"], c["lift"], c["arm"], c["pan"], c["elbow"], c["grip"],
                                            c["lv"], c["av"], 0.0, c["mask"], c["flags"]))
            now = time.monotonic()
            if self.watch and self.state and now - last_print >= 0.2:
                last_print = now
                print(self.status_line())
            nxt += 0.02
            time.sleep(max(0.0, nxt - time.monotonic()))

    def status_line(self):
        s = self.state
        faults = ",".join(FAULTS[b] for b in range(16) if s["fault_bits"] >> b & 1 and b != 0) or "-"
        mode = MODES[s["mode"]] if s["mode"] < 6 else s["mode"]
        return (f"{mode:8s} hb={s['health'] & 1} homed={s['homed_mask']:#04x} sw={s['switch_bits']:#04x} "
                f"lad={s['ladder_mV']}mV bat={s['vsw_mV']}mV lift={s['lift_pos']:.4f} arm={s['arm_pos']:.4f} "
                f"pan={s['pan_pos']:+.3f} elbow={s['elbow_pos']:.3f} grip={s['grip_gap'] * 1000:.1f}mm({s['grip_fb_mV']}mV,"
                f"f{s['grip_flags']}) ladB={s['ladder_b_mV']}mV enc={s['enc_l']}/{s['enc_r']} ovr={s['overruns']} "
                f"crc={s['rx_crc_err']} "
                f"F[{faults}]")


def load_config(path):
    vals = list(CFG_DEFAULTS)
    if path:
        for line in open(path):
            line = line.split("#", 1)[0].strip()
            if ":" not in line:
                continue
            k, v = (x.strip() for x in line.split(":", 1))
            key = int(k) if k.isdigit() else (CFG_NAMES.index(k) if k in CFG_NAMES else None)
            if key is None or not v:
                continue  # unknown names (bridge.yaml has other sections) are skipped
            vals[key] = float(v)
    return vals


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    a = ap.parse_args()
    b = Board(a.port, a.baud)
    threading.Thread(target=b.rx_loop, daemon=True).start()
    threading.Thread(target=b.tx_loop, daemon=True).start()
    b.action(2)  # DISARM, as the bridge does
    b.action(7)  # HELLO_REQ
    c = b.cmd
    while True:
        try:
            words = input("bench> ").split()
        except (EOFError, KeyboardInterrupt):
            words = ["quit"]
        if not words:
            continue
        w, args = words[0], words[1:]
        try:
            if w == "quit":
                b.action(2)
                time.sleep(0.1)
                b.alive = False
                return
            elif w == "help":
                print(__doc__)
            elif w == "config":
                vals = load_config(args[0] if args else None)
                for k in range(1, len(CFG_DEFAULTS)):
                    b.config(k, vals[k])
                    time.sleep(0.005)
            elif w == "arm":
                b.action(1, ARM_BASE_BENCH if args and args[0] == "base" else 0)
            elif w == "disarm":
                b.action(2)
            elif w == "clear":
                b.action(4)
            elif w == "hello":
                b.action(7)
            elif w == "hang":
                b.action(0xF0, 0x5A)
            elif w == "reboot":
                b.action(6, 0xA5)
            elif w == "home":
                b.action(3, {"lift": J_LIFT, "arm": J_ARM}.get(args[0] if args else "all", 0))
            elif w == "jog":
                pos, v = float(args[1]), float(args[2]) if len(args) > 2 else 0.0
                if args[0] == "lift":
                    c.update(lift=pos, lv=v)
                    c["mask"] |= J_LIFT
                else:
                    c.update(arm=pos, av=v)
                    c["mask"] |= J_ARM
            elif w == "pan":
                c["pan"] = float(args[0])
                c["mask"] |= J_PAN
            elif w == "elbow":
                c["elbow"] = float(args[0])
                c["mask"] |= J_ELBOW
            elif w == "set":
                key = int(args[0]) if args[0].isdigit() else CFG_NAMES.index(args[0])
                b.config(key, float(args[1]))
            elif w == "grip":
                c["grip"] = float(args[0])
                c["mask"] |= J_GRIP
            elif w == "drive":
                c.update(wl=float(args[0]), wr=float(args[1]))
                c["flags"] = 0x01 | (0x02 if len(args) > 2 and args[2] == "override" else 0)
            elif w == "stop":
                c.update(mask=0, flags=0, wl=0.0, wr=0.0)
            elif w == "hb":
                b.hb = args[0] == "on"
            elif w == "watch":
                b.watch = args[0] == "on"
            elif w == "logs":
                for line in b.logs[-int(args[0] if args else 20):]:
                    print(line)
            elif w == "faults":
                if b.state:
                    print(b.status_line())
                for ev in b.fault_events[-20:]:
                    print(ev)
            else:
                print("unknown command; `help`")
        except (IndexError, ValueError) as e:
            print("bad arguments:", e)


if __name__ == "__main__":
    main()

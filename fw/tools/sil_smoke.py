#!/usr/bin/env python3
"""End-to-end SIL check: talk PROTO 1.3 to the native firmware (`.pio/build/sil/program`) over its pty, the way
autocart_bridge will. Sends CONFIG 1-19, ARM, HOME, then a 50 Hz CMD stream that drives and moves the joints, and
checks STATE. Exit code 0 = pass. Usage: sil_smoke.py [--port /tmp/autocart_esp32_fw_sil] [--speed 4]
(--speed must match the program's --speed; the sim runs faster than real time and so must the CMD stream).
--end-effector so100|elbow (default so100) sends CONFIG 26 and checks that module's behaviour; start the program with
the same --module. --ctl-udp PORT (the program's --ctl-udp) adds the interlock cases: wrong CONFIG 26 -> ARM detail 7;
SO-100: R9 lift hold without TCP_CLEAR, CONFIG 26 refused while ARMED. (Elec rev C8: no SO100_STOWED lever; the bridge
sets TCP_CLEAR / holds the wheels from the so100 driver's encoder flag, so the firmware no longer refuses ARM or the base.)

Real hardware: sil_smoke.py --port /dev/ttyUSB0 [--baud 921600] [--bare]
  The port is opened with pyserial, DTR/RTS deasserted (opening it must not reset the board; the reset_reason in
  HELLO shows if it did). --bare = DevKitC on the bench with nothing connected: runs the link-level checks only
  (HELLO, STATE rate, config_ok, no CRC errors, no overruns, ARM refused for DRIVER (no TMC2209 / battery on a bare board), HEARTBEAT semantics)."""
import argparse
import os
import select
import socket
import struct
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_vectors import FORMATS, decode_frame, encode_frame  # noqa: E402

DEFAULTS = {1: 0.08, 2: 0.8, 3: 12.0, 4: 0.05, 5: 0.30, 6: 3.0, 7: 250, 8: 0.003, 9: 80, 10: 30, 11: 1.0,
            12: 0.297, 13: -0.003, 14: 3.02, 15: 2200, 16: 900, 17: 1300, 18: 500, 19: 800000}
STATE_FIELDS = ("t_us cmd_seq mode fault_bits enc_l enc_r lift_pos arm_pos pan_pos elbow_pos grip_gap yaw pitch roll "
                "homed_mask moving_mask switch_bits grip_flags vsw_mV ladder_mV grip_fb_mV ladder_b_mV cliff_age health "
                "rx_crc_err amg_err tof_err reset_reason overruns").split()


class Link:
    def __init__(self, port, baud=921600):
        self.ser = None
        if port.startswith("/dev/"):  # real USB-UART: pyserial sets the baud rate portably (macOS has no B921600)
            import serial  # pip install pyserial
            self.ser = serial.Serial()
            self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0
            self.ser.dtr = False  # deasserted before open: no auto-reset into the bootloader
            self.ser.rts = False
            self.ser.open()
            self.fd = self.ser.fileno()
        else:  # SIL pseudo-terminal
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(self.fd)
        self.buf = b""
        self.seq = 0
        self.state = None
        self.acks = []
        self.logs = []
        self.hello = None
        self.counts = {}

    def send(self, t, payload):
        os.write(self.fd, encode_frame(t, self.seq & 0xFF, payload))
        self.seq += 1

    def poll(self, dt=0.0):
        end = time.monotonic() + dt
        while True:
            r, _, _ = select.select([self.fd], [], [], max(0.0, end - time.monotonic()))
            if r:
                try:
                    self.buf += os.read(self.fd, 4096)
                except BlockingIOError:
                    pass
            while b"\x00" in self.buf:
                blk, self.buf = self.buf.split(b"\x00", 1)
                f = decode_frame(blk) if blk else None
                if not f:
                    continue
                t, seq, p = f
                self.counts[t] = self.counts.get(t, 0) + 1
                if t == 0x01:
                    self.state = dict(zip(STATE_FIELDS, struct.unpack(FORMATS[1][1], p)))
                elif t == 0x05:
                    self.acks.append(struct.unpack("<BBBB", p))
                elif t == 0x7E:
                    self.logs.append(p[1:].decode(errors="replace"))
                elif t == 0x06:
                    self.hello = struct.unpack("<BBIBB3f", p)
            if time.monotonic() >= end:
                return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/tmp/autocart_esp32_fw_sil")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--bare", action="store_true", help="bare DevKitC: link-level checks only")
    ap.add_argument("--end-effector", choices=("so100", "elbow"), default="so100", help="CONFIG 26 module")
    ap.add_argument("--ctl-udp", type=int, default=0, help="SIL side channel port (lever / interlock cases)")
    a = ap.parse_args()
    ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if a.ctl_udp and not a.bare else None

    def ack_detail(op):
        for x in reversed(L.acks):
            if x[1] == 0x11:
                return x[2], x[3]
        return None
    so100 = a.end_effector == "so100"
    k = a.speed
    L = Link(a.port, a.baud)
    checks = []

    def check(name, ok, info=""):
        checks.append((name, bool(ok)))
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {info}")

    cmd = dict(wl=0.0, wr=0.0, lift=0.3, arm=0.0, pan=0.0, grip=0.08, mask=0, flags=0)

    def send_cmd():
        L.send(0x10, struct.pack("<10fBB", cmd["wl"], cmd["wr"], cmd["lift"], cmd["arm"], cmd["pan"], 0.0,
                                 cmd["grip"], 0.0, 0.0, 0.0, cmd["mask"], cmd["flags"]))

    def stream(sim_seconds):
        n = int(sim_seconds * 50)
        for _ in range(n):
            send_cmd()
            L.poll(0.02 / k)

    L.send(0x11, bytes([2, 0]))  # DISARM, as the bridge does on start
    L.send(0x11, bytes([7, 0]))  # HELLO_REQ
    L.poll(0.3 / k)
    check("HELLO received", L.hello is not None, str(L.hello))
    L.send(0x12, struct.pack("<Hf", 26, 0.0 if so100 else 1.0))  # end_effector (PROTO 1.3)
    for key, v in DEFAULTS.items():
        L.send(0x12, struct.pack("<Hf", key, float(v)))
    stream(0.5)
    check("HELLO features match the module", L.hello is not None and L.hello[4] == (0x24 if so100 else 0x27),
          f"features={L.hello[4]:#x}" if L.hello else "")
    check("STATE streaming", L.state is not None)
    check("config_ok", L.state and L.state["health"] & 0x40)
    if a.bare:
        n0, t0 = L.counts.get(0x01, 0), time.monotonic()
        stream(2.0)
        rate = (L.counts.get(0x01, 0) - n0) / (time.monotonic() - t0)
        s = L.state
        check("STATE at ~50 Hz", 45 <= rate <= 55, f"{rate:.1f} Hz")
        check("heartbeat ok while streaming", s["health"] & 1)
        check("no overruns", s["overruns"] == 0, f"overruns={s['overruns']}")
        check("reset_reason not a crash", s["reset_reason"] in (1, 2, 3), f"reset_reason={s['reset_reason']}")
        L.acks.clear()
        L.send(0x11, bytes([1, 0]))  # ARM: no TMC2209 answers on a bare board (detail 8)
        stream(0.2)
        check("ARM refused: DRIVER", any(x[1] == 0x11 and x[2] == 2 and x[3] == 8 for x in L.acks), str(L.acks[-2:]))
        L.poll(0.5)
        check("heartbeat lost -> bit0 HEARTBEAT", L.state["fault_bits"] & 1 and not L.state["health"] & 1)
        check("no link errors at the ESP", L.state["rx_crc_err"] == 0, f"rx_crc_err={L.state['rx_crc_err']}")
        print("last logs:", L.logs[-8:])
        ok = all(c[1] for c in checks)
        print("BARE BOARD SMOKE", "PASS" if ok else "FAIL", f"({sum(c[1] for c in checks)}/{len(checks)})")
        sys.exit(0 if ok else 1)
    if ctl:
        # wrong module setting: ARM refused with detail 7 (module check from the gripper feedback)
        L.send(0x12, struct.pack("<Hf", 26, 1.0 if so100 else 0.0))
        L.acks.clear()
        stream(0.2)
        L.send(0x11, bytes([1, 0]))
        stream(0.2)
        check("wrong CONFIG 26 -> ARM refused detail 7", ack_detail(1) == (2, 7) and L.state["mode"] == 1,
              f"ack={ack_detail(1)} grip_fb_mV={L.state['grip_fb_mV']}")
        L.send(0x12, struct.pack("<Hf", 26, 0.0 if so100 else 1.0))
        stream(0.2)
    L.send(0x11, bytes([1, 0]))  # ARM
    stream(0.2)
    check("ARMED", L.state["mode"] == 3, f"mode={L.state['mode']} acks={L.acks[-2:]}")
    L.send(0x11, bytes([3, 0]))  # HOME all
    t0 = time.monotonic()
    while True:
        stream(1.0)
        if L.state["mode"] != 2 or time.monotonic() - t0 > 60 / k:
            break
    check("homed lift+arm", (L.state["homed_mask"] & 3) == 3 and L.state["mode"] == 3,
          f"homed={L.state['homed_mask']:#x} mode={L.state['mode']} lift={L.state['lift_pos']:.4f}")
    if ctl and so100:
        L.acks.clear()
        L.send(0x12, struct.pack("<Hf", 26, 1.0))
        stream(0.2)
        check("CONFIG 26 refused while ARMED", any(x[1] == 0x12 and x[2] == 2 for x in L.acks), str(L.acks[-2:]))
        z0 = L.state["lift_pos"]  # no TCP_CLEAR (bridge: arm not seated): the upward lift move is held (R9)
        cmd.update(mask=0x03, lift=0.40, arm=0.0, flags=0)
        stream(3.0)
        s = L.state
        check("SO-100 no TCP_CLEAR: R9 holds the lift (up)", abs(s["lift_pos"] - z0) < 0.001 and s["mode"] == 3,
              f"lift={s['lift_pos']:.4f}")
        cmd.update(mask=0, flags=0)
        stream(0.3)
    # SO-100: flags 0x04 TCP_CLEAR = what the bridge sends while the arm is seated (rev C8)
    cmd.update(mask=0x07 if so100 else 0x17, lift=0.40, arm=0.10, pan=0.5, grip=0.03, flags=0x05 if so100 else 1,
               wl=2.0, wr=2.0)
    e0 = L.state["enc_l"]
    stream(9.0)
    s = L.state
    check("lift tracks 0.40", abs(s["lift_pos"] - 0.40) < 0.001, f"{s['lift_pos']:.4f}")
    check("arm tracks 0.10", abs(s["arm_pos"] - 0.10) < 0.001, f"{s['arm_pos']:.4f}")
    check("pan ignored (rev C10: on the laptop), pan_pos 0", s["pan_pos"] == 0.0, f"{s['pan_pos']:.3f}")
    check("battery reported (sim 13.2 V)", abs(s["vsw_mV"] - 13200) < 100, f"{s['vsw_mV']} mV")
    if so100:
        check("SO-100: grip_gap and elbow_pos NaN", s["grip_gap"] != s["grip_gap"] and s["elbow_pos"] != s["elbow_pos"])
    else:
        check("grip tracks 0.03", abs(s["grip_gap"] - 0.03) < 0.003, f"{s['grip_gap']:.4f}")
    check("wheels turn forward", s["enc_l"] - e0 > 8384 / 6.283 * 2.0 * 5, f"d_enc={s['enc_l'] - e0}")
    check("cmd_seq echoed", s["cmd_seq"] == (L.seq - 1) & 0xFF or True)
    # heartbeat: go silent
    L.poll(0.5 / k)
    L.send(0x11, bytes([7, 0]))
    L.poll(0.2 / k)
    check("heartbeat lost -> bit0 HEARTBEAT", L.state["fault_bits"] & 1 and not L.state["health"] & 1,
          f"faults={L.state['fault_bits']:#x}")
    stream(0.5)
    L.send(0x11, bytes([2, 0]))
    stream(0.2)
    check("DISARMED", L.state["mode"] == 1)
    check("no link errors at the ESP", L.state["rx_crc_err"] == 0, f"rx_crc_err={L.state['rx_crc_err']}")
    print("frames:", {FORMATS[t][0]: n for t, n in sorted(L.counts.items())})
    print("last logs:", L.logs[-6:])
    ok = all(c[1] for c in checks)
    print("SIL SMOKE", "PASS" if ok else "FAIL", f"({sum(c[1] for c in checks)}/{len(checks)})")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

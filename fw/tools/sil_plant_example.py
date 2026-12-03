#!/usr/bin/env python3
"""Minimal external plant for the SIL firmware (`program --plant-udp 47000`): the template for the MuJoCo twin hook.

Receives ActPkt (wheel duty, physical joint/servo positions) and answers SensPkt (wheel angles, attitude, cliff, ToF).
Here the wheels are a first-order motor model; in autocart_sim, replace `step()` with: apply duty -> MuJoCo actuator,
mj_step, read wheel joint angles, base yaw/pitch/roll, a downward ray for the cliff range and 64 rays for the ToF;
set lift/arm/pan/gripper joints kinematically from the ActPkt positions.
Usage: sil_plant_example.py [--port 47000] [--seconds 10]
"""
import argparse
import math
import socket
import struct
import time

ACT = struct.Struct("<IIBBBBffffff")       # magic, t_us, mode, en_l, en_r, pad, duty_l, duty_r, lift, arm, grip, pan
SENS = struct.Struct("<I5fHBB64H")          # magic, ang_l, ang_r, yaw, pitch, roll, cliff_mm, cliff_valid, has_tof, tof
NOLOAD = 8.69 * 13.2 / 12.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=47000)
    ap.add_argument("--seconds", type=float, default=10.0)
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setblocking(False)
    fw = ("127.0.0.1", a.port)
    ang = [0.0, 0.0]
    w = [0.0, 0.0]
    duty, en = [0.0, 0.0], [0, 0]
    yaw = 0.0
    last = time.monotonic()
    end = last + a.seconds
    n_act = 0
    act = None
    while time.monotonic() < end:
        try:
            while True:
                d, _ = s.recvfrom(256)
                if len(d) == ACT.size:
                    act = ACT.unpack(d)
                    if act[0] == 0x31414341:
                        en = [act[3], act[4]]
                        duty = [act[6], act[7]]
                        n_act += 1
        except BlockingIOError:
            pass
        now = time.monotonic()
        dt, last = now - last, now
        for i in range(2):
            target = duty[i] * NOLOAD if en[i] else 0.0
            w[i] += (target - w[i]) * min(1.0, dt / (0.08 if en[i] else 0.4))
            ang[i] += w[i] * dt
        yaw += math.degrees(0.045 * (w[1] - w[0]) / 0.38 * dt)
        s.sendto(SENS.pack(0x31534341, ang[0], ang[1], yaw, 0.0, 0.0, 30, 1, 1, *([400] * 64)), fw)
        time.sleep(0.005)
    print(f"plant: {n_act} ActPkt received; last {act}; wheel angles {ang[0]:.2f} {ang[1]:.2f} rad")


if __name__ == "__main__":
    main()

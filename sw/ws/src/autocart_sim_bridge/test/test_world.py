"""SimWorld + emulator without ROS: model compiles, lidar blocked sectors match the CAD, emulator drives physics."""
import math

import numpy as np

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import Esp32Emulator
from autocart_hw_bridge.scan_mask_node import build_mask
from autocart_sim_bridge.world import MujocoHardware, SimWorld

# cad/out/base_report.json blockers in the laser frame: mast keep-out [141.7, 162.7], basket [-174.5, -128.7].
# (The base e-stop sector [179.8, -173.8] is gone: the base e-stop was removed, spec.py 2026-11-21 late.)
SECTORS = [(141.7, 162.7), (-174.5, -128.7)]


def test_lidar_blocked_sectors_match_cad():
    w = SimWorld(world='empty')
    for _ in range(50):
        w.step()
    r = w.lidar_scan()
    ang = np.degrees(w.lidar_angle_min + np.arange(w.lidar_n) * w.lidar_inc)
    inner = build_mask(w.lidar_n, w.lidar_angle_min, w.lidar_inc, SECTORS, -2.0)   # sectors shrunk by 2 deg
    outer = build_mask(w.lidar_n, w.lidar_angle_min, w.lidar_inc, SECTORS, +2.0)
    blocked = r < 0.6
    assert blocked[inner].mean() > 0.95, ang[np.array(inner) & ~blocked]
    clear = ~np.array(outer)
    assert (~blocked[clear]).mean() > 0.99, ang[clear & blocked]
    total = blocked.sum() * 360.0 / w.lidar_n
    assert 60.0 < total < 80.0, total          # CAD: 72.6 deg blocked


def test_emulator_drives_physics():
    w = SimWorld(world='empty')        # store_mock: the arm would (correctly) hit the shelf at this height
    hw = MujocoHardware(w)
    frames = []
    dec = P.FrameDecoder()
    emu = Esp32Emulator(hw, lambda b: frames.extend(dec.feed(b)))
    seq = [0]

    def send(t, p):
        emu.feed(P.encode_frame(t, seq[0] & 0xFF, p))
        seq[0] += 1

    for k, (_, d, _, _) in P.CONFIG_KEYS.items():
        send(P.CONFIG, P.pack_payload(P.CONFIG, k, d))
    cmd = dict(wheel_l=0.0, wheel_r=0.0, lift_pos=0.3, arm_pos=0.0, pan_pos=0.0, elbow_pos=3.14159, grip_gap=0.04,
               lift_vmax=0.0, arm_vmax=0.0, pan_vmax=0.0, joint_mask=0, flags=0)

    def run(sec):
        for i in range(int(sec / w.m.opt.timestep)):
            if i % 10 == 0:
                send(P.CMD, P.pack_payload(P.CMD, **cmd))
            if i % 5 == 0:
                w.update_cliff()
            emu.tick()
            w.step()

    run(0.1)
    send(P.ACTION, P.pack_payload(P.ACTION, P.OP_ARM, 0))
    send(P.ACTION, P.pack_payload(P.ACTION, P.OP_HOME, 0))
    run(8.0)
    st = [m for t, _, m in frames if t == P.STATE][-1]
    assert st.mode == P.MODE_ARMED and st.homed_mask & 7 == 7, st
    assert abs(w.q('lift_joint') - 0.300) < 0.002 and abs(w.q('arm_joint')) < 0.002
    cmd.update(lift_pos=0.36, arm_pos=0.2, joint_mask=0x1F, grip_gap=0.06)
    run(7.0)
    assert abs(w.q('lift_joint') - 0.36) < 0.002, w.q('lift_joint')
    assert abs(w.q('arm_joint') - 0.2) < 0.002, w.q('arm_joint')
    assert abs(w.gap() - 0.06) < 0.003, w.gap()
    x0, y0, _, _ = w.base_pose()
    cmd.update(wheel_l=4.0, wheel_r=4.0, flags=P.FLAG_DRIVE_ENABLE)
    run(2.0)
    x1, y1, _, yaw = w.base_pose()
    dist = math.hypot(x1 - x0, y1 - y0)
    assert 0.25 < dist < 0.40, dist            # 4 rad/s * 0.045 = 0.18 m/s for ~2 s minus ramp
    assert abs(yaw) < 0.05

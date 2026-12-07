"""Emulator mode machine against KinematicHardware, no ROS (contract 1.4, 1.5, 1.8)."""
from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.emulator import Esp32Emulator, KinematicHardware


class Rig:
    def __init__(self, **kw):
        self.t = 0
        self.hw = KinematicHardware(lambda: self.t)
        self.rx = P.FrameDecoder()
        self.frames = []
        self.emu = Esp32Emulator(self.hw, self._w, **kw)
        self.seq = 0
        self.cmd = dict(wheel_l=0.0, wheel_r=0.0, lift_pos=0.3, arm_pos=0.0, pan_pos=0.0, elbow_pos=3.14159,
                        grip_gap=0.04, lift_vmax=0.0, arm_vmax=0.0, pan_vmax=0.0, joint_mask=0, flags=0)

    def _w(self, b):
        self.frames += self.rx.feed(b)

    def send(self, t, payload):
        self.emu.feed(P.encode_frame(t, self.seq, payload))
        self.seq = (self.seq + 1) & 0xFF
        return (self.seq - 1) & 0xFF

    def action(self, op, arg=0):
        s = self.send(P.ACTION, P.pack_payload(P.ACTION, op, arg))
        acks = [m for t, _, m in self.frames if t == P.ACK and m.acked_seq == s]
        return acks[-1]

    def run(self, seconds, cmd=True, dt_us=2000):
        n = int(seconds * 1e6 / dt_us)
        for i in range(n):
            self.t += dt_us
            if cmd and i % 10 == 0:
                self.send(P.CMD, P.pack_payload(P.CMD, **self.cmd))
            self.emu.tick()

    def state(self):
        return [m for t, _, m in self.frames if t == P.STATE][-1]

    def configure(self):
        for k, (_, d, _, _) in P.CONFIG_KEYS.items():
            self.send(P.CONFIG, P.pack_payload(P.CONFIG, k, d))


def test_hello_and_config_gate():
    r = Rig()
    r.run(0.1, cmd=False)
    assert any(t == P.HELLO for t, _, _ in r.frames)
    assert r.action(P.OP_ARM).result == P.ACK_REFUSED_STATE
    assert r.action(P.OP_ARM).detail == 2
    r.configure()
    r.run(0.05)
    assert r.state().health & P.HEALTH_CONFIG
    assert r.action(P.OP_ARM).result == P.ACK_OK
    r.run(0.05)
    assert r.state().mode == P.MODE_ARMED


def test_homing_and_move():
    r = Rig()
    r.configure()
    r.run(0.05)
    r.action(P.OP_ARM)
    r.action(P.OP_HOME)
    r.run(15.0)
    st = r.state()
    assert st.mode == P.MODE_ARMED, P.MODE_NAMES[st.mode]
    assert st.homed_mask & 0x07 == 0x07
    assert abs(st.lift_pos - 0.300) < 1e-4 and abs(st.arm_pos) < 1e-4 and abs(st.pan_pos - 2.967) < 1e-3
    assert st.switch_bits & 0x03 == 0
    assert st.switch_bits & (P.SW_NUT_SEATED | P.SW_ELBOW_STOWED) == P.SW_ELBOW_STOWED   # rev C8: no nut switch
    r.cmd.update(lift_pos=0.4, joint_mask=0x1F)
    r.run(12.0)
    st = r.state()
    assert abs(st.lift_pos - 0.4) < 1e-4
    assert abs(r.hw.phys[P.AX_LIFT] - 0.4) < 1e-4      # physical agrees with the reported joint


def test_heartbeat_and_battery_unplug_rules():
    r = Rig()
    r.configure()
    r.run(0.05)
    r.action(P.OP_ARM)
    r.action(P.OP_HOME)
    r.run(15.0)
    r.cmd.update(wheel_l=5.0, wheel_r=5.0, flags=P.FLAG_DRIVE_ENABLE, joint_mask=0)
    r.run(1.0)
    assert r.emu.wheel[0] > 4.9
    r.run(0.3 + 5.0 / 12.0 + 0.02, cmd=False)    # bridge killed: 250 ms timeout + ramp at wheel_accel
    assert r.emu.wheel == [0.0, 0.0] or max(abs(w) for w in r.emu.wheel) < 1e-6
    assert r.state().fault_bits & (1 << P.F_HEARTBEAT)
    r.run(0.1)
    assert r.state().vsw_mV == 0 and not r.state().fault_bits & (1 << P.F_ESTOP)   # elec rev C9: no VSW / e-stop
    r.hw.vsw_mV = 0                              # battery J1 unplugged: both stepper drivers silent
    r.run(0.1)
    st = r.state()
    assert st.mode == P.MODE_FAULT and st.fault_bits & (1 << P.F_DRIVER) and not st.homed_mask & 0x03
    assert r.action(P.OP_CLEAR_FAULT).result == P.ACK_REFUSED_STATE                  # still unplugged
    r.hw.vsw_mV = 12600
    r.run(0.1)
    assert r.action(P.OP_CLEAR_FAULT).result == P.ACK_OK
    r.run(0.05)
    assert r.state().mode == P.MODE_DISARMED and not r.state().fault_bits & (1 << P.F_DRIVER)
    assert r.action(P.OP_ARM).result == P.ACK_OK


def test_cliff_block_and_override():
    r = Rig(cliff_fitted=True)      # optional sensor (removed from the baseline robot)
    r.configure()
    r.run(0.05)
    r.action(P.OP_ARM)
    r.cmd.update(wheel_l=5.0, wheel_r=5.0, flags=P.FLAG_DRIVE_ENABLE)
    r.hw.cliff_mm = 67 + 120
    r.run(0.5)
    assert max(r.emu.wheel) <= 1e-6
    assert r.state().fault_bits & (1 << P.F_CLIFF)
    r.cmd.update(flags=P.FLAG_DRIVE_ENABLE | P.FLAG_CLIFF_OVERRIDE)
    r.run(1.0)
    assert abs(r.emu.wheel[0] - 3.33) < 1e-6 and r.state().health & P.HEALTH_OVERRIDE


def test_unexpected_switch_and_reboot_retention():
    r = Rig()
    r.configure()
    r.run(0.05)
    r.action(P.OP_ARM)
    r.action(P.OP_HOME)
    r.run(15.0)
    r.hw.offset[P.AX_ARM] -= 0.01                 # lost steps: physical arm now 10 mm lower than believed
    r.run(0.1)
    st = r.state()
    assert not st.homed_mask & 0x02 and st.mode == P.MODE_ARMED
    assert any(t == P.FAULT and m.code == P.F_UNEXPECTED_SWITCH and m.active for t, _, m in r.frames)
    r.action(P.OP_DISARM)
    assert r.action(P.OP_REBOOT, P.REBOOT_MAGIC).result == P.ACK_OK
    r.run(0.05)
    st = r.state()
    assert st.reset_reason == P.RESET_SW and st.homed_mask & 0x01 and not st.homed_mask & 0x06


def _homed_rig():
    r = Rig()
    r.configure()
    r.run(0.05)
    r.action(P.OP_ARM)
    r.action(P.OP_HOME)
    r.run(15.0)
    assert r.state().mode == P.MODE_ARMED
    return r


def test_elbow_flip_interlocks_and_drive_block():
    """PROTO 1.2 elbow: refused below the swing height, ramps <= 150 deg/s, blocks the base unless stowed."""
    r = _homed_rig()
    r.cmd.update(joint_mask=(1 << P.AX_ELBOW), elbow_pos=0.0)
    r.run(1.0)
    assert abs(r.state().elbow_pos - 3.14159) < 1e-3          # lift 0.30 < 0.45: refused
    r.cmd.update(joint_mask=(1 << P.AX_LIFT), lift_pos=0.50)
    r.run(19.0)
    assert abs(r.state().lift_pos - 0.50) < 1e-3
    r.cmd.update(joint_mask=(1 << P.AX_LIFT) | (1 << P.AX_ELBOW), elbow_pos=0.0)
    seen = []
    for _ in range(40):
        r.run(0.05)
        st = r.state()
        seen.append((st.t_us * 1e-6, st.elbow_pos))
    rate = max(abs(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(seen, seen[1:]) if b[0] > a[0])
    assert rate <= 2.618 * 1.02, rate
    assert abs(r.state().elbow_pos) < 1e-3
    assert not r.state().switch_bits & P.SW_ELBOW_STOWED
    r.cmd.update(wheel_l=3.0, wheel_r=3.0, flags=P.FLAG_DRIVE_ENABLE)
    r.run(0.5)
    assert max(abs(w) for w in r.emu.wheel) < 1e-6 and r.emu.drive_blocked
    r.cmd.update(wheel_l=0.0, wheel_r=0.0, flags=0, elbow_pos=3.14159)
    r.run(2.5)
    assert abs(r.state().elbow_pos - 3.14159) < 1e-3 and r.state().switch_bits & P.SW_ELBOW_STOWED
    r.cmd.update(wheel_l=3.0, wheel_r=3.0, flags=P.FLAG_DRIVE_ENABLE)
    r.run(0.5)
    assert r.emu.wheel[0] > 2.0


def test_estop_with_elbow_out_refuses_arm_until_stowed_by_hand():
    """Firmware ARMR_ELBOW (detail 6): after a power loss (rev C9: battery unplugged; was the e-stop) with the forearm out
    the elbow angle is unknown; ARM is refused
    until the operator swings the unpowered forearm to the stow (ELBOW_STOWED closes), then ARM re-stows it at pi."""
    r = _homed_rig()
    r.cmd.update(joint_mask=(1 << P.AX_LIFT), lift_pos=0.50)
    r.run(19.0)
    r.cmd.update(joint_mask=(1 << P.AX_LIFT) | (1 << P.AX_ELBOW), elbow_pos=0.0)
    r.run(2.5)
    assert abs(r.state().elbow_pos) < 1e-3
    r.hw.vsw_mV = 0                              # battery unplugged with the elbow out
    r.run(0.1)
    assert r.state().mode == P.MODE_FAULT and not r.state().homed_mask & (1 << P.AX_ELBOW)
    r.hw.vsw_mV = 12600
    r.run(0.1)
    assert r.action(P.OP_CLEAR_FAULT).result == P.ACK_OK
    assert r.state().mode in (P.MODE_FAULT, P.MODE_DISARMED)
    r.run(0.05)
    assert r.state().mode == P.MODE_DISARMED
    ack = r.action(P.OP_ARM)
    assert ack.result == P.ACK_REFUSED_STATE and ack.detail == 6
    assert 'by hand' in P.ARM_REFUSE_DETAIL[6]
    r.hw.servo[P.AX_ELBOW] = 3.14159             # operator swings the forearm to the stow by hand
    r.run(0.1)
    assert r.action(P.OP_ARM).result == P.ACK_OK
    r.run(0.1)
    st = r.state()
    assert st.mode == P.MODE_ARMED and abs(st.elbow_pos - 3.14159) < 1e-3 and st.homed_mask & (1 << P.AX_ELBOW)


def test_no_nut_switch_override_gone_and_disarm_while_lifting_keeps_home():
    """Elec rev C8: no nut switch (OVERRIDE -> BAD_ARG, lowering never refused). Elec rev C9: no hardware e-stop; a
    software DISARM while the lift steps ramps it down and it keeps its home."""
    r = _homed_rig()
    assert r.action(P.OP_OVERRIDE, P.OVERRIDE_NUT_SEATED).result == P.ACK_BAD_ARG
    r.cmd.update(joint_mask=(1 << P.AX_LIFT), lift_pos=0.40)
    r.run(10.0)
    r.cmd.update(lift_pos=0.32)
    r.run(8.0)
    st = r.state()
    assert st.lift_pos < 0.33 and not st.fault_bits & (1 << P.F_NUT_SEPARATED)
    r.cmd.update(lift_pos=0.45)
    r.run(1.0)
    r.action(P.OP_DISARM)
    r.run(0.1)
    assert r.state().mode == P.MODE_DISARMED and r.state().homed_mask & 0x03 == 0x03


def test_c10_pan_external_and_battery_sense():
    """Elec rev C10 firmware: HELLO bit5 (and bit2), CMD pan ignored (no servo output), STATE pan_pos 0, vsw_mV measured."""
    r = Rig(c10=True)
    applied = []
    real = r.hw.apply
    r.hw.apply = lambda *a: (applied.append(dict(a[4])), real(*a))
    r.configure()
    r.run(0.05)
    hello = [m for t, _, m in r.frames if t == P.HELLO][-1]
    assert hello.features & P.FEAT_PAN_EXTERNAL and hello.features & P.FEAT_PAN_SERVO
    r.action(P.OP_ARM)
    r.action(P.OP_HOME)
    r.run(15.0)
    r.cmd.update(pan_pos=1.0, joint_mask=0x1F)
    r.run(2.0)
    st = r.state()
    assert st.pan_pos == 0.0 and not st.moving_mask & (1 << P.AX_PAN)
    assert all(P.AX_PAN not in s for s in applied)
    assert st.vsw_mV == r.hw.vsw_mV > 9000
    assert Rig().emu.features & P.FEAT_PAN_EXTERNAL == 0                  # pre-C10 default unchanged

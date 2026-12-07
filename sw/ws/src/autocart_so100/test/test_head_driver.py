"""Head pan driver core (elec rev C10) on the simulated bus with a fake clock (no ROS, no hardware)."""
import math

from autocart_so100 import sts
from autocart_so100.head_calibrate import run as calibrate
from autocart_so100.head_driver import HeadConfig, HeadDriver, clamp, rad_to_ticks, ticks_to_rad


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(volt=7.0, start_q=0.0, **kw):
    clk = Clock()
    cfg = HeadConfig(**kw)
    bus = sts.FakeBus([cfg.servo_id], {cfg.servo_id: rad_to_ticks(start_q, cfg)}, clock=clk, voltage=volt)
    logs = []
    drv = HeadDriver(bus, cfg, clock=clk, log=lambda lvl, m: logs.append((lvl, m)))
    return drv, bus, clk, logs


def run(drv, clk, seconds):
    for _ in range(int(seconds * 50)):
        clk.t += 0.02
        drv.tick()


def reg(bus, name, sid=7):
    return bus.servos[sid].get(name)


def test_tick_rad_mapping_center_direction():
    c = HeadConfig()
    assert rad_to_ticks(0.0, c) == 2048 and abs(ticks_to_rad(2048, c)) < 1e-12
    assert rad_to_ticks(math.pi / 2, c) == 2048 + 1024
    for q in (-2.0, -0.3, 0.0, 0.7, 2.0):
        assert abs(ticks_to_rad(rad_to_ticks(q, c), c) - q) <= sts.RAD_PER_STEP / 2 + 1e-12
    r = HeadConfig(center_ticks=2100, direction=-1)
    assert rad_to_ticks(0.0, r) == 2100 and rad_to_ticks(math.pi / 2, r) == 2100 - 1024
    assert abs(ticks_to_rad(2100 - 1024, r) - math.pi / 2) < 1e-12


def test_limit_clamp():
    c = HeadConfig()
    assert clamp(3.0, c) == c.limit and clamp(-3.0, c) == -c.limit and clamp(0.5, c) == 0.5
    drv, bus, clk, logs = make()
    assert drv.set_target(2.5) == c.limit
    assert drv.set_target(float('nan')) == c.limit                 # ignored
    run(drv, clk, 3.0)
    assert abs(drv.q - c.limit) < 0.005
    assert reg(bus, 'Goal_Position') == rad_to_ticks(c.limit, c)   # never past the soft limit


def test_snap_free_enable_registers_and_move():
    drv, bus, clk, logs = make(start_q=0.4)
    run(drv, clk, 0.1)
    assert drv.comm and drv.enabled and drv.status()['ok']
    assert abs(drv.q - 0.4) < 0.002
    assert reg(bus, 'Goal_Position') == rad_to_ticks(0.4, drv.cfg)  # goal = present: no snap
    assert reg(bus, 'Torque_Limit') == 300 and reg(bus, 'Acceleration') == 30
    assert reg(bus, 'Goal_Speed') == round(1.57 / sts.RAD_PER_STEP)
    drv.set_target(-1.0)
    run(drv, clk, 0.3)
    assert drv.status()['moving']
    run(drv, clk, 2.0)
    st = drv.status()
    assert abs(st['q'] + 1.0) <= 0.01 and not st['moving']
    drv.relax('shutdown')
    assert reg(bus, 'Torque_Enable') == 0 and not drv.enabled


def test_voltage_window_relax_report_and_recover():
    drv, bus, clk, logs = make()
    run(drv, clk, 0.1)
    assert drv.enabled
    bus.voltage = 12.0                                              # head adapter on the 12 V rail by mistake
    run(drv, clk, 0.1)
    st = drv.status()
    assert not drv.enabled and reg(bus, 'Torque_Enable') == 0
    assert not st['ok'] and 'outside' in st['fault'] and st['overvolt'] and st['max_volt'] == 12.0
    assert any(lvl == 'error' and 'OVERVOLTAGE' in m for lvl, m in logs)
    drv.set_target(0.5)
    run(drv, clk, 0.5)
    assert abs(drv.q) < 0.002                                       # no motion while out of the window
    bus.voltage = 7.0
    run(drv, clk, 2.0)
    st = drv.status()
    assert st['ok'] and st['fault'] == '' and st['overvolt']         # overvolt stays reported (latched)
    assert abs(st['q'] - 0.5) <= 0.01
    drv2, bus2, clk2, _ = make(volt=5.5)                            # undervoltage: no torque, not overvolt
    run(drv2, clk2, 0.1)
    assert not drv2.enabled and not drv2.overvolt and drv2.fault


def test_comm_loss_keeps_position_and_reenables():
    drv, bus, clk, logs = make()
    drv.set_target(0.3)
    run(drv, clk, 1.5)
    bus.dead = True
    run(drv, clk, 0.5)
    st = drv.status()
    assert not st['comm'] and not st['ok'] and abs(st['q'] - 0.3) <= 0.01   # last position kept (head holds)
    bus.dead = False
    run(drv, clk, 0.2)
    assert drv.status()['ok'] and drv.enabled


def test_fake_bus_head_like_the_node():
    """fake:=true: the node builds exactly this (FakeBus at 7.0 V, servo at center) and the head driver runs on it."""
    cfg = HeadConfig()
    clk = Clock()
    bus = sts.FakeBus([cfg.servo_id], {cfg.servo_id: rad_to_ticks(0.0, cfg)}, clock=clk, voltage=7.0)
    drv = HeadDriver(bus, cfg, clock=clk)
    run(drv, clk, 0.1)
    assert drv.status()['ok'] and abs(drv.q) < 1e-9 and drv.status()['volt'] == 7.0
    drv.set_target(1.5708)
    run(drv, clk, 0.5)
    assert 0.3 < drv.q < 1.5                                        # Goal_Speed (vmax 1.57 rad/s) honoured
    run(drv, clk, 1.5)
    assert abs(drv.q - 1.5708) <= 0.01


def test_head_calibrate_writes_offset():
    cfg = HeadConfig()
    bus = sts.FakeBus([7], {7: 2300})
    out = []
    assert calibrate(bus, 7, center=True, yes=False, out=out.append) == 1 and bus.writes == []
    assert calibrate(bus, 7, center=True, yes=True, out=out.append) == 0
    assert reg(bus, 'Homing_Offset') == 2300 - cfg.center_ticks and reg(bus, 'Lock') == 1

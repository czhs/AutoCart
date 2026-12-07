"""Driver core on the simulated bus with a fake clock (no ROS, no hardware)."""
import math

import pytest

from autocart_so100 import driver as D
from autocart_so100 import sts
from autocart_so100.calib import Calibration
from autocart_so100.kinematics import JOINTS


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(calibrated=True, volt=12.6, armed=True, **cfg_kw):
    clk = Clock()
    cal = Calibration.template()
    cal.calibrated = calibrated
    ids = cal.ids()
    cfg = D.DriverConfig(**cfg_kw)
    start = {ids[j]: cal.joints[j].to_raw(cfg.stow_q[k]) for k, j in enumerate(JOINTS)}
    bus = sts.FakeBus(list(ids.values()), start, clock=clk, voltage=volt)
    drv = D.So100Driver(bus, cal, cfg, clock=clk)
    drv.set_robot_state(armed)
    drv.set_lift(0.30)
    return drv, bus, clk


def run(drv, clk, seconds, until=None, lift=True):
    n = int(seconds * 50)
    for _ in range(n):
        clk.t += 0.02
        if lift and drv.z_arm_mm is not None:
            drv.set_lift(drv.z_arm_mm / 1000.0)                   # the bridge publishes lift_joint at 50 Hz
        drv.tick()
        if until is not None and until():
            return True
    return False


def goal_writes(bus):
    return [w for w in bus.writes if w[1] == sts.CT['Goal_Position'][0]]


def test_no_write_before_enable_and_snap_free_enable():
    drv, bus, clk = make()
    run(drv, clk, 0.5)
    assert drv.powered and not drv.enabled
    assert bus.writes == []                                     # rule 3: nothing written while not enabled
    ok, msg = drv.enable(True)
    assert ok, msg
    names = [w[1] for w in bus.writes]
    a_tl, a_goal, a_te = sts.CT['Torque_Limit'][0], sts.CT['Goal_Position'][0], sts.CT['Torque_Enable'][0]
    assert names.index(a_tl) < names.index(a_goal) < names.index(a_te)
    for sid, s in bus.servos.items():                           # goal = present
        assert abs(s.get('Goal_Position') - s.get('Present_Position')) <= 1
    assert drv.is_seated()


def test_enable_refused_uncalibrated_gate_voltage():
    drv, bus, clk = make(calibrated=False)
    run(drv, clk, 0.1)
    assert drv.enable(True)[0] is False
    drv, bus, clk = make(armed=False)
    run(drv, clk, 0.1)
    ok, msg = drv.enable(True)
    assert not ok and 'ARMED' in msg
    drv, bus, clk = make(volt=14.2)                              # surface charge on a fresh pack
    run(drv, clk, 0.1)
    ok, msg = drv.enable(True)
    assert not ok and 'surface charge' in msg
    assert bus.writes == []


def test_path_runs_and_reaches_target():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    target = [0.0, 1.0, -0.8, 1.0, 1.0]
    pts = [[0.0 + (t - s) * k / 10 + s for s, t in zip(drv.cfg.stow_q[:5], target)] for k in range(1, 11)]
    ok, code, msg = drv.start_path(list(JOINTS[:5]), pts, 1.0, 'test')
    assert ok, msg
    assert run(drv, clk, 10.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.SUCCESS, drv.last_result
    for j, v in zip(JOINTS[:5], target):
        assert abs(drv.q[j] - v) < 0.06


def test_seated_torque_30_percent_and_empty_50_percent():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    run(drv, clk, 0.1)
    tl = {drv.id2j[s]: bus.servos[s].get('Torque_Limit') for s in bus.servos}
    assert all(v == 300 for v in tl.values()), tl               # seated + idle: 30 %
    drv.start_path(['shoulder_lift'], [[0.6]], 1.0, 'unseat')
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    tl = {drv.id2j[s]: bus.servos[s].get('Torque_Limit') for s in bus.servos}
    assert tl['shoulder_pan'] == 350 and tl['wrist_roll'] == 500
    assert tl['shoulder_lift'] == tl['elbow_flex'] == tl['wrist_flex'] == 500   # R3: empty -> 50 %


def test_workspace_r1_rejects_outstretched():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    ok, code, msg = drv.start_path(list(JOINTS[:5]), [[0.0, 0.1, -2.9, -0.4, 0.0]], 1.0, 'out')
    assert not ok and code == D.WORKSPACE and 'R1' in msg


def test_limits_rejected():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    ok, code, _ = drv.start_path(['elbow_flex'], [[0.5]], 1.0, 'bad')
    assert not ok and code == D.OUT_OF_LIMITS
    ok, code, _ = drv.start_path(['nope'], [[0.5]], 1.0, 'bad')
    assert not ok and code == D.INVALID_JOINT


def test_gripper_contact_and_holding():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    gid = drv.ids['gripper']
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'open')
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.SUCCESS
    raw_item = drv.cal.joints['gripper'].to_raw(0.6)              # an item stops the jaw at 0.6 rad
    bus.servos[gid].obstacle = (0, raw_item)
    drv.start_path(['gripper'], [[drv.cfg.grip_close]], 1.0, 'close')
    assert run(drv, clk, 5.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.GRIP_CONTACT
    assert drv.holding
    drv.start_path(['shoulder_lift'], [[0.6]], 1.0, 'unseat')     # (seated + idle would be 30 %)
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    tl = {drv.id2j[s]: bus.servos[s].get('Torque_Limit') for s in bus.servos}
    assert tl['shoulder_lift'] == 1000                            # grasp reported: full torque limit
    # empty close: stalls on the closed stop -> contact but not holding
    bus.servos[gid].obstacle = (0, drv.cal.joints['gripper'].to_raw(0.0))
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'open')
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    drv.start_path(['gripper'], [[drv.cfg.grip_close]], 1.0, 'close')
    run(drv, clk, 5.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.GRIP_CONTACT and not drv.holding


def test_overload_freezes_and_latches():
    drv, bus, clk = make(load_trip_action='freeze')
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.start_path(['shoulder_lift'], [[1.0]], 0.3, 'slow')
    run(drv, clk, 0.3)
    bus.servos[drv.ids['elbow_flex']].ext_load = 700            # 70 % on the elbow: collision
    run(drv, clk, 1.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.OVERLOAD
    assert 'OVERLOAD elbow_flex' in drv.fault
    ok, code, _ = drv.start_path(['shoulder_lift'], [[0.5]], 1.0, 'again')
    assert not ok and code == D.FAULT
    bus.servos[drv.ids['elbow_flex']].ext_load = 0
    assert drv.enable(True)[0]                                  # operator re-enable clears the latch


def test_gate_close_freezes_and_comm_loss_stops_writes():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.start_path(['shoulder_lift'], [[1.2]], 0.3, 'move')
    run(drv, clk, 0.5)
    drv.set_robot_state(False)                                  # DISARMED / FAULT
    run(drv, clk, 0.1)
    assert drv.motion is None and drv.last_result['code'] == D.NOT_ENABLED
    # power loss (battery J1 unplugged / F7 blown; elec rev C9: the only way the bus goes dead) -> no answers -> comm
    # lost after 3 ticks, then no writes at all
    drv.set_robot_state(False)
    bus.dead = True
    run(drv, clk, 0.2)
    assert not drv.powered and not drv.enabled
    n = len(bus.writes)
    run(drv, clk, 0.5)
    assert len(bus.writes) == n
    # power back + re-ARM: the snap-free enable runs again by itself (want_enabled), goal = present
    bus.dead = False
    for s in bus.servos.values():
        s.reg[40] = 0                                           # servos power up with torque off
    drv.set_robot_state(True)
    run(drv, clk, 0.2)
    assert drv.enabled
    for s in bus.servos.values():
        assert abs(s.get('Goal_Position') - s.get('Present_Position')) <= 2


def test_software_stop_keeps_torque_and_holds_pose():
    """Elec rev C9: no hardware e-stop; the SO-100 bus is on the always-on bus. A software stop (DISARM) aborts the path
    with one freeze, the torque stays on (the arm holds the item instead of folding), nothing else is written until
    re-ARM; then paths run again."""
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.start_path(['shoulder_lift'], [[1.2]], 0.3, 'move')
    run(drv, clk, 0.5)
    drv.set_robot_state(False)
    run(drv, clk, 0.1)
    assert drv.motion is None and drv.last_result['code'] == D.NOT_ENABLED
    assert drv.powered and drv.enabled                          # torque stays on
    assert all(s.reg[40] == 1 for s in bus.servos.values())
    held = {j: v for j, v in drv.q.items()}
    n = len(bus.writes)
    run(drv, clk, 2.0)
    assert len(bus.writes) == n                                 # no commands while disarmed
    assert all(abs(drv.q[j] - held[j]) < 0.02 for j in held)    # pose held
    assert not drv.start_path(['shoulder_lift'], [[0.5]], 1.0, 'refused')[0]
    drv.set_robot_state(True)                                   # released + re-ARMed
    run(drv, clk, 0.1)
    ok, code, msg = drv.start_path(['shoulder_lift'], [[0.5]], 1.0, 'after')
    assert ok, msg
    assert drv.status()['stowed'] == drv.is_seated()


def test_ground_fault_guard():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.set_robot_state(True, vbus_ref=13.4)
    bus.voltage = 12.0
    drv.start_path(['shoulder_lift'], [[1.0]], 1.0, 'move')
    run(drv, clk, 0.2)
    assert not drv.enabled and 'ground fault' in drv.fault


def test_protocol_vectors():
    assert sts.packet(1, sts.PING) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])
    # read Present_Position (56, 2 bytes) of id 1
    assert sts.packet(1, sts.READ, [56, 2]) == bytes([0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE])
    sid, err, params, rest = sts.parse_status(bytes([0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2]))
    assert (sid, err, sts.from_le(params), rest) == (1, 0, 2048, b'')
    assert sts.decode_sign('Present_Load', (1 << 10) | 250) == -250
    assert sts.encode_sign('Present_Load', -250) == (1 << 10) | 250
    with pytest.raises(sts.BusError):
        sts.parse_status(bytes([0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0x00]))
    assert sts.parse_status(bytes([0xFF, 0xFF, 0x01, 0x04, 0x00])) is None


def test_calibration_mapping_roundtrip():
    cal = Calibration.template()
    j = cal.joints['shoulder_lift']
    j.sign, j.raw_A, j.q_A = -1, 3500.0, 0.25
    for q in (0.0, 0.25, 1.3, 3.0):
        assert abs(j.to_q(j.to_raw(q)) - q) < 2 * math.pi / 4096


def test_overload_warn_mode_is_the_default_and_never_stops():
    drv, bus, clk = make()
    assert drv.cfg.load_trip_action == 'warn'
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.start_path(['shoulder_lift'], [[1.0]], 0.3, 'slow')
    run(drv, clk, 0.3)
    bus.servos[drv.ids['elbow_flex']].ext_load = 700
    run(drv, clk, 10.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.SUCCESS and drv.fault == ''
    st = drv.status()
    assert st['load_warnings'] > 0 and st['load_over_max_pct']['elbow_flex'] > 30.0
    assert 'load_model_pct' in st and 'speed' in st


def test_overload_not_evaluated_while_the_joint_moves_fast():
    drv, bus, clk = make(load_trip_action='freeze')
    run(drv, clk, 0.1)
    drv.enable(True)
    drv.start_path(['shoulder_lift'], [[1.6]], 1.0, 'fast')
    run(drv, clk, 0.4)                                            # ramped up past the 0.2 rad/s gate
    assert abs(drv.speed['shoulder_lift']) > drv.cfg.load_speed_gate
    bus.servos[drv.ids['shoulder_lift']].ext_load = 700          # duty rises with speed: no trip while moving
    run(drv, clk, 0.2)
    assert drv.fault == '' and drv.motion is not None


def _close_on_item(drv, bus, clk):
    gid = drv.ids['gripper']
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'open')
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    bus.servos[gid].obstacle = (0, drv.cal.joints['gripper'].to_raw(0.6))
    drv.start_path(['gripper'], [[drv.cfg.grip_close]], 1.0, 'close')
    assert run(drv, clk, 5.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.GRIP_CONTACT and drv.holding
    return gid


def test_freeze_never_relaxes_the_grip():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    gid = _close_on_item(drv, bus, clk)
    close_raw = drv.cal.joints['gripper'].to_raw(drv.cfg.grip_close)
    assert abs(bus.servos[gid].get('Goal_Position') - close_raw) <= 1
    drv.start_path(['shoulder_lift'], [[1.0]], 0.5, 'retract')       # people HOLD mid-path -> goal cancel
    run(drv, clk, 0.4)
    drv.cancel('goal cancelled')
    assert drv.last_result['code'] == D.PREEMPTED
    assert abs(bus.servos[gid].get('Goal_Position') - close_raw) <= 1    # still squeezing
    assert abs(drv._goal['gripper'] - drv.cfg.grip_close) < 1e-9
    drv.start_path(['shoulder_lift'], [[1.2]], 0.5, 'again')
    run(drv, clk, 0.3)
    drv.set_robot_state(False)                                         # gate close mid-path: same
    run(drv, clk, 0.1)
    assert drv.last_result['code'] == D.NOT_ENABLED
    assert abs(bus.servos[gid].get('Goal_Position') - close_raw) <= 1
    # an open command afterwards is a normal release (and the next freeze freezes the gripper too)
    drv.set_robot_state(True)
    run(drv, clk, 0.1)
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'release')
    run(drv, clk, 0.1)
    drv.cancel('stop')
    assert abs(drv._goal['gripper'] - drv.q['gripper']) < 1e-9


def test_gripper_hold_torque_after_contact_and_full_for_the_next_close():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    gid = _close_on_item(drv, bus, clk)
    drv.start_path(['shoulder_lift'], [[0.6]], 1.0, 'unseat')
    run(drv, clk, 3.0, until=lambda: drv.motion is None)
    assert bus.servos[gid].get('Torque_Limit') == int(10 * drv.cfg.grip_hold_torque_limit) == 250
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'release')
    run(drv, clk, 0.1)
    assert bus.servos[gid].get('Torque_Limit') == 500                    # released: close limit again


def test_enable_refused_when_calibrated_on_an_old_rest_pose():
    drv, bus, clk = make()
    drv.cal.joints['shoulder_lift'].q_A, drv.cal.joints['wrist_flex'].q_A = 0.25, 0.46   # rev 2 stow
    run(drv, clk, 0.1)
    ok, msg = drv.enable(True)
    assert not ok and 'pose A' in msg


def test_stow_is_the_spec_contact_pose():
    from autocart_so100 import constants_gen as CG
    assert tuple(D.DriverConfig().stow_q) == tuple(CG.STOW_Q) == (0.0, 0.1, 0.0, 0.96, 0.0, 0.0)
    from autocart_so100.calibrate import Q_A
    assert tuple(Q_A) == tuple(CG.STOW_Q)


def test_stale_lift_refuses_a_path():
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    run(drv, clk, 1.5, lift=False)                                  # no /joint_states lift_joint for 1.5 s
    ok, code, msg = drv.start_path(['shoulder_lift'], [[0.6]], 1.0, 'move')
    assert not ok and code == D.WORKSPACE and 'stale' in msg


def test_blocked_open_counts_as_release():
    """close-out CR-SO100-SIM7: a release whose jaw stops on the item / bin wall above release_ok is SUCCESS, not TIMEOUT."""
    drv, bus, clk = make()
    run(drv, clk, 0.1)
    drv.enable(True)
    gid = drv.ids['gripper']
    bus.servos[gid].obstacle = (drv.cal.joints['gripper'].to_raw(1.0), drv.cal.joints['gripper'].to_raw(1.0))
    drv.start_path(['gripper'], [[drv.cfg.grip_open]], 1.0, 'release')
    assert run(drv, clk, 8.0, until=lambda: drv.motion is None)
    assert drv.last_result['code'] == D.SUCCESS, drv.last_result

"""State machine tests against the MockRobot (no ROS)."""
import math
import threading

import pytest

from autocart_mission import robot_api as R
from autocart_mission.geometry import ArmGeometry
from autocart_mission.order import ShelfMap, parse_order
from autocart_mission.safety import MODE_FAULT
from autocart_mission.state_machine import Busy, MissionParams, MissionStateMachine

from mock_robot import MockRobot

SHELVES = {'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
           'shelves': {'A': {'x': 2.0, 'y': 1.0, 'yaw': 0.0, 'look_pans': [0.0, 0.35, -0.35]},
                       'B': {'x': 4.0, 'y': 1.0, 'yaw': 0.0}}}


def make(tags=None, items=None, shelf_of=None, params=None, **kw):
    tags = tags or {3: (-0.110, -0.42, 0.62), 7: (-0.110, -0.45, 0.45)}
    items = items or {3: dict(width=0.05), 7: dict(width=0.04)}
    robot = MockRobot(tags=tags, items=items, **kw)
    smap = ShelfMap.from_dict(SHELVES)
    shelf_of = shelf_of or {3: 'A', 7: 'B'}
    for tag, sid in shelf_of.items():
        p = smap.shelves[sid].pose
        robot.tag_shelf[tag] = (p.x, p.y)
    sm = MissionStateMachine(robot, smap, ArmGeometry(), params or MissionParams())
    return robot, sm, smap


def order(smap, *items):
    return parse_order({'items': [dict(shelf_id=s, tag_id=t, width=w) for s, t, w in items]}, smap)


def rounded(poses):
    return [tuple(round(v, 6) for v in p) for p in poses]


def names(robot, kind):
    return [c for c in robot.calls if c[0] == kind]


def check_invariants(robot):
    assert robot.violations == []
    for name, args, q, loc in robot.calls:
        if name == 'navigate':
            assert q[R.ARM] <= 0.005 and q[R.LIFT] <= 0.60 + 1e-9, (args, q)
        if name == 'move':
            for j, v in args.items():
                lo, hi = {R.LIFT: (0.3, 0.975), R.ARM: (0, 0.339), R.PAN: (-2.35, 2.35), R.GRIP: (0, 0.074),
                          R.ELBOW: (0.0, 3.14159)}[j]
                assert lo - 1e-9 <= v <= hi + 1e-9, (j, v)
            assert not (R.LIFT in args and R.ARM in args)


def test_happy_path_two_items_and_home():
    robot, sm, smap = make()
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert rep['outcome'] == 'completed', rep
    assert [i['status'] for i in rep['items']] == ['picked', 'picked']
    assert robot.location == (0.0, 0.0)               # back home
    assert robot.held is None                          # both released into the basket
    assert robot.q[R.ARM] == 0.0 and robot.q[R.LIFT] <= 0.60
    navs = [c[1] for c in names(robot, 'navigate')]
    # approach waypoint 0.6 m before each park pose on the same heading, then the park pose, then home
    assert rounded(navs) == [(1.4, 1.0), (2.0, 1.0), (3.4, 1.0), (4.0, 1.0), (0.0, 0.0)]
    assert all(s == 1.0 for s in robot.speeds)         # joints never slowed
    check_invariants(robot)
    assert sm.status()['state'] == 'IDLE' and not sm.busy


def test_lift_only_moves_with_arm_retracted_except_small_corrections():
    robot, sm, smap = make()
    sm.run_order(order(smap, ('A', 3, 0.05)))
    for name, args, q, loc in names(robot, 'move'):   # "arm out" = TCP outside the footprint (elbow out)
        if R.LIFT in args and q[R.ARM] > 0.005 and abs(q[R.ELBOW] - math.pi) > 0.05:
            assert abs(args[R.LIFT] - q[R.LIFT]) <= 0.031


def test_grip_retry_once_then_success():
    robot, sm, smap = make(items={3: dict(width=0.05, outcomes=[False, True])})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    it = rep['items'][0]
    assert it['status'] == 'picked' and it['grip_attempts'] == 2


def test_every_item_grips_first_time_in_the_nominal_case():
    robot, sm, smap = make()
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert [i['grip_attempts'] for i in rep['items']] == [1, 1]
    check_invariants(robot)


def test_grip_fails_twice_skips_and_continues():
    robot, sm, smap = make(items={3: dict(width=0.05, outcomes=[False, False]), 7: dict(width=0.04)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert rep['items'][0]['status'] == 'skipped' and rep['items'][0]['reason'] == 'grip_failed'
    assert rep['items'][0]['grip_attempts'] == 2
    assert rep['items'][1]['status'] == 'picked'
    assert rep['outcome'] == 'completed' and robot.location == (0.0, 0.0)
    check_invariants(robot)


def test_width_mismatch_counts_as_failed_grip():
    # the mock closes to the real width 0.05; the order says 0.07 -> wrong item
    robot, sm, smap = make()
    rep = sm.run_order(order(smap, ('A', 3, 0.07)))
    assert rep['items'][0]['reason'] == 'grip_failed'
    assert 'width_mismatch' in rep['items'][0]['detail']


def test_unknown_width_uses_gap_only():
    robot, sm, smap = make()
    rep = sm.run_order(parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3}]}, smap))
    assert rep['items'][0]['status'] == 'picked'


def test_tag_not_found_skips():
    robot, sm, smap = make()
    robot.visible_pans[3] = (5, 6)       # never visible
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'tag_not_found'
    assert len(names(robot, 'find_tag')) == 3       # tried all look pans
    assert robot.location == (0.0, 0.0)


def test_tag_seen_off_centre_coarse_nudge_then_measured_at_pan0():
    # 0.25 m ahead of the TCP: outside the camera FoV at pan 0, visible at pan 0.35
    robot, sm, smap = make(tags={3: (0.140, -0.42, 0.62)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    nudges = [c[1] for c in names(robot, 'nudge')]
    assert nudges and nudges[0] == pytest.approx(0.25)
    finds = names(robot, 'find_tag')
    assert finds[-1][2][R.PAN] == 0.0                  # the planning measurement was taken at pan 0
    check_invariants(robot)


def test_tag_only_off_centre_without_offset_skips():
    robot, sm, smap = make()
    robot.visible_pans[3] = (0.3, 0.4)                 # occluded at pan 0 although centred: do not plan from 0.35
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'tag_off_centre'


def test_out_of_reach_skips_without_moving_the_arm():
    robot, sm, smap = make(tags={3: (-0.110, -0.70, 0.62)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'out_of_reach'
    assert all(R.ARM not in c[1] or c[1][R.ARM] == 0.0 for c in names(robot, 'move'))


def test_hardware_arm_max_wins_over_config():
    robot, sm, smap = make()
    robot.hw_limits = {'arm_max': 0.163, 'lift_max': 0.95, 'vmax': {R.LIFT: 0.010}}
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))     # needs 0.18
    assert rep['items'][0]['reason'] == 'out_of_reach'
    assert sm.geo.arm_max == 0.163 and sm.geo.lift_max == 0.95 and sm.p.vmax[R.LIFT] == 0.010


def test_hardware_limits_never_raise_config():
    robot, sm, smap = make()
    robot.hw_limits = {'arm_max': 0.50, 'lift_max': 1.2}
    sm.run_order(order(smap, ('A', 3, 0.05)))
    assert sm.geo.arm_max == pytest.approx(0.339) and sm.geo.lift_max == pytest.approx(0.975)


def test_out_of_lift_range_skips():
    robot, sm, smap = make(tags={3: (-0.110, -0.42, 1.20)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'out_of_lift_range'


def test_base_nudge_when_item_is_offset_along_x():
    robot, sm, smap = make(tags={3: (-0.060, -0.42, 0.62)})   # 5 cm ahead of the TCP
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    nudges = [c[1] for c in names(robot, 'nudge')]
    assert nudges and abs(nudges[0] - 0.05) < 1e-9
    check_invariants(robot)


def test_tof_lateral_error_retracts_then_nudges_ending_forward():
    robot, sm, smap = make(params=MissionParams(tof_align=True))      # legacy gripper-ToF path
    robot.tof_lateral_cols = (5, 5)       # object seen off-centre (image right = base -x) in the gripper ToF
    robot.on_nudge = lambda r, dx: setattr(r, 'tof_lateral_cols', (3, 4))     # centred after the nudge
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    nudge_calls = [c for c in robot.calls if c[0] == 'nudge']
    assert len(nudge_calls) == 2 and all(c[2][R.ARM] <= 0.005 for c in nudge_calls)
    assert nudge_calls[0][1] < -0.06 and nudge_calls[1][1] == pytest.approx(0.06)   # back up past, come forward
    check_invariants(robot)


def test_tof_still_misaligned_after_nudge_skips_instead_of_gripping():
    robot, sm, smap = make(params=MissionParams(tof_align=True))      # legacy gripper-ToF path
    robot.tof_lateral_cols = (5, 5)
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'misaligned'
    assert not [c for c in names(robot, 'move') if c[1].get(R.GRIP) == 0.0 and c[2][R.ARM] > 0.005]   # never closed
    check_invariants(robot)


def test_tof_ignores_shelf_board_in_bottom_rows():
    robot, sm, smap = make(params=MissionParams(tof_align=True))      # legacy gripper-ToF path

    def board(img):
        for r in (6, 7):
            img[r] = [0.07] * 8           # board, nearer than the item face
        return img
    robot.tof_extra = board
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    lifts = [c[1][R.LIFT] for c in names(robot, 'move') if R.LIFT in c[1] and c[2][R.ARM] > 0.005 and
             abs(c[2][R.ELBOW] - math.pi) > 0.05]
    assert all(v >= 0.62 for v in lifts)              # no downward "ToF dz" correction any more


def test_nudge_heading_change_forces_relook():
    robot, sm, smap = make(params=MissionParams(tof_align=True))      # legacy gripper-ToF path
    robot.tof_lateral_cols = (5, 5)
    robot.nudge_dyaw = 0.02               # 2 nudge steps -> 0.04 rad > 0.03
    robot.on_nudge = lambda r, dx: setattr(r, 'tof_lateral_cols', (3, 4))
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert len(names(robot, 'find_tag')) >= 2
    assert any('re-LOOK' in e['msg'] for e in sm._events)

def test_tof_missing_falls_back_to_tag():
    robot, sm, smap = make(params=MissionParams(tof_align=True))      # legacy gripper-ToF path
    robot.tof_enabled = False
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'


def test_default_tag_only_align_never_waits_for_a_tof():
    """Built robot (no gripper ToF): ALIGN takes the tag estimate, never reads a ToF, and a 20 mm lateral tag error
    (inside the 107 mm open gripper around a 50 mm item) still picks."""
    robot, sm, smap = make()
    robot.tof_lateral_cols = (5, 5)       # would be 'misaligned' on the ToF path
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert not names(robot, 'read_tof')
    assert not any('ToF' in e['msg'] for e in sm._events)
    check_invariants(robot)


def test_nav_failure_retries_then_skips():
    robot, sm, smap = make()
    robot.nav_fail = [R.FAILED, R.TIMEOUT]
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert rep['items'][0]['reason'] == 'nav_failed'
    assert rep['items'][1]['status'] == 'picked'
    assert robot.location == (0.0, 0.0)


def test_nav_succeeds_on_second_try():
    robot, sm, smap = make()
    robot.nav_fail = [R.TIMEOUT]
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'


def test_estop_during_navigation_waits_for_operator_rearms_and_rehomes():
    robot, sm, smap = make()

    def estop_nav(r):
        r.location = 'moving'
        r._advance(3.0)
        r.press_estop()
        return R.MotionResult(R.INTERRUPTED, 'estop')
    robot.hooks[('navigate', 1)] = estop_nav
    t_release = 30.0
    robot.at(t_release, lambda r: r.release_estop())
    robot.at(60.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked' and rep['items'][0]['interruptions'] == 1
    arm_calls = [c for c in robot.calls if c[0] == 'arm' and c[1]]
    home_calls = [c for c in robot.calls if c[0] == 'home']
    assert arm_calls and home_calls
    # nothing moved between the e-stop and the re-arm after the operator's resume
    i_arm = robot.calls.index(arm_calls[-1])
    i_nav = robot.calls.index(names(robot, 'navigate')[0])
    assert all(c[0] != 'move' for c in robot.calls[i_nav + 1:i_arm])
    check_invariants(robot)


def test_estop_mid_reach_restarts_from_look_and_opens_gripper():
    robot, sm, smap = make()

    def hook(r):
        r.q[R.ARM] = 0.05
        r.press_estop()
        return R.MotionResult(R.ESTOP, 'estop')
    # find the move index of the pregrasp: run once to count, simpler: trigger on the 4th move call
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.ARM in c[1] and c[1][R.ARM] > 0)
    robot.hooks[('move', idx)] = hook
    robot.at(100.0, lambda r: r.release_estop())
    robot.at(101.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    finds = names(robot, 'find_tag')
    assert len(finds) >= 2                    # re-localised after the interruption
    check_invariants(robot)


def test_estop_with_elbow_out_shows_arm_refusal_until_stowed_by_hand():
    """Firmware ARMR_ELBOW: after an e-stop with the forearm out, ARM is refused until the operator stows it by hand.
    The mission stays PAUSED, shows the refusal as the operator hint, and carries on after the next Resume."""
    robot, sm, smap = make()
    refuse = {'on': True}
    real_arm = robot.set_motors_armed

    def arm(on):
        if on and refuse['on'] and not robot.estop:
            robot._record('arm', on)
            return False, 'REFUSED_STATE: elbow position unknown and ELBOW_STOWED open: swing the forearm to the stow by hand'
        return real_arm(on)
    robot.set_motors_armed = arm
    robot.hooks[('navigate', 1)] = lambda r: (r.press_estop(), R.MotionResult(R.INTERRUPTED, 'estop'))[1]
    hints = []
    robot.at(30.0, lambda r: r.release_estop())
    robot.at(40.0, lambda r: sm.resume())                         # first Resume: ARM refused (forearm still out)
    robot.at(50.0, lambda r: hints.append((sm.status()['state'], sm.status()['operator_hint'])))
    robot.at(60.0, lambda r: refuse.update(on=False))             # operator swung the forearm to the stow
    robot.at(70.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert hints and hints[0][0] == 'PAUSED' and 'by hand' in hints[0][1]
    assert rep['items'][0]['status'] == 'picked'
    assert sm.status()['operator_hint'] == ''
    check_invariants(robot)


def test_estop_never_released_aborts_after_pause_timeout():
    robot, sm, smap = make(params=MissionParams(pause_timeout=60.0))
    robot.hooks[('navigate', 1)] = lambda r: (r.press_estop(), R.MotionResult(R.INTERRUPTED, 'estop'))[1]
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'aborted' and 'paused' in rep['note']
    assert 'left in place' in rep['note']
    assert not sm.busy


def test_people_hold_waits_in_place_and_reissues_same_target():
    robot, sm, smap = make()

    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.ARM in c[1] and c[1][R.ARM] > 0)

    def hook(r):
        r.person_distance = 0.4
        r.at(r.t + 5.0, lambda rr: setattr(rr, 'person_distance', math.inf))
        return R.MotionResult(R.INTERRUPTED, 'hold')
    robot.hooks[('move', idx)] = hook
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    it = rep['items'][0]
    assert it['status'] == 'picked' and it['interruptions'] == 0 and it['holds'] == 1
    assert not [c for c in robot.calls if c[0] == 'arm']        # no re-arm for a HOLD
    assert len(names(robot, 'find_tag')) == 1                    # no re-LOOK, no restart
    moves = names(robot, 'move')
    assert moves[idx - 1][1] == moves[idx][1]                    # the very same target re-issued
    events = [e['msg'] for e in sm._events]
    assert any('HOLD in place (person_close' in m for m in events)


def test_crowd_six_holds_do_not_skip_the_item():
    robot, sm, smap = make()
    n = {'k': 0}

    def crowd(r):
        n['k'] += 1
        if n['k'] <= 8:
            r.person_distance = 0.4
            r.at(r.t + 3.0, lambda rr: setattr(rr, 'person_distance', math.inf))
            return R.MotionResult(R.INTERRUPTED, 'hold')
        return None
    for i in range(6, 30, 2):
        robot.hooks[('move', i)] = crowd
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked' and rep['items'][0]['holds'] >= 6
    check_invariants(robot)


def test_hold_during_drive_resends_same_goal():
    robot, sm, smap = make()

    def hold_nav(r):
        r.person_distance = 0.4
        r.at(r.t + 4.0, lambda rr: setattr(rr, 'person_distance', math.inf))
        return R.MotionResult(R.INTERRUPTED, 'hold')
    robot.hooks[('navigate', 2)] = hold_nav
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked' and rep['items'][0]['interruptions'] == 0
    navs = [c[1] for c in names(robot, 'navigate')]
    assert navs[1] == navs[2] == (2.0, 1.0)


def test_hold_escalating_to_estop_restarts_from_safe_point():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.ARM in c[1] and c[1][R.ARM] > 0)

    def hook(r):
        r.person_distance = 0.4
        r.at(r.t + 1.0, lambda rr: rr.press_estop())
        r.at(r.t + 20.0, lambda rr: (setattr(rr, 'person_distance', math.inf), rr.release_estop()))
        r.at(r.t + 25.0, lambda rr: sm.resume())
        return R.MotionResult(R.INTERRUPTED, 'hold')
    robot.hooks[('move', idx)] = hook
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked' and rep['items'][0]['interruptions'] == 1
    assert len(names(robot, 'find_tag')) == 2          # re-localised after the e-stop
    check_invariants(robot)


def test_people_slow_zone_sets_speed_fraction():
    robot, sm, smap = make()
    robot.person_distance = 1.0
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert 0.4 in robot.speed_fractions                # Nav2 / nudge limit
    assert all(s == 1.0 for s in robot.speeds)         # joints run at full speed in SLOW
    assert robot.speed_fractions.count(0.4) > 3        # re-published periodically, not only on change


def test_cliff_stops_and_resume_with_override():
    robot, sm, smap = make()

    def cliff(r):
        r.faults.add('CLIFF')
        return R.MotionResult(R.INTERRUPTED, 'cliff cancel')
    robot.hooks[('navigate', 1)] = cliff
    robot.at(20.0, lambda r: sm.resume())                     # plain resume: cliff still there -> stays paused
    robot.at(40.0, lambda r: sm.resume(cliff_override=True))

    def cleared(r):
        r.faults.discard('CLIFF')
    robot.at(46.0, cleared)
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert [c for c in robot.calls if c[0] == 'cliff_override' and c[1]]
    nav_times = [c for c in robot.calls if c[0] == 'cliff_override']
    assert len(nav_times) == 1                                 # only the override resume used it


def test_unexpected_switch_rehomes_after_resume():
    robot, sm, smap = make()

    def sw(r):
        r.faults.add('UNEXPECTED_SWITCH')
        r.homed.discard(R.ARM)
        return R.MotionResult(R.FAILED, 'fault on arm_joint')
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.ARM in c[1] and c[1][R.ARM] > 0)
    robot.hooks[('move', idx)] = sw
    robot.at(200.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    # the aborted goal is a safety event: pause for the operator, re-home the arm, redo the item from LOOK
    assert [c for c in robot.calls if c[0] == 'home']
    assert [i['status'] for i in rep['items']] == ['picked', 'picked']
    assert rep['items'][0]['interruptions'] == 1
    assert rep['outcome'] == 'completed'


def test_cancel_during_order():
    robot, sm, smap = make()
    robot.at(15.0, lambda r: sm.cancel())
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert rep['outcome'] == 'cancelled'
    assert rep['not_attempted'] == 2
    assert [i['status'] for i in rep['items']] == ['cancelled', 'cancelled']
    assert robot.q[R.ARM] == 0.0
    assert robot.location == (0.0, 0.0) and 'returned home' in rep['note']
    assert not sm.busy
    check_invariants(robot)


def test_cancel_while_holding_releases_into_basket_then_goes_home():
    robot, sm, smap = make()

    def on_verify_liftoff(r):
        if r.held is not None:
            sm.cancel()
        return None
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if c[1] == {R.ARM: 0.0} and c[2][R.ARM] > 0.1)
    robot.hooks[('move', idx)] = on_verify_liftoff
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'cancelled'
    assert robot.held is None and robot.q[R.GRIP] >= 0.07
    assert robot.location == (0.0, 0.0)
    check_invariants(robot)


def test_second_cancel_stops_in_place():
    robot, sm, smap = make()
    robot.at(15.0, lambda r: sm.cancel())
    robot.at(25.0, lambda r: sm.cancel())
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert rep['outcome'] == 'cancelled' and 'cancelled twice' in rep['note']
    assert robot.location != (0.0, 0.0)


def test_preflight_arms_and_homes_a_cold_robot():
    robot, sm, smap = make(armed=False, homed=False)
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'completed'
    assert names(robot, 'arm') and names(robot, 'home')


def test_preflight_respects_auto_arm_off():
    robot, sm, smap = make(armed=False, params=MissionParams(auto_arm=False))
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'aborted' and 'not armed' in rep['note']


def test_preflight_clears_fault():
    robot, sm, smap = make()
    robot.mode_ = MODE_FAULT
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert names(robot, 'clear_fault') and rep['outcome'] == 'completed'


def test_move_timeout_skips_item_and_stows():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.LIFT in c[1] and c[1][R.LIFT] > 0.5)
    robot.hooks[('move', idx)] = lambda r: R.MotionResult(R.TIMEOUT, 'lift stuck')
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'motion_failed'
    assert robot.location == (0.0, 0.0) and robot.q[R.ARM] == 0.0


def test_item_timeout():
    robot, sm, smap = make(params=MissionParams(item_timeout=20.0))
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'item_timeout'
    assert robot.q[R.ARM] == 0.0


def test_busy_rejects_second_order():
    robot, sm, smap = make()
    o = order(smap, ('A', 3, 0.05))
    sm.try_start(o)
    with pytest.raises(Busy):
        sm.try_start(order(smap, ('B', 7, 0.04)))
    sm.run_order(o)
    assert not sm.busy


def test_dropped_item_during_retract_is_reported():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    moves = names(robot2, 'move')
    idx = next(i for i, c in enumerate(moves, 1) if c[1] == {R.ARM: 0.0} and c[2][R.GRIP] < 0.06 and c[2][R.ARM] > 0.1)

    def slip(r):
        r.q[R.GRIP] = 0.0
        r.held = None
        return None
    robot.hooks[('move', idx)] = slip
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'dropped_item'


def test_status_snapshot_is_json_serialisable():
    import json
    robot, sm, smap = make()
    sm.run_order(order(smap, ('A', 3, 0.05)))
    json.dumps(sm.status())


def test_run_order_in_worker_thread_with_safety_tick():
    robot, sm, smap = make()
    o = order(smap, ('A', 3, 0.05))
    sm.try_start(o)
    out = {}
    th = threading.Thread(target=lambda: out.update(sm.run_order(o)))
    th.start()
    th.join(10)
    assert out['outcome'] == 'completed'
    assert sm.on_safety_tick().name == 'CLEAR'


def test_estop_mid_lift_does_not_rehome_lift():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if R.LIFT in c[1] and c[1][R.LIFT] > 0.5)
    robot.hooks[('move', idx)] = lambda r: (r.press_estop(), R.MotionResult(R.ESTOP, 'estop'))[1]
    robot.at(50.0, lambda r: r.release_estop())
    robot.at(51.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert R.LIFT in robot.homed


def test_same_shelf_items_do_not_redrive_and_are_grouped():
    tags = {3: (-0.110, -0.42, 0.62), 4: (-0.110, -0.42, 0.45), 7: (-0.110, -0.45, 0.45)}
    items = {3: dict(width=0.05), 4: dict(width=0.05), 7: dict(width=0.04)}
    robot, sm, smap = make(tags=tags, items=items, shelf_of={3: 'A', 4: 'A', 7: 'B'})
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04), ('A', 4, 0.05)))
    assert [i['status'] for i in rep['items']] == ['picked'] * 3
    navs = [c[1] for c in names(robot, 'navigate')]
    assert rounded(navs) == [(1.4, 1.0), (2.0, 1.0), (3.4, 1.0), (4.0, 1.0), (0.0, 0.0)]
    assert rep['items'][2]['finished'] <= rep['items'][1]['started']    # A items first
    check_invariants(robot)


YAW_SHELVES = {'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
               'shelves': {'A': {'x': 2.0, 'y': 1.0, 'yaw': 0.0, 'lip_tags': [10, 11]}}}


def make_yaw(dy):
    tags = {3: (-0.110, -0.42, 0.62), 10: (-0.25, -0.425, 0.55), 11: (0.05, -0.425 + dy, 0.55)}
    robot = MockRobot(tags=tags, items={3: dict(width=0.05)})
    smap = ShelfMap.from_dict(YAW_SHELVES)
    for t in tags:
        robot.tag_shelf[t] = (2.0, 1.0)
    return robot, MissionStateMachine(robot, smap, ArmGeometry(), MissionParams()), smap


def test_yaw_ok_from_two_lip_tags():
    robot, sm, smap = make_yaw(0.010)                   # 0.033 rad
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    assert len(names(robot, 'navigate')) == 3


def test_yaw_too_large_reapproaches_once_then_skips():
    robot, sm, smap = make_yaw(0.040)                   # 0.133 rad, the mock does not fix it
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'yaw_misaligned'
    navs = [c[1] for c in names(robot, 'navigate')]
    assert rounded(navs) == [(1.4, 1.0), (2.0, 1.0), (1.4, 1.0), (2.0, 1.0), (0.0, 0.0)]
    assert all(R.ARM not in c[1] or c[1][R.ARM] == 0.0 for c in names(robot, 'move'))


def test_yaw_fixed_by_reapproach():
    robot, sm, smap = make_yaw(0.040)
    robot.hooks[('navigate', 3)] = lambda r: (r.tags.__setitem__(11, (0.05, -0.425, 0.55)), None)[1]
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'


def test_phantom_pick_prevented_by_empty_close_calibration():
    # foam pads: an empty close reads 6 mm, more than the 4 mm config threshold
    robot, sm, smap = make(items={3: dict(width=0.05, outcomes=[False, False])})
    robot.pad_gap = 0.006
    rep = sm.run_order(parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3}]}, smap))   # width unknown
    assert rep['items'][0]['reason'] == 'grip_failed'
    assert sm._hold_gap() == pytest.approx(0.009)


def test_phantom_pick_without_calibration_for_comparison():
    robot, sm, smap = make(items={3: dict(width=0.05, outcomes=[False, False])},
                           params=MissionParams(calibrate_gripper=False))
    robot.pad_gap = 0.006
    rep = sm.run_order(parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3}]}, smap))
    assert rep['items'][0]['status'] == 'picked'      # the bug the calibration fixes


def test_dropped_in_transit_is_not_counted_as_picked():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3, 0.05)))
    # the item slips while the elbow swings it back over the basket (LOWER), i.e. before DROP's grip check
    idx = next(i for i, c in enumerate(names(robot2, 'move'), 1) if c[1] == {R.ELBOW: 3.14159} and c[2][R.GRIP] < 0.06)

    def slip(r):
        r.q[R.GRIP] = 0.0
        r.held = None
        return None
    robot.hooks[('move', idx)] = slip
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'dropped_in_transit'


def test_step_mode_gates_every_phase():
    robot, sm, smap = make(params=MissionParams(step_mode=True))

    def press(r):
        sm.resume()
        r.at(r.t + 1.0, press)
    robot.at(1.0, press)
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked'
    gates = [e['msg'] for e in sm._events if e['msg'].startswith('step mode: press Resume for')]
    assert [g.split()[-1] for g in gates] == ['NAVIGATE', 'LOOK', 'LIFT', 'REACH', 'ALIGN', 'GRIP', 'VERIFY',
                                              'RETRACT', 'LOWER', 'DROP']


def test_step_mode_waits_without_resume():
    robot, sm, smap = make(params=MissionParams(step_mode=True))
    robot.at(30.0, lambda r: sm.cancel())
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'cancelled' and not names(robot, 'navigate')[:-1]


def test_pick_log_csv(tmp_path):
    import csv
    path = str(tmp_path / 'picks.csv')
    robot, sm, smap = make(items={3: dict(width=0.05, outcomes=[False, True])},
                           params=MissionParams(pick_log_csv=path))
    rep = sm.run_order(parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3, 'width': 0.05}], 'repeat': 2}, smap))
    assert [i['status'] for i in rep['items']] == ['picked', 'picked']
    rows = list(csv.DictReader(open(path)))
    assert [r['result'] for r in rows] == ['empty', 'ok', 'ok']
    assert float(rows[1]['tag_y']) == pytest.approx(-0.42) and rows[1]['final_reach']


# ===================================================================== elbow (PROTO 1.2) + lidar corridor
def test_elbow_sequence_and_spread_drop_points():
    """Elbow out only with the arm in and the lift at the swing height; every drive with it stowed and the gripper
    empty (mock = firmware interlocks); successive items land at successive drop points over the basket."""
    robot, sm, smap = make()
    rep = sm.run_order(order(smap, ('A', 3, 0.05), ('B', 7, 0.04)))
    assert [i['status'] for i in rep['items']] == ['picked', 'picked'], rep
    check_invariants(robot)
    moves = names(robot, 'move')
    elbow = [(a[R.ELBOW], q) for _, a, q, _ in moves if R.ELBOW in a]
    assert [round(v, 2) for v, _ in elbow] == [0.0, 3.14, 0.0, 3.14]
    assert all(q[R.ARM] <= 0.005 and q[R.LIFT] >= 0.45 - 1e-6 for _, q in elbow)
    releases = [q[R.ARM] for _, a, q, _ in moves if a == {R.GRIP: 0.074} and abs(q[R.ELBOW] - math.pi) < 0.05
                and q[R.ARM] > 0.005]
    assert [round(r, 3) for r in releases] == [0.09, 0.165]
    assert robot.q[R.ELBOW] == pytest.approx(math.pi) and robot.q[R.ARM] == 0.0


def test_item_slightly_below_swing_height_swings_then_lowers():
    robot, sm, smap = make(tags={3: (-0.110, -0.42, 0.42), 7: (-0.110, -0.45, 0.45)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked', rep
    check_invariants(robot)


def test_item_too_low_for_the_elbow_is_skipped_without_moving():
    robot, sm, smap = make(tags={3: (-0.110, -0.42, 0.36), 7: (-0.110, -0.45, 0.45)})
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['reason'] == 'too_low_for_elbow', rep
    assert all(R.ELBOW not in c[1] or c[1][R.ELBOW] > 3.0 for c in names(robot, 'move'))
    check_invariants(robot)


def test_lidar_corridor_holds_the_drive_without_a_person_detector():
    """e2e scenario 2c: no YOLO. Something 0.5 m ahead of the bumper while driving -> HOLD in place, then resume."""
    robot, sm, smap = make()
    robot.person_distance = math.inf

    def block(r):
        r.corridor = 0.5

    def clear(r):
        r.corridor = math.inf
    robot.hooks[('navigate', 1)] = lambda r: (block(r), r.at(r.t + 6.0, clear), R.MotionResult(R.INTERRUPTED, 'hold'))[2]
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['items'][0]['status'] == 'picked', rep
    assert rep['items'][0]['holds'] >= 1
    check_invariants(robot)


def test_head_bus_down_mission_goes_on():
    """Elec rev C10: the head pan is best effort. With the head bus dead (the bridge fails every head_pan_joint goal at
    once) the order still completes with the head where it is; the failure is only a warning."""
    robot, sm, smap = make()
    real = robot.move_joints

    def move(targets, timeout, interrupt, speed_fraction=1.0):
        if set(targets) == {R.PAN}:
            robot._record('move', dict(targets))
            return R.MotionResult(R.FAILED, 'head: comm lost')
        return real(targets, timeout, interrupt, speed_fraction)
    robot.move_joints = move
    rep = sm.run_order(order(smap, ('A', 3, 0.05)))
    assert rep['outcome'] == 'completed', rep
    assert [i['status'] for i in rep['items']] == ['picked']
    assert robot.q[R.PAN] == 0.0
    assert any('head pan failed' in str(e) for e in sm.status()['events'])
    check_invariants(robot)

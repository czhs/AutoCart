"""END_EFFECTOR = so100: the mission runs the verified chains on the mock robot (real SO-100 kinematics, no ROS)."""
import math

import pytest

from autocart_mission import robot_api as R
from autocart_mission.geometry import ArmGeometry
from autocart_mission.order import OrderError, ShelfMap, parse_order
from autocart_mission.so100_mission import So100MissionStateMachine, So100Params
from autocart_mission.state_machine import MissionParams

from mock_so100 import MockSo100

from autocart_so100.chains import ChainBuilder
from autocart_so100.constants_gen import STOW_Q

SHELVES = {'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
           'shelves': {'A': {'x': 2.0, 'y': 1.0, 'yaw': 0.0, 'board_tops': [0.35, 0.85],
                             'slots': {3: {'mass': 0.25, 'depth': 0.08, 'size': [0.05, 0.055, 0.11]},
                                       5: {'mass': 0.05, 'depth': 0.14, 'size': [0.06, 0.06, 0.10]},
                                       6: {'mass': 0.20, 'depth': 0.12, 'size': [0.06, 0.05, 0.10]},
                                       8: {'depth': 0.08}}},
                       'B': {'x': 4.0, 'y': 1.0, 'yaw': 0.0,
                             'slots': {7: {'mass': 0.10, 'depth': 0.10, 'size': [0.06, 0.06, 0.11]}}}}}
ITEMS = {3: dict(depth=0.08, board_top=0.35, x=-0.110, size=(0.05, 0.055, 0.11)),     # close-out: w <= 60 (jaw axis)
         5: dict(depth=0.14, board_top=0.85, x=-0.105, size=(0.06, 0.06, 0.10)),
         7: dict(depth=0.10, board_top=0.85, x=-0.110, size=(0.06, 0.06, 0.11))}
SHELF_OF = {3: 'A', 5: 'A', 7: 'B'}
_BUILDER = []


def builder():
    if not _BUILDER:
        _BUILDER.append(ChainBuilder())
    return _BUILDER[0]


def make(items=None, params=None, shift=0.0):
    robot = MockSo100(items=dict((k, dict(v)) for k, v in (items or ITEMS).items()), shift=shift)
    smap = ShelfMap.from_dict(SHELVES)
    for tag, sid in SHELF_OF.items():
        p = smap.shelves[sid].pose
        robot.tag_shelf[tag] = (p.x, p.y)
    sm = So100MissionStateMachine(robot, smap, ArmGeometry(lift_max=0.96), params or MissionParams(), so100=So100Params(),
                                  builder=builder())
    return robot, sm, smap


def order(smap, *items):
    return parse_order({'items': [dict(shelf_id=s, tag_id=t) for s, t in items]}, smap)


def check_invariants(robot):
    assert robot.violations == []
    for name, args, q, loc in robot.calls:
        if name == 'navigate':
            assert q[R.ARM] <= 0.005 and q[R.LIFT] <= 0.60 + 1e-9, (args, q)
            assert all(abs(q[j] - v) <= 0.08 for j, v in zip(R.SO100_ARM, STOW_Q))
        if name == 'move':
            assert R.GRIP not in args and R.ELBOW not in args
            assert not (R.LIFT in args and R.ARM in args)
            if R.LIFT in args and abs(args[R.LIFT] - q[R.LIFT]) > 0.002:
                assert q[R.ARM] <= 0.151, (args, q)


def test_two_shelves_three_items_into_the_basket_and_home():
    robot, sm, smap = make()
    rep = sm.run_order(order(smap, ('A', 3), ('B', 7), ('A', 5)))
    assert rep['outcome'] == 'completed', rep
    assert [i['status'] for i in rep['items']] == ['picked', 'picked', 'picked'], rep['items']
    assert sorted(robot.basket) == [3, 5, 7] and robot.held is None
    assert robot.location == (0.0, 0.0)
    # three different drop x (150 / 220 / 290) -> three different release TCP x
    rel = [c for c in robot.so_calls if c[0].startswith('release')]
    assert len(rel) == 3
    check_invariants(robot)
    assert sm.status()['end_effector'] == 'so100'


def test_order_validation_item_rule_r5():
    robot, sm, smap = make()
    sm.validate_order(order(smap, ('A', 3), ('A', 5)))
    with pytest.raises(OrderError, match='R5'):
        sm.validate_order(order(smap, ('A', 6)))                 # 0.20 kg at 120 mm deep (cap 0.08)
    with pytest.raises(OrderError, match='mass'):
        sm.validate_order(order(smap, ('A', 8)))                 # no catalogue mass
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3, 'mass': 0.35}]}, smap)
    with pytest.raises(OrderError, match='0.35 kg'):             # a full 330 ml can is too heavy
        sm.validate_order(o)
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3, 'size': [0.066, 0.055, 0.10]}]}, smap)
    with pytest.raises(OrderError, match='jaw axis'):          # close-out CR-SO100-SIM1: w 66 mm > 60 (the jaws close on w)
        sm.validate_order(o)
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3, 'size': [0.05, 0.065, 0.10]}]}, smap)
    with pytest.raises(OrderError, match='deep'):              # d 65 mm > 60 (verified chain envelope)
        sm.validate_order(o)


def test_item_rule_rev3():
    robot, sm, smap = make()
    p = lambda **kw: parse_order({'items': [dict(shelf_id='A', tag_id=3, **kw)]}, smap)  # noqa: E731
    with pytest.raises(OrderError, match='0.26 kg'):             # 0.30 withdrawn: front row 0.25 kg
        sm.validate_order(p(mass=0.26))
    with pytest.raises(OrderError, match='R5'):                  # deep row 0.05 kg
        sm.validate_order(p(mass=0.06, depth=0.12))
    sm.validate_order(p(mass=0.05, depth=0.12))
    with pytest.raises(OrderError, match='too thin'):
        sm.validate_order(p(size=[0.02, 0.05, 0.10]))             # w 20 mm on the jaw axis
    with pytest.raises(OrderError, match='verified chain envelope'):
        sm.validate_order(p(size=[0.05, 0.02, 0.10]))
    with pytest.raises(OrderError, match='R7 loaded sag'):       # 115 mm + 10 mm allowance > 120
        sm.validate_order(p(size=[0.06, 0.05, 0.115]))
    smap.shelves['A'].slots[3].pop('size')
    with pytest.raises(OrderError, match='size'):                # no guessed default size
        sm.validate_order(p())


def test_dock_band_is_asymmetric():
    robot, sm, smap = make(shift=-0.008)                          # 8 mm short: inside -10..+5, no re-dock
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['items'][0]['status'] == 'picked', rep['items']
    assert not any('R8' in e['msg'] for e in sm._events)
    robot, sm, smap = make(shift=0.008)                           # 8 mm long: outside +5 -> re-dock (then give up)
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['items'][0]['reason'] == 'dock_out_of_tolerance'
    assert any('R8' in e['msg'] for e in sm._events)
    check_invariants(robot)


def test_item_tag_without_lip_tags_is_refused_not_assumed_docked():
    robot, sm, smap = make()
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': 3, 'tag_on': 'item'}]}, smap)
    rep = sm.run_order(o)
    it = rep['items'][0]
    assert it['status'] == 'skipped' and it['reason'] == 'no_lip_tag', it
    assert not [c for c in robot.so_calls if not c[0].startswith(('empty close', 'jaw'))]
    check_invariants(robot)


def _first_call(label_start):
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3)))
    return next(i for i, c in enumerate(robot2.so_calls, 1) if c[0].startswith(label_start))


@pytest.mark.parametrize('seg,label', [('after the close', 'out to y'), ('before the close', 'joint move stow')])
def test_overload_stops_for_the_operator_and_resume_recovers(seg, label):
    robot, sm, smap = make()
    idx = _first_call(label)
    seen = {}

    def hook(r):
        r.at(r.t + 5.0, lambda rr: (seen.setdefault('hint', sm.status()['operator_hint']),
                                    seen.setdefault('paused', sm.status()['state']), sm.resume()))
        return r.overload()
    robot.hooks[('so100', idx)] = hook
    rep = sm.run_order(order(smap, ('A', 3)))
    it = rep['items'][0]
    assert 'OVERLOAD' in seen['hint'] and 'Resume' in seen['hint'] and seen['paused'] == 'PAUSED'
    assert it['status'] == 'picked' and it['interruptions'] == 1, (rep, sm._events[-20:])
    assert robot.basket == [3] and robot.so_fault == ''
    assert ('so100_enable', True) in [(c[0], c[1]) for c in robot.calls]
    check_invariants(robot)


def test_module_mismatch_aborts_at_preflight():
    robot, sm, smap = make()
    robot.module = 'elbow'                                        # bridge CONFIG 26 says elbow
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['outcome'] == 'aborted'
    assert 'module mismatch' in sm.status()['operator_hint']
    assert not [c for c in robot.calls if c[0] == 'navigate']
    robot, sm, smap = make()
    robot.module = 'so100'
    assert sm.run_order(order(smap, ('A', 3)))['outcome'] == 'completed'


def test_web_rejects_rule_breaking_order_with_400():
    from autocart_mission.web import MissionController
    robot, sm, smap = make()
    ctrl = MissionController(sm, smap)
    with pytest.raises(OrderError):
        ctrl.submit({'items': [{'shelf_id': 'A', 'tag_id': 6}]})
    assert not sm.busy


def test_redock_when_the_face_is_out_of_tolerance():
    robot, sm, smap = make(shift=0.025)                           # docked 25 mm too far
    n = {'nav': 0}
    real_nav = robot.navigate

    def nav(pose, timeout, interrupt):
        n['nav'] += 1
        res = real_nav(pose, timeout, interrupt)
        if n['nav'] >= 3:
            robot.set_shift(0.004)                                 # the re-dock lands within +-10 mm
        return res
    robot.navigate = nav
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['items'][0]['status'] == 'picked', rep['items']
    assert n['nav'] >= 4                                           # approach + park, then approach + park again
    assert any('R8' in e['msg'] for e in sm._events)
    check_invariants(robot)


def test_redock_gives_up_after_two():
    robot, sm, smap = make(shift=-0.030)
    rep = sm.run_order(order(smap, ('A', 3)))
    it = rep['items'][0]
    assert it['status'] == 'skipped' and it['reason'] == 'dock_out_of_tolerance'
    assert not [c for c in robot.so_calls]  or all(c[0].startswith(('empty close', 'jaw')) for c in robot.so_calls)
    check_invariants(robot)


def test_grip_fails_twice_undoes_the_chain_and_skips():
    items = dict(ITEMS)
    items[3] = dict(ITEMS[3], grip=False)
    robot, sm, smap = make(items=items)
    rep = sm.run_order(order(smap, ('A', 3), ('B', 7)))
    assert [i['status'] for i in rep['items']] == ['skipped', 'picked']
    assert rep['items'][0]['reason'] == 'grip_failed' and rep['items'][0]['grip_attempts'] == 2
    assert robot.basket == [7]
    undo = [c[0] for c in robot.so_calls if c[0].startswith('undo')]
    assert any('descend' in u for u in undo)                       # back up to the hover between the attempts
    check_invariants(robot)


def test_estop_mid_reach_operator_seats_arm_item_restarts_from_look():
    robot, sm, smap = make()
    state = {'n': 0}

    def hook(r):
        state['n'] += 1
        r.q[R.SO100_JOINTS[1]] = 1.0                               # somewhere on the way out
        r.q[R.ARM] = 0.2
        r.press_estop()
        return R.MotionResult(R.ESTOP, 'estop', {'_index': 3})
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3)))
    idx = next(i for i, c in enumerate(robot2.so_calls, 1) if 'pre-grasp' in c[0])
    robot.hooks[('so100', idx)] = hook
    robot.at(100.0, lambda r: (r.release_estop(), r.operator_seats_arm()))
    robot.at(101.0, lambda r: sm.resume())
    rep = sm.run_order(order(smap, ('A', 3)))
    it = rep['items'][0]
    assert it['status'] == 'picked' and it['interruptions'] == 1, rep
    assert robot.basket == [3]
    assert len([c for c in robot.calls if c[0] == 'find_tag']) >= 2
    check_invariants(robot)


def test_estop_arm_holds_pose_homing_waits_until_seated():
    """Elec rev C8: an e-stop leaves the SO-100 powered (pose held, torque on) and the lift homed; the stage is un-homed.
    A first Resume with the arm still out does NOT home the stage (encoder-based seated check, no switch); the operator
    seats the arm, presses Resume again, the stage homes and the item restarts from LOOK."""
    robot, sm, smap = make()

    def hook(r):
        r.q[R.SO100_JOINTS[1]] = 1.0                               # somewhere on the way out
        r.q[R.ARM] = 0.2
        r.press_estop()
        return R.MotionResult(R.ESTOP, 'estop', {'_index': 3})
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3)))
    idx = next(i for i, c in enumerate(robot2.so_calls, 1) if 'pre-grasp' in c[0])
    robot.hooks[('so100', idx)] = hook
    seen = {}

    def first_resume(r):
        seen['enabled_in_estop'] = r.so_enabled                    # torque stayed on through the e-stop
        seen['lift_homed'] = R.LIFT in r.homed_joints()
        r.release_estop()
        sm.resume()
    robot.at(100.0, first_resume)

    def check_held(r):
        seen['stage_homed_before_seat'] = R.ARM in r.homed_joints()
        r.operator_seats_arm()
        sm.resume()
    robot.at(110.0, check_held)
    rep = sm.run_order(order(smap, ('A', 3)))
    it = rep['items'][0]
    assert seen == {'enabled_in_estop': True, 'lift_homed': True, 'stage_homed_before_seat': False}, seen
    assert it['status'] == 'picked', rep
    assert robot.basket == [3]
    check_invariants(robot)


def test_people_hold_mid_path_resends_the_rest_of_the_same_path():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3)))
    idx = next(i for i, c in enumerate(robot2.so_calls, 1) if c[0].startswith('out to y'))
    n_pts = robot2.so_calls[idx - 1][1]

    def hook(r):
        r.person_distance = 0.4
        r.at(r.t + 4.0, lambda rr: setattr(rr, 'person_distance', math.inf))
        return R.MotionResult(R.INTERRUPTED, 'hold', {'_index': 4})
    robot.hooks[('so100', idx)] = hook
    rep = sm.run_order(order(smap, ('A', 3)))
    it = rep['items'][0]
    assert it['status'] == 'picked' and it['holds'] == 1 and it['interruptions'] == 0
    again = robot.so_calls[idx]
    assert again[0].startswith('out to y') and again[1] == n_pts - 5   # the rest, not a restart
    check_invariants(robot)


def test_cancel_while_holding_finishes_into_the_basket():
    robot, sm, smap = make()
    robot2, sm2, smap2 = make()
    sm2.run_order(order(smap2, ('A', 3)))
    idx = next(i for i, c in enumerate(robot2.so_calls, 1) if c[0].startswith('lift item'))

    def hook(r):
        sm.cancel()
        return R.MotionResult(R.INTERRUPTED, 'cancel', {'_index': -1})
    robot.hooks[('so100', idx)] = hook
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['outcome'] == 'cancelled'
    assert robot.basket == [3] and robot.held is None
    assert robot.location == (0.0, 0.0)
    check_invariants(robot)


def test_arm_off_its_rest_at_preflight_aborts_with_hint():
    robot, sm, smap = make()
    robot.q[R.SO100_JOINTS[1]] = 1.2
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['outcome'] == 'aborted'
    assert 'rest' in sm.status()['operator_hint']
    assert not [c for c in robot.calls if c[0] == 'navigate']


def test_lateral_offset_is_nudged_to_the_aim_line():
    items = dict(ITEMS)
    items[3] = dict(ITEMS[3], x=-0.070)                             # 40 mm along the shelf from the TCP line
    robot, sm, smap = make(items=items)
    rep = sm.run_order(order(smap, ('A', 3)))
    assert rep['items'][0]['status'] == 'picked', rep['items']
    nud = [c[1] for c in robot.calls if c[0] == 'nudge']
    assert nud and abs(sum(nud) - 0.040) < 1e-6                     # 40 mm (close-out: no -5 mm lateral aim any more)
    check_invariants(robot)

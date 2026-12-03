"""Geometry, grip check, safety supervisor, order parsing and the REST stub (no ROS)."""
import json
import math
import urllib.error
import urllib.request

import pytest

from autocart_mission.geometry import (ArmGeometry, GraspPlan, PlanError, TofParams, check_grip, fuse_tag_samples,
                                       plan_grasp, reach_from_tof, shelf_yaw, tof_background_mask, tof_target)
from autocart_mission.order import OrderError, ShelfMap, parse_order
from autocart_mission.safety import (CLEAR, ESTOP, HOLD, MODE_DISARMED, MODE_FAULT, SLOW, STOP,
                                     SafetyInputs, SafetyMonitor, SafetyParams)
from autocart_mission.state_machine import MissionStateMachine
from autocart_mission.web import MissionController, resolve_token, start_server

from mock_robot import MockRobot

GEO = ArmGeometry()
SMAP = ShelfMap.from_dict({'home': {'x': 0, 'y': 0}, 'shelves': {'A': {'x': 1, 'y': 2, 'yaw': 0.5}}})


# ---------------------------------------------------------------- geometry
def test_plan_grasp_nominal():
    p = plan_grasp((-0.110, -0.42, 0.62), GEO, item_width=0.05)
    assert isinstance(p, GraspPlan)
    assert p.lift == pytest.approx(0.62)
    assert p.reach == pytest.approx(0.18)           # (-0.26 + 0.42) + 0.02 insert
    assert p.pregrasp_reach == pytest.approx(0.12)
    assert p.base_dx == pytest.approx(0.0)
    assert p.grip_open == pytest.approx(GEO.grip_max)      # always fully open ...
    assert plan_grasp((-0.110, -0.42, 0.62), GEO, item_width=0.05, tight=True).grip_open == pytest.approx(0.07)


def test_geometry_matches_spec_decisions():
    assert GEO.lift_max == pytest.approx(0.975) and GEO.arm_max == pytest.approx(0.339)


def test_plan_grasp_offset_and_open_clamp():
    p = plan_grasp((-0.08, -0.40, 0.50), GEO, grasp_offset=(0, 0, 0.05), item_width=0.06)
    assert p.lift == pytest.approx(0.55) and p.base_dx == pytest.approx(0.03)
    assert p.grip_open == pytest.approx(GEO.grip_max)


@pytest.mark.parametrize('tag,reason', [
    ((-0.11, -0.70, 0.6), 'out_of_reach'),
    ((-0.11, -0.42, 0.20), 'out_of_lift_range'),
    ((-0.11, -0.42, 1.20), 'out_of_lift_range'),
    ((-0.11, -0.10, 0.6), 'too_close'),
    ((0.50, -0.42, 0.6), 'base_misaligned'),
    ((float('nan'), -0.42, 0.6), 'bad_tag_pose'),
])
def test_plan_grasp_errors(tag, reason):
    p = plan_grasp(tag, GEO)
    assert isinstance(p, PlanError) and p.reason == reason


def test_plan_too_wide():
    assert plan_grasp((-0.11, -0.42, 0.6), GEO, item_width=0.08).reason == 'too_wide'


def test_tof_centered_object():
    img = [[math.nan] * 8 for _ in range(8)]
    for r in (3, 4):
        for c in (3, 4):
            img[r][c] = 0.08
    t = tof_target(img)
    assert t.distance == pytest.approx(0.08) and abs(t.lateral_x) < 1e-9 and abs(t.vertical_z) < 1e-9
    assert reach_from_tof(0.12, t) == pytest.approx(0.18)


def test_tof_offset_object_signs():
    img = [[0.35] * 8 for _ in range(8)]                 # background (shelf back)
    for r in (2, 3):
        for c in (4, 5):
            img[r][c] = 0.10                              # object image-right and image-up (inside the central 4x4)
    t = tof_target(img)
    assert t.distance == pytest.approx(0.10)
    assert t.lateral_x < 0        # image right = base -x (looking along -y with z up)
    assert t.vertical_z > 0       # image up = base +z
    assert t.n_pixels == 4


def test_tof_rejects_noise_and_empty():
    assert tof_target([[math.nan] * 8 for _ in range(8)]) is None
    img = [[math.nan] * 8 for _ in range(8)]
    img[0][0] = 0.1                                       # single pixel < min_pixels
    assert tof_target(img) is None
    assert tof_target([]) is None
    assert tof_target([[0.5] * 8] * 8, TofParams(max_range=0.4)) is None


def test_tof_uses_only_central_zones():
    img = [[math.nan] * 8 for _ in range(8)]
    for r in (3, 4):
        for c in (3, 4):
            img[r][c] = 0.12                              # item face
    img[6] = [0.10] * 8                                   # shelf board in the bottom rows, nearer
    img[7] = [0.10] * 8
    for r in range(8):
        img[r][0] = 0.09                                  # neighbouring item in the outer column
    t = tof_target(img)
    assert t.distance == pytest.approx(0.12) and abs(t.lateral_x) < 1e-9 and abs(t.vertical_z) < 1e-9


def test_tof_finger_mask():
    bg = [[math.nan] * 8 for _ in range(8)]
    bg[2][2] = bg[2][5] = 0.03                            # fingertips seen with an empty, open gripper
    mask = tof_background_mask(bg)
    assert mask == {(2, 2), (2, 5)}
    img = [[math.nan] * 8 for _ in range(8)]
    img[2][2] = img[2][5] = 0.03
    for r in (3, 4):
        for c in (3, 4):
            img[r][c] = 0.12
    assert tof_target(img).distance == pytest.approx(0.03)             # unmasked: fingers win
    assert tof_target(img, mask=mask).distance == pytest.approx(0.12)


def test_fuse_tag_samples():
    xyz, spread = fuse_tag_samples([(0.0, -0.42, 0.6), (0.002, -0.421, 0.6), (0.001, -0.42, 0.601)])
    assert xyz == pytest.approx((0.001, -0.42, 0.6)) and spread < 0.003
    assert fuse_tag_samples([(0.0, -0.42, 0.6), (0.02, -0.42, 0.6), (0.01, -0.42, 0.6)])[0] is None
    assert fuse_tag_samples([(0.0, -0.42, 0.6)] * 2)[0] is None


def test_shelf_yaw():
    assert shelf_yaw((-0.2, -0.42, 0.5), (0.1, -0.42, 0.5)) == pytest.approx(0.0)
    assert shelf_yaw((0.1, -0.39, 0.5), (-0.2, -0.42, 0.5)) == pytest.approx(math.atan2(0.03, 0.3))
    assert shelf_yaw((0.0, -0.42, 0.5), (0.01, -0.42, 0.5)) is None


def test_check_grip():
    assert check_grip(0.05, 0.05).holding
    assert check_grip(0.001, 0.05).reason == 'empty'
    assert check_grip(0.03, 0.05).reason == 'width_mismatch'
    assert check_grip(0.03).holding                       # width unknown
    assert check_grip(0.068, None, open_gap=0.07).reason == 'did_not_close'
    assert check_grip(float('nan')).reason == 'no_feedback'
    assert check_grip(None).reason == 'no_feedback'


# ---------------------------------------------------------------- safety
def inp(**kw):
    d = dict(now=0.0)
    d.update(kw)
    return SafetyInputs(**d)


def test_safety_levels():
    m = SafetyMonitor()
    assert m.evaluate(inp()).level == CLEAR
    assert m.evaluate(inp(estop=True)).level == ESTOP
    assert m.evaluate(inp(link_ok=False)).level == STOP
    assert m.evaluate(inp(status_age=2.0)).level == STOP
    assert m.evaluate(inp(mode=MODE_FAULT)).level == STOP
    assert m.evaluate(inp(mode=MODE_DISARMED)).level == STOP
    assert m.evaluate(inp(mode=MODE_DISARMED, expect_armed=False)).level == CLEAR
    assert m.evaluate(inp(active_faults=('CLIFF',))).level == STOP
    assert m.evaluate(inp(active_faults=('CLIFF',), cliff_override=True)).level == SLOW
    assert m.evaluate(inp(active_faults=('CLIFF_STALE',))).level == SLOW
    assert m.evaluate(inp(active_faults=('SOFT_LIMIT', 'BATTERY_WARN'))).level == CLEAR
    assert m.evaluate(inp(active_faults=('UNEXPECTED_SWITCH',))).level == STOP


def test_people_zone_and_hold_hysteresis():
    m = SafetyMonitor(SafetyParams(hold_clear_s=2.0))
    d = m.evaluate(inp(person_distance=1.0, person_age=0.1))
    assert d.level == SLOW and d.speed_fraction == pytest.approx(0.4)
    assert m.evaluate(inp(now=1.0, person_distance=0.4, person_age=0.1)).level == HOLD
    assert m.evaluate(inp(now=2.0)).level == HOLD          # clearing
    assert m.evaluate(inp(now=3.1)).level == CLEAR


def test_stale_person_detector_ignored_or_failsafe():
    assert SafetyMonitor().evaluate(inp(person_distance=0.3, person_age=5.0)).level == CLEAR
    m = SafetyMonitor(SafetyParams(require_person_detector=True))
    assert m.evaluate(inp(person_age=5.0)).level == SLOW


def test_lidar_is_base_motion_only():
    m = SafetyMonitor()
    assert m.evaluate(inp(scan_min_range=0.3)).level == SLOW
    assert m.evaluate(inp(now=10, scan_min_range=0.2, manipulating=True)).level == CLEAR   # shelf always < 0.6 m
    assert m.evaluate(inp(now=11, person_distance=0.4, person_age=0.1, manipulating=True)).level == HOLD


# ---------------------------------------------------------------- order
def test_parse_order_repeat_and_slot_defaults():
    smap = ShelfMap.from_dict({'home': {'x': 0, 'y': 0}, 'shelves': {'A': {
        'x': 1, 'y': 2, 'lip_tags': [10, 11],
        'slots': {10: {'grasp_offset': [0, -0.08, 0.06], 'width': 0.05, 'tight': True}}}}})
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': 10}], 'repeat': 3}, smap)
    assert len(o.items) == 3
    it = o.items[0]
    assert it.grasp_offset == (0, -0.08, 0.06) and it.width == 0.05 and it.tight
    assert parse_order({'items': [{'shelf_id': 'A', 'tag_id': 10, 'width': 0.04}]}, smap).items[0].width == 0.04
    assert smap.shelves['A'].lip_tags == (10, 11)
    assert smap.shelves['A'].approach_pose().x == pytest.approx(0.4)
    with pytest.raises(OrderError):
        parse_order({'items': [{'shelf_id': 'A', 'tag_id': 10}], 'repeat': 21}, smap)


def test_parse_order_ok():
    o = parse_order({'items': [{'shelf_id': 'A', 'tag_id': '3', 'width': 0.05, 'name': 'soup'}]}, SMAP)
    assert o.items[0].tag_id == 3 and o.items[0].width == 0.05 and o.items[0].name == 'soup'
    assert SMAP.shelves['A'].pose.yaw == 0.5


@pytest.mark.parametrize('data', [
    None, [], {}, {'items': []}, {'items': [{'shelf_id': 'Z', 'tag_id': 1}]},
    {'items': [{'shelf_id': 'A', 'tag_id': 'x'}]}, {'items': [{'shelf_id': 'A', 'tag_id': 999}]},
    {'items': [{'shelf_id': 'A', 'tag_id': 1, 'width': -1}]},
    {'items': [{'shelf_id': 'A', 'tag_id': 1, 'grasp_offset': [0, 0]}]},
    {'items': [{'shelf_id': 'A', 'tag_id': 1}] * 21},
])
def test_parse_order_rejects(data):
    with pytest.raises(OrderError):
        parse_order(data, SMAP)


# ---------------------------------------------------------------- web
def _req(url, body=None, token=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method='POST' if body is not None else 'GET')
    req.add_header('Content-Type', 'application/json')
    if token:
        req.add_header('X-AutoCart-Token', token)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_web_order_flow():
    robot = MockRobot(tags={3: (-0.110, -0.42, 0.62)}, items={3: dict(width=0.05)})
    robot.tag_shelf[3] = (1.0, 2.0)
    sm = MissionStateMachine(robot, SMAP)
    reports = []
    ctrl = MissionController(sm, SMAP, reports.append)
    srv = start_server(ctrl, '127.0.0.1', 0, token='t0k')
    base = 'http://127.0.0.1:%d' % srv.server_address[1]
    try:
        code, body = _req(base + '/')
        assert code == 200 and b'AutoCart' in body
        code, body = _req(base + '/api/shelves')
        assert json.loads(body)['shelves'] == ['A']
        assert _req(base + '/api/order', {'items': [{'shelf_id': 'A', 'tag_id': 3}]})[0] == 403
        assert _req(base + '/api/order', {'items': []}, 't0k')[0] == 400
        code, body = _req(base + '/api/order', {'items': [{'shelf_id': 'A', 'tag_id': 3, 'width': 0.05}]}, 't0k')
        assert code == 202, body
        ctrl.join(10)
        assert reports and reports[0]['picked'] == 1
        code, body = _req(base + '/api/status')
        st = json.loads(body)
        assert st['state'] == 'IDLE' and st['last_report']['outcome'] == 'completed'
        assert _req(base + '/api/cancel', {}, 't0k')[0] == 409
        assert _req(base + '/api/resume', {'cliff_override': False}, 't0k')[0] == 200
        assert _req(base + '/nope')[0] == 404
        assert b'cliff_override:true' not in _req(base + '/')[1]      # no sill-override button on the demo page
    finally:
        srv.shutdown()


def test_web_token_rules():
    assert resolve_token('127.0.0.1', '') == ('', False)
    tok, gen = resolve_token('0.0.0.0', '')
    assert gen and len(tok) >= 8
    assert resolve_token('0.0.0.0', 'abc') == ('abc', False)
    with pytest.raises(ValueError):
        start_server(MissionController(MissionStateMachine(MockRobot(), SMAP), SMAP), '0.0.0.0', 0, '')
    srv = start_server(MissionController(MissionStateMachine(MockRobot(), SMAP), SMAP), '127.0.0.1', 0)
    try:
        base = 'http://127.0.0.1:%d' % srv.server_address[1]
        assert _req(base + '/api/resume', {'cliff_override': True})[0] == 403   # never without a token
    finally:
        srv.shutdown()


def test_web_busy_409():
    robot = MockRobot()
    sm = MissionStateMachine(robot, SMAP)
    ctrl = MissionController(sm, SMAP)
    srv = start_server(ctrl, '127.0.0.1', 0)
    base = 'http://127.0.0.1:%d' % srv.server_address[1]
    try:
        sm.try_start(parse_order({'items': [{'shelf_id': 'A', 'tag_id': 1}]}, SMAP))
        code, body = _req(base + '/api/order', {'items': [{'shelf_id': 'A', 'tag_id': 3}]})
        assert code == 409
    finally:
        srv.shutdown()


def test_lidar_corridor_distance_and_levels():
    import math as _m
    from autocart_mission.safety import (HOLD, SLOW, CLEAR, SafetyInputs, SafetyMonitor, SafetyParams,
                                         corridor_distance)
    n = 360
    inc = 2 * _m.pi / n
    ranges = [_m.inf] * n
    # person 1.0 m ahead of the laser (x 0.234) on the centreline, shelf face 0.42 m to the right (outside |y|<=0.25)
    ranges[n // 2] = 1.0                    # angle 0 (angle_min -pi)
    ranges[n // 2 - 90] = 0.42              # angle -pi/2 (robot's right)
    d = corridor_distance(ranges, -_m.pi, inc)
    assert abs(d - (0.234 + 1.0 - 0.245)) < 1e-6
    assert corridor_distance([float('nan')] * n, -_m.pi, inc) == _m.inf
    mon = SafetyMonitor(SafetyParams())
    assert mon.evaluate(SafetyInputs(now=0.0, corridor_distance=1.2)).level == SLOW
    assert mon.evaluate(SafetyInputs(now=1.0, corridor_distance=0.5)).level == HOLD
    assert mon.evaluate(SafetyInputs(now=1.5, corridor_distance=5.0)).level == HOLD        # hold_clear_s
    assert mon.evaluate(SafetyInputs(now=4.0, corridor_distance=5.0)).level == CLEAR
    mon.reset()
    assert mon.evaluate(SafetyInputs(now=5.0, corridor_distance=0.3, manipulating=True)).level == CLEAR


def test_corridor_hold_becomes_slow_near_the_shelf_goal():
    """CR-MECH4: the shelf itself is in the corridor on the approach turn; near the shelf goal the corridor only SLOWs."""
    from autocart_mission.safety import HOLD, SLOW, SafetyInputs, SafetyMonitor
    mon = SafetyMonitor()
    d = mon.evaluate(SafetyInputs(now=0.0, corridor_distance=0.4, near_shelf=True))
    assert d.level == SLOW and 'lidar_corridor_close_at_shelf' in d.reasons
    assert mon.evaluate(SafetyInputs(now=1.0, corridor_distance=0.4, near_shelf=False)).level == HOLD

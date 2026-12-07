"""Bridge side of the elec rev C10 head (HELLO bit5): /head/status -> MoveJoints pan readiness / completion. No ROS."""
import json
import math

from autocart_hw_bridge.head_link import HeadLink


def st(**kw):
    d = dict(ok=True, comm=True, enabled=True, fault='', q=0.5, target=0.5, moving=False, volt=7.0)
    d.update(kw)
    return json.dumps(d)


def test_no_status_fails_fast():
    h = HeadLink(stale_s=1.0)
    ok, why = h.state(10.0)
    assert not ok and 'head_driver down' in why and math.isnan(h.q())
    h.on_status(st(), 10.0)
    assert h.state(10.5)[0]
    assert not h.state(11.2)[0]                                   # stale
    h.on_status('not json', 11.3)
    assert not h.state(11.3)[0]                                   # garbage ignored, still stale


def test_faults_reported():
    h = HeadLink()
    h.on_status(st(ok=False, comm=False), 0.0)
    assert h.state(0.0) == (False, 'head: comm lost')
    h.on_status(st(ok=False, fault='supply 12.0 V outside 6.0..7.6 V'), 0.0)
    assert h.state(0.0) == (False, 'head: supply 12.0 V outside 6.0..7.6 V')
    h.on_status(st(ok=False, enabled=False), 0.0)
    assert h.state(0.0) == (False, 'head: torque off')


def test_reached_within_tolerance_and_still():
    h = HeadLink(tol=0.01)
    h.on_status(st(q=1.005, moving=False), 0.0)
    assert h.reached(1.0, 0.1) and not h.reached(1.02, 0.1)
    h.on_status(st(q=1.0, moving=True), 0.2)
    assert not h.reached(1.0, 0.2) and h.moving(0.2)
    h.on_status(st(q=1.0, ok=False, comm=False), 0.3)
    assert not h.reached(1.0, 0.3) and not h.moving(0.3)

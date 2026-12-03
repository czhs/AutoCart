"""Elevator RECIPE behaviour (sim/reports/elevator.md rev B) against a kinematic base with a sill that can stall it."""
import math

from autocart_mission import robot_api as R
from autocart_mission.elevator import ElevatorCrossing, ElevatorParams


class Base:
    """Unicycle on a fake clock. A 'sill' band along +x stalls the robot on the first `stall_attempts` crossings."""

    def __init__(self, yaw=0.0, stall_attempts=0, sill=(0.80, 0.90)):
        self.t, self.x, self.y, self.yaw = 0.0, 0.0, 0.0, yaw
        self.v = self.w = 0.0
        self.q = {R.ARM: 0.0, R.ELBOW: math.pi}
        self.held = False
        self.mv = 12600.0
        self.corridor = math.inf
        self.stop_reason = ''
        self.sill, self.stall_left = sill, stall_attempts
        self.cmds = []
        self.timeline = []
        self.min_v_on_sill = math.inf
        self.reverse_dist = 0.0

    def now(self):
        return self.t

    def sleep(self, dt):
        end = self.t + dt
        for ev in sorted([e for e in self.timeline if e[0] <= end]):
            self.timeline.remove(ev)
            ev[1](self)
        v = self.v
        if self.sill[0] <= self.x <= self.sill[1]:
            if self.stall_left > 0 and v > 0:
                v = 0.0                                 # wheels spin, no progress (torque/traction limited)
            else:
                self.min_v_on_sill = min(self.min_v_on_sill, v)
        if self.stall_left > 0 and v < 0 and self.x < self.sill[0] - 0.3:
            self.stall_left -= 1                        # backed off: the next try gets over
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        if v < 0:
            self.reverse_dist += -v * dt
        self.t = end

    def base_pose(self):
        return self.x, self.y, self.yaw

    def cmd_vel(self, v, w):
        self.v, self.w = v, w
        self.cmds.append((self.t, v, w))

    def joint_positions(self):
        return dict(self.q)

    def holding(self):
        return self.held

    def battery_mV(self):
        return self.mv

    def corridor_distance(self):
        return self.corridor

    def safety_stop(self):
        return self.stop_reason


def test_enter_skews_minus_10_drives_at_0p30_and_turns_in_the_cab():
    b = Base()
    res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
    assert res.ok, res
    assert res.retries == 0
    # drove 0.85 + 0.56 m along the door normal, at 0.30 m/s, at a -10 deg skew, never stopping on the sill
    drive = [c for c in b.cmds if c[1] > 0]
    assert drive and all(abs(v - 0.30) < 1e-9 for _, v, _ in drive)
    assert b.min_v_on_sill >= 0.29
    assert b.x >= 1.41 - 1e-6
    assert abs(math.degrees(math.atan2(b.y, b.x)) - (-10.0)) < 3.0
    assert abs(abs(b.yaw) - math.pi) < math.radians(3.0)        # turned 180 deg in place
    assert b.cmds[-1][1:] == (0.0, 0.0)
    assert b.reverse_dist == 0.0


def test_exit_skews_plus_10_and_stops_at_the_exit_goal():
    b = Base(yaw=0.0)
    res = ElevatorCrossing(b).run('exit', door_yaw=0.0)
    assert res.ok, res
    assert b.x >= 0.56 + 0.45 - 1e-6 and b.x < 0.56 + 0.45 + 0.05
    assert abs(math.degrees(b.yaw) - 10.0) < 3.0


def test_stuck_on_the_sill_backs_off_0p55_at_0p15_and_retries():
    b = Base(stall_attempts=1)
    res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
    assert res.ok and res.retries == 1, res
    rev = [c for c in b.cmds if c[1] < 0]
    assert rev and all(abs(v + 0.15) < 1e-9 for _, v, _ in rev)     # the one scripted reverse, at 0.15 m/s
    assert 0.55 <= b.reverse_dist < 0.62


def test_stuck_three_times_gives_up_and_stops():
    b = Base(stall_attempts=99)
    res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
    assert not res.ok and 'stuck after 2 retries' in res.reason, res
    assert b.cmds[-1][1:] == (0.0, 0.0)


def test_preconditions_battery_elbow_arm_item():
    for setup, why in ((lambda b: setattr(b, 'mv', 11900.0), 'battery'),
                       (lambda b: b.q.update({R.ELBOW: 0.0}), 'elbow'),
                       (lambda b: b.q.update({R.ARM: 0.1}), 'arm'),
                       (lambda b: setattr(b, 'held', True), 'item')):
        b = Base()
        setup(b)
        res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
        assert not res.ok and why in res.reason, (why, res)
        assert not any(v != 0.0 for _, v, _ in b.cmds)


def test_person_in_the_door_holds_then_continues_and_estop_aborts():
    b = Base()
    b.timeline.append((2.0, lambda r: setattr(r, 'corridor', 0.2)))
    b.timeline.append((5.0, lambda r: setattr(r, 'corridor', math.inf)))
    res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
    assert res.ok and res.holds == 1, res
    b = Base()
    b.timeline.append((2.0, lambda r: setattr(r, 'stop_reason', 'estop')))
    res = ElevatorCrossing(b).run('enter', door_yaw=0.0)
    assert not res.ok and 'estop' in res.reason
    assert b.cmds[-1][1:] == (0.0, 0.0)


def test_params_from_mission_yaml_dict():
    p = ElevatorParams.from_dict({'speed': 0.3, 'max_retries': 2.0, 'skew_in_deg': -10.0, 'unknown': 1})
    assert int(p.max_retries) == 2 and p.speed == 0.3

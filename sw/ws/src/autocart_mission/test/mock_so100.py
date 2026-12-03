"""MockRobot with the SO-100 module: stage + lift from the base mock, six SO-100 joints, a gripper that closes on an item
only when the TCP (real kinematics) is at the item, a basket that counts released items, and the module invariants."""
import math

from autocart_mission import robot_api as R

from mock_robot import MockRobot

from autocart_so100.constants_gen import STOW_Q as STOW
from autocart_so100.kinematics import So100Kinematics

K = So100Kinematics()


class MockSo100(MockRobot):
    def __init__(self, items=None, shift=0.0, **kw):
        """items: tag_id -> dict(depth, x (item centre base x), board_top, size (w, d, h), mass) at its shelf; the lip
        tag is at (x, -(0.420 + shift), board_top - 0.03)."""
        self.so_items = items or {}
        tags = {t: (it.get('x', -0.110), -(0.420 + shift), it['board_top'] - 0.030) for t, it in self.so_items.items()}
        super().__init__(tags=tags, items={})
        for j, v in zip(R.SO100_JOINTS, STOW):
            self.q[j] = v
        self.so_enabled = False
        self.so_enable_ok = True
        self.so_fault = ''                           # latched driver fault (cleared by so100_enable(True))
        self.module = None                           # fitted_module(): None = unknown (no check)
        self.basket = []
        self.dropped = []
        self.so_calls = []
        self.shift = shift

    def set_shift(self, s):
        self.shift = s
        for t, it in self.so_items.items():
            x, _, z = self.tags[t]
            self.tags[t] = (x, -(0.420 + s), z)

    # ---------------- helpers
    def q5(self):
        return [self.q[j] for j in R.SO100_ARM]

    def seated(self):
        return all(abs(self.q[j] - STOW[k]) <= 0.08 for k, j in enumerate(R.SO100_ARM))

    def tcp(self):
        p, _, _ = K.tcp_world(self.q5(), 1000.0 * self.q[R.ARM], 1000.0 * self.q[R.LIFT])
        return p          # CAD mm

    def item_cad(self, tag):
        it = self.so_items[tag]
        x = it.get('x', -0.110) - self.base_x
        return (1000.0 * (0.420 + self.shift + it['depth']), 1000.0 * x, 1000.0 * it['board_top'])

    # ---------------- SO-100 API
    def so100_enable(self, on):
        self._record('so100_enable', on)
        if on and (not self.so_enable_ok or self._blocked()):
            return False, 'gate closed'
        if on:
            self.so_fault = ''
        self.so_enabled = bool(on)
        return True, 'ok'

    def so100_status(self):
        return dict(enabled=self.so_enabled, seated=self.seated(), holding=self.held is not None, fault=self.so_fault)

    def fitted_module(self):
        return self.module

    def overload(self, joint='shoulder_lift'):
        """Driver R3 trip (load_trip_action freeze): frozen in place, torque ON, fault latched."""
        self.so_fault = 'OVERLOAD %s (load 80 %%, model 20 %%)' % joint
        return R.MotionResult(R.OVERLOAD, '10 ' + self.so_fault, {'_index': 2})

    def move_so100(self, joint_names, points, timeout, interrupt, label=''):
        self._record('so100', (tuple(joint_names), len(points), label))
        self.so_calls.append((label, len(points), dict(self.q)))
        o = self._hook('so100')
        if o is not None:
            return o
        if interrupt.is_set():
            return R.MotionResult(R.INTERRUPTED, 'interrupt', {'_index': -1})
        if self._blocked() or not self.so_enabled:
            return R.MotionResult(R.ESTOP if self.estop else R.FAILED, 'not enabled', {'_index': -1})
        if self.so_fault:
            return R.MotionResult(R.FAILED, '8 fault latched: %s' % self.so_fault, {'_index': -1})
        if self.location == 'moving':
            self.violations.append('SO-100 moved while driving')
        code = R.OK
        for k, p in enumerate(points):
            prev = {j: self.q[j] for j in joint_names}
            dur = max(abs(v - prev[j]) for j, v in zip(joint_names, p)) / 1.2 + 0.02
            self._advance(dur)
            if interrupt.is_set() or self._blocked():
                return R.MotionResult(R.ESTOP if self.estop else R.INTERRUPTED, 'stopped', {'_index': k - 1})
            for j, v in zip(joint_names, p):
                if j == R.SO100_GRIP:
                    code = self._jaw(v)
                else:
                    self.q[j] = v
            if self.held is not None and R.SO100_GRIP not in joint_names:
                pass
        pos = {j: self.q[j] for j in joint_names}
        pos['_index'] = len(points) - 1
        return R.MotionResult(code, '', pos)

    def _jaw(self, target):
        cur = self.q[R.SO100_GRIP]
        if target < cur - 1e-3:                       # closing
            p = self.tcp()
            for tag, it in self.so_items.items():
                if self.location != self.tag_shelf.get(tag) or tag in self.basket or tag in self.dropped:
                    continue
                c = self.item_cad(tag)
                h = it.get('size', (0.066, 0.066, 0.12))[2] * 1000.0
                ok_xy = math.hypot(p[0] - c[0], p[1] - c[1]) < 15.0
                ok_z = c[2] + 30.0 <= p[2] <= c[2] + h
                if ok_xy and ok_z and it.get('grip', True):
                    self.q[R.SO100_GRIP] = 0.6
                    self.held = tag
                    it.setdefault('picked_at', p.tolist())
                    return R.CONTACT
            self.q[R.SO100_GRIP] = 0.0                # closed stop
            return R.CONTACT
        self.q[R.SO100_GRIP] = target
        if target > 0.9 and self.held is not None:    # release
            p = self.tcp()
            if 85.0 <= p[0] <= 325.0 and -200.0 <= p[1] - 0.0 <= -30.0 and p[2] < 400.0:
                self.basket.append(self.held)
            else:
                self.dropped.append(self.held)
                self.violations.append('item released outside the basket at %s' % p.round(1).tolist())
            self.held = None
        return R.OK

    # ---------------- module invariants on the stage / lift / base
    def move_joints(self, targets, timeout, interrupt, speed_fraction=1.0):
        if R.LIFT in targets and abs(targets[R.LIFT] - self.q[R.LIFT]) > 0.002 and self.q[R.ARM] > 0.151:
            self.violations.append('lift moved with the stage at %.3f' % self.q[R.ARM])
        if R.ARM in targets and abs(targets[R.ARM] - self.q[R.ARM]) > 0.002 and self.seated() is False and \
                self.q[R.ARM] < 0.001 and targets[R.ARM] < 0.001:
            pass
        return super().move_joints(targets, timeout, interrupt, speed_fraction)

    def navigate(self, pose, timeout, interrupt):
        if not self.seated():
            self.violations.append('navigate with the SO-100 off its rest')
        return super().navigate(pose, timeout, interrupt)

    def nudge_base(self, dx, timeout, interrupt):
        if not self.seated():
            self.violations.append('nudge with the SO-100 off its rest')
        return super().nudge_base(dx, timeout, interrupt)

    def press_estop(self):
        super().press_estop()                        # elec rev C8: the SO-100 bus stays powered: torque on, pose held

    def operator_seats_arm(self):
        self.so_enabled = False                      # torque off (/so100/enable false) to move it by hand
        for j, v in zip(R.SO100_JOINTS, STOW):
            self.q[j] = v
        if self.held is not None:                    # the operator takes the item out of the jaws
            self.dropped.append(self.held)
            self.held = None

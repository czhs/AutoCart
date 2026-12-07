"""Elec rev C10 (HELLO bit5 FEAT_PAN_EXTERNAL): the bridge's view of the head_driver (autocart_so100) for head_pan_joint
MoveJoints goals. Commands go out on /head/pan_cmd (Float64); position / health come from /head/status (JSON). No ROS."""
import json
import math


class HeadLink:
    def __init__(self, stale_s=1.0, tol=0.01):
        self.stale_s, self.tol = stale_s, tol
        self.t = None
        self.d = {}

    def on_status(self, text, now):
        try:
            d = json.loads(text)
        except ValueError:
            return
        if isinstance(d, dict):
            self.d, self.t = d, now

    def q(self):
        q = self.d.get('q')
        return float(q) if isinstance(q, (int, float)) else float('nan')

    def state(self, now):
        """-> (ok, why). Not ok = no fresh status, comm lost, torque off or supply fault: pan goals fail fast."""
        if self.t is None or now - self.t > self.stale_s:
            return False, 'head: no /head/status (head_driver down?)'
        if not self.d.get('ok') or not math.isfinite(self.q()):
            return False, 'head: %s' % (self.d.get('fault') or ('comm lost' if not self.d.get('comm') else 'torque off'))
        return True, ''

    def moving(self, now):
        return self.state(now)[0] and bool(self.d.get('moving'))

    def reached(self, target, now):
        return self.state(now)[0] and abs(self.q() - target) <= self.tol + 1e-6 and not self.d.get('moving')

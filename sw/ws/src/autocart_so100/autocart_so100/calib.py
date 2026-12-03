"""SO-100 calibration file (so100_calib.json): raw servo ticks <-> URDF joint angles.

Runtime mapping (B_final elec_sw.md 6.2):   q_urdf = q_A + sign * (raw - raw_A) * 2 pi / 4096
The jig step (calibrate.py) records pose A (arm seated on the deck rest, q_A = the rest/stow pose) and pose B (upper arm,
forearm and gripper horizontal along +X with a phone inclinometer, pan square to the spine; q_B from the kinematics), then
stores raw_A, q_A, sign and the scale check per joint. Redo it after every `lerobot-calibrate` (it rewrites Homing_Offset).
"""
import json
import math
import os
from dataclasses import asdict, dataclass, field

from .kinematics import JOINTS
from .sts import STEPS

TWO_PI = 2.0 * math.pi


@dataclass
class JointCal:
    id: int
    raw_A: float = 2048.0
    q_A: float = 0.0
    sign: int = 1
    raw_min: int = 0               # servo raw range the joint may be commanded in (LeRobot range, or the full turn)
    raw_max: int = 4095
    scale_err_deg: float = None    # |raw_B - raw_A| * 2pi/4096 vs |q_B - q_A| (accept within 2 deg)

    def to_q(self, raw):
        return self.q_A + self.sign * (float(raw) - self.raw_A) * TWO_PI / STEPS

    def to_raw(self, q):
        raw = self.raw_A + self.sign * (float(q) - self.q_A) * STEPS / TWO_PI
        return int(round(min(max(raw, self.raw_min), self.raw_max)))

    def raw_in_range(self, q):
        raw = self.raw_A + self.sign * (float(q) - self.q_A) * STEPS / TWO_PI
        return self.raw_min - 0.5 <= raw <= self.raw_max + 0.5


@dataclass
class Calibration:
    joints: dict = field(default_factory=dict)        # joint name -> JointCal
    calibrated: bool = False                          # False = template: the driver refuses to enable on hardware
    date: str = ''
    note: str = ''
    jig: dict = field(default_factory=dict)           # recorded raw poses, q_A / q_B, operator, ruler check
    lerobot_range: dict = field(default_factory=dict)

    @staticmethod
    def template(ids=None, q_stow=None):
        if q_stow is None:
            from .constants_gen import STOW_Q as q_stow
        ids = ids or {n: i + 1 for i, n in enumerate(JOINTS)}
        return Calibration({n: JointCal(ids[n], 2048.0, float(q_stow[k]), 1) for k, n in enumerate(JOINTS)}, False,
                           '', 'TEMPLATE: run so100_calibrate (jig step) before enabling the real arm')

    @staticmethod
    def load(path):
        with open(path) as f:
            d = json.load(f)
        joints = {n: JointCal(**v) for n, v in d['joints'].items()}
        missing = set(JOINTS) - set(joints)
        if missing:
            raise ValueError('calibration %s misses joints %s' % (path, sorted(missing)))
        for n, j in joints.items():
            if j.sign not in (1, -1):
                raise ValueError('calibration %s: %s sign must be +-1' % (path, n))
        return Calibration(joints, bool(d.get('calibrated', False)), d.get('date', ''), d.get('note', ''),
                           d.get('jig', {}), d.get('lerobot_range', {}))

    def save(self, path):
        d = asdict(self)
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(d, f, indent=1)
        os.replace(tmp, path)

    def ids(self):
        return {n: self.joints[n].id for n in JOINTS}

    def id_to_joint(self):
        return {self.joints[n].id: n for n in JOINTS}


def solve_jig(raw_A, raw_B, q_A, q_B, ids, tol_deg=2.0, gripper_open_sign_only=True):
    """raw_A/raw_B/q_A/q_B: {joint: value}. Returns (Calibration, report rows). The gripper has no known q_B: its sign is
    the direction raw moves when the jaw OPENS (pose B = jaw held open), and q_A = 0 (jaw closed on the rest)."""
    cal = Calibration.template(ids)
    rows = []
    ok = True
    for n in JOINTS:
        dr = float(raw_B[n]) - float(raw_A[n])
        if n == 'gripper' and gripper_open_sign_only:
            sign = 1 if dr >= 0 else -1
            cal.joints[n] = JointCal(ids[n], float(raw_A[n]), float(q_A[n]), sign)
            rows.append(dict(joint=n, raw_A=raw_A[n], raw_B=raw_B[n], sign=sign, scale_err_deg=None, ok=abs(dr) > 100))
            ok &= abs(dr) > 100
            continue
        dq = float(q_B[n]) - float(q_A[n])
        if abs(dq) < math.radians(10):
            sign = 1                                   # pose B does not move this joint: keep +1, no scale check
            err = None
            good = abs(dr) * TWO_PI / STEPS < math.radians(tol_deg)
        else:
            sign = 1 if dr * dq > 0 else -1
            err = math.degrees(abs(abs(dr) * TWO_PI / STEPS - abs(dq)))
            good = err <= tol_deg
        cal.joints[n] = JointCal(ids[n], float(raw_A[n]), float(q_A[n]), sign, scale_err_deg=err)
        rows.append(dict(joint=n, raw_A=raw_A[n], raw_B=raw_B[n], sign=sign, scale_err_deg=err, ok=good))
        ok &= good
    cal.calibrated = ok
    return cal, rows

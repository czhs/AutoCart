"""Diff-drive odometry with integrated-delta heading (CONTRACT 2.7). Pure Python."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DiffOdometry:
    # Plausibility guard (the single reset/outage rule): a tick longer than MAX_DT or a step larger than
    # MAX_STEP counts re-seeds instead of integrating. Physical max is ~215 counts per 20 ms tick at 8 rad/s.
    MAX_DT = 0.2
    MAX_STEP = 2000

    def __init__(self, wheel_radius=0.045, track=0.380, counts_per_rev=8384.0, yaw_source='imu',
                 imu_yaw_sign=1.0):
        self.r, self.track, self.cpr = wheel_radius, track, counts_per_rev
        self.yaw_source = yaw_source
        self.imu_yaw_sign = imu_yaw_sign
        self.reset()

    def reset(self):
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.wl = self.wr = 0.0     # wheel angular velocities (rad/s) over the last integrated tick
        self.reseeds = 0
        self.prev = None            # (t_s, enc_l, enc_r, yaw_rad or None)
        self.imu_trusted = True
        self.imu_bad_since = None
        self.imu_good_since = None
        self.using_imu = False

    def wheel_angle(self, counts):
        return counts * 2.0 * math.pi / self.cpr

    def update(self, t_s, enc_l, enc_r, yaw_deg, imu_ok):
        """t_s: ESP time in seconds (unwrapped). yaw_deg: RVC yaw (ROS sense after imu_yaw_sign).
        Returns True if the pose advanced."""
        yaw = math.radians(yaw_deg) * self.imu_yaw_sign if yaw_deg is not None else None
        # IMU trust state machine: untrusted after 100 ms of imu_ok false, trusted again after 1 s true
        if imu_ok:
            self.imu_bad_since = None
            if self.imu_good_since is None:
                self.imu_good_since = t_s
            if not self.imu_trusted and t_s - self.imu_good_since >= 1.0:
                self.imu_trusted = True
        else:
            self.imu_good_since = None
            if self.imu_bad_since is None:
                self.imu_bad_since = t_s
            if t_s - self.imu_bad_since >= 0.1:
                self.imu_trusted = False
        if self.prev is None:
            self.prev = (t_s, enc_l, enc_r, yaw if imu_ok else None)
            self.v = self.w = self.wl = self.wr = 0.0
            return False
        pt, pl, pr, pyaw = self.prev
        dt = t_s - pt
        self.prev = (t_s, enc_l, enc_r, yaw if imu_ok else None)
        if dt <= 0 or dt > self.MAX_DT or abs(enc_l - pl) > self.MAX_STEP or abs(enc_r - pr) > self.MAX_STEP:
            # outage or ESP reset (counters restarted): re-seed, never integrate a jump
            self.v = self.w = self.wl = self.wr = 0.0
            if dt != 0:
                self.reseeds += 1
            return False
        self.wl = self.wheel_angle(enc_l - pl) / dt
        self.wr = self.wheel_angle(enc_r - pr) / dt
        dl = self.wheel_angle(enc_l - pl) * self.r
        dr = self.wheel_angle(enc_r - pr) * self.r
        ds = 0.5 * (dl + dr)
        dth_wheel = (dr - dl) / self.track
        dth = dth_wheel
        self.using_imu = False
        if self.yaw_source == 'imu' and self.imu_trusted and imu_ok and yaw is not None and pyaw is not None:
            d = wrap(yaw - pyaw)
            if abs(d) <= math.radians(10.0):
                dth = d
                self.using_imu = True
        mid = self.th + 0.5 * dth
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.th = wrap(self.th + dth)
        self.v = ds / dt
        self.w = dth / dt
        return True

"""ROS-free perception logic (unit-tested in test/test_core.py). Nodes are thin wrappers around these functions.

Conventions: metres, radians. Optical frames: z forward, x right, y down. 4x4 homogeneous matrices are numpy arrays.
"""
import math

import numpy as np

# ----------------------------------------------------------------------------------------------------------- math


def quat_from_matrix(R):
    """3x3 rotation -> (x, y, z, w)."""
    R = np.asarray(R, dtype=float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return tuple(q / np.linalg.norm(q))


def matrix_from_quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
                              math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def make_T(R=None, t=(0, 0, 0)):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def T_from_xyzrpy(v):
    x, y, z, r, p, yw = (list(v) + [0.0] * 6)[:6]
    return make_T(rpy_matrix(r, p, yw), (x, y, z))


def T_to_pose(T):
    """4x4 -> [x, y, z, qx, qy, qz, qw]."""
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3])] + [float(v) for v in quat_from_matrix(T[:3, :3])]


def pose_to_T(p):
    return make_T(matrix_from_quat(p[3:7]), p[0:3])


# ------------------------------------------------------------------------------------------------------- AprilTags

class TagDetector:
    """AprilTag detection + PnP with OpenCV's aruco module (DICT_APRILTAG_36h11). Works with OpenCV 4.5 (Ubuntu 22.04
    python3-opencv, old aruco API) and >= 4.7 (ArucoDetector)."""

    FAMILIES = {'36h11': 'DICT_APRILTAG_36h11', '25h9': 'DICT_APRILTAG_25h9', '16h5': 'DICT_APRILTAG_16h5'}

    def __init__(self, family='36h11'):
        import cv2
        self.cv2 = cv2
        aruco = cv2.aruco
        dict_id = getattr(aruco, self.FAMILIES[family])
        self.dictionary = (aruco.getPredefinedDictionary(dict_id) if hasattr(aruco, 'getPredefinedDictionary')
                           else aruco.Dictionary_get(dict_id))
        if hasattr(aruco, 'ArucoDetector'):
            p = aruco.DetectorParameters()
            p.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self._det = aruco.ArucoDetector(self.dictionary, p)
            self._detect = lambda g: self._det.detectMarkers(g)
        else:
            p = aruco.DetectorParameters_create()
            p.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self._detect = lambda g: aruco.detectMarkers(g, self.dictionary, parameters=p)

    def detect(self, gray):
        """-> list of (id, corners[4x2] float) in image pixels, corner order TL, TR, BR, BL of the tag."""
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return []
        return [(int(i), np.asarray(c, dtype=float).reshape(4, 2)) for i, c in zip(ids.flatten(), corners)]

    def solve(self, corners, size, K, D):
        """Tag pose in the camera optical frame (4x4). Tag frame: origin at the centre, x right, y up, z out of the
        tag towards the camera (apriltag_ros convention). Returns (T, reprojection_error_px)."""
        cv2 = self.cv2
        s = size / 2.0
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
        img = np.asarray(corners, dtype=np.float64).reshape(4, 1, 2)
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        D = np.asarray(D, dtype=np.float64).reshape(-1) if D is not None and len(D) else np.zeros(5)
        flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=flag)
        if not ok:
            return None, float('inf')
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img.reshape(4, 2)) ** 2, axis=1))))
        R, _ = cv2.Rodrigues(rvec)
        return make_T(R, tvec.reshape(3)), err


def is_placeholder_camera_info(D):
    """The shipped head_camera_info.yaml has D = all zeros: a real calibration never does. -> True = uncalibrated."""
    d = np.asarray(D if D is not None else [], dtype=float).reshape(-1)
    return d.size == 0 or bool(np.all(np.abs(d) < 1e-12))


def facing_frame(p, normal, up=(0.0, 0.0, 1.0)):
    """4x4 tag/shelf frame at position p whose z axis is the horizontal outward `normal` (towards the viewer), y is up
    and x is to the viewer's right (apriltag convention). Used instead of the PnP orientation, which flips on small
    oblique tags (single-solution IPPE): shelf yaw comes from the map / the parking pose, only the POSITION is measured."""
    u = np.asarray(up, dtype=float)
    n = np.asarray(normal, dtype=float)
    n = n - u * float(n @ u)                       # make it horizontal
    nn = np.linalg.norm(n)
    if nn < 1e-9:
        raise ValueError('normal is vertical')
    n = n / nn
    x = np.cross(u, n)
    return make_T(np.column_stack([x, u, n]), p)


class TargetTable:
    """config/targets.yaml. Two kinds of entries:
      shelf: a PHYSICAL 80-100 mm tag on the shelf front.  {id, name, kind: shelf, size (m, black square edge),
             normal_yaw_map (optional, rad: yaw of the shelf front's outward normal in the map frame)}
      slot:  a VIRTUAL target with no tag of its own: a fixed offset from a shelf tag. {id, name, kind: slot, ref
             (shelf tag id), offset: [right, up, out] (m) in the shelf-tag frame (x right as seen facing the shelf,
             y up, z out of the shelf; an item centre behind the front face has out < 0)}
      item:  a PHYSICAL tag on an item (discouraged: >= 50 mm, flat face only). {id, name, kind: item, size, offset}
    Unknown ids are ignored (their size, hence their range, would be a guess)."""

    def __init__(self, entries, default_size=0.08):
        self.default_size = float(default_size)
        self.by_id = {}
        self.slots_by_ref = {}
        for e in entries or []:
            e = dict(e)
            e['id'] = int(e['id'])
            e.setdefault('name', 'tag%d' % e['id'])
            e.setdefault('kind', 'shelf')
            e.setdefault('size', self.default_size)
            e['offset'] = [float(v) for v in (list(e.get('offset') or []) + [0.0] * 3)[:3]]
            self.by_id[e['id']] = e
            if e['kind'] == 'slot':
                self.slots_by_ref.setdefault(int(e['ref']), []).append(e)

    def lookup(self, tag_id):
        e = self.by_id.get(int(tag_id))
        return e if e is not None and e['kind'] != 'slot' else None

    def targets_for(self, tag_id, T_out_tag):
        """Physical tag -> [(entry, T_out_target)] for the tag itself and every slot that references it."""
        e = self.lookup(tag_id)
        if e is None:
            return []
        out = [(e, T_out_tag @ make_T(None, e['offset']))]
        for s in self.slots_by_ref.get(e['id'], []):
            out.append((s, T_out_tag @ make_T(None, s['offset'])))
        return out


class PositionFilter:
    """Per-key position averaging over the last `max_n` samples within `window_s`: the median, then the mean of the
    samples within `reject_m` of it; None until `min_n` inliers. reset() when the camera moves (head pan)."""

    def __init__(self, max_n=5, min_n=3, window_s=1.0, reject_m=0.02):
        self.max_n, self.min_n, self.window_s, self.reject_m = max_n, min_n, window_s, reject_m
        self.buf = {}

    def reset(self):
        self.buf = {}

    def add(self, key, t, p):
        b = [(tt, q) for tt, q in self.buf.get(key, []) if t - tt <= self.window_s] + [(t, np.asarray(p, float))]
        self.buf[key] = b[-self.max_n:]
        return self.get(key, t)

    def get(self, key, t):
        b = [q for tt, q in self.buf.get(key, []) if t - tt <= self.window_s]
        if len(b) < self.min_n:
            return None
        P = np.array(b)
        med = np.median(P, axis=0)
        ok = np.linalg.norm(P - med, axis=1) <= self.reject_m
        if ok.sum() < self.min_n:
            return None
        return P[ok].mean(axis=0)


# ------------------------------------------------------------------------------------- VL53L5CX final alignment

def tof_points(depth, fov_deg=45.0, flip_x=False, flip_y=False):
    """8x8 (or 4x4) zone ranges (m, NaN invalid) -> Nx3 points in the sensor optical frame + the boolean valid mask.
    Each zone's range is treated as depth along the optical axis (VL53L5CX reports per-zone distance)."""
    d = np.asarray(depth, dtype=float)
    n = d.shape[0]
    step = math.radians(fov_deg) / n
    ang = (np.arange(n) - (n - 1) / 2.0) * step
    ax = np.tan(ang)[None, :].repeat(n, 0)          # column -> x (right)
    ay = np.tan(ang)[:, None].repeat(n, 1)          # row -> y (down)
    if flip_x:
        ax = -ax
    if flip_y:
        ay = -ay
    valid = np.isfinite(d) & (d > 0.01)
    pts = np.stack([ax * d, ay * d, d], axis=-1)
    return pts, valid


def tof_align(depth, fov_deg=45.0, near_band=0.03, min_zones=3, flip_x=False, flip_y=False, sensor_to_tcp=0.040):
    """Final grasp alignment from the gripper VL53L5CX.

    The nearest surface cluster (zones within `near_band` of the closest valid zone) is the target. Returns a dict with
    errors in the gripper_tcp frame (x = approach, y = left, z = up; CONTRACT 2.4: optical z = tcp x, optical x = -tcp y,
    optical y = -tcp z; the sensor sits `sensor_to_tcp` behind the TCP):
      forward  distance still to travel from the TCP to the target face (m)
      lateral  target-centroid offset to the left (+) / right (-) (m)
      vertical target-centroid offset up (+) / down (-) (m)
      yaw, pitch  surface-normal angles relative to the approach axis (rad; 0 = face square to the gripper)
    """
    pts, valid = tof_points(depth, fov_deg, flip_x, flip_y)
    out = {'valid': False, 'n_valid': int(valid.sum()), 'n_near': 0}
    if valid.sum() < min_zones:
        return out
    zmin = float(np.min(pts[..., 2][valid]))
    near = valid & (pts[..., 2] <= zmin + near_band)
    P = pts[near]
    out['n_near'] = int(len(P))
    if len(P) < min_zones:
        return out
    c = P.mean(axis=0)
    yaw = pitch = 0.0
    if len(P) >= 4:
        # plane z = a x + b y + c0 (least squares); normal ~ (-a, -b, 1)
        A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
        sol, *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
        a, b = sol[0], sol[1]
        if np.ptp(P[:, 0]) > 1e-3:
            yaw = math.atan(a)
        if np.ptp(P[:, 1]) > 1e-3:
            pitch = math.atan(b)
    out.update(valid=True, range=float(np.median(P[:, 2])), forward=float(np.median(P[:, 2]) - sensor_to_tcp),
               lateral=float(-c[0]), vertical=float(-c[1]), yaw=float(yaw), pitch=float(pitch),
               centroid_optical=[float(v) for v in c])
    return out


# ------------------------------------------------------------------------------------- cliff / drop-off guard

class CliffMonitor:
    """Mirrors the firmware cliff policy (CONTRACT 1.5/1.6, electrical_design.md): CLIFF after a drop > `drop` below the
    calibrated floor reading on `n_consec` consecutive valid samples; STALE after `stale_s` without a valid sample (a
    real drop often returns no echo at all). Clears after `n_clear` consecutive good samples. The firmware is the
    primary safety; this is the ROS-side second layer that also cancels Nav2."""

    def __init__(self, floor=0.067, drop=0.080, n_consec=3, n_clear=5, stale_s=0.15):
        self.floor, self.drop, self.n_consec, self.n_clear, self.stale_s = floor, drop, n_consec, n_clear, stale_s
        self.bad = 0
        self.good = 0
        self.last_valid_t = None
        self.first_t = None     # time of the first message (valid or not); no verdict before any message arrives
        self.state = 'ok'
        self.cliff_since = None

    def update(self, rng, t):
        if self.first_t is None:
            self.first_t = t
        valid = rng is not None and math.isfinite(rng) and rng > 0.0
        if valid:
            self.last_valid_t = t
            if rng > self.floor + self.drop:
                self.bad += 1
                self.good = 0
            else:
                self.good += 1
                self.bad = 0
            if self.bad >= self.n_consec:
                if self.state != 'cliff':
                    self.cliff_since = t
                self.state = 'cliff'
            elif self.state != 'ok' and self.good >= self.n_clear:
                self.state = 'ok'
        return self.check(t)

    def check(self, t):
        if self.first_t is None:
            return self.state
        ref = self.last_valid_t if self.last_valid_t is not None else self.first_t
        if t - ref > self.stale_s:
            if self.state == 'ok':
                self.good = 0
            self.state = 'stale' if self.state != 'cliff' else 'cliff'
        return self.state

    @property
    def hazard(self):
        return self.state != 'ok'

    def confirmed_cliff(self, t, debounce_s=0.5):
        """True only for a real CLIFF (not STALE: one I2C glitch must not kill the mission) held >= debounce_s."""
        return self.state == 'cliff' and self.cliff_since is not None and t - self.cliff_since >= debounce_s


# ------------------------------------------------------------------------------------------- speed governor

NO_LIMIT = 0.0  # nav2_msgs/SpeedLimit: 0 = no limit


class SpeedGovernor:
    """Speed-limit zones -> one absolute limit (m/s) for Nav2's controller_server (/speed_limit).
    Sources: lift height / arm reach (tip-over: crawl unless stowed and low) and, optionally, people positions from any
    detector (none in the demo baseline; the YOLO hook is parked)."""

    HOLD_V = 0.01           # 'stop' through /speed_limit (0.0 would mean "no limit" to Nav2)

    def __init__(self, people_zones=((1.0, 0.10), (2.0, 0.20)), hold_s=2.0, lift_crawl_z=0.45, lift_crawl_v=0.10,
                 arm_crawl_reach=0.02, corridor_slow=1.5, corridor_hold=0.6, corridor_slow_v=0.14):
        self.people_zones = sorted([tuple(z) for z in people_zones])
        self.hold_s, self.lift_crawl_z, self.lift_crawl_v = hold_s, lift_crawl_z, lift_crawl_v
        self.arm_crawl_reach = arm_crawl_reach
        self.people = []        # (t, distance)
        # lidar corridor ahead of the bumper (PRIMARY person rule, no detector needed; e2e scenario 2c). For Nav2 goals
        # sent without the mission (RViz / teleop-free driving); the mission applies the same rule itself.
        self.corridor_slow, self.corridor_hold, self.corridor_slow_v = corridor_slow, corridor_hold, corridor_slow_v
        self.corridor = []      # (t, distance from the bumper)
        self.lift_z = None
        self.arm_reach = None

    def add_people(self, t, distances):
        self.people = [(tt, d) for tt, d in self.people if t - tt <= self.hold_s] + [(t, float(d)) for d in distances]

    def add_corridor(self, t, distance):
        self.corridor = [(tt, d) for tt, d in self.corridor if t - tt <= self.hold_s] + [(t, float(distance))]

    def set_lift(self, z):
        self.lift_z = z

    def set_arm(self, reach):
        self.arm_reach = reach

    def compute(self, t):
        """-> (limit m/s or NO_LIMIT, list of reasons)."""
        lim, why = float('inf'), []
        recent = [d for tt, d in self.people if t - tt <= self.hold_s]
        if recent:
            dmin = min(recent)
            for r, v in self.people_zones:
                if dmin <= r:
                    lim = min(lim, v)
                    why.append('person %.1f m' % dmin)
                    break
        near = [d for tt, d in self.corridor if t - tt <= self.hold_s]
        if near and min(near) < self.corridor_hold:
            lim = min(lim, self.HOLD_V)
            why.append('lidar corridor %.2f m: hold' % min(near))
        elif near and min(near) < self.corridor_slow:
            lim = min(lim, self.corridor_slow_v)
            why.append('lidar corridor %.2f m' % min(near))
        if self.lift_z is not None and self.lift_z > self.lift_crawl_z:
            lim = min(lim, self.lift_crawl_v)
            why.append('lift %.2f m' % self.lift_z)
        if self.arm_reach is not None and self.arm_reach > self.arm_crawl_reach:
            lim = min(lim, self.lift_crawl_v)
            why.append('arm out %.2f m' % self.arm_reach)
        return (NO_LIMIT if lim == float('inf') else lim), why


def corridor_distance(ranges, angle_min, angle_increment, laser_xy=(0.234, 0.0), laser_yaw=0.0, front_x=0.245,
                      half_width=0.25, range_min=0.05, range_max=12.0):
    """Nearest lidar return in the drive corridor ahead (x > front_x, |y| <= half_width in base_footprint), as a
    distance from the bumper; inf when clear. Same rule as autocart_mission.safety.corridor_distance."""
    best = math.inf
    a = angle_min + laser_yaw
    for r in ranges:
        if r is not None and math.isfinite(r) and range_min <= r <= range_max:
            x = laser_xy[0] + r * math.cos(a)
            y = laser_xy[1] + r * math.sin(a)
            if x > front_x and abs(y) <= half_width:
                best = min(best, x - front_x)
        a += angle_increment
    return best


# ----------------------------------------------------------------------------------------------- scan stub

def raycast_room(px, py, yaw, n=360, room=(-2.0, 6.0, -2.5, 2.5), boxes=(), rmax=12.0):
    """Ranges (n beams, angle_min = -pi) from (px, py, yaw) inside an axis-aligned room [xmin, xmax, ymin, ymax] with
    axis-aligned box obstacles [(xmin, xmax, ymin, ymax), ...]. Used by the scan_stub bench node only."""
    ang = -math.pi + np.arange(n) * (2 * math.pi / n) + yaw
    dx, dy = np.cos(ang), np.sin(ang)
    out = np.full(n, rmax)
    xmin, xmax, ymin, ymax = room
    with np.errstate(divide='ignore', invalid='ignore'):
        for wall, comp, d in ((xmin, px, dx), (xmax, px, dx), (ymin, py, dy), (ymax, py, dy)):
            t = (wall - comp) / d
            t[(t <= 0) | ~np.isfinite(t)] = np.inf
            out = np.minimum(out, t)
        for bx0, bx1, by0, by1 in boxes:
            tx0, tx1 = (bx0 - px) / dx, (bx1 - px) / dx
            ty0, ty1 = (by0 - py) / dy, (by1 - py) / dy
            tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
            tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
            hit = (tmax >= tmin) & (tmin > 0) & np.isfinite(tmin)
            out = np.where(hit, np.minimum(out, tmin), out)
    return out

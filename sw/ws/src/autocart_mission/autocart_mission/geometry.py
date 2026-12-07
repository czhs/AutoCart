"""Pure geometry for the pick: tag pose -> joint targets, gripper ToF -> alignment correction.

No ROS imports (unit-tested with plain pytest). Frames per CONTRACT 2.4, REP-103 (x forward, y left, z up), metres.

Arm kinematics (CONTRACT 2.4, all parameters), elbow at 0 (forearm along the reach):
  TCP in base_footprint = (tcp_x, tcp_y0 - q_arm, q_lift - tcp_drop)
  i.e. the lift joint value is the TCP height plus tcp_drop (the forearm hangs the gripper under the carriage), the arm extends along -y (robot's right, the shelf side), and the base
  must be driven along x to line the TCP up with the item (the arm has no lateral axis).
"""
import math
from dataclasses import dataclass, field


@dataclass
class ArmGeometry:
    tcp_x: float = -0.110          # TCP x in base_footprint (= mast/lift x)
    tcp_y0: float = -0.260         # TCP y at q_arm = 0 (spec TCP_RETRACTED_X = 260 mm)
    lift_min: float = 0.300
    lift_max: float = 0.975        # spec 2026-11-21: Z_ARM_MAX 975 accepted
    arm_min: float = 0.0
    arm_max: float = 0.339         # spec 2026-11-21: uncut 500 mm spine, reach ~339 mm. min(config, hardware) at preflight
    pan_min: float = -2.35         # mission.yaml sets +-pan.limit (2.042, +-117 deg; rev C10 STS3215 head)
    pan_max: float = 2.35
    grip_min: float = 0.0
    grip_max: float = 0.074
    tcp_drop: float = 0.0          # TCP below the lift joint value (sw/constants.yaml elbow.tcp_drop; mission.yaml sets it)
    forearm: float = 0.130         # elbow axis -> TCP; with the elbow at pi the TCP is at y = tcp_y0 + 2 forearm - q_arm


@dataclass
class GraspPlan:
    lift: float                    # lift_joint target (m)
    reach: float                   # arm_joint target at the grasp (m)
    pregrasp_reach: float          # arm_joint target before the ToF alignment (m)
    base_dx: float                 # drive the base this far along +x before reaching (m)
    grip_open: float               # gripper gap to open to before reaching (m)


@dataclass
class PlanError:
    reason: str
    detail: str = ''


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def within(v, lo, hi, eps=1e-9):
    return lo - eps <= v <= hi + eps


def plan_grasp(tag_xyz, geo: ArmGeometry, grasp_offset=(0.0, 0.0, 0.0), insert=0.02, pregrasp_back=0.06,
               item_width=None, open_margin=0.02, max_base_dx=0.30, lift_offset=0.0, tight=False):
    """Turn a tag position (base_footprint, m) into joint targets.

    grasp_offset: tag -> grasp point in base_footprint axes (e.g. tag on the shelf lip under the item: (0, 0, +0.05)).
    insert: how far past the tag plane (into the shelf, -y) the TCP goes.
    Returns GraspPlan or PlanError (out of reach / limits). Never clamps a reach or lift target: a clamped target would
    put the fingers somewhere else than the item, so an unreachable item is reported instead.
    """
    gx = tag_xyz[0] + grasp_offset[0]
    gy = tag_xyz[1] + grasp_offset[1]
    gz = tag_xyz[2] + grasp_offset[2]
    lift = gz + lift_offset + geo.tcp_drop
    reach = (geo.tcp_y0 - gy) + insert
    base_dx = gx - geo.tcp_x
    if not math.isfinite(lift) or not math.isfinite(reach) or not math.isfinite(base_dx):
        return PlanError('bad_tag_pose', 'non-finite tag pose')
    if not within(lift, geo.lift_min, geo.lift_max):
        return PlanError('out_of_lift_range', 'need lift %.3f m, range %.3f..%.3f' % (lift, geo.lift_min, geo.lift_max))
    if reach > geo.arm_max + 1e-9:
        return PlanError('out_of_reach', 'need reach %.3f m, arm_max %.3f' % (reach, geo.arm_max))
    if reach < geo.arm_min - 1e-9:
        return PlanError('too_close', 'item is %.3f m inside the retracted TCP' % (geo.arm_min - reach))
    if abs(base_dx) > max_base_dx:
        return PlanError('base_misaligned',
                         'item is %.3f m along x from the TCP (max nudge %.2f)' % (base_dx, max_base_dx))
    pre = clamp(reach - pregrasp_back, geo.arm_min, geo.arm_max)
    if item_width is not None and item_width >= geo.grip_max:
        return PlanError('too_wide', 'item %.3f m wider than the gripper %.3f' % (item_width, geo.grip_max))
    # Always open fully (doubles the lateral capture margin); only a slot marked `tight` (close neighbours) opens to
    # width + margin.
    grip_open = geo.grip_max
    if tight and item_width is not None:
        grip_open = clamp(item_width + open_margin, geo.grip_min, geo.grip_max)
    return GraspPlan(lift=lift, reach=reach, pregrasp_reach=pre, base_dx=base_dx, grip_open=grip_open)


@dataclass
class TofTarget:
    distance: float                # m, ToF sensor -> nearest object surface along the approach axis
    lateral_x: float               # m, object centroid offset along base +x (drive the base this far to centre it)
    vertical_z: float              # m, object centroid offset along base +z (move the lift this far)
    n_pixels: int = 0


@dataclass
class TofParams:
    fov_rad: float = math.radians(45.0)   # VL53L5CX 8x8 diagonal-ish FoV (CONTRACT 2.3: 45 x 45 deg)
    cluster_band: float = 0.03            # pixels within this of the nearest valid return form the object
    min_pixels: int = 2
    max_range: float = 0.40               # ignore returns beyond this (shelf back wall, aisle)
    min_range: float = 0.005
    # image column +x (right) and row +y (down) expressed in base axes. Looking along -y_base with z up, image right is
    # -x_base and image down is -z_base. Flip with these signs if the sensor is mounted rotated.
    col_to_base_x: float = -1.0
    row_to_base_z: float = -1.0
    # Only the central zones are used (rows and cols roi_lo..roi_hi-1 = 2..5 of 8): at the pre-grasp the shelf board
    # sits in the bottom rows and the neighbours in the outer columns, and "nearest cluster" would lock onto them.
    roi_lo: int = 2
    roi_hi: int = 6
    finger_range: float = 0.06            # background zones closer than this with an empty gripper = fingers -> masked


def tof_background_mask(depth, p: TofParams = TofParams()):
    """Zones that see the fingers in an EMPTY-gripper frame (captured at preflight, gripper open). Returns a set of
    (row, col) to ignore in tof_target."""
    mask = set()
    for r, row in enumerate(depth or []):
        for c, d in enumerate(row):
            d = float(d)
            if math.isfinite(d) and 0.0 < d < p.finger_range:
                mask.add((r, c))
    return mask


def tof_target(depth, p: TofParams = TofParams(), mask=frozenset()):
    """depth: 2-D list/array (rows x cols) of metres, NaN/inf/<=0 invalid. Only the central ROI is used and zones in
    `mask` (fingers) are ignored. Returns TofTarget or None."""
    rows = len(depth)
    if rows == 0:
        return None
    cols = len(depth[0])
    vals = []
    lo, hi = p.roi_lo, p.roi_hi
    if rows < hi or cols < hi:              # not an 8x8 frame: use all of it
        lo, hi = 0, max(rows, cols)
    for r in range(max(0, lo), min(rows, hi)):
        for c in range(max(0, lo), min(cols, hi)):
            if (r, c) in mask:
                continue
            d = float(depth[r][c])
            if math.isfinite(d) and p.min_range <= d <= p.max_range:
                vals.append((d, r, c))
    if not vals:
        return None
    dmin = min(v[0] for v in vals)
    cluster = [v for v in vals if v[0] <= dmin + p.cluster_band]
    if len(cluster) < p.min_pixels:
        return None
    dist = sorted(v[0] for v in cluster)[len(cluster) // 2]
    rc = sum(v[1] for v in cluster) / len(cluster)
    cc = sum(v[2] for v in cluster) / len(cluster)
    # pixel centres to angles (pinhole-ish: equal angle per pixel)
    ang_c = ((cc + 0.5) / cols - 0.5) * p.fov_rad
    ang_r = ((rc + 0.5) / rows - 0.5) * p.fov_rad
    lat = dist * math.tan(ang_c) * p.col_to_base_x
    vert = dist * math.tan(ang_r) * p.row_to_base_z
    return TofTarget(distance=dist, lateral_x=lat, vertical_z=vert, n_pixels=len(cluster))


def reach_from_tof(current_reach, tof: TofTarget, tof_behind_tcp=0.040, insert=0.02):
    """Arm target that puts the TCP `insert` past the object's front surface seen by the gripper ToF."""
    return current_reach + (tof.distance - tof_behind_tcp) + insert


def median(xs):
    s = sorted(xs)
    n = len(s)
    if n == 0:
        raise ValueError('empty')
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def fuse_tag_samples(samples, min_n=3, max_spread=0.010):
    """Median of several tag positions. Returns ((x, y, z), spread) or (None, reason). spread = largest per-axis
    max-min; more than max_spread means the head/base was moving or the detection is unstable -> reject."""
    if len(samples) < min_n:
        return None, 'only %d/%d tag samples' % (len(samples), min_n)
    spread = max(max(s[i] for s in samples) - min(s[i] for s in samples) for i in range(3))
    if spread > max_spread:
        return None, 'tag samples spread %.1f mm > %.1f mm' % (spread * 1e3, max_spread * 1e3)
    return tuple(median([s[i] for s in samples]) for i in range(3)), spread


def shelf_yaw(tag_a, tag_b):
    """Yaw error of the base w.r.t. the shelf line from two shelf-lip tags (base_footprint xyz). The shelf front runs
    along base x when parked correctly, so the answer is ~0. Positive = shelf line rotated counter-clockwise."""
    a, b = (tag_a, tag_b) if tag_a[0] <= tag_b[0] else (tag_b, tag_a)
    dx, dy = b[0] - a[0], b[1] - a[1]
    if math.hypot(dx, dy) < 0.05:
        return None                       # too close together for a useful angle
    return math.atan2(dy, dx)


@dataclass
class GripCheck:
    holding: bool
    reason: str = ''
    gap: float = float('nan')


def check_grip(gap, item_width=None, min_hold_gap=0.004, width_tol=0.015, open_gap=None, open_tol=0.004):
    """Decide from the SER0044 analog-feedback gap (gripper_joint position) whether an item is held.

    - gap <= min_hold_gap: the fingers closed on nothing (miss).
    - item_width known: gap must be within width_tol of it (catches a corner/edge grab or the wrong item).
    - open_gap given: a gap still at the commanded open value means the servo never closed (stall/brown-out).
    """
    if gap is None or not math.isfinite(gap):
        return GripCheck(False, 'no_feedback', float('nan'))
    if open_gap is not None and gap >= open_gap - open_tol:
        return GripCheck(False, 'did_not_close', gap)
    if gap <= min_hold_gap:
        return GripCheck(False, 'empty', gap)
    if item_width is not None and abs(gap - item_width) > width_tol:
        return GripCheck(False, 'width_mismatch', gap)
    return GripCheck(True, 'ok', gap)


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    frame: str = 'map'
    extra: dict = field(default_factory=dict)

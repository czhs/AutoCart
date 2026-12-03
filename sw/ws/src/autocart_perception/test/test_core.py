"""ROS-free tests of autocart_perception.core (pytest; run by colcon test)."""
import math

import numpy as np
import pytest

from autocart_perception import core

K = np.array([[767.0, 0, 319.5], [0, 767.0, 239.5], [0, 0, 1]])   # C270 640x480 (55 deg diagonal)


def _render_tag(tag_id, size, T_cam_tag, shape=(480, 640)):
    cv2 = pytest.importorskip('cv2')
    aruco = cv2.aruco
    d = (aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11) if hasattr(aruco, 'getPredefinedDictionary')
         else aruco.Dictionary_get(aruco.DICT_APRILTAG_36h11))
    cells = 8                         # 36h11: 6x6 data + 1-cell black border each side
    px = 40 * cells
    gen = aruco.generateImageMarker if hasattr(aruco, 'generateImageMarker') else aruco.drawMarker
    mk = gen(d, tag_id, px)
    pad = 40                          # white quiet zone (1 cell)
    canvas = np.full((px + 2 * pad, px + 2 * pad), 255, np.uint8)
    canvas[pad:pad + px, pad:pad + px] = mk
    # outer corners of the BLACK square in canvas px and in the tag frame (x right, y up)
    s = size / 2
    src = np.float32([[pad, pad], [pad + px, pad], [pad + px, pad + px], [pad, pad + px]])
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
    cam = (T_cam_tag[:3, :3] @ obj.T).T + T_cam_tag[:3, 3]
    dst = np.float32([[K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]] for p in cam])
    H = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(canvas, H, (shape[1], shape[0]), borderValue=255)


@pytest.mark.parametrize('tag_id,t,rpy', [
    (10, (0.05, -0.03, 0.60), (0.0, 0.0, 0.0)),
    (3, (-0.10, 0.04, 0.80), (0.3, -0.25, 0.2)),
])
def test_tag_pose_roundtrip(tag_id, t, rpy):
    # tag z points to the camera: base rotation = 180 deg about x, then a perturbation
    R = core.rpy_matrix(math.pi, 0, 0) @ core.rpy_matrix(*rpy)
    T_true = core.make_T(R, t)
    img = _render_tag(tag_id, 0.05, T_true)
    det = core.TagDetector('36h11')
    found = det.detect(img)
    assert [f[0] for f in found] == [tag_id]
    T, err = det.solve(found[0][1], 0.05, K, np.zeros(5))
    assert err < 1.0
    assert np.allclose(T[:3, 3], t, atol=0.01 * t[2] + 0.002)
    ang = math.degrees(math.acos(np.clip((np.trace(T[:3, :3].T @ R) - 1) / 2, -1, 1)))
    assert ang < 5.0          # monocular 5 cm tag at 0.6-0.8 m: orientation good to a few degrees only


def test_shelf_tag_at_demo_geometry():
    """Head rev3.1 geometry: an 80 mm shelf tag ~1.04 m from the camera, viewed 54 deg from above, 640x480 with the C270
    intrinsics: the POSITION must be good to ~1.5 % of range (orientation is not used)."""
    size = 0.080
    R = core.rpy_matrix(math.pi, 0, 0) @ core.rpy_matrix(math.radians(54), 0, 0)
    t = (0.03, 0.05, 1.04)
    img = _render_tag(0, size, core.make_T(R, t))
    det = core.TagDetector('36h11')
    found = det.detect(img)
    assert [f[0] for f in found] == [0]
    c = found[0][1]
    assert np.ptp(c[:, 0]) > 50 and np.ptp(c[:, 1]) > 30          # ~59 x 35 px as in the guide's estimate
    T, err = det.solve(c, size, K, np.zeros(5))
    assert np.linalg.norm(T[:3, 3] - t) < 0.015 * t[2]


def test_target_table_slots_and_facing_frame():
    tab = core.TargetTable([{'id': 0, 'name': 'shelf', 'kind': 'shelf', 'size': 0.08},
                            {'id': 10, 'name': 'can', 'kind': 'slot', 'ref': 0, 'offset': [-0.1, 0.11, -0.068]}])
    assert tab.lookup(10) is None and tab.lookup(99) is None     # slots and unknown ids are never detected
    # shelf on the robot's right: tag at y = -0.42, outward normal +y (towards the robot)
    T = core.facing_frame((-0.11, -0.42, 0.29), (0, 1, 0))
    assert np.allclose(T[:3, 0], [-1, 0, 0]) and np.allclose(T[:3, 1], [0, 0, 1]) and np.allclose(T[:3, 2], [0, 1, 0])
    out = dict((e['id'], Tt) for e, Tt in tab.targets_for(0, T))
    assert np.allclose(out[0][:3, 3], [-0.11, -0.42, 0.29])
    # 0.1 m to the LEFT as seen facing the shelf = +x_base; 0.068 m deeper into the shelf = -y_base; 0.11 m up
    assert np.allclose(out[10][:3, 3], [-0.01, -0.488, 0.40])
    T2 = core.facing_frame((0, 0, 0), (0.3, 1.0, 0.5))           # tilted normal is made horizontal
    assert abs(T2[2, 2]) < 1e-12 and np.isclose(np.linalg.det(T2[:3, :3]), 1.0)


def test_position_filter_rejects_outlier():
    f = core.PositionFilter(max_n=5, min_n=3, window_s=1.0, reject_m=0.02)
    assert f.add(1, 0.0, (1.0, 0.0, 0.0)) is None
    f.add(1, 0.1, (1.004, 0.0, 0.0))
    f.add(1, 0.2, (1.30, 0.0, 0.0))                              # IPPE flip / misdetection
    f.add(1, 0.3, (0.998, 0.002, 0.0))
    p = f.get(1, 0.3)
    assert p is not None and np.allclose(p, [1.0007, 0.0007, 0.0], atol=1e-3)
    assert f.get(1, 5.0) is None                                 # window expired
    f.reset()
    assert f.get(1, 0.3) is None


def test_placeholder_camera_info():
    assert core.is_placeholder_camera_info([0.0] * 5)
    assert core.is_placeholder_camera_info([])
    assert not core.is_placeholder_camera_info([0.08, -0.2, 0.001, 0.0, 0.1])


def test_quat_roundtrip():
    R = core.rpy_matrix(0.1, -0.4, 2.0)
    assert np.allclose(core.matrix_from_quat(core.quat_from_matrix(R)), R, atol=1e-9)


def test_tof_align_centred_square_face():
    d = np.full((8, 8), 0.100)
    r = core.tof_align(d)
    assert r['valid'] and r['forward'] == pytest.approx(0.060)
    assert abs(r['lateral']) < 1e-9 and abs(r['vertical']) < 1e-9 and abs(r['yaw']) < 1e-6


def test_tof_align_object_on_left_and_up():
    d = np.full((8, 8), 0.300)            # background shelf back
    d[0:3, 0:3] = 0.080                   # near object: image left (optical -x) and top (optical -y)
    d[5, 5] = np.nan
    r = core.tof_align(d)
    assert r['valid'] and r['n_near'] == 9
    assert r['lateral'] > 0.01 and r['vertical'] > 0.01   # tcp +y = left, +z = up
    assert r['forward'] == pytest.approx(0.040)


def test_tof_align_tilted_face_and_invalid():
    n = 8
    ang = (np.arange(n) - 3.5) * math.radians(45 / 8)
    x_over_z = np.tan(ang)[None, :].repeat(n, 0)
    z0, a = 0.10, math.tan(math.radians(10))        # plane z = z0 + a x  => z = z0 / (1 - a x/z)
    d = z0 / (1 - a * x_over_z)
    r = core.tof_align(d, near_band=0.1)
    assert math.degrees(r['yaw']) == pytest.approx(10.0, abs=0.5)
    assert not core.tof_align(np.full((8, 8), np.nan))['valid']


def test_cliff_monitor():
    m = core.CliffMonitor(floor=0.067, drop=0.080, n_consec=3, n_clear=5, stale_s=0.15)
    assert m.check(5.0) == 'ok'                    # no verdict before the first message
    t = 0.0
    for _ in range(10):
        t += 0.02
        assert m.update(0.068, t) == 'ok'
    for i in range(3):
        t += 0.02
        s = m.update(0.30, t)
    assert s == 'cliff'
    assert not m.confirmed_cliff(t, 0.5)           # debounce
    t0 = t
    while t < t0 + 0.52:
        t += 0.02
        m.update(0.30, t)
    assert m.confirmed_cliff(t, 0.5)
    for i in range(4):
        t += 0.02
        assert m.update(0.068, t) == 'cliff'       # hysteresis
    t += 0.02
    assert m.update(0.068, t) == 'ok'
    t += 0.2                                       # no valid sample (inf) for 200 ms -> stale
    m.update(float('inf'), t)
    assert m.check(t) == 'stale' and m.hazard
    assert not m.confirmed_cliff(t + 5.0, 0.5)     # STALE never cancels a mission


def test_speed_governor():
    g = core.SpeedGovernor()
    assert g.compute(0.0)[0] == core.NO_LIMIT
    g.add_people(1.0, [1.6])
    assert g.compute(1.0)[0] == pytest.approx(0.20)
    g.add_people(1.5, [0.8])
    assert g.compute(1.5)[0] == pytest.approx(0.10)
    assert g.compute(4.0)[0] == core.NO_LIMIT     # hold 2 s expired
    g.set_lift(0.80)
    lim, why = g.compute(4.0)
    assert lim == pytest.approx(0.10) and 'lift' in why[0]
    g.set_lift(0.30)
    g.set_arm(0.10)
    lim, why = g.compute(4.0)
    assert lim == pytest.approx(0.10) and 'arm' in why[0]
    g.set_arm(0.0)
    g.add_people(5.0, [3.0])                      # outside every zone
    assert g.compute(5.0)[0] == core.NO_LIMIT


def test_raycast():
    r = core.raycast_room(0.0, 0.0, 0.0, n=4, room=(-1, 2, -3, 4))
    # beams at -pi, -pi/2, 0, pi/2
    assert np.allclose(r, [1, 3, 2, 4])
    r = core.raycast_room(0.0, 0.0, 0.0, n=4, room=(-1, 2, -3, 4), boxes=[(0.5, 0.7, -0.1, 0.1)])
    assert r[2] == pytest.approx(0.5)


def test_cliff_all_invalid_is_stale():
    m = core.CliffMonitor(stale_s=0.15)
    for i in range(10):
        m.update(float('inf'), 0.02 * i)
    assert m.state == 'stale'


def test_speed_governor_lidar_corridor_hold_and_slow():
    g = core.SpeedGovernor()
    g.add_corridor(0.0, 1.2)
    assert g.compute(0.0)[0] == pytest.approx(0.14)
    g.add_corridor(0.5, 0.4)
    lim, why = g.compute(0.5)
    assert lim == pytest.approx(core.SpeedGovernor.HOLD_V) and 'hold' in why[0]
    g.add_corridor(3.0, math.inf)
    assert g.compute(3.0)[0] == core.NO_LIMIT
    n = 360
    ranges = [math.inf] * n
    ranges[n // 2] = 1.0
    assert core.corridor_distance(ranges, -math.pi, 2 * math.pi / n) == pytest.approx(0.989)

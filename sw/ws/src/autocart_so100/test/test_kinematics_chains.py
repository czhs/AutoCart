"""Kinematics port and runtime chains against the B_final design results (no ROS)."""
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from autocart_so100 import constants_gen as CG
from autocart_so100.chains import ENVELOPE, ChainBuilder, ChainError, PickRequest, steps_for_phase
from autocart_so100.kinematics import JOINTS, So100Kinematics, cad_to_ros, ros_to_cad, so100_base_in_arm_link

HERE = os.path.dirname(os.path.abspath(__file__))
K = So100Kinematics()
_B = []


def builder():
    if not _B:
        _B.append(ChainBuilder(K))
    return _B[0]


def test_fk_matches_b_final_poses():
    for f in json.load(open(os.path.join(HERE, 'fixtures_b_final.json'))):
        p, a, j = K.tcp_world(f['q'], f['r'], f['z_arm'])
        assert np.allclose(p, f['tcp'], atol=0.15), (f['chain'], p, f['tcp'])


def test_frames_roundtrip_and_mount():
    v = np.array([0.12, -0.42, 0.62])
    assert np.allclose(cad_to_ros(ros_to_cad(v)), v)
    xyz, rpy = so100_base_in_arm_link()
    assert np.allclose(xyz, (0.0, 0.2642, 0.132), atol=1e-9) and rpy == (0.0, 0.0, 0.0)


def test_gravity_torques_match_b_final_stow():
    t = K.gravity_torques([0.0, 0.25, 0.0, 0.46, 0.0, 0.0])
    assert t['elbow_flex'] == pytest.approx(0.41, abs=0.01)       # results.json poses.stow torque_Nm 0.0 kg
    assert t['shoulder_lift'] == pytest.approx(-0.061, abs=0.01)


def test_ik_recovers_a_known_pose():
    q = np.array([-0.12, 1.35, -1.18, 1.06, 1.69])
    p, a, j = K.tcp_world(q, 339.0, 300.0)
    s = K.ik(p, a, 339.0, 300.0, q + 0.05, jaw_axis=j)
    assert s['pos_err_mm'] < 0.1 and s['dir_err_deg'] < 0.1


VERIFIED = json.load(open(os.path.join(HERE, '..', 'config', 'verified_chains.json')))
CASES = [c for c in VERIFIED['chains'] if (c['shelf'], c['depth'], c['x_drop'], c['shift']) in
         {('low', 50.0, 220.0, 0.0), ('low', 150.0, 290.0, 0.0), ('high', 100.0, 150.0, 0.0),
          ('high', 50.0, 220.0, -10.0), ('low', 150.0, 220.0, -10.0)}]


@pytest.mark.parametrize('c', CASES, ids=[c['name'] for c in CASES])
def test_runtime_chain_reproduces_the_verified_chain(c):
    bt = 350.0 if c['shelf'] == 'low' else 850.0
    # sag_loaded 0 = the 20 mm design clearance of the verified chains (the runtime default adds the R7 allowance)
    # across 60 = the widest item on the jaw axis (close-out CR-SO100-SIM1); paths_b releases a 70 mm-wide can at y -160,
    # the runtime releases a w-wide item at y = -195 + w/2 (-165 here), so the release is compared by its TCP.
    C = builder().build(PickRequest(board_top=bt, depth=c['depth'], x_drop=c['x_drop'], shift=c['shift'], across=60.0,
                                    height=120.0, sag_loaded=0.0))
    pre_v = next(s['to'] for s in c['segments'] if s['seg'].startswith('IN3a'))
    pre_r = next(s.target[-1] for s in C.steps if s.seg == 'IN3a' and s.kind == 'arm')
    assert np.max(np.abs(np.array(pre_v) - pre_r)) < 0.01
    p_rel = K.tcp_world(C.release['q'], C.release['r'], 300.0)[0]
    assert np.allclose(p_rel[:2], [c['x_drop'], -165.0], atol=0.5)
    assert C.release['r'] == pytest.approx(c['release']['r'])
    assert C.max_jump < 0.25
    # the lift only moves at r <= 150 and the chain ends seated at r 0
    r = 0.0
    for s in C.steps:
        if s.kind == 'stage':
            r = s.target
        if s.kind == 'lift':
            assert r <= 0.150 + 1e-9
    assert r == 0.0 and np.allclose(C.steps[-1].target[-1], CG.STOW_CMD_Q[:5])    # U3 ends at the commanded stow
    first = next(s for s in C.steps if s.kind == 'arm')
    assert np.allclose(VERIFIED['stow_q'][:5], CG.STOW_Q[:5])                     # IN3a leaves the contact pose
    assert np.max(np.abs(np.array(first.target[0]) - np.array(CG.STOW_Q[:5]))) <= 0.04 + 1e-9
    # driver hard limits (R1) hold on every point; positive wrist-roll family; joint limits
    for s in C.steps:
        if s.kind != 'arm':
            continue
        for q in s.target:
            assert K.shoulder_tcp_horizontal_mm(q) <= 230.0
            assert q[4] >= -1e-6
            for n, v in zip(JOINTS, q):
                lo, hi = K.limits[n]
                assert lo - 1e-6 <= v <= hi + 1e-6
    # every phase gets its segments, in chain order
    segs = [s.seg for ph in ('LIFT', 'REACH', 'GRIP', 'VERIFY', 'RETRACT', 'LOWER', 'DROP')
            for s in steps_for_phase(C, ph)]
    assert segs == [s.seg for s in C.steps]


@pytest.mark.parametrize('kw,reason', [
    (dict(depth=160.0), 'outside_envelope'), (dict(depth=40.0), 'outside_envelope'),
    (dict(shift=6.0), 'outside_envelope'), (dict(shift=-11.0), 'outside_envelope'),   # R8 band -10..+5
    (dict(x_drop=300.0), 'outside_envelope'), (dict(along_jaw=20.0), 'too_thin'),
    (dict(height=115.0), 'too_tall'), (dict(height=110.0, sag_loaded=15.0), 'too_tall'),
    (dict(sag_loaded=25.0, height=60.0), 'outside_envelope'),
    (dict(lateral=20.0), 'outside_envelope'), (dict(height=130.0), 'outside_envelope'),
    (dict(along_jaw=65.0), 'too_wide'), (dict(across=110.0), 'too_wide'), (dict(across=65.0), 'too_wide'),
    (dict(board_top=330.0), 'outside_envelope'),
])
def test_envelope_rejects(kw, reason):
    args = dict(board_top=350.0, depth=100.0, x_drop=220.0, height=100.0)
    args.update(kw)
    with pytest.raises(ChainError) as e:
        builder().build(PickRequest(**args))
    assert e.value.reason == reason


def test_gap_aim_and_front_row_laterals():
    """close-out CR-SO100-SIM1: the descend aims the TCP GAP_AIM_MM (12) toward CAD -Y of the item (open-gap centre). With
    the aim, -15..+10 mm builds at the 50 mm-deep front row with a 120 mm item (before, +10 hit the wrist_flex limit);
    +15 is still refused there (wrist_flex limit, never a flip)."""
    from autocart_so100.chains import GAP_AIM_MM
    assert GAP_AIM_MM == 12.0
    with pytest.raises(ChainError) as e:
        builder().build(PickRequest(board_top=350.0, depth=50.0, x_drop=220.0, lateral=15.0, height=120.0,
                                    sag_loaded=0.0))
    assert e.value.reason == 'ik_failed'
    for lat in (-15.0, 0.0, 10.0):
        C = builder().build(PickRequest(board_top=350.0, depth=50.0, x_drop=220.0, lateral=lat, height=120.0,
                                        sag_loaded=0.0))
        p = K.tcp_world(C.q_grasp, C.r_g, 300.0)[0]
        assert p[1] == pytest.approx(-110.0 + lat - 12.0, abs=0.5)


def test_drop_legs_stay_close_to_the_pan_axis():
    """close-out CR-SO100-SIM3 / integration v5 CR 1: on L4-L6 the TCP is <= 80 mm ahead of the pan axis (r_c <= 150) and
    the outboard line is y -200, so the shoulder_lift static SF stays >= 3 at 0.25 kg x1.2 (paths_b loaded_torques)."""
    for bt, x in ((350.0, 150.0), (350.0, 290.0), (850.0, 290.0)):
        C = builder().build(PickRequest(board_top=bt, depth=150.0 if bt > 400 else 100.0, x_drop=x, height=100.0,
                                        sag_loaded=0.0))
        assert C.r_c <= 150.0 + 1e-9 and x - (41.0 + C.r_c) <= 140.0 + 1e-9
        assert any(s.seg == 'L4' for s in C.steps)


def test_design_time_collision_check_of_the_runtime_grid():
    """tools/verify_chains_cad.py (B_final collision model, CadQuery) ran every runtime chain of the envelope grid."""
    p = os.path.join(HERE, 'verify_chains_cad.json')
    R = json.load(open(p))
    built = [c for c in R['chains'] if not str(c.get('fail') or '').startswith('build')]
    assert len(built) >= 260
    assert R['stow_q'] == list(CG.STOW_Q) and R['stow_cmd_q'] == list(CG.STOW_CMD_Q)   # run from the rev 3 stow
    assert all(v['ok'] for c in built for v in c['rest_departure'].values())         # IN3a / U3 vs the real pad
    assert all(set(c['rest_departure']) == {'IN3a', 'U3'} for c in built)
    shifts = {float(c['name'].split('_s')[1].split('_')[0]) for c in R['chains']}
    assert min(shifts) <= ENVELOPE['shift'][0] and max(shifts) >= ENVELOPE['shift'][1]
    assert all(c['ok'] for c in built), [c['name'] for c in built if not c['ok']]
    m = R['min_over_all']
    assert m['link'] >= 5.0 and m['item'] >= 10.0 and m['item_self'] >= 5.0 and m['stage_shelf'] >= 10.0
    rejected = [c for c in R['chains'] if str(c.get('fail') or '').startswith('build')]
    assert all('ik_failed' in str(c['fail']) for c in rejected)


def _urdf_chain(path, q, r, z):
    root = ET.parse(path).getroot()
    J = {j.find('child').get('link'): j for j in root.findall('joint')}

    def rpy(r_, p_, y_):
        cr, sr, cp, sp, cy, sy = math.cos(r_), math.sin(r_), math.cos(p_), math.sin(p_), math.cos(y_), math.sin(y_)
        return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])

    def T(link):
        if link == 'base_footprint':
            return np.eye(4)
        j = J[link]
        o = j.find('origin')
        M = np.eye(4)
        M[:3, :3] = rpy(*[float(x) for x in o.get('rpy', '0 0 0').split()])
        M[:3, 3] = [float(x) for x in o.get('xyz').split()]
        ax = j.find('axis')
        a = np.array([float(x) for x in ax.get('xyz').split()]) if ax is not None else None
        val = {'lift_joint': z, 'arm_joint': r}.get(j.get('name'))
        if j.get('name').startswith('so100_') and j.get('type') == 'revolute':
            val = q[JOINTS.index(j.get('name')[6:])]
        Mq = np.eye(4)
        if val is not None and j.get('type') == 'prismatic':
            Mq[:3, 3] = a * val
        elif val is not None:
            a = a / np.linalg.norm(a)
            Kx = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            Mq[:3, :3] = np.eye(3) + math.sin(val) * Kx + (1 - math.cos(val)) * Kx @ Kx
        return T(j.find('parent').get('link')) @ M @ Mq
    return T('gripper_tcp')[:3, 3]


def test_generated_urdf_variant_puts_the_tcp_where_the_chains_do():
    p = os.path.join(HERE, '..', '..', 'autocart_description', 'urdf', 'autocart_so100.urdf')
    if not os.path.exists(p):
        pytest.skip('autocart_description not in this tree')
    for q, r, z in ((list(CG.STOW_Q), 0.0, 0.30), ([-0.12, 1.35, -1.18, 1.06, 1.69, 0.0], 0.339, 0.80)):
        ros = _urdf_chain(p, q, r, z)
        cad = K.tcp_world(q, 1000.0 * r, 1000.0 * z)[0]
        assert np.allclose(ros, cad_to_ros(cad), atol=2e-4), (ros, cad_to_ros(cad))


def test_envelope_constants_are_the_verified_grid():
    assert ENVELOPE['depth'] == (50.0, 150.0) and ENVELOPE['x_drop'] == (150.0, 290.0)
    assert ENVELOPE['shift'] == (-10.0, 5.0)                       # R8 rev 3 band (spec SO100_DOCK_BAND_MM)
    assert ENVELOPE['along_jaw'] == (25.0, 60.0)


def test_r1_is_checked_at_build_time():
    with pytest.raises(ChainError) as e:
        ChainBuilder(tcp_z_max_mm=1000.0).build(PickRequest(board_top=850.0, depth=100.0, x_drop=220.0, height=100.0))
    assert e.value.reason == 'workspace' and 'R1' in e.value.detail


def test_sag_offsets_raise_the_grasp_and_the_item_clearance():
    a = builder().build(PickRequest(board_top=350.0, depth=100.0, x_drop=220.0, height=90.0, sag_loaded=0.0))
    b = builder().build(PickRequest(board_top=350.0, depth=100.0, x_drop=220.0, height=90.0, sag_empty=8.0,
                                    sag_loaded=15.0))
    assert b.request.grasp()[2] - a.request.grasp()[2] == pytest.approx(8.0)
    assert b.release['z'] - a.release['z'] == pytest.approx(15.0)

#!/usr/bin/env python3
"""Elbow swing / drop-over-basket check on the CAD robot (sim/model/autocart.xml), for the ELBOW decision of spec.py
(180 deg yaw between the sliding arm carriage and a ~130 mm forearm that carries the gripper).

No elbow exists in the CAD MJCF, the URDF, the bridge, the firmware or the mission yet, so the e2e twin cannot run it.
This script adds one (ASSUMPTIONS, all arguments): vertical elbow axis on the arm_link origin (= today's TCP) dropped
by --drop below it; a 2020 forearm of length L from the elbow to the TCP; the CAD gripper (palm + fixed + driven
finger, gap open 0.107) re-mounted on the forearm tip. theta = 0: forearm points out to the shelf (-y), 180: back over
the basket (+y). It then sweeps lift x arm x theta and reports, with an oriented-box separating-axis test (robot self-collision is off
in the MJCF, so it is computed pair by pair; the SAT gap is a lower bound of the true clearance for non-parallel boxes):
  * swing clearance of forearm / palm / fingers against every other robot collision geom (incl. the arm carrier and
    spine, which a child body would normally be excluded from), at every lift height;
  * the shelf: where the fingertips are at theta 0 with the arm retracted (park standoff 0.405, arm decision);
  * the drop: the TCP range over the basket (storage_bin) at theta 180, and its height above the rim.
Usage (gpu-4090): python3 elbow_sweep.py --model sim/model/autocart.xml --out elbow_sweep.json [--drop 0.06 --L 0.13]
"""
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


def build(model_path, L, drop, gap):
    tree = ET.parse(model_path)
    root = tree.getroot()
    comp = root.find('compiler')
    comp.set('meshdir', os.path.join(os.path.dirname(os.path.abspath(model_path)), comp.get('meshdir', 'meshes')))
    arm = next(b for b in root.iter('body') if b.get('name') == 'arm_link')
    # take the gripper (palm geom + both finger bodies) off the carriage
    palm = next(g for g in arm.findall('geom') if g.get('name') == 'gripper')
    fingers = [b for b in arm.findall('body') if b.get('name') in ('left_finger_link', 'right_finger_link')]
    arm.remove(palm)
    for b in fingers:
        arm.remove(b)
    for s in list(arm.findall('site')):
        arm.remove(s)
    elbow = ET.SubElement(arm, 'body', name='forearm', pos='0 0 %.4f' % -drop)
    ET.SubElement(elbow, 'inertial', pos='0 %.3f 0' % (-L / 2), mass='0.25', diaginertia='4e-4 4e-5 4e-4')
    ET.SubElement(elbow, 'joint', name='elbow_joint', type='hinge', axis='0 0 1', range='-0.01 3.15')
    # forearm bar from the elbow out to the TCP (+ 10 mm past the axis for the bearing block)
    ET.SubElement(elbow, 'geom', name='forearm_bar', type='box', pos='0 %.4f 0.010' % (-(L - 0.010) / 2 + 0.005),
                  size='0.010 %.4f 0.010' % ((L + 0.010) / 2), rgba='0.8 0.8 0.85 1')
    ET.SubElement(elbow, 'geom', name='elbow_block', type='cylinder', pos='0 0 0.025', size='0.022 0.025',
                  rgba='0.2 0.6 0.5 1')
    tcp = ET.SubElement(elbow, 'body', name='tcp_mount', pos='0 %.4f 0' % -L)
    palm.set('name', 'palm')
    tcp.append(palm)
    for b in fingers:
        tcp.append(b)
    ET.SubElement(tcp, 'site', name='tcp', pos='0 0 0')
    ET.SubElement(tcp, 'site', name='fingertip', pos='0 -0.080 0')
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    return m


def half_extents(m, g):
    """Box half sizes; cylinders / spheres / capsules by their bounding box (conservative)."""
    t, s = m.geom_type[g], m.geom_size[g]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        return s.copy()
    if t == mujoco.mjtGeom.mjGEOM_SPHERE:
        return np.array([s[0]] * 3)
    if t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return np.array([s[0], s[0], s[1]])
    if t == mujoco.mjtGeom.mjGEOM_CAPSULE:
        return np.array([s[0], s[0], s[1] + s[0]])
    return m.geom_rbound[g] * np.ones(3)


def obb_gap(c1, R1, h1, c2, R2, h2):
    """Separating-axis test of two oriented boxes: the largest separation over the 15 SAT axes (> 0 = apart by at
    least that much along some axis; <= 0 = overlapping). (mj_geomDistance in MuJoCo 3.3.7 gave 0.0 for separated
    box pairs with native CCD and nonsense penetration depths with libccd, so the check is done here.)"""
    axes = [R1[:, i] for i in range(3)] + [R2[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            v = np.cross(R1[:, i], R2[:, j])
            n = np.linalg.norm(v)
            if n > 1e-6:
                axes.append(v / n)
    d = c2 - c1
    best = -1e9
    for ax in axes:
        r1 = np.sum(h1 * np.abs(R1.T @ ax))
        r2 = np.sum(h2 * np.abs(R2.T @ ax))
        best = max(best, abs(d @ ax) - r1 - r2)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='sim/model/autocart.xml')
    ap.add_argument('--out', default='elbow_sweep.json')
    ap.add_argument('--L', type=float, default=0.130)
    ap.add_argument('--drops', default='0.0,0.03,0.06,0.09,0.12')
    ap.add_argument('--standoff', type=float, default=0.405)
    ap.add_argument('--clear', type=float, default=0.005, help='a pose with less clearance than this is a hit')
    a = ap.parse_args()
    res = dict(assumptions=dict(L=a.L, elbow_axis='vertical, on the arm_link origin (today TCP), dropped by `drop`',
                                gripper='CAD palm + fixed/driven fingers re-mounted at the forearm tip, gap 0.107',
                                park_standoff=a.standoff, min_clearance=a.clear,
                                lift_grid='0.290..0.985 step 0.025 (hard range)', arm_grid='0, .05, .1, .2, .339',
                                theta_grid='0..180 step 5'), drops={})
    for drop in [float(v) for v in a.drops.split(',')]:
        m = build(a.model, a.L, drop, 0.107)
        d = mujoco.MjData(m)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)    # noqa: E731
        qa = {n: m.jnt_qposadr[jid(n)] for n in ('lift_joint', 'arm_joint', 'elbow_joint', 'gripper_joint')}
        fa_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'forearm')
        sub = set()
        for b in range(m.nbody):
            r = b
            while r > 0 and r != fa_body:
                r = m.body_parentid[r]
            if r == fa_body:
                sub.add(b)
        coll = lambda g: m.geom_contype[g] or m.geom_conaffinity[g]      # noqa: E731
        swing = [g for g in range(m.ngeom) if m.geom_bodyid[g] in sub and coll(g)]
        base_fp = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base_footprint')
        others = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in sub or not coll(g) or m.geom_bodyid[g] == 0:
                continue
            r = m.geom_bodyid[g]
            while r > 0 and r != base_fp:
                r = m.body_parentid[r]
            if r == base_fp and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                others.append(g)
        gname = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or 'geom%d' % g   # noqa: E731
        bin_g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'storage_bin')
        H = {g: half_extents(m, g) for g in swing + others}
        lifts = np.round(np.arange(0.290, 0.986, 0.025), 3)
        arms = (0.0, 0.05, 0.10, 0.20, 0.339)
        thetas = np.radians(np.arange(0, 181, 5))
        worst = {}
        hits = []
        for lift in lifts:
            for q in arms:
                for th in thetas:
                    d.qpos[:] = 0
                    d.qpos[qa['lift_joint']] = lift
                    d.qpos[qa['arm_joint']] = q
                    d.qpos[qa['elbow_joint']] = th
                    d.qpos[qa['gripper_joint']] = 0.107
                    mujoco.mj_forward(m, d)
                    for g1 in swing:
                        for g2 in others:
                            dist = obb_gap(d.geom_xpos[g1], d.geom_xmat[g1].reshape(3, 3), H[g1],
                                           d.geom_xpos[g2], d.geom_xmat[g2].reshape(3, 3), H[g2])
                            key = gname(g2)
                            if dist < worst.get(key, (9, None))[0]:
                                worst[key] = (round(float(dist), 4), dict(lift=float(lift), arm=q,
                                                                          theta=round(math.degrees(th)),
                                                                          part=gname(g1)))
                            if dist < a.clear:
                                hits.append((float(lift), q, round(math.degrees(th)), gname(g1), key))
        # shelf + drop geometry (base frame, robot at the origin)
        site = lambda n: d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)].copy()   # noqa: E731
        d.qpos[:] = 0
        d.qpos[qa['lift_joint']] = 0.35
        d.qpos[qa['elbow_joint']] = 0.0
        mujoco.mj_forward(m, d)
        tip0 = site('fingertip')
        tcp0 = site('tcp')
        bpos, bsize = m.geom_pos[bin_g] + 0, m.geom_size[bin_g]
        mujoco.mj_forward(m, d)
        bc = d.geom_xpos[bin_g]
        bx = (bc[0] - bsize[0], bc[0] + bsize[0])
        by = (bc[1] - bsize[1], bc[1] + bsize[1])
        rim = bc[2] + bsize[2]
        drops_ok = []
        for q in np.arange(0.0, 0.3391, 0.01):
            d.qpos[qa['arm_joint']] = q
            d.qpos[qa['elbow_joint']] = math.pi
            d.qpos[qa['lift_joint']] = 0.290
            mujoco.mj_forward(m, d)
            t = site('tcp')
            inside = bx[0] + 0.03 < t[0] < bx[1] - 0.03 and by[0] + 0.03 < t[1] < by[1] - 0.03
            if inside:
                drops_ok.append(dict(arm=round(float(q), 3), tcp_y=round(float(t[1]), 3),
                                     tcp_above_rim=round(float(t[2] - rim), 3)))
        rel_hits = {}
        for (lift, q, th, p1, p2) in hits:
            k = '%s x %s' % (p1, p2)
            e = rel_hits.setdefault(k, dict(n=0, thetas=set(), lifts=set(), arms=set()))
            e['n'] += 1
            e['thetas'].add(th)
            e['lifts'].add(lift)
            e['arms'].add(q)
        for k, e in rel_hits.items():
            e['thetas'] = '%d..%d' % (min(e['thetas']), max(e['thetas']))
            e['lifts'] = '%.3f..%.3f' % (min(e['lifts']), max(e['lifts']))
            e['arms'] = sorted(e['arms'])
        res['drops'][str(drop)] = dict(
            n_poses=len(lifts) * len(arms) * len(thetas), n_collisions=len(hits), collisions=rel_hits,
            min_clearance={k: v for k, v in sorted(worst.items(), key=lambda kv: kv[1][0])[:8]},
            theta0_retracted=dict(tcp_y=round(float(tcp0[1]), 3), fingertip_y=round(float(tip0[1]), 3),
                                  fingertip_past_shelf_face_m=round(float(-tip0[1] - a.standoff), 3)),
            basket=dict(x=[round(v, 3) for v in bx], y=[round(v, 3) for v in by], rim_z=round(float(rim), 3)),
            drop_points_theta180=drops_ok[:1] + drops_ok[-1:] if drops_ok else [],
            drop_tcp_y_range=[drops_ok[0]['tcp_y'], drops_ok[-1]['tcp_y']] if drops_ok else None)
        print('drop %.3f: %d collisions in %d poses; worst %s' % (
            drop, len(hits), res['drops'][str(drop)]['n_poses'],
            list(res['drops'][str(drop)]['min_clearance'].items())[:3]))
    json.dump(res, open(a.out, 'w'), indent=1, default=str)


if __name__ == '__main__':
    main()

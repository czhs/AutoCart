"""Power-cut drop test of the lift (TR8x2 / TR8x8) on the e2e twin (store_e2e world, docked at shelf A high slot 13).

  python drop.py --module so100 --pose out080 --lead 8 --mu 0.15 --detent 0.02 --brake 1 --t 20 --out r.json [--video v.mp4]

Robot = the e2e twin (so100/e2e: e2e_rev3 + e2e_so100 patches, CAD masses), item 0.25 kg rigidly in the gripper.
Sequence: 0.4 s powered hold at the pose, then POWER CUT: every actuator limp (SO-100 servos zero torque, stage
frictionloss 3 N = detent, as Rev3Power), the lift joint gets the lead-screw model of liftmodel.py:
  armature = J / (p^2 eta_b), frictionloss = V-wheel drag, damping 0, and an upward force T_res / (p eta_b) from the
  motor (detent + coil-short brake). TR8x2 (self-locking) keeps the project model: frictionloss = k_lock W.
Poses: out080 = the nom_fix high-shelf grasp (lift 0.80, stage 0.331, SO-100 reaching into shelf A);
       out096 = same arm pose with the lift at 0.96 (top of travel, gripper ~0.16 m above the shelf board);
       stow096 = stowed SO-100, stage retracted, lift 0.96, same base pose;
       lower048 = stowed, lift 0.96, cut while lowering at 48 mm/s.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser('~/autocart/so100/e2e'))
os.environ.setdefault('E2E_SO100_MJCF', os.path.expanduser('~/autocart/proj/sim/model/autocart_so100.xml'))

import numpy as np  # noqa: E402
import liftmodel as LM  # noqa: E402

BASE = (1.594, -0.580, 0.0474)          # nom_fix t = 155.5 s: docked at shelf A, high slot 13
SO_OUT = (-0.309, 1.292, -0.335, 0.284, 1.883, 0.555)
SO_STOW = (0.0, 0.10, 0.0, 0.96, 0.0, 0.0)
POSES = {'out080': (0.80, 0.331, SO_OUT, 0.0), 'out096': (0.96, 0.331, SO_OUT, 0.0),
         'stow096': (0.96, -0.003, SO_STOW, 0.0), 'lower048': (0.96, -0.003, SO_STOW, -0.048),
         'eout080': (0.80, 0.10, SO_OUT, 0.0)}      # elbow module out at 0 deg over shelf A (clear of the back panel)
ELB_OUT = 0.0


def build(module, item_kg):
    import yaml
    import e2e_world
    import e2e_rev3
    import e2e_so100
    from autocart_sim_bridge import model as M
    lim = yaml.safe_load(open(os.path.expanduser('~/autocart/so100/e2e/limits.yaml')))
    x0, y0, yaw0 = BASE
    xml = M.build_mjcf('empty', x0, y0, yaw0, tilt_fitted=False)
    fl = '<geom name="floor" type="plane" size="0 0 0.05" material="floor"/>'
    xml = xml.replace(fl, fl + '\n' + e2e_world.world_fragment(None), 1)
    if module == 'so100':
        xml = e2e_so100.patch_mjcf(xml, x0, y0, yaw0, lim, None, 34.7)
        body, pos = 'so100_gripper', '0.0 -0.080 0'
    else:
        xml = e2e_rev3.patch_mjcf(xml, x0, y0, yaw0, lim, None, 34.7)
        body, pos = 'gripper_link', None
    if item_kg > 0:      # item rigidly in the gripper (own child body: the gripper bodies carry explicit inertials)
        i = xml.index('<body name="%s"' % body)
        j = xml.index('>', i) + 1
        if pos is None:      # elbow module: item between the jaws
            pos = '0 0.075 -0.02'
        g = ('<body name="held_item_b" pos="%s"><geom name="held_item" type="box" size="0.025 0.025 0.05" '
             'mass="%.3f" rgba="0.9 0.3 0.1 1" contype="1" conaffinity="1"/></body>' % (pos, item_kg))
        xml = xml[:j] + g + xml[j:]
        ex = ''.join('<exclude body1="held_item_b" body2="%s"/>' % b for b in (
            'so100_jaw', 'so100_gripper', 'so100_wrist', 'left_finger_link', 'right_finger_link', 'gripper_link')
            if ('<body name="%s"' % b) in xml)
        xml = xml.replace('</mujoco>', '<contact>%s</contact>\n</mujoco>' % ex, 1)
    return xml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--module', default='so100', choices=['so100', 'elbow'])
    ap.add_argument('--pose', default='out080', choices=list(POSES))
    ap.add_argument('--lead', type=float, default=8.0)
    ap.add_argument('--mu', type=float, default=0.15)
    ap.add_argument('--detent', type=float, default=0.0)
    ap.add_argument('--brake', type=int, default=0)
    ap.add_argument('--item', type=float, default=0.25)
    ap.add_argument('--drag', type=float, default=5.0)
    ap.add_argument('--t', type=float, default=3.0)
    ap.add_argument('--dt', type=float, default=0.0005)
    ap.add_argument('--ke', type=float, default=LM.KE)
    ap.add_argument('--out', default='')
    ap.add_argument('--video', default='')
    ap.add_argument('--vid_fps', type=float, default=30.0)
    ap.add_argument('--vid_speed', type=float, default=0.25, help='sim seconds per video second')
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    import mujoco
    xml = build(a.module, a.item)
    m = mujoco.MjModel.from_xml_string(xml)
    m.opt.timestep = a.dt
    d = mujoco.MjData(m)
    nm = lambda t, n: mujoco.mj_name2id(m, t, n)  # noqa: E731
    J = lambda n: nm(mujoco.mjtObj.mjOBJ_JOINT, n)  # noqa: E731
    qa = lambda n: m.jnt_qposadr[J(n)]  # noqa: E731
    va = lambda n: m.jnt_dofadr[J(n)]  # noqa: E731
    act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
    z0, arm0, so_q, v0 = POSES[a.pose]
    lift_body = nm(mujoco.mjtObj.mjOBJ_BODY, 'lift_link')
    # park items 13 (it is in the gripper) far away
    for b in range(m.nbody):
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ''
        if n == 'item13':
            jq = m.jnt_qposadr[m.body_jntadr[b]]
            d.qpos[jq:jq + 3] = [9.0, 9.0, 0.05]
    d.qpos[qa('lift_joint')] = z0
    d.qpos[qa('arm_joint')] = arm0
    so_names = ['so100_shoulder_pan', 'so100_shoulder_lift', 'so100_elbow_flex', 'so100_wrist_flex',
                'so100_wrist_roll', 'so100_gripper']
    so_dofs = []
    if a.module == 'so100':
        for n, q in zip(so_names, so_q):
            d.qpos[qa(n)] = q
            so_dofs.append((va(n), qa(n), q))
    else:
        d.qpos[qa('elbow_joint')] = ELB_OUT if arm0 > 0.05 else math.pi
    d.qpos[qa('head_pan_joint')] = 0.0
    d.ctrl[act['lift_act']] = z0
    d.ctrl[act['arm_act']] = arm0
    if 'elbow_act' in act:
        d.ctrl[act['elbow_act']] = d.qpos[qa('elbow_joint')]
    if 'grip_act' in act:
        d.ctrl[act['grip_act']] = 0.05
    mujoco.mj_forward(m, d)
    mass = float(m.body_subtreemass[lift_body])
    W = mass * LM.G
    sc = LM.Screw(a.lead, a.mu)
    dl, dvl = qa('lift_joint'), va('lift_joint')
    coil = LM.DriverRectifier(ke=a.ke) if a.brake == 2 else LM.CoilShort(shorted=bool(a.brake), ke=a.ke)
    # robot / world geom sets for clash detection
    lift_bodies = set()
    for b in range(m.nbody):
        bb = b
        while bb != 0 and bb != lift_body:
            bb = m.body_parentid[bb]
        if bb == lift_body:
            lift_bodies.add(b)
    base_body = nm(mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    if base_body < 0:
        base_body = m.body_rootid[lift_body]
    robot_root = m.body_rootid[lift_body]

    def gname(g):
        return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or 'geom%d' % g

    renderer = None
    frames = []
    if a.video:
        sys.path.insert(0, os.path.expanduser('~/autocart'))
        import mjgl  # noqa: F401
        renderer = mujoco.Renderer(m, 540, 720)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [BASE[0] - 0.05, BASE[1] - 0.30, 0.62]
        cam.distance, cam.azimuth, cam.elevation = 2.0, -60.0, -14.0
        import cv2
    t_cut = 0.4
    cut = False
    rec = dict(t=[], z=[], v=[], emf=[], i=[])
    th = 0.0
    hist = {}
    z_cut = None
    v_pk = 0.0
    emf_pk = 0.0
    hit = None
    t_bottom = None
    impact = None
    fa_min = 1e9
    next_frame = 0.0
    zb = m.jnt_range[J('lift_joint')][0]
    nsteps = int(round((t_cut + a.t) / a.dt))
    for k in range(nsteps):
        t = d.time
        if not cut and t >= t_cut:
            cut = True
            for n in ('lift_act', 'arm_act', 'grip_act', 'elbow_act'):
                if n in act:
                    m.actuator_gainprm[act[n]][:] = 0
                    m.actuator_biasprm[act[n]][:] = 0
            m.dof_frictionloss[va('arm_joint')] = 3.0
            m.dof_damping[dvl] = 0.0
            if sc.backdrives:
                m.dof_armature[dvl] = sc.reflected_mass()
                m.dof_frictionloss[dvl] = a.drag
            else:
                m.dof_armature[dvl] = 5.0
                m.dof_frictionloss[dvl] = sc.k_lock * W + a.drag
            so_dofs_cut = True
            z_cut = float(d.qpos[dl])
        if not cut:
            # powered: hold pose (SO-100 PD like the STS model), lift ramps to v0 before the cut
            for dof, qadr, q in so_dofs:
                d.qfrc_applied[dof] = 40.0 * (q - d.qpos[qadr]) - 1.0 * d.qvel[dof]
            if v0 != 0.0:
                tv = max(0.0, t - (t_cut - 0.2))
                d.ctrl[act['lift_act']] = z0 + v0 * tv
        else:
            for dof, qadr, q in so_dofs:
                d.qfrc_applied[dof] = 0.0
            if sc.backdrives:
                v = float(d.qvel[dvl])
                w = -v / sc.p
                th1 = th + w * a.dt
                tb = coil.step(th, w, a.dt)
                tdet = LM.detent_mean(a.detent, th, th1)
                th = th1
                tres = tb + tdet
                d.qfrc_applied[dvl] = tres / (sc.p * sc.eta_b)
                # thread load (must stay > 0 for the back-drive formula): inertial + resisting torque
                alpha = -float(d.qacc[dvl]) / sc.p
                fa = (LM.J_TOTAL * alpha + tres) / (sc.p * sc.eta_b)
                if t > t_cut + 0.01 and impact is None and float(d.qpos[dl]) > zb + 0.003:
                    fa_min = min(fa_min, fa)
                emf = a.ke * abs(w)
                emf_pk = max(emf_pk, emf)
        zq = float(d.qpos[dl])
        vq = float(d.qvel[dvl])
        if cut:
            if impact is None and zq <= zb + 0.0008:
                impact = dict(t=round(t - t_cut, 4), v=round(-vq, 4), z=round(zq, 4))
            if impact is None:
                v_pk = max(v_pk, -vq)
            if t_bottom is None and zq <= zb + 0.002:
                t_bottom = t - t_cut
            # clashes: lift subtree vs world / vs the rest of the robot
            for i in range(d.ncon):
                c = d.contact[i]
                b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                if (b1 in lift_bodies) == (b2 in lift_bodies):
                    continue
                g_l, g_o = (c.geom1, c.geom2) if b1 in lift_bodies else (c.geom2, c.geom1)
                other_root = m.body_rootid[m.geom_bodyid[g_o]]
                kind = 'robot' if other_root == robot_root else 'world'
                f6 = np.zeros(6)
                mujoco.mj_contactForce(m, d, i, f6)
                key = '%s|%s:%s' % (gname(g_l), kind, gname(g_o))
                h = hist.get(key)
                if h is None:
                    h = hist[key] = dict(t0=round(t - t_cut, 3), z0=round(zq, 4), fmax=0.0)
                h['fmax'] = max(h['fmax'], float(abs(f6[0])))
        if k % max(1, int(0.01 / a.dt)) == 0:
            rec['t'].append(round(t - t_cut, 4))
            rec['z'].append(round(zq, 5))
            rec['v'].append(round(vq, 5))
            rec['i'].append(round(max(abs(coil.ia), abs(coil.ib)), 3))
            rec['emf'].append(round(getattr(coil, 'vc', a.ke * abs(vq) / sc.p), 1))
        if renderer is not None and t >= next_frame:
            next_frame = t + a.vid_speed / a.vid_fps
            renderer.update_scene(d, cam)
            img = renderer.render()[:, :, ::-1].copy()
            txt = [a.label or '', 't = %+.2f s  %s' % (t - t_cut, 'POWER CUT' if cut else 'powered'),
                   'lift z = %.3f m   v = %+.0f mm/s' % (zq, vq * 1000), 'TR8x%d mu %.2f detent %.2f  brake %s' % (
                       a.lead, a.mu, a.detent, {0: 'none', 1: 'ON (coils shorted)', 2: 'none (driver diodes)'}[a.brake])]
            for r_, s_ in enumerate(txt):
                cv2.putText(img, s_, (12, 28 + 26 * r_), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 3)
                cv2.putText(img, s_, (12, 28 + 26 * r_), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (20, 20, 20), 1)
            frames.append(img)
        mujoco.mj_step(m, d)
    z_end = float(d.qpos[dl])
    # creep: mean speed over the last 30 % of the run (brake cases)
    tt, zz = np.array(rec['t']), np.array(rec['z'])
    sel = tt > (0.7 * a.t)
    creep = float(-(zz[sel][-1] - zz[sel][0]) / max(1e-9, tt[sel][-1] - tt[sel][0])) if sel.sum() > 2 else None
    m_eff = mass + (sc.reflected_mass() if sc.backdrives else 0.0)
    res = dict(module=a.module, pose=a.pose, lead_mm=a.lead, mu=a.mu, detent=a.detent, brake=a.brake, item=a.item,
               lift_mass=round(mass, 3), W=round(W, 2), eta_b=round(sc.eta_b, 3), k_lock=round(sc.k_lock, 3),
               refl_mass=round(sc.reflected_mass(), 2) if sc.backdrives else None, m_eff=round(m_eff, 2),
               static_rotor_torque=round(sc.hold_torque(W - a.drag), 4),
               z_cut=round(z_cut, 4), z_end=round(z_end, 4), drop_mm=round((z_cut - z_end) * 1000, 1),
               t_bottom=None if t_bottom is None else round(t_bottom, 3), v_peak=round(v_pk, 4),
               impact=impact, emf_peak_V=round(emf_pk, 1), rotor_rpm_peak=round(v_pk / sc.p * 60 / (2 * math.pi)),
               i_peak_A=round(coil.i_pk, 3), vbus_peak_V=round(getattr(coil, 'vc_pk', 0.0), 1), creep_mm_s=None if creep is None else round(creep * 1000, 3),
               thread_load_min_N=round(fa_min, 1) if fa_min < 1e8 else None,
               clashes={k_: dict(v, fmax=round(v['fmax'], 1)) for k_, v in sorted(hist.items(), key=lambda kv: kv[1]['t0'])})
    if impact:
        vi = impact['v']
        res['impact']['KE_carriage_J'] = round(0.5 * mass * vi * vi, 2)
        res['impact']['KE_rotor_J'] = round(0.5 * LM.J_TOTAL * (vi / sc.p) ** 2, 2)
    if a.out:
        json.dump(dict(result=res, trace=rec), open(a.out, 'w'))
    print(json.dumps(res))
    if frames:
        import subprocess
        h, w_ = frames[0].shape[:2]
        p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s',
                              '%dx%d' % (w_, h), '-r', str(a.vid_fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt',
                              'yuv420p', '-crf', '26', a.video], stdin=subprocess.PIPE)
        for f in frames:
            p.stdin.write(f.tobytes())
        p.stdin.close()
        p.wait()


if __name__ == '__main__':
    main()

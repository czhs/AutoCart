"""integration v5: validate BOTH generated MJCFs (MuJoCo 3.3.7, run on gpu-4090 / gpu-3060):
  sim/model/autocart_so100.xml (END_EFFECTOR = so100, DEFAULT) and sim/model/autocart.xml (elbow, FALLBACK).
For each: loads; stands still on a plane at the module's poses (+ payload); TCP site vs the CAD TCP (robot.json tcp_check).
SO-100: (1) static hold torques at the poses (0 / 0.25 / 0.35 kg, x1.0 and x1.2 SO-100 mass) -> SF vs 2.29 N*m (design) and vs the
shipped Torque_Limit; (2) the verified chains replayed (sweep.json chain_traj: grasp -> lift-out -> retract -> drop, 0.25 kg) with
a speed / acceleration-limited setpoint (vmax, 3.1 rad/s^2; stage 50 mm/s, lift 12 mm/s) -> peak torque = dynamic SF, tracking;
(3) gate M1 / SIM1 tip push at the TCP at the high pick (r 339, z 800) with 0.35 kg (x1.0 / x1.2), +4 kg basket, 1 deg floor slope.
Elbow: the v4 poses (+0.5 kg) + the same tip push at HIGH_REACH for comparison.
    python validate_v5.py <proj> <outdir> [so100|elbow|both]
"""
import json, math, os, sys
sys.path.insert(0, os.path.expanduser("~/autocart"))
try:
    import mjgl  # noqa: F401  (headless EGL; must precede mujoco)
except Exception:
    pass
import numpy as np
import mujoco

PROJ, OUTD = sys.argv[1], sys.argv[2]
WHICH = sys.argv[3] if len(sys.argv) > 3 else "both"
os.makedirs(OUTD, exist_ok=True)
CAP, STALL = 2.29, 2.94
SO_J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
TORQ_PCT = dict(shoulder_pan=35.0, shoulder_lift=100.0, elbow_flex=100.0, wrist_flex=100.0, wrist_roll=50.0, gripper=50.0)
VMAX = dict(shoulder_pan=1.2, shoulder_lift=1.2, elbow_flex=1.4, wrist_flex=1.8, wrist_roll=2.0, gripper=2.0)
ACC = 3.1


def plane_model(xml, slope_deg=0.0, slope_dir=(1.0, 0.0)):
    world = mujoco.MjSpec()
    world.option.timestep = 0.002
    world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    world.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    world.option.impratio = 10
    if slope_deg:
        s = math.sin(math.radians(slope_deg)); c = math.cos(math.radians(slope_deg))
        world.option.gravity = [9.81 * s * slope_dir[0], 9.81 * s * slope_dir[1], -9.81 * c]   # robot on a slope falling toward slope_dir
    g = world.worldbody.add_geom(name="gnd_floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
    g.friction = [0.8, 0.005, 0.0001]
    world.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1])
    world.worldbody.add_camera(name="cam_iso", pos=[1.6, -1.4, 1.3], xyaxes=[0.66, 0.75, 0, -0.38, 0.33, 0.86], fovy=50)
    world.worldbody.add_camera(name="cam_right", pos=[0.0, -2.2, 0.7], xyaxes=[1, 0, 0, 0, 0.1, 1], fovy=45)
    rob = mujoco.MjSpec.from_file(xml)
    base = os.path.dirname(xml)
    for m in rob.meshes:
        m.file = os.path.join(base, rob.meshdir, m.file)
    rob.meshdir = ""
    root = [b for b in rob.worldbody.bodies if b.name == "base_footprint"][0]
    fr = world.worldbody.add_frame(pos=[0, 0, 0.002])
    fr.attach_body(root, "robot/", "")
    return world.compile()


def nid(m, t, n):
    return mujoco.mj_name2id(m, t, "robot/" + n)


def jq(m, n):
    return m.jnt_qposadr[nid(m, mujoco.mjtObj.mjOBJ_JOINT, n)]


def add_point_mass(m, body, mass, p_local):
    """lump a point mass into a body (payload at the TCP, x1.2 mass case); inertia: parallel-axis diagonal terms."""
    b = nid(m, mujoco.mjtObj.mjOBJ_BODY, body)
    m0, c0 = float(m.body_mass[b]), np.array(m.body_ipos[b])
    M = m0 + mass
    c = (m0 * c0 + mass * np.asarray(p_local)) / M
    d0, d1 = c0 - c, np.asarray(p_local) - c
    m.body_inertia[b] += m0 * (d0 @ d0 - d0 * d0) + mass * (d1 @ d1 - d1 * d1)
    m.body_mass[b] = M
    m.body_ipos[b] = c


def scale_so100(m, k):
    for b in range(m.nbody):
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
        if n.startswith("robot/so100_"):
            m.body_mass[b] *= k
            m.body_inertia[b] *= k


def ctrl_hold(m, d):
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) or ""
        if n.endswith("_vel"):                     # SO-100 velocity feed-forward actuators: 0 = damping only
            d.ctrl[a] = 0.0
        elif m.actuator_dyntype[a] == 0 and m.actuator_gaintype[a] == 0 and m.actuator_biastype[a] == 1:   # position servos
            d.ctrl[a] = d.qpos[m.jnt_qposadr[j]]


WREF = {}


def wheels(m, d):
    """firmware zero-speed hold: PD on the wheel angle captured at set_pose (encoder hold), clipped by the actuator ctrlrange
    (DRV8871 ILIM 1.75 N*m at the wheel). Pure speed damping lets the robot creep under a sustained push (v5 finding)."""
    for wa, wj in (("left_wheel_motor", "left_wheel_joint"), ("right_wheel_motor", "right_wheel_joint")):
        a = nid(m, mujoco.mjtObj.mjOBJ_ACTUATOR, wa)
        j = nid(m, mujoco.mjtObj.mjOBJ_JOINT, wj)
        q, v = d.qpos[m.jnt_qposadr[j]], d.qvel[m.jnt_dofadr[j]]
        d.ctrl[a] = -40.0 * (q - WREF.get(wj, q)) - 2.0 * v


def tilt_deg(d, root):
    R = d.xmat[root].reshape(3, 3)
    return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))


def set_pose(m, d, pose):
    mujoco.mj_resetData(m, d)
    for jn, v in pose.items():
        d.qpos[jq(m, jn)] = v
    mujoco.mj_forward(m, d)
    ctrl_hold(m, d)
    for wj in ("left_wheel_joint", "right_wheel_joint"):
        WREF[wj] = float(d.qpos[jq(m, wj)])


def settle(m, d, T, root, extra=None):
    n = int(T / m.opt.timestep)
    p0, vmax, tmax, pen = None, 0.0, 0.0, 0.0
    for i in range(n):
        if extra:
            extra(i)
        wheels(m, d)
        mujoco.mj_step(m, d)
        if i == int(0.5 / m.opt.timestep):
            p0 = d.xpos[root].copy()
        if p0 is not None:
            vmax = max(vmax, float(np.linalg.norm(d.cvel[root][3:])))
        tmax = max(tmax, tilt_deg(d, root))
        for c in range(d.ncon):
            pen = max(pen, -float(d.contact[c].dist))
    drift = float(np.linalg.norm((d.xpos[root] - p0)[:2])) if p0 is not None else 0.0
    return dict(drift_xy_m=round(drift, 6), base_speed_max=round(vmax, 6), tilt_max_deg=round(tmax, 3), max_pen_mm=round(1000 * pen, 3),
                stands_still=bool(drift < 0.002 and vmax < 0.01 and tmax < 5.0))


def act_forces(m, d, prefix="so100_"):
    """total servo torque on each SO-100 joint (position + velocity actuators, clamped by the joint actuatorfrcrange)."""
    return {n: round(float(d.qfrc_actuator[m.jnt_dofadr[nid(m, mujoco.mjtObj.mjOBJ_JOINT, prefix + n)]]), 4) for n in SO_J}


W0 = 4.72      # rad/s, STS3215 12 V no-load speed (ESTIMATE); available torque ~ capability x (1 - |w| / w0)


def render(m, d, cams, prefix):
    try:
        m.vis.global_.offwidth = 1280
        m.vis.global_.offheight = 960
        r = mujoco.Renderer(m, 720, 960)
        opt = mujoco.MjvOption()
        opt.geomgroup[:] = [1, 0, 1, 0, 0, 0]
        out = []
        from PIL import Image
        for c in cams:
            r.update_scene(d, camera=c, scene_option=opt)
            p = f"{prefix}_{c}.png"
            Image.fromarray(r.render()).save(p)
            out.append(os.path.basename(p))
        return out
    except Exception as ex:
        return [f"render failed: {ex}"]


def tip_push(xml, pose, payload, tcp_body, tcp_site, so_scale=1.0, basket=0.0, slope=0.0, ndir=8, Fmax=60.0, T=12.0, tag=""):
    """horizontal force at the TCP site ramped 0 -> Fmax over T s in ndir directions. Logged per direction: the force at 0.5 deg and 2 deg of
    base tilt (rock; LOAD_REQ: <= 2 deg under 10 N), the tilt at 10 N, and the TIP force = tilt > 6 deg (past the front catch caster's
    3.9 deg rock, i.e. the robot goes over). Slope: 1 deg floor tilted toward the push direction."""
    res = []
    for k in range(ndir):
        ang = 2 * math.pi * k / ndir
        u = np.array([math.cos(ang), math.sin(ang), 0.0])
        m = plane_model(xml, slope, (u[0], u[1]))
        if so_scale != 1.0:
            scale_so100(m, so_scale)
        d = mujoco.MjData(m)
        set_pose(m, d, pose)
        tb = nid(m, mujoco.mjtObj.mjOBJ_BODY, tcp_body)
        ts = nid(m, mujoco.mjtObj.mjOBJ_SITE, tcp_site)
        if payload:
            p_loc = d.site_xpos[ts] - d.xpos[tb]
            add_point_mass(m, tcp_body, payload, d.xmat[tb].reshape(3, 3).T @ p_loc)
        root = nid(m, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
        bl = nid(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        bin_ros = np.array([-0.115, -0.205, 0.149])                # CAD bin centre (205, -115) + 35 mm over its floor -> ROS
        mujoco.mj_forward(m, d)

        def basket_load(i):
            d.xfrc_applied[:] = 0
            if basket:
                f = np.array([0, 0, -basket * 9.81])
                d.xfrc_applied[bl, :3] += f
                d.xfrc_applied[bl, 3:] += np.cross(bin_ros - d.xipos[bl], f)
        settle(m, d, 1.5, root, basket_load)
        t0 = tilt_deg(d, root)
        n = int(T / m.opt.timestep)
        f05 = f2 = ftip = fsl = None
        tilt10 = None
        slide = 0.0
        p_start = d.xpos[root].copy()
        for i in range(n):
            F = Fmax * i / n
            basket_load(i)
            f = F * u
            d.xfrc_applied[tb, :3] += f
            d.xfrc_applied[tb, 3:] += np.cross(d.site_xpos[ts] - d.xipos[tb], f)
            wheels(m, d)
            mujoco.mj_step(m, d)
            tl = tilt_deg(d, root) - t0
            slide = float(np.linalg.norm((d.xpos[root] - p_start)[:2]))
            if f05 is None and tl > 0.5:
                f05 = round(F, 2)
            if f2 is None and tl > 2.0:
                f2 = round(F, 2)
            if tilt10 is None and F >= 10.0:
                tilt10 = round(tl, 2)
            if tl > 6.0:
                ftip = round(F, 2)
                break
            if fsl is None and slide > 0.02:
                fsl = round(F, 2)
            if slide > 0.15:
                break
        res.append(dict(dir_deg=round(math.degrees(ang)), dir_ros=[round(float(x), 3) for x in u[:2]], rock_0p5deg_N=f05, rock_2deg_N=f2,
                        tilt_at_10N_deg=tilt10, tip_N=ftip, slide_20mm_N=fsl, slid_m=round(slide, 4),
                        slid_first=bool(fsl is not None and (ftip is None or fsl < ftip))))
    tips = [r["tip_N"] for r in res if r["tip_N"] is not None]
    r2 = [r["rock_2deg_N"] for r in res if r["rock_2deg_N"] is not None]
    mt = min(tips) if tips else None
    return dict(tag=tag, payload=payload, so_scale=so_scale, basket=basket, slope_deg=slope, rows=res,
                min_tip_N=mt, min_dir=[r["dir_deg"] for r in res if mt is not None and r["tip_N"] == mt],
                min_rock_2deg_N=min(r2) if r2 else None, max_tilt_at_10N_deg=max((r["tilt_at_10N_deg"] or 0.0) for r in res))


def store_world(xml, pose):
    """the sim harness store world (sim/harness/loader.build) with this MJCF: loads + stands still at stow."""
    try:
        sys.path.insert(0, os.path.join(PROJ, "sim", "harness"))
        import loader
        mw, dw, info = loader.build(xml)
        d = mujoco.MjData(mw)
        set_pose(mw, d, pose)
        root = nid(mw, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
        st = settle(mw, d, 3.0, root)
        return dict(robot_source=str(info.get("robot_source")), nbody=mw.nbody, nu=mw.nu, **st)
    except Exception as ex:
        import traceback
        return dict(error=repr(ex), tb=traceback.format_exc()[-800:])


# ------------------------------------------------------------------ SO-100
def validate_so100():
    xml = os.path.join(PROJ, "sim", "model", "autocart_so100.xml")
    R = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "robot.json")))["robot"]
    swp = os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "sweep.json")
    SW = json.load(open(swp))["sweep"] if os.path.exists(swp) else {}
    out = dict(xml=xml)
    m = plane_model(xml)
    out.update(nbody=m.nbody, njnt=m.njnt, nu=m.nu, ngeom=m.ngeom, nmesh=m.nmesh,
               joints=[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)],
               actuators={mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a): [round(float(x), 3) for x in m.actuator_forcerange[a]] for a in range(m.nu)})
    root = nid(m, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
    out["mass"] = round(float(m.body_subtreemass[root]), 4)
    poses = {}
    for k, P in R["tcp_check"].items():
        pz = dict(lift_joint=P["lift_joint"], arm_joint=P["arm_joint"], head_pan_joint=0.0)
        pz.update({f"so100_{n}": v for n, v in zip(SO_J, P["so100"])})
        poses[k] = (pz, P["tcp_ros"])
    gb = "so100_gripper"
    runs, tcp_err = [], {}
    for k, (pz, tr) in poses.items():
        for pl in ((0.0, 0.25, 0.35) if k != "stow" else (0.0,)):
            for sc in ((1.0, 1.2) if pl else (1.0,)):
                m = plane_model(xml)
                if sc != 1.0:
                    scale_so100(m, sc)
                d = mujoco.MjData(m)
                set_pose(m, d, pz)
                ts = nid(m, mujoco.mjtObj.mjOBJ_SITE, "gripper_tcp")
                tb = nid(m, mujoco.mjtObj.mjOBJ_BODY, gb)
                if pl == 0.0 and sc == 1.0:
                    tcp_err[k] = round(1000 * float(np.linalg.norm(d.site_xpos[ts] - (np.array(tr) + [0, 0, 0.002]))), 3)
                if pl:
                    add_point_mass(m, gb, pl, d.xmat[tb].reshape(3, 3).T @ (d.site_xpos[ts] - d.xpos[tb]))
                tcp0 = d.site_xpos[ts].copy()
                st = settle(m, d, 3.0, root)
                af = act_forces(m, d)
                worst = max(af, key=lambda j: abs(af[j]) if j != "gripper" else 0)
                sag = 1000 * float(tcp0[2] - d.site_xpos[ts][2])
                runs.append(dict(pose=k, payload=pl, so_scale=sc, **st, so100_torque=af, worst_joint=worst, worst_Nm=af[worst],
                                 sf_static_design=round(CAP / max(1e-6, abs(af[worst])), 2),
                                 limit_margin={j: round(TORQ_PCT[j] / 100 * STALL / max(1e-6, abs(v)), 2) for j, v in af.items() if j != "gripper"},
                                 tcp_sag_mm=round(sag, 2)))
                print(k, pl, sc, worst, af[worst], runs[-1]["sf_static_design"], "sag", round(sag, 2), "still", st["stands_still"], flush=True)
                if k == "pick_high" and pl == 0.25 and sc == 1.0:
                    runs[-1]["renders"] = render(m, d, ["cam_iso", "cam_right"], os.path.join(OUTD, "so100_pick_high_0.25"))
                if k == "stow":
                    runs[-1]["renders"] = render(m, d, ["cam_iso", "cam_right"], os.path.join(OUTD, "so100_stow"))
    out["tcp_site_err_mm"] = tcp_err
    out["holds"] = runs
    # unpowered stow (wheels coast) - the robot must still stand
    m = plane_model(xml); d = mujoco.MjData(m); set_pose(m, d, poses["stow"][0])
    st = settle(m, d, 3.0, root)
    out["stow_settle"] = st
    out["store_world"] = store_world(xml, poses["stow"][0])
    # (2) chain replay with a speed / accel limited setpoint
    out["chains"] = [replay_chain(xml, c, 0.25) for c in SW.get("chain_traj", [])]
    # (3) M1 tip push
    hp = poses["pick_high"][0]
    out["tip"] = [tip_push(xml, hp, 0.35, gb, "gripper_tcp", 1.0, tag="M1 pick_high 0.35 kg"),
                  tip_push(xml, hp, 0.35, gb, "gripper_tcp", 1.2, tag="M1 pick_high 0.35 kg, SO-100 x1.2"),
                  tip_push(xml, hp, 0.35, gb, "gripper_tcp", 1.2, basket=4.0, tag="M1 + 4 kg basket"),
                  tip_push(xml, hp, 0.35, gb, "gripper_tcp", 1.2, slope=1.0, tag="M1 x1.2 on a 1 deg slope toward the push"),
                  tip_push(xml, hp, 0.25, gb, "gripper_tcp", 1.0, tag="pick_high 0.25 kg (item cap)"),
                  tip_push(xml, poses["pick_low"][0], 0.35, gb, "gripper_tcp", 1.2, tag="pick_low 0.35 kg x1.2")]
    for t in out["tip"]:
        print("tip", t["tag"], t["min_tip_N"], t["min_dir"], "rock2", t["min_rock_2deg_N"], "tilt@10N", t["max_tilt_at_10N_deg"], flush=True)
    return out


def replay_chain(xml, C, payload, ramp_s=0.4, loaded_speed=1.0):
    """C: dict(name, samples=[[seg_idx, r, z, q0..q4], ...], segs, loaded). Replays the chain like the so100_driver streams it
    (CONTRACT s10: joint-synchronised linear interpolation, ramped): every waypoint-to-waypoint step takes the time of its slowest
    axis at its speed limit (SO-100 vmax per joint, stage 50 mm/s, lift 12 mm/s); the piecewise-linear setpoint is then smoothed with
    a ramp_s moving average (= vmax / 3.1 rad/s^2, the R4 Acceleration register) and its derivative is the velocity feed-forward.
    The item (payload) is lumped on so100_gripper at the TCP from the first L* sample to the release."""
    m = plane_model(xml)
    d = mujoco.MjData(m)
    S = C["samples"]
    P = np.array([list(r[3:8]) + [r[1] / 1000.0, r[2] / 1000.0] for r in S])
    vmax = np.array([VMAX[n] for n in SO_J[:5]] + [0.050, 0.012])
    dt = m.opt.timestep
    ldk = np.array([bool(C["loaded"][r[0]]) for r in S[1:]])
    seg_t = np.max(np.abs(np.diff(P, axis=0)) / vmax, axis=1) / np.where(ldk, loaded_speed, 1.0)
    seg_t = np.maximum(seg_t, dt)
    tk = np.r_[0.0, np.cumsum(seg_t)]
    tt = np.arange(0.0, tk[-1] + ramp_s + 1.0, dt)
    Q = np.stack([np.interp(tt, tk, P[:, i]) for i in range(7)], axis=1)
    w = max(1, int(ramp_s / dt))
    ker = np.ones(w) / w
    Qf = np.stack([np.convolve(np.r_[np.full(w, Q[0, i]), Q[:, i], np.full(w, Q[-1, i])], ker, mode="same")[w:-w] for i in range(7)], axis=1)
    Vf = np.gradient(Qf, dt, axis=0)
    loaded_k = np.array([bool(C["loaded"][r[0]]) for r in S])
    loaded_t = loaded_k[np.clip(np.searchsorted(tk, tt, side="right") - 1, 0, len(S) - 1)]
    p0 = dict(lift_joint=Qf[0, 6], arm_joint=Qf[0, 5], head_pan_joint=0.0)
    p0.update({f"so100_{n}": v for n, v in zip(SO_J[:5], Qf[0, :5])})
    set_pose(m, d, p0)
    root = nid(m, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
    gb = "so100_gripper"
    tb = nid(m, mujoco.mjtObj.mjOBJ_BODY, gb); ts = nid(m, mujoco.mjtObj.mjOBJ_SITE, "gripper_tcp")
    p_loc = d.xmat[tb].reshape(3, 3).T @ (d.site_xpos[ts] - d.xpos[tb])
    acts = {n: nid(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"so100_{n}_act") for n in SO_J[:5]}
    vacts = {n: nid(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"so100_{n}_vel") for n in SO_J[:5]}
    dofs = {n: m.jnt_dofadr[nid(m, mujoco.mjtObj.mjOBJ_JOINT, f"so100_{n}")] for n in SO_J[:5]}
    a_lift, a_arm = nid(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "lift_act"), nid(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "arm_act")
    peak = {"empty": {n: 0.0 for n in SO_J[:5]}, "loaded": {n: 0.0 for n in SO_J[:5]}}
    track = {"empty": 0.0, "loaded": 0.0}
    sfmin = {"empty": 99.0, "loaded": 99.0}
    settle(m, d, 1.0, root)
    loaded_now = False
    tmax_tilt = 0.0
    for k in range(len(tt)):
        ld = bool(loaded_t[k])
        if ld and not loaded_now:
            add_point_mass(m, gb, payload, p_loc); loaded_now = True
        if not ld and loaded_now:
            add_point_mass(m, gb, -payload, p_loc); loaded_now = False
        key = "loaded" if ld else "empty"
        for i, n in enumerate(SO_J[:5]):
            d.ctrl[acts[n]] = Qf[k, i]
            d.ctrl[vacts[n]] = Vf[k, i]
        d.ctrl[a_arm] = Qf[k, 5]; d.ctrl[a_lift] = Qf[k, 6]
        wheels(m, d)
        mujoco.mj_step(m, d)
        for i, n in enumerate(SO_J[:5]):
            tau = abs(float(d.qfrc_actuator[dofs[n]]))
            peak[key][n] = max(peak[key][n], tau)
            if tau > 0.05:
                sfmin[key] = min(sfmin[key], CAP * max(0.05, 1.0 - abs(float(d.qvel[dofs[n]])) / W0) / tau)
            track[key] = max(track[key], abs(float(d.qpos[jq(m, f"so100_{n}")]) - Qf[k, i]))
        tmax_tilt = max(tmax_tilt, tilt_deg(d, root))
    worst = {k: max(v.values()) for k, v in peak.items()}
    sat = {k: {n: round(v / (TORQ_PCT[n] / 100 * STALL), 2) for n, v in peak[k].items()} for k in peak}
    return dict(name=C["name"], payload=payload, sim_time_s=round(len(tt) * dt, 1), ramp_s=ramp_s, loaded_speed=loaded_speed,
                peak_Nm={k: {n: round(v, 3) for n, v in vv.items()} for k, vv in peak.items()},
                sf_dynamic_design={k: round(CAP / max(1e-6, v), 2) for k, v in worst.items()},
                sf_dynamic_speed_derated={k: round(v, 2) for k, v in sfmin.items()}, peak_over_torque_limit=sat,
                tracking_max_rad={k: round(v, 4) for k, v in track.items()}, tilt_max_deg=round(tmax_tilt, 3))


# ------------------------------------------------------------------ elbow (FALLBACK)
def validate_elbow():
    xml = os.path.join(PROJ, "sim", "model", "autocart.xml")
    out = dict(xml=xml)
    m = plane_model(xml)
    root = nid(m, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
    out.update(nbody=m.nbody, njnt=m.njnt, nu=m.nu, mass=round(float(m.body_subtreemass[root]), 4))
    STOW = dict(lift_joint=0.35, arm_joint=0.0, elbow_joint=math.pi, head_pan_joint=0.0, gripper_joint=0.107)
    HIGH = dict(lift_joint=0.945, arm_joint=0.209, elbow_joint=0.0, head_pan_joint=0.0, gripper_joint=0.0428)
    DROP = dict(lift_joint=0.45, arm_joint=0.06, elbow_joint=math.pi, head_pan_joint=0.0, gripper_joint=0.107)
    runs = []
    for tag, pose, pl in (("stow", STOW, 0.0), ("high_reach_0.5", HIGH, 0.5), ("elbow_drop_0.5", DROP, 0.5)):
        m = plane_model(xml); d = mujoco.MjData(m); set_pose(m, d, pose)
        if pl:
            tb = nid(m, mujoco.mjtObj.mjOBJ_BODY, "forearm_link"); ts = nid(m, mujoco.mjtObj.mjOBJ_SITE, "gripper_tcp")
            add_point_mass(m, "forearm_link", pl, d.xmat[tb].reshape(3, 3).T @ (d.site_xpos[ts] - d.xpos[tb]))
        st = settle(m, d, 3.0, root)
        ts = nid(m, mujoco.mjtObj.mjOBJ_SITE, "gripper_tcp")
        runs.append(dict(tag=tag, payload=pl, **st, tcp=[round(float(v), 4) for v in d.site_xpos[ts]],
                         actuator_force={mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)[6:]: round(float(d.actuator_force[a]), 3) for a in range(m.nu)}))
        print("elbow", tag, st, flush=True)
        if tag == "high_reach_0.5":
            runs[-1]["renders"] = render(m, d, ["cam_iso", "cam_right"], os.path.join(OUTD, "elbow_high_reach_0.5"))
    out["runs"] = runs
    out["store_world"] = store_world(xml, STOW)
    out["tip"] = [tip_push(xml, HIGH, 0.5, "forearm_link", "gripper_tcp", tag="elbow high_reach 0.5 kg"),
                  tip_push(xml, HIGH, 0.5, "forearm_link", "gripper_tcp", basket=4.0, tag="elbow high_reach 0.5 kg + 4 kg basket")]
    for t in out["tip"]:
        print("tip", t["tag"], t["min_tip_N"], t["min_dir"], "rock2", t["min_rock_2deg_N"], "tilt@10N", t["max_tilt_at_10N_deg"], flush=True)
    return out


res = dict(mujoco_version=mujoco.__version__)
if WHICH == "tiptest":
    xml = os.path.join(PROJ, "sim", "model", "autocart_so100.xml")
    R = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "robot.json")))["robot"]
    P = R["tcp_check"]["pick_high"]
    hp = dict(lift_joint=P["lift_joint"], arm_joint=P["arm_joint"], head_pan_joint=0.0)
    hp.update({f"so100_{n}": v for n, v in zip(SO_J, P["so100"])})
    t = tip_push(xml, hp, 0.35, "so100_gripper", "gripper_tcp", 1.2, tag="test")
    for r in t["rows"]:
        print(r)
    print(t["min_tip_N"], t["min_dir"], t["min_rock_2deg_N"], t["max_tilt_at_10N_deg"])
    sys.exit(0)
if WHICH == "tip2":
    xml = os.path.join(PROJ, "sim", "model", "autocart_so100.xml")
    R = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "robot.json")))["robot"]
    P = R["tcp_check"]["pick_high"]
    hp = dict(lift_joint=P["lift_joint"], arm_joint=P["arm_joint"], head_pan_joint=0.0)
    hp.update({f"so100_{n}": v for n, v in zip(SO_J, P["so100"])})
    res["so100_tip2"] = [tip_push(xml, hp, 0.25, "so100_gripper", "gripper_tcp", 1.2, tag="pick_high 0.25 kg (item cap), SO-100 x1.2"),
                         tip_push(xml, hp, 0.25, "so100_gripper", "gripper_tcp", 1.2, slope=1.0, tag="pick_high 0.25 kg x1.2 on a 1 deg slope toward the push")]
    for t in res["so100_tip2"]:
        print("tip", t["tag"], t["min_tip_N"], t["min_dir"], "rock2", t["min_rock_2deg_N"], "tilt@10N", t["max_tilt_at_10N_deg"], flush=True)
    json.dump(res, open(os.path.join(OUTD, "mjcf_validation_v5_tip2.json"), "w"), indent=1)
    print("DONE")
    sys.exit(0)
if WHICH == "chains_slow":
    xml = os.path.join(PROJ, "sim", "model", "autocart_so100.xml")
    SW = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "sweep.json")))["sweep"]
    res["so100_chains_slow"] = []
    for c in SW.get("chain_traj", []):
        for pl, ls, rp in ((0.25, 0.5, 0.6), (0.35, 0.5, 0.6)):
            r = replay_chain(xml, c, pl, ramp_s=rp, loaded_speed=ls)
            print("chain", r["name"], pl, ls, rp, r["sim_time_s"], r["sf_dynamic_design"], r["sf_dynamic_speed_derated"], r["peak_Nm"]["loaded"], r["tracking_max_rad"], flush=True)
            res["so100_chains_slow"].append(r)
    json.dump(res, open(os.path.join(OUTD, "mjcf_validation_v5_chains_slow.json"), "w"), indent=1)
    print("DONE")
    sys.exit(0)
if WHICH == "chains":
    xml = os.path.join(PROJ, "sim", "model", "autocart_so100.xml")
    SW = json.load(open(os.path.join(PROJ, "cad", "out", "integration_data", "v5_so100", "sweep.json")))["sweep"]
    res["so100_chains"] = []
    for c in SW.get("chain_traj", []):
        for pl in (0.25, 0.35):
            r = replay_chain(xml, c, pl)
            print("chain", r["name"], pl, r["sim_time_s"], r["sf_dynamic_design"], r["sf_dynamic_speed_derated"], r["peak_Nm"]["loaded"], r["tracking_max_rad"], flush=True)
            res["so100_chains"].append(r)
    json.dump(res, open(os.path.join(OUTD, "mjcf_validation_v5_chains.json"), "w"), indent=1)
    print("DONE")
    sys.exit(0)
if WHICH in ("so100", "both"):
    res["so100"] = validate_so100()
    json.dump(res, open(os.path.join(OUTD, "mjcf_validation_v5.json"), "w"), indent=1)
if WHICH in ("elbow", "both"):
    res["elbow"] = validate_elbow()
json.dump(res, open(os.path.join(OUTD, "mjcf_validation_v5_%s.json" % WHICH), "w"), indent=1)
print("DONE")

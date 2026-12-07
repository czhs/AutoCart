"""integration v4: Validate sim/model/autocart.xml (native elbow_joint) (run on gpu-4090, MuJoCo 3.3.7): loads, stands still 5 s on a flat floor at STOW and at
HIGH_REACH (+0.5 kg at the TCP), also in the store world via the harness loader; mass/CoM; contacts; renders."""
import json, math, os, sys
sys.path.insert(0, os.path.expanduser("~/autocart"))
import mjgl  # noqa: F401  (headless EGL; must precede mujoco)
import numpy as np
import mujoco

PROJ = sys.argv[1]
OUTD = sys.argv[2]
os.makedirs(OUTD, exist_ok=True)
XML = os.path.join(PROJ, "sim", "model", "autocart.xml")
sys.path.insert(0, os.path.join(PROJ, "sim", "harness"))


def plane_model():
    world = mujoco.MjSpec()
    world.option.timestep = 0.002
    world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    world.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    world.option.impratio = 10
    g = world.worldbody.add_geom(name="gnd_floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
    g.friction = [0.8, 0.005, 0.0001]
    world.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1])
    world.worldbody.add_camera(name="cam_iso", pos=[1.6, -1.4, 1.3], xyaxes=[0.66, 0.75, 0, -0.38, 0.33, 0.86], fovy=50)
    world.worldbody.add_camera(name="cam_right", pos=[0.0, -2.2, 0.7], xyaxes=[1, 0, 0, 0, 0.1, 1], fovy=45)
    rob = mujoco.MjSpec.from_file(XML)
    base = os.path.dirname(XML)
    for m in rob.meshes:
        m.file = os.path.join(base, rob.meshdir, m.file)
    rob.meshdir = ""
    root = [b for b in rob.worldbody.bodies if b.name == "base_footprint"][0]
    fr = world.worldbody.add_frame(pos=[0, 0, 0.002])
    fr.attach_body(root, "robot/", "")
    return world.compile()


def jid(m, n):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + n)


def aid(m, n):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "robot/" + n)


def run(m, pose, payload=0.0, T=5.0, tag="", wheels="hold"):
    d = mujoco.MjData(m)
    mujoco.mj_resetData(m, d)
    for jn, v in pose.items():
        d.qpos[m.jnt_qposadr[jid(m, jn)]] = v
    # finger follows the equality
    gap = pose.get("gripper_joint", None)
    mujoco.mj_forward(m, d)
    ctrl = {"lift_act": "lift_joint", "arm_act": "arm_joint", "pan_act": "head_pan_joint", "grip_act": "gripper_joint", "elbow_act": "elbow_joint"}
    for a, jn in ctrl.items():
        d.ctrl[aid(m, a)] = d.qpos[m.jnt_qposadr[jid(m, jn)]]
    root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/base_footprint")
    arm_b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/forearm_link")
    tcp = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "robot/gripper_tcp")
    p0 = None
    q0 = {jn: float(d.qpos[m.jnt_qposadr[jid(m, jn)]]) for jn in ("lift_joint", "arm_joint", "elbow_joint", "head_pan_joint", "gripper_joint")}
    maxpen, maxv = 0.0, 0.0
    tilt_max = 0.0
    n = int(T / m.opt.timestep)
    settle = int(0.5 / m.opt.timestep)
    for i in range(n):
        d.xfrc_applied[:] = 0
        if payload:
            # 0.5 kg weight at the TCP: force + the moment of applying it at the site instead of the body CoM
            f = np.array([0, 0, -payload * 9.81])
            r = d.site_xpos[tcp] - d.xipos[arm_b]
            d.xfrc_applied[arm_b, :3] = f
            d.xfrc_applied[arm_b, 3:] = np.cross(r, f)
        for wa, wj in (("left_wheel_motor", "left_wheel_joint"), ("right_wheel_motor", "right_wheel_joint")):
            a = aid(m, wa)
            if wheels == "hold":     # firmware zero-speed hold (PI on wheel speed, like the harness), clipped to the ILIM torque
                d.ctrl[a] = -2.0 * d.qvel[m.jnt_dofadr[jid(m, wj)]]
            else:                    # relay open: no drive; gearbox coast drag 0.3 N*m (harness power_cut ESTIMATE)
                d.ctrl[a] = 0.0
                m.dof_frictionloss[m.jnt_dofadr[jid(m, wj)]] = 0.3
        mujoco.mj_step(m, d)
        if i == settle:
            p0 = d.xpos[root].copy()
        if i >= settle:
            maxv = max(maxv, float(np.linalg.norm(d.cvel[root][3:])))
        for c in range(d.ncon):
            maxpen = max(maxpen, -float(d.contact[c].dist))
        R = d.xmat[root].reshape(3, 3)
        tilt_max = max(tilt_max, math.degrees(math.acos(max(-1, min(1, R[2, 2])))))
    R = d.xmat[root].reshape(3, 3)
    drift = float(np.linalg.norm((d.xpos[root] - p0)[:2]))
    contacts = sorted({(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, d.contact[c].geom1) or "?",
                        mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, d.contact[c].geom2) or "?") for c in range(d.ncon)})
    qd = {jn: round(float(d.qpos[m.jnt_qposadr[jid(m, jn)]]) - q0[jn], 6) for jn in q0}
    res = dict(tag=tag, payload=payload, base_xyz=[round(float(v), 5) for v in d.xpos[root]], drift_xy_m_after_settle=round(drift, 6),
               base_speed_max_after_settle=round(maxv, 6), tilt_deg_end=round(math.degrees(math.acos(R[2, 2])), 3),
               pitch_deg=round(math.degrees(math.atan2(-R[2, 0], R[2, 2])), 3), roll_deg=round(math.degrees(math.atan2(R[2, 1], R[2, 2])), 3),
               tilt_max_deg=round(tilt_max, 3), max_penetration_mm=round(1000 * maxpen, 3), joint_drift=qd, wheels=wheels,
               actuator_force={mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a): round(float(d.actuator_force[a]), 3) for a in range(m.nu)},
               contacts=[list(c) for c in contacts], tcp=[round(float(v), 4) for v in d.site_xpos[tcp]],
               stands_still=bool(drift < 0.002 and maxv < 0.01 and tilt_max < 5.0))
    return res, d


def render(m, d, cams, prefix):
    try:
        sys.path.insert(0, os.path.expanduser("~/autocart"))
        import mjgl  # noqa: F401
        m.vis.global_.offwidth = 1280
        m.vis.global_.offheight = 960
        r = mujoco.Renderer(m, 720, 960)
        opt = mujoco.MjvOption()
        opt.geomgroup[:] = [1, 0, 1, 0, 0, 0]
        paths = []
        for c in cams:
            r.update_scene(d, camera=c, scene_option=opt)
            img = r.render()
            from PIL import Image
            p = f"{prefix}_{c}.png"
            Image.fromarray(img).save(p)
            paths.append(p)
        return paths
    except Exception as ex:
        return [f"render failed: {ex}"]


out = {}
m = plane_model()
out["mujoco_version"] = mujoco.__version__
out["nbody"], out["njnt"], out["nu"], out["ngeom"], out["nmesh"] = m.nbody, m.njnt, m.nu, m.ngeom, m.nmesh
out["joints"] = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)]
out["actuators"] = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a): dict(ctrlrange=[round(float(x), 4) for x in m.actuator_ctrlrange[a]],
                                                                                 forcerange=[round(float(x), 4) for x in m.actuator_forcerange[a]]) for a in range(m.nu)}
rid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/base_footprint")
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
out["mass"] = round(float(m.body_subtreemass[rid]), 4)
out["com_stow_ros"] = [round(float(v), 4) for v in d.subtree_com[rid]]
STOW = dict(lift_joint=0.35, arm_joint=0.0, elbow_joint=math.pi, head_pan_joint=0.0, gripper_joint=0.107)
DEFAULT = dict(lift_joint=0.60, arm_joint=0.15, elbow_joint=0.0, head_pan_joint=0.0, gripper_joint=0.0749)
HIGH = dict(lift_joint=0.92, arm_joint=0.209, elbow_joint=0.0, head_pan_joint=math.radians(90), gripper_joint=0.0428)
DROP = dict(lift_joint=0.45, arm_joint=0.06, elbow_joint=math.pi, head_pan_joint=0.0, gripper_joint=0.107)
runs = []
for tag, pose, pl, wh in (("plane_stow", STOW, 0.0, "hold"), ("plane_default", DEFAULT, 0.0, "hold"), ("plane_high_reach", HIGH, 0.0, "hold"),
                          ("plane_high_reach_payload", HIGH, 0.5, "hold"), ("plane_elbow_drop_payload", DROP, 0.5, "hold"),
                          ("plane_stow_unpowered", STOW, 0.0, "coast")):
    m = plane_model()
    r, dd = run(m, pose, pl, tag=tag, wheels=wh)
    if tag in ("plane_stow", "plane_high_reach_payload", "plane_elbow_drop_payload"):
        r["com_ros"] = [round(float(v), 4) for v in dd.subtree_com[rid]]
        r["renders"] = render(m, dd, ["cam_iso", "cam_right"], os.path.join(OUTD, tag))
    runs.append(r)
    print(json.dumps({k: v for k, v in r.items() if k != "contacts"}), flush=True)
    print("  contacts", r["contacts"], flush=True)
out["runs"] = runs
# store world via the harness loader
try:
    import loader
    mw, dw, info = loader.build(XML)
    out["store_world"] = dict(robot_source=info["robot_source"], nbody=mw.nbody, nu=mw.nu)
    for tag, pose, pl, wh in (("store_world_stow", STOW, 0.0, "hold"), ("store_world_high_reach_payload", HIGH, 0.5, "hold"),
                              ("store_world_stow_unpowered", STOW, 0.0, "coast")):
        mw, dw, info = loader.build(XML)
        r, _ = run(mw, pose, pl, tag=tag, wheels=wh)
        runs.append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "contacts"}), flush=True)
        print("  contacts", r["contacts"], flush=True)
except Exception as ex:
    import traceback
    out["store_world"] = dict(error=repr(ex), tb=traceback.format_exc())
    print("store world failed", ex, flush=True)
out["runs"] = runs
json.dump(out, open(os.path.join(OUTD, "mjcf_validation.json"), "w"), indent=1)
print("ALL_STILL", all(r["stands_still"] for r in runs))

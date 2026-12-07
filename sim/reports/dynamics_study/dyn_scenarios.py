"""Dynamics study scenarios (tip-over, braking, turning, TCP push, arm cycling, terrain) layered on sim/harness.

Importing this module registers extra scenarios into harness `scenarios.SCENARIOS` (the harness files are not edited).
All controllers here apply the FIT0185 torque-speed curve every tick (the stock harness only caps torque at ILIM,
which lets a wheel make full ILIM torque at any speed): available motoring torque
    tau(w) = min(ILIM torque, kt * (V_eff - ke*|w|) / R),  V_eff = 12.0 V (ESP32 duty cap min(1, 12/VSW))
Braking (plugging) torque stays capped at ILIM.  People (mocap) are parked out of the world in every run here.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(SIM, "harness"))
import scenarios as S  # noqa: E402
from scenarios import FEAT, FORBID, heading_hold, scenario  # noqa: E402

KT, R_OHM, KE, V_EFF = 0.66, 1.714, 1.31, 12.0

# poses: lift = z_arm (m), arm = reach (m), payload kg at the TCP
POSES = {
    "stow": dict(lift_joint=0.30, arm_joint=0.0, payload=0.0),
    "travel045": dict(lift_joint=0.45, arm_joint=0.0, payload=0.5),
    "raised090": dict(lift_joint=0.90, arm_joint=0.0, payload=0.5),
    "high_reach": dict(lift_joint=0.975, arm_joint=0.339, payload=0.5),
    "low_reach": dict(lift_joint=0.35, arm_joint=0.339, payload=0.5),
}


def joints_of(pose):
    p = POSES[pose]
    return dict(lift_joint=p["lift_joint"], arm_joint=p["arm_joint"], head_pan_joint=0.0, gripper_joint=0.03)


# ------------------------------------------------------------------------------------------------ helpers
def motor_curve(sim):
    r, m = sim.robot, sim.m
    if not hasattr(sim, "_ilim_T"):
        sim._ilim_T = {jn: float(m.actuator_ctrlrange[r.act[jn], 1]) for jn in ("left_wheel_joint", "right_wheel_joint")}
    for jn in ("left_wheel_joint", "right_wheel_joint"):
        a = r.act[jn]
        il = sim._ilim_T[jn]
        w = r.qd(jn)
        lim = max(0.0, min(il, KT * (V_EFF - KE * abs(w)) / R_OHM))
        m.actuator_ctrlrange[a] = (-il, lim) if w >= 0 else (-lim, il)


def no_people(sim):
    for k, (p, mid) in enumerate(sim.people_mocap):
        sim.d.mocap_pos[mid] = [40.0 + 2 * k, 40.0, 0.0]
    sim.people_mocap = []


LIDAR_Z = 0.185          # scan plane height (m)


def probe(sim):
    """Per control tick (rev2): drive-wheel normal forces (traction gate) and base pitch (nod, lidar plane).
    Marks: lowtrac_max_s / lowtrac_total_s = longest / total time a drive wheel carries < 20 % of its static load
    (after 0.35 s); nod_max_deg (nose down), pitch_up_max_deg, pitch_gt1_s; lidar_floor_hit_m = 0.185/tan(max nose-down)."""
    import mujoco
    m, d = sim.m, sim.d
    pr = getattr(sim, "_pr", None)
    if pr is None:
        wg = {}
        for g in range(m.ngeom):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if n.endswith("/left_wheel") or n.endswith("/right_wheel"):
                wg[g] = "L" if "left" in n else "R"
        pr = sim._pr = dict(wg=wg, ref={"L": [], "R": []}, run={"L": 0.0, "R": 0.0}, mx=0.0, tot=0.0, nod=0.0, up=0.0,
                            p1=0.0, f6=np.zeros(6))
    N = {"L": 0.0, "R": 0.0}
    for i in range(d.ncon):
        c = d.contact[i]
        side = pr["wg"].get(c.geom1) or pr["wg"].get(c.geom2)
        if side:
            mujoco.mj_contactForce(m, d, i, pr["f6"])
            N[side] += abs(float(pr["f6"][0]))
    dt = 0.01
    if 0.15 <= sim.t <= 0.32:
        for k in N:
            pr["ref"][k].append(N[k])
    elif sim.t > 0.35:
        low = False
        for k in N:
            ref = (sum(pr["ref"][k]) / len(pr["ref"][k])) if pr["ref"][k] else 30.0
            if N[k] < 0.2 * ref:
                pr["run"][k] += dt
                low = True
            else:
                pr["run"][k] = 0.0
            pr["mx"] = max(pr["mx"], pr["run"][k])
        if low:
            pr["tot"] += dt
        sim.mark("lowtrac_max_s", round(pr["mx"], 3))
        sim.mark("lowtrac_total_s", round(pr["tot"], 3))
    # pitch: nose-down positive (body x axis below the horizon)
    q = d.xquat[sim.robot.root]
    w, x, y, z = (float(v) for v in q)
    xz = 2 * (x * z - w * y)                       # z component of the body x axis
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -xz))))
    if sim.t > 0.35:
        pr["nod"] = max(pr["nod"], pitch)
        pr["up"] = max(pr["up"], -pitch)
        if abs(pitch) > 1.0:
            pr["p1"] += dt
        sim.mark("nod_max_deg", round(pr["nod"], 2))
        sim.mark("pitch_up_max_deg", round(pr["up"], 2))
        sim.mark("pitch_gt1_s", round(pr["p1"], 2))
        sim.mark("lidar_floor_hit_m", round(LIDAR_Z / math.tan(math.radians(pr["nod"])), 2) if pr["nod"] > 0.3 else None)


def with_curve(fn):
    """Wrap a controller: park people, apply the motor curve every tick, keep ticking after the script ends."""
    def ctl(sim):
        no_people(sim)
        motor_curve(sim)
        for _ in fn(sim):
            motor_curve(sim)
            probe(sim)
            yield
        while True:
            motor_curve(sim)
            probe(sim)
            yield
    return ctl


def wait(sim, s):
    t_end = sim.t + s
    while sim.t < t_end:
        yield


def move_joints(sim, timeout=60.0, **targets):
    for jn, q in targets.items():
        sim.robot.move_joint(jn, q)
    t_end = sim.t + timeout
    while sim.t < t_end and not all(sim.robot.at_target(j, 3e-3) for j in targets):
        yield


STAB_CHECKS = dict(no_tip=True, min_dynamic_margin=S.LIMITS["min_dynamic_margin"], reach_goal=True,
                   collisions_forbidden=FORBID + ("antitip_touch",))


# ------------------------------------------------------------------------------------------------ braking
def _brake(sim):
    r, P = sim.robot, sim.params
    v = P["v"] * P["dir"]
    yield from wait(sim, 0.4)
    r.a_lin = P.get("acc", 0.5)
    _, _, yaw0 = r.pose2d()
    t_end = sim.t + abs(v) / r.a_lin + 1.5
    while sim.t < t_end:
        r.cmd_vel(v, heading_hold(sim, yaw0))
        yield
    vb = r.body_vel()[0]
    sim.mark("v_at_stop", round(vb, 4))
    x0, y0, _ = r.pose2d()
    sim.note(f"stop: {P['mode']} {P.get('decel', '')}")
    sim.mark("t_stop", round(sim.t, 3))
    if P["mode"] == "ramp":
        r.a_lin = P["decel"]
        r.cmd_vel(0.0, 0.0)
    else:
        r.estop(P["mode"])
    yield from wait(sim, 3.0)
    x1, y1, _ = r.pose2d()
    sim.mark("stop_distance_m", round(math.hypot(x1 - x0, y1 - y0), 4))
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", abs(vb) > 0.85 * abs(v))


def add_brake(pose, v, mode, decel, direction):
    name = f"brk_{pose}_v{v:.2f}_{mode}{'' if decel is None else f'{decel:.1f}'}_{'fwd' if direction > 0 else 'rev'}"
    spawn = (-1.5, -1.9, 0.0) if direction > 0 else (2.0, -1.9, 0.0)
    scenario(name, spawn=spawn, joints=joints_of(pose), payload_kg=POSES[pose]["payload"], duration=8.5,
             cams=("follow",), kind="dyn_brake",
             params=dict(v=v, mode=mode, decel=decel, dir=direction, pose=pose), checks=STAB_CHECKS)(with_curve(_brake))
    return name


# ------------------------------------------------------------------------------------------------ turning
def _turn(sim):
    r, P = sim.robot, sim.params
    w = P["w"] * P["dir"]
    yield from wait(sim, 0.4)
    r.a_lin, r.a_ang = P.get("acc", 0.4), P.get("alpha", 2.0)
    t_end = sim.t + P.get("t_turn", 5.0)
    wmax = 0.0
    while sim.t < t_end:
        r.cmd_vel(P.get("v", 0.0), w)
        wmax = max(wmax, abs(r.body_vel()[1]))
        yield
    sim.mark("w_achieved", round(wmax, 3))
    sim.note(f"stop: {P['stop']}")
    if P["stop"] == "ramp":
        r.cmd_vel(0.0, 0.0)
    else:
        r.estop(P["stop"])
    yield from wait(sim, 3.0)
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", wmax >= 0.9 * abs(w))


def add_turn(pose, w, direction, stop="ramp", v=0.0, alpha=2.0):
    name = f"trn_{pose}_v{v:.2f}_w{w:.1f}_{'L' if direction > 0 else 'R'}_{stop}_a{alpha:.0f}"
    scenario(name, spawn=(0.5, -1.9, 0.0) if v == 0 else (-1.6, -1.6, 0.0), joints=joints_of(pose),
             payload_kg=POSES[pose]["payload"], duration=9.5, cams=("follow",), kind="dyn_turn",
             params=dict(w=w, dir=direction, stop=stop, v=v, alpha=alpha, pose=pose),
             checks=STAB_CHECKS)(with_curve(_turn))
    return name


# ------------------------------------------------------------------------------------------------ TCP push
def _push_dir(sim, P):
    """rev2: the direction is fixed in the WORLD at the push start (robot-frame angle P['dir'] at that instant). rev1
    re-evaluated it in the robot frame every tick, which makes a push 'follow' a robot that yaws (artefact once a drive
    wheel unloads on the 4-point corner-caster stance)."""
    if not hasattr(sim, "_push_yaw0"):
        sim._push_yaw0 = sim.robot.pose2d()[2]
    yaw = sim._push_yaw0
    if P["dir"] == "down":
        return np.array([0.0, 0.0, -1.0])
    if P["dir"] == "up":
        return np.array([0.0, 0.0, 1.0])
    th = math.radians(float(P["dir"])) + yaw
    return np.array([math.cos(th), math.sin(th), 0.0])


def _push(sim):
    """step: 10 N (param F) for 3 s, release.  ramp: 1 N/s until tilt > 30 deg (tipped) or 60 N.
    The arm axis is held rigid (worst case for tipping: at full reach an outward pull lands on the hard stop)."""
    r, P = sim.robot, sim.params
    r.rigid_axes = {"arm_joint"}
    yield from wait(sim, 1.0)
    if P["kind"] == "step":
        sim.note(f"step {P['F']} N dir {P['dir']}")
        t0 = sim.t
        worst = 1e9
        max_tilt = 0.0
        p0 = sim.d.site_xpos[r.site["gripper_tcp"]].copy()
        dmax = 0.0
        while sim.t < t0 + 3.0:
            r.push_N = P["F"] * _push_dir(sim, P)
            worst = min(worst, sim.tip["fp_static"])
            max_tilt = max(max_tilt, r.tilt_deg())
            dmax = max(dmax, float(np.linalg.norm(sim.d.site_xpos[r.site["gripper_tcp"]] - p0)))
            yield
        sim.mark("tcp_disp_mm", round(1000 * dmax, 1))
        sim.mark("tilt_under_push_deg", round(max_tilt, 2))
        sim.mark("rocked", bool(sim.metrics.counts.get("antitip_touch")) or max_tilt > 1.0)
        r.push_N = np.zeros(3)
        yield from wait(sim, 2.0)
    else:
        sim.note(f"ramp 1 N/s dir {P['dir']}")
        t0 = sim.t
        f_rock = f_fp = f_tip = None
        while sim.t < t0 + 60.0:
            F = 1.0 * (sim.t - t0)
            r.push_N = F * _push_dir(sim, P)
            tip = sim.tip
            if f_rock is None and (tip["n_support"] < 3 or tip["static"] < 0):
                f_rock = round(F, 2)
            if f_fp is None and tip["fp_static"] < 0:
                f_fp = round(F, 2)
            if r.tilt_deg() > 30.0:
                f_tip = round(F, 2)
                break
            yield
        sim.mark("F_rock_N", f_rock)
        sim.mark("F_footprint_N", f_fp)
        sim.mark("F_tip_N", f_tip)
        r.push_N = np.zeros(3)
        yield from wait(sim, 0.5)
        sim.abort = True
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", True)


def add_push(pose, direction, kind="step", F=10.0):
    name = f"psh_{kind}_{pose}_{direction}" + ("" if (kind != "step" or F == 10.0) else f"_F{F:g}")
    scenario(name, spawn=(0.5, -1.9, 0.0), joints=joints_of(pose), payload_kg=POSES[pose]["payload"],
             duration=7.0 if kind == "step" else 63.0, cams=("follow",), kind="dyn_push",
             params=dict(kind=kind, F=F, dir=direction, pose=pose),
             checks=dict(no_tip=True, collisions_forbidden=FORBID) if kind == "step" else dict())(with_curve(_push))
    return name


# ------------------------------------------------------------------------------------------------ arm cycle at the high shelf
def _arm_cycle(sim):
    r, P = sim.robot, sim.params
    yield from wait(sim, 0.5)
    r.vmax["arm_joint"], r.amax["arm_joint"] = P["arm_v"], P["arm_a"]
    hi = r.joint_range("arm_joint")[1] - 0.003
    for _ in range(2):
        yield from move_joints(sim, timeout=10.0, arm_joint=hi)
        yield from wait(sim, 0.3)
        yield from move_joints(sim, timeout=10.0, arm_joint=0.0)
        yield from wait(sim, 0.3)
    sim.note("crash into the outer stop at the firmware cap speed, crash thrust")
    r.stepper_eff_key = "eff_crash"
    a = r.act["arm_joint"]
    lo, hi_r = r.joint_range("arm_joint")
    sim.m.actuator_ctrlrange[a] = (lo - 0.05, hi_r + 0.05)
    r.move_joint("arm_joint", hi_r + 0.03)
    peak = 0.0
    t_end = sim.t + 5.0
    while sim.t < t_end:
        peak = max(peak, sim.metrics.limit_force("arm_joint"))
        yield
    sim.mark("arm_stop_peak_N", round(peak, 1))
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", True)


def add_arm_cycle(arm_v, arm_a, lift=0.975):
    name = f"arm_cycle_z{lift:.3f}_v{arm_v:.2f}_a{arm_a:.1f}"
    scenario(name, spawn=(0.5, -1.9, 0.0), joints=dict(lift_joint=lift, arm_joint=0.0, head_pan_joint=0.0,
                                                       gripper_joint=0.03),
             payload_kg=0.5, duration=30.0, cams=("follow",), kind="dyn_arm",
             params=dict(arm_v=arm_v, arm_a=arm_a, lift=lift),
             checks=dict(no_tip=True, min_dynamic_margin=S.LIMITS["min_dynamic_margin"],
                         collisions_forbidden=FORBID + ("antitip_touch",)))(with_curve(_arm_cycle))
    return name


# ------------------------------------------------------------------------------------------------ terrain
Y0_OBLIQUE = 0.12      # path offset toward the mast side so the swept band [-0.407 (arm spine), +0.215 (e-stop)] is
                       # centred in a 0.90 m door at 30 deg (y0 = 0 puts the spine into the south jamb: baseline runs)


def _cross(sim):
    r, P = sim.robot, sim.params
    yield from wait(sim, 0.3)
    _, _, yaw0 = r.pose2d()
    sgn = P["sgn"]
    t_end = sim.t + 20.0
    r.a_lin = 0.4
    while sim.t < t_end:
        x, _, _ = r.pose2d()
        if (x - P["x_goal"]) * sgn >= 0:
            break
        r.cmd_vel(P["v"], heading_hold(sim, yaw0))
        yield
    r.cmd_vel(0.0, 0.0)
    sim.mark("goal_reached", (r.pose2d()[0] - P["x_goal"]) * sgn >= 0)
    sim.mark("t_cross", round(sim.t, 2))
    yield from wait(sim, 1.0)
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))


TERRAIN = {   # feature: (feature x, cams)
    "threshold13": (FEAT["threshold"]["x"], ("cam_threshold", "follow")),
    "lip6": (FEAT["lip"]["x"], ("cam_lip", "follow")),
    "elev_enter": (FEAT["elevator"]["landing_edge_x"], ("cam_elevator", "follow")),
    "elev_exit": (FEAT["elevator"]["landing_edge_x"], ("cam_elevator", "cam_elevator_cab")),
}


def add_cross(feat, yaw_deg, v, mu=None, tau=None):
    """Straight (yaw 0, path on the door centre line) or oblique crossing. Oblique door paths are offset so the swept
    band is centred in the 0.90 m opening (Y0_OBLIQUE); in the elevator (1.40 m cab) the oblique run starts/ends
    0.45-0.6 m from the sill so the robot does not reach the cab walls (a 30 deg entry into a real cab is short)."""
    fx, cams = TERRAIN[feat]
    th = math.radians(yaw_deg)
    if feat == "elev_exit":
        y0 = -0.06 if yaw_deg else 0.0
        hd = math.pi + th
        d0 = 0.6 if yaw_deg else 0.85
        spawn = (fx - d0 * math.cos(hd), y0 - d0 * math.sin(hd), hd)
        params = dict(v=v, x_goal=fx - (0.45 if yaw_deg else 0.55), sgn=-1)
        spawn_z = 0.010
    else:
        y0 = (0.06 if feat == "elev_enter" else Y0_OBLIQUE) if yaw_deg else 0.0
        spawn = (fx - 0.85 * math.cos(th), y0 - 0.85 * math.sin(th), th)
        gx = 0.45 if (feat == "elev_enter" and yaw_deg) else (0.75 if feat == "elev_enter" else 0.55)
        params = dict(v=v, x_goal=fx + gx, sgn=1)
        spawn_z = 0.0
    params.update(feat=feat, yaw=yaw_deg)
    name = f"ter_{feat}_yaw{yaw_deg}_v{v:.2f}" + ("" if mu is None else f"_mu{mu}") + ("" if tau is None else f"_tau{tau}")
    mods = {}
    if mu is not None:
        mods["floor_mu"] = mu
    if tau is not None:
        mods["wheel_tau_max"] = tau
    scenario(name, spawn=spawn, spawn_z=spawn_z, joints=joints_of("stow"), duration=14.0 if v > 0.12 else 24.0, cams=cams,
             kind="dyn_terrain",
             params=params, checks=dict(S.TERRAIN_CHECKS))(with_curve(_cross))
    return name, (mods or None)


# ------------------------------------------------------------------------------------------------ self-inflicted forces (rev2)
def _tilt_trip(sim, P):
    return P.get("guard") == "tilt" and sim.robot.tilt_deg() > P.get("trip_deg", 2.0)


def _snag(sim):
    """Gripper caught on a shelf upright while the base creeps.  The snag is a stiff horizontal spring anchored where
    the TCP is when the drive starts (k N/m, 15 N*s/m).  guard: none | watchdog (DRIVE_STALL proxy: wheel torque at
    ILIM with wheel speed < 10 % of command for 0.5 s -> active stop) | tilt (BNO085 tilt > trip_deg -> active stop, then
    back off 20 mm opposite to the motion to unload the snag)."""
    r, P = sim.robot, sim.params
    yield from wait(sim, 0.6)
    tcp = r.site["gripper_tcp"]
    p0 = sim.d.site_xpos[tcp].copy()
    prev = p0.copy()
    k, c = P["k"], 15.0          # gains kept explicit-stable at the 10 ms control tick (k dt^2/m, c dt/m << 1)
    r.a_lin = 0.4
    _, _, yaw0 = r.pose2d()
    w_exp = abs(P["v"]) / r.wheel_r
    state, t_state, stall_t, peak, trip_t = "drive", sim.t, 0.0, 0.0, None
    t_end = sim.t + 7.2          # snag stays attached until just before the scenario ends (8 s)
    il = 1.18
    while sim.t < t_end:
        p = sim.d.site_xpos[tcp].copy()
        vel = (p - prev) / 0.01
        prev = p
        F = -k * (p[:2] - p0[:2]) - c * vel[:2]
        r.push_N = np.array([F[0], F[1], 0.0])
        peak = max(peak, float(np.linalg.norm(F)))
        if state == "drive":
            r.cmd_vel(P["v"], heading_hold(sim, yaw0))
            if P.get("guard") == "watchdog":
                taus = [abs(float(sim.d.actuator_force[r.act[j]])) for j in ("left_wheel_joint", "right_wheel_joint")]
                qds = [abs(r.qd(j)) for j in ("left_wheel_joint", "right_wheel_joint")]
                stalled = max(taus) >= 0.95 * il and min(qds) < 0.1 * w_exp and sim.t - t_state > 0.3
                stall_t = stall_t + 0.01 if stalled else 0.0
                if stall_t >= 0.5:
                    state, trip_t = "stopped", sim.t
                    r.estop("active")
            if _tilt_trip(sim, P):
                state, t_state, trip_t = "backoff", sim.t, sim.t
                r.estop("active")
                r.estop_mode = None
        elif state == "backoff":
            r.a_lin = 1.0
            r.cmd_vel(-0.05 * math.copysign(1.0, P["v"]), heading_hold(sim, yaw0))
            if sim.t - t_state > 0.4:
                state = "stopped"
                r.cmd_vel(0.0, 0.0)
        yield
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    r.push_N = np.zeros(3)       # never leave a stale force applied after the spring stops being updated
    sim.mark("snag_peak_N", round(peak, 1))
    sim.mark("guard_trip_s", None if trip_t is None else round(trip_t, 3))
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", True)


def add_snag(pose, v, guard="none", k=1500.0, trip=2.0):
    name = f"self_snag_{pose}_v{v:+.2f}_{guard}" + ("" if k == 1500.0 else f"_k{k:g}")
    scenario(name, spawn=(0.5, -1.9, 0.0) if v > 0 else (1.0, -1.9, 0.0), joints=joints_of(pose),
             payload_kg=POSES[pose]["payload"], duration=8.0, cams=("follow",), kind="dyn_self",
             params=dict(v=v, guard=guard, k=k, trip_deg=trip, pose=pose),
             checks=dict(no_tip=True))(with_curve(_snag))
    return name


def _board(sim):
    """Gripper driven into a shelf board by the LIFT (dir 'down': lowered onto a board 5 mm below the TCP -> the board
    pushes UP on the TCP; dir 'up': raised into the underside of a board 5 mm above -> pushes DOWN).  Board = unilateral
    spring 3000 N/m + 15 N*s/m with a mu 0.5 stick-friction spring (1500 N/m).  Lift: worst-case crash efficiency (eff 0.5) and the
    recommended 0.6 A run current; the harness stall model (saturated > 20 ms -> lost steps, self-locking screw holds)
    stays on.  guard tilt: BNO085 tilt > trip_deg -> stop the lift and back it off 5 mm."""
    r, P = sim.robot, sim.params
    r.stepper_eff_key = "eff_crash"
    r.mot["steppers"]["lift_joint"]["run_A"] = P.get("lift_A", 0.6)
    yield from wait(sim, 0.8)
    tcp = r.site["gripper_tcp"]
    sg = -1.0 if P["dir"] == "down" else 1.0
    zb = float(sim.d.site_xpos[tcp][2]) + sg * 0.005
    q0 = r.q("lift_joint")
    r.move_joint("lift_joint", q0 + sg * 0.06)
    k, c, mu, kt = 3000.0, 15.0, 0.5, 1500.0    # board + arm compliance; explicit-stable at the 10 ms control tick
    prev = sim.d.site_xpos[tcp].copy()
    anchor = None
    peak = 0.0
    state, trip_t = "move", None
    t_end = sim.t + 8.0          # board stays until just before the scenario ends (9 s)
    while sim.t < t_end:
        p = sim.d.site_xpos[tcp].copy()
        vel = (p - prev) / 0.01
        prev = p
        pen = (zb - p[2]) if sg < 0 else (p[2] - zb)
        if pen > 0:
            vn = -vel[2] if sg < 0 else vel[2]
            Fn = max(0.0, k * pen + c * vn)
            if anchor is None:
                anchor = p[:2].copy()
            Ft = -kt * (p[:2] - anchor)
            nt = float(np.linalg.norm(Ft))
            if nt > mu * Fn and nt > 0:
                Ft *= mu * Fn / nt
                anchor = p[:2] + Ft / kt
            r.push_N = np.array([Ft[0], Ft[1], -sg * Fn])
            peak = max(peak, Fn)
        else:
            anchor = None
            r.push_N = np.zeros(3)
        if state == "move" and _tilt_trip(sim, P):
            state, trip_t = "backoff", sim.t
            r.move_joint("lift_joint", r.q("lift_joint") - sg * 0.005)
        yield
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    r.push_N = np.zeros(3)
    sim.mark("board_peak_N", round(peak, 1))
    sim.mark("lift_stall", r.stall.get("lift_joint"))
    sim.mark("guard_trip_s", None if trip_t is None else round(trip_t, 3))
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))
    sim.mark("goal_reached", True)


def add_board(direction, reach, lift=0.90, guard="none", trip=2.0, lift_A=0.6):
    name = f"self_board_{direction}_z{lift:.2f}_r{reach:.3f}_{guard}" + ("" if lift_A == 0.6 else f"_A{lift_A:g}")
    scenario(name, spawn=(0.5, -1.9, 0.0), joints=dict(lift_joint=lift, arm_joint=reach, head_pan_joint=0.0, gripper_joint=0.03),
             payload_kg=0.0, duration=9.0, cams=("follow",), kind="dyn_self",
             params=dict(dir=direction, reach=reach, lift=lift, guard=guard, trip_deg=trip, lift_A=lift_A),
             checks=dict(no_tip=True))(with_curve(_board))
    return name


# ------------------------------------------------------------------------------------------------ job sets
def jobs():
    """(name, mods) for every run in the study, grouped by set."""
    sets = {k: [] for k in ("brake", "turn", "push", "arm", "terrain")}
    for pose in POSES:
        for v in (0.10, 0.25, 0.39):
            for mode, dec in (("ramp", 0.4), ("ramp", 0.8), ("ramp", 1.5), ("active", None), ("power_cut", None),
                              ("locked", None)):
                for dr in (1, -1):
                    sets["brake"].append((add_brake(pose, v, mode, dec, dr), None))
        for w in (0.5, 1.0, 1.5, 2.0):
            for dr in (1, -1):
                sets["turn"].append((add_turn(pose, w, dr, "ramp"), None))
        for dr in (1, -1):
            for stop in ("active", "locked"):
                sets["turn"].append((add_turn(pose, 2.0, dr, stop), None))
            sets["turn"].append((add_turn(pose, 2.0, dr, "ramp", alpha=6.0), None))
            sets["turn"].append((add_turn(pose, 0.6, dr, "active", v=0.25), None))
            sets["turn"].append((add_turn(pose, 0.6, dr, "locked", v=0.25), None))
        for dr in [str(a) for a in range(0, 360, 30)] + ["down", "up"]:
            sets["push"].append((add_push(pose, dr, "step", 10.0), None))
        for dr in [str(a) for a in range(0, 360, 30)]:
            sets["push"].append((add_push(pose, dr, "ramp"), None))
    for lift in (0.975, 0.35):
        for av in (0.10, 0.20):
            for aa in (0.3, 0.5, 1.0, 2.0):
                sets["arm"].append((add_arm_cycle(av, aa, lift), None))
    for feat in TERRAIN:
        for yaw in (0, 30):
            for v in (0.15, 0.20, 0.25, 0.39):
                for mu in (None, 0.5):
                    sets["terrain"].append(add_cross(feat, yaw, v, mu))
    # ILIM fallback (75 kOhm || 30 kOhm = 2.99 A -> 1.74 N*m at the wheel) on the marginal features at low speed
    sets["ilim"] = []
    for feat in ("threshold13", "elev_enter", "elev_exit"):
        for yaw in (0, 30):
            for v in (0.15, 0.20, 0.25):
                for mu in (None, 0.5):
                    sets["ilim"].append(add_cross(feat, yaw, v, mu, tau=1.74))
    sets["elev30"] = [j for j in sets["terrain"] if j[0].startswith(("ter_elev_enter_yaw30", "ter_elev_exit_yaw30"))]
    # anti-tip fix study: back-sector TCP push + side effects on e-stops and terrain (run once per robot variant)
    fx = []
    for pose in ("raised090", "high_reach"):
        for dr in ("120", "150", "180", "210", "240"):
            fx.append(f"psh_step_{pose}_{dr}")
        for dr in range(0, 360, 30):
            fx.append(f"psh_ramp_{pose}_{dr}")
    for pose in ("stow", "raised090", "high_reach"):
        for nm in ("locked_fwd", "locked_rev", "active_fwd"):
            fx.append(f"brk_{pose}_v0.39_{nm}")
    for nm in ("threshold13_yaw0", "threshold13_yaw30", "lip6_yaw0", "elev_enter_yaw0", "elev_exit_yaw0"):
        fx.append(f"ter_{nm}_v0.25")
        fx.append(f"ter_{nm}_v0.20")
    sets["fix"] = [(n, None) for n in fx]
    # ---- rev2 sets
    # var: the fix set + forward-nod probes (10 N / 7 N / 4 N forward steps at high reach, travel-pose step) per variant
    nod = [add_push("high_reach", "0", "step", F) for F in (4.0, 7.0)] + ["psh_step_high_reach_0", "psh_step_raised090_0",
                                                                          "psh_step_travel045_0", "psh_step_high_reach_270",
                                                                          "psh_step_high_reach_90"]
    sets["var"] = [(n, None) for n in fx + nod]
    # self: self-inflicted forces (snag while driving, lift into a board) with and without the interlocks
    sf = []
    for pose in ("high_reach", "raised090"):
        for v in (0.10, -0.10):
            for guard in ("none", "watchdog", "tilt"):
                sf.append(add_snag(pose, v, guard))
    sf.append(add_snag("high_reach", 0.10, "none", k=800.0))
    sf.append(add_snag("high_reach", 0.10, "tilt", k=800.0))
    sf.append(add_snag("travel045", 0.25, "none"))
    for d_ in ("down", "up"):
        for reach in (0.0, 0.05, 0.339):
            for guard in ("none", "tilt"):
                sf.append(add_board(d_, reach, 0.90, guard))
    sf.append(add_board("down", 0.339, 0.90, "none", lift_A=0.25))
    sets["self"] = [(n, None) for n in sf]
    # terrain2: ILIM fallback fitted (1.74 N*m) on compliant tyres (variant option 'soft'); traction gate from probe()
    sets["terrain2"] = []
    for feat in TERRAIN:
        for yaw in (0, 30):
            for v in (0.15, 0.20, 0.25):
                for mu in (None, 0.5):
                    sets["terrain2"].append(add_cross(feat, yaw, v, mu, tau=1.74))
    # stock ILIM on the same model, for the torque-margin comparison
    sets["terrain2_stock"] = []
    for feat in TERRAIN:
        for yaw in (0, 30):
            for v in (0.15, 0.25):
                for mu in (None, 0.5):
                    sets["terrain2_stock"].append(add_cross(feat, yaw, v, mu))
    # demand: torque the wheels actually need to climb each feature at crawl speed (ILIM raised to 4.4 = stall)
    sets["demand"] = []
    for feat in ("threshold13", "lip6", "elev_enter", "elev_exit"):
        for yaw in (0, 30):
            for v in (0.10, 0.20):
                for mu in (None, 0.5):
                    sets["demand"].append(add_cross(feat, yaw, v, mu, tau=4.4))
    # tausweep: smallest wheel torque limit that still crawls over each feature at 0.10 m/s (no momentum) -> torque SF
    sets["tausweep"] = []
    for feat in ("threshold13", "lip6", "elev_enter", "elev_exit"):
        for yaw in (0, 30):
            for mu in (None, 0.5):
                for tau in (0.6, 0.8, 1.0, 1.18, 1.4, 1.74, 4.4):
                    sets["tausweep"].append(add_cross(feat, yaw, 0.10, mu, tau=tau))
    return sets

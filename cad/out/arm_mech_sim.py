"""AutoCart arm REV5.1 - arm-only MuJoCo mechanism check (arm owner; reads cad/out/arm_report.json for masses/geometry).

Checks every arm mechanism in motion with the REAL REV5 layout and the corrected actuator limits:
  * reach  : prismatic, belt force cap 6 N (TMC2209 Vref), drag gate 3.5 N (Coulomb), 50 mm/s, 0.2 m/s2, stepper rotor inertia
  * elbow  : vertical revolute at (260 + r, -110), forearm 130, gripper 45 below, hard stops at 0 / 180 (TPU-sleeve contact),
             SER0044 #2: hot stall 0.77 N.m, R-E4 profile <= 150 deg/s, <= 10 rad/s2, soft ends 2 deg off the stops
  * gripper: ROTARY driven jaw (hinge at the CAD pivot, 28 mm behind / 37 mm beside the TCP) against a fixed jaw, SER0044
             0.77 N.m hot stall used at 50 % (R-G1/R-G2), item = free cylinder held only by friction (mu 0.5, conservative
             vs the 0.64 tilt gate)
Base motion is an acceleration field (gravity vector tilt) = exact for a rigid base: 2 m/s2 bumps in x / y / z.

Pass: needed peak torque/force SF >= 2 dynamic, >= 3 static; servo-limited runs track within 8 deg (R-E4 flip-done);
item never drops, slip < 2 mm; stop impacts below the 560 N stop rating / 3.
Run (gpu-4090): python arm_mech_sim.py  ->  arm_mech_sim.json next to this file.
"""
import json, math, os, sys
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REP = json.load(open(os.path.join(HERE, "arm_report.json")))
TG = REP["mass_breakdown"]["elbow_turning_group"]                   # turning group (hub, horn, forearm, gripper, cam)
M_TURN, R_CG, J_AX = TG["mass_kg"], TG["cg_radius_mm"] / 1000.0, TG["J_kgm2"]
M_MOV = REP["mass_breakdown"]["moving_stage_plus_elbow_plus_gripper"]["mass_kg"]
TAU_HOT, F_CAP, DRAG = 0.77, 6.0, 3.5
FORE, DROP = 0.130, 0.045
PIV = (0.102, 0.037)            # driven pivot in the forearm frame (CAD GX + 130 - 260, PIV_Y + 110)
FIX_FACE = -0.025               # fixed fin-ray face (y) in the forearm frame
STRIKER_R = 0.036
ROTOR_J, PULLEY_R = 54e-7, 0.00637
DT = 0.0005

I_CG_ZZ = max(J_AX - M_TURN * R_CG ** 2, 1e-5)


def xml(item_m=0.0, item_r=0.025, grip=False, elbow_kp=None, elbow_lim=None, reach_kp=None, reach_lim=None, item_free=False, mu=0.5):
    """Build the model. elbow_kp None = stiff tracking (needed-torque measurement); elbow_lim None = unlimited."""
    ek = elbow_kp or 400.0
    rk = reach_kp or 20000.0
    elim = 'forcelimited="true" forcerange="-%g %g"' % (elbow_lim, elbow_lim) if elbow_lim else ""
    rlim = 'forcelimited="true" forcerange="-%g %g"' % (reach_lim, reach_lim) if reach_lim else ""
    item_rigid = ""
    if item_m > 0 and not item_free:
        item_rigid = '<body name="item_rigid" pos="%g %g %g"><inertial pos="0 0 0" mass="%g" diaginertia="%g %g %g"/></body>' % (
            FORE, FIX_FACE + item_r, -DROP, item_m, *(3 * [0.5 * item_m * item_r ** 2]))   # child body: a geom mass would be ignored next to the explicit inertial
    grip_xml = ""
    if grip:
        # jaws: fixed fin-ray face at y = FIX_FACE; driven finger hinged at PIV, contact flank 7 mm toward -Y from the pivot line
        grip_xml = '''
        <geom name="jaw_fixed" type="box" size="0.035 0.005 0.010" pos="%g %g %g" friction="%g 0.02 0.001" condim="4" mass="0.001"/>
        <body name="jaw_driven" pos="%g %g %g">
          <joint name="grip" type="hinge" axis="0 0 1" range="-0.9 0.9" damping="0.002" armature="0.0002"/>
          <geom name="jaw_drv" type="box" size="0.040 0.005 0.010" pos="0.040 -0.002 0" friction="%g 0.02 0.001" condim="4" mass="0.02"/>
        </body>''' % (FORE + 0.0, FIX_FACE - 0.005, -DROP, mu, PIV[0], PIV[1], -DROP, mu)
    item_body = ""
    if item_m > 0 and item_free:
        item_body = '''
    <body name="item" pos="%g %g %g">
      <freejoint name="item_free"/>
      <geom name="item" type="cylinder" size="%g 0.03" mass="%g" friction="%g 0.02 0.001" condim="4"/>
    </body>''' % (FORE, FIX_FACE + item_r, -DROP, item_r, item_m, mu)
    return f'''
<mujoco model="arm_mech">
  <compiler angle="radian"/>
  <option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast" noslip_iterations="4" cone="elliptic"/>
  <worldbody>
    <body name="reach" pos="0 0 0">
      <joint name="reach" type="slide" axis="1 0 0" range="-0.003 0.342" frictionloss="{DRAG}" armature="{ROTOR_J / PULLEY_R ** 2:.4f}"/>
      <geom type="box" size="0.10 0.012 0.012" pos="-0.06 0 0.04" mass="{M_MOV - M_TURN:.4f}" contype="0" conaffinity="0"/>
      <body name="turn" pos="0 0 0">
        <joint name="elbow" type="hinge" axis="0 0 -1" range="0 3.14159" limited="true" damping="0.002" frictionloss="0.02"
               solreflimit="0.004 1" solimplimit="0.95 0.99 0.001"/>
        <inertial pos="{R_CG:.4f} 0 -0.02" mass="{M_TURN}" diaginertia="0.0003 {I_CG_ZZ:.6f} {I_CG_ZZ:.6f}"/>
        {item_rigid}
        {grip_xml}
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="reach_act" joint="reach" kp="{rk}" kv="{2 * math.sqrt(rk * M_MOV):.1f}" {rlim}/>
    <position name="elbow_act" joint="elbow" kp="{ek}" kv="{max(0.05, 2 * math.sqrt(ek * (J_AX + item_m * (FORE ** 2))) * 0.7):.3f}" {elim}/>
    {'<motor name="grip_act" joint="grip" gear="1" ctrllimited="true" ctrlrange="-0.77 0.77"/>' if grip else ''}
  </actuator>
</mujoco>''', item_body


def build(**kw):
    s, item_body = xml(**kw)
    if item_body:
        # free item is a child of the turning body's frame only at start: place it in world at the TCP (reach 0, elbow 0)
        s = s.replace("</worldbody>", item_body + "\n  </worldbody>")
    m = mujoco.MjModel.from_xml_string(s)
    return m, mujoco.MjData(m)


def trap(q0, q1, vmax, amax, t0=0.0):
    """Trapezoid profile -> (function t -> (q, qd), duration)."""
    d = q1 - q0; s = 1 if d >= 0 else -1; D = abs(d)
    ta = vmax / amax
    if D < vmax * ta:
        ta = math.sqrt(D / amax); vmax = amax * ta; tc = 0.0
    else:
        tc = (D - vmax * ta) / vmax
    T = 2 * ta + tc

    def f(t):
        t -= t0
        if t <= 0: return q0, 0.0
        if t >= T: return q1, 0.0
        if t < ta: return q0 + s * 0.5 * amax * t * t, s * amax * t
        if t < ta + tc: return q0 + s * (0.5 * amax * ta * ta + vmax * (t - ta)), s * vmax
        tr = T - t
        return q1 - s * 0.5 * amax * tr * tr, s * amax * tr
    return f, T


def jid(m, name): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
def aid(m, name): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name)


def limit_force(m, d, j):
    """Total joint-limit constraint force on joint j (N.m for the elbow)."""
    f = 0.0
    for i in range(d.nefc):
        if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT and d.efc_id[i] == j:
            f += abs(d.efc_force[i])
    return f


def run_elbow(item_m=0.0, lim=None, kp=None, q0=2.0, q1=178.0, bump=None, push=None, hold_T=0.0, vmax=150.0, amax_rad=10.0, grav=None, push_rise=0.03):
    """Elbow move q0 -> q1 (deg). bump = (t_from, t_to, (ax, ay, az)) base acceleration (m/s2) applied as -a in gravity.
    push = (force xyz N, point in turn-body frame m). Returns peak |actuator torque|, max tracking error, peak stop torque."""
    m, d = build(item_m=item_m, elbow_lim=lim, elbow_kp=kp)
    je, ae, ar = jid(m, "elbow"), aid(m, "elbow_act"), aid(m, "reach_act")
    f, T = trap(math.radians(q0), math.radians(q1), math.radians(vmax), amax_rad, 0.2)
    d.qpos[m.jnt_qposadr[je]] = math.radians(q0)
    d.ctrl[ae] = math.radians(q0)
    Ttot = 0.2 + T + 0.6 + hold_T
    pk_tau = pk_err = pk_stop = 0.0
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "turn")
    g0 = np.array([0, 0, -9.81])
    while d.time < Ttot:
        q, _ = f(d.time)
        d.ctrl[ae] = q
        g = g0.copy()
        if bump and bump[0] <= d.time < bump[1]:
            g -= np.array(bump[2])
        m.opt.gravity[:] = g
        d.qfrc_applied[:] = 0.0
        if push and d.time > 0.2 + T + 0.1:
            F, p = push
            F = np.array(F, float) * min(1.0, (d.time - 0.3 - T) / max(push_rise, 1e-6))   # ramp (30 ms ~ a hand shove)
            xp = d.xpos[bid] + d.xmat[bid].reshape(3, 3) @ np.array(p)
            mujoco.mj_applyFT(m, d, np.array(F, float), np.zeros(3), xp, bid, d.qfrc_applied)
        mujoco.mj_step(m, d)
        if d.time > 0.2:
            pk_tau = max(pk_tau, abs(d.actuator_force[ae]))
            pk_err = max(pk_err, abs(math.degrees(d.qpos[m.jnt_qposadr[je]] - q)))
            pk_stop = max(pk_stop, limit_force(m, d, je))
    return dict(peak_servo_Nm=round(pk_tau, 3), max_track_err_deg=round(pk_err, 2), peak_stop_Nm=round(pk_stop, 3),
                stop_force_at_striker_N=round(pk_stop / STRIKER_R, 1), final_deg=round(math.degrees(d.qpos[m.jnt_qposadr[je]]), 2))


def run_reach(item_m, elbow_deg, r0=0.0, r1=0.209, lim=None, vmax=0.05, amax=0.2, bump=None):
    m, d = build(item_m=item_m, reach_lim=lim)
    jr, ar, ae = jid(m, "reach"), aid(m, "reach_act"), aid(m, "elbow_act")
    d.qpos[m.jnt_qposadr[jid(m, "elbow")]] = math.radians(elbow_deg); d.ctrl[ae] = math.radians(elbow_deg)
    d.qpos[m.jnt_qposadr[jr]] = r0; d.ctrl[ar] = r0
    f, T = trap(r0, r1, vmax, amax, 0.2)
    pk = pk_err = 0.0
    g0 = np.array([0, 0, -9.81])
    while d.time < 0.2 + T + 0.5:
        q, _ = f(d.time); d.ctrl[ar] = q
        g = g0.copy()
        if bump and bump[0] <= d.time < bump[1]:
            g -= np.array(bump[2])
        m.opt.gravity[:] = g
        mujoco.mj_step(m, d)
        pk = max(pk, abs(d.actuator_force[ar])); pk_err = max(pk_err, abs(d.qpos[m.jnt_qposadr[jr]] - q))
    return dict(peak_force_N=round(pk, 2), max_track_err_mm=round(pk_err * 1000, 2), final_mm=round(d.qpos[m.jnt_qposadr[jr]] * 1000, 1))


def run_grasp(item_m, item_r=0.025, tau=0.385, mu=0.5, flip=True, bump=None, hang_T=0.0):
    """Close the rotary jaw on a free cylinder with tau, then (gravity on) flip 2 -> 178 deg at the R-E4 profile, optional bump."""
    m, d = build(item_m=item_m, item_r=item_r, grip=True, item_free=True, mu=mu)
    je, ae, ag = jid(m, "elbow"), aid(m, "elbow_act"), aid(m, "grip_act")
    jg = jid(m, "grip")
    # open the driven jaw so its flank clears the item, then close with tau (zero-g settle)
    d.qpos[m.jnt_qposadr[jg]] = 0.85
    d.qpos[m.jnt_qposadr[je]] = math.radians(2.0); d.ctrl[ae] = math.radians(2.0)
    a = math.radians(-2.0); x, y = FORE, FIX_FACE + item_r                       # item placed between the jaws at elbow 2 deg
    qa = m.jnt_qposadr[jid(m, "item_free")]
    d.qpos[qa:qa + 3] = [x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a), -DROP]
    d.qpos[qa + 3:qa + 7] = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
    m.opt.gravity[:] = 0
    d.ctrl[ag] = -tau
    while d.time < 0.6:
        mujoco.mj_step(m, d)
    ib = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "item")
    tb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "turn")

    def rel():
        R = d.xmat[tb].reshape(3, 3)
        return R.T @ (d.xpos[ib] - d.xpos[tb])
    p0 = rel()
    g0 = np.array([0, 0, -9.81])
    f, T = trap(math.radians(2.0), math.radians(178.0), math.radians(150.0), 10.0, 1.0) if flip else (lambda t: (math.radians(2.0), 0.0), 0.0)
    t_end = 1.0 + T + 0.8 + hang_T
    worst = 0.0; pk_e = 0.0
    while d.time < t_end:
        g = g0.copy() if d.time > 0.8 else g0 * (d.time - 0.6) / 0.2
        if bump and bump[0] <= d.time < bump[1]:
            g -= np.array(bump[2])
        m.opt.gravity[:] = g
        d.ctrl[ae] = f(d.time)[0]
        mujoco.mj_step(m, d)
        worst = max(worst, float(np.linalg.norm(rel() - p0)))
        pk_e = max(pk_e, abs(d.actuator_force[ae]))
    slip = float(np.linalg.norm(rel() - p0))
    return dict(item_kg=item_m, item_d_mm=round(item_r * 2000), grip_Nm=tau, mu=mu, slip_final_mm=round(slip * 1000, 2),
                slip_peak_mm=round(worst * 1000, 2), dropped=bool(worst > 0.03), elbow_peak_Nm=round(pk_e, 3))


def main():
    out = dict(model=dict(turn_mass_kg=M_TURN, turn_cg_r_mm=R_CG * 1000, turn_J_kgm2=J_AX, moving_mass_kg=M_MOV, elbow_hot_stall_Nm=TAU_HOT,
                          reach_cap_N=F_CAP, reach_drag_N=DRAG, forearm_mm=FORE * 1000, drop_mm=DROP * 1000, mujoco=mujoco.__version__,
                          note="arm-only; base motion as an acceleration field; items rigid at the TCP for the joint-torque runs, free + friction for grasp runs"))
    E = {}
    # 1. needed torque (stiff tracking, unlimited) for flips with 0 / 0.35 / 0.5 kg
    for it in (0.0, 0.35, 0.5):
        E[f"flip_needed_item{it}"] = run_elbow(it)
    # 2. same with base bumps mid-flip (2 m/s2 in x, y, z for 0.3 s)
    for ax, a in (("x", (2, 0, 0)), ("y", (0, 2, 0)), ("z", (0, 0, 2))):
        E[f"flip_bump_{ax}_needed_item0.5"] = run_elbow(0.5, bump=(0.75, 1.05, a))
    # 3. hold at 0 and 180 with a 2 m/s2 sideways base acceleration (static case)
    for q in (2.0, 178.0):
        E[f"hold_{int(q)}_bump_y_item0.5"] = run_elbow(0.5, q0=q, q1=q, bump=(0.3, 0.8, (0, 2, 0)))
    # 4. servo-limited reality: 0.77 N.m cap, servo-like stiffness (full torque at ~5 deg)
    for it in (0.35, 0.5):
        E[f"flip_servo_limited_item{it}"] = run_elbow(it, lim=TAU_HOT, kp=9.0)
        E[f"flip_servo_limited_bump_y_item{it}"] = run_elbow(it, lim=TAU_HOT, kp=9.0, bump=(0.75, 1.05, (0, 2, 0)))
    # 5. finger pushes 6 N at the fingertip (x 0.180, y -0.025 fixed finger), at 2 deg: -X (shelf push) and +Y
    E["push_6N_minusX_fixed_finger_elbow2"] = run_elbow(0.0, q0=2.0, q1=2.0, lim=TAU_HOT, kp=9.0, push=((-6, 0, 0), (0.180, -0.025, -DROP)))
    E["push_6N_minusX_driven_finger_elbow2"] = run_elbow(0.0, q0=2.0, q1=2.0, lim=TAU_HOT, kp=9.0, push=((-6, 0, 0), (0.180, 0.030, -DROP)))
    E["push_6N_minusY_elbow2_into_travel"] = run_elbow(0.0, q0=2.0, q1=2.0, lim=TAU_HOT, kp=9.0, push=((0, -6, 0), (0.180, 0.0, -DROP)))
    # 6. 50 N TCP shove INTO the 0 deg stop with the servo commanded to the stop (worst: soft end lost) -> stop load
    E["shove_50N_into_stop0"] = run_elbow(0.0, q0=0.5, q1=0.5, lim=TAU_HOT, kp=9.0, push=((0, 50, 0), (FORE, 0.0, -DROP)))
    E["shove_50N_into_stop0_STEP_impact"] = run_elbow(0.0, q0=0.5, q1=0.5, lim=TAU_HOT, kp=9.0, push=((0, 50, 0), (FORE, 0.0, -DROP)), push_rise=0.0)
    E["push_6N_minusY_elbow178_into_stop180"] = run_elbow(0.0, q0=178.0, q1=178.0, lim=TAU_HOT, kp=9.0, push=((0, -6, 0), (0.180, 0.0, -DROP)))
    # 7. runaway into a stop at 150 deg/s (servo commanded past the stop: soft end lost) -> stop impact
    E["runaway_into_stop180_item0.5"] = run_elbow(0.5, q0=150.0, q1=185.0, lim=TAU_HOT, kp=9.0)
    out["elbow"] = E

    R = {}
    for it, el in ((0.5, 0.0), (0.35, 180.0), (0.0, 90.0)):
        R[f"needed_item{it}_elbow{int(el)}"] = run_reach(it, el)
        R[f"capped_item{it}_elbow{int(el)}"] = run_reach(it, el, lim=F_CAP)
    R["capped_item0.5_elbow0_bump_x"] = run_reach(0.5, 0.0, lim=F_CAP, bump=(0.8, 1.1, (2, 0, 0)))
    out["reach"] = R

    G = {}
    for it, rr in ((0.35, 0.025), (0.35, 0.015), (0.5, 0.025), (0.2, 0.040)):
        G[f"flip_item{it}_d{int(rr * 2000)}_grip50"] = run_grasp(it, rr)
    G["flip_item0.35_d50_grip50_bump_y"] = run_grasp(0.35, 0.025, bump=(1.6, 1.9, (0, 2, 0)))
    G["hang_1.05kg_d50_grip100_15s"] = run_grasp(1.05, 0.025, tau=TAU_HOT, flip=False, hang_T=15.0)
    G["hang_1.05kg_d50_grip50_15s"] = run_grasp(1.05, 0.025, tau=0.385, flip=False, hang_T=15.0)
    G["flip_item0.35_d50_grip50_mu1.0_artefact_check"] = run_grasp(0.35, 0.025, mu=1.0)
    G["flip_item0.35_d40_grip50_mu0.64"] = run_grasp(0.35, 0.020, mu=0.64)
    G["flip_item0.25_d30_grip50_mu0.64"] = run_grasp(0.25, 0.015, mu=0.64)
    G["flip_item0.35_d30_grip100_mu0.64"] = run_grasp(0.35, 0.015, tau=TAU_HOT, mu=0.64)
    out["gripper"] = G

    # verdicts
    need = max(v["peak_servo_Nm"] for k, v in E.items() if "needed" in k and "flip" in k)
    hold = max(v["peak_servo_Nm"] for k, v in E.items() if k.startswith("hold_"))
    lim_err = max(v["max_track_err_deg"] for k, v in E.items() if "servo_limited" in k)
    stop = max(v["stop_force_at_striker_N"] for v in E.values())
    rneed = max(v["peak_force_N"] for k, v in R.items() if k.startswith("needed"))
    rerr = max(v["max_track_err_mm"] for k, v in R.items() if k.startswith("capped"))
    gw = [v for k, v in G.items() if "grip50" in k and "hang" not in k]
    out["verdict"] = dict(
        elbow_dynamic_sf=round(TAU_HOT / need, 2), elbow_dynamic_pass=TAU_HOT / need >= 2.0,
        elbow_static_hold_sf=round(TAU_HOT / max(hold, 1e-6), 2), elbow_static_pass=TAU_HOT / max(hold, 1e-6) >= 3.0,
        elbow_servo_limited_max_err_deg=lim_err, elbow_tracks_within_8deg=lim_err <= 8.0,
        peak_stop_force_N=stop, stop_rating_N=560, stop_sf=round(560.0 / max(stop, 1e-6), 1),
        reach_needed_peak_N=rneed, reach_sf_vs_cap=round(F_CAP / rneed, 2), reach_capped_max_err_mm=rerr,
        gripper_no_drop={k: not v["dropped"] for k, v in G.items()},
        gripper_flip_worst_slip_mm=max(v["slip_peak_mm"] for v in gw),
    )
    json.dump(out, open(os.path.join(HERE, "arm_mech_sim.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    print(json.dumps(out["verdict"], indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))


if __name__ == "__main__":
    main()

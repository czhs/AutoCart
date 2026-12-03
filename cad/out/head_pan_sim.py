"""Head pan mechanism check in MuJoCo (rev3.3: stop +-120, soft +-117). Inputs from cad/out/head_report.json (pan-stage Izz) or CLI defaults.
Servo = SER0044 position loop capped at 0.77 N.m (hot), joint damping 0.2 N.m.s/rad + 0.05 N.m friction (cable), external stop at
+-133 deg modelled as a joint limit with the TPU sleeve stiffness. Writes cad/out/head_pan_sim.json.  Run: python3 head_pan_sim.py"""
import json, math, os, sys
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
rep = os.path.join(HERE, "head_report.json")
I_PAN = json.load(open(rep))["robustness"]["pan_stage"]["Izz_kgm2"] if os.path.exists(rep) else 2.12e-4
I_PHONE = 5.56e-4
T_HOT, KP, KV, DAMP, FRIC = 0.77, 20.0, 0.25, 0.2, 0.05
STOP_DEG, SOFT_DEG = 120.0, 117.0   # rev3.3: external stop +-120, soft +-117 (head review H3)
STOP = math.radians(STOP_DEG)
K_TPU = 1185.0          # N.m/rad at r 45: TPU 95A sleeve, E ~26 MPa, 45 mm2 on a 2 mm wall -> ~585 kN/m x r^2
DT = 0.0005


def model(I, base_driven=False):
    kacc = K_TPU / I
    sol = f"{-kacc:.1f} {-2 * 0.3 * math.sqrt(kacc):.2f}"
    base = ('<joint name="base_yaw" type="hinge" axis="0 0 1" armature="10"/>' if base_driven else "")
    act_base = ('<position name="base" joint="base_yaw" kp="20000" kv="400"/>' if base_driven else "")
    xml = f"""<mujoco><compiler angle="radian"/><option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast"/>
    <worldbody><body name="base">{base}<geom type="box" size=".05 .05 .01" mass="10" contype="0" conaffinity="0"/>
      <body name="pan" pos="0 0 0.02"><joint name="pan" type="hinge" axis="0 0 1" range="{-STOP} {STOP}" limited="true" damping="{DAMP}"
        frictionloss="{FRIC}" solreflimit="{sol}" solimplimit="0.95 0.99 0.0005"/>
        <inertial pos="0 0 0.03" mass="0.13" diaginertia="{I} {I} {I}"/></body></body></worldbody>
    <actuator><position name="servo" joint="pan" kp="{KP}" kv="{KV}" forcelimited="true" forcerange="{-T_HOT} {T_HOT}"/>{act_base}</actuator></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    return m, mujoco.MjData(m)


def trap(q0, q1, v, a):
    d = q1 - q0; s = abs(d); sg = 1 if d >= 0 else -1
    if s < 1e-12:
        return (lambda t: q0), 0.0
    ta = v / a
    if s < v * ta:
        ta = math.sqrt(s / a); v = a * ta
    tc = (s - v * ta) / v
    T = 2 * ta + tc
    def f(t):
        if t <= 0: return q0
        if t < ta: return q0 + sg * 0.5 * a * t * t
        if t < ta + tc: return q0 + sg * (0.5 * a * ta * ta + v * (t - ta))
        if t < T: tt = T - t; return q1 - sg * 0.5 * a * tt * tt
        return q1
    return f, T


def run_case(name, I, segs, shove=None, base=None, t_end=None):
    m, d = model(I, base_driven=base is not None)
    jp = m.joint("pan"); qa = jp.qposadr[0]; da = jp.dofadr[0]
    d.qpos[qa] = segs[0][0]; mujoco.mj_forward(m, d)
    funcs, t0 = [], 0.0
    for (q0, q1, v, a) in segs:
        f, T = trap(q0, q1, v, a); funcs.append((t0, t0 + T, f)); t0 += T
    t_end = t_end or t0 + 0.5
    pk_act, pk_err, pk_stop, q_max = 0.0, 0.0, 0.0, 0.0
    bid = m.body("pan").id
    for i in range(int(t_end / DT)):
        t = i * DT
        ref = funcs[-1][2](t - funcs[-1][0])
        for (ta, tb, f) in funcs:
            if ta <= t < tb: ref = f(t - ta); break
        d.ctrl[0] = ref
        if base is not None:
            d.ctrl[1] = base(t)
        d.xfrc_applied[bid, 5] = shove(t) if shove else 0.0
        mujoco.mj_step(m, d)
        pk_act = max(pk_act, abs(d.actuator_force[0]))
        if not shove:
            pk_err = max(pk_err, abs(ref - d.qpos[qa]))
        pk_stop = max(pk_stop, abs(d.qfrc_constraint[da]))
        q_max = max(q_max, abs(d.qpos[qa]))
    return dict(case=name, I_kgm2=I, peak_servo_Nm=round(pk_act, 3), servo_SF_hot=round(T_HOT / max(pk_act, 1e-9), 2),
                peak_track_err_deg=round(math.degrees(pk_err), 2), peak_stop_torque_Nm=round(pk_stop, 3),
                peak_stop_force_N_at_r45=round(pk_stop / 0.045, 1), max_abs_pan_deg=round(math.degrees(q_max), 2))


R = math.radians
cases = []
S = SOFT_DEG
sweep = [(R(-S), R(S), R(90), 3.0), (R(S), R(-S), R(90), 3.0)]
cases.append(run_case(f"sweep +-{S:.0f} at contract limits 90 deg/s, 3 rad/s2 (C270)", I_PAN, sweep))
cases.append(run_case(f"sweep +-{S:.0f} at 120 deg/s, 10 rad/s2 (misconfigured, info)", I_PAN, [(R(-S), R(S), R(120), 10.0), (R(S), R(-S), R(120), 10.0)]))
cases.append(run_case(f"sweep +-{S:.0f} contract limits, C270 + iPhone (CG 11 mm)", I_PAN + I_PHONE, sweep))
cases.append(run_case(f"calibration error: commanded to {STOP_DEG + 7:.0f} deg (drives into the stop)", I_PAN, [(R(STOP_DEG - 20), R(STOP_DEG + 7), R(90), 3.0)], t_end=2.0))
cases.append(run_case(f"yaw shove 2.5 N.m step for 0.4 s, head parked at the soft end {S:.0f} (backdrives onto the stop)", I_PAN, [(R(S), R(S), R(90), 3.0)],
                      shove=lambda t: 2.5 if 0.1 <= t < 0.5 else 0.0, t_end=1.2))
cases.append(run_case(f"yaw shove 2.5 N.m step at {S:.0f}, C270 + iPhone", I_PAN + I_PHONE, [(R(S), R(S), R(90), 3.0)],
                      shove=lambda t: 2.5 if 0.1 <= t < 0.5 else 0.0, t_end=1.2))
def base_yaw(t):
    f, _ = trap(0.0, 0.45, 1.0, 10.0)          # 0 -> 1 rad/s in 0.1 s, cruise, stop in 0.1 s (a hard yaw jerk of the base)
    return f(t - 0.1)


cases.append(run_case("base yaw jerk 10 rad/s2 to 1 rad/s and stop (pan held at 0)", I_PAN, [(0.0, 0.0, 1.0, 1.0)], base=base_yaw, t_end=1.0))
out = dict(tool=f"MuJoCo {mujoco.__version__}", servo=dict(hot_stall_Nm=T_HOT, kp=KP, kv=KV), joint=dict(damping=DAMP, frictionloss=FRIC),
           stop=dict(deg=STOP_DEG, soft_deg=SOFT_DEG, k_tpu_Nm_rad=K_TPU, design_torque_Nm=2.5), cases=cases)
# lossless upper bound for the shove: all work (2.5 - 0.77 N.m over the soft-to-stop gap) goes into the TPU spring, no gear friction
W = (2.5 - T_HOT) * math.radians(STOP_DEG - SOFT_DEG)
T_bound = math.sqrt(2 * W * K_TPU)
out["shove_energy_bound"] = dict(work_J=round(W, 3), peak_stop_torque_Nm=round(T_bound, 2), peak_force_N_at_r45=round(T_bound / 0.045, 0),
                                 note="ignores the servo gear-train backdrive friction and the hand's own compliance: an upper bound")
dyn = [c for c in cases if "contract" in c["case"] or "base" in c["case"]]
out["verdict"] = dict(pan_dynamic_SF_min=min(c["servo_SF_hot"] for c in dyn), dynamic_SF_ok=all(c["servo_SF_hot"] >= 2.0 for c in dyn),
                      stop_holds=all(c["max_abs_pan_deg"] < 135.0 - 7.2 for c in cases),   # clear of the servo stop even with worst horn clocking
                      peak_stop_force_N_sim=max(c["peak_stop_force_N_at_r45"] for c in cases),
                      peak_stop_force_N_bound=out["shove_energy_bound"]["peak_force_N_at_r45"])
json.dump(out, open(os.path.join(HERE, "head_pan_sim.json"), "w"), indent=1)
print(json.dumps(out, indent=1))

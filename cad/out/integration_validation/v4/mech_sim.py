"""AutoCart integration v4 - mechanism check in MuJoCo on the GENERATED sim/model/autocart.xml (native elbow_joint).

Every mechanism is driven through its real motion profile. Two kinds of runs:
  * DEMAND runs: the actuator force range is opened wide so the logged force is what the mechanism NEEDS; SF = derated
    capability / peak demand (CAP below, from plan/actuators.md).
  * CAPPED runs: the actuator keeps the generated (real) force range; the run must still track its profile / hold its item.
Usage: python mech_sim.py <autocart.xml> <out.json> [all|flip|lift|pan|drive|estop]
"""
import json, math, re, sys
import numpy as np
import mujoco

SRC, OUT = sys.argv[1], sys.argv[2]
KT, R, KE, I0, V = 0.664, 1.71, 1.31, 0.35, 12.0
TAU_ILIM = 1.75                                   # N*m per wheel, DRV8871 ILIM 2.99 A (day 0)
CAP = dict(elbow=0.77, pan=0.77, lift=107.0, arm=5.8, wheel=TAU_ILIM)   # hot SER0044; lift pull-out @0.6 A 360 rpm eta .30; arm @50 mm/s
GRIP_HOT_N = 16.0


def build(mu_floor=1.0, terrain="flat", item_kg=0.0, demand=True, arm_drag=None):
    s = open(SRC).read()
    s = s.replace('meshdir="meshes"', 'meshdir="%s/meshes"' % SRC.rsplit("/", 1)[0])
    s = s.replace('impratio="10"', 'impratio="10" noslip_iterations="10"')
    s = re.sub(r'\s*<geom name="[^"]*_vis" class="visual"[^>]*/>', "", s)
    s = re.sub(r'\s*<geom name="lidar_puck"[^>]*/>', "", s)
    if demand:
        for a in ("lift_act", "arm_act", "pan_act", "elbow_act"):
            s = re.sub(r'(<position name="%s"[^>]*forcerange=")[^"]*"' % a, r'\g<1>-2000 2000"', s)
    s = re.sub(r'(<motor name="(left|right)_wheel_motor"[^>]*ctrlrange=")[^"]*"', r'\g<1>-5 5"', s)
    W = ['<worldbody>', f'<geom name="gnd" type="plane" size="20 20 0.1" pos="0 0 -0.05" friction="{mu_floor} 0.005 0.0001"/>']
    if terrain in ("flat", "sill"):
        W.append(f'<geom name="g0" type="box" pos="2 0 -0.025" size="8 3 0.025" friction="{mu_floor} 0.005 0.0001"/>')
    if terrain == "sill":      # 13 mm threshold, 40 mm deep
        W.append(f'<geom name="sill" type="box" pos="1.0 0 0.0065" size="0.02 3 0.0065" friction="{mu_floor} 0.005 0.0001"/>')
    elif terrain == "lip":     # 6 mm vertical lip, then flat at +6 mm
        W.append(f'<geom name="lip" type="box" pos="3.0 0 -0.022" size="2 3 0.028" friction="{mu_floor} 0.005 0.0001"/>')
    elif terrain == "elev":    # landing ends at x 1.0, 32 mm gap, cab floor +10 mm
        W.append(f'<geom name="g0" type="box" pos="-3 0 -0.025" size="4 3 0.025" friction="{mu_floor} 0.005 0.0001"/>')
        W.append(f'<geom name="g1" type="box" pos="{1.032 + 2} 0 -0.015" size="2 3 0.025" friction="{mu_floor} 0.005 0.0001"/>')
    elif terrain == "ramp":    # 1:12 up from x 0.5
        ang = math.atan(1 / 12)
        W.append(f'<geom name="g0" type="box" pos="-3 0 -0.025" size="3.5 3 0.025" friction="{mu_floor} 0.005 0.0001"/>')
        W.append(f'<geom name="r" type="box" pos="{0.5 + 1.5 * math.cos(ang)} 0 {1.5 * math.sin(ang) - 0.025 * math.cos(ang)}" '
                 f'size="1.5 3 0.025" euler="0 {-ang} 0" friction="{mu_floor} 0.005 0.0001"/>')
    if terrain == "lip":
        W.append(f'<geom name="g0" type="box" pos="-3 0 -0.025" size="4 3 0.025" friction="{mu_floor} 0.005 0.0001"/>')
    itemxml = ""
    if item_kg:
        itemxml = ('<body name="item" pos="0 0 2"><freejoint name="item_free"/>'
                   f'<geom name="item" type="box" size="0.025 0.022 0.05" mass="{item_kg}" contype="1" conaffinity="2" '
                   'friction="0.1 0.005 0.0001" condim="4" rgba="0.9 0.2 0.2 1"/></body>')
    s = s.replace('<worldbody>', "\n".join(W), 1)
    s = s.replace('</worldbody>', itemxml + '\n  </worldbody>', 1)
    if item_kg:
        s = s.replace('</contact>', '</contact>\n  <equality><weld name="hold" body1="item" body2="forearm_link" active="true" solref="0.01 1"/></equality>', 1)
    m = mujoco.MjModel.from_xml_string(s)
    if arm_drag is not None:
        m.dof_frictionloss[m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "arm_joint")]] = arm_drag
    return m


def trap(q0, q1, vmax, amax, t):
    d = q1 - q0
    D = abs(d)
    if D < 1e-9:
        return q1
    sg = 1 if d > 0 else -1
    ta = vmax / amax
    if D < vmax * ta:
        ta = math.sqrt(D / amax); vmax = amax * ta
    tc = (D - vmax * ta) / vmax
    T = 2 * ta + tc
    if t <= 0:
        return q0
    if t >= T:
        return q1
    if t < ta:
        x = 0.5 * amax * t * t
    elif t < ta + tc:
        x = 0.5 * amax * ta * ta + vmax * (t - ta)
    else:
        u = T - t
        x = D - 0.5 * amax * u * u
    return q0 + sg * x


class Run:
    def __init__(self, name, mu_floor=1.0, terrain="flat", item_kg=0.0, grip_N=16.0, finger_mu=0.64, lift=0.45, arm=0.0, elbow=0.0,
                 demand=True, arm_drag=None):
        self.name = name
        self.m = build(mu_floor, terrain, item_kg, demand, arm_drag)
        m = self.m
        self.d = mujoco.MjData(m)
        self.item = bool(item_kg)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.q = {n: m.jnt_qposadr[jid(n)] for n in ("lift_joint", "arm_joint", "elbow_joint", "head_pan_joint", "gripper_joint",
                                                      "left_wheel_joint", "right_wheel_joint")}
        self.v = {n: m.jnt_dofadr[jid(n)] for n in self.q}
        self.a = {n: aid(n) for n in ("left_wheel_motor", "right_wheel_motor", "lift_act", "arm_act", "pan_act", "grip_act", "elbow_act")}
        m.actuator_forcerange[self.a["grip_act"]] = [-grip_N, grip_N]
        for g in ("finger_l", "finger_r"):
            m.geom_friction[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, g)][0] = finger_mu
        d = self.d
        d.qpos[2] = 0.002
        d.qpos[self.q["lift_joint"]] = lift
        d.qpos[self.q["arm_joint"]] = arm
        d.qpos[self.q["elbow_joint"]] = elbow
        d.qpos[self.q["gripper_joint"]] = 0.06
        mujoco.mj_forward(m, d)
        self.fa = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "forearm_link")
        self.root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_footprint")
        gc = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "grasp_centre")
        self.rel = m.site_pos[gc].copy()                     # grasp centre in the forearm frame
        if self.item:
            self.ib = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "item")
            self._place_item()
        self.cmd = dict(lift=lift, arm=arm, elbow=elbow, pan=0.0, grip=0.0 if self.item else 0.06, v=0.0, yaw=0.0)
        self.log = {k: 0.0 for k in ("elbow", "pan", "lift", "arm", "wheel")}
        self.track = {k: 0.0 for k in ("elbow", "pan", "lift", "arm")}
        self.t_ilim = 0.0
        self.slip = 0.0
        self.e_int = [0.0, 0.0]
        self.rel_item0 = None
        self.tilt_max = 0.0

    def _place_item(self):
        m, d = self.m, self.d
        R_ = d.xmat[self.fa].reshape(3, 3)
        p = d.xpos[self.fa] + R_ @ self.rel
        adr = m.jnt_qposadr[m.body_jntadr[self.ib]]
        d.qpos[adr:adr + 3] = p
        q = np.zeros(4); mujoco.mju_mat2Quat(q, R_.flatten()); d.qpos[adr + 3:adr + 7] = q
        m.eq_data[0][0:3] = 0
        m.eq_data[0][3:6] = R_.T @ (d.xpos[self.fa] - p)      # relpose: forearm origin in the item frame (same orientation)
        m.eq_data[0][6:10] = [1, 0, 0, 0]
        m.eq_data[0][10] = 1.0
        mujoco.mj_forward(m, d)

    def item_rel(self):
        d = self.d
        R_ = d.xmat[self.fa].reshape(3, 3)
        return R_.T @ (d.xpos[self.ib] - d.xpos[self.fa])

    def step(self, rec=True):
        m, d = self.m, self.d
        c = self.cmd
        for k, a in (("lift", "lift_act"), ("arm", "arm_act"), ("elbow", "elbow_act"), ("pan", "pan_act"), ("grip", "grip_act")):
            d.ctrl[self.a[a]] = c[k]
        qb = d.qpos[3:7]; yaw = math.atan2(2 * (qb[0] * qb[3] + qb[1] * qb[2]), 1 - 2 * (qb[2] ** 2 + qb[3] ** 2))
        w = 2.0 * (c["yaw"] - yaw) if (c["v"] != 0 or c.get("hold_yaw")) else 0.0
        for i, (jn, an, sgn) in enumerate((("left_wheel_joint", "left_wheel_motor", -1), ("right_wheel_joint", "right_wheel_motor", 1))):
            wr = (c["v"] + sgn * w * 0.19) / 0.045
            om = d.qvel[self.v[jn]]
            e = wr - om
            self.e_int[i] = max(-2, min(2, self.e_int[i] + e * m.opt.timestep))
            tau = 0.6 * e + 3.0 * self.e_int[i]
            if c.get("coast"):
                tau = 0.0
            capv = max(0.0, min(TAU_ILIM, KT * ((V - KE * abs(om)) / R - I0))) if tau * om > 0 else TAU_ILIM
            if abs(tau) >= capv:
                tau = math.copysign(capv, tau)
                if rec and i == 0 and capv > 0:
                    self.t_ilim += m.opt.timestep
            d.ctrl[self.a[an]] = tau
            if rec:
                self.log["wheel"] = max(self.log["wheel"], abs(tau))
        mujoco.mj_step(m, d)
        R_ = d.xmat[self.root].reshape(3, 3)
        if rec:
            self.tilt_max = max(self.tilt_max, math.degrees(math.acos(max(-1, min(1, R_[2, 2])))))
            f = d.actuator_force
            for k, a in (("elbow", "elbow_act"), ("pan", "pan_act"), ("lift", "lift_act"), ("arm", "arm_act")):
                self.log[k] = max(self.log[k], abs(f[self.a[a]]))
            for k, j in (("elbow", "elbow_joint"), ("pan", "head_pan_joint"), ("lift", "lift_joint"), ("arm", "arm_joint")):
                self.track[k] = max(self.track[k], abs(d.qpos[self.q[j]] - c[k]))
            if self.item and self.rel_item0 is not None:
                self.slip = max(self.slip, float(np.linalg.norm(self.item_rel() - self.rel_item0)))

    def run(self, T, fn=None, rec=True):
        n = int(round(T / self.m.opt.timestep))
        t0 = self.d.time
        for _ in range(n):
            if fn:
                fn(self.d.time - t0)
            self.step(rec)

    def settle(self):
        if self.item:      # close on the welded item, then release the weld
            self.run(0.6, rec=False)
            self.m.eq_active0[0] = 0; self.d.eq_active[0] = 0
            self.run(0.5, rec=False)
            self.rel_item0 = self.item_rel().copy()
        else:
            self.run(0.6, rec=False)
        self.log = {k: 0.0 for k in self.log}; self.track = {k: 0.0 for k in self.track}; self.t_ilim = 0.0; self.tilt_max = 0.0

    def result(self, **extra):
        d = self.d
        qb = d.qpos[3:7]
        r = dict(name=self.name, peak_demand={k: round(v, 3) for k, v in self.log.items()},
                 sf={k: round(CAP[k] / v, 2) if v > 1e-6 else None for k, v in self.log.items()},
                 track_err={k: round(math.degrees(v), 2) if k in ("elbow", "pan") else round(1000 * v, 2) for k, v in self.track.items()},
                 track_units="deg (elbow, pan) / mm (lift, arm)", t_at_ilim_s=round(self.t_ilim, 2),
                 item_slip_mm=round(self.slip * 1000, 2) if self.item else None, item_dropped=bool(self.item and self.slip > 0.02),
                 base_x=round(float(d.qpos[0]), 3), tilt_end_deg=round(math.degrees(2 * math.asin(min(1, math.sqrt(qb[1] ** 2 + qb[2] ** 2)))), 2),
                 tilt_max_deg=round(self.tilt_max, 2))
        r.update(extra)
        return r


RESULTS = []
E0, E1 = 0.0, math.pi


def flip(name, lift, arm, item_kg, grip_N=GRIP_HOT_N, mu=0.64, vmax=math.radians(150), amax=10.0, demand=True):
    r = Run(name, item_kg=item_kg, grip_N=grip_N, finger_mu=mu, lift=lift, arm=arm, elbow=E0, demand=demand)
    r.settle()
    r.run(2.0, lambda t: r.cmd.__setitem__("elbow", trap(E0, E1, vmax, amax, t)))
    r.run(0.4)
    end = float(r.d.qpos[r.q["elbow_joint"]])
    r.run(2.0, lambda t: r.cmd.__setitem__("elbow", trap(E1, E0, vmax, amax, t)))
    r.run(0.4)
    RESULTS.append(r.result(case=f"elbow flip 0->180->0 lift {lift} arm {arm} item {item_kg} kg grip {grip_N} N mu {mu} "
                                 f"{math.degrees(vmax):.0f} deg/s {amax} rad/s2 {'DEMAND' if demand else 'CAPPED (0.90 N*m)'}",
                            elbow_reached_deg=round(math.degrees(end), 1)))


def lift_arm(name, item_kg=0.5, demand=True):
    r = Run(name, item_kg=item_kg, grip_N=GRIP_HOT_N, lift=0.30, arm=0.0, elbow=E0, demand=demand)
    r.settle()
    r.run(57.0, lambda t: r.cmd.__setitem__("lift", trap(0.30, 0.96, 0.012, 0.05, t)))
    r.run(5.0, lambda t: r.cmd.__setitem__("arm", trap(0.0, 0.209, 0.05, 0.2, t)))
    r.run(5.0, lambda t: r.cmd.__setitem__("arm", trap(0.209, 0.0, 0.05, 0.2, t)))
    r.run(45.0, lambda t: r.cmd.__setitem__("lift", trap(0.96, 0.45, 0.012, 0.05, t)))
    RESULTS.append(r.result(case=f"lift 0.30->0.96 @12 mm/s (50 mm/s2), arm 0->0.209->0 @50 mm/s 0.2 m/s2 at the top, lift ->0.45, "
                                 f"elbow 0, item {item_kg} kg, arm drag 2.6 N {'DEMAND' if demand else 'CAPPED'}"))


def arm_elbow180(name, demand=True):
    r = Run(name, item_kg=0.0, lift=0.45, arm=0.0, elbow=E1, demand=demand)
    r.settle()
    r.run(8.0, lambda t: r.cmd.__setitem__("arm", trap(0.0, 0.339, 0.05, 0.2, t)))
    r.run(8.0, lambda t: r.cmd.__setitem__("arm", trap(0.339, 0.0, 0.05, 0.2, t)))
    RESULTS.append(r.result(case=f"arm 0->0.339->0 @50 mm/s with the elbow at 180 (drop positions), {'DEMAND' if demand else 'CAPPED'}"))


def pan(name, demand=True):
    r = Run(name, lift=0.30, elbow=E1, demand=demand)
    r.settle()
    a = math.radians(117)
    r.run(2.0, lambda t: r.cmd.__setitem__("pan", trap(0, a, math.radians(90), 3.0, t)))
    r.run(4.0, lambda t: r.cmd.__setitem__("pan", trap(a, -a, math.radians(90), 3.0, t)))
    r.run(2.5, lambda t: r.cmd.__setitem__("pan", trap(-a, 0, math.radians(90), 3.0, t)))
    RESULTS.append(r.result(case=f"pan 0->+117->-117->0 at 90 deg/s 3 rad/s2 (contract defaults), {'DEMAND' if demand else 'CAPPED'}"))


def drive(name, terrain, mu, v, dist=2.0, yaw0=0.0, brake="ramp", lift=0.35, elbow=E1, item_kg=0.0):
    r = Run(name, mu_floor=mu, terrain=terrain, item_kg=item_kg, lift=lift, arm=0.0, elbow=elbow, demand=False)
    r.d.qpos[3:7] = [math.cos(yaw0 / 2), 0, 0, math.sin(yaw0 / 2)]
    if terrain == "elev":
        r.d.qpos[0] = 1.0 - 0.45 * math.cos(yaw0)
        r.d.qpos[1] = -0.45 * math.sin(yaw0)
    if terrain == "lip":
        r.d.qpos[0] = 0.4
    mujoco.mj_forward(r.m, r.d)
    if item_kg:
        r._place_item()
    r.settle()
    r.cmd["yaw"] = yaw0; r.cmd["hold_yaw"] = True
    x0, y0 = float(r.d.qpos[0]), float(r.d.qpos[1])
    acc = 0.4
    t, dt = 0.0, r.m.opt.timestep
    while t < dist / v + 3.0:
        r.cmd["v"] = min(v, acc * t)
        r.step(); t += dt
        if (r.d.qpos[0] - x0) * math.cos(yaw0) + (r.d.qpos[1] - y0) * math.sin(yaw0) >= dist:
            break
    trav = (r.d.qpos[0] - x0) * math.cos(yaw0) + (r.d.qpos[1] - y0) * math.sin(yaw0)
    vb = r.cmd["v"]
    if brake == "ramp":
        r.run(vb / acc + 0.5, lambda tt: r.cmd.__setitem__("v", max(0.0, vb - acc * tt)))
    elif brake == "coast":
        r.cmd["coast"] = True; r.run(2.0)
    RESULTS.append(r.result(case=f"drive {terrain} mu {mu} v {v} yaw {math.degrees(yaw0):.0f} lift {lift} elbow {math.degrees(elbow):.0f} "
                                 f"item {item_kg} brake {brake}", travelled_m=round(trav, 3), reached=bool(trav >= dist * 0.98)))


def estop_hold(name):
    """lift at the soft top with 0.5 kg at the TCP, elbow 0 arm 0.209; relay cuts power: lift held only by the screw self-lock
    (frictionloss from the custom numeric), arm/elbow/pan/grip limp; 10 s."""
    r = Run(name, item_kg=0.5, lift=0.96, arm=0.209, elbow=E0, demand=False)
    r.settle()
    m, d = r.m, r.d
    fl = float(m.numeric_data[m.numeric_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "lift_self_lock_frictionloss_N")]])
    z0 = float(d.qpos[r.q["lift_joint"]])
    m.dof_frictionloss[r.v["lift_joint"]] = fl
    for a in ("lift_act", "arm_act", "elbow_act", "pan_act"):
        m.actuator_gainprm[r.a[a]][0] = 0; m.actuator_biasprm[r.a[a]][:3] = 0
    r.cmd["coast"] = True
    r.run(10.0)
    RESULTS.append(r.result(case=f"e-stop power cut at lift 0.96 / arm 0.209 / elbow 0 with 0.5 kg: screw self-lock frictionloss {fl:.0f} N, "
                                 "actuators limp, wheels coast", lift_drift_mm=round(1000 * (float(d.qpos[r.q['lift_joint']]) - z0), 2)))


if __name__ == "__main__":
    which = sys.argv[3] if len(sys.argv) > 3 else "all"
    if which in ("all", "flip"):
        flip("flip_swingmin_0.35kg", 0.42, 0.0, 0.35)
        flip("flip_swingmin_0.5kg", 0.42, 0.0, 0.5)
        flip("flip_top_armout_0.5kg", 0.96, 0.339, 0.5)
        flip("flip_empty", 0.60, 0.209, 0.0)
        flip("flip_0.35kg_CAPPED", 0.60, 0.209, 0.35, demand=False)
        flip("flip_0.5kg_CAPPED", 0.60, 0.209, 0.5, demand=False)
        flip("flip_0.35kg_grip_mu0.40", 0.60, 0.209, 0.35, mu=0.40)
    if which in ("all", "lift"):
        lift_arm("lift_arm_0.5kg_DEMAND")
        lift_arm("lift_arm_0.5kg_CAPPED", demand=False)
        arm_elbow180("arm_full_elbow180_DEMAND")
        pan("pan_DEMAND")
        pan("pan_CAPPED", demand=False)
    if which in ("all", "drive"):
        drive("flat_0.35_ramp_brake", "flat", 1.0, 0.35, dist=1.5)
        drive("flat_0.35_coast", "flat", 1.0, 0.35, dist=1.5, brake="coast")
        drive("sill13_v0.20", "sill", 1.0, 0.20, dist=1.6)
        drive("sill13_v0.30", "sill", 1.0, 0.30, dist=1.6)
        drive("lip6_v0.20", "lip", 1.0, 0.20, dist=1.2)
        drive("elev_mu0.5_v0.25_straight", "elev", 0.5, 0.25, dist=1.2)
        drive("elev_mu0.5_v0.25_15deg", "elev", 0.5, 0.25, dist=1.2, yaw0=math.radians(15))
        drive("elev_mu0.5_v0.25_-15deg", "elev", 0.5, 0.25, dist=1.2, yaw0=math.radians(-15))
        drive("elev_mu0.5_v0.30_15deg", "elev", 0.5, 0.30, dist=1.2, yaw0=math.radians(15))
        drive("ramp_1in12_v0.20", "ramp", 1.0, 0.20, dist=1.5)
    if which in ("all", "estop"):
        estop_hold("estop_top_0.5kg")
    json.dump(RESULTS, open(OUT, "w"), indent=1)
    for r in RESULTS:
        print(json.dumps(r))

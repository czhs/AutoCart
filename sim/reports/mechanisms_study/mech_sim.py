"""Mechanism check on the REGENERATED MJCF (sim/model/autocart.xml, integration v4: base H2, mast 3d, arm REV5.1 elbow,
head 3.3). Nothing in the model is changed except: world/terrain added, visual meshes stripped, and per-scenario actuator
force caps (demand mode = cap lifted so the logged force is the DEMAND; crash/shove mode = real cap).
Usage: python mech_sim.py <autocart.xml> <out.json> [workers]
"""
import json, math, sys, re
from multiprocessing import Pool
import numpy as np
import mujoco

SRC = sys.argv[1] if len(sys.argv) > 1 else "autocart.xml"
# ---- ratings (plan/actuators.md rev 3) ----
KT, R, KE, I0, V = 0.664, 1.71, 1.31, 0.35, 12.0      # FIT0185 at the output shaft
TAU_ILIM = 1.75                                         # DRV8871 ILIM 2.99 A
RATE = dict(
    lift_dyn=107.0,     # N, pull-out at 0.6 A / 360 rpm (12 mm/s), eta 0.30
    lift_hold=135.0,    # N, powered hold at 0.6 A
    lift_stop=950.0,    # N, top-stop loop rating
    lift_stall=317.0,   # N, worst stall thrust at 0.6 A (crash force source)
    arm_dyn=5.8,        # N at 50 mm/s (cap 6.0)
    arm_cap=6.0, arm_cap_misset=62.8, arm_stop=210.0,
    servo_hot=0.77, servo_nom=0.90,  # SER0044 N*m
    elbow_stop=557.0,   # N at r 35 mm striker (R-E1, 3x design)
    elbow_stop_r=0.035,
    bearing_C0=1370.0, bearing_spacing=0.025,
    pan_stop=2.5,       # N*m, external yaw stop lug
    grip_N=16.0,        # N at 0.77 N*m / 48 mm
    wheel_ilim=1.75, wheel_cont=0.98, wheel_inst=2.45)


E0, E1 = 0.014, math.pi - 0.014        # elbow soft ends (R-E3 feeler calibration, ~0.8 deg off each stop)


def jid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
def aid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
def bid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
def gid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
def sid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)


def build(terrain="flat", mu_floor=1.0, item=None, basket_kg=0.0, x0=0.0, yaw0=0.0):
    s = open(SRC).read()
    s = s.replace('meshdir="meshes"', 'meshdir="%s/meshes"' % (SRC.rsplit("/", 1)[0] if "/" in SRC else "."))
    s = s.replace('impratio="10"', 'impratio="10" noslip_iterations="10"')
    s = re.sub(r'\s*<geom name="[^"]*_vis" class="visual"[^>]*/>', "", s)
    s = re.sub(r'\s*<geom name="lidar_puck"[^>]*/>', "", s)
    s = re.sub(r'\s*<mesh name="[^"]*"[^>]*/>', "", s)
    # compliant tyres (sim_dynamics rev2 `soft`): rigid 4-point stance splits load arbitrarily and floats a drive wheel
    for cl in ("wheel", "caster_wheel"):
        s = s.replace('<default class="%s"><geom ' % cl, '<default class="%s"><geom solimp="0.3 0.9 0.004" ' % cl, 1)
    s = s.replace('rgba="0.1 0.1 0.1 1" solref="0.004 1"', 'rgba="0.1 0.1 0.1 1" solref="0.02 1"')
    s = s.replace('rgba="0.6 0.6 0.6 1" solref="0.004 1"', 'rgba="0.6 0.6 0.6 1" solref="0.02 1"')
    # widen ctrlranges so crash tests can command past the hard stops (joint ranges = hard stops stay)
    s = s.replace('ctrlrange="0.290 0.972"', 'ctrlrange="0.2 1.1"').replace('ctrlrange="-0.003 0.342"', 'ctrlrange="-0.05 0.4"')
    s = s.replace('ctrlrange="0 3.1416"', 'ctrlrange="-0.3 3.45"').replace('ctrlrange="-2.0944 2.0944"', 'ctrlrange="-2.6 2.6"')
    s = s.replace('<motor name="left_wheel_motor" joint="left_wheel_joint" ctrlrange="-1.75 1.75"/>',
                  '<motor name="left_wheel_motor" joint="left_wheel_joint" ctrlrange="-5 5"/>')
    s = s.replace('<motor name="right_wheel_motor" joint="right_wheel_joint" ctrlrange="-1.75 1.75"/>',
                  '<motor name="right_wheel_motor" joint="right_wheel_joint" ctrlrange="-5 5"/>')
    s = s.replace('<body name="base_footprint" pos="0 0 0"', '<body name="base_footprint" pos="%.4f 0 0.002" euler="0 0 %.5f"' % (x0, yaw0))
    if basket_kg > 0:   # groceries in the basket (storage_bin box), CG 40 mm above its floor; on base_footprint (base_link has an explicit inertial)
        s = s.replace('<geom name="battery"', '<geom name="basket_load" class="mass" type="box" pos="-0.118 -0.205 0.136" '
                      'size="0.08 0.11 0.04" mass="%.3f"/>\n      <geom name="battery"' % basket_kg, 1)
    fl = 'friction="%.3f 0.005 0.0001"' % mu_floor
    W = ['<worldbody>', '<light pos="0 0 3" dir="0 0 -1"/>',
         '<geom name="pit" type="plane" size="30 30 0.1" pos="0 0 -0.08" %s/>' % fl]
    if terrain == "flat":
        W.append('<geom name="g0" type="box" pos="0 0 -0.025" size="15 15 0.025" %s/>' % fl)
    elif terrain == "bevel13":     # ADA beveled threshold 13 mm, 1:2 bevels (26 mm), 20 mm flat top, leading edge at x = 1.0
        W.append('<geom name="g0" type="box" pos="0 0 -0.025" size="15 15 0.025" %s/>' % fl)
        a = math.atan(0.5); h = 0.013; run = 0.026; L = math.hypot(run, h); t = 0.01
        for nm, x0_, sg in (("bv1", 1.0, 1), ("bv2", 1.0 + run + 0.020, -1)):
            mx, mz = x0_ + run / 2, h / 2
            nx, nz = -sg * math.sin(a), math.cos(a)
            W.append('<geom name="%s" type="box" pos="%.5f 0 %.5f" size="%.5f 3 %.4f" euler="0 %.5f 0" %s/>'
                     % (nm, mx - nx * t, mz - nz * t, L / 2, t, -sg * a, fl))
        W.append('<geom name="bvt" type="box" pos="%.4f 0 %.4f" size="0.010 3 %.4f" %s/>' % (1.0 + run + 0.010, h / 2, h / 2, fl))
    elif terrain == "square13":    # square 13 mm sill, 40 mm deep
        W.append('<geom name="g0" type="box" pos="0 0 -0.025" size="15 15 0.025" %s/>' % fl)
        W.append('<geom name="sill" type="box" pos="1.02 0 0.0065" size="0.02 3 0.0065" %s/>' % fl)
    elif terrain == "lip6":        # 6 mm vertical lip up to a raised floor
        W.append('<geom name="g0" type="box" pos="-4 0 -0.025" size="5 15 0.025" %s/>' % fl)
        W.append('<geom name="g1" type="box" pos="6 0 -0.019" size="5 15 0.025" %s/>' % fl)
    elif terrain == "elev":        # landing to x = 1.0, 32 mm gap, cab floor +10 mm, metal-ish mu
        W.append('<geom name="g0" type="box" pos="-4 0 -0.025" size="5 15 0.025" %s/>' % fl)
        W.append('<geom name="g1" type="box" pos="%.3f 0 -0.015" size="5 15 0.025" %s/>' % (1.032 + 5, fl))
    if item:
        sx, sy, sz = item["size"]
        W.append('<body name="item" pos="5 5 0.2"><freejoint name="item_free"/>'
                 '<geom name="item" type="box" size="%.4f %.4f %.4f" mass="%.3f" contype="1" conaffinity="3" '
                 'friction="%.2f 0.005 0.0001" condim="4" rgba="0.9 0.2 0.2 1"/></body>' % (sx, sy, sz, item["kg"], item.get("mu", 0.3)))
    s = s.replace('<worldbody>', "\n".join(W), 1)
    if item:
        s = s.replace('</contact>', '</contact>\n  <equality><weld name="hold" body1="forearm_link" body2="item" active="true" '
                      'solref="0.01 1"/></equality>', 1)
    return mujoco.MjModel.from_xml_string(s)


def trap(q0, q1, vmax, amax, t):
    d = q1 - q0; D = abs(d)
    if D < 1e-12:
        return q1
    sg = 1 if d > 0 else -1
    ta = vmax / amax
    if D < vmax * ta:
        ta = math.sqrt(D / amax); vmax = amax * ta
    tc = (D - vmax * ta) / vmax; T = 2 * ta + tc
    if t <= 0: return q0
    if t >= T: return q1
    if t < ta: x = 0.5 * amax * t * t
    elif t < ta + tc: x = 0.5 * amax * ta * ta + vmax * (t - ta)
    else: u = T - t; x = D - 0.5 * amax * u * u
    return q0 + sg * x


def trap_T(D, vmax, amax):
    ta = vmax / amax
    if D < vmax * ta:
        return 2 * math.sqrt(D / amax)
    return 2 * ta + (D - vmax * ta) / vmax


class Sim:
    ACTS = ("lift_act", "arm_act", "elbow_act", "pan_act", "grip_act")

    def __init__(self, name, terrain="flat", mu_floor=1.0, item=None, basket_kg=0.0, lift=0.30, arm=0.0, elbow=math.pi,
                 pan=0.0, grip=0.107, demand=True, x0=0.0, yaw0=0.0, finger_mu=None):
        self.name = name
        elbow = min(max(elbow, E0), E1)          # R-E3: soft ends 0.8 deg inside the metal stops
        m = self.m = build(terrain, mu_floor, item, basket_kg, x0, yaw0)
        d = self.d = mujoco.MjData(m)
        self.J = {n: jid(m, n) for n in ("lift_joint", "arm_joint", "elbow_joint", "head_pan_joint", "gripper_joint",
                                         "left_wheel_joint", "right_wheel_joint")}
        self.qa = {n: m.jnt_qposadr[j] for n, j in self.J.items()}
        self.va = {n: m.jnt_dofadr[j] for n, j in self.J.items()}
        self.A = {n: aid(m, n) for n in self.ACTS + ("left_wheel_motor", "right_wheel_motor")}
        if finger_mu is not None:
            for g in ("finger_l", "finger_r"):
                m.geom_friction[gid(m, g)][0] = finger_mu
        if demand:   # lift the caps on lift / arm / elbow / pan so the logged force is the demand
            for a, c in (("lift_act", 5000), ("arm_act", 500), ("elbow_act", 50), ("pan_act", 50)):
                m.actuator_forcerange[self.A[a]] = [-c, c]
        d.qpos[self.qa["lift_joint"]] = lift; d.qpos[self.qa["arm_joint"]] = arm
        d.qpos[self.qa["elbow_joint"]] = elbow; d.qpos[self.qa["head_pan_joint"]] = pan
        d.qpos[self.qa["gripper_joint"]] = grip
        self.cmd = dict(lift=lift, arm=arm, elbow=elbow, pan=pan, grip=grip, v=0.0, w=0.0, yaw=yaw0, hold_yaw=True,
                        coast=False, brake_step=False)
        self.bq = m.jnt_qposadr[jid(m, "base_free")]; self.bv = m.jnt_dofadr[jid(m, "base_free")]
        self.fore = bid(m, "forearm_link"); self.head = bid(m, "head_pan_link")
        self.tcp = sid(m, "gripper_tcp"); self.base = bid(m, "base_footprint")
        self.item = item is not None
        if self.item:
            self.ib = bid(m, "item")
        mujoco.mj_forward(m, d)
        self.e_int = [0.0, 0.0]
        self.wg = (gid(m, "left_wheel"), gid(m, "right_wheel")); self.wl_static = None
        self.servo_w0 = None if demand else 5.0     # SER0044 ~0.21 s/60 deg at 5 V -> 5 rad/s no-load
        self.servo_cap = {"elbow_act": 0.9, "pan_act": 0.9}
        if self.item:
            d.eq_active[0] = 0
        self.reset_logs()
        self.run(0.8, rec=False)      # settle on the casters / wheels before anything is logged
        self.reset_logs()
        self.wl_static = self.wheel_loads()

    # ---------------- logging ----------------
    def reset_logs(self):
        self.pk = {k: 0.0 for k in ("lift", "arm", "elbow", "pan", "grip", "wheel", "wheel_I")}
        self.ss = {k: 0.0 for k in self.pk}
        self.n = 0
        self.lim_pk = {}          # joint -> peak hard-stop constraint force/torque
        self.tilt_pk = 0.0
        self.bend_pk = 0.0        # forearm bending moment at the elbow (N*m, horizontal component)
        self.t_ilim = 0.0
        self.fx = None            # per-step external force callback
        self.wl_min = 1e9; self.t_wl_low = 0.0      # drive-wheel normal load: min (N) and time below 20 % of static
        self.trk = {}             # tracking error peaks

    def wheel_loads(self):
        m, d = self.m, self.d
        out = [0.0, 0.0]; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for k, g in enumerate(self.wg):
                if c.geom1 == g or c.geom2 == g:
                    mujoco.mj_contactForce(m, d, i, f6); out[k] += abs(f6[0])
        return out

    def tilt(self):
        q = self.d.qpos[self.bq + 3:self.bq + 7]
        return math.degrees(2 * math.asin(min(1.0, math.sqrt(q[1] ** 2 + q[2] ** 2))))

    def yaw(self):
        q = self.d.qpos[self.bq + 3:self.bq + 7]
        return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))

    def forearm_bending(self):
        m, d = self.m, self.d
        mujoco.mj_rnePostConstraint(m, d)
        f6 = d.cfrc_int[self.fore]             # [torque, force] about subtree_com of the tree root, world-oriented
        c = d.subtree_com[m.body_rootid[self.fore]]
        p = d.xanchor[self.J["elbow_joint"]]
        tq = f6[:3] + np.cross(c - p, f6[3:])
        return math.hypot(tq[0], tq[1])

    def step(self, rec=True):
        m, d, c = self.m, self.d, self.cmd
        for k, a in (("lift", "lift_act"), ("arm", "arm_act"), ("elbow", "elbow_act"), ("pan", "pan_act"), ("grip", "grip_act")):
            d.ctrl[self.A[a]] = c[k]
        # ---- drive: wheel speed PI, torque capped by ILIM and the 12 V torque-speed curve ----
        w_cmd = c["w"] + (2.5 * math.remainder(c["yaw"] - self.yaw(), 2 * math.pi) if c["hold_yaw"] and c["w"] == 0 else 0.0)
        for i, (jn, an, sg) in enumerate((("left_wheel_joint", "left_wheel_motor", -1), ("right_wheel_joint", "right_wheel_motor", 1))):
            om = d.qvel[self.va[jn]]
            wr = (c["v"] + sg * w_cmd * 0.19) / 0.045
            e = wr - om
            self.e_int[i] = max(-3, min(3, self.e_int[i] + e * m.opt.timestep))
            tau = 0.8 * e + 4.0 * self.e_int[i]
            if c["coast"]:
                tau = 0.0
            capv = max(0.0, min(TAU_ILIM, KT * ((V - KE * abs(om)) / R - I0))) if tau * om > 0 else TAU_ILIM
            if abs(tau) >= capv:
                tau = math.copysign(capv, tau)
                if rec and i == 0 and capv > 0:
                    self.t_ilim += m.opt.timestep
            d.ctrl[self.A[an]] = tau
            if rec:
                self._acc("wheel", abs(tau)); self._acc("wheel_I", abs(tau) / KT + I0) if i == 0 else None
        if self.servo_w0:
            for a, jn in (("elbow_act", "elbow_joint"), ("pan_act", "head_pan_joint")):
                cap = self.servo_cap[a]; om = d.qvel[self.va[jn]]
                red = cap * max(0.0, 1.0 - abs(om) / self.servo_w0)
                m.actuator_forcerange[self.A[a]] = [-cap, red] if om > 0 else [-red, cap]
        d.xfrc_applied[:] = 0
        if self.fx:
            self.fx(self)
        mujoco.mj_step(m, d)
        if rec:
            f = d.actuator_force
            for k, a in (("lift", "lift_act"), ("arm", "arm_act"), ("elbow", "elbow_act"), ("pan", "pan_act"), ("grip", "grip_act")):
                self._acc(k, abs(f[self.A[a]]))
            self.n += 1
            # hard-stop constraint forces
            for i in range(d.nefc):
                if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT:
                    j = d.efc_id[i]
                    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
                    self.lim_pk[nm] = max(self.lim_pk.get(nm, 0.0), abs(d.efc_force[i]))
            self.tilt_pk = max(self.tilt_pk, self.tilt())
            if self.n % 5 == 0:
                self.bend_pk = max(self.bend_pk, self.forearm_bending())
                wl = self.wheel_loads()
                if self.wl_static is None:
                    self.wl_static = wl
                lo = min(wl)
                self.wl_min = min(self.wl_min, lo)
                if any(w < 0.2 * st for w, st in zip(wl, self.wl_static)):
                    self.t_wl_low += 5 * m.opt.timestep
            for k, jn in (("lift", "lift_joint"), ("arm", "arm_joint"), ("elbow", "elbow_joint"), ("pan", "head_pan_joint")):
                self.trk[k] = max(self.trk.get(k, 0.0), abs(d.qpos[self.qa[jn]] - c[k]))

    def _acc(self, k, v):
        if v > self.pk[k]:
            self.pk[k] = v
        self.ss[k] += v * v

    def run(self, T, fn=None, rec=True):
        n = int(round(T / self.m.opt.timestep)); t0 = self.d.time
        for _ in range(n):
            if fn:
                fn(self.d.time - t0)
            self.step(rec)

    def q(self, jn): return float(self.d.qpos[self.qa[jn]])

    # ---------------- item ----------------
    def place_item(self, rel):
        """item pose fixed in the forearm frame (weld), closes the jaw on it, then releases the weld."""
        m, d = self.m, self.d
        eq = 0
        m.eq_data[eq][:] = 0
        m.eq_data[eq][3:6] = rel            # relpos of item in forearm frame
        m.eq_data[eq][6:10] = [1, 0, 0, 0]
        m.eq_data[eq][10] = 1.0
        d.eq_active[0] = 1
        R_ = d.xmat[self.fore].reshape(3, 3)
        adr = m.jnt_qposadr[m.body_jntadr[self.ib]]
        d.qpos[adr:adr + 3] = d.xpos[self.fore] + R_ @ np.array(rel)
        qq = np.zeros(4); mujoco.mju_mat2Quat(qq, R_.flatten()); d.qpos[adr + 3:adr + 7] = qq
        mujoco.mj_forward(m, d)

    def grasp(self):
        self.cmd["grip"] = 0.0
        self.run(0.8, rec=False)
        self.d.eq_active[0] = 0
        self.run(0.5, rec=False)
        self.rel0 = self.item_rel()

    def item_rel(self):
        R_ = self.d.xmat[self.fore].reshape(3, 3)
        return R_.T @ (self.d.xpos[self.ib] - self.d.xpos[self.fore])

    def slip_mm(self):
        return float(np.linalg.norm(self.item_rel() - self.rel0) * 1000)

    # ---------------- result ----------------
    def result(self, **extra):
        n = max(1, self.n)
        r = dict(name=self.name,
                 peak={k: round(v, 3) for k, v in self.pk.items()},
                 rms={k: round(math.sqrt(self.ss[k] / n), 3) for k in self.pk},
                 stop_peak={k: round(v, 2) for k, v in self.lim_pk.items() if v > 1e-3},
                 tilt_peak_deg=round(self.tilt_pk, 2), forearm_bend_peak_Nm=round(self.bend_pk, 3),
                 t_at_ilim_s=round(self.t_ilim, 2), wheel_load_static_N=[round(x, 1) for x in (self.wl_static or [])],
                 wheel_load_min_N=round(self.wl_min, 1), t_wheel_below20pct_s=round(self.t_wl_low, 2), track_err_peak={k: round(v, 4) for k, v in self.trk.items()},
                 base_xy=[round(float(self.d.qpos[self.bq]), 3), round(float(self.d.qpos[self.bq + 1]), 3)], tilt_end_deg=round(self.tilt(), 2))
        if self.item:
            r["item_slip_mm"] = round(self.slip_mm(), 1)
        r.update(extra)
        return r


ITEM_CAP = dict(kg=0.35, size=(0.033, 0.033, 0.060), mu=0.3)      # 66 x 66 x 120 mm, demo cap (actuators.md rev 3)
ITEM_HEAVY = dict(kg=0.50, size=(0.033, 0.033, 0.060), mu=0.3)    # 0.5 kg juice can (LOAD_REQ, conservative)
# item centre in the forearm frame: on the fixed jaw (inner face x -0.025) + half width, at the grasp centre y, finger z
ITEM_REL = [-0.025 + 0.033 + 0.0005, -0.168, -0.045]   # depth 66 mm clear of the palm (y -0.132)
DEG = math.pi / 180


# ================= (1) LIFT =================
def lift_stroke(payload):
    s = Sim("lift_stroke_%s" % payload, item=ITEM_HEAVY if payload else None, lift=0.30, arm=0.0, elbow=0.0, grip=0.107)
    if payload:
        s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    D = 0.960 - 0.300
    T = trap_T(D, 0.012, 0.1)
    s.run(T + 0.5, lambda t: s.cmd.__setitem__("lift", trap(0.300, 0.960, 0.012, 0.1, t)))
    s.run(T + 0.5, lambda t: s.cmd.__setitem__("lift", trap(0.960, 0.300, 0.012, 0.1, t)))
    return s.result(case="lift 0.30->0.96->0.30 at 12 mm/s, 0.1 m/s2, arm 0, elbow 0, item 0.5 kg=%s" % payload,
                    lift_end_err_mm=round(abs(s.q("lift_joint") - 0.300) * 1000, 2),
                    item_dropped=bool(payload and s.slip_mm() > 20))


def lift_power_off(k_lock):
    """power-off hold at the top: actuator gains zeroed, screw self-lock = frictionloss k_lock x static load; then a
    base e-stop coast from 0.20 m/s while unpowered (shock on the nut)."""
    s = Sim("lift_power_off_k%.2f" % k_lock, item=ITEM_HEAVY, lift=0.94, arm=0.0, elbow=0.0)
    s.place_item(ITEM_REL); s.grasp()
    m = s.m
    # static load on the nut = weight of the lift subtree
    W = m.body_subtreemass[bid(m, "lift_link")] * 9.81 + ITEM_HEAVY["kg"] * 9.81
    a = s.A["lift_act"]
    m.actuator_gainprm[a][0] = 0; m.actuator_biasprm[a][1] = 0; m.actuator_biasprm[a][2] = 0
    m.dof_frictionloss[s.va["lift_joint"]] = k_lock * W
    s.reset_logs()
    z0 = s.q("lift_joint")
    s.run(5.0)
    drift_static = s.q("lift_joint") - z0
    return s.result(case="power cut at lift 0.94 with 0.5 kg, self-lock k=%.2f (W=%.1f N), hold 5 s" % (k_lock, W),
                    static_load_N=round(W, 1), drift_mm=round(drift_static * 1000, 3))


def lift_crash(direction, thrust):
    """drive into the hard stop at 12 mm/s with the motor force capped at the stall thrust (real cap)."""
    up = direction == "up"
    z0 = 0.950 if up else 0.310
    s = Sim("lift_crash_%s_%dN" % (direction, thrust), item=ITEM_HEAVY, lift=z0, arm=0.0, elbow=0.0, demand=False)
    s.place_item(ITEM_REL); s.grasp()
    s.m.actuator_forcerange[s.A["lift_act"]] = [-thrust, thrust]
    s.reset_logs()
    tgt = 1.05 if up else 0.21
    s.run(3.5, lambda t: s.cmd.__setitem__("lift", z0 + (0.012 if up else -0.012) * t if abs(t * 0.012) < abs(tgt - z0) else tgt))
    stop = s.lim_pk.get("lift_joint", 0.0)
    return s.result(case="lift crash %s into the hard stop at 12 mm/s, thrust cap %d N, 0.5 kg" % (direction, thrust),
                    stop_force_N=round(stop, 1), sf_stop=round(RATE["lift_stop"] / max(stop, 1e-6), 2),
                    item_dropped=bool(s.slip_mm() > 20))


# ================= (2) ARM =================
def arm_stroke(elbow_deg, v, a, drag, payload=True):
    el = elbow_deg * DEG
    rmax = 0.339 if elbow_deg >= 90 else 0.209      # soft limit (0.209 while the elbow < pi/2)
    s = Sim("arm_%ddeg_v%.2f_a%.1f_drag%.1f" % (elbow_deg, v, a, drag), item=ITEM_HEAVY if payload else None,
            lift=0.70, arm=0.0, elbow=el)
    s.m.dof_frictionloss[s.va["arm_joint"]] = drag
    if payload:
        s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    T = trap_T(rmax, v, a)
    s.run(T + 0.3, lambda t: s.cmd.__setitem__("arm", trap(0.0, rmax, v, a, t)))
    s.run(1.0)
    s.run(T + 0.3, lambda t: s.cmd.__setitem__("arm", trap(rmax, 0.0, v, a, t)))
    return s.result(case="arm 0->%.3f->0 at %.0f mm/s, %.1f m/s2, elbow %d, lift 0.70, drag %.1f N, 0.5 kg=%s"
                    % (rmax, v * 1000, a, elbow_deg, drag, payload), reach=rmax, drag_N=drag,
                    item_dropped=bool(payload and s.slip_mm() > 20))


def arm_crash(which, cap):
    out = which == "out"
    el = math.pi if out else 0.0
    r0 = 0.320 if out else 0.020
    s = Sim("arm_crash_%s_%.0fN" % (which, cap), item=ITEM_HEAVY, lift=0.70, arm=r0, elbow=el, demand=False)
    s.m.dof_frictionloss[s.va["arm_joint"]] = 0.0     # no drag = hardest hit
    s.place_item(ITEM_REL); s.grasp()
    s.m.actuator_forcerange[s.A["arm_act"]] = [-cap, cap]
    s.reset_logs()
    v = 0.10
    s.run(1.5, lambda t: s.cmd.__setitem__("arm", r0 + (v if out else -v) * t))
    stop = s.lim_pk.get("arm_joint", 0.0)
    return s.result(case="arm crash %s into the hard stop at 100 mm/s (2x ship speed), belt cap %.1f N, no drag, 0.5 kg" % (which, cap),
                    stop_force_N=round(stop, 1), sf_stop=round(RATE["arm_stop"] / max(stop, 1e-6), 2),
                    item_dropped=bool(s.slip_mm() > 20))


# ================= (3) ELBOW =================
def elbow_flip(lift, arm, item, vmax_dps=150, amax=10.0):
    it = {"cap": ITEM_CAP, "heavy": ITEM_HEAVY, "none": None}[item]
    s = Sim("elbow_flip_l%.2f_a%.2f_%s_%d" % (lift, arm, item, vmax_dps), item=it, lift=lift, arm=arm, elbow=0.0)
    if it:
        s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    vm = vmax_dps * DEG
    T = trap_T(math.pi, vm, amax)
    s.run(T + 0.4, lambda t: s.cmd.__setitem__("elbow", trap(E0, E1, vm, amax, t)))
    s.run(T + 0.4, lambda t: s.cmd.__setitem__("elbow", trap(E1, E0, vm, amax, t)))
    pk = s.pk["elbow"]
    return s.result(case="elbow 0->180->0 at %d deg/s, %.0f rad/s2, lift %.2f, arm %.3f, item %s" % (vmax_dps, amax, lift, arm, item),
                    sf_elbow_hot=round(RATE["servo_hot"] / max(pk, 1e-6), 2),
                    bearing_radial_N=round(s.bend_pk / RATE["bearing_spacing"], 1),
                    item_dropped=bool(it and s.slip_mm() > 20))


def elbow_bump(angle_deg, F, item, into_stop=False):
    """tangential force at the TCP for 0.3 s (R-E10a: 6 N), servo at its real hot cap."""
    it = ITEM_HEAVY if item else None
    el = min(max(angle_deg * DEG, E0), E1)
    s = Sim("elbow_bump_%d_%.0fN_%s%s" % (angle_deg, F, item, "_intostop" if into_stop else ""), item=it, lift=0.70, arm=0.10, elbow=el, demand=False)
    s.servo_cap["elbow_act"] = RATE["servo_hot"]
    if it:
        s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    # tangential direction at the TCP (perpendicular to the forearm, horizontal), pushing AWAY from the near stop
    sgn = 1.0 if angle_deg < 90 else -1.0
    if into_stop:
        sgn = -sgn

    def fx(sim, F=F):
        if sim.d.time - t0 < 0.3:
            p = sim.d.site_xpos[sim.tcp]
            ax = sim.d.xanchor[sim.J["elbow_joint"]]
            rvec = p - ax; rvec[2] = 0
            tang = np.cross(np.array([0, 0, -1.0]), rvec); tang /= np.linalg.norm(tang)   # +joint direction
            f = sgn * F * tang
            sim.d.xfrc_applied[sim.fore, :3] = f
            sim.d.xfrc_applied[sim.fore, 3:] = np.cross(p - sim.d.xipos[sim.fore], f)
    t0 = s.d.time
    s.fx = fx
    dev = 0.0
    for _ in range(int(0.3 / 0.002)):
        s.step(); dev = max(dev, abs(s.q("elbow_joint") - el))
    s.fx = None
    s.run(1.5)
    back = abs(s.q("elbow_joint") - el)
    lever = 0.13
    return s.result(case="elbow at %d deg, %.0f N tangential at the TCP for 0.3 s (moment %.2f N*m), servo cap 0.77 hot, item %s, %s"
                    % (angle_deg, F, F * lever, item, "INTO the stop" if into_stop else "away from the stop"), deflection_deg=round(dev / DEG, 2), returned_within_deg=round(back / DEG, 2),
                    stop_force_N_at_r35=round(s.lim_pk.get("elbow_joint", 0.0) / RATE["elbow_stop_r"], 1),
                    item_dropped=bool(it and s.slip_mm() > 20))


def elbow_slam(item):
    """un-ramped step 0 -> 180 with the servo at its nominal cap (worst crash onto the 180 stop)."""
    it = ITEM_HEAVY if item else None
    s = Sim("elbow_slam_%s" % item, item=it, lift=0.70, arm=0.10, elbow=0.0, demand=False)
    s.servo_cap["elbow_act"] = RATE["servo_nom"]
    if it:
        s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    s.cmd["elbow"] = math.pi + 0.05
    s.run(2.0)
    stop_T = s.lim_pk.get("elbow_joint", 0.0)
    stopN = stop_T / RATE["elbow_stop_r"]
    return s.result(case="UN-RAMPED elbow step onto the 180 stop, servo 0.90 N*m, item %s (forbidden by R-E4; crash check only)" % item,
                    stop_torque_Nm=round(stop_T, 3), stop_force_N_at_r35=round(stopN, 1),
                    sf_stop=round(RATE["elbow_stop"] / max(stopN, 1e-6), 2),
                    item_dropped=bool(it and s.slip_mm() > 20))


# ================= (4) GRIPPER =================
def grip_hold(item, finger_mu, cap=RATE["grip_N"]):
    it = dict({"cap": ITEM_CAP, "heavy": ITEM_HEAVY}[item]); it["mu"] = finger_mu
    s = Sim("grip_%s_mu%.2f_%.0fN" % (item, finger_mu, cap), item=it, lift=0.60, arm=0.10, elbow=0.0, finger_mu=finger_mu)
    s.m.actuator_forcerange[s.A["grip_act"]] = [-cap, cap]
    s.place_item(ITEM_REL); s.grasp()
    s.reset_logs()
    # pick-like: lift 40 mm, retract, flip over the basket, lower, hold ~60 s total
    s.run(4.0, lambda t: s.cmd.__setitem__("lift", trap(0.60, 0.64, 0.012, 0.1, t)))
    s.run(2.5, lambda t: s.cmd.__setitem__("arm", trap(0.10, 0.0, 0.05, 0.2, t)))
    vm = 150 * DEG; T = trap_T(math.pi, vm, 10.0)
    s.run(T + 0.3, lambda t: s.cmd.__setitem__("elbow", trap(E0, E1, vm, 10.0, t)))
    s.run(20.0, lambda t: s.cmd.__setitem__("lift", trap(0.64, 0.45, 0.012, 0.1, t)))
    s.run(30.0)
    slip = s.slip_mm()
    need = it["kg"] * 9.81 / (2 * finger_mu)
    return s.result(case="grasp %.2f kg (66 mm), pad mu %.2f, grip cap %.0f N; lift, retract, flip 150 deg/s, lower, hold (~60 s)"
                    % (it["kg"], finger_mu, cap), static_grip_needed_N=round(need, 2), slip_sf_static=round(cap / need, 2),
                    held=bool(slip < 20), item_slip_mm=round(slip, 1))


# ================= (5) HEAD PAN =================
def pan_sweep(vdps, amax):
    s = Sim("pan_sweep_%d_%.0f" % (vdps, amax), lift=0.30)
    s.reset_logs()
    lo, hi = -117 * DEG, 117 * DEG; v = vdps * DEG
    T = trap_T(hi, v, amax)
    s.run(T + 0.3, lambda t: s.cmd.__setitem__("pan", trap(0, hi, v, amax, t)))
    T2 = trap_T(hi - lo, v, amax)
    s.run(T2 + 0.3, lambda t: s.cmd.__setitem__("pan", trap(hi, lo, v, amax, t)))
    s.run(T + 0.3, lambda t: s.cmd.__setitem__("pan", trap(lo, 0, v, amax, t)))
    return s.result(case="pan 0 -> +117 -> -117 -> 0 deg at %d deg/s, %.0f rad/s2" % (vdps, amax),
                    sf_pan_hot=round(RATE["servo_hot"] / max(s.pk["pan"], 1e-6), 2))


def pan_shove(at_deg, Tq):
    s = Sim("pan_shove_%d_%.1f" % (at_deg, Tq), lift=0.30, pan=at_deg * DEG, demand=False)
    s.servo_cap["pan_act"] = RATE["servo_nom"]
    s.run(0.3, rec=False); s.reset_logs()
    t0 = s.d.time
    sg = 1.0 if at_deg >= 0 else -1.0  # shove toward the near end stop
    q0 = s.q("head_pan_joint")

    def fx(sim):
        t = sim.d.time - t0
        if t < 0.5:
            s_hand = 0.3 * t                                      # hand advances 0.3 m/s tangentially at r 0.05
            s_head = 0.05 * sg * (sim.q("head_pan_joint") - q0)
            F = min(50.0, max(0.0, 5000.0 * (s_hand - s_head)))
            sim.d.xfrc_applied[sim.head, 5] = sg * F * 0.05
    s.fx = fx
    dev = 0.0
    for _ in range(250):
        s.step(); dev = max(dev, abs(s.q("head_pan_joint") - q0))
    s.fx = None
    s.run(2.0)
    stop = s.lim_pk.get("head_pan_joint", 0.0)
    return s.result(case="pan at %d deg, hand shove 0.3 m/s at r 50 mm, force cap 50 N (%.1f N*m) for 0.5 s, servo cap 0.90" % (at_deg, Tq),
                    deflection_deg=round(dev / DEG, 1), returned_within_deg=round(abs(s.q("head_pan_joint") - q0) / DEG, 2),
                    stop_torque_Nm=round(stop, 2), sf_stop=round(RATE["pan_stop"] / stop, 2) if stop > 1e-3 else None)


# ================= (6) DRIVE =================
def push(dir_deg, basket, F=10.0, ramp=False):
    """10 N horizontal at the TCP in direction dir (base frame, 0 = +x forward), POSE_HIGH_REACH, base braked
    (wheel PI holds 0). ramp=True: force ramps 0 -> 40 N over 8 s and the tip-onset force is reported."""
    s = Sim("push_%d_b%d_%s" % (dir_deg, basket, "ramp" if ramp else "10N"), basket_kg=basket, lift=0.88, arm=0.209,
            elbow=0.0)
    s.run(1.0, rec=False); s.reset_logs()
    t0 = s.d.time
    th = dir_deg * DEG
    yw0 = s.yaw(); bx0, by0 = float(s.d.qpos[s.bq]), float(s.d.qpos[s.bq + 1])
    st = {"F2deg": None, "Ftip": None, "F": 0.0}

    def fx(sim):
        t = sim.d.time - t0
        f = (40.0 * t / 8.0) if ramp else (F if t > 0.2 else F * t / 0.2)
        st["F"] = f
        dvec = np.array([math.cos(yw0 + th), math.sin(yw0 + th), 0.0]) * f
        p = sim.d.site_xpos[sim.tcp]
        sim.d.xfrc_applied[sim.fore, :3] = dvec
        sim.d.xfrc_applied[sim.fore, 3:] = np.cross(p - sim.d.xipos[sim.fore], dvec)
    s.fx = fx
    T = 8.0 if ramp else 3.0
    for _ in range(int(T / 0.002)):
        s.step()
        tl = s.tilt()
        if st["F2deg"] is None and tl > 2.0:
            st["F2deg"] = round(st["F"], 1)
        if st["Ftip"] is None and tl > 12.0:
            st["Ftip"] = round(st["F"], 1)
            break
    return s.result(case="%s at the TCP, dir %d deg (0 = fwd, 90 = left, 270 = right/shelf), POSE_HIGH_REACH lift 0.88 reach 0.209 elbow 0 (TCP 0.339 out), basket %d kg"
                    % ("ramp 0-40 N" if ramp else "%.0f N" % F, dir_deg, basket), F_at_2deg_N=st["F2deg"], F_tip_N=st["Ftip"],
                    base_slid_mm=round(math.hypot(s.d.qpos[s.bq] - bx0, s.d.qpos[s.bq + 1] - by0) * 1000, 1))


def drive(name, terrain="flat", mu=1.0, v=0.25, dist=1.5, yaw0=0.0, basket=0.0, lift=0.30, brake="ramp", x0=0.0, accel=0.4):
    s = Sim(name, terrain=terrain, mu_floor=mu, basket_kg=basket, lift=lift, arm=0.0, elbow=math.pi, x0=x0, yaw0=yaw0)
    s.cmd["yaw"] = yaw0
    s.run(1.0, rec=False); s.reset_logs()
    xs, ys = float(s.d.qpos[s.bq]), float(s.d.qpos[s.bq + 1])
    t = 0.0; dt = s.m.opt.timestep; vmax_seen = 0.0
    reached = False
    vmin_cruise = 9.9
    while t < dist / v + 6.0:
        s.cmd["v"] = min(v, accel * t); s.step(); t += dt
        if t > v / accel + 0.5:
            vmin_cruise = min(vmin_cruise, float(np.linalg.norm(s.d.qvel[s.bv:s.bv + 2])))
        trav = (s.d.qpos[s.bq] - xs) * math.cos(yaw0) + (s.d.qpos[s.bq + 1] - ys) * math.sin(yaw0)
        vmax_seen = max(vmax_seen, float(np.linalg.norm(s.d.qvel[s.bv:s.bv + 2])))
        if trav >= dist:
            reached = True; break
    vb = s.cmd["v"]
    v_at_brake = float(np.linalg.norm(s.d.qvel[s.bv:s.bv + 2]))
    x_b = np.array(s.d.qpos[s.bq:s.bq + 2])
    if brake == "ramp":
        s.run(vb / accel + 0.8, lambda tt: s.cmd.__setitem__("v", max(0.0, vb - accel * tt)))
    elif brake == "coast":
        s.cmd["coast"] = True; s.run(3.0)
    elif brake == "step":
        s.cmd["v"] = 0.0; s.run(1.5)
    stop_mm = float(np.linalg.norm(np.array(s.d.qpos[s.bq:s.bq + 2]) - x_b) * 1000)
    return s.result(case=name, reached=reached, v_at_brake=round(v_at_brake, 3), stop_dist_mm=round(stop_mm, 1),
                    heading_err_deg=round(abs(math.remainder(s.yaw() - yaw0, 2 * math.pi)) / DEG, 1),
                    v_min_cruise=round(vmin_cruise, 3))


def turn(name, w, basket=0.0, lift=0.30, v=0.0, T=8.0):
    s = Sim(name, basket_kg=basket, lift=lift, arm=0.0, elbow=math.pi)
    s.run(1.0, rec=False); s.reset_logs()
    s.cmd["hold_yaw"] = False
    s.run(T, lambda t: (s.cmd.__setitem__("w", min(abs(w), 1.0 * t) * (1 if w > 0 else -1)), s.cmd.__setitem__("v", min(v, 0.4 * t))))
    s.run(1.5, lambda t: (s.cmd.__setitem__("w", 0.0), s.cmd.__setitem__("v", 0.0)))
    return s.result(case=name)


# ================= jobs =================
def JOBS():
    J = []
    J += [(lift_stroke, (True,)), (lift_stroke, (False,))]
    J += [(lift_power_off, (1.14,)), (lift_power_off, (1.71,))]
    J += [(lift_crash, ("up", 135)), (lift_crash, ("up", 317)), (lift_crash, ("down", 317))]
    for el in (0, 180):
        J += [(arm_stroke, (el, 0.05, 0.2, 2.6)), (arm_stroke, (el, 0.05, 0.2, 3.5)), (arm_stroke, (el, 0.10, 1.0, 2.6))]
    J += [(arm_crash, ("out", 6.0)), (arm_crash, ("in", 6.0)), (arm_crash, ("out", 62.8))]
    for lift in (0.45, 0.70, 0.96):
        J += [(elbow_flip, (lift, 0.10, "heavy")), (elbow_flip, (lift, 0.10, "cap"))]
    J += [(elbow_flip, (0.70, 0.10, "none")), (elbow_flip, (0.70, 0.0, "heavy")), (elbow_flip, (0.70, 0.10, "heavy", 200, 20.0))]
    J += [(elbow_bump, (0, 6.0, True)), (elbow_bump, (180, 6.0, True)), (elbow_bump, (90, 6.0, False)), (elbow_bump, (0, 6.0, True, True)), (elbow_bump, (180, 6.0, True, True))]
    J += [(elbow_slam, (True,)), (elbow_slam, (False,))]
    J += [(grip_hold, ("cap", 0.6)), (grip_hold, ("heavy", 0.6)), (grip_hold, ("cap", 0.4)), (grip_hold, ("cap", 0.25)), (grip_hold, ("cap", 0.15)), (grip_hold, ("heavy", 0.3)), (grip_hold, ("heavy", 0.2))]
    J += [(pan_sweep, (90, 3.0)), (pan_sweep, (120, 10.0)), (pan_shove, (0, 2.5)), (pan_shove, (110, 2.5)), (pan_shove, (-110, 2.5))]
    for b in (0, 4):
        for dd in (0, 45, 90, 135, 180, 225, 270, 315):
            J.append((push, (dd, b)))
        for dd in (0, 90, 180, 270):
            J.append((push, (dd, b, 10.0, True)))
    J += [(drive, ("flat 0.39 m/s ramp stop, 4 kg", "flat", 1.0, 0.39, 1.5, 0.0, 4.0, 0.30, "ramp")),
          (drive, ("flat 0.39 m/s E-STOP coast, 4 kg", "flat", 1.0, 0.39, 1.5, 0.0, 4.0, 0.30, "coast")),
          (drive, ("flat 0.39 m/s velocity-step stop (worst), 4 kg", "flat", 1.0, 0.39, 1.5, 0.0, 4.0, 0.30, "step")),
          (drive, ("flat 0.20 m/s velocity-step stop, lift 0.60 raised (interlock speed), 4 kg", "flat", 1.0, 0.20, 1.0, 0.0, 4.0, 0.60, "step")),
          (drive, ("13 mm ADA bevel threshold 0.25 m/s, empty", "bevel13", 1.0, 0.25, 1.6, 0.0, 0.0)),
          (drive, ("13 mm ADA bevel threshold 0.25 m/s, 4 kg", "bevel13", 1.0, 0.25, 1.6, 0.0, 4.0)),
          (drive, ("13 mm ADA bevel threshold 0.20 m/s at 15 deg, 4 kg", "bevel13", 1.0, 0.20, 1.6, 15 * DEG, 4.0)),
          (drive, ("13 mm SQUARE sill 0.25 m/s, 4 kg", "square13", 1.0, 0.25, 1.6, 0.0, 4.0)),
          (drive, ("6 mm vertical lip 0.25 m/s, 4 kg", "lip6", 1.0, 0.25, 1.6, 0.0, 4.0)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew -10 deg, 0 kg", "elev", 0.5, 0.30, 1.2, -10 * DEG, 0.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew -10 deg, 4 kg", "elev", 0.5, 0.30, 1.2, -10 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew -7 deg, 4 kg", "elev", 0.5, 0.30, 1.2, -7 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew -13 deg, 4 kg", "elev", 0.5, 0.30, 1.2, -13 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew +0 deg, 4 kg", "elev", 0.5, 0.30, 1.2, 0 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew +15 deg, 4 kg", "elev", 0.5, 0.30, 1.2, 15 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out (32 mm gap, +10 mm), mu 0.5, 0.30 m/s, skew -15 deg, 4 kg", "elev", 0.5, 0.30, 1.2, -15 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (drive, ("ELEVATOR climb-out, mu 0.5, 0.20 m/s (below recipe), skew -10 deg, 4 kg", "elev", 0.5, 0.20, 1.2, -10 * DEG, 4.0, 0.30, "ramp", 0.55)),
          (turn, ("spin in place 1.0 rad/s, 4 kg", 1.0, 4.0)),
          (turn, ("spin in place -1.0 rad/s, empty", -1.0, 0.0)),
          (turn, ("arc 0.30 m/s at 0.6 rad/s (R 0.5 m), 4 kg", 0.6, 4.0, 0.30, 0.30))]
    return J


def _run(job):
    fn, args = job
    try:
        return fn(*args)
    except Exception as e:   # noqa
        import traceback
        return dict(name="%s%s" % (fn.__name__, args), error=traceback.format_exc())


if __name__ == "__main__":
    out = sys.argv[2] if len(sys.argv) > 2 else "mech.json"
    nw = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    sel = sys.argv[4] if len(sys.argv) > 4 else ""
    jobs = [j for j in JOBS() if sel in j[0].__name__]
    with Pool(nw) as p:
        res = p.map(_run, jobs, chunksize=1)
    json.dump(res, open(out, "w"), indent=1)
    for r in res:
        print(json.dumps(r)[:400])

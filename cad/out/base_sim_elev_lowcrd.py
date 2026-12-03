"""Elevator entry/exit study (gpu-4090, MuJoCo 3.3.7) layered on sim/harness + reports/dynamics_study.

Robot = autocart.xml + dynamics_study variant options (cc = rear corner casters, elbow180 = arm stowed with the forearm over
the basket, soft = compliant tyres, basket4 = 4 kg groceries) + the options below. Drive = FIT0185 torque-speed curve every
tick, ILIM 2.99 A -> 1.74 N*m at the wheel ((2.99 - 0.35 A) * 0.66 N*m/A), the harness wheel PI loop, a_lin 0.4 m/s^2.
Firmware DRIVE_STALL watchdog modelled: a wheel at >= 95 % of its available torque while turning < 10 % of its command
for 0.5 s -> base stop (that is a FAIL unless the behaviour has a recovery).

World: store.xml (cab floor +10 mm over the 32 mm sill gap) or a copy with the cab floor at -10 mm (world 'down').
Floor mu applies to every gnd_* geom, the drive tyres and the caster tyres (MuJoCo takes the max of a pair, so a grippier
drive tyre is modelled with tyre_mu > floor mu on the drive wheels only).

  cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
  nice -n 10 python reports/elevator_study/elev.py run --set map --out ~/autocart/runs/elevator/map
  nice -n 10 python reports/elevator_study/elev.py video --names a,b --out ~/autocart/runs/elevator/video
"""
import argparse
import itertools
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.expanduser("~/autocart/proj/sim")
sys.path.insert(0, os.path.join(SIM, "harness"))
sys.path.insert(0, os.path.join(SIM, "reports", "dynamics_study"))
import render  # noqa: E402,F401  (EGL before mujoco)
import dyn_scenarios as DS  # noqa: E402
import scenarios as S  # noqa: E402
from scenarios import FEAT, scenario  # noqa: E402

LX = FEAT["elevator"]["landing_edge_x"]          # 9.0 landing edge; cab floor starts at 9.032
GAP = FEAT["elevator"]["gap"]
KT, I0 = 0.66, 0.35
TAU_299 = round((2.99 - I0) * KT, 2)              # 1.74 N*m
# Review re-check (2026-11-22): battery sag, ILIM tolerance and the overload window as env overrides (spawned workers
# inherit the env, so every worker sees the same values). Defaults = the nominal study.
DS.V_EFF = float(os.environ.get("ELEV_VEFF", DS.V_EFF))      # motor curve supply voltage (nominal 12.0 V)
TAU_299 = float(os.environ.get("ELEV_TAU", TAU_299))          # wheel torque limit; ILIM low tolerance = 1.60 N*m
OVL_S = float(os.environ.get("ELEV_OVL_S", 2.0))               # DRIVE_OVERLOAD window (fw 2 s; CR-ACT3 asks 1 s)
VARDIR = os.environ.get("ELEV_VARDIR", os.path.expanduser("~/autocart/runs/elevator/variants"))

# Swept band through the door plane: a robot point (px, py) moving along heading th through the sill line at lateral offset
# y0 crosses the plane at y0 + py / cos(th) (px drops out), so only the lateral extent matters. Collision-geom footprint of
# the stowed robot (computed from the MJCF): py from -0.407 (arm spine, right) to +0.215 (e-stop, left).
PY_MIN, PY_MAX = -0.407, 0.215


def band_y0(heading):
    """Lateral offset of the path (at the sill) that centres the swept band in the opening, for any heading."""
    c = math.cos(heading)
    return -(PY_MIN + PY_MAX) / 2.0 / c


# ------------------------------------------------------------------------------------------------ robot variants
def _caster_body(tag, x, y, r, trail):
    zl = r - 0.045 - 0.0105          # base origin at axle height 0.045; swivel plate frame at +0.0105 (stock)
    return (f'<body name="caster_{tag}_swivel" pos="{x} {y} 0.0105">\n'
            f'          <inertial pos="0.01 0 -0.01525" mass="0.0420" diaginertia="2e-5 2e-5 2e-5"/>\n'
            f'          <joint name="caster_{tag}_swivel_joint" type="hinge" axis="0 0 1" damping="0.0005" armature="2e-5"/>\n'
            f'          <body name="caster_{tag}_wheel_link" pos="{trail} 0 {zl:.4f}">\n'
            f'            <inertial pos="0 0 0" mass="{0.028 * (r / 0.025) ** 2:.4f}" diaginertia="1.2e-5 2.2e-5 1.2e-5"/>\n'
            f'            <joint name="caster_{tag}_wheel_joint" type="hinge" axis="0 1 0" damping="0.0002"/>\n'
            f'            <geom name="caster_{tag}" class="caster_wheel" zaxis="0 1 0" size="{r} 0.009"/>\n'
            f'          </body>\n        </body>')


def _rc_opt(s, opt):
    """rc<r_mm>[x<swivel_x_mm>][y<half_track_mm>][t<trail_mm>]: rear corner casters with a given wheel radius / position."""
    mo = re.fullmatch(r"rc(\d+(?:\.\d+)?)(?:x(-?\d+))?(?:y(\d+))?(?:t(\d+))?", opt)
    r = float(mo.group(1)) / 1000.0
    x = float(mo.group(2) or -190) / 1000.0
    y = float(mo.group(3) or 150) / 1000.0
    t = float(mo.group(4) or 20) / 1000.0
    pat = r'<body name="caster_bl_swivel".*?</body>\s*</body>\s*<body name="caster_br_swivel".*?</body>\s*</body>'
    s, n = re.subn(pat, _caster_body("bl", x, y, r, t) + "\n        " + _caster_body("br", x, -y, r, t), s, flags=re.S)
    assert n == 1, "rc needs cc first"
    return s


def lowcrd(s):
    a = '<geom name="battery_cradle" type="box" pos="-0.04325 0 0.019" size="0.05975 0.102 0.034"/>'
    assert a in s
    # rev H2 (2026-11-22 review): CRADLE_FLOOR_Z env (mm, default 20); base origin = axle height 45 mm. Cradle box bottom =
    # floor z; battery mass moved by the same delta as its CAD centre (floor + 3 + 33 for the 66 mm battery; rev H 55.5 at floor 20).
    fz = float(os.environ.get("CRADLE_FLOOR_Z", "20")) / 1000.0
    s = s.replace(a, f'<geom name="battery_cradle" type="box" pos="-0.03775 0 {fz - 0.045 + 0.035:.4f}" size="0.05725 0.102 0.035"/>')
    b = '<geom name="battery" class="mass" type="box" pos="-0.039 0 0.0655"'
    assert b in s
    s = s.replace(b, f'<geom name="battery" class="mass" type="box" pos="-0.039 0 {0.0555 + (fz + 0.036 - 0.0555):.4f}"')
    c = '<geom name="storage_bin" type="box" pos="-0.115 -0.165 0.11"'
    assert c in s
    s = s.replace(c, '<geom name="storage_bin" type="box" pos="-0.115 -0.165 0.114"')
    return s.replace('<site name="laser"', '<geom name="drawer_sled" class="mass" type="box" pos="-0.115 -0.165 0.112" '
                     'size="0.09 0.125 0.002" mass="0.30"/>\n      <site name="laser"')


def make_variant(name):
    path = os.path.join(VARDIR, name + ".xml")
    if os.path.exists(path):
        return path
    src = os.path.join(SIM, "model", "autocart.xml")
    s = open(src).read()
    s = s.replace('meshdir="meshes"', f'meshdir="{os.path.join(SIM, "model", "meshes")}"')
    import dyn
    for a, b in dyn.FIXBLK:
        s = s.replace(a, b)
    # autocart.xml was regenerated after rev2: the arm_link inertial now prints 0.01143 0.206348 (same values to 1 um)
    s = s.replace('pos="0.01143 0.206348 0.060211" mass="0.5885"', 'pos="0.011429 0.206347 0.060211" mass="0.5885"')
    for opt in name.split("+"):
        if re.fullmatch(r"rc\d.*", opt):
            s = _rc_opt(s, opt)
        elif re.fullmatch(r"rcs[LR]\d+", opt):   # stagger: move ONE rear corner caster rearward by N mm (L = +y side)
            tag = "bl" if opt[3] == "L" else "br"
            dx = float(opt[4:]) / 1000.0
            mo = re.search(rf'<body name="caster_{tag}_swivel" pos="([-\d.]+) ', s)
            s = s.replace(mo.group(0), f'<body name="caster_{tag}_swivel" pos="{float(mo.group(1)) - dx:.4f} ')
        elif opt == "lowcrd":     # BASE rev H: battery lowered 10.5 mm (cradle floor z 20), drawer sled 0.30 kg, bin +4 mm
            s = lowcrd(s)
        elif opt == "nocblk":      # rear centre caster spacer block removed with the centre caster (corner-caster base)
            s, n = re.subn(r'\s*<geom name="cblk_b"[^>]*/>', "", s)
            assert n == 1
        else:
            s = dyn._opt(s, opt)
    os.makedirs(VARDIR, exist_ok=True)
    tmp = path + f".{os.getpid()}"
    with open(tmp, "w") as fh:
        fh.write(s)
    os.replace(tmp, path)
    return path


def world_variant(kind):
    """'up' = store.xml (cab +10 mm); 'down' = cab floor at -10 mm; 'flush' = 0 mm."""
    src = os.path.join(SIM, "world", "store.xml")
    if kind == "up":
        return src
    z = {"down": -0.010, "flush": 0.0}[kind]
    path = os.path.join(VARDIR, f"store_{kind}.xml")
    if not os.path.exists(path):
        s = open(src).read()
        old = '<geom name="gnd_elevator_cab" type="box" pos="9.782 0 -0.045" size="0.75 0.7 0.055"'
        assert old in s
        s = s.replace(old, f'<geom name="gnd_elevator_cab" type="box" pos="9.782 0 {z - 0.055:.4f}" size="0.75 0.7 0.055"')
        s = s.replace('file="tags/', f'file="{os.path.join(SIM, "world", "tags")}/')
        os.makedirs(VARDIR, exist_ok=True)
        tmp = path + f".{os.getpid()}"
        with open(tmp, "w") as fh:
            fh.write(s)
        os.replace(tmp, path)
    return path


# ------------------------------------------------------------------------------------------------ controller
def _set_friction(sim, P):
    import mujoco
    m = sim.m
    mu = P.get("floor_mu", 1.0)
    for g in range(m.ngeom):
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if n.startswith("gnd_"):
            m.geom_friction[g, 0] = mu
        elif re.search(r"/caster_[a-z]+$", n):
            m.geom_friction[g, 0] = mu
        elif n.endswith("/left_wheel") or n.endswith("/right_wheel"):
            m.geom_friction[g, 0] = max(mu, P.get("tyre_mu") or 0.0)


class Watch:
    """DRIVE_STALL watchdog + crossing metrics, called every control tick."""

    def __init__(self, sim):
        self.sim = sim
        self.run = 0.0
        self.trip = False
        self.ov_run = 0.0
        self.overload = False                # firmware DRIVE_OVERLOAD: >= 70 % torque, speed < 25 % of command, 2 s
        self.prog = []                       # (t, x) for the sill progress check (true pose = lidar/AMCL stand-in)
        self.noprog = False
        self.ilim_s = 0.0
        self.peakA = 0.0
        self.vmin = 9.0
        self.dt = sim.ctrl_dt

    def tick(self, crossing):
        sim, r = self.sim, self.sim.robot
        m, d = sim.m, sim.d
        stalled = False
        at_lim_any = False
        ov = False
        for jn in ("left_wheel_joint", "right_wheel_joint"):
            a = r.act[jn]
            tau = float(d.actuator_force[a])
            lo, hi = m.actuator_ctrlrange[a]
            lim = hi if tau >= 0 else -lo
            self.peakA = max(self.peakA, abs(tau) / KT + I0)
            w_ref = (r.v_cmd + (-1 if jn.startswith("left") else 1) * r.w_cmd * r.track / 2) / r.wheel_r
            at_lim = abs(tau) >= 0.95 * max(lim, 1e-6) and abs(tau) > 0.3
            at_lim_any |= at_lim
            if at_lim and abs(w_ref) > 0.5 and abs(r.qd(jn)) < 0.1 * abs(w_ref):
                stalled = True
            if abs(tau) >= 0.7 * max(lim, 1e-6) and abs(tau) > 0.3 and abs(w_ref) > 0.5 and abs(r.qd(jn)) < 0.25 * abs(w_ref):
                ov = True
        if at_lim_any:
            self.ilim_s += self.dt
        self.run = self.run + self.dt if stalled else 0.0
        if self.run >= 0.5:
            self.trip = True
        self.ov_run = self.ov_run + self.dt if ov else 0.0
        if self.ov_run >= OVL_S:
            self.overload = True
        x = r.pose2d()[0]
        self.prog.append((sim.t, x))
        while self.prog and sim.t - self.prog[0][0] > 1.5:
            self.prog.pop(0)
        if crossing and r.v_cmd > 0.1 and sim.t - self.prog[0][0] > 1.4 and abs(x - self.prog[0][1]) < 0.03:
            self.noprog = True
        if crossing:
            v, _ = r.body_vel()
            self.vmin = min(self.vmin, abs(v))

    def marks(self):
        s = self.sim
        s.mark("ilim_s", round(self.ilim_s, 2))
        s.mark("peak_wheel_A", round(self.peakA, 2))
        s.mark("v_min_crossing", round(self.vmin, 3) if self.vmin < 9 else None)


def _drive_to(sim, W, P, v, heading, x_goal, sgn, t_max, stop_at=None):
    """Heading-hold drive at v; returns 'goal' | 'stall' | 'timeout' | 'stopped'."""
    r = sim.robot
    t_end = sim.t + t_max
    while sim.t < t_end:
        x, _, _ = r.pose2d()
        if (x - x_goal) * sgn >= 0:
            return "goal"
        if stop_at is not None and (x - stop_at) * sgn >= 0:
            return "stopped"
        r.cmd_vel(v, S.heading_hold(sim, heading))
        crossing = abs(x - LX) < 0.45
        W.tick(crossing)
        if P.get("watchdog", True) and W.trip:
            return "stall"
        if P.get("watchdog", True) and W.overload:
            return "overload"
        if P.get("retry") and W.noprog:      # sill progress check (pose-based, catches wheel slip): recipe only
            return "noprogress"
        yield
    return "timeout"


def _rotate_to(sim, W, heading, t_max=6.0):
    r = sim.robot
    t_end = sim.t + t_max
    while sim.t < t_end:
        _, _, yaw = r.pose2d()
        e = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
        if abs(e) < math.radians(1.0) and abs(r.body_vel()[1]) < 0.05:
            break
        r.cmd_vel(0.0, max(-0.6, min(0.6, 2.0 * e)))
        W.tick(False)
        yield
    r.cmd_vel(0.0, 0.0)


def _cross_leg(sim, W, P, hd_cross, x_goal, sgn, res):
    """One sill crossing with the recipe's stop-on-sill hold and back-off retry. res['out'], res['tries'] filled in."""
    r = sim.robot
    out = None
    tries = 0
    while True:
        tries += 1
        W.trip, W.run, W.overload, W.ov_run, W.noprog, W.prog = False, 0.0, False, 0.0, False, []
        stop_at = P.get("stop_at") if tries == 1 else None
        gen = _drive_to(sim, W, P, P["v"], hd_cross, x_goal, sgn, 20.0, stop_at)
        try:
            while True:
                next(gen)
                yield
        except StopIteration as e:
            out = e.value
        if out == "stopped":                  # e.g. collision monitor HOLD with the rear casters at the sill
            r.cmd_vel(0.0, 0.0)
            r.hard_stop()
            sim.note("hold on sill")
            yield from DS.wait(sim, P.get("hold_s", 1.5))
            sim.mark("held_on_sill", True)
            W.prog = []
            P = dict(P, stop_at=None)
            gen2 = _drive_to(sim, W, P, P["v"], hd_cross, x_goal, sgn, 20.0)
            try:
                while True:
                    next(gen2)
                    yield
            except StopIteration as e:
                out = e.value
        if out == "goal":
            break
        sim.note(f"try {tries}: {out}")
        if not P.get("retry") or tries > P.get("retries", 2):
            break
        # recovery: stop, back out along the crossing heading 0.55 m (or until clear), turn to the skew heading, retry
        r.cmd_vel(0.0, 0.0)
        yield from DS.wait(sim, 0.5)
        x0, _, _ = r.pose2d()
        W.trip, W.run, W.overload, W.ov_run, W.noprog, W.prog = False, 0.0, False, 0.0, False, []
        t_end = sim.t + 6.0
        while sim.t < t_end and abs(r.pose2d()[0] - x0) < P.get("backoff", 0.55):
            r.cmd_vel(-0.15, S.heading_hold(sim, hd_cross))
            W.tick(False)
            yield
        r.cmd_vel(0.0, 0.0)
        yield from DS.wait(sim, 0.5)
        yield from _rotate_to(sim, W, hd_cross)
    res["out"], res["tries"] = out, tries


def _elev(sim):
    r, P = sim.robot, sim.params
    _set_friction(sim, P)
    W = Watch(sim)
    yield from DS.wait(sim, 0.3)
    r.a_lin = P.get("a_lin", 0.4)
    sgn = P["sgn"]
    hd_cross = P["hd_cross"]                 # heading actually used for the crossing
    if P.get("behaviour") in ("square", "seq"):   # turn in place at the staging point to the skew heading, then go
        hd_cross = P["hd_square"]
        yield from _rotate_to(sim, W, hd_cross)
    res = {}
    yield from _cross_leg(sim, W, P, hd_cross, P["x_goal"], sgn, res)
    out, tries = res["out"], res["tries"]
    if P.get("behaviour") == "seq" and out == "goal":
        # full sequence: entered to the cab centre; turn 180 deg in place (same skew, robot frame), leave forward
        r.cmd_vel(0.0, 0.0)
        yield from DS.wait(sim, 0.5)
        hd2 = P["hd_out"]
        yield from _rotate_to(sim, W, hd2, t_max=15.0)
        _, _, yaw = r.pose2d()
        sim.mark("turn_err_deg", round(math.degrees(math.atan2(math.sin(hd2 - yaw), math.cos(hd2 - yaw))), 1))
        res2 = {}
        yield from _cross_leg(sim, W, dict(P, stop_at=None), hd2, P["x_goal_out"], -1, res2)
        out, tries = res2["out"], tries + res2["tries"]
    r.cmd_vel(0.0, 0.0)
    sim.mark("goal_reached", out == "goal")
    sim.mark("outcome", out)
    sim.mark("tries", tries)
    sim.mark("t_cross", round(sim.t, 2))
    W.marks()
    yield from DS.wait(sim, 1.0)
    sim.mark("final_tilt_deg", round(r.tilt_deg(), 2))


ELEV_CHECKS = dict(S.TERRAIN_CHECKS)
SCN = {}   # name -> (robot variant, world, mods)


def add(direction, world, yaw, v, mu, robot, behaviour="direct", resid=0.0, tyre_mu=None, stop=False, retry=False,
        tag=""):
    """direction 'in' (landing -> cab, +x) or 'out' (cab -> landing, -x). yaw = crossing angle (deg, + = CCW).
    behaviour 'direct' = straight line at the crossing angle; 'square' = start at the crossing angle 0.85 m out, rotate in
    place to the sill normal + resid, then drive through (the recipe)."""
    th = math.radians(yaw)
    zc = {"up": 0.010, "down": -0.010, "flush": 0.0}[world]
    if direction == "in":
        base_hd = 0.0
        hd_app = th
        hd_cross = (math.radians(resid) if behaviour == "square" else th)
        y0 = band_y0(hd_cross)
        d0 = 0.85
        spawn = (LX - d0 * math.cos(hd_app), y0 - d0 * math.sin(hd_app), hd_app)
        if behaviour == "square":   # Nav2 staging pose: on the centre line 0.85 m out, arriving at the approach heading
            spawn = (LX - d0 * math.cos(hd_cross), y0 - d0 * math.sin(hd_cross), hd_app)
        # goal: every caster on the cab floor; at 30 deg stop earlier so the 1.40 m cab's side wall is not reached
        x_goal, sgn, spawn_z = LX + (0.36 if abs(yaw) >= 25 and behaviour == "direct" else 0.45), 1, 0.0
        stop_at = LX + 0.20          # robot centre 0.20 past the edge: rear caster contact (-0.21 trailing) over the gap
    else:
        base_hd = math.pi
        hd_app = math.pi + th
        hd_cross = math.pi + (math.radians(resid) if behaviour == "square" else th)
        y0 = band_y0(hd_cross)
        d0 = 0.45 if abs(yaw) >= 25 else (0.62 if (yaw or behaviour == "square") else 0.85)   # start inside the 1.40 m cab
        spawn = (LX + GAP + d0 * math.cos(th), y0 + d0 * math.sin(th), hd_app)
        if behaviour == "square":
            spawn = (LX + GAP - d0 * math.cos(hd_cross), y0 - d0 * math.sin(hd_cross), hd_app)
        x_goal, sgn, spawn_z = LX - (0.36 if abs(yaw) >= 25 and behaviour == "direct" else 0.45), -1, zc
        stop_at = LX + GAP - 0.20
    p = dict(v=v, x_goal=x_goal, sgn=sgn, hd_cross=hd_cross, hd_square=base_hd + math.radians(resid), floor_mu=mu,
             behaviour=behaviour, tyre_mu=tyre_mu, retry=retry, world=world, robot=robot)
    if stop:
        p["stop_at"] = stop_at
    name = (f"elev_{direction}_{world}_y{yaw:+d}_v{v:.2f}_mu{mu}_{behaviour}" + (f"_r{resid:+.0f}" if behaviour == "square" else "")
            + (f"_tyre{tyre_mu}" if tyre_mu else "") + ("_stop" if stop else "") + ("_retry" if retry else "")
            + f"__{robot}" + tag)
    cams = ("cam_elevator", "follow") if direction == "in" else ("cam_elevator", "cam_elevator_cab")
    scenario(name, spawn=spawn, spawn_z=spawn_z, joints=DS.joints_of("stow"), duration=30.0 if retry else 16.0,
             cams=cams, kind="elev", params=p, checks=dict(ELEV_CHECKS))(DS.with_curve(_elev))
    SCN[name] = (robot, world, {"wheel_tau_max": TAU_299})
    return name


# Full sequence geometry (review item). The footprint is asymmetric, so after a 180 deg turn the arm side is on the other
# side of the door: a straight exit needs the mirrored lateral offset. Entering with the nose toward the arm side (skew -h)
# and leaving with the nose toward the e-stop side (+h, robot frame) puts both paths on ONE straight line through the
# door: the lines y = Y0/cos h -/+ (x - LX) tan h meet at x - LX = Y0 / sin h (0.56 m for h = 10 deg, robot centre on the
# door centre line). So: enter, stop with the centre 0.56 m past the landing edge, turn in place, leave. No shuffle.
SEQ_TURN_X = round(band_y0(0.0) / math.sin(math.radians(10.0)), 2)     # 0.56 m


def add_seq(world, r_in, r_out, v, mu, robot, tag=""):
    """Full elevator sequence: staging 0.85 m out (30 deg approach), turn to the entry skew r_in (deg, negative = nose
    toward the arm side), enter until the robot centre is SEQ_TURN_X past the landing edge, turn in place to face out at
    pi + r_out (r_out positive = nose toward the e-stop side), leave forward until the centre is 0.45 m past the landing
    edge. r_in / r_out off +-10 = the heading tolerance. World 'up' = hard entry, 'down' = hard exit."""
    hd = math.radians(r_in)
    y0 = band_y0(hd)
    d0 = 0.85
    spawn = (LX - d0 * math.cos(hd), y0 - d0 * math.sin(hd), math.radians(30))
    p = dict(v=v, x_goal=LX + SEQ_TURN_X, x_goal_out=LX - 0.45, sgn=1, hd_cross=hd, hd_square=hd,
             hd_out=math.pi + math.radians(r_out), floor_mu=mu, behaviour="seq", tyre_mu=None, retry=True, world=world,
             robot=robot)
    name = f"elev_seq_{world}_in{r_in:+d}_out{r_out:+d}_v{v:.2f}_mu{mu}__{robot}" + tag
    scenario(name, spawn=spawn, spawn_z=0.0, joints=DS.joints_of("stow"), duration=60.0,
             cams=("cam_elevator", "cam_elevator_cab"), kind="elev", params=p,
             checks=dict(ELEV_CHECKS))(DS.with_curve(_elev))
    SCN[name] = (robot, world, {"wheel_tau_max": TAU_299})
    return name


# ------------------------------------------------------------------------------------------------ sets
BASE = "cc+elbow180+soft+nocblk+lowcrd"
SETS = {}


def _reg(setname, names):
    SETS.setdefault(setname, []).extend(names)


def build_sets():
    YAWS = (-30, -15, 0, 15, 30)
    VS = (0.15, 0.20, 0.25, 0.30, 0.35)
    # 1. pass map for the recommended base (rear corner casters, 2" casters, stock tyres), ILIM 2.99 A
    for rb in (BASE, BASE + "+basket4"):
        for d, w, mu, yaw, v in itertools.product(("in", "out"), ("up", "down"), (0.5, 1.0), YAWS, VS):
            _reg("map", [add(d, w, yaw, v, mu, rb)])
    # 2. geometry / tyre candidates on the hard cells (enter up, exit down = rear casters climb out of the gap) on mu 0.5
    cands = [BASE + "+rc31.75", BASE + "+rc38", BASE + "+rc25x-150", BASE + "+rc25x-230", BASE + "+rc25t30",
             BASE + "+rc25y120", BASE + "+gap16"]
    for rb0 in cands:
        for rb in (rb0, rb0 + "+basket4"):
            for d, w in (("in", "up"), ("out", "down")):
                for yaw, v in itertools.product(YAWS, VS):
                    _reg("geom", [add(d, w, yaw, v, 0.5, rb)])
    for tm in (0.7, 0.9):
        for rb in (BASE, BASE + "+basket4"):
            for d, w in (("in", "up"), ("out", "down")):
                for yaw, v in itertools.product(YAWS, VS):
                    _reg("tyre", [add(d, w, yaw, v, 0.5, rb, tyre_mu=tm)])
    # 2b. staggered rear casters (the two rear casters reach the gap at different times on a square approach)
    for rb0 in (BASE + "+rcsL50", BASE + "+rcsR50", BASE + "+rcsR80"):
        for rb in (rb0, rb0 + "+basket4"):
            for d, w in (("in", "up"), ("out", "down")):
                for yaw, v in itertools.product(YAWS, VS):
                    _reg("stagger", [add(d, w, yaw, v, 0.5, rb)])
    # 2c. small crossing angles (Nav2 residual) for the main candidates
    for rb0 in (BASE, BASE + "+rc38", BASE + "+rc31.75", BASE + "+rcsL50", BASE + "+rcsR50", BASE + "+rcsR80"):
        for rb in (rb0, rb0 + "+basket4"):
            for d, w in (("in", "up"), ("out", "down")):
                for yaw, v in itertools.product((-10, -5, 5, 10), (0.20, 0.25, 0.30, 0.35)):
                    _reg("fine", [add(d, w, yaw, v, 0.5, rb)])
    cands += [BASE + "+rcsL50", BASE + "+rcsR50", BASE + "+rcsR80"]
    # 3. margin sets (filled for every candidate robot): mu 0.4, + square-up recipe with residual error, stop-on-sill
    for rb0 in [BASE] + cands:
        for rb in (rb0, rb0 + "+basket4"):
            for d, w in (("in", "up"), ("in", "down"), ("out", "up"), ("out", "down")):
                for yaw, v in itertools.product((-15, 0, 15), VS):
                    _reg("mu04", [add(d, w, yaw, v, 0.4, rb)])
                for yaw, resid, v in itertools.product((-30, 30), (-5, 0, 5), (0.20, 0.25, 0.30)):
                    _reg("recipe", [add(d, w, yaw, v, 0.5, rb, behaviour="square", resid=resid)])
                for yaw, v in itertools.product((-15, 0, 15), (0.20, 0.25, 0.30)):
                    _reg("stop", [add(d, w, yaw, v, 0.5, rb, stop=True)])
                    _reg("stop", [add(d, w, yaw, v, 0.5, rb, stop=True, retry=True)])
    # 4. FINAL confirmation (2026-11-22, current watchdogs): skewed-crossing recipe on the stock 2" corner casters vs a
    #    square crossing on 3" rear casters. Staging pose 0.85 m out at a 30 deg approach, rotate in place to the crossing
    #    heading (resid = crossing angle to the sill normal), then drive through without stopping.
    for rb in (BASE, BASE + "+basket4"):
        for d, w in (("in", "up"), ("in", "down"), ("out", "up"), ("out", "down")):
            for mu in (0.4, 0.5):
                for resid, v in itertools.product((-15, -10, -5, 5, 10, 15), (0.25, 0.30, 0.35)):
                    _reg("final", [add(d, w, 30, v, mu, rb, behaviour="square", resid=resid)])
            for resid in (-15, -10, -5, 5, 10, 15):
                _reg("final", [add(d, w, 30, 0.30, 1.0, rb, behaviour="square", resid=resid)])
    for rb in (BASE + "+rc38", BASE + "+rc38+basket4"):
        for d, w in (("in", "up"), ("in", "down"), ("out", "up"), ("out", "down")):
            for mu in (0.4, 0.5):
                for resid, v in itertools.product((-5, 0, 5), (0.25, 0.30, 0.35)):
                    _reg("final", [add(d, w, 30, v, mu, rb, behaviour="square", resid=resid)])
    for rb in (BASE, BASE + "+basket4"):
        for d, w in (("in", "up"), ("out", "down")):
            for yaw in (-10, 10):
                _reg("final", [add(d, w, yaw, 0.30, 0.5, rb, stop=True)])
                _reg("final", [add(d, w, yaw, 0.30, 0.5, rb, stop=True, retry=True)])

    # 5. REVIEW RE-CHECK (2026-11-22): the recipe cells at 0.30 m/s (both skew signs, 4 directions, 2 loads, mu 0.5 + 1.0)
    #    run under ELEV_VEFF / ELEV_TAU / ELEV_OVL_S overrides, with the back-off retry on (the recipe as implemented),
    #    plus the full in -> turn 180 -> out sequence on the fixed (mast-side, negative) skew sign.
    for rb in (BASE, BASE + "+basket4"):
        for d, w in (("in", "up"), ("in", "down"), ("out", "up"), ("out", "down")):
            for mu in (0.5, 1.0):
                for resid in (-15, -10, -5, 5, 10, 15):
                    _reg("recheck", [add(d, w, 30, 0.30, mu, rb, behaviour="square", resid=resid, retry=True)])
        for w in ("up", "down"):
            for mu in (0.5, 1.0):
                for r_in, r_out in itertools.product((-13, -10, -7), (7, 10, 13)):
                    _reg("seq", [add_seq(w, r_in, r_out, 0.30, mu, rb)])


build_sets()


# ------------------------------------------------------------------------------------------------ runner
KEEP = ("name", "error", "passed", "tier", "tipped", "max_tilt_deg", "min_dynamic_margin_m", "drive_wheel_airborne_max_episode_s",
        "marks", "battery_peak_A", "contact_counts", "wall_s")


def work(args):
    name, out, video = args
    import loader
    robot, world, mods = SCN[name]
    rx = make_variant(robot)
    wx = world_variant(world)
    dfl = list(loader.build.__defaults__)
    dfl[3] = wx
    loader.build.__defaults__ = tuple(dfl)
    if video:
        import dyn
        dyn._patch_follow("ter_" + name)
    import run as H
    res = H.run_one(name, rx, out, video, None, mods, None)
    row = {k: res.get(k) for k in KEEP}
    row["failed_checks"] = [c for c in (res.get("checks") or []) if not c["ok"]]
    if not video:
        ts = os.path.join(out, name, "timeseries.csv")
        if os.path.exists(ts):
            os.remove(ts)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run", "video", "list"))
    ap.add_argument("--set", default="map")
    ap.add_argument("--names", default="")
    ap.add_argument("--filter", default="")
    ap.add_argument("--out", default="")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    if a.cmd == "list":
        for k, v in SETS.items():
            print(k, len(v))
        return
    names = a.names.split(",") if a.names else [n for s in a.set.split(",") for n in SETS[s]]
    if a.filter:
        names = [n for n in names if re.search(a.filter, n)]
    names = list(dict.fromkeys(names))
    os.makedirs(a.out, exist_ok=True)
    # build variants once in the parent (avoid races)
    for n in names:
        make_variant(SCN[n][0])
        world_variant(SCN[n][1])
    jobs = [(n, a.out, a.cmd == "video") for n in names]
    import multiprocessing as mp
    rows = []
    with mp.get_context("spawn").Pool(max(1, min(8, a.workers))) as pool:
        for i, row in enumerate(pool.imap_unordered(work, jobs, chunksize=1)):
            rows.append(row)
            if i % 50 == 0:
                print(f"{i + 1}/{len(jobs)} {row['name']} passed={row.get('passed')} err={bool(row.get('error'))}", flush=True)
    tag = a.cmd + "_" + (a.set.replace(",", "_") if not a.names else "names") + (("_" + re.sub(r"\W", "", a.filter)) if a.filter else "")
    with open(os.path.join(a.out, f"results_{tag}.json"), "w") as fh:
        json.dump(rows, fh, indent=1, default=str)
    print("errors:", [r["name"] for r in rows if r.get("error")][:10])


if __name__ == "__main__":
    main()

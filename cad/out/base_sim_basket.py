"""Base rev H basket + drawer check (MuJoCo 3.3.7). CAD frame (X right/arm side, Y forward, Z up), metres.
A heavy 'chassis' carrying the bin (and optionally 2 dividers) is driven through a mission-like motion: the three e2e items
are dropped one at a time from the gripper height at their drop points, each followed by a drive segment; the run ends with
an elevator crossing (pitch to 6.1 deg + 10 mm drop jolt), a 1.5 m/s^2 abuse stop and a 0.3 m/s^2 lateral swerve.
The drawer sled is a slide joint on the chassis with the gravity detent modelled as its real geometry: two 90-deg ridges
seated in a V groove (rails' top slot), so it can only open by riding up 1.5 mm against gravity.
Counts: item lost (left the bin), item not in its own bay, drawer opened (> 3 mm)."""
import sys, json, math, random
import numpy as np
import mujoco

import os
BIN_DX = float(os.environ.get('BIN_DX', '0.040'))   # rev H bin x 85..325; 0 = rev G position
BIN_X, BIN_Y, Z_FLOOR, Z_RIM, WALL = (0.045 + BIN_DX, 0.285 + BIN_DX), (-0.200, -0.030), 0.1165, 0.204, 0.0025
DIV_X, DIV_TOP, DIV_T = (0.160, 0.220), 0.196, 0.0024
DROPS = (0.130, 0.190, 0.250)
ARM_Y = -0.110
ITEMS = [  # name, kind, size (half extents / r, half h), mass, bay
    ("tea_box", "box", (0.025, 0.035, 0.040), 0.15, 0),
    ("soup_can", "cylinder", (0.025, 0.050), 0.40, 1),
    ("juice_can", "cylinder", (0.025, 0.050), 0.50, 2),
]


def xml(dividers, single_drop, foam=False):
    divx = dividers if isinstance(dividers, tuple) else (DIV_X if dividers else ())
    g = []
    cx, cy = sum(BIN_X) / 2, sum(BIN_Y) / 2
    hx, hy = (BIN_X[1] - BIN_X[0]) / 2, (BIN_Y[1] - BIN_Y[0]) / 2
    zf = Z_FLOOR - WALL / 2
    if foam:   # closed-cell foam mat on the bin floor: softer, over-damped contact (no rebound)
        g.append(f'<geom mass="0.005" type="box" pos="{cx} {cy} {Z_FLOOR - 0.015}" size="{hx - WALL} {hy - WALL} 0.015" solref="0.01 1.0" friction="0.4 0.005 0.0001"/>')
    else:
        g.append(f'<geom mass="0.005" type="box" pos="{cx} {cy} {zf}" size="{hx} {hy} {WALL/2}"/>')
    hz = (Z_RIM - Z_FLOOR) / 2
    zc = Z_FLOOR + hz
    g.append(f'<geom mass="0.005" type="box" pos="{BIN_X[0]+WALL/2} {cy} {zc}" size="{WALL/2} {hy} {hz}"/>')
    g.append(f'<geom mass="0.005" type="box" pos="{BIN_X[1]-WALL/2} {cy} {zc}" size="{WALL/2} {hy} {hz}"/>')
    g.append(f'<geom mass="0.005" type="box" pos="{cx} {BIN_Y[0]+WALL/2} {zc}" size="{hx} {WALL/2} {hz}"/>')
    g.append(f'<geom mass="0.005" type="box" pos="{cx} {BIN_Y[1]-WALL/2} {zc}" size="{hx} {WALL/2} {hz}"/>')
    if divx:
        dz = (DIV_TOP - Z_FLOOR) / 2
        for x in divx:
            g.append(f'<geom mass="0.005" type="box" pos="{x} {cy} {Z_FLOOR+dz}" size="{DIV_T/2} {hy-WALL-0.0005} {dz}"/>')
    items = []
    for i, (n, k, sz, m, _) in enumerate(ITEMS):
        s = " ".join(str(v) for v in sz)
        items.append(f'<body name="{n}" pos="{1+i} 0 0.5"><freejoint name="{n}"/><geom type="{k}" size="{s}" mass="{m}" friction="0.4 0.005 0.0001" condim="4"/></body>')
    # drawer sled: slide along Y on the chassis; 2 ridges (boxes rotated 45 deg) in a V groove fixed on the chassis
    return f"""<mujoco><option timestep="0.0005" gravity="0 0 -9.81" cone="elliptic" impratio="5" integrator="implicitfast"><flag filterparent="disable" multiccd="enable"/></option>
<default><geom friction="0.4 0.005 0.0001" solref="0.004 1"/></default>
<worldbody><geom type="plane" size="5 5 0.1" pos="0 0 -0.3"/>
<body name="chassis" pos="0 0 0">
  <joint name="cx" type="slide" axis="1 0 0" damping="0"/><joint name="cy" type="slide" axis="0 1 0"/><joint name="cz" type="slide" axis="0 0 1"/>
  <joint name="pitch" type="hinge" axis="1 0 0" pos="0 0 0"/>
  <geom type="box" pos="0 0 0.05" size="0.2 0.2 0.01" mass="200" contype="0" conaffinity="0"/>
  <geom name="rail_top" type="box" pos="0.11 -0.18575 0.105" size="0.05 0.00425 0.005" friction="0.3 0.005 0.0001"/>
  <geom name="v_rear_flank" type="box" pos="0.11 -0.18287 0.10713" size="0.05 0.003 0.003" euler="45 0 0" friction="0.3 0.005 0.0001"/>
  <body name="sled" pos="0 0 0.110">
    <joint name="drawer" type="slide" axis="0 -1 0" damping="2" range="0 0.126" limited="true"/>
    <joint name="sled_z" type="slide" axis="0 0 1" range="0 0.002" limited="true"/>
    <geom type="box" pos="{cx} {cy} 0.002" size="{hx} {hy} 0.002" mass="0.68" contype="0" conaffinity="0"/>
    <geom name="ridge" type="box" pos="0.11 -0.180 -0.0" size="0.05 0.00106 0.00106" euler="45 0 0" mass="0.001" friction="0.3 0.005 0.0001"/>
    <body name="bin" pos="0 0 -0.110">{''.join(g)}</body>
  </body>
</body>
{''.join(items)}
</worldbody>
<actuator>
  <position joint="cx" kp="2e6" kv="4e4"/><position joint="cy" kp="2e6" kv="4e4"/><position joint="cz" kp="2e6" kv="4e4"/>
  <position joint="pitch" kp="2e6" kv="4e4"/>
</actuator></mujoco>"""


def profile(t):
    return 0.0


class Run:
    def __init__(self, dividers, single_drop, seed, foam=False, drops=None, slots=(0, 1, 2)):
        self.drops = drops or DROPS
        self.slots = slots
        self.err = 0.010
        self.m = mujoco.MjModel.from_xml_string(xml(dividers, single_drop, foam))
        self.d = mujoco.MjData(self.m)
        self.rng = random.Random(seed)
        self.single = single_drop
        self.dividers = dividers
        mujoco.mj_forward(self.m, self.d)
        self.target = np.zeros(4)
        self.ok = True

    def step_to(self, tgt, T):
        """linear ramp of the 4 chassis targets to tgt over T seconds"""
        a = self.target.copy()
        n = max(1, int(T / self.m.opt.timestep))
        for i in range(n):
            self.d.ctrl[:] = a + (np.array(tgt) - a) * (i + 1) / n
            mujoco.mj_step(self.m, self.d)
        self.target = np.array(tgt, float)

    def move(self, dist, v=0.3, acc=0.4, axis=1):
        """trapezoid move of the chassis along Y (axis 1) or X (axis 0)"""
        dt = self.m.opt.timestep
        x0 = self.target.copy(); pos, vel = 0.0, 0.0
        sgn, dist = (1 if dist > 0 else -1), abs(dist)
        t_acc = v / acc; d_acc = 0.5 * acc * t_acc ** 2
        tgt = x0.copy()
        while pos < dist - 1e-6:
            rem = dist - pos
            if rem <= d_acc and vel > 0:
                vel = max(0.02, vel - acc * dt)
            else:
                vel = min(v, vel + acc * dt)
            pos = min(dist, pos + vel * dt)
            tgt = x0.copy(); tgt[axis] += pos * sgn
            self.d.ctrl[:] = tgt
            mujoco.mj_step(self.m, self.d)
        self.target = tgt

    def hard_stop(self, v=0.39, dec=1.5):
        dt = self.m.opt.timestep
        x0 = self.target.copy(); pos, vel = 0.0, 0.0
        while vel < v:
            vel += 0.4 * dt; pos += vel * dt; t = x0.copy(); t[1] += pos; self.d.ctrl[:] = t; mujoco.mj_step(self.m, self.d)
        while vel > 0:
            vel = max(0, vel - dec * dt); pos += vel * dt; t = x0.copy(); t[1] += pos; self.d.ctrl[:] = t; mujoco.mj_step(self.m, self.d)
        self.target = t
        self.settle(1.0)

    def settle(self, T):
        n = int(T / self.m.opt.timestep)
        for _ in range(n):
            self.d.ctrl[:] = self.target
            mujoco.mj_step(self.m, self.d)

    def world_of_bin(self, p):
        """bin point (CAD frame, chassis at rest) -> world (chassis translation + pitch)"""
        x, y, z = p
        c, s = math.cos(self.target[3]), math.sin(self.target[3])
        dy = -self.d.qpos[self.m.jnt_qposadr[self.m.joint("drawer").id]]
        y = y + dy
        return np.array([x + self.target[0], y * c - z * s + self.target[1], y * s + z * c + self.target[2]])

    def drop(self, k):
        name, kind, sz, mass, bay = ITEMS[k]
        r = self.rng
        bay = self.slots[k]
        x = (self.drops[1] if self.single else self.drops[bay]) + r.uniform(-self.err, self.err)
        y = ARM_Y + r.uniform(-0.010, 0.010)
        hh = sz[2] if kind == "box" else sz[1]
        zb = r.uniform(0.255, 0.275)                       # item bottom at release (fingers z ~0.28-0.30, grasp 30 mm up)
        p = self.world_of_bin((x, y, zb + hh))
        j = self.m.joint(name)
        qa, va = self.m.jnt_qposadr[j.id], self.m.jnt_dofadr[j.id]
        yaw = r.uniform(-0.3, 0.3) + (math.pi / 2 if kind == "box" and r.random() < 0.5 else 0.0)
        tilt = r.uniform(-0.08, 0.08)
        q = np.zeros(4); mujoco.mju_euler2Quat(q, np.array([tilt, r.uniform(-0.08, 0.08), yaw]), "xyz")
        self.d.qpos[qa:qa + 3] = p; self.d.qpos[qa + 3:qa + 7] = q
        self.d.qvel[va:va + 6] = [r.uniform(-0.05, 0.05), r.uniform(-0.05, 0.05), 0, r.uniform(-0.5, 0.5), r.uniform(-0.5, 0.5), 0]
        mujoco.mj_forward(self.m, self.d)
        self.settle(1.5)

    def state(self):
        out = []
        for ii, (name, kind, sz, mass, bay) in enumerate(ITEMS):
            bay = self.slots[ii]
            j = self.m.joint(name); qa = self.m.jnt_qposadr[j.id]
            p = self.d.qpos[qa:qa + 3].copy()
            if p[0] > 0.9:
                out.append(None); continue
            # back to bin frame
            c, s = math.cos(self.target[3]), math.sin(self.target[3])
            w = p - self.target[:3]
            yb = w[1] * c + w[2] * s; zb = -w[1] * s + w[2] * c; xb = w[0]
            yb -= -self.d.qpos[self.m.jnt_qposadr[self.m.joint("drawer").id]]
            inside = BIN_X[0] < xb < BIN_X[1] and BIN_Y[0] < yb < BIN_Y[1] and zb > Z_FLOOR - 0.01
            divx = self.dividers if isinstance(self.dividers, tuple) else (DIV_X if self.dividers else ())
            edges = (BIN_X[0],) + divx + (BIN_X[1],)
            b = min(bay, len(edges) - 2) if len(divx) == 2 else (0 if self.drops[bay] < (divx[0] if divx else 9) else 1)
            own = (edges[b] < xb < edges[b + 1]) if divx else inside
            out.append(dict(inside=bool(inside), own_bay=bool(own), pos=[round(float(v), 4) for v in (xb, yb, zb)]))
        return out

    def drawer_open_mm(self):
        return float(self.d.qpos[self.m.jnt_qposadr[self.m.joint("drawer").id]]) * 1000

    def lost_now(self):
        return [i for i, it in enumerate(self.state()) if i in self.dropped and (it is None or not it["inside"])]

    def mission(self):
        max_open = 0.0
        stages = []
        self.dropped = set()
        for k in range(3):
            self.drop(k)
            self.dropped.add(k)
            stages.append(("drop%d" % k, self.lost_now()))
            self.move(2.0); self.settle(0.5); max_open = max(max_open, self.drawer_open_mm())
            self.move(-0.6, v=0.15); self.settle(0.5); max_open = max(max_open, self.drawer_open_mm())
            stages.append(("drive%d" % k, self.lost_now()))
        # elevator crossing: pitch up 6.1 deg (nose up = rear lower, +x rotation), 10 mm drop jolt in 40 ms, back level
        self.step_to(list(self.target[:3]) + [math.radians(6.1)], 0.3)
        self.settle(0.5); max_open = max(max_open, self.drawer_open_mm())
        t = self.target.copy(); t[2] -= 0.010; self.step_to(t, 0.04); self.settle(0.3)
        t = self.target.copy(); t[2] += 0.010; t[3] = math.radians(-6.1); self.step_to(t, 0.3); self.settle(0.5)
        max_open = max(max_open, self.drawer_open_mm())
        t = self.target.copy(); t[3] = 0.0; self.step_to(t, 0.3); self.settle(0.5)
        stages.append(("elevator", self.lost_now()))
        self.hard_stop(); max_open = max(max_open, self.drawer_open_mm())
        stages.append(("hard_stop", self.lost_now()))
        self.move(0.3, v=0.15, acc=0.3, axis=0); self.settle(0.5)
        self.move(-0.3, v=0.15, acc=0.3, axis=0); self.settle(0.5)
        max_open = max(max_open, self.drawer_open_mm())
        stages.append(("swerve", self.lost_now()))
        first = next((st for st, l in stages if l), None)
        return dict(items=self.state(), drawer_max_open_mm=round(max_open, 2), first_loss_stage=first)


def detent_pull(load_kg):
    """quasi-static hold force of the gravity detent: bisect the constant rearward force (held 1.0 s) that opens the
    drawer by > 2.5 mm (the ridge has left the V), with load_kg added to the sled."""
    def opens(F):
        r = Run(True, False, 0)
        r.m.body_mass[r.m.body("sled").id] += load_kg
        r.settle(0.3)
        jd = r.m.jnt_dofadr[r.m.joint("drawer").id]
        for _ in range(int(1.0 / r.m.opt.timestep)):
            r.d.qfrc_applied[:] = 0
            r.d.qfrc_applied[jd] = F
            r.d.ctrl[:] = r.target
            mujoco.mj_step(r.m, r.d)
        return r.drawer_open_mm() > 2.5
    lo, hi = 0.0, 200.0
    for _ in range(12):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if opens(mid) else (mid, hi)
    return round(hi, 2)


def _one(args):
    div, single, seed, foam, drops, slots = args[:6]
    r = Run(div, single, seed, foam, drops, slots)
    if len(args) > 6:
        r.err = args[6]
    return r.mission()


if __name__ == "__main__":
    import multiprocessing as mp
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    res = dict(detent_hold_N=json.load(open("basket_sim.json"))["detent_hold_N"] if len(sys.argv) > 2 else {"empty": detent_pull(0.0), "4kg": detent_pull(4.0)})
    with mp.Pool(8) as pool:
        D0, D1 = (0.130, 0.190, 0.250), (0.130, 0.185, 0.240)
        S0, S1 = (0, 1, 2), (2, 0, 1)      # S1: tea box -> x 250 (next to the right wall), soup can -> 130, juice can -> 190
        CASES = [("div160", (0.160,), False, False, D0, S0, 0.010), ("div160_220", (0.160, 0.220), False, False, D0, S0, 0.010),
                 ("nodiv", (), False, False, D0, S0, 0.010)]
        for tag, div, single, foam, drops, slots, err in CASES:
            rows = pool.map(_one, [(div, single, s, foam, drops, slots, err) for s in range(N)])
            lost = sum(1 for r in rows if any((it is None) or not it["inside"] for it in r["items"]))
            perched = sum(1 for r in rows if any(it and it["inside"] and it["pos"][2] > 0.172 for it in r["items"]))
            wrong = sum(1 for r in rows if any(it and not it["own_bay"] for it in r["items"]))
            dopen = max(r["drawer_max_open_mm"] for r in rows)
            res[tag] = dict(runs=N, runs_with_item_lost=lost, runs_with_item_not_on_floor=perched, runs_with_item_out_of_own_bay=wrong, drawer_max_open_mm=dopen,
                            out_of_bay_items=[[i for i, it in enumerate(r["items"]) if it and not it["own_bay"]] for r in rows if any(it and not it["own_bay"] for it in r["items"])][:10],
                            lost_items=[[i for i, it in enumerate(r["items"]) if it is None or not it["inside"]] for r in rows if any((it is None) or not it["inside"] for it in r["items"])][:10])
            import collections
            res[tag]["first_loss_stage"] = dict(collections.Counter(r["first_loss_stage"] for r in rows if r["first_loss_stage"]))
            print(res[tag]["first_loss_stage"])
            print(tag, "lost", lost, "out_of_bay", wrong, "perched", perched, "drawer", dopen, flush=True)
    print(json.dumps(res, indent=1))
    json.dump(res, open(os.environ.get("OUT_JSON", "basket_sim.json"), "w"), indent=1)

"""Per-step metrics: tip margin (static CoM and dynamic ZMP vs the contact support polygon), tilt, contacts/collisions,
actuator forces, motor + battery current (motors.json), lidar ranges (mj_multiRay from the 'laser' site)."""
import json
import math
import os
import re

import mujoco
import numpy as np

from robot import derate

HERE = os.path.dirname(os.path.abspath(__file__))
SUPPORT_RE = re.compile(r"wheel|caster|antitip|anti_tip|roller|skid", re.I)
ANTITIP_RE = re.compile(r"antitip|anti_tip|roller|skid", re.I)
G = 9.81


def hull2d(pts):
    pts = sorted(set(map(tuple, np.round(pts, 4))))
    if len(pts) < 3:
        return np.array(pts)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def _seg_dist(p, a, b):
    ab = b - a
    t = 0.0 if not ab.any() else max(0.0, min(1.0, float(np.dot(p - a, ab) / np.dot(ab, ab))))
    return float(np.linalg.norm(p - (a + t * ab)))


def signed_margin(p, hull):
    """+ inside (distance to the nearest edge), - outside. Degenerate hull (<3 pts) -> -distance."""
    if len(hull) == 0:
        return float("nan")
    if len(hull) < 3:
        if len(hull) == 1:
            return -float(np.linalg.norm(p - hull[0]))
        return -_seg_dist(p, hull[0], hull[1])
    n = len(hull)
    inside = True
    dmin = 1e9
    for i in range(n):
        a, b = hull[i], hull[(i + 1) % n]
        e = b - a
        if e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0]) < 0:      # CCW hull: right of an edge = outside
            inside = False
        dmin = min(dmin, _seg_dist(p, a, b))
    return dmin if inside else -dmin


def env_category(name):
    if name.startswith("gnd_"):
        return "ground"
    for key, cat in (("person", "person"), ("shelf", "shelf"), ("item_", "item"), ("wall", "wall"),
                     ("lintel", "wall"), ("elev", "wall")):
        if key in name:
            return cat
    return "other"


class Metrics:
    def __init__(self, m, d, robot, lidar_beams=360, lidar_range=(0.05, 12.0), lidar_noise=0.010, seed=0):
        self.m, self.d, self.r = m, d, robot
        with open(os.path.join(HERE, "motors.json")) as fh:
            self.mot = json.load(fh)
        self.gname = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}" for g in range(m.ngeom)]
        self.is_robot_geom = np.array([m.body_rootid[m.geom_bodyid[g]] == robot.root for g in range(m.ngeom)])
        self.is_support = np.array([self.is_robot_geom[g] and (bool(SUPPORT_RE.search(self.gname[g])) or
                                    self._in_wheel_body(g)) for g in range(m.ngeom)])
        self.is_antitip = np.array([self.is_robot_geom[g] and bool(ANTITIP_RE.search(self.gname[g]))
                                    for g in range(m.ngeom)])
        # footprint = wheels + casters (not anti-tip rollers): the polygon the robot can rock within without tipping
        self.footprint_geoms = [g for g in range(m.ngeom) if self.is_support[g] and not self.is_antitip[g]
                                and (m.geom_contype[g] or m.geom_conaffinity[g])]
        # drive-wheel geoms (in a wheel-joint body): 'wheel airborne' = one of these has no ground contact
        self.wheel_bodies = {self.m.jnt_bodyid[self.r.jid[j]] for j in ("left_wheel_joint", "right_wheel_joint")
                             if j in self.r.jid}
        self.touching = set()
        self.active = {}
        self.events = []
        self.counts = {}
        self.max_force = {}
        self.prev_linvel = None
        self.acc_f = np.zeros(3)
        self.lidar_n = lidar_beams
        self.lidar_rng = lidar_range
        ang = np.linspace(-math.pi, math.pi, lidar_beams, endpoint=False)
        self.lidar_ang = ang
        self.lidar_local = np.stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)], 1)
        self.last_scan = None
        self.lidar_noise = lidar_noise
        self.rng = np.random.default_rng(seed)
        self.f6 = np.zeros(6)
        # wheel-encoder odometry (what the bridge publishes as /odom) vs ground truth
        self.odom = None

    def _in_wheel_body(self, g):
        b = self.m.geom_bodyid[g]
        for jn in ("left_wheel_joint", "right_wheel_joint"):
            if jn in self.r.jid and self.m.jnt_bodyid[self.r.jid[jn]] == b:
                return True
        return False

    # -------------------------------------------------------------------- contacts
    def contacts(self, t):
        m, d = self.m, self.d
        support_pts, zs = [], []
        now = set()
        self.touching = set()
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            r1, r2 = self.is_robot_geom[g1], self.is_robot_geom[g2]
            if r1 == r2:
                continue                      # world-world or robot self contact
            rg, eg = (g1, g2) if r1 else (g2, g1)
            ename = self.gname[eg]
            cat = env_category(ename)
            mujoco.mj_contactForce(m, d, i, self.f6)
            fn = abs(float(self.f6[0]))
            if cat == "ground":
                if fn > 1e-3:
                    self.touching.add(int(m.geom_bodyid[rg]))
                if self.is_support[rg]:
                    support_pts.append(c.pos[:2].copy())
                    zs.append(c.pos[2])
                    if self.is_antitip[rg]:
                        cat = "antitip_touch"
                    else:
                        continue
                else:
                    cat = "scrape"            # ground clearance violated by a non-support part
            key = (self.gname[rg], ename)
            now.add(key)
            self.max_force[cat] = max(self.max_force.get(cat, 0.0), fn)
            if cat == "person" and abs(self.r.v_cmd) < 0.01 and abs(self.r.w_cmd) < 0.01:
                cat = "person_hits_stopped_robot"     # the (scripted) person walked into a standing robot
            if key not in self.active:
                self.events.append(dict(t=round(t, 3), category=cat, robot_geom=key[0], env_geom=key[1],
                                        pos=[round(float(x), 3) for x in c.pos],
                                        robot_v=round(self.r.body_vel()[0], 3)))
                self.counts[cat] = self.counts.get(cat, 0) + 1
            self.active[key] = t
        for k in list(self.active):
            if k not in now:
                del self.active[k]
        return np.array(support_pts), (float(np.mean(zs)) if zs else 0.0)

    def wheels_grounded(self):
        return self.wheel_bodies <= self.touching

    def footprint_hull(self):
        """CCW hull (world xy) of the wheel + caster geom centres = the tip-over polygon."""
        return hull2d(np.array([self.d.geom_xpos[g][:2] for g in self.footprint_geoms]))

    # -------------------------------------------------------------------- tip margin
    def tip(self, dt, support_pts, zg):
        m, d = self.m, self.d
        mujoco.mj_subtreeVel(m, d)
        com = d.subtree_com[self.r.root].copy()
        lv = d.subtree_linvel[self.r.root].copy()
        if self.prev_linvel is not None:
            acc = (lv - self.prev_linvel) / dt
            alpha = dt / (0.02 + dt)                              # 20 ms low-pass
            self.acc_f = (1 - alpha) * self.acc_f + alpha * acc
        self.prev_linvel = lv
        hull = hull2d(support_pts) if len(support_pts) else np.zeros((0, 2))
        h = com[2] - zg
        zmp = com[:2] - h * self.acc_f[:2] / max(1.0, G + self.acc_f[2])
        fp = hull2d(np.array([self.d.geom_xpos[g][:2] for g in self.footprint_geoms])) \
            if len(self.footprint_geoms) >= 3 else hull
        return dict(com=com, zmp=zmp, n_support=len(hull),
                    # contact polygon: instantaneous (negative while the robot rocks onto fewer contacts)
                    static=signed_margin(com[:2], hull), dynamic=signed_margin(zmp, hull),
                    # footprint polygon (wheels + casters): tip-over margin
                    fp_static=signed_margin(com[:2], fp), fp_dynamic=signed_margin(zmp, fp))

    # -------------------------------------------------------------------- electrical
    def electrical(self):
        r, mot = self.r, self.mot
        out, P = {}, 0.0
        dc = mot["drive_dc"]
        for jn in dc["joints"]:
            if jn not in r.act:
                continue
            tau = float(self.d.actuator_force[r.act[jn]])
            w = r.qd(jn)
            i = math.copysign(abs(tau) / dc["kt_Nm_per_A"], tau) + math.copysign(dc["i_noload_A"], w) * min(1, abs(w))
            v = i * dc["R_ohm"] + dc["ke_V_s_per_rad"] * w
            out[jn + "_A"] = i
            out[jn + "_ilim"] = abs(i) > dc["ilim_A"]
            P += max(0.0, v * i) / dc["driver_eff"]
        for jn, s in mot["steppers"].items():
            if jn not in r.act:
                continue
            F = abs(float(self.d.actuator_force[r.act[jn]]))
            if s["transmission"] == "screw":
                T = F * s["lead_m"] / (2 * math.pi * s["eff"])
                w_m = abs(r.qd(jn)) * 2 * math.pi / s["lead_m"]
            else:
                T = F * s["pulley_r_m"] / s["eff"]
                w_m = abs(r.qd(jn)) / s["pulley_r_m"]
            moving = r.commanded_moving(jn)          # driver runs run_A only while stepping
            ia = s["run_A"] if moving else s["hold_A"]
            rpm = w_m * 60.0 / (2 * math.pi)
            # available torque at the set current, DERATED for speed (motors.json table, ESTIMATE)
            T_av = s["hold_Nm_at_rated"] * ia / s["rated_A"] * derate(s.get("torque_derate_vs_rpm"), rpm)
            out[jn + "_rpm"] = rpm
            F_av = r.f_avail.get(jn)              # same number the stall model clamps to (incl. a belt force cap)
            out[jn + "_motor_Nm"] = T
            # a self-locking screw needs no motor torque at standstill: only rate the SF while moving
            if (moving or not s.get("self_locking")) and jn not in r.rigid_axes:
                if F_av is not None:
                    out[jn + "_sf"] = min(99.0, F_av / F) if F > 1e-6 else 99.0
                else:
                    out[jn + "_sf"] = min(99.0, T_av / T) if T > 1e-6 else 99.0
            P += 2 * ia * ia * s["R_phase_ohm"] + T * w_m / 0.8
            out[jn + "_A"] = ia
        for jn, s in mot["servos"].items():
            if jn not in r.act:
                continue
            f = abs(float(self.d.actuator_force[r.act[jn]]))
            T = f * s["lever_m"] if s["transmission"] == "lever" else f
            i = s["idle_A"] + (s["stall_A"] - s["idle_A"]) * min(1.0, T / s["stall_Nm"])
            out[jn + "_A"] = i
            out[jn + "_servo_load"] = T / s["stall_Nm"]
            P += s["V"] * i / s["buck_eff"]
        out["battery_A"] = mot["baseline_A"] + P / mot["battery_V"]
        return out

    # -------------------------------------------------------------------- lidar
    def lidar(self):
        sid = self.r.site["laser"]
        if sid < 0:
            return None
        d, m = self.d, self.m
        # scan plane = the base's full rotation (it pitches/rolls with the robot, like the real C1); the site's own
        # orientation is ignored so a sloppily-rotated 'laser' site in an MJCF cannot tilt the scan
        Rb = d.xmat[self.r.root].reshape(3, 3)
        dirs = (Rb @ self.lidar_local.T).T
        vec = np.ascontiguousarray(dirs.reshape(-1), dtype=np.float64)
        dist = np.zeros(self.lidar_n)
        gid = np.zeros(self.lidar_n, dtype=np.int32)
        mujoco.mj_multiRay(m, d, d.site_xpos[sid].copy(), vec, np.array([1, 1, 1, 0, 1, 1], np.uint8), 1, -1, gid,
                           dist, self.lidar_n, self.lidar_rng[1])
        dist[(dist < 0) | (dist > self.lidar_rng[1])] = np.inf
        fin = np.isfinite(dist)
        dist[fin] += self.rng.normal(0.0, self.lidar_noise, int(fin.sum()))     # C1 range noise ~10 mm (ESTIMATE)
        dist[dist < self.lidar_rng[0]] = np.inf
        self.last_scan = (dist, gid)
        return dist, gid

    def shelf_face_error(self, face_y, x_ranges, half_angle_deg=20.0):
        """Lidar range minus the true range to the shelf FRONT FACE plane (y = face_y, facing +y) for beams that
        point at a shelf unit; + = the scan sees deeper than the face (passes under the first board and returns the
        back/side panels). Returns the max over the beams, or None if no beam points at a shelf."""
        if self.last_scan is None:
            return None
        dist, gid = self.last_scan
        sid = self.r.site["laser"]
        p = self.d.site_xpos[sid]
        if p[1] <= face_y:
            return None
        Rb = self.d.xmat[self.r.root].reshape(3, 3)
        dirs = (Rb @ self.lidar_local.T).T
        worst = None
        for k in range(self.lidar_n):
            dy = dirs[k, 1]
            if dy > -math.cos(math.radians(half_angle_deg)) or not math.isfinite(dist[k]):
                continue
            t = (face_y - p[1]) / dy
            x_hit = p[0] + t * dirs[k, 0]
            if not any(a + 0.05 <= x_hit <= b - 0.05 for a, b in x_ranges):
                continue
            e = float(dist[k] - t)
            worst = e if worst is None else max(worst, e)
        return worst

    # -------------------------------------------------------------------- odometry
    def odom_step(self):
        """Integrate wheel-encoder odometry (diff drive, model wheel radius/track) and return its error vs truth.
        Wheels that slip or leave the floor (threshold crossings) show up as jumps here."""
        r = self.r
        if "left_wheel_joint" not in r.jid or "right_wheel_joint" not in r.jid:
            return None
        ql, qr = r.q("left_wheel_joint"), r.q("right_wheel_joint")
        x, y, yaw = r.pose2d()
        if self.odom is None:
            self.odom = dict(x=x, y=y, th=yaw, ql=ql, qr=qr, x0=x, y0=y)
            return dict(pos_err=0.0, yaw_err=0.0, dist=0.0)
        o = self.odom
        dl, dr = (ql - o["ql"]) * r.wheel_r, (qr - o["qr"]) * r.wheel_r
        o["ql"], o["qr"] = ql, qr
        ds, dth = (dl + dr) / 2, (dr - dl) / r.track
        o["x"] += ds * math.cos(o["th"] + dth / 2)
        o["y"] += ds * math.sin(o["th"] + dth / 2)
        o["th"] += dth
        e_yaw = math.atan2(math.sin(o["th"] - yaw), math.cos(o["th"] - yaw))
        return dict(pos_err=math.hypot(o["x"] - x, o["y"] - y), yaw_err=abs(e_yaw),
                    dist=math.hypot(x - o["x0"], y - o["y0"]))

    # -------------------------------------------------------------------- hard-stop forces
    def limit_force(self, jn):
        """Current joint-limit (hard stop) constraint force on joint jn (N or N*m)."""
        if jn not in self.r.jid:
            return 0.0
        j = self.r.jid[jn]
        d = self.d
        f = 0.0
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT and d.efc_id[i] == j:
                f = max(f, abs(float(d.efc_force[i])))
        return f

    # -------------------------------------------------------------------- mass / CoM
    def mass_com(self):
        mujoco.mj_comPos(self.m, self.d)
        return float(self.m.body_subtreemass[self.r.root]), self.d.subtree_com[self.r.root].copy()

    def lidar_sector_min(self, lo_deg, hi_deg, ignore_robot=True, only_category=None):
        """Min range in a sector (deg, base frame, 0 = ahead, + = left). only_category='person' keeps returns from
        person geoms only: an oracle standing in for the camera people detector (YOLO) fused with the scan."""
        if self.last_scan is None:
            return float("inf")
        dist, gid = self.last_scan
        a = np.degrees(self.lidar_ang)
        sel = (a >= lo_deg) & (a <= hi_deg)
        if ignore_robot:
            sel &= ~np.array([g >= 0 and self.is_robot_geom[g] for g in gid])
        if only_category:
            sel &= np.array([g >= 0 and env_category(self.gname[g]) == only_category for g in gid])
        return float(dist[sel].min()) if sel.any() else float("inf")

    def lidar_self_blocked_deg(self):
        if self.last_scan is None:
            return None
        dist, gid = self.last_scan
        blocked = np.array([g >= 0 and self.is_robot_geom[g] for g in gid])
        return float(blocked.sum() * 360.0 / self.lidar_n)

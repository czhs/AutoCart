"""Dynamics study runner (gpu-4090, MuJoCo 3.3.7).

  cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
  nice -n 10 python reports/dynamics_study/dyn.py analytic --out ~/autocart/runs/dynamics/analytic.json
  nice -n 10 python reports/dynamics_study/dyn.py run --sets brake,turn,push,arm,terrain --out ~/autocart/runs/dynamics/study
  nice -n 10 python reports/dynamics_study/dyn.py video --names a,b,c --out ~/autocart/runs/dynamics/video
"""
import argparse
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(SIM, "harness"))
sys.path.insert(0, HERE)
import render  # noqa: E402,F401  (EGL before mujoco)
import dyn_scenarios as DS  # noqa: E402

SETS = DS.jobs()
ROBOT = os.environ.get("DYN_ROBOT") or os.path.join(SIM, "model", "autocart.xml")
G = 9.81


# ------------------------------------------------------------------------------------------------ analytic
def _hull(pts):
    import numpy as np
    from metrics import hull2d
    return hull2d(np.array(pts))


def _ray_dist(p, u, hull):
    """Distance from p (inside) along unit u to the hull boundary (inf/neg if outside)."""
    import numpy as np
    best = math.inf
    n = len(hull)
    for i in range(n):
        a, b = hull[i], hull[(i + 1) % n]
        e = b - a
        M = np.array([[u[0], -e[0]], [u[1], -e[1]]])
        if abs(np.linalg.det(M)) < 1e-12:
            continue
        t, s = np.linalg.solve(M, a - p)
        if t >= 0 and 0 <= s <= 1:
            best = min(best, t)
    return best


def analytic(out):
    import mujoco
    import numpy as np
    import loader
    from metrics import signed_margin
    from robot import Robot
    m, d, info = loader.build(ROBOT, spawn=(0.0, 0.0, 0.0))
    r = Robot(m, d, info["root"])

    def gxy(short):
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "robot/" + short)
        return d.geom_xpos[g][:2].copy()

    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
    rear = [n[6:] for n in names if n.startswith("robot/caster_b")]          # caster_b or caster_bl/caster_br
    tips = [n[6:] for n in names if n.startswith("robot/antitip_")]
    sup = {k: gxy(k) for k in ["left_wheel", "right_wheel", "caster_f"] + rear + tips}
    polys = dict(rock=_hull([sup[k] for k in ["left_wheel", "right_wheel"] + rear]),
                 footprint=_hull([sup[k] for k in ["left_wheel", "right_wheel", "caster_f"] + rear]),
                 ultimate=_hull(list(sup.values())))
    tcp_site = r.site["gripper_tcp"]
    res = dict(support_points={k: [round(float(x), 4) for x in v] for k, v in sup.items()},
               polygons={k: v.round(4).tolist() for k, v in polys.items()}, poses=[])
    named = dict(brake_fwd=0, brake_rev=180, accel_fwd=180, accel_rev=0, turn_left_centripetal=270,
                 turn_right_centripetal=90)    # direction the ZMP moves (deg, robot frame)
    for lift in (0.30, 0.45, 0.60, 0.75, 0.90, 0.975):
        for reach in (0.0, 0.10, 0.20, 0.339):
            for pay in (0.0, 0.5):
                r.set_initial_joints(lift_joint=lift, arm_joint=reach, head_pan_joint=0.0, gripper_joint=0.03)
                mujoco.mj_forward(m, d)
                M = float(m.body_subtreemass[r.root])
                c = d.subtree_com[r.root].copy()
                tcp = d.site_xpos[tcp_site].copy()
                Mt = M + pay
                com = (M * c + pay * tcp) / Mt
                h = float(com[2])
                W = Mt * G
                row = dict(lift=lift, reach=reach, payload=pay, mass=round(Mt, 3),
                           com=[round(float(x), 4) for x in com], tcp=[round(float(x), 4) for x in tcp])
                for pn, hull in polys.items():
                    row[f"static_margin_{pn}_mm"] = round(1000 * signed_margin(com[:2], hull), 1)
                    acc = {}
                    for nm, ang in named.items():
                        u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
                        acc[nm] = round(G * _ray_dist(com[:2], u, hull) / h, 3)
                    allang = []
                    for ang in range(0, 360, 5):
                        u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
                        allang.append(G * _ray_dist(com[:2], u, hull) / h)
                    acc["min_any_dir"] = round(min(allang), 3)
                    row[f"a_crit_{pn}"] = acc
                    ftcp = {}
                    for ang in range(0, 360, 30):
                        u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
                        ftcp[str(ang)] = round(W * _ray_dist(com[:2], u, hull) / tcp[2], 2)
                    # downward force at the TCP: CoP = (W com + F tcp)/(W + F) leaves the polygon at
                    fd = None
                    if signed_margin(tcp[:2], hull) < 0:
                        lo, hi = 0.0, 2000.0
                        for _ in range(50):
                            mid = (lo + hi) / 2
                            cop = (W * com[:2] + mid * tcp[:2]) / (W + mid)
                            lo, hi = (mid, hi) if signed_margin(cop, hull) > 0 else (lo, mid)
                        fd = round(lo, 1)
                    ftcp["down"] = fd
                    # upward force at the TCP (gripper landed on a shelf board while the lift drives down)
                    lo, hi = 0.0, W * 0.999
                    for _ in range(50):
                        mid = (lo + hi) / 2
                        cop = (W * com[:2] - mid * tcp[:2]) / (W - mid)
                        lo, hi = (mid, hi) if signed_margin(cop, hull) > 0 else (lo, mid)
                    ftcp["up"] = round(lo, 1)
                    ftcp["min_horizontal"] = min(v for k, v in ftcp.items() if k not in ("down", "up") and v is not None)
                    row[f"F_tcp_crit_{pn}_N"] = ftcp
                res["poses"].append(row)
    with open(out, "w") as fh:
        json.dump(res, fh, indent=1)
    print("wrote", out)


# ------------------------------------------------------------------------------------------------ design variants
VARIANTS = {
    # rear anti-tip rollers moved out to the frame corners (frame ends at x -0.205, y +-0.20), same 20 mm clearance
    "corner_rollers": [('pos="-0.16 0.165 -0.005"', 'pos="-0.185 0.18 -0.005"'),
                       ('pos="-0.16 -0.165 -0.005"', 'pos="-0.185 -0.18 -0.005"')],
    # rear outriggers: 2020 offcuts cantilevered ~100 mm behind the rear end rail, roller at x -0.30, y +-0.15
    "rear_outrigger": [('pos="-0.16 0.165 -0.005"', 'pos="-0.30 0.15 -0.005"'),
                       ('pos="-0.16 -0.165 -0.005"', 'pos="-0.30 -0.15 -0.005"')],
    # 2 kg steel ballast plate low at the front of the deck (x +0.17, z 0.06)
    "ballast_front_2kg": [('<site name="laser"', '<geom name="ballast" class="mass" type="box" pos="0.17 0 0.06" '
                           'size="0.02 0.09 0.012" mass="2.0" rgba="0.3 0.3 0.3 0"/>\n      <site name="laser"')],
}
# rear caster moved ~140 mm aft on a 2020 offcut outrigger (swivel x -0.32 -> contact ~ -0.30)
VARIANTS["rear_caster_back"] = [('<body name="caster_b_swivel" pos="-0.18 0 0.0105">', '<body name="caster_b_swivel" pos="-0.32 0 0.0105">'),
                                ('pos="-0.18 0 0.03775"', 'pos="-0.32 0 0.03775"'), ('pos="-0.18 0 0.0145"', 'pos="-0.32 0 0.0145"')]
VARIANTS["outrigger_ballast"] = VARIANTS["rear_outrigger"] + VARIANTS["ballast_front_2kg"]
VARIANTS["corner_ballast"] = VARIANTS["corner_rollers"] + VARIANTS["ballast_front_2kg"]


# ---------------------------------------------------------------- rev2 composable options (name = "opt+opt+...")
# Always applied in rev2 ("fixblk"): the chassis boxes caster_block_f/b are renamed so the harness footprint regex
# ("caster") no longer counts their centres (x = +-0.18) as support points; the true caster contacts are at x = +-0.16.
FIXBLK = [('name="caster_block_f"', 'name="cblk_f"'), ('name="caster_block_b"', 'name="cblk_b"')]


def _cc_body(tag, x, y):
    """2-inch swivel caster, same geometry as the stock rear caster (swivel axis at x, wheel trails +0.02)."""
    return (f'<body name="caster_{tag}_swivel" pos="{x} {y} 0.0105">\n'
            f'          <inertial pos="0.01 0 -0.01525" mass="0.0420" diaginertia="2e-5 2e-5 2e-5"/>\n'
            f'          <joint name="caster_{tag}_swivel_joint" type="hinge" axis="0 0 1" damping="0.0005" armature="2e-5"/>\n'
            f'          <body name="caster_{tag}_wheel_link" pos="0.02 0 -0.0305">\n'
            f'            <inertial pos="0 0 0" mass="0.0280" diaginertia="1.2e-5 2.2e-5 1.2e-5"/>\n'
            f'            <joint name="caster_{tag}_wheel_joint" type="hinge" axis="0 1 0" damping="0.0002"/>\n'
            f'            <geom name="caster_{tag}" class="caster_wheel" zaxis="0 1 0" size="0.025 0.009"/>\n'
            f'          </body>\n        </body>')


def _opt(s, opt):
    import re
    if opt in ("base", "", "fixblk"):
        return s
    if opt == "cc":           # two rear corner casters, contact ~(-0.17, +-0.15); centre rear caster + 2 rollers removed
        s, n = re.subn(r'<body name="caster_b_swivel".*?</body>\s*</body>', _cc_body("bl", -0.19, 0.15) + "\n        "
                       + _cc_body("br", -0.19, -0.15), s, flags=re.S)
        assert n == 1
        s, n = re.subn(r'\s*<geom name="antitip_[lr]"[^>]*/>', "", s)
        assert n == 2
        return s
    if opt.startswith("basket"):   # groceries in the storage bin (bin centre -0.115, -0.165), low in the bin
        kg = float(opt[6:])
        return s.replace('<site name="laser"', f'<geom name="basket_load" class="mass" type="box" pos="-0.115 -0.165 0.115" '
                                                f'size="0.07 0.10 0.03" mass="{kg}"/>\n      <site name="laser"')
    if opt.startswith("elbow"):    # ELBOW (spec 2026-11-22): 130 mm forearm, +0.10 kg at the tip (servo+forearm+wrist cam)
        ang = float(opt[5:])
        dy = -0.13 * math.cos(math.radians(ang))     # arm_link local -y = outward (reach direction)
        dx = 0.13 * math.sin(math.radians(ang))      # (0 or 180 only in this study)
        # gripper parts (~0.12 kg ESTIMATE: SER0044 + fingers + housing) move with the forearm: shift the arm_link CoM
        old = 'pos="0.011429 0.206347 0.060211" mass="0.5885"'
        assert old in s
        m0, mg = 0.5885, 0.12
        cy = (m0 * 0.206347 + mg * dy) / m0
        s = s.replace(old, f'pos="{0.011429 + mg * dx / m0:.6f} {cy:.6f} 0.060211" mass="0.5885"')
        for a in ('<site name="gripper_tcp" pos="0 0 0"/>', '<site name="grasp_centre" pos="0 -0.020 0"/>',
                  '<site name="gripper_tof" pos="0.003 0.041 0.024"/>', '<body name="left_finger_link" pos="0.037 0.028 0">',
                  '<body name="right_finger_link" pos="0 0 0">', 'name="gripper" type="box" pos="0.009458 0.052 0.0268"'):
            assert a in s, a
            import re as _re
            def sh(mo):
                x, y, z = (float(v) for v in mo.group(2).split())
                return f'{mo.group(1)}pos="{x + dx:.6f} {y + dy:.6f} {z:.6f}"'
            b = _re.sub(r'(.*?)pos="([^"]+)"', sh, a, count=1)
            s = s.replace(a, b)
        return s.replace('<site name="gripper_tcp"', f'<geom name="forearm_tip_mass" class="mass" type="sphere" '
                                                     f'pos="{dx:.4f} {dy:.4f} 0" size="0.01" mass="0.10"/>\n'
                                                     f'            <site name="gripper_tcp"')
    if opt.startswith("gap"):      # front caster floor gap in mm (stock 11)
        g = float(opt[3:]) / 1000.0
        old = '<body name="caster_f_swivel" pos="0.18 0 0.0215">'
        assert old in s
        return s.replace(old, f'<body name="caster_f_swivel" pos="0.18 0 {0.0215 + g - 0.011:.4f}">')
    if opt.startswith("battaft"):  # battery (1.2 kg) moved aft by N mm (default 90), cradle follows
        dmm = float(opt[7:] or 90) / 1000.0
        a1 = 'name="battery" class="mass" type="box" pos="-0.039 0 0.0655"'
        a2 = 'name="battery_cradle" type="box" pos="-0.04325 0 0.019"'
        assert a1 in s and a2 in s
        s = s.replace(a1, f'name="battery" class="mass" type="box" pos="{-0.039 - dmm:.4f} 0 0.0655"')
        return s.replace(a2, f'name="battery_cradle" type="box" pos="{-0.04325 - dmm:.5f} 0 0.019"')
    if opt == "soft":              # tyre / caster-tyre compliance: +1.4 mm static sink vs the stock contact (measured, r2/sink.py)
        s = s.replace('<default class="wheel"><geom type="cylinder" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 1" solref="0.004 1"',
                      '<default class="wheel"><geom type="cylinder" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 1" solref="0.02 1" solimp="0.3 0.9 0.004"')
        s = s.replace('<default class="caster_wheel"><geom type="cylinder" friction="0.8 0.005 0.0001" rgba="0.6 0.6 0.6 1" solref="0.004 1"',
                      '<default class="caster_wheel"><geom type="cylinder" friction="0.8 0.005 0.0001" rgba="0.6 0.6 0.6 1" solref="0.02 1" solimp="0.3 0.9 0.004"')
        assert s.count('solref="0.02 1" solimp="0.3 0.9 0.004"') == 2
        return s
    if opt in VARIANTS:
        for a, b in VARIANTS[opt]:
            assert a in s, (opt, a)
            s = s.replace(a, b)
        return s
    raise ValueError(opt)


def make_variant(name, out):
    src = os.path.join(SIM, "model", "autocart.xml")
    s = open(src).read()
    s = s.replace('meshdir="meshes"', f'meshdir="{os.path.join(SIM, "model", "meshes")}"')
    for a, b in FIXBLK:
        assert a in s
        s = s.replace(a, b)
    for opt in name.split("+"):
        s = _opt(s, opt)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        fh.write(s)
    print("wrote", out)


# ------------------------------------------------------------------------------------------------ run + extras
def _extras(out_dir, name):
    """Post-process timeseries.csv: decel/lateral accel, wheel torque/current vs ratings, ILIM/watchdog proxies."""
    p = os.path.join(out_dir, name, "timeseries.csv")
    if not os.path.exists(p):
        return {}
    with open(p) as fh:
        rows = list(csv.DictReader(fh))
    if len(rows) < 3:
        return {}
    f = lambda k: [float(x[k]) for x in rows]  # noqa: E731
    t, v, w = f("t"), f("v"), f("w")
    acc = [0.0] + [(v[i + 1] - v[i - 1]) / (t[i + 1] - t[i - 1]) for i in range(1, len(v) - 1)] + [0.0]
    sm = [sum(acc[max(0, i - 2):i + 3]) / len(acc[max(0, i - 2):i + 3]) for i in range(len(acc))]   # 0.1 s
    out = dict(peak_long_acc=round(max(sm), 3), peak_long_dec=round(-min(sm), 3),
               peak_lat_acc=round(max(abs(a * b) for a, b in zip(v, w)), 3), peak_yaw_rate=round(max(map(abs, w)), 3))
    ilim_T, ilim_A, stall_T = 1.18, 2.13, 4.4
    dt = t[1] - t[0]
    for side in ("left", "right"):
        tau, cur, qd = f(f"{side}_wheel_joint_force"), f(f"{side}_wheel_joint_A"), f(f"{side}_wheel_joint_qd")
        at = [abs(x) >= 0.98 * ilim_T for x in tau]
        run = best = 0.0
        stall_run = stall_best = 0.0
        for a, q in zip(at, qd):
            run = run + dt if a else 0.0
            best = max(best, run)
            stall_run = stall_run + dt if (a and abs(q) < 0.5) else 0.0
            stall_best = max(stall_best, stall_run)
        rms = math.sqrt(sum(x * x for x in tau) / len(tau))
        out[side] = dict(peak_Nm=round(max(map(abs, tau)), 3), rms_Nm=round(rms, 3), peak_A=round(max(map(abs, cur)), 3),
                         ilim_time_s=round(sum(at) * dt, 2), ilim_longest_s=round(best, 2),
                         stall_watchdog_proxy_s=round(stall_best, 2),
                         peak_frac_ilim=round(max(map(abs, tau)) / ilim_T, 3),
                         peak_frac_stall=round(max(map(abs, tau)) / stall_T, 3))
    out["battery_peak_A"] = round(max(f("battery_A")), 3)
    out["max_tilt_deg"] = round(max(f("tilt_deg")), 2)
    return out


KEEP = ("name", "scenario", "error", "passed", "tier", "tipped", "max_tilt_deg", "min_static_margin_m",
        "min_dynamic_margin_m", "min_contact_static_margin_m", "min_contact_dynamic_margin_m", "rocking_s",
        "contact_support_lost_s", "drive_wheel_airborne_s", "drive_wheel_airborne_max_episode_s", "contact_counts",
        "marks", "params", "mods", "stepper_min_sf", "stepper_stalls", "actuator_max_abs_force", "battery_peak_A",
        "drive_ilim_time_s", "checks", "wall_s", "servo_max_load_frac")


def _patch_follow(name):
    """Video only: put the free 'follow' camera where walls/shelves do not occlude it (terrain: behind-left, looking
    through the door; elsewhere: front-left, from the open aisle side)."""
    import mujoco
    import numpy as np
    az, dist, el = (-60.0, 2.6, -62.0) if name.startswith("ter_") else (-60.0, 2.3, -15.0)
    orig = render.MultiCam.frame

    def frame(self, data, root_body_id, text=None):
        if "follow" not in self.cams:
            return orig(self, data, root_body_id, text)
        tiles = []
        for c in self.cams:
            if c == "follow":
                cam = mujoco.MjvCamera()
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = data.xpos[root_body_id] + np.array([0, 0, 0.5])
                cam.distance, cam.azimuth, cam.elevation = dist, az, el
                self.r.update_scene(data, cam, scene_option=self.opt)
            else:
                self.r.update_scene(data, c, scene_option=self.opt)
            img = self.r.render().copy()
            if self.cv2 is not None:
                self.cv2.putText(img, c, (8, 20), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            tiles.append(img)
        img = np.concatenate(tiles, axis=1)
        if text and self.cv2 is not None:
            y = self.H - 12
            self.cv2.putText(img, text, (8, y), self.cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4)
            self.cv2.putText(img, text, (8, y), self.cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 80), 1)
        return img
    render.MultiCam.frame = frame


def work(args):
    name, mods, out, video = args
    if video:
        _patch_follow(name)
    import run as H
    res = H.run_one(name, ROBOT, out, video, None, mods, None)
    row = {k: res.get(k) for k in KEEP}
    row["checks"] = [c for c in (res.get("checks") or []) if not c["ok"]]
    try:
        row["extras"] = _extras(out, name)
    except Exception as e:   # noqa: BLE001
        row["extras"] = dict(error=str(e))
    if not video:
        ts = os.path.join(out, name, "timeseries.csv")
        if os.path.exists(ts) and os.path.getsize(ts) > 2_000_000:
            os.remove(ts)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("analytic", "run", "video", "list", "variant"))
    ap.add_argument("--variant", default="")
    ap.add_argument("--out", required=False)
    ap.add_argument("--sets", default="brake,turn,push,arm,terrain")
    ap.add_argument("--names", default="")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    if a.cmd == "list":
        for k, v in SETS.items():
            print(k, len(v))
        return
    if a.cmd == "variant":
        make_variant(a.variant, a.out)
        return
    if a.cmd == "analytic":
        analytic(a.out)
        return
    os.makedirs(a.out, exist_ok=True)
    allj = {n: mods for v in SETS.values() for n, mods in v}
    if a.cmd == "run":
        jobs = ([(n, allj[n], a.out, False) for n in a.names.split(",")] if a.names else
                [(n, mods, a.out, False) for s in a.sets.split(",") for n, mods in SETS[s]])
    else:
        jobs = [(n, allj[n], a.out, True) for n in a.names.split(",")]
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(max(1, min(8, a.workers))) as pool:
        rows = []
        for i, row in enumerate(pool.imap_unordered(work, jobs, chunksize=1)):
            rows.append(row)
            if i % 20 == 0:
                print(f"{i + 1}/{len(jobs)} {row['name']} passed={row.get('passed')} err={bool(row.get('error'))}",
                      flush=True)
    tag = "video" if a.cmd == "video" else ("names" if a.names else a.sets.replace(",", "_"))
    with open(os.path.join(a.out, f"results_{tag}.json"), "w") as fh:
        json.dump(rows, fh, indent=1, default=str)
    print("errors:", [r["name"] for r in rows if r.get("error")])


if __name__ == "__main__":
    main()

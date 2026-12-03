"""AutoCart scenario harness (headless). Usage on gpu-4090:

  source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
  cd ~/autocart/proj/sim
  LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu nice -n 10 python harness/run.py --out ~/autocart/runs/sim/<tag> \
      [--robot model/autocart.xml] [--scenarios all|name,name] [--workers 8] [--no-video] [--list]
      [--mods front_caster_gap=0.01,com_x=-0.06,floor_mu=0.6,mass_scale=1.1] [--params v=0.39,payload_kg=0.5]
      [--grid robustness|base_variants]       (sweep: every scenario of the grid x every axis combination, no video)

Per scenario writes <out>/<name>/{metrics.json, timeseries.csv, events.json, video.mp4}; <out>/summary.json
(+ <out>/sweep_summary.json for --grid). Exit code 0 when every scenario met its expectation (pass, or fail for
expect_fail self-tests); for --grid the exit code is always 0 (it is a study, read sweep_summary.json).
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import traceback

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "--no-video" not in sys.argv:
    import render  # noqa: E402,F401  (must precede the first `import mujoco`: selects headless EGL via mjgl)

PHYS_DT = 0.002
CTRL_DT = 0.01
LOG_DT = 0.02
LIDAR_DT = 0.1
FPS = 30


def people_pos(p, t):
    if p["kind"] == "shuttle":
        ax, ay = p["a"]
        bx, by = p["b"]
        L = math.hypot(bx - ax, by - ay)
        s = (t * p["speed"] + p["phase"] * 2 * L) % (2 * L)
        s = s if s <= L else 2 * L - s
        return ax + (bx - ax) * s / L, ay + (by - ay) * s / L
    cx, cy = p["c"]
    a = p["phase"] + t * p["speed"] / p["radius"]
    return cx + p["radius"] * math.cos(a), cy + p["radius"] * math.sin(a)


class Sim:
    def __init__(self, sc, robot_xml, params=None, mods=None):
        import loader
        import mujoco
        from metrics import Metrics
        from robot import Robot
        self.mj = mujoco
        self.params = dict(sc.get("params", {}), **(params or {}))
        self.m, self.d, self.info = loader.build(robot_xml, spawn=sc["spawn"], spawn_z=sc.get("spawn_z", 0.0),
                                                 mods=mods)
        self.m.opt.timestep = PHYS_DT
        self.robot = Robot(self.m, self.d, self.info["root"])
        self.robot.set_initial_joints(**sc.get("joints", {}))
        self.metrics = Metrics(self.m, self.d, self.robot)
        self.tip = dict(com=np.zeros(3), zmp=np.zeros(2), n_support=0, static=0.0, dynamic=0.0, fp_static=0.0,
                        fp_dynamic=0.0)
        self.abort = False
        self.people = [(p, mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, p["name"]))
                       for p in self.info["world_meta"]["people"]]
        self.people_mocap = [(p, self.m.body_mocapid[b]) for p, b in self.people if b >= 0]
        self.t = 0.0
        self.ctrl_dt = CTRL_DT
        self.marks, self.phases = {}, []

    def note(self, msg):
        self.phases.append((round(self.t, 3), msg))

    def mark(self, k, v):
        self.marks[k] = v

    def move_people(self):
        for p, mid in self.people_mocap:
            x, y = people_pos(p, self.t)
            self.d.mocap_pos[mid] = [x, y, 0.0]


def mass_com_check(sim):
    """Sim mass / CoM (base frame, at the scenario's initial joints) vs model/cad_reference.json."""
    R = sim.robot
    mass, com_w = sim.metrics.mass_com()
    Rb = sim.d.xmat[R.root].reshape(3, 3)
    com = Rb.T @ (com_w - sim.d.xpos[R.root])
    out = dict(sim=dict(mass_kg=round(mass, 3), com_m=[round(float(v), 4) for v in com]), refs={}, warnings=[])
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "model", "cad_reference.json")
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        ref = json.load(fh)
    for src in ("subsystem_reports", "integration_rev2"):
        r = ref.get(src, {}).get("stow")
        if not r:
            continue
        dm = abs(mass - r["mass_kg"]) / r["mass_kg"]
        dc = float(np.linalg.norm(np.array(com) - np.array(r["com_m"])))
        out["refs"][src] = dict(mass_kg=r["mass_kg"], com_m=r["com_m"], mass_diff_frac=round(dm, 3),
                                com_diff_m=round(dc, 4))
        if dm > 0.10 or dc > 0.015:
            out["warnings"].append(f"sim vs {src}: mass {dm*100:.0f} %, CoM {dc*1000:.0f} mm apart")
    return out


def run_one(name, robot_xml, out_root, video=True, params=None, mods=None, run_name=None):
    from scenarios import LIMITS, SCENARIOS
    sc = SCENARIOS[name]
    run_name = run_name or name
    out = os.path.join(out_root, run_name)
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    res = dict(name=run_name, scenario=name, ok=False, error=None, params=params or {}, mods=mods or {})
    try:
        sim = Sim(sc, robot_xml, params, mods)
        mj, m, d, R, M = sim.mj, sim.m, sim.d, sim.robot, sim.metrics
        R.payload_kg = sim.params.get("payload_kg", sc.get("payload_kg", 0.0))
        res["params"] = sim.params
        res["mods_applied"] = sim.info.get("mods_applied")
        res["robot"] = dict(source=sim.info["robot_source"], xml=sim.info["robot_xml"], **R.describe())
        res["mass_com"] = mass_com_check(sim)
        cam = writer = None
        if video:
            import render
            cam = render.MultiCam(m, list(sc.get("cams", ("follow",))))
            writer = render.VideoWriter(os.path.join(out, "video.mp4"), cam.W, cam.H, FPS)
        gen = sc["ctl"](sim)
        n_ctrl = int(round(CTRL_DT / PHYS_DT))
        rows, done = [], False
        next_log = next_lidar = next_frame = 0.0
        stats = dict(min_static=math.inf, min_dynamic=math.inf, min_fp_static=math.inf, min_fp_dynamic=math.inf,
                     rocking_s=0.0, max_tilt=0.0, max_batt=0.0, sum_batt_dt=0.0,
                     min_sf={}, max_abs_force={}, ilim_s=0.0, support_lost_s=0.0, wheel_air_s=0.0, wheel_air_run=0.0, wheel_air_max=0.0, min_front_lidar=math.inf,
                     self_blocked_deg=None, max_servo_load={}, max_rest_tilt=0.0, odom_err=0.0, odom_yaw_err=0.0,
                     odom_jump=0.0, odom_dist=0.0, shelf_face_err=None)
        prev_odom = 0.0
        tip_t = None
        settle = 0.3                                   # ignore margins while contacts settle
        mj.mj_forward(m, d)
        while sim.t < sc["duration"] - 1e-9 and not sim.abort:
            if not done:
                try:
                    next(gen)
                except StopIteration:
                    done = True
            sim.move_people()
            R.apply(CTRL_DT)
            for _ in range(n_ctrl):
                mj.mj_step(m, d)
                sim.t += PHYS_DT
                pts, zg = M.contacts(sim.t)
                tip = M.tip(PHYS_DT, pts, zg)
                sim.tip = tip
                if sim.t > settle and not M.wheels_grounded():
                    stats["wheel_air_s"] += PHYS_DT
                    stats["wheel_air_run"] += PHYS_DT
                    stats["wheel_air_max"] = max(stats["wheel_air_max"], stats["wheel_air_run"])
                else:
                    stats["wheel_air_run"] = 0.0
                if sim.t > settle:
                    stats["min_fp_static"] = min(stats["min_fp_static"], tip["fp_static"])
                    stats["min_fp_dynamic"] = min(stats["min_fp_dynamic"], tip["fp_dynamic"])
                    if tip["n_support"] >= 3:
                        stats["min_static"] = min(stats["min_static"], tip["static"])
                        stats["min_dynamic"] = min(stats["min_dynamic"], tip["dynamic"])
                        if tip["static"] < 0:
                            stats["rocking_s"] += PHYS_DT
                    else:
                        stats["support_lost_s"] += PHYS_DT
            tilt = R.tilt_deg()
            stats["max_tilt"] = max(stats["max_tilt"], tilt)
            if sim.t > 1.0:
                stats["max_rest_tilt"] = max(stats["max_rest_tilt"], tilt)
            od = M.odom_step()
            if od is not None:
                stats["odom_err"] = max(stats["odom_err"], od["pos_err"])
                stats["odom_yaw_err"] = max(stats["odom_yaw_err"], od["yaw_err"])
                stats["odom_jump"] = max(stats["odom_jump"], od["pos_err"] - prev_odom)
                stats["odom_dist"] = od["dist"]
                prev_odom = od["pos_err"]
            if tilt > 45 and tip_t is None:
                tip_t = sim.t
            el = M.electrical()
            stats["max_batt"] = max(stats["max_batt"], el["battery_A"])
            stats["sum_batt_dt"] += el["battery_A"] * CTRL_DT
            if any(el.get(j + "_ilim") for j in ("left_wheel_joint", "right_wheel_joint")):
                stats["ilim_s"] += CTRL_DT
            for k, v in el.items():
                if k.endswith("_sf") and sim.t > settle:
                    stats["min_sf"][k[:-3]] = min(stats["min_sf"].get(k[:-3], 99.0), v)
                if k.endswith("_servo_load"):
                    stats["max_servo_load"][k[:-11]] = max(stats["max_servo_load"].get(k[:-11], 0.0), v)
            for jn, a in R.act.items():
                stats["max_abs_force"][jn] = max(stats["max_abs_force"].get(jn, 0.0), abs(float(d.actuator_force[a])))
            if sim.t + 1e-9 >= next_lidar:
                next_lidar += LIDAR_DT
                if M.lidar() is not None:
                    stats["min_front_lidar"] = min(stats["min_front_lidar"], M.lidar_sector_min(-40, 40))
                    stats["self_blocked_deg"] = M.lidar_self_blocked_deg()
                    if sc.get("shelf_face_check"):
                        from scenarios import SHELF_FACE_Y, SHELF_X
                        e = M.shelf_face_error(SHELF_FACE_Y, SHELF_X)
                        if e is not None:
                            stats["shelf_face_err"] = e if stats["shelf_face_err"] is None else max(
                                stats["shelf_face_err"], e)
            if sim.t + 1e-9 >= next_log:
                next_log += LOG_DT
                x, y, yaw = R.pose2d()
                v, w = R.body_vel()
                row = dict(t=round(sim.t, 3), x=x, y=y, z=float(d.xpos[R.root][2]), yaw=yaw, v=v, w=w, tilt_deg=tilt,
                           tip_static_m=tip["fp_static"], tip_dynamic_m=tip["fp_dynamic"],
                           contact_static_m=tip["static"], contact_dynamic_m=tip["dynamic"], n_support=tip["n_support"],
                           zmp_x=tip["zmp"][0], zmp_y=tip["zmp"][1],
                           com_x=tip["com"][0], com_y=tip["com"][1], com_z=tip["com"][2],
                           n_active_contacts=len(M.active), front_lidar_m=M.lidar_sector_min(-40, 40))
                for jn, a in R.act.items():
                    row[f"{jn}_q"] = R.q(jn)
                    row[f"{jn}_qd"] = R.qd(jn)
                    row[f"{jn}_force"] = float(d.actuator_force[a])
                row.update({k: (float(v) if not isinstance(v, bool) else int(v)) for k, v in el.items()})
                rows.append(row)
            if writer is not None and sim.t + 1e-9 >= next_frame:
                next_frame += 1.0 / FPS
                txt = (f"{name}  t={sim.t:5.2f}s  tip margin static/ZMP={tip['fp_static']*1000:4.0f}/"
                       f"{tip['fp_dynamic']*1000:4.0f}mm  "
                       f"tilt={tilt:4.1f}deg  batt={el['battery_A']:4.2f}A  contacts:{sorted(M.counts)}")
                writer.write(cam.frame(d, R.root, txt))
        if writer is not None:
            writer.close()
        with open(os.path.join(out, "timeseries.csv"), "w", newline="") as fh:
            wcsv = csv.DictWriter(fh, fieldnames=list(rows[0].keys()), extrasaction="ignore")
            wcsv.writeheader()
            wcsv.writerows(rows)
        with open(os.path.join(out, "events.json"), "w") as fh:
            json.dump(M.events, fh, indent=1)
        fin = lambda v: None if (v is None or not math.isfinite(v)) else round(v, 4)  # noqa: E731
        summary = dict(
            duration_s=round(sim.t, 3), finished_script=done, tipped=tip_t is not None, tip_time_s=tip_t,
            min_static_margin_m=fin(stats["min_fp_static"]), min_dynamic_margin_m=fin(stats["min_fp_dynamic"]),
            min_contact_static_margin_m=fin(stats["min_static"]),
            min_contact_dynamic_margin_m=fin(stats["min_dynamic"]),
            rocking_s=round(stats["rocking_s"], 3), contact_support_lost_s=round(stats["support_lost_s"], 3),
            drive_wheel_airborne_s=round(stats["wheel_air_s"], 3),
            drive_wheel_airborne_max_episode_s=round(stats["wheel_air_max"], 3), max_tilt_deg=round(stats["max_tilt"], 2),
            battery_peak_A=round(stats["max_batt"], 3), battery_mean_A=round(stats["sum_batt_dt"] / sim.t, 3),
            battery_Ah=round(stats["sum_batt_dt"] / 3600, 5), drive_ilim_time_s=round(stats["ilim_s"], 3),
            stepper_min_sf={k: round(v, 2) for k, v in stats["min_sf"].items()},
            servo_max_load_frac={k: round(v, 3) for k, v in stats["max_servo_load"].items()},
            actuator_max_abs_force={k: round(v, 3) for k, v in stats["max_abs_force"].items()},
            contact_counts=M.counts, contact_max_force_N={k: round(v, 1) for k, v in M.max_force.items()},
            lidar_min_front_m=fin(stats["min_front_lidar"]), lidar_self_blocked_deg=stats["self_blocked_deg"],
            final_pose=[round(v, 4) for v in R.pose2d()], marks=sim.marks, phases=sim.phases,
            aborted_early=sim.abort, max_rest_tilt_deg=round(stats["max_rest_tilt"], 3),
            odom_max_pos_err_m=round(stats["odom_err"], 4), odom_max_yaw_err_deg=round(math.degrees(stats["odom_yaw_err"]), 2),
            odom_max_jump_m=round(stats["odom_jump"], 4),
            odom_err_per_m=round(stats["odom_err"] / stats["odom_dist"], 4) if stats["odom_dist"] > 0.2 else None,
            lidar_shelf_face_max_err_m=fin(stats["shelf_face_err"]) if stats["shelf_face_err"] is not None else None,
            stepper_stalls=R.stall, stepper_f_avail_N={k: round(v, 1) for k, v in R.f_avail.items()})
        checks = []          # (name, ok, value[, level]) ; level 'info' is reported but does not gate
        ck = sc.get("checks", {})
        if ck.get("no_tip"):
            checks.append(("no_tip", not summary["tipped"] and summary["max_tilt_deg"] < LIMITS["max_tilt_deg"],
                           summary["max_tilt_deg"]))
        if "min_static_margin" in ck:
            v = summary["min_static_margin_m"]
            checks.append(("min_static_margin", v is not None and v >= ck["min_static_margin"], v))
        if "min_dynamic_margin" in ck:
            v = summary["min_dynamic_margin_m"]
            checks.append(("min_dynamic_margin", v is not None and v >= ck["min_dynamic_margin"], v))
        if "min_stepper_sf" in ck:
            v = min(summary["stepper_min_sf"].values()) if summary["stepper_min_sf"] else None
            checks.append(("min_stepper_sf", v is not None and v >= ck["min_stepper_sf"], v))
        if ck.get("reach_goal"):
            checks.append(("reach_goal", bool(sim.marks.get("goal_reached")), sim.marks.get("goal_reached")))
        if "max_support_lost_s" in ck:
            # gate on the longest CONTINUOUS episode with a drive wheel off the ground (stranding / lost traction);
            # rigid-contact hops of a few 10 ms while rolling over an edge are reported in the total only
            v = summary["drive_wheel_airborne_max_episode_s"]
            checks.append(("drive_wheels_grounded", v <= ck["max_support_lost_s"],
                           dict(max_episode_s=v, total_s=summary["drive_wheel_airborne_s"])))
        if "max_rest_tilt_deg" in ck:
            v = summary["max_rest_tilt_deg"]
            checks.append(("rest_tilt", v <= ck["max_rest_tilt_deg"], v))
        if ck.get("mass_com"):
            w = res["mass_com"]["warnings"]
            checks.append(("mass_com_vs_cad", not w, w or res["mass_com"]["sim"], "info"))
        if "push_sf" in ck:
            v = sim.marks.get("push_sf")
            checks.append(("tip_force_vs_arm_cap", v is None or v >= ck["push_sf"],
                           dict(rock_N=sim.marks.get("rock_force_N"), cap_N=sim.marks.get("arm_cap_N"), sf=v)))
        if "stop_sf" in ck:
            rating, need = sim.marks.get("stop_rating_N"), sim.marks.get("stop_rating_needed_N")
            checks.append(("hard_stop_sf", rating is None or need <= rating,
                           dict(peak_N=sim.marks.get("stop_peak_N"), needed_N=need, rating_N=rating),
                           "info" if rating is None else "gate"))
        if sc.get("shelf_face_check"):
            v = summary["lidar_shelf_face_max_err_m"]
            checks.append(("lidar_sees_shelf_face", v is not None and v <= 0.05, v, "info"))
        for cat in ck.get("collisions_forbidden", ()):
            n = M.counts.get(cat, 0)
            checks.append((f"no_{cat}_contact", n == 0, n))
        if R.stall and "min_stepper_sf" in ck:
            checks.append(("no_lost_steps", False, R.stall))
        passed = all(c[1] for c in checks if (c[3] if len(c) > 3 else "gate") == "gate")
        summary["checks"] = [dict(check=c[0], ok=bool(c[1]), value=c[2], level=c[3] if len(c) > 3 else "gate")
                             for c in checks]
        summary["passed"] = passed
        dm = summary["min_dynamic_margin_m"]
        summary["tier"] = ("fail" if not passed else
                           "marginal" if (dm is not None and "min_dynamic_margin" in ck and
                                          dm < LIMITS["marginal_dynamic_margin"]) else "pass")
        summary["expect_fail"] = bool(sc.get("expect_fail"))
        res.update(summary)
        res["ok"] = (passed != summary["expect_fail"])
    except Exception:
        res["error"] = traceback.format_exc()
    res["wall_s"] = round(time.time() - t0, 1)
    with open(os.path.join(out, "metrics.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    return res


def _kv(text):
    out = {}
    for part in filter(None, (text or "").split(",")):
        k, v = part.split("=")
        out[k] = None if v == "None" else float(v)
    return out


def _grid_jobs(grid):
    import itertools
    from loader import MOD_KEYS
    axes = grid["axes"]
    keys = list(axes)
    jobs = []
    for sc in grid["scenarios"]:
        for combo in itertools.product(*(axes[k] for k in keys)):
            mods, params, tag = {}, {}, []
            for k, v in zip(keys, combo):
                tag.append(f"{k}{v}")
                if v is None:
                    continue
                (mods if k in MOD_KEYS else params)[k] = v
            jobs.append(dict(name=sc, params=params, mods=mods, run_name=f"{sc}__" + "_".join(tag)))
    return jobs


def _sweep_summary(grid_name, grid, results):
    """Per scenario: pass fraction, worst dynamic margin and the combo that produced it; per axis value: pass
    fraction (which knob matters)."""
    out = dict(grid=grid_name, axes=grid["axes"], n_runs=len(results), per_scenario={}, per_axis_value={},
               per_combo={})
    for r in results:
        sc = r.get("scenario")
        ps = out["per_scenario"].setdefault(sc, dict(n=0, passed=0, errors=0, worst_dynamic_margin_m=None,
                                                     worst_run=None, fails=[]))
        ps["n"] += 1
        if r.get("error"):
            ps["errors"] += 1
            continue
        ps["passed"] += bool(r.get("passed"))
        dm = r.get("min_dynamic_margin_m")
        if dm is not None and (ps["worst_dynamic_margin_m"] is None or dm < ps["worst_dynamic_margin_m"]):
            ps["worst_dynamic_margin_m"], ps["worst_run"] = dm, r["name"]
        if not r.get("passed"):
            ps["fails"].append(dict(run=r["name"], failed=[c["check"] for c in r.get("checks", [])
                                                          if not c["ok"] and c.get("level", "gate") == "gate"]))
        for k in grid["axes"]:
            v = (r.get("mods") or {}).get(k, (r.get("params") or {}).get(k))
            if k in grid["axes"] and v is None and None not in grid["axes"][k]:
                continue
            pa = out["per_axis_value"].setdefault(k, {}).setdefault(str(v), dict(n=0, passed=0))
            pa["n"] += 1
            pa["passed"] += bool(r.get("passed"))
        combo = "_".join(f"{k}{(r.get('mods') or {}).get(k, (r.get('params') or {}).get(k))}" for k in grid["axes"])
        pc = out["per_combo"].setdefault(combo, dict(n=0, passed=0, worst_dynamic_margin_m=None, failed=[]))
        pc["n"] += 1
        pc["passed"] += bool(r.get("passed"))
        if dm is not None and (pc["worst_dynamic_margin_m"] is None or dm < pc["worst_dynamic_margin_m"]):
            pc["worst_dynamic_margin_m"] = dm
        if not r.get("passed"):
            pc["failed"].append(sc)
    for d in list(out["per_scenario"].values()) + [v for a in out["per_axis_value"].values() for v in a.values()] + \
            list(out["per_combo"].values()):
        d["pass_frac"] = round(d["passed"] / d["n"], 3) if d["n"] else None
    return out


def main():
    from scenarios import GRIDS, SCENARIOS
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default=None, help="robot MJCF (default: model/autocart.xml, else placeholder)")
    ap.add_argument("--scenarios", default="all")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                                  "out", "runs", time.strftime("%Y%m%d_%H%M%S")))
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--mods", default="", help="design/robustness edits, e.g. front_caster_gap=0.01,floor_mu=0.6")
    ap.add_argument("--params", default="", help="scenario params, e.g. v=0.39,payload_kg=0.5")
    ap.add_argument("--grid", default=None, help=f"sweep grid: {list(GRIDS)} (implies --no-video)")
    a = ap.parse_args()
    if a.list:
        for k, v in SCENARIOS.items():
            print(f"{k:28s} spawn={tuple(round(x, 3) for x in v['spawn'])} dur={v['duration']}s "
                  f"params={v.get('params')} cams={v.get('cams')}")
        for k, g in GRIDS.items():
            print(f"grid {k}: {len(_grid_jobs(g))} runs  axes={g['axes']}")
        return 0
    os.makedirs(a.out, exist_ok=True)
    if a.grid:
        jobs = _grid_jobs(GRIDS[a.grid])
        video = False
    else:
        names = list(SCENARIOS) if a.scenarios == "all" else a.scenarios.split(",")
        jobs = [dict(name=n, params=_kv(a.params), mods=_kv(a.mods), run_name=None) for n in names]
        video = not a.no_video
    workers = max(1, min(8, a.workers, len(jobs)))
    args = [(j["name"], a.robot, a.out, video, j["params"], j["mods"], j["run_name"]) for j in jobs]
    if workers == 1:
        results = [run_one(*x) for x in args]
    else:
        import multiprocessing as mp
        with mp.get_context("spawn").Pool(workers) as pool:
            results = pool.starmap(run_one, args, chunksize=1)
    keys = ("name", "ok", "passed", "tier", "expect_fail", "min_static_margin_m", "min_dynamic_margin_m",
            "max_tilt_deg", "drive_wheel_airborne_s", "drive_wheel_airborne_max_episode_s", "contact_support_lost_s", "battery_peak_A", "contact_counts", "marks", "wall_s", "error")
    summ = dict(robot=results[0].get("robot", {}).get("xml"), out=a.out, mods=_kv(a.mods), params=_kv(a.params),
                all_ok=all(r["ok"] for r in results),
                tiers={t: [r["name"] for r in results if r.get("tier") == t] for t in ("pass", "marginal", "fail")},
                results=[{k: r.get(k) for k in keys} for r in results])
    with open(os.path.join(a.out, "summary.json"), "w") as fh:
        json.dump(summ, fh, indent=1, default=str)
    if a.grid:
        sw = _sweep_summary(a.grid, GRIDS[a.grid], results)
        with open(os.path.join(a.out, "sweep_summary.json"), "w") as fh:
            json.dump(sw, fh, indent=1, default=str)
        print(f"grid {a.grid}: {len(results)} runs")
        for sc, ps in sw["per_scenario"].items():
            wm = ps["worst_dynamic_margin_m"]
            print(f"  {sc:28s} pass {ps['passed']:3d}/{ps['n']:3d}  worst ZMP margin "
                  f"{'n/a' if wm is None else f'{wm*1000:5.0f} mm'}  ({ps['worst_run']})  errors {ps['errors']}")
        for k, vals in sw["per_axis_value"].items():
            print(f"  axis {k}: " + "  ".join(f"{v}: {d['passed']}/{d['n']}" for v, d in vals.items()))
        return 0
    print(f"{'scenario':28s} {'ok':3s} {'tier':8s} {'static':>7s} {'dyn':>7s} {'tilt':>5s} {'air_s':>6s} {'battA':>5s}  contacts")
    for r in results:
        if r.get("error"):
            print(f"{r['name']:28s} ERR {r['error'].strip().splitlines()[-1]}")
            continue
        f = lambda v: "   n/a" if v is None else f"{v*1000:6.0f}"  # noqa: E731
        print(f"{r['name']:28s} {'Y' if r['ok'] else 'N':3s} {r['tier']:8s} {f(r['min_static_margin_m'])}mm"
              f"{f(r['min_dynamic_margin_m'])}mm {r['max_tilt_deg']:5.1f} {r['drive_wheel_airborne_max_episode_s']:6.2f} "
              f"{r['battery_peak_A']:5.2f}  {r['contact_counts']}"
              + "".join(f"\n{'':32s}FAIL {c['check']}: {c['value']}" for c in r["checks"]
                        if not c["ok"] and c.get("level") == "gate"))
    return 0 if summ["all_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

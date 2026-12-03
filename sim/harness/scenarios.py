"""Named scenarios. Each = spawn pose, initial joints, duration, cameras, a controller (a generator of phases), default
params (sweepable) and pass criteria evaluated on the run summary. World coordinates: see world/gen_world.py (ROS map
frame, robot spawned at (x, y, yaw) of base_footprint).

Controller protocol: `ctl(sim)` is a generator; each `yield` = one control tick (the runner steps physics in between);
it reads sim.t / sim.robot / sim.metrics / sim.tip / sim.params and sets commands on sim.robot. `sim.note(msg)` logs a
phase marker, `sim.mark(k, v)` records a result, `sim.abort = True` ends the run early (results stay valid).

Robot geometry (reach, lift range) is read from the MODEL's joint ranges, never hard-coded, so a short arm fails the
reach scenarios instead of passing on a placeholder.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(os.path.dirname(HERE), "world", "world_meta.json")) as _fh:
    META = json.load(_fh)
FEAT = META["features"]
SHELF_FACE_Y = FEAT["shelves"]["front_y"]
SHELF_X = [(u[1], u[2]) for u in FEAT["shelves"]["units"]]
ITEMS = {it["name"]: it for it in META["items"]}

STOW = dict(lift_joint=0.30, arm_joint=0.0, head_pan_joint=0.0, gripper_joint=0.03)
DOCK = 0.405              # arm_report rev3: dock with the shelf face 405 +- 15 mm from the axle (CAD x)
LIMITS = dict(min_static_margin=0.03, min_dynamic_margin=0.02, marginal_dynamic_margin=0.03, max_tilt_deg=20.0,
              min_stepper_sf=3.0, max_support_lost_s=0.3, max_rest_tilt_deg=0.5, reach_tol_m=0.020, push_sf=3.0,
              stop_sf=3.0)
FORBID = ("person", "shelf", "wall", "scrape")

SCENARIOS = {}


def scenario(name, **kw):
    def deco(fn):
        kw.setdefault("params", {})
        SCENARIOS[name] = dict(name=name, ctl=fn, **kw)
        return fn
    return deco


def wait(sim, seconds):
    t_end = sim.t + seconds
    while sim.t < t_end:
        yield


def heading_hold(sim, yaw0):
    _, _, yaw = sim.robot.pose2d()
    return 2.0 * math.atan2(math.sin(yaw0 - yaw), math.cos(yaw0 - yaw))


def drive_to_x(sim, x_goal, v, timeout, direction=1):
    """Drive straight (heading hold on yaw at start) until base x passes x_goal (direction +1: x >= goal)."""
    _, _, yaw0 = sim.robot.pose2d()
    t_end = sim.t + timeout
    while sim.t < t_end:
        x, _, _ = sim.robot.pose2d()
        if (x - x_goal) * direction >= 0:
            break
        sim.robot.cmd_vel(v, heading_hold(sim, yaw0))
        yield
    sim.robot.cmd_vel(0.0, 0.0)


def move_joints(sim, timeout=60.0, **targets):
    for jn, q in targets.items():
        sim.robot.move_joint(jn, q)
    t_end = sim.t + timeout
    while sim.t < t_end and not all(sim.robot.at_target(j, 3e-3 if "pan" not in j else 0.02) for j in targets):
        yield


def soft_max(sim, jn, margin=0.003):
    """Upper software limit = model hard stop - 3 mm (CONTRACT: soft limits 3 mm inside the stops)."""
    return sim.robot.joint_range(jn)[1] - margin


# ----------------------------------------------------------------------------------------------------------- basics
@scenario("settle_idle", spawn=(0.3, -1.6, 0.0), joints=STOW, duration=3.0, cams=("follow", "cam_spawn"),
          checks=dict(no_tip=True, min_static_margin=0.03, max_rest_tilt_deg=LIMITS["max_rest_tilt_deg"],
                      mass_com=True, collisions_forbidden=FORBID + ("antitip_touch",)))
def _settle(sim):
    yield from wait(sim, 3.0)


def _estop_run(mode):
    def ctl(sim):
        v = sim.params["v"]
        sim.note("accelerate, then cruise 1.5 s")
        t_end = sim.t + 14.0
        _, _, yaw0 = sim.robot.pose2d()
        t_cruise = None
        while sim.t < t_end:
            if sim.robot.body_vel()[0] >= 0.97 * v and t_cruise is None:
                t_cruise = sim.t
            if t_cruise is not None and sim.t - t_cruise >= 1.5:
                break
            sim.robot.cmd_vel(v, heading_hold(sim, yaw0))
            yield
        sim.note(f"e-stop ({mode})")
        sim.mark("x_at_stop", sim.robot.pose2d()[0])
        sim.mark("v_at_stop", sim.robot.body_vel()[0])
        sim.robot.estop(mode)
        yield from wait(sim, 3.0)
        sim.mark("stop_distance_m", round(sim.robot.pose2d()[0] - sim.marks["x_at_stop"], 4))
        sim.mark("goal_reached", sim.marks["v_at_stop"] > 0.9 * v)
    return ctl


ESTOP_CHECKS = dict(no_tip=True, min_dynamic_margin=LIMITS["min_dynamic_margin"], reach_goal=True,
                    collisions_forbidden=FORBID)
RAISED = dict(STOW, lift_joint=0.90)
# 'active' = firmware zero-velocity with braking at ILIM (a software stop / Nav2 stop, NOT the mushroom)
scenario("drive_estop_stowed", spawn=(-2.2, -2.2, 0.0), joints=STOW, duration=15.0, cams=("follow", "cam_spawn"),
         kind="estop", params=dict(v=0.39), checks=ESTOP_CHECKS)(_estop_run("active"))
scenario("drive_estop_raised", spawn=(-2.2, -2.2, 0.0), joints=RAISED, payload_kg=0.5, duration=15.0,
         cams=("follow", "cam_spawn"), kind="estop", params=dict(v=0.39), checks=ESTOP_CHECKS)(_estop_run("active"))
# the real mushroom: relay opens -> wheels coast (power_cut) or, worst case for tipping, gearboxes lock (locked)
scenario("estop_power_cut_raised", spawn=(-2.2, -2.2, 0.0), joints=RAISED, payload_kg=0.5, duration=15.0,
         cams=("follow", "cam_spawn"), kind="estop", params=dict(v=0.39), checks=ESTOP_CHECKS)(_estop_run("power_cut"))
scenario("estop_locked_raised", spawn=(-2.2, -2.2, 0.0), joints=RAISED, payload_kg=0.5, duration=15.0,
         cams=("follow", "cam_spawn"), kind="estop", params=dict(v=0.39), checks=ESTOP_CHECKS)(_estop_run("locked"))
scenario("estop_locked_stowed", spawn=(-2.2, -2.2, 0.0), joints=STOW, duration=15.0,
         cams=("follow", "cam_spawn"), kind="estop", params=dict(v=0.39), checks=ESTOP_CHECKS)(_estop_run("locked"))


@scenario("turn_high_reach", spawn=(-0.2, -1.9, 0.0), joints=dict(RAISED, arm_joint=0.0), payload_kg=0.5,
          duration=16.0, cams=("follow", "cam_overview"),
          checks=dict(no_tip=True, min_static_margin=LIMITS["min_static_margin"],
                      min_dynamic_margin=LIMITS["min_dynamic_margin"], collisions_forbidden=FORBID))
def _turn(sim):
    sim.note("extend arm to its max")
    yield from move_joints(sim, arm_joint=soft_max(sim, "arm_joint"))
    sim.mark("arm_reach_m", round(sim.robot.q("arm_joint"), 4))
    sim.note("spin +1 rad/s")
    t_end = sim.t + 7.0
    while sim.t < t_end:
        sim.robot.cmd_vel(0.0, 1.0)
        yield
    sim.robot.estop("active")
    yield from wait(sim, 2.0)


# ----------------------------------------------------------------------------------------------------------- shelves
def _reach(item_name):
    it = ITEMS[item_name]

    def ctl(sim):
        r = sim.robot
        gc = r.site.get("grasp_centre", -1)
        gsite = gc if gc >= 0 else r.site["gripper_tcp"]
        sim.note("lift to item height")
        yield from move_joints(sim, lift_joint=it["pos"][2], head_pan_joint=0.0)
        # reach needed so the grasp centre lands on the item centre (along -y of the robot = toward the shelf)
        need = float(sim.d.site_xpos[gsite][1] - it["pos"][1])
        lo, hi = r.joint_range("arm_joint")
        cmd = min(need, hi - 0.003)
        sim.mark("reach_needed_m", round(need, 4))
        sim.mark("reach_available_m", round(hi - 0.003, 4))
        sim.note("extend arm")
        yield from move_joints(sim, arm_joint=cmd, gripper_joint=0.074)
        g = sim.d.site_xpos[gsite]
        err = float(np.linalg.norm(np.array(g) - np.array(it["pos"])))
        sim.mark("grasp_err_m", round(err, 4))
        sim.mark("goal_reached", err <= LIMITS["reach_tol_m"])
        sim.note("grasp (0.5 kg payload on)")
        r.move_joint("gripper_joint", 0.066)
        r.payload_kg = 0.5
        yield from wait(sim, 1.5)
        sim.note("retract")
        yield from move_joints(sim, arm_joint=0.0)
        sim.note("lower 0.05")
        yield from move_joints(sim, lift_joint=it["pos"][2] - 0.05)
        yield from wait(sim, 0.5)
    return ctl


REACH_CHECKS = dict(no_tip=True, min_static_margin=LIMITS["min_static_margin"], min_stepper_sf=LIMITS["min_stepper_sf"],
                    reach_goal=True, collisions_forbidden=FORBID)
# items/gaps chosen so the parked robot (front at x + 0.27) stays clear of person P1's path at x 2.2
for _nm, _it in (("reach_high_shelf", "item_004"), ("reach_low_shelf", "item_001")):
    _i = ITEMS[_it]
    scenario(_nm, spawn=(_i["pos"][0] + 0.110, SHELF_FACE_Y + DOCK, 0.0),
             joints=dict(STOW, lift_joint=_i["pos"][2] - 0.06), duration=24.0, cams=("cam_shelf_side", "cam_aisle"),
             checks=REACH_CHECKS)(_reach(_it))


def _push(worst_dir):
    """Arm at max reach at the top board, held RIGID (the test measures the robot, not the belt), then a horizontal
    force at the TCP ramped 0 -> 30 N. +y world = the reaction when the arm pushes into the shelf; worst_dir = outward
    normal of the footprint edge nearest the CoM. Records the force at which the robot starts rocking (contact CoM
    margin < 0) and at which a roller touches; pass if rocking force >= push_sf x the arm's enforced belt cap."""
    def ctl(sim):
        r = sim.robot
        r.rigid_axes = {"arm_joint"}
        yield from move_joints(sim, arm_joint=soft_max(sim, "arm_joint"))
        yield from wait(sim, 1.0)
        if worst_dir:
            hull, com = sim.metrics.footprint_hull(), sim.tip["com"][:2]
            best = None
            for k in range(len(hull)):
                a, b = hull[k], hull[(k + 1) % len(hull)]
                e = b - a
                n = np.array([e[1], -e[0]]) / np.linalg.norm(e)          # outward for a CCW hull
                dist = float(np.dot(com - a, -n))
                if best is None or dist < best[0]:
                    best = (dist, n)
            dirv = np.array([best[1][0], best[1][1], 0.0])
        else:
            dirv = np.array([0.0, 1.0, 0.0])
        sim.mark("push_dir", [round(float(v), 3) for v in dirv])
        sim.note("ramp push 0 -> 30 N at the TCP")
        t0 = sim.t
        rock = None
        while sim.t < t0 + 15.0:
            F = 2.0 * (sim.t - t0)
            r.push_N = F * dirv
            if (sim.tip["n_support"] >= 3 and sim.tip["static"] < 0) or sim.tip["n_support"] < 3:
                rock = F
                break
            if F >= 30.0:
                break
            yield
        # the moment it starts rocking the push is released (as if the belt slipped at exactly that force): does the
        # robot settle back, or is it already committed to going over?
        r.push_N = np.zeros(3)
        cap = r.mot["steppers"]["arm_joint"].get("force_cap_N", 0.0)
        sim.mark("rock_force_N", None if rock is None else round(rock, 2))
        yield from wait(sim, 3.0)
        sim.mark("recovered_after_release", r.tilt_deg() < 2.0)
        sim.mark("roller_touched", bool(sim.metrics.counts.get("antitip_touch")))
        sim.mark("arm_cap_N", cap)
        sim.mark("push_sf", None if rock is None else round(rock / cap, 2))
        yield from wait(sim, 1.0)
    return ctl


_gap_x = (ITEMS["item_004"]["pos"][0] + ITEMS["item_005"]["pos"][0]) / 2      # between items on the top board
for _nm, _w in (("shelf_push", False), ("shelf_push_worst", True)):
    scenario(_nm, spawn=(_gap_x + 0.110, SHELF_FACE_Y + DOCK, 0.0), joints=dict(STOW, lift_joint=0.95),
             duration=24.0, cams=("cam_shelf_side", "follow"), kind="push",
             checks=dict(no_tip=True, push_sf=LIMITS["push_sf"], collisions_forbidden=("person", "wall", "scrape")))(
        _push(_w))


# ----------------------------------------------------------------------------------------------------------- crashes
def _crash(jn, to_top, q0):
    """Firmware fault (lost steps / wrong home): drive the axis into its hard stop at the FIRMWARE CAP speed with the
    crash-case thrust (higher screw efficiency, belt cap at the top of its 6-10 N band). Logs the peak hard-stop force;
    the ROBUSTNESS_REQ wants the stop rated >= 3x that."""
    def ctl(sim):
        r = sim.robot
        r.stepper_eff_key = "eff_crash"
        r.vmax[jn] = {"lift_joint": 0.020, "arm_joint": 0.100}[jn]
        lo, hi = r.joint_range(jn)
        a = r.act[jn]
        sim.m.actuator_ctrlrange[a] = (lo - 0.05, hi + 0.05)
        yield from wait(sim, 0.3)
        sim.note(f"drive {jn} into the {'upper' if to_top else 'lower'} stop at {r.vmax[jn]} m/s")
        r.move_joint(jn, hi + 0.03 if to_top else lo - 0.03)
        t_end = sim.t + 6.0
        peak = 0.0
        while sim.t < t_end:
            peak = max(peak, sim.metrics.limit_force(jn))
            sim.mark("stop_peak_N", round(peak, 1))
            yield
        rating = r.mot["steppers"][jn].get("stop_rating_N")
        sim.mark("stop_rating_N", rating)
        sim.mark("stop_rating_needed_N", round(LIMITS["stop_sf"] * peak, 1))
    return ctl


for _nm, _jn, _top, _q0 in (("crash_lift_top", "lift_joint", True, 0.93), ("crash_lift_bottom", "lift_joint", False, 0.35),
                            ("crash_arm_out", "arm_joint", True, 0.20), ("crash_arm_in", "arm_joint", False, 0.10)):
    scenario(_nm, spawn=(-0.2, -1.9, 0.0), joints=dict(STOW, **{_jn: _q0}), duration=7.0, cams=("follow",),
             kind="crash", checks=dict(no_tip=True, stop_sf=_jn, collisions_forbidden=FORBID))(_crash(_jn, _top, _q0))


# ----------------------------------------------------------------------------------------------------------- terrain
TERRAIN_CHECKS = dict(no_tip=True, min_dynamic_margin=LIMITS["min_dynamic_margin"], reach_goal=True,
                      max_support_lost_s=LIMITS["max_support_lost_s"], collisions_forbidden=FORBID + ("antitip_touch",))


def _cross(x_goal):
    def ctl(sim):
        yield from wait(sim, 0.3)
        v = sim.params["v"]
        sim.note(f"drive {v} m/s")
        yield from drive_to_x(sim, x_goal, v, 14.0)
        sim.mark("goal_reached", sim.robot.pose2d()[0] >= x_goal)
        sim.mark("base_z_end", float(sim.d.xpos[sim.robot.root][2]))
        yield from wait(sim, 1.0)
    return ctl


for _v, _tag in ((0.25, ""), (0.39, "_fast")):
    scenario(f"threshold_13mm{_tag}", spawn=(4.2, 0.0, 0.0), joints=STOW, duration=16.0, kind="terrain",
             params=dict(v=_v), cams=("cam_threshold", "follow"), checks=TERRAIN_CHECKS)(_cross(5.8))
    scenario(f"lip_6mm{_tag}", spawn=(6.2, 0.0, 0.0), joints=STOW, duration=16.0, kind="terrain", params=dict(v=_v),
             cams=("cam_lip", "follow"), checks=TERRAIN_CHECKS)(_cross(7.8))
    scenario(f"elevator_enter{_tag}", spawn=(8.2, 0.0, 0.0), joints=STOW, duration=16.0, kind="terrain",
             params=dict(v=_v), cams=("cam_elevator", "cam_elevator_wide"), checks=TERRAIN_CHECKS)(_cross(9.75))

# OBLIQUE approaches: the robot centre crosses the feature line at y = 0 with heading yaw, so one wheel (and one side
# of the caster pair) meets the edge first
for _feat, _fx, _cams in (("threshold_13mm", FEAT["threshold"]["x"], ("cam_threshold", "follow")),
                          ("lip_6mm", FEAT["lip"]["x"], ("cam_lip", "follow")),
                          ("elevator_enter", FEAT["elevator"]["landing_edge_x"], ("cam_elevator", "follow"))):
    for _yd in (15, 30):
        _run = 0.60
        _yaw = math.radians(_yd)
        scenario(f"{_feat}_yaw{_yd}", spawn=(_fx - _run, -_run * math.tan(_yaw), _yaw), joints=STOW, duration=16.0,
                 kind="terrain", params=dict(v=0.25), cams=_cams, checks=TERRAIN_CHECKS)(_cross(_fx + 0.55))


@scenario("elevator_exit", spawn=(10.0, 0.0, math.pi), spawn_z=0.010, joints=STOW, duration=16.0, kind="terrain",
          params=dict(v=0.25), cams=("cam_elevator", "cam_elevator_cab"), checks=TERRAIN_CHECKS)
def _elev_exit(sim):
    yield from wait(sim, 0.3)
    yield from drive_to_x(sim, 8.4, sim.params["v"], 14.0, direction=-1)
    sim.mark("goal_reached", sim.robot.pose2d()[0] <= 8.4)
    yield from wait(sim, 1.0)


# ----------------------------------------------------------------------------------------------------------- people
def _aisle_run(stop_on_lidar):
    def ctl(sim):
        _, _, yaw0 = sim.robot.pose2d()
        t_end = sim.t + 30.0
        stopped = 0.0
        while sim.t < t_end:
            x, _, _ = sim.robot.pose2d()
            if x >= 3.8:
                break
            v = 0.30
            # people-safety rule: stop if any obstacle is within 0.6 m ahead (+-40 deg), or a PERSON (detector
            # oracle) is within 1.0 m anywhere in +-120 deg (crossing traffic); resume when clear
            if stop_on_lidar and (sim.metrics.lidar_sector_min(-40, 40) < 0.60 or
                                  sim.metrics.lidar_sector_min(-120, 120, only_category="person") < 1.0):
                v = 0.0
                stopped += sim.ctrl_dt
            if not stop_on_lidar and sim.metrics.counts.get("person"):
                sim.note("person contact -> end (self-test done; later numbers would be a bulldozed robot)")
                sim.abort = True
            sim.robot.cmd_vel(v, heading_hold(sim, yaw0))
            yield
        sim.robot.cmd_vel(0, 0)
        sim.mark("goal_reached", sim.robot.pose2d()[0] >= 3.8)
        sim.mark("time_stopped_for_people_s", round(stopped, 2))
        yield from wait(sim, 0.5)
    return ctl


scenario("people_aisle_lidar_stop", spawn=(0.0, -0.30, 0.0), joints=STOW, duration=32.0, shelf_face_check=True,
         cams=("follow", "cam_overview"),
         checks=dict(no_tip=True, reach_goal=True, collisions_forbidden=FORBID))(_aisle_run(True))
# harness self-test: same run blind -> MUST record a person collision (expect_fail); ends at the first person contact
scenario("people_aisle_blind", spawn=(0.0, -0.30, 0.0), joints=STOW, duration=20.0, expect_fail=True,
         cams=("follow", "cam_overview"), checks=dict(collisions_forbidden=("person",)))(_aisle_run(False))


# ----------------------------------------------------------------------------------------------------------- sweeps
TERRAIN_SET = ["threshold_13mm", "lip_6mm", "elevator_enter", "elevator_exit", "threshold_13mm_yaw30",
               "lip_6mm_yaw30", "elevator_enter_yaw30"]
ESTOP_SET = ["drive_estop_raised", "estop_power_cut_raised", "estop_locked_raised"]
GRIDS = {
    # robustness of the BASELINE design: floor friction x payload x mass x speed
    "robustness": dict(scenarios=TERRAIN_SET + ESTOP_SET,
                       axes=dict(floor_mu=[0.4, 0.6, 1.0], payload_kg=[0.0, 0.5], mass_scale=[0.9, 1.1],
                                 v=[0.15, 0.25, 0.39])),
    # base design choice (guide 2026-11-21): front caster gap x CoM x (None = as generated: CoM x -0.032)
    # drive current limit (DRV8871 ILIM 2.13 A stock = 1.18 N*m at the wheel; base option 2.99 A = 1.97 N*m)
    "ilim": dict(scenarios=TERRAIN_SET, axes=dict(wheel_tau_max=[1.18, 1.97], floor_mu=[0.4, 0.6, 1.0],
                                                  v=[0.15, 0.25, 0.39])),
    "base_variants": dict(scenarios=TERRAIN_SET + ["threshold_13mm_fast", "lip_6mm_fast"] + ESTOP_SET,
                          axes=dict(front_caster_gap=[0.0, 0.002, 0.006, 0.010, 0.013],
                                    com_x=[None, -0.045, -0.060, -0.080])),
}

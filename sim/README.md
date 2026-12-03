# AutoCart sim: mock-store world + scenario harness (MuJoCo 3.3.7, headless on gpu-4090)

```
sim/
  world/gen_world.py          generator (edit this) -> store.xml, world_meta.json, tags/tag36h11_NNN.png
  model/gen_placeholder.py    GENERATES the placeholder robots from cad/out/*_report.json (never hand-edit the XMLs)
  model/placeholder_box.xml   = base rev F AS DESIGNED (rigid casters, front caster 2 mm short). Default robot.
  model/placeholder_box_rigid_casters.xml   variant A: rigid 4-point (front gap 0) - over-constrained regression case
  model/placeholder_box_sprung_front.xml    variant C: front caster on a hinged offcut + 7.5 N/mm spring, +-13 mm
  model/placeholder_box_front_gap13.xml     variant B13: PROPOSED base fix (front caster 13 mm clear of the floor)
  model/cad_reference.json    mass / CoM the sim must reproduce (subsystem reports + rev2 integration table)
  model/autocart.xml          <- written by the integration stage; picked up automatically when present
  harness/run.py              CLI runner (scenarios in parallel, metrics, MP4s, --grid sweeps)
  harness/scenarios.py        named scenarios, pass limits, sweep grids
  harness/{loader,robot,metrics,render}.py, motors.json (actuator + electrical models)
  harness/check_tags.py       world self-check (16 tags render + decode)
  harness/check_head_cam.py   robot-camera tag visibility at the docking pose (head cam fixed tilt, carriage cam option)
  out/runs/rev3_*             results synced back from gpu-4090 (see FINDINGS); out/runs/_superseded_rev2 = old
                              results made with the fictitious caster spring - do not use
```

## Run (gpu-4090)

MuJoCo is pinned to **3.3.7** (the `autocart` conda env). `sim/.venv` on the Mac holds MuJoCo 4.0.1 for quick
compile checks only (`mj_multiRay` changed signature in 4.x, so scenarios do not run there) - never sync it.

```bash
# from the project folder; never --delete; never sync .venv or out/
rsync -az --exclude .venv --exclude out --exclude __pycache__ sim gpu-4090:autocart/proj/
rsync -az cad/out/*_report.json cad/out/*_joints.json cad/out/integration_report.md gpu-4090:autocart/proj/cad/out/
ssh gpu-4090
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart && cd ~/autocart/proj/sim
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
python model/gen_placeholder.py                       # only after a CAD report changed
nice -n 10 python harness/run.py --list
nice -n 10 python harness/run.py --out ~/autocart/runs/sim/<tag> --workers 8               # all 30 scenarios + video
nice -n 10 python harness/run.py --robot model/placeholder_box_front_gap13.xml --scenarios threshold_13mm --no-video
nice -n 10 python harness/run.py --mods front_caster_gap=0.01,floor_mu=0.4 --params v=0.25 --scenarios lip_6mm --no-video
nice -n 10 python harness/run.py --grid robustness --robot model/placeholder_box_front_gap13.xml --out ~/autocart/runs/sim/<tag>
nice -n 10 python harness/check_tags.py ~/autocart/runs/sim/world_check
nice -n 10 python harness/check_head_cam.py ~/autocart/runs/sim/head_cam
# back on the Mac (sweeps: skip the per-run CSVs):
rsync -az gpu-4090:autocart/runs/sim/<tag> sim/out/runs/
rsync -az --exclude timeseries.csv gpu-4090:autocart/runs/sim/<sweep_tag> sim/out/runs/
```

Full suite (30 scenarios, video) ~1 min on 8 workers; a 360-run sweep ~2 min. Exit code 0 only when every scenario
met its expectation (`people_aisle_blind` is a self-test that MUST record a person collision). `--grid` always exits 0
and writes `sweep_summary.json` (pass fraction and worst ZMP margin per scenario, per axis value, per combination).

Per scenario: `metrics.json` (summary, checks with level gate/info, tier pass/marginal/fail, marks, mass/CoM vs CAD,
stepper stalls), `timeseries.csv` (50 Hz), `events.json` (contact onsets), `video.mp4` (fixed cameras + overlay).

## FINDINGS (rev3, 2026-11-21; placeholder generated from base rev F / mast rev3 / arm rev3 / head rev3.1)

Robot: 10.96 kg, CoM (ROS) x -0.031, y +0.030, z 0.238 at STOW - within 0.3 mm of the sum of the current subsystem
reports. The rev2 integration table (11.30 kg, CoM 38 mm away) is stale (head 0.90 -> 0.26 kg, arm rev2 -> rev3).
Casters sit at their INWARD trail contact (x +0.140 / -0.160), the base report's worst case. No compliance anywhere.

**1. The base as designed does not cross TERRAIN_REQ. The rev2 "pass" came from a fictitious 10 N/mm caster spring.**
A rigid chassis on wheels + 2 casters is over-constrained (4 points) or, with the 2 mm short front spacer, lifts its
drive wheels as soon as the front caster climbs anything taller than the gap. Results (stowed, 0.25 m/s unless _fast
= 0.39 m/s; "air" = longest continuous time a drive wheel is off the floor; gate 0.3 s; ZMP margin in mm):

| scenario | A rigid 4-pt (gap 0) | B rev F as designed (gap 2) | C sprung front 7.5 N/mm | **B13 proposed (gap 13)** |
|---|---|---|---|---|
| threshold_13mm | STRANDED | STRANDED | STRANDED | pass, air 0.21 s, ZMP 31 |
| threshold_13mm_fast | STRANDED, air 8.0 s | crossed, air 0.82 s | crossed, air 0.44 s | FAIL, air 0.31 s |
| threshold_13mm_yaw15 | STRANDED | STRANDED | STRANDED | marginal, ZMP 27 |
| threshold_13mm_yaw30 | STRANDED | STRANDED | crossed, air 0.74 s | pass, ZMP 34 |
| lip_6mm | STRANDED | crossed, air 1.14 s | crossed, air 0.32 s | marginal, ZMP 29 |
| lip_6mm_yaw15 / yaw30 | STRANDED / air 0.72 s | STRANDED / air 0.49 s | air 0.33 s / pass | pass / pass |
| elevator_enter (32 mm gap, +10 mm) | STRANDED | STRANDED | crossed, air 1.54 s | pass, ZMP 36 |
| elevator_enter_fast / yaw15 / yaw30 | STRANDED x3 | STRANDED x3 | air 0.6 / 1.6 / 0.3 s | marginal / pass / pass |
| elevator_exit (10 mm down) | air 0.68 s | air 0.73 s | air 0.74 s | marginal, ZMP 27 |

Base-variant sweep (`rev3_base_variants`, 240 runs: front-caster gap {0, 2, 6, 10, 13 mm} x CoM x {as is -0.032,
-0.045, -0.060, -0.080}): passes rise with the gap (0: 10/48, 2: 8/48, 6: 14/48, 10: 20/48, 13: 23/48) and FALL as
the CoM moves rearward (27 -> 23 -> 14 -> 11 of 60): more weight on the rear caster = less traction on the drive
wheels. **Recommendation (zero parts, zero cost): front caster spacer ~13 mm shorter (contact 13 mm above the floor);
keep the battery where it is (do NOT move mass rearward).** Cost: the base nods up to atan(13/140) = 5.3 deg onto the
front caster under hard braking (seen in drive_estop_*: tilt 3.6-4.9 deg). The sprung caster (C) is worse than B13 and
adds parts.

**2. Doorway / sill rule (robustness sweep on B13, `rev3_robustness_gap13`, 360 runs: floor mu {0.4, 0.6, 1.0} x
payload {0, 0.5 kg} x mass {0.9, 1.1} x speed {0.15, 0.25, 0.39}).** By speed: 0.15 m/s 83/120, **0.25 m/s 106/120**,
0.39 m/s 91/120 - slow crossings strand (the stock ILIM 1.18 N*m/wheel needs momentum; the 13 mm threshold at 0.15 m/s
passes 1/12, the elevator sill 2/12). Straight crossings at 0.25 m/s: 45/48 pass (3 marginal-ZMP fails on the
threshold). 30 deg oblique at mu 0.4 strands (threshold 4/12, elevator 0/12). Raising ILIM to 2.99 A (1.97 N*m) does
not help (`rev3_ilim_gap13`: 51/63 vs 50/63). **Rule for spec.py / Nav2: cross thresholds, lips and elevator sills
STOWED, within 15 deg of square, at 0.25 m/s (+-0.03), never stop on them, never slower than 0.2 m/s.**

**3. E-stop.** The real mushroom opens the relay. `estop_power_cut_raised` (wheels coast, lift self-locks): stops in
0.13 m, ZMP margin 64 mm, 36/36 in the sweep. `drive_estop_raised` (firmware ILIM brake): 0.03-0.04 m, ZMP 24-37 mm,
36/36. `estop_locked_raised` (gearboxes lock, wheels skid, lift 0.90 + 0.5 kg, 0.39 m/s): ZMP -24 mm - the base rocks
onto the front caster and recovers, no tip; 4/12 pass at 0.39 m/s, 10/12 at 0.25, 12/12 at 0.15. With the lift above
0.45 m keep the base at <= 0.25 m/s (consistent with integration's "crawl when z_arm > 450").

**4. Arm pushing into the shelf can rock the robot.** `shelf_push` (lift 0.95, arm at max reach, horizontal force at
the TCP toward the robot = reaction of pushing into the shelf): rocking starts at **14.0 N**; the arm's belt cap is
8 N -> **SF 1.76** (requirement 3). `shelf_push_worst` (force along the outward normal of the weakest edge, L wheel -
rear caster): **7.1 N < the 8 N cap**. The robot settles back when the force is released at rock onset (no roller
touch). With the arm's own friction at 3.1 N (arm_report) a cap of <= 4.7 N for SF 3 against rocking leaves only 1.5x
on motion: the current cap cannot satisfy both. See change_requests in the stream report.

**5. Steppers (speed-derated, stall model).** Lift at 0.5 A, 12 mm/s (360 rpm, derate 0.8 ESTIMATE), screw eff 0.30:
SF **2.97** while lifting 0.5 kg - just under 3 (scales linearly with current: 0.6 A -> ~3.6). Arm SF 2.24 during a
reach (belt cap 8 N vs ~3.6 N needed incl. a light palm touch). Hard-stop crashes at the firmware cap speed with the
crash-case thrust (eff 0.50, belt cap 10 N): lift top **175 N**, lift bottom **205 N** (rating needed for SF 3:
525 / 615 N - not stated anywhere yet), arm 10.3 N (stops rated 210 N: OK). Each crash loses steps (recorded).

**6. Lidar at 185 mm sees through the shelf front.** In `people_aisle_lidar_stop` the scan passes between plinth (0.10)
and first board (0.35) and returns the back panel: up to **0.345 m deeper** than the shelf face. Costmaps will put the
shelf edge too far back -> the sw stack needs a keep-out strip along shelf faces (or the shelf face in the map).

**7. Head camera (fixed tilt -40 deg, C270 portrait) sees every tag from the docking pose.** `check_head_cam.py`: all
4/4 tags on BOTH boards across pan -40..+40 deg; low-board tags ~29-35 px wide at 640x480 (about 4 px per tag cell -
marginal on a real, blurrier image) and 55-61 px at 1280x720. Use 1280x720 (or 960x720) for the low board; no
carriage camera needed (it sees only 1/4 tags at the docking distance).

**8. Odometry.** Wheel-encoder odometry vs truth: < 2 mm on flat floor; 0.09 m (5.5 %/m) over the 13 mm threshold
(wheel slip at ILIM, hops). Localisation must tolerate a ~0.1 m odom jump at every threshold.

## World (ROS map frame, metres)

| Feature | Where | Detail |
|---|---|---|
| Floor | slab x -3..9, y -3..3, top z 0 (pit plane at z -0.30) | slab so the elevator gap is a real hole |
| Shelf A / B | x 1.0-2.0 / 2.4-3.4, front face y -0.75 facing +y, depth 0.30 | boards top z 0.35 / 0.85 (18 mm), plinth 0.10, top 1.30 |
| Items | 16 free bodies, 4 per board, 0.10 m behind the face | boxes 90x70x120 mm 0.20 kg, bottles d66x200 mm 0.50 kg; tag36h11 id 0-15, 50 mm black edge, on the +y face; poses in `world_meta.json` |
| Door A | wall x 5.0, opening 0.90 m | 13 mm bevelled threshold (1:2 bevels, 40 mm flat top) |
| Door B | wall x 7.0, opening 0.90 m | 6 mm vertical-edged lip, 50 mm wide |
| Elevator | landing edge x 9.0, cab x 9.032-10.532, y +-0.70 | 32 mm sill gap, cab floor +10 mm |
| People | mocap cylinders P1 (crosses the aisle at x 2.2), P2 (walks along y 0.75), P3 (circles (-1.6, 0.2)) | paths in `world_meta.json`, driven by the harness |
| Cameras | cam_overview, cam_aisle, cam_shelf_side, cam_spawn, cam_threshold, cam_lip, cam_elevator, cam_elevator_wide, cam_elevator_cab | + `follow` (free camera tracking the robot) |

Every walkable geom is named `gnd_*`. Geom groups: 0 world/items/tags, 2 people, 3 reserved for the robot's lidar puck
(ignored by the lidar rays and hidden in videos).

## Robot MJCF contract (what `model/autocart.xml` must provide)

- One top-level body = the robot root, named `base_footprint` (or `base_link`), origin on the floor under the axle
  midpoint, **x forward, y left, z up** (sw/CONTRACT.md 2.1/2.4). A freejoint is added if missing; the harness spawns
  the root 2 mm above the floor.
- Joints as CONTRACT 2.2: `left_wheel_joint`, `right_wheel_joint` (axis +y), `lift_joint` (slide +z, q = z_arm),
  `arm_joint` (slide, robot -y, q = reach), `head_pan_joint`, `gripper_joint`; optional `head_tilt_joint`. Each driven
  by ONE actuator with `joint=` transmission, classified position / velocity / torque by its bias. **Joint ranges = the
  hard stops** (the scenarios read reach and lift travel from them; soft limits = 3 mm inside).
  Wheel torque limit = actuator ctrlrange = DRV8871 ILIM (1.18 N*m per wheel).
- Sites: `laser`, `gripper_tcp`; optional `grasp_centre` (reach goal, else the TCP). Cameras: `head_camera` (needed
  by check_head_cam), optional `carriage_camera`.
- Geom names: wheels/casters/anti-tip rollers contain `wheel`, `caster`, `antitip`/`roller` (or sit in a wheel-joint
  body). Anything else touching a `gnd_*` geom is a **scrape**. The front caster geom must contain `caster_f`
  (the `front_caster_gap` mod finds it).
- **Casters: frictionless spheres (`condim="1" priority="1"`) at the INWARD-TRAIL contact point** (swivel axis - 20 mm
  toward the axle), or real swivel joints. **No vertical compliance unless a real part provides it, with its measured
  stiffness.** Mass/inertia from the CAD (the harness prints sim mass/CoM vs `cad_reference.json`).
- Stepper armature = rotor inertia reflected through the transmission (lift Tr8x2: 53 kg; arm GT2 20T: 0.13 kg).

## Metrics and pass criteria (`scenarios.LIMITS`)

- **Tip**: signed distance of CoM / ZMP to the footprint polygon (wheels + casters) - static >= 30 mm, **ZMP >= 20 mm,
  "marginal" tier below 30 mm**, tilt < 20 deg; contact-polygon margins and rocking time also reported.
- **Terrain**: also fail on any anti-tip roller touch and on a drive wheel off the floor for > 0.3 s continuously
  (`drive_wheel_airborne_max_episode_s`; total time also reported).
- **Rest**: tilt at rest <= 0.5 deg (settle_idle); mass/CoM vs CAD (> 10 % or > 15 mm = info warning).
- **Steppers** (`motors.json`): available thrust = holding torque x current fraction x speed derating (ESTIMATE table)
  through screw/pulley efficiency, min'd with the belt cap; the position servo is clamped to it every tick; saturated
  and lagging > 0.5 mm for 20 ms = **lost steps** (recorded; a stalled lead screw stays put). SF = available / needed,
  gate >= 3 in the reach scenarios. Setpoints are accel-limited (lift 50 mm/s^2, elec rev C2).
- **Hard stops**: peak joint-limit force in the crash scenarios vs `stop_rating_N` x 1/3 (info when no rating).
- **Push**: rocking force at the TCP >= 3 x the arm belt cap.
- **Currents**: FIT0185 DC model + ILIM flag; stepper chopper current; SER0044; battery = 0.19 A + loads / 12.8 V.
- **Lidar**: 360 beams at 10 Hz, range noise sigma 10 mm, robot-occluded beams masked; shelf-face error (aisle run).
- **Odometry**: wheel-encoder dead reckoning vs truth (max error, max jump, error per metre).

## Scenarios (30) and sweeps

basics `settle_idle`, `turn_high_reach` (arm at max reach, 0.5 kg, spin 1 rad/s) | stops `drive_estop_stowed/raised`
(firmware ILIM brake), `estop_power_cut_raised` (relay: coast), `estop_locked_raised/stowed` (gearboxes lock) |
shelves `reach_high_shelf`, `reach_low_shelf` (dock 0.405 m, reach from the joint range, goal = grasp centre within
20 mm of the bottle), `shelf_push`, `shelf_push_worst` | crashes `crash_lift_top/bottom`, `crash_arm_out/in` |
terrain `threshold_13mm`, `lip_6mm`, `elevator_enter` (+`_fast`, `_yaw15`, `_yaw30`), `elevator_exit` | people
`people_aisle_lidar_stop`, `people_aisle_blind` (self-test, ends at the first person contact).

Sweeps (`--grid`): `robustness` (floor_mu x payload x mass x speed over terrain + stops), `ilim` (wheel torque limit),
`base_variants` (front caster gap x CoM x). Mods available on any run: `front_caster_gap`, `com_x` (moves battery +
laptop, reports the move needed), `mass_scale`, `floor_mu`, `wheel_tau_max`.

## ROS 2

The ROS 2 sim (CONTRACT section 3: `autocart_sim_bridge`, ESP32 emulator on a pty, `/scan`, `/head_camera/*`, `/clock`)
is owned by the sw stream (`sw/ws/src/autocart_sim_bridge`) and has its own inline store world. To avoid two
simulators of the same robot, this folder provides the world and robot files it should load: `loader.build(robot_xml,
spawn)` returns the compiled world + robot (`sim/world/store.xml`, `model/autocart.xml` or the placeholder) - see the
change request in the stream report. The harness itself stays ROS-free (fast, parallel, CI-able).

## Known limitations

- People are kinematic and do not react; the people detector in the stop rule is an oracle (ray hits on person geoms).
- No grasp dynamics: the payload is a 0.5 kg force at the TCP; fingers are visual only (the palm collides).
- Casters are fixed spheres at the inward trail (no swivel flip dynamics); rubber tyres are rigid (solref 0.004) so
  rolling over edges produces short hops (only > 0.3 s continuous episodes gate).
- Stepper derating, screw efficiency, gearbox coast drag (0.3 N*m) and lidar noise are ESTIMATES (motors.json).

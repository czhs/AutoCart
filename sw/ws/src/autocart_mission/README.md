# autocart_mission

Order -> pick -> basket -> home, for AutoCart (ROS 2 Humble). One node, `mission`.

Two swappable end-effector modules on the same telescoping stage, ONE switch: `end_effector` in `sw/constants.yaml`
(generated into `config/mission.yaml`, the bridge CONFIG 26 and the launch files). Switch with
`sw/tools/switch_module.sh so100|elbow` (edit + regenerate + check + rebuild), then restart bridge + driver + mission;
there is no launch-time override. At PREFLIGHT the mission compares its module with the bridge's CONFIG 26 and aborts
with "module mismatch: mission X, robot Y". Interface numbers: `sw/constants.yaml`, `sw/CONTRACT.md` sections 9-10.

```
ros2 launch autocart_bringup robot.launch.py        # or sim.launch.py   (bridge, sensors, so100_driver for so100)
ros2 launch autocart_bringup demo.launch.py ...     # slam localization + nav2 (+ apriltag_ros on the head camera)
ros2 launch autocart_mission mission.launch.py      # order page on http://<laptop>:8080/
ros2 launch autocart_mission mission.launch.py navigation:=bench   # bench: no driving, robot parked at the shelf
```

## DEFAULT: SO-100 module (`end_effector: so100`)

`so100_mission.So100MissionStateMachine` (same states / phases / REST as below); the SO-100 only runs the verified
chains of `autocart_so100` (see that README and `sw/CONTRACT.md` section 10).
- **Orders** are checked against item rule R5 rev 3 from the shelf stocking metadata (`config/shelves.yaml`
  `slots: {tag: {mass, depth, size, tag_on}}` or the same fields in the order item): front row (<= 100 mm deep)
  <= 0.25 kg, deep row (100-150 mm) <= 0.05 kg, 25-60 mm along the jaws, <= 100 mm across, height 60 mm .. 120 mm minus
  the R7 loaded sag allowance (10 mm until measured). Mass and size are required (no defaults). Refused with 400.
- **Travel**: the arm seated on its deck rest (spec stow contact pose 0, 0.10, 0, 0.96, 0), stage in.
- **LOOK**: shelf face from the lip tags; re-dock unless it is within -10..+5 mm of nominal (R8 rev 3, 2 tries). An item
  tag on a bay without lip tags is refused (`no_lip_tag`): the docking check is never skipped.
- **Recovery**: a chain is undone before the close and finished into the basket after it. People HOLD: wait, then the rest
  of the same path (the driver keeps the gripper squeezing). Battery unplugged (elec rev C9: the only hard stop, no
  e-stop button): seat the limp arm by hand, plug J1 back, Resume (ARM + re-home), the item restarts from LOOK. SO-100 driver fault (OVERLOAD / undervoltage / ground fault): the mission PAUSES with "SO-100 <fault>: check
  the arm ... then press Resume"; Resume re-enables the arm and the chain is undone or finished.
- Benches: `test/bench_so100.sh` (fake bus). Run it after every module switch.

## FALLBACK: elbow module (`end_effector: elbow`)

Rev C3 robot (2026-11-22): elbow (SER0044 #3) between the arm carrier and a 130 mm forearm, NO gripper ToF and NO cliff
sensor. Grasping is head-camera AprilTag only (`mission.tof_align: false`); the wrist camera is an operator view and
nothing here subscribes to it. `state_machine.MissionStateMachine` (unchanged apart from the PREFLIGHT module check) is
described in the rest of this README. Bench: `test/bench_integration.sh`. Run it after every module switch.

## REST

| Call | Body | Result |
|---|---|---|
| `POST /api/order` | `{"items":[{"shelf_id":"A","tag_id":3,"name":"soup","width":0.05}],"repeat":1}` | 202 `{order_id}`, 400 invalid, 409 busy |
| `GET /api/status` | | state, item, phase, safety, pause reason, per-item results (+ holds), events, last report |
| `POST /api/cancel` | `{}` | 1st: stop picking, release a held item into the basket, drive home. 2nd: stop in place |
| `POST /api/resume` | `{}` | operator acknowledgement after e-stop / cliff / fault; in `step_mode` the "next phase" button. `cliff_override:true` only with a token |
| `GET /api/shelves` | | shelf ids |

The page binds 127.0.0.1 by default. On `web_host: 0.0.0.0` a token is mandatory: if `web_token` is empty one is
generated and the URL with `?token=` is printed in the log. Missing `width` / `grasp_offset` / `tight` are taken from
the shelf's `slots` entry (config/shelves.yaml). `repeat` (bench tuning) runs the list N times (max 20 items).
Also `/mission/cancel`, `/mission/resume` (std_srvs/Trigger), `/mission/status` (String JSON 2 Hz), `/mission/report`
(String JSON, latched).

## State machine (frozen: add no states)

`IDLE -> PREFLIGHT (ARM if needed, home, limits, gripper calibration) -> per item: NAVIGATE -> LOOK -> LIFT -> REACH ->
ALIGN -> GRIP -> VERIFY -> RETRACT -> LOWER -> DROP -> ... -> RETURNING (home) -> IDLE`, `PAUSED` from any active state.

* PREFLIGHT: arm_max / lift_max / vmax = min(config, what the bridge reports as parameters). Close the EMPTY gripper
  once: hold threshold = that gap + 3 mm (pads). Then open fully.
* Items run shelf by shelf (first-appearance order). Items on the shelf the robot is parked at need no driving.
* NAVIGATE: approach waypoint 0.6 m behind the park pose on the same heading, then the park pose (straight last leg).
  Park pose: base centreline 0.40-0.45 m from the shelf face (rotation there is physically clear), TCP ~40 mm short.
* LOOK: the tag is MEASURED only at `plan_pan` (0) plus the calibrated `tag_correction`; other `look_pans` only find it
  and give the coarse nudge direction. Tag frames must be stamped after the head stopped; 5 samples, rejected if they
  spread > 10 mm. With two `lip_tags` per bay: yaw from their positions; > 0.07 rad -> re-approach once, then skip.
  Item > 1 cm off the TCP along x -> base nudge and re-look (max 3).
* Nudges are straight, heading-held, >= 30 mm/s, stop within 5 mm and always END forward (-dx: back up dx-60 mm,
  then +60 mm). Heading change > 0.03 rad -> re-LOOK.
* LIFT / ELBOW: the elbow swings out (0) only with the arm retracted and the lift >= 0.45 m; LOWER stows it (pi) at
  the swing height; DROP extends the arm to the next spread drop point over the basket (0.09 / 0.165 / 0.24 m).
* ALIGN: reach = the tag estimate (no wait, no sensor). The gripper opens 107 mm round ~50 mm items, so +-25 mm lateral
  error is tolerated; LOOK already nudged the base to 10 mm. (`tof_align: true` = the legacy gripper-ToF path.)
* VERIFY: gap from SER0044 feedback: empty / did-not-close / width mismatch, then 10 mm lift-off slip test; one retry.
  DROP re-checks the gap first (`dropped_in_transit`). The gripper always opens fully unless the slot is `tight`.
* Guards (one place, `_move`): every target inside the joint limits; never lift and arm in one goal; lift moves > 30 mm
  only with the arm retracted; the base only drives/nudges with the arm retracted (drive: lift <= 0.60 m).
* Bring-up: `mission.step_mode: true` makes the web "Resume / next step" button gate every phase;
  `mission.pick_log_csv` logs tag xyz, yaw, planned and final reach, lift and grip gap per attempt.
  First hardware run: calibrate `tag_correction` (below), then navigation:=bench + step_mode + pick_log_csv, 10 picks
  per shelf height; only then Nav2.

## Safety behaviour (on top of the firmware: heartbeat, soft limits, elbow/base interlocks; elec rev C9: no hardware e-stop, stop = software STOP / DISARM or unplug the battery J1)

The lidar corridor ahead of the bumper (0.25 m half width) is the PRIMARY person rule: SLOW < 1.5 m, HOLD < 0.6 m; a
YOLO detector is optional on top.

| Level | Trigger | Mission does |
|---|---|---|
| SLOW | lidar corridor < 1.5 m (or detector), lidar < 0.6 m all round while the base may drive, DRIVE_OVERLOAD | Nav2 `/speed_limit` 40 % (re-published 1 Hz), nudges at the minimum speed. Joints NOT slowed |
| HOLD | lidar corridor < 0.6 m (or detector) | cancel the motion, wait IN PLACE until clear for 2 s, re-issue the same absolute joint target / Nav2 goal. No restart, not counted as an interruption |
| STOP | fault mode (incl. ELBOW, DRIVER = battery unplugged), UNEXPECTED_SWITCH, DRIVE_STALL, LADDER/HOMING fault, link lost, unexpectedly disarmed | cancel, wait for operator Resume; clear fault / ARM / re-home as needed, restart the item from a safe point |
| ESTOP | (none since elec rev C9: the firmware never reports ESTOP; kept for the mocks) | same as STOP + wait for release; ARM + re-home what is un-homed: the stage always (only with the SO-100 seated: the mission asks the operator to seat it first); the lift only after a power loss or an e-stop while it was moving (elec rev C8: the lift driver and the SO-100 stay powered and hold through an e-stop). **Elbow out at the press:** ARM is refused (detail 6) until the forearm is swung to the stow by hand; the order page shows it in red (`operator_hint`), then Resume |

After a STOP/ESTOP the item restarts from a safe point: before a verified grip -> open, retract, re-LOOK; after a
verified grip -> retract with the item and continue; while driving -> resend the goal. Paused > 15 min -> abort.
A HOLD during a (relative) nudge also restarts from LOOK. Timeouts: joint move distance / vmax x 1.5 (lift x 2.5) + 3 s,
nav 120 s (2 tries per leg), item 420 s, homing 120 s.

## Calibrating the camera offset (once, 5 minutes)

Tape a tag at a known position in front of the parked robot (e.g. x = -0.110, y = -0.425, z = 0.55 in base_footprint),
pan 0, read `ros2 run tf2_ros tf2_echo base_footprint tag36h11:<id>` and set `mission.tag_correction` = true - measured.

## Tests

`python3 -m pytest test/` (no ROS needed: mock robot with a fake clock), or `colcon test --packages-select
autocart_mission`. `test/bench_integration.sh` runs the real bridge + fake_esp32 + the mission node in bench mode.

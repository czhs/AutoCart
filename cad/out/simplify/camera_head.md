# Simplify: the camera head (proposal, 2026-11-23)

Scope: the C270 on the SER0044 pan servo on the mast top (head.py rev3.5), its bracket, yaw stop, J6 harness and firmware.
Context: SO-ARM100 is the only end effector (`spec.ELBOW_FALLBACK_DROPPED`), and the build must be modular.
Nothing in `cad/src`, `plan/`, `elec/` or `sw/` was edited. The sketch is in `cad/out/simplify/camera_head_sketch.py`, with output in `camera_head_sketch.json` and `camera_head_fixed_{iso,right,top}.png`. The unload view study is `camera_head_unload_view.py`, with output in `camera_head_unload_view.json`. It was updated on 2026-11-23 for UNLOAD and for the arm-platform study.

## 1. Short answer

**Yes. Remove the pan. Bolt the C270 at pan 0 (facing the shelf) on one printed part.** Nothing in the SO-100 mission needs pan. It also makes grasping and docking more accurate, not less. Because the elbow module is dropped, the pan servo is the **last** load on the 5 V servo rail. Removing it therefore deletes the whole branch: DFR1015 buck, F4, F6, servo-rail wiring, J6, GPIO16 and GPIO34. After that the head module is "one printed part + webcam + 2 bolts + a USB plug". It has no tray connector and the firmware does not know it exists.

**Unload update (2026-11-23).** The new UNLOAD capability (take items out of the basket and place them on a table or shelf board) does **not** bring pan back:
- **Basket.** No head camera can see the basket floor, panned or fixed. Pan only changes azimuth. At the −40° tilt the lowest ray is 62.6° below horizontal, and the bin floor lies 66–79° below. The SO-100 deck and spine also sit directly above the bin. Finding items in the basket is the **wrist camera's** job. It hovers over the bin and looks down, which is what the user's "solve with software" means.
- **Table and shelf place spots.** The robot parks with its arm side facing the table, the same way it parks at a shelf. The fixed shelf-side view covers the table edge and the place spots 100–250 mm in, for a 0.72–0.76 m top, with ≥ 8.6° margin at every dock distance studied. The new script `camera_head_unload_view.py` (output in `camera_head_unload_view.json`) checks this. Pan adds nothing here either.
- **The one real coupling is the arm-platform decision.** A fixed head has one number, the tilt. Use **−40°** if the stage stays (dock at face 420, 6/6 tags in view). Use **−45°** if `arm_platform.md` option C is adopted (dock at face 230: 6/6 tags in view, and the face-380 LOOK stance is no longer needed). It is one CAD parameter and one 8.7 h reprint.

## 2. What pan actually does today (read from the code, not the decision docs)

| Use | Where | Needed with the SO-100? |
|---|---|---|
| **Grasp / dock measurement** at `plan_pan = 0` | `state_machine.py` `_ph_look`, `so100_mission.py` LOOK; R8 dock band −10..+5 mm | Yes, but **only at pan 0**. Pan adds error here: head.py `view_study.pan_repeatability` gives **9.2 mm lateral per 0.5°** at the farthest grasp tag (1057 mm), against a ±9.5 mm jaw tolerance. That is why gate **G-PAN** exists, and its fail path is already "pin the head at pan 0 and unplug J6" |
| **Tag search** `look_pans: [0, ±0.35]` (±20°) | `shelves.yaml`, `_search_tag` | Convenience. A tag seen off-centre already only triggers a **base nudge** and a re-look at pan 0 (`state_machine.py` ~961). The base can make that move directly (section 5) |
| **"Head forward" while driving** `travel_pan = +π/2` | `state_machine.py` ~508, `so100_mission.py` ~461 | **No consumer.** YOLO is parked (`perception.launch.py`). Person SLOW/HOLD is the **lidar corridor** (`speed_governor`). head.py itself says the +90° view "only sees floor" (0.62–3.85 m). It is only an operator view |
| Person detection | — | Lidar today. If YOLO is un-parked later, it sees the shelf side only, which is acceptable for a stretch goal |

The grasp itself is look-then-reach with the lift down (`so100_mission.py` LOOK). geometry.md §10 shows the head camera is occluded at pre-grasp at every pose anyway, so pan cannot help there.

### 2b. Unload (new capability): what each camera has to see
Source: `camera_head_unload_view.py`. It reads only spec.py. The fixed C270 is in portrait at 640×480 (H 34.7° × V 45.3°), with its optical centre at the rev3.5 pan-0 point (−128, −55, 1202). The margin is in degrees to the nearest frame edge; for tags it is the whole 60 mm tag.

| Target | Dock face 420, tilt −40 (today) | Face 230, tilt −40 | **Face 230, tilt −45** (arm_platform C) | Face 420, tilt −45 |
|---|---|---|---|---|
| Shelf grasp tags, 6 of them (low/high board, depth 50/100/150) | **6/6**, worst 3.0° (high, d150) | 5/6 (low d50 −1.8°) | **6/6**, worst 3.2° (low d50) | 4/6 |
| Table 0.72 m: edge, 100/175/250 mm in | all ≥ 11.6° | all ≥ 8.6° | all ≥ 8.6° | all ≥ 8.7° |
| Table 0.76 m: same points | all ≥ 11.6° | all ≥ 8.6° | all ≥ 8.6° | all ≥ 6.6° |
| High board place spot, 100–250 in (free-space check) | ≥ 6.4° | ≥ 8.6° | ≥ 7.6° | ≥ 1.4° |
| Low board place spot, 100–250 in | ≥ 10.0° | ≥ 1.1° (edge out) | ≥ 6.1° | ≥ 12.5° |
| **Basket floor (z 114)** | **0 %** | 0 % | **8 %** (far corner only) | 8 % |

For the basket floor, a fixed or panned head would need a tilt of about −60° to see the whole floor by elevation alone. At that tilt the high-shelf tags are lost, and even then the SO-100 deck and spine block the view. **No head design serves the basket.** The wrist camera does it. It is already owned, already mounted (`arm_so100.py` rev 3, gripper −z face, tilted 25°) and already on the hub (J18).

What this means for each option:
- **Unload perception = wrist camera, with the head as a coarse helper.**
  - Basket: the arm hovers over the bin at a fixed "survey" pose and the wrist camera finds the items.
  - Table: the head finds the table edge and checks that the place spot is free, from the same park pose as at a shelf. The table edge at 0.74 m is 40° below the camera at face 420, which is the centre of the image. The wrist camera does the final check before release.
  - `wrist_camera.required` stays `false` for pick-to-basket. It becomes required **only for the UNLOAD branch** (software: refuse UNLOAD when the wrist camera is missing). That keeps the modular "runs without it" rule for the base mission.
- **Pan adds nothing to unload.** It does not change elevation, and the table is on the same side as the shelves.
- **Tables carry no tags.** The edge comes from the head image (a strong horizontal line at a known height) plus the lidar or map. If that proves flaky, the cheapest fix is a venue rule: one 60 mm tag taped to the table edge, so the shelf LOOK code runs unchanged. That is software or venue work, not mechanism.

## 3. Options

### A. Keep as is (rev3.5)
SER0044 direct drive, soft ±117°, metal + TPU yaw stop at ±120°, drum with 4 tilt pads, keyed portrait saddle, U-loop USB, J6 4-pin to the tray.

- **Parts on the robot: ~44 items.** That is 2 PETG prints (cradle 7.6 h, bracket 5.7 h, plus a spare bracket), 3 TPU sleeves (plus 3 spares), the servo and horn, 5× M5 (2× M5x20 and 3× M5x35 class 12.9), ~10× M3, 9 nuts, 3 washers, 2 alu sleeves, 2 P-clips, 3 zip ties, an XH-4 pair and the C270. **Printing: 19.6 h** including spares (head_report).
- **11 assembly steps.** They include a day-0 measuring gate (horn, tab-to-horn height, servo travel, then a CAD re-run before printing), go/no-go caliper checks on the TPU sleeves, and a sweep/stop check under power.
- **Electrical:** J6 Micro-Fit 2×2 plus a ~1.8 m 4-core harness (2× 20 AWG, 2× 24 AWG), a 1000 µF cap at the servo, PWM_PAN on GPIO16 (1k + 10k pull-down) and ADC_PAN_FB on GPIO34 (10k/10k + 100 nF). The 5 V rail is DFR1015 + F4 3 A + F6 5 A with leads W024/W038, plus 470 µF caps.
- **Firmware/software:** LEDC ch5, soft limit 2.042, slew/accel limits, arm-time feedback read-back, stall rule, HELLO `head_pan` bit, `pan_still()` gate in perception, `no_pan_during_crossings`, `look_pans` search, `travel_pan` moves, emulator pan models, revolute URDF joint.
- **Gates:** G-PAN (20 cycles, ≤ 3 mm spread), T5 shove ramp, sweep/stop check.
- Mass at the mast top: **0.342 kg** at z 1160.

### B. Keep pan, simpler bracket
Same servo and harness. Delete the CR-H1 drum/pads and the CR-MECH1 metal yaw stop. Limit the software range to the two poses actually used (0 and +90°), and let the servo's own case carry a shove.

- **Saves:** ~12 items (3× M5x35, 3 nylocs, 3 TPU sleeves, washer, 2 lugs, the pads) and ~3 h of printing.
- **Costs:** it re-opens the two failures the stop and drum were added for. In sim/reports/mechanisms.md §6, a shove backdrives the servo and the stop sees 5.6–6.4 N·m, about 7× the servo stall of 0.9 N·m, and the servo output bearing would take a tilt shove. **Every electrical, firmware and mission item from A stays**, and so does G-PAN.
- Verdict: it keeps all the cost of pan, removes its protection, and gains nothing for grasping. **Not recommended.**

### C. Fixed head on the shelf side: one printed part (RECOMMENDED)
**`head_mount_fixed`** replaces the cradle, servo, bracket and stop. It is one PETG part: the rev3.5 8.2 mm mast pad (same mast socket, 2 mm lip, 2 pressed 8×5×8 alu sleeves, 2× M5x20 into the tapped top bores), a hollow 4 mm-wall tower, and the **same keyed portrait C270 saddle at the same tilt and position**. The sketch reuses head.py's `_saddle_cam` and `_cam_to_pan` read-only, so the optical centre is unchanged at (−128, −55, 1202) global and the view is identical to rev3.5 at pan 0. **Tilt is the part's only parameter** (`TILT_FIXED_DEG`): −40° with the stage (face 420), −45° if the arm platform goes fixed (face 230; section 2b). At −45° the saddle turns 5° about the same optical centre. The tower top changes by a few mm, and the shove numbers below do not change in any way that matters.

Sketch results (`camera_head_sketch.json`):

| | rev3.5 (A) | C |
|---|---|---|
| Printed parts on the robot | 2 PETG + 3 TPU | **1 PETG** |
| Print time (head.py formula, conservative) | 13.3 h fitted / 19.6 h with spares | **8.7 h** (spare optional, +8.7 h) |
| Discrete items fitted | ~44 | **13**: mount, C270, 2× M5x20, 2× DIN125, 2× alu sleeve, 1 P-clip, M3x10 + nyloc, 2 zip ties |
| Assembly | 11 steps incl. day-0 gate, CAD re-run and power-on sweep | **3 steps**: press the 2 sleeves; seat the C270 in the saddle and zip-tie it; bolt to the mast (hex key straight down, path clash 0 mm³) and P-clip the USB |
| Actuators / connectors to the tray | 1 servo / J6 | **0 / 0** (USB only) |
| Moving cables | USB U-loop ≥ 150 mm | **none** |
| Head mass | 0.342 kg | **~0.18 kg** (estimate: printed volume × 1.27 g/cc × 0.70, plus hardware) |
| Pointing error at the grasp view | 0.5° ≈ 9.2 mm (G-PAN gate) | **0 from the head**; only bracket creep, re-checked by the existing tag calibration |
| Envelope | r ≤ 130 about the mast axis, z ≤ 1300 | farthest point 96 mm from the mast axis, top z 1248, inside the same envelope |
| Printability | ok | bed fit ok; prints pad-down, and the saddle back plate bridges the 40° tower top |

**Shove check (hand calculation, for T5 to confirm):** 50 N at the camera top, about 130 mm above the pad, gives 6.5 N·m.
- Tower: 4 mm-wall tube, ~45 × 38 mm, Z ≈ 6.4 cm³. Stress ≈ 1 MPa, SF > 20 even across layers.
- Pad cantilever: 26 mm from the mast face to the tower, 48 × 8.2 mm printed flat. Under 50 N straight down at the camera, stress ≈ 3–6 MPa, SF ≥ 4.
- 2× M5 at 3 N·m: ~3 kN preload each, against ~90 N of bolt tension from the shove.
- There is no servo to protect, so the drum, pads and stop have no job left.

**Electrical removed** (elbow dropped + pan removed):

| Removed | Notes |
|---|---|
| J6 pair + ~1.8 m 4-core harness, head board/1000 µF, XH-4 | mast +Y channel (12.5 × 12) now carries only the e-stop pair and the USB |
| GPIO16 PWM_PAN (1k, 10k pull-down, LEDC ch5) and **GPIO34** ADC_PAN_FB (10k/10k, 100 nF) | **2 GPIOs freed** (34 is input-only ADC1, useful for battery or current sense) |
| **DFR1015 buck + heatsink, F4 (3 A) + holder, F6 (5 A) + holder, W024, W038, the 5 V servo terminal, the 220 µF in / 470 µF out / 470 µF terminal caps** | With the elbow module gone (J16/W042, GRIP PWM/FB) the pan servo was the rail's **only** load. Check: electrical_design §2 item 2 says "DFR1015 … feeding only the … SER0044 servos". The SO-100 runs on J12 12 V / F7. **Coordinate with the elbow-removal topic, which owns J16/W042** |
| F6 stall-sum rule, R-P2 "one servo at a time", buck bring-up step (5.0–5.2 V), ERC C04 J6 swap/reversal cases, B10 "head pan 4.82 V" check | ERC config and ring-out checklist get shorter |
| BUS_SW branch list: "F4 (buck → F6 → servos)" | the e-stop relay then cuts only F2 (drives) and F3 (TMC VM). No change to the e-stop loop or to the mast mushroom at z 1082 (the mount's lowest point, the P-clip ear, is ≥ 12 mm above it) |

The C270 USB stays on its direct laptop USB-A port, with no U-loop. The run is ≥ 150 mm shorter, so the stock ~1.5 m lead is more likely to reach without the extension.

**Firmware / software changes (mostly deletions):**
- fw: drop the pan channel, `PAN_LIMIT`, slew and accel, arm-time read-back and stall relax. Set HELLO `head_pan = 0`, which the contract already defines. Remove `pan` from MoveJoints and joint_states. Delete `pan.*` in `sw/constants.yaml` and regenerate `params_gen.h`. Remove pan from `fake_esp32.py`, `sim_bridge/runtime.py` and `fil_standin.py`.
- URDF/CONTRACT: `head_pan_joint` becomes **fixed** at 0. `head_camera_link` is unchanged. The `tag_correction` calibration at `plan_pan` becomes the single camera calibration.
- perception: delete the `pan_still()` gate and the `pan_joint` / `pan_still_s` params. The e2e fix-10 TF fallback then always applies, because there is no moving joint between camera and base. Also fix the stale `perception.yaml` comment "+pi/2 detent toward the shelf".
- mission: delete the `travel_pan` "head forward" moves (`state_machine.py` ~508, `so100_mission.py` ~461). Replace the `look_pans` loop in `_search_tag` with a **base slide along the shelf** (section 5). Delete `no_pan_during_crossings`, `pan_min/max` and `vmax.pan`.
- Gates removed: **G-PAN**, the head sweep/stop check, and the head day-0 servo measurements. T5 becomes a 1-minute hand shove.

**What perception and the mission lose:**
1. The forward driving view. Nothing consumes it. For demo video, use a phone.
2. The ±20° tag-search pans. They are replaced by the base slide.
3. The optional iPhone-on-pan provision. A phone saddle could replace the C270 saddle later as a second print, if ever wanted.

### D. Radical: no head; the SO-100 wrist camera is the only camera
Delete the mast-top head completely. The wrist camera (owned, on the hub, J18 / W8020 per rev C6) does LOOK, and the SO-100 shoulder pan does the searching.

- **Saves:** everything in C, plus the mount, the C270 and a laptop USB port. The mast top stays bare. **−0.34 kg** at z 1.16 m.
- **Costs:**
  - LOOK needs new arm poses at the shelf. Each must be a verified chain (geometry.md: "the arm executes only the verified chains"), so paths_b must be re-run.
  - The dock face measurement goes through lift + stage + 5 STS3215 joints with 5–10 mm sag, against the −10..+5 mm R8 band that the head read (−7..+9 mm scatter) only just meets.
  - It needs a hand-eye calibration.
  - The only camera sits on the most collision-prone, most-often-faulted part: an SO-100 OVERLOAD or comm loss blinds the robot.
  - The wrist camera is currently "optional, no node waits for it". This would make it the critical path in week 1.
- **Unload changes the balance a little.** The wrist-camera pipeline (driver, hand-eye calibration, detector) now has to exist anyway for the basket survey. So D's "new pipeline" cost shrinks. Its other costs do not: dock accuracy through 5 sagging joints, new verified LOOK chains, and one camera on the most-faulted subsystem.
- Verdict: possible later, wrong for this week. Keep the wrist camera on top of C: optional for picks, required only for UNLOAD.

### Considered and rejected: camera on the lift carriage
The camera would ride the carriage, so a USB lead joins the lift's moving cable loop over 695 mm of travel. A USB cable is the stiffest and least flex-rated conductor in that loop. The SO-100 base and shoulder sit between the carriage and the shelf, and geometry.md §10 already finds the arm occludes the tag from the higher, farther head. The extrinsic would also depend on lift homing, and the lift un-homes on every e-stop (`LIFT_ESTOP_REHOME`). Unload does not rescue it. At the bin the carriage is at z_arm ≥ 300, but its view is blocked by the SO-100 deck sitting on the same carriage. At a table, the camera would sit near table height and look across the top instead of down onto it. It adds parts, a moving cable and a calibration dependency, so it is rejected.

## 4. Summary table

| | A keep | B simpler pan | **C fixed** | D wrist only |
|---|---|---|---|---|
| Items fitted / prints | ~44 / 19.6 h | ~32 / ~16 h | **13 / 8.7 h** | 0 / 0 |
| Tray connectors, GPIO, 5 V branch | J6, 2 GPIO, buck + F4 + F6 | same | **none, 2 GPIO freed, branch deleted** | same as C, plus 1 USB port freed |
| Firmware pan code | yes | yes | **deleted** | deleted |
| Grasp/dock pointing error from the head | 0.5° ≈ 9 mm, G-PAN gate | same, less shove-proof | **0** | arm FK + sag, worse |
| Mission/perception change | — | — | small: delete pan, add base slide | large: new LOOK chains, hand-eye calibration |
| Unload: basket items / table place spot | wrist cam / head (pan unused) | same | **wrist cam / head, same park side** | wrist cam / wrist cam (extra arm pose) |
| Module test alone | bench 5 V + PWM + mast offcut | same | **USB into the laptop, tag on the bench** | needs the whole arm |
| BOM | $0 | $0 | **$0** (SER0044 #2, DFR1015 become spares) | $0 |

## 5. Replacing the tag search (option C)
The park pose stands the robot **parallel** to the shelf with the arm/camera side facing it (`shelves.yaml`). Driving forward or back therefore slides the camera view along the shelf. Coverage numbers:

- Portrait C270: HFOV 34.7°, so ±0.31 m along the shelf at ~1 m range.
- Nav2 `xy_goal_tolerance` is 0.10 m, so a tag at the slot is normally in frame at park.
- The old ±20° pans reached about ±0.76 m.

New `_search_tag`:
1. LOOK at park.
2. If the tag is not found: straight creep +0.30 m, LOOK; then −0.60 m, LOOK. This reaches ±0.61 m, using the DOCK primitive's straight `cmd_vel` creep that is already being written for R0. Cancel the creep as soon as the tag appears, then nudge to it and re-LOOK, which is the existing off-centre path.

Cost: 2–6 s, and only when the tag is missed, against ~1 s for the pans. Test it in the mission unit tests with `mock_robot.py`, using a tag placed 0.4 m off the bay centre.

## 6. Hard requirements: status under option C and how to re-verify

| Requirement | Effect | Re-verify |
|---|---|---|
| Elevator crossing (10° skew, 0.30 m/s) | Head is 0.16 kg lighter and the robot CG ~5–10 mm lower (0.16 kg × ~0.7 m ÷ ~11.5 kg): inertial tipping margin can only improve. The `no_pan_during_crossings` rule disappears | Re-run `sim/reports/elevator.md`'s variant with `MASS_EST['head'] = 0.18` (no geometry change at the base) |
| Push-tip (rear corner casters, ≥ ~17 N) | **Honest caveat:** removing mass inside the support polygon lowers the restoring moment. Bound: 0.16 kg × 9.81 × ≤ 0.20 m ÷ ~1.0 m push height ≈ **≤ 0.3 N** lower in the worst direction | Re-run the dynamics.md closed-form tip sweep with head 0.18 kg. If the minimum falls below the 17 N line, the fix is free: put the spare SER0044, buck and fuse holders (~0.1 kg) low in the base, or just move the battery |
| Lidar plane 287–309° | Head is at z ≥ 1108; no change | none |
| Arm reach (z_arm 0.30 / 0.80), basket, stage r ≤ 339 | Head stays inside the r 130 / z 1110–1300 envelope used by geometry.md §8 | Re-run `paths_b.py` clearance only if the team wants a mesh-level check. The swept pan volume is gone, so clearance can only grow |
| Camera line of sight at LOOK | Identical optical centre and tilt, so geometry.md §10 and head.py `view_study` (6/6 grasp targets, whole 60 mm tag) carry over. The new part lies behind the lens plane, and every frustum ray has +X direction, so it cannot self-occlude | At T0 the measured FOV can still move the tilt (head.py `best_fixed_tilt_per_fov`: −37° gives 5.2° worst margin vs 3.1° at −40°). That is a one-number reprint. **If arm_platform C is adopted:** set the tilt to −45° and re-run `camera_head_unload_view.py` (6/6 tags at face 230) plus the geometry.md §10 occlusion check with the SO-100 at pan x 190. The stowed arm now sits between the camera and the low-board tags, so the occlusion check has to be redone |
| Unload: basket floor reachable / visible | The head never saw the basket (0 % of the floor at −40°, with or without pan). Reach is the arm and platform topics' job; seeing is the wrist camera's | Wrist-cam survey pose over the bin: check by FK that its 100° frustum covers the bin floor (`arm_so100.py` sensors.wrist_camera). This belongs to the arm-platform owner |
| Unload: table edge / place spot in view | ≥ 8.6° margin at 0.72–0.76 m, 100–250 mm in, at every dock distance and tilt studied (section 2b) | Day-0 SHELF gate: photograph the demo table from the park pose with the bench head |
| Cable length across every joint | The USB crosses no joint; J6 is deleted. No other loop changes | none |
| Item drop into the basket | Open-loop, not camera-based | none |

## 7. Recommendation
**Adopt option C.**
1. Replace head.py rev3.5 with `head_mount_fixed`. Start from the sketch; it reuses the saddle, pad and sleeve code unchanged.
2. Delete the pan servo, J6, GPIO16/34 use, and (together with the elbow removal) the whole DFR1015 → F4/F6 5 V servo branch.
3. Make `head_pan_joint` fixed and replace `look_pans` with a ±0.30 m base slide.
4. Print the mount **after** the arm-platform decision: tilt −40° with the stage, −45° without it. The day-0 FOV measurement can move it a few more degrees.
5. Unload: basket items come from the wrist camera; the table edge and place spot come from the fixed head at the same park side as the shelves. No head hardware is added for unload.

This takes out about 30 parts, 11 h of printing, one tray connector, one power branch with a buck and 2 fuses, two GPIOs, a gate (G-PAN) and a firmware axis. It also removes a 9 mm pointing error from the docking/grasp measurement, which is the open SO-100 blocker.

For modularity, the head becomes the simplest module on the robot. Bench test: plug the USB into the laptop, check a tag on the bench, then bolt it on with 2 M5. The firmware never sees it.

Keep the wrist camera as the optional grasp aid. Revisit option D only after the demo, if at all.

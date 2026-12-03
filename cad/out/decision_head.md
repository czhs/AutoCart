# NOTE: optional iPhone (LiDAR) RGB-D clamp on the pan bracket as a depth upgrade — see spec.py. Leave room/holes for it.
# >>> TEAM OVERRIDE #2 2026-11-21 (CONFIRMED: WEBCAM ONLY — no forward ToF): the Unitree Go1 stereo module CANNOT be counted on <<<
- Baseline head camera = a BOUGHT generic USB UVC webcam (Logitech C270 class: 720p, ~55-60° HFOV; or a 100-120° wide
  UVC board) on the pan servo. Model the bracket for the C270 body with its shell removed (board ~ 60x30 mm, lens centred) and
  keep the bracket parametric so the Go1 module (if salvaged) or a wide-angle board bolts on instead.
- Consequences: NO stereo depth in the baseline. Grasping uses monocular AprilTag 6-DoF pose (tag on item/shelf + tag on the
  gripper) + the VL53L5CX at the gripper for the final approach; people = YOLO person class + lidar legs. Nav obstacle sensing =
  lidar (185 mm plane) + drop-off ToF; forward 3-D obstacle sensing is an OPTIONAL add (see team decision) — leave a mounting
  spot on the head bracket for a second VL53L5CX (8x8 ToF, 4 m) looking along the camera axis.
- Fixed tilt must be re-chosen for the narrower lens: prioritise the shelf+gripper view at pan 0 (C270 ~45° VFOV).

# >>> TEAM OVERRIDE 2026-11-21 (supersedes the "fixed head" baseline below) <<<
**Head PAN is BASELINE (option C), thermal camera REMOVED.**
- Pan: a second DFRobot **SER0044** (270°, analog feedback) direct-drives the camera bracket — ±135° (the ~150° fisheye
  stereo then covers ~360°). It replaces the `dummy_boss` in the same cradle (4x M3 + 1 plug). No belt, no 608s, no stepper,
  no homing switch (servo feedback gives absolute angle). GPIO16 = PWM_PAN (as reserved below) + one ADC1 pin for its feedback.
- Why: the robot must SEE WHERE IT DRIVES (+Y) in crowds — low obstacles under the 185 mm lidar plane and overhangs above it
  feed Nav2's voxel layer from stereo depth — and must see the shelf (+X) when picking. Drive with pan ≈ +90° toward +Y
  (or toward the direction of travel), pick at pan 0. Manipulation still happens at pan 0 with the gripper AprilTag.
- Tilt: still NO tilt axis — fixed tilt chosen so both the floor ~0.5-2 m ahead (driving) and the shelf/gripper (picking)
  are in view of the 150° lens; T0 bench check confirms.
- **AMG8833 thermal camera is REMOVED from the robot and the BOM** (team decision). People detection = YOLO person class on
  the stereo image + lidar leg detection; the people slow-zone uses those instead.
- BOM: SER0044 qty 1 -> 2 (+$15.90); AMG8833 -$44.95.

# DECISION — HEAD (final, rev B), 2026-11-21

## 0. The decision in five lines

1. **Build option D on day 1: a fixed head with no motors.** It has 3 printed parts (`head_cradle`, `dummy_boss`, `cam_bracket`) and bolts to the mast with the existing 2× M5 top bores. The camera points along **+X** (shelf and arm side) at a fixed tilt of **TILT_FIXED_DEG = −40°** (parametric; T0 confirms or changes it before printing). **BOM delta: $0.**
2. **Pan is an optional drop-in upgrade (option C)**, a DFRobot **SER0044** 270° servo (the same servo as the gripper) that replaces the `dummy_boss` in the same cradle. The swap is 4× M3 + 1 servo plug and needs no reprint. Fit it **only when both** (a) a concrete task needs pan (e.g. reading aisle tags ahead, or looking at a person), **and** (b) the team approves an offsetting cut of at least $15.90 (§6). Until then it is not bought.
3. **No tilt axis, no belt, no 608s, no stepper, no homing switch, no second MCU.** Head GPIO use drops to zero. GPIO0 (strapping pin), GPIO15, GPIO16 and TMC2209 socket #3 are freed, with GPIO16 reserved for `PWM_PAN`.
4. **Grasp precision does not depend on the head.** One AprilTag on the gripper is seen in the same image as the item, so the item pose is computed relative to the gripper (§5). Manipulation happens only at pan 0.
5. **The AMG8833 (if the team keeps it) mounts on the static cradle facing +Y** (the drive direction), +10° up. Only the camera USB goes to the bracket.

The reason pan is not in the baseline: the same test that cut the tilt axis ("cut a feature that serves no requirement", SIMPLICITY_REQ) also cuts pan. Every manipulation target (shelf, gripper TCP) is on +X, the camera is a ~150° fisheye, and the lidar handles driving and obstacle detection. Pan would cost $15.90 the team does not have, plus a twist loop, jitter, pointing error and firmware, and no stated requirement needs it.

Inputs read: `cad/src/spec.py` (all, incl. SIMPLEST-MECHANISM, ROBUSTNESS_REQ, SIMPLICITY_REQ), `cad/out/head_report.json` (rev2.1), `fmea_head_sensors.json`, `advice_records.json`, `integration_report.md`, `decision_interfaces.md`, `cad/src/arm.py` (SER0044 dims), `elec/electrical_design.md`, `elec/pinmap.json`, `elec/wiring_table.csv`, `sheet/parts.json`, plus the guide review of rev A of this decision.

---

## 1. Requirement check (camera at the D/C optical centre ≈ (−120, −85, 1215) mm, pan 0)

The elevation angles below are measured from horizontal (negative = down) and were computed from spec.py geometry: SHELF front face x 420, depth 300, boards z 350/850; BASKET x 40–290, z top 200; TCP from rev2 poses.

| Target | Elevation | Need |
|---|---|---|
| Tall item (250 mm) at the back of the top board (x 720, z 1100) | −7.8° | required (upper edge of band) |
| Item front, top board (x 420, z 1100) | −12.0° | required |
| Top board front edge (x 420, z 850) | −34.1° | required |
| Item at the back of the low board (x 720, z 500) | −40.4° | required |
| TCP at rev2 DEFAULT / HIGH_REACH | −49.2° / −25.3° | required (to be re-checked after the arm decision) |
| Low board front edge (x 420, z 350) | −58.0° | required |
| TCP at STOW (x 260, z 300) | −67.4° | required (lower edge of band) |
| Basket far edge / centre / near edge | −68° / −74° / −81° | **not required**. The centre is beyond the ≈ −72° self-occlusion limit. The drop into the basket is open-loop at STOW and is confirmed by gripper feedback and the gripper ToF, not by the camera |
| Forward (+Y) for driving and people | — | **not required for the camera**. The lidar covers it, and the AMG8833 (if kept) faces +Y |

**Required vertical band: −68° … −8° (60° wide, centre −38°). Fixed tilt −40°**: this needs a measured VFOV of at least 75° (60° + 2 × 7.5° margin). A "~150°" fisheye almost certainly meets that even if the figure is diagonal, but this is **an assumption until T0 measures it**.

**Tilt selection rule (applied once at T0, from the measured VFOV):**
- VFOV ≥ 75° → **−40°**.
- 60° ≤ VFOV < 75° → **−35°**. Keep the shelf items and the grasp-pose TCP; the STOW TCP may leave the frame, which is acceptable because STOW is a known pose.
- VFOV < 60° → this camera does not suit a fixed head. Stop and report to the team. The options are option C, or a wider camera. Do not add a tilt axis.

The chosen angle is entered in `TILT_FIXED_DEG` and the bracket is printed once (~2 h).

---

## 2. Options (summary; the rev A numbers still hold)

| | A. rev2.1 (NEMA17 + printed 3:1 belt, 3×608, MG90S tilt) | B. NEMA17 direct pan | **C. SER0044 direct pan, fixed tilt** | **D. Fixed head** |
|---|---|---|---|---|
| Actuators / homing | 2 / switch + shuttle | 1 / switch | 1 / none (absolute pot) | **0 / none** |
| Holding SF | ≈ 7 | ≈ 2.4 at idle current (< 3) | ≥ 20 | n/a (bolted) |
| Load-bearing printed transmission | yes (60T sprocket, FMEA H02) | no | no | no |
| Position after bump / e-stop | lost | lost silently | returns to setpoint | **cannot move** |
| Pointing error | ±0.3° + belt | ±0.5° | ±0.5–1° (made irrelevant by the gripper tag, §5) | **0** |
| Head mass at z ≈ 1.17 m | 0.90 kg | 0.55 kg | 0.35 kg | **0.28 kg** |
| Printed parts / print time | 10 / 17–19 h | 2 / 5 h | 3 / 5.5 h (shares D's parts except the boss) | **3 / ~5 h** |
| Head GPIO | GPIO0 (strap), 15, 16, TMC#3 | GPIO0, 15, TMC#3 | GPIO16 | **none** |
| Cables crossing a moving joint | ribbon + USB | ribbon + USB | camera USB only | **none** |
| BOM delta | $0 | $0–7 | +$15.90 | **$0** |
| Verdict | rejected | rejected (SF < 3, silent step loss) | **upgrade path** | **baseline** |

**E. A separate head MCU (Pico/ESP32): rejected.** It would add a second firmware and a fourth USB device to solve a pin problem that does not exist (D uses 0 pins, C uses 1 reserved pin).

**Servo vs. stepper for the upgrade, if it happens:** the servo keeps its absolute position (no homing, no silent lost steps), holds with SF ≥ 20, frees the GPIO0 strapping pin, and is the same part and spare as the gripper. B is rejected because its idle-current holding SF of 2.4 is below 3, and a bump would silently corrupt the camera TF.

---

## 3. Parts

### Option D (baseline): nothing bought
| Item | Qty | Source |
|---|---|---|
| M5×20 SHCS + DIN125 washer + 8 OD×5 ID×8 alu spacer (pressed into the cradle pad) | 2 each | team stock. This is the rev2.1 head-to-mast joint, into the team-tapped 2040 top bores, 3 N·m + medium threadlocker |
| M3×20 SHCS + M3 nyloc: dummy_boss tabs → cradle (nuts in side-entry hex slots) | 4 | team stock |
| M3×12 SHCS + washer + M3 nyloc: cam_bracket hub → dummy_boss (nuts in side-entry slots in the boss) | 3 | team stock |
| Camera clamp: M3×20 SHCS + nyloc + printed clamp bar + 2 mm closed-cell foam pad. **Use the module's own holes with M2.5/M3 through-bolts and nuts instead, if it has holes** | 2 | team stock |
| AMG8833 on the cradle: M2.5×6 + nuts (only if the AMG stays) | 4 | team stock |
| Thin flexible USB cable (silicone/thin jacket) for the camera, ≥ 2 m, or the stock lead if it is already thin | 1 | team stock or borrowed |
| Head perfboard 18×46 with the 2×8 shrouded header, a wire bridge 15↔16 and the AMG 4-wire lead. **No servo parts populated** | 1 | team stock |
| P-clips / zip-tie anchors | 2 | team stock |

### Printed (PETG, Software/head lead's A1)
| Part | Size (approx.) | Time | Notes |
|---|---|---|---|
| `head_cradle` | 62 × 58 × 42 mm | ~2.5 h, no supports | Mast pad (8 mm), servo/boss pocket, **continuous stop ring**, AMG mount face on +Y. 4 walls, 30 % gyroid |
| `dummy_boss` | 40 × 20 × 46.5 mm block with tab flange | ~0.7 h | Same tab holes as the SER0044 (49.5 × 10). The top face is at the **horn-top height** with the horn's 3× M3 pattern on Ø14, plus a Ø6 locating spigot on the shaft axis, so the bracket mounts exactly as it would on the servo. 100 % infill |
| `cam_bracket` | Ø48 hub disc + 2 cheeks + camera pocket ~150 × 40 | ~2 h, plate-down | `TILT_FIXED_DEG`, CAM_W/H/D, and hole positions from T0. **The cheeks are the deliberate weak link** (2 perimeters, 20 % infill). **Print 1 spare** |

**On the robot: 3 printed parts, ~5 h.** Rev2.1 was 10 parts and 17–19 h.

### Option C (upgrade): added only when it is approved
| Item | Qty | $ |
|---|---|---|
| DFRobot **SER0044** (270°, 15 kg·cm, metal gear, analog feedback) with Ø20 metal disc horn. Same-body alternatives: SER0038 $14.90, or a team-owned 270° 25T DS3218-class servo at $0 | 1 | **15.90** |
| 22 AWG silicone twisted pair (+5V_SERVO / SERVO_RTN), tray J12 → head perfboard, about 1.7 m | 1 | team stock. **Install it with the D build** (§5), so the upgrade needs no harness work |
| 2-way 5.08 mm screw terminal + 3-pin servo header + 1000 µF/10 V + 100 nF on the head perfboard | 1 | team stock. The pads are laid out in D and populated in C |

**Removed from the head and returned to team stock as spares:** pan NEMA17, TMC2209 #3, MG90S tilt servo, GT2 20T pulley, 200 mm closed belt, 3× 608, 5× alu spacers, 3× M5×80, Pololu #1404 switch, and all 8 rev2.1 head prints.

---

## 4. Geometry (global frame, mm). This is the contract for `head.py`

- **Conventions (fixes the conflict in spec.py):** pan 0 = optical axis along **+X** (shelf and arm side). Positive pan is **CCW about +Z**, so +90° looks along +Y (the drive direction). For option C, the servo centre pulse (≈ 1.5 ms, measured on day 0) = pan 0, and the ±135° mechanical range leaves the unreachable 90° wedge at **−X** (outboard left). Under D, pan is a fixed 0. **Set `pan_deg = 0.0` in all three poses.** `POSE_HIGH_REACH` currently has `pan_deg = 90`, which is wrong and would mis-point the URDF/TF.
- **Pan axis: HEAD_PAN_AXIS_XY = (−165, −85)**, 25 mm +Y from the mast axis (−165, −110). D keeps this axis so that C is a true drop-in. It also keeps the servo/boss body (y −95…−75) clear of the two mast-top M5 heads (y ≤ −105.75), so both M5s take a straight 4 mm L-key with the head fully assembled.
- **Mast interface: unchanged.** 2× M5 into the 2040 top bores, top face z 1110.
- **Cradle:** footprint x (−186, −124), y (−122, −64), z 1110 … ≈ 1152. Pad 8 mm thick over the whole 40×20 mast top. The servo/boss pocket is a **snug fit on the body walls (40.4 × 20.4, 0.2 mm/side)**, so lateral load goes through the case walls into the cradle and not through the two tab ears. Tab shelf printed flat. Tab holes at x −179.75 / −130.25, y −90 / −80. Long axis along X, shaft 10 mm from the body's −X end.
- **Hub height:** horn top = boss top ≈ z 1166.5 (**measure the real servo's tab-to-horn-top height on day 0** and set the boss height to match). Bracket hub disc **Ø48 × 6**, z 1166.5 … 1172.5.
- **Stop ring (replaces rev A's three feeler-set pads):** one continuous ring of ~300° (the gap is at −X, where the cable P-clip sits), r 20…22 mm, printed into the cradle. Its top is **0.5 mm nominal** below the hub disc underside. This gap is **set by geometry, not adjusted.** At T1 a feeler is used only as a go/no-go check (accept 0.2–0.8 mm). Below 0.2 mm, sand the ring top. Above 0.8 mm, add one layer of 0.25 mm UHMW/PTFE tape. In D the boss is rigid and the ring only adds margin. In C it lands any side hit, from any direction, after ≈ 1.4° of stage tilt.
- **Camera:** optical centre ≈ (−120, −85, 1215) at pan 0, with the lens ≥ 45 mm ahead of the pan axis along the view direction, so the cradle and hub stay out of the image down to −72°. Camera top ≤ z 1255 (envelope z ≤ 1300 ✓). Swept radius ≤ 90 mm about the pan axis, which stays inside HEAD_ENVELOPE r 130 about the mast axis ✓.
- **Camera mount: bolted and registered. No hook-and-loop.** The pocket has a locating lip on two edges (rear and −Y end). A printed clamp bar is held by 2× M3×20 through-bolts with nylocs, with a 2 mm foam pad behind the module. If T0 finds mounting holes, use them with M2.5/M3 through-bolts and nuts, and keep the lip. **The bracket is designed only after T0 measures the module.** No placeholder print.
- **AMG8833 (if kept):** on the cradle's +Y face, optical axis along +Y, **+10° up**, at z ≈ 1135. Its 60° FOV then spans about −20° … +40°, which sees torsos at 1–7 m in the drive direction. It is static in both D and C, and its 4-wire lead runs straight down the ribbon.
- **Twist loop (C only):** only the camera USB crosses the joint. Use a thin flexible cable formed as a **U-loop that bends rather than twists**, going around the servo side, with ≥ 150 mm free length between a P-clip on the bracket hub side and a P-clip on the cradle −X face. Chamfer or round the cradle corners and the ring ends, and keep the M5 heads under the hub, so the loop cannot snag at ±130°.
- **Mass:** D ≈ 0.28 kg, C ≈ 0.35 kg. CG ≈ (−155, −86, 1180).

### Loads and safety factors
| Load path | Load | Capacity | SF / status |
|---|---|---|---|
| Mast-top joint, 2 g bump (0.35 kg × 19.6 m/s² × 70 mm) | 0.48 N·m | 2× M5 at 3 N·m ≈ 3 kN preload × 20 mm ≈ 60 N·m to gapping | > 100 |
| D: 50 N shove at the camera top (lever ≈ 85 mm above the hub) | 4.3 N·m on 3× M3 at r 7 + spigot | 3× M3 ≈ 3 × 2 kN clamp; the ring catches tilt beyond 0.5 mm | The bracket cheeks yield first (intended fuse, 2 h spare). Proven by T5 |
| C: pan holding (cable drag 0.02–0.05 N·m + yaw accel) | ≤ 0.055 N·m | ~1.2 N·m at 5 V | ≥ 20 |
| C: same 50 N shove | 4.3 N·m | **Not calculated.** The servo output bearings carry the load until the play (~0.5°) and elastic tilt reach 1.4°, then the ring carries it | Unproven. T5 is the proof. The cheeks remain the fuse, so a failure costs a bracket print, not the servo |
| C: servo supply at stall | measured on day 0 (assume up to 2.5 A) | 22 AWG pair: loop ≈ 0.17 Ω → 0.43 V at 2.5 A; DFR1015 5 A | F6 rule in §5 |

---

## 5. Electrical, firmware, software (for the elec, firmware and ROS builders)

**D (baseline)**
- **J6 / head ribbon (MAST-16 pinout unchanged):** 1–4 NC (formerly pan phases). 5–8 NC (servo power no longer uses the ribbon). 9 `PWM_PAN`: wired, but unused in D. 10–14 AMG (10–11 GND, 12 SCL, 13 3V3, 14 SDA). **15↔16 bridged on the head perfboard**, so an unplugged or broken ribbon still reads as a ladder fault.
- **GPIO16:** reserved as `PWM_PAN` (LEDC ch5, 50 Hz, 16-bit, 1k series). In D, firmware leaves it as an input/hi-Z. **GPIO0:** unconnected, which removes the boot-strap caveat. **GPIO15:** spare. It is MTDO, a strapping pin that only affects boot-log output, so it must never be pulled hard low. **TMC2209 #3:** freed. The drop order no longer contains a head item.
- **Install the C power pair now:** 22 AWG silicone twisted pair from the J12 servo-rail screw terminal (after F6) up the +Y mast spine, routed beside the camera USB, to a 2-way screw terminal on the head perfboard. Strain-relieve it with a P-clip at each end. **Servo return (SERVO_RTN) is never joined to the AMG/sensor GND at the head.** The two grounds meet only at the tray star point.
- Firmware: delete the pan stepper, pan homing and tilt servo code. The HELLO capability bit `head_pan = 0` (contract 2.2 in decision_interfaces.md).
- ROS/URDF: `head_pan_joint` is a **fixed** joint at 0. Tilt is fixed at `TILT_FIXED_DEG`. `head_camera_link` origin ≈ (−0.120, −0.085, 1.215) m, a placeholder until T0. Calibrate the extrinsic once against a chassis AprilTag.

**C (upgrade), additionally**
- Populate the head perfboard: servo header, screw terminal for the pair, 1000 µF/10 V + 100 nF across the servo supply at the header. PWM comes from J6 pin 9.
- **Optional, never required: `PAN_FB`.** The SER0044 feedback wire goes to J6 pin 10 (AMG GND then uses pin 11 only) and to GPIO15 (ADC2_CH3, usable because Wi-Fi is off) through a 1k/1 µF RC. A swapped J5 cable would put only GND on this pin, which is safe. If it is not wired, nothing depends on it.
- Firmware: servo target, soft clamp ±130°, slew limit 120°/s. **Power-up/re-arm:** a hobby servo snaps to its setpoint when power returns. If `PAN_FB` is wired, read it at arm time and slew from the measured angle. Otherwise command the last setpoint and **flag frames invalid for 0.5 s after arm**. Never detach PWM while armed. HELLO bit `head_pan = 1`. URDF `head_pan_joint` becomes revolute, ±2.27 rad.
- **F6 rule:** measure the SER0044 stall current at 5 V on day 0 (gripper servo, bench supply). Then F6 ≥ 1.25 × (gripper stall + pan stall), and ≤ 5 A (DFR1015 limit). If the two stalls sum to more than 4 A, the pan servo gets a firmware current limit: stall detection through PAN_FB, or a 2 s timeout on any unreached setpoint.

**Precision does not depend on the head (D and C)**
- Put **one AprilTag (tag36h11, as large as the gripper top allows, ≥ 40 mm, aim for 60 mm)** on the gripper, facing up and back toward the camera, visible at the grasp poses. Compute the item pose **relative to the gripper tag in the same image**. Head pointing error, servo backlash, mast flex and extrinsic drift then cancel.
- **Rule: manipulation only at pan 0.** Other pan angles (C) are for looking only, so no per-angle extrinsic calibration is needed.
- Use shelf and aisle tags of **60–80 mm** (a 40 mm tag at 0.85 m is about 16 px at ~6 px/deg, which is marginal).
- **Depth:** measure the stereo baseline at T0. If it is only a few centimetres, stereo depth at 0.85 m is centimetre-level at best. In that case plan on tag or known-size pose for coarse positioning, and on the gripper VL53L5CX ToF for the final approach.

---

## 6. BOM and budget

| | BOM | vs $500 cap |
|---|---|---|
| Today (parts.json, after the lead screw) | $505.37 | **+$5.37. Not caused by the head**, but it must be closed by the team |
| **Head option D (decided)** | $505.37 (+$0) | +$5.37 |
| Head option C with SER0044 | $521.27 | +$21.27. **Not approved: do not order** |
| Option C with a team-owned 270° 25T servo | $505.37 | +$5.37. Allowed whenever a use case exists |

**The head decision does not need any budget cut.** For the team (not decided here): the $44.95 AMG8833 is the largest discretionary head-area item. Its value over lidar leg detection plus the camera is modest. Dropping it brings the BOM to **$460.42**, which closes the existing $5.37 overrun and also makes room for C ($476.32). It also takes I2C off the 1.6 m head ribbon. If the team keeps the AMG, pan waits for another cut or a team-owned servo.

---

## 7. Risks
| # | Risk | L×I | Mitigation |
|---|---|---|---|
| R1 | Measured VFOV is smaller than assumed, so the band does not fit | 2×3 | T0 before any print; the tilt selection rule in §1 |
| R2 | Camera bumped, extrinsic shifts | 3×2 | Bolted clamp with locating lip; grasp computed relative to the gripper tag, so an extrinsic shift does not affect grasp accuracy |
| R3 | Hard shove on the camera | 2×2 | 2× M5 joint SF > 100; the stop ring takes tilt; the cheeks are the fuse (spare printed) |
| R4 | Arm redesign moves the TCP outside the band | 2×2 | Re-run the view check after the arm decision (change request 7). The bracket is a 2 h reprint |
| R5 | (C) Servo back-driven or stalled | 2×3 | Metal gears, stop ring, cheek fuse, F6 rule, slew limit. The spare is shared with the gripper |
| R6 | (C) USB fatigue or snag in the loop | 2×3 | Thin cable, U-loop, chamfered edges, T2 with the real 2 m run |
| R7 | (C) Horn screws fret loose | 2×2 | Day-0 horn check (§8 T0). Paint marks. Clamping-type 25T aluminium horn if T5c fails |

---

## 8. Bench tests (head module alone, on a 100 mm 2040 offcut with 2 tapped M5 bores)

- **T0 (day 0, before printing anything).** Mount the real camera on a tripod at z ≈ 1.2 m and −40°, next to a mock shelf (boards at z 350/850, front edge 0.54 m away). Place marks at the STOW and grasp TCP positions, a 250 mm-tall item at the back of the top board (0.84 m away), and a 60 mm tag36h11 at 0.85 m. **Measure:** HFOV and **VFOV** separately (horizontal and vertical edges of a known board, not the datasheet diagonal), resolution, px/deg at the image centre, the stereo baseline, module dimensions, mounting holes and mass. **Pass:** every *required* row of §1 is in frame and the tag is detected. Then apply the tilt rule and print. **Servo (only if C is planned):** measure the 0° and ±135° pulse widths, the stall current at 5 V, the tab-to-horn-top height and the shaft offset, and whether the horn's M3 holes are tapped. If they are tapped, the 3× M3 go through the hub into the metal threads with medium threadlocker and washers under ≥ 6 mm of solid plastic (5+ perimeters), and no nylocs are needed.
- **T1 Fit.** Cradle on the offcut with M5×20 at 3 N·m. Boss (or servo) with 4× M3, bracket with 3× M3. **Go/no-go:** hub-to-ring gap 0.2–0.8 mm everywhere around the ring (fix by sanding or one tape layer, never by adjusting). Both M5s come out with a straight 4 mm L-key with the head fully assembled. The camera cannot be moved by hand in its clamp.
- **T2 (C only) Twist life.** 500 sweeps −130 → +130° at 120°/s with the camera streaming over **the real 2 m cable run to the laptop**. **Pass:** zero USB disconnects (`dmesg` clean), no chafe, **no snag, the loop never enters the image**, servo case < 50 °C, idle servo current < 0.3 A.
- **T3 (C only) Repeatability.** AprilTag at 1 m, approach 0° and ±90° 20× each from both directions. **Pass:** std ≤ 0.5°, hysteresis ≤ 1.0°, jitter at rest ≤ 1 px RMS.
- **T4 (C only) Holding.** 6 N tangential at 50 mm (0.3 N·m). **Pass:** ≤ 2° deflection, returns within 0.5° on release.
- **T5 Abuse.** (a) Push 50 N sideways at the camera top, 10× in each of 4 directions (D: once; C: powered and unpowered). **Pass:** the hub lands on the ring; no cracks or whitening on the cradle or boss/servo; afterwards the camera points within 0.5° of before (measured on a wall tag). Cheek failure at > 50 N is acceptable: replace with the spare. (b, C only) Power off, back-drive ±45° by hand 10×. **Pass:** no gear skip or noise change. (c, C only) Step 0 → +130° at full speed 20×. **Pass:** paint marks intact, no slip on the horn.
- **T6 (C only) E-stop.** E-stop mid-sweep, nudge the head 20°, re-arm. **Pass:** returns to setpoint with < 5° overshoot, frames are flagged invalid for 0.5 s, the ESP32 does not reset.
- **T7 On robot.** At the STOW and grasp poses, the gripper tag and the TCP are in the image at pan 0. The AMG (if fitted) sees a person at 2 m in front. (C: sweep ±130° at z_arm 1000 with no clash with the mast, arm or e-stop bracket.)

---

## change_requests
1. **spec.py (integrator):** `HEAD_OPTION = "D"  # fixed head; "C" = SER0044 pan drop-in, same cradle`. `HEAD_PAN_AXIS_XY = (-165.0, -85.0)`. Pan convention comment: "pan 0 = optical axis +X, +CCW about +Z, servo centre pulse = 0, unreachable wedge at -X". `PAN_RANGE_DEG = (0.0, 0.0) if HEAD_OPTION == "D" else (-130.0, 130.0)`. Replace `TILT_RANGE_DEG` with `TILT_FIXED_DEG = -40.0` (final value from T0). **Set `pan_deg=0.0` in all 3 poses** (fixes `POSE_HIGH_REACH`), and remove `tilt_deg` from the poses or set it to TILT_FIXED_DEG. `MASS_EST['head'] = 0.35`. HEAD_ENVELOPE unchanged. SIMPLEST-MECHANISM block: "HEAD (decided): fixed head (D), −40° fixed tilt, no actuators; SER0044 direct pan (C) is a drop-in upgrade only with a use case + approved budget."
2. **head.py owner:** `make_fixed_head()` is the **primary** build (`head_cradle` + `dummy_boss` + `cam_bracket`), and `make_pan_head()` swaps the boss for the SER0044 (C). Per §4: snug 0.2 mm/side pocket, continuous 300° stop ring at r 20–22 with a 0.5 mm geometric gap, Ø48 hub, boss with the horn pattern + Ø6 spigot + side-entry nut slots, camera pocket with a two-edge lip + bolted clamp bar (no straps), cheeks as the weak link, AMG face on the cradle +Y at +10°, chamfered edges. Design the camera pocket only after the T0 dimensions.
3. **Electrical (`pinmap.json`, `wiring_table.csv`, `electrical_design.md`):** GPIO16 → `PWM_PAN` (reserved; hi-Z in D), removed from the drop order. GPIO0 → NC. GPIO15 → spare (optional `PAN_FB` in C via J6 pin 10, 1k/1 µF; AMG GND then on pin 11 only). TMC#3 freed; J6 1–4 NC; J6 5–8 NC. **New: a 22 AWG twisted pair J12 → head perfboard screw terminal (+5V_SERVO/SERVO_RTN), not joined to sensor GND at the head.** Bridge J6 15↔16 at the head. Move the AMG8833 to the static cradle, facing +Y. The head cap (1000 µF + 100 nF) is fitted only in C. Replace the assumed 1.17 A servo stall with the day-0 measured value and apply the F6 rule from §5. Remove the MG90S from the servo-rail budget.
4. **Firmware:** delete the pan stepper, homing and tilt servo. Add a HELLO `head_pan` capability bit. For C: servo pan with soft clamp ±130°, slew 120°/s, re-arm-from-feedback or 0.5 s image-invalid, optional PAN_FB stall check.
5. **BOM (`sheet/parts.json`):** **no change for the head** (do not add the SER0044). Update the "team already owns" note: the head-pan NEMA17, MG90S tilt servo and TMC#3 are now spares. **Team decision needed (separate from the head):** close the existing $5.37 overrun. Candidate: drop the $44.95 AMG8833 (→ $460.42), which would also leave room for C later.
6. **Arm/gripper owner:** provide a flat, upward/back-facing pad on the gripper for one tag36h11, ≥ 40 mm (60 mm preferred), visible from (−120, −85, 1215) at the grasp poses.
7. **Integration:** after the arm decision, re-run (a) the view-band and occlusion check from the camera at (−120, −85, 1215), tilt −40°, against the new TCP poses, the gripper tag pad and the §1 targets; (b) the tip check with the head at 0.35 kg, CG (−155, −86, 1180).
8. **Mast:** no interface change (2× M5 top bores, z 1110). Keep x (−190, −120), y (−125, −60), z 1105…1110 free. Route the 22 AWG servo pair and the camera USB together up the +Y spine, under the cradle's +Y overhang (z < 1110).
9. **ROS/URDF:** in D, `head_pan_joint` is fixed at 0 and the tilt is fixed at TILT_FIXED_DEG. In C, revolute ±2.27 rad about +Z at (−0.165, −0.085, ~1.167). Grasp pose computed relative to the gripper tag; manipulation only at pan 0.

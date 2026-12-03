# >>> TEAM OVERRIDE #2 2026-11-22: add a 180° ELBOW YAW between the sliding carriage and a ~130 mm FOREARM carrying the gripper — see spec.py ELBOW (supersedes the earlier wrist idea) <<<

# >>> TEAM OVERRIDE 2026-11-21 (supersedes the spine length below) <<<
- **Arm as long as possible:** use the **UNCUT 500 mm 2020 bar as the spine** (x -120..380) -> reach ~339 mm, TCP max x ~599
  (was 465 mm spine, reach 304, TCP 564). Team confirms it has enough V-wheels (stock gate in section 0 still applies).
- The larger in-place turn radius (~414 mm) is handled in SOFTWARE, not hardware: Nav2/mission rule "never rotate in place
  within 450 mm of a shelf face — back straight out first, then turn" (add to the docking/undocking behaviour and to the
  footprint/turn-radius check in Nav2 params). The docking standoff stays 405 +- 15.
- Re-check with the longer spine: carriage moment and V-wheel loads (LOAD_REQ), tip margin at HIGH_REACH with 0.5 kg,
  belt force, and that the retracted gripper still drops over the basket.
- Team sign-off on the other items in section 11: Z_ARM_MAX 1000 -> 975 accepted; lift crash SF handled by planner rule +
  reduced lift current accepted for now (robustness review to look for a hardware fix).

# Decision: ARM + REACH (rev3, FINAL)

**Date:** 2026-11-21. **Status: final for CAD, electronics and software,** subject to the day-0 stock gate (section 0) and to the team sign-off of REACH_MAX 330 -> 304 (section 11).
**Scope:** arm stage, reach drive and gripper.
**Inputs:** spec.py (all decision blocks), arm.py rev2b, arm_report.json, integration_report.md, fmea_arm_gripper.json, advice_records.json, decision_lift.md, decision_head.md, elec/pinmap.json, elec/wiring_table.csv, sheet/parts.json, and the guide review of rev3 (approved with conditions; every condition is closed below).
**Method:** hand calculations only. No CAD was regenerated and nothing was simulated. Numbers marked *est.* are estimates that a bench test confirms.

## 0. Day-0 stock gate (do this before printing ANY arm part)

The BOM owner counts and measures the following, and writes the result in parts.json notes.

| Item | Needed by the arm | Total needed (lift + arm + spares) |
|---|---|---|
| V-wheels, all the same type (solid V preferred, mini V acceptable) | 4 | **10** (4 lift, 4 arm, 2 spare) |
| Eccentric spacers | 2 | **3** (2 + 1 spare) on the arm, plus whatever the lift uses |
| Plain 6 mm aluminium spacers (5 mm bore) | 2 under the wheels + 4 as compression sleeves | **6** |
| 20T GT2 pulley, 5 mm bore | 1 | 1 |
| Toothless idler (5 mm bore, 6 mm belt) | 1 | 1 |
| GT2 6 mm belt | 0.9 m | 0.9 m |
| Spare aluminium V-wheel gantry plate with a wheel span of 120 mm or more | 0 or 1 | - |
| Roll-in or hammer M5 T-nuts for 2020 | 4 preferred | - |

Decide from the count:
- **Gantry plate available:** use it as the wheel carrier and print only the thin adapter (section 4, "wheel carrier"). This is the preferred build.
- **No gantry plate:** print the PETG wheel plate to section 4.
- **Fewer than 10 V-wheels or fewer than 3 eccentric spacers:** go straight to **option G** (printed slide shoes on the same spine-over geometry). Do not buy wheels on the over-cap BOM unless the $14 GT2 kit line is dropped first (section 7).
- **Wheel type:** set `WHEEL_TYPE`, `WHEEL_AXLE_DZ` (39.4 mm across the 20 mm rail for solid V; re-measure for mini V) and `WHEEL_SPAN_S` (120) as parameters in arm.py before printing.
- Print the eccentric-hole coupon (0.4 h) first and check the eccentric spacer stem fit.

## 1. Decision

Use **one telescoping stage with a fixed spine above the gripper ("spine-over"), riding on 4 team-owned V-wheels, driven by a GT2 belt.** The gripper is a **single-acting jaw:** the SER0044 drives one TPU fin-ray finger directly against a fixed TPU fin-ray finger. There are no gears.

| | rev2b (now) | **rev3 (decided)** |
|---|---|---|
| Fixed member | 2020 x 325 at the TCP plane, ends behind the gripper (x 205) | **2020 x 465 spine, centre z_arm+88, x -120..345, passes over the retracted gripper** |
| Moving member | 2020 x 300 on 2 printed carriers + 4 PETG slide shoes + shims | **2020 x 215 keyed and bolted under 1 wheel carrier with 4 V-wheels (loaded pair concentric, other pair eccentric)** |
| Reach (software / hard) | 163 / 166 mm, TCP max x 423 | **304 / 307 mm, TCP max x 564** |
| Drive | GT2 20T, belt force needed up to 21 N untaped (shoe friction) | **GT2 20T, 3.1 N needed, belt force capped at 8 N** |
| Gripper | 2 fingers coupled by printed m2 gear sectors, max object 39-49 mm | **1 driven + 1 fixed finger, no gears, opening >= 100 mm (target 110)** |
| Purchases | UHMW tape (~$10) recommended by FMEA AG-02 | **none: BOM delta $0.00** |

**Reach against the requirement.** TCP 564 meets TCP >= 560, but only by 4 mm. The real margin comes from where the robot parks: **the nominal docking standoff puts the shelf face at x = 405 +- 15** (section 10, nav). At 405 the grasp centre (20 mm ahead of the TCP) reaches **179 mm behind the face**. At the worst case of 420 it still reaches **164 mm**, against the 150 mm requirement. **The spine is not lengthened:** an uncut 500 mm bar gives about 339 mm of reach, but its 414 mm turn radius would hit a shelf at 420.

## 2. Why: the governing constraint

A single telescoping stage needs a collapsed length of at least stroke + bearing overlap, which is about 300 + 145 = **445 mm**.
- **Space behind the gripper:** only **330 mm** (carriage face x -125 to the gripper rear x ~205).
- **Why rev2b stopped at 163 mm:** its fixed rail lies in the TCP plane, so it cannot pass the gripper.
- **The remaining options:** to reach 300 mm, one of these must happen:
  - a member passes over or beside the gripper;
  - a tail sticks out behind the mast;
  - a second stage is added (cascade);
  - the robot parks closer.
- **Why over the gripper:** above the gripper is the only place a longer fixed member does not block either of these:
  - the basket drop (the item falls straight down from the open fingers);
  - the shelf boards (nothing hangs below the finger plane).
- **What it costs:** the spine sticks out **47 mm** past the retracted fingertips (x 355 vs x 308), and the arm grows to z_arm+120, which lowers the top of lift travel to z_arm 975 (section 4).
- **What it gains:** one stage, one belt, 4 wheels and no new purchase.

## 3. Candidates considered

| # | Option | Reach | Cost | Unique parts / motors | Verdict |
|---|---|---|---|---|---|
| A | **Spine-over single stage on V-wheels + GT2 belt (chosen)** | 304 mm | $0 | spine, bar, 1 wheel carrier, 4 wheels / 1 stepper | **Simplest option that meets 560** |
| A' | Option A with an uncut 500 mm spine | ~339 | $0 | same | Rejected: 414 mm turn radius against a shelf at 420; it also uses the bar that the base needs. |
| B | Park closer (keep rev2b at 163 mm, or V-wheels ~185 mm) | 163-185 | $0 | unchanged | Rejected: fails the team's TCP >= 560 rule. Every pick would depend on docking to within 50-90 mm of the shelf face (+-20 mm), so the risk moves into software. The robot cannot spin in place there. **Kept as the degraded fallback mode.** |
| C | Tail-through: fixed wheel block, 440-470 mm bar slides through it with its tail past the mast | 300 | $0 | 1 block, 4 wheels | Rejected: needs an ARM_Y change. The tail passes the lift carriage, lead-screw nut and mast hardware, and sticks out 45-75 mm on the robot's left at retract. |
| D | 2-stage cascade (Stretch-style), 2020 + V-wheels + 2:1 belt | 330 | +$22 (no third ~300 mm bar in stock) | 3 bars, 8 wheels, 2 extra idlers | Rejected: double the parts and twice the play and stacking error. |
| E | 12" full-extension ball-bearing drawer slides (pair) | 305 | +$12-20 on an over-budget BOM | 2 slides | Rejected: adds +0.9 kg at arm height. Still needs the spine-over trick. The lever-disconnect latch can release. |
| F | Option A with the team's T8 lead screw (8 mm lead) instead of the belt | ~270 | $0 | coupler, screw, nut | Rejected: the motor must sit coaxially behind the screw, which leaves only ~270 mm of nut travel. The screw gives about 3x the force per motor torque (26 N vs 8 N at 0.05 N·m), so the low force cap needed for tip and crash safety becomes unreliable. Nut drag also varies. |
| G | Option A with printed slide shoes instead of wheels | 304 | +$10 tape | 4 shoes, 2 carriers, shims | Rejected as primary: shoe friction 0.12-0.30 (up to 21 N untaped) forces a 25 N cap above the 14-16 N rock threshold, and shoes need shims and wear. **Fallback only if the day-0 gate fails:** the geometry is identical. |

**Gripper.** Three ways to couple the fingers were considered:
- **Symmetric gear sectors** (rev2b): load-bearing printed gears, which the directive rules out. They also carry mesh and sector run-out risk (FMEA AG-14/15/16) and a gear pinch point (AG-26).
- **Crossed 4-bar:** more pins and a nonlinear motion.
- **Single-acting jaw (chosen):** one moving part, so AG-14/15/16 disappear and AG-26 shrinks to a finger pinch.

## 4. Layout and key dimensions

All values are in mm, in the spec frame. Z values are relative to z_arm (the TCP plane). r = reach.

| Item | Value |
|---|---|
| Spine | 2020 x **465**; x -120..345, y -120..-100, z +78..+98 (centre +88). Fixed to the stage bracket. |
| Moving bar | 2020 x **215**; x (-21..194)+r, y -120..-100, z +30..+50. 59 mm overlap with the carrier. **2x M5 T-nuts 45 mm apart** (roll-in or hammer nuts preferred over drop-ins) **plus a positive key:** a 3 mm printed ledge under the bar's bottom face and a rib that engages the bar's +Y slot, so the moment goes in bearing, not friction. |
| Wheel carrier, preferred | Team aluminium gantry plate (wheel span 120 mm or more) + a printed PETG adapter that carries the bar key, belt clamp, ribbon bridge and home striker. |
| Wheel carrier, printed | 150 x 86 PETG plate, printed flat, **12 mm thick at the four axle bosses** (8 mm web elsewhere), **100 % infill or at least 6 perimeters at the bosses**. x (-112..38)+r, z +30..+116, y -99..-91 (base face; bosses stand 4 mm proud on the +Y side). Carries the wheels, the moving bar, the belt clamp, the ribbon bridge and the home striker. |
| V-wheels | **4 running** (+2 spare in the stock gate). Axles at x (-100, +20)+r (**span S = 120**), z +88 +- 19.7. **Concentric (plain 6 mm spacers) on the two loaded wheels: front-top and rear-bottom.** **Eccentric spacers on front-bottom and rear-top.** A loose eccentric therefore cannot change TCP droop. M5x30 button-head axles, fender washer under each head, nyloc. |
| Axle clamping (printed carrier) | **Concentric wheels:** a 12 mm metal compression sleeve (2 stacked plain 6 mm spacers) in a 10.2 mm bore through the boss, so the bolt preload is metal-to-metal and the PETG carries only radial bearing load. Torque 4 N·m. **Eccentric wheels:** the hex flange bears on the PETG with a fender washer under the head; torque **2 N·m** (not more: PETG creeps), re-torque once after 24 h, paint-mark. Each eccentric hex is held by a **printed anti-rotation fork pinned with one M3**, so it cannot turn even if the clamp relaxes. |
| Wheel engagement at the hard stop | Front axle at x 327: 18 mm inside the spine end. The carrier, not a wheel, hits the stop. |
| Stroke | Hard stops r = -3 (carrier on a 3 mm TPU pad at the flange) and r = 307 (carrier on a TPU pad on the end cap). Software range 0..304. |
| TCP | x 260 + r: **260 (over the basket) to 564**. Fingertips at ~612. The practical grasp centre is ~20 mm ahead of the TCP. |
| Height above TCP | Wheel tops reach **+120**. Everything else (carrier top, ribbon bridge, belt clamp) stays at **+116 or below**. This sets the lift limit: the head cradle bottom is at z 1110, so **the arm meets the head at z_arm ~990.** **Lift soft limit 975, hard stop 985 or lower** (change request, section 10). |
| Belt | GT2 6 mm, +Y side, plane y -86..-80, outboard of the carrier. 20T pulley at x -97. **Toothless idler on a fixed axle at x 300 on the end cap (no slot, no jack screw).** Loop ~0.84 m, ~0.9 m with clamp tails. **Tension is set at the belt clamp:** the tail is pulled through a toothed clamp on the carrier's outer face at x (-45..-23)+r, lower run, and locked with 2x M3. Only light tension is needed at an 8 N cap. |
| Motor | MT-1704HS168A on the stage bracket: x -118..-76, y -76..-36 (shaft along -Y), z +67..+109. It never moves with reach. |
| Stage bracket (printed PETG) | Carriage flange on the unchanged 4x M3 40x60 pattern, **M3 through-bolts into captive hex nuts in the carriage** (no threads in plastic). **Two gussets** run from the flange to the spine cheek, because the spine sits 48 mm above the top bolt row. A -Y cheek grips the spine with 2x M5 T-nuts in the -Y slot, 70 mm apart, plus an axial M5 into the spine's tapped centre bore. Also carries the +Y motor arm, the rear TPU pad and the home switch. |
| End cap (printed) | x 345..355. M5 into the spine's tapped centre bore plus 1 T-nut. Carries the +Y front-stop wing with its TPU pad, the fixed idler axle (x 300, y -78..-68) and a belt guard. **A TPU bumper nose (R10 or more) snaps over the end cap**, adding no more than 5 mm in x (spine tip x 360 max). |
| Ribbon | 10-way 1.27 mm rolling loop on the **-Y side**. The fixed floor (2 printed strips) sits in the spine's -Y slot at z +86, x -40..300. The moving tray hangs from a bridge off the carrier top (bridge top <= +116). Loop R10, ribbon >= 330 mm, 2x5 IDC at both ends. **The ribbon is glued or cable-tied to both anchors behind a strain-relief bar**, so no load reaches the IDC. |
| Gripper | Pivot of the driven finger at x 232+r. The SER0044 is inverted above the finger plane (body z +12..+53) and drives the +Y finger directly through its aluminium horn. The fixed finger's inner face is at y -135. Fingers sit at z -10..+10; the lowest point is z -13 (M3 shoulder support pin under the driven root). VL53L5CX in the palm (VL53L4CD fallback). See section 5 for the jaw requirement. |
| Arm envelope | x -125..360, y -150..-15 (finger open), z -13..+120. Motor box x -118..-76, y -76..-36, z +67..+109. |
| Mass | Fixed 0.72 kg, moving 0.50 kg (thicker bosses, sleeves, forks), **arm 1.22 kg** (rev2b 1.11) |

### Cut plan: 2020, 4 x 500 mm (the only bought 2020)

Kerf is taken as 2 mm. **No 2020 is spare after these cuts. Cut the 465 spine first.** A mis-cut costs a $22 4-pack.

| Bar | Pieces | Scrap |
|---|---|---|
| 1 | base end rail 310, base member B 188 | 0 |
| 2 | base end rail 310, base member C 110, mast stub 53 | ~21 |
| 3 | **arm spine 465** | ~33 |
| 4 | base member A 190, mast brace 85.2, **arm moving bar 215** | ~4 |

The base and mast lengths are unchanged; only which bar each one comes from changes.

## 5. Key numbers

Moving masses: bar 0.150 kg, carrier 0.105 kg, wheels 0.048 kg, gripper 0.167 kg, payload 0.5 kg at the TCP. Spine: 2020, I = 6.9e3 mm^4, E = 69 GPa. Stability uses the integration HIGH_REACH mass model with the arm group and payload replaced.

### 5.1 Normal operation

**Wheel loads** (independent of reach, because the stations move with the load):
- Empty: front-top 7.0 N, rear-bottom 2.3 N.
- **With 0.5 kg: front-top 21.8 N, rear-bottom 12.1 N.**
- **This is SF 1.4 on the 30 N per-wheel creep guideline (LOAD_REQ), not SF 3.** It is acceptable because loads are held only for seconds and the wheels are cheap swappable wear parts. Do not park the arm extended with a payload.

**Moment at the lift carriage, full reach:** 3.3 N·m empty and **6.7 N·m with payload**, against the LOAD_REQ budget of 7.5. Arm plus payload is **1.72 kg** for lead-screw sizing.

**Spine stress:** about 6.1 N·m at the root, sigma about 8.8 MPa against roughly 145 MPa for 6063-T5: **SF about 16**.

**Bar-to-carrier joint:** 1.5 N·m in normal use, carried by the ledge key in bearing; the T-nuts only hold the bar against the key.

**TCP droop (arm share), full reach with 0.5 kg.**

| Source | Droop (mm) |
|---|---|
| Spine | 0.9 |
| Spine slope over the 244 mm lever | 0.8 |
| Moving bar | <0.1 |
| Wheel slack (concentric loaded pair) | 0.15 |
| Stage bracket, gusseted (*est.*, not calculated: **measured in BT-1, budget 2.0**) | 1-2 |
| **Arm total** | **about 3.3, limit 4.0 in BT-1** |

The budget is 10 mm in total, including the mast and lift carriage.

**Belt force.**
- Needed: 2.1 N rolling friction (*est.*) + 1.0 N to accelerate at 1 m/s^2 = **3.1 N**.
- **Cap: 8 N** (2.6x what is needed), about 0.051 N·m, about 13 % of the estimated 0.4 N·m holding torque.
- TMC2209 standalone, **Vref about 0.49 V** as a starting point. **Set Vref on each driver with a spring scale on the belt clamp so that stall falls in 6-10 N, then write the Vref value on the driver with a paint pen.** A single standalone setting covers all heights; a height-dependent cap would need UART and is not part of this build.
- **A stepper stall is silent.** Software must not trust the step count: after every extend it confirms position with the palm ToF (distance to the shelf face or item) or with grip feedback, and it re-homes at every stow.

**Speed.** 40 mm per revolution; 100 mm/s at 2.5 rev/s, so the full stroke takes 3.0 s.

**Own-axis crash into a hard stop.**
- At 100 mm/s with payload, kinetic energy is about 5 mJ, and the force is set by the 8 N belt cap.
- A mis-set Vref at full current gives about 70 N. The stops are sized for 210 N (3x). The PETG wing sees about 7.6 MPa, SF about 6. The M5 goes into an aluminium thread.
- The wheels carry no stop load.

**Tip-over at HIGH_REACH** (z_arm 880, r 304, 0.5 kg):
- Robot CG (-3.8, -49.4, 406), 11.92 kg.
- **Load at the TCP to tip** over the rear caster to R wheel edge: **2.88 kg, SF 5.8** on the 0.5 kg payload.
- Push at TCP height to start rocking: **-X 15.8 N**, +X about 16.8 N. The 8 N cap gives about 2x margin. Software adds a ToF stop-before-contact at 15 mm or more.

**In-place turning radius.** 386 mm at the bumper corner (360, -140). With the shelf face at the nominal 405 this clears by 19 mm; at the worst docking tolerance (390) by 4 mm. **Nav rule: spin in place only when the measured shelf face is at x >= 400; otherwise back off first.**

### 5.2 Governing crash: the lift drives the extended arm into a board

decision_lift.md R3/T7: lift stall about 170 N, but the robot starts to tip at about **85 N at the fingertip**. That makes 85 N vertical at the fingertip, up or down, the arm's governing crash case (it is about 4x the arm's own 2 kg proof). Hand check at full reach (fingertip x 612, front axle x 324, lever 288, S 120):

| Element | Load in the 85 N crash | Capacity / check | Margin |
|---|---|---|---|
| Front loaded wheel (front-top for a downward load, front-bottom for upward) | 85 x 408/120 = **289 N** (+22 N payload = 311 N) | Two 625 bearings, static rating ~2 x 340 N (*est.*) | ~2.2. Delrin rim may flat-spot: **wheels are the designed wear part**, inspected after any crash, 2 spares |
| Rear wheel | 204 N | as above | ~3.3 |
| M5 axle stack (8.8 bolt clamped with its spacer and bearing races) | 311 N x 11.5 mm = 3.6 N·m | Clamped aluminium spacer section ~90 mm^3: ~40 MPa | > 5 |
| PETG boss, 12 mm | Radial bearing 311/(5 x 12) = **5.2 MPa** | PETG compressive ~55 MPa (short-term) | ~10 |
| Bar-to-carrier joint | Rear T-nut pull ~85 x 270/52 = **~440 N** (prying about the carrier front edge; ledge key in bearing) | M5 8.8 ~ 9 kN; T-nut in 2020 slot ~1 kN (*est.*, drop-in less) | ~2.3 (prefer roll-in/hammer nuts) |
| Spine root | 85 N x ~0.73 m = 62 N·m peak only if the lift could deliver it; tip-limited to the same 85 N | 2020 elastic limit ~ 100 N·m (*est.*) | ~1.6 on yield, short event |

Conclusions:
- **The design survives one 85 N crash without fracture, but not with SF 3 on every element.** SF 3 is met only by preventing the crash. So the **planner rule is a hard rule, not advice: no Z move while reach > 100 mm within 150 mm of a shelf board** (lift decision section 7, R3), and the lift runs at its reduced current.
- The weakest elements are, in order: Delrin wheel rims (cheap, spare), the T-nuts (roll-in preferred), and the spine/bracket (BT-1b checks for permanent set).
- **If BT-1b cracks or tilts the printed carrier:** use a team aluminium gantry plate, or bolt a 3 x 25 mm aluminium flat strip across the outside of both axle rows (sharing the 4 axle bolts).

### 5.3 Gripper

**Jaw requirement (arm.py owner tunes the finger shape to meet it):**
- **Opening >= 100 mm (target 110) between the fixed finger's inner face (y -135) and the driven finger, everywhere in the item path ahead of x pivot+20.** The driven finger may swing out to y -15; nothing else occupies y > -20 at arm height ahead of x 205. This gives +-17 mm Y tolerance on a 66 mm can.
- **Grip force >= 10 N at the grasp centre** (about 48 mm ahead of the pivot in x). The lever for a Y force is the x distance from the pivot, so the force does not depend on how far the pivot sits in Y.
- Driven finger swing <= 135° of the 270° servo range.
- If 100 mm and 10 N cannot both be met, keep the opening and accept 8 N (SF 2 on 0.5 kg with mu 0.6, before fin-ray wrap).

**Servo torque:** design value 0.9 N·m at 5 V, giving about 19 N stall force at the 48 mm grasp lever.

**Grasp rule (software), default:** centre the item in the open jaw (no width knowledge needed) and close; the driven finger pushes the item onto the fixed finger. The item moves at most (opening - w)/2, about 17 mm for a 66 mm can. **Refinement for tall or tippy items only:** offset the base by (w/2 - 25) mm so the item starts near the fixed finger.

**Grip control: never hold the servo stalled.** Close until the feedback voltage (ADC_GRIP_FB) stops changing (contact), then command contact position + a fixed **3-5 mm over-travel at the finger**. The TPU fin-ray's compliance sets the grip at about 10-12 N, and the servo holds position at well under stall current.
- Slip margin with 10 N: 2.4 for 0.5 kg at mu 0.6, plus fin-ray wrap; 4 or more for typical items of 0.3 kg or less.
- **Hard stops:** printed open and closed stops on the frame take a full stall, 60 N at a 15 mm radius.

**Fingers:** TPU 95A fin-ray, one part number for both fingers, held by shape in a T-slot in the PETG root with one M3 through a clearance hole as a retaining pin; no bolt preload through TPU. The driven root is bolted to the servo's aluminium horn with 4x M3 (threads in metal) and supported below by an M3 shoulder pin. Fallback if TPU prints fail: rigid PETG fingers with grip tape (PETG fin-ray ribs crack across layers).

### 5.4 Interfaces

**Pins:** unchanged. STEP_ARM GPIO4, DIR_ARM GPIO14, shared EN, arm home NC switch on the ADC_HOME ladder (GPIO39), PWM_GRIP GPIO13, ADC_GRIP_FB GPIO36, I2C bus B GPIO18/19 for the ToF. The arm ribbon segment still carries J5 pins 5-14. The servo supply uses 2 conductor pairs of 28 AWG (~2.8 A); with grip control above the servo never sits at stall, but elec confirms the SER0044 stall current against it.

**Head camera sightline.** The camera optical centre is at about (-120, -85, 1215). At HIGH_REACH (z_arm 880, r 304) its line to the TCP passes x 324 at z 997, y -101: it **grazes the front-top wheel** (x 312..336, z 976..1000). This is accepted, because the camera is not needed in the last 100 mm: **software localises the item with the arm at r <= 150, then finishes the reach on the palm ToF.** The head owner checks the line in CAD; if the team wants the camera to see the TCP at full reach, the simplest fix is to shift the camera 40-60 mm in +Y on the cradle (head's choice).

**Print time:** about 28 h on the A1, all PETG except the TPU.

| Part | Hours |
|---|---|
| stage_bracket (with gussets) | 6.0 |
| wheel_plate (12 mm bosses) or gantry adapter (~2.0) | 5.5 |
| gripper_frame | 3.5 |
| end_cap | 2.0 |
| ribbon_floor x2 | 1.5 |
| finger_root x2 | 1.2 |
| ribbon_bridge_tray | 1.0 |
| spare roots and clamp | 1.0 |
| belt_clamp (toothed, tensioning) | 0.5 |
| eccentric forks x2 + spare | 0.3 |
| eccentric-hole coupon | 0.4 |
| TPU pads x2 + bumper nose | 0.6 |
| TPU fin-rays x4 (2 + 2 spares, identical part) | 4.8 |

Every part is 6 h or less.

## 6. Parts

**Bought: already on parts.json, no new line.**
- 2020 4-pack: the spine 465 and the moving bar 215.
- From the GT2 kit (or team OpenBuilds stock): 1x 20T 5 mm-bore pulley, 1x toothless idler, about 0.9 m of 6 mm belt.
- From the corner-bracket kit: about 10 M5 T-nuts with M5x10 button heads.
- SER0044 servo and VL53L5CX ToF (existing lines).

**Team-owned** (all confirmed by the day-0 gate).
- 1x MT-1704HS168A stepper and 1x TMC2209.
- 4 running + 2 spare V-wheels, 2 + 1 eccentric spacers, 6 plain 6 mm spacers (2 under the concentric wheels, 4 as compression sleeves).
- 4x M5x30 button head, 4 nylocs, 4 M5 fender washers.
- 2x M5x16-20 countersunk for the spine and bar centre bores; M3x8/12/16 for printed parts; 2 M3 pins for the eccentric forks.
- 1x Pololu #1404 switch.
- 330 mm of 10-way 1.27 mm ribbon with 2x 2x5 IDC.
- 1x M3 shoulder screw for the driven finger's lower support.
- Optional: 1 spare aluminium gantry plate (preferred wheel carrier); 3 x 25 x 150 mm aluminium flat (fallback stiffener).

**Printed, PETG.** stage_bracket, wheel_plate (or gantry adapter), end_cap, belt_clamp, eccentric forks x2, ribbon_floor x2, ribbon_bridge_tray, gripper_frame, finger_root_driven, finger_root_fixed.

**Printed, TPU 95A.** fin-ray x4 (one part number), 2x stop pads, bumper nose.

**Removed from rev2b:** 2 carriers, 4 shoes, 2 shims, set screws and jam nuts, UHMW tape, the 2 gear sectors, the palm strap's gear guard. **Removed from rev3 draft:** the slotted idler arm and jack screw.

**Material rule.** Structure is PETG, not PLA (PLA creeps under bolt preload and cracks on impact). No threads in plastic anywhere on the arm: every M5 goes into aluminium, a nut or a T-nut; every M3 into a nut, captive nut or the servo horn.

## 7. BOM delta

**$0.00.** The total stays at **$505.37, which is $5.37 over the $500 cap.** This decision does not fix the overrun. Two notes for the BOM owner:
- **Overrun fix:** if the day-0 count shows the team's OpenBuilds kits already have a 20T pulley, an idler and at least 0.9 m of GT2 belt for the arm (and the head needs none), drop the $14 GT2 kit line. The total becomes $491.37.
- **No V-wheel purchase.** If the gate fails, use option G (PETG shoes, about $10 of tape), and only after the GT2 line is dropped.

## 8. Risks

1. **Stock unconfirmed.** Closed by the day-0 gate (section 0); option G is the pre-decided fallback.
2. **Eccentric preload in PETG.** The loaded wheels are concentric with metal compression sleeves; the eccentrics are on the unloaded pair and pinned by forks. A relaxed eccentric gives play, not droop. The daily finger-spin check is a **check**: a free-spinning wheel means re-torque, but the forks stop it drifting further.
3. **Lift-driven crash (section 5.2).** Survivable once but not at SF 3. The planner rule is mandatory; T7 (lift) and BT-1b (arm) are go/no-go gates.
4. **Arm meets head at z_arm ~990.** The lift's hard stop must move to 985 or lower (change request). Until it does, the lift's software max must be 975.
5. **No spare 2020 stock.** Cut the spine first.
6. **The rock margin is only about 2x** (8 N cap vs 15.8 N). Mitigations: ToF stop-before-contact, position check after every extend, re-home at every stow, Vref set by spring scale and written on the driver.
7. **Reach margin is in docking, not metal.** TCP 564 vs 560; the 405 +- 15 docking standoff gives 164-194 mm behind the face. If docking cannot hold +-15, the fallback is option B behaviour (re-approach closer).
8. **The spine tip (x 360) is the outermost rigid point**, 155 mm outside the base at knee-to-hip height. TPU bumper nose; the arm box is always in the Nav2 footprint (the lidar cannot see it); a sideways snag is covered by BT-1's 30 N side pull.
9. **The belt is on the +Y side, outboard of the carrier**, so the idler end is a pinch point. The end cap includes a guard.
10. **Head camera does not see the TCP at full high reach.** Final approach on the palm ToF (section 5.4).

## 9. Bench tests that prove it

Run these on days 1-2, on the bench, before the arm goes on the robot. BT-1 to BT-3 need only the spine, carrier, bar and belt. Witness-mark every fastener first.

- **BT-1 Static proof.**
  - Setup: stage bracket on a carriage-pattern block clamped to the bench, r = 304, **2.0 kg hung at the TCP for 10 min**.
  - Pass: no wheel lifts off its track; nothing cracks; permanent set at the TCP of 0.3 mm or less after unloading.
  - Then with 0.5 kg: **arm droop 4.0 mm or less, of which the stage bracket 2.0 mm or less** (dial or ruler at the bracket); lateral TCP play +-1.0 mm or less under +-5 N.
  - **Side pull: 30 N in +-Y at the spine tip,** pass if there is no permanent set (0.3 mm or less) and no witness mark moves.
- **BT-1b Lift-crash proof** (go/no-go gate for the printed carrier).
  - **85 N (8.7 kg) hung at the fingertip for 10 s, then 85 N upward at the fingertip** via a lever or spring scale, r = 304.
  - Pass: nothing cracks or tilts, no wheel leaves its track, witness marks hold, permanent set at the TCP 0.5 mm or less. Inspect the Delrin rims and replace any wheel with a flat spot.
  - Fail: switch to the aluminium gantry plate or add the aluminium backing strip, and repeat.
- **BT-2 Rolling.**
  - Setup: belt unclamped, spring scale on the clamp boss. **The eccentrics are set by a team member other than the one who built the carriage.**
  - Pass: breakaway force 3 N or less empty, **4 N or less with 0.5 kg** (catches over-preload); force within +-30 % over 0..304; no catch at the spine end or the stops.
- **BT-3 Drive, crash and ribbon.** Ribbon installed for the whole test.
  - Setup: set Vref by spring scale so that stall is 6-10 N at the belt clamp; write Vref on the driver.
  - Endurance: **200 full-stroke cycles at 100 mm/s with 0.5 kg.** Pass: home repeatability within 0.5 mm; end position within 1 mm of the mark; the ribbon shows no kink, rub or IDC strain, and continuity on all 10 ways is unchanged.
  - Crash: 10 runs into each hard stop at 100 mm/s, plus 3 at full driver current. Pass: no witness mark has moved (wheel nylocs, eccentrics and forks, T-nuts, belt clamp, pulley grub); nothing cracked; wheels still cannot be spun by finger.
- **BT-4 On the robot.**
  - Reach: at z_arm 400 and 880, measure **TCP x of 560 or more** against a jig on the base edge.
  - Clearance: run the lift to its soft max (975) with the arm retracted and extended; 10 mm or more between the arm and the head cradle.
  - Picks: **5/5 picks of a 66 mm can 150 mm behind a shelf face at x 420, with a deliberate +-15 mm Y error** in the base position, using the default centre-in-jaw rule.
  - Push: drive the gripper into a padded block at the cap. Pass if a feeler under each caster stays tight.
- **BT-5 Gripper**, on a servo tester in parallel from day 1.
  - Pass: opening of 100 mm or more measured at the grasp centre; grip of 10 N or more at the grasp centre with the contact + 3-5 mm over-travel rule; 300 open/close cycles; a 0.5 kg can held through a 1 g shake; TPU finger pull-out of 30 N or more; 10 stalls against each printed finger stop with nothing loosening.

## 10. Change requests (other owners)

- **spec.py (lead/integration):**
  - ARM_FIXED becomes the 2020 spine 465 at x(-120,345), z_arm+88. ARM_MOVING length becomes 215.
  - **REACH_MAX = 304** (hard stop 307). **POSE_HIGH_REACH reach = 304.** Needs the team sign-off in section 11.
  - **Z_ARM_MAX = 975** (was 1000); add Z_STOP_HI = 985.
  - **MASS_EST:** arm_carriage 0.72, arm_moving 0.50 (was 0.9 / 0.45).
  - Replace the "REV2 ARM: slide shoes" comment and the line-131 "ARM REACH is the top open issue" note with the V-wheel spine-over layout.
  - ARM_SWEEP_KEEPOUT becomes x(-125,360), y(-150,-15), z(z_arm-13, z_arm+120), plus the motor box x(-118,-76) y(-76,-36).
  - LOAD_REQ: replace the slide-shoe line with "V-wheel load <= 30 N (calc 21.8; SF 1.4 on the guideline; designed wear part)".
  - Add SHELF docking standoff: nominal face x = 405 +- 15.
- **arm.py owner:** rebuild to section 4. Parameters: WHEEL_TYPE, WHEEL_AXLE_DZ, WHEEL_SPAN_S, CARRIER = "printed" | "gantry". Jaw to section 5.3. The carriage interface (4x M3 40x60 at x -125) is unchanged.
- **lift / mast:**
  - **Move the top hard stop to z_arm 985 or lower and the software limit to 975** (decision_lift has 1010 / 1000). HIGH_REACH 880 is unaffected; the highest board top is 850 (+18 = 868).
  - Recompute the carriage wheel loads at **6.7 N·m** (decision_lift used 5.3): with the nut offset this is above the 30 N guideline at 125 mm spacing. **Widen the wheel-pair spacing to 160-180 mm** (about 20 N per wheel).
  - Provide **captive M3 hex nuts** in the carriage for the 4x M3 40x60 stage-bracket pattern.
  - Above the carriage, keep x > -125 clear up to z_arm+120, and keep the motor box clear.
  - Keep the planner rule (no Z move with reach > 100 mm near a board) as mandatory; T7 is shared with arm BT-1b.
- **head:** check in CAD the camera sightline to the TCP at z_arm 880, r 304 (section 5.4). No change required if the team accepts ToF-only final approach; otherwise shift the camera 40-60 mm in +Y.
- **elec:**
  - Arm ribbon segment 330 mm or more, with strain-relief bars at both anchors.
  - Arm TMC2209 Vref set by spring scale (start 0.49 V), written on the driver.
  - Confirm SER0044 stall current against the 2 x 28 AWG supply pairs (~2.8 A). No pin changes.
- **sheet/parts.json (BOM owner):**
  - $0 change. **Run the day-0 stock gate (section 0) before any arm print** and record the counts.
  - Update the 2020 4-pack note to the cut plan in section 4.
  - Drop the GT2 kit line (-$14) if team stock covers it.
- **base:** member C 110 and the mast stub 53 come from bar 2; member A 190 comes from bar 4. Lengths unchanged.
- **integration:** re-run stability and shelf sweeps with TCP 564, shelf face at 405 +- 15 and the new envelope. Expected: -X push about 15.8 N, tip load 2.88 kg, turn radius 386.
- **software / nav:**
  - Arm box always in the Nav2 footprint.
  - **Dock with the shelf face at x = 405 +- 15.** Spin in place only when the measured face is at x >= 400.
  - Default grasp rule: centre the item in the open jaw; (w/2 - 25) offset only for tall or tippy items.
  - Grip: close to contact (feedback stops changing) + 3-5 mm over-travel; never hold stall.
  - Localise the item at r <= 150; final approach on the palm ToF (stop 15 mm or more before contact).
  - Verify position after every extend (ToF or grip feedback); re-home at every stow.
  - **No Z move with reach > 100 mm within 150 mm of a board.**
  - Fallback mode: park closer (option B) if the arm is down.

## 11. Team sign-off required

- [ ] **REACH_MAX 330 -> 304** (POSE_HIGH_REACH reach 304). The TCP >= 560 rule is met (564), and items 150 mm behind the face are reached through the 405 +- 15 docking standoff. 330 is not reachable with a single stage from the bought 2020 without breaking the turn radius.
- [ ] **Z_ARM_MAX 1000 -> 975** (arm vs head clearance).
- [ ] **Lift-driven crash is survived once without fracture but below SF 3;** SF 3 is held by the planner rule plus reduced lift current, not by the hardware.

Signed (name / date): ____________________

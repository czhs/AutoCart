# AutoCart: power budget and mechanical robustness audit (rev 2, 2026-11-22)

**Rev 2 applies the guide review.** The changes from rev 1:
- The sim's own failures are now carried into the verdict (section B).
- The runtime claim is replaced by a range.
- Stall thrust is quoted as a bracket, because two torque conventions are in use.
- The pinch force is quoted as the full stall thrust. The "friction-capped" figure is withdrawn.
- CR-M1 is redesigned as an all-metal load path that fits the real lift_foot geometry.
- Fixes are tiered: must-do, should-do, checklist.
- New sim checks: e-stop speed cap and a 13 kg robot.
- A thermal and connector hand check is added.

Rev 1 is kept as `robustness_power_data/robustness_power_rev1.md`.

> **Lift TR8x8 update (2026-11-23, elec rev C5/C5.1 section 20):** the lift runs a TR8x8 (not self-locking) held by the
> BRK1/BRK2 coil-short brake. Changed here: F5 load 0.17 → **0.52 A** (3 relay coils), armed idle **+0.34 A** (runtime
> ≈ 4.5 → **≈ 3.9 h** on the elec typical figure), lift phase current **0.8 A RMS fixed** (Vref 1.13 V, lift PDN_UART → VIO,
> no standstill reduction). Tr8x2 self-lock statements below apply to the fallback only.

**Inputs.**
- Robot: base rev G, mast rev3b (Tr8x2 lead screw hung from the top, motor at the foot (Tr8x2 fallback only; see section 20 / rev C5); TR8x8 + coil-short brake since 2026-11-23), arm REV4 (single stage, V-wheels), head rev3.1.
- Sources: `cad/out/*_report.json`, `cad/out/integration_report.md` (rev3), `sim/model/autocart.xml` (11.17 kg), `elec/electrical_design.md` rev C2, and `fw/lib/core/src/params.h` / `robot.cpp`.
- `cad/out/fmea_*.json` review rev2 (worm, omega belt, slide shoes) and are **superseded**. Their items that still apply are carried into the tables below.

> **What this audit is.** Everything here is a model checked against another model: MuJoCo, ngspice and hand calculations on *estimated* allowables. **The day-1 bench gates are the real verification** (section F): ARM inrush, T2, T4, T8 and T0. A safety factor far from 3 (0.06, 0.44, 12.5, 40) is trustworthy as a pass or fail. A factor between about 2 and 4 is within the noise of the guessed allowables, and only a bench test settles it.

---

## Verdict

**Power: passes. Hardware bounds the peak, not the sim.**
- Two DRV8871s at their current limit cannot draw more than about 7 A from the bus. The BMS allows 10 A continuous and 15 A for 5 s.
- Worst modelled case: 8.5 A peak, 4.4 A as a 1-second mean. This stacks an empty, cold pack, the ILIM fallback and both servos stalled.
- No false e-stop and no brownout. The thinnest margin is about 0.4 V on the bus-switch voltage at the empty-cold corner. BATTERY_LOW parks the robot before that corner is reached.
- **The one way the power system can fail on demo day is unverified:** 118 A of ARM inrush for 0.26 ms against an undocumented BMS short-circuit trip. This is **bench gate G1, run first on day 1**, with the fallback parts in hand.
- **Runtime:** 4-10 h on the robot pack. Plan with the elec figure of 1.9 A + 0.34 A armed idle for the 2 lift brake relay coils (elec rev C5), about **3.9 h** (was 4.5 h). **The laptop's own battery (1.5-2.5 h) is the session limit. Never power the laptop from the robot pack.**

**Mechanics: four load paths fail ROBUSTNESS_REQ, and all four have zero-cost fixes.**

| # | Problem | SF now | Fix | SF after | Tier |
|---|---|---|---|---|---|
| A1 | The arm-to-carriage bolt patterns **do not mate** (spec says 4× M3 on 40 × 60; the arm has 4× M5) | 2.3 (M3 fallback) | CR-M2: freeze **4× M5 on 40 × 120** in spec today, aluminium backing strips | 12.5 | **MUST (blocker)** |
| L1 | Lowering onto anything more than 5 mm past contact pulls the screw **up** through the coupler into the NEMA 17 shaft | 0.05-0.12 | CR-M1 rev2: the coupler's top face bears on a 3 mm aluminium plate on 4 standoffs on the motor's own holes, 0.1 mm gap | motor shaft ≤ 15 N; path SF ≥ 3.1 | **MUST** |
| H1 | A 50 N shove at the camera bends the hobby-servo output shaft | 0.44 | CR-H1 rev2: rim on 4 raised pads at r 35 mm, 1.0 mm gap, plus a spare SER0044 or an explicit fixed-pan fallback | lands within 1.6-2.3° | SHOULD (< 1 h) |
| M1 | Mast foot tie relies on T-nut friction in a vertical slot | 2.3 in a 3 g bump | CR-M3 rev2: aluminium angle, 4× M5, a positive stop bolt, paint marks | 4.6 + geometric stop | SHOULD (< 1 h) |

**Sim failures now carried into the verdict.** The suite has **12 of 30 scenarios fail-tier.** One of them, `people_aisle_blind`, is a self-test that must collide, so 11 are real. Three need action, each with a firmware or planner guard rather than only a checklist line:
- Arm step loss on sills: arm SF 1.0-1.47. Guard: re-home the arm after every sill.
- Oblique entries at 30° fail on every feature. Guard: a square staging waypoint, ≤ 15°.
- Raised e-stop with locked wheels has a negative dynamic margin. Guard: **cap speed at 0.20 m/s whenever the lift is above stow** (verified in sim, section B).

---

## A. Power

### A1. Battery current per rail from the sim (integration model, 12.8 V)

The wheel supply current is capped at duty 1 (I_supply ≤ |I_motor| / 0.95). The stepper model is 2·I²R plus mechanical power / 0.8. Servos are 5.1 V × I / 0.88. The fixed load is 0.19 A (relay coil plus LEDs). The laptop USB loads run on the laptop.

**Scope.** The sim is rigid-body on a frictionless floor at 11.2 kg, with a 0.35 A no-load per motor and no carpet, caster scrub or gearbox-loss growth, logged at 50 Hz. **Means are therefore optimistic. Peaks are conservative**: duty is capped at 1, stalls are stacked and the 0.95 driver efficiency is low. Chopper and reversal transients are below 50 Hz and are covered by the elec stream's ms-scale reversal analysis, not here. Several of these runs **failed their own pass criteria** (section B). They are still valid as current sources because the current is set by the wheels at the ILIM limit, but they are not "passing scenarios".

| Segment | Peak (A) | Max 5 s mean (A) | Mean (A) | F2 drive peak | F3 VM peak | F4 buck-in peak | Sim tier |
|---|---|---|---|---|---|---|---|
| elevator 30° oblique, fallback ILIM (holds the limit 7 s: the sim has no DRIVE_OVERLOAD back-off) | 5.50 | **3.06** | 2.39 | 5.18 | 0.21 | 0.15 | fail |
| elevator sill fast 0.39 m/s, fallback ILIM | **7.35** | 1.59 | 0.72 | 7.03 | 0.05 | 0.12 | pass |
| 6 mm lip, fallback ILIM | 6.96 | 1.12 | 0.64 | 6.64 | 0.06 | 0.11 | pass |
| 13 mm threshold 30° oblique, stock ILIM | 3.74 | 1.60 | 1.22 | 3.41 | 0.13 | 0.11 | fail |
| 13 mm threshold fast, stock ILIM | 4.85 | 1.59 | 0.72 | 4.51 | 0.06 | 0.11 | fail |
| aisle driving with people (32 s) | 2.25 | 1.18 | 0.70 | 1.93 | 0.05 | 0.10 | pass |
| drive e-stop from 0.39 m/s | 2.80 | 0.92 | 0.52 | 2.48 | 0.05 | 0.10 | pass |
| reach high / low shelf | 0.55 | 0.47 | 0.38 | 0.20 | 0.21 | 0.10 | fail (lift SF 2.97, see L9) |
| lift top / bottom crash | 0.71 | 0.49 | 0.46 | 0.01 | 0.42 | 0.10 | pass |
| idle, armed | 0.34 | 0.32 | 0.32 | 0.01 | 0.05 | 0.10 | pass |

### A2. ngspice profile check (worst 8 s windows, 4 battery corners × with/without double servo stall; `spice/power_profile_results.json`)

| Check | Limit | Worst case | Margin | Verdict |
|---|---|---|---|---|
| BMS continuous | 10 A | 1-s mean 4.37 A (elevator 30°, fallback, empty-cold, servos stalled) | 2.3× | PASS. Bounded by hardware: 2 × ILIM ≈ 6 A plus about 1 A of other loads |
| BMS 15 A for 5 s | 15 A | peak 8.47 A | 1.8× | PASS |
| **BMS short-circuit trip vs ARM inrush** | **undocumented** | 118 A for 0.26 ms, I²t 1.5 A²s (elec `erc/spice_vm_on_sw`) | **unknown** | **Bench gate G1, first on day 1** (A4) |
| F1 15 A | ≤ 75 % continuous | 8.5 A peak, ≤ 3.8 A RMS | | PASS |
| **F2 7.5 A drive** | ≤ 75 % continuous | 6.8 A (91 %) with the fallback ILIM for up to 2 s (DRIVE_OVERLOAD); 4.5 A (60 %) with stock ILIM | thin with the fallback | Keep 7.5 A with stock ILIM. **10 A only when the 75 kΩ fallback is fitted** (CR-E1) |
| F3 / F4 / F5 / F6 | | 0.24-0.8 A / 1.46 A / **0.52 A** (3 relay coils: RLY + BRK1 + BRK2, elec rev C5) / 2.75 A | ≥ 1.8× (F5 2 A: 3.8×) | PASS |
| Buck headroom | ≥ 1 V dropout | buck input ≥ 10.49 V for a 5 V output | 4 V over UVLO | PASS |
| Servo supply at stall | ≥ 4.7 V | 4.84 V | +0.14 V | PASS, but only while each servo loop is ≤ 0.125 Ω (bench gate G6) |
| False e-stop (VSW < 10.0 V for 3 × 1 ms) | 10.0 V | 10.49 V at empty-cold with the 50 Hz profile; ms-scale reversal (elec c2) about 10.4-10.5 V | **about 0.4 V** | PASS, but thin. Acceptable only because BATTERY_LOW (loaded 5-s mean < 12.0 V) trips in every empty-cold case and never at ≥ 10 % charge |
| ARM sag vs e-stop sense | | BUS_AO dips during the 0.26 ms inrush | | Firmware needs `ESTOP_SENSE_SAMPLES = 2` at 1 kHz, so a < 0.3 ms dip cannot latch ESTOP. Confirm in G1 that ARM never re-latches |
| Regen into an open BMS | | 1.3 W of regen vs 4.6 W of standing load | 3.6× | PASS |

### A3. Runtime per charge (EP1210 10 Ah, 8.5 Ah planned before BATTERY_LOW)

| Basis | Mean current | Runtime |
|---|---|---|
| Sim demo mix (frictionless, 11.2 kg): an **upper bound only** | 0.51 A | ≈ 17 h |
| Sim × 2 for rolling, caster scrub and gearbox losses | about 1.0 A | ≈ 8.5 h |
| **Elec "typical" (planning figure)** + 0.34 A armed idle (2 brake relay coils, elec rev C5) | ≈ 2.2 A | **≈ 3.9 h** (was 4.5 h at 1.9 A) |
| Continuous rough-floor driving at the fallback limit | 3.1 A | ≥ 2.7 h |

- **Plan: 4-10 h per charge for the robot. The session is limited by the laptop** (ThinkPad P1 Gen 7, 90 Wh, 35-60 W under ROS 2 + Nav2 + YOLO): **1.5-2.5 h**.
- Charge the laptop between runs. **Never feed the laptop from the robot pack.** USB-C PD would add 5.5-8 A to a 10 A BMS.
- **Measure, then replace the model.** On the first drive day, log the pack current over a 10-minute lap at no cost: the voltage across F1 (12 mΩ including leads, about 12 mV/A, read with a DMM in mV-average mode) or a clamp meter. Write the measured mean into this table. Weigh the finished robot, and re-run the sill cases if it is over 13 kg (already done once at 13.07 kg; section B).

### A4. Bench gate G1: ARM inrush, the first test with the battery

- **When:** day 1, before anything else is wired to the pack. Elec bring-up step 7 runs it with the tray only. Release and press the e-stop 20 times.
- **Pass:** the BMS never cuts out, and ARM never re-latches ESTOP.
- **Fallbacks, in order, all lab stock and in hand before the test:**
  1. 100 µF instead of 220 µF at each DRV8871, and 220 µF instead of 470 µF on the VM bus (about 540 µF total, elec §2).
  2. Drop the external 220 µF at the DFR1015 input.
  3. A 0.1 Ω 3-5 W resistor in series with relay pin 30 (elec `02d_arm_inrush.cir`).
- **Not an NTC.** An NTC inrush limiter needs steady current to self-heat. At this robot's 0.3-2 A it stays near its cold resistance (about 5 Ω), so a 2 A drive transient would drop about 10 V. A 1-2 Ω precharge resistor in series with the main bus has the same problem. One in series with the bulk bank **only**, bypassed by a Schottky (anode at the capacitor), would work, but fallback 3 is simpler.

### A5. Thermal and connectors (hand check; not covered in rev 1)

| Item | Load | Rating | Verdict |
|---|---|---|---|
| DRV8871 at its current limit | 2.5-3.3 W (elec): thermal shutdown within seconds | self-protecting (thermal shutdown, auto-retry) | OK. Firmware DRIVE_OVERLOAD (duty > 70 %, speed < 25 % for 2 s → coast 1 s) already exists in `robot.cpp`. The sim's 7 s at the limit is because the sim lacks it (CR-SIM1) |
| TMC2209 lift at **0.8 A RMS fixed** (TR8x8, no standstill reduction), arm at 0.35 A, heatsinks | ≈ 0.45 W (est., was 0.2 W at 0.55 A) / 0.1 W | heatsinks fitted | OK. Elec bring-up 9: heatsink < 70 °C after 10 min |
| DFR1015 buck, both servos stalled | 2.4 A out, ≈ 1.6 W loss | 5 A module | OK for the 0.5 s stall watchdog; F6 5 A |
| XT60 J1 | 8.5 A peak | 30-60 A | > 3× |
| XT30 J12 (gripper servo) | ≤ 1.2 A | 15-30 A | > 10× |
| Dupont J4M lift phases / J14 arm phases | **0.8 A RMS** (brake short ≤ 1.1 A pk) / 0.35 A | about 3 A per contact | ≥ 3.7×. Arm phases are on J14, **not** in the IDC ribbon (elec rev C2) |
| IDC J5 ribbon | ≤ 5 V signals and the arm home switch only | | OK |

---

## B. Sim evidence: what failed and what it means

`sim_autocart/summary.json`: `all_ok = false`. 17 pass, 1 marginal, 12 fail (one of them the self-test).

| Scenario (tier) | What failed | Real or artefact | Implication / action |
|---|---|---|---|
| threshold_13mm, _fast, _yaw15, _yaw30 (fail) | Wheel airborne 0.21-0.37 s (3.5 s at 30°); dynamic margin 9 mm when fast; **arm stepper SF 1.32 / 1.38 / 1.00 / 1.47** (1.14 at 13 kg) | Real. The arm holds only **6.1 N** at the TMC standstill current (PDN_UART = GND); landing shocks exceed it | **The arm can lose steps on a sill.** It is benign mechanically: an arm that is off position later runs into a 210 N-rated pad at the 8 N cap. The fix is detection: **cross with the arm at its retract home, then re-home the arm (retract to switch, about 2 s) after every sill or threshold**, triggered by the IMU pitch-rate event or the Nav2 sill-zone exit (CR-SW1). Full-current hold only raises the SF to about 1.7, so it is not worth a strap change. The lift does not skip: Tr8x2 is self-locking (mast: holds above μ 0.088), and the sim's 56 N stepper model ignores that. (Tr8x2 fallback only; see section 20 / rev C5) TR8x8: held at the full 0.8 A (lift PDN_UART → VIO), hold SF 9.0 at 1 g / 4.1 at 2 g (`sim/reports/lift_tr8x8.md`). TERRAIN (13 mm) remains a base-stream item |
| lip_6mm_yaw30, elevator_enter_yaw30 (fail) | Goal not reached; wall contact; the fallback-ILIM run airborne 5.9 s with dynamic margin −13 mm | Real for a 30° approach | **Enforce ≤ 15° approach with a staging waypoint square to every sill** (Nav2 route / sill zone; CR-SW1). At 15° every lip and elevator case passes (also at 13 kg). DRIVE_OVERLOAD (in firmware) limits time at the current limit to 2 s |
| estop_locked_raised (fail), estop_locked_stowed (marginal) | Dynamic margin −20 mm at 0.39 m/s, lift raised, wheels locked | Real worst case (jammed gearbox or brake) | **Speed cap 0.20 m/s whenever the lift is above stow.** Verified: **0.20 → +44 mm pass, 0.25 → +24 mm marginal, 0.30 → +7 mm fail** (`rev2_checks/estop_v*`). Enforce in firmware, not in Nav2 only (CR-SW1) |
| reach_high_shelf, reach_low_shelf (fail) | Lift stepper SF 2.97 / 2.80 (2.72 at 13 kg) | The sim assumes 0.5 A; the real current is set by T2 | T2 sets the lift current so that 3× load lifts for 20 strokes, then adds 20 %, which gives SF ≥ 3.6 by construction. The **404 N item contact** is a solver spike on the fin-ray contact: the real squeeze is bounded by servo stall, 60 N at 15 mm (G1 row). It is not a design load |
| shelf_push (1.83), shelf_push_worst (0.93) (fail) | Robot rocks at 14.6 N square-on and 7.5 N diagonal, against the 8 N arm cap | Real (stability) | Recovered after release; no tip (skid touches at 10.7°, tip at 18°). **Firmware guard: arm extending and tilt rises > 1.5° above the pre-extend baseline → stop and retract 20 mm** (CR-SW1). A lower cap above mid-height is not adopted: the arm Vref is a single setting, and arm motion SF at 8 N is already 2.2-3.1 |
| people_aisle_blind (fail, expected) | Person contact | Self-test | Must collide; OK |

**New rev-2 runs** (`rev2_checks/`, gpu-4090, unchanged model and harness):
- `estop_v0.20/0.25/0.30`: the speed cap above.
- `mass13` (mass_scale 1.17 → 13.07 kg):
  - Every lip and elevator case still passes, including 15° oblique.
  - The 13 mm threshold fails exactly as at 11.2 kg.
  - The arm sill SF is 1.14-1.16.
  - Lift SF is 2.72.
  - **A heavier robot changes nothing qualitatively.** Traction scales with weight. Wheel-shaft and caster loads scale linearly: B1 3 g SF 2.9 → 2.5 at 13 kg, which stays a T6/T8 bench gate.

---

## C. Mechanical robustness audit (ROBUSTNESS_REQ: static SF ≥ 3, survives hard-stop crashes)

**Allowables marked † are guesses:**
- PETG: 45 MPa in-layer, 20 MPa across layers.
- M5 T-nut: 500 N slip, 1 kN pull-out.
- NEMA 17 axial load: 15 N.
- FIT0185 shaft yield: 600 MPa.
- Servo shaft moment: 1 N·m.
- Caster: 200 N.
- Lead screw efficiency: 0.30-0.50.

The "Confidence" column says whether the SF is far enough from 3 to stand without a test.

**Stepper torque convention (resolves the 1.4× discrepancy).**
- The TMC2209 current setting is RMS. A holding-torque rating is measured with both phases at rated DC current, which equals microstepping at I_rms = rated. So **T = T_hold × I_rms / 1.68** (rev 1 used this). The mast report used √2 × that (0.19 N·m at 0.55 A).
- T_hold = 0.40 N·m is itself an estimate (no datasheet), so both conventions are carried as a **bracket**:
  - the lower value for lift-capability SFs;
  - the upper value with η 0.50 for crash and pinch loads.
- At 0.55 A, stall thrust is **173 N (rms, η 0.42) to 291 N (peak, η 0.50)**; at 0.40 A it is 126-212 N. **Design thrust: 300 N.**
- **T2 measures it** with a luggage scale on the carriage, up and down, at the chosen Vref. The result goes into `motors.json` and the mast report (CR-E3).

| ID | Load path | Load | Capacity | SF | Confidence | Verdict / fix |
|---|---|---|---|---|---|---|
| L1 | **Lift lowering stall**: past the 5 mm lost motion, the nut pulls the carriage down, and the screw is pulled **up** off its top 608 into the coupler and motor shaft. Happens on every lowering that ends > 5 mm below the expected contact (AprilTag error about 10 mm), so it is **routine, not a double fault** | 126-291 N (bracket, 0.40-0.55 A) | NEMA 17 axial 15 N †; helical coupler ±0.2-0.3 mm | **0.05-0.12** | far from 3: **real FAIL** | **CR-M1 rev2** (section D). After: plate 3.1-5.1, standoffs 20, motor-endbell threads 27, coupler set screws in the thread groove 6.0, shelf 3.3 in-layer, lift_foot slip 3.3 plus a positive stop. Motor shaft ≤ 5-15 N from the helix at a 0.1 mm gap |
| L1p | **Pinch force when lowering onto a hand or item** | **full stall thrust, 126-291 N**. No friction cap is claimed: grease from the screw reaches any washer | | | | **Set at source.** T2 Vref is the lowest value that lifts 3× load plus 20 %. Optional CR-E4: a nut-separation switch stops lowering when the nut leaves its seat, capping pinch at the carriage weight (≈ 25 N) |
| L2 | Lift top crash into the coaxial EVA pad | 175 N (sim); ≤ 291 N (bracket) | Top-block closed loop | 6-45 | far | PASS |
| L3 | Upward stall mid-stroke: screw → collar → 608 → top block → 2 T-nuts | ≤ 291 N | 2 × 500 N slip † | 3.4 | **near 3**: T4 | PASS, paint marks on the top-block bolts |
| L4 | Screw whip (5.5 mm root, 773-788 mm span) | 360 / 600 rpm | 1032-1072 rpm | speed ratio 0.35 / 0.58 | far / near | PASS at 12 mm/s; 20 mm/s only after T5 |
| L5 | Screw buckling | always in tension (hung at the top; CR-M1 holds it at the foot) | Euler 138-145 N | n/a | | **Never fix the screw axially at both ends**: a 291 N stall would buckle it |
| L6 | Top collar and coupler set screws (seated in the thread groove, Loctite 243) | 25 N hang; ≤ 291 N | about 900 N each † | 6-72 | far | PASS (V1) |
| L7 | Lift V-wheels under the arm moment (creep) | 25.4 N | 30 N creep guideline † | 1.18 | near | **Weakest structural element left.** WEAR PART, 4 spares. **Firmware guard:** extended with payload for > 30 s → auto-retract to stow reach (CR-SW1) |
| L8 | Carriage stiffness / TCP droop | ≤ 10 mm | | | | Gate T8 (mast), plan B drawn |
| L9 | Lift torque SF at 0.5 A (sim) | | | 2.97 (2.72 at 13 kg) | near | T2 sets current → ≥ 3.6 by construction |
| A1 | **Arm stage bracket to carriage** | 7.5 N·m; 22.5 N·m at 3 g; 23 N·m crash | M3 captive 450 N † / M5 into an aluminium strip ≈ 1.2 kN (PETG flange under fender washers) | M3: 2.3 → **M5 40 × 120: 12.5** | far | **CR-M2 (blocker)** |
| A2 | Arm V-wheels | 22.1 N | 30 N creep † | 1.36 | near | WEAR PART; covered by the 30 s guard |
| A3 | Spine / stage bracket | 6.5 N·m; crash 23 N·m | 2020, M5 into metal | 15.5 / 4.4 | far | PASS |
| A4 | Arm own-axis crash | 10.3 N (63 N if Vref mis-set) | pads 210 N | 20 / 3.3 | | PASS; arm Vref by spring scale (C6) |
| A5 | GT2 belt | 8-10 N | tooth jump ≫ 100 N | > 10 | far | PASS |
| A6 | Shelf push rocks the robot | 8 N cap | 14.6 N square / 7.5 N diagonal | 1.83 / **0.93** | stability | Tilt guard (section B), dock-square rule |
| A7 | **Arm step loss on sills** | 4.4-6.0 N inertia | 6.1 N standstill hold | 1.0-1.47 | real | Re-home after every sill (CR-SW1) |
| G1 | Gripper servo stall into its stops | 60 N | printed tab in layer | 16 | far | PASS; fin-rays are wear parts |
| H1 | **Head shove 50 N at the camera** | 2.29-4.23 N·m | servo output about 1 N·m † | **0.44** | far: real FAIL | **CR-H1 rev2** |
| H2 | Head to mast, 2× M5 on sleeves | 7.06 N·m | preload about 3 kN | 8.5 | far | PASS |
| M1 | **Mast foot tie under the arm moment** (2 bolts, friction only, vertical slot) | 146 N; 438 N at 3 g | 2 × 500 N slip † | 6.9 / **2.3** | near, and a loosening point | **CR-M3 rev2** |
| M2 | Fore-aft foot angles + brace | 4.5 N·m | | 4.8-7.8 | | PASS |
| M3 | Mast 2040 bending | 8.17 N·m | 6063-T5 | 40 | far | PASS |
| M4 | E-stop slap starts rocking at 10.5-12.5 N | | | n/a | | Does not tip (skid at 10.7°, tip at 18°). CR-M4: mushroom tilted 45° on **one bent aluminium tab**, no new printed bracket |
| B1 | Drive output shaft (6 mm D, 25 mm overhang) | 49.7 N; 149 N at 3 g | 600 MPa † | 8.7 / 2.9 (2.5 at 13 kg) | near | Base gates T6/T8; outboard 608 fallback |
| B2 | Motor bracket plates; gearbox face screws | | | 3.3-7.0 | | PASS (base) |
| B3 | Casters, incl. 13 mm climb | 25 N; 75 N at 3 g | 200 N † | 8.0 / 2.7 | near | Check the rating on the box |
| B4 | Front wall crash at 0.39 m/s | 0.89 J, 181 N | foam + L-foot | 7.4 | | PASS; ToF wedge is sacrificial |
| B5 | Laptop / battery / tray retention | 11-19 N | | 20-80 | far | PASS |
| B6 | Traction on the elevator sill | 56 N | 66 N | 1.2 | physical | ≤ 15° approach, 0.25 m/s, staging waypoint (guards in CR-SW1) |

### C2. Hard-stop crash energy per axis

| Axis | Speed | Energy | Force at the stop | Taken by | Survives? |
|---|---|---|---|---|---|
| Drive into a wall | 0.39 m/s | 0.89 J | 181 N | lidar-stand foam + L-foot | Yes |
| Lift top | 12 mm/s (20 after T5) | rotor 3.8 mJ (10.7) + carriage 0.14 mJ | ≤ 291 N | coaxial loop in lift_top_block | Yes |
| Lift bottom | 12 mm/s | as above | 25 N for 5 mm, then up to 291 N | **today: coupler + motor shaft. With CR-M1: plate → standoffs → motor case → lift_foot** | **Only with CR-M1** |
| Arm out / in | 100 mm/s | 4 mJ | 8-10 N (63 N if Vref mis-set) | TPU pads, 210 N | Yes |
| Gripper | servo | < 1 mJ | 60 N | printed tab | Yes |
| Head pan | 120°/s | < 1 mJ | ≤ 24 N (stall) | no stop; a shove is the governing case | Yes, after CR-H1 |

### C3. Vibration-loosening points (set once on build day, never re-adjusted)

| # | Joint | Treatment |
|---|---|---|
| V1 | Lift coupler (screw side seated in the thread groove), top collar, **CR-M1 standoffs and plate screws** | Loctite 243; paint marks; check after T3/T4 |
| V2 | Drive wheel hubs on the FIT0185 D-shaft | Both set screws, one on the flat, Loctite 243, paint mark, daily check |
| V3 | Arm GT2 pulley grub screws | On the flat, Loctite 243 |
| V4 | V-wheel axles and eccentrics | Nyloc, metal-to-metal clamp, no re-tuning |
| V5 | Frame T-nut bolts (corner brackets, motor brackets, caster saddles, mast foot, brace, lift_foot, top block) | 4 N·m; **paint marks on every structural bolt**; Loctite 243 on bolts that are never re-opened; **positive stop bolts at lift_foot and the foot tie** (CR-M1, CR-M3) |
| V6 | Servo horns and spline screws | Loctite 222 |
| V7 | J7 and the DRV8871 / buck / relay / fuse-holder screw terminals | **Ferrules on every stranded wire** (CR-E2); tug and re-torque in the pre-session checklist |
| V8 | Lidar M2.5, self-tappers | Loctite 222; never re-tighten a self-tapper (use a longer screw) |
| V9 | Head to mast, 2× M5 | 3 N·m, Loctite 243 |

### C4. Cable flex points

| # | Where | Requirement |
|---|---|---|
| C1 | Carriage moving loop (J5 ribbon, J12 20 AWG pair, J14 arm phases) over 675 mm of travel | Anchor at mid-travel (z ≈ 640), bend radius ≥ 25 mm, comb ≥ 40 mm from the screw on +Y, P-clip strain relief at both ends before any IDC. The arm phases ride on their own P-clips ≥ 10 mm from the ribbon |
| C2 | Arm 10-way rolling ribbon | Strain-relief bars at both anchors; 200-cycle bench test BT-3 |
| C3 | Head pan USB + J6 (±130°) | U-loop ≥ 150 mm, P-clips both sides, firmware soft limit ±130° |
| C4 | Laptop ports | P-clipped within 50 mm; ESP32 micro-USB clamped within 30 mm |
| C5 | Drive and lift leads | Comb or zip tie every 100 mm |
| C6 | E-stop pair | Zip tie on the bracket; ferrules in J7 |

### C5. Wear parts and spares (printed or bagged before build week)

| Part | Swap | Spares |
|---|---|---|
| Mini V-wheels (lift + arm) | 5 min | 4 |
| Fin-rays | 1 min | 2 |
| TPU arm pads, belt clamp, floor strip | 2-5 min | 1 each |
| ToF wedge, laptop clip horns, lidar foam | 2 min | 1 / 2 / foam |
| EVA pad + washers (lift top) | 5 min | 2 |
| Brass Tr8 nut | 15 min | replace if axial play > 0.3 mm |
| Caster | 5 min | 2 |
| NEMA 17, TMC2209 | 15 min | 1 each (ex-head-pan) |
| Head camera bracket | 2 min | **3** |
| **SER0044** | 10 min | **Recommended: buy 1 spare (+$15.90 → BOM $499.27).** Otherwise accept the fixed-pan M3 pin explicitly as the fallback |

---

## D. Exact fixes, tiered

### MUST (blockers and routine-load failures)

**CR-M2. Carriage-to-arm interface. Freeze it today.**
- `spec.py`: `CARRIAGE_BOLT_PATTERN_YZ = (40.0, 120.0)`, fastener **M5**. The spec still says 4× M3 on 40 × 60.
- Hole positions: y = ARM_Y ± 20 (-130 / -90), z = z_arm ± 60.
- **Carriage (mast):** no nuts in pockets. Behind the carriage on the -X side, fit **two 20 × 3 × 140 mm aluminium strips**, each with 2 holes Ø5.5 at 120 mm. Cut them from one leg of the 25 × 25 × 3 angle stock already used for the mast foot ($0). A strip spreads the load, cannot spin and cannot pull through. Delete the 8 M3 captive-nut holes.
- **Arm stage bracket:** Ø5.5 holes at z ± 60, 15 mm fender washers on the PETG flange. Keep the flange within z_arm ± 70 so the carriage wheel nylocs at ± 80 stay reachable.
- **Day 1:** print a 2 mm drill/fit gauge with the 4 holes from the spec number. Both builders check against the same gauge.
- Result: SF 12.5 in a crash.

**CR-M1 rev2. Lift bottom thrust stop, all metal.** Rev 1 put a thrust face on the lift_foot "bridge". That bridge is at x ≤ -171, beside the mast, not over the screw at (-148, -159), so there is nothing there to bear on. Rev 2 instead uses **the coupler's own top face** as the collar and puts the thrust plate on the motor:
- Replace the 4 motor screws (M3×12 through the 8 mm shelf) with **4× M3 grub screws, 16 mm (Loctite 243)**, each screwed into the motor and through the shelf.
- On each grub, a **30 mm M3 female-female hex standoff** snugged onto the shelf top (≈ 1 N·m). This clamps the motor exactly as the screws did.
- On top: a **3 mm aluminium plate, 42 × 42 mm** (shop offcut), 4 holes Ø3.4 on 31 mm, **centre hole Ø9** for the screw. Fix with 4× M3×8 and Loctite 243. The plate underside sits at z ≈ 300, above the coupler (274-299).
- **Gap 0.1 mm:** with the screw hanging on its top 608, slide the coupler up the motor shaft until its top face pinches **one sheet of printer paper** (slit to pass the screw) against the plate. Tighten the motor-side set screws (on the flat), then the screw-side set screws (in the thread groove), then pull the paper out.
- **Why 0.1 mm and not 0.3-0.5 mm:** the helix stretches by the gap before the plate takes over. At an estimated 50-150 N/mm, a 0.1 mm gap puts 5-15 N on the motor shaft; 0.5 mm would put 25-75 N.

What it does:
- Thrust path: coupler top → plate (SF 3.1 on 6063 / 5.1 on 6061) → standoffs (20) → M3 into the motor endbell (27) → motor case → shelf (13.6 MPa in-layer, SF 3.3) → tower → 2 M5 T-nuts (slip SF 3.3).
- **Positive stop:** one more M5 + drop-in T-nut in the x = -175 slot, butted against the top of the lift_foot tower (z 366), so lift_foot cannot creep up. The mast owner checks that the bolt head (Ø8.5 at x -175) clears the carriage cam path (x > -171.2); if it does not, use a low-head M5 or butt the bolt on the tower's -X edge. Paint marks.
- Nothing printed carries thrust. No new collar; the spare coupler is still the top collar. Set-screw access between the standoffs is about 25 mm wide.
- The mast owner checks clearance from the plate top (z ≈ 303) to the lowest carriage or nut-wing feature at the stow dip (296) minus 5 mm of lost motion. The nut flange is at about 324.
- **Pinch force is the full stall thrust** (126-291 N), set by T2 Vref. It is not capped by friction.
- **T4 addition:** 20 deliberate lowering stalls onto a wooden block. Afterwards check the paper gap, the coupler paint marks, the lift_foot stop bolt and the motor shaft end play (by hand). The stow-dip step check stays in firmware.

**Bench gate G1: ARM inrush** (section A4). Day 1, first.

**CR-SW1 (sw/fw), firmware and planner guards that replace checklist rules:**
1. **Arm re-home after every sill or threshold** (IMU pitch-rate event or Nav2 sill-zone exit). Cross with the arm at its retract home.
2. **Speed ≤ 0.20 m/s whenever the lift is above stow**, enforced in firmware `cmd_vel` clamping, not only in Nav2.
3. **Sill approach:** a staging waypoint square to the sill, ≤ 15°, 0.25 m/s through a Nav2 speed-filter zone, and never stop on the sill. DRIVE_OVERLOAD (already in `robot.cpp`) is the backstop.
4. **Shelf-push tilt guard:** while extending, tilt > 1.5° above the baseline captured before extending → stop and retract 20 mm.
5. **Extended with payload > 30 s → auto-retract** (V-wheel creep).
6. **Session planning:** the laptop battery is the limit; never power the laptop from the robot.

### SHOULD (under an hour each)

**CR-H1 rev2. Head catch on pads.**
- A skirt on the cradle at r ≈ 35 mm with **4 raised pads** (about 6 × 6 mm, at 90°). The pan-stage rim (printed bed-face down, so it is flat) runs over them with a **1.0 mm nominal gap**. Only the 4 pad tops need to be flat.
- A shove lands the rim after **1.6° (on a pad) to 2.3° (between pads)**. Pad load is at most 171 N. With 3 pads the worst case is 3.3° and 242 N, which is why 4 is chosen.
- Check the gap with a 1 mm feeler; never shim it. The rim must clear the pads over ±135°. Re-check the cradle/mast-top clash.
- A thin "fuse neck" on the camera bracket alone was rejected: to protect a 1 N·m servo it would have to break at about 6 N at the camera, i.e. on any brush.
- Plus: buy 1 spare SER0044 (CR-SHEET1), or accept the fixed-pan pin explicitly.

**CR-M3 rev2. Mast foot tie in aluminium with a positive stop.**
- Replace PETG `foot_tie_mx` with **25 × 25 × 3 aluminium angle** (same bar stock), mast leg ≥ 100 mm, **4× M5** into the mast -X slot (z 120, 136, 160, 180) plus its existing base-side fixing.
- **Positive stop:** the arm moment always lifts the -X side of the mast relative to the tie. Put one M5 + T-nut in the same -X slot **directly under the tie's lower edge** (needs the mast leg to start ≥ 15 mm above the mast bottom). Mast rise then bears on that bolt, so geometry blocks the slip, not preload.
- Loctite 243 and paint marks. SF 4.6 in friction alone at 3 g.

**CR-E4 (optional, recommended if GPIO14 stays spare). Nut-separation switch.**
- A team-stock microswitch on the carriage wing, closed while the brass nut is seated. It opens when the nut drops ≥ 2 mm off its seat. Wire it on J5 pins 1-2 (empty since C2) to GPIO14 (SPARE14; `ESTOP_SENSE_FITTED = false` in `main.cpp`).
- Firmware: open while lowering → stop the lift (about 0.1 mm of travel at 12 mm/s), report CONTACT.
- This turns the "never command > 4 mm below expected contact" rule into a mechanism, and **caps pinch force on any unexpected obstacle at the carriage weight (≈ 25 N)**. CR-M1 stays as the backstop.
- Fail-safe: a broken wire reads "separated", which blocks lowering and homing with a fault.
- I prefer this to the guide's two-level Vref: it needs the same single GPIO and caps pinch much lower.

### CHECKLIST (free, no design change)

- **CR-E1:** keep the stock 30 kΩ ILIM with F2 7.5 A. Fit the 75 kΩ fallback **and** F2 10 A only if T0 < 60 N.
- **CR-E2:** ferrules on every stranded wire in a screw terminal; tug and re-torque before each session.
- **CR-M4:** e-stop mushroom tilted 45° on one bent aluminium tab.
- **CR-B1:** wheel hubs as in V2; keep the B1 gate.
- Paint marks on every structural bolt.

---

## E. Documentation to reconcile before build day (CR-DOC)

| Item | Correct value | Owner |
|---|---|---|
| Lift lost motion: mast 5 mm vs elec C10 and `motors.json` 10 mm | **5 mm** (mast rev3b; pinch rule 4 mm) | elec C10, sim `motors.json` `_stop` |
| BOM total: rev 1 said $498.32, the task said $505.37 | **$483.37** = Σ qty × unit over the 3 sections in `sheet/parts.json`, shipping items included. $498.32 was before the VL53L4CD removal (-$14.95, change_log). Headroom $16.63; with a spare SER0044, $0.73 | sheet |
| `spec.py` rev2 leftovers (integration_report line 286) | Remove stale LIFT_DRIVE / REV2 LIFT text; set CARRIAGE_BOLT_PATTERN_YZ = (40, 120) M5; add the screw-in-tension note | spec owner |
| `parts.json` notes: "Ubuntu 24.04 + ROS 2 Jazzy" | **Ubuntu 22.04 + ROS 2 Humble** | sheet |
| `cad/out/fmea_*.json` | Mark **superseded (rev2)** | integration |
| `fw/src/esp32/main.cpp` ESTOP_SENSE comment (GPIO14 on the TMC EN net) | Elec C2 senses relay coil 86 on GPIO35; GPIO14 is spare | fw |
| Stall thrust convention (0.19 N·m at 0.55 A in the mast report vs 0.131 here) | A bracket until T2 measures it | mast, `motors.json` |

---

## F. Bench gates: the actual verification

| Gate | When | Measures | Pass |
|---|---|---|---|
| **G1 ARM inrush** | day 1, first on the battery | 20 × release/press | no BMS cut-out, no ESTOP re-latch; else elec fallbacks 1-3 |
| **T2 lift current + thrust** | lift module, day 1-2 | lowest current lifting 3× load for 20 strokes, +20 %; **luggage scale: stall thrust up and down** | write Vref + thrust into `motors.json` and the mast report |
| **T4 lift abuse** | after T2 | 20 top crashes + **20 lowering stalls onto a block** | paper gap intact, paint marks unmoved, no motor end play |
| T8 carriage droop | mast | TCP droop and yaw | ≤ 10 mm |
| T0 drive pull | base | pair force | ≥ 60 N, else 75 kΩ + F2 10 A |
| T6/T8 base | base | wheel shaft and outboard bearing | per base report |
| G6 servo loop | elec | 5 V at stall | ≥ 4.7 V |
| Current lap | first drive day | pack current over a 10 min lap; robot weight | replaces A3; re-run sills if > 13 kg |
| Head shove | head | 50 N at the camera top (spring scale) | rim lands on a pad, servo unharmed |
| CR-M2 gauge | day 1 | printed 40 × 120 gauge on both parts | both match |

---

## change_requests (other owners; nothing outside plan/ was edited)

| ID | To | Tier | Request |
|---|---|---|---|
| CR-M2 | **spec owner + mast + arm** | MUST | CARRIAGE_BOLT_PATTERN_YZ = (40, 120), M5, at y -130/-90 and z_arm ± 60. Carriage backed by two 20 × 3 × 140 aluminium strips; arm flange with fender washers, within ± 70; shared printed gauge |
| CR-M1 | mast (`cad/src/mast.py`, decision_lift R10) | MUST | Thrust plate 42 × 42 × 3 aluminium on 4 × 30 mm M3 F-F standoffs on the motor holes (grub screws through the shelf); coupler top face as the collar, 0.1 mm paper gap; stop bolt above the lift_foot tower; check clearance to the carriage at the stow dip. Update R10: lowering stall is routine; pinch = full stall thrust |
| CR-SW1 | sw / fw | MUST | The six guards in section D |
| CR-E5 | elec | MUST | G1 ARM inrush is the first battery test; fallback caps and the 0.1 Ω 3-5 W resistor bagged with the tray; confirm ARM does not re-latch ESTOP |
| CR-H1 | head | SHOULD | Skirt with 4 raised pads at r 35, 1.0 mm gap, ±135° clearance, mast-top clash re-check; 3 spare camera brackets |
| CR-M3 | mast | SHOULD | foot_tie_mx as 25 × 25 × 3 aluminium angle, 4× M5 in the -X slot, stop bolt under its lower edge |
| CR-E4 | elec + fw + mast | SHOULD (optional) | Nut-separation switch on J5 pins 1-2 → GPIO14; firmware stops lowering on separation |
| CR-E3 | elec / fw / mast | — | T2 also measures stall thrust (luggage scale) and resolves the torque convention; record it in `motors.json` |
| CR-E1, CR-E2 | elec | CHECKLIST | F2 10 A only with the 75 kΩ fallback; ferrules everywhere |
| CR-M4 | mast + elec C8 | CHECKLIST | Mushroom tilted 45° on one bent aluminium tab |
| CR-B1 | base | CHECKLIST | Wheel hubs (V2); keep the T6/T8 shaft gate (3 g SF 2.5-2.9) |
| CR-SIM1 | sim | — | (a) Back-EMF / duty-1 limit on the wheel actuator. (b) Lift `stop_rating_N`, 5 mm lost motion, CR-M1 stop, self-locking hold (Tr8x2 fallback only; see section 20 / rev C5); TR8x8 brake creep is in `sim/reports/lift_tr8x8.md`. (c) Model DRIVE_OVERLOAD (in firmware) and TMC standstill hold (6.1 N). (d) Add the 0.20 m/s raised-speed cap to the e-stop scenarios |
| CR-SHEET1 | sheet | SHOULD | The total is $483.37. Add 1 spare SER0044 (+$15.90 → $499.27) **only if nothing else is to be bought**. Fix the notes to Humble / 22.04. No purchase is needed for any other fix (plate, standoffs, grubs, aluminium angle, fuses, ferrules, resistors and capacitors are lab or team stock) |
| CR-DOC | all | — | Section E |

## Files

- `plan/robustness_power_data/rail_profiles.py` → `rails_summary.json`, `spice/pwl/*.pwl`.
- `plan/robustness_power_data/spice/gen_and_run.py` → `spice/power_profile_results.json`.
- `plan/robustness_power_data/robustness_calcs.py` → `robustness_calcs.json`. Rev 2 adds the torque-convention bracket, CR-M1 rev2 path, head pads, the CR-M2 strip, the arm sill SF and runtime.
- `plan/robustness_power_data/sim_autocart/`, `sim_ilim_fallback/`: rev 1 sim runs.
- `plan/robustness_power_data/rev2_checks/`: `estop_v0.20/0.25/0.30`, `mass13` (metrics only) plus logs.
- `plan/robustness_power_data/robustness_power_rev1.md`: rev 1 of this report.

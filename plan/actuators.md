# AutoCart: actuator sizing audit (rev 3, final, 2026-11-22; lift rev 4 TR8x8, 2026-11-23)

Scope: every actuator on the robot, sized against the team directives. The directives require margins of **≥ 2 dynamic and ≥ 3 holding**, using datasheet torque at the real voltage, current and speed, derated for heat and a low battery, and cross-checked against the MuJoCo logs.

Inputs: `cad/src/spec.py` (all decision blocks, FINAL FEATURE SET last), `plan/robustness_power.md` rev 2, `plan/crosscheck.md`, `plan/build_plan.md`, `cad/out/integration_report_final.md`, `cad/out/decision_{arm,lift,head,base}.md`, `elec/electrical_design.md` (incl. the 2026-11-22 changelog: 4 spare GPIOs 14/18/21/22, PWM_ELBOW on GPIO19 / J5:12), `elec/verify_motors.json`, `sim/harness/motors.json`, `sim/reports/dynamics.md` rev 2, `sim/reports/e2e.md`, and the per-scenario actuator logs in `plan/robustness_power_data/sim_autocart/*/metrics.json` and `sim_ilim_fallback/*/metrics.json` (`actuator_max_abs_force`, `stepper_min_sf`). Nothing outside `plan/actuators.md` was edited. Nothing was downloaded. Rev 1 hand calculations are re-run in a scratch script. **Rev 2 adds a MuJoCo actuator simulation** (section 8) of the current MJCF plus a real elbow hinge, so every mechanism is checked in motion, not only by hand.

**Rev 3 changes (lean pass, team asked to cut the bench time):**
- **Sim confirmed on the project version.** The actuator sim (section 8) was re-run under **MuJoCo 3.3.7 on gpu-4090** (24 s). Every deterministic number matches the 4.0.1 run within 5 %. The contact-chaotic sill cases scatter more, as expected. One correction: gripper slip needs a slightly higher μ in 3.3.7, so the dynamic (flip) slip SF is ≥ 2.1 rather than 3.0 (still ≥ 2 dynamic).
- **Gripper fixed by design, not by a thermal test.** Items are capped at **0.35 kg**. The servo then works at ≤ 50 % of hot stall (SF ≥ 2), and the 35-minute thermal gate is dropped. The lift, arm and elbow stay sized for 0.5 kg, which is conservative.
- **Arm drag decided.** Gate at **3.5 N** with one 5-minute test (BT-2b, 200 g). BT-2a is dropped. Waiver W-A1 accepts dynamic SF 1.5 at worst-case drag, because a lost step is re-zeroed on every retract. No eccentric tuning to a number. The 6 N cap stays.
- **Elbow fuse simplified.** One pin pair at r 8 (0°/150°), match-drilled through the disc and hub together. The r 6 pair and the break jig are gone.
- **Fail-safe switches get a recovery path.** A logged serial override per power cycle stops a bent lever from ending the demo.
- **Bench gates cut from ≈ 4-6 h to ≈ 1.5 h hands-on** (list at the end). Dropped: T2 current search, day-1/day-5 stall-thrust records, the 20 × 75 s thermal gate, the break jig, the timed swap, the day-0 backdrive measurement and the DRIVE_HOT counter.
- **New pan rule:** no pan motion during a sill or elevator crossing.

**Rev 2 changes:** MuJoCo actuator check of all six mechanisms (section 8): elbow flip, travel, sills, elevator, ramp, lift stroke, arm stroke, pan sweep and a gripper slip scan. Results: the elbow numbers are confirmed and the old open issue O8 is closed. The rev 1 axis labels for the elbow were swapped (the arm reaches sideways, so drive-direction shocks are the ones across the forearm); the bound was right anyway. **Two simple rules come out of it:** the arm runs at **50 mm/s** (this gives SF ≥ 2 with a 6 N cap that stays unchanged), and **the base never moves with an item in the gripper**, at any elbow angle. Pan speed stays at the contract defaults (90°/s, 3 rad/s²). The panel history was cut.

**Rev 1 changes:** elbow fuse redesigned (no key bypass, asymmetric pins, trip band set by a day-0 break test, drilled holes); **ELBOW_STOWED switch** added because the servo feedback cannot see a sheared fuse; elbow structure numbers fixed (bearing spacing, forearm section, stop radius, servo alignment); Amazon buying checklist for the elbow servo; concrete pin allocation; horn clocking and stop calibration procedure; **lift thrust window removed** (top-stop loop rated for the whole bracket instead); force gates turned into weight-based go/no-go tests; gripper hold time corrected to the real mission (≈ 60 s, not 15 s); feedback thresholds widened for the shared-ground offset; "limp" replaced by "follow the feedback"; driver Vref mix-up treated as a safety case; spares list.

**Datasheet sources (checked in rev 0):**
- DFRobot SER0044 / DSS-M15S wiki: **locking torque 11.5 kg·cm at 6 V and 12 kg·cm at 7 V**. Stall current 1.4 A at 6 V and 1.76 A at 7 V. Speed 0.18 s/60° at 6 V. 4.8-7.2 V. Metal gear, 270°, analog feedback 0-3.3 V, 25T spline.
- DFRobot FIT0185 (product 633): 12 V, 131:1, 83 rpm, no-load current 0.35 A, **stall 45 kg·cm, 7 A**.
- Pololu 37D 131:1 (the same gearbox family, #4756): **recommended continuous load 10 kg·cm (0.98 N·m), instantaneous limit 25 kg·cm (2.45 N·m)**.
- DFR1015: selectable 3.3/5/9/12 V buck, factory 5 V. **3 A bare, 5 A with heat dissipation**, 70 °C cut-off. **No 6 V setting**: every servo runs at about 5 V and sees about 4.8 V at stall.
- DS3218MG (listings only, no manufacturer datasheet): 18-19 kg·cm at 5 V, 21.5 kg·cm at 6.8 V. Fallback reference only.
- MT-1704HS168A: **no datasheet online.** 0.40 N·m holding kept as the estimate; T2 measures the real behaviour.

> **Headline finding.** The SER0044 is **not a 15 kg·cm servo.** Its datasheet gives 11.5 kg·cm at 6 V, which is about **0.94 N·m at 5.0 V, 0.90 N·m at the 4.8 V stall voltage and 0.77 N·m hot**. The MJCF and `motors.json` use 1.47 N·m (1.6x too high). Every servo number below uses **0.77 N·m as the design stall torque** and 0.90 N·m nominal.

---

## Summary table

| Actuator | Governing load | Capability (derated) | Dyn. SF | Hold SF | Verdict |
|---|---|---|---|---|---|
| Drive FIT0185 ×2, ILIM 2.99 A (day 0) | flat + ramp, 15.7 kg: 0.25 / 0.53 N·m per wheel | 1.75 N·m ILIM (1.60-1.91); curve 1.59 N·m at 0.25 m/s, 12 V | ramp 3.3 | n/a | **PASS for driving.** Crawl SF 1.24-1.75: **waiver stays**. Gearbox 71-78 % of instantaneous limit: **recommend accepting O1**. New: no dynamic brake above 0.10 m/s (brake torque 2.3-4.4 N·m) |
| **Lift NEMA 17 + TR8x8 (rev 4, 2026-11-23)** | SO-100 36.5 N → 0.072-0.085 N·m at η 0.65-0.55 | **~1.0 A RMS (set by T2)**: pull-out ≈ 0.19 N·m if the 12 V bus allows it at 360 rpm (≈ 11.8 V needed) | **2.2-2.6 at 48 mm/s, 1.0 A** (1.35-1.6 at 0.6 A: FAIL) | powered ≥ 4 (standstill half current); **unpowered: none (not self-locking) → coil-short brake, creep ~1-2 mm/s, gate < 5 mm/s (T1b)** | **PASS only after T2** at 48 mm/s and ~1.0 A; if pull-out is voltage-limited, ship **32 mm/s** (240 rpm, ≈ 8.5 V, same SF). Every e-stop re-homes the lift. Stall bracket 110-220 N at 1.0 A < the 317 N the ≥ 950 N loop was rated for. Section 2.0 |
| Lift NEMA 17 + Tr8x2 (fallback, `lift_screw: tr8x2`) | 30 N → 0.032 N·m at η 0.30 | 0.6 A RMS: pull-out at 360 rpm ≈ 0.114 N·m | 3.6 at 12 mm/s | powered 26; unpowered by T1 | **PASS at 12 mm/s, current set to 0.6 A directly.** No thrust window: the top-stop loop is rated ≥ 950 N (3× the 317 N worst bracket). Lowering stall solved by CR-M1 + nut switch (MUST) |
| Arm NEMA 17 + GT2 20T | drag ≤ 3.5 N (gate) + 0.27 N accel at 50 mm/s, 0.2 m/s² | 6 N tip-safety cap, ≈ 5.8 N at 50 mm/s | **1.5** at the 3.5 N gate, ≥ 2.0 if drag ≤ 2.6 N | 3-4 N standstill vs 4.5 N sill shocks (sim) | **PASS with waiver W-A1** (rev 3): one BT-2b run proves ≥ 2 N reserve; a lost step is benign and re-zeroed on every retract |
| Head pan SER0044 | C270 ≤ 0.17 N·m (sim); iPhone centred ≤ 0.25; slew at 90°/s, 3 rad/s² ≤ 0.35 (sim, conservative damping) | 0.77 N·m | ≥ 2.2 | C270 4.5; iPhone centred 3.1 | **PASS with the C270** at the contract defaults (≤ 90°/s, ≤ 3 rad/s²), **pan still during sill / elevator crossings** (sweeping: 0.46 N·m, SF 1.66); iPhone only with CG ≤ 15 mm from the axis. Yaw shove backdrives by design; external yaw stop at ±120° = M5 bolt + TPU sleeve (CR-MECH1), soft ±117° |
| Gripper SER0044 | **item ≤ 0.35 kg (rev 3)**: grip 3 m g /(2 μ) = 8.0 N at μ 0.64, 6.1 N at μ 0.84 | 0.77 N·m → 16 N at the 48 mm lever | ≥ 2 | servo **≥ 2.0** (pad μ ≥ 0.64, tilt ≥ 33°), 2.6 at μ 0.84; slip SF 3 static by the 1.05 kg hang test, **≥ 2.1 dynamic** in the sim flip | **PASS by design** with the item cap, tilt test and hang test; servo ≤ 50 % of hot stall for the ≈ 60 s hold, so no thermal gate |
| **Elbow (team-bought)** | hold ≤ 0.20 N·m with load routing; sim: loaded flip 0.26, stowed travel 0.19-0.22 N·m | **SER0044: 0.77 N·m** | **2.3** (mid-flip + 2 m/s² bump), 3.0 (flip, sim), 3.6-4.6 (travel, sim) | **3.85** routed | **2nd SER0044 (plus a spare). Buy spec: ≥ 9.6 kg·cm at 5.0 V.** Adequate only with R-E1..R-E10. MG90S fails. The sim (3.3.7 and 4.0.1) shows a fast flip (SF 1.5), an un-ramped flip (item thrown) and travel with an item (SF 1.1-2.0) all fail, so those are hard interlocks |
| Servo 5 V rail (DFR1015) | ≤ 2.5 A planned; 3.6 A all stalled | 3 A bare / 5 A heatsinked | — | — | **PASS with** the heatsink, one servo moving at a time, 18 AWG J12; one G6 run (stall + 5 holds) |

---

## 1. Drive: FIT0185 ×2 (131:1) on DRV8871

**Motor model** (vendor data, checked against `motors.json`): T_stall 4.41 N·m, I_stall 7.0 A, I0 0.35 A; R = 1.71 Ω, Kt = 0.664 N·m/A at the output, ke = 1.31 V·s/rad, ω0 = 8.69 rad/s (83 rpm). Wheel radius 45 mm; no-load 0.39 m/s at the 12.0 V effective drive (duty cap min(1, 12/VSW)).

**Torque at the current limit:**

| ILIM | Current (tolerance) | Wheel torque | Pair force (r 45 mm) |
|---|---|---|---|
| Stock 30 kΩ | 2.13 A (1.95-2.32) | 1.18 N·m (1.06-1.31) | 52 N |
| **75 kΩ ‖ 30 kΩ = 21.4 kΩ (day 0)** | **2.99 A (2.76-3.22)** | **1.75 N·m (1.60-1.91)** | 78 N, traction-capped ≈ 66 N on μ 1 |

**Torque-speed curve** (available wheel torque, N·m):

| v (m/s) | 12.0 V | 11.5 V | 11.0 V (near BATTERY_LOW, loaded) |
|---|---|---|---|
| 0.10 | ILIM (curve 3.28) | ILIM | ILIM |
| **0.20** | **ILIM** (curve 2.16) | **ILIM** (1.96) | **1.77 ≈ ILIM** |
| 0.25 | 1.59 | 1.40 | 1.21 |
| 0.30 | 1.03 | 0.83 | 0.64 |

At 0.20 m/s the drive is still ILIM-limited at every pack voltage; at 0.25 m/s a low battery loses 30 % of the torque. **Rev 1: cross sills at 0.20 m/s (±0.02), not 0.20-0.25** (impact energy also 36 % lower).

**Demand:**

| Case (mass) | Force | Torque per wheel | SF at 1.75 N·m | SF at 1.18 N·m (stock) |
|---|---|---|---|---|
| Flat, Crr 0.03, 0.4 m/s², 11.7 / 15.7 kg | 8.1 / 10.9 N | 0.18 / 0.25 | 7.0 | 4.7 |
| 1:12 ramp + the above, 15.7 kg | 23.7 N | 0.53 | **3.3** | 2.2 |
| Crawl over 13 mm threshold / 6 mm lip / elevator +10 mm, μ 1 (sim tausweep) | — | 1.0-1.4 | **1.24-1.75** | 0.84-1.18 |
| Same at μ 0.5 | — | traction-limited ≈ 1.0 | more torque does not help | — |

- Sim: every terrain run sits at ILIM 0.03-0.33 s per crossing (`terrain_summary.json` peak 1.28-1.74 N·m). Stuck runs 2-5 s, and DRIVE_STALL / DRIVE_OVERLOAD trip.
- **Verdict:** driving, ramps and controlled stops pass SF ≥ 2 by a wide margin. Terrain crawl SF 1.24-1.75: **the spec waiver stays** (momentum, square approach). Elevator at μ 0.5 is traction-limited.

**Gearbox** (0.98 N·m continuous, 2.45 N·m instantaneous):
- ILIM 1.75 N·m (max 1.91) is 71-78 % of the instantaneous limit (SF 1.28-1.40), for ≤ 0.33 s per crossing and a 1 s firmware cap. **Recommendation: the team accepts O1.** It buys the elevator, which is the top terrain priority.
- Continuous ≤ 0.98 N·m, i.e. ≤ 1.83 A mean per motor (cruise ≈ 0.6 A).
- **ILIM is the gearbox fuse: never below 21.4 kΩ (never above 3.0 A).**

**Braking and shock (rev 1).** ILIM does not regulate a short-circuit brake. With IN1 = IN2 = HIGH (or a slow-decay duty step to 0) the motor current is ke·ω/R:

| v at brake | Brake current | Wheel torque | vs 2.45 N·m limit |
|---|---|---|---|
| 0.10 m/s | 1.7 A | 1.13 N·m | OK |
| 0.20 m/s | 3.4 A | 2.26 N·m | at the limit |
| 0.25 m/s | 4.3 A | 2.83 N·m | **over** |
| 0.39 m/s | 6.6 A | 4.41 N·m | **over** |

- Reflected rotor inertia (estimate, rotor J ≈ 1.5e-6 kg·m² × 131²) is ≈ 13 kg per wheel at the tread. An abrupt wheel stop (wall, sill edge) is bounded only by tyre slip ≈ 1 × 55 N × 0.045 ≈ 2.5 N·m, at the instantaneous limit. The bumper foam takes the body energy (robustness B4).
- **Rules (R-D6):** every commanded stop uses the 0.4 m/s² ramp; faults and e-stop **coast** (already the case); **never brake (IN1 = IN2 = HIGH) above 0.10 m/s**.

**Thermal at 2.99 A:** DRV8871 5.1-7.2 W, thermal shutdown in an estimated 3-5 s from cold → **DRIVE_OVERLOAD window 1 s**. Motor copper 15.3 W, ≤ 1 s per event. The 1 s DRIVE_OVERLOAD cap and the 0.33 s real dwell per crossing keep both well inside their limits. **Rev 3: no DRIVE_HOT counter** (a mission has a handful of crossings, not one per few seconds).

**Battery and fuse:** 2 × 3.22 A + ≈ 1 A other, against BMS 10 A / F2 10 A: **PASS**.

**Spare:** the FIT0185 is the only actuator with no spare. **Buy one spare FIT0185 (≈ $16.50) and one spare Adafruit DRV8871 in the same team order as the elbow servo** (outside the Build18 budget); hub and 75 kΩ pre-fitted.

---

## 2.0 Lift rev 4 (2026-11-23): TR8x8, 4x speed, not self-locking

User decision (spec.py "LIFT SCREW -> TR8x8"): **TR8x8** (lead 8 mm, 4-start), bought out of pocket; the Tr8x2 stays on the
Build18 order as the fallback (`lift_screw: tr8x2` in `sw/constants.yaml`, one line). Section 2 below is the Tr8x2 audit,
kept as the fallback reference. Hand calculations, same motor model as section 2 (0.40 N·m at 1.68 A, pull-out 0.56 x hold).

**Screw.** d2 ≈ 7 mm, lead angle **20.0°** (Tr8x2: 5.2°).

| Screw μ | Raising η | Back-drive η | Unpowered back-drive torque, 3.03 kg − 5 N drag |
|---|---|---|---|
| 0.06 | 0.83 | 0.81 | 26 mN·m |
| 0.12 | 0.71 | 0.63 | 20 mN·m |
| 0.20 | 0.59 | 0.40 | 13 mN·m |
| 0.25 | 0.53 | 0.26 | 8 mN·m |

Self-locking would need μ > tan 20° · cos 15° = 0.35: **never**. The NEMA 17 detent (≈ 10-20 mN·m) may or may not hold it.

**Load (SO-100, the heavier module).** 3.03 kg lifted + 6.8 N drag = **36.5 N** (mast_report `lift.screw.by_module`).
Torque 36.5 × 0.008 / (2π η) = **0.072 N·m (η 0.65) - 0.085 N·m (η 0.55)**, about 2x the Tr8x2 (4x lead, ~2x efficiency).
Acceleration 0.15 m/s² adds < 2 % (rotor + screw ≈ 8 × 10⁻⁶ kg·m², 118 rad/s²).

**Available at 360 rpm (48 mm/s, the same rpm and step rate as 12 mm/s on the Tr8x2):**

| I_rms | Pull-out | Bus volts needed at 360 rpm (EMF 6.3 + IR + IωL) | SF at 0.072-0.085 N·m |
|---|---|---|---|
| 0.6 A | 0.114 N·m | ≈ 9 V | **1.35-1.6: FAIL (≥ 2 dynamic)** |
| 0.8 A | 0.152 | ≈ 10.4 V | 1.8-2.1 |
| **1.0 A** | **0.189** | **≈ 11.8 V: marginal at 11-12 V (voltage-limited near BATTERY_LOW)** | **2.2-2.6** |
| 1.0 A at 240 rpm (32 mm/s) | 0.189 | ≈ 8.5 V | 2.2-2.6, full current reachable |

**Rules (rev 4):**
- **R-L1'** Run current from **T2**: expected **≈ 1.0 A RMS** (Vref ≈ 1.41 V on the 0.11 Ω sense), heatsink on (already fitted),
  motor < 70 °C after T6. If T2 shows the 1.0 A pull-out is voltage-limited at 48 mm/s, set `lift_screws.tr8x8.vmax` to
  **0.032** (240 rpm). Never ship below dynamic SF 2: **a stall while raising now drops the carriage** (the load back-drives
  the screw through a slipping, still-powered motor), where the Tr8x2 simply stopped.
- **Crash bracket at 1.0 A:** stall thrust 2π T η / L = **110-220 N** (rms η 0.59 → peak η 0.83), below the 317 N the
  top-stop loop (≥ 950 N) was rated for. R-L4 unchanged.
- **R-L6 (new) power-off:** fail-safe **coil-short brake** (elec: 2 spare e-stop relays, NC contact shorts each phase when
  the e-stop loop drops). Shorted-phase damping ≈ Ke²/R = 0.17² / 1.9 Ω ≈ 0.015 N·m·s/rad → creep **≈ 1-2 mm/s** with the
  table's 8-26 mN·m (detent and stiction only slow it). Without the brake (open phases): ≈ 0.9 s to the bottom at ≈ 1.5 m/s
  and the rotor above 10 000 rpm pumps back-EMF into BUS_SW. Gate: **bench T1b creep < 5 mm/s or stop** (revert to Tr8x2).
- **R-L7 (new) firmware:** every e-stop un-homes the lift (`G::LIFT_SELF_LOCKING = false`); the mission re-homes it.
- **R-L5** lubricant: still lithium/white grease (wear); the self-lock argument against PTFE/oil no longer applies, but
  lower μ only speeds the creep (μ 0.06 ≈ 2.2 mm/s, inside the gate).
- **R-L3** nut switch: at 48 mm/s the 25 ms debounce adds 1.2 mm, so the stop lands 2.2-4.2 mm into the 5 mm lost
  motion. Check in T4c at the ship speed; drop the debounce to 20 ms (`interlocks.nut_debounce_ms`) if it runs out.

## 2. Lift: MT-1704HS168A + Tr8x2, direct at the mast foot (fallback since rev 4)

**Screw.** Tr8x2, single start, mean Ø ≈ 7 mm, lead angle 5.2°.

| Screw μ | Raising efficiency η | Lowering torque at 25 N |
|---|---|---|
| 0.10 | 0.46 | 1 mN·m |
| 0.12 | 0.42 | 3 mN·m |
| 0.20 | 0.30 | 10 mN·m |

Self-locking above μ 0.088. Lowering in free air needs almost no torque.

**Load.** Carriage + adapter 0.40 kg, arm 1.48 kg, elbow assembly +0.15 kg, payload 0.5 kg: **2.53 kg = 24.8 N + 5 N V-wheel drag = 30 N.** Torque needed 30 × 0.002 / (2π × 0.30) = **0.032 N·m** worst case.

**Available** (holding ∝ I_rms with 0.40 N·m at 1.68 A; peak convention √2 higher):

| I_rms | Holding (rms / peak conv.) | Pull-out at 360 rpm | Stall thrust bracket (η 0.30 rms → η 0.50 peak) |
|---|---|---|---|
| 0.40 A | 0.095 / 0.135 N·m | 0.076 | 90-212 N |
| 0.55 A | 0.131 / 0.185 | 0.105 | 123-291 N |
| **0.60 A (ceiling, rev 1)** | **0.143 / 0.202** | **0.114** | **135-317 N** |

At 12 mm/s (360 rpm): back-EMF ≈ 6.3 V, IωL ≈ 4.5 V, IR ≈ 1.4 V → ≈ 9 V vector sum, under 12 V even at BATTERY_LOW. Full current is reachable. At 20 mm/s it needs ≈ 14 V (derate ≈ 0.5).

**Margins at 0.6 A:**

| Case | SF | Requirement |
|---|---|---|
| Dynamic at 12 mm/s | 0.114 / 0.032 = **3.6** | ≥ 2 PASS |
| Dynamic at 20 mm/s | 0.5 × 0.143 / 0.032 = **2.2** | marginal, bench-gated only |
| Holding, powered | **26** | PASS |
| Holding, unpowered (e-stop) | self-lock 1.37-2.28 + detent | **lubricant-dependent; T1 is the proof**; no PTFE or oil |

**Sim cross-check.** Lift force 30.7 N static; 31-46 N on drives and stops; 55.5-56 N peak on 30° sill shocks (screw self-lock carries it). `reach_high/low_shelf` stepper SF 2.97 at 0.5 A, consistent. Crash scenarios 186 N at the stops.

**Crash into the stops (rev 1: no thrust window).** Rotor KE at 360 rpm ≈ 4 mJ, so crash force = stall thrust, 135-317 N at 0.6 A. Rev 0 asked the builders to tune the current into a 90-150 N window. That window has a ratio of 1.67, the same as the η 0.30-0.50 friction spread, so it would drift out as the nut runs in. Rev 1 makes the structure take the whole bracket instead:
- **Top stop is a fault-only event.** Firmware soft max is 960 mm, the stop is at ≤ 971.6 mm compressed, and homing is down-only. It is reached only after a lost count.
- **The top-stop closed loop** (nut → wing → EVA pad → top-block floor → 608 → Ø3 steel cross-pin → screw) **and the L3 mid-stroke path** (screw → collar → 608 → top block → 2 T-nuts, slip 2 × 500 N) **are rated ≥ 950 N = 3 × 317 N.** Check: printed parts in pure compression (≈ 4 MPa at 950 N, SF > 10); Ø3 steel pin in double shear ≈ 4 kN; T-nut slip 1000 N (SF 3.15); the 608 is the serviceability limit (≈ 0.68 kN permissible static axial ≈ 0.5 C0; above that it brinells and runs rough, it does not fail), SF 2.1 on serviceability, fault-only. **Current is capped at 0.6 A** so that the bracket never exceeds 317 N.
- The "< 150 N" figure stays only as information for the arm-bracket / top-cap case (videos #11), which the 960 soft max already avoids.
- **T2 is a short functional gate** (R-L1, rev 3): the current is **set to 0.6 A directly** (the structure is rated for the whole bracket at 0.6 A, so searching for a lower current buys nothing). **3 full strokes with 3× load** must finish with end error ≤ 0.1 mm. If it fails, the fix is friction (grease, screw alignment, V-wheel preload), never more current. No stall-thrust records.

**Lowering stall.** Past the 5 mm lost motion the nut pulls the carriage down with the full stall thrust plus 25 N, and the reaction pulls the screw up through the coupler into the motor shaft (SF 0.05-0.12 today). The fix is by construction:
1. **CR-M1 thrust plate (MUST)**, rev 1 details:
   - 42 × 42 × 3 aluminium plate with a **9 mm U-slot open to one edge** (fits and comes off with the screw installed), on 4× 30 mm M3 F-F standoffs on the motor holes, Loctite 243.
   - **One loose steel shim washer (DIN 988 8 × 14 × 0.5, or a plain M8 washer if the z-stack allows) between the coupler top and the plate**, so the rubbing face is steel on aluminium rather than aluminium on aluminium (which galls), through T4 and service life.
   - **Gap by go/no-go feeler, with the washer in place: 0.10 mm feeler slides, 0.30 mm feeler does not.** The gap exists so the plate engages before the NEMA wave washer bottoms out; that note is written on the plate.
   - **Assembly order:** (a) plate fixed on its standoffs; (b) 0.10 mm shim between washer and plate; (c) coupler pushed up to pinch it, motor-side set screws tightened on the flat; (d) shim out; (e) screw hangs on its top 608, screw-side set screws tightened in the thread groove; (f) feeler check; (g) paint-mark the coupler on both shafts.
   - Coupler: clamp type or two set screws seated in the thread groove on the screw side; **pull-test the screw-side joint to 350 N** (luggage scale, peak hold) before T4.
   - The 4 plate screws must be reachable from above with a straight key with the carriage parked at z ≥ 450; firmware provides a **service jog** (serial command, no ROS needed) to park it there.
2. **Nut-separation switch (MUST)**, rev 1 details:
   - Team-stock V-15-size lever microswitch (M3 holes on 22.2 mm pitch) in a printed pocket with **fixed holes, no slots**. The lever rides on the nut flange; the pocket depth sets the 2 mm trip.
   - **Contacts COM + NO, closed while the nut is seated.** A broken wire or unplugged J5 reads "separated" → lowering refused (fail-safe).
   - Wiring: **J5:1 (signal) / J5:2 (GND) → GPIO18**, 10 kΩ pull-up (J5 pins 1-4 have been empty since rev C2; GPIO18 is spare since I2C bus B was removed).
   - Firmware: acted on only during lowering moves, 20-30 ms debounce (the gravity-seated nut bounces on sills), fault name **LIFT_NUT_SEPARATED**. The "switch disabled" half of T4 uses the same override command.
   - Bring-up check: unplug J5, command lowering, it must be refused.
   - **No bypass plug** (a bypass left in silently removes the protection). A spare switch is pre-wired with its connector (swap ≤ 5 min).
   - **Recovery (rev 3):** a serial command `OVERRIDE NUT_SEATED` disables the check until the next power cycle. It is logged and shown as a warning in HELLO/status. CR-M1 remains the backstop while it is overridden, so a bent lever cannot end the demo.
- With both fitted, the lowering stall is a 25 N event. CR-M1 is the backstop if the switch fails.

**Thermal:** TMC2209 at 0.6 A ≈ 0.25 W with heatsink; motor ≈ 1.2 W running. PASS.

---

## 3. Arm: MT-1704HS168A + GT2 20T on a V-wheel carrier

**Drive.** Pulley r = 6.37 mm, 40 mm/rev. 100 mm/s = 150 rpm (speed derate ≈ 0.9).

**Moving mass with the elbow:** 0.63 kg + 0.20 kg elbow assembly + 0.5 kg payload = **1.33 kg**.

**Resistance (estimate):**

| Item | Force |
|---|---|
| 4 V-wheels, Σ normal ≈ 54 N × rolling coefficient 0.03-0.05 (Delrin in V-groove) | 1.6-2.7 N |
| Idler + belt flex | 0.3-0.5 N |
| Rolling ribbon + wrist USB + servo leads | 0.5-1.0 N |
| Acceleration 0.3 m/s² × 1.33 kg | 0.4 N |
| **Total** | **2.8-4.6 N** |

**Capability:** `arm_stall_N = 6.0` (tip-over interlock value, against the 10 N tip-force limit at high reach), ≈ 5.4 N at 100 mm/s. **Dynamic SF = 1.2-1.9 at 100 mm/s: not ≥ 2, and the cap is not raised** (a 7 N cap would leave only SF 2.1 against the 14.6-15.8 N tip force of the corner-caster base).

**Run the arm at 50 mm/s and 0.2 m/s² (rev 2).** At 75 rpm the stepper keeps ≈ 96 % of its torque, so the cap is ≈ 5.8 N. The acceleration force drops to 0.27 N with a 0.5 kg item. A full 339 mm stroke takes 7 s instead of 3.4 s. Sim (section 8, both MuJoCo versions): at 100 mm/s the peak demand is 6.2 / 4.2 / 0.9 N with 4.2 / 2.6 / 0 N of drag. **Drag is what matters.**

**Rev 3 decision on drag: gate at 3.5 N, accept waiver W-A1, no tuning to a number.** The estimate (2.8-4.6 N) would fail a 2.6 N gate on paper, and the only fix for that is eccentric preload tuning, which the rules forbid as a finicky adjustment.
- **Gate:** drag ≤ 3.5 N. Dynamic SF = 5.8 / (3.5 + 0.27) = **1.54 at the gate**, ≥ 2.0 if the real drag is ≤ 2.6 N.
- **W-A1 (waiver, below the SF ≥ 2 rule):** the consequence of a stall is a lost step: the TCP stops short, the wrist cam sees it, and every retract re-zeros on the home switch. Nothing breaks and nothing tips.
- **The cap is not raised.** A 7 N cap would still give only SF 1.78 at a 3.5 N drag and costs tip margin; the team may revisit it as a safety decision, but nothing here needs it.

**Step loss is made harmless, and drag is checked with one test.**
1. **Re-zero every pick cycle:** every payload retract ends at r = 0 on the home switch and pad, so a lost step never accumulates past one cycle (in addition to the re-home after every sill, CR-SW1).
2. **Low drag by construction:** only the two lower wheels on eccentrics, set once to "wheel turns with the carrier but has no visible play", then paint-marked. Hang the wrist USB and the ribbon in **one supported rolling loop**, so the cable force does not change along the stroke.
3. **BT-2b, the only drag test (≈ 5 min; repeat after any wheel, belt or driver swap):** Vref at the 6 N setting, 0.5 kg in the gripper, a **200 g weight** (2.0 N, kitchen-scale checked) on a string over a smooth bar opposing extension. 20 full strokes at 50 mm/s and 0.2 m/s²: re-home error < 0.5 mm. A pass shows capacity ≥ drag + 0.27 N + 2.0 N, i.e. **drag ≤ 3.5 N with ≥ 2 N in reserve**. If it fails: cable loop and wheel alignment first, then eccentric preload; never the cap.
- Sim cross-check: `reach_high/low_shelf` arm SF 3.12 / 2.80 with the sim's 2.1 N drag; consistent.

**Arm stall (tip interlock) check, weight-based:** at 20 mm/s the arm, pulling a string from the gripper over a smooth bar, must **stall at 600 g** (5.9 N at the tip, against the 10 N tip limit). Run after every driver change, before the robot is allowed to reach.

**Driver mix-up is a safety case (rev 1).** Lift (≈ 0.6 A) and arm (≈ 0.35 A, tip interlock) use identical StepSticks in identical sockets. A swap gives the arm ≈ 60 N against a 10-15.8 N tip force.
- Paint driver and socket the same colour (**lift blue, arm yellow**), with a pin-1 dot on both (a reversed StepStick dies).
- Dab paint on each pot after setting. Write **both Vref values in mV on the tray lid** (not only on the driver, which is the part that gets replaced).
- **Pre-set the spare TMC2209 to the ARM value** and label it "SPARE = ARM Vref; re-run T2 if used on lift". A spare in the wrong socket is then weak, never strong.
- Bring-up line: after any driver change, the 600 g arm-stall check must pass before the robot reaches.

**Holding (waiver kept).** TMC standstill hold ≈ 3-4 N vs 4.4-6.0 N sill shocks (rev 2 sim, no drag helping: 4.5 N on a 13 mm sill, 3.6 N on the elevator at 15°). Consequence is benign: lost steps onto a TPU pad, then re-home. Cross every sill with the carrier at the retract stop.

**Crash into the stops:** 0.1 m/s × 1.33 kg into TPU (≈ 50 N/mm): 26 N + 6 N stall vs 210 N stop rating, SF 6.5. With a mis-set Vref (63 N + 26 N): SF 2.4. **Belt** GT2 6 mm at ≤ 10 N: SF > 10.

---

## 4. Head pan: SER0044, direct drive

**Capability:** 0.90 N·m nominal at 4.8 V, **0.77 N·m hot**. Slew ≤ 120°/s.

**Inertia:** C270 + bracket ≈ 2.4e-4 kg·m²; iPhone centred ≈ 6.6e-4; iPhone CG 40 mm off-axis ≈ 1.1e-3.

| Load (N·m) | C270 | iPhone centred | iPhone 40 mm off |
|---|---|---|---|
| Firmware slew 10 rad/s² | 0.002 | 0.007 | 0.011 |
| Cable drag (USB U-loop) | 0.02-0.05 | 0.02-0.05 | 0.02-0.05 |
| Base yaw + braking × m·r | 0.02 | 0.01 | 0.03 |
| Robot nod 6.7° | ≈ 0 | ≈ 0 | 0.013 |
| **Sim peak, 30 scenarios** | 0.17 (people collision) | ≈ 0.20-0.25 | ≈ 0.43 |
| **Hold SF (0.77 / peak)** | **4.5** | **3.1** | **1.8 FAIL** |

Dynamic SF ≥ 10 by hand. **Rev 2 sim:** the MJCF gives the pan a joint damping of 0.2 N·m·s/rad, which stands in for gear and cable drag and is conservative. With it, a ±130° sweep needs **0.44 N·m at 120°/s / 10 rad/s² (SF 1.8)**, 0.23 N·m at 60°/s, and ≈ 0.35 N·m at the **contract defaults 90°/s, 3 rad/s² (SF 2.2)**. Rule: pan ≤ 1.57 rad/s and ≤ 3 rad/s² (the existing CONFIG defaults; never raise them). **Rev 3 rule: no pan motion during a sill or elevator crossing.** Sweeping at 120°/s over the 13 mm sill the pan peaks at **0.46 N·m (SF 1.66)** in both MuJoCo versions; held still it sees 0.04-0.07 N·m (SF ≥ 11). **R-H1:** iPhone clamp puts the phone CG within 15 mm of the pan axis. The clamp has an embossed centre line and the cradle a mark at the pan axis; line up the marks (the camera bump moves the CG off the phone's outline centre).

**Shove.**
- Tilt shove (50 N at the camera top, 4.3 N·m): carried by the CR-H1 pad ring, never the servo bearings.
- **Yaw shove** 50 N at r 50 = 2.5 N·m ≈ 3× stall: **backdrives the servo by design.**
- **(rev 1) External yaw stop.** The decision_head stop ring is a tilt ring, not a yaw stop, so today a yaw shove at end of travel lands on the servo's internal stop. ~~PETG lug at ±133°, 2.5 N·m~~ **Superseded (mechanisms.md CR-MECH1/2):** a hand shove hits the stop with 5.6-6.4 N·m. The yaw stop is at **±120°** (head rev 3.3) and is built like the elbow stops: M5 striker at r ≈ 35 mm against an M5 stop bolt with a TPU 95A sleeve (181 N vs 557 N, SF 3.1). Soft limit **±117° (pan.limit 2.0420)**.
- **(rev 1) Follow-the-feedback rule** replaces "PWM off": if |cmd − FB| > 15° for 300 ms, set cmd = measured FB (the servo stops fighting), hold 1 s, then ramp back. It works whether or not the servo goes limp without pulses, and it never detaches PWM while armed (elec rule). It **replaces the old pan stall rule (5°/1 s)**: one rule, one fault code (SERVO_DEFLECTED).
- **Proof is the shove test only (rev 3):** the 50 N head shove (T5) plus 10 yaw shoves at end of travel. The servo survives or the sacrificial bracket cheeks break first; either result passes. The day-0 backdrive measurement is dropped (it only predicts what T5 shows).
- Camera bracket cheeks stay the sacrificial element (3 spares).

**Backdrive at e-stop:** relay cuts servo power; gear drag 0.1-0.3 N·m holds the head against ≤ 0.05 N·m cable torque.

---

## 5. Gripper: SER0044, single-acting jaw

**Capability:** 0.77-0.90 N·m → **16-19 N at the 48 mm grasp centre**; 51-60 N at the 15 mm stop radius (stops rated 60 N).

**Rev 3: item mass capped at 0.35 kg.** The demo items (Ø40 × 120 can, tea box) weigh 0.1-0.25 kg. Grip for slip SF 3: F = 3 m g / (2 μ).

| Pad μ (day-0 tilt test) | Grip needed, 0.35 kg | Servo torque | % of hot stall | Servo SF | (for reference, 0.5 kg) |
|---|---|---|---|---|---|
| 0.60 | 8.6 N | 0.41 N·m | 54 % | 1.9 | 12.3 N, SF 1.3 |
| **0.64 (slip angle ≥ 33°, gate)** | **8.0 N** | **0.385 N·m** | **50 %** | **2.0** | 11.5 N, SF 1.4 |
| 0.84 | 6.1 N | 0.29 N·m | 38 % | 2.6 | 8.8 N, SF 1.8 |
| 1.0 | 5.2 N | 0.25 N·m | 32 % | 3.1 | 7.4 N, SF 2.2 |

- **Why the cap and not more tests:** at 0.5 kg the servo works at 55-76 % of hot stall for ≈ 60 s per high-shelf pick (lowering from 0.94 m at 12 mm/s), on a rail shared with two servos. Proving that needed a 35-minute thermal gate. At 0.35 kg and pad μ ≥ 0.64 the servo is at ≤ 50 % of hot stall, so **SF ≥ 2 holds by design** and the thermal gate is dropped.
- **If the team needs 0.5 kg items:** shorten the grasp lever from 48 mm to ≈ 35 mm (pivot moved 13 mm toward the grasp centre). That gives the same margins at 0.5 kg, but it changes the jaw geometry and the ≥ 100 mm opening (arm owner). The lift, arm and elbow below stay sized for 0.5 kg either way.
- **Close to contact, not to an angle.** Firmware closes until GRIP_FB lags the command by > 3° (contact), then adds a fixed over-travel. Grip force then does not depend on item-width error (≈ 2.5 N per mm with fin-ray stiffness).
- **Proof = two one-minute tests.** (1) **Tilt test** of the silicone pad on a can and a tea box: slip angle ≥ 33° (μ ≥ 0.64); the fixed finger gets a shallow V or two ribs so a can self-centres. (2) **Hang test:** grip a 50 mm tube with the real pads and **hang 1.05 kg (3 × 0.35 kg, kitchen-scale checked) for 15 s with no slip**; over-travel = smallest that passes + 1 mm. This is slip SF 3 static, measured directly. The sim flip (section 8) needs at most 1.44× the static μ (MuJoCo 3.3.7, worst grip force), so the dynamic slip SF is ≥ 3 / 1.44 = **2.1**.
- Firmware refuses nothing by weight (it cannot weigh); the item list for the demo holds only items ≤ 0.35 kg, and glossy or wet items are left out. GRIP_HOLD_LONG warning at 75 s stays.

---

## 6. ELBOW servo: what the team must buy and how it is built

**Geometry and mass:** yaw axis vertical at the carrier tip; forearm 130 mm to the TCP; gripper hung 50-70 mm below the carrier. Forearm 0.06 kg, gripper 0.167 kg (CG ≈ 100 mm out), wrist cam 0.025 kg, payload 0.5 kg at 130 mm. **J = 0.011 kg·m² with item, 0.0023 empty; m·r = 0.088 kg·m with item, 0.023 empty.** At 0° the forearm points along the reach (robot −y, towards the shelf), at 180° back over the basket. **The arm reaches sideways, so at 0° and 180° the forearm lies across the drive direction**: drive-direction shocks (sills, braking) act at full m·r·a on the servo, and reach-axis accelerations act along the forearm (≈ 0 torque). Rev 1 had the axis names swapped. Its 10 m/s² bound applied to the right physical case anyway, and the sim below confirms it.

**Gravity puts no torque on the servo** (vertical axis); the 608 pair carries all bending. Servo torque comes from:

| Load case | Torque (N·m) | Applies when |
|---|---|---|
| Own acceleration, firmware ramp 10 rad/s², ≤ 150°/s | 0.11 (with item); **sim incl. servo-loop transient 0.24-0.26** | each flip; dynamic SF 3.0 |
| Un-ramped servo step | saturates; 0.15 J at end of travel | **forbidden** |
| **Reach-axis accelerations** (arm start/stop 0.2-0.3 m/s²) | **≈ 0 at 0° and 180°** (along the forearm); sim 0.018 N·m during the arm stroke | arm moves |
| **Drive-direction shock in travel, stowed, empty** (across the forearm), bounded at 10 m/s² | 0.23 + 0.05 cable = **0.28**; **sim: 0.19 (13 mm sill, 0.20 m/s), 0.22 (0.30 m/s), 0.17 (elevator μ 0.5), 0.08 (hard stop)** | travel; dynamic SF 2.75 (bound) / 3.6-4.6 (sim) |
| **Mid-flip (90°) with 0.5 kg**: own accel + cable + 2 m/s² bump or lift stop | 0.11 + 0.05 + 0.18 = **0.34** | flip, base and arm stationary (interlock); dynamic SF 2.3 |
| Base yaw 2 rad/s² at ≈ 0.45 m | 0.10 / 0.02 | travel, empty |
| Arm pushing a finger into the shelf (6 N cap): driven finger at 95 mm / fixed finger at 25 mm | **0.57** / **0.15** | mis-aligned approach |

**Design load:** without load routing 0.6 N·m (driven-finger push governs); **with routing (R-E2) 0.20 N·m** (the driven-finger push goes into the 0° stop).

**Required stall torque (hot, 4.8 V):** with routing: hold 3 × 0.20 = **0.60 N·m**, dynamic 2 × 0.34 = **0.68 N·m** (mid-flip with a 2 m/s² bump, governing; sim without a bump 2 × 0.26 = 0.52). Cold at 5.0 V (÷ 0.82): **0.83 N·m = 8.5 kg·cm is the hard floor**. The buy spec below (0.94 N·m = 9.6 kg·cm at 5 V, i.e. the SER0044) keeps ≥ 13 % above that floor. Without routing: 1.8 N·m hot (≥ 22.5 kg·cm at 5 V), stall 2.5-3.5 A: the 5 V rail cannot feed it. **Rejected.**

| Servo | Hot torque at 4.8 V | Hold SF (≥ 3) | Dyn. SF (≥ 2) | Notes |
|---|---|---|---|---|
| MG90S (team spare) | 0.18 N·m | **0.9 FAIL** | 0.5 | no feedback |
| **SER0044 (2nd)** | **0.77 N·m** | **3.85 PASS** | **2.3 PASS** (mid-flip) | metal gear, 270°, feedback, same spline/horn/bracket/spare as gripper and pan, ≈ 1.2 A stall at 5 V |
| DS3218MG 270° (listing) | ≈ 1.45 N·m | 7.2 | 4.3 | no feedback, ≈ 1.9-2.3 A stall, different body; fallback only |

### R-E0: buying checklist (the team buys this on its own Amazon account)

**(a) First choice: DFRobot SER0044 = "DSS-M15S 270° metal gear servo with analog feedback" (4 wires: signal, +, −, feedback). Buy 2** (one fitted, one spare that covers gripper, pan and elbow). Check that the listing names the **DSS-M15S / 270° / feedback** version: the 180° DSS-M15 has no feedback wire and looks the same. If Amazon does not carry it, a personal DFRobot or DigiKey order is the same part; order today for lead time.

**(b) Only if (a) is impossible: a generic DS3218MG-class servo.** The listing must say all of: **"270 degree"** (the 180° variant is the common mis-buy), **25T**, **metal gear**, **torque quoted at 5 V or 6 V ≥ 9.6 kg·cm at 5 V**. Buy a 2-pack. Consequences the team accepts with it:
- No feedback: flip completion = ramp time + 0.3 s **and the ELBOW_STOWED switch** (R-E7); the follow-the-feedback rule is not available (stall watchdog 0.3 s instead).
- Stall ≈ 1.9-2.3 A: measure it on day 0. All-stalled sum must be ≤ 4.0 A (F6 5 A, heatsinked DFR1015); G6 is re-run with it.
- Fuse: the hot stall (≈ 1.45 N·m) is close to the SER0044 fuse band, so a blocked flip would shear pins. Scale the pin radius to ≈ 8 mm × stall / 0.94 N·m (≈ 12 mm) and check it with the R-E10 shear pull (scaled to 30 N).
- Body and horn-top height differ: **measure tab-to-horn-top on arrival, before the elbow bracket is printed.**

**(c) Same cart (team, outside the budget):** 3× 25T aluminium **clamping** disc horns (radial pinch screw); a bag of M2 × 10 PA66 screws (≥ 20); **1 spare Adafruit DRV8871 (#3190) and 1 spare FIT0185** (the only actuator without a spare); optionally 1 spare DFR1015. None of this changes the Build18 budget ($494.87).

**About the spec's "≥ 15 kg·cm":** that is the headline figure that listings quote at 6.8-7.4 V. The rail here is 5 V, so the figure that counts is the 5 V one. The SER0044 (11.5 kg·cm at 6 V, 9.6 at 5 V) meets the real requirement with SF 3.0 dynamic and 3.85 hold. A "15 kg·cm" servo that gives less than 9.6 kg·cm at 5 V does not.

**Exact minimum spec (any substitute):** standard size, 25T, metal gears, **≥ 0.94 N·m (9.6 kg·cm) stall at 5.0 V** (≥ 11.5 kg·cm at 6 V; read the 5-6 V figure, never the 7.4 V headline), ≥ 190° travel (270° preferred), runs at 4.8 V, **stall ≤ 1.8 A at 5 V (SER0044) / ≤ 2.3 A with the (b) consequences**, analog feedback strongly preferred.

### Elbow structure (numbers for the CAD owner, before printing)

- **Bearings (R-E8):** 2× 608 **≥ 25 mm apart centre to centre (30 if it fits)**, not stacked. At a 50 N tip shove each bearing sees ≈ 310 N (stacked 7 mm: ≈ 980 N). Seat pressure ≈ 2.0 MPa in PETG (stacked: 6.4 MPa, which creeps loose). Bearing C0 1.37 kN: SF 4.4. Axle: **M8 steel bolt** fixed to the aluminium carrier/yoke with a nyloc; bearing pockets ≥ 4 mm wall, printed bore-axis vertical.
- **Forearm:** design moment 50 N × 0.13 m + 0.8 N·m gravity ≈ **7.3 N·m at the hub**. Preferred: a **130 mm 2020 aluminium offcut** (stress ≈ 18 MPa, SF > 9). Printed alternative: section modulus **≥ 500 mm³** (20 × 20 box, 2.4 mm walls = 890 mm³; or 12 × 16 solid = 512 mm³), 4 perimeters, **printed lying on its side** so layers run along the length.
- **Stops (R-E1), one design:** striker = an **M5 bolt through the forearm hub at r 35-40 mm**; stop = **M5 bolt in the tapped end bore of the 2020 carrier or through a drilled hole with a nyloc** (never a T-nut loaded along the slot); pad = **printed TPU 95A sleeve, 5.2 mm bore × 9 mm OD × 10 mm long, captured under the stop bolt head** (cannot fall off, swaps in a minute). Contact is steel-TPU-steel; the print is only in compression under the bolt head. Design: 6.5 N·m shove → 186 N at r 35 (×3 = 557 N); M5 8.8 in shear ≈ 6 kN.
- **Servo mount (R-E8):** servo body on the **carrier side** (its lead does not cross the joint), on 4× M3 through **oversize Ø4.5 holes with fender washers** into metal captive nuts. Tighten last, horn engaged, after swinging the forearm 0-180° by hand, so 0.2-0.5 mm of print error does not side-load the spline. **Clamping 25T horn** (radial pinch screw reachable with a straight key), so a servo swap is 4 tab screws + 1 pinch screw, < 5 min, without touching the bearings.
- **Swing direction (R-E2)** must be frozen by `elbow_sweep.py` **before the hub is printed**, including: the arm rolling ribbon on the −Y side of the spine, the lift screw at y −159, and the base envelope (a 130 mm forearm through −Y reaches y ≈ −240 at 90°, ≈ 35 mm outside y −205; acceptable only because the flip happens with the base stationary). If −Y fails, mirror the gripper (rule: the large-offset finger pushes into the stop). The **125 mm elbow loop** goes on the side opposite the stop lug, above the hub, with a P-clip on the carrier and one on the forearm.

### Protection (R-E1 to R-E10, MUST)

1. **R-E1 metal hard stops** at 0° and 180° on the carrier, as specified above; the servo never meets a stop.
2. **R-E2 load routing:** at 0° the driven finger's shelf contact pushes the forearm **into** the 0° stop.
3. **R-E3 horn clocking and stop calibration.** The 25T spline goes on in 14.4° steps; one tooth off and a "2°" command holds stall on a metal stop (1.2 A on the shared rail).
   - Firmware **assembly-pose command** sends 1500 µs. Fit the horn with the forearm on a **printed 90° jig** (or scribe marks on hub and carrier).
   - **Calibrate the ends by feeler, not by angle:** step the pulse in 5 µs increments toward each stop until a **0.5 mm feeler between striker sleeve and stop** is just free; store both pulse widths and the ELBOW_FB readings at those points (CONFIG / `bridge.yaml`, beside gripper CONFIG 15-18). These are the soft ends (≈ 0.8° off each stop at r 37). Works for servos with and without feedback. Same jig method for the pan.
4. **R-E4 firmware ramp and interlocks (hard interlocks, not mission convention):** ≤ 10 rad/s², ≤ 150°/s (180° ≈ 1.5 s). The elbow moves **only with base and arm stationary**, never while the gripper is closing or the pan is moving. **Flip done = feedback settled (< 1° change in 150 ms) and within 8° of the command, and, for the stow move, ELBOW_STOWED closed.** Timeout 2.5 s → fault.
5. **R-E5 (rev 2, widened):** **no base motion with an item in the gripper, at any elbow angle.** The item is released into the basket first. Sim: a 13 mm sill with the item at 0° needs 0.78 N·m (SF 1.0); with the item at 180° it needs 0.39 N·m (SF 2.0, marginal).
6. **R-E6 torque fuse (rev 1).**
   - **Two M2 × 10 PA66 screws as shear pins between the aluminium horn disc and the forearm hub, at asymmetric angles (0° and 150°)** so the parts assemble only one way. **No key, no D-flat, no other torque path between disc and hub** (rev 0's keyed hub would have bypassed the fuse).
   - Holes **drilled Ø2.0 in both** the horn disc and the hub (≥ 6 mm deep in the hub), not printed clearance (0.2 mm slop at r 8 = 1.4° = 3 mm at the TCP, and it hammers the pins on every flip). Faces in contact (≤ 0.2 mm gap) so the pin shears instead of bending. Heads up, no nuts, retained by a printed snap cap over the horn disc rim. Holes are **through** in both parts, with a relief under the hub-side holes, so stubs push out with a 1.5 mm key **with the forearm installed** (the CAD owner shows this in a section render).
   - Strength: M2 PA66, 2.07 mm² stress area, 40-70 MPa shear (humid-dry): 83-145 N per pin; **2 pins at r 8: 1.3-2.3 N·m = 10-18 N at the tip.** The lower end is 1.4× the 0.94 N·m nominal stall (a blocked flip stalls, it does not shear); 6 N pushes (0.78 N·m) never shear it.
   - **Rev 3: one pin pair only (r 8 at 0° and 150°), match-drilled Ø2.0 through the horn disc and hub clamped together in one setup**, so the holes line up by construction and there is no alignment step. No r 6 pair, no break jig: the R-E10 pull is the proof. **If the pins have not sheared by 20 N at the tip, fit one pin instead of two** (0.65-1.15 N·m) and repeat the pull.
   - M2 is a deliberate exception to the M3/M5 rule. "NYLON M2 ONLY" embossed on the hub; 10 spare pins taped to the forearm; 1.5 mm key on the tool list.
7. **R-E7 ELBOW_STOWED switch (new, MUST).** ELBOW_FB is the servo's internal pot, upstream of the pins, so it **cannot see a sheared fuse**: the servo would report the setpoint while the forearm swings free. A team-stock roller-lever microswitch on the carrier (non-rotating side), pressed by the forearm lug at the 180° stow with 2-3 mm pre-travel so it closes from ≈ 175°. **Contacts COM + NO (closed when stowed)**, J5:14 → **GPIO21** with pull-up, return J5:11. A broken wire reads "not stowed" → base motion refused (fail-safe, fault **ELBOW_NOT_STOWED**; after a commanded stow with FB in tolerance it reads **ELBOW_FUSE_OPEN**: re-pin). **Firmware: no base motion unless ELBOW_STOWED.** **Recovery (rev 3):** serial `OVERRIDE ELBOW_STOWED` lets base motion use ELBOW_FB (stow within 8°) instead, until the next power cycle; logged and shown as a warning in HELLO/status. The switch sits in a fixed pocket; pre-travel is set by geometry, not adjusted. Also a free daily check: a paint witness line across horn disc and hub.
8. **R-E8 structure:** bearings, axle, forearm and servo mount as above; the servo spline carries torque only.
9. **R-E9 deflection rule:** follow-the-feedback (|cmd − FB| > 15° for 300 ms → cmd = FB, hold 1 s, ramp back), the same rule and fault code as the pan. Thresholds sit outside the ground-offset error (below).
10. **R-E10 bench "elbow bump" (rev 3, ≈ 15 min):** (a) **5 × 6 N** tangential at the tip in each direction at 0° and 180° (0.78 N·m ≈ hot stall): no shear, returns within 3°; (b) **one pull to 20 N** (2.6 N·m) away from the stop: the pins shear by 20 N, servo undamaged, ELBOW_FUSE_OPEN raised; re-pin; (c) **10 loaded flips** with 0.5 kg.

**Feedback accuracy (rev 1).** Feedback is 3.3 V / 270° = 12.2 mV/°, referenced to the servo ground, and gripper and elbow share the J12 return:

| Return | Gripper hold 0.9 A | + elbow 0.6 A | 2.4 A transient |
|---|---|---|---|
| 20 AWG (0.063 Ω) | 4.6° | 7.7° | 12.4° |
| **18 AWG (0.040 Ω, R-P3)** | **2.9°** | **4.9°** | **7.9°** |

Hence the 8° completion window, the 15°/300 ms deflection threshold and the two-point calibration above. Rev 0's 3° / 8°-100 ms rules would have faulted on every loaded flip.

**Thermal:** routed holding ≤ 0.20 N·m ≈ 25 % of stall (≈ 0.35 A): continuous-safe.

---

## 7. Servo 5 V rail: DFR1015 and three servos

**Per servo at 5 V:** ≈ 1.2 A stall, 0.08-0.1 A idle.

| State | Rail current | DFR1015 (3 A bare / 5 A heatsinked) |
|---|---|---|
| Gripper hold (≈ 0.65-0.9 A) + elbow flip (≈ 0.6 A) + pan idle | ≈ 1.6 A | OK |
| Gripper hold + elbow start (1.2 A) + pan shove (1.2 A) | 3.3 A | transient only |
| All three stalled | 3.6 A | needs the heatsink |

- J12 as a single 18 AWG pair (loop ≈ 0.08 Ω) → ≥ 4.8 V at 2.4 A.
- **R-P1:** stick-on heatsink **on the inductor/IC side** of the DFR1015 with thermal tape (not foam tape).
- **R-P2:** at most one servo moving at a time (worst planned ≤ 2.5 A).
- **R-P3 (one option, rev 1):** **J12 = one 18 AWG pair on the existing XT30**, split on the servo board into **two labelled, keyed headers** (gripper, elbow) with the 470-1000 µF capacitor. No new connector.
- **R-P4 (one run, merges the old R-G3):** G6 with all three servos stalled 2 s: ≥ 4.7 V at each servo, no cut-out. Then **5 gripper holds of 75 s (30 s rest) with a 0.35 kg item**: no slip, servo case and DFR1015 case < 60 °C by finger/IR thermometer.
- **R-P5 (new):** lock the DFR1015 output selector at 5 V (Kapton + hot glue, labelled). The SER0044 limit is 7.2 V, so the 9/12 V positions kill all three servos at once. Morning checklist and any buck swap: **measure the rail at the test point, 4.9-5.2 V, before J12 and J6 are plugged.**
- **Plugs:** each servo lead cut to reach only its own header, colour heat-shrink per servo (orange = elbow, per the build plan), feedback wire on its own 1-pin position next to its own PWM header. Every lead that crosses a moving joint (gripper servo across the elbow) goes through a **4-way servo extension (150-300 mm)** as the wear part, with a heat-shrink band over the joint; 3 spare extensions bagged.

---

## 8. Simulation check (rev 3): every mechanism in motion

**Model.** `sim/model/autocart.xml` (current generated MJCF), patched in the script without changing any sim file:
- a real **elbow hinge** (vertical axis at the carrier tip; forearm 0.06 kg; gripper 0.144 kg hung 70 mm below the carrier at 130 mm; wrist cam 0.025 kg; elbow servo + bearings 0.10 kg on the carrier);
- a free **0.5 kg item** (50 × 44 × 100 mm) held only by finger friction (conservative against the 0.35 kg cap);
- arm V-wheel drag as joint friction (0 / 2.6 / 4.2 N);
- drive with the FIT0185 12 V torque-speed curve capped at **ILIM 2.99 A = 1.75 N·m**, PI speed loop, 0.4 m/s².

Lift, arm, pan and elbow run as stiff position loops with **unlimited force, so the logged peak is the demand**, compared with the derated capacity: elbow and pan 0.77 N·m (SER0044 hot), lift 107 N (pull-out 0.114 N·m at 0.6 A, 360 rpm, η 0.30), arm 5.8 N at 50 mm/s (5.4 N at 100 mm/s). The gripper and wheels are force-capped, because their cap is their behaviour. Stock casters, rigid tyres. 2 ms step, noslip solver on.

**Rev 3: run on both versions.** **MuJoCo 3.3.7 on gpu-4090 (project version): 24 s**, and 4.0.1 on the Mac: 40 s (rev 2 said 10 s; that was wrong). 81 cases each. Values below are **3.3.7 / 4.0.1**; one value means both agree within 5 %.

| Scenario | Elbow N·m (SF) | Pan N·m | Lift N (SF) | Arm N | Wheel N·m | Item | Verdict |
|---|---|---|---|---|---|---|---|
| Flip 0→180→0, 0.5 kg, 150°/s, 10 rad/s², lift 0.45 / 0.60 / 0.94 (arm out 0.339) | **0.23-0.26 (3.0-3.3)**, lag 2.5° | 0 | 22 (4.9) | 0.1 | — | held | PASS |
| Same flip, empty | 0.06 (12.7) | 0 | 16 | 0.1 | — | — | PASS |
| Flip at 200°/s, 20 rad/s² | 0.50 / 0.53 (**1.5**) | 0 | 22 | 0.1 | — | held | FAIL → ramp limits are hard (R-E4) |
| Un-ramped step 0→180, servo saturating | 0.90 (saturated), 178° error | 0.02 | 22 | 18 | — | **thrown** | FAIL → forbidden (R-E4) |
| Lift 0.30→0.96 at 12 mm/s, arm 0→0.339→0 at 0.1 m/s, item at 0° | 0.01-0.02 | 0 | **30.0 (3.57)** | 6.2 / 4.2 / 0.9 (drag 4.2 / 2.6 / 0) | — | held | lift PASS; arm per W-A1 at 50 mm/s |
| Pan sweep ±130°, 120°/s, 10 rad/s² (C270, damping 0.2) | — | **0.44 (1.8)** | 16 | — | — | — | keep 90°/s, 3 rad/s² (0.35, SF 2.2) |
| Flat 0.35 m/s: ramped stop / velocity step to 0 / coast with item at 180° | ≤ 0.10 (≥ 7.7) | ≤ 0.04 | 18-25 (≥ 4.3) | ≤ 1.4 | 0.45-0.67 / 1.75 / 0.45-0.84 | held | PASS (R-D6 stays) |
| **13 mm sill at 0.20 m/s, stowed 180°, empty, pan sweeping** | **0.22 / 0.19 (3.6-4.0)** | **0.46 (1.66)** | 29 (3.7) | **4.5** (hold) | 1.75 (ILIM) | — | PASS for the elbow; **pan → no pan motion during crossings** (rev 3) |
| 13 mm sill at 0.30 m/s, stowed, empty | 0.23 / 0.22 (3.3-3.6) | 0.07 | 34 / 36 (≥ 2.9) | 4.5 / 4.1 | 1.70 / 1.32 | — | PASS (0.20 m/s rule kept for drive torque) |
| 13 mm sill, item gripped at 180° | 0.39 (**2.0**) | 0.07 | 34 / 44 | 6.0 / 2.2 | 1.75 | held | marginal → R-E5 |
| 13 mm sill, item gripped at 0° | 0.67 / 0.78 (**1.0-1.15**) | 0.06 | 42 / 44 | 6.3 / 7.0 | 1.65-1.71 | held | **FAIL → R-E5** |
| Elevator in (32 mm gap, +10 mm), μ 0.5, 0.20 m/s, straight / 15° | 0.18 / 0.15 (≥ 4.3) | ≤ 0.05 | 30 / 23 | 1.1-1.4 / 3.5-3.6 | 1.75 (ILIM ≤ 0.05 s) | — | PASS, **both reach the cab on both versions** |
| 1:12 ramp up at 0.20 m/s, item at 180° | 0.11 (7) | 0.01 | 23 | 0.8-1.4 | **0.39 / 0.48 (SF ≥ 3.7)** | held | PASS |

**Reading the scatter.** The deterministic cases (flips, lift stroke, pan sweep, empty sills, elevator, ramp) agree within 5 % between versions. Cases where the item or the parked carrier rattles against a sill are contact-chaotic: across the slip scan the elbow peak on a sill ranges 0.08-0.41 N·m and the arm hold 1.3-5.8 N. So "SF 2.0 with the item at 180°" means "fails sometimes", which is why **no base motion with an item gripped** (R-E5) is a hard interlock, not a speed limit.

**Lift hold in travel.** The sim lift has no screw friction, so the 29-44 N sill peaks all land on the motor (SF 3.1 vs the 135 N powered hold at 0.6 A). On the robot the self-locking Tr8x2 carries axial shocks in both directions, and T1 proves it. **Lift PASS.**

**Gripper slip scan** (flip at 150°/s + 2 s hold, μ stepped 0.12-0.5, 0.5 kg item). Lowest μ that still holds:

| Grip force | Static μ_min = m g / (2 F) | Sim μ_min, 3.3.7 / 4.0.1 | Dynamic / static |
|---|---|---|---|
| 8.8 N | 0.28 | 0.35 / 0.30 | ≤ 1.25 |
| 12.3 N | 0.20 | 0.25 / 0.22 | ≤ 1.25 |
| 16 N | 0.15 | 0.22 / 0.18 | ≤ 1.44 |

The flip and hold need at most 1.44× the static friction, so the static hang test at 3× mass (R-G2) gives **dynamic slip SF ≥ 2.1**. A ≈ 12 mm friction-independent creep during a flip is a soft-contact artefact (identical at every μ that holds); a real slip drops the item (> 300 mm).

**What the sim changed:** arm at 50 mm/s (rev 2); R-E5 widened to every elbow angle (rev 2); pan limits frozen at the defaults and **no pan motion during crossings** (rev 3); dynamic slip SF corrected to 2.1 (rev 3). O8 closed. Everything else is confirmed as written.

**Not simulated (bench only, R-E10 / R-P4 / T4 / CAD sweep):** fuse-pin shear, thermal behaviour, the lowering stall, the shelf-push load routing and the elbow swing clearance.

**Where the evidence lives.** Script and results: `gpu-4090:~/autocart/act_check/` (`act_sim.py`, `rerun337.json`, `run.log`), plus the Mac scratch copy at `<scratch>` (cleared on reboot). **CR-ACT11 moves it into `sim/harness/`.** Rerun: `python act_sim.py sim/model/autocart.xml out.json all` in the `autocart` env.

---

## Pin and connector allocation (rev 1, from the elec changelog: spare GPIO 14, 18, 21, 22)

| Signal | GPIO | Conductor | Notes |
|---|---|---|---|
| PWM_ELBOW | 19 | J5:12 → ribbon | already in elec (2026-11-22) |
| **ELBOW_FB** | **14 (ADC2_CH6)** | J5:13 → ribbon | same 10k/10k + 100 nF divider as the other FB pins. **ADC2 works only with Wi-Fi/BT never started** (link is USB): firmware asserts it. **J5:13 is listed as +3V3 in the MAST-16 table and NC in the changelog: elec confirms +3V3 is removed at the tray end** so a mis-pinned FB wire cannot back-feed |
| **LIFT_NUT_SEATED** | **18** | J5:1 signal / J5:2 GND (carriage end, pins 1-4 empty since rev C2) | 10k pull-up, COM+NO closed when seated |
| **ELBOW_STOWED** | **21** | J5:14 → ribbon, return J5:11 | pull-up, COM+NO closed when stowed |
| spare | 22 | — | — |

**If the board is the 30-pin DOIT** (DIR_ARM back on GPIO14): no ELBOW_FB; the elbow runs timed (ramp + 0.3 s) and ELBOW_STOWED confirms the stow. Nothing else changes.

**Identify the ESP32 board today (rev 3, R-X1)**, before the firmware pin map is frozen: the 38-pin DevKitC gets ELBOW_FB on GPIO14; the 30-pin DOIT does not, and then the flip-done rule is timed + switch. Both work, but they need different firmware. Confirm +3V3 is removed from J5:13 before the feedback wire is connected. With no ELBOW_FB, the `OVERRIDE ELBOW_STOWED` recovery is not available; the spare pre-wired switch is the recovery.

---

## Concise summary

- **Drive:** SF ≥ 3.3 for driving and ramps at ILIM 2.99 A; terrain crawl 1.24-1.75 (waiver); μ 0.5 traction-limited but the elevator is reached in sim on both MuJoCo versions. Accept O1. Sills at 0.20 m/s, no dynamic brake above 0.10 m/s.
- **Lift:** SF 3.6 at 12 mm/s with the current set to 0.6 A. The top-stop loop is rated for the whole stall bracket, so nothing is tuned. Lowering stall solved by CR-M1 plus the fail-safe nut switch (with a logged override).
- **Arm:** 50 mm/s, 6 N cap unchanged, drag gate 3.5 N proved by one 5-minute BT-2b run; dynamic SF 1.5-2.0 under waiver W-A1 (lost step = benign, re-zeroed every retract).
- **Head pan:** passes with the C270 at 90°/s, 3 rad/s²; held still during crossings; external yaw stop; the 50 N shove test is the proof.
- **Gripper:** items ≤ 0.35 kg → servo ≤ 50 % of hot stall (SF ≥ 2), slip SF 3 static by the 1.05 kg hang test, ≥ 2.1 dynamic in sim. No thermal gate.
- **Elbow:** buy 2× SER0044, **minimum spec ≥ 9.6 kg·cm (0.94 N·m) at 5.0 V** (hard floor 8.5). Sim on 3.3.7: loaded flip 0.26 N·m (SF 3.0), stowed travel 0.19-0.23 (SF 3.3-4.0). Adequate with the ramp limits, routing into a metal stop, spaced 608s, a one-pair match-drilled fuse, the ELBOW_STOWED switch and no base motion with an item gripped.
- **Sim:** re-run on the project's MuJoCo 3.3.7; deterministic numbers match 4.0.1 within 5 %.

## Open issues

- **O1** Drive gearbox at 71-78 % of its instantaneous rating at ILIM. **Recommendation: accept** (dwell ≤ 1 s, brake rule R-D6). Team decision.
- **O3** Arm dynamic SF 1.5 at the 3.5 N drag gate: **waiver W-A1**, team to sign off (alternative: raise the cap to 7 N, a tip-safety decision, still SF 1.8).
- **O4** Arm and lift holding SF < 3 against sill shocks / unpowered self-lock: waived with re-home and T1.
- **O5** SER0044 gear strip torque unpublished; R-E10 (no shear at 6 N, shear by 20 N, servo undamaged) is the proof.
- **O6** Elbow swing direction not yet swept in CAD (CR-ACT5). **Confirm in the same pass that the forearm lies along CAD ±X (= ROS ∓y), i.e. across the drive direction, at 0° and 180°**; the shock analysis assumes it (spec.py line 221 and the contract axis note agree; geometry not yet checked).
- **O10** The sim gripper at 180° reaches the basket top at the 0.30 m travel lift height. The CAD sweep must show ≥ 15 mm between the lowest gripper point and the basket rim (z 200) at the travel height; **if not, raise the travel lift height in spec.py** (no part changes).
- **O11** Sim pan damping (0.2 N·m·s/rad) is a guess; the pan limits hold for either value, and T5 is the proof.
- **O12 (new)** The full-robot sim (e2e, dynamics, 90 % Monte Carlo) ran without the elbow and with servos 1.6× too strong. It must be re-run once after CR-ACT2 lands (CR-ACT12). Until then, only this actuator sim has checked the elbow and the real servo torques.
- Closed in rev 3: O2 (T2 at 0.6 A settles it), O7 (thermal gate removed by the item cap), O9 (no-pulse behaviour does not matter under follow-the-feedback; T5 covers backdrive). O8 closed in rev 2.

## change_requests

| ID | To | Request |
|---|---|---|
| CR-ACT1 | **spec owner** (`cad/src/spec.py`) | **Do first.** ELBOW: `bearing="2x 608 >= 25 mm apart (30 pref.) on an M8 steel axle"`, `actuator="SER0044 #3 (team-bought, + 1 spare), >= 0.94 N*m at 5.0 V, per plan/actuators.md R-E0..R-E10"` (replaces "MG90S (team spare) - verify" and "≥ 15 kg·cm"). **Item limit 0.35 kg** (structure still sized for payload 0.5). Add ELBOW_STOWED + override. Lift: no thrust window, current 0.6 A, top-stop loop ≥ 950 N, nut switch MUST. SAFETY_INTERLOCKS: no base motion with an item gripped (any elbow angle); one servo moving at a time; no pan motion during crossings; elevator refused < 11.5 V; no drive brake > 0.10 m/s. Travel lift height raised if O10 needs it. |
| CR-ACT2 | **sim owner** | Generated MJCF: add `elbow_joint` (vertical, at the carrier tip, forearm 130 mm, gripper hung below, ±0.90 N·m); SER0044 forcerange 1.47 → 0.90 N·m (pan), grip cap 18 → 16 N; wheel ctrlrange 1.18 → 1.75 N·m (ILIM 2.99 A); arm frictionloss 2.6 N; arm speed 0.05 m/s. `act_sim.py` is the reference patch. |
| CR-ACT11 | **sim owner** | Copy `gpu-4090:~/autocart/act_check/act_sim.py` and `rerun337.json` into `sim/harness/act_sim.py` and `sim/out/act_check/` (the Mac copy is in a session temp folder that a reboot clears). Already confirmed on MuJoCo 3.3.7 (24 s). |
| CR-ACT12 | **sim owner** | After CR-ACT2: re-run e2e once (incl. the Monte Carlo) and report the elbow and servo peaks. |
| CR-ACT3 | **fw** (Base/electronics lead) | Arm default 50 mm/s, 0.2 m/s²; no base motion with an item in the gripper; **no pan motion during sill/elevator crossings**; pan ceiling 1.57 rad/s / 3 rad/s²; DRIVE_OVERLOAD 1 s (**no DRIVE_HOT counter**); brake rule R-D6; sills 0.20 m/s; elbow ramp, assembly-pose 1500 µs, feeler-based two-point calibration, flip-done = settled + 8° (+ switch); follow-the-feedback 15°/300 ms for pan and elbow; ELBOW_STOWED on GPIO21 (no base motion unless stowed); LIFT_NUT_SEATED on GPIO18 (lowering only, 20-30 ms debounce); **serial `OVERRIDE ELBOW_STOWED` / `OVERRIDE NUT_SEATED`, per power cycle, logged, warning in HELLO/status** (replaces the compile-time T4 flag); ELBOW_FB on GPIO14 ADC2 with a Wi-Fi-off assert (38-pin board only); service jog; gripper close-to-contact + GRIP_HOLD_LONG at 75 s; re-zero arm on every retract. |
| CR-ACT4 | **elec** | Pin rows GPIO14 = ELBOW_FB (J5:13), GPIO18 = LIFT_NUT_SEATED (J5:1-2), GPIO21 = ELBOW_STOWED (J5:14, return J5:11); **+3V3 removed from J5:13**; **identify the ESP32 board (R-X1)**. R-D1 ILIM 21.4 kΩ + F2 10 A from day 0. J12 one 18 AWG pair split into two keyed headers. DFR1015 heatsink, selector lock, rail test point. G6 per R-P4. |
| CR-ACT5 | **arm** (Arm lead) | Elbow CAD per section 6: spaced 608s on M8 axle, 2020 (or Z ≥ 500 mm³) forearm, M5 striker at r 35-40 + end-bore stop + TPU sleeve, clamping horn, oversize tab holes, servo on the carrier side, **one fuse pin pair r 8 at 0/150°, match-drilled with disc and hub clamped**, push-out relief, ELBOW_STOWED fixed pocket, 90° clocking jig. **Sweep once before the hub is printed:** swing direction vs ribbon, lift screw and base envelope (O6); stowed gripper vs basket rim at travel height (O10); forearm across the drive direction at 0/180°. Gripper V/ribs; BT-2b; tilt + hang tests. |
| CR-ACT6 | **mast** (Mast lead) | CR-M1: U-slotted plate, steel shim washer, feeler go/no-go, ordered procedure, 350 N coupler pull test, plate screws reachable at z ≥ 450; V-15 switch fixed pocket; top-stop loop + L3 path ≥ 950 N; **T2 = 0.6 A, 3 strokes at 3× load**; T4 = 5 + 5 stalls. |
| CR-ACT7 | **head** (Software/head lead) | CR-H1 pads; external yaw stop at ±120° = M5 striker + M5 stop bolt with TPU 95A sleeve at r ≈ 35 (CR-MECH1); iPhone clamp centre marks. No day-0 backdrive measurement. |
| CR-ACT8 | **sheet** | No Build18 budget change ($494.87). Notes: elbow = SER0044 (team-bought ×2, not MG90S); ILIM 2.99 A from day 0 (not stock 2.13 A); team order also carries 25T clamping horns ×3, M2 PA66 screws, **spare DRV8871 and spare FIT0185**; optional DFR1015. |
| CR-ACT9 | **build_plan owner** | Replace the MG90S elbow rows (R2, "not designed", day −4 "MG90S bump test 2 N") with R-E0..R-E10; spares per R-E0 (c); R4 "stall thrust < 150 N via Vref" → R-L1/R-L4; R8 → 0.20 m/s; ILIM 75 kΩ from day 0; **bench gates = the ≈ 1.5 h list below, nothing more**. |
| CR-ACT10 | **sw** (`sw/CONTRACT.md`) | Add `elbow_joint` (revolute, vertical, 0..π, ≤ 2.62 rad/s, ≤ 10 rad/s², SER0044). Fix the stale `head_pan_joint` row (it is the SER0044, ±2.269 soft / ±2.356 hard, no homing switch). `arm_joint` default 0.100 → 0.050 m/s. Mission: release the item before any base motion; pan still during crossings; items ≤ 0.35 kg. |

---

## REQUIREMENTS FOR BUILDERS

Firm values. Small forces are checked with **weights weighed on a kitchen scale**, not a spring scale. Every bench gate is listed under **Bench gates** at the end, ≈ 1.5 h hands-on in total; nothing else is required.

**Drive (Base/electronics lead, base/elec/fw)**
- **R-D1** ILIM = 30 kΩ ‖ 75 kΩ (21.4 kΩ, 2.99 A, 1.75 N·m) on both DRV8871s **from day 0**, **F2 10 A**. Never a lower resistance (ILIM is the gearbox fuse). Strain-relieve the added resistor; **meter 21.4 kΩ ± 5 % unpowered on both boards**; write "ILIM 21.4k / 2.99 A" on each.
- **R-D2** Continuous mean ≤ 1.8 A per motor; DRIVE_STALL 0.5 s; **DRIVE_OVERLOAD 1 s**.
- **R-D3** Sills and elevator at **0.20 m/s (±0.02)**, square (≤ 15°). Refuse the elevator leg below 11.5 V loaded.
- **R-D6** Every commanded stop on the 0.4 m/s² ramp; faults and e-stop coast; **never brake (IN1 = IN2 = HIGH) above 0.10 m/s**.

**Lift (Mast lead, mast/elec/fw)**
- **R-L1** Current **0.6 A** (Vref in mV on the tray lid); speed **12 mm/s** (SF 3.6). **Rev 4 (TR8x8): R-L1' in section 2.0, ≈ 1.0 A from T2, 48 mm/s (or 32), plus R-L6 coil-short brake and R-L7 re-home after every e-stop.**
- **R-L2** **CR-M1 thrust plate (MUST):** U-slotted plate, steel shim washer, **0.10 mm feeler slides / 0.30 mm does not**, assembly order and paint marks per section 2, coupler screw side pull-tested to 350 N.
- **R-L3** **Nut-separation switch (MUST):** V-15 lever switch in a fixed pocket, COM+NO closed when seated, J5:1-2 → GPIO18, lowering only, 20-30 ms debounce, LIFT_NUT_SEPARATED; spare switch pre-wired; no bypass plug; recovery = logged `OVERRIDE NUT_SEATED`.
- **R-L4** Top-stop loop and L3 path rated **≥ 950 N**; top stop ≤ 971.6 mm compressed, soft max 960; service jog to z ≥ 450.
- **R-L5** Real grease on the screw; no PTFE or oil.

**Arm (Arm lead)**
- **R-A1** Vref for the tip interlock: **arm stalls at 600 g** (string from the gripper over a smooth bar, 20 mm/s). Re-check after any driver change. **Never raise the 6 N cap.**
- **R-A2** **50 mm/s, 0.2 m/s²** for every move. Drag gate **3.5 N** by BT-2b (waiver W-A1).
- **R-A3** Two lower V-wheels on eccentrics, set once (no play, turns with the carrier), paint-marked. Wrist USB + ribbon in one supported rolling loop.
- **R-A4** Every payload retract ends at r = 0 on the home switch; sills crossed at the retract stop, then re-home.
- **R-A5** TPU stop pads ≥ 210 N. Drivers and sockets colour-coded (lift blue, arm yellow, pin-1 dots), pots paint-dabbed, both Vrefs on the tray lid, **spare TMC pre-set to the ARM value**.

**Elbow (Arm lead; servo bought by the team, outside the budget)**
- **R-E0** Buy **2× SER0044 (DSS-M15S 270° with feedback)**. **Minimum spec for any substitute: ≥ 9.6 kg·cm (0.94 N·m) stall at 5.0 V** (≥ 11.5 kg·cm at 6 V), 25T, metal gear, ≥ 190° travel, stall ≤ 1.8 A at 5 V. A "15 kg·cm" headline at 7.4 V proves nothing. DS3218MG-class 270° only as the listed fallback. **MG90S not acceptable.** Same order: 3× 25T clamping horns, M2 × 10 PA66 screws, spare DRV8871, spare FIT0185.
- **R-E1** Stops: M5 striker at r 35-40 mm; M5 stop bolt in the carrier end bore (or drilled hole + nyloc); captured TPU 95A sleeve 5.2 × 9 × 10 mm; rated ≥ 560 N.
- **R-E2** Swing direction frozen by the one-off CAD sweep before the hub is printed; large-offset finger pushes into the 0° stop; cable loop opposite the stop lug with 2 P-clips.
- **R-E3** Horn fitted at 1500 µs on the 90° jig; soft ends set by a 0.5 mm feeler at each stop, pulse widths and FB stored.
- **R-E4** Ramp ≤ 10 rad/s², ≤ 150°/s. Elbow moves only with base and arm stationary, gripper not closing, pan still. Flip done = settled + within 8° (+ switch for stow).
- **R-E5** **No base motion with an item in the gripper, at any elbow angle**; no base motion unless ELBOW_STOWED.
- **R-E6** Fuse: **2× M2 PA66 at r 8 (0°/150°), holes match-drilled Ø2.0 through disc and hub clamped together**; no key or D-flat; push-out access with the forearm fitted; 10 spare pins on the forearm. One pin if two do not shear by 20 N.
- **R-E7** ELBOW_STOWED roller-lever switch in a fixed pocket at 180° (closes from ≈ 175°), COM+NO, J5:14 → GPIO21; ELBOW_NOT_STOWED / ELBOW_FUSE_OPEN; recovery = logged `OVERRIDE ELBOW_STOWED`; paint witness line across disc and hub.
- **R-E8** 2× 608 ≥ 25 mm apart on an M8 steel axle with nyloc; forearm 2020 offcut (or printed Z ≥ 500 mm³, on its side); servo on the carrier side, oversize tab holes, tightened last.
- **R-E9** Follow-the-feedback deflection rule, 15° / 300 ms (same as the pan).

**Head pan (Software/head lead)**
- **R-H1** C270 baseline. iPhone only with CG ≤ 15 mm from the axis (clamp centre line on the cradle mark).
- **R-H2** CR-H1 pad ring; follow-the-feedback rule; soft ±117° (2.0420 rad); **≤ 1.57 rad/s, ≤ 3 rad/s², no pan motion during sill or elevator crossings**.
- **R-H3** External yaw stop at ±120°: M5 striker + M5 stop bolt with TPU 95A sleeve at r ≈ 35 mm (same parts as the elbow stops; ≥ 6.4 N·m shove, SF 3.1).

**Gripper (Arm lead)**
- **R-G1** **Items ≤ 0.35 kg** (demo item list). Pads: slip angle ≥ 33° (μ ≥ 0.64) on a can and a tea box; fixed finger with a shallow V or two ribs.
- **R-G2** Close to contact (GRIP_FB lag > 3°), then fixed over-travel = smallest that passes the **1.05 kg hang test** + 1 mm. Repeat after any finger, pad or servo swap. GRIP_HOLD_LONG warning at 75 s.

**Servo rail (Base/electronics lead)**
- **R-P1** Heatsink on the DFR1015 (inductor/IC side, thermal tape). **R-P2** One servo moving at a time. **R-P3** J12 = one 18 AWG pair on the XT30, split into two keyed headers + 470-1000 µF. **R-P5** Selector locked at 5 V; rail 4.9-5.2 V at the test point before J12/J6 are plugged, every morning and after any buck swap.

**Board (Base/electronics lead)**
- **R-X1** Identify the ESP32 board (38-pin DevKitC or 30-pin DOIT) before the firmware pin map is frozen; +3V3 off J5:13 before the ELBOW_FB wire goes in.

**Bench gates (the complete list, ≈ 1.5 h hands-on)**

| Gate | What passes | Time |
|---|---|---|
| ILIM | 21.4 kΩ metered on both boards; each wheel stalled briefly, both sides limit within 10 % | 10 min |
| T0 | pair pull ≥ 75 N on μ ≈ 1 (or record slip), 10 s at ILIM without shutdown | 5 min |
| T1 | unpowered hold with 7.5 kg, 10 min + 20 taps, creep < 0.1 mm (runs in parallel) | 5 min hands-on |
| T2 | 0.6 A, 7.6 kg hung under the nut line, **3 full strokes** at 12 mm/s, end error ≤ 0.1 mm | 10 min |
| CR-M1 | coupler pull 350 N; feeler 0.10 slides / 0.30 does not | 5 min |
| T4 | **5 lowering stalls with the switch overridden, 5 with it active**, pinch ≤ 30 N; feeler and paint marks unchanged; unplug-J5 → lowering refused | 10 min |
| Arm stall | stalls at 600 g (after any driver change) | 3 min |
| BT-2b | 0.5 kg in gripper, 200 g opposing, 20 strokes at 50 mm/s, re-home error < 0.5 mm | 5 min |
| Grip | pad tilt ≥ 33°; 1.05 kg hang 15 s | 5 min |
| R-E10 | 5 × 6 N each end no shear; one pull, shears by 20 N; re-pin; 10 loaded flips | 15 min |
| T5 head | 50 N shove + 10 yaw shoves at end of travel | 5 min |
| R-P4 | 3 servos stalled 2 s ≥ 4.7 V; 5 × 75 s holds with 0.35 kg, no slip, cases < 60 °C | 10 min |
| Rail | 4.9-5.2 V before plugging servos | 1 min |

**Spares (bagged before day 0):** SER0044 with a clamping horn and centre mark; DRV8871 with the 75 kΩ fitted; FIT0185 with hub; TMC2209 pre-set to ARM Vref; 10 M2 PA66 pins; 4 TPU stop sleeves; 3 servo extensions; pre-wired spare microswitch; forearm + hub prints. Optional: DFR1015.

**Actuator card on the robot:** set values (both Vrefs, lift 0.6 A, ILIM 21.4k), the 1-minute checks (600 g arm stall, 1.05 kg hang, feeler, witness marks), the two override commands, and the fault codes → likely cause (LIFT_NUT_SEPARATED, ELBOW_NOT_STOWED, ELBOW_FUSE_OPEN, SERVO_DEFLECTED, GRIP_HOLD_LONG).

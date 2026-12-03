# AutoCart mechanism check in simulation (rev B, 2026-11-22)

**Question:** with the regenerated model and the shipped software, does every mechanism work, is every actuator strong enough with margin, and does a full order run end to end?

**Short answer: yes.** Every mechanism passes, and the shipped stack completes **30 of 30 orders on the first attempt** (95 % lower bound 90.5 %, the team's ≥ 90 % requirement), with no overrides, **90/90 picks on the first grip and 0 basket losses**. The person-steps-in run still stops and resumes.

Rev B applied these fixes in the real source and re-ran everything they affect:
- **Drop points (CR-MECH6):** set to `[0.05, 0.11, 0.17]` in `sw/constants.yaml`, centred in the printed CAD bin (X 82-328).
- **Corridor deadlock (CR-MECH4):** within 1.2 m of a shelf park pose, the mission's lidar-corridor HOLD now gives SLOW. The speed governor only SLOWs; the mission owns HOLD.
- **Pan limit (CR-MECH2):** 2.0420 rad (±117°) everywhere, with stale text fixed.
- **Nav2 start-up hang:** found and fixed with `nav2_bringup_guard.py`.

What the team still owns (none needs money):
1. **Head yaw stop (CR-MECH1):** build it as an M5 bolt with a TPU sleeve at ±120°.
2. **Elbow start rule (CR-MECH3, rewritten):** stow before power-off, and refuse to move the elbow if `ELBOW_STOWED` is open at power-up. No `ELBOW_FB` is needed.
3. **Basket divider (CR-MECH8, new):** remove the divider at X 160. It sits under the 1st drop point.
4. **Demo item rules:** items ≤ 50 mm wide, and a taped outline for each item (±10 mm).
5. **Bench checks:** BT-2b (the arm drag decides arm SF 2.0) and one e-stop coast measurement.

All runs used gpu-4090 and MuJoCo 3.3.7. The 88-scenario mechanism set re-runs in 10.7 s from `sim/reports/mechanisms_study/mech_sim.py` with **max relative difference 0** against `mech6.json`, on the same model (md5 c99b9df6…). The shipped-stack batch is section 8, run D.

---

## 0. Model and method

- **Model.** `sim/model/autocart.xml` exactly as generated (integration v4: base H2 with rear corner casters, mast 3d, arm REV5.1 with the real elbow and forearm, head 3.3). The script adds the world and terrain, strips the visual meshes, and changes only the force caps per scenario.
  - **Demand mode** lifts the cap on the lift, arm, elbow and pan. The logged force is then what the mechanism asks for, and it is compared with the rating.
  - **Crash, bump and shove mode** keeps the real cap. Servos follow a torque-speed line (0.77 N·m hot or 0.90 N·m nominal, 5 rad/s no-load).
- **Tyres are compliant**, as in sim_dynamics rev 2 (solref 0.02, solimp 0.3/0.9/4 mm). On rigid contacts the 4-point corner-caster stance floated a drive wheel and the base slid away under a 10 N push. That is an artefact, found and removed here.
- **Drive.** FIT0185 12 V torque-speed curve, capped at ILIM 2.99 A = 1.75 N·m. Harness wheel PI loop, 0.4 m/s².
- **Items.**
  - 0.35 kg (the demo cap) and 0.5 kg (LOAD_REQ), 66 × 66 × 120 mm.
  - The gripper takes them by friction only. Nothing is welded after the grasp.
  - Item centre 38 mm beyond the palm, so a 66 mm-deep item clears the palm.
- **Elbow ends** are 0.8° inside the metal stops (R-E3 feeler calibration).
- **Basket load:** 4 kg on `base_footprint` at the storage bin.
- **Script:** `sim/reports/mechanisms_study/mech_sim.py`, with raw results in `mech6.json` beside it. Re-run it after every model regeneration (about 10 s on 8 workers):

  ```
  python mech_sim.py ~/autocart/proj/sim/model/autocart.xml out.json 8
  ```
- **Ratings** are taken from `plan/actuators.md` rev 3.
  - Lift: 107 N dynamic (pull-out at 0.6 A and 12 mm/s), 135 N powered hold. The top-stop loop is rated 950 N, and the worst stall thrust is 317 N.
  - Arm: 5.8 N at 50 mm/s (6.0 N cap). Stops 210 N.
  - SER0044: 0.77 N·m hot.
  - Elbow: stop 557 N at r 35 mm. Each 608 bearing has C0 = 1.37 kN.
  - Pan: yaw-stop lug 2.5 N·m.
  - Gripper: 16 N.
  - Wheels: ILIM 1.75 N·m. Gearbox continuous 0.98 N·m, instantaneous 2.45 N·m.

## 1. Verdict per mechanism

| # | Mechanism | Verdict | Governing number |
|---|---|---|---|
| 1 | **Lift** (Tr8x2, NEMA 17), 0.5 kg | **PASS** | peak 34.8 N vs 107 N (**dyn SF 3.1**); hold 26.9 N vs 135 N (**SF 5.0**); top-stop crash at the worst stall 291 N vs 950 N (**SF 3.3**); power-off drift 0.001 mm |
| 2 | **Arm** (GT2, V-wheels), elbow 0° and 180° | **PASS with waiver W-A1** (unchanged) | 50 mm/s / 0.2 m/s²: steady 2.85 N at 2.6 N drag (**SF 2.0**), 3.75 N at the 3.5 N drag gate (SF 1.55); stop crash 14-15 N vs 210 N (**SF 14**); with a mis-set Vref 63 N (**SF 3.3**) |
| 3 | **Elbow** (SER0044 #3), 0↔180° | **PASS** with R-E4 ramp limits (unchanged) | loaded flip 0.23 N·m (**SF 3.3**) at every lift height; 6 N tip bump: deflects 12°, returns to 0.01°, stop 115-258 N vs 557 N (**SF ≥ 2.2**); bearings 42 N radial (SF 33) |
| 4 | **Gripper** (SER0044), heaviest item | **PASS** | holds 0.5 kg down to pad μ 0.20 and 0.35 kg down to μ 0.15 through lift, retract, flip, lower and a 30 s hold; static slip SF 3.9 (0.5 kg) and 5.6 (0.35 kg) at μ 0.6 |
| 5 | **Head pan** (SER0044 #2) | **Servo PASS; yaw stop PASS only as the M5-bolt + TPU stop (CR-MECH1, docs updated)**; soft limit now ±117° | sweep at 90°/s, 3 rad/s²: 0.32 N·m (**SF 2.4**); shove: servo backdrives and returns to 0.0°, **stop 5.6-6.4 N·m vs a 2.5 N·m lug** |
| 6 | **Drive** (FIT0185 ×2, ILIM 2.99 A) | **PASS** (crawl waiver unchanged) | no tip in 8 directions at 10 N, 0 and 4 kg; tip force ≥ 21 N (≥ 15 required); elevator recipe passes at every skew from −15° to +15°; peak 1.75 N·m = ILIM vs gearbox 2.45 (SF 1.4, O1 accepted); RMS ≤ 0.54 N·m driving vs 0.98 continuous |
| 7 | Actuator log | **all logged** | section 7 |
| 8 | End-to-end, real ROS stack, **shipped config, 30 seeds + person** | **PASS** | **30/30 orders on the first attempt** (lower bound 90.5 %), 90/90 first-grip picks, 0 basket losses, one 66 mm item per order; person run PASS |

---

## 2. Lift: full travel, power-off hold, hard-stop crash

Stroke 0.30 → 0.96 → 0.30 m (the firmware soft range) at 12 mm/s and 0.1 m/s². Elbow at 0°, 0.5 kg gripped.

| Case | Peak / RMS force on the nut | Rating | SF | Result |
|---|---|---|---|---|
| Stroke with 0.5 kg | 34.8 / 26.9 N | 107 N dynamic, 135 N hold | **3.07 / 5.0** | end error 0.13 mm, item held |
| Stroke empty | 29.9 / 22.0 N | same | 3.6 / 6.1 | end error 0.11 mm |
| Power cut at 0.94 m, self-lock k = 1.14 (μ 0.10, worst) and 1.71 | 0 (actuator off), static load 26.8 N | screw self-lock | k > 1 | **drift 0.001 mm in 5 s**, both cases |
| Crash UP into the top stop, 12 mm/s, thrust 135 N (0.6 A, η 0.3) | stop 116 N | 950 N loop | **8.2** | item held |
| Crash UP, thrust 317 N (worst bracket at 0.6 A) | stop **291 N** | 950 N | **3.27** | item held |
| Crash DOWN, thrust 317 N, rigid nut | stop 345 N (upper bound) | — | — | on the robot the nut is gravity-seated with 5 mm lost motion (CR-M1), so the down-stop load is the carriage weight (≈ 27 N) by construction |
| Lift loads while driving (bevel, square sill, elevator), travel height | 27-36 N | 135 N powered hold | ≥ 3.75 | the self-locking screw also carries these unpowered |

The power-off model is a constant friction of k × static load. Dynamic shocks with the power off are not modelled; bench test T1 remains the proof of the self-lock.

## 3. Arm: full reach, accelerations, stop crashes

Full stroke out and back with 0.5 kg in the gripper and the lift at 0.70. The soft limit is 0.209 m with the elbow at 0° and 0.339 m at 180°, giving the same TCP. Drag is modelled as joint friction.

| Case | Peak / steady (RMS) belt force | vs 5.8 N | Result |
|---|---|---|---|
| 0°, 50 mm/s, 0.2 m/s², drag 2.6 N | 4.11 / 2.74 N (steady 2.85) | **SF 2.0** steady | held, track error 1.7 mm |
| 0°, 50 mm/s, drag 3.5 N (BT-2b gate) | 5.22 / 3.63 N | SF 1.55 steady, 1.1 on the breakaway peak | **W-A1** (lost step re-zeroed on retract) |
| 180°, same two cases | identical within 0.1 N | — | the elbow angle does not change the arm load |
| 100 mm/s, 1.0 m/s², drag 2.6 N | **6.4 N** peak | above the 6.0 N cap | would stall: **keep 50 mm/s and 0.2 m/s²** (constants already do) |
| Crash OUT into the stop at 100 mm/s, cap 6 N, no drag | stop 14.4 N | 210 N | **SF 14.5** |
| Crash IN at 100 mm/s, cap 6 N | stop 14.8 N | 210 N | **SF 14.2** |
| Crash OUT with a mis-set Vref (62.8 N) | stop 62.9 N | 210 N | **SF 3.3** |

The peaks exceed the steady force by about 1.2 N at stick-slip breakaway in the position loop. A stepper sees this as a quasi-static breakaway, so the steady value is the fair comparison. The conclusion is the same as `actuators.md` rev 3: SF ≥ 2 holds only for drag ≤ 2.6 N, and W-A1 covers 2.6-3.5 N.

## 4. Elbow: 0↔180° at lift heights, forearm loads, tip bump

Flips use a trapezoidal profile of 150°/s and 10 rad/s² (R-E4), arm at 0.10 m. Servo cap is lifted so the log shows the demand.

| Case | Elbow peak / RMS (N·m) | SF vs 0.77 hot | Forearm bending at the elbow | Bearing radial (2 × 608, 25 mm) | Item |
|---|---|---|---|---|---|
| 0.5 kg, lift 0.45 / 0.70 / 0.96 | 0.235 / 0.228 / 0.229 (RMS 0.11) | **3.28-3.38** | 1.09 N·m | 42 N (C0 1370 N: SF 33) | held (12 mm soft-contact creep) |
| 0.35 kg, same heights | 0.172-0.178 | **4.3-4.5** | 0.78 N·m | 31 N | held |
| empty | 0.056 | 13.8 | 0.16 N·m | 6 N | — |
| 0.5 kg, arm retracted (0.0) | 0.228 | 3.37 | 1.09 N·m | 42 N | held |
| 0.5 kg at **200°/s, 20 rad/s²** | **0.482** | **1.60: FAIL** | 1.21 N·m | 43 N | held: **R-E4 ramp limits stay hard** |

**Tip bump.** A 6 N tangential force at the TCP for 0.3 s (R-E10a). The servo runs at the real 0.77 N·m hot cap with its speed line.

| Case | Elbow torque | Deflection | Recovery | Stop force at r 35 | SF vs 557 N |
|---|---|---|---|---|---|
| 0°, item, push away from the stop | 0.77 (saturated) | 12.0° | back to 0.01° | 115 N (servo returns onto the stop) | 4.9 |
| 180°, item, push away from the stop | 0.77 (saturated) | 12.4° | back to 0.01° | 258 N | **2.2** |
| 90°, empty | 0.77 | 18.4° | back to 0.0° | — | — |
| 0° and 180°, item, push INTO the stop (R-E2 routing) | 0.73 | 0.9° | 0.01° | 104-106 N | 5.3 |
| **Fault: un-ramped step 0 → 180° (forbidden by R-E4), 0.5 kg** | 0.90 | — | — | **988 N** | 0.56 vs the 557 N design figure; about 6 against the 6 kN M5 8.8 shear strength |
| Fault: un-ramped, empty | 0.90 | — | — | 125 N | 4.5 |

The servo is always protected. It saturates and is backdriven, and it never meets a stop while ramped. A ramped flip arrives at the soft end without touching the stop.

The only overload is the forbidden full-speed step with an item. On the robot, a power-up or re-arm snap can produce that step. There is no ELBOW_FB on the pin map, so CR-MECH3 (rev B) is a stow rule. It uses only the ELBOW_STOWED switch, which is already a MUST.

The bolt-and-TPU stop survives that step structurally (bolt shear SF about 6). Cut the 988 N figure by half if the sleeve is compliant. The sleeve is the part to inspect after such an event.

## 5. Gripper: grasp and hold the heaviest item

Grip cap 16 N (0.77 N·m over the 48 mm lever). The item is placed in the open gap and the jaw closes on it. Then the cycle runs:

1. lift 40 mm;
2. retract 0.10 m at 50 mm/s;
3. flip to 180° at 150°/s;
4. lower 0.64 → 0.45;
5. hold 30 s.

The whole cycle is about 60 s under grip.

| Item | Pad μ | Static grip needed m g /(2 μ) | Static slip SF (16 N) | Held? |
|---|---|---|---|---|
| 0.35 kg | 0.60 / 0.40 / 0.25 / **0.15** | 2.9 / 4.3 / 6.9 / 11.5 N | 5.6 / 3.7 / 2.3 / 1.4 | **yes, all** (6 mm creep, the soft-contact artefact) |
| 0.5 kg | 0.60 / 0.30 / **0.20** | 4.1 / 8.2 / 12.3 N | 3.9 / 1.96 / 1.3 | **yes, all** |

The servo stays at its 16 N cap for the whole hold, as designed. The thermal side is covered by the 0.35 kg item cap (R-G1). With the R-G2 hang test at 3× mass, dynamic slip SF ≥ 2 is confirmed again.

## 6. Head pan: full range and shove

| Case | Pan peak / RMS (N·m) | SF vs 0.77 | Result |
|---|---|---|---|
| 0 → +117 → −117 → 0° at **90°/s, 3 rad/s²** (contract defaults) | 0.32 / 0.25 | **2.41** | PASS |
| same at 120°/s, 10 rad/s² | 0.44 / 0.35 | 1.76 | keep the defaults (R-H2 ceiling 1.57 rad/s) |
| 50 N hand shove at r 50 mm (2.5 N·m), hand 0.3 m/s, 0.5 s, from 0° | 0.90 (saturated) | — | servo backdrives 123°, **hits the ±120° stop at 6.35 N·m**, returns to 0.0° |
| same shove from ±110° toward the near stop | 0.90 | — | **stop 5.64 N·m**, returns to 0.0° |

The servo survives by design: it backdrives and then follows back. The yaw stop is the problem. A hand shove reaches the stop at hand speed, and the impact is 2.3-2.5 times the specified 2.5 N·m PETG lug.

**CR-MECH1:** make the ±120° yaw stop the R-E1 elbow design. Use an M5 bolt striker at r ≈ 35 mm against an M5 stop bolt with a TPU 95A sleeve. That gives 6.4 N·m / 0.035 = 181 N against the 557 N design rating (**SF 3.1**). It is the same parts as the elbow stops, with no new purchase and no print in bending.

## 7. Drive: pushes, braking, turns, threshold, elevator recipe

**10 N at the TCP**, POSE_HIGH_REACH (lift 0.88, reach 0.209 at elbow 0° = TCP 0.339 out). Base parked on the wheel loop. Direction 0 = forward, 270 = toward the shelf.

| Basket | Directions with tilt ≤ 2° | Max tilt | Tip? | Ramp-to-tip (tilt > 12°): fwd / left / back / shelf side |
|---|---|---|---|---|
| empty | 5 of 8 (90-270°: ≤ 0.74°) | **6.1° forward, 5.5-5.6° fwd-diagonals**: the known nod onto the 11 mm catch caster (dynamics.md: 5.7°, accepted; not an arm reaction direction) | **no** | **21.1** / 30.4 / 30.8 / 29.1 N |
| **4 kg** | **8 of 8** (≤ 1.35°) | 1.35° | **no** | 29.4 / none at 40 N (slides) / 27.1 / 25.7 N |

Every tip force is ≥ 21 N against the required ≥ 15 N (SF ≥ 2.1 against the 10 N push). The wheel loop holds the base: it creeps ≤ 38 mm under 10 N, and the wheels stay below ILIM except in the forward and back pushes.

**Braking and turns**, 4 kg:

| Case | Wheel peak / RMS (N·m) | Tilt | Stop distance | Result |
|---|---|---|---|---|
| 0.37 m/s, ramp 0.4 m/s² | 0.72 / 0.36 | 0.42° | 242 mm | PASS |
| 0.37 m/s, velocity step to 0 at ILIM (worst active stop) | 1.75 / 0.42 | 0.42° | 53 mm | PASS |
| 0.20 m/s step stop, lift raised 0.60 (raised speed cap) | 1.75 / 0.33 | 0.44° | 1 mm | PASS |
| 0.37 m/s, **e-stop coast** (drive cut, no gearbox drag modelled) | 0.50 | 0.42° | **530 mm**, heading drift 8.7° | PASS, conservative: the 131:1 gearbox drag shortens it on the robot |
| spin in place ±1 rad/s (empty and 4 kg) | 1.75 (spin-up) / 0.25-0.28 | ≤ 0.36° | — | PASS, wheels never < 20 % load |
| arc 0.30 m/s at 0.6 rad/s (R 0.5 m), 4 kg | 1.75 / 0.32 | 0.42° | — | PASS |

**Threshold and lip**, stowed travel pose, elbow at 180°, heading held:

| Feature | Speed | Crossed | v_min during the crossing | Wheel < 20 % load | Tilt |
|---|---|---|---|---|---|
| 13 mm ADA bevel, empty | 0.25 | yes | 0.018 m/s (marginal) | 0.21 s | 4.8° |
| 13 mm bevel, 4 kg | 0.25 | yes | 0.085 | 0.16 s | 4.5° |
| 13 mm bevel at 15°, 4 kg | 0.20 | yes | 0.06 | 0.38 s | 4.1° |
| 13 mm SQUARE sill, 4 kg | 0.25 | yes | 0.034 | 0.18 s | 4.7° |
| 6 mm vertical lip, 4 kg | 0.25 | yes | 0.167 | 0.02 s | 2.6° |

All are crossed, and every tilt is below the 8° travel tilt guard. The wheels sit at ILIM for a moment. This is the known crawl-torque waiver (SF 1.2-1.7), which still applies.

**Elevator recipe** (`constants.yaml` elevator: skew 10°, 0.30 m/s, never stop). Hard case: climbing from the low floor across the 32 mm gap onto +10 mm. μ 0.5.

| Skew | Basket | Reached | v_min | Wheel < 20 % load |
|---|---|---|---|---|
| **−10° (recipe)** | empty / 4 kg | yes / yes | **0.095 / 0.133** | 0.10 / 0.14 s |
| −7° / −13° (recipe ± tolerance) | 4 kg | yes / yes | 0.112 / 0.104 | 0.12 / 0.13 s |
| +15° / −15° (misaligned) | 4 kg | yes / yes | 0.158 / 0.141 | 0.11 / 0.14 s |
| **0° (dead square)** | 4 kg | yes | **0.018 (marginal)** | 0.09 s |
| −10° at 0.20 m/s | 4 kg | yes | 0.020 (marginal) | 0.11 s |

This agrees with `elevator.md` rev B. The skewed recipe at 0.30 m/s has a comfortable margin (v_min ≥ 0.095 m/s). Square-on entry and 0.20 m/s are marginal, so keep the recipe exactly as it is.

## 7a. Actuator log: peak and RMS against ratings (governing scenario per actuator)

| Actuator | Rating | Peak (scenario) | RMS (scenario) | SF on peak | Verdict |
|---|---|---|---|---|---|
| Lift NEMA 17 + Tr8x2 (force on nut) | 107 N dyn / 135 N hold | 34.8 N (stroke, 0.5 kg); 36 N (sill, travel) | 26.9 N (stroke) | 3.07 dyn, 3.75 hold | **PASS** |
| Lift top stop (structure) | 950 N | 291 N (worst-stall crash) | — | 3.27 | **PASS** |
| Arm NEMA 17 + GT2 (belt force) | 5.8 N at 50 mm/s | 2.85 N steady / 4.1 N breakaway (drag 2.6); 3.75 / 5.2 (drag 3.5) | 2.74 / 3.63 N | 2.0 steady (≤ 2.6 N drag) | **PASS (W-A1)** |
| Arm stops | 210 N | 62.9 N (mis-set Vref) | — | 3.3 | **PASS** |
| Elbow SER0044 | 0.77 N·m hot | 0.235 N·m (0.5 kg flip) | 0.11 N·m | 3.28 | **PASS** |
| Elbow stops | 557 N at r 35 | 258 N (6 N bump, servo return) | — | 2.2 | **PASS** (the forbidden step: 988 N → CR-MECH3) |
| Elbow bearings 2 × 608 | C0 1370 N | 43 N | — | 32 | **PASS** |
| Gripper SER0044 | 16 N grip | 16 N (by design, cap) | 16 N | slip SF 3.9 at 0.5 kg, μ 0.6 | **PASS** |
| Pan SER0044 | 0.77 N·m hot | 0.32 N·m (90°/s sweep) | 0.25 N·m | 2.41 | **PASS** |
| Pan yaw stop | ~~2.5 N·m PETG lug~~ → M5 bolt + TPU, 557 N at r 35 | 6.35 N·m = 181 N (hand shove) | — | 3.1 | **PASS as CR-MECH1** (PETG lug: 0.39, FAIL) |
| Drive FIT0185 (each wheel) | ILIM 1.75 N·m (2.99 A); gearbox 2.45 inst. / 0.98 cont. | 1.75 N·m = 2.99 A (accel, sills, elevator, step stop) | ≤ 0.54 N·m driving; ≤ 1.35 N·m holding against pushes | 1.4 vs the gearbox instantaneous limit (O1 accepted in `actuators.md`); RMS SF ≥ 1.8 driving | **PASS** |

## 8. End-to-end: the real ROS stack (3-item order, elbow drops spread across the basket)

The harness is `sim/e2e`, a scratch copy in `gpu-4090:~/autocart/mech/e2e/`. Its only change is an env hook that adds parameter overrides. It runs against the current `sw/ws` install (the real bridge, emulator, Nav2, slam_toolbox, perception and mission). The mission drives the real elbow (PROTO 1.2) and drops each item at its own point in `drop_reaches` [0.09, 0.165, 0.24].

The robot model is the rev3 twin: TR8x2 lift with the self-lock model, the CAD jaw, and the 130 mm / 60 mm-drop forearm. The elbow stand-in is OFF, so the elbow joint is driven by the stack through the emulator (SER0044, 0.77 N·m), and the old mission overrides `tcp_y0` / `tag_correction` are dropped.

The Monte Carlo draw is the one from `e2e.md`: item ±20 mm lateral / ±15 mm depth / ±15° yaw, tag errors, start pose, wheel / pad / item friction, screw μ, lidar dropout and camera noise. The 0.5 kg juice can is on the high shelf in every order. All runs were at real-time factor 1.0.

| Run | Overrides | Orders passed | Picks | Basket losses | What happened |
|---|---|---|---|---|---|
| A. **As shipped**, stack's own sim robot | none | **0 / 1** | 0 | — | **Deadlock.** On the approach to shelf A, Nav2 turns the robot toward the shelf. The lidar corridor sees the shelf at 0.53 m (< 0.6 m HOLD), and the mission pauses "HOLD in place (lidar_corridor_close)" for good. It also hits a gripper calibration timeout, because that robot's jaw opens only to 0.074 of 0.107. |
| A2. Same, corridor_hold 0.25 m | corridor_hold 0.25 | 0 / 1 | 0 | — | Same deadlock with the shelf 0.23 m from the bumper. Lowering the HOLD distance does not fix it. |
| B. **Shipped mission, corridor HOLD off**, rev3 twin | corridor_hold 0 | **0 / 10** (0-28 % CI) + nominal 0 / 1 | **30 / 30** (+3 / 3) | **11 / 11 orders lose the 3rd item** | Every pick succeeds, all on the first grip. **The 3rd item (tea box) is released outside the basket and lands on the floor**, at DROP of item 3. See the finding below. |
| C. **Corrected drop points**, corridor HOLD off | corridor_hold 0; `drop_reaches` [0.02, 0.08, 0.14] | **10 / 10** (95 % CI 72-100 %) | **30 / 30**, all on the first attempt | **0** | Order time 284 s (282-285). Grasp lateral error mean 3.3 mm, sd 14.4 mm, max 26.2 mm against the ±28.5 mm capture of the open gap. Localisation error ≤ 47 mm. |

**Run D (rev B): the shipped configuration.** This run has no overrides. The env hooks are present but empty, and the twin basket is the CAD `storage_bin` (X 82-328).
- `sw/constants.yaml` carries `drop_reaches [0.05, 0.11, 0.17]`, `pan.limit 2.0420` and `safety.shelf_slow_radius 1.2`. These were regenerated into the mission, bridge, firmware, URDF and perception, and the workspace was rebuilt.
- The order is the same 3 items. The tea box is now **66 mm wide** to prove the bin fit.
- Items are placed within ±10 mm laterally, which is the taped-outline rule. They were ±20 mm before.
- Batch: 8 parallel stacks, 31 launches.

| Run | Orders passed | Picks | Basket losses | Notes |
|---|---|---|---|---|
| **D. 30 seeds, shipped config** | **30 / 30, all on the first attempt** (95 % CI 90.5-100 %) | **90 / 90, all first grip** | **0** (all 3 items in the bin in 30/30) | Order time 285-293 s. 0 HOLDs. The shelf SLOW (`lidar_corridor_close_at_shelf`) was active in **30 of 30** runs, for 27-33 s each. Every one of those would have been a permanent HOLD before CR-MECH4. Localisation error max ≤ 49 mm in 29 runs; one 158 mm excursion (s06), which still passed. |
| **D-person** (person steps 1.1 m in front, driving to shelf B, 2.1 m from its park pose) | **PASS** | 1 / 1 | 0 | SLOW in 0.73 s, then HOLD: the robot stopped with the person 0.72 m from the robot centre, with no contact. It resumed at 0.30 m/s and picked. The HOLD still works away from a shelf. |

**Grasp capture (run D, 90 grasps)** is lateral error against ± capture = (107 − width) / 2:

| Item | n | sd | range (mm) | capture | worst margin |
|---|---|---|---|---|---|
| soup can 50 mm | 30 | 6.1 | −11.3 … +13.2 | ±28.5 | 15 mm |
| juice can 50 mm | 30 | 7.2 | −18.9 … +15.8 | ±28.5 | 9.6 mm |
| **tea box 66 mm** | 30 | 8.6 | −15.7 … **+19.6** | ±20.5 | **0.9 mm** |

With the taped outlines the error sd falls from 14.4 to 7.6 mm. The 66 mm box passes 30/30, but its worst case leaves only 0.9 mm. Against an 80 mm item's ±13.5 mm, 8 of the 90 grasps would miss. **Rule: demo items ≤ 50 mm wide** (cans, narrow boxes), plus a taped outline per item. Wider items need the wrist-cam lateral nudge, which is not in the mission.

**Start-up (the "stack not ready" flake): found and fixed.**
- **Before the fix:** 1 of 5 solo launches failed (`alone.out`), so this was not a parallel-batch artefact. The Humble `lifecycle_manager` sent configure to `collision_monitor`, and the node configured. Its response was lost (`failed to send response to /collision_monitor/change_state (timeout)`, FastDDS), so the manager waited forever with Nav2 inactive. On the robot that is a failed demo start.
- **Fix:** `sw/ws/src/autocart_bringup/scripts/nav2_bringup_guard.py`, started with the manager in `nav.launch.py`. If Nav2 is not all ACTIVE after 15 s, it configures, then activates, every node that is still behind. Each call has its own timeout, and it does nothing when the bring-up is normal.
- **After the fix:** 10/10 solo launches came up (ready in 11-21 s), and so did 31/31 batch launches on the first attempt.
- **Fault injection:** with the manager's autostart off, nothing is configured. The guard brought Nav2 fully up in 19 s, 2 of 2 times.
- `mc_batch.py` now keeps a failed first attempt as `<run>_try1` instead of overwriting it.

Raw data: `sim/reports/mechanisms_study/e2e_revB/` (batch.log, per-run result.json and pert.json, solo launch logs).

**Finding (the cause of every basket loss): `drop_reaches` is converted wrongly.** `sw/constants.yaml` says `drop_reaches: [0.09, 0.165, 0.24]` and labels them "TCP over basket CAD X 90 / 165 / 240". In the CAD model (REV5.1), with the elbow at 180° the TCP sits at CAD X = 130 + 1000 × arm. I checked this with `gripper_tcp` on `sim/model/autocart.xml`:

| arm | 0.00 | 0.06 | 0.09 | 0.12 | 0.165 | 0.24 |
|---|---|---|---|---|---|---|
| TCP CAD X (mm) | 130 | 190 | 220 | 250 | **295** | **370** |

The storage bin spans CAD X 82-328 (spec BASKET 40-290). So arm 0.165 puts the TCP over the spec wall, and arm 0.24 puts it **42 mm outside the bin**. Run B shows this deterministically.

**CR-MECH6 (applied in rev B):** `drop_reaches: [0.05, 0.11, 0.17]`. With the elbow at 180°, the item hangs about 35 mm short of the TCP: it is gripped beyond the TCP at 0°, and the flip reverses that side. That puts the item centres at about 145 / 205 / 265, centred in the printed bin. An 80 mm item clears both walls by about 23 mm. Run C's [0.02, 0.08, 0.14] had put a 66 mm item against the inner wall.

**Other notes from the run:**
- **Grasp capture (runs B/C, ±20 mm placement):** worst lateral error 26.2 mm against 28.5 mm. Rev B closed this by rule: ≤ 50 mm items and taped outlines (run D above).
- **`sim/e2e/limits.yaml`** now matches `sw/constants.yaml` (lift_max 0.960, lift_vmax 0.012). CR-MECH7 is done in rev B.
- **Elbow in the loop.** Every pick flipped the elbow 0 → 180° with the item, at lift ≥ 0.45 (swing_lift_min), and stowed before driving. No item fell during a flip in 33 + 30 picks.

## 9. What this run does NOT cover

- Fuse-pin shear (R-E6), thermal behaviour and the lowering stall. These remain bench items (R-E10, T1, T4).
- Real gear backdrive friction in the servos and the drive gearbox. Both shove and e-stop coast results are conservative because of this.
- Cable lengths across joint ranges. These come from the CAD wiring check, not this sim.
- The pull-out basket detent under sill shocks.
- Real arm drag. Arm SF 2.0 is by construction at the assumed 2.6 N, so BT-2b decides it.
- Items rolling in the bin while driving. Cans end up anywhere in the bin; none left it in 30 runs.

## change_requests

Applied in rev B (by this pass; owners please review the diffs):
- **CR-MECH2: applied.** `pan.limit` is 2.0420 in `sw/constants.yaml` and has been regenerated: `params_gen.h` PAN_LIMIT 2.042, mission pan_min/max, bridge, URDF ±2.042. The emulator defaults are `fake_esp32.py`, `sim_bridge/runtime.py` and `fil_standin.py`. Stale text is fixed in `plan/actuators.md` (lines 39 and 233, CR-ACT7, R-H2, R-H3) and in `sw/CONTRACT.md` (the `head_pan_joint` row is now SER0044, ±2.042).
- **CR-MECH4: applied.** The mission owns the corridor HOLD.
  - `safety.py`: a new input `near_shelf` and a new parameter `shelf_slow_radius` (1.2 m). Near the shelf the corridor gives SLOW (`lidar_corridor_close_at_shelf`).
  - `state_machine.py`: `_shelf_goal` is set while driving the approach and park legs. The map distance comes from `RosRobot.map_xy()` (tf map→base_footprint); `RobotInterface.map_xy()` defaults to None.
  - The governor's `corridor_hold` is 0, so the governor only SLOWs.
  - `gen_constants.py` maps `safety.shelf_slow_radius`.
  - There is a new unit test. Mission tests: 107 passed. Perception tests: 15 passed.
- **CR-MECH5: applied.** `sim/reports/mechanisms_study/mech_sim.py` and `mech6.json` are in the repo.
- **CR-MECH6: applied** as `[0.05, 0.11, 0.17]`, centred in the CAD bin. Run D: 30/30.
- **CR-MECH7: applied.** In `sim/e2e`:
  - `limits.yaml` now matches the constants.
  - The elbow stand-in is off by default, and the stack's own SER0044 `elbow_act` is used.
  - The env override hooks are kept.
  - The twin basket is the CAD bin.
  - The tea box is 66 mm wide and placement is ±10 mm.
  - `mc_batch.py` keeps the first-attempt logs.
- **Nav2 start-up guard: applied.** `autocart_bringup/scripts/nav2_bringup_guard.py` is added and installed by CMake, and launched in `nav.launch.py`.

Still open:
- **CR-MECH1 (head owner): yaw stop.** Build the ±120° stop as the R-E1 elbow stop: an M5 striker at r ≈ 35 mm against an M5 stop bolt with a TPU 95A sleeve. That gives 181 N against 557 N, SF 3.1, from the 6.4 N·m hand shove. The docs now say this. The CAD lug must change.
- **CR-MECH3 (fw owner), rewritten for the pin map without ELBOW_FB:**
  - The elbow always parks at stow (180°) before servo power-off, shutdown or e-stop release.
  - At power-up or re-arm, if ELBOW_STOWED is closed, set the ramp start to 180°.
  - If ELBOW_STOWED is open, do not command the elbow. Raise ELBOW_UNKNOWN and require the operator to confirm the gripper is empty. An empty snap is 125 N, SF 4.5.
  - Never send a step. The loaded un-ramped step is 988 N, SF 0.56. This needs only the switch that is already a MUST.
- **CR-MECH8 (base owner, new): remove the basket divider at X 160** (`base.DIVIDERS_X`).
  - With the elbow at 180° the item hangs about 35 mm short of the TCP. Item centres are at about 145 / 205 / 265, so the first drop straddles the divider. The CAD's own TCP drops 130/190/250 put the 2nd item on it.
  - Replace the 2 divider-foot bin screws with M3 + fender washers, like the other 2.
  - Also set `spec.BASKET` x to (82, 328), the printed bin, so `arm.py` / `head.py` checks use the real bin.
- **Demo rules (team / build_plan):** items ≤ 50 mm wide, with a taped outline per item (±10 mm of its tag position). Wider items need the wrist-cam lateral nudge, which is not implemented.
- **Bench (build_plan 1.5 h list), add two lines:**
  - BT-2b (5 min, 200 g): arm drag ≤ 2.6 N, or arm SF < 2. If it is above that, the team decides whether to raise the 6 N cap to about 7 N in place of waiver W-A1. Tip force is ≥ 21 N.
  - E-stop at 0.37 m/s on the floor: tape-measure the coast. The sim's 530 mm has no gearbox drag.

## review_resolution

| Review item | Priority | Resolution |
|---|---|---|
| Ship CR-MECH4 and the drop points in the real source; re-run with zero overrides | high | **Done.** Both are in the source, regenerated and rebuilt. Run D used no overrides: **30/30**. Before, the shipped result was 0 orders. |
| 30-seed unattended batch on the shipped config, count first attempts, plus the person scenario | high | **Done.** **30/30 on the first attempt** (lower bound 90.5 %) and 0 retries. The person run passes: SLOW 0.73 s, HOLD at 0.72 m, resume, pick. |
| Resolve the bin conflict; centre the drop points; one 66 mm item in the order | high | **Done.** The CAD bin (X 82-328) is taken as truth: twin basket, in_basket check and drop points [0.05, 0.11, 0.17]. The tea box is 66 mm: 30/30 in the bin. Found a CAD divider at X 160 under drop 1 → CR-MECH8. `spec.BASKET` update → CR-MECH8 (base/CAD owner). |
| Close the grasp capture gap by rule | high | **Done in sim.** With taped outlines (±10 mm) the sd falls from 14.4 to 7.6 mm. The 66 mm box is 30/30 but has a worst margin of 0.9 mm, so the rule is **≤ 50 mm items** (9.6 mm worst margin). The wrist-cam nudge is not implemented. |
| Find the "stack not ready" cause | high | **Root cause found and fixed.** It failed in 1 of 5 solo launches. Cause: a lost FastDDS change_state response hangs the Humble lifecycle_manager. `nav2_bringup_guard.py` fixes it: 10/10 solo, 31/31 batch, and 2/2 fault-injected recoveries in 19 s. |
| CR-MECH3 without ELBOW_FB | medium | **Rewritten** as the stow-before-power-off / ELBOW_STOWED start rule (firmware owner). |
| CR-MECH1 + CR-MECH2, pan numbers agree everywhere | medium | **CR-MECH2 applied.** It covers constants and generated consumers, the emulator defaults, actuators.md and CONTRACT.md. CR-MECH1 is in the docs; the CAD lug is the head owner's. |
| Arm SF 2.0 unproven until BT-2b | medium | **Accepted and stated.** BT-2b is on the bench list. A cap of about 7 N is a team call. |
| CR-MECH5 / CR-MECH7 | low | **Done.** The script and JSON are in the repo, and the 10.7 s re-run gives a max relative difference of 0. The e2e harness is fixed. |
| E-stop coast bench line | low | **Added** to the bench change request. |
| No new scenarios, videos or renders | — | **Kept.** No new mechanism scenarios, videos or renders. |

# AutoCart: power budget and mechanical robustness audit (2026-11-22)

**Inputs.** The robot audited is the one in the current integration: base rev G, mast rev3b (Tr8x2 lead-screw lift), arm REV4 (uncut 500 mm spine, single stage, V-wheels), head rev3.1 (pan servo, fixed tilt). Sources were `cad/out/*_report.json`, `cad/out/integration_report.md` (FINAL rev3) and `sim/model/autocart.xml` (the integration MJCF). The electrical design is `elec/electrical_design.md` rev C2. Firmware thresholds come from `fw/lib/core/src/params.h` and `robot.cpp`. The `fmea_*.json` files review rev2 (worm, omega belt, slide shoes) and are mostly out of date. Their items that still apply are carried into the tables below.

**What was run.**
1. The full 30-scenario MuJoCo suite on gpu-4090, using the integration `autocart.xml` rather than the placeholder.
2. Ten drive and terrain scenarios again with the DRV8871 fallback current limit (75 kΩ, 1.97 N·m).
3. Per-rail current profiles computed from both runs (`rail_profiles.py`).
4. The worst 8-second windows fed into a new ngspice profile deck (`spice/gen_and_run.py`). It has 40 cases: 5 segments × 4 battery states × with and without a double servo stall. It uses the C2 fuse, wiring and capacitor values and a LiFePO4 Thevenin battery model.
5. An independent hand-calculation script (`robustness_calcs.py`).

All data is in `plan/robustness_power_data/`.

---

## Verdict

**Power: passes, with one change.**
- Worst battery current: **8.5 A peak**, **3.7 A as a 5-second mean** and **4.4 A as a 1-second mean**. This case stacks a nearly empty, cold pack, the fallback current limit, wheels at the limit on an oblique elevator sill or a fast sill, and both servos stalled.
- The BMS allows 10 A continuous and 15 A for 5 s. The worst 1-second mean leaves a factor of **2.3** on the 10 A rating and the peak leaves **1.8×** on 15 A.
- No false e-stop and no brownout in any case.
- **One change:** if the 75 kΩ fallback current limit is fitted, F2 runs at 91 % of its rating. Make F2 a **10 A fuse** in that case (CR-E1).
- Runtime per charge is **about 16 h on a demo duty cycle**, and at least 2.7 h of continuous worst-case rough-floor driving. **The laptop's own 90 Wh battery runs out first, after about 1.5-2.5 h.**

**Mechanics: four load paths fail ROBUSTNESS_REQ, and all four have zero-cost fixes.**

| # | Problem | SF now | Fix | SF after |
|---|---|---|---|---|
| 1 | Lift: lowering onto anything (or over-driving the bottom) pulls 126-251 N axially on the NEMA 17 shaft and stretches the helical coupler | 0.06-0.12 vs ~15 N allowed | Bottom thrust collar on an M8 washer (CR-M1) | Motor shaft unloaded; pinch force capped at 54-83 N |
| 2 | Arm-to-carriage joint: the bolt patterns do not line up, and the fallback M3 captive nuts are too weak | 2.3-2.4 in a 3 g bump or lift crash | 4× M5 on a 40 × 120 pattern (CR-M2) | 12.5 |
| 3 | Head: a 50 N shove at the camera loads the hobby-servo output shaft | 0.44 | Catch skirt at r 35 mm (CR-H1) | Lands after 0.8° |
| 4 | Mast foot under the arm moment: the tie bolts rely on T-nut friction in a vertical slot | 6.9 static, 2.3 in a 3 g bump | 4 mast-side bolts instead of 2 (CR-M3) | 4.6 |

Three items stay **below 3 on stability rather than strength**. They are owned by other streams and are listed with their status:
- The arm pushing into a shelf can rock the robot: rock force 7.5 N against the 8 N cap.
- The lift stepper torque factor is 2.97 at 0.5 A.
- Drive traction is 1.2, a physical limit.

---

## A. Power

### A1. Battery current per rail from the sim (integration model, battery at 12.8 V)

The sim's wheel actuator is a pure torque source: at speed it asks for more than the bus voltage. Supply current is therefore capped at duty 1 (I_supply ≤ |I_motor| / 0.95). The stepper model is 2·I²R plus mechanical power / 0.8, with 10 % driver loss. Servos are 5.1 V × I / 0.88 at the buck input. Fixed loads are the relay coil (0.17 A) and 0.02 A of LEDs and dividers. The laptop USB loads (ESP32, lidar, webcam) are on the laptop's battery, not the robot's.

| Segment | Peak (A) | Max 5 s mean (A) | Mean (A) | F2 drive peak (A) | F3 VM peak (A) | F4 buck in peak (A) | Ah per run |
|---|---|---|---|---|---|---|---|
| elevator 30° oblique, **fallback limit** (pushes on the wall 7 s at the limit) | 5.50 | **3.06** | 2.39 | 5.18 | 0.21 | 0.15 | 0.0106 |
| elevator sill fast 0.39 m/s, **fallback limit** | **7.35** | 1.59 | 0.72 | 7.03 | 0.05 | 0.12 | 0.0032 |
| 6 mm lip, fallback limit | 6.96 | 1.12 | 0.64 | 6.64 | 0.06 | 0.11 | 0.0029 |
| 13 mm threshold 30° oblique, stock limit | 3.74 | 1.60 | 1.22 | 3.41 | 0.13 | 0.11 | 0.0054 |
| 13 mm threshold fast, stock limit | 4.85 | 1.59 | 0.72 | 4.51 | 0.06 | 0.11 | 0.0032 |
| aisle driving with people (32 s) | 2.25 | 1.18 | **0.70** | 1.93 | 0.05 | 0.10 | 0.0062 |
| drive e-stop from 0.39 m/s | 2.80 | 0.92 | 0.52 | 2.48 | 0.05 | 0.10 | 0.0022 |
| reach high / low shelf (lift + arm + grip) | 0.55 | 0.47 | **0.38** | 0.20 | 0.21 | 0.10 | 0.0025 |
| lift top / bottom crash | 0.71 | 0.49 | 0.46 | 0.01 | **0.42** | 0.10 | 0.0009 |
| idle, armed | 0.34 | 0.32 | **0.32** | 0.01 | 0.05 | 0.10 | - |

The full table for all 40 runs is in `rails_summary.json`.

### A2. ngspice profile check (worst 8 s windows; `spice/power_profile_results.json`)

**Corners.** Battery state (open-circuit voltage / R0): full 13.4 V / 40 mΩ, nominal 13.2 V / 60 mΩ, 10 % 12.6 V / 100 mΩ, empty-and-cold 12.0 V / 150 mΩ. Each with and without a forced double servo stall for 2 s.

| Check | Limit | Worst case found | Margin | Verdict |
|---|---|---|---|---|
| BMS continuous | 10 A | 1-s mean 4.37 A, 5-s mean 3.65 A (elevator 30°, fallback limit, empty-cold, servos stalled) | 2.3× | PASS |
| BMS 15 A for 5 s | 15 A | peak 8.47 A (fast elevator sill, fallback limit, empty-cold, servos stalled) | 1.8× | PASS |
| BMS short-circuit trip vs ARM inrush | not documented | 118 A for 0.26 ms, I²t 1.5 A²s (elec C2, not re-simulated) | unknown | **bench gate** (bring-up step 7: 20 ARM cycles) |
| F1 15 A main | ≤ 75 % for continuous load | peak 8.5 A (57 %), RMS ≤ 3.8 A (25 %) | | PASS |
| **F2 7.5 A drive** | ≤ 75 % for continuous load; < ~80 % for repeated pulses | **6.80 A (91 %)** with the fallback limit for up to 7 s; 4.5 A (60 %) with the stock limit | thin | **change F2 to 10 A when the 75 kΩ fallback is fitted** (CR-E1). The 18 AWG feeds are fine at 10 A. |
| F3 5 A TMC VM | | 0.24 A from the sim; 0.8 A by elec design | ≥ 6× | PASS |
| F4 3 A buck input | | 1.46 A (49 %), both servos stalled | 2× | PASS |
| F6 5 A servo rail / DFR1015 rated 5 A | | 2.75 A (55 %) | 1.8× | PASS |
| F5 2 A relay loop | | 0.17 A | 12× | PASS |
| Buck headroom (input minus 5 V out) | ≥ ~1.0 V dropout; UVLO ~6.5 V | ≥ 5.4 V (empty-cold); buck input ≥ 10.49 V | 4 V over UVLO | PASS |
| Servo supply at stall | ≥ 4.7 V (bring-up gate) | 4.84 V | +0.14 V | PASS (valid only while each servo loop is ≤ 0.125 Ω) |
| **False e-stop** (firmware: VSW < 10.0 V for 3 × 1 ms) | 10.0 V | VSW min **10.49 V** at empty-cold with the fallback limit; ≥ 11.53 V at ≥ 10 % charge | 0.49 V / 1.5 V | PASS. Plus the ms-scale wheel reversal (elec c2, BUS_SW ≥ 10.51 V at the same corner): about 0.4 V left |
| Firmware BATTERY_LOW (loaded 5-s mean < 12.0 V) | | trips in every empty-cold case, never at ≥ 10 % charge (min 12.20 V) | | as intended: the robot is parked before the false-e-stop corner |
| ESP32 brownout | | on laptop USB, no coupling except ≤ 6 mV of ground shift (elec c2c) | | PASS |
| Regen into an open BMS (full pack, charge FET off) | bus must not pump | decel at 0.4 m/s² returns ~1.3 W; standing loads take ~4.6 W | 3.6× | PASS. The firmware braking modes (slow-decay or limit brake) recirculate inside the bridge. |

### A3. Runtime per charge

The EP1210 pack is 10 Ah, 128 Wh. About 9 Ah is usable before the loaded 5-s mean reaches 12.0 V and BATTERY_LOW latches; 8.5 Ah is planned with margin.

| Duty | Mean battery current | Runtime |
|---|---|---|
| Demo mix: 35 % driving (0.70 A), 25 % lift/arm/grip (0.38 A), 5 % thresholds and sills (1.2 A, worst), 35 % idle armed (0.32 A) | **0.51 A** | **≈ 16 h** |
| Continuous aisle driving | 0.70 A | ≈ 12 h |
| Elec design "typical" (1.9 A, conservative) | 1.9 A | ≈ 4.5 h |
| Continuous worst rough-floor driving at the fallback limit (5-s worst, held) | 3.1 A | ≥ 2.7 h |
| E-stopped, J1 plugged in | 0.01 A | 900 h. **Unplug J1 anyway**: the BMS runs the pack down to 8.8 V. |

- **The laptop is the real limit.** The ThinkPad P1 Gen 7 has a 90 Wh battery and draws roughly 35-60 W with ROS 2, Nav2 and YOLO plus the USB loads. That gives **about 1.5-2.5 h per session**.
- Charge the laptop between runs. **Do not power the laptop from the robot pack.** A 65-100 W USB-C PD supply would add 5.5-8 A to the 10 A BMS budget, and the pack would then last only about 1.5 h.
- The robot pack recharges in about 2.2 h on the bundled 14.4 V / 5 A charger.

---

## B. Mechanical robustness audit (ROBUSTNESS_REQ: static SF ≥ 3, survives hard-stop crashes)

**Load factors.** "3 g" = the 3 g bump factor the base and mast reports use. The sim shows 0.2-0.4 s wheel hops on thresholds, so 3 g is a reasonable impact estimate.

**Allowables marked † are estimates:**
- PETG: 45 MPa in-layer, 20 MPa across layers.
- M5 drop-in T-nut: 500 N slip along the slot, 1 kN pull-out.
- NEMA 17 axial load: 15 N (typical 17HS datasheet; the MT-1704 datasheet was not found).
- FIT0185 shaft yield: 600 MPa.

| ID | Module | Load path | Load | Capacity | SF | Verdict / fix |
|---|---|---|---|---|---|---|
| L1 | Lift | **Lowering onto an obstacle or over-driving the bottom, beyond the 5 mm nut lost motion.** The nut pulls the carriage down, the screw is pulled **up** off its 608, and the coupler and motor shaft take the thrust. | Stall thrust 126 / 173 / 251 N at 0.40 / 0.55 / 0.80 A (η 0.42). Sim bottom crash: 206 N. | NEMA 17 axial ~15 N †. Helical coupler: ±0.2-0.3 mm axial travel; at 200 N it stretches 1.3-4 mm †. | **0.06-0.12** | **FAIL.** decision_lift R10 treats this only as a "double fault". In practice it happens on **every** lowering onto a shelf board, the basket, an item or a hand that ends more than 5 mm below the expected contact: AprilTag errors of ~10 mm make that routine. **Fix CR-M1** (bottom thrust collar). |
| L2 | Lift | Top crash into the coaxial EVA pad | 175 N (sim), 200 N design | Top-block closed loop: set screws, 608, screw root, nut thread | 9-67 | PASS (mast report) |
| L3 | Lift | Upward stall mid-stroke (arm hits a board from below): screw pulled down, collar, 608, top block, 2 T-nuts sliding in the vertical slot | 200 N | 2 × 500 N slip | 5.0 | PASS |
| L4 | Lift | Lead screw whip (pinned-pinned, 5.5 mm root, span 773-788 mm) | 360 rpm (12 mm/s); 600 rpm (20 mm/s) | first critical speed 1032-1072 rpm | 2.9 / 1.7 (speed ratio 0.35 / 0.58) | PASS. 20 mm/s only after bench test T5. |
| L5 | Lift | Lead screw buckling | Never in compression: the screw hangs, and with CR-M1 the segment from nut to bottom collar is also in tension | Euler 138-143 N pinned-pinned | n/a | PASS. **Never fix the screw axially at the top in both directions**: that would put it in compression at stall (thrust > 140 N gives SF < 1). |
| L6 | Lift | Top collar and coupler set screws (seated in the thread groove or on the flat, Loctite 243) | 25 N hanging, 200 N crash | ~900 N each (positive key) | 9-72 | PASS. Loosening point: paint marks (V1). |
| L7 | Lift | Carriage V-wheels under the arm moment (axial on the V-flanks) | 25.4 N at 7.5 N·m | 30 N creep guideline; bearings ~340 N | 1.18 creep / > 13 fracture | **WEAR PART.** Do not park extended with a payload for more than 30 s (existing rule). Keep **4** spare wheels, not 2 (from the team V-slot kit). |
| L8 | Lift | Carriage stiffness / TCP droop and yaw | ≤ 10 mm required | V-flank preload | not calculable | Stays the day-1 **gate T8** (mast); plan B is drawn. Not a strength item. |
| L9 | Lift | Stepper torque factor while lifting 0.5 kg (sim, 12 mm/s, 0.5 A, derate 0.8 †) | | | **2.97** | Marginal. Bench test T2 sets the current (start + 20 %); **0.6 A gives ~3.6**. With CR-M1 the higher current no longer raises the pinch force on the motor. |
| A1 | Arm | **Arm stage bracket to lift carriage.** The patterns do not match (integration): the arm has 4× Ø5.5 for M5 into a "metal lift plate"; the mast's printed carriage has 8× M3 captive nuts and the gantry plate was dropped. | 7.5 N·m normal; 22.5 N·m in a 3 g bump; 23 N·m in a lift-driven crash (arm report) | M3 captive nut pull-through ~450 N | 7.2 normal / **2.3-2.4** bump or crash | **FAIL with M3.** **Fix CR-M2:** 4× M5 on a 40 (Y) × 120 (Z) pattern into M5 hex nuts captured in the carriage (no threads in plastic). Bolt tension 96 N vs ~1.2 kN gives **SF 12.5**. |
| A2 | Arm | Arm V-wheels (front-top, concentric) | 22.1 N | 30 N creep | 1.36 creep | WEAR PART (2 spares + the 4 above) |
| A3 | Arm | Spine and stage bracket; lift-driven crash with the gravity-seated nut (30 N at the fingertip) | 6.5 N·m; crash 23 N·m (33 MPa) | 2020 yield; M5 into metal | 15.5; crash 4.4 | PASS |
| A4 | Arm | Own-axis crash into the TPU pads | 10.3 N (sim, 10 N cap); 63 N if Vref is mis-set | Stops rated 210 N | 20 / 3.3 | PASS. Energy at 100 mm/s: stage 3.3 mJ + rotor 0.7 mJ. |
| A5 | Arm | Belt (GT2 6 mm glass) | 8-10 N cap | tooth jump ≫ 100 N | > 10 | PASS |
| A6 | Arm (stability) | Arm pushes into a shelf or a stuck item and the robot rocks | Belt cap 8 N | Rock onset 14.6 N square-on; **7.5 N in the worst direction** (sim, integration model) | 1.8 / **0.93** | **FAIL on SF 3** (stability, sim stream). The 8 N cap is needed for motion (arm SF 2.2-3.1). Rule: dock square to the shelf so the push is along ±X (rock force 17-21 N, integration table). Firmware stops extending when grip feedback or the palm ToF sees contact. |
| G1 | Gripper | Servo stall into the printed stops | 60 N at 15 mm | Tab in the layer plane | 16 | PASS. Fin-rays are wear parts (2 spares, T-slot swap in ~1 min). |
| H1 | Head | **50 N shove at the camera: SER0044 output shaft and bushing** | 2.29 N·m (camera centre), 4.23 N·m (camera top) | Hobby-servo output ~1 N·m † | **0.44** | **FAIL.** The stop ring lands only after 3.1° and is a last-resort catch. A shove at 1.1-1.2 m is the most likely contact in a crowd, and **no spare SER0044 exists** (qty 2, both used). **Fix CR-H1** (catch skirt). |
| H2 | Head | Head to mast, 2× M5 on aluminium sleeves into the tapped bores | 7.06 N·m (50 N shove) | Preload ~3 kN per bolt | 8.5 | PASS |
| M1 | Mast | **Mast foot under the arm moment (about Y).** The two angles' only lever about Y is 10 mm (single rail-top bolt at x -165, rail edge at x -155). So foot_tie_mx (-X) against foot_cheek_px (+X) carries it: lever ~56 mm; the 2 mast-side tie bolts sit in the **vertical** -X slot, so they hold by friction only. | 8.17 N·m → 146 N; 3 g → 438 N | 2 × 500 N slip | 6.9 / **2.3** | **MARGINAL in a 3 g bump.** **Fix CR-M3:** 2 more M5 in the tie's mast leg (4 in the -X slot), **SF 4.6**. Foot compliance also feeds TCP droop (gate T8). |
| M2 | Mast | Fore-aft: foot angles + 190 mm brace | 4.5 N·m; brace 70 N × 3 | T-nuts, PETG bearing | 4.8-7.8 | PASS |
| M3 | Mast | Mast 2040 bending at the foot | 8.17 N·m | 6063-T5 yield | 40 | PASS |
| M4 | Mast (stability) | **E-stop slap**: horizontal push at z 1.08 m that starts rocking (STOW, weakest edge) | | 10.5 N (-Y), 12.5 N (-X) | n/a | The robot rocks onto a rear skid or the front catch caster; the skid touches at 10.7°, the robot would tip at 18°, so **it does not tip**. **Fix CR-M4:** tilt the mushroom 45° up and out, so a slap pushes down as well as sideways. |
| B1 | Base | Drive output shaft bending (6 mm D-shaft, 25 mm overhang) | 49.7 N static; 149 N at 3 g | yield 600 MPa † | 8.7 / **2.9** | MARGINAL at 3 g. The output bearing is unrated. Keep base tests **T6/T8** as gates, with the outboard 608 (option D) as the fallback. |
| B2 | Base | Motor bracket plate and ears; gearbox face screws | 3.5-3.9 N·m; 25 N + 190 N per screw | PETG; die-cast thread | 3.3-7.0 | PASS (base) |
| B3 | Base | Casters: static, and climbing a 13 mm threshold (50 mm wheel: contact angle 61°, push = 1.83 × load) | 25 N static; 46 N push; 75 N at 3 g | ~200 N 2-inch rubber caster †; saddle bolts | 8.0 / 2.7; saddle 5.6-8.1 | PASS (caster rating on the box to be confirmed) |
| B4 | Base | Front wall crash at 0.39 m/s | 0.89 J, 181 N peak | Foam + lidar-stand L-foot | 7.4 | PASS. The ToF wedge is a deliberate sacrificial part (SF 3.5, spare printed). |
| B5 | Base | Laptop / battery / tray retention | 14.8 N / 11 N / 19 N | Lips, ears, nylocs | 20-80 | PASS |
| B6 | Base | Drive traction on an elevator sill | 56 N needed | 66 N (traction ceiling) | 1.2 | Physical limit (base decision 1a). Crossing rule: stowed, within 15° of square, 0.25 m/s, never stop on a sill. |

### B2. Hard-stop crash energy per axis

| Axis | Speed | Kinetic energy | Force at the stop | What takes it | Survives? |
|---|---|---|---|---|---|
| Drive (wall) | 0.39 m/s | 0.89 J | 181 N peak (10 mm foam, ×2 for bottoming) | Lidar-stand foam + L-foot (SF 7.4); clip horns (SF 13) | Yes |
| Lift top | 12 / 20 mm/s | rotor 3.8 / 10.7 mJ + carriage 0.14 / 0.4 mJ | current-limited 170-200 N (sim 175 N) | Coaxial loop inside lift_top_block (SF 9-67) | Yes |
| Lift bottom | 12 mm/s | as above | 25 N for 5 mm, then 126-251 N into the **motor shaft** | Today: coupler and motor bearing (SF 0.06-0.12). With CR-M1: collar, washer and lift_foot (≤ 83 N, friction-capped) | **Only with CR-M1** |
| Arm out / in | 100 mm/s | 3.3 + 0.7 mJ | 8-10 N (63 N with a mis-set Vref) | TPU pads rated 210 N | Yes |
| Gripper | servo | < 1 mJ | 60 N at 15 mm | Printed tab (SF 16) | Yes |
| Head pan | 120°/s | < 1 mJ | ≤ 24 N at the camera (servo stall) | Servo position limit; there is no hard stop. A shove is the governing case (H1). | Yes, after CR-H1 |

### B3. Vibration-loosening points (each needs the treatment named; none are adjusted again after build day)

| # | Joint | Treatment |
|---|---|---|
| V1 | Lift coupler (2 set screws) and top collar (2 set screws in the thread groove) | Motor side on the shaft flat; Loctite 243; paint mark; check after test T3 |
| V2 | Drive wheel hubs (Pololu #1999) on the FIT0185 D-shaft | **Both set screws, one on the D-flat; Loctite 243;** paint mark; check daily (base FMEA RPN 16) |
| V3 | Arm GT2 pulley grub screws | On the D-flat; Loctite 243 (arm report) |
| V4 | All V-wheel axles (lift 4, arm 4) and the eccentric spacers | Nyloc; metal-to-metal clamp (2.5 N·m eccentric, 4 N·m concentric); do not re-tune |
| V5 | Frame T-nut bolts (18 corner brackets, motor brackets, caster saddles, mast foot, brace) | Pre-loaded roll-in or drop-in T-nuts at 4 N·m; **paint-pen witness marks on every structural bolt**; Loctite 243 on the motor brackets, caster saddles and mast foot (bolts that are never re-opened) |
| V6 | Servo horns: head pan 4× M3 into the aluminium horn, gripper horn, and the M3 spline screw of each servo | Loctite 222 (low strength: the screws stay removable) |
| V7 | Tray: DRV8871, buck, relay, fuse-holder and J7 **screw terminals** | **Crimp ferrules on every stranded wire in a screw terminal** (CR-E2); re-torque check in the pre-session checklist; tray on 4 studs with nylocs (base) |
| V8 | Lidar (M2.5) and ToF/BNO/buck mounts (self-tapping into printed pilots) | Loctite 222 on the lidar screws. Self-tappers are never re-tightened (base); if one strips, use a longer screw. |
| V9 | Head to mast, 2× M5 on sleeves | 3 N·m, Loctite 243 |

### B4. Cable flex points

| # | Where | Motion | Risk | Requirement |
|---|---|---|---|---|
| C1 | Carriage moving loop: J5 16-way ribbon + gripper 20 AWG pair + arm motor 4 × 22 AWG | 675 mm of lift travel, ~300-500 cycles in build week | Loop snags on the base or basket; rubs the greased screw (hair, lanyard and cable wrap, decision_lift R11); IDC pull-out | Fixed anchor at about mid-travel (z ~640) so the loop needs only ~travel/2 + slack. Bend radius ≥ 25 mm. Printed comb keeps it ≥ 40 mm from the screw on +Y. P-clip strain relief at **both** ends before any IDC (elec C7). |
| C2 | Arm 10-way rolling ribbon | 339 mm reach, R10 rolling loop | Conductor fatigue at the anchors | Strain-relief bars at both anchors; 200-cycle bench test BT-3 (arm) |
| C3 | Head pan: C270 USB + J6 harness | ±130° twist | USB dropout (head FMEA RPN 16) | U-loop ≥ 150 mm, P-clips both sides; firmware soft limit ±130° |
| C4 | Laptop ports: lidar USB-C, webcam USB-A, ESP32 micro-USB→C | Bumps, laptop removal | Port damage; lidar dropping mid-run | Cable P-clipped to the base within 50 mm of each laptop port. ESP32 micro-USB clamped within 30 mm (elec C4). |
| C5 | Drive motor and encoder leads; lift phases at the mast foot | Fixed | Vibration chafe | Comb or zip-tie every 100 mm; no lead loaded at a connector |
| C6 | E-stop pair along the mast spine | Fixed | Slap on the button pulls the leads | Zip tie on the bracket top bar (mast); ferrules in J7 |

### B5. Wear parts (cheap, swapped in minutes, spares printed before build week)

| Part | Swap time | Spares |
|---|---|---|
| Mini V-wheels, lift + arm | ~5 min, no re-tune (eccentric is metal-clamped) | **4** (team kit) |
| Fin-rays | 1 min | 2 |
| TPU arm stop pads, belt clamp, arm floor strip | 2-5 min | 1 each |
| ToF wedge (sacrificial), laptop clips (horns), lidar-stand foam | 2 min | 1 / 2 / spare foam |
| EVA pad + washers (lift) | 5 min | 2 |
| Brass Tr8 nut | 15 min | Replace if axial play > 0.3 mm (about $3, outside this BOM) |
| Spare caster | 5 min | 2 (in the 4-pack) |
| SER0044 | 10 min | **None.** If the head servo is damaged, fit the existing M3 fallback pin (pan fixed at 0). |
| NEMA 17, TMC2209 | 15 min | 1 each (the old head-pan set) |
| Head camera bracket | 2 min | 1 (it is the fuse in front of the servo) |

---

## C. Exact fixes

**CR-M1, mast: bottom thrust collar on the lead screw.** Zero cost from lab stock: one 8 mm shaft collar (or a third coupler half) and one M8 DIN 125 steel washer.
- Add a fixed thrust face across the screw on `lift_foot`, **above** the coupler (the bridge already spans z ~300-360). It is a printed PETG face, loaded in compression across the layers, with the M8 washer pressed in.
- Fit a shaft collar on the screw directly **under** that face. Seat its 2 set screws in the thread groove with Loctite 243, the same way as the top collar.
- Set the gap with a 0.3-0.5 mm feeler (two business cards) while the screw hangs on its top 608. This is a one-time setting, and any gap under 1 mm works.

What it does:
- When the nut pulls the carriage down onto an obstacle, the screw rises by at most the gap and the collar bears on the washer. Thrust then goes through the collar, washer and lift_foot into the mast's 2 M5 T-nuts (slip 1 kN, **SF ≥ 5**). The coupler sees ≤ 0.5 mm of stretch and the motor shaft no longer carries the thrust.
- Steel-on-steel washer friction (μ 0.15-0.3, 5.5 mm radius) adds 0.8-1.7 mN·m per N of thrust. That **caps the downward pinch and over-drive force at 54-83 N at 0.55 A** (40-60 N at 0.40 A), instead of 126-251 N. Hands, the shelf, the basket and items are safer.
- The screw stays in tension in every case (L5).

Keep the stow-dip step check: a stalled downward move shows up as a home-switch count mismatch within one pick cycle.

**CR-M2, mast + arm: one carriage-to-arm bolt pattern, 4× M5 on 40 (Y) × 120 (Z)** at (y -130 / -90, z_arm ± 60).
- Carriage: M5 hex nuts captured in through-pockets from the -X side (no threads in plastic). Delete the 8 M3 captive-nut holes.
- Arm stage bracket: move its Ø5.5 holes to ±60 and add 15 mm fender washers on the PETG flange (as in the arm report).
- Keep the arm flange within z_arm ± 70 so the carriage wheel nylocs at ± 80 stay reachable, as the mast requested.
- Result: SF 12.5 at the 23 N·m crash moment.

**CR-M3, mast: foot_tie_mx with 4 bolts in the mast -X slot** (z 120, 136 → add 160, 180; same drop-in T-nuts, 2 more M5×10).
- Tie leg height 80 → 120 mm, printed y-face down as now, so the tension stays in the layer plane.
- 3 g SF 2.3 → 4.6.
- Optional and zero cost: cut the tie as a 25 × 3 aluminium flat bar from the same angle stock instead of PETG (creep-free).

**CR-H1, head: catch skirt.** Replace the r 15.5-18.5 stop ring with a skirt on the cradle at **r ≈ 35 mm**, with a **0.5 mm** vertical gap under the pan-stage rim. The gap comes from the print geometry: it is checked with a feeler, never shimmed.
- A 50 N shove then lands the rim after 0.8°, before the servo output carries more than its own play, so the moment goes into the skirt.
- Skirt contact load: 4.23 N·m / 35 mm = 121 N, about 3 MPa on a 40 mm² land (SF > 10 in compression).
- The rim must clear the skirt over ±135° of pan. Re-check the clash with the mast top that integration found (124.6 mm³).

**CR-M4, mast (+ elec C8): e-stop mushroom tilted 45° up and outward** on its bracket, at the same height (~1.05-1.08 m). A slap then pushes down and sideways, which adds restoring moment. With the button facing sideways, a 10.5-12.5 N horizontal push starts rocking the robot. Keep the 22 AWG pair zip-tied on the bracket.

**CR-E1, elec: F2 = 10 A ATC whenever the 75 kΩ ILIM fallback (2.99 A) is fitted.** F2 sits at 6.8 A, 91 % of 7.5 A, for up to the 2 s overload back-off. 18 AWG feeds are adequately protected at 10 A. Keep 7.5 A with the stock 30 kΩ (60 %). Lab stock, $0.

**CR-E2, elec: crimp ferrules on every stranded conductor clamped in a screw terminal** (DRV8871 VM and motor terminals, DFR1015, relay socket blocks, J7). Add "tug test + re-torque" to the pre-session checklist.

---

## change_requests (other owners; nothing outside plan/ was edited)

| ID | To | Request |
|---|---|---|
| CR-M1 | mast (cad/src/mast.py, decision_lift R10) | Bottom thrust collar + M8 washer face on lift_foot above the coupler, gap 0.3-0.5 mm (section C). Update R10 and the "pinch" text: lowering stalls now cap at 54-83 N and the motor shaft carries no thrust. |
| CR-M2 | mast + arm | Carriage-to-arm interface = 4× M5 on 40 × 120 (y -130/-90, z_arm ± 60) with captured M5 hex nuts in the carriage. Arm bracket holes moved to ±60, fender washers. Update spec CARRIAGE_BOLT_PATTERN_YZ = (40, 120) and the fastener note (M5). |
| CR-M3 | mast | foot_tie_mx: 4 M5 in the mast -X slot (add z 160/180), leg height 120 mm; optional Al flat bar version. |
| CR-M4 | mast + elec (C8) | E-stop mushroom tilted 45° up and outward, same height. |
| CR-H1 | head | Catch skirt r ≈ 35 mm, 0.5 mm gap, replacing the r 17 ring; re-check the cradle/mast-top clash found by integration. |
| CR-E1 | elec | F2 10 A when the 75 kΩ ILIM fallback is fitted; fuse table and bring-up step 8 note. |
| CR-E2 | elec | Ferrules on all stranded wires in screw terminals; pre-session tug + re-torque. |
| CR-E3 | elec / fw | Lift run current: the sim gives a torque SF of 2.97 at 0.5 A (12 mm/s, 0.8 derate). Bench test T2 should expect ~0.6 A. With CR-M1 a higher current no longer raises the pinch force on the motor. |
| CR-S1 | spec.py owner | ROBUSTNESS_REQ notes: "lead screw always in tension (hung at the top, thrust collar at the foot, never fixed at both ends)"; LOAD_REQ: arm-to-carriage = 4× M5 40 × 120. |
| CR-B1 | base | Wheel hubs: both set screws, one on the D-flat, Loctite 243, witness marks. Keep the T6/T8 gate on the FIT0185 output shaft (3 g SF 2.9, bearing unrated) with the outboard 608 fallback. Witness marks on all frame bolts. |
| CR-SW1 | sw / fw | (a) Dock square to the shelf: the arm push direction must stay within ±20° of ±X, where the rock force is 17-21 N; in the worst diagonal it is 7.5 N, below the 8 N cap. (b) Stop extending the arm on contact (grip feedback or palm ToF). (c) Session planning: the laptop battery (~1.5-2.5 h) limits runs, not the robot pack (~16 h demo duty). Never power the laptop from the robot. |
| CR-SIM1 | sim | (a) The wheel actuator is a pure torque source: at speed it demands more than the bus voltage (up to 17 V requested). Add a back-EMF / duty-1 limit, or the battery_A metric over-reads by up to 30 % in fast scenarios. (b) Set motors.json lift `stop_rating_N` and model the bottom lost motion plus collar (CR-M1). (c) Add firmware DRIVE_OVERLOAD (back off after 2 s); the sim held the limit for 7 s in elevator_enter_yaw30. |
| CR-SHEET1 | sheet | No purchase is needed for any fix: 8 mm collar, M8 washer, 10 A fuse, ferrules, M5 nuts and Loctite are lab or team stock. **The BOM in parts.json now totals $498.32** (not $505.37), so only $1.68 of headroom is left: if the collar has to be bought (~$2-3) the cap is exceeded. Use lab stock or the third half of a coupler. |

## Files

- `plan/robustness_power_data/rail_profiles.py`: per-rail profiles from the sim timeseries. Outputs `rails_summary.json` and `spice/pwl/*.pwl`.
- `plan/robustness_power_data/spice/gen_and_run.py`: the ngspice profile deck generator and runner. Output `spice/power_profile_results.json`; netlists and data on gpu-4090 in `~/autocart/runs/robustness_power/spice/`.
- `plan/robustness_power_data/robustness_calcs.py` → `robustness_calcs.json`: the hand calculations behind section B.
- `plan/robustness_power_data/sim_autocart/`, `sim_ilim_fallback/`: the sim runs (integration model; 50 Hz CSVs, metrics).

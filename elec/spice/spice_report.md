# AutoCart circuit simulation report (ngspice, rev C / C1 electrical design), report rev 2

Date 2026-11-21. Rev 2 applies the guide review: GPIO14 sense with a 10 nF filter re-simulated, the low-pack blind spot simulated, a new slim ARM-inrush deck (`02d`) that replaces the aborted run and ranks the BMS-trip fallbacks, an automated `evaluate()` step (22 asserts, all pass, `results/evaluation.json`), and bench go/no-go gates in place of further simulation. Simulator: ngspice-41 on gpu-4090 (conda env `autocart`, `nice -n 10`, 8 parallel jobs).
Inputs: `elec/electrical_design.md` rev C including the **ERC rev C1** changes made during this run (servos fed only by 20 AWG pairs, loop 0.125 ohm; encoder 5 V divider 10k/15k). All component values are taken from that document; values it does not give are listed as **assumptions** in each check.

## Files

| File | What |
|---|---|
| `01_estop_relay.cir` | Check 1: relay coil decay (no clamp / 1N4007 / 1N4007 + 24 V zener), BUS_SW decay with 0 / 1k / 680R / 470R bleed, 87a to EN, GPIO14 sense option |
| `02_inrush_12v.cir` | Check 2: battery + BMS + wiring + fuses + relay + 2x DRV8871 (averaged H-bridge with current chopping) + FIT0185 electro-mechanical model + TMC load + DFR1015 + both SER0044 + GPIO35 divider + ground network |
| `02b_hotplug_j1.cir` | Check 2b: XT60 hot-plug into BUS_AO with contact bounce (tests the "~29 V ringing" statement) |
| `02d_arm_inrush.cir` | Check 2d (rev 2): slim relay-close deck, battery to BUS_SW caps + DFR1015 module cap + buck soft-start; ranks the BMS-trip fallbacks |
| `02c_usb_3v3.cir` | Check 2c: laptop USB to DevKitC LDO to 3V3, incl. VL53L5CX at the end of the 1.6 m ribbon |
| `03_adc_dividers_mc.cir` | Check 3: Monte Carlo (4000 runs, 1 % and 5 %) of the home ladder, VSW, servo FB, EN and encoder dividers |
| `04_encoder_levels.cir` | Check 4: four encoder interface options at 2.9 kHz and 4 kHz, 0.5-1 m cable |
| `05_i2c_rise.cir` | Check 5: bus A and bus B rise time and VOL, distributed RLC ribbon model, 60-110 pF/m, 1.6 and 2.0 m |
| `run_all.py` | Runner: scenario table, parameter substitution (an unknown parameter name now raises), parallel ngspice, result parsing, Monte Carlo statistics, `sanitize()` (moves known model artefacts to an `artefacts` key), `evaluate()` (22 asserts), `--merge`, `--evaluate`, plots |
| `results/results.json` | All measured numbers per scenario; `c2_arm_hi` is flagged `superseded`; the c5 negative `.meas` rise times and the ±1.2 kV c2b BUS_AO values sit under `artefacts`. `results/evaluation.json`: pass/fail of every assert. `results/logs/`, `results/netlists/`, `results/plots/*.png` |

Re-run: `rsync -az elec/spice gpu-4090:autocart/proj/elec/` then on gpu-4090 `cd ~/autocart/proj/elec/spice && nice -n 10 python run_all.py --out ~/autocart/runs/elec_spice/<run>` (about 13 min, most of it check 2). Subset: `--only c1_,c2d_ --merge results/results.json` (about 1 min; this is how rev 2 was produced). Asserts only: `python run_all.py --evaluate results/results.json`. **Do not extend the decks further:** the remaining uncertainty is in assumed parts (relay coil L, BMS trip, motor L, DevKitC diode/LDO, ribbon pF/m) that the bench gates in §6 settle faster.

## Verdict summary

| # | Check | Result | Required change |
|---|---|---|---|
| 1a | Relay drop-out with the 1N4007 | **PASS** (coil L assumed 0.15-0.5 H) (coil current below drop-out 2.5-12 ms after the press, plus mechanical time; under the 20 ms bring-up limit) | none (the diode is mandatory: without it the e-stop contacts see kV-class spikes) |
| 1b | What stays powered | **PASS** (as designed: drives and servos lose power, EN = 3.40 V at 14.6 V / 2.79 V at 12.0 V, logic on USB unaffected). **Blind spot:** a welded 87 contact keeps everything live and is invisible to firmware | Start-of-session e-stop check (§1) |
| 1c | Firmware sees the e-stop | **FAIL with VSW alone** (BUS_SW takes 178-314 ms to fall below 10 V: steps lost on the lift, PI windup, un-commanded resume after a loop glitch). **PASS with GPIO14 ESTOP_SENSE + 10 nF**: HIGH 1.4 ms (14.6 V) / 2.4 ms (12.0 V) after 87a makes. | EN net → 100k → GPIO14, **10 nF to GND at the pin**; VSW < 10 V demoted to a 30-50 ms backup; ARM lockout below 11.5 V resting (§1) |
| 2a | Motor start / reversal inrush on 12.8 V | **PASS** (motor L and inertia assumed). Battery peak 6.7 A (stock ILIM), 8.7 A (fallback ILIM, empty pack): under the 10 A BMS rating. BUS_SW minimum 10.51 V in the worst corner, so no false ESTOP. | none for the rails. **Firmware:** ramp the duty for stops and reversals too (see 2a) |
| 2b | DFR1015 / servo brown-out | **PASS** (no transient dip; both servos stalled: 4.85 V at 5.10 V buck, 4.75 V at 5.00 V; neither is a brown-out) | Relax bring-up step 11 to **≥ 4.7 V at stall** (no unit selection). Valid only while the servo loop stays ≤ 0.125 ohm (§7) |
| 2c | ESP32 / 3V3 brown-out | **PASS for motor events; supply PASS if the DevKitC/port assumptions hold** (they couple only as ≤ 6 mV of ground shift). **Supply is marginal** in the worst USB corner (4.75 V port, 0.35 ohm cable, VBUS Schottky on the board, worst AMS1117 dropout): 3V3 drops to 2.88 V at the ESP32 and 2.78 V at the VL53L5CX. Nominal: 3.25 / 3.15 V. No ESP32 reset in either case (brown-out detector at 2.43 V). | Day-0 check; fallbacks in section 2c |
| 2d | Relay-close (ARM) inrush | **PASS for F1 / relay; BMS trip unverified**: 86 A peak, > 30 A for 120 µs (226 µs if the buck has no soft-start), I²t ≤ 0.72 A²s (new `02d` deck; replaces the aborted run). 110 A if the caps are low-ESR types. | **Day-0 gate**: 20 ARM cycles + 5 J1 plug-ins on the real pack. Fallback order if the BMS trips: (1) remove the external 220 µF at the DFR1015 input → 69 A; (2) DRV caps 220 → 100 µF → 51 A; (3) 0.1 ohm 3-5 W in pin 30 → 35 A (§2d). Use general-purpose (not low-ESR) electrolytics |
| 2e | J1 hot-plug | **PASS**: TMC VM ≤ 15.0 V (≤ 17.9 V with a bounce that breaks the inrush), not 29 V | none |
| 3a | Home ladder (GPIO39) | **FAIL as specified** (−43 mV). **Conditional PASS** with thresholds 0.53 / 0.975 / 1.30 V, calibrated mV and 1 % parts: +38 mV on the arm / lift+arm boundary (thin), +202 mV on the none / lift boundary that homing uses | Homing must only use none → lift (arm retracted first). **Go/no-go at bring-up step 5** with steppers at 1 A; **pre-agreed digital fallback** (lift home GPIO39, arm home GPIO34, PAN_FB dropped) if any state is within 60 mV of a threshold or noise > 30 mV p-p (§3a) |
| 3b | VSW divider (GPIO35) | **PASS** (1 %: ratio error 1.7 %, pin ≤ 1.94 V; 5 % needs the planned two-point calibration) | none |
| 3c | Servo FB dividers (GPIO34/36) | **PASS at 11 dB** (pin ≤ 1.77 V with 5 % parts against a 2.45 V range); at 6 dB, 5 % parts fail (1.77 V > 1.75 V) | **ADC 11 dB on GPIO34/36** (firmware only) |
| 3d | EN divider (87a → 33k/10k) | **PASS** at 12.0-14.6 V (VIH margin ≥ 0.41 V; 0.01 V over VIO+0.3 at 14.6 V with 1 %, current ≤ 0.35 mA, harmless). Below ~10.3 V pack voltage EN falls under VIH. | none (note only) |
| 3e | Encoder 5 V divider 10k/15k (rev C1) | **PASS** (2.83-3.17 V; VIH margin 0.32 V, abs-max margin 0.28 V). The old 10k/20k failed abs max (3.52 V). | none (rev C1 already uses 10k/15k) |
| 4 | Encoder levels at max wheel speed | **PASS** for all options: rise ≤ 2.8 µs, threshold delay ≤ 1.5 µs, A/B edge spacing 41.7 µs at the 4 kHz / 60° worst case (≫ the 1 µs PCNT filter) | none |
| 5 | I2C rise times | **PASS on paper, most fragile item left**: bus B (1.32k, 1.6 m) 152-246 ns for 60-110 pF/m (limit 300 ns at 400 kHz), 298 ns at 2.0 m; crosstalk from the stepper phases in the same flexing ribbon not simulated. Bus A 170 ns | **Hard limit: bus B cable ≤ 1.8 m.** Fit **47 ohm series at the ESP32 now**. Speed decided by a 10-min bench test with steppers moving; any error → 100 kHz + VL53L5CX 4×4 ≤ 10 Hz. `i2c_b_task`: timeout, 9-clock recovery, auto re-init, never blocks `control_task` (§5) |

---

## 1. E-stop relay drop-out, flyback and what stays powered

**Model.** Coil 85 ohm in series with **L = 0.15 / 0.30 / 0.50 H** (assumption: no datasheet; this is a typical 40 A ISO-mini coil value, and the armature-closed value is the higher one). F5 is 0.15 ohm. The e-stop NC contact opens at t = 1 ms. Release is taken at the coil current for 3 V (35 mA, typical) and for 1.2 V (14 mA, the minimum release voltage, so the slowest case). BUS_SW holds 3 × 220 µF (ESR 0.15) and its loads are: the GPIO35 divider, the ARMED LED (2.2k), the DRV8871s in sleep (2 µA), and the DFR1015 with both servos holding, modelled as a constant input power of 0.15 W (idle) or 0.06 W (light) with a 6.5 V UVLO (assumption). 87a makes 3 ms after 87 breaks (assumed mechanical transfer time).

**Coil release (time after the button opens; mechanical release, typically 2-4 ms, comes on top):**

| Clamp | L = 0.15 H | L = 0.30 H | L = 0.50 H | Peak on the e-stop contacts |
|---|---|---|---|---|
| none | - (rings) | - | - | **4.5-8.5 kV** (arcs the contacts; not acceptable) |
| **1N4007 (rev C)** | 2.5 / 3.7 ms | 5.0 / 7.3 ms | 8.3 / 12.2 ms | 15.4 V |
| 1N4007 + 24 V zener | 0.6 / 0.7 ms | 1.2 / 1.5 ms | 2.0 / 2.5 ms | 39.9 V |

Each cell gives the time to the typical / worst drop-out current. With the 1N4007, the worst case plus ~4 ms of mechanics is about 16 ms, inside the 20 ms bring-up limit, so **keep the 1N4007**. The zener is an optional upgrade only if step 2 measures more than 20 ms. If the relay has a built-in resistor instead of a diode (typically 560-680 ohm), the contacts see about 0.17 A × 680 ohm ≈ 116 V plus the bus voltage. That is acceptable, but note it.

**What stays powered** (simulated together with check 2): with the e-stop pressed, BUS_SW (drives, DFR1015 and both servos) is disconnected. 87a puts **3.40 V on EN at 14.6 V and 2.79 V at 12.0 V** (TMC VIH 0.7 × VIO ≤ 2.35 V), so the lift and arm drivers are off. The ESP32, all sensors, the encoders, the lidar and the webcam stay on laptop USB. TMC VM stays on BUS_AO, so the drivers keep their state.

**BUS_SW decay: firmware detection (FAIL).** Time from the 87 contact opening until VSW < 10.0 V (the GPIO35 pin lags by ≤ 1.3 ms more):

| Bleed on BUS_SW | 14.6 V, idle (0.15 W) | 14.6 V, light (0.06 W) | 12.0 V, idle | Continuous draw at 14.6 V |
|---|---|---|---|---|
| none (rev C) | **178 ms** | **314 ms** | 74 ms | 0 |
| 1 kohm | 103 ms | 139 ms | 46 ms | 15 mA / 0.21 W |
| 680 ohm | 86 ms | 110 ms | 39 ms | 21 mA / 0.31 W |
| 470 ohm | 70 ms | 85 ms | 32 ms | 31 mA / 0.45 W |

The only e-stop input the firmware has is VSW < 10.0 V. A full-battery tap shorter than about 0.2-0.3 s cuts and restores power without the firmware ever entering ESTOP. On release, the drives (still PWM-ing), the servos and the steppers (EN released, STEP still running) resume without an ARM, which breaks the CONTRACT rule that ESTOP leads to DISARMED and needs an explicit ARM. A bleed resistor only shortens the window and costs up to 0.45 W.

**Why GPIO14 is required (the real reasons).** A twist-release mushroom button cannot be tapped for less than 0.3 s, so the short-press case is not the argument. The argument is:
1. **Loop glitches.** A loose e-stop loop wire, a vibrating connector or relay chatter gives exactly a short dropout. Without GPIO14 the firmware never enters ESTOP, and when the contact re-makes the drives, servos and steppers resume their old commands without an ARM.
2. **Lost lift position.** For 178-314 ms after EN goes high the firmware keeps sending STEP pulses to disabled TMC drivers. At 12 mm/s that is **2.1-3.8 mm of silently lost lift position**, which breaks the rev C rule "the lift stays homed through an e-stop". With GPIO14 the firmware stops STEP within ≤ 2.4 ms + 2 ms debounce of EN going high: **≤ 0.05 mm**.
3. **Wheel PI windup** over the same 0.2-0.3 s window, so the base lurches at the next ARM.

**Adopted circuit (zero cost except one 10 nF):** EN net → **100 kohm** → GPIO14 (input, no internal pull), **10 nF from GPIO14 to GND at the pin** (the node has 100 kohm source impedance next to stepper wiring; tau = 1 ms). Re-simulated (rev 2, `c1_*`):

| Case | EN while e-stopped | GPIO14 crosses VIH (2.48 V) after 87a makes |
|---|---|---|
| 14.6 V, 10 nF | 3.40 V | **1.4 ms** |
| 12.0 V, 10 nF | 2.79 V | **2.4 ms** |
| 14.6 V / 12.0 V, 4.7 nF | same | 0.7 / 1.1 ms |
| **10.5 V pack, 10 nF** | **2.44 V** | **never** (EN below VIH; the TMC EN also falls below its 0.7 × VIO spec near 10.3 V) |

The 100 kohm makes every GPIO14 fault harmless: output stuck HIGH gives EN = 0.30 V (drivers stay enabled as intended); stuck LOW while e-stopped gives EN = 3.15 V at 14.6 V and 2.59 V at 12.0 V (still above VIH); boot-time activity moves EN by < 0.3 V. GPIO14 is not a strapping pin.

**Firmware (CONTRACT):**
- GPIO14 HIGH for 2 consecutive 1 ms ticks: latch ESTOP, **stop STEP generation at once**, zero the wheel PI integrators, require an explicit ARM. If the arm was moving, re-home the arm (already the rule). This is what keeps "lift stays homed through an e-stop" true.
- **VSW < 10.0 V is demoted to a backup**: it must persist for **30-50 ms** before ESTOP is declared. This removes the thin 0.5 V false-ESTOP margin of the empty-pack fallback-ILIM corner (10.53 V, §2a), whose dips last milliseconds.
- **ARM lockout below 11.5 V resting pack voltage** (VSW read just before ARM). It protects the LiFePO4 pack and keeps the robot out of the region where EN while e-stopped (2.44 V at 10.5 V) falls under VIH for both the TMC EN and GPIO14.
- **Relay cross-check (free):** on ARM, require a GPIO14 HIGH → LOW transition and VSW rising above 10 V within 100 ms; if GPIO14 is HIGH while VSW > 10 V for more than 500 ms, raise a fault (relay out of its socket, mis-wired 87a, or BUS_SW back-fed).

**Welded-relay blind spot.** If contact 87 welds (it makes about 86 A on every ARM; a 40 A automotive relay tolerates this, so the risk is low), 87a never closes: the drives stay live, the steppers stay enabled, GPIO14 stays LOW and VSW stays up. Nothing in the circuit can detect this. **Start-of-session checklist item:** press the e-stop, check ARMED LED off, E-STOPPED indication on, firmware reports ESTOP, wheels do not respond to a jog.

Bring-up step 2 criterion becomes: "**GPIO14 HIGH within 20 ms of the press**; BUS_SW < 10 V within 400 ms". Pin budget 24/24, 0 spare. The bleed-resistor alternative is withdrawn.

## 2. Motor-start inrush on the 12.8 V system and brown-out

**Model.** Battery VOC / R_internal+BMS corners: **12.4 V / 0.10 ohm** (low charge, cold), **14.4 V / 0.04 ohm** (just charged), and **12.0 V / 0.15 ohm** (empty, worst). Wiring and fuses from §2: F1 12 mohm incl. 14 AWG, relay 10 mohm, F2 14 mohm, 18 AWG feeds 4 mohm, F4 35 mohm, F6 + 20 AWG 23 mohm. Servo loop 0.125 ohm (rev C1). Each DRV VM has 220 µF with ESR 0.15; the TMC bus has 470 µF plus a constant 0.8 A; the coil is 85 ohm.

DRV8871: averaged H-bridge, Rds(HS+LS) 0.565 ohm, slow-decay chopping at ITRIP. The stock limit is taken at its tolerance maximum **2.32 A**, the fallback at **3.22 A**. The duty cap min(1, 12/VSW) is applied.

FIT0185 (motor-shaft referred): R 1.71 ohm, L 1.5 mH (assumption), Ke = Kt = 0.0100 V·s/rad. Inertia as a 0.02 F back-EMF capacitor (J ≈ 2e-6 kg·m² incl. half the 12.3 kg robot, an assumption), friction 32.6 ohm (0.35 A no-load).

DFR1015: 5.10 V regulated (5.0 V variant also run), η 0.88, 5 µH / 10 mohm loop model, 470 µF out. SER0044 stall modelled as 4.0 ohm + 0.2 mH (1.2 A at 4.8 V), with **both servos stalling at the same instant as both motors**.

| Scenario | I_batt peak | BUS_SW min | VSW seen by GPIO35, min | DFR1015 in min | Servo V min (each) | Logic GND shift |
|---|---|---|---|---|---|---|
| both start, 12.4 V / 0.10 ohm | 6.70 A | 11.58 V | 11.60 V | 11.54 V | 4.85 V | 4.8 mV |
| both start, 14.4 V / 0.04 ohm | 6.07 A | 14.00 V | 14.06 V | 13.98 V | 4.85 V | 4.4 mV |
| full-speed reversal, 12.4 V | 3.92 A | 11.89 V | 12.03 V | 11.87 V | 4.85 V | 2.7 mV |
| reversal, fallback ILIM, 12.4 V | 6.24 A | 11.62 V | 11.76 V | 11.59 V | 4.85 V | 4.1 mV |
| **start, fallback ILIM, empty pack 12.0 V / 0.15 ohm** | **8.66 A** | **10.51 V** | **10.53 V** | 10.46 V | 4.85 V | 6.3 mV |
| servos only, buck at 5.00 V | 2.08 A | 12.15 V | 12.15 V | 12.12 V | **4.75 V** | 1.8 mV |

Plots: `results/plots/c2_start_lo.png`, `c2_rev_hi.png`, `c2_rev_fallback_lo.png`, `c2_start_fallback_empty.png`.

- **2a, rails:** no false ESTOP (worst 10.53 V against the 10.0 V threshold, margin 0.5 V, only with an empty pack plus fallback ILIM plus everything stalled). The BMS stays under 10 A continuous. F2 (7.5 A) carries at most 2 × 3.22 A.
- **2a, finding (firmware):** a step reversal or a step to zero duty at full speed puts the bridge into slow-decay **brake**. The brake current is set by back-EMF / R, **4.7 A**, not by ILIM. That is above the DRV8871 OCP minimum (3.7 A) and gives about 3.1 N·m at the gearbox (≈ 70 % of stall). The motor time constant is short, so it happens in milliseconds. The battery does not see it, but the gearbox and the driver do. **Rule:** the 0.4 m/s² ramp must act on the duty in every case, including stop commands, direction reversal and link-loss stop. Only faults use coast (both inputs LOW), and rev C already specifies that.
- **2b:** no transient brown-out: the 470 µF / 1000 µF at the servos cover the start. The static stall voltage is 4.85 V at a 5.10 V buck setting and 4.75 V at 5.00 V. This matches the ERC's 4.85 V.
- **2c (logic, `02c_usb_3v3.cir`):** motor and servo events reach the logic only as ground shift (≤ 6.3 mV running; −82 mV for < 0.3 ms at ARM). The ESP32 supply itself:

| Corner | DevKitC 5V pin min | 3V3 at ESP32 min | 3V3 at VL53L5CX (1.6 m) min |
|---|---|---|---|
| port 5.0 V, cable 0.25 ohm, Schottky on board | 4.50 V | 3.25 V | 3.15 V |
| port 5.0 V, no board diode | 4.84 V | 3.25 V | 3.15 V |
| **port 4.75 V, cable 0.35 ohm, diode, AMS1117 worst dropout** | 4.22 V | **2.88 V** | **2.78 V** |
| port 4.75 V, no diode | 4.56 V | 3.22 V | 3.12 V |

  The rev C note "VBUS ≥ 4.75 V at the DevKitC 5V pin" does **not** hold if the board has a VBUS Schottky (4.50 V nominal). Assumed loads: ESP32 80 mA with 250 mA 1 ms bursts, 105 mA fixed tray load, VL53L5CX 50-150 mA pulses, encoders 40 mA on 5 V. **Day 0 (add to step 5):** measure the 5V pin and 3V3 with a 150 mA load on 3V3. **If 3V3 < 3.15 V:** use a ≤ 0.3 m USB-C to micro-USB cable rated 3 A (thicker VBUS conductor), and keep the encoders on 3V3 rather than the 5V pin if the bench test allows. Never bridge the board diode.
- **2d (ARM inrush, relay closing into the discharged BUS_SW caps): see §2d below.**
- **2e (hot-plug, `02b_hotplug_j1.cir`):** with the e-stop pressed, plugging J1 charges the 470 µF TMC bank at 120-132 A peak (µs). TMC VM bulk and carrier nodes peak at **14.6-15.0 V** without bounce and **≤ 17.9 V** with a 20 µs contact bounce, far from 29 V; caps ≥ 25 V are adequate. The bounce that breaks 130 A shows a kV-class spike on the bare BUS_AO node in the model because there is no arc model; in reality the XT60 arc clamps it. EN sees ≤ 25 V through 33k for microseconds (≤ 0.7 mA, harmless). The rule "press the e-stop before plugging J1" stays.

## 2d. ARM inrush and the BMS-trip fallbacks (rev 2, `02d_arm_inrush.cir`)

The rev C1 re-run of the full switching deck aborted on a timestep at the ideal relay switch, and that model had no buck soft-start. The slim deck keeps only what matters in the first millisecond: pack, F1, 14 AWG, relay (contact makes over ~2 µs), F2, DRV feeds and caps, F4, the external 220 µF and the DFR1015's own input cap (assumed 22 µF / 30 mohm), the buck with an optional soft-start, the 1940 µF downstream of it, the TMC bank and the coil. Fresh pack 14.4 V / 0.04 ohm unless noted. 100 µF electrolytic ESR assumed 0.30 ohm, 220 µF 0.15 ohm.

| Variant | Peak | > 30 A | > 15 A | I²t | BUS_AO min | TMC VM min |
|---|---|---|---|---|---|---|
| rev C1, buck without soft-start | 85.8 A | 226 µs | 331 µs | 0.72 A²s | 6.96 V | 8.17 V |
| **rev C1, 1 ms buck soft-start** | **85.6 A** | 121 µs | 196 µs | 0.50 A²s | 6.96 V | 8.17 V |
| (1) external 220 µF at the DFR1015 removed | 69.5 A | 83 µs | 144 µs | 0.28 A²s | 7.34 V | 8.49 V |
| (2) = (1) + DRV caps 100 µF | 50.8 A | 35 µs | 75 µs | 0.11 A²s | 7.67 V | 8.77 V |
| (3) = (2) + 0.1 ohm in relay pin 30 | **35.1 A** | 21 µs | 83 µs | 0.08 A²s | 9.48 V | 10.28 V |
| 0.1 ohm only (caps unchanged) | 49.9 A | 123 µs | 256 µs | 0.31 A²s | 9.20 V | 10.05 V |
| DRV caps 100 µF only | 69.6 A | 79 µs | 137 µs | 0.27 A²s | 7.28 V | 8.45 V |
| low-ESR caps (0.05 ohm), no change | **110 A** | 108 µs | 163 µs | 0.65 A²s | 6.14 V | 7.46 V |
| low-ESR caps + 0.1 ohm | 57.3 A | 128 µs | 241 µs | 0.35 A²s | 8.93 V | 9.82 V |
| rev C1 on a part-charged pack 12.4 V / 0.10 ohm | 49.2 A | 87 µs | 211 µs | 0.25 A²s | 5.76 V | 6.82 V |

Plot: `results/plots/check2d_arm_inrush.png`.

Findings:
- The peak is set in the first 20 µs by the cap ESR and the wiring inductance; the buck soft-start changes only the tail (it halves the > 30 A time). The rev 1 figure of 84 A is confirmed (85.6 A), so the C1 abort did not hide anything.
- F1 (I²t ≫ 10 A²s) and the relay are fine in every case. The dip on BUS_AO lasts tens of µs and the logic is on USB, so nothing resets; the TMC VM dip (≥ 6.8 V) is above the TMC2209 UVLO.
- **The BMS short-circuit threshold is undocumented.** A latched trip mid-demo is a showstopper, so this is a **day-0 gate**, not a simulation question: before anything is mounted, on the real pack, release and press the e-stop 20 times and plug J1 5 times (e-stop pressed). The BMS must never cut out.
- **Fallback order if it trips** (each step is cheap and reversible, re-test after each): (1) remove the external 220 µF at the DFR1015 input (the module has its own input capacitor; −19 %); (2) DRV caps 220 → 100 µF (−27 % more, **only if the 100 µF parts are ordinary electrolytics**: the cut comes partly from their higher ESR; low-ESR 100 µF would give little); (3) 0.1 ohm 3-5 W in series with relay pin 30 (−31 % more; costs ~0.5 V at 5 A of drive current). All three together: 35 A, about 40 % of the rev C1 peak.
- **Do not buy low-ESR / polymer bulk caps** for BUS_SW: they raise the peak to 110 A.
- Caveat: the DFR1015 input cap and the 100 µF ESR are assumptions. Treat the numbers as ranking and order of magnitude; trust the bench test.

## 3. ADC dividers and ladders (Monte Carlo, 4000 runs)

Draws are uniform within tolerance, 3V3 uniform 3.15-3.35 V (from 2c), and each physical ladder resistor is shared by all four switch states.

**3a, home ladder GPIO39** (`3V3 -10k- node -[2.2k‖LIFT]-[4.7k‖ARM]- 1.0k`, 10k series):

| State | 1 % band | 5 % band |
|---|---|---|
| none | 0.282-0.309 V | 0.264-0.330 V |
| lift | 0.754-0.821 V | 0.716-0.862 V |
| arm | 1.131-1.229 V | 1.081-1.281 V |
| lift + arm | 1.377-1.490 V | 1.327-1.542 V |

With the specified thresholds 0.55 / 1.00 / 1.33 V and the design's own ±90 mV uncalibrated ADC error, the lift+arm state margin is **−43 mV** (1 %), so it **fails**. Re-centring alone does not fix it: the best possible half-gap at 1 % is 74 mV < 90 mV. A search over all E12 resistor sets found none that survives ±90 mV with four states, because the 3V3 spread is ratiometric. **Required:**
1. thresholds **0.53 / 0.975 / 1.30 V** (fault > 1.75 V or < 0.15 V unchanged);
2. read **calibrated** millivolts (`analogReadMilliVolts()`, eFuse calibration, about ±(2 % + 10 mV)), giving margins of +202 / +126 / **+38 mV**;
3. **1 % resistors** (at 5 % the lift+arm band overlaps the threshold even with a perfect ADC);
4. keep the bring-up logging of the four real readings and store per-robot thresholds in CONFIG if the margin looks thin.

The fix still needs three things to hold at once (1 % parts, eFuse-calibrated mV, re-centred thresholds) on an analog level that shares a ribbon with stepper phases. That is finicky under the team directive, so two more rules:

5. **Homing never uses the thin boundary.** Firmware retracts the arm before the lift homes (arm q = 0 is already 3 mm off its switch), so lift homing sees only none → lift (0.30 → 0.80 V; threshold 0.53 V; **+202 mV** calibrated margin). The +38 mV arm / lift+arm boundary only matters for the "both switches pressed" state, which is a fault-report case, not a homing edge.
6. **Go/no-go at bring-up step 5:** log `ladder_mV` for all four states (1000 samples each) with **both steppers running at 1 A**. **No-go** if any state's mean is within 60 mV of a threshold or the noise exceeds 30 mV peak-to-peak. On no-go, switch at once to the **pre-agreed digital fallback** (a 20-minute rewire, no debate):
   - lift home → **GPIO39** digital, arm home → **GPIO34** digital; each switch NC to GND, **10k pull-up to 3V3 + 100 nF at the pin** (GPIO34/39 have no internal pulls), keep the 10k series resistor; open = home;
   - remove the ladder resistors (2.2k, 4.7k, 1.0k) and the pan FB divider;
   - this drops **PAN_FB** (first on the drop order): at ARM the pan servo is commanded to its last stored setpoint and pan frames are flagged invalid for 0.5 s; the stall rule then uses time-out only;
   - CONTRACT: `switch_bits` from the two pins, `ladder_mV` = 0, LADDER_FAULT never set.
   This text must go into `electrical_design.md` §4 now (change request).

**3b, VSW (GPIO35, 100k/15k):** pin ≤ 1.94 V at 14.6 V (11 dB range 2.45 V). Ratio error 1.7 % (1 %) or 8.9 % (5 %), so the planned two-point calibration is needed for 5 % parts. PASS.

**3c, servo FB (GPIO34/36, 10k/10k, 6 dB):** with FB 3.3 V plus the 0.07 V servo-ground offset at stall, the pin reaches 1.70 V (1 %) or 1.77 V (5 %) against the 6 dB recommended maximum of 1.75 V. **Fix (adopted):** set both channels to **11 dB** (no hardware change, range 2.45 V, passes with 5 % parts). The low end below 150 mV is nonlinear at either attenuation: calibrate the servo end points away from 0 V.

**3d, EN (33k/10k):** at 14.6 V max 3.45 V (1 %) or 3.65 V (5 %), against VIO+0.3 = 3.45 V at VIO 3.15. The injection current is ≤ 0.35 mA ≪ 10 mA, so this is harmless. At 12.0 V min 2.75 V, VIH margin ≥ 0.41 V. EN drops below VIH only for a pack < ~10.3 V while e-stopped (end-of-life pack; the lift still self-locks). Also note: with USB unplugged and the battery plugged, EN back-feeds VIO / 3V3 with ≤ 0.35 mA (harmless).

**3e, encoder 5 V dividers (10k/15k, rev C1):** 2.83-3.17 V over 4.75-5.25 V VBUS (1 %), VIH margin 0.32 V, abs-max margin 0.28 V. PASS. The earlier 10k/20k reached 3.52-3.61 V (FAIL), so the ERC change is confirmed.

## 4. Encoder level shifting at maximum wheel speed

83 rpm × 131 × 16 PPR → 2.9 kHz per channel at 12 V. Worst case (duty cap not applied at 14.6 V) 3.5 kHz; simulated **4 kHz with A/B at 60°** (Hall misplacement) and a 1 m cable at 100 pF/m.

| Option | Rise 10-90 % | Delay to VIH | High level | Result |
|---|---|---|---|---|
| A: OC + 4.7k to 3V3 | 1.30 µs | 0.72 µs | 3.20 V | PASS |
| A2: OC with only an on-board 10k to 3.3 V | 2.78 µs | 1.53 µs | 3.20 V | PASS |
| B: on-board 10k to 5 V + 15k | 1.87 µs | 1.22 µs | 2.85-3.15 V | PASS |
| C: push-pull 5 V + series divider | 0.21 µs | 0.11 µs | 3.16 V (10k/20k at 5.25 V: 3.49 V, see 3e) | PASS with 10k/15k |

Falling delays are ≤ 0.11 µs. The worst-case A/B edge spacing at the logic threshold is **41.7 µs**, 40× the 1 µs PCNT glitch filter, so no count is lost. Duty distortion is ≤ 1.5 µs of 250 µs. Low levels are ≤ 0.1 V; the small negative excursion in the plot comes from the ideal switch in the model.

## 5. I2C rise times

Distributed 8-section RLC line, 28 AWG (0.213 ohm/m, 0.6 µH/m). Open-drain drivers: ESP32 40 ohm, sensor 60 ohm. Pin and board capacitance 18 pF (ESP32 end) + 15 pF (sensor end). Far-end pull-up to the sensor 3V3 (3.15 V).

| Bus | Pull-up | Cable | Rise 30-70 % | Limit | VOL / sink |
|---|---|---|---|---|---|
| A (100 kHz) | 3.2k | 0.3 m Qwiic, 100 pF/m | 170 ns | 1000 ns (also < 300 ns, so 400 kHz would work) | - |
| B (400 kHz) | 1.32k | 1.6 m ribbon, 60 pF/m | 152 ns | 300 ns | 0.14 V / 2.4 mA |
| B | 1.32k | 1.6 m, 85 pF/m | 198 ns | 300 ns | 0.14 V |
| B | 1.32k | 1.6 m, 110 pF/m | **246 ns** | 300 ns | 0.14 V |
| B | 1.32k | 2.0 m, 110 pF/m | 298 ns (no margin) | 300 ns | 0.14 V |

PASS on paper, but this is the likeliest source of mid-demo flakiness: 54 ns of margin at 110 pF/m and 1.6 m, zero at 2.0 m, on a flexing ribbon beside chopping stepper phases (crosstalk not simulated: pins 1-4 are separated from SCL/SDA 12/14 by GND 5/8/11 and the servo pair), and the arm and mast are being redesigned so the length may change. The high level at the sensor end is ≥ 3.16 V. The near-end undershoot (−0.36 to −0.47 V) comes from the ideal 5 ns driver edge.

Required:
- **Hard rule for the arm/mast stream: total bus B cable (J5 → carriage ribbon → arm rolling ribbon → Qwiic) ≤ 1.8 m.**
- **Fit 47 ohm series resistors on SCL and SDA at the ESP32 now** (not "if errors"). Hand check: VOL at the sensor end when the ESP32 pulls low rises by 2.4 mA × 47 ohm = 0.11 V, to ≤ 0.21 V (limit 0.99 V); the rise time is unchanged (47 ohm ≪ 1.32 k); the edge undershoot is damped.
- **Speed from a bench test** (bring-up step 12): bus B at 400 kHz for 10 min with the lift and arm steppers moving; count NACKs and timeouts. **Any error → 100 kHz** (rise-time limit 1000 ns, ≥ 3× margin even at 2.0 m) and run the VL53L5CX in **4×4 at ≤ 10 Hz**: 8×8 at 15 Hz would take about half of a 100 kHz bus by the design's own 12 %-at-400 kHz figure, and the 86 KB firmware upload takes about 8-10 s instead of about 3 s.
- **Firmware regardless of speed:** `i2c_b_task` uses a transaction timeout (≤ 20 ms), 9-clock bus recovery on a stuck SDA, and automatic sensor re-init; it never blocks `control_task` (gripper frames are flagged stale instead).

## Assumptions to confirm on day 0

Relay coil inductance and release voltage (measure the step 2 drop time). Mechanical 87→87a transfer ≈ 3 ms. BMS internal resistance and short-circuit threshold (step 7 test). DFR1015 idle draw and UVLO. FIT0185 inductance and inertia (shape of the start transient only). Whether the DevKitC has a VBUS Schottky, and its LDO dropout (2c). VL53L5CX peak current. Ribbon pF/m (measure one conductor with an LCR meter: < 110 pF/m keeps 400 kHz).

Several PASS rows are therefore "PASS if the assumption holds"; §6 lists the half-day of bench work that turns them into measured facts.

## 2c addendum: USB logic supply

The 2.88 / 2.78 V corner stacks a 4.75 V port, a 0.35 ohm cable, a board Schottky and maximum LDO dropout. A ThinkPad P1 port sits near 5.0-5.1 V, so the real value is probably near nominal (3.25 / 3.15 V). Still: **buy or borrow one ≤ 0.3 m USB cable with thick VBUS conductors before build week and make it the only cable used**, and keep the day-0 measurement (5V pin and 3V3 with 150 mA extra load). If 3V3 at the gripper measures below 3.0 V while ranging, double the ribbon conductors for 3V3 and GND_SENS if spare ways exist. Do not add a regulator.

## 6. Bench gates that replace further simulation (half a day, scope + DMM)

| # | Measure | Pass | If it fails |
|---|---|---|---|
| B1 | Relay drop time (press → 87 opens) and 87 → 87a transfer | ≤ 20 ms; 87a makes ≤ 10 ms after 87 opens | 24 V zener in series with the 1N4007 (§1) |
| B2 | 20 ARM cycles + 5 J1 plug-ins on the real pack (before mounting) | BMS never cuts out | §2d fallback order (1) → (2) → (3) |
| B3 | DevKitC 5V pin and 3V3 with 150 mA extra on 3V3; is a VBUS Schottky fitted | 3V3 ≥ 3.15 V at the ESP32 | short thick cable; double 3V3/GND ribbon ways |
| B4 | Ladder: 4 states × 1000 samples, steppers at 1 A | every mean ≥ 60 mV from a threshold, noise ≤ 30 mV p-p | digital fallback (§3a) |
| B5 | Encoder output type and edge at the ESP32 pin at full speed | rise ≤ 5 µs, high 2.6-3.6 V | divider per §3e/§4 |
| B6 | SCL rise at the sensor end; ribbon pF/m (LCR meter, one conductor) | rise ≤ 250 ns at 400 kHz; ≤ 110 pF/m | 100 kHz + 4×4 (§5) |
| B7 | Bus B 10 min at 400 kHz with steppers moving | 0 NACK / timeout | 100 kHz + 4×4 (§5) |
| B8 | GPIO14: press → GPIO14 HIGH; wiggle the e-stop loop connector while armed | ≤ 20 ms; every glitch latches ESTOP | check the 100k / 10 nF |

## 7. Re-validate after the lift/arm/head redesign (by hand, no re-run)

This report is tied to rev C/C1 lengths and loads. When the new mast and arm fix the cable lengths and the Motech MT-1704HS168A run currents, check three numbers:
1. **Bus B total cable ≤ 1.8 m** (else 100 kHz + 4×4).
2. **Each servo supply loop ≤ 0.125 ohm** (20 AWG pair: 0.033 ohm/m per conductor plus ~10 mohm per terminal), else the stall voltage drops below 4.85 V; above ~0.17 ohm it would fall below the 4.7 V acceptance.
3. **TMC supply current** at the chosen run currents: the model used 0.8 A on the TMC bus; up to ~2 A total keeps every 2a number within 0.2 V and F3 (5 A) unchanged.
A re-run is needed only if one of these is exceeded.

## Open issues

1. Pin budget is 24/24 with GPIO14 used for ESTOP_SENSE. Drop order if a pin is ever needed: (1) GPIO34 PAN_FB, (2) GPIO36 GRIP_FB. GPIO14 is no longer on the list. The ladder digital fallback (§3a) consumes item (1).
2. BMS short-circuit trip on the ARM inrush: bench gate B2.
3. 3V3 margin depends on the DevKitC diode/LDO and the port: bench gate B3.
4. Ladder: conditional on B4, with the digital fallback pre-agreed.
5. Bus B at 400 kHz: conditional on B6/B7.
6. Welded relay contact: undetectable by design; start-of-session check.

## change_requests

- **elec (`electrical_design.md`, `pinmap.json`, `wiring_table.csv` owner):**
  - **(a)** GPIO14 = ESTOP_SENSE: EN net → 100k → GPIO14, **10 nF to GND at the pin**, no pull; pin budget 24/24; remove GPIO14 from the drop order and from "spare"; remove the 30-pin-DOIT note that moves DIR_ARM back to GPIO14 (it would now collide), or mark that board as not allowed. Bring-up step 2: "GPIO14 HIGH ≤ 20 ms after the press; BUS_SW < 10 V ≤ 400 ms". BOM: +1 × 10 nF, +1 × 100k.
  - **(b)** home ladder thresholds 0.53 / 0.975 / 1.30 V, calibrated mV, ladder resistors 1 %; step 5 expected levels 0.30 / 0.79 / 1.18 / 1.43 V with the **go/no-go rule** of §3a; replace the §4 sentence "±90 mV … fixed bands work"; **write the digital fallback of §3a item 6 into §4 now**.
  - **(c)** GPIO34/36 ADC at 11 dB (§4 pin table says 6 dB).
  - **(d)** bring-up step 11: servo stall voltage ≥ 4.7 V (no DFR1015 selection).
  - **(e)** §3 "VBUS ≥ 4.75 V at the 5V pin" is not guaranteed with a board diode; add bench gate B3 and the one ≤ 0.3 m thick-VBUS cable (buy or borrow before build week).
  - **(f)** bring-up step 7 / day 0: bench gate B2 (20 ARM cycles + 5 J1 plug-ins, BMS never cuts out) with the fallback order of §2d; specify **general-purpose (not low-ESR) electrolytics** for the BUS_SW caps.
  - **(g)** §2 "~29 V hot-plug ringing" can be relaxed to ≤ 18 V (caps ≥ 25 V remain fine).
  - **(h)** I2C bus B: fit 47 ohm series on SCL/SDA at the ESP32 (BOM +2 × 47 ohm); step 12 becomes bench gate B7 with the 100 kHz + 4×4 fallback; hard limit bus B cable ≤ 1.8 m.
  - **(i)** start-of-session checklist: e-stop function check (welded-relay blind spot, §1).
- **firmware / `sw/CONTRACT.md` owner:**
  - GPIO14 HIGH for 2 ticks ⇒ ESTOP latched until ARM, **stop STEP generation immediately, zero wheel PI integrators**, re-home the arm if it was moving; record in CONTRACT that this is what keeps "lift stays homed through an e-stop" true (≤ 0.05 mm lost instead of 2-4 mm).
  - VSW < 10 V becomes a backup ESTOP that must persist 30-50 ms.
  - ARM lockout below 11.5 V resting pack voltage.
  - ARM cross-check: require GPIO14 HIGH → LOW and VSW rising; fault if GPIO14 HIGH while VSW > 10 V for > 500 ms.
  - 0.4 m/s² duty ramp on every stop, reversal and link-loss stop (step brake = 4.7 A, above DRV8871 OCP); coast only on faults.
  - Homing: arm retracted before lift homing (only the none → lift ladder edge is used).
  - ladder thresholds per (b) with `analogReadMilliVolts`; ADC 11 dB on GPIO34/36.
  - `i2c_b_task`: timeout ≤ 20 ms, 9-clock recovery, auto re-init, never blocks `control_task`; 100 kHz build option with VL53L5CX 4×4 ≤ 10 Hz.
- **arm / mast streams:** bus B total cable ≤ 1.8 m; servo supply loop ≤ 0.125 ohm (20 AWG pair ≤ ~1.8 m); report the final MT-1704HS168A run currents so §7 can be checked.
- **base stream:** none (the GPIO14 parts sit on the tray perfboard).

## guidance_resolution (rev 2)

| Guide item | What was done |
|---|---|
| H1 GPIO14 sense, real reasons, 4.7-10 nF | Adopted with **10 nF**; re-simulated (1.4 / 2.4 ms after 87a at 14.6 / 12.0 V; 4.7 nF 0.7 / 1.1 ms). §1 rewritten around loop glitches, lost lift steps (2.1-3.8 mm → ≤ 0.05 mm) and PI windup; firmware/CONTRACT request added. |
| H2 VSW demoted, 30-50 ms persistence, ARM lockout < 11.5 V | Adopted. Simulated the 10.5 V pack (`c1_v105`): EN 2.44 V, GPIO14 never detects, which confirms the lockout is needed. |
| H3 BMS trip: day-0 test, better fallback order | Adopted; new slim deck `02d` replaces the aborted run (85.6 A confirms 84 A). Fallback order (1) remove DFR1015 input 220 µF → 69 A, (2) 100 µF DRV caps → 51 A, (3) 0.1 ohm → 35 A. One correction to the guide: 100 µF caps do lower the peak in the model, but only because ordinary 100 µF parts have higher ESR; noted. Buck soft-start changes only the tail. New finding: low-ESR caps raise the peak to 110 A, so they must not be used. |
| H4 Ladder go/no-go + digital fallback | Adopted (§3a items 5-6). Fallback text written here and sent as change request (b) since `electrical_design.md` is owned by the elec stream. |
| H5 I2C bus B bench decision, recovery, 47 ohm now, ≤ 1.8 m | Adopted (§5, gate B7, change requests (h) and arm/mast). 47 ohm effect checked by hand (VOL +0.11 V). Crosstalk left to the bench test, not simulated. |
| M1 USB logic supply | Adopted (§2c addendum): one short thick cable, day-0 measurement, no regulator. |
| M2 Welded-relay blind spot | Adopted: start-of-session check and the free firmware cross-check (§1, change request (i)). |
| M3 Bench measurements instead of simulation | Adopted as §6 (gates B1-B8). No deck was extended apart from the small `02d` deck, which was needed because the old ARM run had aborted and the fallback order needed numbers. |
| M4 Re-validate after redesign | Adopted as §7 (three hand checks, thresholds given). |
| L1 Servo rail acceptance | Adopted: step 11 relaxed to ≥ 4.7 V; DFR1015 selection rule dropped. |
| L2 Runner hygiene | Done: `evaluate()` with 22 asserts (all pass, `results/evaluation.json`); `render()` raises on an unknown parameter; `sanitize()` moves the negative c5 `.meas` values and the ±1.2 kV c2b values into `artefacts`; `c2_arm_hi` flagged `superseded` in results.json and removed from the scenario table; dead lines removed; `--only` takes a comma list; `--merge` and `--evaluate` added. |
| Critique 6 (pin budget 24/24) | Drop order restated without GPIO14 (Open issue 1); 30-pin DOIT board variant now collides on GPIO14 (change request (a)). |
| Critique 7 (assumption-dependent PASS) | Verdict rows now say which PASS depends on an assumption; each is mapped to a bench gate. |

No BOM impact beyond +1 × 10 nF, +1 × 100k and +2 × 47 ohm (cents, from the resistor/cap kits already on the BOM).

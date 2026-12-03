# Lift TR8x8: power-cut drop, coil-short brake, powered margins, e2e order

2026-11-23. Decision: the lift lead screw goes from TR8x2 (self-locking) to **TR8x8** (8 mm lead, 4-start, back-drives). The user is buying it out of pocket. TR8x2 stays on the frozen order as the fallback. BOM not touched.
Scripts: `sim/lift8/` (`liftmodel.py`, `drop.py`, `drop_batch*.py`, `powered.py`, and `e2e_lift8/` = the patched e2e harness). Raw results: `sim/lift8/out/`. Videos: `sim/videos/lift8_*.mp4`.

## Addendum 2026-11-23: elec rev C8 (brake deleted, TVS clamp)

User decision: no coil-short brake ("demo, just the thing working"); the TR8x8 stays. Sections 3 and 6 below (brake,
T1b, re-home after every e-stop) are **superseded**. What replaces them:

- **E-stop:** the lift TMC2209 VM is on the always-on bus, so the driver keeps holding at 0.8 A (no standstill reduction,
  hold SF 4.1 at a 2 g shock, section 4). No creep, the lift stays homed. Firmware re-homes only after a power loss /
  driver fault, or an e-stop that stopped the lift mid-move.
- **Power loss with the lift raised** (J1 out, F1/F3 blown): `sim/lift8/tvs_clamp.py` (1-DOF, this report's motor and
  screw model, driver body-diode rectifier into the lift VM only, 470 µF, from z 0.96 at rest, 3.35 kg; `out/tvs_clamp.json`):

  | VM clamp | VM peak | Time to the 0.290 stop | Impact | TVS energy / worst 1 s power |
  |---|---|---|---|---|
  | none (470 µF) | 99-131 V | 1.0-1.3 s | 0.9-1.2 m/s | - |
  | **1.5KE22A** (V_BR 21-23.1 V) | **21-23 V** | 2.8-3.3 s | **0.21-0.24 m/s** | **6-11 J / ≤ 4.1 W** (≤ 0.2 A) |
  | SMBJ24A (V_BR 28 V) | 28 V | 2.3-2.6 s | 0.27-0.29 m/s | 6-11 J / ≤ 4.9 W |

  The phase current is inductance-limited at speed (≤ Ke/(Nr·L) per phase), so the clamp sees a slow, low-current
  event, not a pulse: the TVS takes about half of the 22 J released, friction and the windings the rest. The clamp also
  acts as a dynamic brake. Chosen: **1.5KE22A across the lift driver VM/GND at the socket** (elec rev C8 C8.1).
- **e2e:** `sim/e2e/e2e_rev3.py` now defaults to `E2E_LIFT_ESTOP_HOLD=1` (lift actuator keeps its gains on e-stop) and
  `E2E_LIFT_BRAKE=0`; the rev C5 brake model stays available as a what-if (`E2E_LIFT_ESTOP_HOLD=0 E2E_LIFT_BRAKE=1`).
  The SO-100 scratch twin defaults to the always-on arm bus (`E2E_SO100_BUS=ao`). Not re-run here (no MuJoCo on this Mac).

## Verdict

| Question | Answer |
|---|---|
| Does TR8x8 back-drive? | **Yes, at every μ.** Lead angle 20.0°. Back-drive efficiency η_b is 0.69 / 0.54 / 0.40 at μ 0.10 / 0.15 / 0.20 (k_lock 0.29-0.57; above 1 would self-lock). |
| No brake, power cut | **Falls the full 0.67 m in 0.75-1.0 s and hits the bottom stop at 1.3-1.8 m/s.** The rotor spins at 10-13 krpm and stores 4-8 J, more than the carriage (3-5 J). Open-circuit back-EMF is 175-237 V peak. Through the TMC2209 body diodes it **pumps BUS_SW to 64-98 V**, which is far above the TMC2209 (29 V) and the 12 V STS3215 bus. **Not acceptable.** |
| Can the motor detent hold it? | **No, don't rely on it.** A 0.02 N·m detent is above the static back-drive torque (0.012-0.017 N·m) at μ ≥ 0.15. Even so, the step release at the cut throws the rotor over the detent hill, so it fell to the bottom in all 6 SO-100 stow/shelf cases. |
| Coil-short brake (2 spare relays) | **Works, and it is the fix.** At μ 0.10 (worst) the lift creeps at **1.7 mm/s with the SO-100** and 1.3 mm/s with the elbow module. Top to bottom takes **6.6 min** (SO-100) or 8.3 min (elbow), and the bottom stop is reached at 1.7 mm/s. If the cut happens while lowering at 48 mm/s, the lift stops in **10 ms / 0.16 mm**, with peak coil current 1.4 A (below the 1.68 A rating). With detent 0.02 and μ ≥ 0.15 it holds completely. |
| Clashes on the way down | **No brake:** at the high-shelf grasp the gripper and item slam onto the shelf board (370-460 N on the item, 240-350 N on the pad). The limp SO-100 is then dragged past the board to the bottom. The elbow module's gripper hits the lower shelf item at about 500-590 N. **Brake:** the limp arm sets the item on the board (same as TR8x2, about 1 s after the cut). The lift sinks a further 30-50 mm and then rests on the arm. Stowed: no contact with the basket or base at any height down to the 0.290 stop, for either module. |
| Powered speed | **48 mm/s at 0.8 A RMS, SF 2.0-2.6 raising** (12 V and 11 V). **80 mm/s is not possible at 12 V:** raising SF 0.5-0.7, lowering at 11 V has no torque left (back-EMF ≈ bus voltage). The highest raising speed with SF ≥ 2 at μ 0.20 is 53 mm/s at 12 V and 48 mm/s at 11 V. |
| Order time (SO-100, nom_fix setup, dock assist) | **280.1 s vs 407.2 s (−127 s, −31 %)**, 3/3 picked, all 3 in the basket. LIFT 93.9 → 31.9 s, LOWER 83.9 → 22.0 s. |

## 1. Model

- **Screw.** TR8x8 and TR8x2 both have d2 = 7.0 mm and a 15° flank angle.
  - Lead angle λ: 20.0° for TR8x8, 5.2° for TR8x2.
  - Back-driven dynamics: (m + J/(p²η_b))·a = −(W − drag) + T_res/(p·η_b), with p = L/2π.
  - Thread friction scales with the thread load, so it appears as a larger reflected inertia, not as a holding force.
- **Inertia.** J = rotor 57 g·cm² + screw 780 mm (14.1 g·cm²) + coupler (6.8 g·cm²) = **78.6 g·cm²**. J/p² = 4.85 kg, which is 7.0 / 8.9 / 12.1 kg after dividing by η_b.
- **Motor.** Ke = Kt = 0.168 N·m/A peak (0.40 N·m holding, two phases at 1.68 A). R = 1.65 Ω plus 0.10 Ω loop, L = 3 mH, 50 pole pairs. Detent T_d·sin(200θ). These are estimates; there is no datasheet.
- **Brake.** Both phases are shorted, modelled per phase as L·di/dt + R·i = e. Mean torque is Ke²·ω·R/(R² + (50ωL)²): peak 0.094 N·m at 11 rad/s, linear at creep speeds.
- **"No brake".** Two variants:
  - open coil: worst speed, gives the open-circuit EMF;
  - coils on the unpowered TMC2209: body-diode rectifier into BUS_SW, 1130 µF, 2 kΩ bleed, starting at 12 V.
- **Twin.** The e2e twin robot (so100/e2e patches, CAD masses) docked at the nom_fix high-shelf grasp pose in `store_e2e`.
  - Lift mass incl. a 0.25 kg item rigidly in the gripper: **2.96 kg (SO-100)**, 2.46 kg (elbow).
  - V-wheel drag 5 N. SO-100 servos limp (bus cut), stage detent 3 N, dt 0.5 ms.
- **TR8x2 switch.** `drop.py --lead 2` and e2e `E2E_LIFT_LEAD_MM=2` (the default) keep the k_lock self-lock model: 0.0 mm drift.

## 2. Power cut, no brake (TR8x8)

SO-100 module, open coil:

| Pose | μ | detent N·m | time to bottom s | peak / impact m/s | KE carriage / rotor J | rotor krpm | back-EMF peak V |
|---|---|---|---|---|---|---|---|
| stowed, z 0.96 | 0.10 | 0 / 0.02 | 0.75 | 1.79 | 4.8 / 7.8 | 13.4 | **237** |
| stowed, z 0.96 | 0.15 | 0 / 0.02 | 0.81 | 1.64 | 4.0 / 6.6 | 12.3 | 217 |
| stowed, z 0.96 | 0.20 | 0 / 0.02 | 0.92 | 1.46 | 3.2 / 5.2 | 10.9 | 193 |
| high-shelf grasp, z 0.80 | 0.10 | 0 / 0.02 | 0.81 | 1.37 | 2.8 / 4.6 | 10.3 | 182 |
| high-shelf grasp, z 0.80 | 0.15 | 0 / 0.02 | 0.89-0.90 | 1.26 | 2.3 / 3.8 | 9.4 | 166 |
| high-shelf grasp, z 0.80 | 0.20 | 0 / 0.02 | 0.99-1.05 | 1.10 | 1.8 / 3.0 | 8.3 | 147 |

Elbow module, stowed, z 0.96: 0.81-1.05 s to the bottom, 1.33-1.64 m/s, back-EMF 175-217 V.

**Coils left on the unpowered driver** (the actual wiring without a brake):

| Case | BUS_SW peak | Impact speed | Time to bottom |
|---|---|---|---|
| SO-100 stowed, μ 0.10 | **98 V** | 0.93 m/s | 1.27 s |
| SO-100 stowed, μ 0.20 | 74 V | 0.67 m/s | 1.68 s |
| SO-100 at the grasp, μ 0.10 | 76 V | 0.72 m/s | — |
| Elbow stowed, μ 0.10 / 0.20 | 87 / 65 V | — | — |

The diodes brake a little, but they kill the drivers and over-volt everything on BUS_SW.

- **Detent.** Static back-drive torque at the rotor (SO-100) is 0.021 / 0.017 / 0.012 N·m at μ 0.10 / 0.15 / 0.20. A 0.02 N·m detent was not enough in any SO-100 case: the release is a step load with no damping. Bench T1 (VM off) would catch this, but the design must not depend on it.
- **Clash at the high-shelf grasp (SO-100).**
  - 0.20 s after the cut, the item (370-460 N) and the fixed pad (240-350 N) hit shelf board 1 at z ≈ 0.75.
  - The limp arm folds, the carriage continues to the 0.290 stop, and the moving pad scrapes the board down to z 0.51.
  - Expect a broken SO-100 or item, or a ripped deck.
- **Elbow module at the grasp.** The gripper body lands on the low-shelf item (item10) at 470-590 N, then on board 0 (500-740 N).
- **Stowed.** No contact with the basket, base or mast for either module.
- z 0.96 with the SO-100 reaching into shelf A is not a real pose: the arm intersects the shelf top. It was dropped from the matrix; the mission's highest lift is 0.80.

## 3. Power cut with the coil-short brake (TR8x8)

| Case | μ | detent | creep mm/s | Result |
|---|---|---|---|---|
| SO-100 stowed, z 0.96 | 0.10 / 0.15 / 0.20 | 0 | **1.69** / 1.32 / 0.97 | top to bottom in **396 s** at μ 0.10; reaches 0.290 at 1.7 mm/s; no clash |
| SO-100 stowed, z 0.96 | 0.10 / 0.15 / 0.20 | 0.02 | 1.0 / 0 / 0 | holds at μ ≥ 0.15 |
| Elbow stowed, z 0.96 | 0.10 / 0.15 / 0.20 | 0 | 1.34 / 1.05 / 0.77 | bottom in 500 s at μ 0.10; no clash |
| SO-100 at the grasp, z 0.80 | 0.10 / 0.15 / 0.20 | 0 | 1.1 / 0.8 / 0.6 until supported | item set on board 1 at 1.1 s (limp arm, as with TR8x2); lift sinks 52 mm in total, then rests on the arm (240 s run) |
| Elbow at the grasp, z 0.80 | 0.10-0.20 | 0 / 0.02 | 1.3-0.8 / 0 | — |
| Cut while lowering at 48 mm/s (both modules) | 0.10-0.20 | 0 | — | stops in < 10 ms, 0.09-0.16 mm; coil current peak 1.4 A (subtransient), 0.8 A at 10 ms |

Hand-formula check (mean torque) agrees with the sim within 1 %: 1.67 mm/s against 1.69 mm/s.

**Sensitivity, SO-100 at μ 0.10:**

| Variant | Creep |
|---|---|
| Hot coil (R + 30 %) | 2.2 mm/s |
| Ke 0.238 (peak-convention holding) | 0.83 mm/s (sim) |
| Only one phase shorted (1 relay) | ≈ 3.3 mm/s, with torque ripple |

**Verifying the proposed wiring.** The proposed wiring is correct and fail-safe:

- **Contacts.** Per phase: motor A1 to driver A1; motor A2 to relay 30; 87 (NO) to driver A2; 87a (NC) to motor A1.
- **Unpowered** (relay de-energized): each coil is a closed loop through 87a, and driver A2 is open, so no current flows through the driver.
- **Powered:** 30–87 carries at most 1.2 A peak through a 40 A contact.
- **Coils:** the 2 extra coils go on the same 86/85 loop. The loop then carries 3 × 0.17 = 0.51 A through F5 (2 A) and the e-stop button contacts (3 A), and the pack draws 4 W more while armed.
- **Release:** all three relays release together on a press, a broken loop, F5, or a flat battery.

Improvements (owners: elec / fw / bring-up):
1. **One 1N4007 per relay coil.** The existing diode covers only its own socket if the relays are on separate pre-wired sockets.
2. **Pre-session check:** e-stop pressed, push the carriage down by hand. It must move slowly and feel damped (about 2 mm/s under its own weight). If it drops freely, a brake relay is welded or miswired. A welded NO contact is the accepted single-relay risk, as for the e-stop relay.
3. **Firmware: re-home the lift after every e-stop or VM loss.** The lift creeps 1-2 mm/s while e-stopped, so "the lift stays homed" (elec rev C2, ±0.02 mm) no longer holds. The re-power step loss is now ≤ 0.08 mm, but the creep is not bounded.
4. **Keep both phases on the brake.** One phase works but doubles the creep. The relays are already in the 5-pack (2 of the 4 spares, leaving 2).

## 4. Powered performance (plan/actuators.md method)

Method:

- Pull-out = 0.8 × Kt × I_q.
- I_q is the smaller of √2·I_rms and the bus limit (R·I + Ke·ω)² + (50ωL·I)² ≤ (V_bus − 0.6 V)².
- Load: 2.96 kg + 5 N drag, with acceleration and the rotor inertia term (J·α = 1.2 mN·m at 0.2 m/s²).

| Speed (rpm) | μ | T up / T down (N·m) | 0.6 A: SF up | **0.8 A: SF up** (12 V / 11 V) | 1.0 A: SF up | SF down at 0.8 A |
|---|---|---|---|---|---|---|
| 48 mm/s (360) | 0.10 | 0.059 / −0.022 | 1.93 | **2.58 / 2.58** | 3.0 | 6.9 |
| 48 mm/s (360) | 0.15 | 0.067 / −0.017 | 1.71 | **2.28 / 2.28** | 2.7 | 8.7 |
| 48 mm/s (360) | 0.20 | 0.075 / −0.013 | 1.52 | **2.03 / 2.03** | 2.4 | 11.7 |
| 80 mm/s (600) | 0.10-0.20 | 0.059-0.076 | 0.53-0.68 | **0.53-0.68 / 0** | 0.53-0.68 | 1.8-3.1 at 12 V, **0 at 11 V** |

- Rows use a = 0.1 m/s². At 0.2 m/s² SF drops by ≤ 0.05.
- T down is negative: gravity overhauls the screw and the motor brakes.

**Recommendations:**

- **Run current 0.8 A RMS** (Vref ≈ 1.13 V on a 0.11 Ω StepStick; this is the elec ceiling). Motor dissipation is 2.1 W.
- **48 mm/s in both directions, at 0.1 m/s².** Firmware cap 50 mm/s.
- **Drop the "80 mm/s after T5" plan.** It is voltage-limited at 12 V and has no margin at BATTERY_LOW.
- 0.6 A is below the project's SF 2 rule: 1.5-1.9.

**Other consequences:**

- **Stall thrust falls 4×** to 88-158 N at 0.8 A (TR8x2: 135-317 N at 0.6 A). The top-stop loop (950 N) now has SF ≥ 6.
- **Rotor KE at 360 rpm:** 5.6 mJ.
- **Lowering-stall pull on the coupler** (CR-M1) also drops 4×.

**Powered hold at standstill (TR8x8 needs it; TR8x2 did not).** Load torque is 0.021 N·m at 1 g and 0.047 N·m at a 2 g sill shock (μ 0.10).

| Driver current at standstill | SF at 1 g | SF at 2 g |
|---|---|---|
| 0.8 A, no standstill reduction | 9.0 | 4.1 |
| 0.8 A, reduced to 50 % | 4.5 | 2.0 |
| 0.8 A, reduced to 34 % | 3.1 | **1.4** |

The 2 g case at 34 % is a powered slip with the brake **disengaged**, which means a powered fall. **CR (elec):** turn the TMC2209 standstill current reduction **off for the lift driver** (PDN_UART strap; check the polarity in the datasheet), or prove 2 g hold on the bench.

## 5. E2E order at 48 mm/s (SO-100, nom_fix setup)

Setup:

- `so100_order`, emulator mode, `--dock-assist`, overlay `overlay_gap12`, nominal world, the same map.
- `limits_lift8.yaml`: lift_vmax 0.048, vmax_cap 0.050, lift_accel 0.10, 200000 steps/m.
- `E2E_LIFT_LEAD_MM=8 E2E_LIFT_BRAKE=1`.
- The measured lift speed in the truth log is 48.1 mm/s, with track error ≤ 0.7 mm.

| Phase sums (s) | nom_fix (TR8x2, 12 mm/s) | nom48 (TR8x8, 48 mm/s) |
|---|---|---|
| LIFT | 93.9 | **31.9** |
| LOWER | 83.9 | **22.0** |
| NAVIGATE / LOOK | 60.6 / 19.7 | 57.8 / 19.7 |
| REACH / GRIP+VERIFY / RETRACT / DROP | 20.5 / 7.3 / 29.2 / 37.9 | 20.7 / 7.4 / 30.2 / 37.5 |
| **Order** | **407.2** | **280.1 (−31 %)** |
| Picked / in basket | 3 / 2 (item10 lost, earlier stand-in) | **3 / 3**, PASS |

This is one nominal run, not a Monte Carlo. The 12 → 48 mm/s change only shortens lift moves (items are never moved by the lift alone), so the pick results are not expected to change.

## 6. Change requests and proposed spec block

Proposed append-only block for `cad/src/spec.py` (not edited here):

```
LIFT_SCREW_TR8x8 (2026-11-23, user decision; sim/reports/lift_tr8x8.md):
  screw TR8x8 4-start 780 mm, 200 steps/mm at 1/8; NOT self-locking (eta_b 0.40-0.69)
  speed 48 mm/s up and down, accel 0.1 m/s^2, fw cap 50 mm/s; 80 mm/s rejected (12 V back-EMF limit)
  run current 0.8 A RMS; standstill current reduction OFF on the lift driver
  fail-safe brake MUST: 2 spare 40 A SPDT relays short both phases via 87a when the e-stop loop is open;
    coils on the e-stop 86/85 loop, 1N4007 each; creep <= 2.2 mm/s (worst), full drop 6.6-8.3 min
  lift re-homes after every e-stop / VM loss; pre-session check: e-stopped carriage moves slowly by hand
  fallback: TR8x2 on the frozen order (self-lock, 12 mm/s)
```

Change requests by owner:

- **elec:** brake relays + wiring + diodes; lift standstill reduction off; Vref for 0.8 A.
- **fw:** lift vmax 0.048 / cap 0.050, steps_per_m 200000, re-home after an e-stop.
- **sw:** constants.yaml lift vmax / cap / steps.
- **bring-up:** T1 becomes a brake-creep test (e-stopped, ≤ 3 mm/s at full load); T5 whip test only up to 400 rpm (53 mm/s).

Not modelled:

- Nut-to-carriage lost motion during the free-fall impact (the rotor's 4-8 J would go into the nut or thrust plate).
- Coupler torsion.
- Relay release time (5-15 ms; at most 0.5 mm of fall at creep speeds, about 15-30 mm if the cut comes from rest with no brake yet — negligible with the brake because it engages within the release time).
- Motor parameters are estimates. Bench-check the creep on the real motor.

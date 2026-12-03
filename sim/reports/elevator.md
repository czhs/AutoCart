# Elevator entry/exit study (MuJoCo 3.3.7, rev3 twin), 2026-11-22 (rev B, review applied)

**Verdict: PASS with a $0 recipe and no hardware change.** Skew the crossing 10° off the sill normal and drive through at **0.30 m/s** without stopping, on the stock 2" rear corner casters and drive (ILIM 2.99 A). Rev B re-checked the recipe as one full sequence (enter, turn 180° in the cab, leave) and at a sagged battery (11.0 V), at the ILIM low tolerance (1.60 N·m) and with a 1 s DRIVE_OVERLOAD. **736 of 736 recipe runs passed**, and no run needed a retry. The lowest speed during any crossing was 0.042 m/s.

**Driving dead square (0°) is the worst case.** Both rear corner casters drop into the 32 mm gap together and climb the 10 mm step together, at v_min 0.00-0.03 m/s, so there is no margin. With a 5-15° skew the casters climb one at a time.

## Setup
- Script: `sim/reports/elevator_study/elev.py`. Summaries: `summ.py` (pass maps) and `recheck_summ.py` (rev B).
- Raw data: `data/*.json` (2,780 runs, rev A) and `data/recheck/{A_nominal,B_11V,C_tau160,D_worst}/` (736 runs, rev B).
- Robot `cc+elbow180+soft+nocblk`:
  - two rear corner casters, 2", contact at (±150, −170) with 20 mm trail;
  - elbow stowed at 180°;
  - compliant tyres;
  - centre caster block removed.
  - `+basket4` adds 4 kg.
- Drive model:
  - FIT0185 torque-speed curve on every tick;
  - **ILIM 2.99 A = 1.74 N·m**;
  - harness wheel PI loop;
  - a_lin 0.4 m/s².
  - Rev B can override these through env vars: `ELEV_VEFF` (supply V), `ELEV_TAU` (torque limit) and `ELEV_OVL_S` (overload window).
- Firmware watchdogs modelled:
  - DRIVE_STALL: ≥ 95 % of the torque limit and < 10 % of the commanded speed for 0.5 s;
  - DRIVE_OVERLOAD: ≥ 70 % and < 25 % for 2 s (1 s in condition D).
- World:
  - 32 mm sill gap;
  - cab floor +10 mm (`up`) or −10 mm (`down`);
  - landing wall with a **0.90 m door**, jambs at y = ±0.45;
  - cab 1.40 × 1.40 m.
- **Hard cases** are entering with the cab floor up and leaving with it down. In both, the rear casters climb out of the gap.
- Pass means:
  - the goal is reached;
  - no tip;
  - drive wheels stay on the ground;
  - no wall or jamb contact;
  - no watchdog trip.
  - `p` marks a marginal pass, with v_min < 0.03 m/s.

## Pass map: stock base, direct drive at a fixed angle, μ 0.5 (rev A)
Each cell lists the result at v = 0.15 / 0.20 / 0.25 / 0.30 / 0.35 m/s. Codes: P = pass, p = marginal pass, X = stuck, S = stall trip.

| case | −30° | −15° | 0° | +15° | +30° |
|---|---|---|---|---|---|
| enter, cab up, empty | XXpPP | XXPPP | ppppp | XPPPP | XSXPP |
| enter, cab up, 4 kg | XXXXX | XSpPP | Xpppp | XXPPP | XXXXp |
| leave, cab down, empty | XSppp | XpPPP | ppppp | XPPPP | XSSpp |
| leave, cab down, 4 kg | XSXXX | XSpPP | Xpppp | XXPPP | XXXXp |
| easy cases, all loads | all P/p | all P | all P/p | all P | all P/p |

- **0.15-0.20 m/s is stuck on μ 0.5.** The crossing needs momentum, so any rule that slows the robot on the sill to 0.15-0.20 m/s breaks the crossing (see CR-E5).
- ±30° fails: one caster drops into the gap and hangs there.
- On μ 1.0 the hard cases pass at 0.25-0.35 m/s, except ±30° with 4 kg.

## Candidate fixes tested (hard cases, μ 0.5, 4 kg, v_min in m/s at 0.30 m/s; rev A)
| candidate | −15° | −10° | −5° | 0° | +5° | +10° | +15° | verdict |
|---|---|---|---|---|---|---|---|---|
| stock, direct | 0.07 | 0.07 | 0.06 | **0.01** | 0.06 | 0.07 | 0.08 | square has no margin |
| 2.5" rear casters | 0.09 | 0.08 | 0.08 | **0.02** | 0.08 | 0.10 | 0.11 | does not fix 0° |
| 3" rear casters | 0.11 | 0.11 | 0.08 | 0.08 | 0.09 | 0.11 | 0.11 | does not fit under the 90 mm rail; $10-15 against a $5.13 buffer |
| one caster staggered 50 / 80 mm | | | | 0.11 / 0.12 | | **0.01** / 0.13 | 0.11 / **0.05** | only moves the bad angle |
| grippier drive tyres | P | | | **p** | | | P | does not fix 0°; costs money |

## The recipe as one full sequence (rev B)
**Geometry.** The footprint is asymmetric: it spans −0.407 m on the arm-spine side and +0.215 m on the e-stop side. The path must therefore pass the door about 0.10 m off its centre line, toward the e-stop side.
- After a 180° turn the arm is on the other side of the door. A first sequence run that left on the entry line hit the jamb with the arm spine.
- Fix, with no lateral shuffle:
  - **Enter with the nose toward the arm side (−10°)**.
  - **Leave with the nose toward the e-stop side (+10° in the robot frame)**.
  - Both paths then lie on one straight line through the door: entry crosses the sill line at +0.099 m, exit at −0.099 m, and the two meet on the door centre line **0.56 m past the landing edge** (= 0.0975 / sin 10°).
  - The robot stops there, turns in place and leaves on the same line.

**Sequence** (`elev.py --set seq`, `add_seq`):
1. Nav2 brings the robot to the staging pose, 0.85 m before the sill on the entry line, arriving at a 30° approach. The robot is stowed in the travel pose: carrier at the retract stop, elbow at 180°.
2. The behaviour turns in place on IMU yaw to sill normal −10° (nose toward the arm side), within ±3°.
3. Heading-hold drive at 0.30 m/s until the robot centre is 0.56 m past the landing edge.
   - The rear casters are then 0.35 m past the edge, clear of the gap and the car door.
4. Turn in place to face out at +10° (nose toward the e-stop side).
   - Sweep about 0.45 m radius, centre at 0.56 m in, so the cab needs about 1.05 m clear depth and about 0.95 m clear width (estimate; the sim cab is 1.40 × 1.40).
   - The cab must be empty.
5. Heading-hold drive at 0.30 m/s until the robot centre is 0.45 m past the landing edge.
   - The rear casters are then about 0.24 m past the gap. Hand back to Nav2.
6. Progress check on each crossing: if pose progress is < 3 cm in 1.4 s, back off 0.55 m at 0.15 m/s on the same heading, turn back to the skew heading and retry. Allow 2 retries, then stop and report.
   - Rev A's retry code squared up to 0° by mistake. Rev B retries at the skew heading, as the recipe says, and re-ran the stop-on-sill runs.
7. Re-home the arm after the sequence. At 0.30 m/s, step loss is expected, not exceptional.

**Clearances on the 0.90 m door** (straight-path geometry: a fixed point keeps a constant robot-frame y along a straight path):
- Swept band at 10°: 0.632 m, leaving **0.134 m per side**.
- PolygonSlow (±0.25 m, 0.25-0.60 m ahead):
  - nearest jamb point at |y_robot| = 0.337 m on both legs, so **0.087 m clear**;
  - still 0.037 m clear with 5 cm lateral error.
  - Car-door frame points further inside the cab are further away (0.36 m).
  - The reviewer's 0.350 m "front corner" figure measured world lateral offset but missed that the robot centre lags the corner. The slow zone is the same for either skew sign.
- Leg sign is now fixed by the sequence geometry, not chosen freely.
- **Lateral staging must be within ±5 cm** (lidar centring between the jambs), not the Nav2 xy tolerance of 0.10 m.

## Re-check results (rev B; 0.30 m/s, recipe angles ±5/±10/±15, 4 directions, 0 and 4 kg, μ 0.5 and 1.0, retry on)
Each cell shows passes / runs, with min v_min in m/s in brackets.

| condition | single crossings (96) | full sequence (72; entry −7/−10/−13 × exit +7/+10/+13) | stop on sill, no retry (8) | stop on sill + retry (8) | max tilt | max time at ILIM |
|---|---|---|---|---|---|---|
| A nominal: 12.0 V, 1.74 N·m, 2 s overload | 96/96 (0.042) | 72/72 (0.059) | 6/8 | **8/8** (2 needed the retry) | 6.09° | 0.38 s |
| B 11.0 V | 96/96 (0.050) | 72/72 (0.047) | 6/8 | 8/8 | 6.11° | 0.71 s |
| C ILIM low, 1.60 N·m | 96/96 (0.043) | 72/72 (0.058) | 6/8 | 8/8 | 6.09° | 0.42 s |
| **D: 11.0 V + 1.60 N·m + 1 s overload** | **96/96 (0.042)** | **72/72 (0.042)** | 6/8 | **8/8** | 6.11° | 0.71 s |

- The two stop-without-retry failures are 4 kg at −10° in the hard cases; the robot cannot restart from rest on the sill. The back-off retry recovers them in every condition.
- **Battery sag barely matters.** The crossing is torque-limited at ILIM at low wheel speed, not on the voltage-limited part of the curve. A 1 s DRIVE_OVERLOAD is never reached: the longest time at ILIM was 0.71 s, below both the 1 s and 2 s windows.
- Tilt:
  - Up to 3.45° in the hard cases.
  - Up to 6.1° stepping down (cab down / leaving up), above the 2° guard.
  - Within the 8° travel-pose limit only if the IMU is zeroed (CR-E6).
- Timing:
  - The full sequence from staging to exit takes about 18 s (two turns and two crossings).
  - One crossing from staging takes about 5-7 s.
  - A retry adds about 8 s.
- 0.35 m/s on μ 0.4 (rev A) is **dropped**: it sits at the bridge clamp and near the loaded top speed. **μ < 0.45 is outside the envelope**, so the robot asks for help.
- The 0.25 m/s speed-margin check (rev A, μ 0.5): 46 P, 1 p, 1 X. 0.30 m/s is the only speed for the recipe.

## RECIPE (summary for the elevator behaviour node)
- Staging: 0.85 m out on the entry line (+0.10 m toward the e-stop side). Centre laterally to ±5 cm from the lidar view of the jambs.
- Skew: turn on IMU yaw to within ±3°.
  - Entry: −10°, nose toward the arm side.
  - Exit: +10°, nose toward the e-stop side.
- Speed: 0.30 m/s, heading hold on IMU yaw. Never stop on the sill.
- Turn point: robot centre 0.56 m past the landing edge, on the door centre line. Turn 180° in place there, then leave.
- End of the exit leg: robot centre 0.45 m past the landing edge.
- Progress check 3 cm / 1.4 s → back off 0.55 m at 0.15 m/s (the one scripted reverse) → re-skew → retry, at most 2 times.
- Preconditions:
  - travel pose: carrier retracted, elbow stowed at 180°;
  - battery ≥ BATT_LOW (12.0 V);
  - empty cab;
  - **a person holds the door** (the sequence takes about 18 s, about 26 s with one retry).
- Not a plain Nav2 goal: the Nav2 tolerances (yaw 0.15 rad, xy 0.10 m) can leave the robot dead square or eat the door clearance.

## change_requests
- **CR-E1 (sw: new elevator behaviour node; CONTRACT)**: implement the RECIPE above as a scripted behaviour (spin, heading-hold drive, progress check, back-off), about half a day of work. It replaces "square-on (≤ 15°)" for the elevator only. Parameters:
  - staging 0.85 m;
  - lateral ±5 cm;
  - skew −10° in / +10° out, ±3°;
  - v 0.30 m/s;
  - turn point 0.56 m;
  - exit goal 0.45 m;
  - progress check 3 cm / 1.4 s;
  - back-off 0.55 m at 0.15 m/s;
  - 2 retries.
- **CR-E2 (spec.py TERRAIN_REQ + Nav2 limits)**:
  - Allow 0.30 m/s on the elevator crossing segment only; travel `max_vel_x` stays 0.25 m/s.
  - Replace "elevator square-on / 0.20-0.25 m/s".
  - Record that a dead-square crossing has no momentum margin with twin rear corner casters.
- **CR-E3 (fw)**: DRIVE_STALL and DRIVE_OVERLOAD must not pre-empt the behaviour's progress-check retry. In sim no passing run reached either window, with overload at 1 s or 2 s, so the 1 s overload in CR-ACT3 is **verified OK**.
- **CR-E4 (spec.py TERRAIN_REQ)**: elevator floor envelope μ ≥ 0.45. Below it, ask for help. There is **no 0.35 m/s fallback**. Battery: refuse the elevator leg below BATT_LOW (12.0 V). This replaces R-D4's "11.5 V loaded"; sim passes at 11.0 V motor supply.
- **CR-E5 (plan/actuators.md R-D4 and CR-ACT3; build_plan R8)**: "sills and elevator 0.20 m/s (±0.02), square (≤ 15°)" must get an elevator exception: **0.30 m/s at a 10° skew**. 0.20 m/s is stuck on μ 0.5. Thresholds and lips keep their rules.
- **CR-E6 (fw robot.cpp ~l.647 + spec.py SAFETY_INTERLOCKS + plan/crosscheck.md)**:
  - Write the tilt guard as **2° outside the travel pose, 8° in the travel pose** in spec and crosscheck. The elevator crossing tilts 3.2-6.1°, so "2°, stop the base" with no exception would break every crossing.
  - The firmware compares absolute pitch/roll (`fmaxf(fabsf(pitch_), fabsf(roll_))`) with no baseline, while spec.py says "above the pre-move baseline". **Zero pitch/roll at ARM on level floor** (the fw README warns of a 2-3° mount offset, which leaves 6.1 + 3 > 8). Add a native test.
- **CR-E7 (sw/CONTRACT.md 1.6)**: delete or rewrite the cliff override. The cliff sensor is removed, and its 0.15 m/s clamp guarantees a stuck crossing. The elevator behaviour must never call `/autocart/cliff_override`.
- **CR-E8 (sw nav2.yaml header + CONTRACT)**: state that the 0.55 m back-off at 0.15 m/s is the one scripted exception to "no reversing / no BackUp". It runs inside the elevator behaviour, with a person behind the robot kept clear. PolygonSlow can stay as it is: the jambs are 0.087 m outside it at nominal and 0.037 m at 5 cm lateral error. If bench tests show it firing on the jambs, narrow it to ±0.22 m; do not bypass it.
- **CR-E9 (cad: base)**: model the two rear corner casters now. Every result assumes contact at (±150, −170) with 20 mm trail.
  - Use **one printed spacer part for both** and accept about 1 mm of rock; no shimming.
  - Check the 45 mm swivel sweep clears the frame, battery shelf and bumper when the casters flip during the back-off.
- **CR-E10 (plan/build_plan.md day 2 or 4, next to "threshold crossed 10/10")**: build a plywood sill mock-up: two boards 32 mm apart with a 9-10 mm step (3/8" ply). Run:
  - 10 crossings each way, up and down, with 4 kg, at 0.30 m/s and 10° skew;
  - 2 deliberate stops on the sill to exercise the retry;
  - the 180° turn in a taped 1.05 × 0.95 m box.
  - It takes about 20 minutes and covers what the sim cannot: real caster swivel friction, real tyre grip, IMU tilt trips and arm step loss.
- **CR-E11 (demo plan)**: one person holds the elevator door for the whole sequence. Before demo week, measure the real elevator once:
  - sill gap and step at a few floors;
  - door width;
  - cab depth and width;
  - floor μ (luggage-scale drag test).
  - A gap under 20 mm or grooved sill tracks make the crossing easier than simulated.
- No BOM change: the stock 2" casters and ILIM 2.99 A are kept.

## Open issues
- The sim sill is a sharp-edged 32 mm gap. Real grooved tracks probably help, but that is untested.
- The cab turn space (about 1.05 × 0.95 m) is an estimate from the sweep radius. The sim cab was 1.40 × 1.40, so check it in the mock-up.
- Arm and lift shock at 0.30 m/s was not logged. It is covered by the stow-and-re-home rule.

## review_resolution
- **High: collision monitor slow zone.** Checked with straight-path geometry, which the reviewer's world-frame corner offset missed. The jambs sit 0.087 m outside PolygonSlow on both legs, whatever the sign, and 0.037 m outside with 5 cm lateral error, so no bypass is needed (CR-E8 has the fallback). The skew sign is now fixed per leg, because the full sequence needs it (below).
- **High: tilt guard.** Firmware is confirmed absolute with no baseline. CR-E6 asks to zero at ARM and to fix the spec and crosscheck text. Measured tilt is at most 6.11° across all rev B conditions.
- **High: staging tolerance.** The recipe now uses its own IMU spin (±3°) and lidar jamb centring (±5 cm), not a plain Nav2 goal. The sim sequence covers ±3° on both legs: 72/72 pass in every condition.
- **High: battery and ILIM tolerance.** Re-run: 11.0 V, 1.60 N·m, and both together with a 1 s overload pass 96/96 single crossings, 72/72 sequences and 8/8 stop+retry. The 0.35 m/s fallback is dropped, and the threshold is BATT_LOW 12.0 V (CR-E4).
- **High: contradicting rules.** Change requests filed:
  - CR-E5 for R-D4 and CR-ACT3;
  - CR-E7 for CONTRACT 1.6;
  - CR-E8 for the back-off as the one reverse;
  - CR-E3: the 1 s overload is verified OK.
- **High: mock-up test.** CR-E10.
- **Medium: full sequence.** Simulated end to end. This found a real defect: leaving on the entry line hits the jamb with the arm spine after the 180° turn. It is fixed by the opposite-sign exit and the 0.56 m turn point, with no shuffle. Goal wording now matches the sim.
- **Medium: casters in CAD, no shimming.** CR-E9.
- **Medium: door dwell.** A person holds the door (CR-E11); sequence time is in the report.
- **Also fixed:** the rev A retry squared up to 0° instead of re-skewing. Fixed in `elev.py`, and the stop/retry runs were re-run (8/8).
- **Low items:** CR-E11 (measure the elevator) and RECIPE step 7 (arm rule).

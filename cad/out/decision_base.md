# Decision: BASE (rev F, FINAL): terrain, FIT0185 drive, P1 Gen 7 laptop, mast-only e-stop

Status: **FINAL** (2026-11-21). Owner: base stream. Rev F = rev E plus the guide review: drive numbers redone at the real DRV8871 limit (2.13 A, not 3.6 A), day-0 pull test T0, BD-06 spot-face, stronger motor-bracket ear roots, saddle rear caster block with 4 rail bolts, 10 mm laptop clip plates, a front-crash check, and software tip interlocks (requested from FW/Nav2). Rev F supersedes rev D and rev E. CAD (src/base.py) is not regenerated yet; the edits are in section 9.
Inputs: spec.py (all decision blocks), base_report.json rev D, fmea_base_drive.json (BD-01..BD-27), integration_report.md, elec/electrical_design.md (section 7: ILIM 30 kOhm = 2.13 A, stall watchdog 0.5 s), sheet/parts.json ($505.37 against the $500 cap).
All numbers marked ESTIMATE are hand calculations; the bench tests in section 7 decide.

## 0. Summary

| Item | Decision |
|---|---|
| Drive | FIT0185 131:1, 90 mm wheels, DRV8871 at stock ILIM (2.13 A). **Day-0 pull test T0: pass >= 60 N for the pair at 12.3 kg.** If it fails, ELEC fits a 75 kOhm resistor across the 30 kOhm ILIM (21.4 kOhm, 2.99 A), then the drive is traction-limited. Cross thresholds in travel pose, square-on, at 0.25-0.30 m/s, never from a standstill against the edge. |
| Drive motor mount | rev D **PETG motor bracket** (100 % infill, plate face down on the bed), plus 2 printed spares. Rev F adds: **6.5 x 1.0 mm spot-face** on the 6 M3 heads (M3x8 engages 3 mm), **R5 fillets** at every ear root, gussets 4 -> **6 mm**. No purchase. |
| Casters | 2" swivel casters. **Rear caster at y = -180**, under the rear end rail, on a **saddle block** (100 x 42 x 26.5 plus two 5 mm walls 12 mm up both rail faces) with **4 M5 rail bolts**. Front caster at y = +160, 2 mm lift, on the front spacer, which also carries the lidar foot. |
| Anti-tip | **Rear pair only**: rev D printed rollers on 608 bearings at (+-165, -160), lowest point 20 mm. They stop a fall; they do not prevent a lean (contact at 10.7 deg, which is about the high-reach tip angle). Lean prevention is in software: tilt interlock, speed cap and lift-down rule, requested from FW, MAST, ARM and NAV2 (section 8). |
| Frame | **Member C deleted** with its 4 corner brackets. The base uses exactly one 20-pack of brackets. |
| Laptop | P1 Gen 7, **4 corner pocket clips (2 STLs)**, **10 mm plates** (10 mm vent gap), 14 mm lips, 0.75 mm play per side, 1 strap across the lid. Laptop y -16..225.2, z 120..137.05. **Hinge (exhaust) edge faces +Y (front).** Insert nose-first under the lidar (section 4). |
| E-stop | **None on the base.** Single mushroom on the mast. J7 carries only the mast NC loop; unplugged harness = relay drops (fail-safe). |
| Battery / tray | Cradle between members A/B (pocket +1 mm per side, BD-02), strap, J1 XT60. Tray on 4 M5 studs + thumb nuts. |
| Basket | **Not printed.** Use an owned plastic bin in the basket envelope, 4 M5 + fender washers. The basket STL is a fallback only. |
| BOM delta | **$0.00.** The base cannot close the $5.37 gap; see section 8. |
| Pins | No change. |

## 1. Key numbers

Mass and CG: base about 7.2 kg (rev E 7.16 kg; thicker clips and the bigger caster block add about 0.05 kg). Robot at HIGH_REACH with payload about **12.25 kg, CG about (-16, -42, 390)**.

Wheel and caster loads (static, 3-point: 2 wheels plus the rear caster; the front caster is 2 mm up):

| Rear caster contact (worst-case inward trail) | Rear caster | Each wheel |
|---|---|---|
| rev D, caster at y -160 (contact -140) | 36 N | 42 N |
| **rev F, caster at y -180 (contact -160)** | **32 N** | **44 N** |

### 1a. Drive at the real current limit

Torque model (ESTIMATE): Pololu 37D 131:1 12 V stand-in, stall about 4.4 N*m at 5.5 A, no-load 0.2 A, so about 0.83 N*m/A. A pessimistic case (stall nearer 7 A) gives 0.65 N*m/A. ELEC section 7 estimates 1.2-1.4 N*m at the limit.

| ILIM | Current | Torque per wheel (pessimistic .. stand-in) | **Design value** | Pair force at the 45 mm wheel radius |
|---|---|---|---|---|
| stock 30 kOhm | 2.13 A (1.95-2.32) | 1.1 .. 1.6 N*m | **1.2 N*m** | **53 N** (torque-limited) |
| 30k parallel 75k = 21.4 kOhm (only if T0 fails) | 2.99 A | 1.8 .. 2.3 N*m | 1.8 N*m | 80 N, capped by traction **66 N** (0.75 x 88 N) |

No-load speed 83 rpm x pi x 0.090 = **0.39 m/s**. Nav2 cap 0.30 m/s.

Requirement check (TERRAIN_REQ: 13 mm bevel, 6 mm vertical lip, 32 mm gap with up to 10 mm mismatch). Each axle climbs separately: the drive wheels carry 88 N and the rear caster carries 32 N. Rolling resistance is about 2 N. The 2" caster has a 25.4 mm radius and the wheel a 45 mm radius.

| Obstacle, part climbing | Needed (pair-force equivalent) | SF at stock 2.13 A (53 N) | SF at 2.99 A (66 N traction) | Kinetic energy help at 0.25 / 0.30 m/s (0.38 / 0.55 J) |
|---|---|---|---|---|
| 6 mm lip, drive wheels (0.99 N*m per wheel) | 44 N | 1.2 | 1.5 | lift 0.53 J: KE covers 72 / 100 % |
| 6 mm lip, rear caster | 29 N | 1.8 | 2.3 | lift 0.19 J: covered |
| 13 mm 1:2 bevel, drive wheels | 41 N | 1.3 | 1.6 | - |
| 13 mm 1:2 bevel, rear caster | 16 N | 3.3 | 4.1 | - |
| 32 mm gap + 10 mm up, drive wheels (1.25 N*m per wheel) | 56 N | **0.95** | 1.2 | lift 0.89 J: KE covers 43 / 62 % |
| 32 mm gap + 10 mm up, rear caster | 55 N | **0.96** | 1.2 | lift 0.39 J: KE covers 97 / 140 % |
| 32 mm gap, level | caster sinks 5.7 mm, wheel 2.9 mm | - | - | rolls through |
| 13 mm SQUARE step | not a requirement. Wheel needs 1.39 N*m, caster 57 N. **Nav2 treats square steps over 10 mm as obstacles.** | | | |

Conclusions:
- At the stock limit the base is **torque-limited** (53 N < 66 N traction). The 6 mm lip and the bevel pass with SF 1.2-1.3 plus momentum. The 10 mm elevator mismatch is marginal (about 1.0) and depends on momentum.
- **T0 pass mark: 60 N for the pair**, which covers the worst case (56 N) quasi-statically. If T0 < 60 N, fit the 75 kOhm resistor (ELEC rules, section 8). At 2.99 A the drive is traction-limited (66 N, SF >= 1.2 on every case).
- A drive SF of 3 is physically impossible here, because traction (0.75 x 88 N on the wheels) is the ceiling. ROBUSTNESS_REQ static_sf = 3 applies to structure (section 1b). The drive is proven by T0 plus T2 (10/10 crossings).
- **Direction does not avoid the climb.** The rear caster has to go over every obstacle in either direction. Cross forward: the unloaded front caster goes first, then the wheels, then the rear caster. Square-on, in travel pose (z_arm <= 700 and reach <= 50), at 0.25-0.30 m/s, never starting from rest against the edge.
- Expected pitch while crossing: 13 mm over the 180 mm wheel-to-rear-caster base is 4.1 deg (4.6 deg over the 160 mm front base); the 10 mm mismatch gives 3.2 deg. This sets the travel-pose tilt limit at 8 deg (section 1c).

### 1b. Mechanical safety factors (3 g on the static load, ROBUSTNESS_REQ)

| Load path | Load | Stress / capacity | SF |
|---|---|---|---|
| PETG motor bracket plate (6 x 56.8 mm, printed face down, in-layer bending). Wheel plane 22 mm from the plate. The critical section is where the plate leaves the gearbox footprint. The spot-faces sit inside the clamped bolt circle, so they do not reduce it. | 3 x 44 N x 22 mm = 2.9 N*m | 8.5 MPa vs about 45 MPa in-layer | **5.3** (about 2.9 if printed on edge: do not) |
| **Motor-bracket ear roots (BD-07), cross-layer.** Section at x 160: two 8 mm ears (39.1 mm total width) plus 2 gussets. All of the 3.3 N*m passes from the plate to the tab. | 3.3 N*m | 4 mm gussets: 2.2 MPa (my section). Guide estimate 5 MPa. Cross-layer 20 MPa, Kt about 1.5 without a fillet, about 1.2 with R5 | rev E: about 2.7-6; **rev F (R5 fillets, 6 mm gussets, tab seated hard): >= 3.3 using the guide's 5 MPa** |
| 6x M3 into the gearbox face, **3.0 mm engagement** (spot-face) | about 25 N shear and 190 N tension each | M3 in die-cast, 3 mm: strip about 1.4 kN (ESTIMATE); bolt proof 2.9 kN | **about 7** (rev E: 2 mm engagement, about 4.5 and fragile) |
| 4x M5 bracket to rail T-nuts | < 0.3 kN | T-nut pull-out about 1 kN or more (ESTIMATE) | > 3 |
| **Rear caster saddle block.** Fore-aft hit 3 x 30 N at the caster axle (z 25), 65 mm below the rail. The walls take the shear in bearing; the 4 rail bolts take the prying (10 mm heel). | 5.9 N*m: 585 N total, **146 N per bolt** | T-nut about 1 kN (ESTIMATE); wall bearing 0.1 MPa | **6.8** (rev E: 2 bolts, 293 N, 3.4) |
| Rear caster block compression | 3 x 32 N over 100 x 20 mm | 0.05 MPa | >> 3 |
| **Front crash: lidar stand.** 12.25 kg at 0.39 m/s into 10 mm foam = 93 N (x2 for the foam bottoming: 186 N) at z 115. The stand's rear plate bears on the front end rail face (y 190, z 90..110); 2 M5 at z 100 take the moment (15 mm lever, 10 mm heel). | 186 N: 2.8 N*m | Bearing 0.3 MPa; M5 T-nuts 140 N each vs about 1 kN | **>= 7** |
| **Front crash: spacer tongue** (55.6 x 6 flange plus 6 x 14 rib, cantilever y 190..264.8). Low hit on the ToF wedge face at z 60, 24 mm below the centroid. | 93 / 186 N: 2.2 / 4.5 N*m | Z 606 mm^3: 3.7 / 7.4 MPa in-layer vs 45 MPa | **12 / 6**. The foam stays on the stand (the guide's move is not needed). |
| Laptop clip end lip (4 x 20 mm PETG, cross-layer), 15 N wall-crash share | 0.06 N*m per lip | 1.1 MPa vs about 25 MPa | > 20 |
| Laptop hop on a bump (ballistic, 0.39 m/s): 13 mm bevel 1.6 mm, 6 mm lip 1.9 mm | 14 mm lips | - | **7** (without the strap) |
| 37D gearbox output shaft radial load (wheel plane 25 mm from the face) | 44 N static, 130 N at 3 g | no vendor rating | **UNVERIFIED**: risk R1, tests T6 and T8 |

### 1c. Stability and tip protection

Tip model (scratch; it reproduces the integration report's rev D margins). Edge L wheel - rear caster is the weakest edge.

| Pose | rev D margin / tip angle | **rev F** (caster at -180) | After rocking onto the rear roller |
|---|---|---|---|
| stow | 51.6 mm / 10.7 deg | **61.0 mm / 12.6 deg** | falls back level |
| default | 55.0 / 9.6 | **64.7 / 11.3** | falls back level |
| high_reach | 64.6 / 9.3 | **75.4 / 10.8** (+17 %) | rests on the roller with 55.6 mm margin |

- Arm push to tip at HIGH_REACH is about 16.7 N (17.5 N with the laptop's CG shift). The arm push limit of 5 N (ELEC C-note) gives SF 3.3.
- **The rollers catch late:** the rear roller is 106 mm from the tip edge, so 20 mm clearance (TERRAIN_REQ, fixed) means contact at 10.7 deg, about the tip angle itself. The mast top moves about 220 mm before the catch. Geometry cannot fix this, so prevention is in software:
  - **Tilt interlock (BNO085, FW):** level reference captured at ARM. Outside travel pose (z_arm > 700 or reach > 50): roll or pitch > **4 deg** freezes lift, arm and drive (drive ramps to 0). In travel pose: > **8 deg** stops the drive with a fault (threshold crossing pitches up to 4.6 deg; stow tips at 12.6 deg).
  - **Lift-down rule (FW/MAST/ARM):** the TR8x2 screw makes about 90 N per 0.1 N*m, so current cannot limit it. About 12 N upward at the extended TCP lifts a wheel. No lift-down while reach > 50 mm, except in the place routine after it has confirmed clearance under the gripper. The tilt interlock is the backstop: at 20 mm/s, stopping within 50 ms adds 1 mm.
  - **Speed cap (FW + Nav2):** base speed <= **0.10 m/s** when z_arm > 700 or reach > 50.
  - **Acceleration (Nav2 + FW ramp):** <= **0.4 m/s^2** both ways. Braking above g x 42 / 390 = 1.06 m/s^2 rocks the robot onto the front caster (0.7 deg, about 15 mm of head-camera nod). Keep the 2 mm front lift: 4-point contact would unload a drive wheel.
- Front edges keep 119-174 mm (18-32 deg, 0.35-0.46 g lateral), so there are no front rollers.

Lidar: the base e-stop removal clears -90.2..-84.5 deg. Expected clear arc about 304 deg (integration measure) or 293 deg (base keep-out). Integration to re-run.

Print hours (ESTIMATE, A1, PETG): about **27 h** for all base parts with spares, **no basket** (rev E 26 h + caster block 0.5 h + thicker clips 0.4 h). Unique printed base parts: 11 (motor bracket, root plate, spacer F, caster block, fork, tyre, cradle, clip L, clip R, stand, tray + support bracket).

## 2. Candidates considered

### 2a. Drive motor mount
| Option | Robustness | Parts / cost | Verdict |
|---|---|---|---|
| **A. rev D PETG bracket + rev F fixes** (spot-face, R5 ear fillets, 6 mm gussets) | Plate SF 5.3 in-layer, ear roots >= 3.3, M3 engagement 3 mm; self-aligning (slotted M5s) | 1 STL x2, $0, about 1.5 h each | **CHOSEN** |
| B. Pololu #1084 aluminium L-bracket (BD-07) | The gearbox face sits at x = 165, which is the 2040's single bottom slot; the foot holes cannot land on it, so a printed adapter is needed anyway | +$7.95, +1 printed part | Rejected |
| C. Hand-drilled aluminium angle (31 mm PCD, 6 holes) | A mis-drill means camber | $0 | Rejected (fiddly) |
| D. Outboard 608 + stub axle | Best for the shaft load | +2 blocks, bearings, couplers | Fallback if T6/T8 show play |

### 2b. Drive current
| Option | Verdict |
|---|---|
| **Stock 30 kOhm (2.13 A), measure first (T0)** | **CHOSEN.** It protects the 131:1 gearbox and the BMS; the analysis says it is marginal only on the 10 mm mismatch |
| Pre-emptively fit 75 kOhm parallel (2.99 A) | Only if T0 < 60 N (ELEC section 7: raise only after a measured pull test; BD-10: stay <= 3.0 A) |
| 20 kOhm (3.2 A) | Rejected: above BD-10's 3.0 A ceiling, and no extra traction-limited force |

### 2c. Casters and spacers
| Option | Verdict |
|---|---|
| rev D: rear caster at -160, ear on the rail inner face | superseded |
| rev E: rear at -180, plain block, 2 rail bolts | Shear and prying both on 2 drop-in T-nuts (SF 3.4 on an estimate) |
| **rev F: rear at -180, saddle block (walls on both rail faces), 4 rail bolts** | Walls locate the block and take fore-aft shear in bearing; 4 bolts give SF 6.8 in prying. Still one print, no supports. **CHOSEN** |
| Both casters at +-180 | Front swivel hits the lidar tongue and ToF wedge. Rejected |
| Taller caster, no spacer | New purchase. Rejected |

### 2d. Anti-tip
| Option | Verdict |
|---|---|
| 4 printed rollers (rev D) | The front pair never loads before 18 deg |
| **Rear 2 rollers + software interlocks** | Rollers stop a fall; the tilt interlock, speed cap and lift-down rule prevent the lean. **CHOSEN** |
| Spare casters as rear anti-tip | Do not fit under the 2040; collide under the end rail. Rejected |
| Fixed skids | Replaced by TERRAIN_REQ. Rejected |

### 2e. Laptop retention
| Option | Verdict |
|---|---|
| **4 corner pocket clips, 10 mm plate, 14 x 4 mm lips 20 mm long, 1 strap** | Hop SF 7 without the strap; sides open y +4..+205; 10 mm vent gap. **CHOSEN** |
| Full tray | 2-part print, covers ports and vents. Rejected |
| Strap only | Walks out under vibration. Rejected |
| Lidar bridge over the laptop | 2 posts plus a bridge. Rejected |

### 2f. E-stop
The single mushroom is on the mast. The base pedestal, its gussets and ES_LINK are deleted. A red-tagged J7 jumper ("BENCH - NO E-STOP") is used only with the wheels off the floor.

### 2g. Basket
An owned bin (BD-24) with 4 M5 + fender washers. The 10 h PLA basket is printed only if no bin exists, and only after all base parts and spares.

## 3. Exact parts

**Bought (already in parts.json, no change):** 2x DFRobot FIT0185; Pololu #1439 wheel pair; Pololu #1999 hub 2-pack; 2" caster 4-pack (2 used, 2 spares); ExpertPower EP1210 + charger; XT60 pairs; 2040x1000 2-pack (side rails 2x380); 2020x500 4-pack (end rails 2x310); **corner-bracket 20-pack: all 20 used by the base** (8 corners, 8 on A/B, 4 on the mast stub). Zero spares is accepted only because the 2 front under-end-rail brackets can be released (R8). RPLIDAR C1; VL53L4CD; DRV8871 x2; relay, fuses.

**Team-owned (confirm on day 0, before printing):**
- 2020 offcuts: A 190, B 190, 2040x204 cross-member, mast stub 53. 117 mm of the 170 offcut is free for the arm.
- 2x 608-2RS and 2x M8x40 with nyloc (rear rollers).
- **About 52 M5 drop-in T-nuts**: clips 8, motor brackets 8, front spacer 2, rear caster block 4, rollers 4, root plates 8, cradle 4, stand 2, studs 4, plus 8 spares. The 20-pack kit's own nuts go to the brackets.
- M5 SHCS in 4 lengths: x8 (bracket kit), **x12** (clips with counterbore, motor brackets, forks, cradle ears, bin), **x20** (spacers and caster block to rail), **x25** (caster to captive nut).
- **M3x8, 12 + 4 spares, bagged "MOTOR FACE ONLY"**; M3x16 (lidar stand to tongue).
- 2x 25 mm hook-and-loop straps (laptop, battery). 10 mm closed-cell foam strip. Blue threadlocker. Paint pen. 4 M5 fender washers.
- An owned plastic bin <= 250 x 180 x 90 mm (basket).
- 1x 75 kOhm 1/4 W resistor for each DRV8871, only if T0 fails (ELEC).
- The laptop.

**Printed (PETG unless noted), in queue order:**

| # | Part | Qty | Est. h | Notes |
|---|---|---|---|---|
| 1 | motor_bracket (L/R mirror) | 2 + 2 spare | 1.6 each | 100 % infill, 6 perimeters, **plate face down**; spot-faces, R5 ear fillets, 6 mm gussets |
| 2 | member_root_plate | 2 | 0.4 | unchanged |
| 3 | battery_cradle | 1 | 5.0 | pocket +1 mm per side (BD-02) |
| 4 | roller_fork + tyre (rear only) | 2 + 2 (+2 spare tyres) | 1.0 / 0.3 | rev D design |
| 5 | electronics_tray (no pedestal) + support bracket | 1 + 1 | 3.5 / 0.3 | e-stop pedestal deleted |
| 6 | lidar_stand | 1 | 1.5 | column y 229..264.8; foam pad on the front face |
| 7 | laptop_clip L / R | 2 + 2 | 0.8 | **after measuring the laptop**: 10 mm plate |
| 8 | caster_spacer_F (rev E) | 1 | 3.0 | **after measuring the casters** |
| 9 | caster_block_B (saddle) | 1 | 2.0 | **after measuring the casters**; channel up, no supports |
| - | basket (PLA) | 0 | (10) | fallback only |

## 4. Key dimensions (global frame, mm)

- **Frame:** 2040 side rails x +-155..175, y +-190, z 70..110; 2020 end rails y +-170..190, z 90..110; deck z = 110. Member C removed.
- **Wheels:** WHEEL_CX = 190, axle z = 45, gearbox face x = +-165, wheel plane 25 mm from the face. Hub on the shaft with >= 8 mm engagement, flush to the shaft shoulder (BD-05).
- **Motor bracket (rev F):**
  - Plate x 165..171. 6x M3 clearance 3.4 on the 31 mm PCD, each with a **6.5 mm x 1.0 mm spot-face** on the +X (head) side, x 170..171. Grip 5 mm, so an M3x8 engages 3.0 mm; heads end at x 173.
  - No washers. Blue threadlocker.
  - **Before first assembly, gauge the real FIT0185 face-thread depth with a pin.** Engagement must be <= depth - 0.5 mm. If the depth is < 3.5 mm, stop and tell the base owner (spot-face depth is a parameter). There is no spare motor.
  - **R5 fillets** on the ear-to-plate and ear-to-tab inner corners. Gussets 6 mm thick (were 4), same triangles (149,62)-(165,62)-(165,32).
  - **The tab must seat hard against the rail inner face** before the ear bolts are tightened: tab bolts first, then the ear bolts.
- **Rear caster block (saddle):**
  - Swivel axis (0, -180); caster plate top z = 63.5.
  - Body x -50..50, y -201..-159, z 63.5..90.
  - **Walls** x -50..50, 5 mm thick, z 90..102: rear wall y -195..-190 and front wall y -170..-165, hugging the rail faces with 0.2 mm clearance (y -190.2 / -169.8 inner faces).
  - Caster holes (+-15, -180 +- 15): M5x25 + washer from below into hex pockets z 80..84, blue threadlocker.
  - **Rail bolts at x +-28 and +-42, y -180**: M5x20 into drop-in T-nuts in the rail bottom slot, counterbore 10 mm to z 76 (14 mm grip). The heads sit outside the caster plate (x +-21), so a straight key reaches them with the caster fitted.
  - Assembly: block to rail first, then the caster.
  - Swivel envelope r 45 (y -225..-135, x +-45), below the block.
  - **Hole pattern 30 x 30 is an ESTIMATE: measure the caster before printing.**
- **Front caster:** (0, +160), 2 mm lift (spacer underside z 65.5). Rail bolts at (+-26, 180).
- **Rear rollers:** centres (+-165, -160, 40), OD 40, lowest point 20; forks under the side rails z 62..70.
- **Laptop:** x +-177.2, y -16.0..225.2, **z 120.0..137.05** on **10 mm clip plates (z 110..120): 10 mm vent gap**, open frame below.
  - **Hinge/exhaust edge faces +Y.** Day 0: if an exhaust grille lies within x +-35 (behind the lidar column), turn the laptop 180 deg. The clips are symmetric, so nothing is reprinted.
  - **Insertion:** tilt the laptop nose-down about 4 deg. Set the nose on the front clip plates near y 200, slide it forward under the lidar plate into the front pocket, then lower the rear into the rear pockets. Strap last. Clearances: the lidar plate underside is z 150.2 over y 206.2..225.2 (x +-27.8 only); the laptop top during the slide is <= 139; seated it is 137.05 (13 mm clear). Remove in the reverse order.
- **Clip (one corner):**
  - Base plate 36.7 (X, x 145..181.7) x 69 (Y) x **10**, z 110..120. Above the wheel top (z 90), inside the wheel inner face (x 185).
  - Side lip x 177.7..181.7, 14 high (z 120..134), parameter SIDE_LIP_L = 20 mm from the corner.
  - End lip 4 mm thick, 14 high, 20 mm long from the corner.
  - 2x M5x12 into the rail top slot (x = +-165), 12 mm apart, >= 30 mm inside the rail end. **Counterbore Ø10 x 4 mm** (6 mm under the head).
  - Strap tunnel 26 mm wide. Play 0.75 mm per side.
  - Front clips cantilever 39 mm past the frame end (y 190..229).
  - Same STL rotated 180 deg about Z for the diagonal corner (L = FL/RR, R = FR/RL).
  - **Ports:** sides open y +4..+205. If a measured port starts within 22 mm of a laptop end, print that one corner with SIDE_LIP_L = 10. That is the only allowed variant; end lips are unchanged. Use right-angle USB plugs (bend < 25 mm past x +-177).
- **Lidar:** LIDAR_XY (0, 234), mounting face z 155.2, scan plane z 185. Stand: base plate y 190..264.8 z 90..100, rear plate y 190..196 z 100..110 bolted with 2 M5 into the front end-rail face, **column y 229..264.8** (3.8 mm clear of the laptop front). ToF at (0, 252, 68), tilt 35.
- **Foam:** 10 mm strip on the stand front face, x +-27.8, z 95..135 (front-most point y 275). The ToF wedge face (z 40..84) stays uncovered so the ToF can see.
- **Battery:** EP1210 z 33..99 between A/B; pocket 154 x 96. **Tray:** x -122..38, y -188..-20, 4 M5 studs + thumb nuts; no pedestal.
- **Basket bin:** inside the CAD basket envelope, 4 M5x12 + fender washers through the bin floor into rail T-nuts.
- **Nav2 footprint:** y **-225** (rear caster swivel, low) .. +275; x -200..290 (bin overhang on +X).

## 5. BOM delta

| Change | $ |
|---|---|
| FIT0185, casters, laptop, e-stop: already in parts.json | 0.00 |
| Member C cut: one 20-pack of brackets suffices | 0.00 (avoids +12.00) |
| No Pololu #1084 brackets | 0.00 (avoids +7.95) |
| T-nuts (+2 for the caster block), straps, foam, 608s, M8, bin, 75k resistors: team stock | 0.00 (if not in stock: 100x M5 drop-in T-nuts about $9, straps about $6) |
| **Total base delta** | **$0.00. parts.json stays at $505.37; the base cannot close the $5.37 gap without cutting the VL53L4CD cliff sensor, which it will not do.** |

## 6. Risks

| # | Risk | Mitigation |
|---|---|---|
| R1 | FIT0185 output bearing play under 44 N at a 25 mm overhang (no rating) | T6 + T8; hub flush to the shoulder; fallback option D |
| R2 | Laptop ports collide with the 20 mm side lips | Measure on day 0; SIDE_LIP_L = 10 variant for that corner |
| R3 | Caster hole pattern or height differs from 30 x 30 / 63.5 | Measure on arrival; spacers printed last |
| R4 | FIT0185 shaft length or encoder exit differs from the stand-in | BD-05: move the wheel inboard up to 9 mm; check the 30 mm clearance |
| R5 | Rear caster swivel 35 mm behind the frame at floor level | Footprint y -225; reverse <= 0.2 m |
| R6 | Removing member C loosens the spine | Cross-member stays on A/B with 4 brackets; T7 |
| R7 | No front anti-tip | T3 front push; if it fails, bolt on the rev D front forks (STLs exist) |
| R8 | Base uses all 20 corner brackets | The 2 front under-end-rail brackets are released first (lowest load) |
| R9 | Closed-lid laptop heat (BD-13) | 10 mm vent gap, hinge to the open front, power-saver profile, charge between slots |
| **R10** | **Drive torque-limited at stock ILIM (53 N estimated vs 56 N worst case)** | T0 on day 0; 75 kOhm parallel (2.99 A) if < 60 N; cross at 0.25-0.30 m/s in travel pose |
| **R11** | **Lean or tip from lift-down onto a shelf, or driving with the lift up** | FW tilt interlock, lift-down rule, 0.10 m/s cap, 0.4 m/s^2; T3b/T3c |
| R12 | Stripped motor-face threads (no spare FIT0185) | Spot-face, 3 mm engagement, pin-gauge the depth, "MOTOR FACE ONLY" bag, threadlocker, hand torque |

## 7. Bench tests that prove the base (pass/fail)

- **T0 Drawbar pull (day 0, as soon as the drive is wired; before the printed spacers are final).** Ballast to 12.3 kg. Luggage scale from the frame centre at axle height to a fixed point; drive forward at full command for 2 s, 3 runs.
  - Pass: steady pull **>= 60 N** at stall or slip, with ILIM and battery voltage recorded.
  - If < 60 N: ELEC fits 75 kOhm across each ILIM resistor, then repeat. Pass then is >= 60 N (expected traction-limited, about 66 N).
  - If still < 40 N (BD-10 minimum): stop; the motor or gearbox is suspect.
- **T1 Laptop retention + front crash.** Real laptop in the clips, strapped. 20x each over the 13 mm 1:2 bevel and the 6 mm lip at 0.3 m/s, forward and reverse. Then 5 hand-pushed crashes into the foam at about 0.4 m/s, plus 2 hits on the ToF wedge face.
  - Pass: witness lines move < 2 mm; no clip whitening or cracking; USB plugs seated; **lidar scan plane level within 1 deg** after the crashes (phone inclinometer on the lidar top); stand and tongue have no whitening.
- **T2 Terrain, 12.3 kg, travel pose.** 10x each, crossing at 0.25-0.30 m/s: 6 mm lip, 13 mm bevel, 32 mm gap level, 32 mm gap with +10 mm and -10 mm mismatch. Forward, plus 3 runs in reverse.
  - Pass: 10/10 crossings complete. **No stall-watchdog fault** (firmware: >40 % duty with no encoder motion for 0.5 s). Current may sit at ILIM (about 2.1 A, or 3.0 A if raised) only briefly. No part touches except wheels and casters. The travel-pose 8 deg tilt fault never trips.
  - Then slide a 30 mm gauge block under the whole robot: no contact.
- **T3 Tip.**
  - (a) Mast at HIGH_REACH, wheels chocked against sliding. Pull at TCP height with a luggage scale toward rear-left and front-left. Pass: rear-left >= 15 N before a wheel lifts, the roller catches, the robot returns level on release; front-left >= 20 N.
  - (b) With a spotter's hand at the mast: e-stop from 0.3 m/s in a reverse-left arc at HIGH_REACH (deliberately over the cap). Pass: no fall; at most a roller touch; returns level.
  - (c) At full reach, run the lift down onto a bathroom scale on a shelf, with the lift-down rule disabled. Pass: the 4 deg interlock freezes the lift; the lifted wheel rises <= 25 mm; the robot settles back level by itself; peak scale reading logged.
  - (d) Drive at the commanded cap with z_arm > 700: FW limits it to <= 0.10 m/s.
- **T4 Caster mounts (BD-04).** Every caster screw passes fully through its nut, tip >= 1 mm below the block top. Saddle walls touch both rail faces with no gap you can see. A **100 N fore-aft pull at the rear caster axle** (luggage scale) gives no movement. Rail bolts turn >= 3 turns before seating.
- **T5 E-stop.** Press the mast button while driving at 0.3 m/s: wheels stop within 0.3 s and steppers disable. Unplug the mast harness (J7 open): the relay drops. The GPIO35 check passes.
- **T6 Drive endurance.** 60 min of figure-8s and rotate-in-place at 12.3 kg, accel 0.4 m/s^2.
  - Pass: hub and shaft witness marks show 0 movement; wheel wobble at the tyre < 1 mm; no bracket whitening (ear roots included); 4x M5 and 6x M3 marks unmoved.
- **T7 Frame.** Diagonals within 1 mm after T2 and T6. Paint-pen marks on all T-nut joints unmoved.
- **T8 Bracket creep (BD-07; run the first night the base stands on its wheels).** 12 kg static on the deck for >= 12 h.
  - Pass: camber change <= 0.5 deg (< 0.8 mm rim-to-rim top vs bottom on the 90 mm wheel, with a square) and no whitening at the ear roots.
  - If it fails, swap to the printed spare after checking the tab seats, then go to option D.

## 8. Change requests to other streams

- **SPEC owner:**
  - CASTER_Y (-160, 160) -> **(-180, 160)**.
  - ANTI_TIP_ROLLERS = rear only, centres (+-165, -160, 40), OD 40, lowest 20. Delete ANTI_TIP_SKID_CLEARANCE.
  - BASE_ENVELOPE y -> (-225 at floor / -200 above, 275). MASS_EST base -> 7.2.
  - LAPTOP_Y (-16, 225.2), LAPTOP_Z0 = 120 (10 mm clip plates), LIDAR_XY (0, 234).
  - Remove "lift motor at the mast foot" from the base interface.
  - Add SAFETY_INTERLOCKS (below) as a decision block.
- **ELEC:**
  - Rule on the T0 fallback: **75 kOhm in parallel with the stock 30 kOhm ILIM (21.4 kOhm, 2.99 A), fitted only if T0 < 60 N.** This honours both section 7 ("raise only after a measured pull test", never below 15 kOhm) and BD-10 (<= 3.0 A for the BMS and F2). Re-check the BMS 10 A continuous budget with 2x 3.0 A drive peaks.
  - **Keep the 0.5 s stall watchdog** (T2 now passes on "no watchdog trip"; no change needed).
  - Fix the "3.6 A" text in parts.json/Design.md (your correction list already has it).
  - Delete ES_LINK and the base e-stop position: W027 goes F5:out -> J7:1 directly (W028 removed), text "mast e-stop only", J7 stays a 2-way screw terminal. Add the red-tagged bench jumper. Route J9/J10 USB along the right side rail, not member C.
- **FIRMWARE (ESP32) + MAST + ARM — SAFETY_INTERLOCKS:**
  1. BNO085 tilt interlock. Level reference captured at ARM. Outside travel pose (z_arm > 700 or reach > 50): |roll| or |pitch| > 4 deg freezes lift, arm and drive (drive ramps to 0), raises a TILT fault, and needs a re-ARM. In travel pose: > 8 deg stops the drive with a fault.
  2. No lift-down while reach > 50 mm, except inside the place routine after it has confirmed clearance under the gripper.
  3. Drive speed limited to 0.10 m/s whenever z_arm > 700 or reach > 50 (enforced on the ESP32, not only in Nav2).
  4. Drive acceleration ramp <= 0.4 m/s^2.
  5. Arm push force stays at 5 N at the TCP (SF 3.3 against the 16.7 N tip push).
- **NAV2 / software:** velocity smoother accel and decel limits 0.4 m/s^2; max 0.30 m/s (0.10 m/s outside travel pose); footprint rear edge y = -225; thresholds and elevator sills crossed square-on, forward, in travel pose, at 0.25-0.30 m/s, never starting from rest against the edge; square steps > 10 mm are obstacles; prefer arcs to in-place reversals (BD-19); fuse BNO085 yaw in robot_localization.
- **INTEGRATION:** re-run stability (rear contact -160, rear rollers only, laptop 1.95 kg at z 120) and the lidar arc (lidar y 234, no base e-stop). Expected high-reach rear-left margin about 75-79 mm.
- **MAST:** the base uses all 20 corner brackets; if the mast foot needs one, take a front under-end-rail bracket (tell the base owner).
- **ARM:** 117 mm of the 2020x170 offcut is free.
- **BOM owner (parts.json):**
  - Base delta $0. Close the $5.37 outside the base. **The base suggests cutting the AMG8833 ($44.95) if no requirement uses it.** The base will not give up the VL53L4CD cliff sensor.
  - Confirm on day 0 the team stock of about 52 M5 drop-in T-nuts, 2 straps, a bin and 2x 75 kOhm resistors (else about +$15).
  - Note: there is no spare FIT0185 on the BOM (BD-06); the base mitigates in CAD and procedure instead.

## 9. CAD edits for src/base.py (rev F)

1. `LAPTOP_Y = (-16.0, 225.2)`; laptop_parts box x +-177.2, z 120..137.05, mass 1.95. Replace `laptop_clip()` with one corner clip per section 4: plate thickness 10, counterbore Ø10 x 4, `SIDE_LIP_L = 20` parameter. Mirror for L/R and rotate 180 deg for the diagonal.
2. `LIDAR_XY = (0, 234)`, `STAND_YF = 264.8`, `TOF_POS = (0, 252, 68)`. In lidar_stand(), shift the column literals by +22: 207 -> 229, 211 -> 233, the cable window 214..234 -> 236..256. Gusset rib box(-3, 3, 190, STAND_YF-10, 70, 84) on the tongue.
3. `MEMBERS` drops C. The brackets() joints drop the 4 C entries (20 total). caster_spacer_front drops the (0, 132) bolt and trims to y 137..190. Nut pockets `hexz(8.1, zt-10, zt-6)`; counterbores give 14 mm grip.
4. New `caster_spacer_rear()` (saddle) per section 4: body box(-50, 50, -201, -159, 63.5, 90); walls box(-50, 50, -195, -190.2, 90, 102) and box(-50, 50, -169.8, -165, 90, 102); 4 rail bolts at x (+-28, +-42), y -180, counterbore 10 to z 76. `casters()` rear swivel at y -180.
5. `rollers()` builds BR/BL only.
6. motor_bracket_R(): after the 6x M3 holes add `b = b.cut(cylx(6.5, 170.0, 175.0, gy, gz))` (BD-06 spot-face). Gussets 4 -> 6 mm thick, keeping their outer faces at y = +-28.4 (gussets y -28.4..-22.4 and 22.4..28.4; still clear of the motor can, |y| <= 18.5). Add R5 fillets on the ear-plate and ear-tab inner edges (or 5 mm 45 deg chamfer fillets if the CadQuery fillet fails).
7. tray(): delete the e-stop pedestal; electronics_parts(): delete estop_22mm. J7 label "mast e-stop NC loop".
8. battery_parts(): BD-02 pocket +1 mm per side.
9. basket(): keep it as an envelope (the bin), and flag it "not printed (fallback STL)" in the print list.
10. Re-run: interference (especially the saddle walls against the A/B root brackets at |x| >= 82 and anything on the rear rail faces at |x| <= 50, z 90..102; the clips at z 110..134 against the lidar plate), the 30 mm clearance check, swivel envelopes, printability (ear fillets, saddle walls), the lidar arc, and the report SF table.

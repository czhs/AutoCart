# AutoCart digital twin: dynamics (tip-over, limits, terrain) — rev2

2026-11-22, rev2 (revised after the guide review of rev1). MuJoCo 3.3.7 on gpu-4090. Robot = `sim/model/autocart.xml` (md5 b2d253c5…;
base rev G, mast rev3b, arm REV4, head rev3.1) plus the design variants below, built by `dyn.py variant` (the MJCF itself is not edited).
World = `sim/world/store.xml`. Nothing in `sim/harness` or `sim/model` was edited.

rev2 adds **~2 500 counted runs** on compliant tyres (plus ~1 000 discarded while fixing the artefacts in §0): 14 variants × 60 push/brake/terrain runs, 4 × 28 self-inflicted-force runs,
5 × 112 terrain runs, 3 × 112 crawl torque-sweep runs, 2 × 310 full brake + push sets, plus a closed-form sweep of 13 variants × 48 poses.
rev1 data (empty basket, no elbow, rigid tyres) is kept in `data/` and is superseded where this report says so.

## 0. What changed in rev2 and why the numbers moved

| change | effect |
|---|---|
| **Footprint bug fixed (`fixblk`)**. The harness counts every geom whose name contains "caster" as a support point. That included the chassis boxes `caster_block_f/b`, whose centres are at x = ±0.18; the real caster contacts are at ±0.16. | rev1 sim margins in the fore/aft direction were **20 mm optimistic**. Example: the gearbox-locked stop at 0.25 m/s in raised poses was reported as 20-22 mm; it is ~0-5 mm on the stock base. Tip forces from the closed form were not affected. Every rev2 variant renames the blocks. |
| **Compliant tyres and caster tyres (`soft`)**: solref 0.02/1, solimp 0.3/0.9/4 mm, +1.4 mm static sink (measured). | The rigid 10 mm-wide wheels made the terrain airborne times meaningless (guide). With compliance, no run has a wheel below 20 % load for more than 0.26 s. The 4-point corner-caster stance also needs compliance: on rigid contacts the load split is arbitrary. |
| **TCP pushes are fixed in the world** at the push start. rev1 re-aimed the push in the robot frame every tick. | Once a robot yaws under a push, the rev1 push "followed" it. On the corner-caster stance this spun a rigid-contact robot up to 10 rad/s (an artefact I found and removed). The cost is that ramp-to-tip forces now include the robot yawing away from the push, so they scatter; **the design numbers are the closed-form tip forces**, and the sim confirms them with the 10 N step. |
| **Traction gate** replaces the 0.30 s airborne gate. `probe()` measures each drive wheel's normal force every tick and records the longest stretch below 20 % of its static load. | Terrain is now judged by traction, torque margin (crawl sweep) and "got stuck", as the guide asked. |
| **Pitch / lidar probe**. Records max nose-down pitch and where the 185 mm scan plane meets the floor (0.185 / tan θ). | Gives the numbers for scan gating (§6). |
| New variants: `basket2`, `basket4` (groceries in the bin), `elbow0`, `elbow180` (ELBOW spec: 130 mm forearm, +0.10 kg at the tip, gripper moved with it), `cc` (two rear corner casters), `gap13`, `battaft90`. | §1-§3. |
| New scenario families: `self_snag_*` (drive with the gripper snagged), `self_board_*` (lift drives the gripper into a shelf board, up and down), each with no guard, DRIVE_STALL watchdog, or a BNO085 tilt guard. `tausweep` (crawl at 0.10 m/s with ILIM 0.6-4.4 N·m). | §4, §5. |

## Verdict (recommended configuration = corner casters + ELBOW, stock front gap and battery)

| Requirement | Result |
|---|---|
| **No tip under 10 N at the TCP, any direction, any pose** | **PASS with two rear corner casters.** 0 of 2 × 130 push runs tipped (empty basket and 4 kg). Closed-form tip force ≥ 15.8 N at high reach (SF 1.58), rising to 18.0 N with 4 kg in the basket. Back-sector tilt under a 10 N step ≤ 1.4°. **The stock base FAILS and gets worse when loaded**: tips at 10.1 N empty, 7.2 N with 4 kg in the basket; the 10 N step tips it in 3 of 5 back directions with 4 kg. |
| SF 3 on a TCP push (30 N) | **Not reachable** on an 11-12 kg robot with a 380 mm base and a 1 m lever (needs 0.26 m from CoM to edge). Waiver needed in LOAD_REQ (§8). |
| No tip under hard braking | **PASS** in all poses at ≤ 0.25 m/s, both basket loads. The gearbox-locked worst-case bound in raised poses at 0.25 m/s leaves only 1-13 mm (nod onto the front caster, never a tip), so keep **0.10 m/s outside the travel pose**: ≥ 56 mm. |
| No tip turning at 2 rad/s | PASS in rev1 on the stock base (a_tip 3.5 m/s² vs ≤ 0.19 measured). Not re-run; corner casters raise a_tip from 2.2 to 3.5 m/s² at high reach. |
| **Robot cannot tip itself** (new) | **Needs interlocks.** Driving at 0.10 m/s with the extended gripper snagged jacks the stock base to 13° and holds it there (snag force 20-41 N vs tip 10-16 N). Lowering the lift onto a shelf board jacks the robot 3-8°; lift current makes no difference. Nothing tipped within 60 mm of lift travel or 7 s of driving, but more travel would. The DRIVE_STALL watchdog trips after 4-6.5 s or never. **A 2° BNO085 tilt guard caps every case at ≤ 3.2°.** |
| Terrain: 13 mm bevel, 6 mm lip, 32 mm gap + 10 mm step | **PASS square-on at 0.25 m/s (stock or fallback ILIM) and at 0.20 m/s (fallback), on both floors**, empty and 4 kg basket. **Torque margin is thin**: crawling at 0.10 m/s needs 1.0-1.4 N·m per wheel on a grippy floor, against ILIM 1.18 (SF 0.84-1.18) or the 1.74 fallback (SF 1.24-1.74). On a slippery floor (μ 0.5), crawling fails at any torque (traction-limited), so momentum is required. **Elevator at 30° fails with corner casters** (a rear caster hangs in the gap). Elevator entry must be square. |
| Peak motor current vs ratings | Drive: ILIM 1.18 N·m (2.13 A) or 1.74 N·m (2.99 A) for ≤ 0.33 s per crossing. Stuck runs sit at ILIM 2-5 s, so the 0.5 s stall watchdog trips (safe stop). Battery peak: 4.0 A at stock ILIM, 6.1 A with the fallback (10 A BMS). Lift: stalls at 112-159 N against a board above. |

## 1. Root cause and the fix: support polygon (closed form, `data/r2/analytic/*.json`)

The stock stance is a diamond: wheels at (0, ±0.19), casters on the centre line at x = ±0.16 with the front one 11 mm off the floor. The mast
(-0.11, +0.165) and the basket (-0.115, -0.165) both sit about 70 mm outside its rear edges (guide's diagnosis, confirmed). The fix is to
replace the rear centre caster and the two rear rollers with **two of the same 2-inch casters at the rear corners**, contact at
(-0.17, ±0.15). The front caster is unchanged.

High reach (z 0.975, reach 0.339) with 0.5 kg in the gripper. F_tip is the smallest horizontal TCP force that tips the robot. The sim
columns are on compliant tyres, with world-fixed pushes.

| variant | CoM x, y (mm) | static margin (mm) | F_tip back sector, closed form | sim: ramp-to-tip, back (free yaw) | sim: 10 N step, back sector | F_nod forward (front caster) | a_tip any direction |
|---|---|---|---|---|---|---|---|
| stock base | -35, -16 | 85 | **10.1 N** | 12.0 N | **TIPS** (150°) | 4.1 N | 2.24 m/s² |
| stock + 2 kg basket | -47, -38 | 62 | **8.7 N** | 11.8 N | **TIPS** | 6.4 N | 1.82 |
| stock + 4 kg basket | -56, -54 | 45 | **7.2 N** | 12.4 N | **TIPS** (180/210/240°, also raised 210°) | 8.7 N | 1.44 |
| stock + elbow 0° | -35, -23 | 81 | 9.6 N | 11.8 N | **TIPS** | 4.1 N | 2.12 |
| stock + elbow 180° | -35, -9 | 90 | 10.7 N | 12.2 N | no tip, 6.1° | 4.1 N | 2.36 |
| **corner casters (cc)** | -36, -16 | 134 | **15.8 N** | 14.9 N | no tip, ≤ 0.6° | 4.2 N | 3.54 |
| cc + 2 kg | -48, -38 | 123 | 16.9 N | 17.4 N | ≤ 0.7° | 6.5 N | 3.60 |
| cc + 4 kg | -56, -54 | 114 | 18.0 N | 19.0 N | ≤ 0.7° | 8.9 N | 3.65 |
| **cc + elbow 0° (recommended)** | -36, -23 | 134 | **15.8 N** | 14.6 N | no tip, **≤ 1.4°** | 4.2 N | 3.54 |
| cc + elbow 180° | -36, -9 | 134 | 15.8 N | 20.5 N | ≤ 0.6° | 4.2 N | 3.54 |
| cc + elbow 0° + 4 kg | -56, -59 | 114 | 18.0 N | 18.0 N | ≤ 0.7° | 8.9 N | 3.65 |
| cc + 13 mm gap + battery 90 mm aft | -45, -16 | 125 | 14.7 N | 14.5 N | ≤ 0.7° (with elbow 0°: **4.0°**) | 5.3 N | 3.30 |

Findings:
- **Basket load (guide item 1): confirmed and worse than estimated.** On the stock base, 4 kg in the bin cuts the tip force from 10.1 to 7.2 N
  and the 10 N step tips the robot in three back directions. With corner casters the bin sits inside the polygon, so load *adds* stability
  (15.8 → 18.0 N).
- **Corner casters (guide high item 1): confirmed.** 15.8 N matches the guide's 16 N estimate. There is no 10° free tilt (the rollers are gone).
  Static margin is 134 mm (was 85), and a_tip rises 58 %. Length unchanged. **Cost $0**: the BOM caster line is a 4-pack with 2 spares, so the
  third caster is already bought; 2 printed rollers and 2 608s are freed.
- **ELBOW (guide item 3):** at 0°, the forearm moves the TCP 130 mm further out. It costs < 0.5 N of tip force (the tip edge is behind the
  robot, and the forearm is to the side). It lowers the closed-form "down on the TCP" tip force from 97 to 32 N at high reach, which matters
  for §4. At 180° (over the basket), everything improves.
- **13 mm front gap + battery aft (guide medium item): rejected after simulation.** Moving the battery aft raises the forward nod force from 4.2 to 5.3 N,
  but it costs 7 % of the back-sector tip force. With the forearm at 0°, the back-sector 10 N step tilt rises from 1.4° to 4.0°. The 13 mm gap
  *increases* the nod angle (10 N forward: 6.4° vs 5.7°). With compliant tyres, the 11 mm gap no longer unloads a drive wheel on the threshold
  (≤ 0.17 s below 20 % load). **Keep the 11 mm gap and the battery where it is.** A backward tip is catastrophic; a forward nod is caught by the caster.
- Forward nod (4.2 N, 5.7° under 10 N) is unchanged by the corner casters. It is along the shelf face, not the arm's working direction: pushes
  along ±y (into or out of the shelf) tilt the robot ≤ 0.3°. Under a 10 N forward push the TCP moves about 0.98 m × sin 5.7° ≈ 95 mm.
- **4-point stance caveat**: with two rear casters plus two wheels, the stance is statically indeterminate. On rigid contacts a back-sector TCP
  push of ≳ 6 N let one drive wheel float. The compliant model loads all four. On the real robot, **shim the two rear caster plates so both casters and
  both wheels touch on a flat floor**. A twisted frame could leave a drive wheel light.

## 2. Hard braking (2 × 180 runs, cc + elbow 0°, compliant tyres; `data/r2/full/`)

Min ZMP-to-footprint margin in mm, worse of forward and reverse. No run tipped.

| pose | v | ramp 0.4 | ramp 1.5 | firmware ILIM stop | relay power cut | gearbox locked (bound) |
|---|---|---|---|---|---|---|
| stow | 0.25 | 118 | 90 | 87 | 118 | 46 |
| travel 0.45 + 0.5 kg | 0.25 | 117 | 85 | 82 | 117 | 38 |
| raised 0.90 + 0.5 kg | 0.25 / **0.10** | 113 / 113 | 70 / 93 | 66 / 96 | 113 / 113 | **6 / 70** |
| high reach + 0.5 kg | 0.25 / **0.10** | 111 / 111 | 67 / 92 | 64 / 95 | 111 / 111 | **1 / 68** |
| same, 4 kg in basket | travel 0.25 / high reach 0.25 / any 0.10 | 100 / 96 | 76 / 66 | 75 / 65 | 100 / 96 | 38 / **8** / ≥ 56 |

- Decelerations: ramp 0.52-0.56 m/s². ILIM stop 1.8 m/s² at 0.25 (empty) and 1.5 (4 kg). Locked 2.5 m/s².
- Locked stops in raised poses at 0.25 m/s nod 2° onto the front caster and keep ≤ 13 mm of margin. This is a damping bound, not a gearbox
  model (guide low item). It supports keeping **0.10 m/s outside the travel pose**, and it is one more reason for the drive interlock in §4.
- The ILIM stop nods 0.9-1.3° at 0.25 m/s, which puts the lidar plane on the floor at 8.3-11.8 m. The locked stop nods 2.0-2.2°: floor hit at 4.8-5.4 m.

## 3. Pushes at the TCP (2 × 130 runs, cc + elbow 0°)

- **10 N step, 12 directions plus up and down, 5 poses: 0 tips** (empty and 4 kg). Back sector ≤ 1.4° (high reach, 150°; 0.7° with 4 kg).
  Forward nod 4.6-5.7° (onto the front caster) in raised and high-reach poses, and in travel with an empty basket. ≤ 0.45° otherwise.
- Ramp to tip (world-fixed, free yaw): back sector min 14.6 N (high reach, 120°), raised 20.6 N, travel ≥ 32.8 N. With 4 kg: 17.8 / 21.9 / 47.3 N.
- Target from the guide: "no tip, no visible tilt under 10 N, tip ≥ 15 N". **Met on tip** (15.8 N closed form, 14.6-21 N sim).
  Tilt is 1.15-1.42° in two back directions at high reach with an empty basket, so it is not < 1°. Proposed LOAD_REQ wording: "tilt ≤ 2°".

## 4. Self-inflicted forces (new; 4 variants × 28 runs; `data/r2/self/`)

The robot's own actuators exceed its tip force: base traction 52 N (66-77 N with the fallback), lift thrust 135 N (0.6 A, eff 0.3) to 224 N
(eff 0.5), against a TCP tip force of 10-18 N horizontal, 26-44 N up, and 32-240 N down.

Snag = stiff horizontal spring at the TCP (1500 or 800 N/m). Board = unilateral spring (3000 N/m, μ 0.5) 5 mm from the TCP; the lift is
commanded 60 mm into it at 12 mm/s with 0.6 A and the crash efficiency. Tilt guard = BNO085 tilt > 2° → stop, then back off 20 mm
(base) or 5 mm (lift). Max tilt in degrees:

| case | stock base | cc | cc + elbow 0° | cc + elbow 0° + 4 kg | with tilt guard (all) |
|---|---|---|---|---|---|
| drive fwd 0.10 m/s, high reach, gripper snagged (pulls TCP back) | **13.0** (jacked, stays) | 1.1 | 1.2 | **11.8** | ≤ 3.2 (trips 1.8-2.6 s) |
| drive rev 0.10 m/s, high reach, snagged (pulls TCP forward) | 4.6 | 4.6 | 4.5 | 4.4 | 2.2 (and unloads) |
| drive ±0.10, raised 0.90, reach 0 | ≤ 4.6 | ≤ 4.6 | ≤ 4.6 | ≤ 4.6 | ≤ 2.2 |
| drive 0.25 m/s, travel pose, snagged | 0.7 | 0.6 | 0.5 | 0.5 | — |
| lift DOWN onto a board (board pushes up), reach 0 / 0.05 / 0.339 | 8.3 / 7.8 / 6.5 | 8.2 / 7.7 / 3.9 | 4.4 / 4.7 / 3.4 | 3.8 / 3.6 / 3.1 | ≤ 5.0 (base), ≤ 2.6 (cc) |
| lift UP into a board above (board pushes down), reach 0 / 0.05 / 0.339 | 0.7 / 4.2 / 8.1 | 0.4 / 0.4 / 5.3 | 0.9 / 3.6 / 4.5 | 0.9 / 3.7 / 4.6 | ≤ 3.5 |
| lift DOWN onto a board at **0.25 A** instead of 0.6 A | identical to 0.6 A | identical | identical | identical | — |

What this shows:
- Peak snag forces are 13-41 N, 1.5-3 times the tip force. The robot does not flip in 7 s because it yaws around the snag. It ends up jacked and
  hanging on the obstacle at up to 13°. If the snag lets go or the motion continues, the result is not controlled.
- **DRIVE_STALL (0.5 s at ILIM with the encoder stalled) does not protect against this.** The wheels keep turning while the base pivots, so the
  watchdog tripped after 4-6.5 s or never.
- **Lift current does not matter.** Jacking needs only 37-68 N at the board, which is less than the lift's static load plus friction, so no
  current setting that still lifts the payload prevents it. **"Lift only with reach ≤ 50 mm" does not prevent it either**: with the arm
  retracted, the TCP is still 70 mm outside the wheel line, and reach 0 jacks as much as full reach (8.3° on the stock base).
- **The tilt guard works in every case.** The BNO085 is already on the ESP32 (UART-RVC, GPIO15), so the guard costs nothing. Interlocks
  are in §7 and the change requests.

## 5. Terrain (compliant tyres; `data/r2/terrain/`, `data/r2/tausweep/`)

**5a. Crossings at speed** (cc + elbow 0°, with and without 4 kg; stock base for reference). Cells: P = reached the goal, S = stuck.
The traction gate (a drive wheel below 20 % load for > 0.3 s) never failed in a run that crossed. The longest stretch was 0.27 s.

| feature (square-on unless noted) | 0.15 m/s μ 1 / μ 0.5 | 0.20 m/s μ 1 / μ 0.5 (fallback ILIM) | 0.25 m/s μ 1 / μ 0.5 |
|---|---|---|---|
| 13 mm threshold, 0° | P / P (4 kg: **S** on μ 0.5, both ILIMs) | P / P | P / P |
| 13 mm threshold, 30° | P / P (4 kg: **S** at stock ILIM, P with the fallback) | P / P | P / P |
| 6 mm lip, 0° and 30° | P / P | P / P | P / P |
| elevator enter (+10 mm over the 32 mm gap), 0° | P / **S** at stock ILIM, P with the fallback (4 kg: **S** with both) | P / P | P / P |
| **elevator enter, 30°** | **S** in 3 of 4 cells | **S** / **S** | inconsistent: 1 of 4 cells passes (stock base: all 4 pass) |
| elevator exit (-10 mm), 0° and 30° | P / P | P / P | P / P |

**5b. Torque margin (guide high item 3).** The smallest ILIM that still crawls over each feature at 0.10 m/s, with no momentum:

| feature, μ 1.0 | stock base | cc + elbow 0° | cc + elbow 0° + 4 kg | SF at stock ILIM 1.18 | SF at fallback 1.74 |
|---|---|---|---|---|---|
| 13 mm threshold, 0° | 1.0 | 1.0 | 1.0 | 1.18 | 1.74 |
| 13 mm threshold, 30° | 1.0 | 1.18 | **1.4** | 0.84-1.18 | 1.24-1.74 |
| 6 mm lip, 0° / 30° | 0.8 / 0.8 | 0.8 / 1.0 | 0.8 / 1.4 | 0.84-1.47 | 1.24-2.17 |
| elevator enter, 0° | 1.18 | 1.0 | 1.4 | 0.84-1.18 | 1.24-1.74 |
| elevator exit | 0.6 | 0.6 | 0.6 | ≥ 1.97 | ≥ 2.9 |
| **any feature except the exit, μ 0.5** | no ILIM crawls the threshold or the elevator | same | same | traction-limited | traction-limited |

- The guide's hand estimate (SF ≈ 1.0-1.2) is confirmed. Every stuck cell in rev1 and rev2 is torque- or traction-limited, not caused by caster geometry
  (except the elevator at 30° with corner casters).
- **Fit the 75 kΩ ILIM fallback now.** It turns the crawl SF from 0.84-1.18 into 1.24-1.74 on a grippy floor, and it lets a 4 kg cart crawl the 30°
  threshold and the elevator. On a slippery floor it does not help: the wheel slips first, so crossing at 0.20-0.25 m/s is what makes it work.
  Do not upsize the wheels: the required torque grows with radius.
- SF 3 is not available from the DRV8871 at any allowed ILIM. Write the waiver into the spec (§8).
- **Elevator at 30°**: one rear corner caster drops into the 32 mm gap and hangs. The diamond's centre caster did not. The rule "elevator
  entry square-on" (already in rev1) is now mandatory. Video: `dyn2_ter_elev_enter_yaw30__cornercasters_STUCK.mp4`.
- Battery (harness power model): peak 4.0 A at stock ILIM and 6.1 A with the fallback, against the 10 A BMS. Only the diagnostic runs with ILIM
  raised to 4.4 N·m reached 11.1 A, which is why the ILIM must never go below the 21.4 kΩ fallback (elec rule).

## 6. Lidar plane during nods (guide medium item)

| event | max nose-down | scan plane hits the floor at |
|---|---|---|
| 13 mm threshold / elevator exit (step down) | 4.4-6.7° | **1.6-2.4 m** |
| 6 mm lip | 1.5-4.5° | 2.4-7 m |
| firmware ILIM stop at 0.25 m/s | 0.9-1.3° | 8-12 m |
| gearbox-locked stop at 0.25 m/s | 2.0-2.2° | 4.8-5.4 m |
| 10 N forward push at the raised TCP | 4.6-5.7° | 1.9-2.3 m |

An IMU exists (BNO085 at 100 Hz), so gate on measured pitch rather than on events: **drop scans while |pitch − rest pitch| > 0.8°, and for 0.3 s
after**. This covers terrain, stops and bumps with one rule.

## 7. Safe limits (Nav2 and ESP32 SAFETY_INTERLOCKS)

| item | value | basis |
|---|---|---|
| Nav2 `max_vel_x` (travel pose: z_arm ≤ 0.45, reach ≤ 0.05) | **0.25 m/s** | All stop modes ≥ 38 mm (empty and 4 kg). Also the terrain crossing speed. |
| Nav2 `min_vel_x` | **-0.15 m/s** | Rear lidar blind sector. Reverse stops pass. |
| Speed with z_arm > 0.45, reach ≤ 0.05 (firmware) | **0.10 m/s** | Locked bound ≥ 56 mm at 0.10; ~1-13 mm at 0.25. |
| **Base motion with z_arm > 0.45 AND reach > 0.05 (firmware)** | **0: no translation, no rotation**. Retract first, then drive. | §4: a snag at 0.10 m/s jacks the robot 12-13°. The 0.5 s stall watchdog does not catch it. |
| `max_accel` / `max_decel` | **0.4 / -0.4 m/s²** | a_rock ≥ 0.95 m/s² (empty, high reach). No nodding. |
| `max_vel_theta` / angular accel | 1.0 rad/s travel, 0.5 rad/s raised (reach ≤ 0.05); **≤ 2.0 rad/s²** | rev1; corner casters only widen the footprint. |
| **Tilt guard (firmware, new)** | Whenever z_arm > 0.45 or reach > 0.05: if \|roll\| or \|pitch\| differs from its rest value by > **2.0°** for 50 ms → stop drive, lift and arm; back off the last lift move 5 mm or the last base move 20 mm; latch; operator re-arm. | §4: caps every self-inflicted case at ≤ 3.2°. In the travel pose it stays off, because terrain and stops nod 4-6.7°. |
| Lift | 12 mm/s default, 20 mm/s cap, **0.6 A run current** (rev1). Lift current is not a tip interlock. | §4 |
| Arm | 0.10 m/s, 0.3 m/s². Breakaway gate 1.7 N for SF 3, or accept SF 1.8 (rev1). The elbow adds 0.10 kg of moving mass: SF changes < 1 %. | rev1 §4 |
| Terrain | stowed; square-on (≤ 15° off) for thresholds and the elevator entry; lips and the elevator exit OK at 30°; **0.20-0.25 m/s**; never stop on a feature; ILIM fallback fitted. | §5 |
| Arm raised or extended | base stationary (see above). Keep the 1 m people keep-out and retract-on-approach as a courtesy, not as the tip safety: the corner casters, the drive interlock and the tilt guard carry the safety case. | guide low item |

## 8. change_requests

1. **base owner + spec owner (cad/src/spec.py)**
   - Replace the rear centre caster and both rear anti-tip rollers with **two of the same 2-inch swivel casters at the rear corners**: contact at
     (-0.17, ±0.15) m, swivel axis at (-0.19, ±0.15), on the existing printed spacer under the rear end rail. Shim them so all four supports touch.
     Check that the swivel circle (r ≈ 45 mm) clears the battery cradle at y ±0.102. The BOM 4-pack already covers it, so net cost is $0.
   - Keep the front caster at the 11 mm gap and the battery where it is. Do not adopt the 13 mm spacer or the battery move (§1).
   - Fix the stale base text: `CASTER_Y = (-160, 160)` and the "(0, ±160)" casters and the "rollers at all 4 frame corners" line contradict the MJCF.
     Rename the chassis boxes `caster_block_f/b` in the MJCF generator (assembly.py), e.g. to `cblk_*`, so the harness footprint uses the real contacts.
   - LOAD_REQ: add `tcp_push_N=10` with "no tip; tilt ≤ 2°; tip force ≥ 15 N (closed form, high reach, empty basket)". Record the SF 3 waiver:
     114 N × d / 0.98 m ≥ 30 N needs d ≥ 0.26 m, wider than the base. Add `basket_load_kg=4` as a tested condition.
   - Record the drive-torque waiver: the crawl torque SF on the 13 mm threshold, the 6 mm lip and the elevator is 1.24-1.74 with the fallback
     ILIM, not 3. Crossings rely on 0.20-0.25 m/s, square-on, and never stopping on a feature.
2. **fw / elec**
   - Fit the 75 kΩ ILIM fallback now (2.99 A, 1.74 N·m). Harness battery peak with it: 6.1 A (10 A BMS).
   - SAFETY_INTERLOCKS: no base motion when z_arm > 0.45 and reach > 0.05; the BNO085 tilt guard in §7; keep 0.10 m/s outside the travel pose and
     the 0.4 m/s² ramps. DRIVE_STALL stays, but it is not a tip protection.
3. **sw (Nav2 / perception / mission)**
   - Velocity limits as in §7.
   - Asymmetric footprint from rev1, still valid: stowed spine to y = -0.407. Corner casters do not change the outline.
   - Door paths offset +0.10 m toward the mast side. Elevator entry square-on.
   - **Scan gating on IMU pitch** (§6).
   - Grasp sequence: set the lift height with the arm retracted, extend, grasp, lift off ≤ 30 mm, retract, then drive. Never lower onto a board
     with the arm out unless the tilt guard is armed.
4. **sim/harness owner**
   - Adopt the FIT0185 curve, people removal, compliant tyres, world-fixed pushes and the traction gate from `dyn_scenarios.py`.
   - Fix the support-geom regex so `caster_block_*` boxes are not counted (or take the rename above).
   - Zero `push_N` when a scenario's script ends: a stale external force is applied forever otherwise (I hit this in my own snag/board runs and fixed it).
5. **CAD integration**: regenerate `autocart.xml` with the corner casters and the ELBOW forearm. This study used text-patched variants (`dyn.py variant cc+elbow0+soft`).

## guidance_resolution

| guide item | what I did |
|---|---|
| HIGH: two rear corner casters | **Done and simulated** as variant `cc` (closed form + 14-variant matrix + 2 full brake/push sets + terrain + crawl sweep + self-inflicted set). Confirmed: tip 15.8 N, no free tilt, basket load now stabilises. Found one side effect: elevator at 30° hangs a rear caster, so square entry is mandatory. Recommended, at $0. |
| HIGH: interlocks against self-tipping | **Done**: 3 scenario families (snag fwd/rev, lift down onto a board, lift up under a board) × {no guard, DRIVE_STALL watchdog, tilt guard} × 4 variants. Result: the drive interlock (z > 0.45 AND reach > 0.05 → no base motion) is supported. The lift interlocks proposed by the guide (reach ≤ 50 mm, lower current) **do not work** in sim, so they are replaced by the BNO085 2° tilt guard, which caps all cases ≤ 3.2°. In-place-turning ban kept. |
| HIGH: drive torque margin, fit ILIM fallback | **Done**: crawl torque sweep (ILIM 0.6-4.4 N·m) → SF table per feature (§5b). Stock SF 0.84-1.18, fallback 1.24-1.74; μ 0.5 is traction-limited. Recommend fitting the fallback now, plus the spec waiver. Not upsizing wheels. |
| HIGH: rerun with basket 2/4 kg, ELBOW 0/180°, corner casters | **Done**: all combinations in closed form; sim matrix of 14 variants; full brake + push sets on cc + elbow 0° with 0 and 4 kg. The basket makes the stock base worse (7.2 N) and the corner-caster base better (18.0 N). |
| MEDIUM: 13 mm front gap + battery aft | **Simulated and rejected**: the battery move costs 7 % of the back-tip force (10 N step tilt 4.0° vs 1.4°), and the 13 mm gap increases the nod angle. Compliant tyres show the 11 mm gap no longer unloads a wheel on the threshold. Keeping the stock gap and battery is also simpler. |
| MEDIUM: lidar pitch during stops | **Done**: pitch probe in every run; floor-hit distances in §6. The robot has an IMU, so I recommend gating on measured pitch (> 0.8° → drop scans + 0.3 s) instead of on commanded events. |
| MEDIUM: reword terrain verdict, traction gate, tyre compliance | **Done**: compliant tyres (+1.4 mm sink), a traction-based gate (< 20 % normal load), torque SF per feature, and the verdict stated as P/S cells with the torque SF. The 0.30 s airborne gate is dropped. |
| MEDIUM: spec reconciliation | **Change request** (I do not own spec.py): stale caster/roller text, LOAD_REQ tcp_push entry with the SF waiver, basket load, drive-torque waiver. Also found and reported the `caster_block` footprint bug. |
| LOW: people keep-out | Kept, explicitly demoted to a courtesy in §7. |
| LOW: locked-gearbox stop | Kept as a bound. It is the reason for 0.10 m/s outside travel. A bench coast-down (base tests T0/T2) should replace it. Not changing the design on it. |
| Critique 6: precision | Addressed by compliance, the traction gate, the crawl sweep, and closed-form numbers as the design values (sim for confirmation). Still ESTIMATE: motor ke, stepper derating, board/snag stiffness. |
| Critique 7: model one decision behind | ELBOW added as a variant. The generated MJCF still lacks it; change request to CAD. |

## Reproduce

```bash
rsync -az --exclude .venv --exclude out --exclude videos sim gpu-4090:autocart/proj/
ssh gpu-4090; source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart && cd ~/autocart/proj/sim
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu; V=~/autocart/runs/dynamics/r2/v
python reports/dynamics_study/dyn.py variant --variant cc+elbow0+soft --out $V/cc+elbow0+soft.xml   # options: base cc basketN elbow0|180 gapN battaftN soft
DYN_ROBOT=$V/cc+elbow0+soft.xml python reports/dynamics_study/dyn.py analytic --out an.json
DYN_ROBOT=$V/cc+elbow0+soft.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets var,self,terrain2,terrain2_stock,demand,tausweep,brake,push --out out/
# the exact batches used: data/r2/batch6.sh (final) and batch3.sh (variant matrix); summaries: data/r2/*_sum.py -> *_summary.json
```

Data: `sim/reports/dynamics_study/data/r2/` (results JSON per set and variant, `analytic/`, `*_summary.json`, two variant MJCFs).
Videos (`sim/videos/`):
- `dyn2_psh_step_high_reach_180__base_basket4kg_TIPS.mp4` (stock base, 4 kg basket, 10 N push: tips over)
- `dyn2_psh_step_high_reach_180__cornercasters_elbow0_basket4kg.mp4` (same push with corner casters: 0.7°)
- `dyn2_self_snag_fwd_high_reach__base_no_guard.mp4` (jacked to 13°)
- `dyn2_self_snag_fwd_high_reach__cornercasters_{no,tilt}_guard.mp4`
- `dyn2_self_lift_down_onto_board__{no,tilt}_guard.mp4`
- `dyn2_ter_threshold13_yaw0_v0.25_ilim1.74_soft.mp4`
- `dyn2_ter_elev_enter_yaw30__cornercasters_STUCK.mp4`

rev1 videos `dyn_*.mp4` are still valid for the stock base on rigid tyres.

Limitations:
- Snag and board stiffness (1500/800 and 3000 N/m) are assumptions. The self-inflicted results bound behaviour over 60 mm of lift travel and 7 s of
  driving; they are not a guarantee for longer motions, which is why the tilt guard latches.
- Locked e-stop = damping bound. The ELBOW forearm is a mass and offset patch (gripper mass 0.12 kg ESTIMATE moved with it), not CAD.
- The turn set and the arm-cycle set were not re-run. Corner casters only widen the footprint; arm motion was insensitive in rev1.
- Motor ke and stepper derating are ESTIMATES (motors.json).

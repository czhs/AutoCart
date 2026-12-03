# Simplify: the bottom frame / base (proposal rev 2, 2026-11-23: adds UNLOAD)

**Scope.** Everything below and on the deck plane (z 110): V-slot frame, spine, brackets, T-nuts, drive mounts, hubs,
casters, slide-out battery, electronics tray, laptop clips, lidar stand, and the **basket** (now an unload surface too).

**Inputs.** SO-ARM100 is the only end effector (`spec.ELBOW_FALLBACK_DROPPED`), the build must be modular, the BOM is frozen
at $494.87. Design of record: `cad/src/base.py` rev H2, `cad/out/base_report.json`, `cad/out/decision_base.md`,
`cad/so100/B_final/geometry.md`. **Nothing outside `cad/out/simplify/` was edited.**

**New evidence (this folder).**

| File | What it does |
|---|---|
| `bottom_frame_reach.py` → `bottom_frame_reach.json` (floors 200-220), `bottom_frame_reach_{230,240}.json`, `reach_*.log` | SO-100 IK (vendor URDF via `robot_b.py`, read-only) with the stage reach r as a free variable at z_arm 300; mesh-point clearance against the real stage parts, mast, carriage, tray, laptop and a **hollow** bin (floor + 3 mm walls). Basket-floor coverage per floor height |
| `bottom_frame_reach_extra.py` → `bottom_frame_reach_extra{230,240}.json` | The x 300 column the main grid skipped + a retry of every failed cell with 14 seeds and tilts to 45° |
| `bottom_frame_reach.py table` → `bottom_frame_reach_table.json`, `bottom_frame_reach_table340.json` | Table place: TCP at table top + 25, 100-250 mm in from the edge, top 720 / 760, edge at x 420 (shelf-style dock) and x 340 (base tucked under the table top); z_arm free 300-960, stage kept above the top when tucked; worst SO-100 joint torque and max item at SF 3 |
| `bottom_frame_sketch.py` (v2, `TRAY_FLOOR=230`) → `bottom_frame_sketch.json`, `bottom_frame_B2_{iso,top,rear_iso}.png` | Option B CAD sketch on top of `base.py`: cross rail R, cradle saddle, raised tray + 2 trestles. Interference check, battery slide-out sweep, mass/CG delta, tip scaling, lidar arc |

---

## 1. Short answer

1. **The basket must change, whatever else we do.** With the SO-100 on the stage deck, the lowest point the TCP can reach
   at the lowest lift (z_arm 300) is **z ≈ 225** (straight down; 175 at z_arm 250, 125 at z_arm 200 — the lift cannot go
   there). Grasping a 50 mm item on today's bin floor (z 114) needs TCP z 139: **86 mm out of reach, 0 % of the floor.**
   `geometry.md` §8 already says it: "Nothing below the basket rim can ever be reached." So today the robot can *drop into*
   the bin but can never *pick out of* it. No frame simplification fixes that; only a higher basket floor (base) or a lower
   shoulder (arm/lift topic) does.
2. **Base fix: a raised open tray** (floor top **z 230**, 40 mm fence, rim z 270) on **two identical printed trestles**
   that bolt into rail top slots. Coverage of the floor (50 mm item, grasp at mid height, top-down or ≤ 45° tilt):
   **100 % (30 of 30 cells)** at floor 230, against 24 % / 56 % / 76 % at floors 200 / 210 / 220 (section 3).
   It also **deletes the drawer** (sled, T-key, detent, stop tab, interlock, bench gate), the owned bin, the funnel lip and
   the divider, and frees **18.5° of lidar arc** (clear 300.4° → **318.9°**: the tray underside is above the 185 mm scan
   plane, only the two trestle webs block it).
3. **Frame: option B (one cross rail instead of the spine) still wins.** 8 → 5 extrusions, 16 → 10 brackets, 14 → 11 STLs,
   ~140 → ~123 fasteners, ~1.3 h less hands-on, $0, every simulated contact point unchanged.
4. **Table place is mechanically possible with the current base** if the robot tucks its +X side under the table top (the
   base is ≤ z 270 there): straight-down place 100-250 mm in from the edge, SF 3.0-3.2 at 200 mm and 2.4 at 250 mm with a
   0.25 kg item. Docked shelf-style (edge at x 420) it reaches 250 mm but only at SF 1.75 (section 6).
5. **The two real costs, both flagged for software / the arm topic:**
   - **Item height over the outboard band.** The stage's free-hanging cable loop sags to **z 299 over the tray at r 240**
     (y −160 ± 9, + 25 mm swing). Items standing in the band y −185..−135 must be ≤ ~44 mm tall while the stage is out at
     z_arm 300; taller items go to the inboard band (y ≥ −130: ≤ 110 mm under the carrier) or lie down. Software can do
     this; a loop re-route (arm topic) removes it.
   - **Tip margin:** option B + tray is 0.39 kg lighter low in the base: rear-edge tip force 17.7 → **17.08 N** (MuJoCo
     20.5 → ~19.8 N). Still ≥ ~17 N, but with no margin left for more base mass cuts. M1 must re-run.

**Recommendation: option B + raised tray (section 8).**

---

## 2. The base today (rev H2): what each piece is for

| Piece(s) | Job | Simulated / required? | Verdict |
|---|---|---|---|
| 2× 2040 × 380 side rails, 2× 2020 × 310 end rails, 6 brackets | Rectangle; carries motors, casters, clips, mast foot (left rail top), lidar stand (front rail) | geometry of every sim | **Keep** |
| Members A, B (2020 × 190), 2040 × 204 cross-member, mast stub 2020 × 53, **10 brackets, 2 root plates** | Hang the battery cradle, tray studs S3/S4, mast cheek | no | **Replace with one cross rail R** |
| `tray_support_bracket` | Carries stud S4 | no | **Delete** (S4 → R) |
| FIT0185 + motor bracket **L and R (2 STLs)** + Pololu hub + 90 mm wheel | Drive | elevator, T0 | Keep; **one STL** (L = R rotated 180° about Z) |
| Front catch caster + `caster_block_F` (11 mm lift) | Stops a forward nod (forward tip margin 41 mm without it) | dynamics | **Keep** |
| 2 rear corner casters + `corner_caster_block_L/R` | Rear edge of the support polygon (tip ≥ 17 N) | elevator rev B, M1 | **Keep unchanged** (moving them re-opens the elevator set) |
| Battery + 5 h cradle, slides out rearward under the rear rail (3 mm headroom) | Removable battery, low CG | elevator (18 mm cradle exception) | Keep; re-hang on R |
| Electronics tray on 4 studs + nylocs | Electronics module | — | Keep; S3/S4 move (tray holes move with them) |
| 4 laptop clips (2 STLs), strap, foam | Laptop | — | Keep |
| Lidar stand (L-foot on the front rail) + foam | Scan plane 185 mm | lidar arc | Keep |
| **Drawer** (sled 4.5 h, T-key, detent ridges, stop tab) + owned bin + divider + funnel lip | Pull-out hand unloading; drop target | basket sim | **Replace with the raised tray** (section 3) |

**Slide-out battery: keep.** It is a team feature and already built into the sims; making it strap-in-from-above would
need the electronics tray to move. Under option B it passes under R exactly as it passes under the rear rail (swept in
20 mm steps: **no hits, 3.0 mm headroom**).

---

## 3. The basket: why it must change and what replaces it

### 3.1 Reach-in coverage by floor height (`bottom_frame_reach*.json`)

Grid: item centres 25 mm in from every wall (a 50 mm item), x 110-300 × y −175..−55 (6 × 5 = 30 cells; the main run's
5 × 5 plus the x 300 column). z_arm 300, stage r free 0-339, approach straight down first, then 15/30/45° tilts.
Pass = SO-100 links ≥ 3 mm from the stage, mast, carriage, tray, laptop and fence, ≥ 2 mm from the tray floor.

| Basket | Floor top z | Rim z | Floor coverage | Notes |
|---|---|---|---|---|
| **Today**: owned bin on the drawer | 114 | 204 | **0 %** | lowest TCP 225 at z_arm 300: 86 mm short everywhere |
| Raised tray | 200 | 240 | 24 % (5 × 5 grid, no retry) | at the edge of the workspace |
| Raised tray | 210 | 250 | 56 % (5 × 5, no retry) | |
| Raised tray | 220 | 260 | 76 % (5 × 5, no retry) | misses cluster under the spine and at the inboard end |
| **Raised tray (proposed)** | **230** | **270** | **100 % (30/30)** | 2 cells (x 110, y −115 / −85: inboard end, under the spine) pass only on the retry, at 30° / 15° tilt with the jaw tips 2.2-2.4 mm over the floor; x 300 column all pass (r 95-238) |
| Raised tray | 240 | 280 | 100 % (30/30) | 1 cell (150, −85) on the retry |

- Typical solution: stage r ≈ x − 60..x − 110 (TCP 30-200 mm ahead of the pan axis), **straight down** in the outboard rows
  (y −175, −145) and **30° tilt** under the spine (y −115, −85); the closest parts are the SO-100's own deck and the stage
  belt (1-3.5 mm over the 3 mm limit), not the tray.
- "Lift out" is easier than the grasp (the TCP rises toward the shoulder), so every grasp cell can also lift its item clear
  of the rim.
- **Placing** into the tray replaces **dropping**: the arm can now reach the floor, so items are set down instead of falling
  from TCP z 339. The verified drop chains (`paths_b.py`, release line y −160) and the printed funnel lip become obsolete;
  new place-in-tray chains are software.
- Floor 230 vs 240: 240 gains coverage but costs 10 mm more item height under the stage (next section) and raises the 4 kg
  payload CG further. **230 is the knee.**

### 3.2 What the raised tray costs

| Item | Value (floor 230) | How it is handled |
|---|---|---|
| Stage cable loop over the tray (`robot_b.bus_lead_points`, z_arm 300) | lowest **z 299** at r 240, y −157..−160 (r 180: 371, r 300: 317, r 330: 336) | Items standing in y −185..−135 ≤ ~44 mm (loop − 25 swing − floor) **while the stage is out at z_arm 300**; taller items placed at y ≥ −130 (under the carrier, bottom z 352: ≤ 110 mm) or lying down. Software rule, or arm topic re-routes the loop above the spine |
| Carrier / deck over the tray | carrier bottom z 352 (y −120..−60), deck z ≥ 386 | items ≤ 110 mm there |
| Payload CG | 4 kg load CG ~100 mm higher than in the bin | static push-tip unchanged (depends on horizontal CG); braking pitch and elevator re-run with 4 kg in the tray |
| Retention | 40 mm fence instead of a 90 mm bin | tall items placed lying or against the inboard fence; `base_sim_basket.py` re-run with the tray (0 lost in 300 orders today). If it loses items: a 60 mm fence (re-run coverage near the walls) |
| Stowed SO-100 | lowest point z 421 at r 0-150 | > 150 mm over the rim |
| Lidar | tray underside z 227, scan plane 185 | **gain**: blocked sector −78.9..−39.1° (bin) → −78.2..−56.9° (trestle webs); clear 300.4 → 318.9° |
| Hand unloading | open tray at z 230-270 on the +X side | easier than the drawer; no pull-out, no detent |

### 3.3 Design (sketched in `bottom_frame_sketch.py` v2, `TRAY_FLOOR=230`; renders `bottom_frame_B2_*.png`)

- **Tray** (1 STL, PETG): inside 240 × 170 (x 85..325, y −200..−30), 3 mm floor, 2.4 mm fence 40 mm tall all round; the
  two long fences are the beams that carry the 160 mm overhang past the right rail (4 kg × 3 g at 80 mm ≈ 9.4 N·m over two
  2.4 × 43 mm walls ≈ 6 MPa, SF > 8). Bbox 245 × 175 × 43 (fits the A1). ≈ 0.24 kg, **~5.5 h**.
- **Trestle** (1 STL, printed twice, PETG): an I-beam along Y, y −196..−34: 20 × 8 foot, 6 mm web with two windows, 20 × 8
  top flange. Feet bolt with 2 M5 into rail **top** slots; the tray screws down with 2 M3 into nut pockets per trestle.
  0.077 kg, bbox 20 × 162 × 117, **~1.8 h each**.
  - Outboard trestle at x 165 on the right side-rail top slot (the slot the drawer key used: no "keep empty" rule now).
  - Inboard trestle at x 100: option A on member A's top slot; option B across R (y −110) and the rear end rail (y −180)
    top slots. One STL with a long slotted foot covers both.
- Sketch checks (`bottom_frame_sketch.json`): no interference of the tray or trestles with any base part (the tray's +Y
  fence, outer face y −27.6, passes ~70 mm over laptop clip RR, which starts at y −27.5); the bin, sled, tab and divider are gone.

**Variants not taken.** (1) Cut the owned bin down to 45 mm and stand it on a printed/ply platform: saves ~2 h of print but
adds a platform part and a saw step. (2) One tray with integral legs: ~10 h single print, over the 6 h-per-part rule.
(3) Keep the drawer under a raised tray: nothing left for it to do.

---

## 4. Frame options

All counts are base-only (the tray electronics internals, mast, arm and head are the same in every option). Hours are
ESTIMATES: print hours from `base_report.json` print_list (scaled by part mass for new parts), hands-on hours from the
20-step `assembly_sequence`. Every option includes the raised tray, because the unload requirement forces it.

| | **A. Keep frame (rev H2) + tray** | **B. One cross rail + tray** *(recommended)* | **C. Plywood chassis plate + tray** |
|---|---|---|---|
| Extrusion pieces / cuts | 8 / ~7 | **5 / 5** | **0** |
| Cast corner brackets | 16 (4 spare) | **10** (10 spare) | 0 |
| M5 T-nuts (incl. spares) | ~53 | **~37** | **0** (through-bolts + nylocs) |
| Fasteners in the assembly sequence | ~142 | **~123** | ~100 |
| Unique printed base STLs | 14 | **11** | ~11 (mostly new designs) |
| Printed parts installed | 18 | **15** | ~16 |
| Print hours (with spares) | ~40.7 | **~38.2** | ~35 |
| Hands-on mechanical build | ~6.3 h | **~5.0 h** | ~6.5-7 h (plate making ~3 h) |
| Extra purchase | $0 | **$0** (R = bar 4, freed by the elbow drop) | ~$20-35 (1/2" × 2' × 4' birch ply) |
| Base mass Δ | −0.10 kg | **−0.40 kg** | ~−0.7 kg |
| Rear-edge tip force (17.7 N today) | ~17.6 N | **~17.1 N** | ~16.7 N (**below ~17**) |
| Basket floor coverage (unload) | 100 % (floor 230) | 100 % | 100 % |
| Lidar clear arc | 318.9° | 318.9° | 318.9° |
| Interfaces that change | basket only | basket; tray stud holes S3/S4 | mast foot + brace, motor, caster, lidar mounts, all hole patterns |
| CAD work | ~0.5 day (tray) | **~1 day** | ~3 days + mast CR |
| Sims to re-run (section 7) | basket, elevator/M1 (payload height), coverage | as A + base mass | everything |

### A. Keep the frame (rev H2), swap drawer + bin for the raised tray

Plus the mandatory elbow clean-up: delete tray J12 (XT30 "GRIP-PWR" for gripper/elbow servos) and its pocket once ELEC
confirms the 5 V servo rail feeds only the head pan; drop the "elbow sweep vs bin" warnings in assembly steps 1 and 16.
The inboard trestle bolts to member A's top slot. **Verdict:** works, least CAD, but keeps the spine overhead (4 extrusion
pieces, 10 brackets, 2 root plates and a support bracket that exist only to hold other parts).

### B. One cross rail R + raised tray (recommended)

1. **Spine → one cross rail.** R = 2020 × 310 at y −120..−100, z 90..110 (x −155..155), from bar 4 of the 2020 4-pack, which
   the elbow module no longer cuts. 4 cast brackets (both faces of R at each side rail). R's top face contains the old
   mast-stub top face exactly, so the mast cheek bolt (−129.5, −110) still drops into a top slot: **mast interface unchanged**.
   Loads: mast bottom-stop fault 317 N → ~145 N per left bracket (SF > 6); R bending ~11 MPa (SF > 10).
2. **Cradle hangs on R** by a saddle (walls on both R faces, 4 M5 up into R's bottom slot at x ±85, ±99, outboard of the
   battery path). Battery stays at y −82..12 (CG unchanged), slides out under R with 3.0 mm headroom (sweep: no hits).
   Cantilever 75 mm: ~70 N per bolt at 3 g + 3 g (the front caster saddle carries 146 N per bolt at SF 6.8).
3. **Tray studs:** S3 → a post on the cradle's left wall (−78.5, −35); S4 → R's top slot at **(0, −110)** (the first sketch
   put it at (29, −110), inside connector J3: moved). The electronics tray's two holes move with them.
4. **One motor-bracket STL:** the left drive is the right drive rotated 180° about Z (what a real, un-mirrored FIT0185 is);
   the left motor body sits 4.9 mm forward instead of rearward, nothing is near it. 2 + 1 spare instead of 2 + 2.
5. **Raised tray** on two trestles (inboard trestle across R and the rear rail).

Sketch findings to carry into the real CAD (`bottom_frame_sketch.json`):
- the sketch cradle has no strap slot in its front wall (862 mm³ "hit" with the strap path): keep rev H2's low strap slot;
- the cradle saddle's bbox overlaps the gearmotor STEP bboxes (bbox-only check on vendor models): run the exact check in
  `base.py`;
- stud S3'/S4' "hit" the electronics tray only because the tray's holes are still at the old positions.

### C. Radical: one 12 mm plywood chassis plate, no extrusion frame

L-shaped plate, top at z 110 (every module above keeps its height), casters on printed spacer blocks, motors on taller
hanger brackets, cradle on 4 through-bolts, trestles bolted through the plate. **Gains:** 0 extrusions, 0 brackets,
0 T-nuts, no "pre-load T-nuts before closing the rectangle" trap, ~−40 fasteners. **Costs:** the mast foot (9.5 N·m static,
28 N·m at 3 g) must be re-designed into ply (pull-through SF ~2-3 against the required 3: mast CR); motor-bracket lever
+28 mm; wheel alignment depends on hand-drilled holes; ~0.7 kg less low mass puts tip force **below ~17 N** unless ballasted;
~$20-35; every base sim re-runs before anything is printed. **Verdict:** fewest parts, not the most painless path in a
1-week build.

(The rev 1 option "B + rear plywood deck over tray and bin" is withdrawn: the basket no longer sits on the deck plane.)

---

## 5. Modularity (option B)

| Module | Joins the base by | Standalone check before merging |
|---|---|---|
| **Chassis:** frame + R + motors + wheels + 3 casters and blocks | — | square (diagonals ≤ 1 mm); wheels spin by hand; caster swivel circles clear; 11 mm catch-wheel lift |
| **Battery:** cradle + EP1210 + J1 lead | 4 M5 up into R; J1 (XT60) | slide-out path on the bare chassis; 3 swaps < 2 min |
| **Electronics tray** (bench-built) | 4 studs + nylocs; J1, J2/J3, motor screw terminals; mast harness at the bulkhead | bench power-up into J1 (existing step 11); then T0/T2 drive on the ballasted chassis |
| **Unload tray:** 2 trestles + tray | 4 M5 (trestle feet) | load 4 kg + a 3 g hand-bounce; pick-test from 9 floor points with the SO-100 module on the bench stage (same r/z table) |
| **Laptop clips + laptop** | 8 M5 | drop-in / strap; 20-min thermal |
| **Lidar stand + lidar** | 4 M5; USB to the laptop | FWD mark; clear arc ≥ 315° |
| **Mast** (other team) | angles on the left rail top, cheek on R (same face as the stub), brace foot | unchanged |

The base drives (T0, T2) with only chassis + battery + tray electronics fitted. No base module needs firmware: the drawer
interlock (`drawer_closed_while_arm_moves`) is deleted with the drawer.

---

## 6. Table and shelf place (what the base contributes)

`bottom_frame_reach_table*.json`: TCP at table top + 25 (50 mm item set down), y −110, straight down (tilt 0° solved every
case), first feasible pose (not torque-optimised, so the SF are lower bounds), 0.25 kg item, 12 V STS3215 at 0.85 hot.

| Dock | Table top | 100 mm in | 150 | 200 | 250 |
|---|---|---|---|---|---|
| shelf-style, edge x 420 | 720 | SF 4.8 | 3.1 | 2.3 | **1.75** |
| shelf-style, edge x 420 | 760 | 4.0 | 2.8 | 2.0 | **1.75** |
| **tucked**, edge x 340 | 720 | 4.4 | 4.6 | 3.0 | 2.4 |
| **tucked**, edge x 340 | 760 | 5.0 | 4.7 | 3.2 | 2.4 |

- **Mechanically possible in every case**, with ≥ 6.5 mm link clearance; z_arm 620-840.
- **Tucked dock**: the base's +X side (tray to x 327, z ≤ 270; wheels x ≤ 195) slides under a 0.72-0.76 m table top, so the
  table edge can sit 12 mm outside the tray. The stage (spine/nose to x 397, carrier/deck to x 413) must be **above** the
  top before the approach: z_arm ≥ top − 42 (software rule; enforced in the study). Table legs and aprons are a docking-site
  question (software).
- **Shelf boards:** placing onto a board is the pick in reverse (verified 26/26 + 30/30 chains, depth ≤ 150, `geometry.md`);
  the base does not change it. Shelf docking stays at x 420 because the shelf has boards below the reach.
- Item caps for deep places (> 150 mm) belong in `loads.md`/arm topic: at 250 mm the max item at SF 3 is 0.13-0.14 kg
  tucked, 0.02 kg shelf-style.

---

## 7. Hard requirements: do they hold, and how to re-verify (option B + tray)

| Requirement | Touched? | Re-verify | Effort |
|---|---|---|---|
| Elevator crossing, 10° skew at 0.30 m/s | contacts, ground clearance (cradle 18 mm), battery position identical; base −0.40 kg; 4 kg payload CG +100 mm | re-run `base_sim_elev_lowcrd.py run --set recheck,seq` (168) and the 11.0 V low-voltage set (168) with the new base mass/CG **and the 4 kg tray load at z ~260**. Pass = 168/168, ILIM < 1 s | 2 automated runs |
| Push-tip margin (rear corner casters, ≥ ~17 N) | mass only: 17.7 → ~17.1 N (closed form, `tip_scaling_rear_edge`) | gate **M1** (MuJoCo so100 tip, high shelf) with the new base: expect ~19.8 N (20.5 today) | 1 sim case |
| Lidar plane clear (287-309°) | **improves** to 318.9° | `base.py` `lidar_clear_arc` with the trestles | 0 (automatic) |
| Arm reaches low (z_arm 300) and high (800) shelf | no | none | 0 |
| Arm reaches the basket | **changed: now reaches the floor** (30/30 cells, box model) instead of only dropping from above | port `bottom_frame_reach.py` cells into `arm_so100.py` verify (real-mesh VTK clearance) + new place-in-tray and pick-from-tray chains in `paths_b.py` | 0.5 day |
| Stage reach r 0-339 | no; tray rim 270 is below the carrier (352) and the loop (≥ 299) | `paths_b.py` with the tray box and an item-height rule (section 3.2) | in the run above |
| Cable length across every joint | no base joint; left motor leads ±10 mm | check the left motor lead reaches J2's tie points | 5 min |
| Item drop into / retention in the basket | drop → place; 40 mm fence | `base_sim_basket.py` with the tray (bin fixed, fence 40, items placed): 300 orders, target 0 lost | 1 automated run |
| Battery removal | passes under R like under the rear rail | `base.py` `mechanisms.battery_removal` (sketch sweep: no hits, 3.0 mm) | 0 |
| Ground clearance ≥ 30 (18 mm cradle exception) | unchanged | — | 0 |
| Static SF ≥ 3 | new load paths: R + brackets (> 6), cradle saddle (≥ 10), trestle feet, tray fences (> 8) | add rows to `base.py` robustness | in the CAD pass |

---

## 8. Recommendation

**Do option B with the raised tray at floor z 230.**
- It is the only basket that makes unloading mechanically possible (30/30 floor cells at floor 230; today 0 %).
- It removes the parts that only hold other parts (spine, root plates, support bracket) and the whole drawer mechanism.
- It merges the L/R motor brackets, keeps every simulated contact point, and costs $0 and about a day of `base.py` CAD.

**Order of work**
1. CAD in `base.py`: R + 4 brackets; cradle saddle (keep the strap slot) + S3 post; S4 → (0, −110); electronics-tray holes;
   L motor = rotated R; tray + trestle (1 STL each); delete sled, tab, divider, bin, funnel lip, J12 + pocket.
2. `base.py` re-run: interferences (exact, incl. vendor motors), printability, battery path, lidar arc, stability.
3. Sims: elevator 168 + 168 and M1 with the new base and the 4 kg tray load; basket sim with the tray; place/pick-in-tray
   chains on real meshes.
4. `spec`: delete `SAFETY_INTERLOCKS.drawer_closed_while_arm_moves`, `SO100_DROP*`; add `TRAY = dict(floor_z=230, rim_z=270,
   x=(85, 325), y=(-200, -30))` and the item-height rule; bench gates: drop the drawer pull, add the 9-point tray pick test.

**Cross-topic flags**
1. **Arm platform / cable loop:** the free-hanging stage loop sags to z 299 over the tray at r 240. Routing it above the
   spine (or a short rolling loop on the spine top) removes the 44 mm item-height band. Any arm-platform option that moves
   the SO-100 shoulder changes the tray floor height: **floor = lowest straight-down TCP − 25 + ~30 mm margin** (here
   225 − 25 + 30 = 230). `arm_platform`'s `bin_cover.py` runs the same question for its mounts; settle one number together.
2. **Tip stacking:** B + tray costs ~3.5 % of tip force (17.1 N). Run M1 once on the combined design of all topics.
3. **Bar 4:** option B is $0 only if the 2020 × 500 bar 4 is still uncut (else one 2020 × 500, ~$8-15, team purchase).

![Option B + raised tray, iso](bottom_frame_B2_iso.png)
![Option B + raised tray, top](bottom_frame_B2_top.png)
![Option B + raised tray, rear iso](bottom_frame_B2_rear_iso.png)

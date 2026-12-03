# Simplify: the arm platform (proposal rev 2, 2026-11-23, now including UNLOAD)

**Scope.** Everything between the lift carriage and the SO-100 base:
- the stage bracket on the carriage;
- the telescoping stage (500 mm 2020 spine, V-wheel carrier, GT2 belt, NEMA 17, home switch, stops, end cap, nose, 330 mm cable service loop);
- the deck, the universal carrier (`carrier_u`), the stow rest with the SO100_STOWED switch, and the Waveshare adapter mount.

**Context.**
- The SO-ARM100 is the only end effector (`spec.ELBOW_FALLBACK_DROPPED`).
- The build must be modular, and the BOM is frozen.
- New "ideally" capability: **unload**. The arm must be able to re-grasp an item anywhere on the basket floor, lift it out, and place it on a table (top 0.72-0.76 m, 100-250 mm in from the edge) or a shelf board.
- The user said "just make it mechanically possible". Finding the item is software (wrist camera), and no dividers are needed.

**What changed in this revision.** Rev 1 recommended a fixed mount at today's height (option C below). The unload requirement overturns that recommendation and adds a new one (option D).

**Nothing in `cad/src`, `cad/so100`, `plan/`, `elec/`, `fw/` or `sw/` was edited.** The new evidence comes from box-model studies in this folder. They reuse `cad/so100/B_final/robot_b.py` read-only (its FK, vendor meshes, torque model and stage part boxes), patching it in memory only.

| Script | What it answers | Results |
|---|---|---|
| `envelope_study.py` | How deep below its own base the SO-100 can reach top-down, and the static SF there | `envelope_results.json`, `envelope_run.log` |
| `unload_reach_study.py` | The engine: hollow bin (3 mm walls, floor top z 117, funnel lip), platform boxes per option, grasp IK + straight lift-out + clearance + SF | — |
| `bin_cover.py` | Basket-floor coverage map per option | `bin_cover_results*.json`, `bin_cover_run*.log` |
| `table_place.py` | Table place: how far the table edge may stay out from the robot | `table_place_results.json`, `table_place_run*.log` |
| `shelf_pick_check.py` | Shelf pick/place: the largest shelf-face x the robot can dock at | `shelf_pick_run.log` |
| `fixed_mount_study.py` (rev 1) | Full pick → basket chains for option C | `fixed_mount_results.json` |

**Pass rules and SF basis** (the same as `paths_b.py` / `loads.md`):
- links ≥ 5 mm from robot and platform boxes, and ≥ 3 mm from the bin walls, floor and lip;
- static SF on 2.29 N·m with 0.25 kg at the TCP and arm mass ×1.2.

## 1. Short answer

1. **No platform that keeps the SO-100 base at z_arm + 132 can unload the basket. That covers today's stage and rev 1's option C.**
   - The SO-100 reaches at most **207 mm below its base bottom** top-down (`envelope_study`: 200 mm at k 80, 205 at k 100, 207 at k 120-160).
   - At the lift's bottom stop (z_arm 300; the mast's carriage lands at 290), the base bottom is at 432. So the TCP cannot get below z ≈ 225.
   - The bin floor is at z 117:
     - a 50 mm item needs the TCP at 147;
     - even a 120 mm can held 20 mm below its top needs 217, which is 8 mm out of reach.
   - Coverage maps: **C 0/30, A 0/30** (the A grid was not run because the depth limit already rules it out).
2. **The stage cannot be fixed cheaply.**
   - The deck sits on the carrier, the carrier wraps the spine, and the lift cannot go lower.
   - A stage lowered about 100 mm (new bracket) would reach the right depth. But its spine would then run the full length of the bin 60-80 mm above the rim, on the arm's own pan line (y −110).
   - A 5-DOF arm cannot reach a point directly under a bar that lies in its own vertical plane. That leaves a hole down the middle of the bin, and the carrier would pass 8 mm over the lip. Rejected.
3. **A fixed mount can do it, because the SO-100 base height is no longer tied to the carrier.** Two placements were tested:
   - **Base low on the spine line** (pan (190, −110), base at z_arm + 40): **5/30**. The base and spine sit over half the bin, and no arm reaches under its own base.
   - **Base low *beside* the bin, facing it (option D):**
     - pan (205, −10), base bottom at z_arm + 10, base turned so pan 0 faces −Y (into the bin);
     - **26/30 inner cells, 22 of them at SF ≥ 3, worst SF 2.55**;
     - the shelf (both boards) and tables are reachable with SF ≥ 3.
4. **The cost of D compared with the stage:**
   - **Closed-front furniture.** To place 100 mm in from an edge at SF 3, the edge must be at x ≤ 265-295 in the robot frame. The bin's outer wall is at x 328 and the side rail at x 200. So the bin and side rail must roll *under* the table top or shelf board.
   - Ordinary tables (legs at the corners) and the team's demo shelf (open below the low board, board bottom z 332, bin top 219) allow this.
   - A closed-front cabinet or counter does not. There D can place only ~30-50 mm in from the edge at SF 3 (~70-90 mm at SF 2.5). The stage places 175 mm in from the edge of a closed front at SF 3.

**Recommendation: D, a fixed low mount beside the bin, with no stage.**
- It is the only tested option that makes unloading mechanically possible.
- It is also the simplest: 3 printed parts (~9 h), ~13 screws, no adjustments, no moving cable, no second stepper axis.
- If the team decides unloading is *not* wanted after all, use C. If closed-front counters matter more than unloading, use B (section 6).

## 2. Numbers behind the short answer

### 2.1 SO-100 reach-down envelope (`envelope_run.log`)

Static SF at 0.25 kg, arm mass ×1.2. "--" means no clear IK. dz is the depth of the TCP below the base bottom, k the horizontal distance from the pan axis.

**Top-down:**

| dz \ k | 60 | 80 | 100 | 120 | 140 | 160 | 180 | 200 | 220 | 260 |
|---|---|---|---|---|---|---|---|---|---|---|
| 60 | 9.3 | 7.4 | 5.7 | 4.4 | 3.6 | 3.0 | 2.6 | 2.3 | 2.0 | 1.6 |
| 140 | 5.3 | 5.1 | 4.2 | 3.5 | 3.0 | 2.6 | 2.3 | 2.1 | 1.9 | 1.6 |
| 180 | 5.5 | 5.1 | 4.2 | 3.5 | 3.0 | 2.6 | 2.3 | 2.1 | 1.9 | -- |
| 220 | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- |

Rules of thumb:
- **The working ring for a 0.25 kg item at SF 3 is k ≈ 60-150 mm from the pan axis, at up to ~205 mm below the base.**
- A 30° lean-back grasp brings k down to 40 mm. That is how the near row is reached.
- Below k ~40-60, the arm cannot reach under its own base.

### 2.2 Basket-floor coverage

Setup:
- bin x 85..325, y −200..−30, floor z 117;
- 50 mm item, TCP 20 mm under its top;
- lift straight up until the item bottom is 10 mm over the 219 lip;
- top-down, or tilted 30° / 50° in the arm plane;
- lift at its bottom stop, z_arm 300.

Legend:
- **T**: top-down, SF ≥ 3; **t**: top-down, SF < 3;
- **A**: tilted, SF ≥ 3; **a**: tilted, SF < 3;
- **--**: not reachable.

The inner grid is the 6 × 5 block x 120..290, y −65..−165 (item centres ≥ 35 mm from the walls). The outer row and column are the 20 mm "against the wall" ring.

**C (today's height, pan 190, −110): 0/30. A (stage, base at +132): 0/30 by the depth limit in §2.1.**

**D-on-spine (pan 190, −110, base at z_arm + 40): 5/30.** The base, riser and spine cover x 120..230.

**D (recommended), pan (205, −10), base bottom z_arm + 10, pan 0 facing −Y: 26/30 inner (22 at SF ≥ 3, worst 2.55); wall ring 6/26.**
```
   y\x   105  120  154  188  222  256  290  305
    -50   --   --    A   --   --    A   --   --
    -65   --    T    T    A    A    T    T   --
    -90   --    T    T    T    T    T    T   --
   -115    t    T    T    T    T    T    T   --
   -140   --    a    A    T    T    A    a   --
   -165   --   --    t   --   --    t   --   --
   -180   --   --    a    t    t   --   --   --
```

Two other D variants were tried and did worse:

| Variant | Inner cells | At SF ≥ 3 | Worst SF |
|---|---|---|---|
| pan y −10, base at z_arm + 40 | 24/30 | 18 | 2.43 |
| pan y +10, base at z_arm + 40 | 24/30 | 14 | 2.39 |

A lower base helps the near and far rows.

**What "mechanically possible" still leaves for software in D:**
- **4 far-row cells** (x 120 / 188 / 222 / 290 at y −165) are 155-165 mm out at the bottom of the reach. These items are lifted fine, but the grasp is blocked by the jaw against the −Y wall and lip.
  - The arm reaches every cell next to them (x 154 / 256 on the same row, and all of row −140).
  - So a **closed-gripper nudge of 20-30 mm toward the robot** (+Y) brings any such item into a T or A cell. Pushing needs far less torque than lifting.
- **Items touching a wall** (the ring): the gripper body cannot get beside the wall. The same nudge applies: push the item 15-20 mm off the wall, then grasp.
- **Heavy items in the "t"/"a" cells** (SF 2.55-3 at 0.25 kg): lift them directly if ≤ ~0.2 kg, otherwise nudge first.
- These are software rules on a geometry that physically allows them. No slots or dividers are needed.

### 2.3 Table place (`table_place_run*.log`)

The table says how far out the table edge may stay. "Edge x" is the table edge position in the robot frame: side rail x 200, bin wall x 328. **Edge x ≥ 338 means a closed-front cabinet or counter works.** A smaller number means the bin and base must roll under the table top. Each cell gives SF 3 / SF 2.5.

| Option | Item | 100 in | 175 in | 250 in |
|---|---|---|---|---|
| A/B stage (pan up to 380) | 50 mm | **440** / 480 | **345** / 365 | 270 / 290 |
| A/B stage (pan up to 380) | 120 mm | **460** / 500 | **385** / 425 | **310** / 350 |
| C (pan 190) | 50 mm | 250 / 290 | 155 / 175 | 80 / 100 |
| C (pan 190) | 120 mm | 270 / 310 | 195 / 235 | 120 / 160 |
| **D (pan 205)** | 50 mm | 265 / 305 | 190 / 210 | 115 / 135 |
| **D (pan 205)** | 120 mm | 285 / 325 | 210 / 250 | 135 / 175 |

Notes:
- The results are the same for T 720 and T 760: the lift absorbs the height.
- The lift runs the platform above the table top (z_arm ≥ T − 60 for A; base above the top for D). Only the base and bin (z ≤ 219) pass under the top, and they stay below a 110 mm apron band.

**Reading the D row:**
- To place 100 mm in from the edge, the robot rolls in until the table edge is at x ~265, which puts the bin ~60 mm under the table top.
- To place 250 mm in, the edge goes to x ~115-135, which puts the side rail ~70-85 mm under the top.
- Tables with legs only at the corners allow both. Nav2 must treat the table as a top, not a wall (the lidar at 185 mm sees only the legs). That is software.

### 2.4 Shelf pick / place (`shelf_pick_run.log`)

A 120 mm can, TCP at board + 100. The table gives the largest shelf-face x, at SF ≥ 3.

| Option | Depth 100, both boards | Depth 150, both boards | Lift for the 850 board |
|---|---|---|---|
| A (stage at 380) | 470 | 420 | z_arm 838 |
| C | 280 | 230 | z_arm 838 |
| **D** | **295** | **245** | **z_arm 922-960** (base 932-970; Z_ARM_MAX 960) |

What this means for D:
- **D docks with the shelf face at x 245 for 150-deep items.** This is C's rev 1 docking (face 230) moved +15 mm, because the pan moved +15 mm.
- The bin (x ≤ 328, top 219) sits under the 350 board (bottom 332). That works on the demo shelf (`spec.SHELF`: open below the low board). It does not work on a cabinet with a closed kick plate.
- At the high board, SF 3 with the 30° lean needs the base 120 mm over the board (z_arm 960, at the soft limit). The rev 1 top-down chain geometry (base 932 → z_arm 922) holds SF 3.09 at k 140. **Re-run the real chains (section 5) before trusting the high board at z_arm 960.**

## 3. The options

### A. Keep the stage as is (remove only the elbow-only features)

The design is unchanged from rev 1: `carrier_u` with dead C-pocket, ledges and bridge notch; the 11.5 h deck; the rest + SO100_STOWED lever; the 5 mm TPU nose; the 330 mm free service loop. J16 and J5 go away.

- **Unload:** **not possible.** 0/30 basket-floor cells; the base is 80 mm too high.
- **Table / shelf:** best of all options. Closed fronts work up to 175 mm in at SF 3.
- **Printed:** 15 parts, ~34.6 h.
- **Bought/owned on the platform:** ~20 items.
- **Screws:** ~39.
- **Adjustments:** 6 (2 eccentrics, belt tension, home trip, stage drag BT-2b, lever overtravel).
- **Build:** ~8 h, plus the stage firmware axis.
- **GPIOs:** STEP_ARM, DIR_ARM, the stage home switch, and SO100_STOWED on ladder B.
- **Re-verify:** none.

### B. Keep the stage, SO-100-only clean-up

- A new SO-100-only carrier (5.5 h, no supports) and a flat 8 mm deck (4.5 h) on 4 vertical M5.
- No rest and no SO100_STOWED: the laptop reads the 6 absolute encoders instead.
- No TPU nose.
- The panel shrinks to J12S (12 V) + J17 (USB).

Numbers:
- **Printed:** 12 parts, ~21.5 h. **Screws:** ~33. **Adjustments:** 5. **Build:** ~7 h. **GPIOs:** the stage keeps STEP/DIR/home.
- **Unload:** not possible, for the same reason as A.
- **Re-verify:** `paths_b.py` (30 chains) with the new deck box, and the stow sweep without the rest (~2 h of compute).

### C. Fixed mount at today's height (rev 1's recommendation)

- The spine is cut to ~320 mm and a printed riser puts the base at z_arm + 132, pan (190, −110).
- Dock with the face at 230. A 210 mm base back-out with the item held.
- **One drop zone** (x 270-290).
- Evidence: 16/16 pick → drop chains (`fixed_mount_results.json`).
- **Printed:** 3 / ~10.5 h. **Screws:** ~13. **Adjustments:** 0. **Build:** ~2 h. Frees STEP/DIR/home/STOWED.
- **Unload:** not possible: 0/30, base too high.
- **Correction to rev 1.** Rev 1 said the turn radius falls to ~320 mm. That is wrong: the **bin corner (328, −206) sets it at ~387 mm** (stage today: ~416). The bin's x 328 overhang also requires the shelf or table to be open below ~z 330. The base topic flagged this; it holds for C and D alike.

### D. Fixed LOW mount beside the bin (recommended)

**Hardware, from the carriage outward:**
1. **Arm bracket (new, printed, ~6 h est.).**
   - It bolts on the frozen carriage interface: 4× M5 on 40 × 120 at y −130 / −90.
   - It holds a 2020 spine with its axis at **y −10** (a +100 mm jog toward +Y) and its top at **z_arm − 0**. The spine sits at z_arm − 18..+2, inside the carriage's own ±60 mm bolt span, so the bracket carries the load in shear rather than as a tall lever.
   - It replaces `stage_bracket` + `motor_plate`.
2. **Spine.** The owned 500 mm 2020, cut to ~350 mm (x −120..231). Hacksaw and square; the offcut is a spare.
3. **Base plate.** Printed PETG, 8 mm, ~2.5 h, on the spine top with 2× M5 + T-nuts and a lip that hooks the spine end.
   - The SO-100 bolts on with its own 4× M4 countersunk bolts into side-entry nuts (the deck's hole pattern, reused).
   - The base is turned **90°** so pan 0 faces −Y, into the bin. Base bottom at **z_arm + 10**; pan axis at (205, −10). The base footprint is x 150..260, y −46..+60.
4. **Strike pad** (TPU 3 mm, VHB) on the plate's −Y edge, under the wrist strike zone. This is spec `SO100_ESTOP` mitigation (4), kept.
5. **Waveshare adapter.** VHB + 1 tie on the plate's +Y overhang. 12 V and USB run **fixed** along the spine with ties. No moving loop.

**Kinematics:**
- URDF fixed joint carriage → so100_base: pan axis (205, −10), base bottom z_arm + 10, rpy (0, 0, 0) (rotated −90° from today's +π/2).
- Joint ranges cover: −Y into the bin = pan 0; +X to the shelf/table = pan +90° (limit ±115°).

**Lift heights:**

| Task | z_arm | Base bottom |
|---|---|---|
| Low shelf / basket | 300-432 | — |
| High shelf | 922 | 932, same as today |

All of these are inside 300..960.

**Mission and gripper changes:**
- **Unload** becomes possible: lift to 300, pan to −Y, grasp anywhere per §2.2, lift out.
- **Basket drop becomes basket place.** Since the arm reaches the floor, it lowers an item onto any free cell (software picks the cell) instead of dropping it at x 270. This removes rev 1's single-drop-zone risk and the 6-item pile test.
- **Docking:**
  - shelf face at ~245 (same arm-relative geometry as C);
  - table edge at x ≤ 265 (100 in) down to ~115 (250 in), with the bin and side rail rolling under the top;
  - the stage moves of today's chain become short straight base moves on odometry, as in rev 1 C (look from ~150 mm further out, drive in, back out with the item held).

**Numbers:**

| | D |
|---|---|
| Printed | **3 parts, ~9 h** (bracket ~6, plate ~2.5, pad 0.3); largest part ~6 h |
| Bought/owned on the platform | spine offcut, adapter, SO-100 bolts |
| Screws | **~13** (4 M5 carriage, 3 M5 spine-to-bracket, 2 M5 plate, 4 M4 base) |
| Adjustments | **0** |
| Build | **~2.5 h** (cut and square the spine 0.5, bracket + spine 0.5, plate + SO-100 0.5, cables 0.5, bench check 0.5) |
| Removed | NEMA 17, pulley, idler, belt, 4 V-wheels + 4 axle stacks + 2 eccentrics, 2 axle strips, home switch, stowed switch, 2 P-clips, moving loop, TMC2209 #2 axis |
| Electrical | frees **STEP_ARM, DIR_ARM**, the stage home input and SO100_STOWED; the arm module is **one 12 V lead (J12S) + one USB** |
| Firmware | deletes the arm axis; the ESP32 sees only the lift. The mission gains "drive in / back out N mm" (the dock primitive needs it anyway) |
| Mass | ≈ −0.7 kg (stage hardware gone) |
| CG | the stowed arm moves from (41, −110) to (205, −10): robot CG about +11 mm x, +7 mm y |
| Footprint | max x = bin 328 (unchanged); turn radius ~387 mm (bin corner) against ~416 today |
| Lidar plane | the lowest platform part is the spine at z ≥ 282 (z_arm 300), so the 185 mm plane is unchanged |
| Laptop | top z 137; it must stay **closed** (lid down), because the base sits over its rear-right corner region at z ≥ 310 |

**Risks, honestly:**
1. **Closed-front furniture.** With a closed kick plate below the board, D places only ~30-50 mm in from the edge (SF 3), ~70-90 mm (SF 2.5).
   - Tables and the demo shelf are fine.
   - Co-design fix, owned by the bottom-frame topic: if the bin moved inboard so its outer wall is at x ≤ 200, the robot could dock against a closed front at edge x ~210 and place ~185 mm in. That move needs a coverage re-run with the bin's new position, because the arm stays where it is.
2. **Carriage torsion.** The arm now sits 100 mm off the carriage centre line in y. Statically that is ~0.75 N·m about X (the arm's 0.76 kg), and ~2.5 N·m with a 0.25 kg item at full reach toward −Y. The moment about Y drops compared with the stage (no 339 mm stage lever). Run the mast's T8 carriage gate with the dummy load offset 100 mm in y (it already uses a 700 mm bar with 1.75 kg).
3. **High board at SF 3 with the 30° lean** wants z_arm 960, the soft limit. The rev 1 top-down geometry at z_arm 922 should hold, but confirm it on real meshes.
4. **Box model only.** Meshes are real; obstacles are boxes; the jaw is closed in the model, so open jaws are wider. Treat 3-5 mm clearances as "check on CAD".

## 4. Side-by-side

| | A keep | B stage, SO-100 only | C fixed, today's height | **D fixed, low, beside the bin** |
|---|---|---|---|---|
| **Basket-floor unload (50 mm item)** | **0/30** | **0/30** | **0/30** | **26/30** (22 at SF ≥ 3; the other 4 + wall items via a 20 mm nudge) |
| 120 mm can from the floor | no (8 mm short) | no | no | yes |
| Basket in (pick → bin) | 3 drop points | 3 drop points | 1 drop zone | place on any reachable cell |
| Table place, open below (100 / 250 in, SF 3) | yes / yes | yes / yes | yes / yes (roll under) | yes / yes (roll under) |
| Closed-front place at SF 3 | 175 mm in | 175 mm in | ~10-30 mm in | ~30-50 mm in |
| Shelf face (150-deep item, SF 3) | 420 | 420 | 230 | 245 |
| Printed parts / hours | 15 / 34.6 | 12 / 21.5 | 3 / 10.5 | **3 / ~9** |
| Screws | ~39 | ~33 | ~13 | **~13** |
| Adjustments | 6 | 5 | 0 | **0** |
| Platform build | ~8 h | ~7 h | ~2 h | **~2.5 h** |
| Platform GPIOs | STEP, DIR, home, STOWED | STEP, DIR, home | 0 | **0** |
| Moving cable loop | 330 mm | 330 mm | none | **none** |
| Turn radius | ~416 | ~416 | ~387 | ~387 |
| New design work | none | carrier + deck | riser | **bracket (jog) + plate** |

## 5. What must be re-verified for D, and how

| Requirement | Today's evidence | Re-check for D | Effort |
|---|---|---|---|
| Arm reaches the low (z_arm 0.30 eq.) and high (0.80 eq.) shelf | `paths_b.py` 30/30 | Box model done (§2.4). Port `fixed_mount_study.chain()` to the D mount (pan (205, −10), yaw, base at z_arm + 10, face 245) and run it in `arm_so100.py` verify on real meshes, plus `loads_tol.py` | 0.5 day |
| Basket in: place an item from the shelf into the bin | drop chains | New "place" chains: shelf → pan −Y → lower onto a free cell. Item clearance vs rim, lip and plate | in the same run |
| **Unload: bin → table / shelf** | — (new) | Box model done (§2.2, §2.3). Add 4-6 full chains (grasp at T/A cells, lift-out, swing, drive-in, place 100 / 250 in) to the same run | in the same run |
| Stow pose (drive) | rest + lever | `fixed_mount_study.stow_search` with the D mount: folded over the bin, links inside x ≤ 260, ≥ 8 mm from everything; e-stop fold onto the strike pad (spec SO100_ESTOP) | 1 h |
| Push-tip ≥ ~17 N (rear corner casters) | `dynamics.md` closed form + MuJoCo M1 | Re-run `robot_b.stability` + M1 with −0.7 kg and the arm at (205, −10). The back (y −170) edge should **improve**: CG moves +7 mm y. The right edge (R wheel to R corner caster) loses ~11 mm, so check it. Run once on the combined base + arm + head design, not per topic | 1-2 h |
| Elevator crossing (10° skew, 0.30 m/s) | `elevator.md` 736/736 | Re-run the recipe set with the new mass and CG. The footprint shrinks from ~416 to ~387 | 1-2 h compute |
| Lidar plane clear (287-309°) | base stand at 185 mm | No platform part below z 282, so it is unchanged. When docked under a table or board, confirm the lidar still sees the table legs and shelf uprights | 15 min |
| Stage reach r ≤ 339 | — | No longer a requirement (replaced by base moves). Team sign-off | — |
| Cable length across every joint | stage loop + SO-100 clips | No stage loop. SO-100 and wrist-camera joint clips unchanged; check the base-pan cable with the base turned 90° | 10 min |
| Servo SF | `loads.md` | Box model: 0.25 kg at SF ≥ 3 for 22/30 bin cells, shelf, table 100 in. The rest at ≥ 2.5 (≤ ~0.2 kg, or nudge) | done here |
| Docking | sim CR-SO100-SIM2 (open) | Dock primitive to face ~245 (shelf); table approach that lets the bin roll under the top (costmap treats tables as tops) | in the dock work |
| Carriage | T8 gate | T8 with the dummy load offset +100 mm in y | +5 min on the bench |

## 6. Recommendation

**Build D.** Settle it on Day 0 with three cheap checks before printing anything:
1. **Furniture check (10 min).** Push the base by hand under the demo shelf's low board and under a venue table. The bin (x ≤ 328, z ≤ 219) and the side rail must pass under. If the target venue has closed-front counters for the place task, decide between D (place ~30-50 mm in) and the bin-inboard co-design with the base owner.
2. **Arm-on-the-bench reach check (20 min).** Clamp the bare SO-100 on a box so its base bottom sits 193 mm above a tray floor; that is D at the bottom stop: 310 − 117. Teleop it to the 6 × 5 grid and to the far-row cells with a 50 mm block.
3. **Carriage T8 gate** with the offset load.

**If all pass:**
- print the bracket and plate (~8.5 h) and cut the spine;
- park the NEMA 17, V-wheels, belt and TMC2209 #2 as spares;
- skip the carrier, deck, rest, nose, end cap, belt clamps, switch blocks and loop anchor (~24 h of printing never started).

**Fall-backs:**
- **Unloading dropped, closed fronts unimportant:** C (rev 1), 16/16 chains already run.
- **Closed-front place more important than unloading:** B, all deletions from today's design.
- **Do not build A.** `carrier_u` and the elbow panel exist only for the dropped elbow module, and the SO100_STOWED lever duplicates six absolute encoders.

**Modularity under D.** The arm platform is one bench-testable unit: bracket + spine + plate + SO-100 + adapter. It meets the robot at:
- **4× M5** on the frozen 40 × 120 carriage gauge;
- **one 12 V lead (J12S, F7 10 A)**;
- **one USB** (hub port 1).

The ESP32 has no arm axis, so with the arm unplugged it sees only the lift. On Day 1 the arm can run its bin, shelf and table chains on a scrap plate (base 193 mm above a tray floor), before the mast exists.

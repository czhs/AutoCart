# Simplification summary: arm platform, camera head, bottom frame

**Context**
- The SO-ARM100 is the only end effector. The elbow module is dropped.
- New capability: UNLOAD, meaning pick items back out of the basket and place them on tables and shelves.
- The mechanical bar is only "reaching in is possible". Finding items is software, using the wrist camera.

**Key finding**
- The SO-100 can reach at most ~207 mm below its own base. Today the base sits at z_arm + 132, so at the lift's bottom stop the gripper cannot go below z ~225.
- The bin floor is at z ~114-117, so 0 of 30 basket-floor cells can be reached today.
- Two ways to fix it: lower the arm or raise the basket. Do one, not both.

Details: arm_platform.md, camera_head.md and bottom_frame.md in cad/out/simplify/.

---

## 1. Arm platform (lift carriage to SO-100 base)

**Current:** a telescoping stage on the lift carriage.
- 500 mm 2020 spine, V-wheel carrier, GT2 belt, NEMA17, home switch, 330 mm moving cable loop.
- On top: carrier_u, an 11.5 h deck, the stow rest with the SO100_STOWED lever, and a TPU nose.
- Cannot unload: 0/30 basket-floor cells.

**Recommended: option D, a fixed low mount beside the bin, facing it.**
- A new printed bracket bolts to the existing carriage pattern (4x M5).
- It holds the owned 2020 spine, cut to ~350 mm, with a 100 mm sideways jog.
- An 8 mm printed plate on the spine carries the SO-100, turned 90 deg to face the bin, with its base bottom at z_arm + 10.
- No stage.

| | Before | After |
|---|---|---|
| Printed parts | 15 (~34.6 h) | 3 (~9 h) |
| Screws | ~39 | ~13 |
| Adjustments | 6 | 0 |
| Platform GPIOs | 4 | 0 (frees STEP_ARM, DIR_ARM, home, SO100_STOWED and TMC2209 #2) |
| Moving cable loop | 330 mm | none |
| Build | ~8 h + stage firmware axis | ~2.5 h, firmware axis deleted |
| Module interface | panel | 12 V lead (J12S) + USB (arm + wrist camera) |

**Cost:** $0. The NEMA17, V-wheels, belt and TMC2209 become spares.

**Unload:**
- 26/30 basket-floor cells for a 50 mm item, 22 of them at safety factor >= 3.
- The other 4 cells need a 20-30 mm software nudge first.
- Items are placed into the bin instead of dropped, so any free cell can be used.

**Table and shelf:**
- The bin rolls under the table top.
- To place 100 mm in from the table edge, the edge must be at x <= 265-285. To place 250 mm in, at x <= 115-135.
- Shelf: dock with the face at x 245 (295 for 100-deep items). Both boards are reachable.

**Re-verify (~1-1.5 days, mostly compute):**
- Chains on real meshes: shelf pick, shelf to bin, bin to table, bin to shelf (0.5 day).
- Stow and e-stop fold (1 h).
- Push-tip M1 with -0.7 kg (1-2 h).
- Elevator crossing set, footprint ~416 -> ~387 mm (1-2 h).
- Base pan cable and wrist-camera USB with the base turned 90 deg.
- Carriage gate T8 with the 100 mm offset load.
- Docking costmap, with tables treated as tops.
- Lidar: no change, the lowest platform part is at z 282.

**Capability lost:**
- Stage reach r 0-339. This needs team sign-off.
- Closed-front counters and cabinets: items can be placed only ~30-50 mm in from the edge. Open tables and the open demo shelf are fine.
- High shelf: the 30 deg lean grasp needs z_arm 960, the soft limit. The top-down grasp at z_arm 922 should hold.

**Main new risk:** the bracket is a 100 mm sideways PETG cantilever carrying ~2.5 N*m when loaded. Print it with the layers parallel to the load. A spare costs another 6 h of printing.

**Fable verdict: ADOPT D.**
- It is the only option that both unloads and removes the hardest sub-assembly.
- Settle two number mismatches before cutting the spine: bin floor z 114 or 117, and lift bottom stop z_arm 290 or 300. Neither changes the verdict.
- If a few cells disappoint on the real robot, drop a 20-30 mm foam or ply false floor into the bin. It needs no CAD.

---

## 2. Camera head

**Current (rev3.5):**
- C270 on a SER0044 pan servo, CR-H1 drum, metal+TPU yaw stop.
- J6 harness, GPIO16/34, DFR1015 5 V buck with F4/F6, a pan firmware axis and the G-PAN gate.
- ~44 items, 19.6 h of printing, 0.342 kg, 11 assembly steps.
- Pan is only ever used at 0, where it adds ~9 mm of error per 0.5 deg.
- No head angle sees the basket floor.

**Recommended: option C, a fixed head on one printed part.**
- Keeps the same mast pad, the same 2x M5 and the same keyed portrait saddle.
- Deletes the servo, J6, 2 GPIOs, the 5 V servo branch, the pan firmware axis and G-PAN.
- The head module is just a USB into the laptop and 2 bolts.

| | Before | After |
|---|---|---|
| Items | ~44 | 13 |
| Printing | 19.6 h (2 PETG + 3 TPU) | 8.7 h (1 PETG) |
| Mass at mast top | 0.342 kg | ~0.18 kg |
| Assembly steps | 11 | 3 |

**Cost:** $0. The SER0044 and DFR1015 become spares.

**Unload:**
- The head sees the table edge and the place spots (0.72-0.76 m high, 100-250 mm in from the edge) with >= 8.6 deg margin.
- Basket items are found by the wrist camera, which becomes required for unloading.

**Re-verify (~0.5 day):**
- Before printing, re-run camera_head_unload_view.py at the D dock faces 245/295, with the arm at pan (205, -10). Expect about -45 deg.
- Elevator crossing variant and push-tip sweep with the lighter head.
- T5 becomes a 1-minute hand shove.
- Day-0 photo of the demo table from the park pose.

**Capability lost:**
- A missed tag costs 2-6 s of base creep instead of ~1 s of panning.
- No forward driving view. Nothing uses it.

**Fable verdict: ADOPT C, with two changes.**
1. Verify the tilt at the D dock distances. The current check covers only faces 420 and 230.
2. Make the tilt cheap to change: either a separate ~1 h saddle bolted to the tower, or 2-3 indexed holes for -40/-45/-50 deg. Otherwise a wrong angle costs an 8.7 h reprint.

---

## 3. Bottom frame (incl. basket)

**Current (rev H2):**
- 2040/2020 V-slot rectangle plus a 4-piece spine.
- FIT0185 drives, a front catch caster and rear corner casters.
- Slide-out battery, electronics tray, laptop clips, lidar stand at 185 mm.
- The owned bin sits on a pull-out drawer.
- Totals: 8 extrusions, 16 brackets, 49 T-nuts, ~140 fasteners, 17 printed parts (36.7 h), ~6.3 h hands-on.
- Lidar clear arc 300.4 deg. Rear tip force 17.7 N.

**The proposal recommended option B:** one cross rail plus a raised open tray with its floor at z 230.
- Gets to 5 extrusions, 10 brackets, ~123 fasteners, 38.2 h of printing and ~5.0 h hands-on.
- $0, but ~1 day of CAD.
- Tip force drops to 17.08 N, against a ~17 N line: no margin left.
- The tray's 30/30 coverage depends on the stage choosing r per cell.

**Recommended (Fable): keep rev H2 and the owned bin; do only the clean-up.**
- With arm D, the owned bin is already reachable.
- The raised tray would clash with D's low spine (tray rim z 270, spine and base at z 300-310).
- The 90 mm bin walls hold items better than a 40 mm fence.

**Changes:**
- Mandatory: delete J12 XT30 and its pocket, and the elbow warnings.
- Optional: if the drawer parts (sled, detent, stop tab, interlock) are not printed yet, skip them and fix the bin in place.

**Cost:** $0, about 1-2 h of CAD clean-up.

**Re-verify:**
- base.py interferences after the clean-up.
- M1 and the elevator set, run once on the combined design (see below).
- Lidar: no change.

**Capability lost:** none. Without the drawer, emptying by hand means lifting the bin out.

**Fable verdict: KEEP CURRENT.**
- B saves only 1.3 h of hands-on time. It costs a day of CAD, more print hours and full re-verification, and leaves zero tip margin.
- Plywood (option C) is rejected because it reopens the mast foot.
- The raised tray (option A) is kept only as the arm fallback.

---

## Combined recommendation

1. **Day 0 (~1 h):**
   - Push the base under the demo shelf and a venue table.
   - Clamp the SO-100 with its base 193 mm above a tray floor and teleop it to the grid.
   - Run carriage gate T8 with the 100 mm offset load.
2. **If all three pass:**
   - Build arm D.
   - Keep frame H2 and the owned bin, with the elbow clean-up only.
   - Re-run the head view check at faces 245/295, then print the fixed head with an adjustable saddle.
3. **Run M1 and the elevator set once on the combined design:** about -0.7 kg from the arm and -0.16 kg from the head.
4. **If T8 fails:** use the cleaned-up stage (arm option B) plus the raised tray on the unchanged H2 (frame option A), with the head at -40 deg.

**Net effect if everything passes:**
- About 40 fewer parts and ~37 h less printing.
- Removed: one stepper axis and its TMC2209, the belt, the moving cable loop, the pan servo and the 5 V servo branch.
- 6 GPIOs freed.
- Each module bolts on with about one connector.

## Decisions for the user

1. Drop the stage reach requirement (r 0-339)? Arm D needs this.
2. Accept that items can be placed only ~30-50 mm in on closed-front counters and cabinets? Open tables and shelves are fine. If not, use the fallback: stage plus raised tray.
3. The wrist camera becomes required for unloading. That means a second USB on the arm module, plus wrist-camera software (driver, hand-eye calibration, detector), the largest new work item. Is the software team OK with that?
4. Fixed head: accept that a missed tag costs 2-6 s instead of ~1 s?
5. Skip the drawer and fix the bin in place, if the drawer parts are not printed yet?
6. Confirm bar 4 is still uncut. Only the fallback needs it.
7. Settle two numbers before cutting: bin floor z 114 or 117, and lift bottom stop z_arm 290 or 300.
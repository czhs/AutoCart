# AutoCart final cross-check: two swappable end-effector modules (2026-11-23, SO-100 close-out)

**Team decision.** The end effector is a **swappable module** on the telescoping-stage carrier. The **SO-ARM100 (team-owned, 12 V STS3215) is the default** (`END_EFFECTOR = "so100"`). The **REV5.1 elbow + forearm + SER0044 gripper module is the fallback** (`END_EFFECTOR = "elbow"`) and stays designed, ordered, buildable and tested. Both modules bolt to the same universal carrier and share the stage, cables and module connector. One switch selects the module: `sw/tools/switch_module.sh so100|elbow`.

**Scope of this pass.** It applies the clear change requests from `sim/reports/so100.md` rev A (CR-SO100-SIM1..7) and `cad/out/integration_report_v5.md` (CR 1-8), re-runs what they touch, and maps every requirement to evidence for **both modules**. The 2026-11-22 elbow-only cross-check is kept in session scratch (`.../scratchpad/crosscheck_2026-11-22.md`). Its evidence is carried into §3 wherever nothing changed.

**Verdict words.**
- **PASS**: shown by a CAD check, a simulation, a datasheet calculation or a passing test in this repo.
- **NEEDS BENCH TEST**: the model says yes, but only hardware can show it. Each one is a gate in `plan/build_plan.md`.
- **FAIL**: not met by the current design.
- **WAIVED**: below target, but accepted with a stated mitigation.

Pre-pass copies of every edited file: `.../scratchpad/pre_so100_closeout.tgz` (session scratch; it does not survive a reboot).

---

## 0. Bottom line

**The elbow module (fallback) is complete.**
- It has 0 CAD clashes on the shared parts (integration v5 §2) and still passes all 88 mechanism scenarios in MuJoCo (`sim/reports/so100.md` §8, within 1 % of `mech_final.json`).
- The real ROS stack completed **30/30** orders with it (cross-check 2026-11-22).
- Nothing in this pass changed its parts, its software path or its numbers.

**The SO-100 module (default) is mechanically sound after this pass, but it cannot complete an order yet.** This pass fixed three of the four SO-100 blockers the simulation found:
1. **Grasp aim.** The jaws close along CAD Y (along the shelf face). The chain now aims the open-gap centre (12 mm toward −Y), and the item rule now applies to the width w.
2. **Servo margin on the basket drop.** The drop legs were redesigned and re-verified:
   - 30/30 design chains on the integrated CAD and 300/300 runtime chains are collision-free;
   - at 0.25 kg the worst-joint SF is now **3.27-3.43 static and 2.88 dynamic** (it was 2.51 / 1.80). The governing joint is now elbow_flex at the grasp; shoulder_lift is at 3.66-3.70 / 3.00.
3. **Release timeout.** A blocked open now counts as a release, so the order no longer aborts there.

**The fourth blocker is not fixed: docking.** Nav2 parks 64-77 mm too far from the shelf, and no docking manoeuvre exists. Until one does, the shipped SO-100 stack completes **0 orders** in simulation.

### Remaining FAILs

| # | Module | FAIL | Owner / when | If not closed |
|---|---|---|---|---|
| F1 | SO-100 | **Docking.** There is no dock / undock primitive (CR-SO100-SIM2). The shelf-face standoff must be within −10..+5 mm of 420 mm, but Nav2 parks 64-77 mm wide, and re-running Nav2 lands in the same place. Leaving a 420 mm park, RPP aborted "collision ahead" in 3/10 orders. Spec `SO100_DOCK_PRIMITIVE_REQUIRED`. | Base/electronics lead (base motion) + Software/head lead (mission), Days 3-4. Gate: 10 parks per shelf, face in band ≥ 9/10 within 2 docks. | Day-5 module gate → elbow |
| F2 | SO-100 | **End-to-end ≥ 90 % not shown.** The last e2e (before this pass's fixes) reached 5/10 orders, 22/30 items and 0 basket losses, with a harness docking stand-in. The e2e was **not re-run** after the aim and drop fixes. | sim owner, after F1 lands in sw; robot Day 6 | elbow (30/30) |
| F3 | SO-100 | **Power-off / e-stop: the arm does not hold** (CR-SO100-SIM4). From any pose off the rest it folds (gripper up to 3.5 m/s into the deck at 0.05 N·m back-drive) and the limp gripper releases the item. An item carried over the stage can fall off the robot. Seated on its rest, it stays put. Mitigations in this pass: a TPU strike pad on the deck front edge, a day-0 back-drive measurement and a spotter rule. | Arm lead (pad, day-0 measurement) | It stays FAIL if the day-0 back-drive is < 0.3 N·m. At ≥ 0.3 N·m the arm sags 28-54 mm and stops: WAIVED |
| F4 | both | **Videos are stale** (they predate the modules). This is deferred by team instruction. The v5 still renders per module are current. | — | — |

**Closed since 2026-11-22.**
- Old FAIL 1, the head yaw stop: fixed by head rev3.5 (CR-MECH1, metal M5 striker with a TPU sleeve). Pan sweep ±120 has 0 clashes and ≥ 41.5 mm clearance (integration v5 §2.3).
- Old FAIL 2, the stage bracket vs the pwr loop: mast rev3f moves it to the one umbilical. The nearest cable-to-module gap is now 3.5 mm (target ≥ 3).

### Waived (below SF 3 static / 2 dynamic, accepted with mitigation)

**Unchanged from 2026-11-22 (both modules):**
- Drive crawl torque on sills: SF 1.0-1.4.
- Drive gearbox at ILIM: SF 1.28-1.4.
- Arm belt: SF 2.0, or 1.55 at the BT-2b gate (W-A1).
- TCP push: SF 3 on 10 N is not reachable.
- Unpowered holds rely on the bench T1 test.

**New:**
- **SO-100 elbow_flex (grasp pose) at 11 V hot with ×1.2 arm mass and 0.25 kg: static SF 2.97** (1 % short; dynamic 2.65). Nominal is 3.27-3.43. The day-0 gates cover it: G1 weighs the arm and G6 is a direct 3× hold at 11.0 V.
- **Tip gate M1, SO-100 with ×1.2 mass: 14.0-14.3 N in the forward + shelf-side diagonal**, against the 15 N target (integration v5 CR 2).
  - Nominal mass gives ≥ 18.9 N in integration v5, and the sim gives ≥ 20.5 N including a 1° floor slope.
  - The firmware 2° tilt guard trips at 10.5-11.7 N in that direction, before the tip.
  - G1 weighing settles whether the ×1.2 mass is real.
- **Forward push (both modules): the base rocks 2° at about 8.8 N** onto the 11 mm front catch caster. "≤ 2° under 10 N" holds in the other 7 directions. The waiver is reworded in spec `LOAD_REQ_WAIVER_FORWARD` (integration v5 CR 3).

---

## 1. What this pass changed (all re-run; see §4)

| # | Source | Change | Files |
|---|---|---|---|
| C1 | sim CR-SO100-SIM1 | **Grasp aim and jaw axis.** The descend puts the TCP `GAP_AIM_MM` = 12 mm toward CAD −Y of the item, so the open gap is centred on it. The mission's −5 mm `lateral_aim` is removed. **Item rule:** width w (along the shelf face) is the jaw axis, 25-60 mm (venue ≤ 50); depth d is 25-60 mm. Before, the limit was d ≤ 60 with w ≤ 100. `along_jaw` / `across` keep their names in the consumers, but their meaning is corrected in the comments, the generator mapping and the tests. | `sw/.../autocart_so100/chains.py`, `so100_mission.py`, `mission.yaml`, `sw/constants.yaml`, `sw/tools/gen_constants.py` (mapping + assert), tests |
| C2 | integration v5 CR 1, sim CR-SO100-SIM3 | **Drop legs redesigned.** L4-L6 now run with the TCP ≤ 80 mm ahead of the pan axis (r_c = x_drop − 121, capped at r 150 so the lift may move) on an outboard line y −200. They were 140 mm ahead on y −260. On a high-shelf pick the lift lowers at the old r (a deep item passes the 850 board edge at 6 mm otherwise), then the stage runs out at z 300 (new segment **L3b**, LOWER phase). **Drop points** are x 150 / 210 / 270 (were 150 / 220 / 290); ≤ 271 keeps the 80 mm offset. | `chains.py` (`OFFSET_DROP`, `DROP_Y_OUT`, L3b, `PHASE_SEGS`), `cad/so100/B_final/paths_b.py` (same + `loaded_torques` per chain), `sw/constants.yaml` + mission `drop_x` |
| C3 | sim CR-SO100-SIM7 | **Release.** An OPEN whose jaw stops on the item or the bin wall at ≥ 0.9 rad (`release_ok`) is now SUCCESS at the settle timeout instead of TIMEOUT. In the sim e2e that timeout aborted an order. A normal open is unchanged. | `autocart_so100/driver.py`, new test `test_blocked_open_counts_as_release` |
| C4 | integration v5 CR 4 | **The CAD-generated `autocart_so100.urdf` is no longer overwritten.** `gen_constants.py` rebuilt it from `autocart.urdf` and lost the module visuals; this happened once in this pass and was restored by re-running `assembly.py --ee=so100 robot`. It now patches only the shared joint limits of the CAD file (`patch_cad_urdf_so100`) and keeps `so100_urdf()` as the fallback for a tree without the CAD export. | `sw/tools/gen_constants.py` |
| C5 | integration v5 CR 3, sim CR-SIM3/4 | **spec.py SO-100 CLOSE-OUT block** with these names: `SO100_JAW_AXIS`, `SO100_GAP_AIM_MM`, `SO100_ITEM_W_MM` / `_D_MM`, `SO100_DROP` (+ `SO100_DROP_LINE` outboard −200), `SO100_DOCK_PRIMITIVE_REQUIRED`, `SO100_ESTOP`, `LOAD_REQ_WAIVER_FORWARD`. The item caps 0.25 / 0.05 kg are unchanged and now hold along the whole chain. | `cad/src/spec.py` |
| C6 | venue rule (found in this pass) | **Neighbour spacing on the shelf.** The SO-100 jaws open along the shelf face. With the 12 mm aim, the gripper passed the CAD scene's neighbour box (60 mm from the item line) at 4.1 mm on 10 low-shelf chains, against a 5 mm threshold. **Venue rule:** ≥ 60 mm free gap on both sides of each demo item along the shelf face. The CAD shelf scene neighbour moves to 90 mm from the arm line; the re-check gives 30/30 with ≥ 32.1 mm. | `cad/src/assembly.py` (`shelf_parts` item_box_lower_a) |
| C7 | sim CR-SIM1 docs | **Close-out correction box** at the top of `so100_on_stage.md` and `geometry.md`: jaw axis, drop legs, docking, e-stop. The README envelope line is fixed. | `cad/so100/B_final/*.md`, `autocart_so100/README.md` |
| C8 | regenerated | `verified_chains.json` + FK fixtures (`export_verified.py`). The `verify_chains_cad.py` grid now uses widths 50 / 60 (66 / 100 are outside the rule) and drop x includes 210 / 270. | `autocart_so100/config/`, `test/`, `tools/verify_chains_cad.py` |

### Not applied (owner, reason)

| Source | Request | Why not here | Owner |
|---|---|---|---|
| CR-SO100-SIM2 | Dock / undock primitive (sidestep by two opposite arcs, re-LOOK averaging ≥ 3 tag reads, back out to ≥ 0.49 m before NavigateToPose) | New base-motion feature: it needs a `RobotInterface` arc / sidestep call, the ROS adapter, the mission and e2e validation. It is not a clear edit. This is **FAIL F1** | Base/electronics lead + Software/head lead, Days 3-4 |
| CR-SO100-SIM5 / integration v5 CR 5 | MJCF generator: deck / rest split, gripper pad geoms, bin as floor + walls + lip, SO-100 link collisions, harness robot variant | Sim-model fidelity only: the harness already applies these in memory and the robot does not depend on them. The regenerated MJCF is byte-identical (md5 15b8611b) | integration + sim owner, optional |
| CR-SO100-SIM6 | ESP32 emulator `END_EFFECTOR = so100` mode | Sim-only (the e2e re-used ELBOW_STOWED) | sim owner |
| CR-SO100-SIM7 (clocks) | Driver wall-clock timeouts under sim RTF < 1 | On the robot the wall clock is the right clock; this only affects saturated sim hosts (run the e2e at ≤ 4 stacks) | sim owner |
| integration v5 CR 6 | Module toggle in `autocart-cad.html` | Viewer cosmetics; `cad/out/web_so100/` exists | optional |
| integration v5 CR 7 | MJCF velocity actuators must be fed the setpoint velocity; G4 / G6 should log `Present_Load` on the governing drop pose | Harness note. G4 / G6 are updated in the build plan: log the release pose and L5 | sim owner / Arm lead |
| integration v5 CR 8 | Delete stale v4 renders / STEP | Cleanup; nothing reads them | optional |
| SHEET1 (B_final §7.6) | SO-100 notes in the Build18 sheet | **The BOM is frozen**: the notes live in the build plan instead | — |

---

## 2. BOM ↔ CAD ↔ wiring ↔ firmware / ROS (both modules)

**BOM frozen.**
- `sheet/parts.json` totals **$494.87** (recomputed in this pass).
- It is byte-identical to `parts_FROZEN_2026-11-22.json`.
- No line changed.

`B` = Build18 BOM, `T` = team order (outside Build18), `O` = team stock / owned.

| Item | BOM | SO-100 module (default) | Elbow module (fallback) | Status |
|---|---|---|---|---|
| SO-ARM100 follower + Waveshare bus adapter (A) | O | 6× STS3215 12 V on the deck, `so100_*` joints, `so100_driver` | not fitted | PASS (day-0 ID gate) |
| USB-C 2.0 data cable 2 m | T (~$9, unless in stock) | adapter ↔ laptop via J17 | — | team order |
| SER0044 ×2 (gripper, pan) | B | pan only; #2 is stored with the elbow module | gripper + pan | PASS |
| SER0044 #3 elbow + spare | T | stored (fallback) | elbow joint | keep ordered |
| Wrist webcam 38×38 | B | G-P fallback (not fitted in week 1) | wrist cam | PASS |
| Universal carrier `carrier_u` | printed | deck boss used | C-pocket used | PASS (both modules, integration v5) |
| Module connector panel J12S / J16 / J15 / J17 | B wiring | J12S 12 V (F7 10 A), J15 ladder B (SO100_STOWED), J17 USB | J16 5 V servos, J15 (ELBOW_STOWED), ribbon J5 | PASS (elec REV C4, ERC) |
| STOWED switch | O (2nd lever switch) | SO100_STOWED in the deck rest | ELBOW_STOWED | PASS (fw PROTO 1.3: bit 3 by module) |
| Everything else (drive, lift, lidar, IMU, power, head) | B / O | shared | shared | as 2026-11-22: PASS |

Firmware `CONFIG 26 end_effector` is sent by the bridge from the generated `bridge.yaml`. The firmware refuses ARM if it differs from the fitted module, and the mission refuses at PREFLIGHT on a mismatch. The **switch round-trip was tested in this pass**: `switch_module.sh elbow --no-build` and then `so100` regenerated every consumer, and all files came back byte-identical.

---

## 3. Requirements → evidence

| Requirement | SO-100 module (default) | Elbow module (fallback) |
|---|---|---|
| **Reach** into the shelf, items 50-150 mm behind the face | PASS: TCP x 520-570 at r 339. 30/30 chains for depths 50 / 100 / 150 (paths_b close-out run) and 300/300 runtime chains (`verify_chains_cad.json`, min link 5.5, item 20.0, item-to-own-links 8.9, stage-to-shelf 13.0 mm). No stroke margin: docking error goes straight into the lever (R8) | PASS: TCP x 599 (reach capped at 209), grasp centre 199 mm behind the face |
| High board reachable | PASS: lift = board − 50 (800), nose 22 mm over the board; needs **≥ 360 mm headroom** (arm top z 1200.9) | PASS: lift window 938.5-960 only |
| **Interference** at every pose | PASS: 0 real clashes at stow / pick_low / pick_high / place_basket; 270-pose grid, the stowed arm rides the lift range at r ≤ 150 with ≥ 5.8 mm (integration v5 §1.1-1.2). **Chains re-checked on the integrated CAD after C1 / C2 / C6: 30/30**, links ≥ 5.8, world ≥ 32.1, held item ≥ 20.0 mm (`integration_data/v5_so100/sweep.json`, `logs/closeout_so100_sweep_chains2.log`) | PASS: 0 clashes at 4 poses; 460-pose sweep with the 80×80×150 item, elbow swings only at z_arm ≥ 420 (fw 450) |
| Cable lengths at every joint extreme | PASS: 24 extremes, no tension / loose loop, nearest 3.5 mm | PASS: 16 extremes, min slack 21.5 mm, nearest 3.5 mm (old FAIL 2 closed) |
| **Servo SF** (static ≥ 3, dynamic ≥ 2) at the item caps | **PASS nominal.** MuJoCo, real driver + chains, 12 V (`so100_closeout.json`, gpu-4090), worst joint: front row 0.25 kg **3.27-3.43 / 2.88** (elbow_flex at the grasp; shoulder_lift 3.66-3.70 / 3.00); deep row 0.05 kg **3.55-3.60 / 2.92-2.94**; docking +5 measured / +10 true at 0.30 kg 2.97 / 2.59. CAD statics along every loaded sample (paths_b `loaded_torques`, ×1.2 mass): front 0.25 kg ≥ 3.09 (drop x ≤ 270; x 290 is 2.99), deep 0.05 kg ≥ 3.35. **WAIVED** at 11 V hot ×1.2 with 0.25 kg: 2.97 / 2.65 (G1 + G6). Item caps: 0.30 kg (task load) is 2.96-3.14 / 2.67, so the 0.25 cap stays | PASS: elbow flip SF 3.3; gripper SF ≥ 2 at 0.35 kg |
| Other SO-100 joints | PASS: pan ≤ 0.30 N·m (cap 1.03), wrist ≤ 0.20, roll ≤ 0.16 (sim rev A; unchanged by C2) | — |
| **Gripper hold** through the carry | PASS: every chain in the close-out battery ended with the item in the bin, slip ≤ 3.6 mm, no protective trip (capped runs), arm seated after | PASS: 0.5 kg held to pad μ 0.20 |
| **Grasp acquisition** | PASS within the rule: capture ±10 mm (w ≤ 50) / ±5 mm (w 60) with the 12 mm aim (sim §4). A 60 mm item 10 mm off is lost at lift-off (close-out battery, `lat-10`). The venue rule is w ≤ 50 with a taped outline of ±10 mm | PASS: w ≤ 50, outline ±10 mm |
| Basket drop | PASS: every drop at x 150 / 220 / 270 landed in the bin (battery; 210 is in the runtime collision grid); release y = −195 + w/2; funnel clips fitted for both modules | PASS: drops 0.05 / 0.11 / 0.17 |
| **Docking to the shelf** | **FAIL F1** | PASS: parks ~490 mm; the elbow reach absorbs it |
| Lift with the module | PASS: SF 3.65 moving, 4.6 holding; 0 mm power-cut drift | PASS: SF 3.1 / 5.0 |
| Stage belt | WAIVED W-A1: 2.03 (1.55 at the BT-2b gate), same as the elbow | WAIVED W-A1 |
| Lift carriage wheels / droop | NEEDS BENCH TEST: T8 at 12 N·m (mast C1 200 mm pairs, rev3f) | same T8 |
| **Stability** (no tip at 10 N, tip ≥ 15 N) | PASS nominal: no tip at 10 N in 8 directions with 0 / 4 kg; ramp-to-tip ≥ 20.5 N including a 1° slope (sim). **WAIVED**: ×1.2 mass diagonal 14.0-14.3 N (integration v5 CR 2); forward rock 2° at 8.8 N (both). NEEDS BENCH TEST: Day-3 push | PASS: tip ≥ 21.9 N (MuJoCo); forward rock as left |
| Robot cannot push itself over | PASS: pan 35 % / 50 % empty torque limits, tilt guard, R9, no drive unless SO100_STOWED (fw PROTO 1.3); NEEDS BENCH TEST G5 | PASS (fw 49/49 + PROTO 1.3 SIL) |
| Stowed driving over 13 mm sills | PASS: the arm never leaves the rest (0.0 mm) | PASS |
| **E-stop / power-off** | **FAIL F3** (arm folds; seated is safe) | PASS: lift self-lock (Tr8x2); **TR8x8 (2026-11-23): coil-short brake, creep ~1-2 mm/s est., bench T1b < 5 mm/s; lift re-homed after every e-stop**; elbow stowed before power-off (rule) |
| Full order end to end (≥ 90 %) | **FAIL F2** | PASS: 30/30 + person (2026-11-22) |
| Module swap: same carrier, cables, connector, one config switch | PASS: kit swap, about 30-45 min + TCP check (arm_so100 report step 9). Switch script round-trip tested. Firmware and mission refuse a mismatch | same |
| Elbow regression with the shared parts | — | PASS: 88 scenarios within 1 % (sim §8); integration v5 0 clashes |
| Firmware limits = CAD = ROS | PASS: `gen_constants.py --check` all up to date; gpu-4090 colcon build + test **207 / 207**; `check_urdf` both URDFs OK | same |
| Hardware URDF valid | PASS: CAD-generated `autocart_so100.urdf` restored (module visuals), `check_urdf` OK, FK = chains (test) | PASS |
| ROBUSTNESS: SF ≥ 3 static / 2 dynamic | as the rows above; F3 and the waivers listed in §0 | as 2026-11-22 |
| ROBUSTNESS: no finicky adjustment, parts assemble one way | PASS: deck lip + side stop datum; trapezoid base holes (one way); rest-post ears offset; post-mount TCP pip check (2 min) | PASS |
| SIMPLICITY: prints ≤ ~6 h | Exceptions: so100_deck 11.5 h, carrier_u 7.3 h (shared) | Exceptions: elbow_yoke 9.1, head_cradle 7.3 |
| BOM ≤ $500, frozen | PASS: $494.87, unchanged | same |
| Videos / renders | v5 PNG stills per module current; **videos stale (F4)** | same |

---

## 4. Re-runs in this pass

| Run | Result | Output |
|---|---|---|
| Drop-leg geometry study, 13 variants (TCP ahead of pan 140 → 40, outboard y −260 → −200) | 40 mm ahead hits the deck. **80 mm on y −200**: links 19.3, item 20.0, shoulder 0.615 / 0.694 N·m at 0.25 kg ×1.0 / ×1.2 (was 1.07 / 1.20) | `cad/so100/B_final/closeout/drop_explore.py`, `explore1.json`, `explore2.json` |
| `cad/so100/B_final/paths_b.py` (close-out) | **30/30 OK**; links ≥ 19.3, item ≥ 20.0, stage-to-shelf ≥ 13.0, arm top 1200.9. The first try (r_c 150 before the high lowering) failed one chain at 6 mm to the 850 board, so L3b was added | `paths_results.json`, `paths_run_closeout.log`, `renders/B_path_*` |
| `autocart_so100/tools/verify_chains_cad.py` (runtime grid, 300 chains) | **300/300 pass**; min link 5.5, item 20.0, item-to-own-links 8.9, stage-to-shelf 13.0 | `test/verify_chains_cad.json` |
| `assembly.py --ee=so100 robot` | URDF + MJCF regenerated from CAD. MJCF byte-identical (md5 15b8611b); URDF with module visuals restored | `out/logs/closeout_so100_robot.log` |
| `assembly.py --ee=so100 sweep` (chains only, twice) | Before C6: 20/30 (gripper vs the neighbour box 4.1 mm on 10 low-shelf rows). After C6: **30/30**, world ≥ 32.1 | `out/logs/closeout_so100_sweep_chains{,2}.log` |
| gpu-4090 MuJoCo SO-100 battery (90 jobs, real driver + chains, harness aim set to 0 because the chains aim now; drop x 270) | worst joint: 0.25 kg 3.27-3.43 / 2.88 (shoulder_lift 3.66-3.70 / 3.00, was 2.51 / 1.80); 0.05 kg 3.55-3.60 / 2.92; hot ×1.2 0.25 kg 2.97 / 2.65; every chain item in the bin; only w 80 errors (now refused, `too_wide`) | `sim/reports/so100_study/so100_closeout.json` (+ `so100_sim_closeout.py` = the rev A harness with AIM_FIX 0 and x 290 → 270, `so100_closeout.log`) |
| `gen_constants.py` + `--check`; switch round-trip | all consumers up to date; elbow ↔ so100 byte-identical | — |
| pytest (Mac): `autocart_so100` 51/51, `autocart_mission` 124/124 | pass (fixtures updated to w ≤ 60, lateral aim 0) | — |
| gpu-4090 colcon build (all) + colcon test | build rc 0; **207 tests, 0 failures**; `check_urdf` both URDFs | — |
| BOM | $494.87; `parts.json` = frozen copy | — |

**Not re-run**, because nothing they model changed:
- the elbow mechanism set (sim rev A §8 already ran on the shared parts);
- base / mast / head CAD;
- the 30-seed elbow e2e;
- the SO-100 tip, sill, lift and stage runs (the drop legs run at z 300 over the bin, inside the swept volume already checked);
- the **SO-100 e2e** (F2: blocked by F1, and the harness needs a so100 emulator mode, CR-SIM6).

## 5. Contradictions still in documents (no effect on the build)

- `cad/so100/B_final/so100_on_stage.md` and `geometry.md` still say "jaws along X" and "y −260" in the body text. A correction box at the top of each supersedes them.
- `cad/out/integration_report_v5.md` still lists CR 1 (drop path) and CR 4 (URDF overwrite) as open; both are applied here. Its chain table predates C1 / C2 / C6 (the re-check is in `sweep.json`).
- `sim/reports/so100.md` numbers for 1a / 1b (SF 2.35 / 2.51) are for the old drop legs; §3 above supersedes them.
- `plan/actuators.md`: CR-M1 plate, COM+NO, fuse pins 0/150° (as noted 2026-11-22; CAD wins).

# B_final: loads, stability and actuators with the SO-ARM100 on the telescoping stage

2026-11-22, **revision 3** (two-module decision + tolerance review; rev 2 text kept below where still valid). Study only: nothing outside `cad/so100/B_final/` was edited.

> **Rev 3 (2026-11-22, governs where it differs from the text below).**
> - **The study gap is closed.** The headline case (100 mm deep, +10 mm docking, short item, SO-100 mass ×1.2, low shelf, 11 V, hot) is in the current `tol_results.json` (row depth 100 / shift +10 / grasp_dz 35) and reproduces rev 2 exactly: static **3.03** / dynamic **2.79** at 0.30 kg, 2.81 / 2.58 at 0.35 kg, static-SF-3 limit **0.307 kg**. No rev 2 number changes from the re-run.
> - **Extended study** (`poses_b.py` rev 3, `loads_tol.py` rev 3; 65 rows): 100 mm short at −10 / +20; 150 mm short at −10 / +10 (the deep cap is no longer interpolated); lateral item offset ±15 mm and base yaw ±2° at the headline case; +20 mm stacked with +2° yaw or +15 mm lateral. High-shelf lift pinned at z_arm 800 (two 50 mm rows re-solved from 840). New per-row columns `sf_11V_0p25`, `sf_11V_0p05`, `robot_0p25`.
> - **Static-SF-3 item limit (mass ×1.2, 11 V, short item):** 100 mm deep: −10 → 0.457, 0 → 0.375, +10 → 0.307, +20 → 0.249 kg; +10 with yaw −2 / +2° → 0.321 / 0.279; with lateral −15 / +15 mm → 0.300 / 0.294; +20 with +2° → 0.223; +20 with +15 mm lateral → 0.242. 150 mm deep: −10 → 0.156, +10 → 0.086, +20 → 0.056, +20 with +2° → 0.043 kg.
> - **New caps: 0.25 kg front row (≤ 100 mm), 0.05 kg deep row** (0.20 kg if dynamic SF 2 is accepted). **R8 re-dock band −10..+5 mm** (measured by the tag): with ≈ 10 mm tag error the true error is ≤ +15 mm, where 0.25 kg gives static ≈ 3.14 (≈ 3.0 with +2° yaw stacked) and dynamic ≈ 2.9. 0.30 kg at a true +20 mm would be static 2.6.
> - **Lift carriage with C1 (required; in `mast.py` rev3e):** 26.8-28.2 N per wheel at 0.25 kg, 28.4-30.3 N at 0.35 kg (×1.2 mass); 34-38 N without C1. Carriage moment ≤ 11.4 N·m at 0.25 kg, ≤ 12.1 N·m at 0.35 kg → **T8 gate 12 N·m** (was 11).
> - **Gripper** (pads, default 20 %): SF 3.76 at 0.25 kg.
> - **Tip push, high shelf:** 16.3-17.0 N in every row (≈ 9 % over 15 N, closed form). **M1 is a gate before the deck is printed.**
> - **New bench gate G6:** direct capability proof (hold 3 x 0.25 kg for 10 s, lift 2 x 0.25 kg through the lift-out, 11 V, shipped protection registers). G4 at 0.25 kg.
> - Shared carrier (REV5.1 carrier uncut + deck-boss block) adds ≈ 13 g on the carrier; `loads_b.py` already used the uncut REV5 carrier mass, so no load changes.

> **Rev 2.1 note (geometry review, 2026-11-22; see `geometry.md` §0).**
> - High-shelf lift candidates are now 800 / 840 / 880 only. A whole-stage-vs-shelf check (`robot_b.stage_shelf_clear`) replaces the base-only check in `poses_b.py`.
> - `poses_b.py` and `loads_tol.py` were re-run. The high-shelf poses now sit at z_arm 800, and their loads equal the low-shelf rows. The low shelf governs, so **the 0.30 / 0.08 kg caps are unchanged**.
> - **Rev 2.2 (2026-11-22): headline case re-run.** The four depth-100 mm / board+35 cases (the headline design case) were missing from the rev 2.1 `poses_cache.json`. They are now in `poses_b.py` and were appended (`poses_b.py --append`, 284 s), and `loads_tol.py` was re-run: `tol_results.json` has 46 rows. **Low-shelf headline unchanged** (0.30 kg ×1.2: static 3.03 / dynamic 2.79; max 0.307 / 0.545 kg). The high-shelf columns below are corrected to the z_arm 800 poses; they now equal the low shelf (the rev 1 z_arm 680-760 values were slightly better and are withdrawn). The "100 mm nominal" max-item row was also corrected (it showed the ×1.2 values as ×1.0).
> - **R8 near side tightened from −14 to −10 mm.** During lift travel the stage end passes the high-board edge 13 mm away at −10, with the TPU nose shortened to 5 mm. The stage also stops short (r = 339 + shift) when docked too close.

**Where the numbers come from**
- `loads_b.py` → `loads_results.json`: the closed-form model (mass model, servo torques, stage, mast, lift, tip-over). Unchanged from rev 1.
- `poses_b.py` → `poses_cache.json` (new): **collision-checked** pick poses from `robot_b.py`'s own IK and box clearance (SO-100 link meshes vs shelf boards, uprights, back, stage, deck, mast and tray, > 5 mm), plus `robot_b.stage_shelf_clear` (whole stage, deck and SO-100 base vs every shelf box, ≥ 10 mm). 46 cases: shelf × item depth × docking shift × grasp height. About 80 min on 6 cores (42 cases) + 5 min for the 4 headline cases (`--append`).
- `loads_tol.py` → `tol_results.json` (new): re-evaluates every cached pose with the `loads_b.py` models at SO-100 mass ×1.0 and ×1.2 in about 25 s, plus the gripper hold and the upward-crash case.

**Geometry analysed (`robot_b.py`).** The REV5 telescoping stage is kept unchanged:
- uncut 500 mm 2020 spine, V-wheel carrier (S 120 mm, axles at x −97 / +23 + r), GT2 belt, NEMA 17;
- stroke 0..339.

Deleted: the moving bar, the ribbon floors, the bridge tray, the elbow, the forearm and the gripper.

New: a printed deck on the carrier (≈ 0.19 kg). The SO-100 stands upright on it:
- base bottom at z_arm + 132;
- pan axis at (41 + r, −110);
- base front edge at x 406 at r = 339.

**Servos.** The team's arm uses the **12 V STS3215** (`TEAM_INPUT.md`).
- Design capability: 30 kg·cm × 11/12 (pack at the mission stop) × 0.85 (hot) = **2.29 N·m**. At 12.0 V it is 2.50 N·m.
- 7.4 V figures are in rev 1 (`loads_results.json`) for reference only. Every SF and limit in this document is for the 12 V servos at **11 V**.

## Summary

**Verdict.** The SO-100 on the end of the stage is buildable in a week and strong enough, with three conditions:
1. **Item-placement rule (rev 3).** Items up to **0.25 kg** may sit up to **100 mm** behind the shelf face. Deeper items (100-150 mm) are limited to **0.05 kg**. (Rev 2: 0.30 / 0.08 kg.)
2. **Re-dock rule (rev 3).** The robot re-docks if the measured face is more than **5 mm** too far or **10 mm** too close.
3. **Lift-carriage change C1** (required; done in `mast.py` rev3e).

With these, **static SF ≥ 3 holds in the grasp pose itself**. There is no "hold ≤ 10 s" reinterpretation, and the **gripper works at its default registers**.

The rev 1 headline ("0.35 kg at SF 2.13") assumed perfect docking and URDF masses. In the worst combined case it falls to SF 1.6-1.8, so it is withdrawn.

**Headline: worst combined case**
- item 100 mm behind the face;
- robot docked +10 mm too far back;
- SO-100 20 % heavier than the URDF;
- 25 mm lower grasp (short item);
- low shelf, 11 V, hot.

| Check | Result | Limit | Verdict |
|---|---|---|---|
| **SO-100 servo SF, 0.30 kg** (shoulder_lift governs) | static **3.03**, dynamic **2.79** | 3 / 2 | **PASS (static on the limit)** |
| Max item at static SF 3 / dynamic SF 2, same case | **0.307** / 0.545 kg | | 0.30 kg cap |
| Same case at 0.35 kg (rev 1 item cap) | static 2.81, dynamic 2.58 | 3 / 2 | static FAIL → cap is 0.30 kg |
| Deep row (150 mm), same tolerances | static SF 3 at ≤ **0.09 kg**; dynamic SF 2 at ≤ 0.27 kg | | **0.08 kg** cap for the deep row |

**Positioning tolerance.** Every millimetre the robot docks too far back goes straight into the SO-100 lever. The IK is pinned at the r = 339 stroke limit and, on the low shelf, at the z_arm 300 bottom limit.

SO-100 servo SF at 0.35 kg: static / dynamic, 11 V, mass ×1.0 (×1.2 in brackets), 60 mm grasp height, collision-checked poses.

| Docking shift (+ = too far from the shelf) | Item 100 mm deep, low shelf | 100 mm, high shelf | 150 mm, low shelf | 150 mm, high shelf |
|---|---|---|---|---|
| −15 (face at x 405) | 4.13 / 3.47 | 4.13 / 3.47 | 2.56 / 2.40 | 2.56 / 2.40 |
| 0 (nominal) | **3.64 / 3.38** (3.39 / 3.12) | 3.64 / 3.38 | 2.28 / 2.13 (2.10 / 1.95) | 2.28 / 2.13 |
| +10 | 3.24 / 3.03 (3.01 / 2.79) | 3.24 / 3.03 | 2.13 / 1.98 | 2.13 / 1.98 |
| +20 | 2.93 / 2.74 (2.72 / 2.52) | 2.93 / 2.74 | 1.99 / 1.86 | 1.99 / 1.86 |
| +30 | 2.68 / 2.50 (2.47 / 2.30) | 2.68 / 2.50 | 1.87 / 1.74 | 1.87 / 1.74 |
| +40 | 2.46 / 2.30 (2.27 / 2.11) | 2.46 / 2.30 | 1.77 / 1.64 (1.62 / 1.50) | 1.77 / 1.64 |

These agree with the reviewer's re-run: 150 mm deep, low shelf at +20/+30/+40 gives dynamic 1.86 / 1.74 / 1.64.

**Readings from the table**
- What matters is the **effective depth**: item depth plus docking error.
- With the shelf face at x 405, the items move with the face. The low-shelf base sits 82 mm above the board, and the high-shelf IK lifts z_arm, so the stage does not need to back off. This case is **better** than nominal, not worse.
- The reach the robot loses is only on the **too-far** side. That is why the re-dock rule bounds the shift at +10 mm.

**Other checks** (0.30-0.35 kg, collision-checked poses, mass ×1.0 / ×1.2)

| Check | B_final | REV5 today | Limit | Verdict |
|---|---|---|---|---|
| Gripper sustained grip (default `Protective_Torque` 20 %, 7.2 N at 11 V) with pads μ 0.64 | 0.31 kg at SF 3 (0.47 kg at SF 2); bare PLA 0.17 kg | 0.35 kg | SF 3 | **PASS at 0.30 kg with pads** (SF 3.13) |
| Lift-carriage moment / per-wheel load, 160 mm pairs | 10.9-12.1 N·m / **34-37 N** | 8.6 N·m / 26.8 N | 30 N per wheel | **FAIL → C1** |
| Same with **C1** (200 mm pairs) | ×1.2 mass: **26.8-28.2 N at 0.25 kg**; 28.4-30.3 N at 0.35 kg (rev 3 rows) | | 30 N | PASS at the cap; **C1 required** |
| Stage carrier V-wheels, front-top / rear-bottom | 22.6-27.8 / 5-10 N | 41.1 / 26.2 N | ≤ 30 N, C0 680 N | PASS, better than today |
| Spine root / crash SF | 10.4-11.2 / 3.5 | 12 / 3.9 | ≥ 3 | PASS |
| **TCP droop** with 0.35 kg, 150 mm deep (structure + servo sag) | structure 9.5 mm (C1 ≈ 8); **+ servo sag 5-10 mm (estimate) → 13-20 mm** | 5.8 mm (arm part) | 10 mm uncompensated | **Not a pass. Compensated** by the wrist camera and a per-shelf sag offset (R7) |
| Lift NEMA 17 + Tr8x2 at 0.6 A, 12 mm/s | dynamic SF 2.91-3.12; powered hold ≈ 4 | 3.41 | ≥ 2 dynamic | PASS, no current change |
| Stage belt, 5.8 N cap | demand 2.2-4.1 N → SF 1.43-2.68; moving mass 1.79 kg | 1.54 (W-A1) | W-A1 waiver | Same as today. **The BT-2b drag gate (≤ 3.5 N) is now mandatory** |
| Tip push at TCP height, high shelf | 17.4-17.5 N closed form; **≈ 16.4 N after the model's 7 % optimism** | 17.2 N (≈ 16.1) | ≥ 15 N | **PASS by ≈ 1.4 N; MuJoCo confirmation required (gate M1)** |
| **Upward crash** (lift drives the TCP up into a board) | robot tips at **36-44 N** at the TCP; lift stall is 317 N | same exposure | | **Interlock required (R9)** |
| Braking decel to nod / front tip / reverse | 0.11-0.16 / ≥ 0.34 / ≥ 0.32 g | 0.107 / 0.36 / 0.34 g | Nav2 0.05 g | PASS |

**Required changes**
- **C1 (done in `mast.py` rev3e; required).** Lift-carriage wheel pairs 160 → 200 mm. Section 4. T8 at 12 N·m.
- **Item-placement and re-dock rules** (R5, R8). They replace the rev 1 "0.35 kg anywhere" cap.
- **Software rules R1-R9** (section 7). The ones that carry SF compliance are **hard limits in the SO-100 driver**, not mission conventions.
- **Day-0 gates G0-G4** run before anything arm-specific is printed (section 8).

**Stage stroke.** No change: the full 0..339 is used. Picks sit at r = 339, and a shorter stage would cost directly in SO-100 SF.

## 1. Mass model

| Group | kg | Notes |
|---|---|---|
| SO-100 links (URDF, base replaced by 0.15) + 3-pin leads 0.03 + wrist cam 0.025 | 0.814 | URDF link masses include each STS3215 (55 g). **Weigh the real arm (G1).** |
| Deck 0.19, clamp bars 0.04, bus adapter + mount + loop 0.07, fasteners 0.03 | 0.33 | on the carrier |
| Carrier, wheels, axles, strips, belt clamp (REV5 parts) | 0.29 | moving |
| Fixed stage: spine 0.25, bracket, NEMA 17, idler, end cap, nose, belt, fasteners, bus loop | 0.81 | on the lift carriage |
| **Arm total on the lift carriage** | **2.25** (+ item) | REV5: 1.84 (+ item) |
| Lifted by the screw (+ lift carriage 0.244) | 2.50 / 2.85 / 3.00 kg at 0 / 0.35 / 0.5 kg | REV5: 2.53 kg design |
| Robot total | 12.37 kg + item | REV5: 11.95 kg + item |

**Mass uncertainty is now carried in the headline.** The SO-100 is evaluated at ×1.2 combined with the docking error, not as a separate sensitivity line.
- The ×1.2 dynamic term scales the whole downstream inertia, including the item. That is slightly conservative.
- G1 (weigh the arm) can relax the caps if the real arm is near the URDF.

## 2. SO-100 servo torques and safe item mass

### 2a. Servo data

TheRobotStudio SO-ARM100 README, Feetech STS3215 listings, LeRobot `so_follower.py`:

| Version | Stall torque | Stall current | Supply range |
|---|---|---|---|
| 12 V (C018/C047) | 30 kg·cm = 2.94 N·m @ 12 V | 2.7 A | 4-14 V per Feetech / RobotShop; 6-12.6 V per Waveshare |
| 7.4 V (C001) | 19.5 kg·cm @ 7.4 V | 2.5 A | 4-7.4 V; not considered further (team input) |

Overload protection is set by three registers:
- `Overload_Torque` (36) is the threshold.
- `Protection_Time` (35, default 2 s) is how long the load must stay above it.
- After that, the output drops to `Protective_Torque` (34, default 20 %).

The addresses are confirmed from LeRobot's Feetech control table (`vendor/lerobot_docs/feetech_tables_v0.4.0.py.txt`). The meaning of 34 vs 36 comes from the Feetech STS manual it cites, which was not downloaded, so G2 confirms it on the bench. The follower uses 1/345 gearing on all six joints.

**Demand.**
- Gravity: URDF links, wrist cam, and the item at the TCP (centre of a 50 mm item, 88 mm along the fingers).
- Dynamic: gravity + Σ m r² × 3 rad/s² (the R4 acceleration cap).
- **Static SF ≥ 3 is applied in the grasp pose itself.** Rev 1's R2 "hold ≤ 10 s" reinterpretation is dropped.

### 2b. Collision-checked poses and positioning tolerance

`poses_b.py` uses `robot_b.py`'s own IK and clearance (> 5 mm to every box) and its approach policy: top-down first, then 15° / 30° tilt. On top of that, the SO-100 base and deck block must clear the board it is level with by ≥ 10 mm.

**Pose results**
- Every case solves top-down. The far picks sit at r = 339 (the 220-339 range was scanned).
- High-shelf z_arm is 800 (840 at two 50 mm cases); rev 2.1 restricts the candidates to 800 / 840 / 880.
- **Box clearance at the 150 mm picks: 21-29 mm.**
- The two kinematics modules (`cad/so100/so100_kin.py` used by `loads_b`, and `B_final/so100_kin.py` used by `robot_b`) agree to ≤ 0.02 mm at every pose.

**Rev 1 vs collision-checked.** At nominal (0.35 kg, 150 mm deep), the servo SF is unchanged:
- low shelf: static 2.28 / dynamic 2.13 (same pose as rev 1);
- high shelf: 2.28 / 2.13 at z_arm 800 (rev 2: 2.43 / 2.30 at z_arm 720; rev 1 had 2.31). Same as the low shelf.

So the main risk is not collision geometry. It is **docking error plus mass uncertainty** (summary table).

**Max item mass** at 11 V, hot. Static SF 3 / dynamic SF 2; mass ×1.0 (×1.2):

| Effective case | Low shelf | High shelf |
|---|---|---|
| 100 mm deep, nominal, 60 mm grasp | 0.48 / 0.75 kg (0.43 / 0.69) | 0.48 / 0.75 (0.43 / 0.69) |
| 100 mm, +10 mm, 35 mm grasp (**design case**; at 0.30 kg ×1.2: SF 3.03 / 2.79, both shelves) | 0.36 / 0.61 (**0.31** / 0.55) | 0.36 / 0.61 (**0.31** / 0.55) |
| 100 mm, +20 mm (no re-dock rule) | 0.34 / 0.57 (0.29 / 0.52) | 0.34 / 0.57 (0.29 / 0.52) |
| 150 mm, nominal | 0.20 / 0.39 (0.14 / 0.33) | 0.20 / 0.39 (0.14 / 0.33) |
| 150 mm, +10 mm (35 mm grasp interpolated) | ≈ 0.16 / 0.35 (**≈ 0.09** / 0.27) | ≈ 0.16 / 0.35 (≈ 0.09 / 0.27) |
| 150 mm, +30 mm, 35 mm grasp | 0.09 / 0.25 (0.03 / 0.19) | 0.09 / 0.25 (0.03 / 0.19) |

At 12.0 V (pack above the mission stop), every limit is about 15 % higher. The 100 mm design case gives 0.37 kg (0.366) at static SF 3 (×1.2).

**Answer: what item mass is safe (12 V servos)?**
- **Front row, ≤ 100 mm behind the face: 0.30 kg.** This is static SF 3.03 and dynamic SF 2.79 in the worst combined case. At nominal docking and URDF mass it is static SF 4.0 (60 mm grasp; 3.7 for a short item).
- **Deep row, 100-150 mm behind the face: 0.08 kg** at static SF 3, worst combined case. The team may instead accept dynamic SF 2 as the grasp-pose criterion (the hold is transient and the demand is below the 80 % / 2 s overload trip). The deep-row cap is then 0.25 kg. That is a team decision (open issue 1). This document does not assume it.
- **Requirement deviation.** `spec.py` asks for items 50-150 mm behind the face. At SF 3 static with tolerances, heavy items cannot sit 150 mm deep with this arm and stroke. **Stocking rule for the demo shelf: heavy items in the front row.** The team owns the demo shelf, so this costs nothing.
- **7.4 V servos:** not usable for groceries (rev 1: about 0.05 kg at the far pose).

**Grocery reality check**

| Item | Mass | Front row (≤ 100 mm) | Deep row (100-150 mm) |
|---|---|---|---|
| Tea box | 0.10 kg | OK | over 0.08: move to the front row |
| Crisps bag | 0.15-0.20 kg | OK | front row only |
| Pasta 250 g / small cereal box | 0.27-0.30 kg | OK | front row only |
| 330 ml can | 0.35-0.37 kg | **too heavy** (static SF 2.8) | no |
| 400 g soup can, 500 ml bottle, 1 L milk | 0.45-1.05 kg | no | no |

### 2c. Gripper hold (corrected)

Rev 1 used 25 % of stall (`Overload_Torque` 25) as the sustained grip. That register is the **trip threshold**.
- **The sustained output after the 2 s trip is `Protective_Torque`, default 20 %.**
- At 11 V, hot, with the 63.7 mm jaw lever, that is **7.2 N grip** (7.9 N at 12 V).
- Slip capacity is 2 μ F.

| Gripper setting (11 V) | Grip | Bare PLA (μ 0.35): SF 3 / SF 2 | Pads (μ 0.64): SF 3 / SF 2 | SF at 0.30 kg / 0.35 kg with pads |
|---|---|---|---|---|
| **Default: `Protective_Torque` 20 %** | **7.2 N** | 0.17 / 0.26 kg | **0.31** / 0.47 kg | **3.13** / 2.68 |
| `Protective_Torque` 30 % (gripper only) | 10.8 N | 0.26 / 0.39 | 0.47 / 0.70 | 4.7 / 4.0 |
| First 2 s at `Max_Torque_Limit` 50 % | 18.0 N | 0.43 / 0.64 | 0.78 / 1.17 | |

**Decisions**
- **Pads are mandatory** (R6).
- With the 0.30 kg cap, the default 20 % is enough (SF 3.13).
- If G2 shows less than **8 N** of sustained grip after 5 s, write `Protective_Torque` 30 % on the **gripper only**. Do not raise any other servo.
- Run the 1.05 kg / 15 s hang test (R6) before the first 0.30 kg item.

## 3. Telescoping stage

**Carrier V-wheels**
- The SO-100 sits right above the carrier, so the CG lead d is only 17-81 mm. In REV5 it was 135 mm.
- Front-top load: 16-18 N empty, 22.6-27.8 N with 0.35 kg. REV5 is 41 N with 0.5 kg.
- Static SF vs the 625 bearing C0 (680 N) is ≥ 21.
- Lateral wheel load with the arm panned over the basket: ≤ 8.8 N.
- **Keep the pan axis at or behind the carrier front (x0 ≤ 41).** At x0 80 the front-top wheel reaches 31 N.

**Spine 2020** (I 6900 mm⁴, Z 690 mm³, 6063-T5):
- root moment 9.0-9.6 N·m, SF 10-11;
- outstretched fault pose: SF 8;
- downward crash (gravity-seated nut, ≤ 28 N): ≈ 28 N·m, 41 MPa, **SF 3.5**.

**TCP droop (corrected).** At 0.35 kg, 150 mm deep, the structural contributions are:

| Contribution | 160 mm pairs | With C1 |
|---|---|---|
| Spine + slope | ≈ 0.7 mm | ≈ 0.7 mm |
| Wheel slack, amplified | ≈ 3 mm | ≈ 3 mm |
| Bracket | 1.5 mm | 1.5 mm |
| Carriage (T8 scaling; ×1.2 mass: 5.6 mm) | 4.3-5.1 mm | ≈ 2.7-3.3 mm |
| **Structure** | **9.5 mm** | **≈ 8 mm** |
| **SO-100 servo sag** (P 16, no integral, plus backlash: 2-3° at the shoulder under about 1 N·m; **estimate, not modelled**) | **+5-10 mm** | +5-10 mm |
| **Total** | **≈ 15-20 mm** | **≈ 13-18 mm** |

This is **not a pass against 10 mm**. It is compensated:
- the wrist camera closes the final alignment;
- a per-shelf sag offset is calibrated on the bench (R7);
- the SO-100 has z authority to spare (the IK is not at a joint limit).

**Clearance with sag included**
- The 14 mm horizontal gap between the base front (x 406) and the high-shelf board edge is not reduced by vertical sag.
- At the collision-checked high pose (z_arm 720) the base bottom is at z 852, which is level with the 832-850 board edge. The gap stays horizontal, 14 mm.
- The box clearance of the moving links (21-29 mm at the far picks) is larger than the sag.
- Keep the R8 re-dock rule on the near side too: shift ≥ **−10 mm** (rev 2.1, set by lift travel past the high board; `geometry.md` §4, §11).

**Stage belt.**
- Moving mass 1.44 kg empty, 1.79 kg with 0.35 kg. Demand 2.2-4.1 N → SF 1.43-2.68 against the 5.8 N cap (W-A1 waiver, as today).
- The moving mass has risen, so **BT-2b (drag ≤ 3.5 N) is a mandatory gate** before the stage carries the SO-100.

## 4. Mast and lift

**Lift-carriage moment** at the collision-checked shelf poses with 0.35 kg:
- **10.9-11.8 N·m** (×1.2 mass: 11.1-12.1 N·m);
- per V-wheel at 160 mm pairs: **34-37 N** against the 30 N LOAD_REQ limit;
- REV5 at its cap: 8.6 N·m / 26.8 N.

**Change C1: request to the mast owner** (`cad/src` is locked for this study)
- **Lengthen the printed lift-carriage adapter so the wheel pairs are 200 mm apart.** Same 4 wheels and eccentrics, ≈ +40 mm of PETG.
- **Grow it upward only.** Z_ARM_MIN 300 is pinned by the low-shelf picks (the IK sits on it), and the top has ≈ 120 mm unused (high-shelf picks use z_arm ≤ 840 of 975).
- Effect (rev 3, ×1.2 mass): **26.8-28.2 N per wheel at the 0.25 kg cap**; 28.4-30.3 N at 0.35 kg. Carriage droop −36 %.
- **Re-run the T8 gate at 12 N·m** (rev 2: 11; was 8.5): the study's carriage moment reaches 11.4-12.1 N·m at 0.35 kg. Droop ≤ 4 mm, no growth in 10 min.

**Fallback if C1 could not be built** (rev 3: no longer the plan; C1 is in `mast.py` rev3e and is required for the SO-100 module).
- Run the demo with 160 mm pairs. 34-37 N per wheel is a **creep and droop** risk, not a breakage: bearing static SF > 18.
- **Park the arm retracted** (r = 0, SO-100 in stow) between runs. The parked moment (r = 0, tucked, no item) is 3.3 N·m, or 10 N per wheel.
- Check the eccentrics for loosening each day.

**Lift drive** (Tr8x2, η 0.30, MT-1704 at 0.6 A, pull-out 0.114 N·m):
- lifted 2.85 kg: 34.8 N → 0.035-0.039 N·m → **SF 2.91-3.12** (×1.2 mass included);
- powered hold ≈ 4;
- no current change; 20 mm/s stays bench-gated (SF ≈ 2.0).

**Mast.** + 1.3-2 N·m over REV5. Bending stress < 10 MPa.

## 5. Tip-over (closed form)

The model reads ≈ 7 % high against `sim/reports/dynamics.md` (REV5 17.0 N here vs 15.8 N in MuJoCo). Values below are corrected (÷ 1.07).

| Case | Push at TCP to tip, rear edge (corrected) | Forward nod | Upward force at TCP to tip | Decel to nod / front tip |
|---|---|---|---|---|
| B_final high shelf, 0.35 kg (×1.0 / ×1.2) | **16.3 / 16.4 N** | 5.9 N | 36-44 N | 0.11-0.12 / 0.35-0.37 g |
| B_final low shelf, 0.35 kg | 36 N | 13 N | 36-43 N | 0.16 / 0.49 g |
| REV5 at cap (r 209, z 960, 0.5 kg) | 16.1 N | 5.4 N | | 0.107 / 0.36 g |
| Outstretched fault pose (forbidden by R1) | 11.9-13.6 N | 4.1-4.7 N | | |

**Verdict.**
- Tip force ≥ 15 N at every required pose, by ≈ 1.4 N on a closed-form model. That is the same as today.
- **Gate M1:** re-run the MuJoCo tip case (high shelf, r 339, 0.35 kg, SO-100 mass model) before the design is frozen.
- TCP above 1.05 m drops below 15 N (R1).

**The SO-100 can push the robot over by itself** (13.2 V cold stall ≈ 3.2 N·m):

| Direction | Joint | Max TCP force | Tip force | Fix |
|---|---|---|---|---|
| ±Y (sideways) | shoulder_pan | 13-16 N | 16.3 N | **pan `Max_Torque_Limit` 35 % in EPROM** → 4.5-5.6 N (SF 3); `elec_sw.md` reconciled to 35 % |
| ±X | shoulder + elbow | can exceed 30 N | 18.5 N (+X, corrected) | tilt guard (R3) **plus** a hardware-independent backstop: `Torque_Limit` (RAM) 50 % on shoulder_lift / elbow_flex / wrist_flex whenever no item is held (empty poses need ≤ 0.49 N·m; 50 % gives SF 2.3 hot) → roughly halves the push |
| Down | shoulder + elbow | ≤ 21 N | ≥ 45 N | none |
| **Up (lift drives the TCP into a board)** | **lift, 317 N stall** | 317 N | **36-44 N** | **R9 interlock.** The SO-100 may back-drive first, but that is not guaranteed through 1/345 gears |

## 6. Power (cross-check with `elec_sw.md`)

- Grasp holds at 0.30-0.35 kg: ≈ 1.6 A on each of two loaded joints, ≈ 3.5 A arm total. Three joints jammed: 9.6 A for ≤ 2 s. F7 10 A as in `elec_sw.md`.
- **Supply voltage.** The 11.0 V design point is conservative for torque. The **upper end** is the open risk:
  - the LiFePO4 pack is 14.6 V at full charge;
  - the STS3215 12 V maximum is 12.6-14 V depending on the source.
  - G3 settles it on day 0.

## 7. Required rules

**Hard limits in the SO-100 driver.** Goals are clamped before they are sent, the same in teleop as in missions, with EPROM values where they exist.
- **R1 Workspace clamp.** Horizontal shoulder-to-TCP distance ≤ 230 mm and TCP z ≤ 1050 mm. Goals outside are clamped, not rejected silently. This forbids the outstretched pose (servo SF 0.86, tip 12-14 N).
- **R3 Contact, tilt and torque backstop.**
  - The SO-100 driver freezes on the BNO085 tilt fault (2°): goal = present position, then the stage retreats.
  - Any joint whose `Present_Load` exceeds the gravity model by > 30 % of stall for > 0.2 s is stopped.
  - **`Torque_Limit` 50 % on shoulder_lift / elbow_flex / wrist_flex while the gripper is open**, raised to 100 % when the gripper reports a grasp.
- **R4 Acceleration and pan torque.**
  - `Acceleration` ≈ 20 (≈ 3 rad/s²) on all joints.
  - **shoulder_pan `Max_Torque_Limit` 35 % (EPROM)**; wrist_roll 50 %.
- **R9 Upward-crash interlock** (lift driver).
  - The lift may not move **up** while the TCP is inside a shelf bay (x > 420 − 10, i.e. past the face line less 10 mm), except the 10 mm lift-off after a grasp.
  - Tuck before any further lift or stage travel (R2) is **enforced in the lift driver**, not only in the mission.

**Mission and stocking rules**
- **R2 Grasp-and-tuck.** Close, lift off 10 mm (slip test), retract, tuck: TCP within 100 mm of the shoulder axis and below 1.05 m. Carry only in the tuck. The base never moves with an item. **The SF no longer depends on how long the grasp pose lasts.**
- **R5 Item cap and placement (rev 3).** ≤ 0.25 kg for items ≤ 100 mm behind the face; ≤ 0.05 kg for 100-150 mm (or ≤ 0.20 kg if the team accepts dynamic SF 2 in the grasp pose; open issue 1). The mission rejects an order item whose catalogue mass or measured depth breaks this.
- **R6 Gripper pads.** TPU or silicone pads on both jaws. Tilt test ≥ 33° (μ ≥ 0.64). Hang test 1.05 kg for 15 s. LeRobot gripper limits, `Protective_Torque` per G2.
- **R7 Position accuracy.**
  - Wrist-camera final alignment.
  - Per-shelf sag offset calibrated on the bench (TCP z error at 0 and 0.30 kg, at x 470 and 520, both shelves).
  - P_Coefficient 32 on shoulder_lift / elbow_flex only if no jitter.
- **R8 Re-dock (rev 3).** After docking, measure the shelf face x (head AprilTag or LiDAR). If it is more than **5 mm** farther than nominal (x 420; rev 2: 10 mm), or closer than −10 mm, re-dock before picking. The +5 band absorbs the ≈ 10 mm tag error (true ≤ +15 mm). The base is diff-drive and cannot strafe, so this means backing out and approaching again. AprilTag error is ≈ 10 mm (`plan/robustness_power.md` L1). A tighter tag fit on the shelf face is the cheapest way to keep re-docks rare.

**Unchanged:** stage stroke 0..339, arm stall cap 6 N, W-A1, lift 0.6 A / 12 mm/s, corner casters, existing interlocks.

## 8. Day-0 gates (before printing anything arm-specific)

| Gate | What | Pass |
|---|---|---|
| **G1** | Weigh the assembled SO-100 (six servos, links, leads) | ≤ 0.98 kg (= ×1.2 of the URDF 0.81 kg). If ≤ 0.85 kg, the caps may be re-run with the real mass |
| **G2** | Gripper: read registers 34 / 35 / 36 (`Protective_Torque`, `Protection_Time`, `Overload_Torque`); squeeze a luggage scale for 5 s and read it after the 2 s trip | ≥ 8 N sustained. If short, write `Protective_Torque` 30 % (gripper only) and re-measure |
| **G3** | Read `Max_Voltage_Limit` (14) on all six servos; compare with the 14.6 V full-charge pack (`elec_sw.md` §2.2) | limit ≥ 14.6 V, or fit the buck regulator before the first full-charge run |
| **G4** | Log `Present_Load` on shoulder_lift and elbow_flex holding 0.25 kg in the 100 mm-deep pick pose (`tol_results.json` row 100 / +10 / 35) | within 20 % of the model |
| **G6** (rev 3) | Direct capability proof, 11.0 V bench supply, 100 mm-deep +15 mm pose, shipped protection registers: hold 0.75 kg (3 x cap) 10 s; lift 0.50 kg (2 x) through the 80 mm lift-out | no overload trip, TCP drop ≤ 10 mm, ≤ 70 °C. A trip sets the cap to (largest load held 10 s) ÷ 3 |
| **G5** | ±X self-push: slow 10 N push at the TCP at high-shelf height | arm frozen before 3° tilt; latency over the real USB and laptop path recorded |
| **M1** | MuJoCo tip-over re-run with the SO-100 mass model | ≥ 15 N at the high shelf |
| BT-2b | Stage belt drag with the SO-100 on the carrier | ≤ 3.5 N |
| T8 | Lift carriage at **12 N·m** (with C1) | droop ≤ 4 mm, no growth in 10 min |

## 9. Open issues

1. **Grasp-pose SF criterion for the deep row.** With static SF 3 in the grasp pose, deep items are capped at 0.05 kg (rev 3). Accepting dynamic SF 2 there raises it to 0.20 kg. This is a team decision. Front-row 0.25 kg meets both criteria.
2. **C1** is done in `mast.py` rev3e; T8 must be raised to 12 N·m (mast request).
3. **Servo sag is estimated** (5-10 mm), not modelled. R7 calibrates it.
4. **Tip margin ≈ 1.4 N** on a closed-form model; M1 confirms it.
5. **The ±X self-push** depends on the tilt guard latency (G5). The 50 % empty-arm torque limit is the backstop.
6. **Low-shelf IK is pinned at z_arm 300** with the SO-100 base 82 mm above the board. A lower deck (smaller base offset) would shorten the shoulder lever and recover far-item SF. Ask the geometry stream whether `ZB_OFF` 132 can drop (top wheels reach +120).
7. **`Acceleration` register units** (100 step/s² per unit) are confirmed with a `Present_Speed` log on day 0.

## Revision log

**Rev 2 (2026-11-22), from the loads review**
- **High: far-item de-rating and docking tolerance.**
  - New positioning-tolerance table (−15..+40 mm) from collision-checked poses.
  - Worst combined case (+10 mm with R8, mass ×1.2, short item, 11 V) is the headline.
  - Item cap 0.35 → **0.30 kg** front row (≤ 100 mm), **0.08 kg** deep row; new R8 re-dock rule.
  - The face-at-405 case is shown to be neutral or better.
  - R2 no longer carries static SF compliance.
- **High: collision-checked poses + combined mass case.** New `poses_b.py` / `poses_cache.json` / `loads_tol.py` / `tol_results.json`. Rev 1 IK poses agree at nominal (high shelf z_arm 720 vs 680, same SF). Rev 2.2: high shelf at z_arm 800, headline rows re-run, see the note at the top.
- **High: gripper.** Sustained grip = `Protective_Torque` 20 % → 7.2 N → 0.31 kg at SF 3 with pads (was 0.39). G2 bench check; 30 % on the gripper only if short.
- **High: C1** is handed to the mast owner as a request: grow upward only, T8 at 11 N·m, documented fallback.
- **High: day-0 gates** G1-G4 (weigh, gripper registers, max voltage, `Present_Load` check).
- **Medium items applied in the text:**
  - R1 / R4 / R9 are driver hard limits; pan 35 % reconciled in `elec_sw.md`.
  - 50 % empty-arm torque backstop and G5 push test.
  - Upward-crash case and R9 interlock.
  - Droop row corrected (13-20 mm, compensated, not PASS).
  - M1 MuJoCo gate (not run here).
- **Low items:**
  - IK poses are cached (`poses_cache.json`), so sensitivity runs take seconds.
  - The lower-deck idea is open issue 6.
  - BT-2b is mandatory.
  - `loads_b.py` is left unchanged so rev 1 stays reproducible, including its unused (1,0,0) target approach. The ad hoc `sf_20mm_s` = 0.5 × 0.143 / T, a pull-out torque that halves at 20 mm/s per the actuators.md speed curve, and `sf_hold_powered` = 0.143 N·m holding / T are documented here.

---

**Note 2026-11-23 (wrist camera fitted, `cad/src/arm_so100.py` rev 3):** the real wrist camera is **37 g** (board 22 g +
printed cup 12 g + screws/tie/VHB 3 g) at gripper (−3, −26, −47) mm, not the 25 g at (0, −40, 20) booked in `loads_b.py`
(so the "+25 g" was already in every SF above, but low). Re-run with the same poses and model (`wristcam_sf.py`, ×1.2 mass,
11 V hot, inside the R8 band ≤ +15 mm): front row 0.25 kg static **3.14 → 3.09**, dynamic 2.90 → 2.85; deep row 0.05 kg
static 3.25 → 3.16; worst row change −5.2 %. Caps unchanged (static SF ≥ 3 holds). R7 now has its camera.

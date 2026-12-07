# floor_reach / CONCEPT 3: "simplest other idea" (2026-11-24)

**Verdict: REJECT both candidates.** Two "other" ideas were worked out with the existing box-model tooling:
- **3b LONG FINGERS** (most painless: 2 jaw extensions, nothing else on the robot changes; section 5, `long_fingers/`).
  It reaches the 25-50 mm board (11/12 at E 300 mm) and, as a bonus, the basket floor with today's bin (27/30, no feet).
  But it **breaks the 0.80 m high board** (1-4/12 at 0.25 kg for E 220-300; 0/6 even with a taller mast), cuts grip force
  to x0.18-0.22, and needs >= ~600 mm clear over the low board. No single E serves both the low and the high board.
- **3a low HELPER arm** (the backup SO-ARM100 on an outrigger; sections 1-4): picks from the low board but cannot hand
  the item to the basket at SF >= 3; lidar arc 274 deg.
The shortfall is vertical (75-170 mm). Docking, base-edge and mast-position tricks change only horizontal reach.
The only robust fixes lower the arm root (concepts 1 / 2).

All heavy runs were done on `gpu-4090` (RTX 4090 box) and `gpu-3060` (3060 box), in `~/autocart/proj_sync_c3` (3a) and
`~/autocart/proj_sync_c3lf` (3b), with `~/autocart/venv_cq` (u1 needs `LD_PRELOAD=$HOME/miniforge3/envs/autocart/lib/libexpat.so.1`).
Results were rsynced back here. **Everything is box-model**: SO-100 links are vendor-mesh point clouds and obstacles are boxes.
No real-mesh (VTK) run, no MuJoCo. SF uses the loads_tol model through `../arm_reach_down/armodel.py`: 11 V hot 2.29 N.m, arm mass x1.2,
37 g wrist camera, dynamic = + J x 3 rad/s^2. No project CAD, elec or sw file was edited.

## 1. Why not the cheap docking / base ideas (screen)
- **The deficit is vertical.**
  - Targets: TCP z 55-150 (board 25-50, items 50-120 tall, TCP 20 mm under the item top).
  - Today the arm gets down to gripper z ~225 at most. The arm reaches ~207-220 mm below its base, and the base bottom is at z_arm + 132 >= 432.
  - So it misses by 75-170 mm.
- **Dock closer, cut-back base edge, shelf under the arm, mast at the shelf edge:** each changes only the horizontal reach k. **FAIL.**
- **Longer printed fingers:** the extension would have to be ~+170 mm. That cuts jaw tip force to ~0.35x and fouls the camera view, stow, basket and table. Rejected (estimate, not run).
- **Manual re-pin or a second short lift:** either a human in the loop or a second actuator. That is concept 1 under another name.
- **Earlier side-saddle / hang attempt** (`hang_model.py`, `hang_study.py`, `side_aux.py`, `mc_envelope*`):
  - Left in this folder by an interrupted earlier run that executed on the Mac.
  - It duplicates concept 2's `drop`/`inv` mounts.
  - It is **not used** as evidence here.

## 2. The concept tested: low HELPER arm
- **Arm:** the backup SO-ARM100, upright.
- **Position:** pan axis (374, yp) with yp 40-125 (in front of the bin, y > -27). Base bottom z 130, yaw 0.
- **Mount:** a 2020 beam bolted to the +X side-rail outer face, with 2 cast corner brackets (spares), and an 8 mm printed plate flush with the base front (x 400).
- **Main system:** lift, stage and main arm unchanged.
- **Docking:** for low picks the robot docks with the item at y = yp instead of -110 (software offset).
- **Mass:** +1.20 kg (arm + hardware).

Mount screen (`c3_screen_*.json`, `c3_summ_screen.py`):
- Grid: 54 mounts, xp 340/355/370, yp 60/100, zb 130/165/200, yaw 0/-30/-60.
- Results:
  - All reach every open-shelf target geometrically.
  - SF is the limit, and it improves only with xp.
  - xp is capped at 374 by the shoulder front (x 409.8) against the dock band (face 410).

## 3. Results (helper 374 / 40 / 130 / 0 unless stated)

| Check | Result |
|---|---|
| Low board, open shelf, face 420, dy 0 (`c3_low_374_40_130_0.json`) | 11/12 pass. Worst case (board 25, 50 mm item, d 100, 0.25 kg, TCP z 55): **static 2.92 / dyn 2.68 (FAIL, 3 % short)**. d 50: 4.25 / 3.83. Deep row (d 150, 0.05 kg): 3.46 / 3.25. Links >= 5 mm, board >= 5.1 mm |
| Dock band | face 410: all pass (corner case 3.17 / 2.90). Face 425: corner case 2.81 / 2.58 |
| Lateral dock error dy +-40 | corner case 2.52-2.61 (FAIL); the other 6 cases pass |
| Board at z 350 above the low board | **0/12**: the elbow rises to z 328-379 over the shelf. Needs about 385 mm clear above the floor |
| zb 98 variant (`_98_0`) | corner case 3.23 / 2.99 passes, but 120 mm items on the 50 board fail (no clear pose at d 50; 2.57 at d 100) |
| yaw -30 variant (`350_40_130_-30`) | shelf worse: corner case 2.52; 23/68 overall |
| **Helper into the basket** (`c3_bin_*`) | yaw 0: **0/30 reachable** (pan +-115 deg; the bin lies behind the pan axis). Yaw -30, main lift parked at z_arm 700: 1/30 at SF >= 3; with feet: 0/30 |
| **Helper onto a transfer pad** (`c3_tray_*`, `c3_handoff_*`) | 35 mm walls: 0/18 (jaw / camera clip the walls). 12 mm lip pad: best static **2.51-2.56** at floor 205 (below the bin rim, so not buildable); none at floor 230 |
| Main arm onto that pad (floor 230) | 17/18 at static >= 3, dynamic 2.47-3.17 |
| Transfer chains, low board to pad (`c3_chain_*`) | **0/8**: straight retract IK-flips over the pan axis; the 350 board blocks |
| Stow (`c3_aux_*`, `c3_stow_tray_*`) | 31 folded poses clear the outrigger (>= 3 mm) and robot (>= 21 mm), stow SF 4.0-4.7. Every one sweeps the pad volume (-2 mm walls, -13..-30 mm vs a 120 mm item) |
| Lidar plane z 185 (lidar.py method) | helper base crosses it: arc 299.3 -> **274.1 deg (FAIL)** with today's bin; 317.6 -> 292.4 deg with the pending basket feet |
| Push-tip (closed form, 17.7 N scaling, 4 kg in the bin) | R rear caster - R wheel edge 18.1 -> **16.6 N (< 17)**; R wheel - front caster 20.5 -> 18.3 N; rear edge 17.7 -> 21.0 N |
| Elevator (10 deg skew, robot-frame outline) | arm-side lateral extent 418.8 -> 442.8 mm on one leg (+24 mm). Jamb clearance ~87 -> ~63 mm (estimate) |
| Main arm vs the stowed helper | verified main samples: reshelve chains >= 162 mm, 30-cell cover grasps >= 33 mm. Generic main poses at pan +90..115 deg, r 339, z_arm 300 hit it (-5 mm): needs a software keep-out |
| High board, table, unload anywhere, stow / drive of the main arm, cable lengths | unchanged (main system untouched). Unload still needs the pending basket-feet proposal: 0/30 cells today |

## 4. Files
- `c3model.py`: helper mount model. It dispatches robot_b.mount_T between the helper and the main arm, and holds the obstacles.
- `c3_study.py`: `screen`, `low`, `bin` runs.
- `c3_chain.py`, `c3_tray.py`, `c3_handoff.py`, `c3_aux.py`, `c3_stow_tray.py`: the other checks.
- `c3_summ.py`, `c3_summ_screen.py`: light summaries.
- Results: `c3_*.json`; logs: `*.log`.

## 5. Concept 3b: LONG FINGERS (`long_fingers/`)
**Idea:** keep everything as it is today: stage, lift 300-960, upright SO-100, today's bin on the drawer, today's -Y cable loop.
Only the two jaws change: both fingers get an extension E along the approach.
- Build: 10x10x1 aluminium square tube, clamped to the vendor jaws with printed clamps and TPU pads. A PETG 10x18 finger
  deflects ~21 mm at 7 N over 300 mm, so it would be useless. The tube deflects ~1.9 mm.
- Modelled as 2 bars in the gripper frame plus 60 g at their centroid (`lf_model.py`). Runs use `../arm_reach_down/reach.py`
  through `lf_run.py`, with mount 'up' (today) and `LOOP=old`.
- Checks: links >= 5 mm from robot/shelf, >= 3 mm from the board / bin, plus the pre-grasp / lift-out path.
- SF rule: 0.25 kg if d <= 100, else 0.05 kg; static >= 3 and dynamic >= 2.

| Check (box model) | E 220 | E 260 | E 300 | Today (E 0) |
|---|---|---|---|---|
| Low board 25/50, open (850 board overhead), face 420: reach / +SF | 12/12 / 8/12 (all d 100 fail, 2.52-2.97) | 12/12 / 10/12 | 12/12 / **11/12** (b25 h50 d100 2.82/2.09) | 0/12 (gripper >= z 225) |
| Low board, docking band (face 410/425, dy +-40) | - | - | 32/32 / 24/32 (all 8 misses at d 100: 2.44-2.82; every d 60 passes) | - |
| Low board with a 350 board above it | 0/12 | 0/12 | 0/12 (fingers need ~600 mm clear over the item) | - |
| **High board 800/850** (+SF) | 4/12 | 2/12 | **1/12** (9/12 reach) | 11/12 |
| High board with a hypothetical taller mast (z_arm <= 1500) | - | 0/6 | 0/6 (800: 2.0-2.8 static) | - |
| Basket, today's bin (floor 114, 90 walls), today's loop, 50 mm item: reach / +SF | 4/6 quick cells | 24/30 / 21/30 | **29/30 / 27/30** | 0/30 |
| Table place (T 720/760, edge 340/420, 100/200 in) | 4/8 (all 100-in pass; 200-in fail) | 3/8 | 3/8 (100 in 2.99-3.42; 200 in 2.05-2.84) | basket_feet: 100 in 4.0-5.0, 200 in at x420 2.0-2.3 |

- **Grip.** The moving jaw is a lever about its pivot (-20.2, -24.4) in the gripper frame. The lever grows from 63.6 mm to
  283.6 / 323.6 / 363.6 mm, so pad force drops to x0.22 / 0.20 / 0.18.
  - At hot stall, the pad force goes from 36 N to 8.1 / 7.1 / 6.3 N.
  - Grip SF on 0.25 kg at full stall torque, 2 mu F / m g: today ~15 at mu 0.5. E 300: 2.6 at mu 0.5, 4.6 with TPU pads (mu ~0.9).
  - That is about 2.3 at a 50 % torque limit.
- **Stow.** Today's stow pose fails: the fingers hit the spine (-9 mm) and the tips drop to z 124-163, below the lidar plane.
  New stow poses (`lf_stow.py`, r 0, z_arm 300):
  - E 300: q (0, 0.292, -2.094, 1.2, 1.571). Clear 27.5 mm (lower arm vs mast). Envelope x -116..349, y -150..-38, z 448..834
    (today 421..601), inside the stage's plan. Hold SF 3.95.
  - E 260: q (0, 0.292, -1.309, 1.2, 1.571). Top z 738, hold SF 4.54.
  - Coarse 13-step grid only.
- **Tip** (`lf_stab.py`, 4 kg in the bin):
  - CG (28.2, -56.0, 253.9) -> (26.2, -56.1, 259.1).
  - Weakest edge (rear) 0.449 -> 0.439 g. Its margin is unchanged (113.9 vs 114.0 mm), so push-tip stays ~17.7 N.
  - Worst low-board pick pose: 0.414 g.
- **Lidar / elevator / thresholds / cables.** Nothing goes below z 448 in stow, so the lidar arc stays 299.3 deg (today's bin).
  The stow stays inside today's plan envelope (stage nose x 397), and mass is +0.06 kg. No new joint or cable: the stow joint
  angles are inside the full-range chord sweep the wrist-camera and servo leads were cut to.
- **Why REJECT.** The high board at 0.80 m is a hard requirement.
  - Today it passes 11/12. With long fingers it drops to 1-4/12 at 0.25 kg.
  - The low board needs E >= ~260-300 for SF at d 100. The high board needs E ~0, and a taller mast does not rescue it.
  - Also: x0.18-0.22 grip force, ~300 mm aluminium fingers on the vendor jaws, a 0.6 m clear-height condition on the shelf,
    and the wrist camera sees the item ~300 mm further down the fingers.
  - It would be acceptable only if the team dropped the high board, or capped high-board items at ~50 g. Even then, at
    0.05 kg on the 800 board, E 300 and E 260 pass 3/6 and E 220 passes 6/6. E 220 in turn fails the low board at d 100.
- Files: `lf_model.py`, `lf_run.py`, `lf_stow.py`, `lf_stab.py`. Results: `lf_E*_*.json`, `lf_stow_E*.json`, `lf_stab_E*.json`, `run*.log`.

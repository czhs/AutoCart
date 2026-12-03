# Floor-reach decision summary

## Recommendation
Build **Concept 1a, "Lift to the floor"**. A new hanger, about 180 mm long, is bolted to the lift carriage. The whole telescoping stage and the SO-100 hang from it, 180 mm lower than today. Move the basket to the **+Y side** and make it **narrow** (about y -30..60, roughly 240 x 90 mm).

Reject Concepts 2 and 3:
- **C2 (arm mounted low and reaching down):** it fails "basket anywhere". It reaches 1/30 cells with today's bin and 14/30 with the bin on feet. It also changes the arm's whole collision envelope, needs a -75 mm offset on every dock, and has carrier roll that nobody has analysed.
- **C3 (long fingers or a helper arm):** long fingers fail the 0.80 m high board (1/12 vs 11/12 today) and cut grip force to about 0.2x. The helper arm cannot hand items to the basket and cuts the lidar arc to 274 deg.

C1a is the only concept that passes the low board, high board, tables and driving. Its one partial result is the basket, and that has a cheap fix that has not been run yet. So "meets all requirements" is still a forecast. It holds only once the narrow-bin run and the day-0 bench checks pass.

## What changes vs today
| Area | Change |
|---|---|
| Mast, screw, lift motor, driver, electronics, BOM | **No change.** The BOM stays at $494.87. |
| Hanger | New stiff drop hanger: a 2040/2020 offcut with gussets on the existing 4x M5 carriage pattern. Use metal or extrusion, not plain PETG. It carries about 6-7 N·m. Slot it so the drop can be tuned ±10 mm. |
| Stage | Cut the carrier_u; move the home switch and striker up 40 mm. Replace the free cable loop with a 10x15 drag chain. Extend the 12 V and USB leads by about 220 mm. |
| Basket | Moves to +Y on a tray with 4 standoffs over the laptop. Walls are cut to 40 mm and the funnel lip is removed. |
| Software | Lower lift window (soft bottom z_arm ~300-305). A dock standoff per board (low board ~385-410, high board 410-435). Pan up to 90 deg into the basket. |
| Cost | About $10-20 in team purchases: drag chain ~$8, offcut or plate, T-nuts and brackets, ~1 m of lead. |
| Printing | About 6-8 h of PETG: gussets, bin tray, standoffs, switch brackets. |
| Build | About 1-1.5 days: hanger 3 h, carrier cut and switch move 1 h, drag chain 2 h, bin tray 3 h, re-wire 2 h, re-home and dock tuning 3 h. |
| Reversible | Yes. Unbolt the hanger to get today's robot back. |

Variant C1b (lift motor moved to the mast top) adds nothing at the bottom and costs a screw recut plus a steady bushing. Skip it unless the real high board is above 0.80 m.

## How C1a meets each requirement
| Requirement | Result | Basis |
|---|---|---|
| Floor shelf, 25-50 mm board | **PASS**, with conditions. Reach 47/48; the miss is face 370, 25 mm board, 120 mm item. Safety factor (SF) passes inside a dock window of face ~385-410 (worst 2.91/2.63, the rest ≥3.03/2.51). At today's dock band (410-425) the 0.25 kg depth-100 cells fail narrowly (2.58-2.99). | Box model + real mesh |
| ↳ Headroom | Needs **more than ~500-520 mm clear above the bottom board.** A second board at 330 or 420 mm fails every case. This applies to any top-down SO-100, not just C1. | Box model |
| High shelf, 0.80 m | **PASS** 12/12 at z_ref 750, which is 30 mm below the top of travel (min SF 3.15/2.82). It must use the top ~30-60 mm of lift travel. A 0.85 m board was not tested. | Box model + real mesh |
| Basket "anywhere" | **PARTIAL.** Reach is 30/30, but only 12/30 cells hold 0.25 kg. Max payload by row, near to far: 0.51 / 0.33 / 0.22 / 0.13-0.15 / 0.06-0.08 kg. A narrow bin keeps only the two near rows, which is meant to make "anywhere" true. That has not been run. 120 mm items were checked only at first-feasible (4/30). The old -Y bin is unusable. | Box model; bin is a box |
| Tables 720/760 | **PASS** ~100 mm in from the edge (3.48-5.2). At 200 mm in it is light items only, same as today. | Box model |
| Stow / driving | **PASS.** Stage at z_ref 150; the lowest part is at z 195. The robot's centre of gravity is 23 mm lower. | Closed form |
| Lidar (≥287 deg) | **PASS** while driving: about 310-317 deg with the standoffs. While docked at a low pick it drops to 272-285 deg; the robot is stationary and Nav2 is paused. | Closed form |
| Tip | Push-tip 19.0 N, PASS (≥~17 N). Static tip with 4 kg in the +Y bin falls to 0.30-0.32 g at the front-right edge (rear edge 0.38 g). This is lower than today but well above braking. | Closed form |
| Elevator / thresholds | Footprint and casters unchanged; nothing hangs below z 195. Not re-simulated with the +Y basket load. | Estimate |

## Verified vs box model
- **Real-mesh check:** 113 poses run against the real base, mast, head and stage CAD. Every pose clears by at least 13.9 mm, and none is under 5 mm.
- **Box model only:**
  - all safety factors and reach counts;
  - the bin, shelf, table, hanger and drag chain (none exists as CAD yet);
  - several basket poses with link margins of 0.1-1 mm.
- **Never run:**
  - continuous transfer paths (only start and end poses and straight lift-outs were checked);
  - MuJoCo or other dynamics;
  - simulation of dock scatter against the per-board standoffs;
  - the narrow bin;
  - hanger flex.
- **Corrections from the review:**
  - The 385-410 dock window rests on two sample points from two different runs.
  - The solver's safety factor scatters by about ±0.3, so treat any value from 2.9 to 3.1 as marginal.
  - The mast-foot check lists the hanger at 0.0 mm from the carriage adapter and 0.2 mm from the fasteners (bounding box). This is probably just the bolted joint, but confirm it in CAD.

## Main risks
1. **Bottom-stop margin.** Every low pick runs at the hard floor: 5 mm to the electronics tray and 1.5-2 mm from the hanger to the lift motor and foot. Hanger sag or a homing error uses this up. If the part at z 160 is small, moving it buys margin.
2. **Both ends of lift travel are in use.** A real high board at 0.85 m would probably force C1b.
3. **Shelf headroom.** A typical 300-400 mm bookcase pitch fails.
4. **The laptop is trapped** under the bin tray with 2.9 mm clearance, and heat was not checked. Options: run it headless over SSH, or hinge the tray.
5. **Hanger stiffness.** Any droop adds to the existing 13-20 mm at the tool tip.
6. **Dock accuracy.** The dock has to land inside a ~25 mm window per board, which is unproven.

## Day-0 checks before printing
1. Measure the demo shelf. You need a bottom board of 25-50 mm, the next board more than 520 mm above it, and the high board at 0.80 m.
2. Mock the hanger from an offcut and jog to z_arm 300-305. Check clearance to the lift motor, foot, bottom stop and tray, and check that homing repeats.
3. Hang 2 kg at full reach (r 339), including at pan 90 deg. If added droop is over about 3 mm, stiffen the hanger first.
4. Hand-jog one low pick (25 mm board, 50 mm item, 100 mm deep, face ~398) and one high pick (120 mm item at z_arm 930).
5. Make a cardboard mock of the narrow +Y bin. Try the near rows and check laptop access.

## Decisions for you
1. **Shelf.** Will the demo shelf have more than ~520 mm clear above the bottom board, and is the high board at 0.80 m, not 0.85 m? If not, no concept works as studied; at 0.85 m, C1b comes back.
2. **Basket.** Choose one:
   - **Recommended:** a narrow bin (y -30..60, about half the area), where every cell takes 0.25 kg.
   - The full +Y bin with a software rule that the far rows hold light items only (0.06-0.22 kg).
3. **Laptop.** Accept running it headless or putting the bin tray on a hinge, or move the laptop out from under the bin.

Study files are in `cad/out/floor_reach/`, in the folders `lift_to_floor/` (C1), `arm_reach_down/` (C2) and `low_base_alt/` (C3).

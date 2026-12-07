# Open decision: how to mount the SO-100 arm

The rest of the robot is designed. This is the one mechanical choice the team still needs to make.

## The problem

New requirements: pick from and place onto a shelf 25-50 mm off the floor, reach anywhere in the basket, and put items back on tables and shelves.

With the arm mounted upright on the telescoping stage, as in the current CAD, the lowest the gripper gets is about 225 mm off the floor. So it can't reach the floor shelf or the bottom of the basket.

## What we learned

- With a 0.25 kg item and the gripper pointing down, the SO-100 grips strongly only within about **20 cm** of its base (about 25 cm at reduced servo margin, 40 cm for very light items). The stage is what lets it reach across the basket and into a shelf.
- The stowed arm does not need to fit back inside the robot's footprint.
- Power-off lift falling is accepted, so no brake is needed.

## Options studied

All numbers come from `cad/out/floor_reach/arm_reach_down/` (box model: gripper position, servo strength and link collisions). SF means static servo safety factor; the target is 3 or more.

| Option | Floor shelf | Basket | High shelf / tables | Notes |
|---|---|---|---|---|
| Upright on stage (current CAD) | no | no | yes | lowest gripper about 225 mm |
| **Upside down under the stage carrier** | 12/12 | 30/30 | from the side only; SF 1.4-1.9 | simplest change; a small C-shaped hanger |
| Front drop plate (180 mm down, 200 mm forward) | 12/12 | **0/30** (also 0/30 at 150 mm down) | 6/6 at 800 mm; 50 mm items at 850 | ruled out: the arm hits the stage belt, spine and end cap, and its own plate, reaching back into the basket; also a long lever off the mast |
| Basket raised on feet | no | 29/30 | yes | doesn't solve the floor shelf |
| Longer printed arm segments | no | yes at +60/+60 mm | - | still misses the floor at +100/+100 |
| Mast at the front, no stage | depends on driving | basket must sit within about 20 cm of the arm | depends | deletes the stage; the robot drives to position the arm |

Rejected by the team: a drop hanger, a second arm, and mecanum wheels (two drive wheels are kept for doorway thresholds).

## Visuals

- `cad/out/floor_reach/arm_reach_down/reach3d/index.html` is a rotatable 3D reach volume for the front drop plate (ruled out; it shows gripper reach only, not link collisions). Serve the folder (`python3 -m http.server`) and open it.
- `cad/out/floor_reach/SUMMARY.md` and `reach_map_front.png` give the 2D maps.

## Suggested next step

Pick between **upside down** (smallest change, weaker on high shelves) and **front mast with no stage** (simplest robot, needs a new base layout). Then re-run the reach study for that layout.

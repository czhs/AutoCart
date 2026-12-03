# Bimanual two-rail lift: concept (2026-11-24)

> **Status: concept only.** No project CAD, electronics or software file was edited. Everything here uses a **box model**: simplified CadQuery parts at real dimensions, today's rev H2 base meshes, and SO-100 URDF meshes posed by IK. Collision checks test mesh vertices (every 3rd one) against boxes. No dynamics were run and no servo torques were checked. Nothing was built.

![overview](renders/overview_iso.png)

Contact sheet (4 poses x iso / front / side / top): `renders/contact_sheet.png`.

## 1. What it is (the user's idea, in the XLeRobot spirit)

The torso stands on the **-X side** of the base. Both arms sit **side by side and face +X**, which is the shelf, table and basket side. The basket rides **between and just under the arms**, and a fixed head sits on top.

| Element | Concept |
|---|---|
| Side rails | **2 x 2040 x 1000 masts** on the **outer face of the left side rail**, one on each side of the left wheel (y -150..-110 and 85..125). This keeps them clear of the laptop and its clips, which block the old mast line. A 2020 crossbar joins the tops (z 1070-1090). |
| Screws | **2 x TR8x8**, one just inboard of each mast. Each hangs from its own **NEMA17 at the top** (shaft down, coupler, 2x 608), as today's TR8x8 lift but x2. The free bottom end stops at z 150, above the laptop clips. With the motors at the top, the bridge can come right down to the deck. |
| Drive | **2 motors, 2 TMC2209, ONE shared STEP/DIR.** Each side has its own EN and home switch, so homing squares the bridge (standard dual-Z). See section 2 for why one motor + GT2 belt is rejected. |
| Bridge | 2040 beam along Y on 2 V-wheel gantry plates (4 wheels each, pairs 124 mm apart), plus a printed nut block per screw. |
| "Forearms that slide" | **2 x 2020 spines** (349 mm, x -149..200) cantilevered from the beam at y -125 / +100. Each has a carrier, NEMA17 and GT2 belt: today's stage, shortened, x2. Pan-axis travel is x -73..155. Nothing ever passes the base edge (x 200). |
| Basket | The **owned 240 x 170 bin, walls cut 90 -> 55 mm**. It hangs between the spines on 2 printed rails, with its rim at spine-top height. **It moves with the arms, so it is reachable at every lift height.** |
| Arms | 2 x SO-100 with base yaw 90 (pan-zero = +X), base bottom = spine top + 24. Pans are 225 mm apart. |
| Head | Fixed head (simplify option C) on the crossbar centre, tilted 40 deg down toward +X. Top at z ~1200 (today ~1300). |

Heights (z_s = spine top):
- Low stop **210**. The limits are the gantry plate bottom at 140 and the bin bottom at 155 over the laptop (137/139), and the slider motor at 148 over the electronics tray (141).
- Drive **300**. Every bridge part is above the 185 lidar plane.
- Top stop **905**.
- Pan axis reaches x 155.

## 2. Decisions

**Arms face sideways (+X, parallel docking as today), not forward.**
- Docking, tags, Nav2 docking primitive and the mission stay as they are. The base drives along the shelf and stops; leaving means driving forward, with no nose-in or back-out.
- Facing forward, the front catch caster (y 160-201) and the lidar (y 206-275) would sit between the arms and the shelf. That adds ~75 mm to every reach and puts the arms' work zone right over the lidar.
- The base is 450 mm long in Y but only 400 wide with wheels at the sides. The two arms side by side (225 mm apart) and the bin between them fit along the long side.
- In the reference picture's terms, "front" is simply +X.

**Two screws + two motors (the user's idea), not one motor + belt, and not one central screw.** Torque decides it.
- Model: scaled from sim/reports/lift_tr8x8.md at 48 mm/s, 0.8 A, 12 V, pull-out 0.152 N*m, mu 0.10-0.20.
- Moving mass:
  - 4.6 kg empty (bridge 0.94, sliders 1.0, carriers 0.44, bin 0.45, 2 SO-100 at 0.83 each, motors 0.56).
  - 6.6 kg with 1.5 kg in the basket + 0.5 kg held.
  - 9.1 kg with 4 kg in the basket.

| Lift SF at 48 mm/s, 0.8 A | empty 4.6 kg | 6.6 kg (nominal) | 9.1 kg (4 kg basket) |
|---|---|---|---|
| **2 screws, 2 motors, shared STEP** (27.7 / 37.5 / 49.7 N per screw) | 2.5-3.2 | **1.8-2.3** | 1.4-1.8 (1.0 A: 1.6-2.1, or 32 mm/s) |
| 2 screws, 1 motor + GT2 belt | 1.2-1.5 | **0.9-1.1, fails** | 0.7-0.8 |
| 1 central screw, 1 motor | 1.4-1.7 | **1.0-1.25, fails** | 0.7-0.9 |

A single-motor lift would need TR8x2 (12 mm/s, the Build18 fallback) or a 2:1 belt reduction (24 mm/s).

Racking risk with two motors: if one motor loses steps the bridge racks. The mitigations are re-homing per side (squaring) and the stiff 2040 beam. This is unverified: it needs a bench test with an offset load.

**Basket walls cut to 55 mm and bin x -105..135.** This lowers the low stop and lets both 25 and 50 mm boards work. It also lifts basket coverage from 20/30 to 24/30 (section 3).

## 3. Feasibility numbers (box model)

| Check | Result |
|---|---|
| **Floor shelf** (dock face x 215, 50 mm cube 40-100 mm in, low stop z_s 210, the board above at 420 as an obstacle) | **25 mm and 50 mm boards: 11/12 cases OK**, clearance 6.6-7.6 mm, top-down or 20 deg tilt, pan x 125-155. Lowest TCP **z 35** at face + 40. Links stay under z 374 inside the shelf (board above at 402). With the uncut 90 mm bin (low stop 235) the 25 mm board fails: lowest TCP z 60. |
| **High shelf** (800 board, 360 headroom, 60 / 100 mm in) | OK for **z_s 640-900**. Render pose: z_s 660, pan x 130, clearance 7.6 mm. |
| **Table place** (top 720 / 760, edge at x 215, 50 mm item) | Top-down placement is kinematically OK **50-250 mm in from the edge** with z_s at top + 30..110. **The R1 load limit (230 mm shoulder-to-TCP) caps loaded places at ~200 mm in.** |
| **Basket coverage** (6 x 5 grid, 50 mm cube on the floor, top-down or 15/30/45 deg tilts, 3 mm from walls, spines and carriers; slider free) | **24/30 cells by either arm, 14/30 by both.** Misses: the whole -X end row (x -77). Those cells sit beside and under the arm bases, and the SO-100 cannot reach steeply down next to itself. Also 2 +X corners. Fix: a printed divider ~50 mm in from the -X wall (dead strip) plus a 20-30 mm nudge for the corners. The 90 mm bin at x -145..95 scored only 20/30. |
| **Bimanual overlap** (TCP reachability only, no orientation or collision) | Each arm ~230 L. **Overlap 132 L (57 %)**, the same at any slider position. Over the bin: 12-24 L; outside the base (x > 215): 13-67 L depending on the slider. Render pose: both arms grip one 320 x 70 x 70 item top-down 225 mm apart (clearance 16.5 mm). A side squeeze of a box between the arms is **not** reachable: the 5-DOF arm cannot point its fingers along Y that close to its own pan. |
| **Total mass / CG** | 15.5 kg empty (today 12.7). CG in the drive pose (-64, -4, 320). CG height 291-476 depending on lift and basket. |
| **Push-tip**, closed form M g d / h at a 0.9 m push (this method gives today's rear edge 17.9 N vs the 17.7 sim) | The rear edge improves to 28-36 N. **The weak edge moves to front caster - L wheel**, because the torso is on the -X side: margin 84-108 mm. **Empty: 14.2 N in the drive pose, 16.3 N high pick, 16.5 N floor pick, 17.4 N bimanual; with 1.5 kg in the basket: 16.5-19.7 N.** That is below the ~17 N line when empty. Lateral tip accel is 0.22-0.39 g (today's worst 0.39). The cheapest fix is ~1.5 kg of ballast low at the right-front, worth about +1.3 N/kg, or moving the battery that way. **Re-run M1 before committing.** |
| **Lidar** (bbox method, same as base_report: today 300.4 deg clear) | **Drive / high / bimanual (z_s >= 300): 336.4 deg clear.** Only the 2 masts, screws and foot brackets cross z 185; the old bin and mast keep-out are gone. **Bridge low (floor pick, z_s 210-300): 235.8 deg.** The bin and spines block -142..-30 deg (rear-right). Rule: the base drives only with z_s >= 300, and docks first at 300. While the bridge is low, a laser angular-bounds filter keyed to lift height masks that sector (base stationary). |
| **Footprint** | Everything stays inside today's base envelope (x +-200, y -205..245). Masts reach x -195, spines end at x 200, stowed arms span x -155..41. Elevator footprint unchanged at 400 x 450; height ~1.2 m (today 1.3). |

## 4. Parts, print, build, cost (estimates)

| | Today (mast + stage + head) | Concept |
|---|---|---|
| Printed | 35.0 h mast (13 parts) + 34.6 h arm platform (15) + 19.6 h head = **~89 h** | 2 mast feet/gussets, 2 lift top blocks, 2 nut blocks, 2 carriers, 2 decks, 2 slider motor plates + 2 idler caps, 2 bin rails, fixed head, 4 switch clips: **~45 h** |
| Steppers / drivers | 2 NEMA17, 2 TMC2209 | **4 NEMA17, 4 TMC2209** (+1 motor, +2 drivers) |
| Screws | 1 TR8x8 | **2 TR8x8** (+1) |
| Extrusion | 2040x1000, 2020x500 spine | **2 x 2040x1000**, 2040x295 beam, 2 x 2020x349 spines, 2020x275 crossbar |
| Arms | 1 SO-100 (+ backup) | **2 SO-100: the backup arm becomes arm B, so there is no spare arm left** (many spare servos remain) |
| GPIO | | about **+5** (2nd EN, 2nd lift home, 2nd slider STEP/DIR/home). Head pan removal frees 2, and GPIO14 is spare. Check against the pin map. |
| USB / 12 V | | +1 SO-100 bus adapter and +1 wrist camera, so the hub needs 4 ports (or chain both arms on one bus, IDs 1-12). Two arms double the 12 V peak: check F7. |
| Team purchase | | ~$70-90: 2040x1000, TR8x8 + nut, NEMA17, 2 TMC2209, GT2 belt/pulley/idler set, 16 V-wheels if the owned stock is short, couplers, 608s, switches |
| Hands-on build | | ~18-20 h mech/elec, plus ~2-3 days of detailed CAD, ~1 day of firmware (2nd slider axis, dual-EN homing), plus the bimanual software (2nd arm driver, coordination). That software is the largest item. |

## 5. Open items / honesty

- These are box-model reach checks only. Still to do:
  - SO-100 joint torque at the floor (shoulder_lift 3.3-3.5 rad, near its 3.5 limit) and table poses.
  - Real chain/path planning between poses.
  - Deflection of the 349 mm spines and the 2-plate bridge under ~10 N*m.
  - Bridge racking with two motors.
- The tip numbers are closed form; M1 (MuJoCo) must be re-run. The weak edge is new (front-left) and is below ~17 N when empty.
- The floor pick assumes an open shelf with the next board >= 402 mm. The table check models the top only (no apron or legs).
- **The renders show the 40 mm board.** The 25 mm board result comes from the variant study (`study_variant_v55.json`).
- `study_raw.json` was run on the first layout (90 mm bin, low stop 235). Its high, table and overlap results still hold for the final layout. Floor and coverage are superseded by `study_variant_v55*.json`.

## Files
- `renders/<pose>_{iso,front,side,top}.png` for pose in `stow_drive`, `floor_pick`, `high_pick`, `bimanual`; plus `renders/contact_sheet.png` and `renders/overview_iso.png`
- `bimanual_stow_drive.step` (concept frame, no SO-100); `mesh/<pose>/*.stl` + `parts.json`; `poses.json` (joint values + link matrices); `numbers.json`; `study_raw.json`, `study_variant_v55.json`, `study_variant_v55_x40.json`
- `scripts/`: `bim_model.py` (layout + checks), `bim_study.py`, `bim_variant*.py`, `bim_poses.py`, `bim_cad.py` (CadQuery), `bim_render.py` (Blender 4.2 Cycles), `bim_sheet.py`. Run on gpu-4090 in `~/autocart/proj_sync_bimanual/`.

# Basket on feet + SO-100 yaw (2026-11-23) — PROPOSED, pending user approval

User direction: keep the stage; raise the basket on feet so the arm can reach anywhere in it; consider turning the SO-100 base
toward the basket. All checks use the **current module geometry** (`arm_so100.patch_robot_b()`: universal carrier, rest post,
P-clips, 5 mm nose, wrist camera) and the box model + thresholds of `paths_b.py` / `bottom_frame_reach.py`. Scripts are in this
folder. No CAD file was edited; a PROPOSED block was appended to `cad/src/spec.py`.

## 1. Answer

| | Today | Proposed |
|---|---|---|
| Bin floor top / bin bottom | z 114 / 110 | **z 230 / 226** (raise **+116 mm**) |
| Bin walls / rim | 90 mm / z 204 | **cut to 40 mm / rim z 270** |
| Under the bin | drawer sled | **4 printed PETG corner feet** on the sled corners (30 x 30 post, 116 tall, 4 mm L lip 15 mm tall outside each bin corner, 2x M3 into the sled) |
| Funnel lip | clip-on | **deleted** (items are placed, not dropped) |
| Stage cable loop | free loop, plane y -158.5 (-Y face) | **same loop moved to the +Y side, plane y +12** (2 small printed outriggers) |
| SO-100 base yaw | pan-zero = +X | **unchanged (0)** |

Two things the earlier tray study did not show:
- **Feet alone (uncut bin) do not work.** With 90 mm walls the rim (z 320 at floor 230) is 7 mm under the carrier underside
  (z_arm + 27 = 327 at z_arm 300), and the walls block the approaches: **15/30** cells. The carrier alone caps the uncut floor
  at z <= 227, where reach collapses (8/30 at 220). Hence the 50 mm wall cut (saw / hot knife; 10 min).
- **The old cable loop hits the raised bin.** It sags to z 268 over the bin at r 240 (z_arm 300) and crosses the -X wall below
  the rim (-10 mm). Mirrored to y +12 it never passes over the bin: >= 30 mm to the +Y wall after the bundle half-width, lowest
  point z 219 (above the 185 lidar plane), no stage part within 15 mm. Shape, sag and length are exactly today's.

## 2. Basket coverage (`cover.py`, `cover_results*.json`)
6 x 5 item centres (25 mm in from the walls), 50 mm item (TCP at mid-height), z_arm 300, stage r free, straight down then
15/30/45 deg tilts; links >= 3 mm from every box (2 mm to the bin floor); the loop + 25 mm swing is an obstacle.

| Floor / wall (rim) | Cells |
|---|---|
| today 114 / 90 (204) | 0/30 |
| 220 / 90 (310) | 8/30 |
| 230 / 90 (320), uncut | 15/30 |
| 240 / 50 (290) | 25/30 (x 270-300 corners vs the walls) |
| **230 / 40 (270)** | **29/30**. The miss (x 110, y -85: inboard end under the spine) is -1.3 mm vs the carrier: software nudges that item 20-30 mm |
| 230 / 40, 120 mm item | **30/30** (grasp higher on the item; tall items must still obey the band rule in section 4) |

Pan used by the basket solutions: **-35..+60 deg**; shelf and table: 0.

## 3. Yaw: keep 0
The pan axis rides at (41 + r, -110); the bin (x 85..325, y -200..-30) is **ahead of and below** it (+X), on the same side as the
shelf and the table. Pan-zero already faces the basket. Turning the base 90 deg only offsets the pan joint: the basket would need
-125..-30 (or +55..+150) deg against the +-115 deg limit, and every shelf/table move would sit at pan +-90. It would also need a
new deck (rotated 96 x 111 base, rest post, clamp bars) and re-verified chains. **No deck / bolt-pattern change.**

## 4. Reshelving library (`reshelve.py` -> `reshelve_poses.json`; copied to `gpu-4090:~/autocart/render/v2/`)
Film item 50 x 50 x 100 at depth 60 on the board; basket spots (item centre) (200, -160) and (260, -160). Same sampling / checks
as `paths_b.py` (links >= 5, held item >= 10, item vs own links >= 5, links + item vs the re-routed loop + 25 swing, stage vs shelf
>= 10, IK continuous) with the hollow raised bin and the jaw mesh at its sampled angle. **8/8 chains pass.**

| Chain (x200 and x260) | min link / item / loop / stage-shelf / stage-bin, mm | t, s |
|---|---|---|
| RS_low: basket -> 350 board | 5.5 / 15.0 / 111 / 31.8 / 57 | 34.6 |
| RS_high: basket -> 850 board | 5.5 / 15.0 / 111 / 23.0 / 57 | 55.4 |
| SB_low: 350 board -> basket | 5.5 / 15.0 / 111 / 31.8 / 57 | 34.9 |
| SB_high: 850 board -> basket | 5.5 / 15.0 / 111 / 23.0 / 57 | 55.7 |

- In the bin the jaws close along **X** (open away from the spine and the walls). The wrist rolls 90 deg once the item is above
  the spine/nose (RS) or over the basket spot (SB). Lift moves only at r <= 150. Items are placed 3 mm above the floor / board.
- Spot x 140 (-X end) fails (open jaw vs the carrier at the hover): use x 170..300 for 100 mm items.
- A 100 mm item is lifted out of the outboard band only (centre y -160 +- 5): it passes between the -Y wall and the spine.
- Static items taller than 87 mm must stay out of y -130..-58 (the carrier underside, z 327, passes over them at z_arm 300).

## 5. Shelf / table reach
- Shelf pick and place, both boards at the docking standoff (face 420, z_arm 300 / 800): verified inside the SB / RS chains.
- Basket -> table place (`table.py`, 50 mm item, top-down, raised bin + loop as obstacles): **8/8 OK**. Edge at x 340 (base
  tucked under): 100 mm in, SF 4.4-5.0; 200 mm in, SF 3.0-3.2. Edge at x 420 (docked like a shelf): 100 mm in, SF 4.0-4.8;
  200 mm in, SF 2.0-2.3 (only light items there). Unchanged by the raise (stage/arm unchanged; rim 270 is far below any table).

## 6. Stability, lidar, stow
- Tip (`stab.py`, base_report pentagon, 4 kg in the bin): static CG xy unchanged (+0.12 kg of feet); CG height 291 -> 319 mm;
  weakest edge (rear corner casters) tip accel **0.383 -> 0.347 g** (equiv. 21.0 -> 19.2 deg). Empty basket: unchanged (0.39 g).
- Bin on feet: 15 mm L lips at all 4 corners; the bin must rise 15 mm to escape. Lateral 0.5 g on 4.3 kg = 21 N over 4 posts:
  ~0.6 N*m at each post base, trivial for a 30 x 30 PETG L. Optional strap for curb drops; anti-slip mat for 40 mm walls.
- Lidar (`lidar.py`): bin bottom z 226 is above the 185 plane; only the 4 posts cross it: **clear arc 299.3 -> 317.6 deg**.
- Stow: lowest arm point z 421 (r 0..150), 151 mm over the new rim. Stage vs bin over all chains >= 57 mm.
- Drawer still pulls out (stationary, arm stowed: carrier x <= 41, bin x >= 82).

## 7. CAD changes (proposal only)
1. `base.py`: `BIN` floor 230 / rim 270 (walls cut to 40); new `bin_foot` (1 STL x 4, ~1.2 h each); delete the funnel clips;
   lidar blockers = 4 posts.
2. `arm_so100.py`: `PCLIP_FIX` / `PCLIP_MOV` to y +12 via 2 outriggers (stage bracket +Y face; under the deck +Y edge); `LEAD_L` 330.
3. `robot_b` consumers: `BASKET` floor 230 / rim 270, `LIP` none; drop legs L4-L6 replaced by place chains.
4. SO-100 yaw / deck: none.

## 8. Must be re-verified
- Real-mesh (VTK) clearance on the library and the 29/30 grid (box model here; the 5.5 mm link minimum is the jaw near spine/deck).
- Servo SF on the basket grasps (TCP z 255-310) with 0.25 kg; not run here.
- Loop re-route: bundle length to the bus adapter, outrigger stiffness, laptop/hand access on the +Y side.
- M1 push-tip and the elevator set with 4 kg raised; `base_sim_basket.py` retention with 40 mm walls.
- Film: `choreo.BIN_FLOOR_Z` 116.5 -> 232.5; drop chains -> place chains (`render_changes.json`).

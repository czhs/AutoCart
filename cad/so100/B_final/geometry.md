# B_final: geometry and reach, SO-ARM100 on the telescoping stage (rev 2)

> **CLOSE-OUT CORRECTIONS 2026-11-23 (supersede the matching text below; `plan/crosscheck.md` §6, `cad/src/spec.py` SO-100 CLOSE-OUT block).**
> 1. **Jaw axis.** The SO-100 jaws close along **CAD Y (along the shelf face), on the item width w** — not along X as written
>    below (sim `sim/reports/so100.md` §4, from the vendor meshes). Fixed pad 26.5 mm from the TCP; the descend now aims the
>    TCP **12 mm toward CAD −Y** of the item (open-gap centre). Item rule: **w 25-60 mm (venue ≤ 50)**, d 25-60 mm; capture ±10 mm
>    at w ≤ 50, ±5 mm at 60; 80 mm items fail. Every "≤ 80 mm along X (the jaw axis)" below is withdrawn.
> 2. **Drop legs.** L4-L6 run with the TCP ≤ 80 mm ahead of the pan axis (r_c = x_drop − 121, ≤ 150; high shelf: lower at the
>    old r, then stage out at z 300 = segment L3b) on an outboard line **y −200** (was 140 / y −260, which put the shoulder_lift at
>    static SF 2.1-2.4: integration v5 CR 1, sim CR-SO100-SIM3). Drop points x 150 / 210 / 270. `paths_b.py` 30/30 re-run
>    (`paths_run_closeout.log`, per-chain `loaded_torques`): 0.25 kg front row static SF ≥ 3.09 at ×1.2 mass, 0.05 kg deep ≥ 3.35.
> 3. **Docking** (sim CR-SO100-SIM2) is the open SO-100 blocker: Nav2 parks 64-77 mm wide; a dock / undock primitive is needed.
> 4. **E-stop:** the arm does NOT hold when the bus is cut (folds; item released). See spec `SO100_ESTOP`.


2026-11-22, rev 2 (applies the design review of rev 1). This is a design study: nothing outside `cad/so100/B_final/` was edited.

**Sources**
- Model and analysis: `robot_b.py` (imports `cad/src/{spec,base,mast,head,arm,common}.py` read-only). Results: `results.json` (full run, 5030 s).
- **New in rev 2:** `paths_b.py` → `paths_results.json`. Pick-to-basket waypoint chains with the held item modelled, plus headroom, head-camera line of sight and the drop strip.
- Docking-tolerance poses: `poses_b.py` → `poses_cache.json`, and `loads_tol.py` → `tol_results.json` (both re-run).
- Renders: `renders/` (all regenerated). Rev 1 files are kept in `_rev1_backup/`.
- SO-100 geometry: vendor URDF and STLs in `../vendor/so100_sim` (TheRobotStudio/SO-ARM100, Apache-2.0). Nothing new was downloaded, so DOWNLOADS.md is unchanged.
- Loads, actuators and item caps are in `loads.md`. Power, bus and software are in `elec_sw.md`.

**Servo version.** The team's arm has the **12 V STS3215** (`TEAM_INPUT.md`). All numbers below are for 12 V. The 7.4 V values are in the appendix.

## 0. What changed in rev 2 (review items)

| # | Review item | Rev 2 result |
|---|---|---|
| H1 | High-shelf lift unchecked against the stage | High-shelf lift fixed at **z_arm 800**; 600-780 removed from the candidates in `robot_b.py` and `poses_b.py`. At 800 the high pick is exactly the low pick shifted up 500 mm (board top = z_arm + 50 at both shelves): same joints, same torque, same clearances. Nothing on the stage is level with the board edge. See section 4 for why 800 and not 840. |
| H2 | Stage, nose and deck not checked against the shelf | New `stage_shelf_clear()` checks every fixed and moving stage part, the whole deck, the SO-100 base box and the cable loop against every shelf box. It is used in `solve_pose`, `poses_b.base_ok` and every path sample. Foremost points are corrected in section 1 (deck front **413** at r 339). |
| H3 | No verified transit path | 26 waypoint chains (stow → pick → basket → stow) are verified with a 66 × 120 can in the jaws: **26/26 pass**. Both shelves; depths 50/100/150; drop x 150/220/290; docking −10/+10. Section 5. |
| H4 | Basket drop too tight | The rolling loop is off the spine's −Y face; the stage cables now hang as a service loop. Added a printed funnel lip, a sideways drop entry and jaws along X. Clearances in the box model: links **≥ 27 mm**, item **20 mm** (was 2-8). Section 6. |
| M1 | Headroom | **351 mm** of free height is needed above the high board (SO-100 top z 1201 over the shelf). Section 9. |
| M2 | Grasp perception | Head-camera line of sight was ray-traced against the SO-100 meshes. The tag is fully visible with the lift down; it is occluded at pre-grasp at every depth and with every hover offset tried. Look-then-reach, plus a recommendation on the wrist camera. Section 10. |
| M3 | Docking tolerance | **±10 mm**, with the reason for each side and how it is achieved. Section 11. |
| M4 | Measure the real arm | Day-0 measurement list in section 12. |
| L1 | Carrier C-pocket | Cut off below z_arm + 52 in the reprint. Section 1. |
| L2 | Over-the-board docking at the high shelf | Not adopted: week-1 scope (open issue 6). |
| L3 | 12 V headline, one source of item caps | Done: 12 V only, and the caps point to `loads.md`. |

Also new from the rev 2 checks:
- The TPU **bumper nose is reprinted 5 mm deep (tip x 397, was 407).** Every lift move passes the stage end past the high board edge; with a 15 mm nose and a robot docked 10 mm too close, the gap would be 3 mm.
- **Lift moves only with the stage at r ≤ 150.** At r 339 the deck passes the board edge 7 mm away, or −3 mm when docked 10 mm too close.

## 1. Decision and layout

**The SO-100 stands upright (pan axis vertical) on a printed deck on top of the existing V-wheel carrier.** The REV5 telescoping stage stays as it is: uncut 500 mm 2020 spine, x −120..380, z_arm + 78..98; NEMA 17 and GT2 belt; end cap and pads; home switch; 4-wheel carrier; hard stops r −3 / 342; software range 0..339.

Rejected alternatives (unchanged from rev 1):
- **SO-100 on the end of the moving bar:** needs 596 mm of 2020 that is not in stock, gives only 118 mm of stroke, and parks the arm outside the base outline.
- **Hanging under the stage:** at z_arm 300 the shoulder would sit below the low board, and the joints would work upside down.
- **Shorter stage:** every pick uses r = 339 and the stow uses r = 0.

**Parts**

| Part | Status | Notes |
|---|---|---|
| `so100_deck` | new, PETG, ≈ 189 g, 4-5 h | 169 × 120 × 8 plate (x −95..74, y −170..−50, z +124..+132 at r 0); foot block on the carrier top (rev 3: x −80..8, y −98..−60, over the boss block); front gusset; **datum corner (rev 3): rear lip x −34..−28 + side stop y −170..−166 on the base −Y edge**, the clamp bars only hold down; 4 × M5 x 12 into captive nuts in the shared carrier. Post-mount TCP check on a pip on the end-cap crossing plate (387.5, −82, z_arm + 126; reachable at r 230, 9.6 mm clearance). |
| clamp bars × 2 | new, printed | Clamp the SO-100's table-clamp lip with 4 × M5. Nothing is drilled into the SO-100. |
| `carrier` | **reprint, SHARED by both modules (rev 3)** | The REV5.1 carrier **uncut** (C-pocket, ledges, rib, bar bolts for the elbow module, and the stage **home-switch striker** at z +30..+40, which the rev 2 cut below z_arm + 52 had removed) plus one deck-boss block on the +Y web face: x −31..8, y −88..−60, z +103..+116, 4x M5 at x −23 / −1, y −81 / −67, side-entry nut pockets z +105..+109 (≥ 4 mm wall, 7 mm below the top). Clearances (`module_swap_results.json`): ≥ 4.0 mm to every REV5.1 part over r −3..342 and elbow 0..180; 5.0 mm over the end-cap idler arm at r 325..342. |
| `bumper_nose` | **reprint**, TPU | 5 mm deep instead of 15 (tip x 397). Still bright and crushable. |
| stage cable loop | re-routed | J12 4 × 18 AWG, USB-C and the ladder-B pair (`elec_sw.md`), flat-laced about 18 × 6 mm. It hangs **free** as a service loop, length **330 mm**, between a P-clip on the stage bracket's −Y face (x −40, z_arm + 100) and a P-clip under the deck's −Y overhang (x −88 + r, z_arm + 122). The spine's −Y face is now **empty**. This **supersedes the rolling loop in `elec_sw.md` §4 (CR-CAD1)**. |
| bin funnel lip | new, printed | Clips on the bin's −Y rim, envelope y −215..−200, z 204..219, along the bin length. |
| deleted | | Moving bar, elbow (yoke, hub, MG90S, 608s, stops, switch), forearm, gripper frame and fingers, SER0044, wrist-camera mount, ribbon floors and bridge tray, `idc_fixed`, and the rev 1 rolling loop. Listed in `robot_b.DELETED`. |

**Cable loop geometry** (catenary, widened by the 25 mm minimum bend radius; `robot_b.bus_lead_points`):

| r | 0 | 50 | 150 | 339 |
|---|---|---|---|---|
| Loop lowest point, z_arm + | −57 | −63 | −47 | +34 |
| x extent | −97..−29 | −74..−6 | −49..71 | −49..260 |

- At z_arm 300 the lowest point is z 237: 77 mm over the tray, and away from the basket at drop r (x < 85).
- At r 339 it is over the basket at z ≥ 334, 100 mm above the top of any binned item.
- The SO-100 and the held item stay ≥ 62 mm from the loop envelope plus a 25 mm swing allowance on every path sample.

**Foremost points and heights** (r = 339 for the moving parts; the shelf face is at x 420)

| Part | Front x | z range (rel. z_arm) | Moves with r |
|---|---|---|---|
| deck plate and gusset | **413** (= pan + 33) | +86..+142 | yes |
| SO-100 base | 405.8 (= pan + 25.8) | +132..+215.5 | yes |
| bumper nose (rev 2) | **397** (was 407) | +72..+118 | no |
| end cap | 392 | +74..+116 | no |
| carrier (reprint) | 380 | **+52**..+116 | yes |

At both pick lifts the board top is at z_arm + 50:
- the nose is 22 mm above the board top;
- the deck is 36 mm above it, and the SO-100 base 82 mm above it;
- the carrier bottom is 2 mm above it, but 40 mm short of the face.

`stage_shelf_clear` at the picks is **31.8 mm** (nose to board), 25.6 at a −10 docking error and 39.7 at +10. The SO-100 pan axis is at (41 + r, −110), its base bottom at z_arm + 132 and its shoulder-lift axis at (pan + 30.6, −110, z_arm + 251).

## 2. SO-100 facts used (vendor URDF and README)

- Base: 111 × 96 × 83.5 mm. Pan axis 25.8 mm from the front edge.
- Shoulder axis 119 mm above the base bottom and 30.6 mm ahead of the pan.
- Upper arm 116 mm, forearm 135 mm, wrist-flex axis to TCP 149 mm. The TCP is 88 mm along the fingers (jaw tips at 106) and 17 mm toward the moving jaw.
- Joint limits (rad): pan ±2, lift 0..3.5, elbow −π..0, wrist flex −2.5..1.2, roll ±π.
- Mass on the robot: 0.83 kg.
- 12 V STS3215: 30 kg·cm stall. This file uses × 0.85 hot = 2.50 N·m. `loads.md` uses × 11/12 as well (2.29 N·m), and its numbers govern.
- **Picks are top-down.** The wrist-flex limits rule out a horizontal side grasp below the shoulder unless the TCP is at least about 220 mm ahead of it. A top-down approach reaches every target.

## 3. Reach (12 V)

Conditions:
- approach −Z; stage r ≤ 339;
- lift: low shelf 300, high shelf 800 / 840 / 880 (lowest-torque solution kept);
- every target must pass the box check (SO-100 links > 5 mm from everything), its +80 mm pre-grasp, and `stage_shelf_clear` ≥ 10 mm.

Torque is the worst of lift, elbow and wrist with a 0.35 kg item at 2.50 N·m.

| Shelf | Depth (x) | TCP z | z_arm | Reach / pre-grasp | Box min | Worst joint, N·m | SF | Max item at SF 3 |
|---|---|---|---|---|---|---|---|---|
| low | 50 (470) | 390 / 450 | 300 | OK / OK | 5.1* / 28.6 | 0.30 / 0.64 | 8.3 / 3.9 | 1.27 / 0.55 |
| low | 100 (520) | 390 / 450 | 300 | OK / OK | 21.6 / 28.6 | 0.65 / 0.67 | 3.9 / 3.7 | 0.52 / 0.50 |
| low | 150 (570) | 390 / 450 | 300 | OK / OK | 21.6 / 28.6 | 0.99 / 0.93 | 2.5 / 2.7 | 0.25 / 0.29 |
| high | 50 (470) | 890 / 950 | 800 / 840 | OK / OK | 5.1* / 28.6 | 0.30 / 0.42 | 8.3 / 5.9 | 1.27 / 1.02 |
| high | 100 (520) | 890 / 950 | 800 / 840 | OK / OK | 21.6 / 28.6 | 0.65 / 0.61 | 3.9 / 4.1 | 0.52 / 0.56 |
| high | 150 (570) | 890 / 950 | 800 | OK / OK | 21.6 / 28.6 | 0.99 / 0.93 | 2.5 / 2.7 | 0.25 / 0.29 |
| both | 200 (margin) | +40 / +100 | 300 / 800 | OK / OK | 21.6 / 28.6 | 1.34 / 1.30 | 1.9 | 0.10 / 0.12 |

\* Front-row low grasp: the fingertip is 5 mm above the board (moving jaw over the board). This is the same at both shelves.

- The rev 1 pre-grasp failure (150 mm deep, z 950, at z_arm 760) is gone.
- **Item caps are those in `loads.md` and nowhere else:** ≤ 0.30 kg up to 100 mm behind the face, ≤ 0.08 kg at 100-150 mm (worst combined case: 11 V, +10 mm docking error, SO-100 mass × 1.2). The table above is nominal, at 12 V.
- `poses_b.py` was re-run with the new candidates and check. The high-shelf rows now use z_arm 800 (840 for the −15 mm / 50 mm and +20 mm / 50 mm cases), and their loads equal the low-shelf rows exactly. The `loads.md` caps came from the low shelf, so **they are unchanged** (`tol_results.json` re-run).

**Named poses** (`results.json` → `poses`; mesh clearance is VTK signed distance on real tessellated parts)

| Pose | r | z_arm | TCP | Joints, ° (pan, lift, elbow, wrist, roll) | Closest real-mesh clearance | Worst joint, 0.35 kg |
|---|---|---|---|---|---|---|
| pick_low | 339 | 300 | (520, −110, 410) | 0, 95.0, −26.3, 1.7, 0 | 16.5 (shoulder vs its own deck) | 0.61 N·m, SF 4.1 |
| pick_high | 339 | **800** | (520, −110, 910) | same as pick_low | 16.5 | same |
| place_basket (release) | 50 | 300 | (200, **−160, 339**) | −31.6, 141.4, −38.5, −32.5, 121.6 | 16.5 (deck), **26.6 gripper vs spine** | 0.68 N·m, SF 3.7 |
| stow | 0 | 300 | (183, −110, 464) | 0, 14.3, 0, 26.4, 0 | 16.5 | — |

## 4. Stage against the shelf, and the choice of z_arm 800

`stage_shelf_clear(r = 339, z_arm)` in mm, with the limiting part:

| z_arm | 300 | 600 | 680 | 720 / 760 | **800** | 840 |
|---|---|---|---|---|---|---|
| nominal | 31.8 nose | 21.8 base | 12.2 deck | **7.0 deck** | **31.8 nose** | 58.0 carrier |
| docked 10 too close | 25.6 | 17.0 | 4.2 | **−3.0** | 25.6 | 51.6 |
| docked 10 too far | 39.7 | 29.3 | 19.7 | 17.0 | 39.7 | 65.3 |

Lift travel while docked (minimum over z_arm 300..975):

| | r 0 / 150 | r 339 |
|---|---|---|
| nominal | 23.0 | 7.0 |
| docked 10 too close | **13.0** | **−3.0** |

Hence the rule **lift moves only at r ≤ 150**, which every chain follows.

**Why 800 rather than 840:**
- At 800 the high pick is the low pick translated: one verified pose set, one torque case and one software routine. The lift sets z_arm = measured board top − 50.
- The arm top is 41 mm lower (z 1201 against 1242), so less headroom is needed.
- The lift-out for the nose is 88 mm instead of 128.
- With the lift at Z the head camera sees the whole tag at 800 in 4-5 of 6 points, against 1-3 at 840, where the end cap blocks the tag. This is moot because looking is done with the lift down (section 10).
- The price is a 22 mm vertical gap from nose to board instead of 62. That is the same as the unavoidable low-shelf gap, and it is insensitive to docking error.

## 5. Verified pick → basket paths (`paths_b.py`, the only allowed motions)

**Item:** a 66 × 120 can gripped 20 mm below its top, so it hangs 100 mm below the TCP. Jaws close along **X**: the monocular tag's larger depth error then falls along the jaw-closing axis, and the jaws never open toward the spine or the bin wall.

**Sampling:** every 10 mm of TCP, stage or lift travel, or every 0.04 rad of joint travel. At each sample:
- exact IK with no branch flip (step < 0.25 rad);
- SO-100 links > 5 mm from every box;
- held item > 10 mm from every box and > 5 mm from its own shoulder, upper arm and forearm;
- links and item clear of the cable loop plus a 25 mm swing allowance;
- `stage_shelf_clear` ≥ 10 mm.

| Step | Motion | Notes |
|---|---|---|
| IN1 | stage r 0 → 150, arm stowed, z 300 | |
| IN2 | lift 300 → 800 (high shelf only) | Rule: lift only at r ≤ 150 |
| IN3a | joint move stow → pre-grasp joints, at r 150 | TCP still outside the face |
| IN3b | stage r 150 → r_g at hover height | r_g = 339, or 339 + shift when docked too close; fingertips 62 mm over a 120 mm item |
| IN4 | descend 80 to the grasp | |
| G | close | |
| L1 | lift the item until its bottom is 20 mm over the nose top (z_arm + 138) | Front row (offset < 140): first lift 80, then move the stage back 50 while the TCP holds still, then lift |
| L2 | stage retract to r_c = x_drop − 181 (≥ 0) | Item passes 20 mm over the nose and end cap |
| L3 | lift 800 → 300 (high shelf) | At r ≤ 109 |
| L4 | Cartesian out to y −260, x → x_drop | Item clear of the spine by 40 |
| L5 | lower at y −260 to TCP z 339 | Item bottom 20 mm over the funnel lip |
| L6 | slide in to y −160 | Release line |
| R, U1-U3 | open; up 120; r → 0; joint move to stow | Empty |

**Result: 26/26 chains pass.**
- 18 nominal chains: 2 shelves × depth 50/100/150 × drop x 150/220/290.
- 8 docking chains: −10 and +10 mm at depths 50 and 150, both shelves.
- Wrist roll: the positive-roll family is used (gripper body away from the spine). The negative family fails at L6 (gripper 2 mm into the spine) and must not be used.

Minimum over all 26 chains:

| Check | Minimum | Where |
|---|---|---|
| SO-100 links vs any box | **19.3 mm** | gripper vs end cap during IN1/IN2 (stowed) |
| held item vs environment | **20.0 mm** | nose top (L2) and funnel lip (L5/L6), both 20 by design |
| held item vs own links | 5.7 mm | shoulder, front row L1b |
| stage / deck / base vs shelf | **13.0 mm** | lift travel at −10 mm docking |
| links or item vs cable loop (+25 swing) | 62.1 mm | |

Renders `renders/B_path_{low,high}_{iso,side,front}.png` show the arm and can ghosted at L1, L2 end, L4, L5, L6 end and release, with the TCP trace in green and the cable loop in black. The front view looks through the semi-transparent shelf back.

## 6. Basket drop

**Release line y −160, TCP z 339, x 120..290** (`basket_drop_points`). At y −160 the can covers y −193..−127: 7 mm inside the −Y wall, and its top (z 359) is 19 mm below the spine's underside (378).

| Release y (x 200) | −175..−165 | −160 | −155 | −150 | −145 | −140 |
|---|---|---|---|---|---|---|
| Link vs spine (box) | 28.6 | 27.0 | 22.1 | 17.2 | 12.4 | 7.5 |

- **Widest item that fits the strip:** the release centre must stay at y ≤ −145 (links ≥ 10 mm), and the item must land ≥ 5 mm inside the wall at y −200. So the item may be up to **100 mm across Y**, released at y = −195 + w/2.
- Along X (the jaw axis) the item must be ≤ 80 mm: the jaw opens about 85 mm (from the meshes; measure it).
- Items up to 120 mm tall keep their top below the spine at the release.
- The **+Y half (y −50) is now also reachable** (13 mm) with jaws along X, but it is not in the verified chains. Use the 5-8° bin-floor slope toward +Y (already in spec) so items slide away from the drop line.
- The funnel lip catches an item that lands on the −Y rim. The bin and lip are a printed clip-on part only; `base.py` is not changed.

## 7. Stow and lift range

- Stow: r 0, z_arm 300; lift 14.3°, wrist 26.4°. SO-100 top at z 601; every link inside the base outline (max x 200).
- Stow carried through z_arm 300..975 at r 0 / 170 / 339, on real meshes: minimum **16.5 mm** (shoulder over its own deck). Nothing comes closer to the mast, carriage, head or base.
- `elec_sw.md` asks for a printed rest with the SO100_STOWED lever on the deck (CR-CAD2). It is not modelled here. It must sit within the stow pose's 16.5-28.7 mm gaps and is a small follow-up.

## 8. Whole joint space (`results.json` → `envelope`, 43,095 configurations)

Minimum distance to each obstacle box over all configurations (hit fraction in brackets).

| Stage r, lift | Mast | Lift carriage | Head (r 130 envelope) | Stage spine, end cap, nose, belt | Cable loop + 25 | Base, tray, basket |
|---|---|---|---|---|---|---|
| r 0, z 300 | −10 (0.7 %) | −28 | +122 | −23 (9 %) | −36 (1.8 %) | tray +47, basket rim +3 |
| r 0, z 975 | −10 | −28 | −110 (19 %) | −23 | −36 | +678 |
| r 200, z 975 | **+23** | **+30** | −106 (0.6 %) | −23 | −36 (0.2 %) | |
| r 339, z 300 | +138 | +149 | +276 | −23 (5.5 %) | −36 (0.2 %) | basket +12 |
| r 339, z 975 | +154 | +149 | +28 | −23 | | |

- Nothing below the basket rim can ever be reached.
- The mast, carriage, head, own stage and cable loop can be reached only by folding the arm back. **The arm executes only the verified chains of section 5** (no free planning in week 1).
- Teleoperation or learning experiments need the box keep-out list (`robot_b.env_boxes`) with a 10 mm margin.

## 9. Headroom (high shelf)

- Highest SO-100 point over the shelf (x > face − 10) in any high-shelf chain: **z 1201**, at pre-grasp and lift-out. **Free height needed above the high board: 351 mm** (target 360 with margin).
- The rev 1 model shelf has no top panel. **The real demo shelf must have nothing below z ≈ 1210 over the high board**: no top panel, no third board.
- If it does, the high shelf needs a different approach. A side or tilted grasp is only possible above shoulder height (z_arm + 251), and that needs its own study.
- Tall items: top-down grasping needs the item top ≤ board + 120 for these chains. Taller items need a lower grasp point, which has not been checked.

## 10. Grasp perception (head camera, C270 portrait, tilt −40°, optical centre (−128, −55, 1202))

Rays run from the camera to the 4 corners and centre of a 60 mm tag on the item's front face (centre at board + 60) and to the item top centre. They are tested against the SO-100 link triangles, the stage boxes, the other board, and the field of view.

| Pose | Low shelf, depth 50 / 100 / 150 | High shelf, depth 50 / 100 / 150 |
|---|---|---|
| **Look: arm stowed, r 0, lift down (300)** | **6/6, 6/6, 6/6** | **6/6, 6/6, 6/6** |
| Look: lift at Z | 6/6 | 4/6, 5/6, 5/6 (stowed arm) |
| Pre-grasp (TCP + 80) | 2, 2, 0 of 6 | 1, 1, 1 of 6 |
| Grasp | 1, 2, 0 of 6 | 1, 1, 1 of 6 |

- At pre-grasp the tag is always cut by the SO-100's shoulder and upper arm, which sit between the head and the item.
- Hover offsets of 0 to −150 mm in y were also tried; **no offset gives a whole tag** at either shelf (scratch check, not kept).
- **Week-1 method (no new hardware):**
  - look with the lift down and the arm stowed, which gives the whole tag at every target;
  - reach open-loop along the verified chain, with the jaws closing along X;
  - verify the grasp from the gripper servo position after closing.
- **Margin:**
  - With the jaws along X, a 66 mm can in an 85 mm jaw tolerates ±9.5 mm in X. Monocular tag depth error is about 10 mm (`plan/robustness_power.md` L1). That is **marginal**.
  - Lateral (Y) error is smaller, and the fingers tolerate about ±15 mm there.
- **Recommendation:** run gate G-P on day 1. If fewer than 9 of 10 open-loop grasps per shelf succeed, fit the SO-100 wrist camera (stock 32 × 32 mount on the gripper) and a deck hub, as in `elec_sw.md` §6.3, which lists them as a stretch. That costs about $45 and one USB hub on the deck. This is a cross-document decision for the team.

## 11. Docking tolerance: ±10 mm

**Too far (+10).** Every pick is pinned at the r 339 stroke limit, and on the low shelf at the z_arm 300 floor. Docking error therefore adds directly to the servo lever; `loads.md` caps are computed at +10 (rule R8).

**Too close (−10, tightened from −14):**
- The binding case is lift travel past the high board: the nose and end cap stay 13 mm from the face (section 4).
- During picks, the stage stops short (r_g = 339 + shift) so the arm pose stays nominal. The chains at −10 pass.
- **`loads.md` R8 must read "re-dock if the face is more than 10 mm closer"** (it says −14). See its rev note.

**How it is achieved.** The nose cannot be used as a touch stop: at both pick lifts it is 22 mm above the board, so it never touches the face. Instead:
1. Dock with the base (arm stowed, lift down). The lidar fits a line to the shelf uprights and face, and the head camera's AprilTag on the shelf face measures the face x (about 10 mm).
2. If the face is outside 410..430, back out and approach again (diff drive: no strafing).
3. Optional and cheap if open-loop grasps need it: a fingertip **touch-off**. The closed jaws are lowered top-down at x 425 / 415 / 405 until servo load shows contact with the board top. This gives the face x to about 5 mm and the board top z.

## 12. Measure before printing (day 0, on the team's arm)

1. Clamp lip of the SO-100 base: thickness, depth and position relative to the pan axis. This sets the clamp bars and the deck lip; the current values come from the URDF meshes.
2. Base footprint (111 × 96) and the cable exit side. The exit decides the deck P-clip position.
3. Jaw opening and TCP offset: the 85 mm opening, 88 mm along and 17 mm off the axis. These set the 80 mm item limit and the 5 mm fingertip-to-board gap at the front-row low grasp.
4. Mass (G1 in `loads.md`).
5. The real demo shelf: board top heights (the high lift uses board top − 50), free height above the high board (≥ 360 mm), and face straightness.
6. Stage cable bundle: confirm about 18 × 6 mm and that a 330 mm loop hangs with a bottom radius ≥ 25 mm.

## 13. Open issues

1. **Perception margin** (section 10): open-loop grasp ±9.5 mm against about 10 mm tag error. Run gate G-P; fall back to the wrist camera.
2. **Lift V-wheel load 34 N with 0.5 kg at the pick** (limit 30; about 31 N at the 0.30 kg cap). Unchanged from rev 1; see the `loads.md` options.
3. **Tip safety at the high pick:** 17.7 N TCP push with the corner casters. Torque_Limit for in-shelf moves, BNO085 tilt guard and corner casters, as in rev 1.
4. **Hanging cable loop:** swing is allowed for (25 mm), but a short drive test with sill bumps is needed. Fallback: a 10 × 15 drag chain under the deck's −Y overhang along the same path.
5. **Stow rest and SO100_STOWED lever** (CR-CAD2) are not modelled yet.
6. Optional later study (review L2): at z_arm ≥ 900 the whole stage clears 120 mm items, so the robot could dock closer and shorten the deep-row lever. That needs a second docking distance and is not week-1 scope.
7. The analysis is static and uses box screening plus real meshes for the named poses and lift sweep. There is no dynamic (MuJoCo) run; URDF masses and dimensions are vendor values.
8. Interfaces: the software contract drops `elbow_joint` and `gripper_joint` and adds the 6 SO-100 joints. The chain waypoints in `paths_results.json` (`segments`) are the motion primitives for `so100_driver`.

## Files

- `robot_b.py`: model, IK, `stage_shelf_clear`, cable loop, statics, renders. Run with `PYTHONDONTWRITEBYTECODE=1 python3 robot_b.py`; about 85 min under load.
- `paths_b.py`: waypoint chains, drop strip, headroom, camera, path renders. Run with `python3 paths_b.py --workers 5`; about 5-10 min.
- `poses_b.py` + `loads_tol.py`: docking-tolerance loads (high lift 800 / 840 / 880).
- Renders:
  - `renders/B_{pick_low,pick_high,place_basket,stow}_{iso,side,top}.png`;
  - `B_lift_range_{iso,side}.png`;
  - `B_path_{low,high}_{iso,side,front}.png`.

## Appendix: 7.4 V servo version (not the team's arm)

At 19.5 kg·cm × 0.85 hot:
- pick (100 mm deep): SF 2.67 with 0.35 kg;
- 150 mm deep: SF 1.6-1.7, failing SF 2 beyond about 100 mm;
- release pose: SF 2.38.

Do not use the 7.4 V arm with the `loads.md` caps.

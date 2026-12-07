# B_final: geometry and reach, SO-ARM100 on the telescoping stage

2026-11-22. This is a design study. Nothing outside `cad/so100/B_final/` was edited.

**Sources**
- Model and analysis: `robot_b.py`. It imports `cad/src/{spec,base,mast,head,arm,common}.py` read-only.
- Results: `results.json`, from the full run on 2026-11-22 at 18:32 (3310 s).
- Renders: `renders/`.
- SO-100 geometry, masses and meshes: the vendor URDF and STLs in `../vendor/so100_sim` (TheRobotStudio/SO-ARM100, Apache-2.0). I downloaded nothing new; DOWNLOADS.md is unchanged.
- Sibling documents in this folder take over from here: loads and actuator margins in `loads.md`, power, bus and software in `elec_sw.md`.

**Servo voltage.** `TEAM_INPUT.md` in this folder says the team's arm has the **12 V** STS3215 servos. The task allowed for either version, so I give both. The 12 V numbers are the ones that apply.

## 1. Decision

**The SO-100 stands upright (pan axis vertical) on a printed deck on top of the existing V-wheel carrier.** The REV5 telescoping stage stays as it is:
- uncut 500 mm 2020 spine at x −120..380, z_arm + 78..98;
- NEMA 17, GT2 belt, end cap, pads, nose and home switch;
- carrier with 4 V-wheels, stops at r −3 / 342, software range 0..339.

**Main numbers**

| Item | Value |
|---|---|
| SO-100 pan axis | (41 + r, −110), where 41 is the carrier front face |
| SO-100 base bottom | z_arm + 132 (deck plate at +124..+132; the top V-wheels reach +120) |
| SO-100 base footprint | x (pan − 70)..(pan + 26), y −165.5..−54.5 |
| Shoulder-lift axis | (pan + 30.6, −110, z_arm + 251) |
| Base front edge at r = 339 | x 405.8, 14 mm short of the shelf face (the stage nose is already at 407) |
| SO-100 base span at r = 0 (stow) | x −29..67, inside the base outline |

**Deleted:** the moving 2020 × 215 bar (it only carried the elbow), the whole elbow (yoke, hub, MG90S/SER0044, 608s, stops, switch), the forearm, the gripper frame, the fingers, the SER0044 gripper servo, the wrist-camera mount, the 3 ribbon floors and the ribbon bridge tray. The 35 part names are in `robot_b.DELETED`.

**New**
- `so100_deck`: printed PETG, about 189 g, about 4-5 h to print. It has:
  - a 169 × 120 × 8 plate;
  - a foot block on the carrier top between the top wheels (x −80..+4 at r = 0);
  - a gusset on the carrier front face;
  - a rear locating lip behind the SO-100 base;
  - 4 × M5 through the foot into captive nuts. This needs a **carrier reprint** with 4 captive-nut bosses on its top edge, a one-part change.
- Two printed clamp bars hold the SO-100 base's table-clamp lip to the deck with 4 × M5 and captive nuts. The base is designed to be clamped, so no holes are drilled in the SO-100.
- `so100_bus_loop`: the SO-100 bus lead (3-wire, run as a 4-way flat ribbon) in a rolling loop R10 on the spine's −Y face. Envelope y −130..−120, z_arm + 76..100.

**Why this layout (alternatives checked)**
- **Upright on the carrier rather than on the bar end** (the earlier `B_on_stage` draft):
  - That draft needs the spine cut to 280 mm *and* a new 316 mm bar. Together that is 596 mm of 2020 the stock does not have (the cut plan has no spare 2020).
  - It gives only 118 mm of stroke.
  - It parks the SO-100 at x 195..291, outside the base outline.
  - On the carrier, the space above the spine is free over the whole stroke (the carrier web is on +Y and the wheels run in the top and bottom slots). So the full 339 mm stroke and the uncut spine stay, and one part is deleted.
  - Cost: the shoulder sits 76 mm higher (z_arm + 251).
- **Not hanging under the stage:**
  - At the lowest lift (z_arm 300) a hanging shoulder would be at about z 200, below the low board at 350. The forearm would cross the board's front edge.
  - The SO-100 joints would also work upside down, against how they are designed to carry gravity.
- **Shorter stage: not useful.** Every pick uses r = 339 (the SO-100 base must come within 14 mm of the face) and the stow uses r = 0.

## 2. SO-100 facts used (vendor URDF and README)

- Base: 111 × 96 × 83.5 mm. Pan axis 25.8 mm from the front edge and 70.2 mm from the rear edge.
- Shoulder-lift axis: 119 mm above the base bottom and 30.6 mm ahead of the pan axis.
- Link lengths:
  - upper arm 116 mm;
  - forearm 135 mm;
  - wrist-flex axis to TCP 149 mm, where the TCP is 88 mm along the fingers (jaw tips at 106 mm) and 17 mm toward the moving jaw.
- Maximum reach, shoulder to TCP: 400 mm.
- Joint limits (rad): pan ±2, lift 0..3.5, elbow −π..0, wrist flex −2.5..1.2, roll ±π.
- Mass on the robot: 0.83 kg. This is the URDF link masses (each including its STS3215), plus about 0.15 kg for the base (the URDF's 1.0 kg base mass is a placeholder), plus cables and clamp bars.
- Stall torque:
  - vendor README: 7.4 V version 16.5 kg·cm at 6 V, 12 V version 30 kg·cm;
  - 7.4 V version at 7.4 V: 19.5 kg·cm, from the Feetech/Seeed listing (I did not re-verify it in this session).
- In the SF tables below, the 12 V column uses 30 kg·cm at 12 V × 0.85 hot derate. `loads.md` uses ×11/12 as well (pack at the mission stop).

**Key kinematic finding: picks must be top-down.** The wrist-flex limits rule out a horizontal side grasp below shoulder height unless the TCP is at least about 220 mm ahead of the shoulder:
- at the low shelf (shoulder z 551, grasp z 390-450), a horizontal approach can only reach x 629..762;
- a 30° downward tilt reaches x ≥ 556;
- a **top-down approach reaches x 176..685** at every grasp height.

So every pick and place uses a vertical approach, with 15° / 30° tilts toward the shelf kept as fallbacks (never needed). A side grasp works only above the shoulder, for example at the high shelf with the lift low, but it is not needed.

## 3. Reach: picks at both shelves

Conditions: approach −Z, stage at r = 339, lift scanned (low shelf z_arm 300; high shelf 600 / 680 / 760 / 840). A pose passes if it is exact (< 1 mm, < 2°) and every moving link mesh vertex is > 5 mm from the boxes for the shelf boards, uprights and back, the stage parts, deck, mast, head, lift carriage and tray.

**Pre-grasp** is the same r and lift, with the TCP 80 mm higher. The SF columns are with a 0.35 kg item. "Max item" is the largest item at SF 2 (hot stall / 2).

| Shelf | Depth behind face (x) | TCP z | Lift z_arm | Reach + pre-grasp | Closest | Worst joint | SF 12 V | SF 7.4 V | Max item at SF 2, 12 V / 7.4 V | Max item at SF 3, 12 V / 7.4 V |
|---|---|---|---|---|---|---|---|---|---|---|
| low | 50 (470) | 390 | 300 | OK / OK | 5.1 (fingers vs board) | lift | 8.3 | 5.4 | 2.0 / 1.24 | 1.27 / 0.77 |
| low | 50 (470) | 450 | 300 | OK / OK | 28.6 | elbow | 3.9 | 2.5 | 0.98 / 0.53 | 0.55 / 0.25 |
| low | 100 (520) | 390 | 300 | OK / OK | 21.6 | lift | 3.9 | 2.5 | 0.91 / 0.50 | 0.52 / 0.25 |
| low | 100 (520) | 450 | 300 | OK / OK | 28.6 | elbow | 3.7 | 2.4 | 0.90 / 0.48 | 0.50 / 0.23 |
| low | 150 (570) | 390 | 300 | OK / OK | 21.6 | lift | **2.5** | **1.6** | 0.51 / 0.23 | 0.25 / 0.06 |
| low | 150 (570) | 450 | 300 | OK / OK | 28.6 | lift | 2.7 | 1.75 | 0.56 / 0.28 | 0.29 / 0.10 |
| low | 200 (620), margin | 390 / 450 | 300 | OK / OK | 21.6 | lift | 1.9 | 1.2 | 0.31 / 0.09 | 0.10 / 0 |
| high | 50 (470) | 890 / 950 | 840 | OK / OK | 21.6 | lift / elbow | 4.9 / 5.9 | 3.2 / 3.9 | 1.6 / 0.9 | 0.9 / 0.4 |
| high | 100 (520) | 890 / 950 | 760 / 840 | OK / OK | 21.6 | elbow / lift | 3.8 / 4.1 | 2.5 / 2.7 | 0.87 / 0.49 | 0.50 / 0.25 |
| high | 150 (570) | 890 | 760 | OK / OK | 21.6 | lift | 2.6 | 1.7 | 0.54 / 0.26 | 0.28 / 0.09 |
| high | 150 (570) | 950 | 760 | OK / **pre-grasp fails** | 28.6 | lift | 2.75 | 1.8 | 0.57 / 0.29 | 0.30 / 0.12 |
| high | 200 (620), margin | 890 / 950 | 760 | OK / OK-fail | 21.6 | lift | 1.9 | 1.25 | 0.32 / 0.11 | 0.12 / 0 |

**Reading the table**
- **Geometry:** every required target is reachable, at both shelves, for items 50-150 mm behind the face, at both grasp heights, and also at 200 mm.
- **Torque, 12 V:** SF ≥ 2.5 for a 0.35 kg item out to 150 mm deep.
- **Torque, 7.4 V:** fails SF 2 beyond about 100 mm deep (SF 1.6 at 150 mm).
- **Static SF 3, 12 V:** holds 0.35 kg only up to about 100 mm deep (0.50 kg there); at 150 mm deep the limit is 0.25-0.30 kg.
- The lever is the horizontal distance from the shoulder (x 410.6) to the item. Geometry cannot shorten it, because the SO-100 base already stands 14 mm from the face.
- Shelf-specific rules are in `loads.md`, which uses 11 V and a docking tolerance.

**Named poses (`results.json` → `poses`)**

| Pose | r | z_arm | TCP | Joints (°: pan, lift, elbow, wrist flex, roll) | Closest real-mesh clearance |
|---|---|---|---|---|---|
| pick_low | 339 | 300 | (520, −110, 410) | 0, 95.0, −26.3, 1.7, 0 | 16.5 (shoulder vs deck, the SO-100's own mount) |
| pick_high | 339 | 760 | (520, −110, 910) | −4.9, 91.6, −45.6, 24.4, 135.6 | 16.5 |
| place_basket | 50 | 300 | (200, −165, 324) | −27.6, 150.3, −47.9, −32.0, 174 | 7.7 (jaw vs bus-loop envelope), 17.8 (jaw vs spine) |
| stow | 0 | 300 | (183, −110, 464) | 0, 14.3, 0, 26.4, 0 | 16.5 |

## 4. Place in the basket (the SO-100 now does the elbow's job)

- Drop height: TCP z 324, which puts the bottom of a 66 × 120 mm can 20 mm over the rim (rim at z 204). Approach −Z, lift 300.
- **Works along y −160..−165, x 110..300**, the whole basket length and both compartments:
  - stage r 0 (x 110), 50 (x 200), 100-150 (x 300);
  - clearance 5.2-8.0 mm in the box model.
- **Fails for y ≥ −150.** The jaws come down beside the spine and the bus-loop envelope (y ≥ −130) and clip them by −4 to −6 mm. The +Y side (y −50) fails too: −0.6 to −1.1 mm against the belt and carrier boxes.
- So items land in the −Y half of the bin. A can at y −160 lies at y −193..−127, 7 mm inside the −Y wall.
- **Recommendation:** a printed 5-8° floor slope in the bin, falling toward +Y, so items slide away from the drop line (the spec already lists a "gentle floor slope" as an option).
- Shoulder torque at the drop (12 V) is SF 3.4 with 0.35 kg.

## 5. Stow for driving

- Pose: r = 0, z_arm 300, pan 0. Lift 14°, elbow 0, wrist 26°: the upper arm and forearm fold flat over the base, with the gripper pointing down and forward. See `renders/B_stow_*`.
- Found by a grid search (r 0/40/80 × lift × elbow × wrist). The search minimised the SO-100's top height, with every moving link inside x −125..200 and y −205..245 and ≥ 8 mm from the stage, deck and tray boxes.
- **SO-100 top at z 601. Every link sits inside the base's plan outline:** the max link x is 200, and the TCP is at x 183.
- REV5 for comparison: the spine nose sticks out to x 407 in every pose, and that does not change in B_final.
- Robot CG at stow: (−25, −39, 263) mm, 12.32 kg. REV5 by the same model: 11.95 kg, CG z 246. So +0.36 kg and +17 mm of CG height.

## 6. Collision clearance at every lift height

**a) Stow carried through the whole lift range.** Real tessellated meshes of base, mast, head and stage, using VTK signed distance. z_arm 300..975 in 75 mm steps, with the stage at r 0 / 170 / 339 (30 configurations):
- minimum **+16.5 mm**, always the shoulder link over its own deck;
- nothing closer to the mast, lift carriage, head or base;
- the pick and place poses give the same 16.5 mm (7.7 mm to the bus-loop envelope at the drop).

**b) Whole joint space (`results.json` → `envelope`).** 43,095 SO-100 configurations (pan, lift, elbow and wrist sampled at 0.25-0.3 rad). The table gives the minimum distance to each obstacle box, with the fraction of configurations that hit it in brackets.

| Stage r, lift | Mast column | Lift carriage | Head pan envelope (r 130) | Stage bracket / motor | Spine / end cap / nose / belt | Base deck / tray / laptop | Basket to rim |
|---|---|---|---|---|---|---|---|
| r 0, z 300 | −10 (0.7 %) | −28 (< 0.1 %) | +122 | −52 (0.9 %) | −23 (9 %) | **+47** | **+3** |
| r 0, z 975 | −10 (< 0.1 %) | −28 | −110 (19 %) | −52 | −23 | +722 | +678 |
| r 100, z 975 | −10 | −16 | −110 (2 %) | −43 | −23 | | |
| r 150, z 975 | −10 | −3 | −110 (1.2 %) | −42 | −23 | | |
| r 200, z 975 | **+23** | **+30** | −106 (0.6 %) | −39 | −23 | | |
| r 339, z 300 | +138 | +149 | +276 | +44 | −23 (6 %) | +102 | +12 |
| r 339, z 975 | +154 | +149 | **+28** | +44 | −23 | | |

Limiting pan to ±1 rad at r 0 does not help (the hits are fold-backs over the base).

**What this means**
- **Base, laptop, tray, basket and floor cannot be hit in any configuration at any lift** (z_arm ≥ 300). Nothing below the basket rim is ever reachable.
- **Mast and lift carriage** can only be reached when r < 200, and then only by folding the arm back over its base.
- **Head:** with the conservative r 130 pan envelope it can only be reached when z_arm > about 800 and r < about 300.
- **Own stage** (spine, nose, belt and stage bracket) can be reached in 6-9 % of configurations. This is self-collision and the planner must check it.

**Software rule (simplest):**
1. The arm driver checks link points against the same box list that `robot_b.box_clearance()` uses, with a 10 mm margin.
2. Joints move freely only inside the verified poses and paths.
3. When r < 200, keep every link at x ≥ −110.
4. When z_arm > 800 and r < 300, keep everything at x ≥ −20.

The verified poses already meet these rules.

## 7. Loads seen by the rest of the robot (summary; `loads.md` is the full analysis)

| Item | B_final, item at the pick (r 339) | REV5 at its cap (r 209, elbow 0) |
|---|---|---|
| Arm group mass (stage + SO-100) | 2.10 kg | 1.84 kg |
| Moment on the lift carriage (empty / 0.5 kg) | 7.7 / 10.9 N·m | 6.1 / 9.65 N·m |
| Lift V-wheel load (M / 0.16 / 2) | 24 / **34 N** (limit 30) | 19 / 30 N |
| Carrier front-top wheel | 15.5-16 / 27 N | 21 / 41 N |
| Tip force at the TCP, high pick, stock base | 11.0 / 9.4 N | 12.9 N (z 880) |
| Same, with rear corner casters | 17.3 / 17.7 N | 18.5 N |

The carrier's torsion from a sideways drop reach is ≤ 0.54 N·m, which puts ≤ 7 N lateral load on each wheel.

## 8. Open issues

1. **Servo margin decides the item rule.** With the 12 V servos: SF ≥ 2 for 0.35 kg at every required depth; SF 3 static only up to 100 mm deep (0.25-0.30 kg at 150 mm). The 7.4 V version fails SF 2 beyond 100 mm. The final per-depth caps are in `loads.md`.
2. **Lift V-wheel load is 34 N with 0.5 kg at the pick** (limit 30 N; about 31 N at the 0.35 kg cap). Options: the lift-carriage change in `loads.md`, or keep extended-with-payload time short (the existing 30 s auto-retract).
3. **Tip safety.** The SO-100 can push about 18 N at a 160 mm lever, more than the 11-17 N tip force. It needs:
   - the STS3215 Torque_Limit lowered for in-shelf moves;
   - the BNO085 tilt guard;
   - the rear corner casters (already recommended in spec).
4. **Basket:** only the −Y strip (y −160..−165) can be reached top-down. A sloped bin floor is recommended. The bus loop can move to make room at y −150 only if the spine's −Y face is left clear.
5. **The deck and bus loop are new and only modelled as envelopes.** Still to do:
   - check the real clamp-lip dimensions on the team's arm;
   - check the rolling-loop length over r −3..342;
   - reprint the carrier with top bosses.
6. **Pre-grasp at the high shelf, 150-200 mm deep, top grasp at z 950:** the TCP + 80 pre-grasp is out of reach at z_arm 760. Use z_arm 840 for tall items, or a 40 mm pre-lift.
7. **Self-collision and keep-outs** (section 6) must be in the arm driver or planner. LeRobot itself does not check them.
8. **Accuracy of the model**
   - The analysis is static only; there is no MuJoCo dynamic run for B_final.
   - The TCP offset and the jaw opening (about 85 mm) come from the meshes, not from measurement.
   - The URDF masses are vendor values.
   - The clearance model uses boxes for screening and real meshes for the named poses and the lift sweep.
9. **Interfaces:**
   - The software contract drops `elbow_joint` and `gripper_joint` and adds the 6 SO-100 joints. `arm_joint` and the reach range are unchanged.
   - Power and bus wiring are in `elec_sw.md`.

## Files

- `robot_b.py`: CadQuery and VTK model, IK, clearance, statics and renders. Run with `PYTHONDONTWRITEBYTECODE=1 python3 robot_b.py [--no-render] [--step] [--quick]`; the full run takes about 55 min on the Mac.
- `so100_kin.py`: URDF FK (a copy of `../B_on_stage/so100_kin.py`).
- `results.json`: every number above.
- `renders/`:
  - `B_{pick_low,pick_high,place_basket,stow}_{iso,side,top}.png`;
  - `B_lift_range_{iso,side}.png` (stow pose at z_arm 975, with ghosts at 300 and 640).

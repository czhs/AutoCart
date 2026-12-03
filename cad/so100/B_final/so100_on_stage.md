# SO-ARM100 on the end of the telescoping stage: recommended design (B_final synthesis)

2026-11-22, **rev 3** (two-module decision + tolerance review; see "Rev 3 changes" at the end). Design study. Nothing outside
`cad/so100/B_final/` was edited (`cad/src`, `elec`, `fw`, `sw`, `sim` and `sheet` are read-only here). Every change to those
folders is listed as a change request in section 7.

**What the team decided (`spec.py`, ARM MODULE DECISION):** the end effector is a **swappable module** on the telescoping-stage
carrier. **Default = the team's SO-ARM100** (LeRobot follower, 6x Feetech STS3215, 12 V) on a printed deck. **Fallback = the
verified REV5.1 elbow + forearm + SER0044 gripper module** (`cad/src/arm.py`), which stays designed, ordered and buildable.
Both modules bolt to the **same carrier**, use the **same stage and the same module connector panel**, and software selects
the module with **one switch, `END_EFFECTOR = "so100" | "elbow"`**. Nothing in this document deletes the elbow module: its
parts are "not fitted while the SO-100 is on" (`robot_b.NOT_FITTED_SO100`).

**Sources merged here** (all in this folder; they hold the detail and the numbers behind every line below):

| File | Content | Status |
|---|---|---|
| `geometry.md` rev 2 + `robot_b.py`, `paths_b.py`, `poses_b.py` | layout, reach, stage-vs-shelf, verified pick → basket paths, headroom, camera, docking | current; governs geometry |
| `loads.md` rev 2.1 + `loads_b.py`, `loads_tol.py` | servo SF, item caps, gripper, stage, mast, lift, tip-over, rules R1-R9, gates G1-G5 | current; **governs item caps** |
| `elec_sw.md` rev 2 | power, bus, USB, e-stop, stow interlock, calibration, software | partly stale; reconciled in section 9 |
| `module_swap_check.py` → `module_swap_results.json` | shared carrier, home striker, mast C1 top clearance, nose, post-mount TCP check pose | **new in rev 3** |
| `results.json`, `paths_results.json`, `poses_cache.json`, `tol_results.json` | raw results (rev 3: 30 chains, 65 tolerance rows) | |
| `renders/` and `compare_*.png` | renders | |

---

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

## 0. Answer in one page

**Verdict: buildable in one week and strong enough, with conditions.** The SO-100 stands upright on a printed deck bolted to
the existing V-wheel carrier. The telescoping stage is unchanged: uncut 500 mm 2020 spine, belt-driven NEMA 17, stroke
0..339, and the carrier is the REV5.1 carrier plus one boss block, so the elbow module still fits it. All **30** pick → basket
chains pass the collision check with a 66 x 120 mm can in the jaws. The 12 V servos meet static SF ≥ 3 and dynamic SF ≥ 2
within the item rule below, **including the docking-measurement error, base yaw and lateral item offset** (rev 3).

**What the team has to accept to adopt it:**
1. **Item rule (rev 3).** Up to **0.25 kg** for items up to 100 mm behind the shelf face. Only **0.05 kg** (light props)
   for items 100-150 mm behind it (0.20 kg if the team accepts dynamic SF 2 in the grasp pose). The elbow module allows
   0.35 kg anywhere. Heavy items go in the front row of the demo shelf, which costs nothing because the team owns the shelf.
   Rev 2's 0.30 kg passed static SF 3 by 7 g only at a *true* +10 mm docking error; the tag that checks docking has about
   10 mm of error itself, so 0.30 kg is withdrawn.
2. **Re-dock band −10..+5 mm** (measured by the head AprilTag, nominal face x 420). With about 10 mm of tag error the true
   error stays within +15 mm, and 0.25 kg keeps static SF ≥ 3 even with 2° of base yaw or 15 mm of lateral item offset on
   top (section 3). The deep picks sit at the end of the stroke, so docking error adds directly to the servo lever.
3. **About 360 mm of free height above the high board.** The picks are top-down and the arm top reaches z ≈ 1201.
4. **Mast change C1 is required**, not optional: the lift-carriage wheel pairs go from 160 to 200 mm apart (already in
   `mast.py` rev3e). Without it the wheels see 34-38 N against a 30 N limit. With it: 27-28 N at the 0.25 kg cap.
5. **About 2 more person-days of software:** a new `so100_driver`, calibration and scripted waypoint chains.

**Why it is the default:**
- It avoids depending on the elbow subsystem, which is the least finished part of the robot (it stays as the fallback). The elbow, forearm and wrist camera are
  still open in CAD (integration report), and they bring a shear-pin fuse, feeler calibration, an 18-step rule list and a
  180° flip with the item swinging.
- It replaces them with a finished 6-DOF arm that has absolute encoders and load feedback.
- It grasps wider items: up to 80 mm along the jaw axis, against a 50 mm limit today.
- It can drop anywhere along x 120..290 in the basket.
- It opens the LeRobot path (teleop and imitation learning) after the demo works.

**Cost:** $0 on the Build18 list, which is frozen at $494.87 and already sent. Team side: about +$9 (one USB-C cable). The
team-bought elbow SER0044s **stay ordered**: the fallback needs them. Conditional extras are in section 6.

**Recommendation:** fit the SO-100 module by default, **subject to a day-0 go/no-go of about 3.5 hours** (section 8:
identify and weigh the arm, read the voltage registers, run the gripper, `Present_Load` and **direct capability (G6)**
checks, and measure the real shelf headroom). If day 0 fails, fit the elbow module on the same carrier and set
`END_EFFECTOR = "elbow"`; nothing from the Build18 list has been consumed.

**Servo voltage.** `TEAM_INPUT.md` says the team's arm has the **12 V** STS3215, and everything is designed for that. The
brief says the version is unknown, so the 7.4 V case is handled too (section 5.5): **the 7.4 V arm is not usable for
groceries** (about 0.05 kg at the far pose). Step 1 on day 0 settles which version the arm has.

---

## 1. Recommended design

### 1.1 Mount

![High-shelf pick](compare_pick_high_iso.png)

- **SO-100 upright (pan axis vertical) on a printed PETG deck on top of the stage carrier.** Deck: 169 x 120 x 8 mm
  plate, x −95..74, y −170..−50, z_arm +124..+132 at r 0, about 190 g, 4-5 h print. It has a foot block on the carrier
  top (x −80..8, y −98..−60), a front gusset, and it is held by **4x M5 x 12 into captive nuts in the shared carrier**.
- **Hard locating datum (rev 3), so the base seats one way:** a rear lip (x −34..−28, the full base width) and a **side
  stop** on the base's −Y edge (y −170..−166, x −28..30), both 10 mm tall. The base is pushed into that corner by hand,
  then the **two printed clamp bars** (4x M5) clamp the SO-100's own table-clamp lip down. The clamp bars only hold; they
  do not locate. Nothing is drilled into the SO-100, so it can go back to the bench for LeRobot work in minutes. The exact
  datum faces are set from the day-0 MEAS gate (straight rear edge and side edge of the base casting).
- **Post-mount TCP check (2 minutes, after every mount):** the closed jaw tips are driven to 2 mm above a printed 10 mm pip
  glued on the end-cap crossing plate (pip at x 387.5, y −82, z_arm + 126; reachable top-down at r 230, z_arm 300, 9.6 mm box
  clearance, `module_swap_results.json` G). Pass: the gap reads 0-4 mm under a feeler card and the jaws are centred on the
  pip by eye (±3 mm). A 1° base yaw error is about 8 mm at the TCP, so this catches a mis-seated base before any pick.
- **Pose of the arm:** pan axis at (x 41 + r, y −110), base bottom at z_arm + 132, pan 0 = arm toward +X (the shelf).
  Shoulder-lift axis at (pan + 30.6, −110, z_arm + 251). URDF fixed joint from stage (r = 0) to `so100_base`:
  xyz (−4.2, −110, +132) mm, rpy (0, 0, +π/2).
- **Shared carrier (rev 3) = the REV5.1 carrier, uncut, plus one deck-boss block** on the +Y face of the web: x −31..8,
  y −88..−60, z_arm +103..+116, 4x M5 at x −23 / −1, y −81 / −67, captive nuts in side-entry pockets z +105..+109 (≥ 4 mm
  wall, 7 mm below the top). It keeps the C-pocket, ledges, rib and bar bolts (elbow module) **and the stage home-switch
  striker** (x −106..−96, z +30..+40). Rev 2 cut everything below z_arm + 52, which also removed the home striker; that cut
  is withdrawn. Checked: boss ≥ 4.0 mm from every REV5.1 part (elbow module, ribbon bridge tray, belt, clamp) over r −3..342
  and elbow 0..180, and 5.0 mm above the end-cap idler arm it passes over at r 325..342 (`module_swap_results.json` A).
- **TPU bumper nose reprinted 5 mm deep** (tip x 397, was 407), for both modules. With the old nose, a robot docked 10 mm
  too close would pass the high-board edge with only 3 mm to spare on every lift move. The nose never goes past the shelf
  face, so the shorter nose only adds clearance for the elbow module too.
- **Rejected mounts:**
  - On the end of the moving bar: needs 596 mm of 2020, gives 118 mm of stroke, and parks the arm outside the base.
  - Hanging under the stage: at z_arm 300 the shoulder sits below the low board.
  - Shorter stage: every pick already uses r = 339.

### 1.2 Stage length

**No change: the uncut 500 mm spine and the full 0..339 stroke.**
- Every shelf pick uses r = 339 (or 339 + docking shift), and the stow uses r = 0.
- A shorter stage would cost SO-100 SF directly: about 1 % of SF per millimetre at the deep row.
- Keep the pan axis at or behind the carrier front (pan x ≤ 41 + r). At x0 80 the front-top carrier wheel reaches 31 N.

### 1.3 Poses (12 V; TCP is the grasp point 88 mm along the fingers)

| Pose | Stage r | z_arm | TCP (x, y, z) mm | Joints, ° (pan, lift, elbow, wrist flex, roll) | Clearance (real meshes) | Worst joint at 0.35 kg, 12 V |
|---|---|---|---|---|---|---|
| pick_low (100 mm deep) | 339 | 300 | (520, −110, 410) | 0, 95.0, −26.3, 1.7, 0 | 16.5 mm | 0.61 N·m, SF 4.1 |
| pick_high | 339 | **800** | (520, −110, 910) | same as pick_low | 16.5 mm | same |
| place_basket (release) | 50 | 300 | (200, −160, 339) | −31.6, 141.4, −38.5, −32.5, 121.6 | 16.5 mm (deck); gripper vs spine 26.6 mm | 0.68 N·m, SF 3.7 |
| stow / drive | 0 | 300 | (183, −110, 464) | 0, 14.3, 0, 26.4, 0 | 16.5 mm; arm top z 601, inside the base outline | — |

- **All picks are top-down.** The wrist-flex limits rule out a horizontal grasp below the shoulder.
- **High pick = low pick shifted up 500 mm.** The board top is at z_arm + 50 for both shelves, so one pose set, one torque
  case and one software routine cover both. The lift goes to z_arm = measured board top − 50 (**pinned** in the driver and
  in `poses_b.py` rev 3; rev 2 let two high-shelf rows choose 840).
- **IK branch pinned:** pan within ±1° of the line to the item, wrist roll in the 0° family (the chain rule already forbids the
  negative-roll family at the drop). Four light 50 mm-deep study rows landed on a pan ±6° / roll ±145° branch; their loads are
  lower, but the driver must not take that branch.
- At the pick lifts the bumper nose is 22 mm above the board top, and the stage clears the shelf by 31.8 mm nominal
  (25.6 mm docked 10 mm too close).

### 1.4 The only allowed motions: verified chains (`paths_b.py`, 30/30 pass, rev 3 shared carrier)

![Verified chains](compare_B_verified_paths.png)

**Chain:** stow → r 150 → (lift to 800 for the high shelf) → pre-grasp joints → stage to r 339 at hover height →
descend 80 mm → close → lift the item 20 mm over the nose → retract to r = x_drop − 181 → (lift down to 300) → move out to
y −260 → lower → slide in to y −160 → open → up 120 mm → r 0 → stow.

**Coverage:** both shelves; item depths 50/100/150 mm; drop x 150/220/290; docking error −10 and +10 mm at 50, **100** (the
governing load row, added in rev 3) and 150 mm deep. Re-run with the uncut shared carrier, the deck bosses, the base side stop
and the J15 module connector kept on the stage bracket: minimum clearances unchanged.

**Minimum clearances:**
- links: 19.3 mm;
- held item vs environment: 20.0 mm;
- held item vs the arm's own links: 5.7 mm;
- stage vs shelf: 13.0 mm;
- cable loop including a 25 mm swing allowance: 62 mm.

**Hard motion rules that come out of the paths:**
- **The lift moves only with the stage at r ≤ 150.** At r 339 the deck passes the board edge at 7 mm, or −3 mm when
  docked too close.
- **Positive wrist-roll family only.** The negative family puts the gripper 2 mm into the spine at the drop.
- **Docked too close:** the stage stops short (r = 339 + shift) so the arm pose stays nominal.
- **No free planning in week 1.** Folding the arm backward can reach the mast, carriage, head and its own stage
  (`results.json` → envelope).

### 1.5 Basket placement

![Basket drop](compare_basket_drop_iso.png)

- **The bin stays where it is** (x 85..325, y −200..−30, z 114..204). `base.py` is not changed.
- **Release line:** y −160, TCP z 339, x 120..290. The item lands 7 mm inside the −Y wall, and its top stays 19 mm below
  the spine.
- **New printed funnel lip** clips onto the bin's −Y rim (y −215..−200, z 204..219) and catches an item that lands on the
  rim.
- **Keep the 5-8° bin floor slope toward +Y** (already in the spec) so items slide away from the drop line.
- **Item size limits for the drop:**
  - ≤ 80 mm along X (the jaw axis);
  - ≤ 100 mm across Y, released at y = −195 + w/2;
  - ≤ 120 mm tall.
- **Stage cables:** a free-hanging 330 mm service loop, flat-laced to about 18 x 6 mm. It runs from a P-clip on the stage
  bracket's −Y face to a P-clip under the deck's −Y overhang. The spine's −Y face is left empty so the drop strip stays
  clear. This **supersedes the rolling loop in `elec_sw.md` §4**.

### 1.6 Stow and driving

![Stow](compare_stow_iso.png)

- **Stow pose:** r 0, z_arm 300, SO-100 folded with its top at z 601, every link inside the base outline. Carried through
  the whole lift range at r 0/170/339 with ≥ 16.5 mm clearance.
- **Printed rest on the deck with an SO100_STOWED lever switch** (from `elec_sw.md`), with torque on at 30 % while
  driving.
  - The base drives only when the switch is closed.
  - ARM is refused while it is open. HOME needs ARMED, so this also forces "re-stow before the stage re-homes".
  - **The rest is not yet modelled.** It must fit inside the stow pose's 16.5-28.7 mm gaps. Until it exists the base
    cannot drive, which is the fail-safe outcome.

---

## 2. Comparison of the two modules (fallback REV5.1 elbow module vs default SO-100 module)

| Topic | Elbow module (fallback, REV5.1) | SO-100 module (default, B_final) | Better |
|---|---|---|---|
| **Reach into the shelf** | TCP x up to 599 at elbow 0 (reach capped at 209), grasp centre ≈ 180-199 mm behind the face; 39 mm margin over the 560 requirement | TCP x 570 at r 339 (150 mm deep); 200 mm deep reachable only at SF 1.9. **No stroke margin**: the deep picks sit at the stroke end, so docking error adds to the lever | current |
| **Approach** | horizontal side grasp; high board only inside a **21 mm lift window** (z_arm 938.5-960) | top-down; fixed z_arm = board top − 50; nose 22 mm over the board at either shelf, insensitive to docking error | B |
| **Payload** | **0.35 kg anywhere** (gripper servo SF ≥ 2, slip SF 3 by the hang test); lift, stage and elbow sized for 0.5 kg | **0.25 kg** ≤ 100 mm deep, **0.05 kg** at 100-150 mm (0.20 if dynamic SF 2 is accepted). Meets **static SF ≥ 3 in the grasp pose** with the docking-measurement error, yaw and lateral offset included | elbow (mass); B (margin rule) |
| **Item size** | ≤ 50 mm wide (capture margin) | ≤ 80 mm along the jaws, ≤ 100 mm across, ≤ 120 mm tall; jaw opens about 85 mm | B |
| **Basket drop** | elbow flip 180° with the item, lift ≥ 450, base and stage still; 3 drop points | sideways lower and slide-in at y −160, any x 120..290; no swing of the item | B |
| **Stability (tip push at the TCP, high shelf)** | 15.8 N (MuJoCo, corner casters + elbow, 0.5 kg) | 16.3-17.0 N over all 65 study rows (closed form ÷ 1.07; 16.3 N at 0.25 kg). **MuJoCo not re-run: gate M1 before the deck is printed** | equal |
| **Self-tipping** | stage stall cap 6-8 N at the TCP | the SO-100 can push 13-30+ N, so it needs pan `Max_Torque_Limit` 35 %, a 50 % torque limit when empty, the tilt guard, and the R9 lift interlock | current |
| **Robot mass** | 11.95 kg + item | 12.37 kg + item | current |
| **Lift carriage** | 26.8 N per V-wheel at 160 mm pairs (lower with C1) | 34-38 N with 160 mm pairs → **C1 (200 mm pairs, required): 26.8-28.2 N at the 0.25 kg cap (×1.2 arm mass); 28.4-30.3 N if a 0.35 kg item were forced** | elbow |
| **Stage carrier wheels** | 41 N front-top | 22.6-27.8 N | B |
| **Module contents (what is swapped)** | moving 2020 bar, ribbon floors and bridge tray, elbow (yoke, hub, horn, servo, 2x 608, M8 axle, stops and sleeves, striker, shear pins, switch block), forearm 2020, gripper frame and fin-ray fingers, SER0044 gripper, gripper board, wrist-camera mount, its 10-way rolling ribbon + USB loop to J15 / J16 (`robot_b.NOT_FITTED_SO100`) | SO-100, deck, 2 clamp bars, stow rest + SO100_STOWED lever, adapter, free-hanging service loop to J12S / J15 | — |
| **Shared (fitted for both)** | stage, spine, belt, NEMA 17, end cap, **5 mm nose**, **REV5.1 carrier + deck-boss block**, home switch + striker, module connector panel on the stage bracket (J12S ARM-12V, J16 ARM-5V, J15 ARM-SIG), mast with C1, bin funnel lip | same | — |
| **Swap time (estimate)** | SO-100 → elbow: remove deck (4 M5) and service loop, fit bar (3 M5 roll-in T-nuts), ribbon floors and bridge tray, plug J15 / J16, cap J12S, set `END_EFFECTOR`: ≈ 45 min | elbow → SO-100: the reverse, then the post-mount TCP check: ≈ 45 min | — |
| **Cost** | team-bought elbow SER0044 + spare (kept) | Build18 $0; team ≈ +$9 (USB-C cable) | — |
| **Build time (estimate)** | elbow + forearm + gripper + wrist cam still to finish in CAD, print, calibrate (feeler stops, fuse pins) and gate (R-E10): about 2-3 person-days | prints ≈ 10-12 h machine time; assembly and harness ≈ 0.5 day; day-0 gates ≈ 0.5 day; mechanical CAD (deck, rest, reprints) ≈ 1 day | about equal |
| **Robustness** | custom printed elbow with a shear-pin fuse; 3 PWM servos with analog feedback sharing ground; elbow flip is the riskiest motion (sim: fast flip SF 1.5; travel with item SF 1.1-2.0) | assembled COTS arm, absolute encoders, per-joint load and voltage readback, no flip. New risks: printed SO-100 links, servo sag (5-10 mm), USB single point of failure, 12 V overvoltage on a fresh pack, docking sensitivity | B, slightly |
| **Software effort** | in place: ESP32 PWM gripper and elbow, CONTRACT v1.2, existing mission states | new `so100_driver` (rclpy + feetech-servo-sdk), calibration jig, IK port, 30 chains as primitives, URDF and CONTRACT v1.3, firmware and mission edits: **about 2-3 person-days, of which about 2 are net new** | current |
| **Perception** | head-cam AprilTag + wrist camera alignment | head camera sees the whole tag only with the lift down and the arm stowed; the arm occludes it at pre-grasp. **Look-then-reach open loop**, ±9.5 mm X tolerance vs about 10 mm tag error = **marginal**; gate G-P with the wrist camera as fallback | elbow |
| **LeRobot potential** | none | teleop with a leader arm (if owned), ACT imitation learning with head + wrist camera, policy training on gpu-4090; the same arm keeps working on the bench | B |

**Summary:** the SO-100 module trades reach margin, payload (0.25 vs 0.35 kg) and some software time for not depending on
the riskiest unfinished mechanism, wider items, drop freedom and the LeRobot path. Because the elbow module stays fitted-ready
on the same carrier, the team can switch back in under an hour if the SO-100 fails a gate.

---

## 3. Loads and actuators (12 V STS3215 at 11 V, hot: 2.29 N·m design capability)

All rows: `tol_results.json` rev 3 (65 collision-checked poses, re-run 2026-11-22), SO-100 mass ×1.2, 11 V, hot, short item
(grasp 35 mm above the board); identical on the low and high shelf (same relative pose at z_arm 300 / 800).

| Check | Result | Limit | Verdict |
|---|---|---|---|
| Rev 2 headline re-run: 100 mm deep, +10 mm true docking, 0.30 kg / 0.35 kg | static 3.03 / **2.81**, dynamic 2.79 / 2.58; limit 0.307 kg at static SF 3 | 3 / 2 | **numbers unchanged by the re-run**; 0.30 kg rule withdrawn (margin 7 g) |
| **0.25 kg, 100 mm deep, true docking +15 mm** (tag-measured +5 band + 10 mm tag error; interpolated between +10 and +20) | static ≈ 3.14, dynamic ≈ 2.90 | 3 / 2 | **PASS** |
| 0.25 kg, +20 mm true docking (tag error at the old +10 band) | static 2.99, dynamic 2.77; limit 0.249 kg | 3 / 2 | on the limit, why the band is now +5 |
| 0.25 kg, +15 mm true docking and +2° yaw / +15 mm lateral (interpolated) | static ≈ 3.0 / ≈ 3.07 | 3 | PASS, on the limit with yaw |
| 0.25 kg, +10 mm, **base yaw ±2°** | static 3.36 / **3.14** (−2° / +2°) | 3 | PASS |
| 0.25 kg, +10 mm, **lateral item offset ±15 mm** | static 3.25 / 3.22 | 3 | PASS |
| 0.25 kg, +20 mm and +2° yaw (or +15 mm lateral) stacked | static 2.86 (2.96), dynamic 2.65 (2.73) | 3 / 2 | outside the rule (needs both a 10 mm tag error and 2° yaw); dynamic still passes |
| **Deep row 150 mm, 0.05 kg** | +10: static 3.25; +20: 3.04; +20 and +2° yaw: 2.95 | 3 | **0.05 kg cap** (rev 2's 0.08 kg was interpolated; the +10 short row now run gives 0.086 kg, +20 gives 0.056 kg) |
| Deep row, dynamic SF 2 criterion (team option) | limit 0.264 kg at +10, 0.225 kg at +20, 0.209 kg at +20 and +2° | 2 | 0.20 kg if accepted |
| Gripper, default `Protective_Torque` 20 % (7.2 N) with pads μ 0.64 | SF 3.76 at 0.25 kg (0.313 kg at SF 3) | 3 | PASS (pads mandatory) |
| Lift-carriage V-wheels with **C1 (required)** | 26.8-28.2 N at 0.25 kg; 28.4-30.3 N at 0.35 kg; 160 mm pairs 34-38 N | 30 N | PASS with C1 |
| Lift-carriage moment, all rows | 10.7-11.4 N·m at 0.25 kg; up to 12.1 N·m at 0.35 kg | **T8 gate 12 N·m** (rev 2: 11) | T8 raised to cover the study |
| Stage carrier V-wheels | 22.6-27.8 N | 30 N | PASS (better than the elbow module) |
| Spine / crash | SF 10-11 / 3.5 | 3 | PASS |
| Lift NEMA 17 + Tr8x2 at 0.6 A | dynamic SF 2.91-3.12 | 2 | PASS, no change |
| Stage belt | SF 1.43-2.68 | W-A1 waiver | same as the elbow module; **BT-2b drag gate mandatory** |
| Tip push at the high shelf | 16.3-17.0 N (closed form ÷ 1.07, every row; no floor slope, no carriage droop) | 15 N | margin ≈ 9 %; **M1 MuJoCo is a gate before the deck is printed** |
| Upward crash (lift drives the TCP into a board) | robot tips at 36-44 N; lift stall 317 N | | **R9 interlock** |
| TCP droop, 150 mm deep | structure ≈ 8 mm with C1 + servo sag 5-10 mm (estimate) | 10 mm uncompensated | compensated by per-shelf offsets (R7) |

**What the bench must still prove (gate G6, section 8):** every SF above uses the servo capability 30 kg·cm × 11/12 × 0.85
= 2.29 N·m. G6 measures it directly instead of trusting the datasheet.

**Grocery check:**
- At 0.25 kg in the front row: tea box, crisps, a 250 g pasta pack (weigh it: packs run 0.25-0.27 kg with the box), a small
  cereal box, a 200 g biscuit pack.
- **A full 330 ml can (0.35-0.37 kg) is too heavy for the SO-100 module.** The demo can should be an empty or part-filled
  can, or a lighter item. Deep-row items are light props (≤ 0.05 kg: an empty box, a crisps multipack sleeve).

---

## 4. Electrical (12 V baseline; matches elec REV C4 and fw PROTO 1.3, both already updated for the two modules)

- **One shared module connector panel on the stage bracket** (fixed), installed once for both modules:
  - **J12S "ARM-12V"** XT30 (female, source side): BUS_SW (after the e-stop relay) → **F7 10 A** → J12 → J12S. Doubled 18 AWG
    per leg; the two ground conductors terminated separately; 470 µF/35 V at the SO-100 adapter. No converter.
  - **J16 "ARM-5V"** XT30, **gender-reversed** (male on the source side), from the existing 5 V servo rail after F6: the
    elbow module's SER0044 supply. The two XT30s cannot be cross-mated, so a 5 V servo can never see 12 V.
  - **J15 "ARM-SIG"** 2x5 keyed box header on the stage-bracket cheek (the existing REV5.1 module connector, `arm.py`
    IDC_F): PWM_GRIP, GRIP_FB, PWM_ELBOW, servo grounds, and **ladder B** (LIFT_NUT_SEATED in series with the module's own
    STOWED switch, J15:10 → module → J15:9). J15 unplugged = open chain = LADDER_FAULT (fail-safe).
  - The unused tail wears a **dummy plug**: J12S with the elbow module on; J16 with the SO-100 on.
- **SO-100 module side:** J12S → adapter power; USB-C 2.0 from TB4 #2 → Waveshare Bus Servo Adapter (A), udev
  `/dev/autocart_so100`; J15 used only for ladder B (SO100_STOWED lever in the deck rest); PWM pins unconnected. All of it
  in the free-hanging 330 mm service loop (section 1.5).
- **Elbow module side:** unchanged REV5.1 (J16 5 V, J15 signals, wrist USB, rolling ribbon); ELBOW_STOWED in the ladder B
  slot. No elbow wire is deleted anywhere.
- **Voltage at the servos:** 12.6-13.2 V typical, 11.6 V worst-case hold.
- **Current:** peak 9.6 A for ≤ 2 s (three joints jammed), about 10.3 A on the battery side, inside the BMS 15 A / 5 s
  rating.
- **Overvoltage:** the robot is charged with J1 disconnected (rev C3 rule), so the servos never see 14.4-14.6 V.
  - The driver does not enable torque above **13.8 V** (surface charge) and waits for the pack to settle.
  - **Day-0 check:** `Max_Voltage_Limit` on all six servos.
  - Fit the Pololu D42V110F12 ($69.95) only if the limit is too low to live with.
- **E-stop:** the arm goes limp (category 0; one contact still cuts every actuator). Energy released ≤ 4 J, so the worst
  outcome is a dropped item.
- **Ground fault guard:** the driver compares `Present_Voltage` with the ESP32 `vsw_mV`. A difference of more than 1 V
  while moving relaxes the arm and raises a fault.
- **Module select:** firmware CONFIG 26 `end_effector` (0 SO-100 default, 1 elbow), sent by the bridge from the one
  `END_EFFECTOR` setting before ARM and refused while ARMED. It gates the PWM outputs, the meaning of `switch_bits` bit 3
  (SO100_STOWED / ELBOW_STOWED), the ARM / HOME refusals and the R9 lift interlock (fw README, PROTO 1.3).

## 5. Software (week-1 minimum)

### 5.1 New package `autocart_so100`

- **`so100_driver`** (rclpy, Python 3.10, `feetech-servo-sdk`):
  - 50 Hz sync read, ramped joint targets, named poses;
  - close-until-current gripper;
  - `/so100/powered`, `/joint_states` (`so100_*` joints), a `--fake` mode.
- **Driver hard limits** (applied the same in teleop and missions):
  - R1: horizontal shoulder-to-TCP distance ≤ 230 mm, TCP z ≤ 1050 mm.
  - R3: tilt freeze; load watchdog; **`Torque_Limit` 50 % on shoulder_lift, elbow_flex and wrist_flex while empty**.
  - R4: `Acceleration` about 20; pan `Max_Torque_Limit` 35 % (EPROM); wrist roll 50 %.
  - Torque gate: ARMED and 10.5 V < V < 13.8 V.
  - No write at all while unpowered or not ARMED; on enable, write Goal = Present first, so there is no snap.
- **Motion:** the 30 chains in `paths_results.json` (`segments`) become the motion primitives, parameterised by shelf,
  item x and drop x. IK comes from `so100_kin.py` (numerical, approach-weighted). No MoveIt.
- **Calibration:** run `lerobot-calibrate` once (in its own Python 3.12 environment, with the driver stopped). Then run a
  **URDF-zero jig step**: arm on the rest, plus one inclinometer pose. It gives raw_A, q_A, sign and a scale check per
  joint, stored in `so100_calib.json`.
  - Redo it after every `lerobot-calibrate`.
  - Accept only if the TCP is within 5 mm of a ruler check.

### 5.2 Mission changes

PARK → dock and check the face x (**re-dock outside 410..425**, i.e. −10..+5 mm) → LOOK (lift down, arm stowed) → lift + stage (lift only at
r ≤ 150) → chain → grasp verify (gripper position) → lift-out, retract → place → stow (SO100_STOWED) → drive.

With `END_EFFECTOR = "elbow"` the REV5.1 mission (elbow flip, 0.35 kg rule) runs unchanged; the SO-100 states above are
selected by the same switch. "Never drive with an item" stays for both.

### 5.3 LeRobot (stretch, after the scripted demo works)

- Leader-arm teleop, only if the team owns a leader arm.
- ACT recording (about 50 episodes) with the head camera and a wrist camera; training on gpu-4090.
- A `GRASP_POLICY` mission state with a serial-port hand-over (`so100_owner:=ros|lerobot`).
- The SO-100 in the MuJoCo model from `vendor/so100_sim`.
- A `lerobot` conda environment already exists on the Mac, which shortens setup.

### 5.4 Perception plan

- **Week 1:** look-then-reach, with the jaws closing along X (the axis of the larger monocular depth error).
- **Optional touch-off:** lower the closed jaws onto the board top until the servo load shows contact. It measures the
  board height to about 5 mm (sag offset check). Not needed for the item rule: the −10..+5 re-dock band already covers the
  10 mm tag error at 0.25 kg.
- **Gate G-P on day 1:** at least 9 of 10 open-loop grasps per shelf. If it fails, fit the wrist camera on the SO-100
  gripper (stock 32 x 32 mount) with a small USB hub.
  - The camera board is already on the frozen Build18 list, so it stays in hand.

### 5.5 7.4 V servo branch (if day 0 shows C001 servos)

- Stall is 19.5 kg·cm at 7.4 V. That gives SF 1.6-1.7 at 150 mm deep and about 0.05 kg at the far pose.
- **Not usable for the grocery task.**
- **Options:**
  - (a) Swap in six 12 V STS3215 servos (team purchase; the price is not verified here, so check the vendor). The bus
    stays direct on BUS_SW.
  - (b) Keep the current elbow + gripper design.
- A Pololu D36V50F7 7.5 V buck ($24.95) would power a 7.4 V arm, but it does not fix the torque. Use it only for
  non-demo LeRobot play.

---

## 6. Exact BOM changes

### 6.1 Build18 list (`sheet/parts.json`, FROZEN at $494.87 and sent): **no line changes, $0**

The Build18 order is not touched. Every line keeps its use; the elbow-module parts are stored as the fallback module:

| Build18 line | Use with two modules |
|---|---|
| DFRobot SER0044, qty 2 ($31.80) | 1 head pan; 1 **elbow-module gripper** (kept with the fallback module) |
| Mini USB UVC camera board 38 x 38 ($35.00) | elbow-module wrist camera; also the **gate G-P** fallback on the SO-100 gripper (one board, it moves with whichever module needs it) |
| 2020 V-slot 500 mm 4-pack ($22) | moving bar and forearm stay with the elbow module; the spine is unchanged |
| GT2 kit, DFR1015 buck, everything else | unchanged (the DFR1015 still feeds the head pan servo) |

The `elec_sw.md` §8 figure (−$41.90, new total $452.97) is **withdrawn**. It assumed the frozen list could still change.

### 6.2 Team-bought (outside Build18)

| Item | Change | Approx. Δ |
|---|---|---|
| SER0044 #3 (elbow) + 1 spare (spec ELBOW actuator) | **keep ordered** (fallback module) | $0 |
| USB-C to USB-C **USB 2.0 data** cable, 2 m (3 m only if the measured route needs it) | add, unless one is in team stock ($0) | +$9 (estimate) |
| SO-ARM100 follower + Waveshare Bus Servo Adapter (A) + its stock 3-pin leads | already owned | $0 |
| **Net, unconditional** | | **≈ +$9** |

### 6.3 Lab stock, $0

- F7: inline ATC holder + 10 A fuse + 2 spares.
- About 5 m of 18 AWG silicone; a 470 µF/35 V capacitor; a 26 AWG pair.
- Lever microswitch for SO100_STOWED (a second one; the ELBOW_STOWED switch stays on the elbow module); P-clips; 2 XT30
  dummy housings.
- TPU or silicone gripper pads.
- PETG and TPU filament: deck 189 g, clamp bars, rest, funnel lip, carrier, nose.

### 6.4 Conditional (team purchase)

| If | Add | Price |
|---|---|---|
| G-P fails (open-loop grasp < 9/10) | small 4-port USB hub on the deck (the wrist camera is already owned) | about $10 |
| G3: `Max_Voltage_Limit` too low to wait out surface charge | Pololu D42V110F12 (#5677) between J12 and the adapter | $69.95 |
| USB ground-fault insurance | ADuM3160 USB isolator module | about $15 |
| Day 0 shows 7.4 V servos | six 12 V STS3215 (price unverified), or stay on the current design | — |
| Lab stock has no second lever switch | lever microswitch | about $2 |

---

## 7. Change requests to the other workflows (rev 3: ADDITIVE ONLY; nothing here removes or disables the elbow module)

Rule for every request: the elbow module (REV5.1) must still build, fit and run with `END_EFFECTOR = "elbow"`. Status is what
was found in the other folders on 2026-11-22 evening (read-only here).

### 7.1 CAD (`cad/src`)

| # | File | Change | Status |
|---|---|---|---|
| CAD-1 | `arm.py` | **Keep every REV5.1 part.** Add an `END_EFFECTOR` switch to `parts()` / `build()`: "elbow" = REV5.1 as today; "so100" = stage + shared carrier + `so100_deck` (with rear lip and side stop), 2 clamp bars, stow rest + SO100_STOWED lever pocket, P-clip points for the 330 mm service loop, SO-100 meshes from `cad/so100/vendor/so100_sim` (Apache-2.0, keep the LICENSE). **Shared carrier** = `p_carrier()` unchanged + the deck-boss block (x −31..8, y −88..−60, z +103..+116; 4x M5 at x −23/−1, y −81/−67; side-entry nut pockets z +105..+109). **Do not cut the carrier** (rev 2's cut below z + 52 removed the home striker). `bumper_nose` 5 mm deep (tip x 397) for both. Target pip (10 mm, printed) glued on the end-cap crossing plate at (387.5, −82). | open |
| CAD-2 | `mast.py` | C1: wheel pairs at −80 / +120 (200 mm), grown upward. **Done in rev3e.** Remaining: **raise `T8_NM` from 11 to 12** (the study's carriage moment reaches 11.4-12.1 N·m at 0.35 kg; 12 covers every row). Checked here against rev3e: top wheel pair 11.5 mm from the top cap at z_arm 960 and 7.7 mm from the head's mast screw at the 971.6 crushed bound; the lift stops did not move, so z_arm 300..960 and the elbow's high-board window 938.5..960 are unchanged. | C1 done; T8 12 open |
| CAD-3 | new printed clip (base untouched) | bin funnel lip on the −Y rim (fitted for both modules; the elbow drop points are above it) | open |
| CAD-4 | `spec.py` (constants under the ARM MODULE DECISION block) | `END_EFFECTOR = "so100"` (or "elbow"); `SO100_MOUNT` (pan 41 + r, y −110, base z_arm + 132); `ITEM_MAX_KG = {"so100": (0.25 front ≤ 100 mm, 0.05 deep 100-150 mm), "elbow": 0.35}`; `ITEM_MAX_ALONG_JAW_MM` 80 / `ITEM_MAX_ACROSS_MM` 100 / `ITEM_MAX_H_MM` 120 for so100 (elbow keeps `ITEM_MAX_WIDTH_MM` 50); `HIGH_PICK_Z_ARM = board_top − 50`; `LIFT_ONLY_AT_R_MAX` 150; `DOCK_BAND_MM = (−10, +5)` for so100; `SHELF_HEADROOM_MM` ≥ 360; `DROP_LINE`; `SO100_LIMITS` R1-R9. **Keep** `ELBOW`, `ELBOW_SWING_MIN_Z_ARM`, `HIGH_BOARD_Z_ARM_WINDOW`, `REACH_CAP_ELBOW_OUT` (used when `END_EFFECTOR = "elbow"`). | open |
| CAD-5 | `assembly.py` / integration | both variants: poses, stability, URDF/MJCF selected by `END_EFFECTOR`; re-run the integration interference sweep for the elbow variant with the shared carrier and the 5 mm nose (this study checked the boss block against every REV5.1 part: ≥ 4.0 mm) | open |

### 7.2 Electrical (`elec/`): done in REV C4 (wiring_table.csv, pinmap.json); kept here as the record

- **E1:** F7 10 A on BUS_SW → J12 → **J12S ARM-12V** on the stage-bracket panel. The 5 V servo pair moved to its own
  gender-reversed **J16 ARM-5V** (kept, not cut). Doubled 18 AWG, separate ground terminations, 470 µF/35 V. ERC C07 and the
  BUS_SW inrush re-run are the owner's check.
- **E2 (replaces rev 2's "delete"):** PWM_GRIP, GRIP_FB, PWM_ELBOW, the gripper board, the 10-way rolling ribbon, W5190 and
  the wrist-camera run **stay** as the elbow module's harness, ending at J15 / J16. The SO-100 harness does not use them.
- **E3:** ladder B continues through **J15:10 → module STOWED switch → J15:9**: SO100_STOWED on the deck rest, ELBOW_STOWED
  on the elbow module; same bands. J15 unplugged = fault.
- **E4:** USB map: TB4 #2 = "ARM" (SO-100 adapter, or the elbow module's wrist camera). udev rules for both.
- **E5:** budget per variant (`elec_sw.md` §2.5 for the SO-100). **E6:** SO-100 stage harness = free-hanging 330 mm service
  loop; the elbow keeps its rolling loop. Both are module-side harnesses from the same panel.

### 7.3 Firmware (`fw/`): done in PROTO 1.3 (fw README: 56/56 native tests, SIL both variants)

- **FW1:** CONFIG 26 `end_effector` gates the features: SO-100 = no PWM on GPIO13/19, grip = 0 / FEAT_ELBOW = 0 in HELLO,
  `switch_bits` bit 3 = SO100_STOWED, ARM / HOME refusal detail 6; elbow = REV5.1 behaviour unchanged.
- **FW2:** lift only at r ≤ 150 (SO-100) and **R9** (no upward lift move with the TCP in a bay unless SO100_STOWED or
  `TCP_CLEAR`). Remaining request: move `SO100_LIFT_R_MAX` into `sw/constants.yaml` (the fw README notes it).

### 7.4 Software (`sw/`)

- **SW1:** CONTRACT v1.3 with **both** joint sets: `so100_*` from `so100_driver` when `END_EFFECTOR = "so100"`; `elbow_joint`,
  `gripper_joint`, `grip_*`, CONFIG 15-18 kept for "elbow". One `END_EFFECTOR` value in `sw/constants.yaml` feeds the bridge
  (CONFIG 26), the xacro arg, the mission and the item rules.
- **SW2:** new package `autocart_so100`: driver, `--fake`, calibration jig tool, named poses, IK port **with the branch pinned
  (pan within ±1° of the item line, roll 0° family, z_arm = board top − 50)**, chain primitives from `paths_results.json`.
- **SW3:** xacro arg `end_effector:=so100|elbow`; SO-100 fixed joint from section 1.1.
- **SW4:** mission state machine of section 5.2 for "so100"; REV5.1 states for "elbow". Re-dock rule R8 band −10..+5 mm for
  "so100". Item rules R5 per module. Per-shelf sag offsets R7. Post-mount TCP check (section 1.1) as a startup step after
  every SO-100 mount.

### 7.5 Sim (`sim/`)

- **SIM1 (required gate M1, before the deck is printed):** MuJoCo tip-over case (high shelf, r 339, 0.35 kg) with the SO-100
  mass model, plus a 1° floor slope and the measured carriage droop (T8). Pass ≥ 15 N.
- **SIM2 (stretch):** the SO-100 subtree in `autocart.xml`, driven by `so100_driver --fake`.

### 7.6 Sheet (`sheet/`)

- **SHEET1:** no Build18 line changes. Notes: "SO-100 module default, elbow module fallback (both kept); SER0044 #2 = elbow
  module gripper; wrist camera shared (elbow module / G-P fallback); elbow SER0044 team purchase kept; USB-C 2.0 cable
  team-bought."

---

## 8. Bench tests and gates

**Day 0, before anything arm-specific is printed (about 3.5 h). This is the go/no-go; a fail means `END_EFFECTOR = "elbow"`.**

| Gate | What | Pass |
|---|---|---|
| **ID** | Bench supply at 7.0 V (safe for both versions): scan IDs 1-6 at 1 Mbps; read model, `Max_Voltage_Limit`, `Min_Voltage_Limit`, `Unloading_Condition`, torque limits, power-up torque state | 12 V servos confirmed; otherwise section 5.5 |
| **G1** | Weigh the assembled SO-100 | ≤ 0.98 kg (URDF 0.81 kg x 1.2) |
| **G2** | Gripper registers 34/35/36; squeeze a luggage scale and read it after the 2 s trip | ≥ 8 N sustained; if short, `Protective_Torque` 30 % on the gripper only |
| **G3** | `Max_Voltage_Limit` against the pack (14.6 V full, 13.6-14.0 V surface charge) | live with the 13.8 V wait, or fit the D42V110F12 |
| **G4** | `Present_Load` on shoulder lift and elbow flex holding 0.25 kg in the 100 mm-deep pick pose (joints from `tol_results.json`, row 100 / +10 / grasp 35) | within 20 % of the model |
| **G6 (new)** | **Direct capability proof** at 11.0 V bench supply (≥ 10 A), arm clamped to a bench deck in the 100 mm-deep, +15 mm pick pose, foam under the load: (a) **hold 0.75 kg (3 x the 0.25 kg cap) for 10 s**; (b) **lift 0.50 kg (2 x) through the 80 mm lift-out** at the R4 acceleration. Shipped protection registers (do not raise `Overload_Torque`) | (a) no overload trip, TCP drop ≤ 10 mm, no servo above 70 °C; (b) completes with no trip. A trip in (a) means the real capability is below 2.29 N·m: set the cap to the largest load held for 10 s ÷ 3 |
| **SHELF** | Real demo shelf: board top heights, free height above the high board, face straightness | **≥ 360 mm free above the high board**; no top panel or third board below z ≈ 1210 |
| **MEAS** | Clamp-lip geometry, **base rear and −Y side edges (datum faces)**, base footprint, cable exit side, jaw opening (about 85 mm) and TCP offset | sets the clamp bars, the deck lip and side stop, the P-clip and the item limits |

**Days 1-3, after assembly:**

| Test | Pass |
|---|---|
| BT-2b stage belt drag with the SO-100 on the carrier | ≤ 3.5 N |
| T8 lift carriage at **12 N·m** (with C1; covers both modules) | droop ≤ 4 mm, no growth in 10 min |
| **Post-mount TCP check** (pip on the end-cap crossing plate) after every SO-100 mount | jaw tips 0-4 mm above the pip, centred ±3 mm |
| **Elbow fallback fit check** (once, before the SO-100 is first mounted): fit the elbow module on the shared carrier, home the stage (striker trips the switch at r −1), sweep elbow 0-180 at r 0 / 339, lift to 960 | no contact with the deck bosses; home trips; REV5.1 integration clearances hold |
| Electrical bring-up (`elec_sw.md` §7): F7, J12 polarity, ground < 0.1 Ω with USB unplugged, e-stop cuts the bus in < 0.5 s; e-stop during streaming (no motion before ARM, no snap); USB pull mid-motion; re-stow sequencing; drop test; sill crossings with the arm seated | all as specified |
| Calibration jig + 5 mm FK ruler check | ≤ 5 mm at the TCP |
| R6 pads: tilt test ≥ 33°; hang 1.05 kg for 15 s | no slip |
| R7 sag offsets: TCP z error at 0 and 0.25 kg, x 470/520, both shelves | offsets stored |
| **G-P** open-loop grasps, 10 per shelf, docked by the real pipeline | ≥ 9/10, or fit the wrist camera |
| **G5** ±X self-push: slow 10 N push at the TCP, high-shelf height | arm frozen before 3° tilt; latency logged |
| Cable loop drive test: 5 sill crossings, stage cycled 50 times | no snag; loop bottom radius ≥ 25 mm |
| **M1** MuJoCo tip re-run (sim), **before the deck is printed** | ≥ 15 N |
| End-to-end: 10 full picks → basket per shelf, front row 0.25 kg items | ≥ 9/10, no collisions |

---

## 9. Risks (ranked) and how they are covered

1. **Open-loop grasp accuracy.** ±9.5 mm tolerance against about 10 mm tag error. Covered by G-P, the touch-off option
   and the wrist-camera fallback (already owned).
2. **Docking error eats servo margin** (about 6 g of item limit per mm). The deep picks sit at the stroke end. Covered by
   the 0.25 kg cap with the R8 band −10..+5 mm, which includes the 10 mm tag error (true error ≤ +15 mm), and by G6.
3. **Shelf headroom.** A real shelf with a top panel or third board below z ≈ 1210 blocks the high pick. Covered by the
   day-0 SHELF gate; otherwise a different high-shelf approach (not studied).
4. **The SO-100 can tip the robot by itself.** Covered by driver torque limits (pan 35 %, 50 % when empty), the tilt
   guard, R9, and G5.
5. **Lift-carriage wheel overload** (34-38 N vs 30 N without C1). C1 is in `mast.py` rev3e and is required; T8 at 12 N·m.
6. **12 V overvoltage on a fresh pack.** Covered by charging with J1 off, the 13.8 V wait, G3 and the conditional clamp.
7. **Servo sag and backlash** (5-10 mm, estimated). Covered by R7 per-shelf offsets and the G4 check.
8. **Stow rest not yet in CAD.** Until it exists the base cannot drive (fail-safe). About 2 h of CAD and print.
9. **Software schedule:** about 2 extra person-days. Covered by keeping LeRobot out of the critical path and using the
   verified chains as fixed primitives.
10. **Hanging cable loop swing.** Covered by the drive test; fallback is a 10 x 15 drag chain on the same path.
11. **Statics only.** No dynamic SO-100 simulation; URDF masses and dimensions are vendor values. Covered by M1, G1, G4
    and the direct G6 proof.
12. **Module swap repeatability.** A mis-seated SO-100 base (1° ≈ 8 mm at the TCP). Covered by the lip + side-stop datum
    and the post-mount TCP check. The elbow module re-fits on the unchanged C-pocket (one way, keyed by the ledges).
13. **Axes not studied.** Lateral offset ±15 mm and yaw ±2° were run in rev 3. Floor slope, supply below 11 V and grasp
    heights other than 35 / 60 mm were not; G6 at 11 V and M1 with a 1° slope cover the first two.

**Inconsistencies between the stream documents, resolved here:**

| Topic | `elec_sw.md` says | Resolved to |
|---|---|---|
| Gripper torque setting | `Protective_Torque` 30 % | default 20 %; 30 % only if G2 < 8 N (`loads.md` §2c) |
| Stage cable routing | rolling loop on the spine's −Y face | free-hanging 330 mm service loop (`geometry.md` rev 2) |
| Grasp poses (§1, §11 item 2) | old torques: SF about 1.8 at 0.35 kg | superseded by `loads.md` rev 3: 0.25 / 0.05 kg caps |
| Removal of elbow wiring, PWM pins, J12 from the DFR1015 (§8, §10) | delete | **superseded**: everything is kept for the elbow module (elec REV C4, fw PROTO 1.3) |
| BOM | −$41.90 on the Build18 list | Build18 frozen, $0; changes are team-side |
| R8 near-side docking limit | −14 mm (in the `loads.md` body) | −10 mm |
| Wrist camera | not fitted in week 1 | not fitted in week 1, but `loads.md` R7 relies on it, so it becomes the G-P fallback |

## 10. Open decisions for the team

1. Accept the SO-100 item rule (0.25 / 0.05 kg, heavy items in the front row) and the ≥ 360 mm headroom; otherwise fit the
   elbow module (0.35 kg anywhere).
2. Deep-row criterion: static SF 3 (0.05 kg) or dynamic SF 2 (0.20 kg) in the grasp pose.
3. Is a leader arm owned? It only matters for the LeRobot stretch.

## Files

**This study (`cad/so100/B_final/`):**
- `so100_on_stage.md` (this file)
- `geometry.md`, `loads.md`, `elec_sw.md`, `TEAM_INPUT.md`
- `robot_b.py`, `paths_b.py`, `poses_b.py`, `loads_b.py`, `loads_tol.py`, `so100_kin.py`, `module_swap_check.py`
- results: `results.json`, `paths_results.json`, `poses_cache.json`, `tol_results.json`, `loads_results.json`,
  `module_swap_results.json`; logs `poses_append_rev3*.log`, `tol_run_rev3.log`, `paths_run_rev3.log`
- rev 2 copies of the changed files: `_rev2_backup/`

**Renders:**
- `compare_pick_high_iso.png`, `compare_basket_drop_iso.png`, `compare_stow_iso.png`: the current design (left, from
  `cad/out/AutoCart_*`) next to B_final (right).
- `compare_B_verified_paths.png`: the verified chains, low shelf iso and high shelf side.
- The rest are in `renders/`.

**Vendor data:** `cad/so100/vendor/` (TheRobotStudio/SO-ARM100, Apache-2.0), logged in `vendor/DOWNLOADS.md`. No new
downloads were made for this synthesis.

## Rev 3 changes (2026-11-22, two-module decision + tolerance review)

- **Section 7 is additive.** Every rev 2 request that deleted or disabled elbow parts (delete `robot_b.DELETED`, carrier cut,
  retire the ELBOW constants, J12 cut from the DFR1015, pins to NC, ELBOW_STOWED reused, no PWM, cancel the elbow servos) is
  replaced by keep-and-select. Elec REV C4 and fw PROTO 1.3 had already done this; CAD-1/3/4/5 and T8 12 N·m are open.
- **Shared carrier:** REV5.1 carrier uncut + deck-boss block. Rev 2's cut also removed the stage home-switch striker; fixed.
- **Item rule 0.30 / 0.08 → 0.25 / 0.05 kg**; re-dock band ±10 → −10..+5 mm (tag error included).
- **Study re-run:** `tol_results.json` 46 → 65 rows. The headline case (100 mm, +10, short item, ×1.2, 11 V) is in the
  current file and reproduces rev 2 exactly (static 3.03 / dynamic 2.79 at 0.30 kg; 2.81 / 2.58 at 0.35 kg; 0.307 kg limit).
  Added: −10 / +20 at 100 mm short, 150 mm ±10 short (the deep cap is no longer interpolated), lateral ±15 mm, yaw ±2°, and
  +20 stacked with yaw / lateral. High-shelf lift pinned at 800 (two rows re-solved).
- **Chains 26 → 30** (100 mm deep at ±10 mm added), re-run with the shared carrier and J15 kept: 30/30, minima unchanged.
- **Hard datum** for the SO-100 base (rear lip + side stop) and a **post-mount TCP check** on a fixed pip.
- **Bench gate G6** (direct 3x hold / 2x lift capability proof) added; G4 at 0.25 kg.
- **C1 required**; wheel loads quoted at ×1.2 mass (26.8-28.2 N at 0.25 kg); **T8 11 → 12 N·m**.
- **M1** is a gate before the deck is printed, with floor slope and carriage droop.

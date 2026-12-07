# SO-ARM100 on the end of the telescoping stage: recommended design (B_final synthesis)

2026-11-22. Design study. Nothing outside `cad/so100/B_final/` was edited (`cad/src`, `elec`, `fw`, `sw`, `sim` and `sheet` are
read-only here). Every change to those folders is listed as a change request in section 7.

**What the team asked for:** keep the telescoping stage and use the team's own SO-ARM100 (LeRobot follower, 6x Feetech
STS3215) as the end effector at the end of that stage. It replaces the bar, the elbow, the forearm and the SER0044 gripper.

**Sources merged here** (all in this folder; they hold the detail and the numbers behind every line below):

| File | Content | Status |
|---|---|---|
| `geometry.md` rev 2 + `robot_b.py`, `paths_b.py`, `poses_b.py` | layout, reach, stage-vs-shelf, verified pick → basket paths, headroom, camera, docking | current; governs geometry |
| `loads.md` rev 2.1 + `loads_b.py`, `loads_tol.py` | servo SF, item caps, gripper, stage, mast, lift, tip-over, rules R1-R9, gates G1-G5 | current; **governs item caps** |
| `elec_sw.md` rev 2 | power, bus, USB, e-stop, stow interlock, calibration, software | partly stale; reconciled in section 9 |
| `results.json`, `paths_results.json`, `poses_cache.json`, `tol_results.json` | raw results | |
| `renders/` and `compare_*.png` | renders | |

---

## 0. Answer in one page

**Verdict: buildable in one week and strong enough, with conditions.** The SO-100 stands upright on a printed deck bolted to
the existing V-wheel carrier. The telescoping stage is unchanged: uncut 500 mm 2020 spine, belt-driven NEMA 17, stroke
0..339. All 26 pick → basket chains pass the collision check with a 66 x 120 mm can in the jaws. The 12 V servos meet
static SF ≥ 3 and dynamic SF ≥ 2 in the worst combined case, within the item rule below.

**What the team has to accept to adopt it:**
1. **Item rule.** Up to **0.30 kg** for items up to 100 mm behind the shelf face. Only **0.08 kg** for items 100-150 mm
   behind it (0.25 kg if the team accepts dynamic SF 2 in the grasp pose). Today's design allows 0.35 kg anywhere. Heavy
   items go in the front row of the demo shelf, which costs nothing because the team owns the shelf.
2. **Docking within ±10 mm** of nominal (face at x 420), or the robot backs out and re-docks. The deep picks sit at the
   end of the stage stroke, so any docking error adds directly to the servo lever.
3. **About 360 mm of free height above the high board.** The picks are top-down and the arm top reaches z ≈ 1201.
4. **Mast change C1.** The lift-carriage wheel pairs go from 160 to 200 mm apart. There is a documented fallback if the
   mast owner cannot do it this week.
5. **About 2 more person-days of software:** a new `so100_driver`, calibration and scripted waypoint chains.

**Why it may be worth it:**
- It deletes the elbow subsystem, which is the least finished part of the robot. The elbow, forearm and wrist camera are
  still open in CAD (integration report), and they bring a shear-pin fuse, feeler calibration, an 18-step rule list and a
  180° flip with the item swinging.
- It replaces them with a finished 6-DOF arm that has absolute encoders and load feedback.
- It grasps wider items: up to 80 mm along the jaw axis, against a 50 mm limit today.
- It can drop anywhere along x 120..290 in the basket.
- It opens the LeRobot path (teleop and imitation learning) after the demo works.

**Cost:** $0 on the Build18 list, which is frozen at $494.87 and already sent. Team side: about −$23 (cancel or return
the two team-bought elbow SER0044s, buy one USB-C cable). Conditional extras are in section 6.

**Recommendation:** adopt, **subject to a day-0 go/no-go of about 3 hours** (section 8: identify and weigh the arm, read
the voltage registers, run the gripper and `Present_Load` checks, and measure the real shelf headroom). If day 0 fails,
the current elbow + gripper design stays, and nothing from the Build18 list has been consumed.

**Servo voltage.** `TEAM_INPUT.md` says the team's arm has the **12 V** STS3215, and everything is designed for that. The
brief says the version is unknown, so the 7.4 V case is handled too (section 5.5): **the 7.4 V arm is not usable for
groceries** (about 0.05 kg at the far pose). Step 1 on day 0 settles which version the arm has.

---

## 1. Recommended design

### 1.1 Mount

![High-shelf pick](compare_pick_high_iso.png)

- **SO-100 upright (pan axis vertical) on a printed PETG deck on top of the stage carrier.** Deck: 169 x 120 x 8 mm
  plate, x −95..74, y −170..−50, z_arm +124..+132 at r 0, about 189 g, 4-5 h print. It has a foot block on the carrier
  top, a front gusset and a rear locating lip, and it is held by **4x M5 into captive nuts in a reprinted carrier**.
- **Two printed clamp bars** (4x M5) grip the SO-100's own table-clamp lip. Nothing is drilled into the SO-100, so it
  can go back to the bench for LeRobot work in minutes.
- **Pose of the arm:** pan axis at (x 41 + r, y −110), base bottom at z_arm + 132, pan 0 = arm toward +X (the shelf).
  Shoulder-lift axis at (pan + 30.6, −110, z_arm + 251). URDF fixed joint from stage (r = 0) to `so100_base`:
  xyz (−4.2, −110, +132) mm, rpy (0, 0, +π/2).
- **Carrier reprint.** Adds 4 M5 captive-nut bosses (≥ 4 mm wall, nut ≥ 6 mm below the edge, because the part prints on
  edge). The deleted bar's C-pocket, ledges and striker are cut off below z_arm + 52.
- **TPU bumper nose reprinted 5 mm deep** (tip x 397, was 407). With the old nose, a robot docked 10 mm too close would
  pass the high-board edge with only 3 mm to spare on every lift move.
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
  case and one software routine cover both. The lift goes to z_arm = measured board top − 50.
- At the pick lifts the bumper nose is 22 mm above the board top, and the stage clears the shelf by 31.8 mm nominal
  (25.6 mm docked 10 mm too close).

### 1.4 The only allowed motions: verified chains (`paths_b.py`, 26/26 pass)

![Verified chains](compare_B_verified_paths.png)

**Chain:** stow → r 150 → (lift to 800 for the high shelf) → pre-grasp joints → stage to r 339 at hover height →
descend 80 mm → close → lift the item 20 mm over the nose → retract to r = x_drop − 181 → (lift down to 300) → move out to
y −260 → lower → slide in to y −160 → open → up 120 mm → r 0 → stow.

**Coverage:** both shelves; item depths 50/100/150 mm; drop x 150/220/290; docking error −10 and +10 mm.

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

## 2. Comparison with the current design (REV5.1: stage + elbow + 130 mm forearm + SER0044 gripper)

| Topic | Current elbow + gripper | SO-100 on the stage (B_final) | Better |
|---|---|---|---|
| **Reach into the shelf** | TCP x up to 599 at elbow 0 (reach capped at 209), grasp centre ≈ 180-199 mm behind the face; 39 mm margin over the 560 requirement | TCP x 570 at r 339 (150 mm deep); 200 mm deep reachable only at SF 1.9. **No stroke margin**: the deep picks sit at the stroke end, so docking error adds to the lever | current |
| **Approach** | horizontal side grasp; high board only inside a **21 mm lift window** (z_arm 938.5-960) | top-down; fixed z_arm = board top − 50; nose 22 mm over the board at either shelf, insensitive to docking error | B |
| **Payload** | **0.35 kg anywhere** (gripper servo SF ≥ 2, slip SF 3 by the hang test); lift, stage and elbow sized for 0.5 kg | **0.30 kg** ≤ 100 mm deep, **0.08 kg** at 100-150 mm (0.25 if dynamic SF 2 is accepted). Meets **static SF ≥ 3 in the grasp pose** in the worst combined case, which is a stricter criterion | current (mass); B (margin rule) |
| **Item size** | ≤ 50 mm wide (capture margin) | ≤ 80 mm along the jaws, ≤ 100 mm across, ≤ 120 mm tall; jaw opens about 85 mm | B |
| **Basket drop** | elbow flip 180° with the item, lift ≥ 450, base and stage still; 3 drop points | sideways lower and slide-in at y −160, any x 120..290; no swing of the item | B |
| **Stability (tip push at the TCP, high shelf)** | 15.8 N (MuJoCo, corner casters + elbow, 0.5 kg) | ≈ 16.4 N (closed form corrected by the model's 7 %; 0.35 kg). **MuJoCo not re-run (gate M1)** | equal |
| **Self-tipping** | stage stall cap 6-8 N at the TCP | the SO-100 can push 13-30+ N, so it needs pan `Max_Torque_Limit` 35 %, a 50 % torque limit when empty, the tilt guard, and the R9 lift interlock | current |
| **Robot mass** | 11.95 kg + item | 12.37 kg + item | current |
| **Lift carriage** | 26.8 N per V-wheel (limit 30) | 34-37 N with 160 mm pairs → **C1 (200 mm pairs): 26-28 N** | current, until C1 |
| **Stage carrier wheels** | 41 N front-top | 22.6-27.8 N | B |
| **Parts removed** | — | moving 2020 bar, ribbon floors and bridge tray, elbow (yoke, hub, horn, servo, 2x 608, M8 axle, stops and sleeves, striker, shear pins, switch block), forearm 2020, gripper frame and fin-ray fingers, SER0044 gripper, gripper board, wrist-camera mount, 10-way arm ribbon and IDC, W5190 extension (`robot_b.DELETED`) | B |
| **Parts added** | — | deck, 2 clamp bars, stow rest + lever, funnel lip (all printed); carrier and nose reprints; USB-C cable; F7 fuse branch (lab stock) | |
| **Cost** | — | Build18 $0; team ≈ −$23 | B |
| **Build time (estimate)** | elbow + forearm + gripper + wrist cam still to finish in CAD, print, calibrate (feeler stops, fuse pins) and gate (R-E10): about 2-3 person-days | prints ≈ 10-12 h machine time; assembly and harness ≈ 0.5 day; day-0 gates ≈ 0.5 day; mechanical CAD (deck, rest, reprints) ≈ 1 day | about equal |
| **Robustness** | custom printed elbow with a shear-pin fuse; 3 PWM servos with analog feedback sharing ground; elbow flip is the riskiest motion (sim: fast flip SF 1.5; travel with item SF 1.1-2.0) | assembled COTS arm, absolute encoders, per-joint load and voltage readback, no flip. New risks: printed SO-100 links, servo sag (5-10 mm), USB single point of failure, 12 V overvoltage on a fresh pack, docking sensitivity | B, slightly |
| **Software effort** | in place: ESP32 PWM gripper and elbow, CONTRACT v1.2, existing mission states | new `so100_driver` (rclpy + feetech-servo-sdk), calibration jig, IK port, 26 chains as primitives, URDF and CONTRACT v1.3, firmware and mission edits: **about 2-3 person-days, of which about 2 are net new** | current |
| **Perception** | head-cam AprilTag + wrist camera alignment | head camera sees the whole tag only with the lift down and the arm stowed; the arm occludes it at pre-grasp. **Look-then-reach open loop**, ±9.5 mm X tolerance vs about 10 mm tag error = **marginal**; gate G-P with the wrist camera as fallback | current |
| **LeRobot potential** | none | teleop with a leader arm (if owned), ACT imitation learning with head + wrist camera, policy training on gpu-4090; the same arm keeps working on the bench | B |

**Summary:** B trades reach margin, a little payload and some software time for removing the riskiest unfinished
mechanism, gaining wider items and drop freedom, and opening the LeRobot path.

---

## 3. Loads and actuators (12 V STS3215 at 11 V, hot: 2.29 N·m design capability)

| Check | Result | Limit | Verdict |
|---|---|---|---|
| SO-100 servos, 0.30 kg, worst combined case (100 mm deep, +10 mm docking, arm mass x 1.2, 25 mm lower grasp, 11 V, hot) | static **3.03**, dynamic **2.79** (shoulder lift governs; same on the high shelf at z_arm 800; `tol_results.json` rows depth 100 / shift +10 / grasp_dz 35, re-run 2026-11-22) | 3 / 2 | PASS |
| Same at 0.35 kg | static 2.81 | 3 | FAIL → 0.30 kg cap |
| Deep row 150 mm, same case | static SF 3 up to 0.09 kg | | **0.08 kg** cap |
| Gripper, default `Protective_Torque` 20 % (7.2 N) with pads μ 0.64 | SF 3.13 at 0.30 kg | 3 | PASS (pads mandatory) |
| Lift-carriage V-wheels | 34-37 N (160 mm pairs) → 26-28 N with C1 | 30 N | **C1 needed** |
| Stage carrier V-wheels | 22.6-27.8 N | 30 N | PASS (better than today) |
| Spine / crash | SF 10-11 / 3.5 | 3 | PASS |
| Lift NEMA 17 + Tr8x2 at 0.6 A | dynamic SF 2.91-3.12 | 2 | PASS, no change |
| Stage belt | SF 1.43-2.68 | W-A1 waiver | same as today; **BT-2b drag gate mandatory** |
| Tip push at the high shelf | ≈ 16.4 N (corrected) | 15 N | PASS by 1.4 N; **M1 MuJoCo** to confirm |
| Upward crash (lift drives the TCP into a board) | robot tips at 36-44 N; lift stall 317 N | | **R9 interlock** |
| TCP droop, 150 mm deep | structure ≈ 8-9.5 mm + servo sag 5-10 mm (estimate) | 10 mm uncompensated | compensated by per-shelf offsets (R7) |

**Grocery check:**
- At 0.30 kg in the front row: tea box, crisps, a 250 g pasta pack, a small cereal box.
- **A full 330 ml can (0.35-0.37 kg) is too heavy.** The demo can should be an empty or part-filled can, or a lighter
  item.

---

## 4. Electrical (12 V baseline)

- **Bus power direct from BUS_SW** (after the e-stop relay) through a new **F7 10 A** ATC fuse on the re-assigned
  **J12 XT30 "ARM 12V"**.
  - Doubled 18 AWG per leg; the two ground conductors are terminated separately.
  - 470 µF/35 V at the adapter.
  - No converter.
- **Voltage at the servos:** 12.6-13.2 V typical, 11.6 V worst-case hold.
- **Current:** peak 9.6 A for ≤ 2 s (three joints jammed), about 10.3 A on the battery side, inside the BMS 15 A / 5 s
  rating.
- **Overvoltage:** the robot is charged with J1 disconnected (rev C3 rule), so the servos never see 14.4-14.6 V.
  - The driver does not enable torque above **13.8 V** (surface charge) and waits for the pack to settle.
  - **Day-0 check:** `Max_Voltage_Limit` on all six servos.
  - Fit the Pololu D42V110F12 ($69.95) only if the limit is too low to live with.
- **Bus adapter on the deck:** the kit's Waveshare Bus Servo Adapter (A) in USB mode.
  - Laptop link: TB4 #2 (the old wrist-camera port) → one USB-C 2.0 cable → adapter. No hub.
  - udev name `/dev/autocart_so100`.
- **E-stop:** the arm goes limp (category 0; one contact still cuts every actuator). Energy released ≤ 4 J, so the worst
  outcome is a dropped item.
- **Ground fault guard:** the driver compares `Present_Voltage` with the ESP32 `vsw_mV`. A difference of more than 1 V
  while moving relaxes the arm and raises a fault.
- **Removed:** PWM_GRIP (GPIO13), GRIP_FB (GPIO36), PWM_ELBOW (GPIO19), the gripper board, the 10-way arm ribbon, W5190
  and the wrist-camera USB run. The ELBOW_STOWED input becomes **SO100_STOWED**.

---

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
- **Motion:** the 26 chains in `paths_results.json` (`segments`) become the motion primitives, parameterised by shelf,
  item x and drop x. IK comes from `so100_kin.py` (numerical, approach-weighted). No MoveIt.
- **Calibration:** run `lerobot-calibrate` once (in its own Python 3.12 environment, with the driver stopped). Then run a
  **URDF-zero jig step**: arm on the rest, plus one inclinometer pose. It gives raw_A, q_A, sign and a scale check per
  joint, stored in `so100_calib.json`.
  - Redo it after every `lerobot-calibrate`.
  - Accept only if the TCP is within 5 mm of a ruler check.

### 5.2 Mission changes

PARK → dock and check the face x (re-dock outside 410..430) → LOOK (lift down, arm stowed) → lift + stage (lift only at
r ≤ 150) → chain → grasp verify (gripper position) → lift-out, retract → place → stow (SO100_STOWED) → drive.

The elbow-flip states go. "Never drive with an item" stays.

### 5.3 LeRobot (stretch, after the scripted demo works)

- Leader-arm teleop, only if the team owns a leader arm.
- ACT recording (about 50 episodes) with the head camera and a wrist camera; training on gpu-4090.
- A `GRASP_POLICY` mission state with a serial-port hand-over (`so100_owner:=ros|lerobot`).
- The SO-100 in the MuJoCo model from `vendor/so100_sim`.
- A `lerobot` conda environment already exists on the Mac, which shortens setup.

### 5.4 Perception plan

- **Week 1:** look-then-reach, with the jaws closing along X (the axis of the larger monocular depth error).
- **Optional touch-off:** lower the closed jaws onto the board top until the servo load shows contact. It measures the
  face x to about 5 mm.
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

The Build18 order is not touched. Parts that become unused are spares or fallbacks:

| Build18 line | Fate if B is adopted |
|---|---|
| DFRobot SER0044, qty 2 ($31.80) | 1 stays the head pan; **1 becomes a spare** (was the gripper) |
| Mini USB UVC camera board 38 x 38 ($35.00) | **kept for gate G-P**: fallback wrist camera on the SO-100 gripper; otherwise spare |
| 2020 V-slot 500 mm 4-pack ($22) | the piece for the moving bar becomes a spare; the spine is unchanged |
| GT2 kit, DFR1015 buck, everything else | unchanged (the DFR1015 still feeds the head pan servo) |

The `elec_sw.md` §8 figure (−$41.90, new total $452.97) is **withdrawn**. It assumed the frozen list could still change.

### 6.2 Team-bought (outside Build18)

| Item | Change | Approx. Δ |
|---|---|---|
| SER0044 #3 (elbow) + 1 spare (spec ELBOW actuator) | **cancel, or return if unopened**; keep one as a spare if already opened | −$31.80 |
| USB-C to USB-C **USB 2.0 data** cable, 2 m (3 m only if the measured route needs it) | add, unless one is in team stock ($0) | +$9 (estimate) |
| SO-ARM100 follower + Waveshare Bus Servo Adapter (A) + its stock 3-pin leads | already owned | $0 |
| **Net, unconditional** | | **≈ −$23** |

### 6.3 Lab stock, $0

- F7: inline ATC holder + 10 A fuse + 2 spares.
- About 5 m of 18 AWG silicone; a 470 µF/35 V capacitor; a 26 AWG pair.
- Lever microswitch (re-used ELBOW_STOWED part); P-clips.
- TPU or silicone gripper pads.
- PETG and TPU filament: deck 189 g, clamp bars, rest, funnel lip, carrier, nose.

### 6.4 Conditional (team purchase)

| If | Add | Price |
|---|---|---|
| G-P fails (open-loop grasp < 9/10) | small 4-port USB hub on the deck (the wrist camera is already owned) | about $10 |
| G3: `Max_Voltage_Limit` too low to wait out surface charge | Pololu D42V110F12 (#5677) between J12 and the adapter | $69.95 |
| USB ground-fault insurance | ADuM3160 USB isolator module | about $15 |
| Day 0 shows 7.4 V servos | six 12 V STS3215 (price unverified), or stay on the current design | — |
| Lab stock has no lever switch | lever microswitch | about $2 |

---

## 7. Changes the other workflows would need if B is adopted (change requests; nothing edited here)

### 7.1 CAD (`cad/src`)

| # | File | Change |
|---|---|---|
| CAD-1 | `arm.py` | Delete everything in `robot_b.DELETED`. Add `so100_deck`, 2 clamp bars, the stow rest + SO100_STOWED lever pocket, P-clip points for the 330 mm service loop. Reprint `carrier` (4 M5 captive-nut bosses, cut below z_arm + 52). Reprint `bumper_nose` 5 mm deep (tip x 397). SO-100 meshes from `cad/so100/vendor/so100_sim` (Apache-2.0, keep the LICENSE) |
| CAD-2 | `mast.py` | **C1:** lift-carriage adapter grows upward so the V-wheel pairs are 200 mm apart (same 4 wheels and eccentrics, about +40 mm PETG). Re-run T8 at 11 N·m |
| CAD-3 | new printed clip (base untouched) | bin funnel lip on the −Y rim |
| CAD-4 | `spec.py` (new decision block) | `END_EFFECTOR="so100"`; `SO100_MOUNT` (pan 41 + r, y −110, base z_arm + 132); `ITEM_MAX_KG` 0.30 front row / 0.08 deep row; `ITEM_MAX_ALONG_JAW_MM` 80, `ITEM_MAX_ACROSS_MM` 100, `ITEM_MAX_H_MM` 120; `HIGH_PICK_Z_ARM = board_top − 50` (800); `LIFT_ONLY_AT_R_MAX` 150; `DOCK_TOL_MM` ±10; `SHELF_HEADROOM_MM` ≥ 360; `DROP_LINE` (y −160, z 339, x 120..290); `SO100_LIMITS` R1-R9. Retire `ELBOW`, `ELBOW_SWING_MIN_Z_ARM`, `HIGH_BOARD_Z_ARM_WINDOW` and `REACH_CAP_ELBOW_OUT` |
| CAD-5 | `assembly.py` / integration | new poses (pick_low, pick_high, place_basket, stow); stability with the SO-100 mass model; URDF/MJCF with the SO-100 subtree |

### 7.2 Electrical (`elec/`)

- **E1:** new branch F7 10 A on BUS_SW → J12 "ARM 12V" XT30 → deck adapter. J12 is cut from the DFR1015. Doubled 18 AWG;
  grounds terminated separately; 470 µF/35 V. Re-run ERC C07 and the BUS_SW inrush; redo B5.
- **E2:** delete PWM_GRIP, GRIP_FB, PWM_ELBOW, the gripper board, the 10-way arm ribbon, W5190 and the wrist-camera run.
  MAST-16 pins 5, 8, 9, 10, 12, 13, 14 → NC.
- **E3:** the ELBOW_STOWED input becomes SO100_STOWED on the deck rest, same bands and wiring sense. The pair runs in the
  service loop.
- **E4:** USB map: TB4 #2 = "ARM". udev rule `autocart_so100`.
- **E5:** replace the current budget with `elec_sw.md` §2.5 (about 2.0 A driving, 2.2-4.2 A manipulating, peak about
  10.3 A ≤ 2 s). Add the surface-charge note.
- **E6:** stage cable harness as a free-hanging 330 mm service loop (geometry rev 2), not a rolling loop.

### 7.3 Firmware (`fw/`)

- **FW1:**
  - HELLO features grip = 0, FEAT_ELBOW = 0.
  - No PWM on GPIO13/19; ARM no longer commands a gripper.
  - ARM refusal detail 6 = SO100_STOWED open.
  - `switch_bits` bit 3 renamed.
  - Base interlock unchanged: no base motion unless the arm is seated.
- **FW2:** stage and lift interlocks:
  - **the lift moves only at r ≤ 150**;
  - **R9:** no upward lift move while the TCP is inside a shelf bay, except the 10 mm lift-off after a grasp.
  - These live in firmware or the bridge, whichever owns the lift command; they must not be mission-only.

### 7.4 Software (`sw/`)

- **SW1:** CONTRACT v1.3: joints `so100_shoulder_pan … so100_gripper` from `so100_driver`. Remove `elbow_joint`,
  `gripper_joint`, `grip_*` and CONFIG 15-18. Add the `/so100/*` topics and services and `/so100/powered`.
- **SW2:** new package `autocart_so100`: driver, `--fake`, calibration jig tool, named poses, IK port, chain primitives
  from `paths_results.json`.
- **SW3:** xacro arg `end_effector:=so100` with the fixed joint from section 1.1. `gripper_tcp` = `so100_kin.TCP_IN_GRIPPER`.
- **SW4:** mission state machine of section 5.2. Re-dock rule R8. Item rules R5 (catalogue mass and depth). Per-shelf sag
  offsets R7.

### 7.5 Sim (`sim/`)

- **SIM1 (required gate M1):** re-run the MuJoCo tip-over case (high shelf, r 339, 0.35 kg) with the SO-100 mass model.
  Pass ≥ 15 N.
- **SIM2 (stretch):** the SO-100 subtree in `autocart.xml`, driven by `so100_driver --fake`.

### 7.6 Sheet (`sheet/`)

- **SHEET1:** no Build18 line changes. Add notes: "SER0044 #2 = spare if the SO-100 is adopted; wrist camera kept as the
  G-P fallback; elbow SER0044 team purchase cancelled; USB-C 2.0 cable team-bought."

---

## 8. Bench tests and gates

**Day 0, before anything arm-specific is printed (about 3 h). This is the go/no-go.**

| Gate | What | Pass |
|---|---|---|
| **ID** | Bench supply at 7.0 V (safe for both versions): scan IDs 1-6 at 1 Mbps; read model, `Max_Voltage_Limit`, `Min_Voltage_Limit`, `Unloading_Condition`, torque limits, power-up torque state | 12 V servos confirmed; otherwise section 5.5 |
| **G1** | Weigh the assembled SO-100 | ≤ 0.98 kg (URDF 0.81 kg x 1.2) |
| **G2** | Gripper registers 34/35/36; squeeze a luggage scale and read it after the 2 s trip | ≥ 8 N sustained; if short, `Protective_Torque` 30 % on the gripper only |
| **G3** | `Max_Voltage_Limit` against the pack (14.6 V full, 13.6-14.0 V surface charge) | live with the 13.8 V wait, or fit the D42V110F12 |
| **G4** | `Present_Load` on shoulder lift and elbow flex holding 0.30 kg at the 150 mm-deep pose | within 20 % of 0.95 / 0.60 N·m |
| **SHELF** | Real demo shelf: board top heights, free height above the high board, face straightness | **≥ 360 mm free above the high board**; no top panel or third board below z ≈ 1210 |
| **MEAS** | Clamp-lip geometry, base footprint, cable exit side, jaw opening (about 85 mm) and TCP offset | sets the clamp bars, the deck lip, the P-clip and the item limits |

**Days 1-3, after assembly:**

| Test | Pass |
|---|---|
| BT-2b stage belt drag with the SO-100 on the carrier | ≤ 3.5 N |
| T8 lift carriage at 11 N·m (with C1) | droop ≤ 4 mm, no growth in 10 min |
| Electrical bring-up (`elec_sw.md` §7): F7, J12 polarity, ground < 0.1 Ω with USB unplugged, e-stop cuts the bus in < 0.5 s; e-stop during streaming (no motion before ARM, no snap); USB pull mid-motion; re-stow sequencing; drop test; sill crossings with the arm seated | all as specified |
| Calibration jig + 5 mm FK ruler check | ≤ 5 mm at the TCP |
| R6 pads: tilt test ≥ 33°; hang 1.05 kg for 15 s | no slip |
| R7 sag offsets: TCP z error at 0 and 0.30 kg, x 470/520, both shelves | offsets stored |
| **G-P** open-loop grasps, 10 per shelf, docked by the real pipeline | ≥ 9/10, or fit the wrist camera |
| **G5** ±X self-push: slow 10 N push at the TCP, high-shelf height | arm frozen before 3° tilt; latency logged |
| Cable loop drive test: 5 sill crossings, stage cycled 50 times | no snag; loop bottom radius ≥ 25 mm |
| **M1** MuJoCo tip re-run (sim) | ≥ 15 N |
| End-to-end: 10 full picks → basket per shelf, front row 0.30 kg items | ≥ 9/10, no collisions |

---

## 9. Risks (ranked) and how they are covered

1. **Open-loop grasp accuracy.** ±9.5 mm tolerance against about 10 mm tag error. Covered by G-P, the touch-off option
   and the wrist-camera fallback (already owned).
2. **Docking error eats servo margin.** The deep picks sit at the stroke end. Covered by the R8 re-dock rule (±10 mm),
   the item rule, and a tighter AprilTag on the shelf face.
3. **Shelf headroom.** A real shelf with a top panel or third board below z ≈ 1210 blocks the high pick. Covered by the
   day-0 SHELF gate; otherwise a different high-shelf approach (not studied).
4. **The SO-100 can tip the robot by itself.** Covered by driver torque limits (pan 35 %, 50 % when empty), the tilt
   guard, R9, and G5.
5. **Lift-carriage wheel overload** (34-37 N vs 30 N). Covered by C1, or by the fallback: park retracted between runs and
   check the eccentrics daily.
6. **12 V overvoltage on a fresh pack.** Covered by charging with J1 off, the 13.8 V wait, G3 and the conditional clamp.
7. **Servo sag and backlash** (5-10 mm, estimated). Covered by R7 per-shelf offsets and the G4 check.
8. **Stow rest not yet in CAD.** Until it exists the base cannot drive (fail-safe). About 2 h of CAD and print.
9. **Software schedule:** about 2 extra person-days. Covered by keeping LeRobot out of the critical path and using the
   verified chains as fixed primitives.
10. **Hanging cable loop swing.** Covered by the drive test; fallback is a 10 x 15 drag chain on the same path.
11. **Statics only.** No dynamic SO-100 simulation; URDF masses and dimensions are vendor values. Covered by M1, G1 and
    G4.

**Inconsistencies between the stream documents, resolved here:**

| Topic | `elec_sw.md` says | Resolved to |
|---|---|---|
| Gripper torque setting | `Protective_Torque` 30 % | default 20 %; 30 % only if G2 < 8 N (`loads.md` §2c) |
| Stage cable routing | rolling loop on the spine's −Y face | free-hanging 330 mm service loop (`geometry.md` rev 2) |
| Grasp poses (§1, §11 item 2) | old torques: SF about 1.8 at 0.35 kg | superseded by `loads.md` rev 2: 0.30 / 0.08 kg caps |
| BOM | −$41.90 on the Build18 list | Build18 frozen, $0; changes are team-side |
| R8 near-side docking limit | −14 mm (in the `loads.md` body) | −10 mm |
| Wrist camera | not fitted in week 1 | not fitted in week 1, but `loads.md` R7 relies on it, so it becomes the G-P fallback |

## 10. Open decisions for the team

1. Adopt B after the day-0 gates? This needs acceptance of the item rule (0.30 / 0.08 kg, heavy items in the front row)
   and the ≥ 360 mm headroom.
2. Deep-row criterion: static SF 3 (0.08 kg) or dynamic SF 2 (0.25 kg) in the grasp pose.
3. Can the mast owner do C1 this week, or does the fallback apply?
4. Is a leader arm owned? It only matters for the LeRobot stretch.

## Files

**This study (`cad/so100/B_final/`):**
- `so100_on_stage.md` (this file)
- `geometry.md`, `loads.md`, `elec_sw.md`, `TEAM_INPUT.md`
- `robot_b.py`, `paths_b.py`, `poses_b.py`, `loads_b.py`, `loads_tol.py`, `so100_kin.py`
- results: `results.json`, `paths_results.json`, `poses_cache.json`, `tol_results.json`, `loads_results.json`

**Renders:**
- `compare_pick_high_iso.png`, `compare_basket_drop_iso.png`, `compare_stow_iso.png`: the current design (left, from
  `cad/out/AutoCart_*`) next to B_final (right).
- `compare_B_verified_paths.png`: the verified chains, low shelf iso and high shelf side.
- The rest are in `renders/`.

**Vendor data:** `cad/so100/vendor/` (TheRobotStudio/SO-ARM100, Apache-2.0), logged in `vendor/DOWNLOADS.md`. No new
downloads were made for this synthesis.

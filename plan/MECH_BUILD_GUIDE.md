# AutoCart mechanical build guide (SO-100 only, 2026-11-23)

This guide covers the mechanical build, in order, one module at a time. Each hard step says how to get it right the first time. The electronics have their own guide (`elec/BUILD_GUIDE.md`); dates, gates, owners and the bigger open recommendations (section 13) are in `plan/build_plan.md`. If this guide and the CAD step lists (`cad/out/*_report.json`) disagree, the CAD numbers win; tell Software/head lead.

**What changed in this pass.**
- The SO-ARM100 is the only end effector. Nothing for the elbow is printed, drilled, wired or rehearsed.
- There are three printed test coupons. Each takes 20 minutes and catches a reprint of 7 to 11.5 hours.
- The lift carriage's arm nuts now slide in from the side, so they cannot fall out.
- The lead screw can be held by clamp collars instead of filed flats. This is a team purchase of about $15.
- T8 (the carriage load test) now runs on the bare mast, while the carriage is still easy to take off.

The rules are short:
- Build one module and pass its check before you join it to anything.
- Never shim a printed part. Change the CAD number and print it again.
- Paint-mark each bolt after its final tightening. A mark that has moved means the bolt has loosened.

---

## 1. Modules and their interfaces

| Module | Builder | Joins the robot with | Must pass on its own first |
|---|---|---|---|
| **Base** (frame, drive, casters, drawer) | Base/electronics lead | Mast foot bolts; tray studs | Drives on blocks under teleop; T0 / T2 |
| **Mast + lift** | Mast lead | Mast foot onto the base rail; lift plugs at the tray | T8 on the bare mast; lift runs 300 to 960 mm; home switch trips |
| **Stage + SO-100** | Arm lead | **4× M5 on the carriage face (40 × 120 pattern)**; module panel plugs | Stage homes and reaches r 339; the SO-100 runs one verified chain on the bench |
| **Head** | Software/head lead | 2× M5 + J6 (3-wire 7 V head bus) | STS3215 ID 7 centred (`head_calibrate`, 7.0 V bench supply); camera sees the tag; the yaw stop holds |
| **Electronics tray** | Base/electronics lead | 4 tray studs + the plugs | `elec/BUILD_GUIDE.md` steps 1-8 |

On the bench, test the stage and SO-100 on an offcut of 2020 extrusion, not on the robot. They go onto the carriage on Day 3 as one unit.

---

## 2. Print the coupons first (20 min each)

Each coupon is cut from the real part's CAD, so it always matches the current design. Regenerate them with `python3 cad/src/jigs.py`; the STLs go to `cad/out/stl/jigs__*.stl`.

| Coupon | Print before | How to use it | Pass |
|---|---|---|---|
| `jigs__mast_wheel_coupon` | **the carriage** (2 × 8.7 h) | This is a 20 mm slice of the real carriage through the lower wheel pair. Fit one concentric and one eccentric wheel with the real hardware at the real torques, then slide the coupon onto the end of the mast. | The concentric wheel sits in its V-groove. The sleeve stands about 0.1 mm proud of the plastic (you can feel it with a fingernail). The eccentric gets to "cannot spin it with a finger, rolls without binding" near the middle of its travel. |
| `jigs__so100_deck_coupon` | **the deck** (11.5 h) | This is the top 3 mm of the deck under the arm base. Set the real SO-100 base on it and drop in the 4 base bolts. | All 4 bolts drop through freely. |
| `jigs__stage_strip_template_top` / `_bottom` | drilling the two aluminium axle strips | This is a drill template; see 5.1. | The hole pitch is 120 mm, set by the print. |

If a coupon fails, change the number in the CAD (`mast.WH_FACE_OFF`, `arm_so100.SO_HOLES` / `spec.SO100_BASE_BOLT`), re-run the CAD script and `jigs.py`, and print the coupon again. Do not start the big part until its coupon passes.

---

## 3. Base (Base/electronics lead; `cad/src/base.py` steps 1-20)

1. **Measure first.** Measure the casters, the bin and the battery thickness. **Check the FIT0185 face-thread depth with a pin** (a 2.5 mm drill shank works). The CAD uses M3 × 8 with a 0.5 mm washer, which puts 3.0 mm of thread into the gearbox. That is only OK if the hole is **at least 3.5 mm deep**. If it is shallower, stop and shorten the screw. There is no spare motor unless the team order has one (section 8). Keep those 12 screws in a bag marked "MOTOR FACE ONLY".
2. **Cut the extrusion in matching pairs.** Clamp each pair together and cut both in one pass on the TechSpark chop saw or bandsaw: side rails 380 mm, end rails 310 mm, members 190 mm. Two rails cut together come out the same length, even if both are a little off 380. Unequal pairs are what make the frame lean out of square.
3. **Load the T-nuts before you close the frame** (base step 2 lists the slots). Use roll-in or hammer-head nuts. After tightening each bolt, tug on it. A T-nut that has not rotated into the slot feels tight but holds nothing.
4. **Square the frame.** Snug all the bolts, push the frame until the two diagonals are within 1 mm of each other, tighten, then paint-mark.
5. **Motor brackets:** tighten the tab bolts first, then the ear bolts. Hubs and wheels go on next, with one set screw on the D-flat and threadlocker on both. The casters and drawer go in as in the CAD steps.

**Check:** with the wheels on blocks, each one turns the right way under teleop. On the floor, the frame does not rock and the diagonals still match.

---

## 4. Mast + lift (Mast lead; `cad/src/mast.py` steps, in this order)

### 4.1 Before printing the carriage
- **Coupler:** outside diameter 25 mm or less. (Rev C8: no V-15 nut switch.) **Wheel coupon:** must pass (section 2).
- Then print **two carriages** (`carriage_adapter`, about 8.7 h each). The second one is the spare. The carriage is the part most likely to need replacing, and replacing it later means taking the head and the top block off.

### 4.2 Lead screw (the screw hangs from the top; the motor only turns it)
1. **Lead check:** mark the nut and turn the screw one turn. A TR8x8 moves the nut **8 mm**. Roll the screw on a table; it should not wobble by more than 0.5 mm.
2. **Cut** it to the length in the mast step list (about 780 mm ± 2) **on the TechSpark saw**, not with a hacksaw. Deburr and chamfer both ends.
3. **Locking the screw axially. Choose one:**
   - **Preferred: one flat instead of three.** Use an 8 mm two-piece **clamp** collar as the **upper** collar, with the screw top 0-5 mm above it, and a **clamp-style** 5-to-8 mm coupler (section 8). Clamps grip the thread without filing and can be loosened and moved. The **lower** collar stays the bought D16 set-screw collar, because a clamp collar is too fat for the 17 mm boss bore and its screw would not line up with the 6 mm key window. That collar needs the only flat. Tighten clamps evenly, then paint a line across each joint.
   - **How to place a flat:** assemble the top block dry, with the parts where they will go. Mark the flat **through its set-screw hole** with a fine marker, take it apart, and file there: about 4 mm wide, down to the root of the thread. Do not measure flat positions from the screw ends. With the all-set-screw parts there are three flats, all on the same side. Wipe off all filings before the nut goes on.

### 4.3 Mast foot, brace, lift foot (mast steps "Mast foot" to "Bottom stop")
- Mast foot angles: cut two 40 mm pieces of 25 × 25 × 3 aluminium angle and drill 3 × 5.5 mm holes in each. Square the mast to the deck before you tighten (4 N·m).
- Tighten `brace_top` to the mast **last**, so the brace does not push or pull the mast out of plumb.
- Fit the lift motor to `lift_foot` (screws snug only), the home switch on its fixed holes, and the coupler on the motor shaft (set screw on the shaft flat, Loctite 243). Bolt `lift_foot` to the mast, snug only. Fit the bottom stop standing on `foot_cheek_px`, with its 1 mm EVA square on top.

### 4.4 Carriage (bench), then onto the bare mast
1. **Arm nuts:** slide 4 M5 nuts into the side slots, flats up and down, and centre each one on its hole with a 4 mm hex key through the hole. Put a strip of tape over the 4 slot openings. No glue.
2. **Wheel stations** (the hard step):
   - Concentric pair (−Y): M5×30, a 6 mm spacer, an M5 × 15 × 1.0 fender washer on the back, the 6 mm Al sleeve pressed into the 10.2 mm bore, an M5 × 15 × 1.2 fender washer, and a nyloc at **4 N·m**.
   - Eccentric pair (+Y): the hex face of the eccentric spacer on the printed pad, its boss in the seat, a 3 mm Al spacer, a fender washer, and a nyloc at **1.5 N·m**.
   - The metal stack should stand about 0.1 mm proud of the plastic, which you can feel with a fingernail. If the plastic is proud instead, torque it anyway; it settles onto the metal.
3. **Nut switch: deleted (rev C8).** Leave the pocket empty; no flag, no lead, no tie.
4. **Fit the carriage** onto the mast from the top, with the eccentrics turned out. Set the preload: the wheels cannot be spun with a finger but roll without binding. Re-torque the eccentric nylocs to 1.5 N·m and paint-mark the eccentrics.
5. **T8, now, on the bare mast (about 15 min).** Rest the carriage on a wood block on the bottom stop. Bolt the 700 mm 2020 dummy bar onto the arm nuts and hang **1.75 kg at 700 mm** (12 N·m).
   - Pass: tip droop 4 mm or less, no increase over 10 min, and a 3 N sideways pull moves the tip 3 mm or less with no clunk.
   - Fail: re-check the preload, or fit the spare carriage.
   - Do not leave the bar loaded. Once T8 passes, the carriage never has to come off again.

### 4.5 Screw, nut and top block (mast steps "Top block + screw" to "Cap")
1. Build the top block and screw as **one bench sub-assembly**. Press both 608 bearings in. Push the screw down through them. Fit the upper collar on the upper 608 with the screw top 12 mm inside it. Push the lower collar **up by hand** until its washer touches the lower 608, and tighten it. That gives zero axial play with nothing to measure. Glue the 5 mm EVA pad under the boss last.
2. Prop the carriage on a 60 mm spacer. Hang the block 30 mm above its final height on its slide-in T-nuts, with the screw end through the carriage wing hole.
3. **Nut on.** Put the EVA washer on, then the nut (flange down, flag under the flange). Spin the **nut** about 22 turns up to 45 mm from the screw end. Remove the prop and let the carriage down onto the nut. Fit the 2 capture pins with the **5 mm spacer block** between the flange and the cushion, then remove the block. The flag tongue sits beside the switch roller, not on it, so the meter reads closed.
4. Slide the block down the last 30 mm to **56 mm below the mast top (± 1)**, with the screw end going into the coupler.
5. **Align (the hard step).** Drive the lift to 960 and tighten the top-block bolts. Drive it to 300 and tighten the 4 motor screws and the 2 `lift_foot` bolts. Last, loosen the screw-side coupler grip, check for a 1-3 mm gap to the motor shaft, and re-tighten. Turn the screw by hand at 300 and at 960: there should be no tight spots. If there is one, loosen the motor screws, drive to 300 and tighten them again.
6. Fit the cap and paint-mark everything. Check the home switch: jog down at 2 mm/s and it trips with at least 5 mm to spare (no adjustment; the holes are fixed).

### 4.6 Umbilical
- Lay the power band in **one layer** on the 13 mm tape-measure blade: J14 + J12 side by side, laced every 60 mm. The old second layer (J16) is not built. The signal loop carries the J5 ribbon and the USB lead(s) from `elec/wiring_table.csv`.
- **Before printing `ribbon_bracket`**, mock the loops on the mast with the real cables and the blade (20 min). Jog the lift from 300 to 960 and back: no tension at 960, the bands roll without twisting, and nothing comes within 70 mm of the screw.
- Rev C9: **no e-stop** on the mast (no button, no `estop_bracket`, no harness pair in the spine channel). The stop is the software STOP or pulling J1 on the tray.

**Check:** lift bench tests T2-T5 and the stop hold check (`build_plan.md` section 5) with the electronics tray.

---

## 5. Stage + SO-100 (Arm lead; `cad/src/arm_so100.py` steps 1-8)

### 5.1 Axle strips (drill press)
1. Push the strip into `jigs__stage_strip_template_top` or `_bottom`. The **rear end** goes against the stop, and the **LOWER EDGE** lip goes on the edge that faces down on the carrier. Clamp both to the drill-press table.
2. Centre-punch (or drill a 3 mm pilot) through both guide holes, then remove the template. Step up to the finished size engraved next to each hole: **5.5** (concentric) and **7.2** (eccentric seat). Deburr.
3. **Do not cut the 42 × 16 notch** in the top strip. It was only for the elbow ribbon bridge; the CAD check found no SO-100 part in that space.

### 5.2 Stage
- Build `carrier_u`, the strips, the 4 V-wheels and the spine as in `arm.py` steps 2-4. **Set the eccentrics once** (same feel as the lift) and paint-mark them.
- **Belt:** tension it **only with the motor-plate slots**. The toothed belt clamp just grips the belt ends; do not use it to adjust tension. That leaves one adjuster.
- The stage current is a number in `sw/constants.yaml` (UART, no potentiometer). Check it once at electronics step B8.
- **Do not fit** anything from the elbow kit: no 2020 moving bar or its 3 T-nuts, no ribbon floors, no bridge tray, no 15 mm nose.

**Check:** the stage homes, reaches r 339, and BT-2b drag is 2.6 N or less.

### 5.3 Deck module (bench)
1. The deck coupon must pass first (section 2). Then print the deck and the rest post.
2. On the bench: fit the rest post (a passive rest: no switch since rev C8), the bus adapter with VHB and one tie, and the 470 µF capacitor. Then the SO-100: 4 countersunk bolts into the side-entry nuts.
3. **Deck onto the stage:** the tongue goes into the carrier notch. Fit 2× M3×30 from the top and 2× M5×20 with washers from +Y. **Push the deck into its corner** (it only fits one way), torque, and paint-mark.
4. **Post-mount TCP check (always, whenever the deck has been touched):** the jaw tips land 0-4 mm over the printed pip on the end-cap plate, centred ± 3 mm. A 1° seating error is about 8 mm at the gripper and cannot be seen by eye; this check catches it.
5. Service loop: 330 mm, flat-laced, from P-clip to P-clip.
6. **Calibration:** run `so100_calibrate scan`, then `lerobot-calibrate` **once**, then the jig (`record A`, `pose-b`, `record B`, `solve`). **Copy `so100_calib.json` somewhere safe** (laptop and the team drive). Do not run `lerobot-calibrate` again unless a servo is replaced (section 7).

---

## 6. Join (Day 3)

1. Mast onto the base (base step 15).
2. Stage + SO-100 unit onto the carriage: **4× M5 ISO 7380 + fender washers**, bolted from the arm side into the side-slot nuts (take the tape off first).
3. Head: 2× M5 + J6 (the 3-wire 7 V head bus; "7.4 V HEAD ONLY - never on the 12 V arm bus").
4. Plug in the module panel and the lift plugs (`elec/BUILD_GUIDE.md`).
5. Run the full checks in `build_plan.md` section 5 (push, coast, cable loop).

---

## 7. Swap cards (find it, swap it, check it)

| Part | Swap | Time | Check after |
|---|---|---|---|
| **STS3215 servo** (owned spares) | Arm seated, J1 out. Put paint marks on the horn and the case. Unbolt the servo and unplug its 2 bus leads. Plug the spare **alone** onto the bus adapter and set its ID to the old servo's number (1-6) with `lerobot-setup-motors` or the Feetech tool. Bolt it in with the horn on the marks and re-plug the chain. | 20 min | `so100_calibrate scan` (6 IDs), then redo the jig (`record A` / `B`, `solve`, about 10 min), then `so100_calibrate check` (5 mm ruler) |
| **Head pan STS3215** (7.4 V version only) | Bracket off (4× M3 from above), servo out (4× M2 from below the cradle). Set the spare to **ID 7** alone on the adapter at 7.0 V, fit it, bracket back on. | 20 min | `head_calibrate` (rim notch on the 0 groove), G-PAN |
| **Whole SO-100** (owned backup arm) | Unplug J1, then J12S, J17 and J18 at the panel, take out the 4 base bolts, lift the arm off and fit the backup arm on the same deck. | 15 min | Calibrate the backup arm on Day 1 and keep its own `so100_calib.json` |
| **Waveshare bus adapter** | VHB + 1 tie, 2 plugs | 5 min | `so100_calibrate scan` |
| **Stage V-wheel** | The wheel nylocs stay reachable with the deck fitted. Swap the wheel, then reset that eccentric only. | 10 min | BT-2b drag |
| **Lift carriage** (spare printed) | Head off, cap and top block off, screw out, carriage off the top, then rebuild from 4.4. | about 1.5 h | T8 again, home trip |
| **TR8x8 lead screw to Tr8x2** (Build18 spare, self-locking) | Same as the carriage swap, plus `lift_screw: tr8x2` in `sw/constants.yaml`, regenerate and flash | about 1.5 h | Lift T2 at 12 mm/s |
| **ESP32 / TMC2209 / DRV8871 / fuses** | `elec/BUILD_GUIDE.md` section 6 | 2-5 min | as given there |
| **Drive motor** (if the team spare is ordered) | Wheel off, 6× M3 (the MOTOR FACE ONLY bag), 2 tab + 2 ear bolts | 30 min | Wheel direction, encoder counts |

---

## 8. Team purchases for the mechanical build (not on the frozen Build18 sheet)

| Item | Qty | Price (approx.) | Amazon search | Why |
|---|---|---|---|---|
| 8 mm two-piece **clamp** shaft collar, aluminium, outside diameter 19 mm or less, width 10 mm or less | 1 (a 2-pack gives a spare) | $8-10 | `8mm bore double split clamp shaft collar aluminum` | The upper (hanging) collar. No filed flat on the stainless screw, it does not slip on the thread, and it can be re-clamped. It fits the 20.5 mm cap bore. |
| 5-to-8 mm **clamp-style** flexible coupler, D20 × L25 (outside diameter 25 mm or less) | 1 | $7-9 | `5mm to 8mm clamp flexible shaft coupling D20 L25` | No flat for the screw-side grip, and the original set-screw coupler stays a true spare |
| 2020 corner bracket 20-pack with T-nuts and screws | 1 | $10-12 | `2020 aluminum extrusion corner bracket 20 pack with t-nuts` | The base uses 18 of 20 brackets. This pack provides spares and extra T-nuts. |
| Waveshare Bus Servo Adapter (A) | 1 | about $10 | `Waveshare Bus Servo Adapter (A)` | It is the only single point on the arm. Skip this if the backup SO-ARM100 came with its own adapter. |
| FIT0185 drive motor (DFRobot) | 1 | $25-30 | `DFRobot FIT0185 12V DC gear motor encoder` | It is already listed under "drive spares" on the team order. **Confirm it was actually ordered.** It is the only repair for a stripped gearbox face. |

No spare STS3215 is needed: the team owns many, plus a complete backup arm.

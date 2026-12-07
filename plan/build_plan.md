# AutoCart build plan: SO-100 end effector (close-out, 2026-11-23)

**Team.** Software/head lead, Base/electronics lead, Mast lead and Arm lead. One Bambu A1 (Software/head lead's) and one build week.

**Money.** The Build18 BOM is **frozen at $494.87** (buffer $5.13); this pass re-checked it and it is unchanged. Everything else goes on a separate team order.

**Companion files:**
- **`plan/MECH_BUILD_GUIDE.md`**: the mechanical build, step by step per module, with the hard steps, the 20-minute coupons, the swap cards and the mechanical team purchases (2026-11-23);
- **`elec/BUILD_GUIDE.md`**: the electronics build, checks and swaps;
- `cad/src/jigs.py`: coupons and drill templates (`cad/out/stl/jigs__*.stl`);
- `plan/crosscheck.md`: requirement → evidence, and every remaining FAIL;
- `cad/src/spec.py`: the SO-100 CLOSE-OUT block at the end;
- `cad/so100/B_final/so100_on_stage.md`: the SO-100 design, with the correction box at the top;
- `sim/reports/so100.md` and `sim/reports/mechanisms.md`;
- `cad/out/integration_report_v5.md`;
- `plan/actuators.md` rev 3 (lift rev 4, section 2.0: TR8x8);
- `cad/out/decision_lift.md` rev C (TR8x8 lift screw, 2026-11-23).

**Lift screw (2026-11-23).** The lift runs a **TR8x8** (lead 8 mm, 4-start, not self-locking) bought out of pocket: 48 mm/s instead of 12. The Tr8x2 on the frozen Build18 order is the fallback (one line: `lift_screw: tr8x2` in `sw/constants.yaml`). Power-off hold = coil-short brake from 2 spare e-stop relays (elec). Every e-stop re-homes the lift.

**Rev C8 (2026-11-23, user decision: demo, "just the thing working").** No lift brake relays (TR8x8 kept), no SO100_STOWED lever (stowed = SO-100 joint encoders), no lift nut-separation switch. The lift stepper and the SO-100 12 V bus are on the always-on battery bus: an e-stop cuts the wheels, the head servo and the stage stepper; the lift holds and stays homed, the arm holds its pose and the item. One TVS (1.5KE22A, team purchase) protects the lift driver on a power loss. Details: `elec/electrical_design.md` rev C8.

**Rev C9 (2026-12-05, user decision: no hardware e-stop, "lets just unplug battery").** No e-stop button, no bracket, no relay, no J7 harness. **Stop = the software STOP on the order page (DISARM: wheels coast, steppers and SO-100 hold), or unplug the battery connector J1** (XT60 on the open tray top behind the laptop, red PULL tag; everything with a motor goes limp, a raised lift settles at ~0.2 m/s on its TVS, the SO-100 folds). Wherever this plan says "e-stop" below, read **software STOP** (or J1 for an emergency). Details: `elec/electrical_design.md` rev C9.

### The decision

**The SO-ARM100 is THE end effector** (user, 2026-11-23: "fully committed to the SO-arm"). The elbow fallback module is
**dropped** (`cad/src/spec.py` `ELBOW_FALLBACK_DROPPED`): nothing is printed, wired, bought or rehearsed for it, and
there is no module swap. Arm repair = swap a servo (many spare 12 V STS3215s owned) or the whole backup SO-ARM100 on the
same deck (section 10).

| | SO-100 |
|---|---|
| What | Team-owned SO-ARM100, 6× STS3215 12 V, upright on a printed deck on the universal carrier (`carrier_u`) |
| CAD | `cad/src/arm_so100.py` + `cad/so100/B_final` |
| Items | ≤ 0.25 kg front row (≤ 100 mm deep), ≤ 0.05 kg deep row; width 25-50 mm (rule 60) |
| Status | Mechanically verified after this pass. **Cannot dock yet (F1)**: no order completes in sim until the dock primitive lands |

**Modular build.** The base, the mast + lift, the stage + SO-100, the head and the electronics tray are each built and pass their own check before anything is joined (section 4.0). They join with a few bolts and the plugs at the tray and the stage-bracket panel. **Coupons before big prints:** each 7-11.5 h part that depends on a guessed dimension (carriage, deck) is preceded by a 20-minute coupon cut from its own CAD (section 3, block A0).

**Two gates:**
1. **Day-0 gate (~3 h, section 2).** Run it on Day −7, before the first print. It needs only the owned SO-100.
2. **Day-5 gate.** The SO-100 must dock and pick ≥ 9/10 per shelf. Otherwise apply the listed fixes (venue rule,
   wrist camera, re-dock) for Days 6-7; there is no other module.

**Rule for the week: no new features**, except the SO-100 dock / undock primitive (F1), which the SO-100 needs. If something fails a gate, use the listed fallback, not a redesign.

---

## 1. Top risks (ranked)

| # | Risk | Mitigation (owner) | Fallback |
|---|---|---|---|
| R0 | **SO-100 docking (F1).** Nav2 parks 64-77 mm wide of the 420 mm standoff; R8 needs −10..+5 mm. The head-tag face reading scatters −7..+9 mm. Leaving a 420 mm park made RPP abort in 3/10 orders | **DOCK:** after PARK, LOOK the face, average ≥ 3 tag reads, then sidestep the error with two opposite arcs (heading restored) and re-LOOK; ≤ 2 tries. **UNDOCK:** back straight out to ≥ 0.49 m before NavigateToPose. Needs a `RobotInterface` arc / sidestep call, the ROS adapter and mission states. **Base/electronics lead** (base motion) + **Software/head lead** (mission), Days 3-4; sim e2e by the sim owner as soon as it builds | Day-5 gate: hand-placed robot at the shelf (debug only), then fewer shelves |
| R1 | **Print time** (section 3) | Queue in section 3. Measurement-independent parts start on Day −7. **Software/head lead** | Borrow a second printer for the base set |
| R2 | **SO-100 on a J1 pull (rev C9: the only power cut): the arm folds (F3).** Gripper up to 3.5 m/s into the deck from the high hover; the limp gripper releases the item; an item over the stage can fall off the robot | Day-0 back-drive measurement. TPU strike pad on the deck front edge. Spotter rule: pulling J1 is for emergencies (use the software STOP first), and stop the arm seated when possible. **Arm lead** | If back-drive is < 0.3 N·m: TPU pad + spotter rule mandatory; a damaged servo is swapped from the spares |
| R3 | **Lift carriage / V-wheel creep** | Wheel-offset coupon before the print; **two carriages printed on Day −7**; T8 at **12 N·m** on the **bare mast** right after the carriage goes on (mast C1 rev3f); firmware auto-retracts. **Mast lead** | Spare carriage; mast rev3d plan B (extra wheel pair) |
| R4 | **Stage drag above 2.6 N** | Axle strips drilled through the printed template (exact 120 mm pitch); BT-2b with the SO-100 on the carrier; eccentrics set once and paint-marked. **Arm lead** | Waiver W-A1 up to 3.5 N |
| R5 | **SO-100 grasp misses** (capture ±10 mm at w ≤ 50, ±5 mm at 60; a round can squirts out at > 10 mm depth error) | Venue rule (section 8). The chain aims the open-gap centre (12 mm). G-P: 10 open-loop grasps per shelf. **Software/head lead** | Wrist camera on the SO-100 gripper (owned board, + $10 hub) |
| R6 | **Shelf headroom** (the SO-100 top reaches z 1201) | Day-0 SHELF gate: ≥ 360 mm free above the high board. **Software/head lead** | Pick a demo shelf with the headroom (NO-GO otherwise) |
| R7 | **BMS trip on ARM inrush** | Gate G1 first on Day 1; fallbacks bagged. **Base/electronics lead** | Press ARM twice |
| R8 | **Sills / elevator** (crawl SF 1.0-1.4, waived) | ILIM 2.99 A, 0.30 m/s, elevator recipe. **Base/electronics lead + Software/head lead** | Skip the elevator leg |
| R9 | **Tip margin with a heavy SO-100** (×1.2 mass: 14.0 N in one diagonal, waived) | Day-0 G1 weighing (≤ 0.98 kg) and the 2° tilt guard. Day-3 push test. **Base/electronics lead** | If the arm weighs > 0.98 kg: front-row cap 0.20 kg |

---

## 2. Day-0 gates: SO-100 go / no-go (~3 h)

**When.** Day −7, before the first print. This gate needs **no Build18 parts**: only the owned SO-100, the Waveshare adapter, a bench supply, the laptop, a kitchen scale, a luggage scale and calipers. The base / mast / head identification (section 2b) runs when the Build18 parts arrive.

**Owner:** Arm lead, with Software/head lead on the laptop (`autocart_so100` tools; driver `--fake:=false`).

| # | Step | Time | Pass | If it fails |
|---|---|---|---|---|
| 1 | **ID + voltage registers.** Bench supply at **7.0 V** (safe for both servo versions). Scan IDs 1-6 at 1 Mbps. Read the model, `Max_Voltage_Limit`, `Min_Voltage_Limit`, `Unloading_Condition`, the torque limits and the power-up torque state | 30 min | Six **12 V** STS3215 (30 kg·cm class). `Max_Voltage_Limit` noted against the pack (14.6 V full, 13.6-14.0 V surface charge) | 7.4 V servos → **NO-GO** (0.05 kg at the far pose). Max_V too low → live with the 13.8 V wait (G3), or the team buys the D42V110F12 ($69.95) |
| 2 | **Weigh the arm (G1).** Kitchen scale, arm assembled, with its leads | 10 min | ≤ 0.98 kg (URDF 0.81 × 1.2) | > 0.98 kg → front-row cap 0.20 kg (still GO) |
| 3 | **Gripper (G2).** Read registers 34 / 35 / 36. Squeeze a luggage scale and read it after the 2 s protection trip | 20 min | ≥ 8 N sustained | `Protective_Torque` 30 % on the gripper only, re-test; < 8 N → NO-GO |
| 4 | **`Present_Load` (G4).** At 12 V, arm clamped to a bench plate, holding 0.25 kg in (a) the 100 mm-deep pick pose and (b) the **release pose at drop x 220** (the drop legs governed before this pass) | 30 min | Within 20 % of the model (MuJoCo battery, 0.25 kg: shoulder_lift ≈ 0.76 N·m at lift-off, ≈ 0.56 N·m at the release) | > 20 % high → front-row cap = 0.25 × model / measured |
| 5 | **Direct capability (G6).** 11.0 V, ≥ 10 A supply, pose (a). Hold **0.75 kg for 10 s** (3× the cap), then lift **0.50 kg** (2×) through an 80 mm lift-out. Shipped protection registers; foam under the load | 40 min | No overload trip, TCP drop ≤ 10 mm, no servo above 70 °C | Trip → cap = largest 10 s hold ÷ 3 |
| 6 | **Back-drive (J1 pull, F3).** Torque off. Spring scale on the jaw tip, then on the wrist and the forearm: torque to start moving shoulder_lift, elbow_flex and wrist_flex | 15 min | Recorded. ≥ 0.3 N·m: the arm sags and stops (F3 → waived). < 0.3 N·m: it folds; the TPU pad and the spotter rule are mandatory | — |
| 7 | **SHELF + venue.** Real demo shelf: board-top heights, free height above the high board, face straightness, neighbour spacing | 20 min | **≥ 360 mm free above the high board**; no top panel below z ≈ 1210; ≥ 60 mm free gap beside every demo item | Headroom short → **NO-GO** |
| 8 | **MEAS** (sets the deck print). Base flange holes (an M5 flat head drops through freely → `SO100_BASE_BOLT = "M5"`, else M4), base rear and −Y edges (datum faces), clamp lip, bus adapter outline (32 × 32 × 14 assumed), jaw opening (~85 mm), cable exit side. Then hand-push wobble on a scrap plate. Enter the numbers, run `arm_so100.py` and `jigs.py`, **print `jigs__so100_deck_coupon` (20 min) and drop the 4 base bolts through it with the real arm base** | 45 min | Numbers entered in `spec.py`; `python3 cad/src/arm_so100.py` rc 0; **all 4 bolts drop through the coupon freely**; deck + rest STLs exported | A hole is off: fix `SO_HOLES` / `SO100_BASE_BOLT`, re-run, re-print the coupon (never the 11.5 h deck first) |

Total about 3 h 30 min.

- **GO:** print the deck and rest from this run (section 3) and keep `END_EFFECTOR = so100`.
- **NO-GO item:** fix it in place, there is no fallback module: 7.4 V or failing servos → swap in the owned 12 V
  spares or the backup SO-ARM100 and re-run the step; shelf headroom short → choose / adapt the demo shelf. The
  universal carrier, stage and everything else stay as planned.

### 2b. Build18 parts identification (when the parts arrive, ~45 min)

- **ESP32 board.** 38-pin DevKitC V4 WROOM-32(E) only (rev C7 uses 20 of 21 pins; GPIO36 is the only spare and is input-only, so a 30-pin DOIT does not fit). Flash the spare from the team 2-pack the same day.
- **TMC2209 carriers (rev C7, UART).** Chip says TMC2209; sense resistors read R110 (else change `tmc.rsense_ohm`); find the PDN_UART header pin (PDN / UART / RX+TX) with the meter. Do not touch the Vref pots.
- **Head servo (2026-12-05).** STS3215 **7.4 V** (head pan; check the label, never on the 12 V arm bus): on the bench with the 7.0 V supply set **ID 7** and centre it with `head_calibrate` (autocart_so100). Calipers: case bottom to horn top 34.6 mm, the 4 bottom-face corner holes free for the M2 screws, horn holes tapped M3. C270 shell and clip, USB-A overmould.
- **Mast.** (rev C8: no nut switch, nothing to measure here.)
- **Lift screw.** Mark the TR8x8 nut and turn the screw one turn by hand: the nut moves **8 mm** (4 thread starts visible at the end). Calipers on the nut flange: Ø22, 4× Ø3.5 on a 16 PCD, body Ø10.2 (same as the Tr8x2 nut; the CAD wing fits). Label the Tr8x2 "FALLBACK, 2 mm lead".
- **Base.** Caster height, plate and hole pitch; battery thickness (≤ 67 mm); bin height; FIT0185 face-thread depth (pin gauge: ≥ 3.5 mm for the M3×8, MECH guide section 3).
- **Rail.** ILIM 21.4 kΩ metered on both DRV8871s. (No 5 V servo rail any more: the head bus is the 7.0 V buck, `elec/`.)

---

## 3. Print queue (A1, PETG unless noted; hours from the CAD reports)

**Totals.**

| Set | Hours |
|---|---|
| Base | 36.7 |
| Mast rev3f (incl. the **spare carriage**, 2 × 8.7) | 35.0 |
| Head rev3.6 (incl. spares) | 19.2 |
| Shared stage (incl. 1 spare stage bracket) | 16.4 |
| SO-100 module (incl. `carrier_u` 7.3) | 26.0 |
| TPU strike pad | 0.3 |
| **Coupons + drill templates** (`jigs.py`: wheel coupon 0.3, 2 strip templates 0.7, deck coupon 0.4) | 1.4 |
| **Robot** | **≈ 135 h** |

- **Do not print:** anything of the dropped elbow set (yoke, hubs, gripper frame, ribbon floors, finger roots, bridge tray, 15 mm nose, fin-rays, pads, sleeves), the arm `bench_plate` (7.1 h; bolt to an offcut), the REV5.1 `carrier` (`carrier_u` replaces it), or `basket_divider_1`.

**Order rule:** coupons first, then measurement-independent parts, then the parts that need the day-0 / identification numbers, then spares. `carrier_u` is printed as is; its leftover elbow features (C-pocket, bar bolts) are harmless.

| Block | Day | Prints (h) | Needs | Enables |
|---|---|---|---|---|
| A0 | −7 | **jigs__mast_wheel_coupon 0.3**; 40×120 carriage gauge 0.3; **jigs__stage_strip_template_top / _bottom 0.7** | team-stock V-wheels + hardware, the mast | Carriage print; strip drilling |
| A1 | −7 | **carriage_adapter ×2 17.3** (the second is the spare; arm nuts now side-entry); **carrier_u 7.3** (support under the boss and the C-pocket ledge) | **wheel coupon PASS**; coupler OD ≤ 25 (rev C8: no V-15 nut lever) (`mast.py` step 1) | T8 on the bare mast; SO-100 module |
| A2 | −6 | lift_foot 2.5, lift_top_block 2.0, lift_top_cap 0.8, stop_bottom 0.9, spine_clip ×3 0.9; stage_bracket 5.9, motor_plate 1.0, end_cap 2.0, belt_clamp ×2 0.8, switch_block ×2 0.8 | nothing | **Lift bench T2-T5 (TR8x8); stage bench (stall 600 g, BT-2b)** |
| A3 | −5 | Base, independent: motor brackets L/R 3.2, electronics_tray 3.5, lidar_stand 2.0, laptop clips ×4 4.4, root plates; mast rest: foot_tie, foot_cheek, brace_foot / top 5.0 (rev C9: no estop_bracket) | nothing | Tray dry-fit, mast on its own foot |
| A3b | −5 or later | ribbon_bracket | **umbilical mock on the mast with the real cables PASS** (MECH guide 4.6) | Lift umbilical |
| A4 | −5 | **TPU batch 1** (one filament change): bumper_nose_5 1.8, deck strike pad 0.3 (3 mm, 40 × 25, VHB), head stop sleeves; PETG: loop_anchor 0.5, bin_funnel_clip ×3 2.4 | nothing | SO-100 stage kit |
| M1 | −4 | **so100_deck 11.5** (upside down, no supports) + **so100_rest 2.5** | day-0 MEAS (step 8) + **deck coupon PASS** + GO | SO-100 on the stage (Day 1) |
| M2 | −3 | Base, measured: corner caster blocks 5.0, caster_block_F 2.0, battery_cradle 5.0, drawer_sled 4.5 (25 mm key coupon first), drawer_stop_tab (rev C8: no nut_flag) | base / V-15 identification | Base T0 / T2 |
| M3 | −2 | head_cradle 7.2, cam_bracket ×2 5.7 (rev3.6 STS3215 pocket) | STS3215 ID 7 centred + C270 measured | T5 head |
| S | −1 | Spares: stage_bracket #2 5.9, cam_bracket, spine clips, funnel clip, TPU pads | — | — |
| S2 | 0-2 (A1 otherwise idle) | Optional: `so100_deck` #2 11.5, `carrier_u` #2 7.3 | — | Faster repair of a cracked deck / carrier |

---

## 4. Modules: build alone, check, then join

### 4.0 Module interfaces (step-by-step: `plan/MECH_BUILD_GUIDE.md`)

| Module | Builder | Interface to the robot | Own check before joining |
|---|---|---|---|
| Base | Base/electronics lead | Mast foot bolts on the side rail; 4 tray studs | Teleop on blocks; T0 / T2 |
| Mast + lift | Mast lead | Mast foot; plugs at the tray (lift motor, home, ribbon) | **T8 on the bare mast**; T2-T5; home trip |
| Stage + SO-100 | Arm lead | **4× M5 on the carriage face (40 × 120)**; stage-bracket panel (J12S, J17, J18) | Stage homes / r 339; BT-2b; one verified chain on the bench; post-mount TCP check |
| Head | Software/head lead | 2× M5 + J6 | Tag seen; yaw stop holds |
| Electronics tray | Base/electronics lead | Tray studs + plugs | `elec/BUILD_GUIDE.md` steps 1-8 |

Swap cards (servo, whole arm, bus adapter, stage wheel, carriage, lead screw, drive motor): MECH guide section 7. Electronics swaps: `elec/BUILD_GUIDE.md` section 6.

### 4.1 SO-100 module: mount / unmount (repair only)

The SO-100 is one bolt-on module: the deck unit (SO-100 + deck + rest) plus its 330 mm service loop. It comes off only
to repair or replace the arm. Tools: 2.5 mm and 4 mm hex keys, an 8 mm spanner.

**Before you start:** stage at r 0, lift at 300, arm seated on its rest; DISARM, then **unplug J1** (the SO-100 bus is live whenever J1 is in).

**Connections** (all at the stage-bracket module panel; each is keyed; unplug only at the panel, never at the laptop):
**J12S** ARM-12V (F7 10 A, always-on) to the bus adapter; **J17** USB to the adapter; **J18** wrist-camera USB.
(Rev C8: J15 and the stow lever are deleted.)

**Off:** unplug J12S, J17, J18. Deck unit as one piece: **2× M3×30** (tongue, from the top) and **2× M5×20 +
washers** (skirt into the boss, from +Y). Torque off (`/so100/enable false`), lift the arm off the rest to reach the M3 heads.

**On:** push the deck into its **rear-lip + side-stop corner** (it seats one way). Torque the M5s, then paint-mark
them. Plug J12S, J17, J18.

**Checks after mounting:**
1. Stage HOME: the striker on `carrier_u` trips the switch at r −1.
2. At the stow pose `/so100/status` reports `stowed: true` (encoders, rev C8).
3. `bench_so100.sh`: **post-mount TCP check** (jaw tips 0-4 mm over the printed pip on the end-cap crossing plate,
   centred ±3 mm). A 1° base yaw is about 8 mm at the TCP, so a failed check means re-seat the deck.

---

## 5. Bench gates (build week; ≈ 3.5 h hands-on plus the day-0 gate)

Small forces are checked with weights weighed on a kitchen scale. Record every result on the actuator card.

| Gate | Owner | Pass | Time |
|---|---|---|---|
| ILIM / G1 inrush / T0 / base T2 / battery and drawer | Base/electronics lead | as 2026-11-22: 21.4 kΩ; no BMS trip; ≥ 60 N drawbar; 10/10 crossings at 0.30 m/s; 3 swaps < 2 min (2026-12-05: the 5 V rail check and R-P4 are gone with the SER0044) | 80 min |
| T1, T3, T4 lift | Mast lead | as 2026-11-22, run at the **TR8x8** current (**0.8 A fixed**) and **48 mm/s**. T1 (self-lock) and T1b (brake creep) are dropped (rev C8: no brake; the powered driver holds). T4c: rev C8 has no nut switch; the pinch force is accepted for the demo (homing + soft limits + stall/timeout) | 25 min |
| **Stop hold (rev C9, replaces T1b)** | Mast lead | 3.0 kg at the carriage, parked mid-stroke: software STOP 30 s: the lift does not move (driver holding) and is still homed after ARM; STOP during a 48 mm/s move: it decelerates and stays homed. Once, hand under the carriage at ~0.4 m: pull J1: it settles slowly (TVS) | 5 min |
| **T2 lift current check (TR8x8)** | Mast lead | Run current is **fixed at 0.8 A RMS, hold = run** (rev C7: `sw/constants.yaml tmc.lift`, written over UART and read back; heatsink on; no Vref). **2x load (6.1 kg) for dynamic SF 2**: 3 full strokes 300-960 at **48 mm/s**. Pass: end error ≤ 0.1 mm (HOME LOG line), no stall, driver not hot. **If it stalls, ship 32 mm/s**: repeat at 32 mm/s and set `lift_screws.tr8x8.vmax: 0.032`. The current is not raised. A stall while raising lets the load back-drive the screw onto the bottom stop: catch it by hand | 25 min |
| **T5 lift whip (TR8x8)** | Mast lead | sweep 12 → 48 mm/s, then **50 mm/s (400 rpm) at most**, carriage at the bottom and at the top: no visible whirl > 1 mm, no rattle at 48-50. **Nothing above 400 rpm / 50 mm/s** (80 mm/s is not reachable on 12 V, SF 0.5-0.7). The firmware cap stays **0.050 m/s** | 10 min |
| **T8 carriage at 12 N·m, on the BARE mast** (1.75 kg at 700 mm, mast C1) | Mast lead | Right after the carriage goes on, **before** the screw, top block, cables and head (the carriage is easy to take off only then). Droop ≤ 4 mm, no growth in 10 min; ±3 N sideways ≤ 3 mm, no clunk. One load only. Fail: preload / spare carriage | 15 min |
| Stage stall; **BT-2b with the SO-100 on the carrier** | Arm lead | Stall: one pass/fail (the stage moves the SO-100 and stalls against a hand; current is a YAML number). BT-2b ≤ 2.6 N gives SF 2; 2.6-3.5 N is W-A1 | 10 min |
| **SO-100 bring-up** | Arm lead + Software/head lead | calibration jig + 5 mm FK ruler check; **back up `so100_calib.json`**; STOP hold test (the arm keeps torque and holds pose + item); stow → `/so100/status` `stowed: true`; post-mount TCP check | 30 min |
| **G-P** open-loop grasps | Software/head lead | 10 per shelf, docked by hand to 420 ± 3 mm, items to the venue rule: ≥ 9/10 | 30 min |
| **G5** self-push | Arm lead | slow 10 N push at the TCP at high-shelf height: the arm freezes before 3° tilt | 5 min |
| Cable loop | Arm lead | 5 sill crossings with the arm seated, stage cycled 50×: no snag, loop radius ≥ 25 mm | 10 min |
| **DOCK** (F1) | Base/electronics lead + Software/head lead | 10 parks per shelf: measured face within −10..+5 mm after ≤ 2 docks ≥ 9/10; undock never aborts | 30 min |
| T5 head | Software/head lead | ramp shove; rev3.6 yaw stop holds | 5 min |
| Push (Day 3) | all | 10 N at the TCP at the high pick, 0 / 4 kg: no tip; forward rock onto the catch caster is expected, and the tilt guard stops motion | 5 min |
| Stop coast (Day 3) | Base/electronics lead | software STOP at full speed, and once a J1 pull: tape-measure the coast (sim ≤ 530 mm) | 5 min |

---

## 6. Owners (parallel build; modules join with a few bolts and one connector)

| Person | Module(s) | Interfaces | Gates |
|---|---|---|---|
| **Software/head lead** | Head; print queue (A1); ROS 2 software (Nav2, perception, mission incl. the so100 states and the **DOCK / UNDOCK mission integration**) | Head 2× M5 + J6; laptop USB map; `CONTRACT.md` | SHELF (day 0), G-P, T5, DOCK (with Base/electronics lead) |
| **Base/electronics lead** | Base + electronics + firmware; **dock / undock base-motion primitive** (arc sidestep, straight back-out) | Tray bulkhead, mast foot, J1 pull tag, drawer | ILIM, G1, T0, T2, DOCK, push, coast |
| **Mast lead** | Mast + lift (wheel coupon, both carriages, T8 on the bare mast, umbilical mock); from Day 1 also helps run the DOCK tests | Carriage face 4× M5 (gauge); umbilical | T8, T2-T5, stop hold, umbilical mock |
| **Arm lead** | Stage (strip templates) + `carrier_u` + **SO-100 module** (day-0 gate, deck coupon, deck, rest, service loop, TPU pad; SO-100 swap cards) | Stage bracket 4× M5; module panel J12S / J17 / J18 | Day-0 gate, stall, BT-2b, SO-100 bring-up, G5, cable loop |

Integration lead each evening: Software/head lead (software) + Base/electronics lead (wiring).

---

## 7. Day-by-day

| Day | Goal | Checkpoint (end of day) | Fallback if missed |
|---|---|---|---|
| **−7** | **Day-0 SO-100 gate (section 2)**; order the team items (section 9); print A0 (coupons, templates), then A1 | GO / NO-GO recorded; deck numbers in `spec.py`; `arm_so100.py` rc 0; **wheel + deck coupons PASS** | NO-GO item fixed in place (section 2) |
| −6 … −1 | Print A2-S. Mast: carriage on the bare mast → **T8** → screw / top block / align, then the lift bench (T2-T5 + stop hold; TR8x8). Stage: strips drilled through the template, stage bench (stall, BT-2b) as parts arrive; Software/head lead writes the so100 bring-up and Base/electronics lead starts the dock primitive in the mock robot | Lift moves 300→960; stage homes and reaches 339 | — |
| **0 (Sun)** | Build18 parts in hand: identification (2b), flash, laptop; A1 prints spares (block S) if not done | HELLO over USB; rail and ILIM metered | Spare DevKitC |
| **1** | Base/electronics lead: tray wiring, G1, J1 stop (pull tag, one-hand reach). Mast lead: lift T4, umbilical mock + loops. Arm lead: SO-100 deck module on the stage (bench), service loop, SO-100 bring-up, BT-2b. Software/head lead: lidar + slam, so100_driver on the bench | G1 PASS; SO-100 runs one verified chain on the bench stage into the bin | Drag → W-A1 |
| **2** | Base drive, T0, T2; G-P on a bench shelf (docked by hand); G5; cable loop; J1-pull limp test on the TPU pad | Base under teleop; G-P ≥ 9/10 | If G-P < 9/10: wrist camera on the SO-100 gripper |
| **3** | **Join** (mast on base, stage + SO-100 on the carriage, head). Interlocks on the floor (no drive unless the SO-100 reports stowed: bridge, rev C8). Push and coast. First DOCK tests | Full robot homes; SO-100 bring-up passes on the robot | Join base + mast first; the SO-100 keeps running on the bench stage |
| **4** | Map; Nav2 + collision_monitor; thresholds at 0.30 m/s; **DOCK / UNDOCK gate (section 5)** | Dock ≥ 9/10 per shelf; undock clean; threshold 10/10 | Hand-placed robot at the shelf for Day-5 picks (debug only) |
| **5** | Perception + grasp: AprilTag LOOK → chain → bin, both shelves. **Day-5 module gate:** SO-100 picks ≥ 9/10 per shelf **including the dock** | Gate PASS → freeze. Gate FAIL → tighten the venue rule (section 8), fit the wrist camera, re-dock | Front-row items only |
| **6** | Full mission: 3-item order × 10; software STOP mid-pick; missed-grasp retry; battery swap drill; one timed servo swap from the swap card | ≥ 9/10 full orders | 2-item orders |
| **7 (demo)** | Freeze the software; spares out; start-of-session checklist | Demo | Spotter on the order-page STOP, within reach of J1 |

**Each morning:**
- STOP test on the order page; J1 reachable (red tag visible, nothing on top); rail voltage;
- paint marks (structural bolts, eccentrics, lift collars + coupler, **deck M5s**);
- `/so100/status` reports stowed at the stow pose (rev C8: no switch);
- battery ≥ 13.0 V (SO-100: **wait if > 13.8 V**, surface charge, G3);
- lidar FWD mark; gripper / pan spot check;
- SO-100 post-mount TCP check if the deck was touched.

---

## 8. Operating rules

These come from the sims. They are enforced in firmware or the mission unless marked "venue" or "operator".

**General:**
- drawer closed while the arm moves (operator);
- no pan during crossings;
- stage at 50 mm/s;
- one crossing speed, 0.30 m/s; never stop on a sill; never brake above 0.10 m/s;
- no drive unless the SO-100 is seated (stowed from its encoders, checked by the bridge and the mission) and the gripper is empty;
- 2° tilt guard;
- forward push rocks onto the catch caster: the tilt guard stops motion.

**SO-100 module:**
- **Items.** Front row (≤ 100 mm deep) ≤ 0.25 kg; deep row (100-150 mm) ≤ 0.05 kg. Width w (jaw axis, along the shelf) **25-50 mm (rule 60)**; depth d 25-60 mm; height + 10 mm sag ≤ 120 mm.
- **Placement (venue).** Weighed and measured items; taped outline ±10 mm. **≥ 60 mm free gap on both sides of each item** along the shelf face (the jaws open along the face). Round items within ±10 mm in depth. Heavy items in the front row.
- **Shelf (venue).** Board tops measured into the shelf map; **≥ 360 mm free above the high board**.
- **Motion.** The lift moves only with the stage at r ≤ 150. Only the verified chains run (no free planning). Drop points x 150 / 210 / 270. Re-dock outside −10..+5 mm; undock to ≥ 0.49 m before any NavigateToPose.
- **Stop (operator, rev C9).** Software STOP on the order page first: the wheels coast, the lift, the stage and the SO-100 hold (the item stays in the jaws); Resume continues. **Emergency: pull J1** (red tag): everything goes limp, the lift settles slowly, the SO-100 folds; then seat the arm by hand, J1 in, ARM: the lift and the stage re-home and the mission restarts the item from LOOK.
- **Calibration (operator).** Never run `lerobot-calibrate` except after a servo swap (it rewrites `Homing_Offset`); keep a backup of `so100_calib.json`.
- **Power-off.** Stow (seated) first, lift at its lowest (300) before unplugging J1: unpowered, the TR8x8 lift back-drives (the TVS slows it to ~0.2 m/s; catch it by hand).
- **After a STOP** the lift and the stage stay homed; only a power loss (J1 out) re-homes them.
- **Driver / motor / fuse work (operator).** Unplug J1 first (every motor branch is powered whenever J1 is in); lower the lift first so it does not drop.

---

## 9. Orders and stock (Build18 list unchanged)

**Build18** (`AutoCart Parts List FROZEN 2026-11-22.xlsx`, $494.87): DigiKey first, then Pololu, then Amazon. The sheet is frozen: lines that only the dropped elbow module used stay ordered and become spares (the wrist camera is reused on the SO-100). Nothing is re-ordered for the elbow.

**Team order (outside Build18):**
- D16×8 set-screw collar (lift lower collar, keep);
- drive spares (FIT0185 + hub, wheel pair, DRV8871): **confirm the FIT0185 is actually ordered**, it is the only repair for a stripped gearbox face;
- **USB-C to USB-C USB 2.0 data cable, 2 m** (about $9, unless one is in stock).
- **Electronics rev C7 (elec/electrical_design.md C7.7):** ESP32-DevKitC V4 38-pin WROOM-32(E) CP2102 **2-pack** (~$16, search "ESP32 DevKitC V4 WROOM-32E 38 pin CP2102 2 pack"): the spare (flashed at every swap); 2.54 mm female pin headers 40-pin ×10 (~$6, only if not in lab stock); 5.08 mm PCB screw terminal blocks 2/3-pin assortment (~$8, search "5.08mm PCB screw terminal block 2 pin 3 pin assortment", only if not in lab stock; J4M, J14, DRV-L, DRV-R).
- **Mechanical (2026-11-23; details and fit limits in `plan/MECH_BUILD_GUIDE.md` section 8):**

| Item | Qty | ~Price | Search terms |
|---|---|---|---|
| 8 mm two-piece clamp shaft collar, Al, OD ≤ 19, width ≤ 10 (lift **upper** collar: no filed flat) | 1 (2-pack) | $8-10 | `8mm bore double split clamp shaft collar aluminum` |
| 5-to-8 mm clamp-style flexible coupler D20 × L25 (no flat at the screw end; the set-screw coupler becomes a true spare) | 1 | $7-9 | `5mm to 8mm clamp flexible shaft coupling D20 L25` |
| 2020 corner bracket 20-pack with T-nuts (base uses 18 of 20) | 1 | $10-12 | `2020 aluminum extrusion corner bracket 20 pack with t-nuts` |
| Waveshare Bus Servo Adapter (A) (skip if the backup arm came with one) | 1 | ~$10 | `Waveshare Bus Servo Adapter (A)` |


**User, out of pocket (2026-11-23):** T8 lead screw **TR8x8, LEAD 8 mm, 4-start**, 1000 mm, 304 SS, with its brass T8 flange nut (22 mm flange). Many "T8" listings are 8 mm lead; confirm "lead 8" / "4 start" in the listing and check one turn = 8 mm on arrival. Cut to the same length as the Tr8x2 plan (screw length per `cad/src/mast.py` CAD). Bought by the user out of pocket, not on the Build18 sheet; the **Tr8x2 on the Build18 order stays as the fallback**.

**Conditional team purchases:**

| If | Buy | Price |
|---|---|---|
| G3 shows `Max_Voltage_Limit` below the 13.8 V wait | Pololu D42V110F12 | $69.95 |
| G-P fails | 4-port USB hub for the wrist cam on the SO-100 | ~$10 |
| Rev C8: lift driver back-EMF clamp (always) | 1.5KE22A TVS diode, unidirectional (5-pack; P6KE22A also fine) | ~$1-2 |
| Belt-and-braces on USB ground faults | ADuM3160 USB isolator | ~$15 |
| Recommendation F adopted (bought cable chain) | 10 × 15 mm drag chain, 1 m | ~$10 |

**Team stock:**
- owned: the SO-ARM100 + Waveshare adapter (A) + its leads;
- 470 µF / 35 V; inline ATC holder + 10 A fuse (F7); 18 AWG silicone; P-clips; VHB;
- M4×20 ISO 10642 countersunk + M4 nuts (SO-100 base);
- plus the 2026-11-22 stock list (608s, V-wheels, V-15 + roller switches, 75 kΩ, offcut, M8, XT30, ferrules, EVA, TPU).

---

## 10. Spares

- **Printed:** carriage_adapter (printed with the first), carrier_u and so100_deck (block S2, if time allows), stage_bracket, cam_bracket, deck strike pad, the 5 mm nose, funnel clip, TPU sleeves, spine clips, 40×120 gauge. Keep the coupons and drill templates.
- **Bought or owned:** as 2026-11-22 (FIT0185, DRV8871 with its logic tail + ILIM pre-soldered, TMC2209, switch, caster, V-wheels, fuses, ESP32, connectors); the original set-screw 5-to-8 coupler once the clamp coupler is fitted.
- **Electronics (rev C7), kept on the tray:** spare DevKitC (flashed again at every swap, ~3 min) + tested micro-USB data cable, the third TMC2209 (heatsink on), a spare 1.5KE22A, one fuse of each rating. Swap procedures: `elec/BUILD_GUIDE.md` section 6.
- **SO-100 servos:** many spare 12 V STS3215s and a complete backup SO-ARM100 are owned (2026-11-23). A failed servo: swap it, set its ID, redo the jig (MECH guide section 7). Calibrate the backup arm on Day 1 and keep its own `so100_calib.json`. A damaged arm: swap the whole arm (same deck, same adapter). The elbow fallback is dropped.
- **Lead screw:** the Tr8x2 from the Build18 order is the spare for the TR8x8 (swap screw + nut, then `lift_screw: tr8x2`, regenerate, re-flash: 12 mm/s, self-locking). (Rev C9: no relays on the robot; the relay 5-pack and the e-stop button are off the BOM.)
- **Single points (no spare):** RPLIDAR C1, BNO085, battery, laptop; the Waveshare adapter until the team spare arrives.

---

## 11. Software bring-up order

Steps 1-10 are as 2026-11-22: laptop, firmware, stop (software STOP + J1), drive, IMU, lidar, Nav2, lift and stage homing, head camera. Then:

11. **SO-100:**
    1. `so100.launch.py` with the real bus;
    2. calibration jig → `so100_calib.json`; FK ruler check; **back up the file**;
    3. stow seat → `/so100/status` `stowed: true` (encoders, rev C8);
    4. one verified chain on the bench;
    5. `bench_so100.sh`.
12. **Mission so100:** PARK → **DOCK** (new) → LOOK (R8 band) → chain phases (LIFT, REACH, GRIP, VERIFY, RETRACT, LOWER incl. **L3b**, DROP) → stow → **UNDOCK** (new) → NAVIGATE.
13. `robot.launch.py` loads the SO-100 CAD URDF (`autocart_so100.urdf`). After any CAD regeneration run `python3 sw/tools/gen_constants.py --check`: it now only patches limits in the CAD-generated SO-100 URDF.

---

## 12. Wiring and labelling

- **Rev C8 (2026-11-23):** `elec/wiring_table.csv` (126 rows) + `pinmap.json`; ERC 0 FAIL (`python3 elec/erc/erc.py`, SO-100 only; C14 fails on any note naming a deleted row). Build order, checks and swaps: **`elec/BUILD_GUIDE.md`**.
- **Electronics build steps (Base/electronics lead; each step passes before the next, `elec/erc/ringout_checklist.md` B1-B8):**
  1. power tray (rev C9: no relay / e-stop; every fuse on BUS_AO), bench supply: every branch live, J1 out = 0 V (B1-B2);
  2. main board soldered with the sockets EMPTY: every logic socket pin <= 3.3 V (B2);
  3. ESP32 in, USB only: `sil_smoke.py --bare` (B3);
  4. TMC2209s in ONE AT A TIME (bench supply at 1 A and OFF while seating, paint marks checked), motors unplugged: lift 'configured + verified' (arm 'no reply' expected), then both; supply off/on re-verifies both drivers; ladder bands (B4);
  5. battery, J1 out/in 10× with the SO-100 fitted, no BMS cut-out (B5); 6. wheels one at a time with the bench-only `arm base` (no mast / SO-100 / steppers needed) (B6-B7); 7. steppers one at a time, plugged at the motor body with J1 OUT, arm spring scale 6-10 N (B8).
- No breadboards, no Vref adjustment, no status LEDs, no Dupont on the stepper phases or DRV8871 logic (main-board screw terminals). Hot glue on J2/J3/J4H after they pass.
- **Module panel** on the stage bracket (rev C8, SO-100 only): J12S ARM-12V (always-on), J17 ARM USB, J18 WRIST USB. J15, J16/J16S and the elbow ribbon are deleted.
- **SO-100 stage loop:** free-hanging 330 mm service loop, flat-laced about 14 × 6 mm, P-clip to P-clip.
- The SO-100's own servo daisy chain is the vendor harness; it is safe only inside the vendor joint ranges, which the driver clamps.

Videos are stale (F4, deferred). Use the SO-100 v5 stills (`cad/out/AutoCart_so100_*`), the web model (`cad/out/web_so100/`) and the step list in `cad/out/arm_so100_report.json`.

---

## 13. Recommendations awaiting the team lead (2026-11-23 mechanism review)

These are bigger changes. They touch verified geometry, the electronics, or safety. **Rev C8 (2026-11-23): B, C and D are ADOPTED; A is superseded (the TR8x8 stays, its brake is deleted instead).** The rest are still open. Each one **removes** parts or rules. The ones marked *elec* also need the electronics owner.

| # | Change | Removes | Costs / risk | Effort |
|---|---|---|---|---|
| **A** *(superseded by rev C8: TR8x8 kept, brake deleted)* | **Fit the Tr8x2 now** (already on the Build18 order; self-locking). *elec* | Both brake relays and their diodes, ~12 wiring rows, T1b, the daily hand-push check, the 'lower before power work' and 'lift motor plug' rules, the re-home after every e-stop, and the powered-descent-on-stall hazard | Lift 12 mm/s instead of 48: about 35 s more per full traverse. Lift sims stay valid (same thread and nut). **If TR8x8 stays:** J4M is already a main-board screw terminal (elec C7.1); swap to the Tr8x2 at the first T1b or B8 trouble rather than debugging it | 1 h screw swap + 1 config line |
| **B** *(ADOPTED rev C8)* | **Delete the SO100_STOWED lever switch.** "Stowed" becomes all six STS3215 joints within tolerance of the stow pose, read from their absolute encoders. *elec + sw* | The switch, the rest-post pocket and slot, the J15 pair, one ladder-B band, the 3.5 mm trip / 3 mm overtravel set-up, and a false "not stowed" on demo day | Software only (about 1 h). The rest post stays as a plain pad. The stowed status must come from the driver, so with the arm bus off it reads not-stowed, which is safe | 1 h sw + elec rows |
| **C** *(ADOPTED rev C8)* | **Delete the nut-separation switch and flag.** *elec* | V-15 switch, nut_flag (2 prints), 2× M3, the 3-point lead tie 1.4-2.3 mm from the top block, one ladder-B band, the Y-hole lead route | The 5 mm lost motion still limits the first contact to the carriage's own weight, and a spotter is required anyway. **The pinch force without the switch was not checked**; the team should decide | 1 h CAD / fw / wiring |
| **D** *(ADOPTED rev C8, with the lift stepper VM too; rev C9: moot, there is no e-stop)* | **Leave the SO-100 12 V bus (F7) outside the e-stop**; the driver freezes the arm on the e-stop signal. *elec* | Arm fold and item drop on every e-stop, the TPU strike pad, the back-drive gate, the hand re-seat, the repeated strikes that loosen printed links and shift calibration | **Safety trade-off:** the arm stays powered when the e-stop is pressed. Base, lift and stage still lose power. If you say no, add a software soft-stop button that the spotter presses first | 1 wiring row + ~1 h driver |
| **E** | **Fixed head** (`decision_head.md` `make_fixed_head()` with `dummy_boss` is already drawn). The base turns to look | The head STS3215 (ID 7) and its 7 V bus leg, the metal yaw stop + sleeves, the in-drum USB loop, J6, and the pan repeatability gate. The camera-to-arm transform becomes a constant | Mission code must not command pan; LOOK uses a base turn. A 0.7 h print instead of fitting a servo | ~0.5 day sw |
| **F** | **Simpler lift umbilical.** If B and C are adopted the J5 ribbon leaves the loop. If the user-owned USB hub rides on the deck, one USB goes up the mast instead of two (J17 + J18). The loop then carries J12, J14 and one USB: one band on the blade, or a bought 10 × 15 mm drag chain. *elec* | The second rolling loop (sig), the printed saddle, the 10 mm signal / power spacing rule | `ribbon_bracket` and the loop CAD change (mast geometry): re-run `mast.py` interference. Mock it on the bare mast before printing | ~2 h CAD + wiring |
| **G** | **Stage = two positions.** Every pick uses r 339 and stow uses r 0. Spend 1 h in the existing sim: if the SO-100 reaches both shelves from a fixed deck position, the whole stage axis goes (NEMA 17, driver, belt, 4 V-wheels, home switch, service loop, the drag gate). If not, keep it as home → fixed count only | Possibly a whole axis | Needs the sim check before anyone acts; it changes the verified SO-100 mount if adopted | 1 h sim |
| **H** | **Demo route with no sill**, elevator leg as a stretch only | Three operating rules and the crossing gate from the critical path | Nothing to build | a decision |
| **I** | **Mast foot from bought corner brackets** (team 20-pack) instead of two hand-cut 25 × 25 × 3 angles | Cutting and drilling 2 angles | Small mast-foot CAD change and an interference re-check (`mast.py`); low value, do it only if the angles go wrong | 1 h CAD |
| **J** | **Stage current check, electronics step B8:** replace the iterative spring-scale loop with one pass/fail check (the stage moves the SO-100 and stalls against a hand). *elec* | An analogue-style tuning loop at bring-up | None (the current is already a YAML number) | 10 min doc edit in `elec/BUILD_GUIDE.md` |

**Not recommended:** stripping the elbow features (C-pocket, bar bolts) from `carrier_u`. They are harmless, and re-validating the carrier costs more than it saves.

# Variant B final: SO-ARM100 on the telescoping stage. Electrical and software (rev 2, 2026-11-22)

Scope: the electrical, harness and software consequences of replacing the elbow, forearm and SER0044 gripper with the
team-owned **SO-ARM100 follower** (6x Feetech STS3215, LeRobot), mounted upright on the printed **deck** on the
telescoping-stage carrier (mechanics: `robot_b.py` in this folder). This is a **design study**. Nothing in `elec/`, `fw/`,
`sw/`, `sim/`, `sheet/` or `cad/src/` was edited, and `robot_b.py` / `loads_b.py` (mechanics stream) were not edited
either. Every change to those is a change request (section 9).

Inputs: `cad/src/spec.py`, `plan/actuators.md`, `cad/out/integration_report_final.md`, `sim/reports/dynamics.md`,
`elec/electrical_design.md` (rev C3), `sw/CONTRACT.md` (v1.2 / PROTO 1.2), `sheet/parts.json` ($494.87),
`cad/so100/so100_kin.py`, `cad/so100/vendor/` (official SO-ARM100 repo, Apache-2.0), `robot_b.py` and `loads_b.py`
(snapshots 16:48 / 16:49) and `TEAM_INPUT.md`.

**Rev 2 changes (review of rev 1):** mechanics numbers reconciled with `robot_b.py` (uncut 500 mm spine, stroke 0..339,
pan axis x = 41 + r, base bottom z_arm + 132, deck); adapter on the deck, one USB cable from TB4 #2 to the adapter
(**superseded 2026-11-23, see the rev 3 note below: user-owned hub on TB4 #2, wrist camera back on the SO-100**); stow = printed **rest + lever on the deck**, torque on at a low limit while
driving; **URDF-zero jig calibration** added; servo voltage is an **open question to the team**; F7 raised to **10 A**;
overvoltage text corrected (rev C3 rule: charge with J1 disconnected); week-1 software reduced to the minimum (stretch
list separate); two bring-up tests and an e-stop sequencing rule added; LeRobot version corrected to 0.7.0.

**Rev 3 note (2026-11-23, user decision; supersedes every "no hub / no wrist camera / wrist camera removed" line below):**
the user owns a USB hub (model unknown, $0, not on `sheet/`), so the 38x38 UVC wrist camera (still on the frozen BOM, $35)
is **fitted on the SO-100 gripper** for the R7 final alignment (`loads.md`). USB map: ESP32 TB4 #1, lidar USB-C 10G, head
C270 USB-A **direct**; **hub on TB4 #2**: port 1 "ARM" → the existing extension → J17 → ADuM3160 → adapter, port 2 "WRIST" →
a second extension → J18 → stage loop → wrist camera. Hub dropout = SO-100 comm loss (rule 4 below) + wrist view lost; no
safety function behind the hub. Mechanics: printed cup on the fixed jaw, `cad/src/arm_so100.py` rev 3 (30/30 chains with the
cup, cable length checked over every SO-100 joint's full range, 37 g: SF 3.14 → 3.09 at 0.25 kg). Electrical:
`elec/electrical_design.md` rev C6 section 21. Software: optional camera (`sw/constants.yaml wrist_camera`, required false;
without it the pick is the head-camera tag + R7 sag offset). CR-SHEET1's "remove the wrist camera" is void (BOM frozen).

---

## 0. Decisions

| Topic | Decision | Why |
|---|---|---|
| Servo voltage | **Open question to the team.** `TEAM_INPUT.md` says 12 V; the brief says unknown. The day-0 register read (section 7, step 1) decides. Both paths are specified | The study does not settle a factual question by assumption |
| Bus power, 12 V servos (baseline) | **Direct from BUS_SW** (after the e-stop relay) through a new **F7 10 A** ATC fuse, on the re-assigned **J12 XT30**, doubled 18 AWG per leg | Pack under load (11.8-13.4 V) is inside the servo rating; no converter, no converter brown-out. $0 |
| Bus power, 7.4 V servos | Pololu **D36V50F7** (7.5 V, 5 A) on the deck. **The 7.4 V arm cannot meet SF >= 3 with a 0.35 kg item** (section 2.4) | Fallback only |
| Overvoltage | **Protection = rev C3 rule "charge with J1 disconnected from the robot".** The driver's 13.8 V gate only avoids a mid-motion overvoltage unload; it **waits and reports**, it does not refuse | The servos never see the 14.4-14.6 V charge voltage |
| Bus controller | The kit's **Waveshare Bus Servo Adapter (A)**, USB mode (jumpers on B), **on the deck** behind the SO-100 base | A 1 Mbps single-ended TTL bus over 3 m, sharing ground with a 6-9 A return, is the riskier option |
| Laptop USB | **Rev 3: user-owned hub on TB4 #2 → port 1 "ARM" (adapter via J17 + ADuM3160), port 2 "WRIST" (SO-100 wrist camera via J18).** ESP32, lidar, head camera direct | Hub carries no safety function; camera supply measured at bring-up (ERC WARN 4.37 V worst / 4.62 V typ); printed jaw-camera cup in `arm_so100.py` rev 3 |
| ESP32 UART half-duplex | Rejected (fallback only) | New SCS driver + PROTO change, no LeRobot |
| E-stop | Arm **goes limp** (category 0, one contact cuts every actuator). Driving only with the arm seated on the deck rest | Keeps rev C2 rule; no added hardware |
| Stow / base interlock | **Printed rest on the deck + SO100_STOWED lever** (re-uses ELBOW_STOWED ladder B slot). Torque **on** at Torque_Limit 30 % while seated. **ARM refused while SO100_STOWED is open** | Firmware base interlock needs a switch; the rest makes the limp arm a non-event while driving |
| Calibration | LeRobot calibrate once, then a **jig step** that stores the URDF-zero offset and sign per joint in `so100_calib.json` | LeRobot degrees are zero at mid-range, not at URDF zero; scripted IK would miss by centimetres |
| Software week 1 | ROS 2 `so100_driver` (rclpy, `feetech-servo-sdk`): joint target + ramp, named poses, close-until-current gripper, `/so100/powered`, `--fake`. LeRobot only for motor setup and calibration (separate Python 3.12 env) | LeRobot 0.7.0 needs Python >= 3.12; Humble is 3.10 |
| BOM | **Net −$41.90 → $452.97** (section 8) | Under the $500 cap with room for every conditional add except the clamp regulator |

---

## 1. Mechanics this document is written against (`robot_b.py`, 16:48)

| Item | Value (global frame; z relative to z_arm) |
|---|---|
| Telescoping stage | REV5 unchanged: **uncut 500 mm 2020 spine** (x −120..380, z +78..+98), V-wheel carrier, belt-driven NEMA 17, home switch. Hard stops r −3 / 342, **software stroke 0..339** |
| Deleted | moving bar, elbow yoke/hub/servo, forearm, gripper frame and fingers, SER0044 gripper, wrist-cam mount, 10-way ribbon floor and bridge tray |
| Deck | printed PETG plate z +124..+132 (x −95..74, y −170..−50 at r = 0), foot block on the carrier top, front gusset, 4x M5 into captive nuts |
| SO-100 | upright, **pan axis at (41 + r, −110)**, **base bottom z_arm + 132**, pan 0 = arm toward +X (shelf). Base footprint x −29..67 at r = 0 |
| Stage loop (as modelled now) | 3-wire bus lead, R10, envelope x −100..360, y −130..−120, z +76..+100. **Superseded by section 4** (CR-CAD1) |
| Stow (as modelled now) | free-air folded pose, `stow_search`: r 0, q = (0, 0.25, 0, 0.46, 0) rad, arm top z_arm + 301, 28.7 mm box clearance. **Needs torque on** (elbow_flex 0.41 N·m). **Superseded by the deck rest in section 5** (CR-CAD2) |

**Torques at robot_b's grasp poses** (probe of `robot_b.solve_pose` / `worst_joint` / `max_payload`, hot derate 0.85; the
16:48 snapshot still reports `feasible = False` for both picks, so these are indicative):

| Pose | Worst joint, 0.35 kg | SF 12 V @ 12 V | SF 7.4 V @ 7.4 V | Max item, 12 V: SF 3 hold / SF 2 | Max item, 7.4 V: SF 3 / SF 2 |
|---|---|---|---|---|---|
| pick_low (board 350) | shoulder_lift 1.37 N·m | 1.83 | 1.19 | 0.12 / 0.30 kg | 0.00 / 0.12 kg |
| pick_high (board 850) | elbow_flex 1.39 N·m | 1.80 | 1.17 | 0.14 / 0.30 kg | 0.03 / 0.14 kg |

**Consequence for the electrical side:** rev 1 assumed every hold is <= 1/3 of stall. That is true only if mechanics caps
the item at about 0.12-0.14 kg or changes the grasp poses. At 0.35 kg a grasp hold is about 55 % of stall, about
1.6 A on each of the two loaded joints for the 10-20 s grasp window. This is inside the power design below, but **it
fails the SF >= 3 static rule; this is the governing mechanical open issue (section 11, item 2)**.

---

## 2. Powering the STS3215 bus from the 12.8 V LiFePO4

### 2.1 Facts used

| Item | 12 V STS3215 (C018/C047, "30 kg") | 7.4 V STS3215 (C001) | Source |
|---|---|---|---|
| Stall torque | 30 kg·cm = 2.94 N·m @ 12 V | 19.5 kg·cm = 1.91 N·m @ 7.4 V (16.5 @ 6 V) | SO-ARM100 README, servodatabase |
| Stall current | 2.7 A @ 12 V → **about 3.0 A @ 13.2 V** (scaled with voltage) | 2.0-2.7 A | Waveshare ST3215 wiki, DFRobot |
| Idle / moving, no load | 0.06 A / 0.2 A | 0.06 / 0.65 A | Waveshare, servodatabase |
| Supply range | **conflict: 4-14 V** (DFRobot, RobotShop, servodatabase) vs **6-12.6 V** (Waveshare ST3215 page) | 6-8.4 V in practice | settled by the day-0 EEPROM read |
| Bus | TTL half-duplex, 1 Mbps, IDs 1-6 (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper) | same | LeRobot `so_follower.py` |
| LiFePO4 4S (12 V 10 Ah) | 14.4-14.6 V only on the charger (J1 disconnected); 13.6-14.0 V surface charge for minutes after; 13.3 V rested; 13.0-13.2 V under load; 12.0 V mission stop; BMS 10 A cont. / 15 A 5 s | | rev C3 sections 2-3 |

### 2.2 12 V servos: direct on BUS_SW (baseline if day 0 confirms 12 V)

```
BUS_SW (relay 87) ─ F7 10 A ATC (inline holder, 14 AWG lead) ─ J12 XT30 "ARM 12V" (re-assigned)
  ─ 2x 18 AWG silicone per leg, twisted (lift umbilical + stage loop, about 2.4 m one way)
  ─ deck: 470 µF/35 V across the adapter screw terminal ─ Waveshare Bus Servo Adapter (A) ─ stock 3-pin chain ─ ID1…ID6
```

* **Peak current (recomputed at 13.2 V, 3.0 A stall):** a jam against a shelf can stall shoulder_lift, elbow_flex and
  wrist_flex together: 3 x 3.0 + 3 x 0.2 = **9.6 A for <= 2 s** (servo overload protection, plus the driver's
  2 A / 2 s relax alarm). Normal grasp hold at 0.35 kg: about 3.5 A; driving on the rest: 0.15 A.
* **F7 = 10 A ATC** (car-fuse assortment, borrowed like F2-F6). Doubled 18 AWG permits 10 A under the rev C3 rule. A
  10 A ATC carries 9.6 A indefinitely and opens a short (> 50 A) in milliseconds. **Tape two spare 10 A fuses to the
  mast.** The holder is a seventh inline ATC holder from lab stock.
* **Torque limits in the driver (written to RAM at every connect):** shoulder_pan **35 %** (also written to EPROM
  `Max_Torque_Limit`; reconciled with loads.md R4 2026-11-22: 50 % left a sideways self-push SF of only 2.2), wrist_roll 50 %,
  gripper as LeRobot (Max_Torque_Limit 500, Protection_Current 250, Overload_Torque 25) **plus `Protective_Torque` 30 % on
  the gripper only** (loads.md section 2c; the default 20 % gives too little sustained grip for 0.35 kg). **shoulder_lift,
  elbow_flex and wrist_flex stay at 100 % while an item is held**: a torque limit there cuts the hold SF by the same factor.
  With no item held they drop to `Torque_Limit` (RAM) 50 %, raised to 100 % when the gripper closes (loads.md R3 backstop). While seated on the rest all joints go
  to 30 %.
* **J12 re-assignment.** The XT30 that carried +5V_SERVO now carries **BUS_SW_ARM**. The DFR1015 side of J12 is cut.
  Relabel plug and pigtail **"ARM 12V"**. No other XT30 exists on the tray. XT30 is rated 15 A continuous.
* **Wire drop** (doubled 18 AWG, 4.8 m loop ≈ 0.05 Ω + 0.01 Ω XT30/fuse): 0.09 V at 1.5 A, 0.21 V at a 3.5 A hold,
  0.58 V at the 9.6 A jam.
* **Voltage at the servos:** typical 12.6-13.2 V; **hold worst case 11.6 V** (pack at the 12.0 V stop, 60 mΩ source,
  about 4.3 A battery side, 3.5 A on the arm); jam transient 10.8 V (a fault, not a hold). `loads_b.py` designs at
  **11.0 V**, which is conservative for every hold.
* **Overvoltage.** The protection is rev C3's charge rule: **"charge <= 5 A, attended, with J1 disconnected from the
  robot"**, so the servos never see 14.4-14.6 V. What remains is surface charge: a freshly charged pack reads
  13.6-14.0 V unloaded for the first minutes. `so100_driver` reads `Present_Voltage` (0.1 V units) at connect and every
  2 s. Above **13.8 V** it does **not** enable torque and reports `operator_hint = "pack surface charge, arm enabled when
  below 13.8 V"`, re-checking every 2 s (a few minutes of drive, lift or stage motion pulls it down). This gate is not
  overvoltage protection: it avoids a servo unloading mid-motion on its overvoltage alarm. **Day 0:** read
  `Max_Voltage_Limit`, `Min_Voltage_Limit`, `Unloading_Condition` on all six servos. If `Max_Voltage_Limit` is below
  13.8 V, lower the gate to that limit minus 0.2 V and accept the longer wait, or fit the clamp in 2.3. **Never raise
  the EEPROM limit above the servo rating.**
* **The Waveshare "9-12.6 V" input** describes the servo it is meant for; the adapter passes the supply straight to the
  servo connectors. Day 0: 13.3 V at the adapter servo pins, adapter not warm.
* **Daisy chain:** the first 3-pin lead carries the whole arm current (stock SO-100 limitation). Accepted for seconds;
  the relax alarm prevents a continuous stall.
* **Bulk capacitance:** 470 µF/35 V at the adapter only. Repeat bring-up step B5 (five e-stop cycles) with the arm on.

### 2.3 Clamp for the 12 V case (only if day 0 shows `Max_Voltage_Limit` too low to live with)

**Pololu D42V110F12** (#5677, 12 V, 9 A typ., 12-60 V in, protected, 32x43 mm, **$69.95**,
https://www.pololu.com/product/5677) on the deck between J12 and the adapter. Below about 12.5 V input it runs in
dropout, so it clamps surface charge and costs little torque. The D36V50F12 (4.5 A, $34.95) is not recommended: it caps
the arm current below a single loaded-joint hold plus motion.

### 2.4 7.4 V servos (if day 0 shows C001)

**In one line: the 7.4 V arm cannot meet SF >= 3 with a 0.35 kg item: 1.91 N·m stall against a 2.33 N·m worst
(stretched) demand, and SF 1.17-1.19 at robot_b's own grasp poses; the fallback is either (a) the item cap and pose
envelope from `loads_b.py` (about 0.03 kg at SF 3, 0.12-0.14 kg at SF 2 at the current grasp poses), or (b) the team buys
12 V servos.**

Power, if the team accepts (a): **Pololu D36V50F7** (#4093, 7.5 V, 5 A, 8.3-50 V in, **$24.95**,
https://www.pololu.com/product/4093) on the deck, fed by F7/J12 (battery side 3.3 A max). Set `Protection_Current` on
shoulder_lift and elbow_flex to 2.0 A so two stalls stay under 5 A. BOM then $477.92 (under the cap because the wrist
camera is already cut in section 8).

### 2.5 Current budget, battery side (12.8 V), replacing rev C3 section 3

| Load | Driving (arm on the rest, 30 % torque) | Manipulating (base still by interlock) | Peak |
|---|---|---|---|
| Relay coil + LEDs/dividers/TMC logic | 0.19 | 0.19 | 0.19 |
| Drive, 2x DRV8871 (ILIM 2.99 A) | 1.2 typ. | 0.02 | 6.4 (both stalled) |
| Steppers: lift + stage (TMC2209) | 0.35 | 0.35 | 0.8 |
| DFR1015 → head pan SER0044 only | 0.1 | 0.1 | 0.52 |
| **SO-100 bus (12 V direct)** | 0.15 | 1.5-3.5 (moving / 0.35 kg hold) | **9.6** (3-joint jam, <= 2 s) |
| **Total** | **≈ 2.0 A** | **≈ 2.2-4.2 A** | **≈ 7.6 A driving / ≈ 10.3 A manipulating** |

* SO100_STOWED blocks the base unless the arm is seated, so a drive stall and an arm jam cannot coincide. The 10.3 A
  manipulating peak lasts <= 2 s, inside the BMS 15 A / 5 s rating; F1 15 A holds.
* Runtime about 9 Ah / 2.2 A ≈ 4 h (rev C3: 4.5 h).
* Laptop USB (rev 3): TB4 #2 feeds the hub: 0.10 A hub + 0.10 A isolator/CH343 + 0.20 A wrist camera = 0.40 A of 3.0 A.

---

## 3. Bus control and laptop USB

| Option | Verdict |
|---|---|
| **A. TB4 #2 → one USB cable → adapter on the deck** (rev 3: through hub port 1; the wrist camera is on hub port 2) | **Chosen.** Rev 3: the hub sits between the laptop and the arm; ESP32/lidar/head camera untouched |
| B. Hub on the deck (adapter + wrist camera on the SO-100 jaw + leader arm) | Rejected (rev 3): the hub sits at the laptop instead (no extra 0.4 A down the 3 m extension); the wrist camera is fitted |
| C. Adapter on the tray, TTL bus through the loops | Rejected: 3 m single-ended 1 Mbps bus sharing ground with a 9.6 A return |
| D. ESP32 UART half-duplex (GPIO13 TX / GPIO19 RX, adapter in A mode) | Fallback only: new firmware driver and PROTO 1.3, no LeRobot, an ESP32 crash takes the arm |

**Port map (replaces rev C3 section 8):** TB4 #1 ESP32 (unchanged); USB-C 10G lidar (unchanged); USB-A head C270
(unchanged); **TB4 #2 "ARM": USB-C to USB-C 2.0 data cable, measured route length (2 m expected, 3 m maximum) → Waveshare
adapter.** The CH343 draws about 0.03 A, so cable gauge and drop do not matter. Clamp the cable at the tray within 30 mm
of the laptop end and at the deck.

* udev: `/dev/autocart_so100` keyed on the adapter's `ATTRS{serial}` (expected CH343, VID 1a86; **confirm with `lsusb`
  on day 0**), `ATTR{power/control}="on"`.
* **Ground (open servo ground is the failure case).** Servo GND = BUS_SW GND = star ground; USB GND joins it at the
  adapter. Healthy: the doubled 18 AWG return (0.025 Ω) against about 0.5 Ω through USB puts <= 5 % of the return on
  USB. **Fault:** if the J12 ground pin or a crimp opens, the whole servo return (1.5-9.6 A) flows through the 28 AWG
  USB ground, the laptop and the ESP32 cable; F7 is in the positive leg and does not see it. Mitigation, all day-0:
  (1) **terminate the two ground conductors separately** at both ends (two ferrules into the adapter terminal, two
  crimps in the XT30 cup) and tug-test each; (2) **J12 ground continuity < 0.1 Ω**, metered tray star to adapter GND
  with the USB unplugged; (3) the driver checks `Present_Voltage` against the ESP32 `vsw_mV`: a difference > 1.0 V while
  moving means a high-resistance return; it relaxes the arm and raises a fault. Insurance option: **ADuM3160 USB isolator
  module** (full speed, 12 Mbps, enough for the CH343) between the cable and the adapter, about $15 (section 8).

---

## 4. Cable routing through the lift and the telescoping stage

| Segment | Conductors | Notes |
|---|---|---|
| Lift umbilical (530 mm loop, +Y side, >= 40 mm from the lead screw) | J5 16-way ribbon (as built); J14 stage motor 4x 22 AWG; **J12 ARM 12V 2x 18 AWG per leg** (was one pair); **USB-C cable** (replaces the wrist-cam USB) | J12 bundle on its own P-clips >= 10 mm from the ribbon (rev C3 rule) |
| Carriage break-out | J5 15-16 → stage home switch (unchanged); ladder B (J5:1 + J5:11, LIFT_NUT_SEATED 2.2k) continues to the deck | MAST-16 pins 5, 8, 9, 10, 12, 13, 14 NC |
| **Stage loop** (stroke 0..339) | J12 4x 18 AWG; USB-C cable (about 4 mm OD); ladder B 26 AWG twisted pair to SO100_STOWED | Flat-laced bundle about 18 x 6 mm, see below |
| Deck | adapter + 470 µF/35 V, the SO100_STOWED lever in the rest, P-clips on every lead | SO-100 stock 3-pin chain unchanged |

**Stage loop (replaces robot_b's R10 slot, CR-CAD1):** a rolling loop in the vertical plane on the spine's −Y face.
* **Bend radius R >= 25 mm** (6x the USB OD; the stage cycles a few hundred times in the week).
* **Length** = travel/2 + πR + clamp allowance = 170 + 79 + 2 x 30 ≈ **310 mm** between clamps, with the fixed clamp near
  mid-stroke (x ≈ +80) and the fixed run clipped along the spine slot back to the stage bracket.
* **Envelope** (r-independent, z rel. z_arm): about **x −100..+300, y −140..−120, z +40..+100** (2R + bundle). The deck's
  moving clamp sits under the deck rear (x ≈ −90 + r). Mechanics must check it against the stage bracket, the home
  switch and the lift carriage; it is clear of the basket (z_arm >= 300 puts the loop bottom at z >= 340) and of the
  shelf (spine ends at x 380, face at 405).
* A 10x15 mm drag chain from team stock is an acceptable alternative if its radius is >= 25 mm.

**Ladder B:** the 4.7k segment moves from the old elbow carrier to the deck rest (**SO100_STOWED**), same 1 % resistor,
same bands (0.30 / 0.80 / 1.20 / 1.46 V), COM-NO (closed = seated; an open wire reads "not stowed", fail-safe).

**Deck electronics mass** (for `loads_b.py`): adapter 25 g + capacitor 10 g + terminals, P-clips and the deck end of the
loop 35 g ≈ **0.07 kg at (x −65 + r, y −110, z_arm + 140)**. `loads_b.py` currently books 0.025 kg for the adapter at
the old saddle station, and robot_b books 0.10 kg "buck + adapter" on the tray; both need updating (CR-CAD3).

---

## 5. E-stop behaviour, stow and hold strategy

**What happens.** The relay opens, BUS_SW decays in 180-310 ms, the STS3215s lose torque and the arm falls under
gravity until links rest on each other, the deck, the rest or a shelf board. A held item drops. Absolute encoders mean
no servo homing. The lift stays on its self-locking TR8x2 thread; the stage stays put (horizontal, belt drive) but
**loses its homed state** (CONTRACT: arm homed cleared on ESTOP).

**Is it safe?** Moving mass about 0.49 kg plus an item <= 0.35 kg; potential energy released <= 4.1 J in the worst
(raised) pose, about 1-2 J in grasp poses (`so100_kin`). No pinch point with force behind it. Consequences: a dropped
item, a printed link touching a shelf item. Accepted for the demo. A category 1 stop or a brake would add a part that
can fail closed, and breaks the rev C2 "one contact cuts every actuator" rule.

**Stow concept (joint decision with mechanics, CR-CAD2): a printed rest on the deck.**
* The folded arm (upper arm back, forearm folded down) sits in a printed V-cradle on the deck (or on a post on the
  deck rear) under gravity. A lever microswitch in the cradle is closed by the seated arm: **SO100_STOWED**.
* **While driving, torque stays on at Torque_Limit 30 %** (RAM, all joints) so sill bumps cannot bounce the arm out;
  holding current about 0.15 A. An e-stop while driving drops the arm a few millimetres onto the rest; the lever stays
  closed.
* Mechanics must add the rest and lever to `robot_b.py`, pick the rest pose q, and re-run the stow clearance and the
  lift sweep with it. Until that exists, **the base cannot drive** (the firmware reads "not stowed"), which is the
  fail-safe outcome; do not jumper the lever.

**Rules (firmware + driver):**
1. **Base motion only with SO100_STOWED closed** (rev C3 ELBOW_STOWED logic, renamed) and no item held (mission).
2. **ARM is refused while SO100_STOWED is open** (rev C3 ARM refusal detail 6, re-meaning "SO-100 not seated"). After an
   e-stop the operator folds the limp arm onto the rest by hand (it may be lying on a shelf board), then ARMs. This also
   enforces **"re-stow the SO-100 before the stage re-homes"**: HOME requires ARMED, ARM requires the arm seated, so a
   stage homing move can never drag the arm across a board.
3. **Re-power without a snap.** Feetech servos enable torque when Goal_Position is written. `so100_driver` therefore
   **sends no write at all** while `/so100/powered` is false or the ESP32 mode is not ARMED, drops any queued target on
   either event, and on the gate opening: reads Present_Position, writes Goal_Position = Present_Position, writes the
   torque limits, then Torque_Enable = 1, then ramps (<= 10 degrees per 20 ms step).
4. **Comm or power loss.** 3 consecutive read timeouts = "arm power lost": publish `/so100/powered = false`, stop
   writing, reconnect without crashing. If the USB cable drops, the servos hold their last goal (powered) and the
   mission stops; on re-enumeration the driver re-runs rule 3.
5. **Unstow only with the base still**; arm out only for the grasp and place windows (about 10-20 s each).

---

## 6. Software

### 6.1 Week-1 baseline

```
autocart_mission ── /autocart/move_joints (lift, stage, pan: ESP32, PROTO 1.2 minus grip/elbow)
      │
      ├─ /so100/joint_target (sensor_msgs/JointState, rad) ─┐
      ├─ /so100/go_named (srv: stow | ready | place_basket | <pose name>) ─┤  so100_driver (rclpy, Python 3.10,
      ├─ /so100/grip (srv: close-until-current | open)  ─────┤  feetech-servo-sdk, /dev/autocart_so100, 50 Hz sync read,
      └─ /so100/relax (srv)                             ─────┘  driver-side ramp, --fake)
                                                            ├─ /joint_states (so100_* joints)
                                                            ├─ /so100/powered (Bool)
                                                            └─ torque gate: ARMED && 10.5 V < V_bus < 13.8 V && driver alive
```

* **Driver:** joint targets are ramped in the driver (velocity <= 90 deg/s at the shoulder, acceleration register about
  20). Named poses live in a YAML next to the calibration file. `--fake` integrates the ramped targets into
  `/joint_states` on the same topics.
* **Gripper:** close at 50 % torque until `Present_Current` (or `Present_Load`) exceeds a threshold for 100 ms with the
  position stalled, then hold at contact + 3 mm. Replaces `grip_flags` / CONFIG 15-18.
* **IK:** port `so100_kin.ik` (numerical, approach-weighted) into `autocart_apps`. The mission picks lift `z_arm` and
  stage `r` from robot_b's reach sweep; the SO-100 solves a 5-DOF pose. Waypoints: pregrasp → grasp → lift 20 mm →
  retract → place_basket → open → stow (rest). Collision safety comes from robot_b's design-time clearance checks; no
  online planner, no MoveIt.
* **URDF:** `autocart.urdf.xacro` arg `end_effector:=so100`. Include the vendor `so100.urdf` with links prefixed `so100_`
  and a **fixed joint stage link → so100_base at xyz = (−4.2 + r₀, −110, +132) mm relative to (stage r = 0, z_arm),
  rpy = (0, 0, +π/2)** (from `robot_b.mount_T`: pan axis at x = 41 + r, y −110, base bottom z_arm + 132, base −Y →
  world +X; r₀ is the stage link's own x origin, so the offset is −4.2 mm from wherever that link puts r = 0). Remove
  `elbow_joint`, the forearm and `gripper_joint`. `gripper_tcp` = `so100_kin.TCP_IN_GRIPPER` (−17, −88, 0) mm in
  `so100_gripper`. Meshes from `vendor/so100_sim/assets` (keep the LICENSE).
* **Mission (autocart_mission):** PARK → LOOK (head tag) → LIFT + STAGE to (z, r) → UNSTOW → GRASP (IK waypoints) →
  GRIP → RETRACT → PLACE (basket) → STOW (rest, SO100_STOWED closed) → drive. The elbow-swing states go. "Never drive
  while holding" stays a mission rule; the firmware checks the seated half.

### 6.2 Calibration: LeRobot range + URDF-zero jig (new)

1. **LeRobot, once:** `lerobot-setup-motors` (only if IDs/baud are not 1-6 @ 1 Mbps) and `lerobot-calibrate`. This
   writes `Homing_Offset` into each servo's EEPROM and saves `range_min/range_max`. LeRobot's degree mapping is
   `deg = (raw − (min+max)/2) · 360/4095`: **zero at the middle of the range the operator swept**, which changes with
   every calibration run and is not the URDF zero.
2. **Jig step (after every `lerobot-calibrate`, since it rewrites Homing_Offset):** seat the arm on the deck rest
   (pose A) and then hold it in a second pose B set with a phone inclinometer (upper arm, forearm and gripper each
   horizontal along +X, pan square to the spine with a straight edge). Mechanics supplies q_A (the rest pose) and q_B
   from `so100_kin`. Read the six raw positions in each pose and store per joint: `raw_A`, `q_A`, `sign` (from the
   direction raw moves between A and B against the URDF axis) and the scale check `|raw_B − raw_A| · 2π/4096` vs
   `|q_B − q_A|` (within 2 degrees). Runtime mapping: `q_urdf = q_A + sign · (raw − raw_A) · 2π/4096`.
3. File: `autocart_so100/config/so100_calib.json` = the jig values plus a copy of the LeRobot range JSON, committed.
4. **FK check:** command a reach pose, measure the TCP with a ruler from the deck datum; expect **within 5 mm**. If not,
   redo step 2 before any scripted grasp.

### 6.3 LeRobot use and the stretch list

**Week 1:** LeRobot only for setup and calibration, in its own environment (`conda create -n lerobot python=3.12 &&
pip install 'lerobot[feetech]'`; lerobot 0.7.0 requires Python >= 3.12). Run it only with `so100_driver` stopped (one
serial owner) and the operator at the e-stop (LeRobot's loop does not handle power loss).

**Stretch (only after the baseline grasp works; each is optional and independent):**
* Leader-arm teleop (`lerobot-teleoperate`) **if the team owns the leader** (open issue 3).
* (Rev 3: the wrist camera is now fitted in the baseline, printed 38x38 cup on the fixed jaw; ACT recording can use it.)
* ACT: record about 50 episodes, train on gpu-4090, run as a `GRASP_POLICY` mission state with a port hand-over
  (`so100_owner:=ros|lerobot`).
* `FollowJointTrajectory` / `GripperCommand` action servers, MoveIt, the SO-100 in the MuJoCo model.

---

## 7. Bring-up additions

1. **Identify the servos (first, before any power decision):** with a current-limited bench supply at 7.0 V into the
   adapter (safe for both versions), scan IDs 1-6 at 1 Mbps; read model number, `Present_Voltage`, `Max_Voltage_Limit`,
   `Min_Voltage_Limit`, `Unloading_Condition`, `Protection_Current`, `Max_Torque_Limit` and the power-up torque state.
   This settles 12 V vs 7.4 V. Report to the team before wiring J12.
2. **Power:** meter F7 = 10 A, J12 polarity at the deck, **J12 ground < 0.1 Ω with USB unplugged**, tug-test both ground
   conductors at both ends. E-stop removes the arm bus in < 0.5 s (servo LEDs off).
3. **Test 1, e-stop during streaming:** stream a slow joint target, press the e-stop, release it, wait 10 s: **no servo
   moves before ARM**; after ARM, no snap (Goal = Present first).
4. **Test 2, USB pull:** unplug the adapter USB mid-motion: servos hold, the mission stops, the driver reconnects on
   re-plug without a jump.
5. **Sequencing rehearsal:** e-stop with the arm out over the low board; confirm ARM is refused until the arm is folded
   onto the rest by hand; then ARM, stage HOME, torque on.
6. **Drop test:** at 13.0 V, 0.35 kg at full allowed reach, e-stop. Note where the arm lands; pad that spot.
7. **Ladder B:** SO100_STOWED bands at the rest (0.30 / 1.20 V with the nut seated); 5 sill crossings with the arm
   seated at 30 % torque, lever never opens (no ELBOW data 2).
8. **Current:** clamp meter on J12 during a 0.35 kg hold (expect <= 3.5 A) and a deliberate 2-joint stall (expect about
   6 A, released within about 2 s).
9. **Calibration:** jig step and the 5 mm FK check (6.2).
10. **Surface charge:** right after a charge, confirm the driver waits with the "pack surface charge" hint and enables
    by itself once below 13.8 V.

---

## 8. BOM delta (Build18 list `sheet/parts.json`, $494.87 → **$452.97**)

### 8.1 REMOVE

| Item (parts.json) | Change | Δ |
|---|---|---|
| DFRobot SER0044 DSS-M15S (gripper + head pan), qty 2 × $15.90, https://www.digikey.com/en/products/result?keywords=SER0044 | **qty 2 → 1** (gripper gone, head pan stays) | **−$15.90** |
| Mini USB UVC camera board 38x38 (wrist camera), $35.00, https://www.amazon.com/Webcamera-Autofocus-Cameras-1920X1080-Compliant/dp/B07PMJY6Q4 | **Keep (rev 3, 2026-11-23): fitted on the SO-100 gripper.** Was: **Remove** (week-1 baseline has no wrist camera; it was "operator view only" in rev C3). Keep it only if the team commits to the IL stretch now (then −$0, total $487.97) | **−$35.00** |
| DFR1015 buck $5.30; GT2 belt kit, 2020 extrusion, V-wheel parts | **Keep** (head pan; the telescoping stage is unchanged, uncut 500 mm spine) | $0 |

**Team purchase (not Build18):** the third SER0044 for the elbow is no longer needed: return it if unopened (about
$15.90) or keep it as a head-pan spare. **Lab stock no longer needed:** 10-way 1.27 mm arm ribbon + IDC, W5190 elbow
extension + 3 spares, the gripper-board perfboard and headers, the 3 m USB-A extension.

### 8.2 ADD

| Item | Qty | Unit | Link | Note |
|---|---|---|---|---|
| USB-C to USB-C **USB 2.0 data** cable, 2 m (3 m only if the measured route needs it) | 1 | **$9** (est.) | https://www.amazon.com/s?k=usb-c+to+usb-c+2.0+data+cable+6ft | TB4 #2 → adapter. Team stock if available ($0) |
| ATC inline fuse holder (F7) + 10 A ATC fuse + 2 spares | 1 | $0 | lab stock / car-fuse assortment | Borrowed, like F2-F6 |
| 18 AWG silicone (second conductor per J12 leg, about 5 m), 470 µF/35 V capacitor, 26 AWG pair (about 3 m), lever microswitch (the ELBOW_STOWED one) | - | $0 | lab stock | |
| **Build18 delta** | | **−$15.90 − $35.00 + $9.00 = −$41.90** | | **New total $452.97** |

### 8.3 Conditional adds

| If | Add | Price | Total after |
|---|---|---|---|
| Day 0 shows 7.4 V servos and the team accepts the reduced item cap | Pololu D36V50F7 #4093, https://www.pololu.com/product/4093 | $24.95 | $477.92 |
| 12 V servos, `Max_Voltage_Limit` too low to wait out surface charge | Pololu D42V110F12 #5677, https://www.pololu.com/product/5677 | $69.95 | $522.92: team purchase, or keep the wait |
| Team wants USB isolation insurance | ADuM3160 USB isolator module (full speed), Amazon | about $15 | $467.97 |
| IL stretch started | wrist camera back ($35) + 4-port hub (Anker A7516, https://www.anker.com/products/a7516, about $10) | $45 | $497.97 (with 7.4 V buck: over the cap; cut per the parts.json cut list) |

---

## 9. Change requests (other owners; nothing edited here)

| # | Owner | Request |
|---|---|---|
| CR-E1 | elec | New branch **F7 10 A on BUS_SW → J12 "ARM 12V" (XT30) → adapter on the deck**; J12 cut from the DFR1015; 2x 18 AWG per leg, grounds terminated separately; 470 µF/35 V at the adapter. Re-run ERC C07 and the BUS_SW inrush with +470 µF behind 0.06 Ω; redo B5 |
| CR-E2 | elec | Delete PWM_GRIP (GPIO13), GRIP_FB (GPIO36), PWM_ELBOW (GPIO19), the gripper board, the 10-way arm ribbon, W5190 and the wrist camera (W8000). MAST-16 pins 5, 8, 9, 10, 12, 13, 14 → NC. pinmap.json: three spares |
| CR-E3 | elec | Ladder B: 4.7k + lever move to the deck rest (**SO100_STOWED**); pair through the stage loop; same bands |
| CR-E4 | elec | USB map: TB4 #2 = "ARM" (USB-C cable straight to the adapter). udev `autocart_so100` |
| CR-E5 | elec | Current budget section 3 replaced by 2.5 here. Charge rule text unchanged (J1 disconnected); add the surface-charge note |
| CR-FW1 | fw | HELLO features grip = 0, FEAT_ELBOW = 0; no PWM on GPIO13/19; ARM no longer commands the gripper. **ARM refusal detail 6 = SO100_STOWED open.** ELBOW fault data 1 never raised; data 2 (lever opened while driving) kept. `switch_bits` bit3 renamed SO100_STOWED. Base interlock unchanged ("no item held" moves to the mission) |
| CR-SW1 | sw | CONTRACT v1.3: joints `so100_shoulder_pan … so100_gripper` from `so100_driver`; remove `elbow_joint`, `gripper_joint`, `grip_*`. Topics/services of 6.1; `/so100/powered` |
| CR-SW2 | sw | Package `autocart_so100` (driver, `--fake`, `so100_calib.json` + jig tool, named poses, IK port). xacro `end_effector:=so100` with the fixed joint in 6.1. Driver rules of section 5 |
| CR-SIM1 | sim | Stretch: SO-100 in MuJoCo from `vendor/so100_sim`, driven by `so100_driver --fake` |
| CR-CAD1 | mechanics (B_final) | Replace robot_b's R10 / 24 mm loop slot with the stage loop of section 4 (R >= 25, about 310 mm, envelope x −100..+300, y −140..−120, z +40..+100); check against bracket, home switch, carriage |
| CR-CAD2 | mechanics (B_final) | **Deck rest + SO100_STOWED lever**; choose the rest pose q_A; re-run stow clearance and the lift sweep with the arm seated; supply q_A and q_B for the jig (6.2) |
| CR-CAD3 | mechanics (B_final) | Adapter 42x33 mm (M2.5 at 37x28, <= 18 mm tall) on the deck behind the SO-100 base (free area x −95..−34 at r = 0); add 0.07 kg at (−65 + r, −110, z_arm + 140) to `loads_b.py`; remove robot_b's 0.10 kg "buck + adapter (tray)"; `loads_b.py` header and configs still describe the old saddle station (spine 280, pan at 265 + r, base at +56) |
| CR-CAD4 | mechanics (B_final) | Torque SF at 11.0 V (unchanged, conservative). Resolve the SF < 3 at 0.35 kg (section 1) by item cap or grasp poses |
| CR-SHEET1 | sheet | SER0044 qty 2 → 1 (−$15.90); remove the wrist camera (−$35); add the USB-C 2.0 cable ($9); note the elbow SER0044 team purchase cancelled and F7 borrowed |

---

## 10. Summary

* **Power (12 V servos, if day 0 confirms):** the STS3215 bus runs directly from BUS_SW through **F7 10 A** on the
  re-assigned **J12 XT30**, doubled 18 AWG. Servos see 12.6-13.2 V typical, **11.6 V hold worst case** (mechanics uses
  11.0 V). Peak 9.6 A on the arm for <= 2 s, about 10.3 A battery side, inside the BMS 15 A / 5 s. The charge voltage
  never reaches the servos because the robot is charged with J1 disconnected; the driver waits out surface charge above
  13.8 V.
* **7.4 V servos:** the 7.4 V arm **cannot meet SF >= 3 at 0.35 kg** (1.91 N·m stall vs 2.33 N·m demand). Fallback:
  accept the `loads_b.py` item cap and pose envelope with a $24.95 D36V50F7 buck (BOM $477.92), or buy 12 V servos.
* **Servo voltage:** `TEAM_INPUT.md` says 12 V but the brief says unknown. **Please confirm with the team**; the day-0
  register read is step 1 either way.
* **Control:** adapter on the deck, one USB cable from TB4 #2; **rev 3: through the user-owned hub (port 1), wrist camera
  fitted on the SO-100 gripper (hub port 2, J18)**. ESP32 UART control rejected.
* **E-stop:** the arm goes limp. Driving only with the arm seated on a **printed deck rest** at 30 % torque, with
  **SO100_STOWED** in the firmware base interlock and **ARM refused until the arm is seated**, which also orders
  "re-stow before stage re-home".
* **Calibration:** LeRobot range + a jig step for the URDF zero, verified to 5 mm at the TCP.
* **Software week 1:** `so100_driver` (targets with ramp, named poses, close-until-current, powered flag, fake mode) and
  scripted IK. LeRobot for setup and calibration only; teleop, IL, action servers and MoveIt are stretch.
* **BOM:** −SER0044 (−$15.90), −wrist camera (−$35), +USB-C cable ($9) = **−$41.90 → $452.97**.

## 11. Open issues

1. **Servo voltage version (team to confirm)** and the EEPROM defaults (`Max_Voltage_Limit`, power-up torque state); the
   supply rating conflicts between sources (4-14 V vs 6-12.6 V).
2. **SF at 0.35 kg (governing, mechanics):** 12 V gives SF about 1.8 at robot_b's grasp poses (SF 3 only up to about
   0.12-0.14 kg); 7.4 V about 1.2. The electrical design carries a 0.35 kg hold, but the SF rule does not.
3. **Is a leader arm owned?** Needed only for the teleop / IL stretch.
4. Deck rest pose, lever and stage-loop envelope are not yet in CAD (CR-CAD1..3). Until the lever exists the base
   cannot drive.
5. robot_b's 16:48 snapshot reports the pick poses `feasible = False`; the torque table in section 1 is indicative.
6. CH343 VID:PID and serial assumed; confirm with `lsusb`.

### Sources (web, consulted 2026-11-22; nothing new saved to vendor/)

* SO-ARM100 README / SO100.md (vendor copy, `vendor/so_arm100_repo`): 12 V 30 kg·cm vs 7.4 V 16.5 kg·cm @ 6 V; Waveshare
  board in the BOM.
* LeRobot SO-100 docs: https://huggingface.co/docs/lerobot/so100 (setup-motors, calibrate, Waveshare jumpers on B).
* LeRobot source and PyPI: https://github.com/huggingface/lerobot, https://pypi.org/project/lerobot/ (0.7.0,
  requires-python >= 3.12; `so_follower.py` motor IDs 1-6, gripper limits; degree mapping about the range midpoint).
* Waveshare ST3215: https://www.waveshare.com/wiki/ST3215_Servo (6-12.6 V, 2.7 A locked rotor, 1 Mbps).
* Servodatabase STS3215: https://servodatabase.com/servo/feetech/sts3215 (4-14 V, 2-2.7 A stall).
* Waveshare Bus Servo Adapter (A): https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A) (42x33 mm, USB/UART modes).
* Pololu D36V50F7 https://www.pololu.com/product/4093, D42V110F12 https://www.pololu.com/product/5677.

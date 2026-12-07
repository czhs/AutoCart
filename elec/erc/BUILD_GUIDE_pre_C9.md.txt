# AutoCart electronics: build guide (rev C8)

> **Rev C8 (demo simplification):** no lift brake relays, no stow switch, no nut switch, no ladder B, no J15. The e-stop
> cuts the wheels, the head servo and the **stage** stepper only; the **lift** stepper and the **SO-100** stay powered and
> hold. So: **before you touch the lift driver or the lift motor plug, unplug J1** (the e-stop does not cut them). One
> TVS (1.5KE22A) sits across the lift driver VM/GND pins.

Plain-language companion to `electrical_design.md` (sections C8 and C7). Wire from `wiring_table.csv`; tick
`erc/ringout_checklist.md`. This page says what to build, in what order, how to check each part on its own, and how to
find and swap a part that fails.

## 1. The idea in one paragraph

One soldered main board carries the ESP32 and both stepper drivers in sockets. Everything else lands in a screw
terminal on it (motor phases, driver logic, power) or plugs in with a connector that cannot fall out or go in the wrong
way. Nothing on the robot is adjusted with a screwdriver: the
stepper currents are numbers in `sw/constants.yaml` that the ESP32 writes to the drivers and reads back every time
they power up. If a part dies, unplug it and plug in the spare; the firmware tells you which part and why.

## 2. How this avoids the three things that went wrong before

| Before | Now |
|---|---|
| **Breadboard contacts fell out of the bottom.** | There is no breadboard. The main board is soldered perfboard. The ESP32 and the two TMC2209s sit in soldered female headers (firm, and a swap takes seconds). The stepper phases (J4M, J14) and the DRV8871 logic wires land in screw terminals on the main board (same 5.08 mm family as the VM terminal) and are never unplugged; each motor unplugs at its own lead at the motor body. The other cables use the connectors in `wiring_table.csv`; after a connector passes its check, a dab of hot glue on the ones that shake (J2, J3, J4H). |
| **DRV8825 current (Vref pot) was impossible to tune.** | No pot is used. The TMC2209s run in UART mode: the ESP32 sets the current, the hold current, the microstepping and the motor mode from `sw/constants.yaml`, then reads the registers back. If anything does not match, the robot refuses to ARM and says which driver and why. To change a current: edit one number, run `python3 sw/tools/gen_constants.py`, flash. Leave the pots as shipped: once the UART setup has succeeded they do nothing. (Between motor power appearing and that setup, EN is tied to GND, so a driver drives its motor at the pot/default current: if a driver stays at code 1 with its motor plugged, press the e-stop rather than leave it.) |
| **ESP32s burned out "magically".** | Section 4 lists how ESP32s actually die in robots like this and what stops each one. Short version: the ESP32 is powered only from the laptop USB, no battery voltage can reach a logic pin through any plug, the few long cables have a resistor in series, and you meter the empty sockets before the ESP32 goes in. And a spare swaps in about 3 minutes including the flash (section 6). |

## 3. Build order (each module works on its own before it is joined)

Every step ends with a check you can do with what is already built. Do not start the next step until it passes.

| # | Build | Check (pass) |
|---|---|---|
| 1 | **Power tray:** battery lead + F1, J1, star ground, ONE relay (1N4007 on its coil), fuse holders F2-F7 (**F3 and F7 on the always-on BUS_AO terminal**, F2 and F4 on the relay bus BUS_SW), DFR1015 (set 5.0-5.2 V before anything is connected to it), e-stop loop J7. | Bench supply 12 V into J1: e-stop released = 1 relay click; pressed = BUS_SW off, BUS_AO (F3, F7) still live; GPIO35 sense wire 1.6-2.0 V released, < 0.2 V pressed (B2). |
| 2 | **Main board, sockets empty:** female headers for the ESP32 (2×19) and the two TMC2209s (2×8 each), two separate VM terminals (lift: F3 + 470 µF + the 1.5KE22A TVS soldered straight across the lift socket VM/GND pins, band to VM; stage: from F4 + 220 µF), the screw terminals (J4M lift phases, J14 arm phases, DRV-L and DRV-R logic: 3-way IN1 / IN2 / GND), the resistors from the wiring table (home ladder, GPIO35 divider, pan 1k + 10k/10k, STEP 10k ×2, encoder 6.8k ×4, UART 1k), the UART bus (GPIO19 → 1k → bus ← GPIO13; both PDN_UART pins on the bus), straps (lift MS1 + MS2 to GND, arm MS1 to 3V3 and MS2 to GND, EN to GND). Paint one stroke at the VM corner of each TMC socket. | Ring-out (B1). Then bench supply on, sockets still EMPTY: every ESP32 and TMC logic socket pin reads ≤ 3.3 V; battery voltage only on the VM pins: the lift VM always, the stage VM only with the e-stop released (B2). **This is the check that saves ESP32s.** |
| 3 | **ESP32 in, USB only** (J1 unplugged). | `python3 fw/tools/sil_smoke.py --bare --port /dev/autocart_esp32` PASS; DevKitC 5V pin ≥ 4.75 V (B3). |
| 4 | **TMC2209s in, ONE AT A TIME**, motors unplugged at the motor body, bench supply into J1 **at its 1 A limit**. **Supply OFF**: seat the lift driver only. **Look at the paint marks before you switch on** (a reversed carrier puts motor voltage on the 3V3 rail and nothing else catches it). Supply on, release the e-stop. Then supply off, seat the arm driver, check its marks, supply on. | Lift alone: "TMC2209 lift configured + verified" and "arm: no reply" (code 1, expected: the arm socket is empty). Both in: "lift ... verified" and "arm ... verified". A wrong address strap or UART pin is then isolated to one socket. Press the e-stop for 5 s, release: the arm driver goes quiet and verifies again, the lift driver keeps answering. Short/open the home switches: the ladder reads its four bands (B4). |
| 5 | **Battery** (e-stop pressed when plugging J1; the lift and the SO-100 are live at once), e-stop 5× with the SO-100 fitted. | No BMS cut-out; the arm driver re-verifies after every release (B5). |
| 6 | **Wheels**, one at a time on blocks: DRV8871 + motor + encoder (J2 / J3). Needs only the tray and the main board: no mast, no SO-100, and a missing or dead stepper driver does not block it. In `fw/tools/bench.py` type `arm base` (bench-only base ARM: lift, arm and SO-100 checks skipped, steppers never commanded, HOME refused; the ROS bridge never sends it). | Wheel turns forward on +, encoder counts up, held wheel ≈ 3 A then DRIVE_STALL (B6), then the floor tests (B7). |
| 7 | **Steppers, one at a time.** **J1 out**, plug the lift motor at the motor body (its phases are already landed in J4M), J1 in. Then the arm motor (J14; e-stop pressed is enough for it). | Lift runs at 0.8 A from the YAML (no pot); e-stop 30 s with the lift up: it holds and stays homed. Arm: spring scale on the belt clamp, stall at 6-10 N (if not: change `tmc.arm.run_a_rms` by 0.05 A, regenerate, flash) (B8). |
| 8 | **Head** (J6) and the **SO-100** (J12 power, J17 USB), then the full system. | B9-B14 in the checklist. |

## 4. How ESP32s die, and what stops it here

| How it dies | What stops it |
|---|---|
| Battery voltage reaches a pin through a crushed or wrong cable | No connector carries battery voltage and logic in a way that can meet: keyed / gendered plugs (ERC checks every swap). Every signal that leaves the tray already has a resistor at the tray end (pan 1k, pan feedback 10k, home ladder 10k, e-stop sense 100k). The wheel encoder wires share a cable with the motor power, so they got a 6.8k each: a chafed cable now pushes < 2 mA into the pin instead of 12 V. Clip the motor leads to the motor bracket so they cannot rub on the wheel. |
| 5 V on a pin | Encoders run on 3.3 V only. The drivers' logic (VIO) is the ESP32's own 3.3 V, so the UART can never be 5 V. **Never put the TMC2209s on an "A4988/DRV8825 expansion board"**: those feed the driver logic 5 V from their own regulator. |
| Two power sources fight (USB + VIN) | The ESP32 is powered only from the laptop USB. Nothing is connected to its 5V/VIN pin. |
| A meter probe slips | Measure logic with J1 unplugged (USB only) or on empty sockets. Battery-level terminals are on the far edge of the board from the ESP32. |
| A TMC2209 goes in backwards (motor voltage onto the 3.3 V rail) | Match the paint stroke on the carrier with the one on the socket. Step 2 checked the socket with nothing in it. |
| A stepper motor is unplugged while powered (kills the driver, sometimes more) | J4M and J14 are screw terminals that are never opened. Arm motor: press the e-stop before unplugging it at its body. **Lift motor: unplug J1** (rev C8: its driver is on the always-on bus). |
| The lift falls with the power off and its motor pumps the bus to ~100 V | One TVS (1.5KE22A) across the lift driver VM/GND clamps it at ~22 V and slows the drop to ~0.2 m/s (rev C8). |
| Relay / motor spikes | Diodes on every relay coil, capacitors on the motor supplies, the drivers handle their own motors. |
| Ground loop through the laptop | The laptop runs on its own battery and the ESP32 USB cable is the only wire joining it to the robot ground (the SO-100 USB goes through an isolator; lidar and cameras sit on printed parts). With one path there is no loop. On the bench, power the robot from its battery or a floating bench supply. |
| USB socket ripped off the board | The USB cable is clamped to the tray within 30 mm of the plug. |

## 5. Finding a failed part fast

Look at the order page / `fw/tools/bench.py` first: the firmware names most failures.

| You see | It means | Do |
|---|---|---|
| ARM refused, detail 8; FAULT **DRIVER** code 1 with "no reply, **NO ECHO** of our bytes" | The ESP32 side of the UART bus: GPIO19, the 1k, GPIO13 or the bus joint (no driver can be heard if our own bytes do not come back) | Press e-stop. Meter GPIO19 → 1k → bus → GPIO13 on the main board. Not the driver. |
| DRIVER code 1 with "no reply, echo OK, addr N **silent**" | The driver side: that carrier not seated / bent pin / wrong carrier pin used as PDN_UART, wrong address strap, no motor power (F3), or a dead chip | Press e-stop, re-seat it (paint marks together), release. Still code 1: swap in the spare TMC2209 (section 6). Both silent: VM missing (F3). **If code 1 persists with a motor plugged, press the e-stop; do not leave it** (EN is tied to GND, so until the UART setup succeeds the driver runs the motor at its pot/default current). |
| DRIVER code 2 (wrong chip or straps) | Not a TMC2209 in that socket, or MS1/MS2/SPREAD/EN strap wrong | Check the chip marking and the straps against the wiring table (W222, W233). |
| DRIVER code 3 or 4 (write lost / read-back mismatch) | Noisy or bad UART contact, or a bad chip | Re-seat; if it repeats, swap the driver. |
| DRIVER code 5 (driver reset) while running | Its motor supply dipped (loose VM screw, F3 contact, battery sag) | Tighten the VM bus screws; check F3. |
| DRIVER code 6 (over-temperature) or a pre-warning in the log | Driver too hot | Heatsink on? Air flow? Is the current in `sw/constants.yaml` what you meant? |
| DRIVER code 7 (short) | Motor wiring short or a dead motor coil | Press e-stop, unplug the motor, meter the coil pairs (1.2-1.8 Ω, no connection to the frame). |
| DRIVER code 9 (welded relay) | The stage driver still has power with the e-stop pressed | Unplug J1, swap the main relay for a spare from the 5-pack. |
| No HELLO from `/dev/autocart_esp32` | ESP32, USB cable, or udev | Try the spare USB cable first (most common). Then `lsusb`. Then swap the ESP32. |
| HELLO comes back but `reset_reason` keeps changing | It resets (brownout, cable), it is not dead | Shorter / better USB cable; check the 5V pin ≥ 4.75 V. |
| Wheel does not turn, encoder counts | DRV8871 or its fuse F2 | Meter F2; swap the DRV8871 (screws only, section 6). |
| Encoder counts stuck | Encoder plug J2/J3 or the encoder | Re-seat; swap the motor if its encoder is dead. |
| LADDER_FAULT | A home-switch wire or plug (J4H, J5) | Re-seat the plug; meter the switch. |

## 6. Swap procedures (spares on the tray)

Always first: **press the e-stop**; for the lift driver, the lift motor, the relay, a DRV8871 or a fuse: **unplug J1** (rev C8: the lift and the SO-100 stay powered in an e-stop). After every swap: plug / release, ARM, watch the log.

**ESP32 (about 3 minutes including the flash).**
1. Unplug the USB cable from the DevKitC.
2. Pull the DevKitC straight up out of its headers.
3. Push the spare in, USB facing the cable clamp (it only reaches one way).
4. Plug the USB cable. The ESP32 cable always goes in the laptop port marked ESP32: the udev rule keys
   `/dev/autocart_esp32` on that port only (not on the board's serial), so the spare appears with no edit.
5. Flash it: `cd fw && pio run -e esp32 -t upload` (about 30 s). Always: the spare may hold old currents from before
   the last change to `sw/constants.yaml`, and the flash makes it match. (The spare was flashed once on day 0 only to
   prove the board works.)
6. Run `python3 fw/tools/sil_smoke.py --bare --port /dev/autocart_esp32`, then the normal preflight. If
   `/dev/autocart_esp32` does not appear: the cable is in the wrong laptop port, or the cable is bad (try the spare).

**TMC2209 (2 minutes).** Lift driver: lower the lift to its bottom stop, then **J1 out** (its VM is always on; the
carriage drops when the driver is out). Arm driver: the e-stop is enough. Pull the driver, push in the
spare (paint marks together, heatsink on), J1 in / release the e-stop. The log must show "configured + verified". No pot, no
current setting: the firmware writes it.

**DRV8871 (5 minutes, screws only).** J1 out. Two VM screws and two motor screws on the DRV board, three logic screws
(IN1, IN2, GND) on the main-board terminal DRV-L / DRV-R. The spare carries its 3-wire logic tail and its ILIM 75 kΩ
already soldered (meter 21.4 kΩ), so nothing is soldered during the swap.

**Relay (5 minutes).** J1 out. Pull the relay from its socket, push in a spare from the 5-pack (4 spares: rev C8 uses one).

**Fuse.** Find it with the meter, replace it with the same rating (section 2 of the design). A fuse that blows again
points at the wiring on that branch, not at the fuse.

## 7. What is deliberately NOT on the robot

No breadboard. No Vref adjustment. No Dupont on the stepper phases or the DRV8871 logic. No status LEDs (the order page shows battery voltage, e-stop and driver state, and
the firmware catches a welded relay). No pull-down resistors where the driver or servo already holds its input. No
5 V encoder option. No elbow module or its harness. No lift brake relays, no stow or nut-separation switch, no ladder B (rev C8). No USB isolator on the ESP32 link (one ground path, and an isolator
would have to power the ESP32 through its small supply). Fewer parts is fewer things to fail.

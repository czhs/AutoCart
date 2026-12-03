# AutoCart ESP32 firmware (PROTO 1.3, current state 2026-11-22)

ESP32-DevKitC V4 (WROOM-32, no PSRAM), PlatformIO `espressif32@6.9.0` (arduino-esp32 2.0.17). Pins: `elec/pinmap.json`
rev C7. Protocol: `include/autocart_protocol.h` (PROTO 1.3 = `sw/CONTRACT.md` 1.2 + the 1.3 change request below).
Limits and speeds come from `lib/core/src/params_gen.h`, generated from `sw/constants.yaml` (never edit it here).
Older notes (rev 3, rev C3 / PROTO 1.2, first 1.3 pass) are in `docs/HISTORY.md` and are **not** current.

**Nothing has run on a real board yet.** All results below are unit tests and SIL against an ideal plant.

## Stepper drivers over UART (elec rev C7, 2026-11-23)

Both TMC2209 sit on one single-wire UART (GPIO19 TX via 1k, GPIO13 RX; lift address 0, arm address 1).
`lib/core/src/tmc2209.*` (`tmc::Bus`, non-blocking, ticked every 1 ms by `Robot`) writes run / hold current,
1/8 microstepping and the chopper mode from `params_gen.h` (`sw/constants.yaml` `tmc:`) **whenever VM appears** (boot and
every e-stop release: a TMC2209 forgets its registers with VM), then verifies: IOIN (chip + straps), IFCNT +7 (the
write-only IHOLD_IRUN arrived), GCONF / CHOPCONF / PWMCONF read-back, GSTAT clean. Until both verify, ARM is refused
with **detail 8 (ARMR_DRIVER)**. While running, GSTAT + DRV_STATUS are polled (each driver every 100 ms): over-temp,
short, charge-pump UV, a driver reset or no reply raise **FAULT bit 15 DRIVER** (data = code, axis = lift / arm),
latching while ARMED. A driver still answering > 3 s into an e-stop means VM is still on: **welded main relay**
(DRIVER code 9). Tests: `test/test_tmc` (protocol, configure / verify, every failure code) and three `test_robot` cases.
Last-resort build without UART (drivers on Vref pots): `pio run -e esp32_tmc_standalone`.
On this hardware GPIO13 / GPIO19 carry no servo PWM and GPIO36 reads 0 mV (elbow module dropped): the elbow code paths
below remain for the simulation tests only and can never ARM on the robot (module check, detail 7).

## The end-effector switch (CONFIG 26)

The end effector is a swappable module on the stage carrier. Both modules share the stage, lift, cables and connector.
One setting selects it: `END_EFFECTOR = "so100" | "elbow"` in sw, sent by the bridge as **CONFIG 26** (`0` = SO-100,
the team default; `1` = elbow + forearm + SER0044 gripper, REV5.1 fallback).

- **Required.** config_ok needs CONFIG 26 (plus 1-19, or 1-14 + 19 for the SO-100). A bridge that never sends it
  (PROTO 1.2) gets every ARM refused with detail 2 (CONFIG). It never runs a silently wrong module.
- **Checked against the hardware at ARM.** GPIO36 (gripper feedback) has a 10k/10k divider at the pin, so it reads
  about 0 mV with no SER0044 plugged in. If "SER0044 present" (>= 150 mV) disagrees with CONFIG 26, ARM is refused with
  **detail 7 (ARMR_MODULE)** and a LOG ERROR. This covers both directions, including the dangerous one: SO-100 mounted
  with `elbow` selected, which would drop FW2 and R9. STATE `grip_fb_mV` is the raw reading in both modules.
- Accepted only while not ARMED or HOMING, and not while the elbow gripper holds an item. A change re-sends HELLO.

| | SO-100 (default) | elbow module (fallback) |
|---|---|---|
| HELLO features | 0x04 (pan servo only) | 0x07 (as PROTO 1.2) |
| GPIO13 PWM_GRIP / GPIO19 PWM_ELBOW | LOW, never pulsed; CMD grip / elbow bits ignored | as 1.2 |
| STATE `grip_gap`, `elbow_pos`, `grip_flags` | NaN, NaN, 0; no J_GRIP / J_ELBOW in homed / moving masks | as 1.2 |
| config_ok | keys 1-14, 19, 26 | keys 1-19, 26 |
| `switch_bits` bit3 (ladder B, 4.7k slot) | always 0 (rev C8: no lever, no ladder B; GPIO14 spare, not read) | ELBOW_STOWED |
| ARM / HOME refused, detail 6 | never (rev C8: "seated" is the so100 driver's encoder flag; the mission checks it before HOME) | ARM only: elbow angle unknown and ELBOW_STOWED open |
| Base motion | not gated by the firmware (rev C8: the bridge zeroes the wheels unless `/so100/status` says stowed) | elbow stowed + switch closed + gripper empty |
| Lever opens while the base moves | n/a (rev C8) | F_ELBOW data 2 after 200 ms |
| **FW2: lift vs stage** | the lift moves (either way) only with the stage homed at r <= 0.150 m and not running out past it; while the lift moves, the stage target is clamped to r <= 0.150 | no such rule |
| **R9** | an upward lift move needs CMD flag `TCP_CLEAR` (0x04), which the bridge sets while the arm is seated (rev C8); dropping it mid-move stops the lift | n/a |
| Lift HOME | always homes the stage first (ends at r 0) | arm then lift |

Notes:
- FW2 and R9 holds are non-latching and only LOGged (`lift held: ...`, every 2 s). **Mission rule:** set the final lift
  height (including per-shelf sag offsets) before the stage passes r 150; a later change is held until it retracts.
- The verified chains (`cad/so100/B_final/paths_b.py`) move the lift up only stowed at r 150 (or lower it), so the
  bridge's "TCP_CLEAR while seated" (`autocart_hw_bridge/so100_gate.py`, rev C8) covers every up-move they make.
- `SO100_LIFT_R_MAX` (0.150) is still hand-kept in `params.h` until `LIFT_ONLY_AT_R_MAX` lands in `sw/constants.yaml`.

## Lift screw (2026-11-23): TR8x8 default, TR8x2 fallback

`lift_screw: tr8x8 | tr8x2` in `sw/constants.yaml` is the one switch (spec.py "LIFT SCREW -> TR8x8"). It generates
`G::LIFT_STEPS_PER_M` (200000 / 800000), `LIFT_VMAX_DEFAULT` (0.048 / 0.012), `LIFT_VMAX_CAP` (0.050 / 0.015),
`LIFT_ACCEL` (0.10 / 0.05), `LIFT_HOME_FAST` (0.024 / 0.012) and `LIFT_SELF_LOCKING` (false / true). Switch it,
regenerate, re-flash, restart the bridge (CONFIG 4 / 19 follow), and fit the matching screw.

- **E-stop rule (elec rev C8).** The lift TMC2209 VM is on the always-on bus (F3 on BUS_AO): an e-stop does not unpower
  it, the driver holds at full current and a stationary lift **stays homed** (either screw). Only a lift that stepped
  within `ESTOP_LIFT_UNHOME_MS` (300 ms) is un-homed (stopped dead, a step may slip). The firmware tracks the lift
  driver's VM separately from the stage driver's (`tmc_lift_vm_` vs `tmc_vm_`): it is polled through the e-stop and a
  lift driver that stops answering (power loss: J1 out, F3 blown) or reports a reset / fault un-homes the lift; it is
  re-configured when the relay closes again. The welded-relay probe (F_DRIVER 9) asks the **stage** driver only.
- **Bring-up:** check one screw turn = 8 mm (`jog lift 0.308` from 0.300 must move 8 mm, 1600 steps). A TR8x2 fitted
  with the TR8x8 build moves 1/4 of the commanded distance; the first HOME LOG line shows it.
- **No nut-separation switch (rev C8):** lowering onto something relies on homing + soft limits + stall / timeout; the
  5 mm lost motion limits the first contact to the carriage weight. F_NUT_SEPARATED is never raised; OVERRIDE = BAD_ARG.

## Bench bring-up

1. Bare DevKitC: `python3 tools/sil_smoke.py --port /dev/ttyUSB0 --bare` (HELLO, 50 Hz STATE, config_ok, no
   overruns, no CRC errors, ARM refused for VSW_LOW, heartbeat). Opening the port must not reset the board.
2. Interactive: `python3 tools/bench.py --port /dev/ttyUSB0` (sends CONFIG 1-26; `end_effector: 1` in the yaml for the
   elbow module). Watch `tick max` (DEBUG, 1 Hz) and `overruns`.
3. Ring-out: home ladder (4 states; rev C8: no ladder B). `grip_fb_mV` must read about 0 with
   no SER0044 and 500-1300 mV with the gripper plugged in (the module check depends on it). `vsw_mV` against a meter;
   scope VSW against TMC EN on an e-stop press.
4. One axis at a time: polarity (`WHEEL_*_DIR`, `ENC_*_SIGN` in `params.h`; `LIFT_DIR_HIGH_UP`, `ARM_DIR_HIGH_OUT`
   in `main.cpp`), stage, lift, servos (CONFIG 15-18 under grip load, 20-23 pan), then wheels on blocks.
5. Contract test 4b: `pio run -e esp32_hangtest -t upload`, ACTION 0xF0 arg 0x5A while DISARMED: all outputs LOW and a
   restart within 200 ms. Re-flash `esp32` afterwards.
6. Module swap acceptance (each module): ARM refused with detail 7 when CONFIG 26 is wrong, then ARM with it right.

## Commands

```bash
pio run -e esp32 [-t upload]          # robot firmware
pio test -e native                    # unit tests (test_link + test_robot)
pio run -e sil                        # SIL program -> .pio/build/sil/program (pio test never overwrites it)
.pio/build/sil/program --port /tmp/autocart_esp32_fw_sil --speed 4 --module so100 --ctl-udp 47187 &
python3 tools/sil_smoke.py --port /tmp/autocart_esp32_fw_sil --speed 4 --end-effector so100 --ctl-udp 47187
python3 tools/gen_vectors.py          # regenerate protocol/test_vectors.json + test/test_link/vectors.h
```

SIL options: `--module so100|elbow` is the module the plant carries (default so100). `--ctl-udp PORT` takes 6-byte
`CtlPkt` side commands (`<IBB`, magic 0x31434341, op, value): op 3 = e-stop, op 4 = power loss (the lift driver loses
VM too). Ops 1 / 2 (SO100_STOWED, LIFT_NUT_SEATED) are accepted and ignored since rev C8. `--plant-udp`
hands wheels and IMU to an external plant (MuJoCo twin; `ActPkt` / `SensPkt` in `src/native/sil_main.cpp`,
`tools/sil_plant_example.py`). Point the bridge at the SIL with `port:=/tmp/autocart_esp32_fw_sil`.

## Results (gpu-4090, 2026-11-22, logs in `out/so100_review/`)

| Check | Result |
|---|---|
| `pio run -e esp32` | SUCCESS, 0 warnings, flash 400 169 B (30.5 %), RAM 12.2 % |
| `pio run -e esp32_hangtest` / `pio run -e sil` | SUCCESS / SUCCESS |
| `pio test -e native` | **58 / 58**: test_link 9, test_robot 49 (elbow suite runs with `end_effector = elbow`; SO-100, switch, module check and lever blip tests) |
| TR8x8 lift (2026-11-23, Mac) | `pio test -e native` **59 / 59** (test_robot 50: new `test_estop_unhomes_non_self_locking_lift`; R9 / tilt / nut tests made speed-independent); with `lift_screw: tr8x2` 58 / 58 + 1 ignored; `pio run -e esp32` SUCCESS (flash 30.5 %); `sil_smoke` so100 20 / 20, elbow 16 / 16 |
| `sil_smoke.py --speed 4 --ctl-udp`, `--module/--end-effector so100` | **20 / 20 PASS** (adds wrong-module ARM detail 7, lever open ARM detail 6, CONFIG 26 refused while ARMED, base blocked and R9 lift hold with the arm unseated) |
| same, `elbow` | **16 / 16 PASS** (adds wrong-module ARM detail 7) |

## Layout and run time

```
include/autocart_protocol.h   packed structs, enums, bit names (PROTO 1.3)
lib/link/                     COBS, CRC-16/CCITT-FALSE, frame encoder, stream decoder
lib/core/                     hal.h, params.h (+ generated params_gen.h), util.h, robot.{h,cpp} (all logic)
lib/simhal/                   SimHal plant (steppers, switches, ladders, wheels, servos, module fitted, IMU, RTC)
src/esp32/main.cpp            Esp32Hal + FreeRTOS tasks;  src/native/sil_main.cpp  SIL runner
test/test_link, test/test_robot   Unity tests;  tools/  gen_vectors, sil_smoke, bench, sil_plant_example
```

ESP32 tasks: `control` (core 1, 1 kHz: link, VSW e-stop and both ladders every 1 ms; IMU, wheels, steppers, homing,
servos, faults every 5 ms; STATE every 20 ms) and `guard` (core 0, 100 Hz: if `control` has not ticked for 200 ms,
all outputs LOW and restart). No I2C sensors are fitted (cliff, gripper ToF and thermal were removed).

## Behaviour that is the same for both modules

- Modes: BOOT -> DISARMED. ARM needs DISARMED, config_ok, no latched fault, VSW > 11.0 V for 20 ms, the stow rule
  above and the module check. VSW < 10.0 V for 3 samples -> ESTOP from any mode. A latched fault while ARMED / HOMING ->
  FAULT; CLEAR_FAULT -> DISARMED once the cause is gone. After every ARM each joint and the drive are gated until the
  bridge shows a mask-0 / zero-speed CMD.
- Steppers: homing arm (stage) first, then lift; e-stop un-homes the stage; a stationary lift stays homed (rev C8, see
  "Lift screw" below); RTC lift
  retention across warm resets. Ladder out of range for 100 ms = LADDER_FAULT (latching).
- Heartbeat loss (`heartbeat_timeout_ms`, default 250): wheels ramp to 0 at 40 rad/s^2, steppers hold, mode unchanged.
- Base: wheel PI + feed-forward, clamp 8 rad/s, 0.10 m/s outside the travel pose, 0.20 m/s with the lift raised, no
  drive with the lift > 0.45 m and reach > 0.05 m, brake only below 0.10 m/s. Tilt: 2 deg (vs the ARM baseline)
  outside the travel pose freezes the drive and raise/extend moves; 8 deg in the travel pose stops the drive.
- Rev C8: no LIFT_NUT_SEATED switch (lowering is never refused for it).

## Open issues

- Not run on hardware; ADC load per tick and real servo feedback are unmeasured.
- Recovery: after a FAULT, DISARM or watchdog reset with the SO-100 off its rest, ARM is refused until the arm is
  seated. This needs the so100_driver to hold torque through DISARMED / FAULT and allow one slow stow-only move while
  not ARMED (change request); otherwise a person folds the arm by hand.
- `arm_accel` (CONFIG 5) and the stage current are shared by both modules. Run the BT-2b belt drag gate with the SO-100
  mounted; if the accel must drop, keep a per-module value in `bridge.yaml`.
- Open-loop steppers: lost steps are not detected apart from UNEXPECTED_SWITCH; the bridge re-homes routinely.

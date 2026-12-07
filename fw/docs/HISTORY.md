# AutoCart firmware: history (moved out of README.md on 2026-11-22)

Superseded notes from rev 3, rev C3 / PROTO 1.2 and the first PROTO 1.3 pass, kept verbatim for traceability.
**Not current**: where this file disagrees with README.md, README.md wins (e.g. HELLO 1.1 / features 0x06 / arm_max 0.304, tilt 4 deg, cliff and ToF tasks).

**2026-12-05, elec rev C10 (firmware):** head pan moved to an STS3215 on the laptop (pan PWM / feedback, slew, stall rule,
`SV_PAN`, `ADC_PAN_FB`, `G::PAN_*` removed; GPIO16 / GPIO34 spare; HELLO `FEAT_PAN_EXTERNAL` 0x20). Battery sense back on
GPIO35 (`ADC_VBAT`): `vsw_mV`, BATTERY_WARN / LOW (only from a valid reading), duty cap 12 / V. 74 native tests.

**2026-12-05, elec rev C9 (firmware):** hardware e-stop deleted (relay, button, F5, GPIO35 divider). Removed: VSW
sampling / thresholds / divider, the optional digital e-stop sense (`Hal::estopSense`), every entry into MODE_ESTOP,
battery mean + BATTERY_WARN / BATTERY_LOW, the welded-relay probe (`EV_WELD`, F_DRIVER 9, `Bus::weld()`), the "e-stop while
stepping" lift un-home rule. `tmc::Bus::tick(hal, now[, vm_lift, vm_arm])`: the robot assumes VM; a silent driver is
code 1 (retried every 2 s) and un-homes its axis. Drive cap 12 / 14.0 V (`DRIVE_V_ASSUMED_MV`). 73 native tests.

**2026-11-23, elec rev C8 (firmware):** lift brake, SO100_STOWED lever, nut-separation switch and ladder B deleted in
hardware. Firmware: per-driver VM in `tmc::Bus::tick(hal, now, vm_lift, vm_arm, surely_off)` (lift on the always-on bus,
stage on the relay bus); weld probe = stage driver only; a stationary lift stays homed through an e-stop, un-homed on a
lift driver loss (no reply / reset / fault) or an e-stop while stepping; SO-100 ARM / HOME / base no longer gated by a
switch (R9 = CMD TCP_CLEAR only, set by the bridge from the encoder-based `stowed`); nut logic, OVERRIDE, stow-lever
blips and `NUT_DEBOUNCE_MS` removed; ladder B read only in the legacy elbow mode; module check before the elbow check in
`armRefusal`. 77 native tests (1 removed, 6 rewritten), all 5 envs build, SIL smoke 18/18.


The firmware runs on an ESP32-DevKitC V4 (WROOM-32, no PSRAM). It uses PlatformIO `espressif32@6.9.0`, which ships arduino-esp32 2.0.17 (IDF 4.4.7).

### Current state (rev SO-100 module switch, PROTO 1.3, 2026-11-22) - read this first

The end effector is a **swappable module** on the stage carrier. One switch selects it: **CONFIG 26 `end_effector`**
(`0` = SO-100, **the default**; `1` = elbow + forearm + SER0044 gripper, REV5.1 fallback). The bridge sends it from the
same `END_EFFECTOR = "so100" | "elbow"` setting the rest of the software uses. It is accepted only while not ARMED or
HOMING (and not while the elbow gripper is holding); a change re-sends HELLO. Without it the firmware runs the SO-100.

| | SO-100 (default) | elbow module (fallback) |
|---|---|---|
| HELLO features | 0x04 (pan servo only) | 0x07, exactly as PROTO 1.2 |
| GPIO13 (PWM_GRIP) / GPIO19 (PWM_ELBOW) | LOW, never pulsed; CMD grip / elbow bits ignored | as before |
| STATE `grip_gap`, `elbow_pos`, `grip_fb_mV`, `grip_flags` | NaN, NaN, 0, 0; no J_GRIP / J_ELBOW in homed/moving masks | as before |
| config_ok | keys 1-14 + 19 (15-18 gripper keys not needed) | keys 1-19 |
| `switch_bits` bit3 | **SO100_STOWED** (lever in the deck rest, ladder B slot, same bands and debounce) | ELBOW_STOWED |
| ARM | refused, detail 6, while SO100_STOWED is open | refused, detail 6, while the elbow angle is unknown and ELBOW_STOWED open |
| HOME | refused, detail 6, while SO100_STOWED is open; a lift home always homes the stage first (ends at r 0) | arm then lift, as before |
| Base motion | only with SO100_STOWED closed ("arm seated"); lever opening while the base moves = F_ELBOW data 2 (latching) | elbow stowed + switch + gripper empty, as before |
| **Lift vs stage (FW2)** | **the lift moves (either way) only with the stage homed at r <= 0.150 m** and not running out past it; while the lift moves the stage target is clamped to r <= 0.150 (it waits there) | no such rule (as before) |
| **R9 (FW2)** | **an UPWARD lift move needs SO100_STOWED closed or CMD flag `TCP_CLEAR` (0x04)**, set by the bridge from SO-100 FK when the TCP is outside every shelf bay; dropping both mid-move stops the lift | n/a |

Notes:
- The verified chains (`cad/so100/B_final/paths_b.py`) move the lift only stowed at r 150 (IN2) or lowering (L3), so
  they run with an unchanged bridge; `TCP_CLEAR` is only needed to raise the lift with the arm off its rest (teleop).
- The R9 "10 mm lift-off after a grasp" is an SO-100 Cartesian move (chain L1) at r 339, never the lift, so the
  firmware needs no exception for it. Lift interlock holds are LOGged (`lift held: ...`, rate-limited), no fault bit.
- New constants in `params.h` (`SO100_LIFT_R_MAX` 0.150) belong in `sw/constants.yaml` (change request).

| Check (gpu-4090, 2026-11-22) | Result |
|---|---|
| `pio run -e esp32` | SUCCESS, 0 warnings, flash 399 721 B (30.5 %), RAM 12.2 % |
| `pio run -e esp32_hangtest` / `pio run -e sil` | SUCCESS / SUCCESS |
| `pio test -e native` | **56 / 56** (49 previous, now run with `end_effector = elbow`, + 7 SO-100 / switch tests) |
| `tools/sil_smoke.py --speed 4 --end-effector so100` and `... elbow` | **15 / 15 PASS** each |

Logs: `out/so100/`. **Nothing has run on a real board yet.**

### Rev C3, PROTO 1.2 (2026-11-22) - history; still exact for the elbow module

It implements `sw/CONTRACT.md` §1 + §9 (PROTO 1.2) and the pins in `elec/pinmap.json` **rev C3** (GPIO0/2/12 empty):
- 2 wheels: DRV8871 (ILIM 2.99 A) and PCNT encoders; DRIVE_STALL 0.5 s, DRIVE_OVERLOAD 1 s, brake only below 0.10 m/s.
- 2 steppers (lift Tr8x2, arm GT2): TMC2209, FastAccelStepper on RMT; lift position kept through an e-stop.
- 3 SER0044: gripper (feedback), head pan (feedback), **elbow** (GPIO19, no feedback; CONFIG 24/25 pulses, defaults
  855 / 2145 us = 3 deg inside both stops). The elbow swings only with the arm retracted and the lift >= 0.45 m; the
  base moves only with the elbow stowed (ELBOW_STOWED closed) and the gripper empty.
- Ladder A (GPIO39): lift + arm home. Ladder B (GPIO14): LIFT_NUT_SEATED (25 ms) + ELBOW_STOWED (50 ms closing,
  **200 ms opening**, so a lever bounce on the elevator sill never latches F_ELBOW or stops the base).
- VSW e-stop sense at relay coil 86 (GPIO35). After an e-stop the elbow angle is unknown: ARM is refused (detail 6)
  until the forearm is swung to the stow by hand.
- BNO085 in UART-RVC mode. **No I2C sensors** (gripper ToF, cliff ToF and thermal removed).

| Check (gpu-4090, 2026-11-22) | Result |
|---|---|
| `pio run -e esp32` | SUCCESS, flash 398 033 B (30.4 %), RAM 12.2 % |
| `pio run -e esp32_hangtest` | SUCCESS |
| `pio test -e native` | **49 / 49** (test_link + test_robot, incl. elbow, ladder B, bounce, brake rule) |
| `pio run -e sil` + `tools/sil_smoke.py --speed 4` | SUCCESS, **14 / 14 PASS** |

Logs: `out/review5/`. **The SIL program has its own env:** `pio run -e sil` -> `.pio/build/sil/program`.
`pio test -e native` overwrites `.pio/build/native/program`, never the SIL one, so unit tests no longer break the
bridge-vs-firmware launch test.

Bench bring-up: `elec/erc/ringout_checklist.md` (steps B1-B13, ~2 h). Tools: `tools/sil_smoke.py --bare` (B3) and
`tools/bench.py` (PROTO 1.2: `elbow <rad>`, `set elbow_us_180 <us>` for the feeler calibration, `hang` for B11,
ladder B and elbow shown in the status line). **Nothing has run on a real board yet.**

### Results (rev 3, after the guide review; run on gpu-4090, 2026-11-21)

| Check | Result |
|---|---|
| `pio run -e esp32` | **SUCCESS**, 0 warnings with `-Wall` |
| Flash (app) | **432 677 B of 1 310 720 B (33.0 %)**: .flash.text 196 159 B, .flash.rodata 155 216 B, .iram0.text 63 047 B |
| Static RAM | **29 980 B of 327 680 B (9.1 %)**: .dram0.data 17 228 B, .dram0.bss 12 752 B. Task stacks are allocated at run time: control 8 KB, i2c_b 8 KB, i2c_a 4 KB, guard 2 KB. |
| RTC no-init | 40 B (the retained lift position) |
| `pio run -e esp32_hangtest` (bench-only build) | **SUCCESS**, 432 745 B flash |
| `pio test -e native` | **39 / 39 passed**: test_link 9/9, test_robot 30/30 (1.3 s). 7 new tests cover the review fixes. |
| `pio run -e native` (SIL program) | **SUCCESS** |
| SIL end-to-end (`tools/sil_smoke.py --speed 4`) | **14/14 PASS**: HELLO, CONFIG to config_ok, ARM, HOME (arm then lift), lift 0.400 / arm 0.100 / pan 0.500 / grip 0.030 tracked, wheels forward, heartbeat loss sets HEARTBEAT, DISARM, 0 rx CRC errors |
| `tools/bench.py` against the SIL pty | config, arm, home arm, jog arm 0.05, stop, disarm: works (`out/rev3/bench_sil.log`) |

Logs are in `out/rev3/` (`build_esp32.log`, `build_esp32_hangtest.log`, `size_esp32.txt`, `test_native.log`, `sil_smoke_plant.log`, `bench_sil.log`). The rev 2 logs are still in `out/`.

**Nothing has run on a real board yet.** The tests show that the logic matches the contract against an ideal simulated plant. They say nothing about ADC noise, bus capacitance, real servo feedback or stepper torque. **Feature freeze:** add nothing more until contract tests 3-12 pass on the robot. The remaining time goes to bench bring-up (below).

### Bench bring-up (do this first)

Flash a spare DevKitC the same day, so a dead board costs minutes, not the day.

1. **Bare DevKitC, nothing connected:** `python3 tools/sil_smoke.py --port /dev/ttyUSB0 --bare`. This checks HELLO, STATE at 50 Hz, config_ok, 0 overruns, 0 CRC errors, ARM refused for VSW_LOW, and HEARTBEAT semantics. pyserial opens the port with DTR and RTS deasserted, so opening it must not reset the board; `reset_reason` in HELLO shows if it did (CONTRACT 1.7).
2. **Interactive:** `python3 tools/bench.py --port /dev/ttyUSB0`. It prints STATE at 5 Hz: mode, faults, `ladder_mV`, `vsw_mV`, gripper feedback mV, pan, encoders, overruns. It sends CONFIG 1-23 from defaults or a `name: value` yaml (`config bridge.yaml`) and offers `arm`, `home`, `jog`, `pan`, `grip`, `drive`, `stop`, `clear`. It streams the 50 Hz heartbeat itself. Firmware LOGs `tick max N us` at DEBUG once a second: the measured control-tick time (the review's ADC-load concern). Report the max seen.
3. **Perfboard passives:** with the ladder fitted, press each switch combination and read `ladder_mV` for the 4 states. Read `vsw_mV` against a multimeter. **Day 0: scope VSW against TMC EN on an e-stop press** to get the real decay time (the review estimates 50 ms or more).
4. **One axis at a time:** polarity check (below), then the arm, then the lift, then the servos (calibrate CONFIG 15-18 and 20-23 **with the gripper under grip load**), then the wheels on blocks.
5. **Contract test 4b (hung control task):** flash `pio run -e esp32_hangtest -t upload`, then send ACTION `0xF0` with arg `0x5A` while DISARMED. The guard must drive every output LOW and restart within 200 ms (HELLO `reset_reason` 3). Re-flash the normal `esp32` build afterwards.

What the tests cover (CONTRACT section 6):
- **Link layer:**
  - CRC check value 0x29B1.
  - Every struct size.
  - COBS edge cases, including a 254-byte raw block.
  - All 12 frame vectors from an independent Python reference (`tools/gen_vectors.py`), byte for byte.
  - Resync after ROM boot text.
  - Rejection of wrong-length, unknown-type and oversize frames.
  - Fuzz: **100 000 frames corrupted with 1-3 bit flips plus 2 MB of random bytes, 0 accepted** (contract test 2).
  - RVC parser and ladder bands and debounce, including ±90 mV of ADC error.
- **Robot logic:**
  - Boot sends HELLO and STATE at 50 Hz.
  - ARM is refused until CONFIG 1-19 has arrived.
  - CONFIG ACK codes.
  - E-stop: the lift stays homed, the arm is un-homed, and a fresh ARM is needed.
  - A single noisy VSW sample is ignored.
  - Homing, also when an axis starts on its switch.
  - Joint tracking, soft limits and SOFT_LIMIT.
  - Heartbeat loss stops the wheels and steppers and the mode stays ARMED (contract test 4a).
  - Wheel PI speed and encoder sign.
  - 0.10 m/s cap outside the travel pose.
  - Cliff: 3-sample block, override clamp, CLIFF_STALE (contract test 8).
  - DRIVE_STALL latches, then CLEAR_FAULT.
  - UNEXPECTED_SWITCH un-homes only that axis and clears on re-home.
  - HOMING_TIMEOUT.
  - LADDER_FAULT after 100 ms; CLEAR_FAULT is refused while the cause remains.
  - Gripper contact: contact plus 3 mm squeeze, then release.
  - Pan slew limit, clamp and stall rule.
  - Tilt interlock.
  - RTC lift retention: warm reset yes, power-on no.
  - REBOOT guard.
  - Sensor health and TOF at 15 Hz.
  - Link garbage.

### Commands

```bash
## on gpu-4090 (or any machine with PlatformIO)
pio run -e esp32                     # robot firmware
pio run -e esp32 -t upload           # flash (BOOT + EN by hand if the auto-reset path was cut, CONTRACT 1.7)
pio test -e native                   # unit tests
python3 tools/gen_vectors.py         # regenerate protocol/test_vectors.json + test/test_link/vectors.h
pio run -e native && .pio/build/native/program --port /tmp/autocart_esp32_fw_sil [--speed 4] [--plant-udp 47000]
python3 tools/sil_smoke.py [--speed 4]     # end-to-end check against the running SIL program
```

To run `autocart_bridge` against the real firmware logic instead of the Python emulator, use `port:=/tmp/autocart_esp32_fw_sil`.

`--plant-udp` hands the wheels, IMU, cliff sensor and ToF to an external plant. That plant is the MuJoCo twin; `tools/sil_plant_example.py` is the template, and `src/native/sil_main.cpp` holds the packet structs. The firmware sends `ActPkt` at 200 Hz: wheel duty, physical lift, arm, gripper and pan positions, and mode. The plant answers with `SensPkt`: wheel angles, yaw/pitch/roll, cliff mm, 8x8 ToF.

### Layout

```
include/autocart_protocol.h   packed structs + static_assert sizes (CONTRACT 1.2), enums, bit names
lib/link/                     COBS, CRC-16/CCITT-FALSE, frame encoder, stream decoder (no Arduino dependency)
lib/core/                     hal.h (the hardware abstraction), params.h (constants + CONFIG table),
                              util.h (RVC parser, ladder decoder, debouncer), robot.{h,cpp} (all logic)
lib/simhal/                   SimHal: kinematic plant (steppers with hard stops, switches, ladder, wheels,
                              servos with an object/obstacle, IMU RVC bytes, cliff, ToF, RTC memory)
src/esp32/main.cpp            Esp32Hal (LEDC, PCNT, FastAccelStepper RMT, ADC, UART2, Wire/Wire1 sensor tasks,
                              RTC_NOINIT) + FreeRTOS tasks
src/native/sil_main.cpp       SIL runner: pty + optional UDP plant
test/test_link, test/test_robot   Unity tests (native)
protocol/test_vectors.json    generated reference vectors (proposed for sw/protocol/)
tools/                        gen_vectors.py (Python reference codec), sil_smoke.py (SIL or real port, --bare),
                              bench.py (bring-up REPL), sil_plant_example.py, git_hash.py
```

### Run-time structure on the ESP32

| Task | Core | Rate | Job |
|---|---|---|---|
| `control` | 1 | 1 kHz | `Robot::tick()`. Every 1 ms: link RX, VSW e-stop check, ladder sampling and debounce. Every 5 ms (200 Hz): IMU parse, wheel PI, steppers, homing, servos, cliff and ToF handling, faults. Every 20 ms: STATE. Registered with the task WDT. |
| `guard` | 0 | 100 Hz | If `control` has not ticked for 200 ms: detach LEDC and RMT, drive every DRV, STEP and servo pin LOW, then `esp_restart()`. |
| `i2c_a` | 0 | about 50 Hz | VL53L4CD cliff sensor: 20 ms timing budget, `Wire.setTimeOut(20)`, 9-clock bus recovery and re-init after 5 errors. |
| `i2c_b` | 0 | 15 Hz | VL53L5CX 8x8: firmware upload in its own task (it does not block the cliff sensor); zones with status other than 5/9 sent as 0; re-upload if not ranging for 1 s. |

The robot logic is single-threaded. Sensor tasks hand samples over through spinlock-protected mailboxes. Nothing prints on UART0: diagnostics are LOG and FAULT frames, rate-limited to 20 LOG frames per second.

### Behaviour summary

These are all in `robot.cpp`.

- **Modes (CONTRACT 1.4):**
  - BOOT goes straight to DISARMED.
  - ARM needs DISARMED, config_ok, no latched fault and VSW > 11.0 V for 20 ms. The refusal detail codes follow CONTRACT 1.3.
  - VSW < 10.0 V for 3 consecutive 1 ms samples goes to ESTOP from any mode. VSW > 11.0 V for 20 ms then goes to DISARMED.
  - Optional digital e-stop sense (TMC EN net via 10k on spare GPIO14, elec change request; `ESTOP_SENSE_FITTED` in `main.cpp`). When fitted, 2 samples of EN high go to ESTOP and VSW needs 10 samples. Leaving ESTOP also needs the sense to read run.
  - A latched fault while ARMED or HOMING goes to FAULT. CLEAR_FAULT goes to DISARMED once the cause is gone.
  - DISARMED, ESTOP and FAULT: both DRV inputs LOW (coast), steppers stopped (forced in ESTOP), pan PWM LOW.
  - **Gripper:** a gripper that is holding (`grip_flags` bit1) keeps its hold pulse through DISARMED and FAULT, so a wheel stall does not drop the jar. It is released only by an opening CMD after re-ARM, or by ESTOP (the relay cuts servo power anyway). Otherwise its PWM goes LOW.
  - **ARM gate:** after every ARM, each joint is ignored until a CMD shows its `joint_mask` bit clear or a target within 5 mm (pan 5°) of where it is. The drive is ignored until DRIVE_ENABLE is seen clear, or both wheel speeds are about 0. A CMD stream left running while disarmed cannot move anything at ARM. One LOG WARN says what is gated.
- **Homed state:**
  - E-stop keeps a **stationary** lift homed and clears the arm. The relay disables the TMC drivers at once, but firmware sees the VSW sag later, and steps counted in that gap were not taken. So a lift that was running within 300 ms of the e-stop is un-homed too.
  - DISARM, FAULT and heartbeat loss keep both axes homed.
  - Lift-only RTC retention: magic, CRC, steps/m, homed and stationary flags. It is trusted only after a SW, panic or watchdog reset with the lift stationary.
  - Changing CONFIG 12, 13 or 19 on a homed axis un-homes it.
- **Homing (CONTRACT 1.8):**
  - Order is **arm first, then lift**: a lift move with the arm retracted is the safe one.
  - Per axis: leave the switch if starting on it (up to 20 mm, otherwise HOMING_TIMEOUT), fast approach (lift 12 mm/s, arm 40 mm/s), back off 3 mm, slow re-approach at 2 mm/s.
  - The counter is anchored to `*_home_pos` at the **first raw sample** of the press, so the 5-sample debounce adds no error.
  - Then the axis moves to the soft limit `home_pos + 3 mm` (lift 0.300, arm 0.000), off its switch.
  - Time budget: (stroke + 10 mm + 20 mm) / approach speed + 5 s.
  - Heartbeat loss cancels homing and returns to ARMED.
  - Each home LOGs the trip error in µm (drift).
- **Ladder:**
  - Sampled at 1 kHz. Absolute bands at 0.55, 1.00 and 1.33 V. An edge counts after 5 equal samples.
  - Out of the 0.15-1.75 V range for 100 ms raises LADDER_FAULT (latching) and force-stops both steppers.
  - A debounced press outside homing on a homed or moving axis raises UNEXPECTED_SWITCH: that axis stops and is un-homed, the mode stays ARMED, and the fault clears when the axis is re-homed.
- **CMD:**
  - Stateless targets. `joint_mask` clear means decelerate and hold.
  - Joint targets are ignored on an un-homed axis.
  - Non-finite values are dropped.
  - Clamping raises SOFT_LIMIT for about one STATE, and stays raised while every CMD keeps asking for an out-of-range value.
- **Heartbeat:**
  - No valid CMD for `heartbeat_timeout_ms`: HEARTBEAT is set and health bit0 cleared.
  - The wheels ramp to 0 at a fixed 40 rad/s² (`WHEEL_STOP_DECEL`), the steppers decelerate and hold, the servos hold, and the mode is unchanged. From 8 rad/s: 0.2 s, about 4 cm, after the 250 ms timeout (the comfort ramp would take 0.67 s, about 20 cm). Cliff and tilt stops use the same deceleration. A commanded stop (DRIVE_ENABLE clear) still uses `wheel_accel`. **Check on the robot that this does not pitch the mast in the travel pose.**
- **Wheels:**
  - Per-wheel PI (CONFIG 1-3) plus a feed-forward term `w / (8.69 rad/s * VSW / 12 V)`.
  - Duty cap `min(1, 12 V / VSW)`, slow-decay PWM. Brake at a zero target; coast when disarmed.
  - Clamp ±8 rad/s. Speed is measured over a 20 ms encoder window.
  - Encoders: the PCNT read is overflow, count, overflow, retried while the overflow reads differ. A single-tick jump over 2000 counts (300 rad/s, impossible) is absorbed as a read glitch.
  - DRIVE_STALL: duty > 40 % and speed < 2 % of what that duty should give, for 0.5 s; latching, axis 6 or 7.
  - DRIVE_OVERLOAD: duty > 70 % and speed < 25 % of the command for 2 s gives a 1 s coast back-off.
  - Base SAFETY_INTERLOCKS: ±2.22 rad/s (0.10 m/s) outside the travel pose, which is z_arm > 0.7 m, reach > 50 mm, or not homed.
- **Cliff:**
  - A drop larger than `cliff_floor + cliff_drop` on 3 consecutive valid samples raises CLIFF.
  - No valid sample for 150 ms raises CLIFF_STALE, which also caps the wheels at ±4.44 rad/s.
  - Both block forward motion only: the linear part is clamped to ≤ 0, so turning and reversing still work.
  - `flags.bit1` in the current CMD overrides both and clamps the wheels to ±3.33 rad/s. Health bit7 shows it.
- **Lift speed:** default 12 mm/s, **cap 15 mm/s** (spec.py says 20 mm/s). At 20 mm/s (600 rpm) back-EMF probably eats the torque margin of a 0.4 N·m NEMA 17 on 12.8 V, and a stall would be silent. Raise `LIFT_VMAX_CAP` only after lift test T2 passes at the higher speed with 3x load. A full-stroke home at 12 mm/s takes about 58 s.
- **Tilt interlock (base decision):**
  - |pitch| or |roll| > 4° outside the travel pose freezes the drive and allows only lift-down and arm-retract moves. A raise or extend is stopped with `holdAxis()` (no moving target).
  - Above 8° in the travel pose, the drive stops.
  - It LOGs on every edge and acts only while the IMU is live.
- **Pan servo (rev C):**
  - At ARM the servo is commanded to the angle it measures, so it does not snap.
  - Trapezoidal slew using `pan_vmax` (default 1.57, cap 2.09 rad/s) and `pan_accel`. Clamp ±2.269 rad.
  - `pan_pos` in STATE comes from feedback.
  - Stall rule: if |cmd - fb| > 5° and the feedback has not moved for 1 s, the target becomes the measured angle and a LOG is sent. A target that stalled is ignored until the command changes.
- **Gripper:**
  - Two-point calibration (CONFIG 15-18), gap 0 to 0.110 m.
  - Feedback: one ADC read per channel per 5 ms tick into a first-order IIR (alpha 0.2, about 25 ms), not an 8-sample burst. This keeps the control tick short.
  - While closing, the gap stalled 2 mm or more short of the target (moving less than 1.5 mm in 300 ms) counts as contact. The firmware then holds contact minus `grip_hold_squeeze` (3 mm), never a full stall. `grip_flags` = contact | holding.
  - An opening command releases.
- **HELLO:**
  - proto 1.1, git hash, reset reason.
  - features = 0x06 (grip feedback, pan servo; no tilt, single-stage arm, no thermal).
  - arm_max 0.304, lift_steps_per_m 800000, pan_steps_per_rad 0.
  - Sent at boot, on HELLO_REQ, and at 1 Hz until the first CMD.
  - THERMAL returns BAD_ARG; `amg_err` = 0.

### Bring-up constants (set once on the bench, then never touched)

These are compile-time on purpose. They are wiring facts, not calibration.
- `lib/core/src/params.h`:
  - `WHEEL_L_DIR`, `WHEEL_R_DIR`, `ENC_L_SIGN`, `ENC_R_SIGN`: + must mean robot forward. The defaults assume the right motor is mirrored.
- `src/esp32/main.cpp`:
  - `LIFT_DIR_HIGH_UP`, `ARM_DIR_HIGH_OUT`.

Check procedure, with wheels on blocks:
1. ARM.
2. Send `wheel_l = wheel_r = +1`. Both wheels must turn forward and `enc_l` and `enc_r` must both increase.
3. Jog the lift +5 mm with the arm homed. The carriage must go up.

### Deviations from CONTRACT v1.1, and why

1. **Pan servo instead of the pan stepper** (rev C, team head override):
   - HELLO bit2 = 1 and bit0 = 0.
   - Pan limit is ±2.269 rad.
   - `pan_pos` comes from PAN_FB. CONFIG 14 is accepted but ignored.
   - **CONFIG keys 20-23** (pan_us_neg90, pan_us_pos90, pan_fb_neg90_mV, pan_fb_pos90_mV) are accepted with compiled defaults. They are **not** part of config_ok, which still means keys 1-19 as in v1.1.
2. **Homing order is arm, then lift.** The contract says lift, arm. The lift decision and pinmap say "retract arm first". Requesting the lift alone also homes the arm first if it is un-homed.
3. **Lift upper soft limit is 0.975 m.** The contract says 1.000. The arm decision rev3 found that the arm meets the head at about z_arm 0.990.
4. **Arm and gripper ranges:**
   - `arm_max` = 0.304 m (arm rev3).
   - Gripper gap max is 0.110 m (arm rev3: opening at least 100 mm, target 110 mm). Contract 2.2 says 0.074 (rev2).
5. **200 ms watchdog.**
   - The IDF 4.4 task WDT works in whole seconds.
   - So a supervisor task on core 0 enforces 200 ms (outputs LOW, then restart).
   - The task WDT is set to 1 s with panic as the backup.
   - The guard reads the shared timestamp once and compares it signed, so a newer value stored by the control task on the other core cannot wrap the difference and reboot a healthy board.
  - Contract test 4b (hung `control_task`): bench-only env `esp32_hangtest` adds ACTION `0xF0`/arg `0x5A` (DISARMED only). The normal build does not contain it.
6. **E-stop detection waits 3 ms:** 3 consecutive 1 ms samples below 10.0 V. A single ADC spike must not drop the robot mid-demo. This is still far inside the 100 ms budget of test 5. With the optional GPIO14 EN sense fitted: 2 ms on the sense, 10 samples on VSW.
7. **The HEARTBEAT bit is set whenever there is no fresh CMD**, in every mode, including before the first CMD. The bridge should read it as "link idle"; it is not a robot fault.
8. **UNEXPECTED_SWITCH applies only to an axis that is homed or moving.** A parked, un-homed axis that powers up on its switch is handled by homing (the LEAVE step) instead of raising a fault at boot.
9. **DISARM in FAULT or ESTOP** is ACKed OK but keeps that mode. FAULT still needs CLEAR_FAULT, and ESTOP still needs VSW back.
10. **Tilt interlock** (base decision) has no fault bit in v1.1. It is LOG only.

### Open issues

- **Not yet run on hardware.** First flash checklist:
  - Bring-up step 1 (port open must not reset the board).
  - Polarity constants.
  - Ladder readings of the 4 states. The LOG and `ladder_mV` show them.
  - Servo calibration: CONFIG 15-18 and 20-23.
  - Lift T2 current.
  - Contract tests 3-12 on the robot.
- **ADC cost per tick is not yet measured on the chip.** The 8-sample bursts are gone: 4 conversions per 5 ms tick plus 2 per 1 ms tick. `overruns` in STATE counts misses, and the `tick max` LOG gives the worst case each second.
- **Lost steps on the open-loop axes are not detected by firmware**, apart from UNEXPECTED_SWITCH on retract. The arm current is set to stall at 6-10 N, and the lift has no stall sensing. This is handled by bridge policy (change requests): re-home routinely.
- **Gripper contact on real feedback:** about 7 mV/mm, and pinmap notes up to 35 mV of servo ground shift at stall (about 5 mm). GRIP_STILL is now 1.5 mm. Calibrate CONFIG 17/18 under grip load. Compliant finger pads make the remaining error harmless. Keep the timed-close fallback from pinmap.
- **The VL53L4CD driver is the stm32duino library.** It compiles for the ESP32 but has not been tested with the Adafruit board. Fallback: `pololu/VL53L4CD`, which uses the same task structure.
- **FastAccelStepper `forceStop()`** lets about 20 ms of queued steps run out: about 0.8 mm at the arm's 40 mm/s homing speed. Homing anchors the counter after the stop, so accuracy is unaffected. But in an UNEXPECTED_SWITCH stop the axis travels that far past the trip.
- **The tilt interlock assumes the BNO085 is mounted level.** With a 2-3° mount offset it fires on mild slopes. If it false-trips, raise `TILT_LIMIT_DEG` to 6 in `params.h`. No new CONFIG keys (feature freeze).
- **Wheel PI gains** (CONFIG 1-2) are untuned. The feed-forward term carries most of the command; tune on blocks first, then on the floor.
- **SimHal fidelity is deliberately low:** first-order wheels, ideal steppers with hard stops, linear servos. The SIL is for logic and protocol, not dynamics. MuJoCo plugs in through `--plant-udp`.
- **The project lives in `fw/`** because the task named that folder. CONTRACT section 4 says `sw/firmware/`.

### change_requests

**SO-100 module switch (PROTO 1.3, 2026-11-22):**
- **sw/CONTRACT.md + `autocart_hw_bridge/protocol.py`:** PROTO_MINOR 3; CONFIG 26 `end_effector` (0 SO-100 default, 1 elbow;
  refused while ARMED/HOMING); CMD flags bit2 `TCP_CLEAR`; `switch_bits` bit3 = SO100_STOWED in SO-100 mode; ARM and
  HOME ACK detail 6 = SO100_STOWED open; F_ELBOW data 2 = lever opened while driving; SO-100 STATE grip_gap / elbow_pos
  NaN; config_ok without 15-18 in SO-100 mode; HELLO features 0x04 (SO-100) / 0x07 (elbow).
- **Bridge (`autocart_hw_bridge`):** send CONFIG 26 from the one `END_EFFECTOR` setting **before ARM** and check HELLO
  features against it (refuse ARM on mismatch); set `TCP_CLEAR` only when so100 FK puts the TCP at x < face - 10 mm
  (else leave it clear; the verified chains never need it); sequence lift moves at r <= 0.150 (firmware holds the lift
  otherwise and LOGs `lift held`); stow the SO-100 before HOME; do not publish `gripper_joint` / `elbow_joint` in SO-100 mode.
- **sw/constants.yaml:** add `LIFT_ONLY_AT_R_MAX: 0.150` (spec CAD-4) and regenerate `params_gen.h`; then
  `SO100_LIFT_R_MAX` in `params.h` points at it.

- **sw/CONTRACT.md owner (bump PROTO_MINOR to 1.2):**
  - (a) Adopt the rev C pan-servo path as implemented. This agrees with elec section 15 items 1-3:
    - CONFIG 20-23 pan calibration, optional or required, your choice. The firmware treats them as optional now.
    - Pan limit ±2.269.
    - `switch_bits` bit2 always 0.
  - (b) Homing order arm then lift (section 1.4, 1.8).
  - (c) Lift URDF and soft upper limit 0.975.
  - (d) `gripper_joint` 0..0.110 and `arm_max` 0.304.
  - (e) The 200 ms watchdog is implemented as a supervisor task plus a 1 s task WDT (section 1.4 wording).
  - (f) E-stop confirmation is 3 samples (3 ms), or 2 ms on the optional GPIO14 EN sense with 10 VSW samples.
  - (g) HEARTBEAT bit semantics: set whenever there is no fresh CMD, any mode.
  - (h) and (i), the tilt fault bit and the IMU offset keys, are **withdrawn** (feature freeze).
  - (l) Make CONFIG 20-23 (pan calibration) required in config_ok in PROTO 1.2. Until then the firmware LOGs a WARN at ARM if any is missing.
  - (m) Document the ARM gate (section 1.3 ARM), the stationary-lift e-stop rule (1.4), the gripper hold through DISARMED and FAULT (1.4), and the 40 rad/s² safety stop (1.4 heartbeat).
  - (n) The spec owner should state the lift speed as 12 mm/s nominal (cap 15) until lift test T2 proves more.
  - (j) `protocol/test_vectors.json`: take `fw/protocol/test_vectors.json` as the seed. It includes a canonical-COBS 254-byte case: there is no trailing empty block after a final 0xFF run, and the Python encoder must match.
  - (k) The firmware location is `fw/`, not `sw/firmware/`.
- **Bridge owner (`autocart_bridge`):**
  - **First CMD after every ARM: `joint_mask = 0` and DRIVE_ENABLE clear.** Otherwise the joints stay gated, with one LOG WARN.
  - Always send CONFIG 20-23 (pan calibration). With defaults that are off, the pan snaps at ARM.
  - Re-home the arm (about 4 s) after every grasp or failed insert, and automatically on UNEXPECTED_SWITCH.
  - Re-home the lift whenever it is already near the bottom, and alarm if the `trip - home_pos` drift LOG exceeds 0.5 mm.
  - Re-home the lift after an e-stop that un-homed it (homed_mask bit0 clear).
  - Park the lift low before shutdown. Do not cold-reset the ESP32 during a demo: a full lift home takes about a minute.
  - Ignore HEARTBEAT while you are not streaming.
  - Expect HOME to do arm then lift.
  - Pan feedback is in `pan_pos`.
  - Use `fw/tools/gen_vectors.py` as a cross-check of `protocol.py`.
  - The SIL port is `/tmp/autocart_esp32_fw_sil`.
- **Sim owner (`autocart_sim`):** optionally drive the real firmware through `--plant-udp` (ActPkt and SensPkt in `src/native/sil_main.cpp`). It is a second backend next to the Python `Esp32Emulator`, not a replacement.
- **elec owner:**
  - Route the TMC EN net through a **10k series resistor to spare GPIO14** (perfboard pad SPARE14) as a digital e-stop sense. The net sits at 2.8-3.4 V when e-stopped. Then set `ESTOP_SENSE_FITTED = true` in `src/esp32/main.cpp`. GPIO14 outputs a PWM at boot, and the 10k limits that current into the EN net.
  - Day 0: scope VSW decay against EN on an e-stop press.
  - Confirm the ladder band voltages at bring-up and the polarity facts: which wheel motor is mirrored, and the encoder A/B order.
- **arm owner:** 3-5 mm of compliant finger padding (TPU or foam), so the gripper's feedback error (a few mm) does not matter.

### Guide review resolution (rev 3)

| Guide item | What was done |
|---|---|
| E-stop vs "lift stays homed" (high) | Done: a lift that ran within 300 ms of the e-stop is un-homed. Optional GPIO14 EN sense in the Hal (`estopSense()`, off until elec fits it). Change request to elec. 3 tests. |
| Guard task race (high) | Done: read once, signed difference. Bench-only `esp32_hangtest` env with the hang ACTION for contract test 4b. |
| Gripper limp on FAULT/DISARM (high) | Done: a holding gripper keeps its pulse through DISARMED and FAULT and keeps its hold point across re-ARM. ESTOP still releases. 1 test. |
| Surprise motion at ARM (high) | Done: per-joint and drive ARM gate. 1 test; the test harness and SIL smoke now send a mask-0 CMD after ARM, as the bridge must. |
| First hardware bring-up (high) | Done: `tools/bench.py` REPL; `sil_smoke.py --port /dev/ttyUSB0 [--bare]` over pyserial, no reset on open; bring-up order in this README. Not run on hardware (none here). |
| ADC load (medium) | Done: one read per channel per tick plus IIR, and a `tick max` LOG once a second. |
| E-stop debounce (medium) | Done, conditional: 10 VSW samples only when the EN sense is fitted, else 3. |
| Gripper thresholds (medium) | Done: GRIP_STILL is 1.5 mm. Calibration under load and compliant pads go to the bring-up list and an arm change request. |
| Lost steps (medium) | Policy, not firmware: bridge change requests (re-home after a grasp, on UNEXPECTED_SWITCH, near the bottom). |
| Lift speed cap (medium) | Done: `LIFT_VMAX_CAP` is 0.015. Spec change request. |
| Heartbeat-loss stopping distance (medium) | Done: 40 rad/s² for heartbeat-loss, cliff and tilt stops. 1 test. Mast pitch is to be checked on the robot. |
| Encoder read race (low) | Done: overflow-count-overflow read, plus robot-side absorption of jumps over 2000 counts. 1 test. |
| Pan calibration keys (low) | WARN LOG at ARM if any are missing. Required-in-config_ok proposed for PROTO 1.2. Bridge must always send them. |
| Tilt freeze moving target (low) | Done: `holdAxis()`. |
| Feature freeze (low) | Accepted. Change requests (h) and (i) are withdrawn. Nothing new beyond the fixes above. |

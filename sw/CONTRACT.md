# AutoCart software interfaces contract (v1.3, PROTO 1.2, 2026-11-22)

> **Elec rev C10 (2026-12-05, section 15, no wire change): `head_pan_joint` is a Feetech STS3215 (7.4 V version), ID 7, on
> its OWN servo bus `/dev/autocart_head` driven by `autocart_so100` `head_driver`, not the ESP32. HELLO bit5
> FEAT_PAN_EXTERNAL; CMD pan ignored, STATE `pan_pos` = 0. STATE `vsw_mV` is the measured battery again (supersedes the
> rev C9 "vsw_mV = 0" lines). Callers still move the head with `/autocart/move_joints`. Section 15 overrides every pan line below.**
>
> **Elec rev C9 (2026-12-05, section 14, no wire change): NO HARDWARE E-STOP. The button, relay, F5 and the GPIO35 sense
> are deleted; every actuator is on the always-on battery bus. Stop = software STOP / DISARM, heartbeat timeout, or unplug
> the battery (J1). MODE_ESTOP / F_ESTOP / BATTERY_WARN / BATTERY_LOW / ARM details 1, 3 / F_DRIVER code 9 are never sent;
> STATE `vsw_mV` = 0 and `battery_voltage` = 0 (unknown). Section 14 overrides every e-stop / VSW line below.**
>
> **Elec rev C8 (2026-11-23, section 13, no wire change): no lift brake, no SO100_STOWED / nut switch, no ladder B. The
> lift stepper and the SO-100 stay powered through an e-stop: the lift STAYS HOMED, the arm holds its pose. "Stowed" = the
> so100 driver's encoder flag; the bridge holds the wheels and sets TCP_CLEAR from it.** Section 13 overrides 1.4 / 9-11.
>
> **PROTO 1.2 is current** (section 9 is authoritative where it differs from sections 1-8). **v1.3 adds the swappable
> end-effector module (section 10): END_EFFECTOR = so100 (default) | elbow (fallback), one switch in `sw/constants.yaml`.** Limits, speeds and
> recipe numbers come from ONE file, `sw/constants.yaml` (`sw/tools/gen_constants.py` generates `fw/lib/core/src/params_gen.h`,
> `bridge.yaml`, `mission.yaml`, `perception.yaml`, both URDFs and `autocart_hw_bridge/constants_gen.py`; `--check` runs in the
> `autocart_hw_bridge` tests).

This file is the single source of truth for every software and firmware interface. Firmware, the ROS bridge, the
simulator, the URDF and the apps are written in parallel against it. Decision record, numbers and rejected options:
`cad/out/decision_interfaces.md`.

**Baseline:** PROTO 1.1 is the first version anyone implements. v1.0 (same day) was never coded; v1.1 folds the IMU
frame into STATE, adds the cliff-override flag, calibration CONFIG keys and the HELLO_REQ action, and fixes the
safety/homing policy (section 7 lists every change).

**Change rule:** a change to anything below is one commit that updates this file, `firmware/include/autocart_protocol.h`,
`ros2_ws/src/autocart_bridge/autocart_bridge/protocol.py`, `protocol/test_vectors.json`, and bumps `PROTO_MINOR`
(or `PROTO_MAJOR` if old firmware or an old bridge would misread it). Nobody edits a packet layout "just on their side".

Stack: Ubuntu 22.04, **ROS 2 Humble**, Python 3.10 (rclpy) on the laptop (ThinkPad P1 Gen 7); ESP32-DevKitC V4
(WROOM-32), PlatformIO espressif32 6.x, arduino-esp32 2.0.x, FastAccelStepper (RMT). Pins are frozen in
`elec/pinmap.json` (rev B).

---

## 0. Architecture in one picture

```
 apps (pick demo, teleop, perception)          nav2 / slam_toolbox
        |  ROS 2 topics / services / actions (section 2)  |
 +--------------------------------------------------------------+
 | autocart_bridge (rclpy, ONE node, same code in sim and hw)   |
 |   protocol.py  <- COBS + CRC16 frames ->  transport          |
 +--------------------------------------------------------------+
        | /dev/autocart_esp32 (921600 8N1)    | /tmp/autocart_esp32_sim (pty)
   ESP32 firmware (hardware)            autocart_sim process (MuJoCo), same bytes
```

Simulation parity is structural: the simulator does **not** publish robot-state topics itself. It emulates the ESP32 at
the byte level on a pseudo-terminal, so the bridge, every topic, frame, unit and the safety state machine are the same
code in sim and on hardware (section 3).

**Transport decision:** a simple framed serial link + one rclpy bridge. **micro-ROS is not used** (its agent is absent
from the dev env, it has the agent-reconnect "goes silent" failure mode, and it would take the only UART away from debug
text). Full comparison in `cad/out/decision_interfaces.md`.

---

## 1. Laptop <-> ESP32 serial protocol (PROTO 1.1)

### 1.1 Physical and framing

| Item | Value |
|---|---|
| Port | ESP32 UART0 (GPIO1/3) via the DevKitC USB bridge -> laptop `/dev/autocart_esp32` (udev, 1.7) |
| Baud | **921600 8N1**, no flow control. Fallback 460800 (link budget still < 20 %) if the 10 min soak shows CRC errors. |
| Port open | See 1.7: udev clears HUPCL; pyserial builds `Serial()` unopened, sets **`rts=False` first, then `dtr=False`**, then `open()`. An auto-reset on open is **not** harmless (it un-homes the robot) and is a bring-up failure. |
| Frame on the wire | `COBS(raw) + 0x00`. One 0x00 byte terminates every frame; 0x00 never appears inside a COBS block. |
| raw | `type:u8 | seq:u8 | payload | crc:u16` |
| CRC | **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF, no reflection, xorout 0) over `type, seq, payload`; stored little-endian. Check value of ASCII "123456789" = 0x29B1. |
| Max raw size | 254 bytes (so COBS overhead is exactly 1 byte). |
| Byte order | Little-endian, packed (C `__attribute__((packed))`, Python `struct` with `'<'`). Floats are IEEE-754 float32. |
| seq | Per-direction u8 counter, +1 per frame sent, wraps. Receiver counts gaps as `rx_seq_gaps` (lost frames). |
| Validation | Drop the frame (and count it) if COBS decode fails, the CRC fails, the type is unknown, or `len(payload)` differs from the table below. Never act on a partial frame. |
| Resync | Discard bytes until the next 0x00. This also swallows the ESP32 ROM boot log. Firmware never prints raw text on UART0 (`Serial.print` banned; build with `CORE_DEBUG_LEVEL=0`; use LOG). |
| Raw text rescue | Both the bridge and `tools/esp_console.py` print any undecodable run of >= 16 printable ASCII bytes as `[esp32 raw] ...` (ERROR level), so a panic / Guru Meditation backtrace stays visible. |
| Buffers | ESP32: `Serial.setRxBufferSize(1024)` before `begin`, TX buffer 2048, non-blocking writes (drop a TOF/THERMAL frame rather than block). Laptop: read in a dedicated thread. |

Reference implementations: COBS and CRC are each ~20 lines, written once in C (`firmware/lib/link/`) and once in Python
(`autocart_bridge/protocol.py`), both checked against `protocol/test_vectors.json` (raw hex -> encoded hex for every
message type, plus the CRC check value). No external COBS package.

### 1.2 Message table

All units SI on the wire unless a scale is given. `t_us` = ESP32 `esp_timer_get_time()` truncated to u32 (wraps every
71.6 min; the bridge unwraps it).

| Type | Name | Dir | Rate | Payload `struct` format | Size B | Wire B |
|---|---|---|---|---|---|---|
| 0x01 | STATE | ESP->PC | 50 Hz | `<IBBHii5f3hBBBBHHHHBBHHHBB` | 64 | 70 |
| 0x02 | (reserved, was IMU in v1.0) | - | - | - | - | - |
| 0x03 | TOF | ESP->PC | 15 Hz | `<IB64H` | 133 | 139 |
| 0x04 | THERMAL | ESP->PC | 10 Hz when enabled; **deferred** (implement when the people-guard app exists; HELLO bit4) | `<Ih64h` | 134 | 140 |
| 0x05 | ACK | ESP->PC | per ACTION/CONFIG | `<BBBB` | 4 | 10 |
| 0x06 | HELLO | ESP->PC | at boot (before the VL53L5CX firmware upload), on HELLO_REQ, and 1 Hz until the first valid CMD | `<BBIBB3f` | 20 | 26 |
| 0x7E | LOG | ESP->PC | event, <= 20/s | `<B` + UTF-8 text <= 120 B | 1-121 | <= 127 |
| 0x7F | FAULT | ESP->PC | on every fault set/clear edge | `<HBBi` | 8 | 14 |
| 0x10 | CMD | PC->ESP | **50 Hz, always** (it is the heartbeat) | `<10fBB` | 42 | 48 |
| 0x11 | ACTION | PC->ESP | event | `<BB` | 2 | 8 |
| 0x12 | CONFIG | PC->ESP | after every HELLO, and on param change | `<Hf` | 6 | 12 |

Wire B = payload + type + seq + CRC + 1 COBS + 1 delimiter.
**Link budget:** uplink 6.99 KB/s = 7.6 % of 921600 baud (92.16 KB/s) with thermal, 6.1 % without; downlink 2.4 KB/s
= 2.6 %. A 70-byte STATE takes 0.76 ms on the wire.

### 1.3 Payload fields

**CMD 0x10** (PC->ESP, 50 Hz). Stateless "desired state": every CMD repeats the full target, so a lost frame costs
nothing and there is no command queue to get out of step.

| # | Field | Type | Unit | Notes |
|---|---|---|---|---|
| 1 | `wheel_l` | f32 | rad/s | left wheel angular velocity, + = robot forward. ESP clamps to +-8.0 |
| 2 | `wheel_r` | f32 | rad/s | right wheel |
| 3 | `lift_pos` | f32 | m | `lift_joint` target (= arm centreline height above floor), 0.300..1.000 |
| 4 | `arm_pos` | f32 | m | `arm_joint` target (reach), 0..`arm_max` (HELLO) |
| 5 | `pan_pos` | f32 | rad | `head_pan_joint` target, soft limit +-2.967 (+-170 deg). **Rev C10 (HELLO bit5): ignored, the bridge sends 0** |
| 6 | `tilt_pos` | f32 | rad | `head_tilt_joint` target, -1.047..+0.349; ignored if tilt not fitted |
| 7 | `grip_gap` | f32 | m | `gripper_joint` target fingertip gap |
| 8 | `lift_vmax` | f32 | m/s | 0 = default **0.048** with the TR8x8 (360 rpm, 9.6 kHz STEP; Tr8x2 fallback 0.012). Firmware cap 0.050; no faster on 12 V (sim/reports/lift_tr8x8.md); Tr8x2 cap 0.015. Section 11 |
| 9 | `arm_vmax` | f32 | m/s | 0 = default (0.100) |
| 10 | `pan_vmax` | f32 | rad/s | 0 = default (1.57). **Rev C10: ignored** |
| 11 | `joint_mask` | u8 | bits | bit0 lift, bit1 arm, bit2 pan, bit3 tilt, bit4 grip. **Set = track this target. Clear = stop (decelerate) and hold where you are.** Rev C10: bit2 ignored (the bridge never sets it) |
| 12 | `flags` | u8 | bits | bit0 `drive_enable` (0 = wheels ramp to 0 regardless of wheel_l/r); **bit1 `cliff_override`** (1.6); bits 2-7 = 0 |

Out-of-range targets are clamped by the ESP and raise SOFT_LIMIT for one STATE (not latched). Joint targets are ignored
for an axis that is not homed.

**STATE 0x01** (ESP->PC, 50 Hz)

| # | Field | Type | Unit / meaning |
|---|---|---|---|
| 1 | `t_us` | u32 | ESP time of the sample |
| 2 | `cmd_seq` | u8 | seq of the last CMD applied (round-trip latency measurement) |
| 3 | `mode` | u8 | 0 BOOT, 1 DISARMED, 2 HOMING, 3 ARMED, 4 ESTOP, 5 FAULT (1.4) |
| 4 | `fault_bits` | u16 | 1.5 |
| 5,6 | `enc_l`, `enc_r` | i32 | cumulative quadrature counts (x4), + = forward; never reset while powered |
| 7 | `lift_pos` | f32 | m, from the step counter |
| 8 | `arm_pos` | f32 | m |
| 9 | `pan_pos` | f32 | rad. **Rev C10 (HELLO bit5): always 0** (the head_driver publishes `head_pan_joint`) |
| 10 | `tilt_pos` | f32 | rad, the commanded (ramped) servo angle (MG90S has no feedback) |
| 11 | `grip_gap` | f32 | m, from SER0044 feedback via the CONFIG 15-18 two-point calibration |
| 12-14 | `yaw`, `pitch`, `roll` | i16 x3 | 0.01 deg, latest BNO085 UART-RVC sample (RVC gives no rate). Valid only while `health.bit1 imu_ok` |
| 15 | `homed_mask` | u8 | same bit order as `joint_mask`; servos (tilt, grip) report homed whenever powered |
| 16 | `moving_mask` | u8 | axis still moving towards its target |
| 17 | `switch_bits` | u8 | debounced: bit0 lift home, bit1 arm home, bit2 pan home; bit7 ladder out of range (raw, before the 100 ms latch rule) |
| 18 | `grip_flags` | u8 | bit0 contact (feedback stalled short of target), bit1 holding (squeeze-hold active) |
| 19 | `vsw_mV` | u16 | relay-switched bus voltage (0 = e-stopped). ~~Rev C9: always 0 (not measured)~~ **Rev C10: measured battery voltage (GPIO35 divider); 0 or < 9000 = not sensed / J1 out** |
| 20 | `ladder_mV` | u16 | raw home-ladder reading (calibration/debug) |
| 21 | `grip_fb_mV` | u16 | raw SER0044 feedback (calibration/debug) |
| 22 | `cliff_mm` | u16 | VL53L4CD range, 0xFFFF = invalid |
| 23 | `cliff_age` | u8 | ms since the last valid cliff sample, saturates at 255 |
| 24 | `health` | u8 | bit0 heartbeat_ok, bit1 imu_ok, bit2 cliff_ok, bit3 tof_ok, bit4 thermal_ok, bit5 thermal_enabled, **bit6 config_ok** (full CONFIG set received since boot), **bit7 cliff_override_active** |
| 25 | `rx_crc_err` | u16 | frames dropped by the ESP (CRC/COBS/length), cumulative |
| 26 | `amg_err` | u16 | AMG8833 I2C errors, cumulative |
| 27 | `tof_err` | u16 | VL53L5CX I2C errors, cumulative |
| 28 | `reset_reason` | u8 | `esp_reset_reason()` value of this boot |
| 29 | `overruns` | u8 | control-loop deadline misses, cumulative, saturating |

**TOF 0x03** (15 Hz): `t_us:u32, n:u8 (=64), range[64]: u16 mm` in VL53L5CX zone order (row-major as the ULD returns
it); 0 = invalid zone (target status not 5 or 9).

**THERMAL 0x04** (10 Hz, deferred): `t_us:u32, thermistor:i16 (0.0625 degC), pixel[64]: i16 (0.25 degC)`, AMG8833
row-major. Until implemented, HELLO bit4 = 0, ACTION THERMAL returns BAD_ARG, and the emulator sends nothing.

**ACK 0x05**: `acked_seq:u8, acked_type:u8, result:u8, detail:u8`. result 0 OK, 1 BAD_ARG, 2 REFUSED_STATE,
3 BUSY, 4 UNKNOWN_KEY. For a refused ARM, `detail` = 1 VSW low (never since rev C9), 2 CONFIG incomplete, 3 BATTERY_LOW (never since rev C9), 4 not DISARMED,
5 latched fault. The bridge resends an un-ACKed ACTION/CONFIG after 100 ms, 3 tries, then reports an error. All
ACTIONs and CONFIGs are idempotent.

**HELLO 0x06**: `proto_major:u8, proto_minor:u8, git_hash:u32 (first 8 hex digits), reset_reason:u8, features:u8,
arm_max:f32 (m), lift_steps_per_m:f32 (compiled default), pan_steps_per_rad:f32`. features: bit0 tilt fitted, bit1 grip
feedback fitted, bit2 pan is a servo (no homing), bit3 arm is two-stage, bit4 thermal implemented, **bit5
FEAT_PAN_EXTERNAL (rev C10): pan is not on the ESP32, ignore STATE `pan_pos`**. The bridge refuses
to arm if `proto_major` differs from its own and publishes the reason.

**LOG 0x7E**: `level:u8` (10 DEBUG, 20 INFO, 30 WARN, 40 ERROR) + text. Republished to `/rosout` as `[esp32] text`.

**FAULT 0x7F**: `code:u16 (bit index from 1.5), axis:u8 (0 none, 1 lift, 2 arm, 3 pan, 4 tilt, 5 grip, 6 left wheel,
7 right wheel), active:u8 (1 set, 0 cleared), data:i32`.

**ACTION 0x11**: `op:u8, arg:u8`

| op | Name | arg | Accepted in mode | Effect |
|---|---|---|---|---|
| 1 | ARM | 0 (0xB5 = bench-only base ARM, `fw/tools/bench.py arm base`; the bridge never sends it) | DISARMED, VSW > 11.0 V for 20 ms (rev C9: no VSW; both TMC2209 verified instead), **config_ok** | -> ARMED. Gripper commanded to its measured position first; tilt ramps. Base ARM (elec build guide step 6): skips the TMC2209 / SO100_STOWED / module checks, ignores every joint in CMD, refuses HOME, driver errors do not latch; the wheels run (slow clamp, stage unhomed). |
| 2 | DISARM | 0 | any | -> DISARMED. Wheels coast, steps stop, axes keep their homed state. Also cancels HOMING. |
| 3 | HOME | axis mask (0 = all) | ARMED | -> HOMING (1.8). Order lift, arm, pan. -> ARMED when done, FAULT (HOMING_TIMEOUT) on timeout. |
| 4 | CLEAR_FAULT | 0 | FAULT | -> DISARMED if the cause is gone, else REFUSED_STATE |
| 5 | THERMAL | 0/1 | any | enable / disable AMG8833 polling (BAD_ARG until implemented) |
| 6 | REBOOT | 0xA5 | DISARMED | `esp_restart()` (lift RTC retention rule then applies, 1.8) |
| 7 | HELLO_REQ | 0 | any | ESP sends HELLO (plus the ACK). The bridge sends it on every port open, because a healthy open no longer resets the board. |

**CONFIG 0x12**: `key:u16, value:f32`. The bridge sends every key from `autocart_bringup/config/bridge.yaml` after each
HELLO. The firmware holds compiled defaults but **refuses ARM until every key 1-19 has been received once since boot**
(`health.bit6 config_ok`), so a compiled default is never used silently. No NVS. Calibration lives in `bridge.yaml`
only: shimming a mechanism never needs a reflash.

| key | Name | Default | Range |
|---|---|---|---|
| 1 | wheel_kp | 0.08 (duty per rad/s) | 0..1 |
| 2 | wheel_ki | 0.8 | 0..10 |
| 3 | wheel_accel (rad/s^2) | 12.0 | 1..40 |
| 4 | lift_accel (m/s^2) | 0.10 (TR8x8; TR8x2 fallback 0.05) | 0.01..0.2 |
| 5 | arm_accel (m/s^2) | 0.30 | 0.05..1.0 |
| 6 | pan_accel (rad/s^2) | 3.0 | 0.5..10 |
| 7 | heartbeat_timeout_ms | 250 | 100..1000 |
| 8 | grip_hold_squeeze (m) | 0.003 | 0..0.01 |
| 9 | cliff_drop_mm | 80 | 30..200 |
| 10 | cliff_floor_mm (calibrated) | measured | 20..400 |
| 11 | tilt_rate (rad/s) | 1.0 | 0.2..3 |
| 12 | lift_home_pos (m): `lift_joint` value where the switch trips | 0.297 | 0.25..0.35 |
| 13 | arm_home_pos (m): `arm_joint` value where the switch trips | -0.003 | -0.02..0 |
| 14 | pan_home_pos (rad): `head_pan_joint` value where the switch trips | +3.02 | 2.9..3.14 |
| 15 | grip_us_open (servo pulse at max gap) | measured | 500..2500 |
| 16 | grip_us_closed (servo pulse at zero gap) | measured | 500..2500 |
| 17 | grip_fb_open_mV | measured | 0..3300 |
| 18 | grip_fb_closed_mV | measured | 0..3300 |
| 19 | lift_steps_per_m | 200000 (TR8x8, 1/8 step; 800000 with the TR8x2 fallback, `sw/constants.yaml lift_screw`) | 1e5..2e6 |

Gripper: gap is linear between the two points (gap_max = `gripper_joint` upper limit at `grip_us_open` / `fb_open`,
0 at `closed`). A two-point fit is the contract; a gripper redesign changes only these four numbers and the URDF limit.

### 1.4 Firmware mode machine (identical in the sim emulator)

```
BOOT --sensors up--> DISARMED --ACTION ARM (config_ok, both TMC2209 verified)--> ARMED <--> HOMING
  (rev C9: the ESTOP mode and its VSW transitions are deleted with the hardware e-stop; section 14)
  ARMED/HOMING --latched fault--> FAULT --CLEAR_FAULT--> DISARMED
```

- **DISARMED / ESTOP / FAULT:** both DRV8871 inputs LOW (coast), no STEP pulses, servo PWM LOW, wheel PI integrators
  zeroed.
- **Homed state across events** (rev C8 2026-11-23, section 13: the lift TMC2209 is on the always-on bus, so an e-stop
  does NOT unpower it; it holds and keeps its position. Only a power loss / lift driver fault, or an e-stop while the lift
  was stepping, loses it):

  | Event | lift homed | arm homed | pan homed |
  |---|---|---|---|
  | DISARM, heartbeat loss, FAULT | kept | kept | kept |
  | ~~ESTOP~~ (rev C9: no hardware e-stop) | **kept** (driver holding; rev C8, either screw) unless the lift ran in the last 300 ms (stopped dead: a step may slip) | cleared (stage VM is cut; re-homes in ~4 s, only with the arm seated) | cleared (~4 s) |
  | **Power loss** (J1 out, F1/F3 blown, dead pack) or a lift driver fault (no reply / reset / over-temp / short) | **cleared** (the TR8x8 back-drives; re-homes after the stage, ~30 s from the top) | cleared | cleared |
  | Any ESP32 reset (power-on, EN, brownout, panic, watchdog, REBOOT) | cleared, except the RTC rule below | cleared | cleared |
  | UNEXPECTED_SWITCH on that axis | cleared | cleared | cleared |

  RTC retention applies to the **lift only**: its step counter is kept in `RTC_NOINIT_ATTR` memory with a magic word
  and CRC, saved every control tick, and trusted after a SW (REBOOT), PANIC or watchdog reset with the lift stationary;
  never after power-on, EN reset or brownout. Arm and pan have no retention. Retention stays valid with the TR8x8: an
  ESP32 reset does not cut VM, so the driver keeps holding. Any un-homing (power loss, e-stop while stepping) writes
  "un-homed" into the RTC record at once, so a later warm reset never restores that position.
- **Lift self-check:** the lift soft lower limit sits 3 mm above its switch (1.8), so a correct lift never touches the
  switch in normal motion. If the switch closes outside homing (lost steps, > 3 mm drift) UNEXPECTED_SWITCH un-homes it.
  Every lift HOME also reports `data` = (counter position at trip - lift_home_pos) in um in a LOG line, so drift is
  visible.
- **Heartbeat:** no valid CMD for `heartbeat_timeout_ms` (250) while ARMED: wheels ramp to 0 at `wheel_accel`, steppers
  decelerate and hold, `health.bit0 = 0`, fault bit HEARTBEAT set. Mode stays ARMED. Motion resumes only from new CMDs;
  the bridge sends `joint_mask = 0` and `drive_enable = 0` for its first 0.5 s after any (re)connect.
- **CPU hang:** a task watchdog of **200 ms** (`esp_task_wdt`, panic = reset) on `control_task`. A hung CPU otherwise
  leaves LEDC PWM at its last duty, which the heartbeat cannot catch. On reset every drive input, STEP and servo pin
  defaults LOW (pull-downs, see elec change request), so the robot is dead until a fresh ARM.
- **Bridge start:** the bridge sends ACTION DISARM then HELLO_REQ on start. Arming is always an explicit
  `/autocart/arm` call.
- Every boot is DISARMED.

### 1.5 `fault_bits`

| bit | Name | Latching | Source |
|---|---|---|---|
| 0 | HEARTBEAT | no | no CMD for 250 ms |
| 1 | ESTOP | no | VSW < 10.0 V. **Rev C9: never set** |
| 2 | DRIVE_STALL | yes | duty > 40 %, encoder < 2 % expected for 0.5 s |
| 3 | DRIVE_OVERLOAD | no | duty > 70 %, speed < 25 % cmd for 2 s (1 s back-off) |
| 4 | HOMING_TIMEOUT | yes | no switch within the axis budget (1.8) |
| 5 | LADDER_FAULT | yes, **only after the ladder is out of range (> 1.75 V or < 0.15 V) continuously for 100 ms** | home-switch ladder wiring |
| 6 | BATTERY_WARN | no | 5 s mean < 12.4 V. **Rev C9: never set (no battery sense)** |
| 7 | BATTERY_LOW | yes | 5 s mean < 12.0 V (refuses ARM). **Rev C9: never set (no battery sense)** |
| 8 | CLIFF | no | drop > cliff_drop_mm on **3 consecutive** valid samples: forward wheel motion blocked (unless override, 1.6) |
| 9 | CLIFF_STALE | no | no valid cliff sample for 150 ms: forward blocked, cap 0.2 m/s (unless override) |
| 10 | IMU_STALE | no | no RVC frame for 50 ms |
| 11 | TOF_ERR | no | VL53L5CX not ranging |
| 12 | THERMAL_ERR | no | AMG8833 errors (never blocks driving) |
| 13 | SOFT_LIMIT | no | a target was clamped |
| 14 | UNEXPECTED_SWITCH | **no** | a home switch closed outside homing: **stop that axis, clear its homed bit, FAULT event (axis, active=1), stay ARMED.** Cleared (active=0) when the axis is re-homed. Other axes and the wheels keep working. |
| 15 | DRIVER | **yes while ARMED / HOMING** (-> FAULT); shown non-latching while DISARMED | elec rev C7, TMC2209 over UART: axis = lift / arm (0 = bus-wide), data = 1 no reply (the LOG line says which side: no echo of our own bytes = ESP32 side; echo OK, no answer = that driver), 2 wrong chip / straps, 3 write lost, 4 read-back mismatch, 5 driver reset (VM dip), 6 over-temperature, 7 short, 8 charge-pump UV (9, the welded e-stop relay, deleted in rev C9; code 1 on both drivers = battery J1 unplugged). CLEAR_FAULT refused while the cause persists. ARM is refused with **detail 8** until both drivers are configured + read back (~10-50 ms after boot; rev C9: up to ~2 s after the battery is plugged back) |

**Switch debouncing:** the ladder is sampled at 1 kHz in the safety tick; a switch edge counts only after **5
consecutive samples in the same band**. A latched fault in a demo must mean something is broken, not ADC noise.

### 1.6 Cliff override (elevator sill gaps, TERRAIN_REQ gap_mm = 32)

A 32 mm elevator sill gap reads as a deep drop on the cliff ToF. CMD `flags.bit1 cliff_override`: while it is set
**in the current CMD**, the firmware ignores CLIFF and CLIFF_STALE blocking and **clamps both wheels to |w| <= 3.33
rad/s (0.15 m/s)**; `health.bit7` reports it active. The flag lapses with the CMD stream (heartbeat). The bridge sets it
only while the `/autocart/cliff_override` service has enabled it, and **auto-clears it 5.0 s after enabling**. It is
never set by Nav2 or the mux.

### 1.7 Port, udev and laptop housekeeping (bring-up step 1)

- udev rule for the ESP32: `SYMLINK+="autocart_esp32"`, `RUN+="/bin/stty -F /dev/%k -hupcl"`,
  `ATTR{power/control}="on"` on the USB device (no autosuspend). Same `power/control=on` for `/dev/autocart_lidar`.
- `transport.py`: `s = serial.Serial(); s.port = ...; s.baudrate = 921600; s.rts = False; s.dtr = False; s.open()`
  (RTS before DTR), then ACTION HELLO_REQ.
- **Pass criterion:** 10 open/close cycles with `t_us` monotonic across them and `reset_reason`/`git_hash` unchanged in
  the HELLO replies (no reset, not merely "board not lost"). If it still resets: disable the DTR/RTS auto-reset path on
  the robot's socketed DevKitC (cut/remove the auto-program transistor drive to EN) and flash with the BOOT + EN buttons.
  The pre-flashed spare gets the same mod.
- `/etc/systemd/logind.conf`: `HandleLidSwitch=ignore`, `HandleLidSwitchExternalPower=ignore` (the lid is closed on
  the robot; the ESP32 and sensors are powered from laptop USB).
- Latency: just measure `link_rtt_ms`; no `setserial` tuning (it is FTDI-only and does nothing on CP210x/CH34x).

### 1.8 Homing and joint zero (applies to firmware and emulator)

- `*_home_pos` (CONFIG 12-14) is the joint coordinate where the switch trips. Sequence per axis: fast approach at the
  homing approach speed (lift: `home_fast`, 24 mm/s TR8x8 / 12 mm/s Tr8x2), back off 3 mm (pan 0.05 rad), slow re-approach at 2 mm/s (pan 0.1 rad/s), set the counter to
  `home_pos` at the trip, then **back off to the soft limit**: lift `home_pos + 0.003` (= 0.300 = URDF lower limit),
  arm `home_pos + 0.003` (= 0 = URDF lower limit), pan `home_pos - 0.05` (= 2.97 = URDF upper limit). The switch side
  soft limit is that back-off point, so **q = 0 (arm stowed) and q = 0.300 (lift lowest) sit off their switches**.
- Budget per axis: `(stroke + 10 mm) / approach speed + 5 s` (lift: 730 mm / 24 mm/s = 30 s + 5 s with the TR8x8;
  730 mm / 12 mm/s = 61 s + 5 s with the TR8x2). Exceeding it = HOMING_TIMEOUT. Whole sequence <= 120 s. The lift
  approach speed is `lift_screws.*.home_fast` in `sw/constants.yaml` (fw `G::LIFT_HOME_FAST`).
- Arm and pan need re-homing after every e-stop (about 4 s each); the lift only after a power loss or an e-stop while it
  was moving (1.4, rev C8); the bridge HOME service already homes exactly the un-homed axes.

---

## 2. ROS 2 Humble interface

### 2.1 Conventions

- **REP-103 / REP-105.** SI units (m, rad, s, m/s, rad/s, V, degC for thermal images). Right-handed, robot frames
  **x forward, y left, z up**. Optical frames z forward, x right, y down.
- **CAD -> ROS conversion** (spec.py uses X right, Y forward, Z up, mm): `x_ros = Y/1000, y_ros = -X/1000, z_ros = Z/1000`.
- `use_sim_time` is false on hardware and true in sim for every node. Stamps come from the ROS clock (2.6).
- Robot runs with `ROS_DOMAIN_ID=42` and `ROS_LOCALHOST_ONLY=1` at the demo; remote RViz uses `ROS_LOCALHOST_ONLY=0` on
  a private hotspot only.
- QoS: reliable, keep-last 10, volatile, unless noted. `/robot_description`, `/map`, `/estop` are transient-local depth 1.
- Do not depend on packages missing from either environment. Checked on the dev env (RoboStack, 2026-11-21): present
  nav2_bringup, slam_toolbox, robot_state_publisher, xacro, apriltag_ros, teleop_twist_keyboard, teleop_twist_joy, joy,
  image_transport, diagnostic_updater, rosbag2; **absent** twist_mux, laser_filters, sllidar_ros2, v4l2_camera,
  control_msgs, ros_gz, robot_localization, micro_ros_agent. Hence: command mux and scan masking live in our own nodes,
  and sllidar_ros2 / v4l2_camera are hardware-only (apt on the laptop).

### 2.2 Joints

| Joint | Type | Unit | Range (URDF limit) | Default vmax | Actuator | Homing |
|---|---|---|---|---|---|---|
| `lift_joint` | prismatic, +z | m (= arm centreline height above floor) | 0.300..1.000 | **0.048 m/s** (cap 0.050; no faster on 12 V (sim/reports/lift_tr8x8.md)), 0.10 m/s^2 | NEMA 17 MT-1704HS168A + **TR8x8** lead screw (lead 8, 4-start, not self-locking), 1/8 step = 200 steps/mm. Fallback TR8x2: 0.012 m/s, 800 steps/mm | bottom switch, trips at 0.297 |
| `arm_joint` | prismatic, -y (robot's right, towards the shelf) | m (reach) | 0..0.330 (hardware may report a smaller `arm_max` in HELLO; rev2 = 0.163) | 0.100 m/s | NEMA 17 + GT2 20T, 40 steps/mm | retracted switch, trips at -0.003 |
| `head_pan_joint` | revolute, +z (CCW from above) | rad | -2.042..2.042 (soft ±117°; M5-bolt yaw stop ±120°) | 1.57 rad/s, 3 rad/s^2 | ~~SER0044 #2~~ **rev C10: Feetech STS3215 7.4 V version, ID 7, own bus `/dev/autocart_head` (2nd Waveshare adapter, 7.0 V), `autocart_so100` `head_driver`** (HELLO bit2 = 1, bit5 = 1) | none: absolute servo encoder, center 2048 ticks = 0 (`head_calibrate`) (the NEMA 17 pan, ±2.967 + switch, is retired) |
| `elbow_joint` (PROTO 1.2, axis 3) | revolute, vertical, axis (0 0 -1) at the arm carrier tip | rad | 0 (forearm along the reach) .. pi (stowed over the basket) | 2.618 rad/s, 10 rad/s^2 (firmware ramp) | SER0044 #3 (team-bought) | none: known from ARM with ELBOW_STOWED closed (section 9) |
| ~~`head_tilt_joint`~~ | fixed (no tilt axis) | | | | | |
| `gripper_joint` | prismatic (fingertip gap) | m | 0.0..0.074 (rev2 gripper) | servo speed | SER0044 + analog feedback | none (CONFIG 15-18) |
| `left_wheel_joint`, `right_wheel_joint` | continuous, axis +y | rad | - | - | FIT0185 131:1 + encoder | - |

`head_pan_joint = 0` means the camera looks along CAD +X (robot's right, the arm/shelf side, ROS -y), as the head CAD is
modelled (`cad/out/head_joints.json`). `gripper_joint` is the fingertip gap, not a servo angle.

**Where the open mechanism decisions could change this list** (ROS names and units are designed not to change):

| Decision still open | Effect on this contract |
|---|---|
| Head tilt dropped | xacro arg `tilt:=false` makes `head_tilt_joint` a fixed joint at param `head_tilt_fixed` (default -0.35 rad). It disappears from `/joint_states`; MoveJoints rejects it (INVALID_JOINT); HELLO bit0 = 0; CMD `tilt_pos` ignored. Frame names unchanged. |
| Head pan by a servo instead of the stepper | Same joint, name, units. Range may shrink (e.g. +-2.35 rad for a 270 deg servo): URDF limit and firmware soft limit change together; HELLO bit2 = 1, pan reports homed when armed, HOME and the e-stop un-home rule skip it; CONFIG 14 ignored. |
| Pan switch cannot sit beyond +170 deg | The pan upper limit becomes `pan_home_pos - 0.05` (URDF and firmware together). The switch must be at an END of travel, never inside it. |
| Arm reach fix = two-stage telescoping, one motor | `arm_joint` stays the TOTAL reach 0..0.330. URDF adds `arm_stage2_joint` as `<mimic joint="arm_joint" multiplier="0.5">` (robot_state_publisher computes it). HELLO bit3 = 1 and a new `arm_max`. |
| Arm reach fix needing a second motor | Not planned (simplicity directive). It would add `arm2_pos` to CMD/STATE: PROTO_MAJOR 2. |
| Gripper mechanism change | Only the gap range (URDF) and CONFIG 15-18 change. |
| Lift faster | DONE 2026-11-23 the mechanical way: TR8x8 at the same rpm (48 mm/s; section 11). Firmware cap 0.050; no faster on 12 V (sim/reports/lift_tr8x8.md); 80 mm/s was rejected (12 V back-EMF). Speeds live in `lift_screws.tr8x8.vmax` / `vmax_cap` in `sw/constants.yaml` (regenerate after any change; the generator still asserts the 600 rpm whip ceiling). |

### 2.3 Topics

| Topic | Type | Pub | Sub | Rate | Frame / notes |
|---|---|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | nav2 (velocity_smoother) or apps | bridge | <= 20 Hz | Low-priority (NAV) drive command |
| `/teleop/cmd_vel` | geometry_msgs/Twist | teleop_twist_joy (demo) / teleop_twist_keyboard (bench) | bridge | <= 20 Hz | High priority (TELEOP): **latches manual mode, see the mux rule below** |
| `/odom` | nav_msgs/Odometry | bridge | slam, nav2 | 50 Hz | `odom` -> `base_footprint`; twist in `base_footprint` |
| `/joint_states` | sensor_msgs/JointState | bridge | robot_state_publisher, apps | 50 Hz | all joints of 2.2 present on the robot; position only (+velocity for wheels). Rev C10: `head_pan_joint` comes from `head_driver`, `so100_*` from `so100_driver` |
| `/scan` | sensor_msgs/LaserScan | sllidar_ros2 node `lidar` (hw) / sim | scan_mask | 10 Hz | `laser`; RPLIDAR C1, range 0.05-12 m |
| `/scan_filtered` | sensor_msgs/LaserScan | `scan_mask` | slam_toolbox, nav2 | 10 Hz | `/scan` with the robot's own body removed (2.8) |
| `/cliff/range` | sensor_msgs/Range | bridge | apps, nav2 (optional range layer) | 50 Hz | `cliff_tof_link`, INFRARED, fov 0.314, 0.001..1.3 m; `inf` when invalid |
| `/gripper/tof/depth` | sensor_msgs/Image | bridge | grasp app | 15 Hz | `gripper_tof_optical_frame`, 8x8 `32FC1` metres, NaN = invalid; FoV 45 x 45 deg |
| `/thermal/image` | sensor_msgs/Image | bridge (publisher always created) | people-safety app | 10 Hz when enabled | `thermal_optical_frame`, 8x8 `32FC1` degC; deferred (1.3) |
| `/head_camera/image_raw` | sensor_msgs/Image | v4l2_camera node `head_camera` (hw) / sim | perception | 15-30 Hz | `head_camera_optical_frame`; the raw (possibly side-by-side stereo) frame. Perception owns `/head_camera/left/...`, `/head_camera/right/...` |
| `/head_camera/camera_info` | sensor_msgs/CameraInfo | same | perception | same | from the calibration file |
| `/battery_state` | sensor_msgs/BatteryState | bridge | apps | 1 Hz | voltage = 5 s mean of VSW while armed; `present=false` when e-stopped. **Rev C9: voltage NaN, `present=false` (not measured)** |
| `/estop` | std_msgs/Bool | bridge | all | on change + 1 Hz | transient-local. true = e-stopped (VSW < 10 V). **Rev C9: always false** |
| `/autocart/status` | autocart_interfaces/RobotStatus | bridge | apps, RViz panel | 10 Hz + on change | 2.5 |
| `/autocart/fault` | autocart_interfaces/Fault | bridge | apps, logging | event | one message per FAULT edge |
| `/robot_description` | std_msgs/String | robot_state_publisher | RViz, sim | latched | `autocart_description/urdf/autocart.urdf.xacro` |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | bridge (odom), rsp, slam | all | - | 2.4 |
| `/map` | nav_msgs/OccupancyGrid | slam_toolbox | nav2 | - | transient-local |
| `/rosout` | rcl_interfaces/Log | all (+ ESP LOG frames via the bridge) | - | - | |

There is **no `/imu/data`** in v1 (nothing consumed it); orientation comes in STATE and is used for odometry. Adding it
later is a bridge-only change (orientation-only Imu at 50 Hz from STATE).

**Drive mux (inside the bridge):**
- Any `/teleop/cmd_vel` message (zero or not) puts the mux in **TELEOP for 3.0 s after the last teleop message**;
  while TELEOP, `/cmd_vel` is ignored. After 3.0 s without teleop it returns to NAV. A human who stops the robot from
  teleop therefore keeps it stopped for 3 s; to stop it for longer, cancel the Nav2 goal or press the e-stop.
- Each twist (teleop or nav) older than 0.5 s counts as zero.
- The current source is published in `RobotStatus.drive_source` (NONE = no fresh twist from either).
- Demo teleop: **teleop_twist_joy with `enable_button` (deadman)**; the keyboard is for the bench only.
- Linear speed is clamped to `max_lin` 0.35 m/s (nav2 itself is configured to 0.25 m/s) and angular to 1.5 rad/s
  before conversion to wheel rad/s. Nav2 is configured with **no reversing** (rear-right lidar blind sector): RPP
  `allow_reversing: false` or DWB `min_vel_x: 0.0`.

### 2.4 Frames and TF tree

```
map                                   (slam_toolbox)
 '-- odom                             (bridge, 50 Hz; param publish_odom_tf)
      '-- base_footprint              floor, under the drive-axle midpoint (= spec.py origin)
           '-- base_link              +0.045 z (axle height)                         [fixed, URDF]
                |-- left_wheel_link   (0, +0.190, 0)  axis +y                         [continuous]
                |-- right_wheel_link  (0, -0.190, 0)  axis +y                         [continuous]
                |-- laser             (0.212, 0, 0.140)  yaw = param laser_yaw         [fixed]
                |-- imu_link          (-0.038, 0.005, 0.075) BNO085 chip axes          [fixed]
                |-- cliff_tof_link    (0.230, 0, 0.022)  x pointing down (pitch +pi/2) [fixed]
                |-- mast_link         (-0.110, 0.165, 0.065)  2040 mast foot           [fixed]
                |-- lift_link         origin (-0.110, 0.125, -0.045), axis +z, q = z_arm [lift_joint]
                |    '-- arm_link     origin (0, -0.385, 0), axis -y, q = reach          [arm_joint]
                |         |-- (arm_stage2_link, mimic, only if two-stage)
                |         '-- gripper_tcp      x = approach (ROS -y), z up: rpy (0,0,-pi/2) [fixed]
                |              |-- gripper_tof_link (-0.040, 0, 0) in gripper_tcp           [fixed]
                |              |    '-- gripper_tof_optical_frame                          [fixed]
                |              '-- left_finger_link / right_finger_link  (+-gap/2, visual) [gripper_joint, mimic]
                '-- head_pan_link     origin (-0.110, 0.165, 1.065), axis +z, rpy (0,0,-pi/2) so x = look direction [head_pan_joint]
                     '-- head_tilt_link  (0, 0, 0.125), axis (0,-1,0)                [head_tilt_joint or fixed]
                          |-- head_camera_link         (0.022, 0, 0.030) PLACEHOLDER  [fixed]
                          |    '-- head_camera_optical_frame                          [fixed]
                          '-- thermal_link             (0.020, 0.093, -0.006)         [fixed]
                               '-- thermal_optical_frame                              [fixed]
```

- Offsets are metres relative to the parent, from the rev2 CAD (spec.py, `*_report.json`) converted with 2.1. They are
  **initial values owned by `autocart_description`** and are regenerated (`tools/cad_to_urdf.py` reading
  `cad/src/spec.py` + `cad/out/*_joints.json`) when the lift/arm/head redesign lands. Frame names, parents and joint
  conventions are the contract; numbers are not.
- With q = 0 in `lift_joint`, `lift_link` is on the floor, so `q` equals the spec's `z_arm`. With q = 0 in `arm_joint`,
  `arm_link`/`gripper_tcp` sits at spec `TCP_RETRACTED_X` (CAD x = 260 mm).
- One publisher per dynamic transform: `odom->base_footprint` = bridge, `map->odom` = slam_toolbox, everything else =
  robot_state_publisher from `/joint_states`. No EKF in v1.
- Nav2 and slam_toolbox use `base_footprint` as the robot base frame and `/scan_filtered`.

### 2.5 Services, actions and custom interfaces

Package `autocart_interfaces` (ament_cmake, rosidl):

```
# msg/RobotStatus.msg
uint8 MODE_BOOT=0
uint8 MODE_DISARMED=1
uint8 MODE_HOMING=2
uint8 MODE_ARMED=3
uint8 MODE_ESTOP=4
uint8 MODE_FAULT=5
uint8 MODE_LINK_LOST=255        # set by the bridge, not the ESP
uint8 DRIVE_NONE=0
uint8 DRIVE_NAV=1
uint8 DRIVE_TELEOP=2
builtin_interfaces/Time stamp
uint8 mode
uint8 drive_source              # mux state (2.3)
bool estop
bool link_ok                    # STATE received within 200 ms
bool heartbeat_ok
bool config_ok                  # firmware has the full CONFIG set
bool cliff_override             # override active in firmware
uint16 fault_bits
string[] active_faults          # names from contract 1.5
string[] homed_joints
string[] moving_joints
float32 battery_voltage         # V, 5 s mean
float32 cliff_range             # m, NaN if invalid
bool imu_ok
bool tof_ok
bool thermal_ok
bool thermal_enabled
string firmware                 # "1.1 a1b2c3d4"
uint8 reset_reason
uint32 rx_crc_errors_esp
uint32 rx_crc_errors_host
uint32 rx_seq_gaps_host
float32 link_rtt_ms             # from cmd_seq echo, 1 s mean

# msg/Fault.msg
builtin_interfaces/Time stamp
uint16 code
string name
string joint                    # "" if none
bool active
int32 data

# action/MoveJoints.action
string[] joint_names
float64[] positions             # SI, same units as /joint_states
float64[] max_velocities        # optional, empty or 0 = default
float64 timeout                 # s, 0 = auto (distance / vmax * 1.5 + 2)
---
int8 SUCCESS=0
int8 INVALID_JOINT=1
int8 OUT_OF_LIMITS=2
int8 NOT_HOMED=3
int8 NOT_ARMED=4
int8 ESTOP=5
int8 TIMEOUT=6
int8 PREEMPTED=7
int8 FAULT=8
int8 GRIP_CONTACT=9             # gripper stopped on an object: success for a grasp
int8 error_code
string message
float64[] final_positions
---
float64[] positions
```

| Name | Type | Server | Behaviour |
|---|---|---|---|
| `/autocart/arm` | std_srvs/SetBool | bridge | true = ARM, false = DISARM. Returns after the ESP ACK (<= 400 ms) with the refusal reason (ACK detail) if any. |
| `/autocart/home` | std_srvs/Trigger | bridge | **Returns immediately**: success=true, message "accepted", or false with the reason (not ARMED, e-stopped...). Progress: `mode == HOMING` and `homed_joints` in `/autocart/status`. Cancel = DISARM. Apps use `autocart_apps.util.wait_homed(node, timeout=120.0)`. |
| `/autocart/clear_fault` | std_srvs/Trigger | bridge | ACTION CLEAR_FAULT |
| `/autocart/set_thermal` | std_srvs/SetBool | bridge | ACTION THERMAL (fails until thermal is implemented) |
| `/autocart/cliff_override` | std_srvs/SetBool | bridge | true = set CMD flags.bit1 for **5.0 s**, then auto-clear; false = clear now. Used only by an app or operator crossing an elevator sill (1.6). |
| `/autocart/move_joints` | autocart_interfaces/action/MoveJoints | bridge | **Per-joint ownership:** each joint is owned by at most one active goal. A new goal preempts (PREEMPTED) only the active goals that share at least one joint with it; goals with disjoint joint sets run concurrently (CMD already carries every target with a mask). So 10 Hz head-pan tracking goals preempt only the previous pan goal, never a running lift/arm/gripper goal. Tolerances: lift/arm 1 mm, pan/tilt 0.01 rad, gripper 2 mm or contact. Joints not named keep their last target. All goals abort with ESTOP / NOT_ARMED on those events; a goal aborts with FAULT if one of its joints gets a fault (e.g. UNEXPECTED_SWITCH). Stepper targets of an aborted/cancelled goal's joints are held (mask bit cleared). |
| `/navigate_to_pose` etc. | nav2 standard | nav2 | unchanged nav2 interfaces |

**Bridge threading:** (1) serial reader thread (decode, publish via thread-safe publishers); (2) **CMD sender thread**
with its own `time.monotonic()` 20 ms schedule, reading a lock-protected "latest targets" struct; it never waits on
rclpy, so a busy executor cannot trip the ESP heartbeat; (3) a `MultiThreadedExecutor` with a `ReentrantCallbackGroup`
for subscriptions, services and the action server.

### 2.6 Timestamps

The bridge keeps `offset = min(ros_now_at_rx - esp_t)` over a sliding 10 s window (unwrapped `t_us`) and stamps every
message from the ESP as `esp_t + offset`. Works unchanged with `/clock` in sim (the emulator's `t_us` is sim time).
Odometry uses `esp_t` differences only.

### 2.7 Odometry (bridge)

- Diff drive: `wheel_radius 0.045 m`, `track 0.380 m`, `counts_per_wheel_rev 8384` (16 PPR x 4 x 131; **measure on day
  2**: 10 wheel turns by hand, then a 3 m straight line + 10 spins on the floor; correct radius and track).
- Heading `odom_yaw_source: imu` (default): heading is the **integral of per-sample yaw deltas from the active source**
  (never "RVC yaw minus first sample"), so switching IMU <-> wheels causes no jump. Per STATE sample (20 ms): use the RVC
  yaw delta if `imu_ok` and |delta| <= 10 deg (500 deg/s, far above the 86 deg/s robot limit), else the wheel delta
  for that tick (absorbs BNO085 recalibration jumps). After `imu_ok` has been false for 100 ms the source is wheels until
  it has been true for 1 s. `twist.angular.z` comes from the same delta.
- Covariance: pose xy 0.01, yaw 0.02 (imu) / 0.05 (wheels); twist vx 0.01, wz 0.02.

### 2.8 Scan masking (`scan_mask` node)

- Body sectors (mast, basket, e-stop) come from `config/scan_mask.yaml` (generated by a calibration mode on the real
  robot). Param `mask_mode: nan | crop`, default `nan` (masked beams = NaN; Nav2 costmaps ignore NaN).
- **Day-1 sim test decides the mode:** drive past a wall on the masked side and inspect `/map`. If slam_toolbox paints
  free "spokes" through the masked sectors, switch to `crop`: publish only the largest contiguous clear arc
  (angle_min/angle_max adjusted, blocked beams dropped). An interior notch inside that arc is filled with NaN, or with a
  value below `range_min` if NaN still paints; keep whichever leaves `/map` clean. It is a param change, not an
  interface change: topic, type and frame stay the same.

---

## 3. Simulation parity

**Rule: the sim must expose exactly the same ROS interface as the hardware bridge.** It is met by construction:

1. **The bridge is the same process.** `sim.launch.py` starts the unmodified `autocart_bridge` with
   `port:=/tmp/autocart_esp32_sim`. Nothing in the bridge may branch on "sim"; there is no `sim` parameter.
2. **One sim process, `autocart_sim`** (executable `autocart_sim`, Python, MuJoCo 3.3.x): one `mjModel`/`mjData`, one
   stepping thread, one `/clock`. Inside it, as classes: `Esp32Emulator` (opens a pty pair, symlinks the slave to
   `/tmp/autocart_esp32_sim`, imports `autocart_bridge.protocol` so both sides share one encoder/decoder), `LidarSim`,
   `CameraSim`, and the `/sim/*` services. It creates the rclpy nodes `lidar`, `head_camera` and `sim` in that one
   process so node names match hardware.
3. **Emulator fidelity is capped** (it is not a second firmware): the 1.4 mode machine, heartbeat, e-stop (via
   `/sim/estop`), CONFIG/config_ok, HELLO/HELLO_REQ, ACK, homing against switches at the 1.8 trip points, soft limits,
   position-controlled lift/arm/pan with velocity and acceleration limits, a velocity-servo wheel model (no PI
   emulation), wheel encoder counts, RVC yaw from the body, cliff range from a downward ray, TOF depth from rays.
   **Not in v1:** gripper contact dynamics (gap follows the target; `grip_flags.contact` only when a scripted object is
   between the fingers), drive stall/overload, thermal (send nothing; HELLO bit4 = 0). Every emulator timeout runs on
   sim time.
4. **Sensors not on the ESP32** use the hardware node names, topics, types, frames and metadata: node `lidar` -> `/scan`
   (frame `laser`; angle_min/max, increment, range_min/max and beam count copied from a recorded real C1 scan in
   `autocart_sim/config/c1_scan_meta.yaml`), node `head_camera` -> `/head_camera/image_raw` + `camera_info` (same
   resolution and frame). Headless GPU rendering on gpu-4090 per the dev-machine notes (`import mjgl`, explicit
   cameras).
5. **Sim-only extras live under `/sim/*` only:** `/sim/estop` (SetBool, simulated VSW to 0), `/sim/reset` (Trigger),
   `/sim/spawn_item` (later). Nothing outside `/sim/*` and `/clock` may exist in sim only.
6. **Parity check** `sw/tools/check_parity.py`: dumps topic names+types, service names+types, action names+types and the
   TF frame set (from `/tf` + `/tf_static` for 5 s) and diffs sim vs robot, excluding `/sim/*`, `/clock` and the `sim`
   node's parameter services. Names, types and frames only; no rate checks and no CI snapshot until after the demo.
   Must print an empty diff before any app is demoed.
7. If the sim backend later changes (e.g. Gazebo via ros_gz), only `autocart_sim` changes; points 1-6 still hold.

---

## 4. Packages and launch structure

```
sw/
  CONTRACT.md                     this file
  protocol/test_vectors.json      shared COBS/CRC/struct vectors (firmware native test + pytest)
  firmware/                       PlatformIO project (env: esp32dev with CORE_DEBUG_LEVEL=0, native for unit tests)
    include/autocart_protocol.h   packed structs + static_assert(sizeof) = sizes in 1.2
    lib/link/ (cobs.c, crc16.c)   src/ (main.cpp, safety, control, link, imu, i2c_a, i2c_b)
  tools/check_parity.py  tools/esp_console.py (decode/print frames + raw text rescue)  tools/cad_to_urdf.py
  udev/99-autocart.rules          1.7
  ros2_ws/src/
    autocart_interfaces/          msgs + action (2.5)
    autocart_description/         urdf/autocart.urdf.xacro (args: tilt, arm_two_stage), meshes/, launch/description.launch.py
    autocart_bridge/              protocol.py, transport.py, bridge_node.py, scan_mask_node.py, test/
    autocart_sim/                 autocart_sim.py (ONE process: Esp32Emulator, LidarSim, CameraSim, /sim/*), models/, config/
    autocart_bringup/             launch/*.launch.py, config/{bridge,scan_mask,slam,nav2,camera}.yaml, rviz/
    autocart_apps/                pick_demo, people_guard, util.wait_homed, teleop helpers (consumers only)
```

Launch files (`autocart_bringup/launch/`); every "core" file is shared verbatim between hw and sim:

| File | Starts | Args |
|---|---|---|
| `description.launch.py` (core) | robot_state_publisher with the xacro | `tilt:=true`, `arm_two_stage:=false`, `use_sim_time` |
| `bridge.launch.py` (core) | `autocart_bridge` node `bridge` + `scan_mask` node | `port`, `baud:=921600`, `use_sim_time` |
| `hardware_sensors.launch.py` (hw only) | sllidar_ros2 as node `lidar` (`/dev/autocart_lidar`, 460800, frame `laser`), v4l2_camera as node `head_camera` | |
| `sim_world.launch.py` (sim only) | the single `autocart_sim` process (nodes `sim`, `lidar`, `head_camera`; `/clock`) | `world:=store_mock`, `headless:=true` |
| **`robot.launch.py`** | description + hardware_sensors + bridge(`port:=/dev/autocart_esp32`) | `tilt` |
| **`sim.launch.py`** | description + sim_world + bridge(`port:=/tmp/autocart_esp32_sim`), all `use_sim_time:=true` | `tilt`, `world` |
| `slam.launch.py` | slam_toolbox online_async on `/scan_filtered`, base frame `base_footprint` | `mode:=mapping|localization`, `map` |
| `nav.launch.py` | nav2_bringup `navigation_launch.py` with `config/nav2.yaml` (0.25 m/s, no reversing) | `use_sim_time` |
| `teleop.launch.py` | teleop_twist_joy (with `enable_button`) or keyboard -> `/teleop/cmd_vel` | `device:=joy|keyboard` (default joy) |
| `demo.launch.py` | robot or sim + slam(localization) + nav + `autocart_apps` | `sim:=false` |

Usage: `ros2 launch autocart_bringup robot.launch.py` on the robot, `ros2 launch autocart_bringup sim.launch.py` on any
laptop or gpu-4090; then the same `slam`/`nav`/`teleop`/`demo` launches on top. Apps never include `robot` or `sim`
launches themselves.

---

## 5. Ownership (roles; the team assigns names)

| Area | Owner role | Files |
|---|---|---|
| Firmware + `autocart_protocol.h` + `lib/link` | firmware | `sw/firmware/` |
| Bridge, protocol.py, interfaces, bringup core, parity tool, udev | bridge/integration | `autocart_bridge`, `autocart_interfaces`, `autocart_bringup`, `sw/tools/`, `sw/udev/` |
| URDF, CAD->URDF numbers | description (with the CAD owners) | `autocart_description`, `tools/cad_to_urdf.py` |
| Simulator | sim | `autocart_sim` |
| SLAM/Nav2 configs, apps | navigation/apps | `config/slam*.yaml`, `config/nav2.yaml`, `autocart_apps` |

`protocol/test_vectors.json` is co-owned by firmware and bridge; either may add vectors, both must pass.

## 6. Acceptance tests for this contract

Run each against the emulator first (day 1), then the hardware.

1. `pytest autocart_bridge/test` and `pio test -e native` pass all `test_vectors.json` cases (every type, CRC check
   value 0x29B1, a frame containing 0x00 bytes, a 254-byte frame).
2. Fuzz: 100 000 random-corrupted frames into the decoder, zero accepted.
3. HIL soak: ESP32 alone, 10 min at 921600: zero CRC errors either way, rates within +-5 %, `link_rtt_ms` p99 < 30 ms.
   Port test of 1.7: 10 open/close cycles, no reset.
4. Heartbeat and hang: wheels on blocks at 5 rad/s, (a) `kill -9` the bridge: encoders stop within 300 ms + ramp;
   (b) hang `control_task` (debug ACTION in a test build): wheels stop within 500 ms (task watchdog reset, pins LOW).
5. E-stop: press the button: `/estop` true and every MoveJoints goal aborted with ESTOP within 100 ms. Release and ARM:
   `lift_joint` still in `homed_joints`, arm and pan not.
6. Concurrency: pan goals streamed at 10 Hz while a 300 mm lift move runs: the lift goal ends **SUCCESS**.
7. Teleop: with a Nav2 goal active, send one zero teleop twist: the robot stays stopped for >= 2.9 s, `drive_source`
   = TELEOP, then NAV.
8. Cliff: block-on-drop with 3 samples; with `/autocart/cliff_override` true the robot crosses a 32 mm gap at
   <= 0.15 m/s; the override is gone 5 s later.
9. Switch noise: arm parked at q = 0 for 10 min with all steppers chopping: no UNEXPECTED_SWITCH, no LADDER_FAULT.
10. Lift: 10 full-stroke cycles at the firmware cap (50 mm/s for the 48 mm/s TR8x8 default, no faster on 12 V; 15 mm/s
    with the TR8x2) with the arm loaded: no lost steps (re-home error < 0.1 mm from the LOG line), no audible screw whip.
10b. Lift e-stop (rev C8): ESTOP with the lift stationary at 0.8 m: the lift holds and stays homed; after release +
    ARM a lift move needs no HOME. Power loss (J1 out) with the lift at 0.8 m: lift un-homed, drop ~0.2 m/s (TVS).
11. Odometry: 10 spins in place returns within 3 deg; forcing `imu_ok` false then true shows no heading step.
12. Parity: `check_parity.py` prints an empty diff between `sim.launch.py` and `robot.launch.py`.

## 7. Changes from v1.0

IMU frame folded into STATE (+6 B) and `/imu/data` dropped; cliff override (CMD bit1, service, 3-sample drop);
CONFIG 12-19 calibration keys and ARM refused until config_ok; HELLO_REQ action; homing q = 0 off the switch, 5-sample
debounce, UNEXPECTED_SWITCH non-latching, LADDER_FAULT after 100 ms; lift stays homed through e-stop (TR8x2 only; superseded by section 11), RTC retention
for the lift only; default lift speed 12 mm/s (cap 20; TR8x8 since section 11: 48, cap 60); 200 ms task watchdog; port-open no-reset rule; non-blocking
home service; per-joint MoveJoints preemption; 3 s teleop latch + `drive_source`; dedicated CMD sender thread;
integrated-delta heading; scan mask mode test; single sim process with capped fidelity; check_parity names/types/frames
only; thermal deferred.

## 8. Close-out notes (2026-11-22, integration close-out; PROTO stays 1.1 until the elbow lands)

Applied:
- Limits: `arm_max` 0.339 (fw `ARM_MAX`, bridge `arm_max_fallback`, xacro default, CAD URDF), `gripper_gap_max` 0.107 (fw, bridge, xacro), `lift_max` **0.960** (fw `LIFT_MAX`, bridge) until the mast top hard stop is re-placed (videos issue #11: the arm bracket reaches the top cap 3.4 mm before the 985 stop), `pan_limit` 2.269.
- Firmware interlocks (spec `SAFETY_INTERLOCKS`, native test `test_closeout_drive_interlocks`): base speed clamped to 0.20 m/s whenever `lift_pos` > 0.320; **no base motion** while `lift_pos` > 0.45 AND `arm_pos` > 0.05; tilt guard outside the travel pose 4 -> 2 deg.
- Cliff ToF removed: firmware `CLIFF_FITTED_DEFAULT = false`, so `F_CLIFF` / `F_CLIFF_STALE` are never raised and forward motion is no longer blocked by a missing sensor. `/cliff/range`, `cliff_tof_link`, section 1.6 cliff override: **not used** on this robot. `F_TOF_ERR` stays set (no gripper ToF) and is informational only; `/gripper/tof/depth` and `/thermal/image` are not published.
- `description.launch.py` takes `urdf_source:=xacro|cad`; `robot.launch.py` (hardware) uses `cad` = `autocart_description/urdf/autocart.urdf` generated by `cad/src/assembly.py robot`; the sim twin keeps the xacro until perception is re-checked on the CAD head frames. `meshes/` is now installed.

Open (owners in `plan/crosscheck.md` / `plan/build_plan.md`):
- **Elbow joint** (MG90S on GPIO19 / J5:12, 0 or 180 deg): needs a joint id + CMD field + HELLO bit -> PROTO 1.2, bridge `MoveJoints` support, URDF `elbow_joint` + 130 mm forearm, mission sequencing (out after park, back to 180 only after retract, swing only with lift >= ~0.45). The ESP32 `i2c_b` task must be deleted at the same time (GPIO19 is now PWM_ELBOW).
- **Wrist camera** `/wrist_camera/image_raw` (+ `camera_info`), usb_cam, frame `wrist_camera_optical_frame` on the forearm.
- Person safety must not depend on YOLO: Nav2 Humble `collision_monitor` (stop + slowdown polygons in front of the footprint) - e2e scenario 2c is the regression test.
- Launch-time guard: on hardware nothing subscribes to `/e2e/*`; `/people/nearest_distance` must have a real publisher or be declared absent.
- Arm re-home after every sill (IMU pitch-rate event or Nav2 sill-zone exit); scan gating when |pitch| > 0.8 deg; square staging waypoint (<= 15 deg) for thresholds and elevator.


## 9. PROTO 1.2 (2026-11-22): elbow, ladder B, strapping-free pins, interlocks

Frame sizes are unchanged; old 1.1 bridges misread only the renamed fields. Files: `fw/include/autocart_protocol.h`,
`autocart_hw_bridge/protocol.py` (+ `test/test_vectors.json` regenerated), `elec/pinmap.json` rev C3.

| Item | 1.1 | **1.2** |
|---|---|---|
| Axis 3 (`joint_mask`/`homed_mask`/`moving_mask` bit 3, FAULT.axis 4) | head tilt (never fitted) | **elbow** (`elbow_joint`) |
| CMD field 6 / STATE field 10 | `tilt_pos` | **`elbow_pos`** (rad, 0..pi). STATE: the ramped command; **NaN = unknown** (no pulse since boot / e-stop); the bridge then omits `elbow_joint` from `/joint_states` |
| HELLO features bit0 | FEAT_TILT | **FEAT_ELBOW** |
| CONFIG 11 | tilt_rate | **elbow_rate** (rad/s, 0.2..2.618) |
| CONFIG 20-25 | 20-23 proposed | 20-23 pan, **24 `elbow_us_0`, 25 `elbow_us_180`** (feeler calibration, R-E3). Optional: ARM needs 1-19 |
| STATE `cliff_mm` | cliff range | **`ladder_b_mV`** (GPIO14: LIFT_NUT_SEATED 2.2k + ELBOW_STOWED 4.7k, same bands as the home ladder) |
| STATE `switch_bits` | bit0 lift, bit1 arm | + **bit2 NUT_SEATED, bit3 ELBOW_STOWED** (1 = OK), bit6 ladder B out of range, bit7 ladder A out of range |
| fault bit 11 | TOF_ERR | **NUT_SEPARATED** (non-latching: lowering refused while the lift nut is unseated) |
| fault bit 12 | THERMAL_ERR | **ELBOW** (latching; data 1 = stow not confirmed by ELBOW_STOWED within 2.5 s = fuse sheared?, 2 = switch opened while stowed). CLEAR_FAULT refused while ELBOW_STOWED is open |
| health bit3 | TOF_OK | **OVERRIDE_NUT** (warning: show it) |
| ACTION 8 | - | **OVERRIDE**, arg 1 = NUT_SEATED: lowering ignores the nut switch until power-off (logged; actuators R-L3 recovery) |
| ARM refusal detail 6 | - | **elbow unknown and ELBOW_STOWED open**: swing the unpowered forearm to the stow by hand |
| ARM refusal detail 8 (elec rev C7) | - | **stepper drivers not verified**: both TMC2209 are written over UART and read back whenever VM appears; ARM waits for it (bridge: retry after 0.1 s), or see FAULT DRIVER |

**Firmware hard interlocks (also in the emulator):**
- Elbow flip starts only with base, lift, arm and pan still, gripper not closing, arm <= 0.05 m, lift >= 0.45 m
  (`elbow.swing_lift_min`), both steppers homed; then it runs to its end (ramp <= 150 deg/s, 10 rad/s^2, + 0.3 s settle) and
  every other axis waits. A refused flip does not move: MoveJoints times out (the mission never asks for one).
- **Base motion only with the elbow stowed** (commanded pi, settled, ELBOW_STOWED closed) **and no item in the gripper**
  (`grip_flags` holding bit) - actuators R-E5/R-E7.
- LIFT_NUT_SEATED open: a lowering move is stopped within the 25 ms debounce and refused; raising is allowed.
- Brake (IN1 = IN2 = HIGH) only below 0.10 m/s, coast above (R-D6); DRIVE_OVERLOAD after 1 s (R-D2).
- Tilt guard compares against a pitch/roll baseline zeroed at ARM (only if |pitch|,|roll| <= 4 deg; elevator CR-E6).
- The elbow pulse is kept through DISARMED and FAULT (no feedback pin: the angle must stay known); ESTOP drops it.

**Mission (autocart_mission):** elbow stowed for every drive, nudge and LOOK; out in LIFT (arm in, lift at the swing
height; grasps up to 0.05 m below it swing first, then lower; lower ones are skipped `too_low_for_elbow`); LOWER =
swing height + stow; DROP = arm to the next spread drop point `drop_reaches` (0.09 / 0.165 / 0.24), lower to `drop_lift`,
release, retract. TCP height = lift - `tcp_drop` (0.060). Never drives or nudges while holding.

**Person safety without a detector:** lidar corridor ahead of the bumper (x > 0.245, |y| <= 0.25): SLOW at 1.5 m,
**HOLD at 0.6 m** (mission SafetyMonitor, base motion only; also the `speed_governor` for Nav2 goals sent without the
mission). Demo rule: park / approach goals >= 0.85 m from a wall straight ahead. collision_monitor stays the last stage.

**Elevator:** `/autocart/elevator_cross` (std_srvs/SetBool; true = enter from the staging pose facing the door, false =
exit from the turn point facing out). RECIPE of `sim/reports/elevator.md` rev B in `autocart_mission/elevator.py`:
skew -10 / +10 deg (+-3), 0.30 m/s heading hold, never stops on the sill, progress 3 cm / 1.4 s -> back off 0.55 m at
0.15 m/s (the one scripted reverse, CR-E8) -> retry (2), turn 180 in the cab; refused below 12.0 V, with the arm out, the
elbow out or the gripper closed; inside the cab the corridor HOLD is 0.25 m. Never calls the cliff override (CR-E7).

**Removed:** cliff ToF (`/cliff/range` no longer published, `cliff_override` kept only for the optional sensor), gripper
ToF (firmware sends no TOF frames; `/gripper/tof/depth` only from the emulator), head tilt.

**Review 2026-11-22 (rev C3 close):**
- **Grasp path = head-camera AprilTag only.** `mission.tof_align: false` (default): ALIGN takes the tag reach, no ToF wait,
  no preflight ToF capture; `ros_robot` no longer subscribes to `/gripper/tof/depth`. perception.launch no longer starts
  `tof_align`; `cliff_guard` defaults to false (sensor removed).
- **Wrist camera = operator view only:** `hardware_sensors.launch.py` node `wrist_camera` (v4l2_camera, 320x240 @ 10 fps,
  `/wrist_camera/image_raw`, respawn 5 s, `wrist_camera:=false` drops it), udev `/dev/autocart_wrist_cam` by port. No node
  depends on it; preflight only notes it missing.
- ELBOW_STOWED debounce: **50 ms closing, 200 ms opening** (a lever bounce on a sill never latches ELBOW data 2 or stops
  the base).
- CONFIG 24/25 defaults **855 / 2145 us** (3 deg inside both hard stops; `sw/constants.yaml` -> params_gen.h, bridge.yaml,
  protocol.py). Calibrate by feeler before the first ARM with the forearm on.
- ARM refusal detail 6 is modelled in the emulator too (e-stop drops `elbow_known`; ARM needs ELBOW_STOWED closed). The
  mission shows the refusal as `status.operator_hint` (red line on the order page) and stays PAUSED until the next Resume.
- SIL program: `pio run -e sil` -> `fw/.pio/build/sil/program` (unit tests cannot overwrite it); the bridge launch test
  looks there first.

## 10. v1.3 (2026-11-22): swappable end-effector module, SO-100 default

**One switch:** `end_effector:` in `sw/constants.yaml` (`so100` default, `elbow` = REV5.1 fallback). `sw/tools/gen_constants.py`
writes it into `autocart_mission/config/mission.yaml` (`end_effector`), `autocart_description/config/end_effector.yaml`
(the module `robot.launch.py` / `sim.launch.py` bring up; NO launch override: `end_effector:=<other>` is refused), the
bridge `config.end_effector` (CONFIG 26) and generates `autocart_description/urdf/autocart_so100.urdf`,
`autocart_so100/config/so100.yaml` and `autocart_so100/autocart_so100/constants_gen.py` (stow poses, item rule, dock
band, sag). Switch = `sw/tools/switch_module.sh so100|elbow` (edit, regenerate, `--check`, colcon build), then restart
bridge + driver + mission. The mission compares its module with the bridge's CONFIG 26 at PREFLIGHT ("module mismatch",
abort); the firmware refuses ARM (detail 7) if CONFIG 26 differs from the fitted module. Both modules bolt to the same
carrier interface and use the same stage, lift, cables and connector; nothing else changes on the ESP32 side except
CR-FW1/FW2 below. The elbow path (sections 2.2, 9) is untouched and still tested (`bench_integration.sh` runs it).

**Package `autocart_so100`** (ament_python; numpy + pyserial, no vendor SDK):

| Interface | Type | Notes |
|---|---|---|
| node `so100_driver` | `ros2 launch autocart_so100 so100.launch.py [fake:=true]` | Waveshare Bus Servo Adapter (A), `/dev/autocart_so100`, 1 Mbps, IDs 1-6 = shoulder_pan .. gripper; 50 Hz sync read |
| `/joint_states` | sensor_msgs/JointState | `so100_shoulder_pan`, `so100_shoulder_lift`, `so100_elbow_flex`, `so100_wrist_flex`, `so100_wrist_roll`, `so100_gripper` (rad, URDF convention) |
| `/so100/follow_path` | **autocart_interfaces/FollowJointPath** (new action) | joint path N x len(joint_names) (row-major), joint-synchronised linear interpolation, ramped; codes = MoveJoints + `OVERLOAD` 10, `WORKSPACE` 11; result `point_index` = last point reached (a HOLD resends the rest) |
| `/so100/enable` | std_srvs/SetBool | true: torque on at the present position (Torque_Limit, Acceleration, Goal = Present, Torque_Enable); clears a latched fault. false: limp |
| `/so100/stop` | std_srvs/Trigger | freeze (goal = present for the arm; the gripper keeps a close goal), abort the path |
| `/so100/powered` | std_msgs/Bool | bus answering |
| `/so100/status` | std_msgs/String JSON 5 Hz | enabled, gate, fault, volt, seated, holding, load %, load model %, max load-over-model % (R3 log), load warnings, speed, temperature, torque limits |
| `so100_calibrate` | CLI | `scan` (day-0 ID/voltage gate), `pose-b`, `record A|B`, `solve`, `check`, `write-limits --yes` |
| node `head_driver` (rev C10, section 15) | `ros2 launch autocart_so100 head.launch.py [fake:=true]` | the head pan on its OWN bus: 2nd Waveshare adapter, `/dev/autocart_head`, ID 7 (never 1-6). Not part of the arm bus |

**Driver hard rules** (same for teleop and missions): no bus write while the servos do not answer or before enable;
gate = ESP32 ARMED/HOMING and no e-stop, 10.5 V < V < 13.8 V, calibrated; gate closing freezes and aborts; R1 workspace
(TCP <= 230 mm from the shoulder-lift axis, <= 1050 mm above the floor) REJECTS a path (`WORKSPACE`; also when
lift_joint is older than 1 s); R3 Present_Load watchdog (Present_Load is drive duty: evaluated only below 0.2 rad/s; >
gravity model + 30 % of stall for 0.2 s -> `load_trip_action` **warn** (default until the day-1 load log sets the
threshold) or **freeze** (`OVERLOAD`, latched, torque stays on)); a freeze never relaxes a grip (the gripper keeps its
close goal); Torque_Limit pan 35 %, wrist roll 50 %, gripper 50 % for the close and 25 % once it stalled on an item,
lift/elbow/wrist-flex 50 % unless a grasp is reported, 30 % everywhere while seated and idle; Acceleration 20;
ground-fault guard |V_servo - V_battery| > 1 V while moving -> limp + fault.

**Calibration:** `so100_calib.json` = per joint `raw_A`, `q_A`, `sign`, raw range; `q = q_A + sign (raw - raw_A) 2 pi/4096`.
Pose A = the rest = the stow CONTACT pose spec `SO100_STOW_Q_RAD` (0, 0.10, 0, 0.96, 0: knuckle on the deck rest pad,
SO100_STOWED lever pressed; rev 3), pose B = `so100_calibrate pose-b` (pan +90, links horizontal, roll +90, jaw open). A
template file (`calibrated: false`) and a file whose pose A differs from the current stow make the real driver refuse
torque. The chains leave from the contact pose and return to the commanded stow `SO100_STOW_CMD_Q_RAD` (0, 0.09, ...).

**URDF:** `autocart_so100.urdf` = the CAD URDF minus `elbow_joint`, forearm, `gripper_joint`, fingers and wrist camera, plus
`so100_mount_joint` (fixed, `arm_link` -> `so100_base`, xyz 0 0.2642 0.132, rpy 0) and the vendor SO-100 subtree (links
`so100_<link>`, meshes `meshes/so100/`, Apache-2.0); `gripper_tcp` in `so100_gripper` at (-0.017, -0.088, 0).

**Mission (`so100_mission.py`, same states and phases):** LOOK with the arm seated and the lift down; R8 re-dock when the
measured face is outside the rev 3 band 410..425 mm (-10..+5, 2 tries); an item tag on a bay without lip tags is refused
(`no_lip_tag`); R5 rev 3 item rule from shelf stocking metadata (`slots: {tag: {mass, depth, size: [w, d, h], tag_on:
lip|item}}`, mass and size REQUIRED; 0.25 kg <= 100 mm, 0.05 kg 100-150 mm; d 25..60, w <= 100, h 60..(120 - R7 loaded
sag) mm), checked at order submit (400) and with the measured depth; R7 sag offsets `sag_empty_mm` / `sag_loaded_mm`
[front, deep] (grasp z / item clearance; loaded 10 mm until measured); the verified chain (`autocart_so100.chains`,
cad/so100/B_final/paths_b.py algorithm, envelope depth 50-150, shift -10..+5, lateral +-15, drop x 150-290, R1 checked on
every sample at build time) split over LIFT .. DROP; undo before the close, finish forward after it; an SO-100 driver fault
(OVERLOAD, undervoltage, ground fault) is a STOP with an operator hint, Resume re-enables (`/so100/enable`) and the chain
is undone / finished; the lift moves only at stage <= 0.150 and never up with the TCP in the bay (R9); the base
drives / nudges only with the arm seated and no item. The elbow mission class is unchanged.

**PROTO 1.3 bridge side (fw/include/autocart_protocol.h 1.3, additive):** `protocol.py` PROTO_MINOR 3, CONFIG 26
`end_effector` (0 so100 / 1 elbow, REQUIRED for config_ok; `bridge.yaml config.end_effector` is generated from the switch),
ARM refusal detail 7 (module mismatch), `SW_SO100_STOWED` (= bit 3; rev C8: never set), `FLAG_TCP_CLEAR` 0x04 (rev C8: set by
the bridge while the so100 driver reports the arm seated, section 13; the chains lift only seated at r 150 or downward). `test_vectors.json` regenerated. The emulator / sim twin accept CONFIG 26 but still model
the elbow module (no FW2 / R9 / SO100_STOWED there; the SIL test `bridge_fw_sil_so100_launch.py` covers FW2 on the real
firmware). Joint-limit check tolerance 1 um (HELLO arm_max is a float32: 0.339 arrives as 0.33899998).

**Change requests to other streams (not done here):** CR-FW1 (HELLO grip = 0, FEAT_ELBOW = 0, ARM refusal 6 = SO100_STOWED
open, switch bit 3 renamed), CR-FW2 (lift only at r <= 0.150 and R9 in firmware/bridge), E4 udev/USB port, CAD-1 deck +
rest (the stow pose q_A comes from it; resolved: spec `SO100_STOW_Q_RAD` rev 2 is authoritative and
`gen_constants.py` asserts it).

## 11. Lift screw TR8x8 (2026-11-23). **Rev C8: the e-stop no longer loses the lift position (section 13)**

User decision (spec.py "LIFT SCREW -> TR8x8"): the lift screw becomes a **TR8x8** (lead 8 mm, 4-start, NOT
self-locking) for 4x speed at the same motor rpm. The TR8x2 stays on the Build18 order as the fallback.

- **One switch:** `lift_screw: tr8x8 | tr8x2` in `sw/constants.yaml`. `gen_constants.py` merges `lift_screws[lift_screw]`
  (lead, steps/m, vmax, cap, accel, homing speed, self-locking) into the `lift:` block and every consumer (fw
  `params_gen.h` incl. `G::LIFT_SELF_LOCKING`, bridge CONFIG 4 / 19, mission, URDF, emulator). Keep `spec.py
  LIFT_SCREW_CHOICE` equal to it (checked by `test_spec_consistency.py`). After switching: regenerate, re-flash the
  firmware, restart the bridge, and fit the matching screw.
- **Numbers (TR8x8):** 200 steps/mm, 48 mm/s ship (360 rpm, 9.6 kHz: the old step rate), cap 50 mm/s (no faster on 12 V, sim/reports/lift_tr8x8.md), 0.10 m/s^2,
  homing approach 24 mm/s. Wire protocol unchanged (PROTO 1.3): only CONFIG 4 / 19 values and the homed rule change.
- **Power-off (superseded by rev C8, section 13):** ~~coil-short brake, every ESTOP un-homes the lift~~. Rev C8: no
  brake; the lift driver is on the always-on bus and holds through an e-stop; a power loss un-homes it (TVS-braked drop).
- **Recovery:** release, ARM, HOME: the bridge HOME service homes the un-homed axes (stage first, then lift down to the
  switch, ~30 s from the top). The mission restarts the item from its safe point with absolute targets, so nothing else
  changes. With the SO-100 the arm must be seated before the stage / lift HOME (rev C8: the mission's encoder check, not a
  firmware switch), so the lift never descends with it out.


## 12. Wrist camera on the SO-100 (2026-11-23): optional, both modules

User decision: a user-owned USB hub frees a laptop port, so the 38 x 38 UVC wrist camera comes back on the SO-100 gripper
(`cad/src/arm_so100.py` rev 3; `elec/electrical_design.md` rev C6 section 21). Supersedes the "operator view only, 320x240,
`/dev/autocart_wrist_cam` by port" note of section 9 and "minus ... wrist camera" in the section 10 URDF line.
- **Topic / frame:** `/wrist_camera/image_raw` (+ `camera_info`), frame `wrist_camera_optical_frame`. so100: on
  `so100_gripper` via `wrist_camera_link` (generated by `gen_constants.py` from `constants.yaml wrist_camera.so100_frame`,
  numbers from `cad/out/arm_so100_joints.json sensors.wrist_camera`); elbow: on `forearm_link` as before.
- **Launch:** `hardware_sensors.launch.py` takes on/off, device, size and fps from the generated `end_effector.yaml`
  (`wrist_camera`, `wrist_camera_device` = `/dev/autocart_wristcam`, 640x480 @ 15 fps); `wrist_camera:=false` drops it.
- **Optional by contract:** `wrist_camera.required: false` (asserted by `gen_constants.py`). No mission / perception node
  waits for it; without it the pick is the head-camera tag + R7 sag offsets (unchanged). Preflight notes it missing.
- **USB:** hub port 2 'WRIST' (SO-100, J18) / hub port 1 'ARM' (elbow, J17); the SO-100 bus adapter is on hub port 1. A hub
  dropout is a `so100_driver` comm loss (section 10 rules: servos hold, `/so100/powered` false, mission stops) plus a lost
  wrist view; the ESP32 heartbeat link and the lidar are on direct ports.

## 13. Elec rev C8 (2026-11-23): no lift brake, no stow / nut switch, lift + SO-100 hold through an e-stop

User decision (demo: "just the thing working"). `elec/electrical_design.md` rev C8. **No wire change (PROTO 1.3).**

- **Power:** the e-stop relay cuts only the wheels, the head-pan servo buck and the **stage** stepper. The **lift**
  TMC2209 (F3) and the **SO-100** 12 V bus (F7) are on the always-on battery bus.
- **Firmware, e-stop:** ESTOP as before (wheels coast, STEP stops at once, pan servo off); the lift driver keeps VM and
  holds at full current; **a stationary lift stays homed** (un-homed only if it stepped in the last 300 ms). The stage is
  un-homed (its VM is cut). The lift driver is polled through the e-stop and re-configured only after a real VM loss; a
  lift driver that stops answering or reports a reset/fault un-homes the lift (power loss / brownout = re-home).
  F_DRIVER 9 (welded relay) = the **stage** driver still answers > 3 s into an e-stop.
- **SO-100, e-stop:** the bus stays powered; `so100_driver` freezes the running path once (goal = present), keeps the
  torque ON (pose and item held) and writes nothing more until the gate re-opens (re-ARM).
- **Stowed / seated:** no SO100_STOWED switch. `/so100/status` keys `stowed` (= `seated`): every arm joint within
  `so100.stow_tol` of `so100.stow_q`, from the STS3215 encoders. The **bridge** (`autocart_hw_bridge/so100_gate.py`,
  params `so100_seated_interlock`, `so100_status_stale_s` 0.5) sets CMD flag **TCP_CLEAR** while stowed (firmware R9:
  the lift moves UP only with it) and forces the wheel speeds to 0 while not stowed or the status is stale. The
  **mission** checks the same flag before every drive, nudge and before homing the stage (after an e-stop with the arm
  out it asks the operator to seat it: torque off, seat, Resume).
- **Firmware no longer** refuses ARM / HOME for the SO-100 seat (ARM detail 6 is elbow-module only), blocks the base on a
  switch, or raises F_ELBOW with the SO-100. switch_bits bits 2 / 3 / 6 are 0 with the SO-100; STATE `ladder_b_mV` = 0.
- **No nut-separation switch:** F_NUT_SEPARATED is never raised, health bit3 never set, ACTION 8 OVERRIDE answers
  BAD_ARG. Lowering relies on homing + soft limits + stall / timeout.

## 14. Elec rev C9 (2026-12-05): no hardware e-stop

User decision: "lets just unplug battery". `elec/electrical_design.md` rev C9. **No wire change (PROTO 1.3).**

- **Power:** no relay, no e-stop button / J7 harness, no F5, no GPIO35 divider (GPIO35 spare). The drive (F2), servo buck
  + stage TMC2209 (F4), lift TMC2209 (F3) and SO-100 (F7) are all on the always-on battery bus: live whenever J1 is in.
- **Stop:** software STOP / DISARM (mission, web page, bridge), the heartbeat timeout (wheels ramp to 0), or **unplug the
  battery connector J1**. The ESP32 stays on laptop USB through an unplug.
- **Firmware:** MODE_ESTOP and F_ESTOP are never sent; no battery sense: STATE `vsw_mV` = 0, F_BATTERY_WARN /
  F_BATTERY_LOW and ARM details 1 / 3 never sent; drive duty cap = 12.0 V / 14.0 V (`interlocks.drive_v_assumed_mV`).
  F_DRIVER code 9 (welded relay) is deleted. The TMC2209 VM is assumed: a driver that does not answer (battery out) is
  F_DRIVER code 1 (shown while DISARMED, ARM detail 8; latching FAULT while ARMED / HOMING), retried every 2 s and
  re-configured by itself when the battery is back. **Homed:** DISARM / STOP / heartbeat loss keep lift AND stage homed
  (both drivers keep holding); a driver loss (battery out, fuse, reset) un-homes its axis.
- **Bridge (superseded by rev C10, section 15: battery measured again):** `/estop` stays false, `battery_voltage` 0 (unknown), `/battery_state` voltage NaN / `present=false`. The
  mission's `battery_mV()` falls back to the SO-100 bus voltage (`/so100/status` `volt`, F7 on the battery bus); unknown
  -> the elevator battery check is skipped. The so100 ground-fault guard (|V_servo - V_battery|) is skipped (no reference).
- **Emulator / sim:** the plant battery < 10 V = battery unplugged (F_DRIVER 1, lift + arm un-homed); `/sim/estop` (name
  kept) and fake_esp32 SIGUSR1 now pull J1. SIL CtlPkt op 3 is ignored; op 4 = battery unplug.

## 15. Elec rev C10 (2026-12-05): head pan = STS3215 on its own bus; battery sense restored

**No wire change (PROTO 1.3).** `elec/electrical_design.md` rev C10.

- **Hardware:** `head_pan_joint` = Feetech STS3215 **7.4 V version**, ID 7, on the backup arm's Waveshare Bus Servo
  Adapter (A) on the tray, 7.0 V (LM2596 on F4), USB to hub port 3 'HEAD' -> `/dev/autocart_head`. The SO-100 bus
  (`/dev/autocart_so100`, IDs 1-6, 12 V, hub port 1 'ARM') is unchanged and separate. Both adapters are CH343 (same
  VID:PID): `udev/99-autocart.rules` keys BOTH on the hub port path (`ENV{ID_PATH}`), never VID:PID / serial.
- **Firmware:** HELLO bit2 stays 1, **bit5 FEAT_PAN_EXTERNAL (0x20)**; CMD `pan_pos` / `pan_vmax` / `joint_mask` bit2
  ignored; STATE `pan_pos` = 0; CONFIG pan keys accepted and ignored. STATE `vsw_mV` = measured battery (GPIO35 divider;
  0 or < 9000 = not sensed / J1 out); F_BATTERY_WARN / F_BATTERY_LOW are sent again.
- **`head_driver`** (`autocart_so100`, parameters generated from `sw/constants.yaml` `pan:` into `config/head.yaml`):
  position mode via `sts.py`; `ticks = center_ticks + direction * q / (2 pi / 4096)`; targets clamped to +-`pan.limit`
  (2.042); Goal_Speed from `pan.vmax`, Acceleration register `pan.accel_reg`, Torque_Limit `pan.torque_limit_pct`;
  torque on at the present position when the servo answers, relaxed on shutdown. Present_Voltage outside `pan.supply_V`
  (6.0..7.6 V) -> torque off + fault, back on when inside again; ever above 7.6 V -> error log + `overvolt` latched in the
  status. Comm loss: no writes, the last position stays on `/joint_states` (the head holds where it is).

| Interface | Type | Notes |
|---|---|---|
| `/joint_states` | sensor_msgs/JointState, 50 Hz | `head_pan_joint` (rad, URDF) from `head_driver` (the bridge publishes it only without HELLO bit5) |
| `/head/pan_cmd` | std_msgs/Float64 | target rad (clamped); published by the bridge for MoveJoints goals |
| `/head/status` | std_msgs/String JSON 10 Hz | ok, comm, enabled, fault, q, target, moving, volt, max_volt, overvolt, temp |
| `/autocart/move_joints` | MoveJoints (unchanged) | with HELLO bit5 the bridge forwards the `head_pan_joint` part to `/head/pan_cmd` (re-sent every 0.5 s), SUCCESS when `/head/status` q is within 0.01 rad and not moving; FAULT at once (`head: ...`) when `/head/status` is older than 1 s or not ok. A pan-only goal does not need ARMED / homed. `/autocart/status` homed_joints / moving_joints show `head_pan_joint` from the head status |
| `head_calibrate` | CLI | `head_calibrate` (read), `head_calibrate center --yes`: Homing_Offset so the present pose reads center_ticks |

- **Bridge:** no CMD pan (mask bit2 cleared, pan_pos 0), no `head_pan_joint` from STATE, HOME never asks for pan.
  `battery_voltage` / `/battery_state` from `vsw_mV` when >= 9 V (else 0 / NaN, present false). Without HELLO bit5 the
  pre-C10 path (ESP32 pan) is unchanged.
- **Mission:** head pans are best effort (`_pan_to`): a failed pan is a warning, the order goes on with the head where it
  is (navigation, perception, picking continue); `MANIP_JOINTS` = lift, arm (the pan is never homed). `battery_mV()` =
  ESP32 battery when >= 9.0 V, else the SO-100 bus voltage. The so100 ground-fault guard has its reference again.
- **Launch / sim:** `robot.launch.py` starts `head_driver` (`head_port:=/dev/autocart_head`); `sim.launch.py` and
  `fake_robot.launch.py` start `head_driver fake:=true` (ONE `head_pan_joint` publisher) with the emulator / fake_esp32 as
  C10 firmware (`c10:=true` / `--c10`); in MuJoCo the head follows the head_driver's `/joint_states`, so the camera view
  matches TF. The legacy launch tests (`sim_emulator_launch.py` with `c10:=false`, `bridge_fake_esp32_launch.py`) keep the
  pre-C10 ESP32 pan path.

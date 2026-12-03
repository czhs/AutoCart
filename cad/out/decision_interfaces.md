# Decision: software/firmware interfaces contract (FINAL, 2026-11-21)

**Contract:** `sw/CONTRACT.md` (v1.1, PROTO 1.1). It is the only spec builders code against; this note records why it
looks the way it does. v1.0 was reviewed the same day and never implemented; v1.1 is the baseline.

## Choice

1. **Link:** a simple framed binary serial link. **COBS framing + CRC-16/CCITT-FALSE, 921600 8N1 on ESP32 UART0 (USB)**,
   10 fixed-layout message types. One stateless 50 Hz CMD packet carries every target and is the heartbeat. A ~400-line
   rclpy node, `autocart_bridge`, turns it into standard ROS 2 Humble interfaces. **micro-ROS is not used.**
2. **ROS interface:** std/sensor/nav msgs everywhere, plus one small package, `autocart_interfaces`, with 2 msgs and
   1 action (`MoveJoints`, per-joint preemption). Tree per REP-103/105: `map -> odom -> base_footprint -> base_link -> ...`,
   with 5 actuated joints (`lift_joint`, `arm_joint`, `head_pan_joint`, `head_tilt_joint` (optional), `gripper_joint`)
   and 2 wheel joints.
3. **Sim parity by construction:** one `autocart_sim` process (MuJoCo) emulates the ESP32 **at the byte level on a pty**
   and publishes lidar/camera/`/clock` under the hardware node names. The unmodified bridge runs in both cases, so
   topics, frames, units and the safety state machine cannot drift apart. Sim-only extras only under `/sim/*`.
   `check_parity.py` diffs names, types and frames.
4. **Launch:** shared core launches (`description`, `bridge`), one hardware-only and one sim-only sensor launch.
   `robot.launch.py` and `sim.launch.py` differ only in the port and the sensor source.

## Candidates compared

| | A. micro-ROS (serial transport) | **B. COBS+CRC framed serial + rclpy bridge (chosen)** | C. ASCII line protocol | D. ros2_control C++ hardware interface over B's framing |
|---|---|---|---|---|
| Laptop dependencies | micro_ros_agent: **not in the dev RoboStack env (checked)**; Docker or source build on both machines | pyserial 3.5 (present); COBS/CRC hand-written, ~40 lines | pyserial | ros2_control, controller_manager, diff_drive_controller, control_msgs (**control_msgs absent**) |
| Firmware code | micro_ros_platformio static lib, entity create/destroy, agent ping/reconnect state machine, static memory limits | ~150 lines link (COBS, CRC, dispatch, packed structs) | sprintf/strtof parsing; 64-value arrays ~320 chars | same as B |
| Laptop code | 0 bridge lines, but odom/TF/mux logic still has to live somewhere | ~400 lines Python | ~400 lines | ~600 lines C++ plugin + YAML + controllers |
| Failure modes | Agent restart or USB glitch -> firmware must recreate all entities ("works then goes silent"). No debug text: UART0 is the only UART | Resync on the next 0x00; a lost frame is harmless (stateless CMD); LOG frames + raw-text rescue for debug | Boot log and text noise mix with data; no binary-safe arrays | Same as B, plus plugin load / controller switching / RT loop config |
| Sim parity | Sim must reimplement every firmware publisher in ROS | **Byte-level emulator: same bridge, identical interface** | Same as B | gz_ros2_control / mujoco_ros2_control: not in the env |
| Link load | ~10-15 % (XRCE overhead) | **7.6 % up, 2.6 % down** | ~25 % up | 7.6 % |
| Build-week risk | High: 1-2 days before the first wheel turns | Low: day-1 echo stub; emulator lets software start before hardware exists | Low-medium | Medium-high |
| BOM / pins | $0 / 0 | $0 / 0 | $0 / 0 | $0 / 0 |

**Why B:** fewest moving parts, no agent session to lose, every frame self-contained and checked (length + COBS +
CRC16; undetected-error probability about 1.5e-5 per corrupted frame, on top of USB's own CRC). One person writes the
firmware side and one the bridge side on day 1 against shared test vectors, and the byte-level emulator makes "the sim
exposes exactly the same ROS interface" automatic. **Rejected:** A (missing dependency, reconnect failure mode, no debug
text), C (gains nothing over B), D (absent packages, C++ plugin work, no sim plugin; revisit after the demo).

## Policy decisions inside B (final)

| Topic | Decision | Why |
|---|---|---|
| Command model | One stateless CMD at 50 Hz with all targets + mask; sent from a dedicated bridge thread on a monotonic timer | Idempotent, heartbeat for free; an rclpy timer could starve and stutter the wheels |
| Event commands | ACTION / CONFIG, ACKed, 3 retries, idempotent; ACTION 7 HELLO_REQ on every port open | A healthy open no longer resets the board, so the bridge must ask for HELLO |
| Joint commands | One `MoveJoints` action, **per-joint ownership**: a new goal preempts only goals sharing a joint; disjoint goals run concurrently | Head tracking at 10 Hz must not kill lift/arm/gripper goals; still one code path (no extra topic) |
| Drive mux | In the bridge. Any teleop message latches TELEOP for 3.0 s; `/cmd_vel` ignored meanwhile; each twist stale after 0.5 s; `drive_source` in RobotStatus. Demo teleop = joystick with deadman | A human stop must not be overridden by Nav2 half a second later; twist_mux is absent |
| Homing API | `/autocart/home` returns at once ("accepted"); progress via `/autocart/status`; `wait_homed(timeout=120)` helper; DISARM cancels | A 90 s blocking service fights ROS 2 timeouts and executors |
| Joint zero | q = 0 (arm stowed), q = 0.300 (lift lowest), pan +2.97 sit **3 mm / 0.05 rad off their switches** (back-off after homing); switch positions are CONFIG keys | The stowed arm must not rest on its own switch; shimming must not need a reflash |
| Switch faults | 1 kHz ladder sampling, 5-sample debounce; UNEXPECTED_SWITCH non-latching (stop that axis, un-home it, stay ARMED); LADDER_FAULT latches only after 100 ms out of range | A latched demo fault must mean broken hardware, not ADC noise from chopping steppers |
| E-stop and homing | Lift stays homed through an e-stop (self-locking TR8x2, EN-disable keeps the sequencer); arm and pan un-home (~4 s re-home each); any ESP reset un-homes all, except RTC retention for the lift after SW/panic/watchdog resets | Otherwise each e-stop press costs a ~60 s lift re-home; the lift switch sits 3 mm below its soft limit, so drift trips UNEXPECTED_SWITCH and un-homes it |
| Port open | udev `-hupcl` + `power/control=on`; pyserial `rts=False` then `dtr=False`; pass = no reset over 10 open/close; else disable the DevKitC auto-reset circuit | An EN reset reads as power-on and wipes homing on every bridge restart |
| CPU hang | 200 ms task watchdog on `control_task`, panic = reset; all drive/STEP/servo pins default LOW | LEDC keeps its last duty on a hung CPU; the heartbeat cannot catch that |
| Calibration | CONFIG 12-19 (home positions, gripper 2-point table, lift steps/m) from `bridge.yaml`; firmware refuses ARM until the full set is received (`config_ok`) | Mechanisms are redesigned and shimmed daily; compiled defaults are never used silently |
| Cliff vs elevator gap | CMD flags bit1 `cliff_override`, only via `/autocart/cliff_override` (auto-expires 5 s), wheels clamped to 0.15 m/s while active; drop must persist 3 samples | TERRAIN_REQ requires 32 mm sill gaps, which the cliff ToF sees as a drop; elevators stay in scope |
| Odom heading | Integral of per-sample yaw deltas from RVC (if valid and <= 10 deg / 20 ms) else wheels | No jump on source switch; absorbs BNO085 recalibration steps |
| Scan masking | Own `scan_mask` node, `mask_mode: nan` default, `crop` fallback chosen by a day-1 sim test of `/map` | NaN handling in slam_toolbox (Karto) is unverified; the test settles it without an interface change |
| Sim scope | One process, capped fidelity (mode machine, heartbeat, e-stop, homing, soft limits, position-controlled joints, velocity-servo wheels); no gripper contact dynamics, stall or thermal in v1 | The emulator must not become a second firmware project |
| Trimmed | Separate IMU frame and `/imu/data` (yaw/pitch/roll now in STATE); arm/pan RTC retention; thermal stream deferred (message defined, HELLO bit4); parity rate checks and CI snapshot | Each removed a message type or state branch to test twice |

## Key numbers

| Item | Value |
|---|---|
| Uplink | STATE 70 B x 50 + TOF 139 x 15 + THERMAL 140 x 10 = **6.99 KB/s = 7.6 %** of 92.16 KB/s (6.1 % with thermal off) |
| Downlink | CMD 48 B x 50 = 2.4 KB/s = 2.6 % |
| Latency | command <= 20 ms period + USB 1-16 ms; target RTT p99 < 30 ms |
| Heartbeat | ESP stops motion 250 ms after the last CMD; task watchdog 200 ms; link-lost after 200 ms without STATE; twists stale after 0.5 s; teleop latch 3.0 s |
| Lift drive | TR8x2, 1/8 step: 1600 steps/rev / 2 mm = **800 steps/mm** |
| Lift speed | **Default 12 mm/s = 360 rpm = 9.6 kHz STEP.** 20 mm/s (600 rpm, 16 kHz) is a stretch cap, allowed only after bench test 10 passes at 1.25x |
| Lift screw whip | ~0.9 m TR8, root ~6.2 mm, coupler foot + top 608 ~ simply supported: n_c ~ 9.7e7 x d / L^2 = 9.7e7 x 6.2 / 900^2 ~ **740 rpm** (reviewer estimate ~900). 600 rpm = 0.65-0.8 n_c (too close for a bent cheap screw); **360 rpm = 0.4-0.5 n_c**, fine |
| Lift torque | Load ~2.6 kg = 25.5 N; brass nut with moment load, eta ~0.2 -> T = 25.5 x 0.002 / (2 pi x 0.2) = **0.041 N*m**. MT-1704HS168A (17HS4401 class: ~1.7 A, ~1.5 ohm, ~2.8 mH, Ke ~0.18 V*s/rad): back-EMF ~6.8 V at 360 rpm vs ~11 V at 600 rpm on a 12-14.6 V bus. Estimated pull-out at 360 rpm ~0.15 N*m -> **SF ~3.5**; at 600 rpm near the torque cliff. Hand calculation only: bench test 10 decides |
| Homing time | lift 710 mm / 12 mm/s = 59 s + slow re-approach; arm 0.33 m / 0.1 m/s = 3.3 s; pan 6 rad / 1.57 = 3.8 s -> budget **120 s** (helper timeout). After an e-stop only arm + pan re-home: ~8 s |
| Drive | 83 rpm = 8.69 rad/s no-load, ESP clamps to 8.0 rad/s; nav2 0.25 m/s = 5.6 rad/s (r = 0.045, track 0.380); cliff override clamp 3.33 rad/s = 0.15 m/s; 8384 counts/wheel rev (measure) |
| GPIO | 0 change (UART0 already reserved for this link in pinmap rev B) |
| Packages | 6 colcon packages + 1 PlatformIO project; 2 custom msgs + 1 action |

## Exact parts

| Part | Source | Cost |
|---|---|---|
| ESP32-DevKitC V4 (WROOM-32, 38-pin) + identical pre-flashed SPARE (same auto-reset mod if needed) | team-owned (already in pinmap) | $0 |
| Short (<= 0.5 m) micro-USB **data** cable, strain-relieved at the DevKitC with a zip-tie anchor on the tray | team-owned | $0 |
| USB gamepad for teleop (deadman button) | team-owned / lab stock | $0 |
| udev rule `sw/udev/99-autocart.rules` | software | $0 |
| Clip-on ferrite on the ESP32 USB cable (only if `dmesg` shows disconnects) | lab stock | $0 |
| Printed parts | none new | 0 h |

**BOM delta: $0.00.** `sheet/parts.json` stays at $505.37; the $5.37 over the $500 cap belongs to the lift-screw stream
and is not changed by this decision.

## Risks and mitigations

| Risk | Mitigation |
|---|---|
| DevKitC auto-resets on port open and un-homes everything | udev `-hupcl`, RTS-then-DTR low before open, HELLO_REQ instead of relying on boot HELLO; bring-up pass = no reset in 10 cycles; else disable the auto-reset circuit and flash with BOOT/EN |
| Lift stalls or whips at speed | Default 12 mm/s; firmware cap 20 mm/s; bench test 10 at 1.25x before any increase; the mast stream carries axial load in a bearing, not the coupler |
| Noisy ladder causes demo-killing faults | Debounce, non-latching UNEXPECTED_SWITCH, 100 ms LADDER_FAULT latch, q = 0 off the switch; acceptance test 9 |
| Teleop stop overridden by Nav2 | 3 s TELEOP latch, joystick deadman, `drive_source` visible |
| Struct layout drift between C and Python | `static_assert(sizeof)`, `calcsize` asserts, shared `test_vectors.json`, the change rule |
| Bridge bug blocks everyone | Built first (day 1) and exercised against the emulator before the hardware exists |
| Emulator diverges or balloons | Fidelity cap in contract 3.3; the same acceptance tests run against both |
| Pending head/arm decisions | Mechanism-agnostic names/units; effects listed in contract 2.2. Only a second arm motor bumps PROTO_MAJOR |
| Laptop sleeps / USB autosuspend looks like a mystery fault | `HandleLidSwitch=ignore`, udev `power/control=on` (bring-up step 1) |
| Demo-venue DDS cross-talk | `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=42` |

## Bench test that proves it

Full list: `sw/CONTRACT.md` section 6 (12 tests, emulator first, then hardware). The decisive ones:
1. Shared vectors pass in pytest and `pio test -e native`; 100 000 corrupted frames, **zero accepted**.
2. 10 min soak at 921600: **zero CRC errors**, RTT p99 < 30 ms; 10 port open/close cycles with **no reset**.
3. Wheels on blocks at 5 rad/s: `kill -9` the bridge -> stop within 300 ms + ramp; hang the control task -> stop
   within 500 ms.
4. E-stop -> goals aborted within 100 ms; after re-ARM the lift is still homed.
5. Pan streaming at 10 Hz while a 300 mm lift move ends **SUCCESS**.
6. 10 lift strokes at 15 mm/s loaded: no lost steps, no whip.
7. `check_parity.py`: **empty diff** sim vs robot.

## change_requests

- **elec (pinmap.json + electrical_design.md):** (a) lift `steps_per_mm` 600 -> **800** (TR8x2, 1/8 step), 9.6 kHz at the
  12 mm/s default (16 kHz cap); replace "worm" with "lead screw". (b) Task watchdog on `control_task` **200 ms** (doc says
  1 s), panic = reset. (c) Confirm pull-downs so every DRV8871 input, STEP and servo pin is LOW through reset. (d) Ladder
  sampled at 1 kHz; the arm's stowed q = 0 is now 3 mm **off** its switch (fix the "arm sits stowed on its own switch"
  text). (e) Lift-only RTC retention; e-stop no longer un-homes the lift (section 7 rules). (f) Delete the
  `setserial low_latency` mitigation; add the udev `-hupcl` / `power/control=on` rule and the no-reset port test to
  bring-up step 1. (g) Section 12 packet table is superseded by `sw/CONTRACT.md` section 1.
- **mast/lift stream:** design for **12 mm/s nominal** (20 mm/s stretch). Axial load must go into the top 608 (or a
  thrust bearing at the foot), never through the flexible coupler; check screw straightness and whip (~740-900 rpm
  first critical). The lift home switch must trip ~3 mm below the lowest working position (0.297 m arm height).
- **head stream:** put the pan home switch at an END of travel, tripping at about +173 deg (+3.02 rad), outside the
  +-170 deg working range; confirm pan-zero direction, the camera optical centre (`head_camera_link` PLACEHOLDER), camera
  USB VID:PID and resolution.
- **arm stream:** the arm home switch trips ~3 mm behind stowed (q = 0 is off the switch); gripper two-point calibration
  values (CONFIG 15-18) and the VL53L5CX position relative to the TCP for every gripper revision; whether the reach fix
  is two-stage (URDF mimic joint).
- **base stream:** BNO085 chip axis orientation on the tray (`imu_link`); a 0-deg mark on the RPLIDAR C1 mount
  (`laser_yaw`); cliff ToF placement must see a 32 mm sill gap so the override path is testable.
- **spec.py owner:** (a) `LIFT_DRIVE.speed_mm_s` 20 -> **12** (20 = stretch). (b) The ROS_DISTRO comment should say
  "MuJoCo pty emulator" instead of Gazebo Fortress/ros_gz. (c) `POSE_HIGH_REACH` has pan 90 deg but pan 0 already faces
  the shelf side (CAD +X): confirm which way the high-shelf pose looks.

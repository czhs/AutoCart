// Compiled constants (geometry, pins-independent electrical facts) and CONFIG defaults (CONTRACT 1.3).
// Anything a mechanism shim can change lives in CONFIG (bridge.yaml), not here.
// Limits, speeds and interlocks come from params_gen.h, GENERATED from sw/constants.yaml (sw/tools/gen_constants.py):
// change them there, never here.
#pragma once
#include <stdint.h>

#include "params_gen.h"

namespace P {
// ---- timing ----
constexpr uint32_t SAFETY_DT_MS = 1;     // safety tick (VSW, ladder)
constexpr uint32_t CONTROL_DT_MS = 5;    // 200 Hz control
constexpr uint32_t STATE_DT_MS = 20;     // 50 Hz STATE
constexpr uint32_t TICK_LOG_MS = 1000;   // bring-up: LOG(DEBUG) max tick time once a second
constexpr float FB_IIR_ALPHA = 0.2f;     // servo feedback: one ADC read per channel per 5 ms tick, first-order IIR
constexpr uint32_t HELLO_DT_MS = 1000;   // 1 Hz HELLO until first CMD
constexpr uint32_t LOG_MAX_PER_S = 20;

// ---- e-stop / battery (pinmap safety_thresholds) ----
constexpr float VSW_DIVIDER = (100.0f + 15.0f) / 15.0f;  // GPIO35: 100k / 15k
constexpr uint16_t VSW_ESTOP_MV = 10000;
constexpr uint16_t VSW_ARM_MV = 11000;
constexpr uint32_t VSW_OK_MS = 20;
constexpr uint16_t VSW_SURELY_OFF_MV = 3000;  // rev C7: below this the relay coil is unpowered (e-stop open): the STAGE
                                              // TMC driver (BUS_SW; rev C8: the lift one is on BUS_AO) must be silent
                                              // after 3 s, else the main contact is welded
constexpr uint8_t VSW_LOW_SAMPLES = 3;  // 3 consecutive 1 ms samples < 10.0 V (one noisy sample is not an e-stop)
// Optional digital e-stop sense (TMC EN net via 10k to spare GPIO14; elec change request). When the Hal reports it
// fitted it is the fast path (2 ms) and the VSW confirmation is raised to 10 samples.
constexpr uint8_t ESTOP_SENSE_SAMPLES = 2;
constexpr uint8_t VSW_LOW_SAMPLES_WITH_SENSE = 10;
// E-stop homed rule for the lift (elec rev C8): the lift driver VM is on the always-on bus, so an e-stop does not
// unpower it: a stationary lift is held (full current, no standstill reduction) and stays homed. A lift that was
// stepping within ESTOP_LIFT_UNHOME_MS is stopped dead and un-homed (a step may slip). A real power loss (the lift
// driver stops answering or reports a reset) un-homes it. LIFT_SELF_LOCKING (TR8x2 fallback) no longer changes the rule.
constexpr bool LIFT_SELF_LOCKING = G::LIFT_SELF_LOCKING;
constexpr uint32_t ESTOP_LIFT_UNHOME_MS = 300;
constexpr uint16_t BATT_WARN_MV = (uint16_t)G::BATT_WARN_MV;
constexpr uint16_t BATT_LOW_MV = (uint16_t)G::BATT_LOW_MV;
constexpr float DRIVE_VNOM = 12.0f;  // duty cap = min(1, 12.0 / VSW)

// ---- home-switch ladder (pinmap home_switch_ladder), mV at GPIO39 ----
constexpr uint16_t LAD_NONE_LIFT = 550, LAD_LIFT_ARM = 1000, LAD_ARM_BOTH = 1330;
constexpr uint16_t LAD_FAULT_HI = 1750, LAD_FAULT_LO = 150;
constexpr uint8_t LAD_DEBOUNCE = 5;
constexpr uint32_t LAD_FAULT_MS = 100;
// ---- ladder B (GPIO14, ADC2): LEGACY ELBOW MODULE ONLY. Elec rev C8 deleted the LIFT_NUT_SEATED and SO100_STOWED
//   switches and the ladder B wiring (GPIO14 spare); the elbow-module code path (simulation only) still decodes
//   bit1 (4.7k) = ELBOW_STOWED switch OPEN. A broken wire reads not stowed (fail-safe).
constexpr uint8_t LADB_STOW_DEBOUNCE = 50;        // closing (stow confirmed): 50 ms
constexpr uint8_t LADB_STOW_OPEN_DEBOUNCE = 200;  // opening (stowed -> not stowed): 200 ms, so a lever bouncing on an
                                                  // elevator sill / rap never latches F_ELBOW or blocks the base; a
                                                  // sheared fuse or a shove still faults (0.2 s later, harmless)

// ---- lift (sw/constants.yaml lift_screw: TR8x8 200 steps/mm default, TR8x2 800 fallback; 1/8 step) ----
constexpr float LIFT_MIN_URDF = G::LIFT_MIN;
constexpr float LIFT_MAX = G::LIFT_MAX;  // soft max until the top stop is re-placed (spec SAFETY_INTERLOCKS)
constexpr float LIFT_VMAX_DEFAULT = G::LIFT_VMAX_DEFAULT;
constexpr float LIFT_VMAX_CAP = G::LIFT_VMAX_CAP;  // TR8x8: cap 0.050; no faster on 12 V (sim/reports/lift_tr8x8.md) (sw/constants.yaml)
constexpr float LIFT_STROKE = 0.700f;
constexpr float LIFT_HOME_FAST = G::LIFT_HOME_FAST;  // TR8x8 24 mm/s (180 rpm), TR8x2 12 mm/s (360 rpm)
// ---- arm (GT2 20T, 1/8 step) ----
constexpr float ARM_STEPS_PER_M = 40000.0f;
constexpr float ARM_MAX = G::ARM_MAX;  // HELLO arm_max
constexpr float ARM_VMAX_DEFAULT = G::ARM_VMAX_DEFAULT;  // actuators R-A2: 50 mm/s for every move
constexpr float ARM_VMAX_CAP = G::ARM_VMAX_CAP;
constexpr float ARM_STROKE = 0.310f;
constexpr float ARM_HOME_FAST = 0.040f;  // slower than vmax so the switch-to-hard-stop margin is never overrun
// ---- homing common (CONTRACT 1.8) ----
constexpr float HOME_BACKOFF = 0.003f;
constexpr float HOME_SLOW = 0.002f;
constexpr float HOME_BACKOFF_MAX = 0.020f;  // start-on-switch: move off at most this far
constexpr uint32_t HOME_EXTRA_MS = 5000;

// ---- head pan servo (SER0044 #2, 270 deg) ----
constexpr float PAN_LIMIT = G::PAN_LIMIT;  // +-130 deg soft clamp
constexpr float PAN_VMAX_DEFAULT = G::PAN_VMAX_DEFAULT;
constexpr float PAN_VMAX_CAP = G::PAN_VMAX_CAP;  // actuators R-H2: <= 1.57 rad/s
constexpr float PAN_STALL_ERR = 0.0873f;  // 5 deg
constexpr uint32_t PAN_STALL_MS = 1000;
constexpr float PAN_STILL_RAD = 0.01f;

// ---- elbow servo (SER0044 #3, PROTO 1.2 axis 3; actuators R-E1..R-E9) ----
// No ELBOW_FB on the strapping-free pin map (elec rev C3): flip done = ramp finished + settle; the stow is confirmed by
// the ELBOW_STOWED switch (ladder B), which also sees a sheared fuse.
constexpr float ELBOW_MIN = G::ELBOW_MIN, ELBOW_MAX = G::ELBOW_MAX;
constexpr float ELBOW_VMAX = G::ELBOW_VMAX;      // 150 deg/s cap (CONFIG 11 elbow_rate can only go slower)
constexpr float ELBOW_ACCEL = G::ELBOW_ACCEL;    // 10 rad/s^2
constexpr float ELBOW_SWING_LIFT_MIN = G::ELBOW_SWING_LIFT_MIN;
constexpr float ELBOW_STOW_TOL = G::ELBOW_STOW_TOL;
constexpr uint32_t ELBOW_SETTLE_MS = G::ELBOW_SETTLE_MS;
constexpr uint32_t ELBOW_TIMEOUT_MS = G::ELBOW_TIMEOUT_MS;
constexpr float BASE_STILL_W = 0.20f;            // rad/s per wheel (~9 mm/s): base counts as stationary below this
// ---- gripper servo (SER0044 #1) ----
constexpr float GRIP_GAP_MAX = G::GRIP_GAP_MAX;  // gripper_joint upper limit = CAD hard range
constexpr float GRIP_CONTACT_SHORT = 0.002f;  // stalled this far short of target = contact
constexpr float GRIP_STILL = 0.0015f;          // gap change below this over the window = not moving (~10 mV: above ADC noise)
constexpr uint32_t GRIP_STILL_MS = 300;

// ---- wheels (FIT0185 131:1, r 45 mm) ----
constexpr float WHEEL_CLAMP = G::WHEEL_CLAMP;      // rad/s
constexpr float WHEEL_NOLOAD_12V = 8.69f;        // 83 rpm
constexpr float COUNTS_PER_RAD = 8384.0f / 6.2831853f;
constexpr float WHEEL_R = G::WHEEL_R;
constexpr float OVERRIDE_CLAMP = 3.33f;          // 0.15 m/s, cliff override
constexpr float CLIFF_STALE_CLAMP = 4.44f;       // 0.2 m/s
constexpr float NOT_TRAVEL_CLAMP = G::NOT_TRAVEL_CLAMP;  // 0.10 m/s outside travel pose (base SAFETY_INTERLOCKS)
constexpr float TRAVEL_LIFT_MAX = G::TRAVEL_LIFT_MAX;
constexpr float TRAVEL_REACH_MAX = G::TRAVEL_REACH_MAX;
// spec.SAFETY_INTERLOCKS (sim_dynamics rev2 + robustness_power CR-SW1)
constexpr float RAISED_LIFT_MIN = G::RAISED_LIFT_MIN;      // lift above stow + 20 mm counts as "raised"
constexpr float RAISED_CLAMP = G::RAISED_CLAMP;            // 0.20 m/s whenever the lift is raised
constexpr float NO_DRIVE_LIFT_MIN = G::NO_DRIVE_LIFT_MIN;  // no base motion at all while lift > 0.45 m AND reach > 0.05 m
constexpr float NO_DRIVE_REACH_MIN = G::NO_DRIVE_REACH_MIN;
constexpr float BRAKE_MAX_W = G::BRAKE_MAX_W;              // R-D6: never brake above 0.10 m/s (coast instead)
constexpr bool CLIFF_FITTED_DEFAULT = false;     // VL53L4CD removed by the team 2026-11-22: no CLIFF / CLIFF_STALE faults
constexpr float STALL_DUTY = 0.40f, STALL_FRAC = 0.02f;
constexpr uint32_t STALL_MS = 500;
constexpr float OVL_DUTY = 0.70f, OVL_FRAC = 0.25f;
constexpr uint32_t OVL_MS = G::OVL_MS, OVL_BACKOFF_MS = 1000;  // R-D2: DRIVE_OVERLOAD after 1 s
constexpr float WHEEL_STOP_DECEL = 40.0f;        // rad/s^2 for heartbeat-loss, cliff and tilt stops (8 rad/s in 0.2 s)
constexpr int32_t ENC_GLITCH = 2000;             // counts per 5 ms tick (~300 rad/s): impossible, treated as a read glitch
// Wiring polarity: + duty / + count must mean "robot forward". Flip here once at bring-up if a side is reversed.
constexpr int WHEEL_L_DIR = +1, WHEEL_R_DIR = -1;  // right motor is mirrored
constexpr int ENC_L_SIGN = +1, ENC_R_SIGN = -1;

// ---- IMU / tilt interlock ----
constexpr uint32_t IMU_STALE_MS = 50;
constexpr float TILT_LIMIT_DEG = G::TILT_LIMIT_DEG;                // outside travel pose, vs the baseline zeroed at ARM
constexpr float TILT_LIMIT_TRAVEL_DEG = G::TILT_LIMIT_TRAVEL_DEG;  // in travel pose: stop the drive
constexpr float TILT_ZERO_MAX_DEG = 4.0f;  // ARM on a slope steeper than this: baseline stays 0 (WARN), never hides a tilt

// ---- cliff ----
constexpr uint32_t CLIFF_STALE_MS = 150;
constexpr uint8_t CLIFF_SAMPLES = 3;
constexpr uint32_t TOF_STALE_MS = 500;

// ---- ARM gate: after ARM a joint (or the drive) is ignored until the bridge shows it is not stale ----
constexpr float ARM_GATE_LIN = 0.005f;   // m: target within 5 mm of the current position counts as fresh
constexpr float ARM_GATE_PAN = 0.087f;   // rad (5 deg), also the elbow
constexpr float ARM_GATE_WHEEL = 0.01f;  // rad/s: drive enabled with both speeds this small counts as fresh

// ---- end-effector module (PROTO 1.3, CONFIG 26; spec END_EFFECTOR = "so100" | "elbow") ----
// Both modules bolt to the same stage carrier and share the stage, lift, cables and connector.
constexpr uint8_t END_EFFECTOR_DEFAULT = 0;  // EE_SO100 (team decision 2026-11-22); EE_ELBOW = 1 is the fallback
// SO-100 module, cad/so100/B_final (paths_b.py, loads.md R9). TODO(sw/constants.yaml): move to params_gen.h as
// LIFT_ONLY_AT_R_MAX (spec CAD-4); kept here because params_gen.h is generated outside fw/.
constexpr float SO100_LIFT_R_MAX = 0.150f;  // the lift moves (either way) only with the stage at r <= 150 mm
constexpr float SO100_LIFT_R_TOL = 0.001f;  // counter tolerance on that check (steps are exact; this is rounding)
// Physical module check at ARM (no new hardware): GPIO36 has a 10k/10k divider at the pin (pinmap), so with no SER0044
// gripper plugged in (SO-100 module) it reads ~0 mV; a SER0044 reads ~500-1300 mV over its range (CONFIG 17/18).
// ARM is refused (detail 7, ARMR_MODULE) when "gripper feedback present" disagrees with CONFIG 26.
constexpr uint16_t GRIP_FB_PRESENT_MV = 150;

// ---- HELLO ----
constexpr uint8_t FEATURES_ELBOW = 0x01 /*elbow (axis 3)*/ | 0x02 /*grip fb*/ | 0x04 /*pan servo*/;  // single-stage arm
constexpr uint8_t FEATURES_SO100 = 0x04 /*pan servo only: no FEAT_ELBOW, no FEAT_GRIP_FB*/;
}  // namespace P

// CONFIG keys (CONTRACT 1.3). 20-23 = pan, 24-25 = elbow servo calibration (PROTO 1.2, optional). 11 = elbow_rate.
// 26 = end_effector (PROTO 1.3, REQUIRED for config_ok; value before it arrives: SO-100).
enum CfgKey : uint16_t {
  K_WHEEL_KP = 1, K_WHEEL_KI, K_WHEEL_ACCEL, K_LIFT_ACCEL, K_ARM_ACCEL, K_PAN_ACCEL, K_HB_TIMEOUT, K_GRIP_SQUEEZE,
  K_CLIFF_DROP, K_CLIFF_FLOOR, K_ELBOW_RATE, K_LIFT_HOME, K_ARM_HOME, K_PAN_HOME, K_GRIP_US_OPEN, K_GRIP_US_CLOSED,
  K_GRIP_FB_OPEN, K_GRIP_FB_CLOSED, K_LIFT_STEPS, K_PAN_US_NEG90, K_PAN_US_POS90, K_PAN_FB_NEG90, K_PAN_FB_POS90,
  K_ELBOW_US_0, K_ELBOW_US_180, K_END_EFFECTOR,
  K_COUNT  // = 27
};
// config_ok needs keys 1..19 AND key 26 (end_effector): the bridge must STATE the module before anything can ARM, so a
// PROTO 1.2 bridge (which never sends 26) gets ARM refused with detail 2 (CONFIG) instead of a silently wrong module.
constexpr uint32_t CFG_REQUIRED_MASK = 0xFFFFEu | (1u << 26);  // keys 1..19 + 26 (bit k), elbow module
// SO-100 module: the gripper calibration keys 15-18 are not required (no SER0044 gripper; sw SW1 drops them)
constexpr uint32_t CFG_REQUIRED_MASK_SO100 = CFG_REQUIRED_MASK & ~((1u << 15) | (1u << 16) | (1u << 17) | (1u << 18));

struct CfgSpec {
  float def, lo, hi;
};
// index = key
static const CfgSpec CFG_SPEC[K_COUNT] = {
    {0, 0, 0},              // 0 unused
    {0.08f, 0, 1},          // 1 wheel_kp
    {0.8f, 0, 10},          // 2 wheel_ki
    {12.0f, 1, 40},         // 3 wheel_accel
    {G::LIFT_ACCEL, 0.01f, 0.2f}, // 4 lift_accel
    {G::ARM_ACCEL, 0.05f, 1.0f},  // 5 arm_accel
    {G::PAN_ACCEL, 0.5f, 10},    // 6 pan_accel
    {250, 100, 1000},       // 7 heartbeat_timeout_ms
    {0.003f, 0, 0.01f},     // 8 grip_hold_squeeze
    {80, 30, 200},          // 9 cliff_drop_mm
    {30, 20, 400},          // 10 cliff_floor_mm
    {G::ELBOW_VMAX, 0.2f, G::ELBOW_VMAX},  // 11 elbow_rate (rad/s; was tilt_rate)
    {G::LIFT_HOME_POS, 0.25f, 0.35f}, // 12 lift_home_pos
    {G::ARM_HOME_POS, -0.02f, 0},     // 13 arm_home_pos
    {3.02f, 2.9f, 3.14f},   // 14 pan_home_pos (ignored: pan is a servo)
    {2200, 500, 2500},      // 15 grip_us_open
    {900, 500, 2500},       // 16 grip_us_closed
    {1300, 0, 3300},        // 17 grip_fb_open_mV
    {500, 0, 3300},         // 18 grip_fb_closed_mV
    {G::LIFT_STEPS_PER_M, 1e5f, 2e6f},  // 19 lift_steps_per_m
    {833, 500, 2500},       // 20 pan_us_neg90   (1500 - 90 deg * 7.41 us/deg)
    {2167, 500, 2500},      // 21 pan_us_pos90
    {275, 0, 3300},         // 22 pan_fb_neg90_mV (0-3.3 V over 270 deg, halved by the 10k/10k divider)
    {1375, 0, 3300},        // 23 pan_fb_pos90_mV
    {G::ELBOW_US_AT_MIN, 500, 2500},  // 24 elbow_us_0   (feeler calibration at the 0 deg stop, R-E3)
    {G::ELBOW_US_AT_MAX, 500, 2500},  // 25 elbow_us_180 (feeler calibration at the 180 deg stop)
    {P::END_EFFECTOR_DEFAULT, 0, 1},  // 26 end_effector: 0 = SO-100 (default), 1 = elbow module (integer only)
};

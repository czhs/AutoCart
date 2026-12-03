// AutoCart laptop <-> ESP32 serial protocol, PROTO 1.3 (sw/CONTRACT.md section 1).
// 1.3 (2026-11-22, swappable end-effector module): CONFIG 26 end_effector (0 = SO-100 module, DEFAULT; 1 = elbow +
// forearm + SER0044 gripper module). SO-100: no gripper / elbow PWM, HELLO features 0x04, STATE grip_gap and elbow_pos
// NaN, switch_bits bit3 = SO100_STOWED, ARM / HOME refusal detail 6 = SO100_STOWED open, the lift moves only with the
// stage at r <= 0.150 m, an upward lift move needs SO100_STOWED closed or CMD flag TCP_CLEAR (R9). Additive: frame
// sizes and every 1.2 field are unchanged; elbow mode behaves exactly as 1.2.
// 1.3 review (2026-11-22): CONFIG 26 is REQUIRED for config_ok (a 1.2 bridge cannot ARM: detail 2); ARM detail 7
// ARMR_MODULE = CONFIG 26 disagrees with the fitted module (gripper feedback on GPIO36); STATE grip_fb_mV is the raw
// reading in both modules (module check); SO100_STOWED opening debounce 500 ms while the base moves.
// 1.2 (2026-11-22): axis 3 is the ELBOW (was head tilt, never fitted): CMD/STATE elbow_pos, J_ELBOW, FEAT_ELBOW,
// CONFIG 11 elbow_rate + 24/25; STATE cliff_mm -> ladder_b_mV; fault bits 11/12 -> NUT_SEPARATED / ELBOW;
// ACTION 8 OVERRIDE. Frame sizes are unchanged.
// Elec rev C8 (2026-11-23, NO wire change, PROTO stays 1.3): the SO100_STOWED and LIFT_NUT_SEATED switches and ladder B
// are deleted. SO-100 module: switch_bits bits 2/3/6 are always 0, ARM / HOME never refuse with detail 6, the base is
// never blocked by the firmware for "not seated" (the bridge does it from the so100 driver's encoder-based `seated`),
// and an upward lift move needs CMD flag TCP_CLEAR, which the bridge sets while the arm is seated. F_NUT_SEPARATED is
// never set; ACTION 8 OVERRIDE answers ACK_BAD_ARG. The lift driver is on the always-on bus: it holds through an
// e-stop and the lift stays homed (un-homed only if it was stepping at the press or its driver lost power); F_DRIVER 9
// (welded relay) probes the stage driver only.
// Packed little-endian structs; sizes are checked at compile time against the contract table.
#pragma once
#include <stdint.h>

#define PROTO_MAJOR 1
#define PROTO_MINOR 3

#define PKT_STATE 0x01
#define PKT_TOF 0x03
#define PKT_THERMAL 0x04
#define PKT_ACK 0x05
#define PKT_HELLO 0x06
#define PKT_LOG 0x7E
#define PKT_FAULT 0x7F
#define PKT_CMD 0x10
#define PKT_ACTION 0x11
#define PKT_CONFIG 0x12

#define FRAME_MAX_RAW 254   // type + seq + payload + crc
#define FRAME_MAX_WIRE 256  // COBS (+1) + delimiter (+1)

#pragma pack(push, 1)

// 0x01 STATE  <IBBHii5f3hBBBBHHHHBBHHHBB  (64 B)
typedef struct {
  uint32_t t_us;
  uint8_t cmd_seq;
  uint8_t mode;
  uint16_t fault_bits;
  int32_t enc_l;
  int32_t enc_r;
  float lift_pos;
  float arm_pos;
  float pan_pos;
  float elbow_pos;  // rad, commanded (ramped) elbow angle; NaN = unknown (not ARMed since an e-stop / boot)
  float grip_gap;
  int16_t yaw;    // 0.01 deg
  int16_t pitch;  // 0.01 deg
  int16_t roll;   // 0.01 deg
  uint8_t homed_mask;
  uint8_t moving_mask;
  uint8_t switch_bits;
  uint8_t grip_flags;
  uint16_t vsw_mV;
  uint16_t ladder_mV;
  uint16_t grip_fb_mV;
  uint16_t ladder_b_mV;  // GPIO14: LIFT_NUT_SEATED + ELBOW_STOWED ladder (PROTO 1.1: cliff_mm)
  uint8_t cliff_age;     // always 255 (no cliff sensor)
  uint8_t health;
  uint16_t rx_crc_err;
  uint16_t amg_err;
  uint16_t tof_err;
  uint8_t reset_reason;
  uint8_t overruns;
} pkt_state_t;

// 0x03 TOF  <IB64H  (133 B)
typedef struct {
  uint32_t t_us;
  uint8_t n;
  uint16_t range[64];
} pkt_tof_t;

// 0x04 THERMAL  <Ih64h  (134 B) -- deferred, no sensor fitted (rev C)
typedef struct {
  uint32_t t_us;
  int16_t thermistor;
  int16_t pixel[64];
} pkt_thermal_t;

// 0x05 ACK  <BBBB
typedef struct {
  uint8_t acked_seq;
  uint8_t acked_type;
  uint8_t result;
  uint8_t detail;
} pkt_ack_t;

// 0x06 HELLO  <BBIBB3f  (20 B)
typedef struct {
  uint8_t proto_major;
  uint8_t proto_minor;
  uint32_t git_hash;
  uint8_t reset_reason;
  uint8_t features;
  float arm_max;
  float lift_steps_per_m;
  float pan_steps_per_rad;
} pkt_hello_t;

// 0x7F FAULT  <HBBi
typedef struct {
  uint16_t code;
  uint8_t axis;
  uint8_t active;
  int32_t data;
} pkt_fault_t;

// 0x10 CMD  <10fBB  (42 B)
typedef struct {
  float wheel_l;
  float wheel_r;
  float lift_pos;
  float arm_pos;
  float pan_pos;
  float elbow_pos;  // rad, 0 = forearm along the reach, pi = stowed over the basket
  float grip_gap;
  float lift_vmax;
  float arm_vmax;
  float pan_vmax;
  uint8_t joint_mask;
  uint8_t flags;
} pkt_cmd_t;

// 0x11 ACTION  <BB
typedef struct {
  uint8_t op;
  uint8_t arg;
} pkt_action_t;

// 0x12 CONFIG  <Hf
typedef struct {
  uint16_t key;
  float value;
} pkt_config_t;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(pkt_state_t) == 64, "STATE size");
static_assert(sizeof(pkt_tof_t) == 133, "TOF size");
static_assert(sizeof(pkt_thermal_t) == 134, "THERMAL size");
static_assert(sizeof(pkt_ack_t) == 4, "ACK size");
static_assert(sizeof(pkt_hello_t) == 20, "HELLO size");
static_assert(sizeof(pkt_fault_t) == 8, "FAULT size");
static_assert(sizeof(pkt_cmd_t) == 42, "CMD size");
static_assert(sizeof(pkt_action_t) == 2, "ACTION size");
static_assert(sizeof(pkt_config_t) == 6, "CONFIG size");
#endif

// ---- enums ----
enum Mode : uint8_t { MODE_BOOT = 0, MODE_DISARMED = 1, MODE_HOMING = 2, MODE_ARMED = 3, MODE_ESTOP = 4, MODE_FAULT = 5 };

enum FaultBit : uint8_t {
  F_HEARTBEAT = 0,
  F_ESTOP = 1,
  F_DRIVE_STALL = 2,
  F_DRIVE_OVERLOAD = 3,
  F_HOMING_TIMEOUT = 4,
  F_LADDER_FAULT = 5,
  F_BATTERY_WARN = 6,
  F_BATTERY_LOW = 7,
  F_CLIFF = 8,
  F_CLIFF_STALE = 9,
  F_IMU_STALE = 10,
  F_NUT_SEPARATED = 11,  // rev C8: never set (the nut-separation switch is deleted); bit kept for the frame layout
  F_ELBOW = 12,          // latching, legacy elbow module only. data 1 = stow not confirmed by ELBOW_STOWED (fuse open?),
                         // 2 = stow lost while stowed. Never set with the SO-100 module (rev C8)
  F_SOFT_LIMIT = 13,
  F_UNEXPECTED_SWITCH = 14,
  F_DRIVER = 15,  // elec rev C7, TMC2209 UART: axis = AX_LIFT / AX_ARM (AX_NONE = bus-wide), data = tmc::Err code:
                  // 1 no reply, 2 wrong chip / straps, 3 write lost, 4 read-back mismatch, 5 driver reset (VM dip),
                  // 6 over-temperature, 7 short, 8 charge-pump UV, 9 the STAGE driver still answers > 3 s into an
                  // e-stop (welded relay; rev C8: the lift driver is on the always-on bus and is not probed).
                  // Latching while ARMED / HOMING (-> FAULT); while DISARMED it is shown non-latching and ARM is refused
                  // with detail ARMR_DRIVER until both drivers verify.
};
#define LATCHING_FAULTS \
  ((1u << F_DRIVE_STALL) | (1u << F_HOMING_TIMEOUT) | (1u << F_LADDER_FAULT) | (1u << F_BATTERY_LOW) | (1u << F_ELBOW) | \
   (1u << F_DRIVER))

enum Axis : uint8_t { AX_NONE = 0, AX_LIFT = 1, AX_ARM = 2, AX_PAN = 3, AX_ELBOW = 4, AX_GRIP = 5, AX_WHEEL_L = 6, AX_WHEEL_R = 7 };

// joint_mask / homed_mask / moving_mask bits
#define J_LIFT 0x01
#define J_ARM 0x02
#define J_PAN 0x04
#define J_ELBOW 0x08
#define J_GRIP 0x10

// STATE switch_bits (PROTO 1.2): bit0 lift home, bit1 arm home (ladder A), bit2 LIFT_NUT_SEATED (rev C8: always 0),
// bit3 ELBOW_STOWED (legacy elbow module, ladder B; always 0 with the SO-100), bit6 ladder B out of range (elbow only),
// bit7 ladder A out of range.
#define SW_LIFT_HOME 0x01
#define SW_ARM_HOME 0x02
#define SW_NUT_SEATED 0x04
#define SW_ELBOW_STOWED 0x08
#define SW_SO100_STOWED 0x08  // PROTO 1.3 name; rev C8: the lever is deleted, never set (seated = so100 driver encoders)
#define SW_LADDER_B_BAD 0x40
#define SW_LADDER_A_BAD 0x80

// CMD flags
#define CMDF_DRIVE_ENABLE 0x01
#define CMDF_CLIFF_OVERRIDE 0x02
#define CMDF_TCP_CLEAR 0x04  // PROTO 1.3, SO-100 only: the bridge asserts that the TCP is outside every shelf bay
                             // (rev C8: set while the so100 driver reports the arm seated on its rest, from the joint
                             // encoders). Without it the lift never moves UP (R9).

// health bits
#define H_HEARTBEAT_OK 0x01
#define H_IMU_OK 0x02
#define H_CLIFF_OK 0x04
#define H_OVERRIDE_NUT 0x08  // rev C8: never set (no nut switch to override)
#define H_THERMAL_OK 0x10
#define H_THERMAL_EN 0x20
#define H_CONFIG_OK 0x40
#define H_CLIFF_OVERRIDE 0x80

// ACTION ops
enum ActionOp : uint8_t {
  OP_ARM = 1, OP_DISARM = 2, OP_HOME = 3, OP_CLEAR_FAULT = 4, OP_THERMAL = 5, OP_REBOOT = 6, OP_HELLO_REQ = 7, OP_OVERRIDE = 8
};
#define ARM_BASE_BENCH 0xB5  // ACTION 1 (ARM) arg, BENCH ONLY (bench.py `arm base`): ARM the wheels alone. Skips the
                             // TMC2209 / module checks, ignores every joint in CMD, refuses HOME, and
                             // driver errors do not latch FAULT. The ROS bridge always sends arg 0 (and DISARMs on start).
#define OVERRIDE_NUT_SEATED 1  // ACTION 8 arg (rev C8: no nut switch, the firmware answers ACK_BAD_ARG)

// ACK results / ARM refusal details
enum AckResult : uint8_t { ACK_OK = 0, ACK_BAD_ARG = 1, ACK_REFUSED_STATE = 2, ACK_BUSY = 3, ACK_UNKNOWN_KEY = 4 };
enum ArmRefuse : uint8_t {
  ARMR_NONE = 0, ARMR_VSW_LOW = 1, ARMR_CONFIG = 2, ARMR_BATTERY_LOW = 3, ARMR_NOT_DISARMED = 4, ARMR_LATCHED = 5,
  ARMR_ELBOW = 6,  // elbow position unknown and ELBOW_STOWED open: swing the (unpowered) forearm to the stow by hand
  ARMR_DRIVER = 8,  // elec rev C7: a TMC2209 is not configured + verified over UART yet (boot / e-stop release take
                    // ~50 ms), or it failed (F_DRIVER says which and why)
  ARMR_MODULE = 7  // PROTO 1.3: CONFIG 26 disagrees with the module on the carrier (SER0044 gripper feedback present on
                   // GPIO36 <=> elbow module); fix END_EFFECTOR or swap the module
};
#define ARMR_SO100_STOWED ARMR_ELBOW  // PROTO 1.3 name; rev C8: never sent (no SO100_STOWED switch)

// CONFIG 26 end_effector (PROTO 1.3): which module is bolted to the stage carrier. REQUIRED for config_ok (a bridge
// that never sends it cannot ARM); until it arrives the firmware behaves as EE_SO100 (outputs LOW).
// Accepted only while not ARMED / HOMING (and not while the elbow gripper is holding); a change re-sends HELLO.
enum EndEffector : uint8_t { EE_SO100 = 0, EE_ELBOW = 1 };

// HELLO features
#define FEAT_ELBOW 0x01  // PROTO 1.2 (1.1: FEAT_TILT). 0 with the SO-100 module
#define FEAT_GRIP_FB 0x02  // 0 with the SO-100 module (its gripper is on the laptop's servo bus)
#define FEAT_PAN_SERVO 0x04
#define FEAT_ARM_TWO_STAGE 0x08
#define FEAT_THERMAL 0x10

// LOG levels
#define LOG_DEBUG 10
#define LOG_INFO 20
#define LOG_WARN 30
#define LOG_ERROR 40

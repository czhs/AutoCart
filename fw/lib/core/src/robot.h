// AutoCart firmware logic: mode machine, safety, homing, joint/servo/wheel control and the serial protocol.
// Single-threaded: the platform calls tick() once per millisecond from one task. All I/O goes through Hal.
#pragma once
#include <stdint.h>

#include "autocart_protocol.h"
#include "hal.h"
#include "link.h"
#include "params.h"
#include "tmc2209.h"
#include "util.h"

class Robot {
 public:
  void setCliffFitted(bool on) { cliff_fitted_ = on; }   // close-out: cliff ToF optional (removed by default)
  explicit Robot(Hal& hal) : hal_(hal) {}
  void begin();
  void tick();  // call every 1 ms
  void noteOverrun() {
    if (overruns_ < 255) ++overruns_;
  }
  void noteTickUs(uint32_t us) {  // bring-up timing, LOGged once a second
    if (us > tick_max_us_) tick_max_us_ = us;
  }

  // ---- introspection for tests ----
  uint8_t mode() const { return mode_; }
  uint16_t faultBits() const { return faults_; }
  uint8_t homedMask() const;
  bool configOk() const {
    uint32_t m = so100() ? CFG_REQUIRED_MASK_SO100 : CFG_REQUIRED_MASK;
    return (cfg_rx_ & m) == m;
  }
  uint8_t endEffector() const { return ee_; }
  bool so100() const { return ee_ == EE_SO100; }
  bool liftInterlocked() const { return lift_block_ != 0; }  // SO-100: lift held by the r <= 150 / R9 interlock
  uint8_t liftBlockWhy() const { return lift_block_; }       // bit0 stage beyond r 150 / moving out / un-homed, bit1 R9
  float cfg(uint16_t k) const { return cfg_[k]; }
  float liftPos() const;
  float armPos() const;
  float panCmd() const { return pan_cmd_; }
  float wheelRef(int s) const { return w_ref_[s]; }
  float wheelDuty(int s) const { return duty_[s]; }
  uint8_t switchBits() const { return switch_bits_; }
  uint32_t rxErrors() const { return dec_.errors(); }
  uint8_t homingState() const { return hstate_; }
  uint8_t gripFlags() const { return grip_flags_; }
  float gripOut() const { return grip_out_; }
  uint8_t armGate() const { return gate_; }
  bool driveGate() const { return drive_gate_; }
  int32_t encGlitches() const { return enc_glitches_; }
  float elbowCmd() const { return elbow_cmd_; }
  bool elbowKnown() const { return elbow_known_; }
  bool elbowMoving() const { return elbow_moving_; }
  bool elbowStowedSwitch() const { return stowed_sw_; }
  bool gripFbPresent() const { return grip_fb_mv_ >= P::GRIP_FB_PRESENT_MV; }  // SER0044 plugged in = elbow module
  bool driveBlocked() const { return drive_block_; }
  bool baseOnly() const { return base_only_; }
  float tiltBaselinePitch() const { return tilt0_pitch_; }
  const tmc::Bus& tmc() const { return tmc_; }

 private:
  // --- link ---
  void pollSerial();
  void handleFrame(const aclink::Frame& f);
  void handleCmd(const pkt_cmd_t& c, uint8_t seq);
  void handleAction(const pkt_action_t& a, uint8_t seq);
  void handleConfig(const pkt_config_t& c, uint8_t seq);
  void send(uint8_t type, const void* p, uint8_t len);
  void sendAck(uint8_t seq, uint8_t type, uint8_t result, uint8_t detail = 0);
  void sendHello();
  void sendState();
  void log(uint8_t level, const char* fmt, ...);
  // --- safety tick (1 kHz) ---
  void safetyTick();
  void readLadder();
  void readLadderB();
  // --- control tick (200 Hz) ---
  void controlTick();
  void sensorsTick();
  void wheelsTick(float dt);
  void steppersTick();
  void homingTick();
  void servosTick(float dt);
  void batteryTick();
  void updateFaults();
  void retainTick();
  void tmcTick();
  // --- helpers ---
  void setMode(uint8_t m);
  void setFault(uint8_t bit, bool on, uint8_t axis = 0, int32_t data = 0);
  uint8_t armRefusal(bool base_only = false) const;
  bool switchPressed(Stepper a) const;
  float spm(Stepper a) const { return a == ST_LIFT ? cfg_[K_LIFT_STEPS] : P::ARM_STEPS_PER_M; }
  float homePos(Stepper a) const { return a == ST_LIFT ? cfg_[K_LIFT_HOME] : cfg_[K_ARM_HOME]; }
  float lowLimit(Stepper a) const { return homePos(a) + P::HOME_BACKOFF; }
  float highLimit(Stepper a) const { return a == ST_LIFT ? P::LIFT_MAX : P::ARM_MAX; }
  void moveAxis(Stepper a, float pos_m, float v, float acc);
  void holdAxis(Stepper a);
  void unhome(Stepper a, const char* why);
  float gripGapFromFb(uint16_t mv) const;
  float gripUsFromGap(float gap) const;
  float panFromFb(uint16_t mv) const;
  float panUsFromAngle(float a) const;
  float elbowUsFromAngle(float a) const;
  void elbowTick(float dt);
  bool elbowMayStart() const;
  bool baseStill() const;
  bool travelPose() const;
  bool armedLike() const { return mode_ == MODE_ARMED || mode_ == MODE_HOMING; }
  uint8_t jmask() const { return cmd_.joint_mask & (uint8_t)~gate_; }  // joint_mask minus joints gated since ARM
  bool driveCmd() const { return !drive_gate_ && (cmd_.flags & CMDF_DRIVE_ENABLE); }
  void updateArmGate(const pkt_cmd_t& c);
  void startHoming(uint8_t mask);
  void setEndEffector(uint8_t ee);
  bool stageAllowsLift() const;
  void stopHoming();

  Hal& hal_;
  aclink::Decoder dec_;
  uint8_t tx_seq_ = 0;
  uint32_t now_ = 0;  // ms
  uint32_t last_ctrl_ = 0, last_state_ = 0, last_hello_ = 0, last_batt_ = 0;
  uint8_t mode_ = MODE_BOOT;
  uint8_t reset_reason_ = 0;
  uint8_t overruns_ = 0;
  uint32_t tick_max_us_ = 0, last_tick_log_ = 0;

  // faults
  uint16_t faults_ = 0;       // current bits (what STATE reports)
  uint16_t reported_ = 0;     // bits as last sent in FAULT frames
  uint16_t latched_ = 0;
  uint8_t fault_axis_[16] = {0};
  int32_t fault_data_[16] = {0};
  bool soft_limit_seen_ = false;

  // CMD / heartbeat
  pkt_cmd_t cmd_ = {};
  uint8_t cmd_seq_ = 0;
  bool got_cmd_ = false;
  uint32_t last_cmd_ms_ = 0;
  bool hb_ok_ = false;
  uint8_t gate_ = 0;          // joints ignored since ARM until a CMD shows mask clear or a target near the current one
  bool drive_gate_ = false;   // drive ignored since ARM until DRIVE_ENABLE is seen clear (or zero speeds)
  bool gate_logged_ = false;

  // CONFIG
  uint8_t ee_ = P::END_EFFECTOR_DEFAULT;  // end-effector module (CONFIG 26)
  float cfg_[K_COUNT];
  uint32_t cfg_rx_ = 0;

  // VSW / e-stop / battery
  uint16_t vsw_mv_ = 0;
  uint8_t vsw_low_n_ = 0;
  uint32_t vsw_ok_since_ = 0;
  bool vsw_ok_ = false;  // > 11.0 V for 20 ms
  uint8_t es_n_ = 0;     // consecutive digital e-stop sense samples
  bool estop_now_ = false;
  uint32_t lift_run_ms_ = 0;
  bool lift_ran_ = false;
  uint16_t batt_ring_[50] = {0};
  uint8_t batt_n_ = 0, batt_i_ = 0;
  float batt_mean_ = 0;

  // ladder
  uint16_t ladder_mv_ = 0;
  int ladder_raw_ = 0;
  BandDebouncer lad_deb_;
  uint8_t switch_bits_ = 0;
  uint32_t ladder_bad_since_ = 0;
  bool ladder_bad_ = false;
  bool raw_pressed_prev_[ST_COUNT] = {false, false};
  int32_t trip_cand_[ST_COUNT] = {0, 0};
  bool pressed_prev_[ST_COUNT] = {false, false};

  // steppers
  bool homed_[ST_COUNT] = {false, false};
  uint8_t unexpected_mask_ = 0;  // axes un-homed by UNEXPECTED_SWITCH, cleared by re-homing
  int32_t sent_target_[ST_COUNT] = {0, 0};
  uint32_t sent_speed_[ST_COUNT] = {0, 0};
  bool moving_cmd_[ST_COUNT] = {false, false};
  bool holding_[ST_COUNT] = {true, true};

  // homing
  enum HState : uint8_t { H_IDLE, H_LEAVE, H_LEAVE_STOP, H_FAST, H_FAST_STOP, H_BACKOFF, H_SLOW, H_SLOW_STOP, H_FINAL };
  uint8_t home_queue_[2] = {0, 0};
  uint8_t home_qn_ = 0, home_qi_ = 0;
  HState hstate_ = H_IDLE;
  Stepper hax_ = ST_LIFT;
  uint32_t h_deadline_ = 0;

  // servos
  float pan_cmd_ = 0, pan_vel_ = 0, pan_target_ = 0, pan_meas_ = 0;
  uint16_t pan_fb_mv_ = 0;
  float pan_last_meas_ = 0;
  float pan_stall_block_ = 1e9f;  // CMD target that stalled; ignored until it changes
  uint32_t pan_still_since_ = 0;
  float grip_target_ = P::GRIP_GAP_MAX, grip_out_ = P::GRIP_GAP_MAX, grip_meas_ = 0;
  uint16_t grip_fb_mv_ = 0;
  uint8_t grip_flags_ = 0;
  float grip_hist_[8] = {0};
  uint8_t grip_hist_i_ = 0;
  uint32_t grip_hist_t_ = 0;
  uint32_t grip_closing_since_ = 0;
  bool servos_on_ = false;
  bool grip_kept_ = false;  // gripper kept holding through DISARMED / FAULT (never ESTOP: servo power is cut)
  float grip_fb_f_ = 0, pan_fb_f_ = 0;
  bool fb_init_ = false;

  // wheels
  float w_ref_[2] = {0, 0}, integ_[2] = {0, 0}, duty_[2] = {0, 0}, w_meas_[2] = {0, 0};
  int32_t enc_[2] = {0, 0};
  int32_t enc_hist_[2][4] = {{0}};
  uint8_t enc_hist_i_ = 0;
  int32_t enc_raw_prev_[2] = {0, 0}, enc_off_[2] = {0, 0};
  bool enc_init_ = false;
  int32_t enc_glitches_ = 0;
  uint32_t stall_since_[2] = {0, 0}, ovl_since_[2] = {0, 0}, ovl_until_ = 0;
  bool ovl_active_ = false;

  // IMU
  RvcParser rvc_;
  int16_t yaw_ = 0, pitch_ = 0, roll_ = 0;
  uint32_t imu_last_ = 0;
  bool imu_seen_ = false;
  bool tilt_freeze_ = false, tilt_stop_drive_ = false;

  // elbow (servo #3) + ladder B (ELBOW_STOWED only; legacy elbow module, not wired since elec rev C8)
  bool elbow_known_ = false;   // servo has been driven since the last e-stop/boot (PWM kept through DISARMED/FAULT)
  bool elbow_on_ = false;      // pulses are being sent
  float elbow_cmd_ = P::ELBOW_MAX, elbow_vel_ = 0, elbow_target_ = P::ELBOW_MAX;
  bool elbow_moving_ = false;  // a flip is in progress (ramp + settle); every other axis waits
  uint32_t elbow_ramp_done_ = 0, elbow_flip_start_ = 0, elbow_refuse_log_ = 0;
  bool elbow_stow_checked_ = true;
  uint16_t ladder_b_mv_ = 0;
  uint32_t ladder_b_bad_since_ = 0;
  bool ladder_b_bad_ = false;
  bool stowed_sw_ = false;   // debounced (fail-safe default)
  uint16_t stow_n_ = 0;
  bool drive_block_ = false;   // base motion refused by an elbow / gripper interlock (for tests + logs)
  uint8_t drive_block_why_ = 0;
  // SO-100 module: lift interlocks (lift only at r <= 150, R9 via the bridge's TCP_CLEAR)
  uint8_t lift_block_ = 0;
  uint32_t lift_block_log_ = 0;
  bool base_only_ = false;  // ARMED by the bench-only base ARM (wheels only)
  // tilt baseline (zeroed at ARM, elevator CR-E6)
  float tilt0_pitch_ = 0, tilt0_roll_ = 0;

  // cliff
  uint16_t cliff_mm_ = 0xFFFF;
  uint32_t cliff_last_valid_ = 0;
  bool cliff_seen_ = false;
  bool cliff_fitted_ = P::CLIFF_FITTED_DEFAULT;
  uint8_t cliff_drop_n_ = 0;
  bool cliff_override_ = false;

  // tof
  uint32_t tof_last_ = 0;
  bool tof_seen_ = false;

  // TMC2209 UART (elec rev C7)
  tmc::Bus tmc_;
  bool tmc_vm_ = false;       // stage driver VM (BUS_SW, relay)
  bool tmc_lift_vm_ = false;  // lift driver VM (BUS_AO, rev C8): set when the relay closes, cleared on a power loss

  // log rate limit
  uint32_t log_window_ = 0;
  uint8_t log_n_ = 0;
};

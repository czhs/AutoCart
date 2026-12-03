#include "robot.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const uint32_t RETAIN_MAGIC = 0xAC0CA27Bu;

static inline bool isFiniteF(float v) { return !(v != v) && v < 3e38f && v > -3e38f; }
static inline int32_t lroundf32(float v) { return (int32_t)(v < 0 ? v - 0.5f : v + 0.5f); }
static inline bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static uint32_t retainCrc(const Retained& r) {
  return aclink::crc16(reinterpret_cast<const uint8_t*>(&r), offsetof(Retained, crc));
}

// =====================================================================================================================
// setup
// =====================================================================================================================
void Robot::begin() {
  for (int k = 0; k < K_COUNT; ++k) cfg_[k] = CFG_SPEC[k].def;
  ee_ = (uint8_t)cfg_[K_END_EFFECTOR];
  now_ = hal_.millis32();
  last_ctrl_ = last_state_ = last_hello_ = last_batt_ = log_window_ = now_;
  reset_reason_ = hal_.resetReason();

  // Safe outputs first (the pull-downs already hold them LOW through reset).
  hal_.wheelOutput(SIDE_L, 0, false);
  hal_.wheelOutput(SIDE_R, 0, false);
  hal_.servoWrite(SV_GRIP, 0);
  hal_.servoWrite(SV_PAN, 0);
  hal_.servoWrite(SV_ELBOW, 0);  // elbow position unknown until ARM (ELBOW_STOWED closed) or a re-ARM after DISARM

  // Lift-only RTC retention (CONTRACT 1.4): trusted after SW / panic / watchdog resets with the lift stationary.
  Retained r;
  bool warm = reset_reason_ == RR_SW || reset_reason_ == RR_PANIC || reset_reason_ == RR_INT_WDT ||
              reset_reason_ == RR_TASK_WDT || reset_reason_ == RR_WDT;
  if (hal_.retainedLoad(r) && r.magic == RETAIN_MAGIC && r.crc == retainCrc(r) && warm && r.lift_homed &&
      r.lift_stationary && r.lift_steps_per_m >= CFG_SPEC[K_LIFT_STEPS].lo &&
      r.lift_steps_per_m <= CFG_SPEC[K_LIFT_STEPS].hi) {
    cfg_[K_LIFT_STEPS] = r.lift_steps_per_m;
    hal_.stepperSetPos(ST_LIFT, r.lift_steps);
    homed_[ST_LIFT] = true;
    log(LOG_INFO, "lift position retained across reset (reason %u): %.4f m", reset_reason_,
        (double)(r.lift_steps / r.lift_steps_per_m));
  }
  retainTick();
  tmc_.begin();

  sendHello();
  setMode(MODE_DISARMED);
  log(LOG_INFO, "boot: reset_reason %u, proto %u.%u, end effector %s", reset_reason_, PROTO_MAJOR, PROTO_MINOR,
      so100() ? "SO-100" : "elbow");
}

// =====================================================================================================================
// main tick (1 kHz)
// =====================================================================================================================
void Robot::tick() {
  now_ = hal_.millis32();
  pollSerial();
  safetyTick();
  tmcTick();
  if (now_ - last_ctrl_ >= P::CONTROL_DT_MS) {
    uint32_t late = now_ - last_ctrl_;
    last_ctrl_ = (late > 4 * P::CONTROL_DT_MS) ? now_ : last_ctrl_ + P::CONTROL_DT_MS;
    controlTick();
  }
  if (now_ - last_state_ >= P::STATE_DT_MS) {
    last_state_ = (now_ - last_state_ > 4 * P::STATE_DT_MS) ? now_ : last_state_ + P::STATE_DT_MS;
    sendState();
  }
  if (!got_cmd_ && now_ - last_hello_ >= P::HELLO_DT_MS) {
    last_hello_ = now_;
    sendHello();
  }
  if (now_ - last_tick_log_ >= P::TICK_LOG_MS) {  // bring-up timing (the ESP32 main loop measures each tick)
    last_tick_log_ = now_;
    if (tick_max_us_) log(LOG_DEBUG, "tick max %lu us, overruns %u", (unsigned long)tick_max_us_, overruns_);
    tick_max_us_ = 0;
  }
}

// =====================================================================================================================
// link
// =====================================================================================================================
void Robot::pollSerial() {
  uint8_t buf[128];
  aclink::Frame f;
  for (int budget = 0; budget < 8; ++budget) {  // <= 1 KB per ms, far above the 2.4 KB/s downlink
    int n = hal_.serialRead(buf, sizeof(buf));
    if (n <= 0) break;
    for (int i = 0; i < n; ++i)
      if (dec_.push(buf[i], f)) handleFrame(f);
  }
}

void Robot::handleFrame(const aclink::Frame& f) {
  switch (f.type) {
    case PKT_CMD: {
      pkt_cmd_t c;
      memcpy(&c, f.payload, sizeof(c));
      handleCmd(c, f.seq);
      break;
    }
    case PKT_ACTION: {
      pkt_action_t a;
      memcpy(&a, f.payload, sizeof(a));
      handleAction(a, f.seq);
      break;
    }
    case PKT_CONFIG: {
      pkt_config_t c;
      memcpy(&c, f.payload, sizeof(c));
      handleConfig(c, f.seq);
      break;
    }
    default:
      break;  // ESP->PC types echoed back: ignore
  }
}

void Robot::handleCmd(const pkt_cmd_t& in, uint8_t seq) {
  pkt_cmd_t c = in;
  // Non-finite values: wheels -> 0, joints -> not tracked.
  if (!isFiniteF(c.wheel_l)) c.wheel_l = 0;
  if (!isFiniteF(c.wheel_r)) c.wheel_r = 0;
  if (!isFiniteF(c.lift_pos)) c.joint_mask &= ~J_LIFT;
  if (!isFiniteF(c.arm_pos)) c.joint_mask &= ~J_ARM;
  if (!isFiniteF(c.pan_pos)) c.joint_mask &= ~J_PAN;
  if (!isFiniteF(c.grip_gap)) c.joint_mask &= ~J_GRIP;
  if (!isFiniteF(c.elbow_pos)) c.joint_mask &= ~J_ELBOW;
  if (base_only_) c.joint_mask = 0;  // bench base ARM: no stepper / servo is ever commanded
  if (!isFiniteF(c.lift_vmax) || c.lift_vmax < 0) c.lift_vmax = 0;
  if (!isFiniteF(c.arm_vmax) || c.arm_vmax < 0) c.arm_vmax = 0;
  if (!isFiniteF(c.pan_vmax) || c.pan_vmax < 0) c.pan_vmax = 0;
  if (so100()) c.joint_mask &= (uint8_t)~(J_GRIP | J_ELBOW);  // SO-100 module: no gripper / elbow on this MCU

  // SOFT_LIMIT: a tracked target outside the soft range (reported for ~one STATE, CONTRACT 1.3)
  bool clamped = false;
  if ((c.joint_mask & J_LIFT) && (c.lift_pos < lowLimit(ST_LIFT) - 1e-5f || c.lift_pos > highLimit(ST_LIFT) + 1e-5f))
    clamped = true;
  if ((c.joint_mask & J_ARM) && (c.arm_pos < lowLimit(ST_ARM) - 1e-5f || c.arm_pos > highLimit(ST_ARM) + 1e-5f))
    clamped = true;
  if ((c.joint_mask & J_PAN) && (c.pan_pos < -P::PAN_LIMIT - 1e-5f || c.pan_pos > P::PAN_LIMIT + 1e-5f)) clamped = true;
  if ((c.joint_mask & J_GRIP) && (c.grip_gap < -1e-5f || c.grip_gap > P::GRIP_GAP_MAX + 1e-5f)) clamped = true;
  if ((c.joint_mask & J_ELBOW) && (c.elbow_pos < P::ELBOW_MIN - 1e-4f || c.elbow_pos > P::ELBOW_MAX + 1e-4f))
    clamped = true;
  if (fabsf(c.wheel_l) > P::WHEEL_CLAMP || fabsf(c.wheel_r) > P::WHEEL_CLAMP) clamped = true;
  if (clamped) soft_limit_seen_ = true, fault_data_[F_SOFT_LIMIT] = (int32_t)now_;

  updateArmGate(c);
  cmd_ = c;
  cmd_seq_ = seq;
  got_cmd_ = true;
  last_cmd_ms_ = now_;
}

// After ARM, a joint is tracked only once a CMD shows its mask bit clear or a target near where it is now; the drive
// only once DRIVE_ENABLE is seen clear (or with ~zero speeds). A CMD stream left running while disarmed therefore
// cannot move anything on the first tick after ARM.
void Robot::updateArmGate(const pkt_cmd_t& c) {
  if (!gate_ && !drive_gate_) return;
  if (gate_ & J_LIFT && (!(c.joint_mask & J_LIFT) || fabsf(c.lift_pos - liftPos()) <= P::ARM_GATE_LIN)) gate_ &= ~J_LIFT;
  if (gate_ & J_ARM && (!(c.joint_mask & J_ARM) || fabsf(c.arm_pos - armPos()) <= P::ARM_GATE_LIN)) gate_ &= ~J_ARM;
  if (gate_ & J_PAN && (!(c.joint_mask & J_PAN) || fabsf(c.pan_pos - pan_meas_) <= P::ARM_GATE_PAN)) gate_ &= ~J_PAN;
  if (gate_ & J_GRIP && (!(c.joint_mask & J_GRIP) || fabsf(c.grip_gap - grip_meas_) <= P::ARM_GATE_LIN))
    gate_ &= ~J_GRIP;
  if (gate_ & J_ELBOW && (!(c.joint_mask & J_ELBOW) || fabsf(c.elbow_pos - elbow_cmd_) <= P::ARM_GATE_PAN))
    gate_ &= ~J_ELBOW;
  if (drive_gate_ && (!(c.flags & CMDF_DRIVE_ENABLE) ||
                      (fabsf(c.wheel_l) <= P::ARM_GATE_WHEEL && fabsf(c.wheel_r) <= P::ARM_GATE_WHEEL)))
    drive_gate_ = false;
  if ((gate_ || drive_gate_) && !gate_logged_) {
    gate_logged_ = true;
    log(LOG_WARN, "ARM gate: ignoring stale targets (joints 0x%02x, drive %d) until mask/DRIVE_ENABLE clear", gate_,
        drive_gate_);
  }
}

uint8_t Robot::armRefusal(bool base_only) const {
  if (mode_ == MODE_ESTOP) return ARMR_VSW_LOW;
  if (mode_ == MODE_FAULT) return ARMR_LATCHED;
  if (mode_ != MODE_DISARMED) return ARMR_NOT_DISARMED;
  if (!configOk()) return ARMR_CONFIG;
  if (latched_ & (1u << F_BATTERY_LOW)) return ARMR_BATTERY_LOW;
  if (latched_) return ARMR_LATCHED;
  if (!vsw_ok_) return ARMR_VSW_LOW;
  if (tmc_.weld()) return ARMR_DRIVER;  // welded main relay: never, not even for the bench base ARM
  // Bench-only base ARM (ACTION ARM arg ARM_BASE_BENCH, bench.py `arm base`): wheels only. The stepper drivers, the
  // SO-100 interlocks and the module check are skipped; steppers / servos are never commanded (handleCmd, HOME).
  if (base_only) return ARMR_NONE;
  if (!tmc_.ready()) return ARMR_DRIVER;  // rev C7: both TMC2209 configured over UART and read back
  // Physical module check first (rev C8 order): the SER0044 gripper feedback (GPIO36, 10k/10k divider = pull-down) is
  // present exactly when the elbow module is fitted. A wrong CONFIG 26 with the SO-100 mounted would otherwise drop
  // FW2 / R9 (lift at r 339).
  if (gripFbPresent() == so100()) return ARMR_MODULE;
  // SO-100 (elec rev C8): no stowed switch. "Seated on the rest" comes from the SO-100 joint encoders in the laptop's
  // so100 driver; the bridge / mission enforce it (base motion, stage HOME) and the bridge asserts TCP_CLEAR for R9.
  // The SO-100 bus stays powered through an e-stop (it holds its pose), so nothing has to be re-stowed by hand to ARM.
  if (!so100() && !elbow_known_ && !stowed_sw_) {
    return ARMR_ELBOW;  // never start pulses at an unknown elbow angle (no FB)
  }
  return ARMR_NONE;
}

void Robot::handleAction(const pkt_action_t& a, uint8_t seq) {
  switch (a.op) {
    case OP_ARM: {
      if (armedLike()) return sendAck(seq, PKT_ACTION, ACK_OK);
      const bool base = a.arg == ARM_BASE_BENCH;
      uint8_t why = armRefusal(base);
      if (why == ARMR_MODULE) {
        log(LOG_ERROR, "ARM refused: end_effector = %s but gripper feedback reads %u mV (%s): wrong module setting",
            so100() ? "so100" : "elbow", grip_fb_mv_, gripFbPresent() ? "SER0044 present" : "no SER0044");
        return sendAck(seq, PKT_ACTION, ACK_REFUSED_STATE, why);
      }
      if (why) {
        log(LOG_WARN, "ARM refused (detail %u)", why);
        return sendAck(seq, PKT_ACTION, ACK_REFUSED_STATE, why);
      }
      base_only_ = base;
      if (base) log(LOG_WARN, "BENCH base-only ARM: wheels only; lift / arm / SO-100 ignored, HOME refused");
      setMode(MODE_ARMED);
      return sendAck(seq, PKT_ACTION, ACK_OK);
    }
    case OP_DISARM:
      if (mode_ == MODE_ARMED || mode_ == MODE_HOMING || mode_ == MODE_BOOT) setMode(MODE_DISARMED);
      return sendAck(seq, PKT_ACTION, ACK_OK);  // ESTOP / FAULT are already disarmed
    case OP_HOME: {
      if (mode_ == MODE_HOMING) return sendAck(seq, PKT_ACTION, ACK_OK);
      if (mode_ != MODE_ARMED || base_only_) return sendAck(seq, PKT_ACTION, ACK_REFUSED_STATE);
      // SO-100 (rev C8): "home only with the arm seated" is the mission's check (so100 joint encoders), not a switch.
      startHoming(a.arg == 0 ? (J_LIFT | J_ARM) : a.arg);
      return sendAck(seq, PKT_ACTION, ACK_OK);
    }
    case OP_CLEAR_FAULT: {
      uint16_t remaining = 0;
      if (ladder_bad_) remaining |= 1u << F_LADDER_FAULT;
      if (batt_n_ >= 50 && batt_mean_ < P::BATT_LOW_MV) remaining |= 1u << F_BATTERY_LOW;
      if (ladder_b_bad_) remaining |= 1u << F_LADDER_FAULT;
      if (!so100() && !stowed_sw_) remaining |= 1u << F_ELBOW;  // re-pin the fuse, swing the forearm to the stow
      if (tmc_.anyError() || tmc_.weld()) remaining |= 1u << F_DRIVER;
      if (remaining & latched_) {
        log(LOG_WARN, "CLEAR_FAULT refused: cause still present (0x%04x)", remaining & latched_);
        return sendAck(seq, PKT_ACTION, ACK_REFUSED_STATE);
      }
      latched_ = 0;
      if (mode_ == MODE_FAULT) setMode(MODE_DISARMED);
      updateFaults();
      return sendAck(seq, PKT_ACTION, ACK_OK);
    }
    case OP_THERMAL:
      return sendAck(seq, PKT_ACTION, ACK_BAD_ARG);  // no AMG8833 fitted (rev C)
    case OP_REBOOT:
      if (a.arg != 0xA5) return sendAck(seq, PKT_ACTION, ACK_BAD_ARG);
      if (mode_ != MODE_DISARMED) return sendAck(seq, PKT_ACTION, ACK_REFUSED_STATE);
      sendAck(seq, PKT_ACTION, ACK_OK);
      retainTick();
      hal_.reboot();
      return;
    case OP_HELLO_REQ:
      sendAck(seq, PKT_ACTION, ACK_OK);
      sendHello();
      return;
    case OP_OVERRIDE:  // rev C8: the lift nut-separation switch is gone; nothing left to override
      return sendAck(seq, PKT_ACTION, ACK_BAD_ARG);
#ifdef AUTOCART_DEBUG_HANG
    case 0xF0:  // bench-only (env esp32_hangtest): hang the control task, contract test 4b (guard must restart)
      if (a.arg != 0x5A || mode_ != MODE_DISARMED) return sendAck(seq, PKT_ACTION, ACK_BAD_ARG);
      sendAck(seq, PKT_ACTION, ACK_OK);
      for (volatile uint32_t spin = 1; spin;) {
      }
      return;
#endif
    default:
      return sendAck(seq, PKT_ACTION, ACK_BAD_ARG);
  }
}

void Robot::handleConfig(const pkt_config_t& c, uint8_t seq) {
  if (c.key == 0 || c.key >= K_COUNT) return sendAck(seq, PKT_CONFIG, ACK_UNKNOWN_KEY);
  const CfgSpec& s = CFG_SPEC[c.key];
  if (!isFiniteF(c.value) || c.value < s.lo || c.value > s.hi) return sendAck(seq, PKT_CONFIG, ACK_BAD_ARG);
  if (c.key == K_END_EFFECTOR) {  // module switch: integer, never while ARMED / HOMING or while the gripper holds
    if (c.value != 0.0f && c.value != 1.0f) return sendAck(seq, PKT_CONFIG, ACK_BAD_ARG);
    uint8_t ee = (uint8_t)c.value;
    if (ee != ee_ && (armedLike() || grip_kept_)) {
      log(LOG_WARN, "end_effector change refused: DISARM first%s", grip_kept_ ? " and release the item" : "");
      return sendAck(seq, PKT_CONFIG, ACK_REFUSED_STATE);
    }
    cfg_[c.key] = c.value;
    cfg_rx_ |= 1u << c.key;
    sendAck(seq, PKT_CONFIG, ACK_OK);
    if (ee != ee_) setEndEffector(ee);
    return;
  }
  float old = cfg_[c.key];
  cfg_[c.key] = c.value;
  cfg_rx_ |= 1u << c.key;
  // A change to a value the homed coordinate depends on invalidates that axis.
  bool changed = fabsf(old - c.value) > 1e-6f * (fabsf(old) + 1.0f);
  if (changed && (c.key == K_LIFT_STEPS || c.key == K_LIFT_HOME) && homed_[ST_LIFT]) unhome(ST_LIFT, "lift CONFIG changed");
  if (changed && c.key == K_ARM_HOME && homed_[ST_ARM]) unhome(ST_ARM, "arm CONFIG changed");
  sendAck(seq, PKT_CONFIG, ACK_OK);
}

void Robot::send(uint8_t type, const void* p, uint8_t len) {
  uint8_t wire[FRAME_MAX_WIRE];
  size_t n = aclink::encodeFrame(type, tx_seq_, p, len, wire, sizeof(wire));
  if (n == 0) return;
  ++tx_seq_;  // also on a drop, so the bridge sees the gap
  if (hal_.serialWriteFree() < (int)n) return;  // never block
  hal_.serialWrite(wire, (int)n);
}

void Robot::sendAck(uint8_t seq, uint8_t type, uint8_t result, uint8_t detail) {
  pkt_ack_t a = {seq, type, result, detail};
  send(PKT_ACK, &a, sizeof(a));
}

void Robot::sendHello() {
  pkt_hello_t h;
  h.proto_major = PROTO_MAJOR;
  h.proto_minor = PROTO_MINOR;
  h.git_hash = hal_.gitHash();
  h.reset_reason = reset_reason_;
  h.features = so100() ? P::FEATURES_SO100 : P::FEATURES_ELBOW;
  h.arm_max = P::ARM_MAX;
  h.lift_steps_per_m = CFG_SPEC[K_LIFT_STEPS].def;
  h.pan_steps_per_rad = 0.0f;
  send(PKT_HELLO, &h, sizeof(h));
}

void Robot::log(uint8_t level, const char* fmt, ...) {
  if (now_ - log_window_ >= 1000) {
    log_window_ = now_;
    log_n_ = 0;
  }
  if (log_n_ >= P::LOG_MAX_PER_S) return;
  ++log_n_;
  uint8_t p[122];
  p[0] = level;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(reinterpret_cast<char*>(p + 1), 121, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > 120) n = 120;
  send(PKT_LOG, p, (uint8_t)(n + 1));
}

void Robot::sendState() {
  pkt_state_t s;
  memset(&s, 0, sizeof(s));
  s.t_us = hal_.micros32();
  s.cmd_seq = cmd_seq_;
  s.mode = mode_;
  s.fault_bits = faults_;
  s.enc_l = enc_[SIDE_L];
  s.enc_r = enc_[SIDE_R];
  s.lift_pos = liftPos();
  s.arm_pos = armPos();
  s.pan_pos = pan_meas_;
  s.elbow_pos = (elbow_known_ && !so100()) ? elbow_cmd_ : NAN;
  s.grip_gap = so100() ? NAN : grip_meas_;  // SO-100: its gripper is on the laptop's servo bus
  s.yaw = yaw_;
  s.pitch = pitch_;
  s.roll = roll_;
  s.homed_mask = homedMask();
  uint8_t mv = 0;
  if (hal_.stepperRunning(ST_LIFT)) mv |= J_LIFT;
  if (hal_.stepperRunning(ST_ARM)) mv |= J_ARM;
  if (servos_on_ && (fabsf(pan_cmd_ - pan_target_) > 0.01f || fabsf(pan_vel_) > 1e-3f)) mv |= J_PAN;
  if (servos_on_ && !so100() && !(grip_flags_ & 1) && fabsf(grip_meas_ - grip_out_) > P::GRIP_CONTACT_SHORT)
    mv |= J_GRIP;
  if (elbow_moving_) mv |= J_ELBOW;
  s.moving_mask = mv;
  s.switch_bits = (uint8_t)(switch_bits_ | (stowed_sw_ ? SW_ELBOW_STOWED : 0) | (ladder_b_bad_ ? SW_LADDER_B_BAD : 0));
  s.grip_flags = grip_flags_;
  s.vsw_mV = vsw_mv_;
  s.ladder_mV = ladder_mv_;
  s.grip_fb_mV = grip_fb_mv_;  // raw in both modules: ~0 mV with the SO-100 (no SER0044) = the module check
  bool cliff_fresh = cliff_seen_ && (now_ - cliff_last_valid_) < P::CLIFF_STALE_MS;
  s.ladder_b_mV = ladder_b_mv_;
  uint32_t age = cliff_seen_ ? now_ - cliff_last_valid_ : 255;
  s.cliff_age = age > 255 ? 255 : (uint8_t)age;
  uint8_t h = 0;
  if (hb_ok_) h |= H_HEARTBEAT_OK;
  if (!(faults_ & (1u << F_IMU_STALE))) h |= H_IMU_OK;
  if (cliff_fresh) h |= H_CLIFF_OK;
  if (configOk()) h |= H_CONFIG_OK;
  if (cliff_override_) h |= H_CLIFF_OVERRIDE;
  s.health = h;
  uint32_t e = dec_.errors();
  s.rx_crc_err = e > 0xFFFF ? 0xFFFF : (uint16_t)e;
  s.amg_err = 0;
  s.tof_err = 0;  // no gripper ToF (removed 2026-11-22)
  s.reset_reason = reset_reason_;
  s.overruns = overruns_;
  send(PKT_STATE, &s, sizeof(s));
}

// =====================================================================================================================
// mode machine
// =====================================================================================================================
void Robot::setMode(uint8_t m) {
  uint8_t old = mode_;
  if (m == old) return;
  mode_ = m;
  if (m == MODE_DISARMED || m == MODE_ESTOP || m == MODE_FAULT) {
    stopHoming();
    for (int s = 0; s < 2; ++s) {
      hal_.wheelOutput((Side)s, 0, false);  // coast
      w_ref_[s] = integ_[s] = duty_[s] = 0;
      stall_since_[s] = ovl_since_[s] = 0;
    }
    // E-stop (elec rev C8): the relay cuts the STAGE driver VM only; the LIFT driver is on the always-on bus and keeps
    // holding (full current, no standstill reduction), so a stationary lift stays homed through an e-stop. A lift that
    // was stepping is stopped dead (no ramp) and may have slipped a step: it is un-homed if it ran within
    // ESTOP_LIFT_UNHOME_MS. A real power loss (lift driver silent / reset) un-homes it in tmcTick.
    bool lift_recent = hal_.stepperRunning(ST_LIFT) || (lift_ran_ && now_ - lift_run_ms_ < P::ESTOP_LIFT_UNHOME_MS);
    for (int a = 0; a < ST_COUNT; ++a) {
      if (m == MODE_ESTOP) hal_.stepperForceStop((Stepper)a);
      else hal_.stepperStop((Stepper)a);
      holding_[a] = true;
    }
    // Gripper: a held object stays held through DISARMED and FAULT (a wheel stall must not drop the jar). It is
    // released only by an explicit opening CMD after re-ARM, or by ESTOP (servo power is cut anyway).
    bool keep_grip = m != MODE_ESTOP && (grip_kept_ || (servos_on_ && (grip_flags_ & 0x02)));
    if (!keep_grip) {
      hal_.servoWrite(SV_GRIP, 0);
      grip_flags_ = 0;
    } else if (!grip_kept_) {
      log(LOG_INFO, "gripper keeps holding at %.1f mm while %s", (double)(grip_out_ * 1000),
          m == MODE_FAULT ? "FAULT" : "DISARMED");
    }
    grip_kept_ = keep_grip;
    hal_.servoWrite(SV_PAN, 0);
    // Elbow: no feedback, so the pulse is KEPT through DISARMED / FAULT (the angle stays known and nothing snaps on
    // re-ARM). A flip in progress stops where it is. ESTOP cuts servo power: the angle becomes unknown.
    elbow_target_ = elbow_cmd_;
    elbow_vel_ = 0;
    elbow_moving_ = false;
    if (m == MODE_ESTOP) {
      hal_.servoWrite(SV_ELBOW, 0);
      elbow_on_ = false;
      elbow_known_ = false;
    }
    servos_on_ = false;
    cliff_override_ = false;
    gate_ = 0;
    drive_gate_ = false;
    if (m == MODE_ESTOP && old != MODE_BOOT) {
      if (homed_[ST_ARM]) unhome(ST_ARM, "e-stop");
      if (homed_[ST_LIFT] && lift_recent) unhome(ST_LIFT, "e-stop while moving (stopped dead: a step may have slipped)");
    }
  }
  if (m == MODE_ARMED && old == MODE_DISARMED) {
    // Command each servo to where it is now (no snap when it is re-powered), CONTRACT 1.3 ARM.
    grip_fb_f_ = grip_fb_mv_ = hal_.adcMilliVolts(ADC_GRIP_FB);
    pan_fb_f_ = pan_fb_mv_ = hal_.adcMilliVolts(ADC_PAN_FB);
    fb_init_ = true;
    grip_meas_ = gripGapFromFb(grip_fb_mv_);
    pan_meas_ = panFromFb(pan_fb_mv_);
    pan_target_ = pan_cmd_ = clampf(pan_meas_, -P::PAN_LIMIT, P::PAN_LIMIT);
    pan_vel_ = 0;
    pan_last_meas_ = pan_meas_;
    pan_still_since_ = now_;
    grip_closing_since_ = 0;
    for (int i = 0; i < 8; ++i) grip_hist_[i] = grip_meas_;
    if (!grip_kept_) {  // a held object keeps its hold point and flags
      grip_target_ = grip_out_ = clampf(grip_meas_, 0, P::GRIP_GAP_MAX);
      grip_flags_ = 0;
    }
    grip_kept_ = false;
    servos_on_ = true;
    hal_.servoWrite(SV_PAN, panUsFromAngle(pan_cmd_));
    if (so100()) {  // SO-100 module: GPIO13 / GPIO19 stay LOW (no pulses); its servos are driven from the laptop
      hal_.servoWrite(SV_GRIP, 0);
      hal_.servoWrite(SV_ELBOW, 0);
      grip_flags_ = 0;
      elbow_on_ = elbow_known_ = elbow_moving_ = false;
    } else {
      hal_.servoWrite(SV_GRIP, gripUsFromGap(grip_out_));
      if (!elbow_known_) {  // armRefusal guarantees ELBOW_STOWED is closed here
        elbow_cmd_ = elbow_target_ = P::ELBOW_MAX;
        elbow_known_ = true;
        elbow_stow_checked_ = true;
      }
      elbow_vel_ = 0;
      elbow_moving_ = false;
      elbow_on_ = true;
      hal_.servoWrite(SV_ELBOW, elbowUsFromAngle(elbow_cmd_));
    }
    // Tilt baseline (elevator CR-E6): zero the BNO085 mount offset at ARM, only if the reading is plausible for a level
    // floor (a slope must never be zeroed away).
    if (imu_seen_ && now_ - imu_last_ < P::IMU_STALE_MS && fabsf(pitch_ * 0.01f) <= P::TILT_ZERO_MAX_DEG &&
        fabsf(roll_ * 0.01f) <= P::TILT_ZERO_MAX_DEG) {
      tilt0_pitch_ = pitch_ * 0.01f;
      tilt0_roll_ = roll_ * 0.01f;
    } else {
      tilt0_pitch_ = tilt0_roll_ = 0;
      log(LOG_WARN, "tilt baseline not zeroed (IMU stale or |pitch|,|roll| > %.0f deg)", (double)P::TILT_ZERO_MAX_DEG);
    }
    for (int s = 0; s < 2; ++s) w_ref_[s] = integ_[s] = 0;
    for (int a = 0; a < ST_COUNT; ++a) holding_[a] = true;
    // Stale targets streamed while disarmed must not move anything (see updateArmGate).
    gate_ = J_LIFT | J_ARM | J_PAN | J_GRIP | J_ELBOW;
    drive_gate_ = true;
    gate_logged_ = false;
    lift_block_ = 0;
    if ((cfg_rx_ & 0xF00000u) != 0xF00000u)
      log(LOG_WARN, "pan calibration CONFIG 20-23 not all received: using compiled defaults");
  }
  if (m == MODE_HOMING)
    for (int a = 0; a < ST_COUNT; ++a) holdAxis((Stepper)a);
  static const char* names[] = {"BOOT", "DISARMED", "HOMING", "ARMED", "ESTOP", "FAULT"};
  log(LOG_INFO, "mode %s -> %s", names[old < 6 ? old : 0], names[m < 6 ? m : 0]);
  updateFaults();
}

void Robot::setFault(uint8_t bit, bool on, uint8_t axis, int32_t data) {
  if (!on) return;
  fault_axis_[bit] = axis;
  fault_data_[bit] = data;
  if ((1u << bit) & LATCHING_FAULTS) {
    if (!(latched_ & (1u << bit))) {
      latched_ |= (uint16_t)(1u << bit);
      updateFaults();
    }
    if (armedLike()) setMode(MODE_FAULT);
  }
}

void Robot::updateFaults() {
  uint16_t f = latched_;
  if (!hb_ok_) f |= 1u << F_HEARTBEAT;
  if (mode_ == MODE_ESTOP || estop_now_) f |= 1u << F_ESTOP;
  if (ovl_active_) f |= 1u << F_DRIVE_OVERLOAD;
  if (batt_n_ >= 50 && batt_mean_ < P::BATT_WARN_MV) f |= 1u << F_BATTERY_WARN;
  if (cliff_fitted_) {
    if (cliff_drop_n_ >= P::CLIFF_SAMPLES) f |= 1u << F_CLIFF;
    if (!cliff_seen_ || now_ - cliff_last_valid_ >= P::CLIFF_STALE_MS) f |= 1u << F_CLIFF_STALE;
  }
  if (!imu_seen_ || now_ - imu_last_ >= P::IMU_STALE_MS) f |= 1u << F_IMU_STALE;
  if (soft_limit_seen_ && now_ - (uint32_t)fault_data_[F_SOFT_LIMIT] < 25) f |= 1u << F_SOFT_LIMIT;
  else soft_limit_seen_ = false;
  if (unexpected_mask_) f |= 1u << F_UNEXPECTED_SWITCH;
  if (tmc_.anyError() || tmc_.weld()) f |= 1u << F_DRIVER;  // shown while present even when not latched
  faults_ = f;
  uint16_t edges = f ^ reported_;
  if (!edges) return;
  for (uint8_t b = 0; b < 16; ++b) {
    if (!(edges & (1u << b))) continue;
    pkt_fault_t p;
    p.code = b;
    p.axis = fault_axis_[b];
    p.active = (f >> b) & 1;
    p.data = b == F_SOFT_LIMIT ? 0 : fault_data_[b];
    send(PKT_FAULT, &p, sizeof(p));
  }
  reported_ = f;
}

// =====================================================================================================================
// safety tick: VSW (e-stop) and the home-switch ladder, every 1 ms
// =====================================================================================================================
void Robot::safetyTick() {
  uint32_t mv = (uint32_t)(hal_.adcMilliVolts(ADC_VSW) * P::VSW_DIVIDER + 0.5f);
  vsw_mv_ = mv > 65535 ? 65535 : (uint16_t)mv;
  if (vsw_mv_ < P::VSW_ESTOP_MV) {
    if (vsw_low_n_ < 255) ++vsw_low_n_;
  } else {
    vsw_low_n_ = 0;
  }
  if (vsw_mv_ > P::VSW_ARM_MV) {
    if (!vsw_ok_since_) vsw_ok_since_ = now_ ? now_ : 1;
    vsw_ok_ = now_ - vsw_ok_since_ >= P::VSW_OK_MS;
  } else {
    vsw_ok_since_ = 0;
    vsw_ok_ = false;
  }
  // Digital e-stop sense (if fitted) is the fast path; VSW then needs a longer confirmation.
  int es = hal_.estopSense();
  if (es > 0) {
    if (es_n_ < 255) ++es_n_;
  } else {
    es_n_ = 0;
  }
  uint8_t vsw_need = es >= 0 ? P::VSW_LOW_SAMPLES_WITH_SENSE : P::VSW_LOW_SAMPLES;
  estop_now_ = vsw_low_n_ >= vsw_need || es_n_ >= P::ESTOP_SENSE_SAMPLES;
  if (hal_.stepperRunning(ST_LIFT)) {
    lift_run_ms_ = now_;
    lift_ran_ = true;
  }
  if (estop_now_ && mode_ != MODE_ESTOP && mode_ != MODE_BOOT) {
    fault_data_[F_ESTOP] = vsw_mv_;
    setMode(MODE_ESTOP);
  } else if (mode_ == MODE_ESTOP && vsw_ok_ && es <= 0) {
    setMode(MODE_DISARMED);
  }
  readLadder();
  if (!so100()) readLadderB();  // rev C8: ladder B (GPIO14) is not wired; only the legacy elbow module path reads it
}

// TMC2209 UART (elec rev C7): configure + verify both drivers whenever VM appears, poll them while it stays, and turn
// their events into F_DRIVER / LOG. vm_on = the relay is closed (VSW armed level); vm_surely_off = coil side ~0 V.
static const char* tmcErrName(uint8_t e) {
  static const char* n[] = {"ok", "no reply", "wrong chip or straps", "write lost", "read-back mismatch",
                            "driver reset (VM dip)", "over-temperature", "short to GND/VS", "charge-pump undervoltage",
                            "VM on during e-stop (welded relay?)"};
  return e < 10 ? n[e] : "?";
}

void Robot::tmcTick() {
  // Stage driver VM (BUS_SW): rises with vsw_ok_ (20 ms above 11 V), falls only with a confirmed e-stop.
  if (vsw_ok_) tmc_vm_ = true;
  else if (estop_now_) tmc_vm_ = false;
  // Lift driver VM (BUS_AO, rev C8): the relay closing proves BUS_AO is live; an e-stop does NOT remove it. It is only
  // assumed gone when the lift driver itself stops answering while the relay is open (J1 out, F1/F3 blown, flat pack):
  // see the E_NO_REPLY case below. A GSTAT reset (brownout) re-configures it through the normal path.
  if (vsw_ok_) tmc_lift_vm_ = true;
  tmc_.tick(hal_, now_, tmc_lift_vm_, tmc_vm_, vsw_mv_ < P::VSW_SURELY_OFF_MV);
  tmc::Event e;
  while (tmc_.pollEvent(e)) {
    uint8_t ax = e.axis == ST_LIFT ? AX_LIFT : e.axis == ST_ARM ? AX_ARM : AX_NONE;
    const char* name = e.axis == ST_LIFT ? "lift" : e.axis == ST_ARM ? "arm" : "bus";
    switch (e.kind) {
      case tmc::EV_CONFIGURED:
        log(LOG_INFO, "TMC2209 %s configured + verified (IHOLD_IRUN 0x%05lx)", name, (unsigned long)e.data);
        break;
      case tmc::EV_OTPW:
        log(LOG_WARN, "TMC2209 %s over-temperature PRE-warning (DRV_STATUS 0x%08lx): check its heatsink", name,
            (unsigned long)e.data);
        break;
      case tmc::EV_ERROR:
      case tmc::EV_RESET:
      case tmc::EV_WELD:
        // code 1 split by the echo (log text only, <= 120 chars): which half of the UART bus to look at
        if (e.err == tmc::E_NO_REPLY && e.data == tmc::NR_NO_ECHO)
          log(LOG_ERROR, "TMC2209 %s: no reply, NO ECHO of our bytes: ESP32 side (GPIO19, 1k, GPIO13, bus joint)", name);
        else if (e.err == tmc::E_NO_REPLY && e.data == tmc::NR_NO_ANSWER)
          log(LOG_ERROR, "TMC2209 %s: no reply, echo OK, addr %u silent: driver side (seating, strap, VM/F3, chip)", name,
              (unsigned)tmc::axisConfig(e.axis == ST_LIFT ? ST_LIFT : ST_ARM).addr);
        else if (e.err == tmc::E_NO_REPLY && e.data == tmc::NR_BAD_REPLY)
          log(LOG_ERROR, "TMC2209 %s: no reply, echo OK, reply corrupt: bad contact / noise on the UART bus", name);
        else
          log(LOG_ERROR, "TMC2209 %s: %s (0x%08lx)", name, tmcErrName(e.err), (unsigned long)e.data);
        // Lift driver lost (no reply, reset, short, over-temperature): its outputs were off, the carriage may have
        // moved (the Tr8x8 back-drives): the position is no longer trusted (rev C8: the only way the lift un-homes
        // besides an e-stop while stepping).
        if (e.axis == ST_LIFT && homed_[ST_LIFT]) unhome(ST_LIFT, "lift driver lost (power loss / driver fault)");
        if (e.axis == ST_LIFT && e.err == tmc::E_NO_REPLY && !tmc_vm_) {
          tmc_lift_vm_ = false;  // relay open and the lift driver silent: power loss; re-tried when the relay closes
          log(LOG_WARN, "lift driver silent during the e-stop: battery / F3 power lost (re-home after power returns)");
        }
        if ((armedLike() && !base_only_) || e.kind == tmc::EV_WELD) {  // bench base ARM: steppers unused
          setFault(F_DRIVER, true, ax, e.err);  // latching: FAULT if armed (steppers stop)
        } else {
          fault_axis_[F_DRIVER] = ax;
          fault_data_[F_DRIVER] = e.err;
        }
        updateFaults();
        break;
      default: break;
    }
  }
}

// Ladder B (GPIO14), LEGACY ELBOW MODULE ONLY (elec rev C8: not wired on the SO-100 build, the nut-separation switch
// is deleted): ELBOW_STOWED (bit1 open = not stowed). An out-of-range reading counts as "not stowed" (fail-safe) and
// latches LADDER_FAULT.
void Robot::readLadderB() {
  ladder_b_mv_ = hal_.adcMilliVolts(ADC_LADDER_B);
  int raw = ladderBand(ladder_b_mv_);
  if (raw < 0) {
    if (!ladder_b_bad_since_) ladder_b_bad_since_ = now_ ? now_ : 1;
    if (!ladder_b_bad_ && now_ - ladder_b_bad_since_ >= P::LAD_FAULT_MS) {
      ladder_b_bad_ = true;
      log(LOG_ERROR, "LADDER_FAULT (ladder B, elbow stow switch): %u mV for 100 ms", ladder_b_mv_);
      setFault(F_LADDER_FAULT, true, AX_ELBOW, ladder_b_mv_);
    }
    raw = 3;
  } else {
    ladder_b_bad_since_ = 0;
    ladder_b_bad_ = false;
  }
  bool stowed_raw = !(raw & 2);
  if (stowed_raw != stowed_sw_) {
    if (++stow_n_ >= (stowed_raw ? P::LADB_STOW_DEBOUNCE : P::LADB_STOW_OPEN_DEBOUNCE)) stowed_sw_ = stowed_raw, stow_n_ = 0;
  } else {
    stow_n_ = 0;
  }
}

bool Robot::switchPressed(Stepper a) const { return (switch_bits_ >> (a == ST_LIFT ? 0 : 1)) & 1; }

void Robot::readLadder() {
  ladder_mv_ = hal_.adcMilliVolts(ADC_LADDER);
  int raw = ladderBand(ladder_mv_);
  ladder_raw_ = raw;
  if (raw < 0) {
    if (!ladder_bad_since_) ladder_bad_since_ = now_ ? now_ : 1;
    if (!ladder_bad_ && now_ - ladder_bad_since_ >= P::LAD_FAULT_MS) {
      ladder_bad_ = true;
      log(LOG_ERROR, "LADDER_FAULT: %u mV for 100 ms", ladder_mv_);
      for (int a = 0; a < ST_COUNT; ++a) hal_.stepperForceStop((Stepper)a);
      setFault(F_LADDER_FAULT, true, AX_NONE, ladder_mv_);
    }
  } else {
    ladder_bad_since_ = 0;
    ladder_bad_ = false;
  }
  // First raw sample of a press: remember the step counter (the debounce adds 5 ms of travel otherwise).
  for (int a = 0; a < ST_COUNT; ++a) {
    bool rp = raw >= 0 ? ((raw >> a) & 1) : raw_pressed_prev_[a];
    if (rp && !raw_pressed_prev_[a]) trip_cand_[a] = hal_.stepperPos((Stepper)a);
    raw_pressed_prev_[a] = rp;
  }
  int st = lad_deb_.push(raw);
  switch_bits_ = (uint8_t)(st & 3) | (raw < 0 ? 0x80 : 0);
  for (int a = 0; a < ST_COUNT; ++a) {
    bool p = (st >> a) & 1;
    if (p && !pressed_prev_[a] && mode_ != MODE_BOOT) {
      bool homing_this = mode_ == MODE_HOMING && hstate_ != H_IDLE && hax_ == a;
      // Only an axis whose counter matters (homed) or that is moving is affected; a parked, un-homed axis that
      // powers up on its switch is found by homing (LEAVE), not reported here.
      if (!homing_this && (homed_[a] || hal_.stepperRunning((Stepper)a))) {
        hal_.stepperForceStop((Stepper)a);
        holding_[a] = true;
        unexpected_mask_ |= (uint8_t)(1u << a);
        fault_axis_[F_UNEXPECTED_SWITCH] = a == ST_LIFT ? AX_LIFT : AX_ARM;
        fault_data_[F_UNEXPECTED_SWITCH] = hal_.stepperPos((Stepper)a);
        unhome((Stepper)a, "UNEXPECTED_SWITCH");
        updateFaults();
      }
    }
    pressed_prev_[a] = p;
  }
}

void Robot::unhome(Stepper a, const char* why) {
  if (homed_[a]) log(LOG_WARN, "%s un-homed: %s", a == ST_LIFT ? "lift" : "arm", why);
  homed_[a] = false;
  if (a == ST_LIFT) retainTick();
}

// =====================================================================================================================
// control tick (200 Hz)
// =====================================================================================================================
void Robot::controlTick() {
  const float dt = P::CONTROL_DT_MS * 1e-3f;
  sensorsTick();
  batteryTick();
  hb_ok_ = got_cmd_ && (now_ - last_cmd_ms_) < (uint32_t)cfg_[K_HB_TIMEOUT];
  if (mode_ == MODE_HOMING && !hb_ok_) {
    log(LOG_WARN, "homing cancelled: heartbeat lost");
    stopHoming();
    setMode(MODE_ARMED);
  }
  if (mode_ == MODE_HOMING) homingTick();
  if (mode_ == MODE_ARMED) steppersTick();
  servosTick(dt);
  wheelsTick(dt);
  retainTick();
  updateFaults();
}

void Robot::sensorsTick() {
  // IMU (BNO085 UART-RVC, 100 Hz)
  uint8_t buf[64];
  RvcSample s;
  for (int k = 0; k < 4; ++k) {
    int n = hal_.imuRead(buf, sizeof(buf));
    if (n <= 0) break;
    for (int i = 0; i < n; ++i)
      if (rvc_.push(buf[i], s)) {
        yaw_ = s.yaw;
        pitch_ = s.pitch;
        roll_ = s.roll;
        imu_last_ = now_;
        imu_seen_ = true;
      }
  }
  // Cliff ToF
  uint16_t mm;
  bool valid;
  while (hal_.cliffSample(&mm, &valid)) {
    if (!valid) continue;
    cliff_mm_ = mm;
    cliff_last_valid_ = now_;
    cliff_seen_ = true;
    bool drop = (float)mm > cfg_[K_CLIFF_FLOOR] + cfg_[K_CLIFF_DROP];
    if (drop) {
      if (cliff_drop_n_ < 255) ++cliff_drop_n_;
      if (cliff_drop_n_ == P::CLIFF_SAMPLES) fault_data_[F_CLIFF] = mm;
    } else {
      cliff_drop_n_ = 0;
    }
  }
  // Gripper ToF (8x8)
  pkt_tof_t t;
  if (hal_.tofFrame(t.range)) {
    t.t_us = hal_.micros32();
    t.n = 64;
    tof_last_ = now_;
    tof_seen_ = true;
    send(PKT_TOF, &t, sizeof(t));
  }
  // Servo feedback
  // Servo feedback: one conversion per channel per tick into a first-order IIR (tau ~25 ms), not a burst.
  float g = hal_.adcMilliVolts(ADC_GRIP_FB), pn = hal_.adcMilliVolts(ADC_PAN_FB);
  if (!fb_init_) {
    grip_fb_f_ = g;
    pan_fb_f_ = pn;
    fb_init_ = true;
  }
  grip_fb_f_ += P::FB_IIR_ALPHA * (g - grip_fb_f_);
  pan_fb_f_ += P::FB_IIR_ALPHA * (pn - pan_fb_f_);
  grip_fb_mv_ = (uint16_t)(grip_fb_f_ + 0.5f);
  pan_fb_mv_ = (uint16_t)(pan_fb_f_ + 0.5f);
  grip_meas_ = gripGapFromFb(grip_fb_mv_);
  pan_meas_ = panFromFb(pan_fb_mv_);
  // Tilt interlock (base SAFETY_INTERLOCKS). Only with a live IMU; IMU_STALE is reported separately.
  bool imu_ok = imu_seen_ && now_ - imu_last_ < P::IMU_STALE_MS;
  bool freeze = false, stop_drive = false;
  if (imu_ok) {
    float tilt = fmaxf(fabsf(pitch_ * 0.01f - tilt0_pitch_), fabsf(roll_ * 0.01f - tilt0_roll_));
    bool tp = travelPose();
    freeze = !tp && tilt > P::TILT_LIMIT_DEG;
    stop_drive = freeze || (tp && tilt > P::TILT_LIMIT_TRAVEL_DEG);
  }
  if (freeze != tilt_freeze_ || stop_drive != tilt_stop_drive_)
    log(freeze || stop_drive ? LOG_WARN : LOG_INFO, "tilt interlock: freeze %d, drive stop %d (pitch %d roll %d)",
        freeze, stop_drive, pitch_, roll_);
  tilt_freeze_ = freeze;
  tilt_stop_drive_ = stop_drive;
}

void Robot::batteryTick() {
  if (now_ - last_batt_ < 100) return;
  last_batt_ = now_;
  if (mode_ == MODE_ESTOP || vsw_mv_ < P::VSW_ESTOP_MV) {
    batt_n_ = 0;
    batt_i_ = 0;
    return;
  }
  batt_ring_[batt_i_] = vsw_mv_;
  batt_i_ = (uint8_t)((batt_i_ + 1) % 50);
  if (batt_n_ < 50) ++batt_n_;
  uint32_t sum = 0;
  for (int i = 0; i < batt_n_; ++i) sum += batt_ring_[i];
  batt_mean_ = (float)sum / batt_n_;
  if (batt_n_ >= 50 && batt_mean_ < P::BATT_LOW_MV && !(latched_ & (1u << F_BATTERY_LOW))) {
    log(LOG_ERROR, "BATTERY_LOW: 5 s mean %u mV", (unsigned)batt_mean_);
    setFault(F_BATTERY_LOW, true, AX_NONE, (int32_t)batt_mean_);
  }
  fault_data_[F_BATTERY_WARN] = (int32_t)batt_mean_;
}

bool Robot::travelPose() const {
  return homed_[ST_LIFT] && homed_[ST_ARM] && liftPos() <= P::TRAVEL_LIFT_MAX && armPos() <= P::TRAVEL_REACH_MAX;
}

float Robot::liftPos() const { return hal_.stepperPos(ST_LIFT) / cfg_[K_LIFT_STEPS]; }
float Robot::armPos() const { return hal_.stepperPos(ST_ARM) / P::ARM_STEPS_PER_M; }

uint8_t Robot::homedMask() const {
  uint8_t m = so100() ? 0 : J_GRIP;  // gripper servo: always reports homed (CONTRACT 1.3); SO-100: not on this MCU
  if (homed_[ST_LIFT]) m |= J_LIFT;
  if (homed_[ST_ARM]) m |= J_ARM;
  if (armedLike()) m |= J_PAN;  // pan servo: homed whenever armed (CONTRACT 2.2 servo path)
  if (elbow_known_ && !so100()) m |= J_ELBOW;  // elbow servo: angle known (ARMed with ELBOW_STOWED closed, kept since)
  return m;
}

// ---- steppers ----
void Robot::moveAxis(Stepper a, float pos_m, float v, float acc) {
  float k = spm(a);
  int32_t steps = lroundf32(pos_m * k);
  uint32_t hz = (uint32_t)(v * k + 0.5f);
  if (hz < 1) hz = 1;
  uint32_t acc_hz = (uint32_t)(acc * k + 0.5f);
  if (acc_hz < 1) acc_hz = 1;
  if (holding_[a] || steps != sent_target_[a] || hz != sent_speed_[a]) {
    hal_.stepperMoveTo(a, steps, hz, acc_hz);
    sent_target_[a] = steps;
    sent_speed_[a] = hz;
    holding_[a] = false;
  }
}

void Robot::holdAxis(Stepper a) {
  if (!holding_[a]) {
    hal_.stepperStop(a);
    holding_[a] = true;
  }
}

// SO-100 module (paths_b.py "the lift moves only with the stage at r <= 150"): the stage must be homed, at r <= 150 mm
// and not running towards a target beyond it. At r 339 the deck passes the board edge at 7 mm (-3 mm docked too close).
bool Robot::stageAllowsLift() const {
  if (!homed_[ST_ARM]) return false;
  if (hal_.stepperPos(ST_ARM) > lroundf32((P::SO100_LIFT_R_MAX + P::SO100_LIFT_R_TOL) * P::ARM_STEPS_PER_M)) return false;
  if (hal_.stepperRunning(ST_ARM) && sent_target_[ST_ARM] > lroundf32(P::SO100_LIFT_R_MAX * P::ARM_STEPS_PER_M))
    return false;
  return true;
}

void Robot::steppersTick() {
  bool lift_go = false;  // SO-100: the lift is (being) commanded to move this tick -> the stage stays at r <= 150
  const uint8_t block_prev = lift_block_;
  lift_block_ = 0;
  for (int i = 0; i < ST_COUNT; ++i) {
    Stepper a = (Stepper)i;
    uint8_t bit = a == ST_LIFT ? J_LIFT : J_ARM;
    if (!homed_[a] || !hb_ok_ || !(jmask() & bit) || ladder_bad_) {
      holdAxis(a);
      continue;
    }
    if (elbow_moving_) {  // R-E4: the elbow flips alone; lift and arm wait (they were stationary when it started)
      holdAxis(a);
      continue;
    }
    float want = a == ST_LIFT ? cmd_.lift_pos : cmd_.arm_pos;
    float target = clampf(want, lowLimit(a), highLimit(a));
    float cur = a == ST_LIFT ? liftPos() : armPos();
    if (so100()) {
      if (a == ST_LIFT) {
        // FW2: lift only at r <= 150 (both directions); R9: no UPWARD lift move unless the bridge asserts TCP_CLEAR
        // (rev C8: set while the so100 driver reports the arm seated on its rest from its joint encoders). The 10 mm
        // lift-off after a grasp is an SO-100 Cartesian move (chain L1), never the lift: no exception is needed here.
        uint8_t why = 0;
        bool wants = hal_.stepperRunning(ST_LIFT) || lroundf32(target * spm(a)) != hal_.stepperPos(ST_LIFT);
        if (wants) {
          if (!stageAllowsLift()) why |= 1;
          if (target > cur + 1e-4f && !(cmd_.flags & CMDF_TCP_CLEAR)) why |= 2;
        }
        if (why && (why != block_prev || now_ - lift_block_log_ > 2000)) {
          lift_block_log_ = now_;
          log(LOG_WARN, "lift held:%s%s (stage r %.3f m)", (why & 1) ? " stage not at r<=0.150 / not homed" : "",
              (why & 2) ? " R9 up-move needs TCP_CLEAR (arm seated)" : "", (double)armPos());
        }
        lift_block_ = why;
        if (why) {
          holdAxis(a);
          continue;
        }
      } else if (lift_go || hal_.stepperRunning(ST_LIFT)) {
        target = fminf(target, P::SO100_LIFT_R_MAX);  // the stage waits at r <= 150 until the lift has arrived
      }
    }
    if (tilt_freeze_ && target > cur) {  // only moves back towards the travel pose: otherwise stop and hold
      holdAxis(a);
      continue;
    }
    float v = a == ST_LIFT ? cmd_.lift_vmax : cmd_.arm_vmax;
    float vdef = a == ST_LIFT ? P::LIFT_VMAX_DEFAULT : P::ARM_VMAX_DEFAULT;
    float vcap = a == ST_LIFT ? P::LIFT_VMAX_CAP : P::ARM_VMAX_CAP;
    v = v <= 0 ? vdef : (v > vcap ? vcap : v);
    float acc = a == ST_LIFT ? cfg_[K_LIFT_ACCEL] : cfg_[K_ARM_ACCEL];
    if (a == ST_LIFT) lift_go = lroundf32(target * spm(a)) != hal_.stepperPos(ST_LIFT);
    moveAxis(a, target, v, acc);
  }
}

// ---- homing (CONTRACT 1.8): arm first (retracted arm is the safe pose for a lift move), then lift ----
void Robot::startHoming(uint8_t mask) {
  home_qn_ = home_qi_ = 0;
  // SO-100: a lift home always homes the stage first (it ends at r 0), so the lift never moves at r > 150.
  if ((mask & J_ARM) || ((mask & J_LIFT) && (!homed_[ST_ARM] || so100()))) home_queue_[home_qn_++] = ST_ARM;
  if (mask & J_LIFT) home_queue_[home_qn_++] = ST_LIFT;
  if (!home_qn_) return;  // pan-only request: the pan servo never homes
  hstate_ = H_IDLE;
  setMode(MODE_HOMING);
}

void Robot::stopHoming() {
  if (hstate_ != H_IDLE) hal_.stepperStop(hax_);
  hstate_ = H_IDLE;
  home_qn_ = home_qi_ = 0;
  for (int a = 0; a < ST_COUNT; ++a) holding_[a] = true;
}

void Robot::homingTick() {
  if (hstate_ == H_IDLE) {
    if (home_qi_ >= home_qn_) {
      home_qn_ = home_qi_ = 0;
      log(LOG_INFO, "homing done");
      setMode(MODE_ARMED);
      return;
    }
    hax_ = (Stepper)home_queue_[home_qi_];
    if (so100() && hax_ == ST_LIFT && !stageAllowsLift()) {  // defensive: the stage was homed to r 0 just before
      log(LOG_ERROR, "lift homing refused: stage not homed at r <= 0.150 (%.3f m)", (double)armPos());
      home_qn_ = home_qi_ = 0;
      setMode(MODE_ARMED);
      return;
    }
  }
  const Stepper a = hax_;
  const float k = spm(a);
  const float fast = a == ST_LIFT ? P::LIFT_HOME_FAST : P::ARM_HOME_FAST;
  const float acc = a == ST_LIFT ? cfg_[K_LIFT_ACCEL] : cfg_[K_ARM_ACCEL];
  const float stroke = a == ST_LIFT ? P::LIFT_STROKE : P::ARM_STROKE;
  const char* name = a == ST_LIFT ? "lift" : "arm";
  const bool pressed = switchPressed(a);
  const bool running = hal_.stepperRunning(a);
  const int32_t pos = hal_.stepperPos(a);
  // "arrived" = stopped at the last target we issued (a move that has not started yet is not arrived)
  const bool arrived = !running && pos == sent_target_[a];
  auto go = [&](int32_t target, float v) {
    uint32_t hz = (uint32_t)(v * k + 0.5f);
    hal_.stepperMoveTo(a, target, hz, (uint32_t)(acc * k + 0.5f));
    holding_[a] = false;
    sent_target_[a] = target;
    sent_speed_[a] = hz;
  };
  auto stopNow = [&]() {
    hal_.stepperForceStop(a);
    sent_target_[a] = INT32_MIN;  // "arrived" can no longer match: wait for !running instead
  };
  if (hstate_ != H_IDLE && after(now_, h_deadline_)) {
    stopNow();
    uint8_t st = hstate_;
    log(LOG_ERROR, "HOMING_TIMEOUT %s (state %u, switch %d)", name, st, pressed);
    hstate_ = H_IDLE;
    home_qn_ = home_qi_ = 0;
    setFault(F_HOMING_TIMEOUT, true, a == ST_LIFT ? AX_LIFT : AX_ARM, st);
    return;
  }
  switch (hstate_) {
    case H_IDLE:
      homed_[a] = false;
      h_deadline_ = now_ + (uint32_t)(((stroke + 0.010f + P::HOME_BACKOFF_MAX) / fast) * 1000.0f) + P::HOME_EXTRA_MS;
      if (pressed) {  // start on the switch: move off it first (<= 20 mm)
        hstate_ = H_LEAVE;
        go(pos + lroundf32(P::HOME_BACKOFF_MAX * k), fast);
      } else {
        hstate_ = H_FAST;
        go(pos - lroundf32((stroke + 0.010f) * k), fast);
      }
      return;
    case H_LEAVE:
      if (!pressed) {
        stopNow();
        hstate_ = H_LEAVE_STOP;
      } else if (arrived) {
        h_deadline_ = now_;  // still pressed after 20 mm: switch stuck or wire broken (NC reads pressed)
      }
      return;
    case H_LEAVE_STOP:
      if (running) return;
      hstate_ = H_FAST;
      go(pos - lroundf32((stroke + 0.010f) * k), fast);
      return;
    case H_FAST:
      if (pressed) {
        stopNow();
        hstate_ = H_FAST_STOP;
      } else if (arrived) {
        h_deadline_ = now_;  // full stroke without a trip
      }
      return;
    case H_FAST_STOP:
      if (running) return;
      hstate_ = H_BACKOFF;
      go(pos + lroundf32(P::HOME_BACKOFF * k), fast);
      return;
    case H_BACKOFF:
      if (running) return;
      if (pressed) {  // 3 mm did not release it: 1 mm more (the deadline bounds this)
        go(pos + lroundf32(0.001f * k), fast);
        return;
      }
      hstate_ = H_SLOW;
      go(pos - lroundf32(0.010f * k), P::HOME_SLOW);
      return;
    case H_SLOW:
      if (pressed) {
        stopNow();
        hstate_ = H_SLOW_STOP;
      } else if (arrived) {
        h_deadline_ = now_;  // 10 mm of slow approach without a trip
      }
      return;
    case H_SLOW_STOP: {
      if (running) return;
      // Anchor: the counter value at the first raw sample of the press becomes home_pos.
      int32_t trip = trip_cand_[a];
      float hp = homePos(a);
      int32_t err_um = lroundf32((trip / k - hp) * 1e6f);
      hal_.stepperSetPos(a, pos - trip + lroundf32(hp * k));
      log(LOG_INFO, "%s home: trip - home_pos = %ld um (drift; meaningful if it was homed)", name, (long)err_um);
      hstate_ = H_FINAL;
      go(lroundf32(lowLimit(a) * k), fast);
      return;
    }
    case H_FINAL:
      if (!arrived) return;
      homed_[a] = true;
      unexpected_mask_ &= (uint8_t)~(1u << a);
      holding_[a] = true;
      if (a == ST_LIFT) retainTick();
      log(LOG_INFO, "%s homed", name);
      ++home_qi_;
      hstate_ = H_IDLE;
      return;
  }
}

// ---- servos ----
float Robot::gripGapFromFb(uint16_t mv) const {
  float g = lerp2(mv, cfg_[K_GRIP_FB_CLOSED], 0.0f, cfg_[K_GRIP_FB_OPEN], P::GRIP_GAP_MAX);
  return clampf(g, -0.005f, P::GRIP_GAP_MAX + 0.005f);
}
float Robot::gripUsFromGap(float gap) const {
  return lerp2(clampf(gap, 0, P::GRIP_GAP_MAX), 0.0f, cfg_[K_GRIP_US_CLOSED], P::GRIP_GAP_MAX, cfg_[K_GRIP_US_OPEN]);
}
static const float HALF_PI = 1.5707963f;
float Robot::panFromFb(uint16_t mv) const {
  return lerp2(mv, cfg_[K_PAN_FB_NEG90], -HALF_PI, cfg_[K_PAN_FB_POS90], HALF_PI);
}
float Robot::panUsFromAngle(float a) const {
  return clampf(lerp2(clampf(a, -P::PAN_LIMIT, P::PAN_LIMIT), -HALF_PI, cfg_[K_PAN_US_NEG90], HALF_PI,
                      cfg_[K_PAN_US_POS90]),
                500, 2500);
}

float Robot::elbowUsFromAngle(float a) const {
  return clampf(lerp2(clampf(a, P::ELBOW_MIN, P::ELBOW_MAX), P::ELBOW_MIN, cfg_[K_ELBOW_US_0], P::ELBOW_MAX,
                      cfg_[K_ELBOW_US_180]),
                500, 2500);
}

bool Robot::baseStill() const {
  return fabsf(w_ref_[0]) < 0.01f && fabsf(w_ref_[1]) < 0.01f && fabsf(w_meas_[0]) < P::BASE_STILL_W &&
         fabsf(w_meas_[1]) < P::BASE_STILL_W;
}

// R-E4 + e2e CR (d): a flip starts only with the base, lift, arm and pan still, the gripper not closing, the arm
// retracted (the forearm sweep stays clear of the shelf) and the lift high enough that the gripper clears the basket pile.
bool Robot::elbowMayStart() const {
  return mode_ == MODE_ARMED && baseStill() && !hal_.stepperRunning(ST_LIFT) && !hal_.stepperRunning(ST_ARM) &&
         homed_[ST_LIFT] && homed_[ST_ARM] && liftPos() >= P::ELBOW_SWING_LIFT_MIN - 0.002f &&
         armPos() <= P::TRAVEL_REACH_MAX && fabsf(pan_cmd_ - pan_target_) < 1e-3f && pan_vel_ == 0.0f &&
         !grip_closing_since_ && !tilt_freeze_;
}

void Robot::elbowTick(float dt) {
  if (!elbow_on_) return;
  if ((jmask() & J_ELBOW) && hb_ok_ && !elbow_moving_) {
    float t = clampf(cmd_.elbow_pos, P::ELBOW_MIN, P::ELBOW_MAX);
    if (fabsf(t - elbow_cmd_) > 1e-3f) {
      if (elbowMayStart()) {
        elbow_target_ = t;
        elbow_moving_ = true;
        elbow_flip_start_ = now_;
        elbow_ramp_done_ = 0;
        elbow_stow_checked_ = false;
        log(LOG_INFO, "elbow %.2f -> %.2f rad", (double)elbow_cmd_, (double)t);
      } else if (now_ - elbow_refuse_log_ > 2000) {  // rate-limited note: the bridge sees no motion and times out
        elbow_refuse_log_ = now_;
        log(LOG_WARN, "elbow move refused: needs base/lift/arm/pan still, arm retracted, lift >= %.2f m (lift %.3f)",
            (double)P::ELBOW_SWING_LIFT_MIN, (double)liftPos());
      }
    }
  }
  if (elbow_moving_) {
    float vmax = fminf(cfg_[K_ELBOW_RATE], P::ELBOW_VMAX), acc = P::ELBOW_ACCEL;
    float err = elbow_target_ - elbow_cmd_;
    if (fabsf(err) < 1e-4f) {
      elbow_cmd_ = elbow_target_;
      elbow_vel_ = 0;
      if (!elbow_ramp_done_) elbow_ramp_done_ = now_ ? now_ : 1;
      if (now_ - elbow_ramp_done_ >= P::ELBOW_SETTLE_MS) {
        elbow_moving_ = false;
        log(LOG_INFO, "elbow at %.2f rad", (double)elbow_cmd_);
      }
    } else {
      float vdes = (err > 0 ? 1.f : -1.f) * fminf(vmax, sqrtf(2.f * acc * fabsf(err)));
      elbow_vel_ += clampf(vdes - elbow_vel_, -acc * dt, acc * dt);
      float step = elbow_vel_ * dt;
      if (step != 0 && fabsf(step) >= fabsf(err) && (step > 0) == (err > 0)) {
        elbow_cmd_ = elbow_target_;
        elbow_vel_ = 0;
      } else {
        elbow_cmd_ += step;
      }
    }
  }
  hal_.servoWrite(SV_ELBOW, elbowUsFromAngle(elbow_cmd_));
  // Stow confirmation by ELBOW_STOWED (R-E7): the servo cannot see a sheared fuse, the switch can.
  bool at_stow = elbow_cmd_ >= P::ELBOW_MAX - P::ELBOW_STOW_TOL;
  if (at_stow && !elbow_moving_) {
    if (!elbow_stow_checked_) {
      if (stowed_sw_) {
        elbow_stow_checked_ = true;
      } else if (now_ - elbow_flip_start_ >= P::ELBOW_TIMEOUT_MS) {
        elbow_stow_checked_ = true;
        log(LOG_ERROR, "ELBOW: stow commanded but ELBOW_STOWED open after %lu ms (fuse sheared?)",
            (unsigned long)P::ELBOW_TIMEOUT_MS);
        setFault(F_ELBOW, true, AX_ELBOW, 1);
      }
    } else if (!stowed_sw_) {
      log(LOG_ERROR, "ELBOW: ELBOW_STOWED opened while stowed (shove / fuse sheared)");
      setFault(F_ELBOW, true, AX_ELBOW, 2);
    }
  }
}

void Robot::servosTick(float dt) {
  if (!servos_on_) return;
  elbowTick(dt);
  // ---- pan: trapezoidal slew of the commanded angle (held while the elbow flips, R-E4) ----
  if ((jmask() & J_PAN) && hb_ok_ && !elbow_moving_) {
    float t = clampf(cmd_.pan_pos, -P::PAN_LIMIT, P::PAN_LIMIT);
    if (fabsf(t - pan_stall_block_) > 0.02f) {
      pan_target_ = t;
      pan_stall_block_ = 1e9f;
    }
  } else {
    pan_target_ = pan_cmd_;  // hold
  }
  float vmax = cmd_.pan_vmax > 0 ? (cmd_.pan_vmax > P::PAN_VMAX_CAP ? P::PAN_VMAX_CAP : cmd_.pan_vmax)
                                 : P::PAN_VMAX_DEFAULT;
  float acc = cfg_[K_PAN_ACCEL];
  float err = pan_target_ - pan_cmd_;
  float vdes = (err > 0 ? 1.f : -1.f) * fminf(vmax, sqrtf(2.f * acc * fabsf(err)));
  float dv = clampf(vdes - pan_vel_, -acc * dt, acc * dt);
  pan_vel_ += dv;
  float step = pan_vel_ * dt;
  if (fabsf(err) < 1e-4f || (step != 0 && fabsf(step) >= fabsf(err) && (step > 0) == (err > 0))) {
    pan_cmd_ = pan_target_;
    pan_vel_ = 0;
  } else {
    pan_cmd_ += step;
  }
  // Stall rule (elec 12): |cmd - fb| > 5 deg and fb not moving for 1 s -> target := measured.
  if (fabsf(pan_meas_ - pan_last_meas_) > P::PAN_STILL_RAD) {
    pan_last_meas_ = pan_meas_;
    pan_still_since_ = now_;
  }
  if (fabsf(pan_cmd_ - pan_meas_) > P::PAN_STALL_ERR && now_ - pan_still_since_ > P::PAN_STALL_MS) {
    log(LOG_WARN, "pan stalled: cmd %.2f fb %.2f rad, holding fb", (double)pan_cmd_, (double)pan_meas_);
    pan_stall_block_ = pan_target_;
    pan_cmd_ = pan_target_ = clampf(pan_meas_, -P::PAN_LIMIT, P::PAN_LIMIT);
    pan_vel_ = 0;
    pan_still_since_ = now_;
  }
  hal_.servoWrite(SV_PAN, panUsFromAngle(pan_cmd_));
  if (so100()) return;  // SO-100 module: no SER0044 gripper (GPIO13 stays LOW)

  // ---- gripper: close until feedback stops, then hold contact + squeeze (never hold a full stall) ----
  if ((jmask() & J_GRIP) && hb_ok_ && !elbow_moving_) grip_target_ = clampf(cmd_.grip_gap, 0, P::GRIP_GAP_MAX);
  if (now_ - grip_hist_t_ >= 50) {
    grip_hist_t_ = now_;
    grip_hist_[grip_hist_i_] = grip_meas_;
    grip_hist_i_ = (uint8_t)((grip_hist_i_ + 1) & 7);
  }
  float old = grip_hist_[(grip_hist_i_ + 2) & 7];  // ~300 ms ago
  bool still = fabsf(grip_meas_ - old) < P::GRIP_STILL;
  bool closing = grip_target_ < grip_meas_ - P::GRIP_CONTACT_SHORT;
  if (closing) {
    if (!grip_closing_since_) grip_closing_since_ = now_ ? now_ : 1;
  } else {
    grip_closing_since_ = 0;
  }
  if (grip_flags_ & 1) {
    if (grip_target_ > grip_meas_ + P::GRIP_CONTACT_SHORT) {  // opening: release
      grip_flags_ = 0;
      grip_out_ = grip_target_;
    }
  } else if (closing && still && grip_closing_since_ && now_ - grip_closing_since_ >= P::GRIP_STILL_MS) {
    grip_flags_ = 0x03;  // contact + holding
    grip_out_ = clampf(grip_meas_ - cfg_[K_GRIP_SQUEEZE], 0, P::GRIP_GAP_MAX);
    log(LOG_INFO, "grip contact at %.1f mm", (double)(grip_meas_ * 1000));
  } else {
    grip_out_ = grip_target_;
  }
  hal_.servoWrite(SV_GRIP, gripUsFromGap(grip_out_));
}

// ---- wheels: PI + feed-forward per wheel, slow-decay PWM ----
void Robot::wheelsTick(float dt) {
  static const int ENC_SIGN[2] = {P::ENC_L_SIGN, P::ENC_R_SIGN};
  static const int DIR[2] = {P::WHEEL_L_DIR, P::WHEEL_R_DIR};
  for (int s = 0; s < 2; ++s) {
    // A single implausible jump (a PCNT overflow read race) is absorbed into an offset; a one-sample glitch and its
    // return cancel, so odometry is unaffected.
    int32_t raw = ENC_SIGN[s] * hal_.encoderCount((Side)s);
    if (enc_init_) {
      int32_t d = raw - enc_raw_prev_[s];
      if (d > P::ENC_GLITCH || d < -P::ENC_GLITCH) {
        enc_off_[s] -= d;
        ++enc_glitches_;
      }
    }
    enc_raw_prev_[s] = raw;
    enc_[s] = raw + enc_off_[s];
  }
  enc_init_ = true;
  uint8_t i_old = enc_hist_i_;  // oldest of 4 = 20 ms ago
  for (int s = 0; s < 2; ++s) {
    w_meas_[s] = (float)(enc_[s] - enc_hist_[s][i_old]) / P::COUNTS_PER_RAD / (4 * dt);
    enc_hist_[s][i_old] = enc_[s];
  }
  enc_hist_i_ = (uint8_t)((enc_hist_i_ + 1) & 3);

  if (!armedLike()) {
    cliff_override_ = false;
    return;  // outputs were set to coast on the mode change
  }
  float tgt[2] = {0, 0};
  bool drive = hb_ok_ && driveCmd() && !tilt_stop_drive_;
  bool hard_stop = !hb_ok_ || tilt_stop_drive_;  // safety stop (only ever used while slowing down)
  if (drive) {
    tgt[0] = clampf(cmd_.wheel_l, -P::WHEEL_CLAMP, P::WHEEL_CLAMP);
    tgt[1] = clampf(cmd_.wheel_r, -P::WHEEL_CLAMP, P::WHEEL_CLAMP);
  }
  cliff_override_ = drive && (cmd_.flags & CMDF_CLIFF_OVERRIDE);
  // hb lost / tilt / cliff stops use the fixed WHEEL_STOP_DECEL, not the comfort ramp
  if (cliff_override_) {
    for (int s = 0; s < 2; ++s) tgt[s] = clampf(tgt[s], -P::OVERRIDE_CLAMP, P::OVERRIDE_CLAMP);
  } else {
    bool cliff = faults_ & (1u << F_CLIFF);
    bool stale = faults_ & (1u << F_CLIFF_STALE);
    if (cliff || stale) {  // block forward motion, keep turning and reversing
      float v = 0.5f * (tgt[0] + tgt[1]), d = 0.5f * (tgt[1] - tgt[0]);
      if (v > 0) {
        v = 0;
        hard_stop = true;
      }
      tgt[0] = v - d;
      tgt[1] = v + d;
      if (stale)
        for (int s = 0; s < 2; ++s) tgt[s] = clampf(tgt[s], -P::CLIFF_STALE_CLAMP, P::CLIFF_STALE_CLAMP);
    }
  }
  if (!travelPose())
    for (int s = 0; s < 2; ++s) tgt[s] = clampf(tgt[s], -P::NOT_TRAVEL_CLAMP, P::NOT_TRAVEL_CLAMP);
  // close-out 2026-11-22 interlocks (spec.SAFETY_INTERLOCKS): raised lift -> 0.20 m/s; arm up AND out -> no base motion
  if (liftPos() > P::RAISED_LIFT_MIN)
    for (int s = 0; s < 2; ++s) tgt[s] = clampf(tgt[s], -P::RAISED_CLAMP, P::RAISED_CLAMP);
  if (liftPos() > P::NO_DRIVE_LIFT_MIN && armPos() > P::NO_DRIVE_REACH_MIN) {
    if (tgt[0] != 0.0f || tgt[1] != 0.0f) hard_stop = true;
    tgt[0] = tgt[1] = 0.0f;
  }
  // R-E5 / R-E7: base motion only with the elbow stowed (commanded, settled AND the ELBOW_STOWED switch closed) and no
  // item in the gripper (released into the basket first). Normal ramp: these never trip while the base is moving
  // unless the gripper is closed on something mid-drive.
  // SO-100 module (rev C8): "base only with the arm seated" is enforced by the bridge from the so100 driver's encoder
  // flag (no switch); "no item held" is a mission rule.
  uint8_t why = 0;
  if (base_only_) {
    // bench base ARM: the wheels are tested before the mast / SO-100 exist (elec BUILD_GUIDE step 6)
  } else if (so100()) {
    // nothing here (see above)
  } else {
    if (!(elbow_known_ && !elbow_moving_ && elbow_cmd_ >= P::ELBOW_MAX - P::ELBOW_STOW_TOL && stowed_sw_)) why |= 1;
    if (grip_flags_ & 0x02) why |= 2;
  }
  drive_block_ = why != 0;
  if (why && (tgt[0] != 0.0f || tgt[1] != 0.0f) && why != drive_block_why_)
    log(LOG_WARN, "base motion refused: %s%s", (why & 1) ? (so100() ? "SO-100 not seated " : "elbow not stowed ") : "",
        (why & 2) ? "item in gripper" : "");
  drive_block_why_ = (tgt[0] != 0.0f || tgt[1] != 0.0f) ? why : 0;
  if (why) tgt[0] = tgt[1] = 0.0f;

  float vsw_v = vsw_mv_ * 1e-3f;
  float cap = vsw_v > 1.0f ? fminf(1.0f, P::DRIVE_VNOM / vsw_v) : 1.0f;
  float noload = P::WHEEL_NOLOAD_12V * (vsw_v > 1.0f ? vsw_v / P::DRIVE_VNOM : 1.0f);

  if (ovl_active_ && after(now_, ovl_until_)) {
    ovl_active_ = false;
    log(LOG_INFO, "drive overload back-off over");
  }
  for (int s = 0; s < 2; ++s) {
    if (ovl_active_) {
      hal_.wheelOutput((Side)s, 0, false);
      w_ref_[s] = integ_[s] = duty_[s] = 0;
      continue;
    }
    float acc = cfg_[K_WHEEL_ACCEL] * dt;
    bool slowing = fabsf(tgt[s]) < fabsf(w_ref_[s]) || tgt[s] * w_ref_[s] < 0;
    if (hard_stop && slowing) acc = fmaxf(cfg_[K_WHEEL_ACCEL], P::WHEEL_STOP_DECEL) * dt;
    w_ref_[s] += clampf(tgt[s] - w_ref_[s], -acc, acc);
    float duty;
    if (w_ref_[s] == 0.0f && tgt[s] == 0.0f) {
      integ_[s] = 0;
      duty_[s] = 0;
      stall_since_[s] = ovl_since_[s] = 0;
      // brake (both inputs high) only below 0.10 m/s; faster (a hard stop just ramped w_ref to 0): coast (R-D6)
      hal_.wheelOutput((Side)s, 0, fabsf(w_meas_[s]) <= P::BRAKE_MAX_W);
      continue;
    } else {
      float err = w_ref_[s] - w_meas_[s];
      float ff = w_ref_[s] / noload;
      float un = ff + cfg_[K_WHEEL_KP] * err + integ_[s];
      bool sat_hi = un >= cap && err > 0, sat_lo = un <= -cap && err < 0;
      if (!sat_hi && !sat_lo) integ_[s] = clampf(integ_[s] + cfg_[K_WHEEL_KI] * err * dt, -cap, cap);
      duty = clampf(ff + cfg_[K_WHEEL_KP] * err + integ_[s], -cap, cap);
    }
    duty_[s] = duty;
    // stall watchdog: duty > 40 %, encoder < 2 % of the speed that duty should give, for 0.5 s (latching)
    if (fabsf(duty) > P::STALL_DUTY && fabsf(w_meas_[s]) < P::STALL_FRAC * fabsf(duty) * noload) {
      if (!stall_since_[s]) stall_since_[s] = now_ ? now_ : 1;
      if (now_ - stall_since_[s] >= P::STALL_MS) {
        log(LOG_ERROR, "DRIVE_STALL %s wheel, duty %.2f", s ? "right" : "left", (double)duty);
        setFault(F_DRIVE_STALL, true, s ? AX_WHEEL_R : AX_WHEEL_L, (int32_t)(duty * 1000));
        return;  // setMode(FAULT) has set both inputs LOW
      }
    } else {
      stall_since_[s] = 0;
    }
    // overload: duty > 70 %, speed < 25 % of command for 2 s -> coast for 1 s
    if (fabsf(duty) > P::OVL_DUTY && fabsf(w_meas_[s]) < P::OVL_FRAC * fabsf(w_ref_[s])) {
      if (!ovl_since_[s]) ovl_since_[s] = now_ ? now_ : 1;
      if (now_ - ovl_since_[s] >= P::OVL_MS) {
        ovl_active_ = true;
        ovl_until_ = now_ + P::OVL_BACKOFF_MS;
        ovl_since_[0] = ovl_since_[1] = 0;
        fault_axis_[F_DRIVE_OVERLOAD] = s ? AX_WHEEL_R : AX_WHEEL_L;
        log(LOG_WARN, "DRIVE_OVERLOAD %s wheel: back off 1 s", s ? "right" : "left");
      }
    } else {
      ovl_since_[s] = 0;
    }
    hal_.wheelOutput((Side)s, duty * DIR[s], true);
  }
}

void Robot::setEndEffector(uint8_t ee) {  // only while not ARMED / HOMING (handleConfig)
  ee_ = ee;
  // Either way the module's servo outputs start LOW and "unknown"; the elbow angle is re-established at ARM from
  // ELBOW_STOWED, exactly as after boot.
  hal_.servoWrite(SV_GRIP, 0);
  hal_.servoWrite(SV_ELBOW, 0);
  grip_flags_ = 0;
  grip_kept_ = false;
  elbow_on_ = elbow_known_ = elbow_moving_ = false;
  elbow_cmd_ = elbow_target_ = P::ELBOW_MAX;
  elbow_vel_ = 0;
  lift_block_ = 0;
  log(LOG_INFO, "end effector: %s", so100() ? "SO-100 module" : "elbow + gripper module");
  sendHello();
}

void Robot::retainTick() {
  Retained r;
  memset(&r, 0, sizeof(r));
  r.magic = RETAIN_MAGIC;
  r.lift_steps = hal_.stepperPos(ST_LIFT);
  r.lift_steps_per_m = cfg_[K_LIFT_STEPS];
  r.lift_homed = homed_[ST_LIFT] ? 1 : 0;
  r.lift_stationary = hal_.stepperRunning(ST_LIFT) ? 0 : 1;
  r.crc = retainCrc(r);
  hal_.retainedStore(r);
}

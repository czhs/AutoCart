#include "sim_hal.h"

#include <math.h>
#include <string.h>

Retained SimHal::rtc;
bool SimHal::rtc_valid = false;

SimHal::SimHal() {
  // Physical start: lift somewhere mid-stroke, arm slightly out, counters at an arbitrary value (power-on).
  st[ST_LIFT].steps_per_m = CFG_SPEC[K_LIFT_STEPS].def;
  st[ST_LIFT].true_m = 0.42;
  st[ST_LIFT].pos = 12345;
  st[ST_LIFT].hard_lo = 0.285;  // bottom stop (lost motion below the switch)
  st[ST_LIFT].hard_hi = 1.010;
  st[ST_ARM].steps_per_m = P::ARM_STEPS_PER_M;
  st[ST_ARM].true_m = 0.080;
  st[ST_ARM].pos = -777;
  st[ST_ARM].hard_lo = -0.006;
  st[ST_ARM].hard_hi = 0.307;
  for (int i = 0; i < 64; ++i) tof_range[i] = (uint16_t)(250 + i);
  tmc[0].addr = 0;
  tmc[1].addr = 1;
}

// ---------------------------------------------------------------- TMC2209 UART model
void SimTmc::reset() {
  for (auto& r : regs) r = 0;
  regs[0x00] = 0x00000041u;  // GCONF power-on: I_scale_analog = 1 (Vref pot), pdn_disable = 1 (OTP-like)
  regs[0x01] = 0x1u;         // GSTAT.reset
  regs[0x10] = 0x00011F10u;  // IHOLD 16, IRUN 31, IHOLDDELAY 1
  regs[0x11] = 20;
  regs[0x6C] = 0x10000053u;  // CHOPCONF reset value
  regs[0x70] = 0xC10D0024u;  // PWMCONF reset value
  ifcnt = 0;
}

static uint8_t simCrc(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; ++i) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; ++j) {
      crc = ((crc >> 7) ^ (b & 1)) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
      b >>= 1;
    }
  }
  return crc;
}

void SimHal::tmcUartWrite(const uint8_t* b, int n) {
  if (tmc_bus_open) return;
  for (int i = 0; i < n; ++i) tmc_rx.push_back(b[i]);  // single-wire echo
  for (int i = 0; i < 2; ++i) {
    SimTmc& t = tmc[i];
    bool vm = tmcVm(i);
    if (vm && !t.powered) t.reset();
    t.powered = vm && t.present;
  }
  if (n < 4 || b[0] != 0x05) return;
  uint8_t addr = b[1], reg = b[2] & 0x7F;
  bool wr = (b[2] & 0x80) != 0;
  for (auto& t : tmc) {
    if (!t.powered || t.addr != addr) continue;
    if (wr) {
      if (n != 8 || simCrc(b, 7) != b[7]) continue;
      if (t.drop_writes > 0) {
        --t.drop_writes;
        continue;
      }
      ++tmc_writes;
      uint32_t v = ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 8) | b[6];
      ++t.ifcnt;
      if (reg == 0x01) t.regs[0x01] &= ~v;  // GSTAT: write 1 to clear
      else t.regs[reg] = v;
      if (reg == t.corrupt_reg) t.regs[reg] ^= 0x10u;
    } else {
      if (n != 4 || simCrc(b, 3) != b[3]) continue;
      ++tmc_reads;
      uint32_t v = t.regs[reg];
      if (reg == 0x02) v = t.ifcnt;
      if (reg == 0x06)
        v = ((uint32_t)t.version << 24) | ((t.addr & 1) ? 1u << 2 : 0) | ((t.addr & 2) ? 1u << 3 : 0) | t.ioin_extra;
      if (reg == 0x6F) v = t.drv_status | (0x10u << 16) | (1u << 31);  // cs_actual 16, standstill
      uint8_t r[8] = {0x05, 0xFF, reg, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0};
      r[7] = simCrc(r, 7);
      for (uint8_t x : r) tmc_rx.push_back(x);
    }
  }
}

int SimHal::tmcUartRead(uint8_t* buf, int max) {
  int n = 0;
  while (n < max && !tmc_rx.empty()) {
    buf[n++] = tmc_rx.front();
    tmc_rx.pop_front();
  }
  return n;
}

void SimHal::setTimeUs(uint64_t t) {
  if (t > t_us_) advance((uint32_t)(t - t_us_));
}

void SimHal::advance(uint32_t us) {
  // integrate in <= 250 us steps
  while (us > 0) {
    uint32_t d = us > 250 ? 250 : us;
    t_us_ += d;
    us -= d;
    stepPlant(d * 1e-6);
  }
}

void SimHal::stepStepper(SimStepper& s, double dt) {
  if (!s.active) {
    s.vel = 0;
    return;
  }
  double err = s.target - s.pos;
  double dir = err > 0 ? 1 : -1;
  double stop_dist = s.vel * s.vel / (2 * s.accel);
  double vdes;
  if (fabs(err) < 0.5 && fabs(s.vel) < s.accel * dt * 2) {
    s.pos = s.target;
    s.vel = 0;
    s.active = false;
    return;
  }
  bool towards = (s.vel == 0) || ((s.vel > 0) == (dir > 0));
  if (towards && stop_dist < fabs(err)) vdes = dir * s.vmax;
  else vdes = 0;
  if (!towards) vdes = 0;
  double dv = vdes - s.vel, lim = s.accel * dt;
  if (dv > lim) dv = lim;
  if (dv < -lim) dv = -lim;
  s.vel += dv;
  double step = s.vel * dt;
  if (towards && fabs(step) > fabs(err)) step = err;
  s.pos += step;
  double nt = s.true_m + step / s.steps_per_m;
  if (nt < s.hard_lo) nt = s.hard_lo;  // against a hard stop the counter runs on, the joint does not
  if (nt > s.hard_hi) nt = s.hard_hi;
  s.true_m = nt;
  if (fabs(s.target - s.pos) < 0.5 && fabs(s.vel) <= s.accel * dt * 2) {
    s.pos = s.target;
    s.vel = 0;
    s.active = false;
  }
}

void SimHal::stepPlant(double dt) {
  for (int a = 0; a < ST_COUNT; ++a) stepStepper(st[a], dt);
  for (int i = 0; i < 2; ++i)
    if (!tmcVm(i)) tmc[i].powered = false;  // VM gone: every register is lost (reset() on the next power-up)
  // wheels: first-order motor, + = robot forward. hw duty already carries the polarity, undo it here.
  static const int DIR[2] = {P::WHEEL_L_DIR, P::WHEEL_R_DIR};
  if (!external_wheels) {
    for (int s = 0; s < 2; ++s) {
      double w_ss;
      double tau = wheel_tau;
      if (!wheel_en[s]) {
        w_ss = 0;
        tau = 0.4;  // coast
      } else {
        w_ss = wheel_duty_hw[s] * DIR[s] * P::WHEEL_NOLOAD_12V * (vsw_bus_mV / 12000.0);
        if (wheel_duty_hw[s] == 0) tau = 0.03;  // brake
      }
      if (wheel_blocked[s]) w_ss = 0, wheel_w[s] = 0;
      wheel_w[s] += (w_ss - wheel_w[s]) * (dt / tau);
      wheel_enc_f[s] += wheel_w[s] * dt * P::COUNTS_PER_RAD;
    }
    if (!external_imu) yaw_deg += (P::WHEEL_R * (wheel_w[1] - wheel_w[0]) / 0.380) * dt * 57.29578;
  }
  // servos (us = 0: unpowered, stays where it is)
  if (servo_us[SV_GRIP] > 0) {
    double tgt = (servo_us[SV_GRIP] - CFG_SPEC[K_GRIP_US_CLOSED].def) /
                 (CFG_SPEC[K_GRIP_US_OPEN].def - CFG_SPEC[K_GRIP_US_CLOSED].def) * P::GRIP_GAP_MAX;
    double d = tgt - grip_gap, lim = 0.15 * dt;
    if (d > lim) d = lim;
    if (d < -lim) d = -lim;
    grip_gap += d;
    if (grip_object >= 0 && grip_gap < grip_object) grip_gap = grip_object;
  }
  if (servo_us[SV_PAN] > 0) {
    double tgt = (servo_us[SV_PAN] - 1500.0) / (CFG_SPEC[K_PAN_US_POS90].def - 1500.0) * 1.5707963;
    double d = tgt - pan, lim = 4.0 * dt;
    if (d > lim) d = lim;
    if (d < -lim) d = -lim;
    double np = pan + d;
    if ((pan < pan_obstacle && np >= pan_obstacle) || (pan >= pan_obstacle && np < pan_obstacle)) np = pan;
    pan = np;
  }
  if (servo_us[SV_ELBOW] > 0) {  // pulse -> angle with the default calibration (us_0 at 0, us_180 at pi)
    double tgt = (servo_us[SV_ELBOW] - CFG_SPEC[K_ELBOW_US_0].def) /
                 (CFG_SPEC[K_ELBOW_US_180].def - CFG_SPEC[K_ELBOW_US_0].def) * 3.14159265;
    double d = tgt - elbow_servo, lim = 5.8 * dt;  // SER0044 0.18 s/60 deg
    if (d > lim) d = lim;
    if (d < -lim) d = -lim;
    elbow_servo += d;
    if (!elbow_fuse_open) elbow = elbow_servo;
  }
  // sensors
  if (imu_enabled && !external_imu && t_us_ >= next_imu_us_) {
    next_imu_us_ = t_us_ + 10000;
    double y = fmod(yaw_deg + 180.0, 360.0);
    if (y < 0) y += 360.0;
    y -= 180.0;
    int16_t v[6] = {(int16_t)lround(y * 100), (int16_t)lround(pitch_deg * 100), (int16_t)lround(roll_deg * 100), 0, 0,
                    1000};
    uint8_t f[19];
    f[0] = f[1] = 0xAA;
    f[2] = imu_index_++;
    memcpy(f + 3, v, 12);
    f[15] = f[16] = f[17] = 0;
    uint8_t sum = 0;
    for (int i = 2; i < 18; ++i) sum += f[i];
    f[18] = sum;
    imu_bytes.insert(imu_bytes.end(), f, f + 19);
  }
  if (cliff_enabled && t_us_ >= next_cliff_us_) {
    next_cliff_us_ = t_us_ + 20000;  // 50 Hz
    cliff_pending = true;
    cliff_last = cliff_mm;
    cliff_last_valid = cliff_valid;
  }
  if (tof_enabled && t_us_ >= next_tof_us_) {
    next_tof_us_ = t_us_ + 66667;  // 15 Hz
    tof_pending = true;
  }
}

int SimHal::serialRead(uint8_t* buf, int max) {
  int n = 0;
  while (n < max && !rx.empty()) {
    buf[n++] = rx.front();
    rx.pop_front();
  }
  return n;
}

int32_t SimHal::encoderCount(Side s) {
  static const int SIGN[2] = {P::ENC_L_SIGN, P::ENC_R_SIGN};
  int32_t g = enc_glitch_once[s];  // one-read PCNT race injection (tests)
  enc_glitch_once[s] = 0;
  return (int32_t)lround(wheel_enc_f[s]) * SIGN[s] + g;
}

void SimHal::stepperMoveTo(Stepper a, int32_t pos, uint32_t speed_hz, uint32_t accel_hz2) {
  SimStepper& s = st[a];
  s.target = pos;
  s.vmax = speed_hz;
  s.accel = accel_hz2;
  s.active = true;
}

void SimHal::stepperStop(Stepper a) {
  SimStepper& s = st[a];
  if (!s.active) return;
  double d = s.vel * s.vel / (2 * s.accel);
  s.target = s.pos + (s.vel > 0 ? d : -d);
  s.target = (double)(long)(s.target + (s.target > 0 ? 0.5 : -0.5));
}

void SimHal::stepperForceStop(Stepper a) {
  SimStepper& s = st[a];
  s.pos = (double)(long)(s.pos + (s.pos > 0 ? 0.5 : -0.5));
  s.target = s.pos;
  s.vel = 0;
  s.active = false;
}

uint16_t SimHal::ladderMv() const {
  if (ladder_override) return ladder_override_mV;
  static const uint16_t band[4] = {300, 800, 1198, 1456};
  int b = (liftSwitch() ? 1 : 0) | (armSwitch() ? 2 : 0);
  return band[b];
}

uint16_t SimHal::ladderBMv() const {
  if (ladder_b_override) return ladder_b_override_mV;
  static const uint16_t band[4] = {300, 800, 1198, 1456};
  int b = stowedSwitch() ? 0 : 2;  // elbow module only (rev C8: the 2.2k nut-switch slot is gone, bit0 always 0)
  return band[b];
}

double SimHal::gripFbMv() const {
  if (so100Fitted()) return 0;  // no SER0044 plugged in: the 10k/10k divider pulls GPIO36 to 0 V
  return CFG_SPEC[K_GRIP_FB_CLOSED].def +
         grip_gap / P::GRIP_GAP_MAX * (CFG_SPEC[K_GRIP_FB_OPEN].def - CFG_SPEC[K_GRIP_FB_CLOSED].def);
}

double SimHal::panFbMv() const {
  double mid = 0.5 * (CFG_SPEC[K_PAN_FB_NEG90].def + CFG_SPEC[K_PAN_FB_POS90].def);
  return mid + pan / 1.5707963 * (CFG_SPEC[K_PAN_FB_POS90].def - mid);
}

uint16_t SimHal::adcMilliVolts(AdcCh ch) {
  switch (ch) {
    case ADC_VSW: return (uint16_t)lround(vsw_bus_mV / P::VSW_DIVIDER);
    case ADC_LADDER: return ladderMv();
    case ADC_GRIP_FB: return (uint16_t)lround(gripFbMv());
    case ADC_PAN_FB: return (uint16_t)lround(panFbMv());
    case ADC_LADDER_B: return ladderBMv();
  }
  return 0;
}

int SimHal::imuRead(uint8_t* buf, int max) {
  int n = 0;
  while (n < max && !imu_bytes.empty()) {
    buf[n++] = imu_bytes.front();
    imu_bytes.pop_front();
  }
  return n;
}

bool SimHal::cliffSample(uint16_t* mm, bool* valid) {
  if (!cliff_pending) return false;
  cliff_pending = false;
  *mm = cliff_last;
  *valid = cliff_last_valid;
  return true;
}

bool SimHal::tofFrame(uint16_t range[64]) {
  if (!tof_pending) return false;
  tof_pending = false;
  memcpy(range, tof_range, sizeof(tof_range));
  return true;
}

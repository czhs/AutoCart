#include "tmc2209.h"

#include <string.h>

#include "params_gen.h"

namespace tmc {

static inline bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

uint8_t crc8(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; ++i) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; ++j) {
      if ((crc >> 7) ^ (b & 0x01)) crc = (uint8_t)((crc << 1) ^ 0x07);
      else crc = (uint8_t)(crc << 1);
      b >>= 1;
    }
  }
  return crc;
}

int buildWrite(uint8_t* o, uint8_t addr, uint8_t reg, uint32_t v) {
  o[0] = SYNC;
  o[1] = addr;
  o[2] = (uint8_t)(reg | 0x80);
  o[3] = (uint8_t)(v >> 24);
  o[4] = (uint8_t)(v >> 16);
  o[5] = (uint8_t)(v >> 8);
  o[6] = (uint8_t)v;
  o[7] = crc8(o, 7);
  return 8;
}

int buildRead(uint8_t* o, uint8_t addr, uint8_t reg) {
  o[0] = SYNC;
  o[1] = addr;
  o[2] = (uint8_t)(reg & 0x7F);
  o[3] = crc8(o, 3);
  return 4;
}

bool parseReply(const uint8_t* in, uint8_t reg, uint32_t* val) {
  if (in[0] != SYNC || in[1] != 0xFF || (in[2] & 0x7F) != reg) return false;
  if (crc8(in, 7) != in[7]) return false;
  *val = ((uint32_t)in[3] << 24) | ((uint32_t)in[4] << 16) | ((uint32_t)in[5] << 8) | in[6];
  return true;
}

// ------------------------------------------------------------------------------------------------ settings
// Register words from the generated settings (sw/constants.yaml tmc:, gen_constants.py computes CS + vsense).
static uint32_t mres(uint32_t microsteps) {
  uint32_t m = 0;  // 256 -> 0 ... 1 (full step) -> 8
  for (uint32_t s = 256; s > microsteps && m < 8; s >>= 1) ++m;
  return m;
}

static uint32_t chopconf(bool vsense, uint32_t microsteps) {
  // TOFF 3, HSTRT 1 (field 0), HEND -1 (field 2), TBL 24 clocks (field 1): the common 12 V chopper setting;
  // intpol = 1 (256 microstep interpolation)
  return 3u | (0u << 4) | (2u << 7) | (1u << 15) | ((vsense ? 1u : 0u) << 17) | (mres(microsteps) << 24) | (1u << 28);
}

static uint32_t gconf(bool spreadcycle) {
  // I_scale_analog 0 (internal reference: the Vref pot does NOTHING), internal_Rsense 0, pdn_disable 1 (the pin is the
  // UART), mstep_reg_select 1 (MRES from CHOPCONF, MS1/MS2 are the address), multistep_filt 1
  return (spreadcycle ? 1u << 2 : 0u) | (1u << 6) | (1u << 7) | (1u << 8);
}

constexpr uint32_t PWMCONF_DEFAULT = 0xC10D0024u;  // StealthChop: autoscale + autograd (datasheet reset value)

AxisCfg axisConfig(Stepper a) {
  AxisCfg c = {};
  if (a == ST_LIFT) {
    c.addr = G::TMC_LIFT_ADDR;
    c.gconf = gconf(G::TMC_LIFT_SPREADCYCLE);
    c.ihold_irun = G::TMC_LIFT_IHOLD | (G::TMC_LIFT_IRUN << 8) | (G::TMC_LIFT_IHOLDDELAY << 16);
    c.chopconf = chopconf(G::TMC_LIFT_VSENSE, G::TMC_LIFT_MICROSTEPS);
  } else {
    c.addr = G::TMC_ARM_ADDR;
    c.gconf = gconf(G::TMC_ARM_SPREADCYCLE);
    c.ihold_irun = G::TMC_ARM_IHOLD | (G::TMC_ARM_IRUN << 8) | (G::TMC_ARM_IHOLDDELAY << 16);
    c.chopconf = chopconf(G::TMC_ARM_VSENSE, G::TMC_ARM_MICROSTEPS);
  }
  c.tpowerdown = G::TMC_TPOWERDOWN;
  c.pwmconf = PWMCONF_DEFAULT;
  c.tpwmthrs = 0;  // never switch modes by speed: lift SpreadCycle, arm StealthChop, always
  // straps: address on MS1 (bit0) / MS2 (bit1); SPREAD pin low (it would invert en_spreadCycle); ENN low (EN -> GND)
  c.ioin_mask = IO_ENN | IO_MS1 | IO_MS2 | IO_SPREAD;
  c.ioin_expect = ((c.addr & 1) ? IO_MS1 : 0) | ((c.addr & 2) ? IO_MS2 : 0);
  return c;
}

// ------------------------------------------------------------------------------------------------ bus
void Bus::begin() { begin(axisConfig(ST_LIFT), axisConfig(ST_ARM)); }

void Bus::begin(const AxisCfg& lift, const AxisCfg& arm) {
  cfg_[0] = lift;
  cfg_[1] = arm;
  for (int i = 0; i < 2; ++i) {
    st_[i] = S_OFF;
    err_[i] = E_NONE;
    pc_[i] = attempt_[i] = 0;
    n_config_[i] = 0;
  }
  busy_ = false;
  qn_ = qh_ = 0;
}

void Bus::push(uint8_t kind, uint8_t axis, uint8_t e, uint32_t data) {
  if (qn_ >= 8) return;  // the robot drains every tick; a full queue drops the newest (logged events only)
  q_[(qh_ + qn_) % 8] = {kind, axis, e, data};
  ++qn_;
}

bool Bus::pollEvent(Event& e) {
  if (!qn_) return false;
  e = q_[qh_];
  qh_ = (uint8_t)((qh_ + 1) % 8);
  --qn_;
  return true;
}

void Bus::start(Hal& hal, uint8_t axis, bool read, uint8_t reg, uint32_t val, Purpose p, uint32_t now) {
  uint8_t junk[16];
  while (hal.tmcUartRead(junk, sizeof(junk)) > 0) {
  }  // drop stale bytes (a late reply, line noise)
  uint8_t tx[8];
  int n = read ? buildRead(tx, cfg_[axis].addr, reg) : buildWrite(tx, cfg_[axis].addr, reg, val);
  memcpy(txc_, tx, n);
  hal.tmcUartWrite(tx, n);
  busy_ = true;
  t_axis_ = axis;
  t_reg_ = reg;
  t_read_ = read;
  t_purpose_ = p;
  t_echo_ = (uint8_t)n;
  t_need_ = (uint8_t)(n + (read ? 8 : 0));
  rxn_ = 0;
  t_deadline_ = now + (read ? READ_TIMEOUT_MS : WRITE_TIMEOUT_MS);
}

int Bus::service(Hal& hal, uint32_t now, uint32_t* val) {
  if (rxn_ < t_need_) {
    int n = hal.tmcUartRead(rx_ + rxn_, t_need_ - rxn_);
    if (n > 0) rxn_ = (uint8_t)(rxn_ + n);
  }
  if (rxn_ < t_need_) {
    if (!after(now, t_deadline_)) return 0;
    // timed out: did our own bytes come back (ESP32 side fine, driver silent) or not (ESP32 side / bus joint)?
    t_fail_ = (rxn_ >= t_echo_ && memcmp(rx_, txc_, t_echo_) == 0) ? NR_NO_ANSWER : NR_NO_ECHO;
    return -1;
  }
  if (memcmp(rx_, txc_, t_echo_) != 0) {  // echo corrupted: bus contention / broken TX path
    t_fail_ = NR_NO_ECHO;
    return -1;
  }
  *val = 0;
  if (!t_read_) return 1;
  if (parseReply(rx_ + t_echo_, t_reg_, val)) return 1;
  t_fail_ = NR_BAD_REPLY;
  return -1;
}

// configure program (one transaction per step, 14 steps)

void Bus::progStep(Hal& hal, int i, uint32_t now) {
  const AxisCfg& c = cfg_[i];
  switch (pc_[i]) {
    case 0: return start(hal, i, true, IOIN, 0, P_PROG, now);
    case 1: return start(hal, i, true, IFCNT, 0, P_PROG, now);
    case 2: return start(hal, i, false, GCONF, c.gconf, P_PROG, now);
    case 3: return start(hal, i, false, GSTAT, GS_RESET | GS_DRV_ERR | GS_UV_CP, P_PROG, now);  // write 1 = clear
    case 4: return start(hal, i, false, IHOLD_IRUN, c.ihold_irun, P_PROG, now);
    case 5: return start(hal, i, false, TPOWERDOWN, c.tpowerdown, P_PROG, now);
    case 6: return start(hal, i, false, CHOPCONF, c.chopconf, P_PROG, now);
    case 7: return start(hal, i, false, PWMCONF, c.pwmconf, P_PROG, now);
    case 8: return start(hal, i, false, TPWMTHRS, c.tpwmthrs, P_PROG, now);
    case 9: return start(hal, i, true, IFCNT, 0, P_PROG, now);
    case 10: return start(hal, i, true, GCONF, 0, P_PROG, now);
    case 11: return start(hal, i, true, CHOPCONF, 0, P_PROG, now);
    case 12: return start(hal, i, true, PWMCONF, 0, P_PROG, now);
    default: return start(hal, i, true, GSTAT, 0, P_PROG, now);
  }
}

void Bus::fail(int i, uint8_t e, uint32_t data, uint32_t now) {
  if (++attempt_[i] < ATTEMPTS) {
    pc_[i] = 0;  // run the whole program again
    return;
  }
  attempt_[i] = 0;
  pc_[i] = 0;
  st_[i] = S_ERROR;
  err_[i] = e;
  retry_at_[i] = now + RETRY_MS;
  push(EV_ERROR, (uint8_t)i, e, data);
}

void Bus::progResult(int i, bool ok, uint32_t v, uint32_t now) {
  const AxisCfg& c = cfg_[i];
  if (!ok) return fail(i, E_NO_REPLY, t_fail_, now);
  switch (pc_[i]) {
    case 0:
      if ((v >> 24) != VERSION || (v & c.ioin_mask) != c.ioin_expect) return fail(i, E_WRONG_CHIP, v, now);
      break;
    case 1: ifcnt0_[i] = (uint8_t)v; break;
    case 9:
      if ((uint8_t)v != (uint8_t)(ifcnt0_[i] + 7)) return fail(i, E_WRITE_LOST, v, now);
      break;
    case 10:
      if ((v & 0x3FF) != c.gconf) return fail(i, E_MISMATCH, v, now);
      break;
    case 11:
      if (v != c.chopconf) return fail(i, E_MISMATCH, v, now);
      break;
    case 12:
      if (v != c.pwmconf) return fail(i, E_MISMATCH, v, now);
      break;
    case 13:
      if (v & (GS_RESET | GS_DRV_ERR | GS_UV_CP)) {
        uint8_t e = (v & GS_UV_CP) ? E_UV_CP : (v & GS_DRV_ERR) ? E_SHORT : E_RESET;
        return fail(i, e, v, now);
      }
      st_[i] = S_OK;
      err_[i] = E_NONE;
      pc_[i] = 0;
      attempt_[i] = 0;
      poll_miss_[i] = 0;
      otpw_[i] = false;
      if (n_config_[i] < 255) ++n_config_[i];
      push(EV_CONFIGURED, (uint8_t)i, E_NONE, c.ihold_irun);
      return;
    default: break;  // writes: the echo came back intact
  }
  ++pc_[i];
}

void Bus::pollResult(int i, bool ok, uint32_t v, uint32_t now) {
  if (!ok) {
    if (++poll_miss_[i] >= POLL_MISS_MAX) {
      st_[i] = S_ERROR;
      err_[i] = E_NO_REPLY;
      retry_at_[i] = now + RETRY_MS;
      push(EV_ERROR, (uint8_t)i, E_NO_REPLY, t_fail_);
    }
    return;
  }
  poll_miss_[i] = 0;
  if (t_purpose_ == P_POLL_GSTAT) {
    if (v & GS_RESET) {  // the driver restarted (VM dip / brownout): registers are back at their defaults
      st_[i] = S_CONFIG;
      pc_[i] = attempt_[i] = 0;
      err_[i] = E_RESET;
      push(EV_RESET, (uint8_t)i, E_RESET, v);
      return;
    }
    if (v & GS_UV_CP) {
      st_[i] = S_ERROR;
      err_[i] = E_UV_CP;
      retry_at_[i] = now + RETRY_MS;
      push(EV_ERROR, (uint8_t)i, E_UV_CP, v);
      return;
    }
    gstat_drv_err_ = (v & GS_DRV_ERR) != 0;
    return;  // the DRV_STATUS read follows in tick()
  }
  // DRV_STATUS
  drv_status_[i] = v;
  uint8_t e = (v & DS_OT) ? E_OVERTEMP : (v & DS_SHORT) ? E_SHORT : gstat_drv_err_ ? E_SHORT : E_NONE;
  if (e) {
    st_[i] = S_ERROR;
    err_[i] = e;
    retry_at_[i] = now + RETRY_MS;
    push(EV_ERROR, (uint8_t)i, e, v);
    return;
  }
  bool w = (v & DS_OTPW) != 0;
  if (w && !otpw_[i]) push(EV_OTPW, (uint8_t)i, E_NONE, v);
  otpw_[i] = w;
}

void Bus::tick(Hal& hal, uint32_t now, bool vm_lift, bool vm_arm, bool vm_surely_off) {
#ifdef AUTOCART_TMC_STANDALONE
  // LAST RESORT build (env esp32_tmc_standalone): drivers on Vref pots + straps, no UART. Ready whenever VM is on.
  (void)hal;
  (void)now;
  (void)vm_surely_off;
  st_[0] = vm_lift ? S_OK : S_OFF;
  st_[1] = vm_arm ? S_OK : S_OFF;
  return;
#endif
  const bool vm[2] = {vm_lift, vm_arm};
  for (int guard = 0; guard < 4; ++guard) {  // the simulated bus answers at once; on the ESP32 a reply takes ~1 ms
    if (busy_) {
      uint32_t v = 0;
      int r = service(hal, now, &v);
      if (r == 0) return;
      busy_ = false;
      bool ok = r > 0;
      int i = t_axis_;
      switch (t_purpose_) {
        case P_PROG:
          if (st_[i] == S_CONFIG) progResult(i, ok, v, now);
          break;
        case P_POLL_GSTAT:
          if (st_[i] == S_OK) {
            pollResult(i, ok, v, now);
            if (ok && st_[i] == S_OK) {
              start(hal, (uint8_t)i, true, DRV_STATUS, 0, P_POLL_DRV, now);
              continue;
            }
          }
          break;
        case P_POLL_DRV:
          if (st_[i] == S_OK) pollResult(i, ok, v, now);
          break;
        case P_PROBE:
          if (ok && !weld_ && vm_off_since_) {
            weld_ = true;
            push(EV_WELD, WELD_AXIS, E_VM_WHILE_ESTOP, v);
          }
          break;
        default: break;
      }
    }
    // ---- per driver: VM absent = every register is lost; VM present (after SETTLE_MS) = configure
    for (int i = 0; i < 2; ++i) {
      if (!vm[i]) {
        vm_on_since_[i] = 0;
        if (st_[i] != S_OFF) {
          st_[i] = S_OFF;
          err_[i] = E_NONE;
          pc_[i] = attempt_[i] = 0;
          poll_miss_[i] = 0;
          otpw_[i] = false;
        }
        continue;
      }
      if (!vm_on_since_[i]) vm_on_since_[i] = now ? now : 1;
      if (st_[i] == S_OFF && now - vm_on_since_[i] >= SETTLE_MS) {
        st_[i] = S_CONFIG;
        pc_[i] = attempt_[i] = 0;
      }
    }
    // ---- welded main contact (rev C8: the stage driver only, it is the one on BUS_SW): it must be silent > 3 s into
    // an e-stop. The lift driver is on BUS_AO and keeps answering through every e-stop (it holds the carriage).
    if (vm[WELD_AXIS]) {
      vm_off_since_ = 0;
      weld_ = false;
    } else if (!vm_surely_off) {
      vm_off_since_ = 0;
    } else {
      if (!vm_off_since_) vm_off_since_ = now ? now : 1;
      if (!weld_ && now - vm_off_since_ >= WELD_AFTER_MS && after(now, next_probe_)) {
        next_probe_ = now + WELD_PROBE_MS;
        start(hal, WELD_AXIS, true, IOIN, 0, P_PROBE, now);
        continue;
      }
    }
    // ---- configure (lift first), then retry errored drivers, then poll
    int cfg = st_[0] == S_CONFIG ? 0 : st_[1] == S_CONFIG ? 1 : -1;
    if (cfg < 0)
      for (int i = 0; i < 2 && cfg < 0; ++i)
        if (st_[i] == S_ERROR && after(now, retry_at_[i])) {
          st_[i] = S_CONFIG;
          pc_[i] = attempt_[i] = 0;
          cfg = i;
        }
    if (cfg >= 0) {
      progStep(hal, cfg, now);
      continue;
    }
    if (after(now, next_poll_)) {
      next_poll_ = now + POLL_MS;
      for (int k = 0; k < 2; ++k) {
        poll_axis_ ^= 1;
        if (st_[poll_axis_] == S_OK) {
          gstat_drv_err_ = false;
          start(hal, poll_axis_, true, GSTAT, 0, P_POLL_GSTAT, now);
          break;
        }
      }
      continue;
    }
    return;
  }
}

}  // namespace tmc

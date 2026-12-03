// Small, separately testable pieces: BNO085 UART-RVC parser, ladder band decoder, switch debouncer.
#pragma once
#include <stdint.h>
#include <string.h>

#include "params.h"

// ---- BNO085 UART-RVC: 0xAA 0xAA | idx | yaw pitch roll ax ay az (i16 LE) | 3 reserved | csum = sum(idx..reserved) ----
struct RvcSample {
  int16_t yaw, pitch, roll;  // 0.01 deg
  int16_t ax, ay, az;        // mg
  uint8_t index;
};

class RvcParser {
 public:
  bool push(uint8_t b, RvcSample& s) {
    buf_[n_++] = b;
    for (;;) {
      if (n_ >= 1 && buf_[0] != 0xAA) { shift(); continue; }
      if (n_ >= 2 && buf_[1] != 0xAA) { shift(); continue; }
      break;
    }
    if (n_ < 19) return false;
    uint8_t sum = 0;
    for (int i = 2; i < 18; ++i) sum += buf_[i];
    if (sum != buf_[18]) {
      ++errors_;
      shift();
      return false;
    }
    s.index = buf_[2];
    s.yaw = rd(3);
    s.pitch = rd(5);
    s.roll = rd(7);
    s.ax = rd(9);
    s.ay = rd(11);
    s.az = rd(13);
    n_ = 0;
    return true;
  }
  uint32_t errors() const { return errors_; }

 private:
  int16_t rd(int i) const { return (int16_t)((uint16_t)buf_[i] | ((uint16_t)buf_[i + 1] << 8)); }
  void shift() {
    if (n_ == 0) return;
    memmove(buf_, buf_ + 1, --n_);
  }
  uint8_t buf_[19];
  int n_ = 0;
  uint32_t errors_ = 0;
};

// ---- 2-switch NC ladder on GPIO39 (pinmap home_switch_ladder) ----
// band bit0 = lift switch open (pressed or wire broken), bit1 = arm switch open; -1 = out of range.
inline int ladderBand(uint16_t mv) {
  if (mv < P::LAD_FAULT_LO || mv > P::LAD_FAULT_HI) return -1;
  if (mv < P::LAD_NONE_LIFT) return 0;
  if (mv < P::LAD_LIFT_ARM) return 1;
  if (mv < P::LAD_ARM_BOTH) return 2;
  return 3;
}

// A band edge counts after N consecutive samples in the same band (CONTRACT 1.5).
class BandDebouncer {
 public:
  explicit BandDebouncer(uint8_t n = P::LAD_DEBOUNCE) : n_(n) {}
  // Returns the debounced band. Out-of-range samples (-1) neither confirm nor reset a pending edge.
  int push(int band) {
    if (band < 0) return stable_;
    if (band == stable_) {
      cand_count_ = 0;
      return stable_;
    }
    if (band == cand_) {
      if (++cand_count_ >= n_) {
        stable_ = band;
        cand_count_ = 0;
      }
    } else {
      cand_ = band;
      cand_count_ = 1;
      if (n_ <= 1) stable_ = band;
    }
    return stable_;
  }
  int stable() const { return stable_; }
  bool pendingStart() const { return cand_count_ == 1; }  // first sample of a new candidate band
  int candidate() const { return cand_; }

 private:
  uint8_t n_;
  int stable_ = 0, cand_ = -1;
  uint8_t cand_count_ = 0;
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float absf(float v) { return v < 0 ? -v : v; }
inline float lerp2(float x, float x0, float y0, float x1, float y1) {
  float d = x1 - x0;
  if (d > -1e-6f && d < 1e-6f) return y0;
  return y0 + (x - x0) * (y1 - y0) / d;
}

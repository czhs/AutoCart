// Hardware abstraction layer. The robot logic (robot.cpp) talks only to this interface, so the same code runs on the
// ESP32 (src/esp32/hal_esp32.cpp) and natively against a simulated plant (lib/simhal) for unit tests and SIL.
#pragma once
#include <stddef.h>
#include <stdint.h>

// ADC_VBAT: GPIO35 battery sense (elec rev C10, 100k / 15k divider; the pin voltage, the robot scales it).
// Channel 3 was ADC_PAN_FB (GPIO34) and servo 1 SV_PAN (GPIO16): the head pan left the ESP32 in rev C10 (both spare).
enum AdcCh : uint8_t { ADC_VBAT = 0, ADC_LADDER = 1, ADC_GRIP_FB = 2, ADC_LADDER_B = 4 };
enum Stepper : uint8_t { ST_LIFT = 0, ST_ARM = 1, ST_COUNT = 2 };
enum Servo : uint8_t { SV_GRIP = 0, SV_ELBOW = 2, SV_COUNT = 3 };
enum Side : uint8_t { SIDE_L = 0, SIDE_R = 1 };

// Lift position retained across warm resets (RTC_NOINIT on the ESP32). CONTRACT 1.4.
struct Retained {
  uint32_t magic;
  int32_t lift_steps;
  float lift_steps_per_m;
  uint8_t lift_homed;
  uint8_t lift_stationary;
  uint16_t pad;
  uint32_t crc;
};

// Reset reasons as esp_reset_reason() numbers them (esp_system.h), so native and ESP32 agree.
enum ResetReason : uint8_t {
  RR_UNKNOWN = 0, RR_POWERON = 1, RR_EXT = 2, RR_SW = 3, RR_PANIC = 4, RR_INT_WDT = 5, RR_TASK_WDT = 6, RR_WDT = 7,
  RR_DEEPSLEEP = 8, RR_BROWNOUT = 9, RR_SDIO = 10
};

class Hal {
 public:
  virtual ~Hal() {}
  // --- time ---
  virtual uint32_t micros32() = 0;  // esp_timer_get_time() truncated
  virtual uint32_t millis32() = 0;
  // --- laptop link (UART0) ---
  virtual int serialRead(uint8_t* buf, int max) = 0;  // non-blocking
  virtual int serialWriteFree() = 0;                  // bytes that can be written without blocking
  virtual void serialWrite(const uint8_t* buf, int n) = 0;
  // --- wheels (DRV8871) ---
  // enable=false: both inputs LOW (coast). enable=true: slow-decay PWM, duty in [-1, 1] (0 = brake).
  virtual void wheelOutput(Side s, float duty, bool enable) = 0;
  virtual int32_t encoderCount(Side s) = 0;  // cumulative x4 counts, raw sign (robot applies ENC_*_SIGN)
  // --- steppers (FastAccelStepper on the ESP32) ---
  virtual void stepperMoveTo(Stepper a, int32_t pos, uint32_t speed_hz, uint32_t accel_hz2) = 0;
  virtual void stepperStop(Stepper a) = 0;       // decelerate to standstill
  virtual void stepperForceStop(Stepper a) = 0;  // stop pulses now
  virtual int32_t stepperPos(Stepper a) = 0;
  virtual void stepperSetPos(Stepper a, int32_t pos) = 0;  // only while stopped
  virtual bool stepperRunning(Stepper a) = 0;
  // --- hobby servos (LEDC 50 Hz) --- us = 0: output LOW (no pulses)
  virtual void servoWrite(Servo s, float us) = 0;
  // --- TMC2209 single-wire UART (elec rev C7: GPIO19 TX via 1k, GPIO13 RX, both drivers' PDN_UART on one bus) ---
  // Non-blocking. The RX side also receives every byte written (single-wire echo); tmc::Bus skips it.
  virtual void tmcUartWrite(const uint8_t* buf, int n) = 0;
  virtual int tmcUartRead(uint8_t* buf, int max) = 0;  // bytes available now, up to max
  // --- ADC (calibrated, at the pin, mV) ---
  virtual uint16_t adcMilliVolts(AdcCh ch) = 0;  // one conversion, no averaging (the robot filters)
  // --- sensors (filled by other tasks; return true once per new sample) ---
  virtual int imuRead(uint8_t* buf, int max) = 0;  // raw BNO085 UART-RVC bytes
  virtual bool cliffSample(uint16_t* mm, bool* valid) = 0;
  virtual bool tofFrame(uint16_t range[64]) = 0;  // 0 = invalid zone
  virtual bool tofAlive() = 0;                    // VL53L5CX initialised and ranging
  virtual uint16_t tofErrors() = 0;
  virtual uint16_t cliffErrors() = 0;
  // --- system ---
  virtual uint8_t resetReason() = 0;
  virtual uint32_t gitHash() = 0;
  virtual void reboot() = 0;  // flush TX first
  virtual bool retainedLoad(Retained& r) = 0;
  virtual void retainedStore(const Retained& r) = 0;
};

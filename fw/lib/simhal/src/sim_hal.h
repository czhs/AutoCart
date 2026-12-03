// Simulated hardware for the native build: a small kinematic plant behind the same Hal the ESP32 uses.
// Used by the unit tests (time is advanced explicitly) and by the SIL runner (time follows the wall clock and an
// optional external plant, e.g. the MuJoCo twin, overrides the wheel/IMU/cliff/ToF signals).
#pragma once
#include <deque>
#include <vector>

#include "hal.h"
#include "params.h"

// One simulated TMC2209 on the single-wire UART (elec rev C7). Registers reset whenever VM is absent.
struct SimTmc {
  uint8_t addr = 0;
  bool present = true;          // carrier in its socket and wired to the bus
  uint32_t regs[128] = {0};
  uint8_t ifcnt = 0;
  uint8_t version = 0x21;       // 0x20 = TMC2208 in the socket
  uint32_t ioin_extra = 0;      // extra IOIN bits (e.g. 1 << 8 = SPREAD pin high, 1 << 0 = EN high)
  bool powered = false;
  uint32_t drv_status = 0;      // injected DRV_STATUS flag bits (ot, s2g ...), OR'ed into the reply
  int corrupt_reg = -1;         // a register whose stored value differs from the written one (bad chip / stuck bit)
  int drop_writes = 0;          // this many next writes are lost (CRC error on the wire): IFCNT does not count them
  void reset();                 // VM power-on defaults (GSTAT.reset = 1)
};

struct SimStepper {
  double pos = 0;       // steps (counter), fractional internally
  double vel = 0;       // steps/s, signed
  double target = 0;
  double vmax = 1000, accel = 1000;
  bool active = false;  // a move is in progress
  double true_m = 0;    // physical joint position (m)
  double steps_per_m = 1;
  double hard_lo = -1e9, hard_hi = 1e9;  // physical hard stops (steps are lost against them)
};

class SimHal : public Hal {
 public:
  SimHal();
  // ---- simulation control ----
  void advance(uint32_t us);  // advance time and the plant
  void setTimeUs(uint64_t t_us);
  uint64_t timeUs() const { return t_us_; }

  // ---- injected conditions / observable state (public on purpose) ----
  std::deque<uint8_t> rx;     // bytes towards the robot (laptop -> ESP)
  std::vector<uint8_t> tx;    // bytes from the robot
  int tx_capacity = 4096;
  double vsw_bus_mV = 13200;
  bool ladder_override = false;
  uint16_t ladder_override_mV = 0;
  double lift_trip_m = 0.297, arm_trip_m = -0.003;
  SimStepper st[ST_COUNT];
  // wheels
  double wheel_w[2] = {0, 0};  // rad/s, + = robot forward
  double wheel_enc_f[2] = {0, 0};
  bool wheel_blocked[2] = {false, false};
  double wheel_duty_hw[2] = {0, 0};
  bool wheel_en[2] = {false, false};
  double wheel_tau = 0.08;
  int32_t enc_glitch_once[2] = {0, 0};  // added to the next encoderCount() read only
  int estop_sense = -1;                 // -1 = not fitted (default), 0 = run, 1 = e-stopped
  // TMC2209 UART bus (lift addr 0, arm addr 1). Rev C8: the LIFT driver VM is on the always-on bus (present while the
  // battery is connected); the STAGE (arm) driver VM is on the relay bus (vsw_bus_mV > 5 V, or tmc_vm_welded).
  SimTmc tmc[2];
  bool bat_connected = true;            // false = J1 out / F1 or F3 blown: the lift driver loses VM too
  bool tmc_vm_welded = false;
  bool tmc_bus_open = false;            // broken bus wire: nothing is echoed, nothing answers
  std::deque<uint8_t> tmc_rx;           // bytes towards the ESP32 (echo + replies)
  uint32_t tmc_writes = 0, tmc_reads = 0;
  bool tmcVm(int i) const {
    return bat_connected && (i == 0 || vsw_bus_mV > 5000 || tmc_vm_welded);
  }
  // servos
  double grip_gap = 0.05, grip_object = -1;  // object width (m) between the fingers, < 0 = none
  double pan = 0.3, pan_obstacle = 1e9;      // rad; pan cannot pass pan_obstacle (stall test)
  float servo_us[SV_COUNT] = {0, 0, 0};
  // elbow: forearm angle (rad). The servo turns it at the SER0044 no-load speed unless the fuse pins are sheared.
  double elbow = 3.14159265, elbow_servo = 3.14159265;
  bool elbow_fuse_open = false;
  // Which module is on the carrier:
  //   -1 = ELBOW module fitted (the elbow model above drives ELBOW_STOWED; the SER0044 gripper feedback reads on GPIO36)
  //   >= 0 = SO-100 module fitted (GPIO36 reads 0 mV). Rev C8: there is no SO100_STOWED switch any more (stowed comes
  //   from the SO-100 joint encoders in the laptop's so100 driver), so the value (0 / 1) is informative only.
  // The SIL program sets it from --module (default so100 -> 1).
  int so100_seated = -1;
  bool so100Fitted() const { return so100_seated >= 0; }
  bool ladder_b_override = false;
  uint16_t ladder_b_override_mV = 0;
  // IMU
  bool imu_enabled = true;
  double yaw_deg = 0, pitch_deg = 0, roll_deg = 0;
  std::deque<uint8_t> imu_bytes;
  // cliff
  bool cliff_enabled = true;
  uint16_t cliff_mm = 30;
  bool cliff_valid = true;
  bool cliff_pending = false;
  uint16_t cliff_last = 0;
  bool cliff_last_valid = false;
  // tof
  bool tof_enabled = true;
  bool tof_pending = false;
  uint16_t tof_range[64];
  // system
  uint8_t reset_reason = RR_POWERON;
  bool reboot_requested = false;
  static Retained rtc;  // survives a simulated reboot (new SimHal + new Robot)
  static bool rtc_valid;
  // external plant (SIL): when true, the plant fields above are written by the caller instead of integrated here
  bool external_wheels = false, external_imu = false;

  // ---- Hal ----
  uint32_t micros32() override { return (uint32_t)t_us_; }
  uint32_t millis32() override { return (uint32_t)(t_us_ / 1000); }
  int serialRead(uint8_t* buf, int max) override;
  int serialWriteFree() override { return tx_capacity - (int)tx.size(); }
  void serialWrite(const uint8_t* buf, int n) override { tx.insert(tx.end(), buf, buf + n); }
  void wheelOutput(Side s, float duty, bool enable) override {
    wheel_duty_hw[s] = duty;
    wheel_en[s] = enable;
  }
  int32_t encoderCount(Side s) override;
  void stepperMoveTo(Stepper a, int32_t pos, uint32_t speed_hz, uint32_t accel_hz2) override;
  void stepperStop(Stepper a) override;
  void stepperForceStop(Stepper a) override;
  int32_t stepperPos(Stepper a) override { return (int32_t)(st[a].pos >= 0 ? st[a].pos + 0.5 : st[a].pos - 0.5); }
  void stepperSetPos(Stepper a, int32_t pos) override { st[a].pos = pos; }
  bool stepperRunning(Stepper a) override { return st[a].active; }
  void servoWrite(Servo s, float us) override { servo_us[s] = us; }
  uint16_t adcMilliVolts(AdcCh ch) override;
  int estopSense() override { return estop_sense; }
  void tmcUartWrite(const uint8_t* buf, int n) override;
  int tmcUartRead(uint8_t* buf, int max) override;
  int imuRead(uint8_t* buf, int max) override;
  bool cliffSample(uint16_t* mm, bool* valid) override;
  bool tofFrame(uint16_t range[64]) override;
  bool tofAlive() override { return tof_enabled; }
  uint16_t tofErrors() override { return 0; }
  uint16_t cliffErrors() override { return 0; }
  uint8_t resetReason() override { return reset_reason; }
  uint32_t gitHash() override { return 0x5111A7E0u; }
  void reboot() override { reboot_requested = true; }
  bool retainedLoad(Retained& r) override {
    if (!rtc_valid) return false;
    r = rtc;
    return true;
  }
  void retainedStore(const Retained& r) override {
    rtc = r;
    rtc_valid = true;
  }

  // helpers
  bool liftSwitch() const { return st[ST_LIFT].true_m <= lift_trip_m; }
  bool armSwitch() const { return st[ST_ARM].true_m <= arm_trip_m; }
  uint16_t ladderMv() const;
  uint16_t ladderBMv() const;
  bool stowedSwitch() const {  // elbow module only: roller lever closes from ~175 deg (rev C8: no SO-100 switch)
    return !so100Fitted() && elbow >= 3.054;
  }
  double gripFbMv() const;
  double panFbMv() const;

 private:
  void stepPlant(double dt);
  void stepStepper(SimStepper& s, double dt);
  uint64_t t_us_ = 0;
  uint64_t next_imu_us_ = 0, next_cliff_us_ = 0, next_tof_us_ = 0;
  uint8_t imu_index_ = 0;
};

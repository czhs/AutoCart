// TMC2209 UART driver (elec rev C7): both stepper drivers on ONE single-wire bus (PDN_UART), addresses by strap
// (lift MS1 = MS2 = GND -> 0, arm MS1 = 3V3 -> 1). Current, hold current, microstepping and chopper mode come from
// sw/constants.yaml (tmc: block, generated into params_gen.h). No potentiometer is used.
//
// Non-blocking: tick() is called every 1 ms; it runs at most a few UART transactions per call and never waits.
// The ESP32 receives its own TX bytes (single-wire bus: TX -> 1k -> bus <- RX), so every transaction first skips its
// echo. Platform independent (the bytes go through Hal::tmcUartWrite / tmcUartRead), unit-tested against SimHal.
//
// VM (elec rev C8): the LIFT driver is on the always-on bus (BUS_AO, F3): it keeps VM through an e-stop and holds the
// carriage; it loses VM only on a real power loss (J1 out, F3 / F1 blown, flat pack). The STAGE (arm) driver is on the
// relay-switched bus (BUS_SW): the e-stop cuts it. tick() therefore takes one VM flag per driver.
// Per driver:
//   OFF      VM absent: nothing to talk to. The driver loses every register with VM.
//   CONFIG   VM present: IOIN (chip + straps) -> IFCNT -> 7 writes -> IFCNT (+7) -> read back GCONF / CHOPCONF /
//            PWMCONF -> GSTAT clear. Any failure retries the whole program (3 attempts), then ERROR.
//   OK       configured and verified; polled every POLL_MS (GSTAT + DRV_STATUS, alternating drivers).
//   ERROR    no reply / wrong chip or straps / readback mismatch / over-temperature / short. Retried every 2 s.
// IHOLD_IRUN is write-only on the TMC2209: its write is proven by IFCNT (the chip counts only CRC-valid writes).
#pragma once
#include <stdint.h>

#include "hal.h"

namespace tmc {

// registers
enum Reg : uint8_t {
  GCONF = 0x00, GSTAT = 0x01, IFCNT = 0x02, IOIN = 0x06, IHOLD_IRUN = 0x10, TPOWERDOWN = 0x11, TPWMTHRS = 0x13,
  CHOPCONF = 0x6C, DRV_STATUS = 0x6F, PWMCONF = 0x70
};
constexpr uint8_t SYNC = 0x05;
constexpr uint8_t VERSION = 0x21;  // IOIN[31:24] of a TMC2209

// DRV_STATUS bits
constexpr uint32_t DS_OTPW = 1u << 0, DS_OT = 1u << 1, DS_S2GA = 1u << 2, DS_S2GB = 1u << 3, DS_S2VSA = 1u << 4,
                   DS_S2VSB = 1u << 5, DS_OLA = 1u << 6, DS_OLB = 1u << 7;
constexpr uint32_t DS_SHORT = DS_S2GA | DS_S2GB | DS_S2VSA | DS_S2VSB;
// GSTAT bits
constexpr uint32_t GS_RESET = 1u << 0, GS_DRV_ERR = 1u << 1, GS_UV_CP = 1u << 2;
// IOIN bits
constexpr uint32_t IO_ENN = 1u << 0, IO_MS1 = 1u << 2, IO_MS2 = 1u << 3, IO_SPREAD = 1u << 8;

// CRC8 of the TMC22xx datagrams (polynomial x^8 + x^2 + x + 1, bits LSB first)
uint8_t crc8(const uint8_t* d, int n);
// datagram builders: return the length (8 write, 4 read request)
int buildWrite(uint8_t* out, uint8_t addr, uint8_t reg, uint32_t val);
int buildRead(uint8_t* out, uint8_t addr, uint8_t reg);
// parse an 8-byte reply: true if sync, master address 0xFF, register and CRC are right
bool parseReply(const uint8_t* in, uint8_t reg, uint32_t* val);

// Settings of one driver, derived from sw/constants.yaml (see axisConfig()).
struct AxisCfg {
  uint8_t addr;
  uint32_t gconf, ihold_irun, tpowerdown, chopconf, pwmconf, tpwmthrs;
  uint32_t ioin_mask, ioin_expect;  // straps: MS1/MS2 = address, SPREAD low, ENN low (EN tied to GND)
};
AxisCfg axisConfig(Stepper a);  // from params_gen.h

enum State : uint8_t { S_OFF = 0, S_CONFIG = 1, S_OK = 2, S_ERROR = 3 };
// error / event codes: FAULT F_DRIVER data (sw/CONTRACT.md)
enum Err : uint8_t {
  E_NONE = 0,
  E_NO_REPLY = 1,      // VM on but no valid reply (unplugged carrier, broken bus wire, wrong address strap, dead chip)
  E_WRONG_CHIP = 2,    // IOIN version != 0x21 (TMC2208, A4988 ... in the socket) or straps (MS1/MS2/SPREAD/EN) wrong
  E_WRITE_LOST = 3,    // IFCNT did not count every write (a write was corrupted: IHOLD_IRUN is not verified)
  E_MISMATCH = 4,      // GCONF / CHOPCONF / PWMCONF read back different from what was written
  E_RESET = 5,         // GSTAT.reset while configured: the driver lost VM / browned out -> registers back at defaults
  E_OVERTEMP = 6,      // DRV_STATUS.ot (or GSTAT.drv_err with ot)
  E_SHORT = 7,         // DRV_STATUS s2ga / s2gb / s2vsa / s2vsb (or GSTAT.drv_err)
  E_UV_CP = 8,         // GSTAT.uv_cp: charge-pump undervoltage
  E_VM_WHILE_ESTOP = 9 // the STAGE driver answers > 3 s into an e-stop: BUS_SW is still on -> main relay WELDED
                       // (rev C8: only the stage driver is probed; the lift driver is on BUS_AO and always answers)
};
// E_NO_REPLY detail (Event.data, log text only; FAULT data stays the Err code): which half of the bus failed.
enum NoReply : uint8_t {
  NR_NO_ECHO = 1,    // our own bytes did not come back: ESP32 side (GPIO19, the 1k, GPIO13, the bus joint)
  NR_NO_ANSWER = 2,  // echo OK, the driver at that address never answered: driver side (carrier pin, address strap,
                     // motor power / F3, dead chip)
  NR_BAD_REPLY = 3   // echo OK, a reply came back corrupted (CRC / address): bad contact or noise on the bus
};
enum Ev : uint8_t { EV_CONFIGURED = 1, EV_ERROR = 2, EV_RESET = 3, EV_OTPW = 4, EV_WELD = 5 };
struct Event {
  uint8_t kind;   // Ev
  uint8_t axis;   // Stepper index (ST_LIFT / ST_ARM); 0xFF = bus-wide
  uint8_t err;    // Err
  uint32_t data;  // raw register (DRV_STATUS / GSTAT / IOIN / read-back value) for the log
};

class Bus {
 public:
  static constexpr uint32_t SETTLE_MS = 10;      // after VM is seen (VSW ok): POR + charge pump
  static constexpr uint32_t READ_TIMEOUT_MS = 6; // 12 bytes at 115200 = 1.0 ms + SENDDELAY; generous
  static constexpr uint32_t WRITE_TIMEOUT_MS = 4;
  static constexpr uint32_t POLL_MS = 50;        // one driver per poll: each driver every 100 ms
  static constexpr uint32_t RETRY_MS = 2000;     // ERROR -> try the configure program again
  static constexpr uint8_t ATTEMPTS = 3;
  static constexpr uint8_t POLL_MISS_MAX = 3;
  static constexpr uint32_t WELD_AFTER_MS = 3000;  // BUS_SW bulk caps are below the TMC UVLO well within 1 s
  static constexpr uint32_t WELD_PROBE_MS = 1000;
  static constexpr uint8_t WELD_AXIS = 1;          // rev C8: only the stage (arm) driver is on BUS_SW

  void begin();
  void begin(const AxisCfg& lift, const AxisCfg& arm);  // tests
  // vm_lift: the lift driver has VM (BUS_AO, rev C8). vm_arm: the stage driver has VM (relay closed, VSW armed level).
  // vm_surely_off: coil-side reading ~0 V (the e-stop is open): the stage driver must go silent (weld probe).
  void tick(Hal& hal, uint32_t now, bool vm_lift, bool vm_arm, bool vm_surely_off);

  bool ready() const { return st_[0] == S_OK && st_[1] == S_OK; }
  bool anyError() const { return st_[0] == S_ERROR || st_[1] == S_ERROR; }
  bool weld() const { return weld_; }
  uint8_t state(int i) const { return st_[i]; }
  uint8_t err(int i) const { return err_[i]; }
  uint32_t drvStatus(int i) const { return drv_status_[i]; }
  uint8_t configCount(int i) const { return n_config_[i]; }
  bool pollEvent(Event& e);

 private:
  enum Purpose : uint8_t { P_NONE, P_PROG, P_POLL_GSTAT, P_POLL_DRV, P_PROBE };
  void start(Hal& hal, uint8_t axis, bool read, uint8_t reg, uint32_t val, Purpose p, uint32_t now);
  int service(Hal& hal, uint32_t now, uint32_t* val);  // 0 pending, 1 ok, -1 failed
  void progStep(Hal& hal, int i, uint32_t now);
  void progResult(int i, bool ok, uint32_t val, uint32_t now);
  void fail(int i, uint8_t e, uint32_t data, uint32_t now);
  void pollResult(int i, bool ok, uint32_t val, uint32_t now);
  void push(uint8_t kind, uint8_t axis, uint8_t e, uint32_t data);

  AxisCfg cfg_[2] = {};
  uint8_t st_[2] = {S_OFF, S_OFF};
  uint8_t err_[2] = {E_NONE, E_NONE};
  uint8_t pc_[2] = {0, 0};
  uint8_t attempt_[2] = {0, 0};
  uint8_t ifcnt0_[2] = {0, 0};
  uint32_t retry_at_[2] = {0, 0};
  uint32_t drv_status_[2] = {0, 0};
  uint8_t poll_miss_[2] = {0, 0};
  bool otpw_[2] = {false, false};
  uint8_t n_config_[2] = {0, 0};
  uint8_t poll_axis_ = 0;
  uint32_t next_poll_ = 0;
  uint32_t vm_on_since_[2] = {0, 0};
  uint32_t vm_off_since_ = 0;
  uint32_t next_probe_ = 0;
  bool weld_ = false;

  // transaction in flight
  bool busy_ = false;
  uint8_t t_axis_ = 0, t_reg_ = 0;
  bool t_read_ = false;
  Purpose t_purpose_ = P_NONE;
  uint8_t t_need_ = 0;  // bytes expected back: echo (+ 8-byte reply for a read)
  uint8_t t_echo_ = 0;
  uint8_t t_fail_ = 0;  // NoReply cause of the last failed transaction
  uint8_t rx_[16];
  uint8_t txc_[8];  // the bytes sent: the echo must match them
  uint8_t rxn_ = 0;
  bool gstat_drv_err_ = false;
  uint32_t t_deadline_ = 0;

  Event q_[8];
  uint8_t qh_ = 0, qn_ = 0;
};

}  // namespace tmc

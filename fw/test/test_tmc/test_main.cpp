// TMC2209 UART driver (elec rev C7): datagrams, register words from sw/constants.yaml, and the configure / verify /
// poll state machine against the simulated drivers in SimHal (echo, CRC, IFCNT, VM loss = register reset).
#include <string.h>
#include <unity.h>

#include "params_gen.h"
#include "sim_hal.h"
#include "tmc2209.h"

using namespace tmc;

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------- datagrams
static void test_crc_and_datagrams() {
  uint8_t d[8];
  TEST_ASSERT_EQUAL(4, buildRead(d, 0, GCONF));
  const uint8_t rd[4] = {0x05, 0x00, 0x00, 0x48};  // the well-known "read GCONF, address 0" request
  TEST_ASSERT_EQUAL_HEX8_ARRAY(rd, d, 4);
  TEST_ASSERT_EQUAL(4, buildRead(d, 1, DRV_STATUS));
  TEST_ASSERT_EQUAL_HEX8(0x32, d[3]);
  TEST_ASSERT_EQUAL(8, buildWrite(d, 0, GCONF, 0x1C4));
  const uint8_t wr[8] = {0x05, 0x00, 0x80, 0x00, 0x00, 0x01, 0xC4, 0x16};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(wr, d, 8);
  // reply parsing: good, bad CRC, wrong register, wrong master address
  uint8_t r[8] = {0x05, 0xFF, 0x6C, 0x15, 0x02, 0x81, 0x03, 0};
  r[7] = crc8(r, 7);
  uint32_t v = 0;
  TEST_ASSERT_TRUE(parseReply(r, CHOPCONF, &v));
  TEST_ASSERT_EQUAL_HEX32(0x15028103u, v);
  TEST_ASSERT_FALSE(parseReply(r, GCONF, &v));
  r[7] ^= 1;
  TEST_ASSERT_FALSE(parseReply(r, CHOPCONF, &v));
  r[7] ^= 1;
  r[1] = 0x00;
  TEST_ASSERT_FALSE(parseReply(r, CHOPCONF, &v));
}

// ---------------------------------------------------------------- settings from sw/constants.yaml
static void test_axis_config_words() {
  AxisCfg l = axisConfig(ST_LIFT), a = axisConfig(ST_ARM);
  TEST_ASSERT_EQUAL(0, l.addr);
  TEST_ASSERT_EQUAL(1, a.addr);
  // GCONF: pdn_disable + mstep_reg_select + multistep_filt, I_scale_analog = 0 (pot ignored); lift SpreadCycle
  TEST_ASSERT_EQUAL_HEX32(0x1C4, l.gconf);
  TEST_ASSERT_EQUAL_HEX32(0x1C0, a.gconf);
  TEST_ASSERT_EQUAL(0, l.gconf & 1);  // never the analog (Vref pot) current scale
  // 1/8 step (MRES 5), intpol, TOFF 3
  TEST_ASSERT_EQUAL(5, (l.chopconf >> 24) & 0xF);
  TEST_ASSERT_EQUAL(5, (a.chopconf >> 24) & 0xF);
  TEST_ASSERT_EQUAL(1, (l.chopconf >> 28) & 1);
  TEST_ASSERT_EQUAL(3, l.chopconf & 0xF);
  TEST_ASSERT_EQUAL(G::TMC_LIFT_VSENSE ? 1 : 0, (l.chopconf >> 17) & 1);
  // lift: hold = run (no standstill reduction, rev C5.1); arm: hold below run
  TEST_ASSERT_EQUAL(G::TMC_LIFT_IRUN, (l.ihold_irun >> 8) & 31);
  TEST_ASSERT_EQUAL(l.ihold_irun & 31, (l.ihold_irun >> 8) & 31);
  TEST_ASSERT_TRUE((a.ihold_irun & 31) < ((a.ihold_irun >> 8) & 31));
  // the generated currents are what the YAML asked for (0.80 A lift, 0.35 A arm, +-6 %)
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.80f, G::TMC_LIFT_RUN_A);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.35f, G::TMC_ARM_RUN_A);
  // strap expectation: lift MS1 = MS2 = 0, arm MS1 = 1; SPREAD and ENN low
  TEST_ASSERT_EQUAL_HEX32(0, l.ioin_expect);
  TEST_ASSERT_EQUAL_HEX32(IO_MS1, a.ioin_expect);
}

// ---------------------------------------------------------------- bus state machine
struct B {
  SimHal hal;
  Bus bus;
  uint32_t ms = 0;
  std::vector<Event> ev;
  B() { bus.begin(); }
  // vm_on = the stage driver's VM (relay); the lift driver's VM follows it unless vm_lift says otherwise (rev C8:
  // the lift driver is on the always-on bus)
  void run(uint32_t n, bool vm_on = true, bool surely_off = false, int vm_lift = -1) {
    for (uint32_t i = 0; i < n; ++i) {
      hal.advance(1000);
      ++ms;
      bus.tick(hal, ms, vm_lift < 0 ? vm_on : vm_lift != 0, vm_on, surely_off);
      Event e;
      while (bus.pollEvent(e)) ev.push_back(e);
    }
  }
  int count(uint8_t kind, uint8_t err = 0xFF) const {
    int n = 0;
    for (auto& e : ev) n += e.kind == kind && (err == 0xFF || e.err == err);
    return n;
  }
};

static void test_configures_and_verifies_both() {
  B b;
  b.run(5);
  TEST_ASSERT_FALSE(b.bus.ready());  // settle time after VM
  b.run(60);
  TEST_ASSERT_TRUE(b.bus.ready());
  TEST_ASSERT_EQUAL(2, b.count(EV_CONFIGURED));
  // the simulated chips now hold exactly the generated words (incl. the write-only IHOLD_IRUN)
  AxisCfg l = axisConfig(ST_LIFT), a = axisConfig(ST_ARM);
  TEST_ASSERT_EQUAL_HEX32(l.ihold_irun, b.hal.tmc[0].regs[IHOLD_IRUN]);
  TEST_ASSERT_EQUAL_HEX32(a.ihold_irun, b.hal.tmc[1].regs[IHOLD_IRUN]);
  TEST_ASSERT_EQUAL_HEX32(l.chopconf, b.hal.tmc[0].regs[CHOPCONF]);
  TEST_ASSERT_EQUAL_HEX32(a.gconf, b.hal.tmc[1].regs[GCONF]);
  TEST_ASSERT_EQUAL(0, b.hal.tmc[0].regs[GSTAT]);  // reset flag cleared
  // polling keeps going and stays quiet
  uint32_t reads = b.hal.tmc_reads;
  b.run(1000);
  TEST_ASSERT_TRUE(b.bus.ready());
  TEST_ASSERT_TRUE(b.hal.tmc_reads >= reads + 30);  // GSTAT + DRV_STATUS, each driver every 100 ms
  TEST_ASSERT_EQUAL(0, b.count(EV_ERROR));
}

static void test_no_vm_no_traffic_then_config_on_vm() {
  B b;
  b.hal.vsw_bus_mV = 0;
  b.run(200, false, false);
  TEST_ASSERT_FALSE(b.bus.ready());
  TEST_ASSERT_EQUAL(S_OFF, b.bus.state(0));
  TEST_ASSERT_EQUAL(0, b.count(EV_ERROR));
  b.hal.vsw_bus_mV = 13000;
  b.run(80);
  TEST_ASSERT_TRUE(b.bus.ready());
}

static void test_vm_loss_resets_registers_and_reconfigures() {
  B b;
  b.run(80);
  TEST_ASSERT_TRUE(b.bus.ready());
  b.hal.vsw_bus_mV = 0;  // power loss (J1 out): VM gone on both buses, the chips lose everything
  b.hal.bat_connected = false;
  b.run(20, false, true);
  TEST_ASSERT_FALSE(b.bus.ready());
  b.hal.bat_connected = true;
  b.hal.vsw_bus_mV = 13000;
  b.run(80);
  TEST_ASSERT_TRUE(b.bus.ready());
  TEST_ASSERT_EQUAL(2, b.bus.configCount(0));
  TEST_ASSERT_EQUAL_HEX32(axisConfig(ST_LIFT).ihold_irun, b.hal.tmc[0].regs[IHOLD_IRUN]);
}

static void test_vm_dip_seen_by_gstat_reset() {
  // VM dips (brownout) without the firmware seeing VSW fall: the next GSTAT poll shows reset -> event + re-config
  B b;
  b.run(80);
  b.hal.tmc[1].reset();  // the arm driver restarted on its own
  b.run(200);
  TEST_ASSERT_EQUAL(1, b.count(EV_RESET, E_RESET));
  TEST_ASSERT_TRUE(b.bus.ready());
  TEST_ASSERT_EQUAL(2, b.bus.configCount(1));
  TEST_ASSERT_EQUAL_HEX32(axisConfig(ST_ARM).ihold_irun, b.hal.tmc[1].regs[IHOLD_IRUN]);
}

static void test_missing_driver_is_no_reply_error() {
  B b;
  b.hal.tmc[1].present = false;  // arm carrier not in its socket / bus wire broken at it
  b.run(200);
  TEST_ASSERT_FALSE(b.bus.ready());
  TEST_ASSERT_EQUAL(S_OK, b.bus.state(0));
  TEST_ASSERT_EQUAL(S_ERROR, b.bus.state(1));
  TEST_ASSERT_EQUAL(E_NO_REPLY, b.bus.err(1));
  TEST_ASSERT_EQUAL(1, b.count(EV_ERROR, E_NO_REPLY));
  // plugged back in: the periodic retry recovers it without a reboot
  b.hal.tmc[1].present = true;
  b.run(2500);
  TEST_ASSERT_TRUE(b.bus.ready());
}

static void test_broken_bus_wire() {
  B b;
  b.hal.tmc_bus_open = true;  // no echo, no reply
  b.run(200);
  TEST_ASSERT_EQUAL(E_NO_REPLY, b.bus.err(0));
  TEST_ASSERT_EQUAL(E_NO_REPLY, b.bus.err(1));
}

static void test_no_reply_says_which_side() {
  // code 1 split by the echo: no echo = ESP32 side of the bus; echo but silence = that driver
  B b;
  b.hal.tmc[1].present = false;
  b.run(200);
  bool arm_no_answer = false;
  for (auto& e : b.ev)
    if (e.kind == EV_ERROR && e.axis == 1) arm_no_answer = e.err == E_NO_REPLY && e.data == NR_NO_ANSWER;
  TEST_ASSERT_TRUE(arm_no_answer);
  B c;
  c.hal.tmc_bus_open = true;
  c.run(200);
  int no_echo = 0;
  for (auto& e : c.ev) no_echo += e.kind == EV_ERROR && e.err == E_NO_REPLY && e.data == NR_NO_ECHO;
  TEST_ASSERT_EQUAL(2, no_echo);
}

static void test_wrong_chip_or_straps() {
  B b;
  b.hal.tmc[0].version = 0x20;  // a TMC2208 in the lift socket
  b.hal.tmc[1].ioin_extra = IO_SPREAD;  // arm SPREAD pin strapped high (would invert the chopper mode)
  b.run(200);
  TEST_ASSERT_EQUAL(E_WRONG_CHIP, b.bus.err(0));
  TEST_ASSERT_EQUAL(E_WRONG_CHIP, b.bus.err(1));
  TEST_ASSERT_FALSE(b.bus.ready());
}

static void test_same_address_twice_is_caught() {
  // both carriers strapped to address 0: both answer the lift requests (garbled reply), nobody answers address 1
  B b;
  b.hal.tmc[1].addr = 0;
  b.run(300);
  TEST_ASSERT_FALSE(b.bus.ready());
  TEST_ASSERT_EQUAL(S_ERROR, b.bus.state(1));
}

static void test_readback_mismatch_and_lost_write() {
  B b;
  b.hal.tmc[0].corrupt_reg = CHOPCONF;  // a stuck bit
  b.hal.tmc[1].drop_writes = 100;       // every write to the arm driver lost (noise on the bus)
  b.run(300);
  TEST_ASSERT_EQUAL(E_MISMATCH, b.bus.err(0));
  TEST_ASSERT_EQUAL(E_WRITE_LOST, b.bus.err(1));
  TEST_ASSERT_FALSE(b.bus.ready());
}

static void test_one_lost_write_is_retried() {
  B b;
  b.hal.tmc[0].drop_writes = 1;  // a single corrupted datagram: the program runs again and passes
  b.run(100);
  TEST_ASSERT_TRUE(b.bus.ready());
  TEST_ASSERT_EQUAL(0, b.count(EV_ERROR));
}

static void test_drv_status_faults_and_prewarning() {
  B b;
  b.run(80);
  b.hal.tmc[0].drv_status = DS_OTPW;
  b.run(300);
  TEST_ASSERT_EQUAL(1, b.count(EV_OTPW));
  TEST_ASSERT_TRUE(b.bus.ready());  // pre-warning only logs
  b.hal.tmc[0].drv_status = DS_OT;
  b.run(300);
  TEST_ASSERT_EQUAL(1, b.count(EV_ERROR, E_OVERTEMP));
  TEST_ASSERT_FALSE(b.bus.ready());
  TEST_ASSERT_EQUAL(S_ERROR, b.bus.state(0));
  b.hal.tmc[1].drv_status = DS_S2GA;
  b.run(300);
  TEST_ASSERT_EQUAL(1, b.count(EV_ERROR, E_SHORT));
}

static void test_welded_relay_detected() {
  B b;
  b.run(80);
  // e-stop pressed (coil side 0 V) but the main contact is welded: the STAGE driver keeps VM and keeps answering.
  // The lift driver is on the always-on bus (rev C8): it keeps VM in every e-stop and is never probed.
  b.hal.vsw_bus_mV = 0;
  b.hal.tmc_vm_welded = true;
  b.run(2500, false, true, 1);
  TEST_ASSERT_FALSE(b.bus.weld());  // not before 3 s (bulk capacitors may still hold VM up)
  b.run(1500, false, true, 1);
  TEST_ASSERT_TRUE(b.bus.weld());
  TEST_ASSERT_EQUAL(1, b.count(EV_WELD, E_VM_WHILE_ESTOP));
  // a healthy e-stop stays silent: the lift driver answers its polls all along, the stage driver is silent
  B c;
  c.run(80);
  c.hal.vsw_bus_mV = 0;
  uint32_t reads = c.hal.tmc_reads;
  c.run(6000, false, true, 1);
  TEST_ASSERT_FALSE(c.bus.weld());
  TEST_ASSERT_EQUAL(0, c.count(EV_WELD));
  TEST_ASSERT_EQUAL(S_OK, c.bus.state(0));
  TEST_ASSERT_EQUAL(S_OFF, c.bus.state(1));
  TEST_ASSERT_TRUE(c.hal.tmc_reads >= reads + 100);  // lift GSTAT + DRV_STATUS kept going
  TEST_ASSERT_EQUAL(0, c.count(EV_ERROR));
  TEST_ASSERT_EQUAL(1, c.bus.configCount(0));       // the lift driver kept its registers
  // release: only the stage driver is re-configured
  c.hal.vsw_bus_mV = 13000;
  c.run(80);
  TEST_ASSERT_TRUE(c.bus.ready());
  TEST_ASSERT_EQUAL(1, c.bus.configCount(0));
  TEST_ASSERT_EQUAL(2, c.bus.configCount(1));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_crc_and_datagrams);
  RUN_TEST(test_axis_config_words);
  RUN_TEST(test_configures_and_verifies_both);
  RUN_TEST(test_no_vm_no_traffic_then_config_on_vm);
  RUN_TEST(test_vm_loss_resets_registers_and_reconfigures);
  RUN_TEST(test_vm_dip_seen_by_gstat_reset);
  RUN_TEST(test_missing_driver_is_no_reply_error);
  RUN_TEST(test_broken_bus_wire);
  RUN_TEST(test_no_reply_says_which_side);
  RUN_TEST(test_wrong_chip_or_straps);
  RUN_TEST(test_same_address_twice_is_caught);
  RUN_TEST(test_readback_mismatch_and_lost_write);
  RUN_TEST(test_one_lost_write_is_retried);
  RUN_TEST(test_drv_status_faults_and_prewarning);
  RUN_TEST(test_welded_relay_detected);
  return UNITY_END();
}

// Robot logic against the simulated plant (SimHal): mode machine, safety, homing, joints, wheels, sensors.
// Time is simulated; each test is deterministic.
#include <math.h>
#include <string.h>
#include <unity.h>

#include <memory>
#include <string>
#include <vector>

#include "link.h"
#include "robot.h"
#include "sim_hal.h"

struct Rx {
  uint8_t type, seq;
  std::vector<uint8_t> p;
};

struct H {
  SimHal hal;
  std::unique_ptr<Robot> r;
  aclink::Decoder dec;
  std::vector<Rx> out;
  uint8_t seq = 0;
  pkt_cmd_t cmd = {};
  bool stream = false;  // send CMD at 50 Hz while running
  uint32_t ms = 0;
  uint8_t ee = EE_ELBOW;  // module sent by configAll(): the legacy suite runs the elbow module; SO-100 tests set EE_SO100

  H() {
    SimHal::rtc_valid = false;
    r.reset(new Robot(hal));
    r->begin();
    drain();
  }
  void drain() {
    aclink::Frame f;
    for (uint8_t b : hal.tx)
      if (dec.push(b, f)) out.push_back({f.type, f.seq, std::vector<uint8_t>(f.payload, f.payload + f.len)});
    hal.tx.clear();
  }
  void sendRaw(uint8_t type, const void* p, size_t n) {
    uint8_t w[FRAME_MAX_WIRE];
    size_t k = aclink::encodeFrame(type, seq++, p, n, w, sizeof(w));
    hal.rx.insert(hal.rx.end(), w, w + k);
  }
  void run(uint32_t dur_ms) {
    for (uint32_t i = 0; i < dur_ms; ++i) {
      if (stream && ms % 20 == 0) sendRaw(PKT_CMD, &cmd, sizeof(cmd));
      hal.advance(1000);
      r->tick();
      ++ms;
      if (hal.tx.size() > 2000) drain();
    }
    drain();
  }
  void action(uint8_t op, uint8_t arg = 0) {
    pkt_action_t a = {op, arg};
    sendRaw(PKT_ACTION, &a, sizeof(a));
    run(2);
  }
  void config(uint16_t k, float v) {
    pkt_config_t c = {k, v};
    sendRaw(PKT_CONFIG, &c, sizeof(c));
  }
  void configAll() {
    config(K_END_EFFECTOR, ee);
    for (uint16_t k = 1; k <= 19; ++k) config(k, CFG_SPEC[k].def);
    run(5);
  }
  const Rx* last(uint8_t type) const {
    for (auto it = out.rbegin(); it != out.rend(); ++it)
      if (it->type == type) return &*it;
    return nullptr;
  }
  pkt_state_t state() const {
    pkt_state_t s;
    memset(&s, 0, sizeof(s));
    const Rx* x = last(PKT_STATE);
    if (x) memcpy(&s, x->p.data(), sizeof(s));
    return s;
  }
  pkt_ack_t ack() const {
    pkt_ack_t a = {0, 0, 0xFF, 0xFF};
    const Rx* x = last(PKT_ACK);
    if (x) memcpy(&a, x->p.data(), sizeof(a));
    return a;
  }
  int count(uint8_t type) const {
    int n = 0;
    for (auto& x : out) n += x.type == type;
    return n;
  }
  bool faultEdge(uint8_t code, uint8_t active) const {
    for (auto& x : out)
      if (x.type == PKT_FAULT) {
        pkt_fault_t f;
        memcpy(&f, x.p.data(), sizeof(f));
        if (f.code == code && f.active == active) return true;
      }
    return false;
  }
  void armReady() {  // config + stream + ARM
    configAll();
    cmd = {};
    stream = true;
    run(100);
    action(OP_ARM);
    TEST_ASSERT_EQUAL(MODE_ARMED, r->mode());
    run(40);  // first CMD after ARM has joint_mask 0 and DRIVE_ENABLE clear: opens the ARM gate (bridge rule)
    TEST_ASSERT_EQUAL(0, r->armGate());
  }
  void homeAll() {
    action(OP_HOME, 0);
    TEST_ASSERT_EQUAL(MODE_HOMING, r->mode());
    for (int i = 0; i < 120 && r->mode() == MODE_HOMING; ++i) run(500);
    TEST_ASSERT_EQUAL(MODE_ARMED, r->mode());
    TEST_ASSERT_EQUAL(J_LIFT | J_ARM, r->homedMask() & (J_LIFT | J_ARM));
  }
};

void setUp() {}
void tearDown() {}

static void test_boot_hello_and_disarmed() {
  H h;
  TEST_ASSERT_TRUE(h.out.size() >= 1);
  TEST_ASSERT_EQUAL(PKT_HELLO, h.out[0].type);
  pkt_hello_t he;
  memcpy(&he, h.out[0].p.data(), sizeof(he));
  TEST_ASSERT_EQUAL(1, he.proto_major);
  TEST_ASSERT_EQUAL(3, he.proto_minor);
  TEST_ASSERT_EQUAL_HEX8(FEAT_PAN_SERVO, he.features);  // default module: SO-100 (no elbow, no gripper feedback)
  TEST_ASSERT_FLOAT_WITHIN(1e-6, P::ARM_MAX, he.arm_max);
  TEST_ASSERT_FLOAT_WITHIN(1, G::LIFT_STEPS_PER_M, he.lift_steps_per_m);  // TR8x8 200000 / TR8x2 800000
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  h.run(1000);
  // STATE at 50 Hz, HELLO repeated at 1 Hz until the first CMD
  int n = h.count(PKT_STATE);
  TEST_ASSERT_INT_WITHIN(2, 50, n);
  TEST_ASSERT_TRUE(h.count(PKT_HELLO) >= 2);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.state().mode);
  TEST_ASSERT_BITS_HIGH(1u << F_HEARTBEAT, h.state().fault_bits);
}

static void test_arm_needs_config() {
  H h;
  h.hal.so100_seated = 1;  // the plant carries the SO-100 (the firmware's value before CONFIG 26)
  h.run(50);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_EQUAL(ARMR_CONFIG, h.ack().detail);
  // partial config still refused
  for (uint16_t k = 1; k <= 18; ++k) h.config(k, CFG_SPEC[k].def);
  h.run(5);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ARMR_CONFIG, h.ack().detail);
  h.config(19, 800000.0f);
  h.run(5);
  // keys 1-19 are not enough: CONFIG 26 (end_effector) is required, so a PROTO 1.2 bridge can never ARM
  TEST_ASSERT_FALSE(h.r->configOk());
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_EQUAL(ARMR_CONFIG, h.ack().detail);
  h.config(K_END_EFFECTOR, EE_SO100);
  h.run(25);  // next STATE
  TEST_ASSERT_TRUE(h.r->configOk());
  TEST_ASSERT_BITS_HIGH(H_CONFIG_OK, h.state().health);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.action(OP_ARM);  // idempotent
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  h.action(OP_DISARM);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

static void test_config_ack_codes() {
  H h;
  h.config(0, 1.0f);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_UNKNOWN_KEY, h.ack().result);
  h.config(99, 1.0f);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_UNKNOWN_KEY, h.ack().result);
  h.config(K_WHEEL_KP, 5.0f);  // range 0..1
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  h.config(K_WHEEL_KP, NAN);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  h.config(K_PAN_US_POS90, 2100.0f);  // pan calibration extension
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 2100.0f, h.r->cfg(K_PAN_US_POS90));
  h.action(OP_THERMAL, 1);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  h.action(OP_HELLO_REQ);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(PKT_HELLO, h.out.back().type);
}

static void test_estop_and_recovery() {
  H h;
  h.armReady();
  h.homeAll();
  h.run(400);            // lift stationary > 300 ms
  h.hal.vsw_bus_mV = 0;  // e-stop pressed
  h.run(5);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_FALSE(h.hal.wheel_en[0] || h.hal.wheel_en[1]);
  TEST_ASSERT_EQUAL_FLOAT(0, h.hal.servo_us[SV_GRIP]);
  TEST_ASSERT_TRUE(h.faultEdge(F_ESTOP, 1));
  // elec rev C8: arm (BUS_SW) cleared; the stationary lift is still powered from BUS_AO, holding: it stays homed
  TEST_ASSERT_EQUAL(J_LIFT, h.r->homedMask() & (J_LIFT | J_ARM));
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ARMR_VSW_LOW, h.ack().detail);
  h.hal.vsw_bus_mV = 13000;
  h.run(30);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());  // needs a fresh ARM
  // rev C7/C8: the stage TMC2209 lost its registers with VM; ARM waits until it is re-written and read back (~10-50 ms)
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ARMR_DRIVER, h.ack().detail);
  h.run(50);
  TEST_ASSERT_TRUE(h.r->tmc().ready());
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
}

static void test_single_noisy_vsw_sample_is_not_an_estop() {
  H h;
  h.armReady();
  // one 1 ms dip below 10 V
  h.hal.vsw_bus_mV = 9000;
  h.hal.advance(1000);
  h.r->tick();
  h.hal.vsw_bus_mV = 13000;
  h.run(10);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
}

static void test_homing_arm_then_lift_and_positions() {
  H h;
  h.armReady();
  h.homeAll();
  // joint coordinates: lift at its lowest soft limit (0.300), arm at 0, both physically there
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.300f, h.r->liftPos());
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.000f, h.r->armPos());
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.300, h.hal.st[ST_LIFT].true_m);
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.000, h.hal.st[ST_ARM].true_m);
  // both off their switches
  TEST_ASSERT_FALSE(h.hal.liftSwitch());
  TEST_ASSERT_FALSE(h.hal.armSwitch());
  TEST_ASSERT_EQUAL(0, h.state().switch_bits & 3);
  TEST_ASSERT_EQUAL(0, h.r->faultBits() & (1u << F_UNEXPECTED_SWITCH));
}

static void test_homing_starting_on_switch() {
  H h;
  h.hal.st[ST_ARM].true_m = -0.004;  // parked on the arm switch at power-on
  h.armReady();
  h.homeAll();
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.000, h.hal.st[ST_ARM].true_m);
}

static void test_joint_tracking_and_soft_limits() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.45f;
  h.cmd.arm_pos = 0.20f;
  h.run(16000);  // 150 mm at >= 12 mm/s
  TEST_ASSERT_FLOAT_WITHIN(0.001, 0.45f, h.state().lift_pos);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 0.20f, h.state().arm_pos);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 0.45, h.hal.st[ST_LIFT].true_m);
  // out of range: clamped + SOFT_LIMIT while the CMD keeps asking
  h.cmd.arm_pos = 0.5f;
  h.run(4000);
  TEST_ASSERT_FLOAT_WITHIN(0.001, P::ARM_MAX, h.state().arm_pos);
  TEST_ASSERT_BITS_HIGH(1u << F_SOFT_LIMIT, h.state().fault_bits);
  h.cmd.arm_pos = 0.1f;
  h.run(3000);
  TEST_ASSERT_BITS_LOW(1u << F_SOFT_LIMIT, h.state().fault_bits);
  // mask clear = decelerate and hold
  h.cmd.lift_pos = 0.9f;
  h.run(2000);
  h.cmd.joint_mask = 0;
  h.run(2000);
  float held = h.state().lift_pos;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, held, h.state().lift_pos);
  TEST_ASSERT_TRUE(held > 0.46f && held < 0.9f);
}

static void test_heartbeat_loss_stops_motion() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;  // inside the 2.22 rad/s non-travel cap? travel pose after homing
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.65f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.2, 2.0, h.hal.wheel_w[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.2, 2.0, h.hal.wheel_w[1]);
  TEST_ASSERT_TRUE(h.hal.st[ST_LIFT].active);
  h.stream = false;  // laptop goes silent
  h.run(260);
  TEST_ASSERT_BITS_HIGH(1u << F_HEARTBEAT, h.r->faultBits());
  TEST_ASSERT_BITS_LOW(H_HEARTBEAT_OK, h.state().health);
  h.run(400);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[0]);
  // the lift decelerates on its ramp: vmax / accel (0.48 s at TR8x8 0.048 / 0.10) from the fault, + margin
  h.run((int)(P::LIFT_VMAX_DEFAULT / G::LIFT_ACCEL * 1000.0f));
  TEST_ASSERT_FALSE(h.hal.st[ST_LIFT].active);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());  // mode stays ARMED
  // motion resumes only from new CMDs
  h.stream = true;
  h.run(1000);
  TEST_ASSERT_BITS_LOW(1u << F_HEARTBEAT, h.r->faultBits());
  TEST_ASSERT_FLOAT_WITHIN(0.2, 2.0, h.hal.wheel_w[0]);
}

static void test_wheel_speed_and_encoder_sign() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = 5.0f;
  h.cmd.wheel_r = -5.0f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.25, 5.0, h.hal.wheel_w[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.25, -5.0, h.hal.wheel_w[1]);
  pkt_state_t a = h.state();
  h.run(1000);
  pkt_state_t b = h.state();
  float cps = 8384.0f / 6.2831853f;
  TEST_ASSERT_INT_WITHIN((int)(0.3 * cps), (int)(5 * cps), b.enc_l - a.enc_l);
  TEST_ASSERT_INT_WITHIN((int)(0.3 * cps), (int)(-5 * cps), b.enc_r - a.enc_r);
  // clamp to +-8 rad/s
  h.cmd.wheel_l = h.cmd.wheel_r = 20.0f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 8.0, h.r->wheelRef(0));
  // drive_enable = 0: ramp to zero
  h.cmd.flags = 0;
  h.run(1500);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[0]);
}

static void test_slow_outside_travel_pose() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_ARM;
  h.cmd.arm_pos = 0.2f;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 6.0f;
  h.run(4000);
  TEST_ASSERT_FLOAT_WITHIN(0.01, P::NOT_TRAVEL_CLAMP, h.r->wheelRef(0));
}

static void test_cliff_blocks_forward_and_override() {
  H h;
  h.r->setCliffFitted(true);  // close-out: the cliff ToF is optional (removed by default)
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.2, 2.0, h.hal.wheel_w[0]);
  h.hal.cliff_mm = 200;  // > floor 30 + drop 80
  h.run(30);             // < 3 samples at 50 Hz
  TEST_ASSERT_BITS_LOW(1u << F_CLIFF, h.r->faultBits());
  h.run(50);
  TEST_ASSERT_BITS_HIGH(1u << F_CLIFF, h.r->faultBits());
  h.run(800);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[0]);
  // reverse and turning are allowed
  h.cmd.wheel_l = h.cmd.wheel_r = -1.0f;
  h.run(800);
  TEST_ASSERT_FLOAT_WITHIN(0.15, -1.0, h.hal.wheel_w[0]);
  // override: forward allowed, clamped to 3.33 rad/s
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.cmd.flags = CMDF_DRIVE_ENABLE | CMDF_CLIFF_OVERRIDE;
  h.run(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.2, 2.0, h.hal.wheel_w[0]);
  TEST_ASSERT_BITS_HIGH(H_CLIFF_OVERRIDE, h.state().health);
  // override lapses with the CMD stream
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.run(800);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[0]);
  // sensor dies: CLIFF_STALE after 150 ms
  h.hal.cliff_mm = 30;
  h.run(100);
  h.hal.cliff_enabled = false;
  h.run(140);
  TEST_ASSERT_BITS_LOW(1u << F_CLIFF_STALE, h.r->faultBits());
  h.run(40);
  TEST_ASSERT_BITS_HIGH(1u << F_CLIFF_STALE, h.r->faultBits());
}

static void test_drive_stall_latches() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.hal.wheel_blocked[1] = true;
  h.run(3000);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_BITS_HIGH(1u << F_DRIVE_STALL, h.r->faultBits());
  TEST_ASSERT_FALSE(h.hal.wheel_en[0] || h.hal.wheel_en[1]);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ARMR_LATCHED, h.ack().detail);
  h.hal.ladder_override = false;
  h.run(10);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  TEST_ASSERT_TRUE(h.r->homedMask() & J_LIFT);  // homed state kept through FAULT
}

static void test_unexpected_switch_unhomes_axis_only() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.45f;
  h.run(14000);
  // simulate lost steps: the lift drifts down onto its switch while the counter thinks 0.31
  h.cmd.lift_pos = 0.31f;
  h.hal.lift_trip_m = 0.33;
  h.run(14000);
  TEST_ASSERT_BITS_HIGH(1u << F_UNEXPECTED_SWITCH, h.r->faultBits());
  TEST_ASSERT_TRUE(h.faultEdge(F_UNEXPECTED_SWITCH, 1));
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_EQUAL(J_ARM, h.r->homedMask() & (J_LIFT | J_ARM));
  // re-homing clears it
  h.hal.lift_trip_m = 0.297;
  h.cmd.joint_mask = 0;
  h.action(OP_HOME, J_LIFT);
  for (int i = 0; i < 60 && h.r->mode() == MODE_HOMING; ++i) h.run(500);
  TEST_ASSERT_BITS_LOW(1u << F_UNEXPECTED_SWITCH, h.r->faultBits());
  TEST_ASSERT_TRUE(h.faultEdge(F_UNEXPECTED_SWITCH, 0));
}

static void test_homing_timeout_broken_switch() {
  H h;
  h.hal.arm_trip_m = -1.0;  // switch never trips (but NC wiring would read pressed: see ladder test)
  h.armReady();
  h.action(OP_HOME, 0);
  for (int i = 0; i < 80 && h.r->mode() == MODE_HOMING; ++i) h.run(500);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_BITS_HIGH(1u << F_HOMING_TIMEOUT, h.r->faultBits());
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

static void test_ladder_fault_after_100ms() {
  H h;
  h.armReady();
  h.hal.ladder_override = true;
  h.hal.ladder_override_mV = 2500;  // open ladder
  h.run(60);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_BITS_HIGH(0x80, h.r->switchBits());
  h.run(60);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_BITS_HIGH(1u << F_LADDER_FAULT, h.r->faultBits());
  h.action(OP_CLEAR_FAULT);  // cause still present
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  h.hal.ladder_override = false;
  h.run(10);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

static void test_gripper_contact_and_release() {
  H h;
  h.armReady();
  h.cmd.joint_mask = J_GRIP;
  h.cmd.grip_gap = 0.10f;
  h.run(1500);
  TEST_ASSERT_FLOAT_WITHIN(0.002, 0.10f, h.state().grip_gap);
  h.hal.grip_object = 0.066;  // a 66 mm can
  h.cmd.grip_gap = 0.0f;
  h.run(1500);
  TEST_ASSERT_EQUAL_HEX8(0x03, h.state().grip_flags);
  TEST_ASSERT_FLOAT_WITHIN(0.0015, 0.066f, h.state().grip_gap);
  TEST_ASSERT_FLOAT_WITHIN(0.0015, 0.063f, h.r->gripOut());  // contact - 3 mm squeeze, not a full stall
  h.cmd.grip_gap = 0.10f;
  h.run(1000);
  TEST_ASSERT_EQUAL_HEX8(0x00, h.state().grip_flags);
  TEST_ASSERT_FLOAT_WITHIN(0.002, 0.10f, h.state().grip_gap);
}

static void test_pan_servo_slew_limit_and_stall() {
  H h;
  float start = (float)h.hal.pan;
  h.armReady();
  // at ARM the pan is commanded to where it is (no snap)
  TEST_ASSERT_FLOAT_WITHIN(0.02, start, h.r->panCmd());
  h.cmd.joint_mask = J_PAN;
  h.cmd.pan_pos = -1.0f;
  h.run(300);
  float moved = start - h.r->panCmd();
  TEST_ASSERT_TRUE(moved < 1.57f * 0.3f + 0.01f);  // slew limited
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.02, -1.0f, h.state().pan_pos);
  h.cmd.pan_pos = 3.0f;  // beyond +-130 deg
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(0.03, P::PAN_LIMIT, h.state().pan_pos);
  // stall: obstacle at 1.0 rad, command -1.5
  h.hal.pan_obstacle = 1.0;
  h.cmd.pan_pos = -1.5f;
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 1.0f, h.r->panCmd());  // target dropped to the measured angle
  TEST_ASSERT_BITS_HIGH(J_PAN, h.state().homed_mask);
}

static void test_tilt_interlock_freezes_raise() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.30f;
  h.cmd.arm_pos = 0.15f;  // outside travel pose
  h.run(5000);              // 50 mm/s arm (actuators R-A2)
  h.hal.pitch_deg = 6.0;
  h.run(100);
  float z0 = h.state().lift_pos;
  h.cmd.lift_pos = 0.5f;  // raise: refused while tilted
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, z0, h.state().lift_pos);
  h.cmd.arm_pos = 0.0f;  // retract: allowed
  h.run(5000);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, h.state().arm_pos);
}

// close-out 2026-11-22: spec.SAFETY_INTERLOCKS - raised lift caps the base at 0.20 m/s; lift up AND arm out -> no base motion
static void test_closeout_drive_interlocks() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.30f;
  h.cmd.arm_pos = 0.0f;
  h.cmd.wheel_l = h.cmd.wheel_r = 6.0f;  // ~0.27 m/s, inside the travel pose
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(0.3, 6.0, h.hal.wheel_w[0]);
  h.cmd.lift_pos = 0.40f;  // raised but still a travel pose: clamp to 0.20 m/s
  h.run(12000);
  TEST_ASSERT_FLOAT_WITHIN(0.3, P::RAISED_CLAMP, h.hal.wheel_w[0]);
  h.cmd.wheel_l = h.cmd.wheel_r = 1.0f;
  h.cmd.lift_pos = 0.50f;
  h.cmd.arm_pos = 0.10f;  // arm up AND out: the base must not move
  h.run(15000);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0, h.hal.wheel_w[1]);
}

static void test_rtc_retention_lift_only_warm_reset() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.40f;
  h.run(10000);
  h.action(OP_DISARM);
  h.run(100);
  h.action(OP_REBOOT, 0xA5);
  TEST_ASSERT_TRUE(h.hal.reboot_requested);
  // warm reset: new Robot on the same (physical) plant; RTC memory survives
  h.hal.reset_reason = RR_SW;
  h.hal.tx.clear();
  int32_t counter = h.hal.stepperPos(ST_LIFT);
  Robot r2(h.hal);
  r2.begin();
  TEST_ASSERT_EQUAL(J_LIFT, r2.homedMask() & (J_LIFT | J_ARM));
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.40f, r2.liftPos());
  TEST_ASSERT_EQUAL(counter, h.hal.stepperPos(ST_LIFT));
  // power-on reset: never trusted
  h.hal.reset_reason = RR_POWERON;
  Robot r3(h.hal);
  r3.begin();
  TEST_ASSERT_EQUAL(0, r3.homedMask() & J_LIFT);
}

static void test_reboot_refused_when_armed() {
  H h;
  h.armReady();
  h.action(OP_REBOOT, 0xA5);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  h.action(OP_DISARM);
  h.action(OP_REBOOT, 0x00);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  TEST_ASSERT_FALSE(h.hal.reboot_requested);
}

static void test_sensor_health_and_tof_frames() {
  H h;
  h.configAll();
  h.stream = true;
  h.run(1000);
  pkt_state_t s = h.state();
  TEST_ASSERT_BITS_HIGH(H_IMU_OK | H_CLIFF_OK | H_HEARTBEAT_OK, s.health);
  TEST_ASSERT_BITS_LOW(H_OVERRIDE_NUT, s.health);
  TEST_ASSERT_EQUAL(300, s.ladder_b_mV);  // legacy elbow module: elbow stowed (rev C8: no nut switch)
  TEST_ASSERT_BITS_HIGH(SW_ELBOW_STOWED, s.switch_bits);
  TEST_ASSERT_BITS_LOW(SW_NUT_SEATED, s.switch_bits);
  TEST_ASSERT_BITS_LOW(1u << F_NUT_SEPARATED, s.fault_bits);
  h.hal.imu_enabled = false;
  h.run(100);
  TEST_ASSERT_BITS_LOW(H_IMU_OK, h.state().health);
  TEST_ASSERT_BITS_HIGH(1u << F_IMU_STALE, h.state().fault_bits);
}

static void test_garbage_on_link_counts_errors_only() {
  H h;
  h.configAll();
  for (int i = 0; i < 1000; ++i) h.hal.rx.push_back((uint8_t)(i * 37 + 11));
  h.hal.rx.push_back(0);
  h.run(50);
  TEST_ASSERT_TRUE(h.state().rx_crc_err >= 1);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

// ---- revision after the fw guide review ----
static void test_estop_while_lift_moving_unhomes_lift() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.60f;
  h.run(1000);
  TEST_ASSERT_TRUE(h.hal.st[ST_LIFT].active);
  h.hal.vsw_bus_mV = 0;
  h.run(5);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL(0, h.r->homedMask() & (J_LIFT | J_ARM));  // stopped dead from 48 mm/s: a step may have slipped
}

static void test_estop_lift_stopped_recently_unhomes_long_ago_keeps() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.31f;
  h.run(3000);  // arrives, then stationary for > 300 ms
  TEST_ASSERT_FALSE(h.hal.st[ST_LIFT].active);
  h.hal.vsw_bus_mV = 0;
  h.run(5);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL(J_LIFT, h.r->homedMask() & (J_LIFT | J_ARM));  // rev C8: the lift driver keeps VM (BUS_AO)
}

// Elec rev C8: the lift driver is on the always-on bus. A stationary lift stays powered (holding) and homed through an
// e-stop of any length, the lift driver keeps answering (no welded-relay report), the stage driver goes silent. A REAL
// power loss (J1 out / F3 blown: the lift driver stops answering) un-homes it, also across a warm reset.
static void liftTo(H& h, float z);
static void test_estop_keeps_lift_homed_power_loss_unhomes() {
  H h;
  h.armReady();
  h.homeAll();
  liftTo(h, 0.60f);
  h.run(5000);  // stationary for seconds
  TEST_ASSERT_FALSE(h.hal.st[ST_LIFT].active);
  h.hal.vsw_bus_mV = 0;  // e-stop held for 5 s
  h.run(5000);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL(J_LIFT, h.r->homedMask() & (J_LIFT | J_ARM));
  TEST_ASSERT_EQUAL(tmc::S_OK, h.r->tmc().state(0));   // lift driver: still configured, polled, holding
  TEST_ASSERT_EQUAL(tmc::S_OFF, h.r->tmc().state(1));  // stage driver: no VM
  TEST_ASSERT_TRUE(h.hal.tmc[0].powered);
  TEST_ASSERT_FALSE(h.r->tmc().weld());                // only the stage driver is probed for a welded relay
  TEST_ASSERT_BITS_LOW(1u << F_DRIVER, h.r->faultBits());
  TEST_ASSERT_EQUAL(1, h.r->tmc().configCount(0));     // never re-configured: it never lost VM
  h.hal.vsw_bus_mV = 13000;
  h.run(80);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_FLOAT_WITHIN(0.0006, 0.60f, h.r->liftPos());  // no re-home needed
  h.cmd.joint_mask = J_LIFT;
  h.cmd.lift_pos = 0.62f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.0006, 0.62f, h.r->liftPos());
  // power loss: battery unplugged (the relay drops too, the ESP32 stays on USB)
  h.run(500);
  h.hal.bat_connected = false;
  h.hal.vsw_bus_mV = 0;
  h.run(1000);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL(0, h.r->homedMask() & J_LIFT);
  TEST_ASSERT_EQUAL(tmc::S_OFF, h.r->tmc().state(0));
  // warm reset during the outage: the RTC record says un-homed
  h.hal.reset_reason = RR_SW;
  Robot r2(h.hal);
  r2.begin();
  TEST_ASSERT_EQUAL(0, r2.homedMask() & J_LIFT);
  // power back: both drivers re-configure, ARM, HOME restores the lift
  h.hal.bat_connected = true;
  h.hal.vsw_bus_mV = 13000;
  h.run(100);
  TEST_ASSERT_TRUE(h.r->tmc().ready());
  TEST_ASSERT_EQUAL(2, h.r->tmc().configCount(0));
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.cmd.joint_mask = 0;
  h.run(50);
  h.action(OP_HOME, 0);
  for (int i = 0; i < 120 && h.r->mode() == MODE_HOMING; ++i) h.run(500);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_EQUAL(J_LIFT | J_ARM, h.r->homedMask() & (J_LIFT | J_ARM));
}

static void test_estop_sense_fast_path() {
  H h;
  h.hal.estop_sense = 0;  // fitted, running
  h.armReady();
  // VSW dip of 5 ms: with the digital sense fitted, VSW needs 10 samples
  h.hal.vsw_bus_mV = 9000;
  h.run(5);
  h.hal.vsw_bus_mV = 13000;
  h.run(5);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  // the EN net goes high: e-stop within 2 ms with VSW still up
  h.hal.estop_sense = 1;
  h.run(2);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  h.run(50);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());  // VSW is fine but the sense still says e-stopped
  h.hal.estop_sense = 0;
  h.run(30);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

static void test_gripper_holds_through_fault_and_disarm() {
  H h;
  h.armReady();
  h.cmd.joint_mask = J_GRIP;
  h.cmd.grip_gap = 0.10f;
  h.run(1500);
  h.hal.grip_object = 0.066;
  h.cmd.grip_gap = 0.0f;
  h.run(1500);
  TEST_ASSERT_EQUAL_HEX8(0x03, h.r->gripFlags());
  float hold_us = h.hal.servo_us[SV_GRIP];
  TEST_ASSERT_TRUE(hold_us > 0);
  // the base never moves with an item in the gripper (actuators R-E5)
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(1000);
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(0));
  TEST_ASSERT_TRUE(h.r->driveBlocked());
  // a latching fault (broken ladder wire) -> FAULT: the jar must stay in the gripper
  h.hal.ladder_override = true;
  h.hal.ladder_override_mV = 3000;
  h.run(150);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_EQUAL_FLOAT(hold_us, h.hal.servo_us[SV_GRIP]);
  TEST_ASSERT_EQUAL_FLOAT(0, h.hal.servo_us[SV_PAN]);
  TEST_ASSERT_EQUAL_HEX8(0x03, h.state().grip_flags);
  h.hal.ladder_override = false;
  h.run(10);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  TEST_ASSERT_EQUAL_FLOAT(hold_us, h.hal.servo_us[SV_GRIP]);
  // re-ARM while the bridge still streams the old closing CMD: still holding, same hold point
  h.cmd.flags = 0;
  h.cmd.wheel_l = h.cmd.wheel_r = 0;
  h.run(100);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.run(500);
  TEST_ASSERT_EQUAL_HEX8(0x03, h.r->gripFlags());
  TEST_ASSERT_FLOAT_WITHIN(0.0015, 0.063f, h.r->gripOut());
  // explicit open (after the gate has seen mask clear once) releases
  h.cmd.joint_mask = 0;
  h.run(100);
  h.cmd.joint_mask = J_GRIP;
  h.cmd.grip_gap = 0.10f;
  h.run(1000);
  TEST_ASSERT_EQUAL_HEX8(0x00, h.r->gripFlags());
  TEST_ASSERT_FLOAT_WITHIN(0.002, 0.10f, h.state().grip_gap);
  // close again, then plain DISARM keeps the hold, ESTOP releases (servo power is cut anyway)
  h.cmd.grip_gap = 0.0f;
  h.run(1500);
  TEST_ASSERT_EQUAL_HEX8(0x03, h.r->gripFlags());
  h.action(OP_DISARM);
  TEST_ASSERT_TRUE(h.hal.servo_us[SV_GRIP] > 0);
  h.hal.vsw_bus_mV = 0;
  h.run(5);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL_FLOAT(0, h.hal.servo_us[SV_GRIP]);
  TEST_ASSERT_EQUAL_HEX8(0x00, h.r->gripFlags());
}

static void test_arm_gate_ignores_stale_targets() {
  H h;
  h.armReady();
  h.homeAll();
  h.action(OP_DISARM);
  float pan0 = h.state().pan_pos;
  // the bridge keeps streaming targets while disarmed
  h.cmd.joint_mask = J_LIFT | J_ARM | J_PAN;
  h.cmd.lift_pos = 0.60f;
  h.cmd.arm_pos = 0.20f;
  h.cmd.pan_pos = -1.0f;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(200);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.run(1000);
  TEST_ASSERT_FALSE(h.hal.st[ST_LIFT].active || h.hal.st[ST_ARM].active);
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.300f, h.r->liftPos());
  TEST_ASSERT_FLOAT_WITHIN(0.0002, 0.000f, h.r->armPos());
  TEST_ASSERT_FLOAT_WITHIN(0.02, pan0, h.r->panCmd());
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(0));
  TEST_ASSERT_EQUAL(J_LIFT | J_ARM | J_PAN, h.r->armGate());  // grip bit was clear in the stale CMD: not gated
  TEST_ASSERT_TRUE(h.r->driveGate());
  // a target within 5 mm of where the lift is counts as fresh for that joint only
  h.cmd.lift_pos = 0.303f;
  h.run(100);
  TEST_ASSERT_EQUAL(J_ARM | J_PAN, h.r->armGate());
  // one CMD with mask and DRIVE_ENABLE clear opens the gate; then targets are tracked
  h.cmd.joint_mask = 0;
  h.cmd.flags = 0;
  h.run(40);
  TEST_ASSERT_EQUAL(0, h.r->armGate());
  TEST_ASSERT_FALSE(h.r->driveGate());
  h.cmd.joint_mask = J_ARM;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.run(2000);
  TEST_ASSERT_TRUE(h.r->armPos() > 0.05f);
  TEST_ASSERT_TRUE(h.r->wheelRef(0) > 1.0f);
}

static void test_heartbeat_loss_uses_stop_decel() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 8.0f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 8.0, h.r->wheelRef(0));
  h.stream = false;
  h.run(250 + 220);  // timeout + 8 rad/s at 40 rad/s^2 (the comfort ramp would need 670 ms)
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(0));
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(1));
  // a commanded stop (DRIVE_ENABLE clear) still uses the comfort ramp
  h.stream = true;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 8.0, h.r->wheelRef(0));
  h.cmd.flags = 0;
  h.run(250);
  TEST_ASSERT_TRUE(h.r->wheelRef(0) > 3.0f);
}

static void test_encoder_glitch_is_absorbed() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(1500);
  h.hal.enc_glitch_once[SIDE_L] = 16384;  // PCNT limit event inside the read
  h.run(20);
  pkt_state_t s = h.state();
  int32_t truth = (int32_t)lround(h.hal.wheel_enc_f[SIDE_L]) * P::ENC_L_SIGN * P::ENC_L_SIGN;
  TEST_ASSERT_INT_WITHIN(100, truth, s.enc_l);
  TEST_ASSERT_EQUAL(2, h.r->encGlitches());  // the jump and its return
  TEST_ASSERT_FLOAT_WITHIN(0.3, 2.0, h.hal.wheel_w[0]);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
}

// ===================================================================================== PROTO 1.2: elbow + ladder B
static void liftTo(H& h, float z) {
  h.cmd.joint_mask |= J_LIFT;
  h.cmd.lift_pos = z;
  for (int i = 0; i < 200 && fabsf(h.r->liftPos() - z) > 0.0005f; ++i) h.run(200);
  h.run(50);
  TEST_ASSERT_FLOAT_WITHIN(0.0006, z, h.r->liftPos());
}

// Flip out and back: ramp limits (<= 150 deg/s at the forearm), every other axis waits, base only when stowed.
static void test_elbow_flip_ramp_and_interlocks() {
  H h;
  h.armReady();
  h.homeAll();
  TEST_ASSERT_TRUE(h.r->elbowKnown());
  TEST_ASSERT_FLOAT_WITHIN(1e-4, P::ELBOW_MAX, h.r->elbowCmd());
  TEST_ASSERT_BITS_HIGH(J_ELBOW, h.state().homed_mask);
  liftTo(h, 0.50f);
  h.cmd.joint_mask = J_LIFT | J_ELBOW;
  h.cmd.elbow_pos = 0.0f;
  h.run(200);
  TEST_ASSERT_TRUE(h.r->elbowMoving());
  TEST_ASSERT_BITS_HIGH(J_ELBOW, h.state().moving_mask);
  // while it flips: lift, pan and the base wait
  h.cmd.lift_pos = 0.55f;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(300);
  TEST_ASSERT_FALSE(h.hal.st[ST_LIFT].active);
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(0));
  h.cmd.flags = 0;
  h.cmd.wheel_l = h.cmd.wheel_r = 0;
  h.cmd.lift_pos = 0.50f;
  // pi at 2.618 rad/s + 10 rad/s^2 ramps = 1.46 s, + 0.3 s settle. Forearm speed over 50 ms windows (the servo makes
  // each 5 ms command step at its own speed; the average is what the ramp bounds).
  double prev = h.hal.elbow, vmax = 0, amax = 0, vprev = 0;
  for (int i = 0; i < 32; ++i) {
    h.run(50);
    double v = fabs(h.hal.elbow - prev) / 0.05;
    if (v > vmax) vmax = v;
    if (i > 0 && fabs(v - vprev) / 0.05 > amax) amax = fabs(v - vprev) / 0.05;
    prev = h.hal.elbow;
    vprev = v;
  }
  TEST_ASSERT_FALSE(h.r->elbowMoving());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, h.r->elbowCmd());
  TEST_ASSERT_FLOAT_WITHIN(0.02, 0.0, h.hal.elbow);
  TEST_ASSERT_TRUE(vmax <= P::ELBOW_VMAX * 1.05);
  TEST_ASSERT_TRUE(vmax >= P::ELBOW_VMAX * 0.9);
  TEST_ASSERT_TRUE(amax <= P::ELBOW_ACCEL * 1.6);  // 50 ms differencing of a 10 rad/s^2 ramp
  TEST_ASSERT_FALSE(h.r->elbowStowedSwitch());
  // out: no base motion
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(500);
  TEST_ASSERT_EQUAL_FLOAT(0, h.r->wheelRef(0));
  TEST_ASSERT_TRUE(h.r->driveBlocked());
  // a base command blocks a flip from starting (base not still) -- clear it, then stow
  h.cmd.flags = 0;
  h.cmd.wheel_l = h.cmd.wheel_r = 0;
  h.cmd.elbow_pos = P::ELBOW_MAX;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, P::ELBOW_MAX, h.r->elbowCmd());
  TEST_ASSERT_TRUE(h.r->elbowStowedSwitch());
  TEST_ASSERT_BITS_HIGH(SW_ELBOW_STOWED, h.state().switch_bits);
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(500);
  TEST_ASSERT_TRUE(h.r->wheelRef(0) > 1.0f);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
}

// The elbow does not start below the swing height, with the arm out, or while the base moves.
static void test_elbow_refused_low_lift_arm_out_or_moving() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.joint_mask = J_ELBOW;  // lift at 0.303 < 0.45
  h.cmd.elbow_pos = 0.0f;
  h.run(1000);
  TEST_ASSERT_FALSE(h.r->elbowMoving());
  TEST_ASSERT_FLOAT_WITHIN(1e-4, P::ELBOW_MAX, h.r->elbowCmd());
  h.cmd.elbow_pos = P::ELBOW_MAX;
  liftTo(h, 0.50f);
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.arm_pos = 0.10f;  // arm out
  h.run(3500);
  h.cmd.joint_mask = J_LIFT | J_ARM | J_ELBOW;
  h.cmd.elbow_pos = 0.0f;
  h.run(1000);
  TEST_ASSERT_FALSE(h.r->elbowMoving());
  TEST_ASSERT_FLOAT_WITHIN(1e-4, P::ELBOW_MAX, h.r->elbowCmd());
  h.cmd.arm_pos = 0.0f;  // retract: now it may flip
  h.run(5000);
  TEST_ASSERT_TRUE(h.r->elbowCmd() < 0.01f);
}

// Sheared fuse: the servo reaches its stow but the forearm does not -> ELBOW fault (latched) until re-pinned.
static void test_elbow_fuse_open_faults_until_stowed() {
  H h;
  h.armReady();
  h.homeAll();
  liftTo(h, 0.50f);
  h.cmd.joint_mask = J_LIFT | J_ELBOW;
  h.cmd.elbow_pos = 0.0f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.02, 0.0, h.hal.elbow);
  h.hal.elbow_fuse_open = true;  // forearm left at 0 deg
  h.cmd.elbow_pos = P::ELBOW_MAX;
  h.run(2400);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.run(300);  // 2.5 s after the stow started
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_BITS_HIGH(1u << F_ELBOW, h.r->faultBits());
  TEST_ASSERT_TRUE(h.faultEdge(F_ELBOW, 1));
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  h.hal.elbow_fuse_open = false;  // re-pinned with the forearm at the stow
  h.hal.elbow = 3.14159;
  h.run(100);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

// Unknown elbow (boot / after an e-stop) with the stow switch open: ARM refused; swing it home by hand, then ARM.
static void test_arm_refused_while_elbow_unknown_and_not_stowed() {
  H h;
  h.hal.elbow = h.hal.elbow_servo = 1.0;
  h.configAll();
  h.stream = true;
  h.run(100);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_EQUAL(ARMR_ELBOW, h.ack().detail);
  TEST_ASSERT_TRUE(isnan(h.state().elbow_pos));
  TEST_ASSERT_EQUAL_FLOAT(0, h.hal.servo_us[SV_ELBOW]);
  h.hal.elbow = h.hal.elbow_servo = 3.14159;
  h.run(100);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_FLOAT_WITHIN(1, CFG_SPEC[K_ELBOW_US_180].def, h.hal.servo_us[SV_ELBOW]);
  // the elbow pulse survives DISARM (angle stays known), an e-stop drops it
  h.action(OP_DISARM);
  TEST_ASSERT_TRUE(h.hal.servo_us[SV_ELBOW] > 0);
  h.hal.vsw_bus_mV = 0;
  h.run(20);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_EQUAL_FLOAT(0, h.hal.servo_us[SV_ELBOW]);
  TEST_ASSERT_FALSE(h.r->elbowKnown());
}

// Elec rev C8: no lift nut-separation switch. Lowering is never refused for it, F_NUT_SEPARATED never appears,
// ACTION OVERRIDE is gone (ACK_BAD_ARG).
static void test_no_nut_switch_lowering_free_override_gone() {
  H h;
  h.armReady();
  h.homeAll();
  liftTo(h, 0.60f);
  liftTo(h, 0.40f);
  h.action(OP_OVERRIDE, OVERRIDE_NUT_SEATED);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  h.run(50);
  TEST_ASSERT_BITS_LOW(1u << F_NUT_SEPARATED, h.state().fault_bits);
  TEST_ASSERT_BITS_LOW(H_OVERRIDE_NUT, h.state().health);
  TEST_ASSERT_BITS_LOW(SW_NUT_SEATED, h.state().switch_bits);
  TEST_ASSERT_FALSE(h.faultEdge(F_NUT_SEPARATED, 1));
}

// ELBOW_STOWED bounce on a sill (review): 150 ms open blips while stowed and driving never fault or block the base;
// a real opening (>= 200 ms) still latches F_ELBOW.
static void test_elbow_stowed_bounce_does_not_fault() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 2.0f;
  h.run(500);
  TEST_ASSERT_TRUE(h.r->wheelRef(0) > 1.0f);
  for (int i = 0; i < 5; ++i) {
    h.hal.elbow_fuse_open = true;  // decouple the forearm from the servo model for the blip
    h.hal.elbow = 2.9;              // lever off the cam
    h.run(150);
    h.hal.elbow = 3.14159;
    h.hal.elbow_fuse_open = false;
    h.run(100);
    TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
    TEST_ASSERT_TRUE(h.r->wheelRef(0) > 1.0f);
  }
  TEST_ASSERT_BITS_LOW(1u << F_ELBOW, h.r->faultBits());
  h.hal.elbow_fuse_open = true;
  h.hal.elbow = 2.9;
  h.run(250);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_TRUE(h.faultEdge(F_ELBOW, 1));  // set (data 2 = stow lost while stowed)
}

// Ladder B (legacy elbow module) out of range (broken wire) latches LADDER_FAULT and reads not stowed (fail-safe).
static void test_ladder_b_fault_is_fail_safe() {
  H h;
  h.armReady();
  h.hal.ladder_b_override = true;
  h.hal.ladder_b_override_mV = 3200;
  h.run(120);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  h.run(100);  // 200 ms opening debounce on ELBOW_STOWED
  TEST_ASSERT_FALSE(h.r->elbowStowedSwitch());
  TEST_ASSERT_BITS_HIGH(SW_LADDER_B_BAD, h.state().switch_bits);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
}

// Brake rule R-D6: a hard stop ramps w_ref to 0, then the bridge COASTS while the wheel still turns > 0.10 m/s.
static void test_no_brake_above_0p10_m_s() {
  H h;
  h.armReady();
  h.homeAll();
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 8.0f;
  h.run(2000);
  h.hal.wheel_tau = 0.6;  // a heavy, free-wheeling base
  h.stream = false;       // heartbeat loss -> hard stop
  bool saw_coast = false, braked_fast = false;
  for (int i = 0; i < 900; ++i) {
    h.run(1);
    if (h.r->wheelRef(0) == 0.0f) {
      double v = fabs(h.hal.wheel_w[0]) * P::WHEEL_R;
      if (!h.hal.wheel_en[0] && v > 0.10) saw_coast = true;
      if (h.hal.wheel_en[0] && h.hal.wheel_duty_hw[0] == 0 && v > 0.105) braked_fast = true;
    }
  }
  TEST_ASSERT_TRUE(saw_coast);
  TEST_ASSERT_FALSE(braked_fast);
}

// Elevator CR-E6: the BNO085 mount offset is zeroed at ARM; a real tilt beyond 2 deg still freezes.
static void test_tilt_baseline_zeroed_at_arm() {
  H h;
  h.hal.pitch_deg = 3.0;  // mount offset
  h.armReady();
  TEST_ASSERT_FLOAT_WITHIN(0.02, 3.0, h.r->tiltBaselinePitch());
  h.homeAll();
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.30f;
  h.cmd.arm_pos = 0.15f;
  h.run(5000);
  h.cmd.lift_pos = 0.40f;
  h.run(1000);
  TEST_ASSERT_TRUE(h.hal.st[ST_LIFT].active || h.r->liftPos() > 0.31f);  // 3 deg absolute = 0 relative: no freeze
  h.hal.pitch_deg = 5.5;  // 2.5 deg relative: freeze (decelerated stop, <= 0.32 s at the lift accel)
  h.run(500);
  float z0 = h.r->liftPos();
  h.cmd.lift_pos = 0.60f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.0006, z0, h.r->liftPos());
  // a slope at ARM (> 4 deg) is never zeroed away
  H h2;
  h2.hal.pitch_deg = 6.0;
  h2.armReady();
  TEST_ASSERT_EQUAL_FLOAT(0, h2.r->tiltBaselinePitch());
}

// =====================================================================================================================
// SO-100 module (PROTO 1.3, CONFIG 26 = EE_SO100, the default): FW1 + FW2
// =====================================================================================================================
static void so100Ready(H& h) {
  h.ee = EE_SO100;
  h.hal.so100_seated = 1;
  h.armReady();
  TEST_ASSERT_TRUE(h.r->so100());
  h.cmd.flags = CMDF_TCP_CLEAR;  // rev C8: the bridge sets it while the so100 driver reports the arm seated (encoders)
}

static void test_so100_default_outputs_and_state() {
  H h;
  TEST_ASSERT_TRUE(h.r->so100());  // default module before CONFIG 26
  // config_ok without the gripper keys 15-18, but with key 26
  for (uint16_t k = 1; k <= 14; ++k) h.config(k, CFG_SPEC[k].def);
  h.config(19, CFG_SPEC[19].def);
  h.run(5);
  TEST_ASSERT_FALSE(h.r->configOk());
  h.config(K_END_EFFECTOR, EE_SO100);
  h.run(5);
  TEST_ASSERT_TRUE(h.r->configOk());
  h.hal.so100_seated = 1;
  h.cmd = {};
  h.stream = true;
  h.run(100);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.run(40);
  h.cmd.joint_mask = J_GRIP | J_ELBOW | J_PAN;
  h.cmd.grip_gap = 0.02f;
  h.cmd.elbow_pos = 0.0f;
  h.cmd.pan_pos = 0.3f;
  h.run(2000);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, h.hal.servo_us[SV_GRIP]);   // GPIO13 never pulses
  TEST_ASSERT_EQUAL_FLOAT(0.0f, h.hal.servo_us[SV_ELBOW]);  // GPIO19 never pulses
  TEST_ASSERT_TRUE(h.hal.servo_us[SV_PAN] > 0);             // the head pan servo is unchanged
  pkt_state_t s = h.state();
  TEST_ASSERT_TRUE(s.grip_gap != s.grip_gap);    // NaN
  TEST_ASSERT_TRUE(s.elbow_pos != s.elbow_pos);  // NaN
  TEST_ASSERT_EQUAL(0, s.grip_flags);
  TEST_ASSERT_EQUAL(0, s.grip_fb_mV);
  TEST_ASSERT_EQUAL(0, s.homed_mask & (J_GRIP | J_ELBOW));
  TEST_ASSERT_EQUAL(0, s.moving_mask & (J_GRIP | J_ELBOW));
  TEST_ASSERT_BITS_LOW(SW_SO100_STOWED | SW_NUT_SEATED | SW_LADDER_B_BAD, s.switch_bits);  // rev C8: no ladder B
  TEST_ASSERT_EQUAL(0, s.ladder_b_mV);
  TEST_ASSERT_EQUAL(0, s.fault_bits & (1u << F_SOFT_LIMIT));
}

// Elec rev C8: no SO100_STOWED switch. ARM and HOME do not ask for it (the mission checks "seated" from the so100
// joint encoders before it homes the stage); an unseated arm never faults the firmware.
static void test_so100_arm_and_home_need_no_switch() {
  H h;
  h.ee = EE_SO100;
  h.hal.so100_seated = 0;
  h.configAll();
  h.stream = true;
  h.run(300);
  TEST_ASSERT_EQUAL(0, h.state().switch_bits & SW_SO100_STOWED);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.run(400);
  TEST_ASSERT_EQUAL(0, h.r->faultBits() & (1u << F_ELBOW));
  h.homeAll();
}

static void test_so100_lift_only_at_r_le_150() {
  H h;
  so100Ready(h);
  h.homeAll();
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.30f;
  h.cmd.arm_pos = 0.30f;
  h.run(9000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.30f, h.r->armPos());
  // stage at r 300: the lift may not move (either way)
  float z0 = h.r->liftPos();
  h.cmd.lift_pos = 0.40f;
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, z0, h.r->liftPos());
  TEST_ASSERT_BITS_HIGH(1, h.r->liftBlockWhy());
  // retract to r 100: the lift starts once the stage is inside r 150 and heading inward
  h.cmd.arm_pos = 0.10f;
  h.run(15000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.10f, h.r->armPos());
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.40f, h.r->liftPos());
  TEST_ASSERT_EQUAL(0, h.r->liftBlockWhy());
  // lift + stage out together: the stage waits at r <= 150 until the lift has arrived
  h.cmd.lift_pos = 0.50f;
  h.cmd.arm_pos = 0.339f;
  float rmax_while_lifting = 0;
  for (int i = 0; i < 200; ++i) {
    h.run(100);
    if (h.hal.stepperRunning(ST_LIFT) && h.r->armPos() > rmax_while_lifting) rmax_while_lifting = h.r->armPos();
  }
  TEST_ASSERT_TRUE(rmax_while_lifting > 0.14f);  // it did move out to the r 150 line meanwhile
  TEST_ASSERT_TRUE(rmax_while_lifting <= P::SO100_LIFT_R_MAX + 1e-4f);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.50f, h.r->liftPos());
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.339f, h.r->armPos());
  // stage moving out past r 150: a new lift request waits (stage first), and the lift holds at r 339
  h.cmd.lift_pos = 0.45f;
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.50f, h.r->liftPos());
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
}

// R9 (rev C8): an upward lift move needs CMD flag TCP_CLEAR (the bridge sets it while the so100 driver reports the arm
// seated); lowering never needs it; the flag dropped mid-move stops the lift short.
static void test_so100_r9_upward_needs_tcp_clear() {
  H h;
  so100Ready(h);
  h.homeAll();
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.30f;
  h.cmd.arm_pos = 0.10f;
  h.run(4000);
  h.cmd.flags = 0;  // arm unseated (could be reaching into a bay)
  h.run(400);
  h.cmd.lift_pos = 0.40f;
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.30f, h.r->liftPos());
  TEST_ASSERT_EQUAL(2, h.r->liftBlockWhy());
  h.cmd.flags = CMDF_TCP_CLEAR;  // bridge: arm seated again
  h.run(10000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.40f, h.r->liftPos());
  h.cmd.flags = 0;
  h.cmd.lift_pos = 0.45f;
  h.run(3000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.40f, h.r->liftPos());
  h.cmd.lift_pos = 0.35f;  // lowering is not an upward crash: allowed
  h.run(6000);
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.35f, h.r->liftPos());
  // flag dropped mid-move: the lift stops short
  h.cmd.flags = CMDF_TCP_CLEAR;
  h.run(300);
  h.cmd.lift_pos = 0.45f;
  h.run(300 + (int)(0.030f / P::LIFT_VMAX_DEFAULT * 1000.0f));  // ~30-40 mm into the 100 mm move at any lift screw
  h.cmd.flags = 0;
  h.run(2000);
  float z = h.r->liftPos();
  TEST_ASSERT_TRUE(z > 0.355f && z < 0.43f);
  TEST_ASSERT_FALSE(h.hal.stepperRunning(ST_LIFT));
}

// Rev C8: the firmware no longer gates the base on a stowed switch (the bridge does, from the so100 driver's
// encoder-based `seated`): with the SO-100 module the wheels follow CMD; no F_ELBOW ever.
static void test_so100_base_not_gated_by_firmware() {
  H h;
  so100Ready(h);
  h.homeAll();
  h.hal.so100_seated = 0;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 4.0f;
  h.run(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.3, 4.0, h.hal.wheel_w[0]);
  TEST_ASSERT_FALSE(h.r->driveBlocked());
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_BITS_LOW(1u << F_ELBOW, h.r->faultBits());
}

static void test_so100_lift_home_homes_stage_first() {
  H h;
  so100Ready(h);
  h.homeAll();
  h.cmd.joint_mask = J_ARM;
  h.cmd.arm_pos = 0.30f;
  h.run(9000);
  h.cmd.joint_mask = 0;
  h.run(40);
  h.action(OP_HOME, J_LIFT);
  TEST_ASSERT_EQUAL(MODE_HOMING, h.r->mode());
  float rmax_while_lift = 0;
  for (int i = 0; i < 240 && h.r->mode() == MODE_HOMING; ++i) {
    h.run(250);
    if (h.hal.stepperRunning(ST_LIFT) && h.r->armPos() > rmax_while_lift) rmax_while_lift = h.r->armPos();
  }
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_EQUAL(J_LIFT | J_ARM, h.r->homedMask() & (J_LIFT | J_ARM));
  TEST_ASSERT_FLOAT_WITHIN(0.0005, 0.0f, h.r->armPos());
  TEST_ASSERT_TRUE(rmax_while_lift <= P::SO100_LIFT_R_MAX);
}

static void test_end_effector_switch_rules() {
  H h;
  h.config(K_END_EFFECTOR, 0.5f);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  h.config(K_END_EFFECTOR, 2.0f);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_BAD_ARG, h.ack().result);
  int hello0 = h.count(PKT_HELLO);
  h.config(K_END_EFFECTOR, EE_ELBOW);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_FALSE(h.r->so100());
  TEST_ASSERT_TRUE(h.count(PKT_HELLO) > hello0);  // a change re-sends HELLO with the module's features
  pkt_hello_t he;
  memcpy(&he, h.last(PKT_HELLO)->p.data(), sizeof(he));
  TEST_ASSERT_EQUAL_HEX8(FEAT_ELBOW | FEAT_GRIP_FB | FEAT_PAN_SERVO, he.features);
  // elbow module: config_ok needs the gripper keys 15-18 again
  for (uint16_t k = 1; k <= 14; ++k) h.config(k, CFG_SPEC[k].def);
  h.config(19, CFG_SPEC[19].def);
  h.run(5);
  TEST_ASSERT_FALSE(h.r->configOk());
  for (uint16_t k = 15; k <= 18; ++k) h.config(k, CFG_SPEC[k].def);
  h.run(5);
  TEST_ASSERT_TRUE(h.r->configOk());
  // never while ARMED
  h.stream = true;
  h.run(100);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  h.config(K_END_EFFECTOR, EE_SO100);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_FALSE(h.r->so100());
  h.config(K_END_EFFECTOR, EE_ELBOW);  // same value: fine
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  h.action(OP_DISARM);
  h.config(K_END_EFFECTOR, EE_SO100);
  h.run(2);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_TRUE(h.r->so100());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, h.hal.servo_us[SV_ELBOW]);  // the elbow pulse kept through DISARMED is cut
  TEST_ASSERT_EQUAL_FLOAT(0.0f, h.hal.servo_us[SV_GRIP]);
}

// Physical module check: CONFIG 26 must agree with the module on the carrier (SER0044 gripper feedback on GPIO36).
static void test_module_check_refuses_wrong_setting() {
  {  // SO-100 bolted on, bridge says elbow: the dangerous case (FW2 / R9 would be off)
    H h;
    h.ee = EE_ELBOW;
    h.hal.so100_seated = 1;
    h.configAll();
    h.stream = true;
    h.run(100);
    TEST_ASSERT_TRUE(h.r->configOk());
    TEST_ASSERT_TRUE(h.state().grip_fb_mV < P::GRIP_FB_PRESENT_MV);
    h.action(OP_ARM);
    TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
    TEST_ASSERT_EQUAL(ARMR_MODULE, h.ack().detail);
    TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
    h.config(K_END_EFFECTOR, EE_SO100);  // fix the setting: ARM
    h.run(5);
    h.action(OP_ARM);
    TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  }
  {  // elbow module bolted on, bridge says so100: refused too (one switch must match the hardware)
    H h;
    h.ee = EE_SO100;
    h.hal.so100_seated = -1;
    h.configAll();
    h.stream = true;
    h.run(100);
    TEST_ASSERT_TRUE(h.state().grip_fb_mV >= P::GRIP_FB_PRESENT_MV);  // raw feedback reported in SO-100 mode too
    h.action(OP_ARM);
    TEST_ASSERT_EQUAL(ARMR_MODULE, h.ack().detail);
    h.config(K_END_EFFECTOR, EE_ELBOW);
    for (uint16_t k = 15; k <= 18; ++k) h.config(k, CFG_SPEC[k].def);
    h.run(100);  // rev C8: ladder B is read only in elbow mode: the 50 ms ELBOW_STOWED closing debounce starts now
    h.action(OP_ARM);
    TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  }
}


// ---- elec rev C7: TMC2209 over UART ----
static void test_driver_verify_gates_arm_and_faults_when_armed() {
  H h;
  h.hal.tmc[1].present = false;  // arm driver not answering
  h.configAll();
  h.stream = true;
  h.run(300);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_EQUAL(ARMR_DRIVER, h.ack().detail);
  TEST_ASSERT_BITS_HIGH(1u << F_DRIVER, h.r->faultBits());  // shown, not latched
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
  h.hal.tmc[1].present = true;  // carrier re-seated: the 2 s retry configures it, no reboot
  h.run(2500);
  TEST_ASSERT_TRUE(h.r->tmc().ready());
  TEST_ASSERT_BITS_LOW(1u << F_DRIVER, h.r->faultBits());
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  // over-temperature on the lift driver while ARMED: latching F_DRIVER -> FAULT, steppers stop
  h.hal.tmc[0].drv_status = tmc::DS_OT;
  h.run(300);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_TRUE(h.faultEdge(F_DRIVER, 1));
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);  // cause still present
  h.hal.tmc[0].drv_status = 0;  // cooled down: the retry re-configures, then the fault clears
  h.run(2500);
  h.action(OP_CLEAR_FAULT);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(MODE_DISARMED, h.r->mode());
}

static void test_driver_reset_while_armed_faults() {
  H h;
  h.armReady();
  h.hal.tmc[0].reset();  // VM dip on the lift driver: back at power-on defaults (wrong current, wrong microsteps)
  h.run(200);
  TEST_ASSERT_EQUAL(MODE_FAULT, h.r->mode());
  TEST_ASSERT_TRUE(h.faultEdge(F_DRIVER, 1));
  TEST_ASSERT_TRUE(h.r->tmc().ready());  // already re-written and verified
}

static void test_bench_base_arm_drives_wheels_alone() {
  // BUILD_GUIDE step 6: wheels before the mast. Arm driver dead, SO-100 absent: normal ARM refused (driver),
  // `arm base` drives the wheels, never moves a stepper, refuses HOME, and the dead driver does not latch FAULT.
  H h;
  h.ee = EE_SO100;
  h.hal.so100_seated = 0;
  h.hal.tmc[1].present = false;
  h.configAll();
  h.stream = true;
  h.run(300);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  h.action(OP_ARM, ARM_BASE_BENCH);
  TEST_ASSERT_EQUAL(ACK_OK, h.ack().result);
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  TEST_ASSERT_TRUE(h.r->baseOnly());
  h.run(40);
  h.action(OP_HOME, 0);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  h.cmd.joint_mask = J_LIFT | J_ARM;
  h.cmd.lift_pos = 0.3f;
  h.cmd.arm_pos = 0.2f;
  h.cmd.flags = CMDF_DRIVE_ENABLE;
  h.cmd.wheel_l = h.cmd.wheel_r = 4.0f;
  h.run(3000);  // includes the arm driver's 2 s retries
  // unhomed stage = not in the travel pose: the normal slow clamp applies (enough for the wheel-on-blocks test)
  TEST_ASSERT_FLOAT_WITHIN(0.01, fminf(4.0f, P::NOT_TRAVEL_CLAMP), h.r->wheelRef(0));
  TEST_ASSERT_TRUE(h.hal.wheel_w[0] > 1.0);
  TEST_ASSERT_FALSE(h.hal.stepperRunning(ST_LIFT));
  TEST_ASSERT_FALSE(h.hal.stepperRunning(ST_ARM));
  TEST_ASSERT_EQUAL(MODE_ARMED, h.r->mode());
  // a normal ARM after DISARM is still gated by the drivers
  h.cmd = {};
  h.action(OP_DISARM);
  h.action(OP_ARM);
  TEST_ASSERT_EQUAL(ACK_REFUSED_STATE, h.ack().result);
  TEST_ASSERT_EQUAL(ARMR_DRIVER, h.ack().detail);
}

static void test_welded_relay_reported() {
  H h;
  h.armReady();
  h.hal.vsw_bus_mV = 0;  // e-stop pressed ...
  h.hal.tmc_vm_welded = true;  // ... but the main contact is welded: the STAGE driver keeps VM (and answers)
  h.run(4500);
  TEST_ASSERT_EQUAL(MODE_ESTOP, h.r->mode());
  TEST_ASSERT_TRUE(h.faultEdge(F_DRIVER, 1));
  TEST_ASSERT_BITS_HIGH(1u << F_DRIVER, h.r->faultBits());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_boot_hello_and_disarmed);
  RUN_TEST(test_arm_needs_config);
  RUN_TEST(test_config_ack_codes);
  RUN_TEST(test_estop_and_recovery);
  RUN_TEST(test_single_noisy_vsw_sample_is_not_an_estop);
  RUN_TEST(test_homing_arm_then_lift_and_positions);
  RUN_TEST(test_homing_starting_on_switch);
  RUN_TEST(test_joint_tracking_and_soft_limits);
  RUN_TEST(test_heartbeat_loss_stops_motion);
  RUN_TEST(test_wheel_speed_and_encoder_sign);
  RUN_TEST(test_slow_outside_travel_pose);
  RUN_TEST(test_cliff_blocks_forward_and_override);
  RUN_TEST(test_drive_stall_latches);
  RUN_TEST(test_unexpected_switch_unhomes_axis_only);
  RUN_TEST(test_homing_timeout_broken_switch);
  RUN_TEST(test_ladder_fault_after_100ms);
  RUN_TEST(test_gripper_contact_and_release);
  RUN_TEST(test_pan_servo_slew_limit_and_stall);
  RUN_TEST(test_tilt_interlock_freezes_raise);
  RUN_TEST(test_rtc_retention_lift_only_warm_reset);
  RUN_TEST(test_reboot_refused_when_armed);
  RUN_TEST(test_sensor_health_and_tof_frames);
  RUN_TEST(test_garbage_on_link_counts_errors_only);
  RUN_TEST(test_estop_while_lift_moving_unhomes_lift);
  RUN_TEST(test_estop_lift_stopped_recently_unhomes_long_ago_keeps);
  RUN_TEST(test_estop_keeps_lift_homed_power_loss_unhomes);
  RUN_TEST(test_estop_sense_fast_path);
  RUN_TEST(test_gripper_holds_through_fault_and_disarm);
  RUN_TEST(test_arm_gate_ignores_stale_targets);
  RUN_TEST(test_heartbeat_loss_uses_stop_decel);
  RUN_TEST(test_encoder_glitch_is_absorbed);
  RUN_TEST(test_closeout_drive_interlocks);
  RUN_TEST(test_elbow_flip_ramp_and_interlocks);
  RUN_TEST(test_elbow_refused_low_lift_arm_out_or_moving);
  RUN_TEST(test_elbow_fuse_open_faults_until_stowed);
  RUN_TEST(test_arm_refused_while_elbow_unknown_and_not_stowed);
  RUN_TEST(test_elbow_stowed_bounce_does_not_fault);
  RUN_TEST(test_no_nut_switch_lowering_free_override_gone);
  RUN_TEST(test_ladder_b_fault_is_fail_safe);
  RUN_TEST(test_no_brake_above_0p10_m_s);
  RUN_TEST(test_tilt_baseline_zeroed_at_arm);
  RUN_TEST(test_so100_default_outputs_and_state);
  RUN_TEST(test_so100_arm_and_home_need_no_switch);
  RUN_TEST(test_so100_lift_only_at_r_le_150);
  RUN_TEST(test_so100_r9_upward_needs_tcp_clear);
  RUN_TEST(test_so100_base_not_gated_by_firmware);
  RUN_TEST(test_so100_lift_home_homes_stage_first);
  RUN_TEST(test_end_effector_switch_rules);
  RUN_TEST(test_module_check_refuses_wrong_setting);
  RUN_TEST(test_driver_verify_gates_arm_and_faults_when_armed);
  RUN_TEST(test_driver_reset_while_armed_faults);
  RUN_TEST(test_welded_relay_reported);
  RUN_TEST(test_bench_base_arm_drives_wheels_alone);
  return UNITY_END();
}

// ESP32-DevKitC V4 (WROOM-32) platform layer: the Hal implementation and the FreeRTOS tasks.
// Pins: elec/pinmap.json rev C8 (no signal on the strapping pins GPIO0 / 2 / 12). Protocol: PROTO 1.3 (include/autocart_protocol.h; sw/CONTRACT.md 1.2 + the 1.3 change request).
// Rev C7: the SO-100 is the only end effector (elbow module dropped): GPIO13 / GPIO19 (were gripper / elbow servo PWM)
// are the TMC2209 single-wire UART (RX / TX via 1k), GPIO36 (was gripper feedback) is a spare input with nothing on it.
// Rev C8: ladder B is deleted (no LIFT_NUT_SEATED / SO100_STOWED switches): GPIO14 is a spare with nothing on it.
//
// Tasks
//   core 1  control   1 kHz  Robot::tick(): link RX/TX, safety (VSW, home ladder), 200 Hz control, IMU parse [task WDT]
//   core 0  guard     200 ms supervisor: if the control task stops ticking, drive every output LOW and restart
// No I2C: the VL53L4CD cliff and VL53L5CX gripper ToF were removed (team 2026-11-22).
// UART0 carries only COBS frames: no Serial.print anywhere, CORE_DEBUG_LEVEL=0.
#include <Arduino.h>
#include <FastAccelStepper.h>
#include <driver/gpio.h>
#include <driver/pcnt.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <rom/gpio.h>
#include <soc/gpio_sig_map.h>

#include "robot.h"

#ifndef GIT_HASH
#define GIT_HASH 0u
#endif

// ---------------------------------------------------------------- pins (pinmap.json rev C3)
// Strapping pins GPIO0, GPIO2 and GPIO12 carry NOTHING (rev C3 moved DIR_ARM 0->22, STEP_LIFT 2->18, DRV_R_IN2 12->21).
namespace pin {
constexpr uint8_t STEP_LIFT = 18, DIR_LIFT = 5, STEP_ARM = 4, DIR_ARM = 22;
constexpr uint8_t DRV_L_IN1 = 25, DRV_L_IN2 = 26, DRV_R_IN1 = 27, DRV_R_IN2 = 21;
constexpr uint8_t PWM_PAN = 16;
constexpr uint8_t TMC_RX = 13, TMC_TX = 19;  // UART1: TX -> 1k -> PDN_UART bus <- RX (both drivers, addr 0 lift / 1 arm)
constexpr uint8_t ENC_L_A = 32, ENC_L_B = 33, ENC_R_A = 23, ENC_R_B = 17;
constexpr uint8_t IMU_RX = 15;
constexpr uint8_t ADC_PAN_FB = 34, ADC_VSW = 35, ADC_HOME = 39;  // GPIO36: spare (input only), nothing fitted
// GPIO14: spare since rev C8 (ladder B deleted); nothing fitted, never configured.
}  // namespace pin

// LEDC channels: ch0/1 timer0, ch2/3 timer1 (20 kHz 11-bit, drive); ch5 timer2 (50 Hz 16-bit, pan servo)
constexpr uint8_t CH_L1 = 0, CH_L2 = 1, CH_R1 = 2, CH_R2 = 3, CH_PAN = 5;
constexpr uint32_t DRV_FULL = 1u << 11;
constexpr uint8_t OUTPUT_PINS[] = {pin::DRV_L_IN1, pin::DRV_L_IN2, pin::DRV_R_IN1, pin::DRV_R_IN2,
                                   pin::PWM_PAN,   pin::STEP_LIFT, pin::STEP_ARM};

// Lift direction: true = DIR high moves the carriage up (+ counts). Flip once at bring-up if the lift runs backwards.
constexpr bool LIFT_DIR_HIGH_UP = true;
constexpr bool ARM_DIR_HIGH_OUT = true;

// ---------------------------------------------------------------- shared state
RTC_NOINIT_ATTR static Retained g_rtc;
static volatile uint32_t g_ctrl_alive_ms = 0;
static volatile int32_t g_pcnt_ovf[2] = {0, 0};
constexpr int16_t PCNT_LIM = 16384;


// ---------------------------------------------------------------- encoders (PCNT, x4 quadrature, 1 us filter)
static void IRAM_ATTR pcntIsr(void* arg) {
  int unit = (int)(intptr_t)arg;
  uint32_t status = 0;
  pcnt_get_event_status((pcnt_unit_t)unit, &status);
  if (status & PCNT_EVT_H_LIM) g_pcnt_ovf[unit] += PCNT_LIM;
  if (status & PCNT_EVT_L_LIM) g_pcnt_ovf[unit] -= PCNT_LIM;
}

static void setupEncoder(pcnt_unit_t unit, int a, int b) {
  pcnt_config_t c = {};
  c.unit = unit;
  c.counter_h_lim = PCNT_LIM;
  c.counter_l_lim = -PCNT_LIM;
  // channel 0: count A edges, direction from B
  c.channel = PCNT_CHANNEL_0;
  c.pulse_gpio_num = a;
  c.ctrl_gpio_num = b;
  c.pos_mode = PCNT_COUNT_INC;
  c.neg_mode = PCNT_COUNT_DEC;
  c.lctrl_mode = PCNT_MODE_REVERSE;
  c.hctrl_mode = PCNT_MODE_KEEP;
  pcnt_unit_config(&c);
  // channel 1: count B edges, direction from A
  c.channel = PCNT_CHANNEL_1;
  c.pulse_gpio_num = b;
  c.ctrl_gpio_num = a;
  c.pos_mode = PCNT_COUNT_DEC;
  c.neg_mode = PCNT_COUNT_INC;
  pcnt_unit_config(&c);
  pcnt_set_filter_value(unit, 80);  // 80 APB cycles = 1 us
  pcnt_filter_enable(unit);
  pcnt_event_enable(unit, PCNT_EVT_H_LIM);
  pcnt_event_enable(unit, PCNT_EVT_L_LIM);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_isr_handler_add(unit, pcntIsr, (void*)(intptr_t)unit);
  pcnt_intr_enable(unit);
  pcnt_counter_resume(unit);
}

static int32_t readEncoder(int unit) {
  int16_t c;
  int32_t o1, o2;
  do {  // overflow, count, overflow: the count read is bracketed; retry if the limit ISR ran in between
    o1 = g_pcnt_ovf[unit];
    pcnt_get_counter_value((pcnt_unit_t)unit, &c);
    o2 = g_pcnt_ovf[unit];
  } while (o1 != o2);
  return o1 + c;  // a residual ISR-latency glitch is caught by Robot (ENC_GLITCH)
}

// ---------------------------------------------------------------- the Hal
class Esp32Hal : public Hal {
 public:
  FastAccelStepperEngine engine;
  FastAccelStepper* st[ST_COUNT] = {nullptr, nullptr};

  uint32_t micros32() override { return (uint32_t)esp_timer_get_time(); }
  uint32_t millis32() override { return (uint32_t)(esp_timer_get_time() / 1000); }

  int serialRead(uint8_t* buf, int max) override {
    int n = Serial.available();
    if (n <= 0) return 0;
    if (n > max) n = max;
    return (int)Serial.read(buf, n);
  }
  int serialWriteFree() override { return Serial.availableForWrite(); }
  void serialWrite(const uint8_t* buf, int n) override { Serial.write(buf, n); }

  void wheelOutput(Side s, float duty, bool enable) override {
    uint8_t c1 = s == SIDE_L ? CH_L1 : CH_R1, c2 = s == SIDE_L ? CH_L2 : CH_R2;
    if (!enable) {  // coast: both inputs LOW
      ledcWrite(c1, 0);
      ledcWrite(c2, 0);
      return;
    }
    // slow decay: one input held HIGH, the other PWM'd LOW for the drive fraction (both HIGH = brake)
    float d = duty < 0 ? -duty : duty;
    if (d > 1) d = 1;
    uint32_t off = (uint32_t)((1.0f - d) * DRV_FULL + 0.5f);
    if (duty >= 0) {
      ledcWrite(c1, DRV_FULL);
      ledcWrite(c2, off);
    } else {
      ledcWrite(c1, off);
      ledcWrite(c2, DRV_FULL);
    }
  }
  int32_t encoderCount(Side s) override { return readEncoder(s == SIDE_L ? 0 : 1); }

  void stepperMoveTo(Stepper a, int32_t pos, uint32_t speed_hz, uint32_t accel_hz2) override {
    FastAccelStepper* s = st[a];
    if (!s) return;
    s->setSpeedInHz(speed_hz);
    s->setAcceleration((int32_t)accel_hz2);
    s->moveTo(pos);
  }
  void stepperStop(Stepper a) override {
    if (st[a]) st[a]->stopMove();
  }
  void stepperForceStop(Stepper a) override {
    if (st[a]) st[a]->forceStop();
  }
  int32_t stepperPos(Stepper a) override { return st[a] ? st[a]->getCurrentPosition() : 0; }
  void stepperSetPos(Stepper a, int32_t p) override {
    if (st[a]) st[a]->setCurrentPosition(p);
  }
  bool stepperRunning(Stepper a) override { return st[a] ? st[a]->isRunning() : false; }

  void servoWrite(Servo s, float us) override {
    if (s != SV_PAN) return;  // rev C7: no gripper / elbow servo on this robot (SO-100 only); their pins are the TMC UART
    uint32_t duty = us <= 0 ? 0 : (uint32_t)(us * (65536.0f / 20000.0f) + 0.5f);
    ledcWrite(CH_PAN, duty);
  }

  void tmcUartWrite(const uint8_t* buf, int n) override { Serial1.write(buf, n); }
  int tmcUartRead(uint8_t* buf, int max) override {
    int n = Serial1.available();
    if (n <= 0) return 0;
    if (n > max) n = max;
    return (int)Serial1.read(buf, n);
  }

  uint16_t adcMilliVolts(AdcCh ch) override {
    switch (ch) {
      case ADC_VSW: return (uint16_t)analogReadMilliVolts(pin::ADC_VSW);
      case ADC_LADDER: return (uint16_t)analogReadMilliVolts(pin::ADC_HOME);
      case ADC_GRIP_FB: return 0;  // rev C7: nothing on GPIO36 = "no SER0044 gripper" = SO-100 module (ARM check 7)
      case ADC_PAN_FB: return (uint16_t)analogReadMilliVolts(pin::ADC_PAN_FB);
      case ADC_LADDER_B: return 0;  // rev C8: not wired (only the legacy elbow-module path asks, never on this build)
    }
    return 0;
  }
  int imuRead(uint8_t* buf, int max) override {
    int n = Serial2.available();
    if (n <= 0) return 0;
    if (n > max) n = max;
    return (int)Serial2.read(buf, n);
  }
  bool cliffSample(uint16_t*, bool*) override { return false; }  // no cliff sensor (removed 2026-11-22)
  bool tofFrame(uint16_t*) override { return false; }            // no gripper ToF (removed 2026-11-22)
  bool tofAlive() override { return false; }
  uint16_t tofErrors() override { return 0; }
  uint16_t cliffErrors() override { return 0; }
  uint8_t resetReason() override { return (uint8_t)esp_reset_reason(); }
  uint32_t gitHash() override { return GIT_HASH; }
  void reboot() override {
    Serial.flush();
    esp_restart();
  }
  bool retainedLoad(Retained& r) override {
    r = g_rtc;
    return true;  // the robot checks magic + CRC + reset reason
  }
  void retainedStore(const Retained& r) override { g_rtc = r; }
};

static Esp32Hal g_hal;
static Robot g_robot(g_hal);

// ---------------------------------------------------------------- safe outputs (watchdog path)
static void forceOutputsLow() {
  for (uint8_t p : OUTPUT_PINS) {
    gpio_matrix_out(p, SIG_GPIO_OUT_IDX, false, false);  // detach LEDC / RMT
    gpio_set_direction((gpio_num_t)p, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)p, 0);
  }
}

// ---------------------------------------------------------------- tasks
static void controlTask(void*) {
  esp_task_wdt_add(nullptr);
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    uint32_t t0 = micros();
    g_robot.tick();
    g_ctrl_alive_ms = millis();
    esp_task_wdt_reset();
    uint32_t dt = micros() - t0;
    g_robot.noteTickUs(dt);
    if (dt > 1000) g_robot.noteOverrun();
    vTaskDelayUntil(&last, 1);  // CONFIG_FREERTOS_HZ = 1000
  }
}

// CONTRACT 1.4 asks for a 200 ms task watchdog. The IDF 4.4 task WDT has 1 s granularity, so a supervisor on the
// other core enforces 200 ms (outputs LOW, then restart) and the task WDT (1 s, panic) stays as the backup.
static void guardTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));
    // Read the shared timestamp once, then compare signed: if the control task (other core) stores a newer value
    // after millis() is taken, the unsigned difference would wrap to ~4e9 and reboot a healthy robot.
    uint32_t alive = g_ctrl_alive_ms;
    int32_t d = (int32_t)(millis() - alive);
    if (d > 200) {
      forceOutputsLow();
      esp_restart();
    }
  }
}

void setup() {
  // 1) outputs LOW before anything else (the external pull-downs hold them through reset)
  for (uint8_t p : OUTPUT_PINS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  pinMode(pin::DIR_LIFT, OUTPUT);
  pinMode(pin::DIR_ARM, OUTPUT);
  esp_log_level_set("*", ESP_LOG_NONE);
  // Wi-Fi / BT are never used (the link is USB): make sure the radio was never started.
  wifi_mode_t wm = WIFI_MODE_NULL;
  if (esp_wifi_get_mode(&wm) == ESP_OK && wm != WIFI_MODE_NULL) esp_wifi_stop();

  // 2) laptop link: binary frames only
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(2048);
  Serial.begin(921600);

  // 3) PWM
  ledcSetup(CH_L1, 20000, 11);
  ledcSetup(CH_L2, 20000, 11);
  ledcSetup(CH_R1, 20000, 11);
  ledcSetup(CH_R2, 20000, 11);
  ledcSetup(CH_PAN, 50, 16);
  for (uint8_t c : {CH_L1, CH_L2, CH_R1, CH_R2, CH_PAN}) ledcWrite(c, 0);
  ledcAttachPin(pin::DRV_L_IN1, CH_L1);
  ledcAttachPin(pin::DRV_L_IN2, CH_L2);
  ledcAttachPin(pin::DRV_R_IN1, CH_R1);
  ledcAttachPin(pin::DRV_R_IN2, CH_R2);
  ledcAttachPin(pin::PWM_PAN, CH_PAN);

  // 4) encoders
  pcnt_isr_service_install(0);
  setupEncoder(PCNT_UNIT_0, pin::ENC_L_A, pin::ENC_L_B);
  setupEncoder(PCNT_UNIT_1, pin::ENC_R_A, pin::ENC_R_B);
  // rev C7: encoders run on 3V3 with NO external pull-ups or dividers; the internal pull-ups (~45k) serve an
  // open-collector encoder and are harmless on a push-pull one
  for (uint8_t p : {pin::ENC_L_A, pin::ENC_L_B, pin::ENC_R_A, pin::ENC_R_B}) gpio_pullup_en((gpio_num_t)p);

  // 5) steppers: RMT explicitly (PCNT belongs to the encoders)
  g_hal.engine.init(1);
  g_hal.st[ST_LIFT] = g_hal.engine.stepperConnectToPin(pin::STEP_LIFT, DRIVER_RMT);
  g_hal.st[ST_ARM] = g_hal.engine.stepperConnectToPin(pin::STEP_ARM, DRIVER_RMT);
  if (g_hal.st[ST_LIFT]) g_hal.st[ST_LIFT]->setDirectionPin(pin::DIR_LIFT, LIFT_DIR_HIGH_UP);
  if (g_hal.st[ST_ARM]) g_hal.st[ST_ARM]->setDirectionPin(pin::DIR_ARM, ARM_DIR_HIGH_OUT);

  // 6) ADC
  analogSetPinAttenuation(pin::ADC_VSW, ADC_11db);
  analogSetPinAttenuation(pin::ADC_HOME, ADC_11db);
  analogSetPinAttenuation(pin::ADC_PAN_FB, ADC_6db);

  // 7) IMU (BNO085 UART-RVC, RX only)
  Serial2.setRxBufferSize(512);
  Serial2.begin(115200, SERIAL_8N1, pin::IMU_RX, -1);

  // 8) TMC2209 single-wire UART (both drivers; tmc::Bus in Robot configures + verifies them whenever VM is present)
  Serial1.setRxBufferSize(256);
  Serial1.begin(G::TMC_BAUD, SERIAL_8N1, pin::TMC_RX, pin::TMC_TX);

  // 9) robot logic, then tasks
  g_robot.begin();
  g_ctrl_alive_ms = millis();
  esp_task_wdt_init(1, true);
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  xTaskCreatePinnedToCore(guardTask, "guard", 2048, nullptr, configMAX_PRIORITIES - 1, nullptr, 0);
}

void loop() { vTaskDelete(nullptr); }

// Software-in-the-loop runner: the real firmware logic (Robot) on the host, talking PROTO 1.3 on a pseudo-terminal.
//
//   .pio/build/sil/program [--port /tmp/autocart_esp32_fw_sil] [--plant-udp 47000] [--speed 1.0]
//                          [--module so100|elbow] [--ctl-udp 47100]
//
// The autocart_bridge connects to --port exactly as to /dev/autocart_esp32. The built-in SimHal plant moves the
// steppers, servos, wheels, switches and sensors. With --plant-udp PORT an external plant (the MuJoCo twin) takes over
// the wheels, IMU, cliff and gripper ToF over UDP on 127.0.0.1:
//   firmware -> plant  ActPkt  (200 Hz, to the address the last SensPkt came from)
//   plant -> firmware  SensPkt (any rate; each packet replaces the previous values)
// Packed little-endian; see the structs below and tools/sil_plant_example.py.
//
// --module: which end-effector module the PLANT has on its carrier (default so100, the team default). The firmware's
// CONFIG 26 must agree or ARM is refused with detail 7 (module check), exactly as on the robot.
// --ctl-udp PORT: side channel for the fake so100_driver / test scripts, one CtlPkt per change (127.0.0.1):
//   op 3 = e-stop (value 1 = pressed: relay bus 0 V, 0 = released: 13.2 V),
//   op 4 = power loss (value 1 = J1 out / F3 blown: the lift driver on the always-on bus loses VM too, 0 = restored).
//   Ops 1 / 2 (SO100_STOWED lever, LIFT_NUT_SEATED) belonged to switches deleted in elec rev C8: accepted, no effect.
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <memory>
#include <string>

#include "robot.h"
#include "sim_hal.h"

#pragma pack(push, 1)
struct ActPkt {           // 'ACA1'
  uint32_t magic;         // 0x31414341
  uint32_t t_us;
  uint8_t mode;
  uint8_t wheel_en[2];    // 0 = coast
  uint8_t pad;
  float wheel_duty[2];    // + = robot forward, [-1, 1]
  float lift_m, arm_m;    // physical joint positions
  float grip_gap, pan;    // physical servo positions
};
struct SensPkt {          // 'ACS1'
  uint32_t magic;         // 0x31534341
  float wheel_angle[2];   // rad, cumulative, + = robot forward
  float yaw_deg, pitch_deg, roll_deg;
  uint16_t cliff_mm;
  uint8_t cliff_valid;
  uint8_t has_tof;
  uint16_t tof[64];
};
struct CtlPkt {           // 'ACC1'
  uint32_t magic;         // 0x31434341
  uint8_t op;             // 1 = so100 lever, 2 = nut seated, 3 = e-stop
  uint8_t value;
};
#pragma pack(pop)

static volatile bool g_stop = false;
static void onSig(int) { g_stop = true; }

static uint64_t monoUs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000ull + ts.tv_nsec / 1000;
}

int main(int argc, char** argv) {
  std::string port = "/tmp/autocart_esp32_fw_sil";
  int plant_port = 0;
  double speed = 1.0;
  std::string module = "so100";
  int ctl_port = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) port = argv[++i];
    else if (a == "--plant-udp" && i + 1 < argc) plant_port = atoi(argv[++i]);
    else if (a == "--speed" && i + 1 < argc) speed = atof(argv[++i]);
    else if (a == "--module" && i + 1 < argc) module = argv[++i];
    else if (a == "--ctl-udp" && i + 1 < argc) ctl_port = atoi(argv[++i]);
    else {
      fprintf(stderr, "usage: %s [--port PATH] [--plant-udp PORT] [--speed X] [--module so100|elbow] [--ctl-udp PORT]\n",
              argv[0]);
      return 2;
    }
  }
  signal(SIGINT, onSig);
  signal(SIGTERM, onSig);

  int mfd = posix_openpt(O_RDWR | O_NOCTTY);
  if (mfd < 0 || grantpt(mfd) || unlockpt(mfd)) {
    perror("pty");
    return 1;
  }
  const char* sname = ptsname(mfd);
  int sfd = open(sname, O_RDWR | O_NOCTTY);  // keep the slave open so a client close is not an EIO
  termios t;
  tcgetattr(sfd, &t);
  cfmakeraw(&t);
  tcsetattr(sfd, TCSANOW, &t);
  fcntl(mfd, F_SETFL, fcntl(mfd, F_GETFL) | O_NONBLOCK);
  unlink(port.c_str());
  if (symlink(sname, port.c_str())) {
    perror("symlink");
    return 1;
  }
  fprintf(stderr, "[sil] firmware on %s -> %s\n", port.c_str(), sname);

  int ufd = -1;
  sockaddr_in peer = {};
  bool have_peer = false;
  if (plant_port) {
    ufd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons((uint16_t)plant_port);
    if (bind(ufd, (sockaddr*)&a, sizeof(a))) {
      perror("bind");
      return 1;
    }
    fcntl(ufd, F_SETFL, fcntl(ufd, F_GETFL) | O_NONBLOCK);
    fprintf(stderr, "[sil] external plant on udp 127.0.0.1:%d\n", plant_port);
  }

  if (module != "so100" && module != "elbow") {
    fprintf(stderr, "--module must be so100 or elbow\n");
    return 2;
  }
  int cfd = -1;
  if (ctl_port) {
    cfd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons((uint16_t)ctl_port);
    if (bind(cfd, (sockaddr*)&a, sizeof(a))) {
      perror("bind ctl");
      return 1;
    }
    fcntl(cfd, F_SETFL, fcntl(cfd, F_GETFL) | O_NONBLOCK);
    fprintf(stderr, "[sil] side channel on udp 127.0.0.1:%d\n", ctl_port);
  }

  SimHal hal;
  hal.so100_seated = module == "so100" ? 1 : -1;  // plant: SO-100 seated on its rest, or the elbow module stowed
  fprintf(stderr, "[sil] plant module: %s\n", module.c_str());
  std::unique_ptr<Robot> robot(new Robot(hal));
  robot->begin();
  std::vector<uint8_t> txq;
  uint64_t t0 = monoUs();
  uint64_t sim_ms = 0;
  double ang0[2] = {0, 0};
  bool ang0_set = false;

  while (!g_stop) {
    uint64_t due_ms = (uint64_t)((monoUs() - t0) * speed / 1000.0);
    if (sim_ms >= due_ms) {
      usleep(200);
      continue;
    }
    // ---- serial in
    uint8_t buf[512];
    for (;;) {
      ssize_t n = read(mfd, buf, sizeof(buf));
      if (n <= 0) break;
      hal.rx.insert(hal.rx.end(), buf, buf + n);
    }
    // ---- external plant in
    if (ufd >= 0) {
      SensPkt sp;
      sockaddr_in from;
      socklen_t fl = sizeof(from);
      for (;;) {
        ssize_t n = recvfrom(ufd, &sp, sizeof(sp), 0, (sockaddr*)&from, &fl);
        if (n != (ssize_t)sizeof(sp) || sp.magic != 0x31534341u) break;
        peer = from;
        have_peer = true;
        hal.external_wheels = hal.external_imu = true;
        if (!ang0_set) ang0[0] = sp.wheel_angle[0], ang0[1] = sp.wheel_angle[1], ang0_set = true;
        for (int s = 0; s < 2; ++s) hal.wheel_enc_f[s] = (sp.wheel_angle[s] - ang0[s]) * P::COUNTS_PER_RAD;
        hal.yaw_deg = sp.yaw_deg;
        hal.pitch_deg = sp.pitch_deg;
        hal.roll_deg = sp.roll_deg;
        hal.cliff_mm = sp.cliff_mm;
        hal.cliff_valid = sp.cliff_valid != 0;
        if (sp.has_tof) memcpy(hal.tof_range, sp.tof, sizeof(sp.tof));
      }
    }
    // ---- side channel (e-stop, battery; ops 1/2 = the deleted SO100_STOWED / nut switches: accepted, ignored)
    if (cfd >= 0) {
      CtlPkt cp;
      for (;;) {
        ssize_t n = recv(cfd, &cp, sizeof(cp), 0);
        if (n != (ssize_t)sizeof(cp) || cp.magic != 0x31434341u) break;
        if (cp.op == 1 && hal.so100Fitted()) hal.so100_seated = cp.value ? 1 : 0;  // informative only (rev C8)
        else if (cp.op == 3) hal.vsw_bus_mV = cp.value ? 0 : 13200;
        else if (cp.op == 4) hal.bat_connected = cp.value == 0;  // 1 = power loss (J1 out): the lift driver loses VM
        fprintf(stderr, "[sil] ctl op %u value %u\n", cp.op, cp.value);
      }
    }
    // ---- one firmware millisecond
    hal.advance(1000);
    if (hal.external_imu && sim_ms % 10 == 0) {  // RVC frames from the external attitude
      int16_t v[6] = {(int16_t)(hal.yaw_deg * 100), (int16_t)(hal.pitch_deg * 100), (int16_t)(hal.roll_deg * 100),
                      0, 0, 1000};
      uint8_t f[19] = {0xAA, 0xAA, (uint8_t)sim_ms};
      memcpy(f + 3, v, 12);
      uint8_t sum = 0;
      for (int i = 2; i < 18; ++i) sum += f[i];
      f[18] = sum;
      hal.imu_bytes.insert(hal.imu_bytes.end(), f, f + 19);
    }
    robot->tick();
    ++sim_ms;
    // ---- serial out (never block; the robot already drops frames when the buffer is full)
    txq.insert(txq.end(), hal.tx.begin(), hal.tx.end());
    hal.tx.clear();
    if (!txq.empty()) {
      ssize_t n = write(mfd, txq.data(), txq.size());
      if (n > 0) txq.erase(txq.begin(), txq.begin() + n);
      if (txq.size() > 65536) txq.clear();  // nobody is reading
    }
    // ---- external plant out
    if (ufd >= 0 && have_peer && sim_ms % 5 == 0) {
      static const int DIR[2] = {P::WHEEL_L_DIR, P::WHEEL_R_DIR};
      ActPkt ap;
      ap.magic = 0x31414341u;
      ap.t_us = hal.micros32();
      ap.mode = robot->mode();
      ap.pad = 0;
      for (int s = 0; s < 2; ++s) {
        ap.wheel_en[s] = hal.wheel_en[s];
        ap.wheel_duty[s] = (float)(hal.wheel_duty_hw[s] * DIR[s]);
      }
      ap.lift_m = (float)hal.st[ST_LIFT].true_m;
      ap.arm_m = (float)hal.st[ST_ARM].true_m;
      ap.grip_gap = (float)hal.grip_gap;
      ap.pan = (float)hal.pan;
      sendto(ufd, &ap, sizeof(ap), 0, (sockaddr*)&peer, sizeof(peer));
    }
    // ---- ACTION REBOOT: warm reset of the logic, plant and RTC memory keep their state
    if (hal.reboot_requested) {
      hal.reboot_requested = false;
      hal.reset_reason = RR_SW;
      robot.reset(new Robot(hal));
      robot->begin();
      fprintf(stderr, "[sil] REBOOT\n");
    }
  }
  unlink(port.c_str());
  return 0;
}

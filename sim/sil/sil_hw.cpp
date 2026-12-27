// Explorer 6 software-in-the-loop (CP-V11a, D-040): the PC side of the brain's Arduino world, the simulated drive
// board, and the C interface Python (sim/sil/sil.py) drives through ctypes.
//
// Built into one DLL with the real firmware/lib/SalboticsRobot/src/SalboticsRobot.cpp (unchanged) by sim/sil/build.py.
// The drive board runs the real drive::Board (drive_core.h); only its RP2040 hardware layer (drive_board/main.cpp:
// PWM, PIO encoders, ADC, I2C, UART) is replaced by what Python passes in each 10 ms.
// PLC view: the I/O image table of a simulated machine: the real program scans, the plant model fills the inputs.
#include <Arduino.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <Wire.h>

#include <deque>
#include <map>
#include <string>
#include <vector>

#include "SalboticsRobot.h"
#include "grid_sensors.h"
#include "drive_core.h"
#include "drive_link.h"
#include "rover_odom.h"
#include "web_server.h"

#define SIL_API extern "C" __declspec(dllexport)

namespace {
uint32_t g_ms = 0;
std::string g_console_in, g_console_out;
std::deque<uint8_t> g_to_board, g_to_brain;    // the UART wires, J18
bool g_drop_to_board = false, g_drop_from_board = false;
std::map<std::string, std::vector<uint8_t>> g_nvs;

// I2C: the MPU-6050 register file and the laser readings
uint8_t g_mpu[128] = {};
int g_tof_mm[3] = {1200, 1200, 1200};
int g_tof_count = 0;
int g_tof_fault[3] = {};                       // 1: silent (no new reading), 2: every I2C read fails (0xFF)
int g_imu_fault = 0;                           // 1: no answer on I2C, 2: all registers read 0
uint8_t g_i2c_addr = 0, g_i2c_reg = 0;
bool g_i2c_first = false;
std::vector<uint8_t> g_i2c_rx;
size_t g_i2c_pos = 0;
constexpr uint8_t kMpu = 0x68;

// the drive board
rover::drive::Board g_board;
rover::link::Parser g_board_parser;
}  // namespace

// ---------------------------------------------------------------- Arduino core
HardwareSerial Serial(0);
HardwareSerial Serial1(1);
TwoWire Wire;

uint32_t millis() { return g_ms; }
uint32_t micros() { return g_ms * 1000u; }
void delay(uint32_t ms) { g_ms += ms; }        // only start-up waits; the sim clock moves on (no physics meanwhile)
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
int digitalRead(uint8_t) { return HIGH; }      // buttons released, module wires pulled up
bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
bool ledcWrite(uint8_t, uint32_t) { return true; }
bool sigmaDeltaAttach(uint8_t, uint32_t) { return true; }
bool sigmaDeltaWrite(uint8_t, uint8_t) { return true; }
void analogSetPinAttenuation(uint8_t, int) {}
uint32_t analogReadMilliVolts(uint8_t) { return 2000; }   // control pack divider: about 8 V (Assumption: 2S charged)
bool psramFound() { return false; }
void* ps_malloc(size_t n) { return malloc(n); }

void HardwareSerial::begin(unsigned long, uint32_t, int, int) {}
int HardwareSerial::available() {
  if (port_ == 0) return (int)g_console_in.size();
  return (int)g_to_brain.size();
}
int HardwareSerial::read() {
  if (port_ == 0) {
    if (g_console_in.empty()) return -1;
    const int c = (uint8_t)g_console_in[0];
    g_console_in.erase(0, 1);
    return c;
  }
  if (g_to_brain.empty()) return -1;
  const int c = g_to_brain.front();
  g_to_brain.pop_front();
  return c;
}
size_t HardwareSerial::write(uint8_t b) { return write(&b, 1); }
size_t HardwareSerial::write(const uint8_t* b, size_t n) {
  if (port_ == 0) g_console_out.append((const char*)b, n);
  else if (!g_drop_to_board) g_to_board.insert(g_to_board.end(), b, b + n);
  return n;
}
size_t HardwareSerial::printf(const char* fmt, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  return write((const uint8_t*)buf, n > 0 ? (size_t)std::min(n, (int)sizeof buf - 1) : 0);
}

// ---------------------------------------------------------------- Preferences (NVS)
namespace {
template <typename T>
size_t nvs_put(const char* k, const T& v) {
  g_nvs[k].assign((const uint8_t*)&v, (const uint8_t*)&v + sizeof v);
  return sizeof v;
}
template <typename T>
T nvs_get(const char* k, T d) {
  auto it = g_nvs.find(k);
  if (it == g_nvs.end() || it->second.size() != sizeof(T)) return d;
  T v;
  memcpy(&v, it->second.data(), sizeof v);
  return v;
}
}  // namespace
bool Preferences::begin(const char*, bool) { return true; }
bool Preferences::clear() { g_nvs.clear(); return true; }
bool Preferences::remove(const char* k) { return g_nvs.erase(k) > 0; }
bool Preferences::isKey(const char* k) { return g_nvs.count(k) > 0; }
size_t Preferences::putBool(const char* k, bool v) { return nvs_put(k, (uint8_t)v); }
bool Preferences::getBool(const char* k, bool d) { return nvs_get<uint8_t>(k, d) != 0; }
size_t Preferences::putUChar(const char* k, uint8_t v) { return nvs_put(k, v); }
uint8_t Preferences::getUChar(const char* k, uint8_t d) { return nvs_get(k, d); }
size_t Preferences::putFloat(const char* k, float v) { return nvs_put(k, v); }
float Preferences::getFloat(const char* k, float d) { return nvs_get(k, d); }
size_t Preferences::putString(const char* k, const char* v) {
  g_nvs[k].assign(v, v + strlen(v));
  return strlen(v);
}
String Preferences::getString(const char* k, const String& d) {
  auto it = g_nvs.find(k);
  return it == g_nvs.end() ? d : String(std::string(it->second.begin(), it->second.end()));
}
size_t Preferences::putBytes(const char* k, const void* v, size_t n) {
  g_nvs[k].assign((const uint8_t*)v, (const uint8_t*)v + n);
  return n;
}
size_t Preferences::getBytes(const char* k, void* buf, size_t n) {
  auto it = g_nvs.find(k);
  if (it == g_nvs.end() || it->second.size() > n) return 0;
  memcpy(buf, it->second.data(), it->second.size());
  return it->second.size();
}
size_t Preferences::getBytesLength(const char* k) {
  auto it = g_nvs.find(k);
  return it == g_nvs.end() ? 0 : it->second.size();
}

// ---------------------------------------------------------------- I2C
void TwoWire::beginTransmission(uint8_t addr) {
  g_i2c_addr = addr;
  g_i2c_first = true;
}
size_t TwoWire::write(uint8_t b) {
  if (g_i2c_addr != kMpu) return 1;
  if (g_i2c_first) {
    g_i2c_reg = b;
    g_i2c_first = false;
  } else {
    g_mpu[g_i2c_reg++ & 0x7F] = b;                 // configuration writes land in the register file
  }
  return 1;
}
uint8_t TwoWire::endTransmission(bool) { return g_i2c_addr == kMpu && g_imu_fault != 1 ? 0 : 2; }   // 2 = address NACK
uint8_t TwoWire::requestFrom(int addr, int n, int) {
  g_i2c_rx.clear();
  g_i2c_pos = 0;
  if (addr != kMpu || g_imu_fault == 1) return 0;
  for (int i = 0; i < n; ++i) g_i2c_rx.push_back(g_imu_fault == 2 ? 0 : g_mpu[(g_i2c_reg + i) & 0x7F]);
  return (uint8_t)n;
}
int TwoWire::available() { return (int)(g_i2c_rx.size() - g_i2c_pos); }
int TwoWire::read() { return g_i2c_pos < g_i2c_rx.size() ? g_i2c_rx[g_i2c_pos++] : -1; }

// ---------------------------------------------------------------- VL53L0X
VL53L0X::VL53L0X() : index_(g_tof_count++) {}
bool VL53L0X::init(bool) { return index_ < 3; }
uint8_t VL53L0X::readReg(uint8_t reg) {
  const int fault = g_tof_fault[index_ < 3 ? index_ : 0];
  if (fault == 1) return 0;
  if (fault == 2) return 0xFF;
  if (reg == RESULT_INTERRUPT_STATUS) {
    if (running_ && g_ms - last_ms_ >= 33) {      // Supplier-published: about 33 ms a range in the default mode
      last_ms_ = g_ms;
      fresh_ = true;
    }
    return fresh_ ? 0x04 : 0x00;
  }
  return 0;
}
uint16_t VL53L0X::readReg16Bit(uint8_t) {
  if (g_tof_fault[index_ < 3 ? index_ : 0] == 2) return 0xFFFF;
  return (uint16_t)g_tof_mm[index_ < 3 ? index_ : 0];
}
void VL53L0X::writeReg(uint8_t reg, uint8_t) {
  if (reg == SYSTEM_INTERRUPT_CLEAR) fresh_ = false;
}
uint16_t VL53L0X::readRangeContinuousMillimeters() { return (uint16_t)g_tof_mm[index_ < 3 ? index_ : 0]; }

// ---------------------------------------------------------------- web server: no Wi-Fi on the PC
namespace web {
bool begin(const char*, const char*, uint8_t) { return false; }
void end() {}
bool running() { return false; }
bool pop(Incoming*) { return false; }
int clients(int*, int) { return 0; }
void send_text(int, const char*) {}
void set_log(rover::LogRing*) {}
bool log_paused() { return false; }
}  // namespace web

// ---------------------------------------------------------------- C interface
namespace {
void put16(uint8_t reg, int16_t v) {
  g_mpu[reg] = (uint8_t)((uint16_t)v >> 8);
  g_mpu[reg + 1] = (uint8_t)(v & 0xFF);
}
int16_t sat16(float v) { return (int16_t)std::max(-32768.0f, std::min(32767.0f, roundf(v))); }
}  // namespace

SIL_API void sil_set_ms(uint32_t ms) { g_ms = ms; }
SIL_API uint32_t sil_ms() { return g_ms; }

// Before sil_begin: a saved setting, as `chassis sixwheel` and the commissioning would have left in NVS.
SIL_API void sil_nvs_uchar(const char* key, uint8_t v) { nvs_put(key, v); }
SIL_API void sil_nvs_bytes(const char* key, const uint8_t* v, int n) { g_nvs[key].assign(v, v + n); }

SIL_API void sil_begin() {
  g_mpu[rover::mpu6050::kWhoAmI] = rover::mpu6050::kWhoAmIValue;
  robot.begin();
}
SIL_API void sil_update() { robot.update(); }

SIL_API void sil_console(const char* line) {
  g_console_in += line;
  g_console_in += "\n";
}
// Takes up to max-1 bytes of what the firmware printed; returns how many (0 = nothing waiting).
SIL_API int sil_output(char* buf, int max) {
  const int n = std::min((int)g_console_out.size(), max - 1);
  memcpy(buf, g_console_out.data(), n);
  buf[n] = 0;
  g_console_out.erase(0, n);
  return n;
}

// The MPU-6050 as mounted (Assumption: its axes on the robot's, x forward, y left, z up): proper acceleration in
// m/s2 and rates in rad/s, to raw counts at the firmware's ranges (+-2 g, 500 deg/s).
SIL_API void sil_set_imu(const float* acc, const float* gyro) {
  for (int i = 0; i < 3; ++i) put16(rover::mpu6050::kAccelXOutH + 2 * i, sat16(acc[i] / 9.80665f * 16384.0f));
  for (int i = 0; i < 3; ++i)
    put16(0x43 + 2 * i, sat16(gyro[i] * 180.0f / (float)M_PI * rover::mpu6050::kLsbPerDps *
                              (i == 2 ? rover::kImuYawSign : 1.0f)));
}
SIL_API void sil_set_tof(const int* mm) {         // front-left, front-right, front (the firmware's sensor order)
  for (int i = 0; i < 3; ++i) g_tof_mm[i] = mm[i];
}
// CP-N4: the grid sensors, in place of grid_sensors.cpp. fault: 1 = silent, 2 = frozen (the last frame again and again).
struct SimGrid { uint16_t mm[64]; uint8_t ok[64]; bool sun, fresh, there; };
SimGrid g_grid[4] = {};
void gridhw::close_hub() {}
uint32_t gridhw::last(int k, uint16_t mm[64], bool ok[64]) {
  for (int i = 0; i < 64; ++i) mm[i] = g_grid[k].mm[i], ok[i] = g_grid[k].ok[i] != 0;
  return g_grid[k].sun ? 99 : 0;
}
void gridhw::begin(bool found[4]) {
  for (int k = 0; k < 4; ++k) found[k] = g_grid[k].there;
}
bool gridhw::frame(int k, uint16_t mm[64], bool ok[64], bool* daylight) {
  SimGrid& g = g_grid[k];
  if (!g.fresh) return false;
  g.fresh = false;
  for (int i = 0; i < 64; ++i) mm[i] = g.mm[i], ok[i] = g.ok[i] != 0;
  *daylight = g.sun;
  return true;
}
SIL_API void sil_grid_there(int k, int there) { g_grid[k].there = there != 0; }
SIL_API void sil_set_grid(int k, const uint16_t* mm, const uint8_t* ok, int sun) {
  SimGrid& g = g_grid[k];
  for (int i = 0; i < 64; ++i) g.mm[i] = mm[i], g.ok[i] = ok[i];
  g.sun = sun != 0;
  g.fresh = true;
}
// Fault injection (E6_GAPS A4, A5): see g_tof_fault and g_imu_fault; 0 = healthy.
SIL_API void sil_sensor_fault(const int* tof, int imu) {
  for (int i = 0; i < 3; ++i) g_tof_fault[i] = tof[i];
  g_imu_fault = imu;
}
SIL_API void sil_link(int drop_to_board, int drop_from_board) {
  g_drop_to_board = drop_to_board != 0;
  g_drop_from_board = drop_from_board != 0;
}

// One 10 ms drive-board scan, as drive_board/main.cpp's loop: read the link, step the board, send the status.
// counts: forward-positive wheel counts (main.cpp's right-side sign already applied).
SIL_API void sil_board_step(const int32_t* counts, const uint16_t* angle_raw, float pack_v, float pack_a,
                            const uint16_t* knee_raw, float* duty, uint16_t* servo_us, int8_t* knee_dir,
                            uint8_t* faults) {
  while (!g_to_board.empty()) {
    const uint8_t b = g_to_board.front();
    g_to_board.pop_front();
    if (!g_board_parser.feed(b)) continue;
    if (g_board_parser.type() == rover::link::Type::kDrive) {
      rover::link::Drive d;
      rover::link::unpack(g_board_parser.payload(), &d);
      g_board.drive(d, g_ms);
    } else if (g_board_parser.type() == rover::link::Type::kConfig) {
      rover::link::Config c;
      rover::link::unpack(g_board_parser.payload(), &c);
      g_board.config(c);
    }
  }
  rover::drive::Inputs in;
  for (int w = 0; w < rover::drive::kWheels6; ++w) in.counts[w] = counts[w];
  for (int a = 0; a < rover::drive::kAngles; ++a) {
    in.angle_raw[a] = angle_raw[a];
    in.angle_ok[a] = true;
  }
  in.pack_v = pack_v;
  in.pack_a = pack_a;
  for (int k = 0; k < rover::drive::kKnees; ++k) in.knee_raw[k] = knee_raw[k];
  const rover::drive::Outputs o = g_board.step(in, g_ms, 1.0f / rover::drive::kLoopHz);
  for (int w = 0; w < rover::drive::kWheels6; ++w) duty[w] = o.duty[w];
  for (int s = 0; s < rover::drive::kServos; ++s) servo_us[s] = o.servo_us[s];
  for (int k = 0; k < rover::drive::kKnees; ++k) knee_dir[k] = o.knee_dir[k];
  const rover::link::Status st = g_board.status();
  *faults = st.faults;
  uint8_t f[rover::link::kMaxPayload + 6];
  const int n = rover::link::frame(rover::link::Type::kStatus, st, f);
  if (!g_drop_from_board) g_to_brain.insert(g_to_brain.end(), f, f + n);
}

// CP-V11b: the board's last Status as it sent it (measured rpm and its model currents): what the brain sees.
SIL_API void sil_board_status(int16_t* rpm_x10_6, int16_t* current_ma_6) {
  const rover::link::Status st = g_board.status();
  for (int w = 0; w < rover::drive::kWheels6; ++w) {
    rpm_x10_6[w] = st.wheel_rpm_x10[w];
    current_ma_6[w] = st.current_ma[w];
  }
}

// The settings the board holds now (what the brain sent): for the plant's sensor scaling.
SIL_API void sil_board_cfg(uint16_t* angle_zero3, uint16_t* servo_centre4, uint16_t* servo_scale4, uint16_t* pot_lo2,
                           uint16_t* pot_hi2, uint8_t* angle_reversed) {
  const rover::link::Config& c = g_board.cfg();
  for (int i = 0; i < 3; ++i) angle_zero3[i] = c.angle_zero_raw[i];
  for (int i = 0; i < 4; ++i) {
    servo_centre4[i] = c.servo_us_centre[i];
    servo_scale4[i] = c.servo_us_per_deg_x100[i];
  }
  for (int i = 0; i < 2; ++i) {
    pot_lo2[i] = c.knee_pot_lo[i];
    pot_hi2[i] = c.knee_pot_hi[i];
  }
  *angle_reversed = c.angle_reversed;
}

// CP-N7 (D-048): the four VL53L5CX floor sensors on the robot's I2C bus, behind a TCA9548A hub. All answer at 0x29, so the hub opens one
// channel at a time. ST's driver starts them; rover_grid.h reads them while the robot drives. Not tried on real sensors yet.
#include "grid_sensors.h"

#ifndef SALBOTICS_NATIVE                      // on the laptop, firmware/test/test_rover_grid brings a bus with four made-up sensors
#include <Arduino.h>
#include <Wire.h>
#endif

#include "rover_grid.h"
#include "st_vl53l5cx/vl53l5cx_class.h"

namespace {
using namespace rover::grid;
static_assert(kAmbientIdx == VL53L5CX_AMBIENT_RATE_IDX && kTargetsIdx == VL53L5CX_NB_TARGET_DETECTED_IDX &&
              kDistanceIdx == VL53L5CX_DISTANCE_IDX && kStatusIdx == VL53L5CX_TARGET_STATUS_IDX, "not ST's block numbers");

bool hub(uint8_t channels) {
  Wire.beginTransmission(kHubAddr);
  Wire.write(channels);
  return Wire.endTransmission() == 0;
}

struct Bus {
  bool open(int k) { return hub((uint8_t)(1u << k)); }
  bool read_at(uint16_t reg, uint8_t* b, int n) {
    Wire.beginTransmission(kSensorAddr);
    Wire.write((uint8_t)(reg >> 8));
    Wire.write((uint8_t)(reg & 0xFF));
    if (Wire.endTransmission(false) != 0) return false;
    return read_on(b, n);
  }
  bool read_on(uint8_t* b, int n) {
    if ((int)Wire.requestFrom((int)kSensorAddr, n) != n) return false;
    for (int i = 0; i < n; ++i) b[i] = (uint8_t)Wire.read();
    return true;
  }
};
Bus g_bus;
Reader<Bus> g_reader;

// ST's driver reaches a sensor through this while starting it.
struct Port : VL53L5CX_Port {
  static constexpr uint32_t kPiece = 124;     // the ESP32's I2C buffer holds 128 bytes, 2 of them the register
  bool write(uint16_t reg, const uint8_t* data, uint32_t n) override {
    for (uint32_t i = 0; i < n; i += kPiece) {
      const uint16_t at = (uint16_t)(reg + i);
      Wire.beginTransmission(kSensorAddr);
      Wire.write((uint8_t)(at >> 8));
      Wire.write((uint8_t)(at & 0xFF));
      Wire.write(data + i, n - i < kPiece ? n - i : kPiece);
      if (Wire.endTransmission() != 0) return false;
    }
    return true;
  }
  bool read(uint16_t reg, uint8_t* data, uint32_t n) override {
    for (uint32_t i = 0; i < n; i += kPiece) {
      const int m = (int)(n - i < kPiece ? n - i : kPiece);
      if (!(i == 0 ? g_bus.read_at(reg, data, m) : g_bus.read_on(data + i, m))) return false;
    }
    return true;
  }
  void wait_ms(uint32_t ms) override { delay(ms); }
};

int start(VL53L5CX& st, Port& port) {         // the length of a frame, or 0
  uint8_t alive = 0;
  st.use(&port);
  if (st.vl53l5cx_is_alive(&alive) != 0 || !alive) return 0;
  if (st.vl53l5cx_init() != 0) return 0;
  uint8_t bad = st.vl53l5cx_set_resolution(VL53L5CX_RESOLUTION_8X8);
  bad |= st.vl53l5cx_set_ranging_frequency_hz(kFrameHz);
  bad |= st.vl53l5cx_set_ranging_mode(VL53L5CX_RANGING_MODE_CONTINUOUS);   // Supplier-published: furthest range, best in daylight
  bad |= st.vl53l5cx_start_ranging();
  return bad ? 0 : (int)st.frame_bytes();
}
}  // namespace

namespace gridhw {
void close_hub() { hub(0); }

void begin(bool found[4]) {
  static VL53L5CX st;                         // 2.3 kB: not on the stack
  static Port port;
  int bytes[kSensors] = {};
  const uint32_t t0 = millis();
  Serial.println("Floor sensors: loading their program, about 10 s ...");
  for (int k = 0; k < kSensors; ++k)
    if (g_bus.open(k)) bytes[k] = start(st, port);
  hub(0);
  g_reader.begin(bytes);
  int n = 0;
  for (int k = 0; k < kSensors; ++k) n += found[k] = g_reader.found(k);
  Serial.printf("Floor sensors: %d of 4 found, %.1f s.\n", n, (millis() - t0) / 1000.0f);
}

bool frame(int k, uint16_t mm[64], bool ok[64], bool* daylight) {
  static int fresh = -1;
  if (k == 0) fresh = g_reader.poll(g_bus, millis());      // one short bus job a loop pass
  if (fresh != k) return false;
  fresh = -1;
  last(k, mm, ok);
  *daylight = g_reader.picture(k).daylight;
  return true;
}

uint32_t last(int k, uint16_t mm[64], bool ok[64]) {
  const Picture& p = g_reader.picture(k);
  memcpy(mm, p.mm, sizeof p.mm);
  memcpy(ok, p.ok, sizeof p.ok);
  return p.ambient_kcps;
}
}  // namespace gridhw

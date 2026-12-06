// SIL stub (CP-V11a): one I2C bus. Devices are register files the simulator fills (sil_hw.cpp): the MPU-6050 and
// the three VL53L0X; any other address NACKs (endTransmission returns 2), as an empty socket does.
#pragma once
#include "Arduino.h"

class TwoWire {
 public:
  bool begin(int sda = -1, int scl = -1, uint32_t freq = 0) { return true; }
  void setClock(uint32_t) {}
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t addr);
  size_t write(uint8_t b);
  size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; ++i) write(b[i]); return n; }
  uint8_t endTransmission(bool stop = true);
  uint8_t requestFrom(int addr, int n, int stop = 1);
  int available();
  int read();
};

extern TwoWire Wire;

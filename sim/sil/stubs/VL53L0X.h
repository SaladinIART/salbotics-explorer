// SIL stub (CP-V11a): the Pololu VL53L0X library's surface that SalboticsRobot.cpp uses. Each object (in the order the
// firmware makes them: front-left, front-right, front) reads the matching simulated laser; a new result every 33 ms.
#pragma once
#include "Wire.h"

class VL53L0X {
 public:
  enum regAddr : uint8_t {
    SYSTEM_INTERRUPT_CLEAR = 0x0B,
    RESULT_INTERRUPT_STATUS = 0x13,
    RESULT_RANGE_STATUS = 0x14,
  };
  VL53L0X();
  void setBus(TwoWire*) {}
  void setTimeout(uint16_t) {}
  bool init(bool io_2v8 = true);
  void setAddress(uint8_t a) { addr_ = a; }
  uint8_t getAddress() const { return addr_; }
  void startContinuous(uint32_t period_ms = 0) { running_ = true; }
  void stopContinuous() { running_ = false; }
  uint8_t readReg(uint8_t reg);
  uint16_t readReg16Bit(uint8_t reg);
  void writeReg(uint8_t reg, uint8_t v);
  uint16_t readRangeContinuousMillimeters();
  bool timeoutOccurred() { return false; }

 private:
  int index_ = 0;
  uint8_t addr_ = 0x29;
  bool running_ = false;
  uint32_t last_ms_ = 0;
  bool fresh_ = false;
};

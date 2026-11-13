// D-025 (CP-B4): two battery packs. Host-testable parts of the motor pack monitor.
// The carrier (rev 1, CP-B2) carries every amp of the motor pack through a 0.01 ohm shunt R11. An INA219 module
// (its own 0.1 ohm shunt removed, A0 bridged: I2C 0x41) stands in socket U3 and reads the voltage across R11
// (current) and the motor bus after it (volts; 0 V with the motor switch off). The control pack is still read on
// GPIO 1 through the 100k / 33k divider (rover_battery.h).
// PLC view: the motor pack is a second analogue channel with its own alarms, and the drive is only enabled while
// both supplies are healthy, like a drive's DC-bus monitor next to the 24 V control supply monitor.
#pragma once
#include <stdint.h>

#include "rover_battery.h"
#include "rover_config.h"

namespace rover {
namespace ina219 {

// Register map and bit fields: Supplier-published (TI INA219 datasheet, SBOS448, section 8.6); check on the bench.
constexpr uint8_t kRegConfig = 0x00;
constexpr uint8_t kRegShunt = 0x01;   // shunt voltage, signed, 10 uV per count
constexpr uint8_t kRegBus = 0x02;     // bus voltage in bits 15..3, 4 mV per count; bit 0 = math overflow
// 16 V bus range (the pack is 8.4 V at most), shunt gain /8 (+-320 mV = +-32 A on 0.01 ohm), 12-bit samples
// averaged 16 times on both channels (8.5 ms each), shunt and bus continuous.
constexpr uint16_t kConfig = (0u << 13) | (3u << 11) | (0xCu << 7) | (0xCu << 3) | 0x7u;

inline uint16_t be16(const uint8_t b[2]) { return (uint16_t)((b[0] << 8) | b[1]); }
inline float bus_volts(uint16_t raw) { return (float)(raw >> 3) * 0.004f; }
inline bool overflow(uint16_t raw) { return (raw & 0x1u) != 0; }
// Shunt counts -> amps through R11 (+ = the pack discharging into the motors). scale: bench calibration.
inline float shunt_amps(uint16_t raw, float shunt_ohm = kMotorShuntOhm, float scale = kMotorCurrentScale) {
  return (float)(int16_t)raw * 10e-6f / shunt_ohm * scale;
}

}  // namespace ina219

// Motor pack state words: the same alarms as the control pack, but "absent" means the motor switch is off.
inline const char* motor_state_name(BattState s) {
  switch (s) {
    case BattState::kAbsent: return "off (motor switch)";
    case BattState::kOk: return "ok";
    case BattState::kLow: return "low: charge the motor cells soon";
    case BattState::kCutoff: return "cut-off: motors off, charge the motor cells";
  }
  return "?";
}

// What the drive may do, from both packs. Without an INA219 (an older carrier) the control pack reading decides,
// as before D-025. A control pack at cut-off stops the motors too: the ESP32 is about to lose its supply.
struct PowerGate {
  bool ina_present = false;   // found at start-up
  bool ina_fault = false;     // stopped answering: nothing may move until restart
  BattState control = BattState::kAbsent;
  BattState motor = BattState::kAbsent;

  bool motors_allowed() const {
    if (!ina_present) return control == BattState::kOk || control == BattState::kLow;
    if (ina_fault || control == BattState::kCutoff) return false;
    return motor == BattState::kOk || motor == BattState::kLow;
  }
  bool motor_switch_on() const { return !ina_present || (!ina_fault && motor != BattState::kAbsent); }
};

// Low-pass filter for the motor current reading (the PWM makes it jump): alpha 0.2 at 50 Hz is about 0.1 s.
class CurrentFilter {
 public:
  explicit CurrentFilter(float alpha = 0.2f) : alpha_(alpha) {}
  float update(float amps) {
    if (!primed_) {
      value_ = amps;
      primed_ = true;
    } else {
      value_ += alpha_ * (amps - value_);
    }
    return value_;
  }
  float value() const { return value_; }

 private:
  float alpha_;
  float value_ = 0.0f;
  bool primed_ = false;
};

}  // namespace rover

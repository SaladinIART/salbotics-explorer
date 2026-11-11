// Rover base (D-021) CP-7: pins and constants. Pin map from product/rover/BOM.md (ESP32-S3-DevKitC-1 N16R8).
// Every number is labelled: Calculated, Supplier-published or Assumption (checked at CP-9 on the bench).
#pragma once
#include <stdint.h>

namespace rover {

constexpr int kWheels = 4;
enum Wheel : uint8_t { kFL = 0, kRL = 1, kFR = 2, kRR = 3 };

inline const char* wheel_name(int w) {
  static const char* const kNames[kWheels] = {"front-left", "rear-left", "front-right", "rear-right"};
  return (w >= 0 && w < kWheels) ? kNames[w] : "?";
}
inline const char* wheel_code(int w) {
  static const char* const kCodes[kWheels] = {"fl", "rl", "fr", "rr"};
  return (w >= 0 && w < kWheels) ? kCodes[w] : "?";
}
inline bool is_left(int w) { return w == kFL || w == kRL; }

// --- Pins (BOM.md pin map) ---
// Motor driver inputs: MDD3A #1 drives the left side, #2 the right side. {pin A, pin B} per wheel.
constexpr uint8_t kMotorPins[kWheels][2] = {{4, 5}, {6, 7}, {15, 16}, {17, 18}};
// Encoder channels A, B per wheel (3.3 V encoders).
constexpr uint8_t kEncoderPins[kWheels][2] = {{8, 9}, {10, 11}, {12, 13}, {14, 21}};
constexpr uint8_t kBatteryPin = 1;  // ADC1, through the 100k / 33k divider
constexpr uint8_t kBuzzerPin = 2;   // active buzzer through an NPN switch on the carrier PCB (CP-P3)
// I2C bus: carrier PCB sensor ports and pack header. Pack header spare pins (forklift: motor 41/42, limits 47).
constexpr uint8_t kI2cSda = 39;
constexpr uint8_t kI2cScl = 40;
constexpr uint8_t kPackGpio[3] = {41, 42, 47};
// FYP Pro laser sensors (3 x VL53L0X, all start at 0x29): XSHUT of sensors 1 and 2; sensor 3 is always on.
// GPIO 0 and 3 are boot pins: OPEN-DRAIN ONLY. Pull low = sensor off; set as input = on (10k pull-up on the
// carrier). Never drive them high (GPIO 0 is the BOOT button). Carrier PCB: product/rover/pcb/CARRIER.md.
constexpr uint8_t kTofXshutPins[2] = {0, 3};

// The right-side motors face the other way, so "forward" is reversed for both the motor and its encoder.
// If one wheel is still wrong after wiring, the self-test says which wires to swap.
constexpr bool kMotorInvert[kWheels] = {false, false, true, true};
constexpr bool kEncoderInvert[kWheels] = {false, false, true, true};

// --- Power ---
constexpr float kDividerRatio = 133.0f / 33.0f;  // Calculated: (100k + 33k) / 33k
constexpr float kMotorMaxVolts = 7.2f;           // 6 V motors on 2S: average voltage capped (BOM.md motor choice)
constexpr float kBattFullV = 8.4f;               // 2 x 4.2 V
constexpr float kBattWarnV = 6.8f;               // 3.4 V per cell: beep, keep driving
constexpr float kBattCutoffV = 6.4f;             // 3.2 V per cell (rover.json cell_cutoff_v): stop motors
constexpr float kBattRecoverV = 7.0f;            // cut-off clears only above this (cells must be recharged)
constexpr float kBattAbsentV = 5.0f;             // below this: switch off, running on USB only
constexpr uint32_t kBattTripMs = 2000;           // voltage must stay low this long (motor start sags are short)

// --- Motor driver PWM (Cytron MDD3A accepts up to 20 kHz, Supplier-published) ---
constexpr uint32_t kPwmHz = 20000;
constexpr uint8_t kPwmBits = 10;
constexpr int kPwmMax = (1 << kPwmBits) - 1;

// --- Encoder and wheel ---
// 11 pulses per motor turn per channel (rover.json, Assumption) x 4 edges x gear ratio 34 (Assumption for the
// 170 rpm variant). Measure with the console `cal` command: turn one wheel 10 turns by hand.
constexpr float kDefaultCountsPerRev = 11.0f * 4.0f * 34.0f;
constexpr float kMinCountsPerRev = 200.0f;
constexpr float kMaxCountsPerRev = 20000.0f;
constexpr float kWheelDiameterM = 0.065f;  // rover.json

// --- Control loop and safety ---
constexpr uint32_t kTickMs = 20;           // 50 Hz scan
constexpr float kRampVoltsPerS = 14.4f;    // 0 to full 7.2 V in 0.5 s (soft start)
constexpr uint32_t kDriveDefaultMs = 1000; // console drive / motor commands run this long by default
constexpr uint32_t kDriveMaxMs = 5000;     // and never longer
constexpr uint32_t kRemoteHoldMs = 300;    // a remote (rc) must resend at least every 300 ms or the robot stops

}  // namespace rover

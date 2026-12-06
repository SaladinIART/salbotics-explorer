// Explorer 6 commissioning helpers (CP-V8c; D-045, E6_COMMISSIONING.md gaps G1-G7), host-testable: the arithmetic
// behind `cal`, `bstep`, `cscale`, `asign`, `level`, `izero` and the per-wheel counts, kept out of the Arduino file
// so each can be checked on the PC.
//
// PLC view: the commissioning screen of a drive. Each command reads a live value, checks it against a window, and
// only then writes the parameter (and sends it to the drive board). Out of the window, nothing is written.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "drive_link.h"

namespace rover {
namespace commission {

constexpr int kWheels6 = link::kWheels6;

// ---------------------------------------------------------------- G1, G7: counts a wheel turn, raw counts
constexpr int32_t kCprMin = 1000, kCprMax = 20000;    // Design (G1): any 37D / 25D gearbox fits; 4480 is the 70:1
// Counts per turn from a hand-turn of `turns` whole turns; 0 = outside the window (nothing saved).
inline uint16_t cpr_from_turns(int32_t counts, float turns) {
  if (turns < 1.0f) return 0;
  const float c = fabsf((float)counts) / turns;
  if (c < kCprMin || c > kCprMax) return 0;
  return (uint16_t)lroundf(c);
}
// Wheel codes in link order (rear-left, middle-left, front-left, rear-right, middle-right, front-right).
inline const char* wheel6_code(int i) {
  static const char* const k[kWheels6] = {"rl", "ml", "fl", "rr", "mr", "fr"};
  return i >= 0 && i < kWheels6 ? k[i] : "?";
}
inline int parse_wheel6(const char* s) {
  if (!s) return -1;
  for (int i = 0; i < kWheels6; ++i)
    if (!strcmp(s, wheel6_code(i))) return i;
  return -1;
}
// G7: the six raw counts since the last `zero`.
class WheelZero {
 public:
  void zero(const int32_t counts[kWheels6]) {
    for (int i = 0; i < kWheels6; ++i) off_[i] = counts[i];
  }
  int32_t since(const int32_t counts[kWheels6], int i) const { return counts[i] - off_[i]; }

 private:
  int32_t off_[kWheels6] = {};
};

// ---------------------------------------------------------------- G2: one-wheel speed step on the drive board
constexpr float kStepMaxRpm = 250.0f;            // Design: over the 37D 70:1's 150 rpm no-load, so a pinned step shows
constexpr uint32_t kStepDefaultMs = 3000, kStepMaxMs = 10000;
constexpr uint32_t kStepRowMs = 10;             // Design: the drive board's Status rate (100 Hz)
constexpr uint32_t kStepFromMs = 1000;           // Design: with a start speed, held this long before the step

// bstep <wheel> <rpm> [ms] [from]: `from` rpm for 1 s (if given), then `rpm` for `ms`, then 0. The others stay at 0.
class BoardStep {
 public:
  void start(int wheel, float rpm, uint32_t ms, float from_rpm) {
    wheel_ = wheel;
    rpm_ = rpm;
    from_ = from_rpm;
    end_ms_ = (from_rpm != 0.0f ? kStepFromMs : 0) + ms;
    t_ms_ = 0;
    rows_ = 0;
    active_ = true;
  }
  // CP-V11d (F5): the CSV's time, one Status row every 10 ms (100 Hz), not the brain's 20 ms scan (rows repeated it)
  uint32_t next_row_ms() { return kStepRowMs * rows_++; }
  void stop() { active_ = false; }
  bool active() const { return active_; }
  int wheel() const { return wheel_; }
  uint32_t t_ms() const { return t_ms_; }
  // The target rpm now (for the CSV) and the step's time; false once it has ended.
  bool step(uint32_t dt_ms, float target_rpm[kWheels6]) {
    for (int i = 0; i < kWheels6; ++i) target_rpm[i] = 0.0f;
    if (!active_) return false;
    t_ms_ += dt_ms;
    if (t_ms_ >= end_ms_) {
      active_ = false;
      return false;
    }
    target_rpm[wheel_] = target();
    return true;
  }
  float target() const {
    if (!active_) return 0.0f;
    return (from_ != 0.0f && t_ms_ < kStepFromMs) ? from_ : rpm_;
  }

 private:
  bool active_ = false;
  int wheel_ = 0;
  float rpm_ = 0.0f, from_ = 0.0f;
  uint32_t t_ms_ = 0, end_ms_ = 0, rows_ = 0;
};
// The volts the board applied, rebuilt from its model current: V = I R + Ke rpm (exact while the model holds).
inline float applied_volts(const link::Status& s, int w) {
  const link::MotorModel m;
  const float rpm = s.wheel_rpm_x10[w] / 10.0f;
  return s.current_ma[w] / 1000.0f * m.r_ohm() + m.ke_v_per_rpm() * rpm;
}
inline const char* step_header() { return "t_ms,target_rpm,rpm,volts,current_a"; }
// One CSV row per Status frame (100 Hz). Returns the length written.
inline int step_row(char* out, int n, uint32_t t_ms, float target_rpm, const link::Status& s, int w) {
  return snprintf(out, n, "%lu,%.0f,%.1f,%.2f,%.3f", (unsigned long)t_ms, target_rpm, s.wheel_rpm_x10[w] / 10.0f,
                  applied_volts(s, w), s.current_ma[w] / 1000.0f);
}

// ---------------------------------------------------------------- G3: servo scale per corner
constexpr float kServoBuiltinUsPerDeg = 1000.0f / 90.0f;   // as drive_core.h kServoUsPerDeg (a test checks)
constexpr float kScaleMin = 8.0f, kScaleMax = 14.0f;   // Design: the C9 window (10.0-12.2) with room to record a bad one
inline uint16_t scale_x100(float us_per_deg) {
  if (us_per_deg < kScaleMin || us_per_deg > kScaleMax) return 0;
  return (uint16_t)lroundf(us_per_deg * 100.0f);
}

// ---------------------------------------------------------------- G6: current zero
constexpr int16_t kIzeroMaxMa = 200;   // Design: over 0.2 A with nothing running is a load, not an offset (card C5)
// New offset from the reading now (offset already subtracted) and the old offset; false = refused.
inline bool izero_offset(int16_t reading_ma, int16_t old_offset, int16_t* out) {
  const int32_t v = (int32_t)old_offset + reading_ma;
  if (v > kIzeroMaxMa || v < -kIzeroMaxMa) return false;
  *out = (int16_t)v;
  return true;
}

// ---------------------------------------------------------------- G5: the saved level
constexpr int kLevelSamples = 25;               // Design: 0.5 s at 50 Hz, as the start-up level (kTiltLevelSamples)
constexpr float kLevelCheckDeg = 5.0f;          // Design: start-up gravity this far off the saved level = a message
// Averages the gravity direction over 25 still readings.
class LevelTaker {
 public:
  void reset() {
    n_ = 0;
    g_[0] = g_[1] = g_[2] = 0.0f;
  }
  // Returns true on the reading that completes it.
  bool add(float ax, float ay, float az) {
    const float m = sqrtf(ax * ax + ay * ay + az * az);
    if (m < 0.5f || done()) return false;
    g_[0] += ax / m;
    g_[1] += ay / m;
    g_[2] += az / m;
    return ++n_ == kLevelSamples;
  }
  bool done() const { return n_ >= kLevelSamples; }
  void ref(float out[3]) const {
    const float m = sqrtf(g_[0] * g_[0] + g_[1] * g_[1] + g_[2] * g_[2]);
    for (int i = 0; i < 3; ++i) out[i] = m > 0.0f ? g_[i] / m : 0.0f;
  }

 private:
  int n_ = 0;
  float g_[3] = {};
};
// The angle between two gravity directions, deg.
inline float angle_between_deg(const float a[3], const float b[3]) {
  const float na = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const float nb = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  if (na <= 0.0f || nb <= 0.0f) return 0.0f;
  float c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
  c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
  return acosf(c) * 180.0f / (float)M_PI;
}

// ---------------------------------------------------------------- saved settings from an older firmware
// The brain saves Config as one block; a block of another length is from an older firmware and is not used.
inline bool saved_block_fits(size_t stored_len) { return stored_len == sizeof(link::Config); }

}  // namespace commission
}  // namespace rover

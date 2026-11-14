// Rover base CP-7: drive logic, host-testable (no Arduino calls).
// PLC view: MotionGuard = a hold-to-run timer that every motion command re-triggers; Ramp = a soft starter.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_chassis.h"
#include "rover_config.h"

namespace rover {

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Skid steering: speed and turn in percent (-100..100) -> left and right in percent.
// Turn > 0 turns right (left side faster). If a side would pass 100 %, both are scaled down together so the
// curve keeps its shape.
inline void mix(float speed_pct, float turn_pct, float* left_pct, float* right_pct) {
  float l = clampf(speed_pct, -100, 100) + clampf(turn_pct, -100, 100);
  float r = clampf(speed_pct, -100, 100) - clampf(turn_pct, -100, 100);
  const float m = fmaxf(fabsf(l), fabsf(r));
  if (m > 100.0f) {
    l *= 100.0f / m;
    r *= 100.0f / m;
  }
  *left_pct = l;
  *right_pct = r;
}

// Percent of the motor voltage cap -> volts.
inline float pct_to_volts(float pct) { return clampf(pct, -100, 100) / 100.0f * kMotorMaxVolts; }

// Average motor voltage -> PWM duty (-1..1). The 7.2 V cap holds whatever the battery voltage: on a full
// 8.4 V battery the duty never passes 7.2 / 8.4 = 86 %. No battery -> 0.
inline float volts_to_duty(float volts, float vbat) {
  if (vbat < kBattAbsentV) return 0.0f;
  const float v = clampf(volts, -kMotorMaxVolts, kMotorMaxVolts);
  return clampf(v / vbat, -1.0f, 1.0f);
}

// Cytron MDD3A, one channel: A = PWM and B = 0 forward, A = 0 and B = PWM reverse, both 0 = brake.
struct PinPwm {
  int a;
  int b;
};
inline PinPwm mdd3a(float duty, bool invert) {
  if (invert) duty = -duty;
  const int n = (int)lroundf(fabsf(clampf(duty, -1.0f, 1.0f)) * kPwmMax);
  if (n == 0) return {0, 0};
  return duty > 0 ? PinPwm{n, 0} : PinPwm{0, n};
}

// Limits how fast a wheel voltage may change (soft start). Stopping is immediate: reset() to 0.
class Ramp {
 public:
  float step(float target, float dt_s) {
    const float max_step = kRampVoltsPerS * dt_s;
    value_ += clampf(target - value_, -max_step, max_step);
    return value_;
  }
  void reset() { value_ = 0.0f; }
  float value() const { return value_; }

 private:
  float value_ = 0.0f;
};

// Every motion command must say how long it holds. When the hold runs out with no new command, motion stops:
// a console command ends on time, and a remote that goes quiet (lost link) stops within kRemoteHoldMs.
class MotionGuard {
 public:
  void command(uint32_t now_ms, uint32_t hold_ms) {
    since_ms_ = now_ms;
    hold_ms_ = hold_ms;
    active_ = true;
  }
  // Call every scan. Returns true while motion is allowed; false once the hold has run out.
  bool allowed(uint32_t now_ms) {
    if (active_ && now_ms - since_ms_ >= hold_ms_) {  // unsigned subtraction survives the millis() wrap
      active_ = false;
      timed_out_ = true;
    }
    return active_;
  }
  void stop() { active_ = false; }
  // True once after a hold ran out (so the firmware can print "stopped: no command").
  bool take_timeout() {
    const bool t = timed_out_;
    timed_out_ = false;
    return t;
  }

 private:
  uint32_t since_ms_ = 0;
  uint32_t hold_ms_ = 0;
  bool active_ = false;
  bool timed_out_ = false;
};

// Encoder counts over a time -> wheel rpm.
inline float counts_to_rpm(int32_t counts, float dt_s, float counts_per_rev) {
  if (dt_s <= 0.0f || counts_per_rev <= 0.0f) return 0.0f;
  return (float)counts / counts_per_rev * 60.0f / dt_s;
}
inline float rpm_to_mps(float rpm) { return rpm / 60.0f * (float)M_PI * wheel_d_m(); }   // CP-O3: active chassis

// Counts per wheel turn from a hand-turn calibration (turn one wheel `turns` times). Returns 0 if the result is
// outside the sensible range (wrong wheel, encoder not counting, typo).
inline float calibrate_counts_per_rev(int32_t counts, float turns) {
  if (turns <= 0.0f) return 0.0f;
  const float c = fabsf((float)counts) / turns;
  return (c >= kMinCountsPerRev && c <= kMaxCountsPerRev) ? c : 0.0f;
}

}  // namespace rover

// Rover base CP-7: self-test, host-testable. The manual (CP-8) prints the same expected ranges and fixes.
//
// Wheels off the ground (robot on its stand). Steps:
//   1. motor pack voltage at rest (D-025: the INA219 reading; the control pack is shown at start-up)
//   2. each wheel forward, then reverse, at a fixed 3.6 V: speed, direction and "did another wheel move?"
//   3. motor pack sag under load
// The firmware calls step() every scan with the battery voltage and the 4 encoder totals; step() returns the
// voltage for each wheel. Results appear one at a time; the firmware prints each new one.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rover_config.h"
#include "rover_drive.h"

namespace rover {

// Expected values (Assumptions until CP-9 measures the prototype)
constexpr float kTestVolts = 3.6f;      // half the 7.2 V cap
constexpr float kTestRpmLo = 60.0f;     // nominal 170 rpm x 3.6 / 6 V = 102 rpm (Calculated from the listing)
constexpr float kTestRpmHi = 140.0f;    // +-40 % until CP-9
constexpr float kStillRpm = 5.0f;       // below this a wheel counts as not turning
constexpr float kCrossFraction = 0.2f;  // another wheel turning more than 20 % of the tested one = cables crossed
constexpr float kMaxSagV = 0.8f;        // battery may drop this much with one motor running
constexpr uint32_t kSpinupMs = 400;
constexpr uint32_t kMeasureMs = 600;
constexpr uint32_t kPauseMs = 300;

enum class Hint : uint8_t {
  kNone,
  kNoBattery,     // switch off or no cells
  kBatteryLow,    // charge the cells
  kBatteryHigh,   // above 8.4 V: wrong cells or divider
  kNoCounts,      // nothing counted at all
  kOtherWheel,    // tested wheel still, another one counted
  kBackwards,     // counted the wrong way
  kCrossed,       // tested wheel and another one both counted
  kTooSlow,
  kTooFast,
  kSag,           // battery dropped too far under load
};

struct TestResult {
  char name[28];
  bool pass;
  float value;
  float lo, hi;  // expected range, same sign as value
  const char* unit;
  Hint hint;
  int8_t other;  // the other wheel for kOtherWheel / kCrossed, else -1
};

// Judges one wheel run. delta = counts of all 4 wheels during the measure window (already in "forward" sign).
inline TestResult judge_wheel(int w, int dir, const int32_t delta[kWheels], float dt_s, float counts_per_rev) {
  TestResult r{};
  snprintf(r.name, sizeof r.name, "%s %s", wheel_name(w), dir > 0 ? "forward" : "reverse");
  r.unit = "rpm";
  const float lo = kTestRpmLo * test_rpm_scale(), hi = kTestRpmHi * test_rpm_scale();   // CP-O3: the chassis' motor
  r.lo = dir > 0 ? lo : -hi;
  r.hi = dir > 0 ? hi : -lo;
  r.other = -1;
  float rpm[kWheels];
  int worst = -1;
  for (int i = 0; i < kWheels; ++i) {
    rpm[i] = counts_to_rpm(delta[i], dt_s, counts_per_rev);
    if (i != w && (worst < 0 || fabsf(rpm[i]) > fabsf(rpm[worst]))) worst = i;
  }
  r.value = rpm[w];
  const float own = fabsf(rpm[w]);
  const float other = fabsf(rpm[worst]);
  const float signed_speed = rpm[w] * (float)dir;
  if (own < kStillRpm) {
    r.hint = other >= kStillRpm ? Hint::kOtherWheel : Hint::kNoCounts;
    if (r.hint == Hint::kOtherWheel) r.other = (int8_t)worst;
  } else if (signed_speed < 0) {
    r.hint = Hint::kBackwards;
  } else if (other > kCrossFraction * own) {
    r.hint = Hint::kCrossed;
    r.other = (int8_t)worst;
  } else if (signed_speed < lo) {
    r.hint = Hint::kTooSlow;
  } else if (signed_speed > hi) {
    r.hint = Hint::kTooFast;
  } else {
    r.hint = Hint::kNone;
  }
  r.pass = r.hint == Hint::kNone;
  return r;
}

inline TestResult judge_battery(float vbat) {
  TestResult r{};
  snprintf(r.name, sizeof r.name, "motor pack at rest");
  r.unit = "V";
  r.value = vbat;
  r.lo = kBattCutoffV;
  r.hi = kBattFullV + 0.1f;  // 0.1 V for the divider and ADC tolerance
  r.other = -1;
  if (vbat < kBattAbsentV) r.hint = Hint::kNoBattery;
  else if (vbat < r.lo) r.hint = Hint::kBatteryLow;
  else if (vbat > r.hi) r.hint = Hint::kBatteryHigh;
  else r.hint = Hint::kNone;
  r.pass = r.hint == Hint::kNone;
  return r;
}

inline TestResult judge_sag(float v_start, float v_min) {
  TestResult r{};
  snprintf(r.name, sizeof r.name, "motor pack under load");
  r.unit = "V";
  r.value = v_min;
  r.lo = v_start - kMaxSagV;
  r.hi = v_start + 0.1f;
  r.other = -1;
  r.hint = v_min < r.lo ? Hint::kSag : Hint::kNone;
  r.pass = r.hint == Hint::kNone;
  return r;
}

// What to do about a failed result, in words a student can act on.
inline const char* hint_text(Hint h) {
  switch (h) {
    case Hint::kNone: return "";
    case Hint::kNoBattery: return "Motor pack not seen. Turn the motor switch on, check its cells and the fuse. Motor tests skipped.";
    case Hint::kBatteryLow: return "Charge the motor pack cells (both to 4.2 V) and run the test again. Motor tests skipped.";
    case Hint::kBatteryHigh: return "Too high for 2 cells. Check the motor pack and the INA219 monitor (U3).";
    case Hint::kNoCounts: return "If the wheel did not turn: check the motor wires, the driver and its power. "
                                 "If it turned: check the encoder cable (3.3 V, GND, A, B).";
    case Hint::kOtherWheel: return "The wrong wheel moved or counted: the motor or encoder cables of these two "
                                   "wheels are swapped. Watch which wheel turns.";
    case Hint::kBackwards: return "Counted backwards. If the wheel turned backwards, swap its 2 motor wires at the "
                                  "driver. If it turned forwards, swap the encoder A and B wires.";
    case Hint::kCrossed: return "Another wheel counted too: encoder wires crossed or touching between these two ports.";
    case Hint::kTooSlow: return "Too slow: wheel rubbing, stiff gearbox, loose coupler, or the counts-per-turn "
                                "setting is wrong (run cal).";
    case Hint::kTooFast: return "Too fast: wrong motor variant (280 rpm?) or the counts-per-turn setting is wrong "
                                "(run cal).";
    case Hint::kSag: return "Motor pack dropped too far: weak or flat cells, a loose battery wire or a bad fuse holder.";
  }
  return "";
}

// "PASS  front-left forward      102.3 rpm  (expected 60.0 to 140.0 rpm)"
inline int format_result(const TestResult& r, char* buf, size_t n) {
  const char* other = r.other >= 0 ? wheel_name(r.other) : "";
  return snprintf(buf, n, "%s  %-22s %7.1f %-3s (expected %.1f to %.1f %s)%s%s", r.pass ? "PASS" : "FAIL", r.name,
                  r.value, r.unit, r.lo, r.hi, r.unit, r.other >= 0 ? "  other wheel: " : "", other);
}

class SelfTest {
 public:
  static constexpr int kMaxResults = 2 + 2 * kWheels;

  void start(uint32_t now_ms, float counts_per_rev) {
    *this = SelfTest();
    cpr_ = counts_per_rev;
    phase_ = Phase::kBattery;
    since_ = now_ms;
  }
  void abort() { phase_ = Phase::kIdle; aborted_ = true; }
  bool running() const { return phase_ != Phase::kIdle; }
  bool aborted() const { return aborted_; }
  bool finished() const { return !running() && n_ > 0 && !aborted_; }

  // counts: running totals of the 4 encoders in "forward" sign. volts_out: voltage request per wheel.
  void step(uint32_t now_ms, float vbat, const int32_t counts[kWheels], float volts_out[kWheels]) {
    for (int i = 0; i < kWheels; ++i) volts_out[i] = 0.0f;
    const uint32_t t = now_ms - since_;
    switch (phase_) {
      case Phase::kIdle:
        return;
      case Phase::kBattery: {
        add(judge_battery(vbat));
        if (!results_[0].pass) {
          phase_ = Phase::kIdle;
          return;
        }
        v_start_ = v_min_ = vbat;
        wheel_ = 0;
        dir_ = 1;
        next(Phase::kSpinup, now_ms);
        break;
      }
      case Phase::kSpinup:
        volts_out[wheel_] = kTestVolts * (float)dir_;
        if (t >= kSpinupMs) {
          for (int i = 0; i < kWheels; ++i) start_counts_[i] = counts[i];
          next(Phase::kMeasure, now_ms);
        }
        break;
      case Phase::kMeasure:
        volts_out[wheel_] = kTestVolts * (float)dir_;
        if (vbat < v_min_) v_min_ = vbat;
        if (t >= kMeasureMs) {
          int32_t d[kWheels];
          for (int i = 0; i < kWheels; ++i) d[i] = counts[i] - start_counts_[i];
          add(judge_wheel(wheel_, dir_, d, (float)t / 1000.0f, cpr_));
          volts_out[wheel_] = 0.0f;
          next(Phase::kPause, now_ms);
        }
        break;
      case Phase::kPause:
        if (t >= kPauseMs) {
          if (dir_ > 0) {
            dir_ = -1;
          } else {
            dir_ = 1;
            ++wheel_;
          }
          if (wheel_ >= kWheels) {
            add(judge_sag(v_start_, v_min_));
            phase_ = Phase::kIdle;
          } else {
            next(Phase::kSpinup, now_ms);
          }
        }
        break;
    }
  }

  // Wheel being tested and its direction, for the "watch the front-left wheel" prompt (-1 if none).
  int wheel_under_test() const {
    return (phase_ == Phase::kSpinup || phase_ == Phase::kMeasure) ? wheel_ : -1;
  }
  int direction() const { return dir_; }
  int count() const { return n_; }
  const TestResult& result(int i) const { return results_[i]; }
  int failures() const {
    int f = 0;
    for (int i = 0; i < n_; ++i) f += results_[i].pass ? 0 : 1;
    return f;
  }

 private:
  enum class Phase : uint8_t { kIdle, kBattery, kSpinup, kMeasure, kPause };
  void next(Phase p, uint32_t now_ms) {
    phase_ = p;
    since_ = now_ms;
  }
  void add(const TestResult& r) {
    if (n_ < kMaxResults) results_[n_++] = r;
  }

  Phase phase_ = Phase::kIdle;
  uint32_t since_ = 0;
  float cpr_ = kDefaultCountsPerRev;
  int wheel_ = 0;
  int dir_ = 1;
  int32_t start_counts_[kWheels] = {0, 0, 0, 0};
  float v_start_ = 0.0f, v_min_ = 0.0f;
  TestResult results_[kMaxResults] = {};
  int n_ = 0;
  bool aborted_ = false;
};

}  // namespace rover

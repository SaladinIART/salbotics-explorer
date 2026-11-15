// Rover line follower pack (CP-10): calibration, line position and PID steering, host-testable.
// Sensors: 4 IR modules on the front bracket, 20 mm apart, read by an ADS1115 over I2C (cad/rover/build_line_pack.py).
// PLC view: calibration = scaling each analogue input from its raw span to 0-1; the follower = a PID loop whose
// process value is the line position (mm) and whose output is the steering (turn %).
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_drive.h"

namespace rover {

constexpr int kLineSensors = 4;
// Sensor positions across the robot, mm, left positive (sensor 0 is the leftmost). From the CAD.
constexpr float kLineY[kLineSensors] = {30.0f, 10.0f, -10.0f, -30.0f};
constexpr float kLineEdgeMm = 40.0f;      // position reported when the line was last seen past the outer sensor
constexpr float kLineFoundSum = 0.35f;    // sum of the 4 normalised readings: below this, no line under the bar
constexpr float kLineCrossSum = 3.2f;     // above this, all sensors see black (a crossing): hold the last position
constexpr int32_t kLineMinSpan = 1500;    // ADS1115 counts (0.19 V): less span after calibration = sensor not seeing
constexpr uint32_t kLineLostMs = 500;     // line not seen this long: stop
constexpr uint32_t kLineCalMs = 4000;     // calibration spin time
constexpr float kLineCalTurnPct = 30.0f;  // calibration spin speed

// Scales one sensor from raw counts to 0 (background) .. 1 (line), whichever way round the module reads.
struct LineSensorCal {
  int32_t lo = 0, hi = 1;
  bool line_is_high = true;  // false when the module reads lower over black
  bool ok = false;

  float normalise(int32_t raw) const {
    if (!ok) return 0.0f;
    float n = (float)(raw - lo) / (float)(hi - lo);
    n = clampf(n, 0.0f, 1.0f);
    return line_is_high ? n : 1.0f - n;
  }
};

// Collects min, max and mean while the robot spins over the line. The background (paper) is seen far more often
// than the line, so the mean sits near the background end: that tells which way the module reads.
class LineCalibrator {
 public:
  void reset() { *this = LineCalibrator(); }
  void add(const int32_t raw[kLineSensors]) {
    for (int i = 0; i < kLineSensors; ++i) {
      if (n_ == 0 || raw[i] < lo_[i]) lo_[i] = raw[i];
      if (n_ == 0 || raw[i] > hi_[i]) hi_[i] = raw[i];
      sum_[i] += raw[i];
    }
    ++n_;
  }
  // Returns how many sensors calibrated well (span at least kLineMinSpan).
  int finish(LineSensorCal out[kLineSensors]) const {
    int good = 0;
    for (int i = 0; i < kLineSensors; ++i) {
      LineSensorCal c;
      c.lo = lo_[i];
      c.hi = hi_[i];
      c.ok = n_ > 0 && hi_[i] - lo_[i] >= kLineMinSpan;
      const double mean = n_ ? sum_[i] / (double)n_ : 0.0;
      c.line_is_high = mean < 0.5 * ((double)lo_[i] + (double)hi_[i]);
      if (!c.ok) c.hi = c.lo + 1;
      out[i] = c;
      good += c.ok;
    }
    return good;
  }
  int samples() const { return n_; }

 private:
  int32_t lo_[kLineSensors] = {}, hi_[kLineSensors] = {};
  double sum_[kLineSensors] = {};
  int n_ = 0;
};

// Weighted average of the sensor positions: where the line is under the bar, mm, left positive.
class LineEstimator {
 public:
  struct Reading {
    float position_mm;
    bool found;     // some sensor sees the line
    bool crossing;  // every sensor sees black
    float sum;
  };
  Reading update(const float n[kLineSensors]) {
    float s = 0.0f, w = 0.0f;
    for (int i = 0; i < kLineSensors; ++i) {
      s += n[i];
      w += n[i] * kLineY[i];
    }
    Reading r{last_, s >= kLineFoundSum, s >= kLineCrossSum, s};
    if (r.found && !r.crossing) {
      r.position_mm = w / s;
      last_ = r.position_mm;
    } else if (!r.found) {
      r.position_mm = last_ >= 0.0f ? kLineEdgeMm : -kLineEdgeMm;  // lost: assume it left on the side last seen
    }
    return r;
  }
  void reset() { last_ = 0.0f; }

 private:
  float last_ = 0.0f;
};

struct LineGains {
  float kp = 1.6f;    // turn % per mm of error
  float ki = 0.0f;    // turn % per mm·s
  float kd = 0.10f;   // turn % per mm/s
};

// PID steering. Error = line position (line to the left -> positive -> turn left, which is a negative turn).
// Slows down while the error is large, so curves are taken slower than straights.
class LineFollower {
 public:
  enum class State : uint8_t { kIdle, kFollowing, kSearching, kLost };
  struct Output {
    float speed_pct;
    float turn_pct;
    State state;
  };

  void start(float speed_pct, uint32_t now_ms) {
    speed_ = clampf(speed_pct, 0.0f, 100.0f);
    state_ = State::kFollowing;
    integ_ = 0.0f;
    have_prev_ = false;
    seen_ms_ = now_ms;
    est_.reset();
  }
  void stop() { state_ = State::kIdle; }
  float speed_pct() const { return speed_; }   // CP-T2: a stuck recovery restarts at it
  void set_gains(const LineGains& g) { g_ = g; }
  const LineGains& gains() const { return g_; }
  State state() const { return state_; }
  float last_error() const { return err_; }

  Output step(const float n[kLineSensors], float dt_s, uint32_t now_ms) {
    if (state_ == State::kIdle || state_ == State::kLost) return {0.0f, 0.0f, state_};
    const LineEstimator::Reading r = est_.update(n);
    if (r.found) {
      seen_ms_ = now_ms;
      state_ = State::kFollowing;
    } else if (now_ms - seen_ms_ >= kLineLostMs) {
      state_ = State::kLost;
      return {0.0f, 0.0f, state_};
    } else {
      state_ = State::kSearching;
    }
    err_ = r.position_mm;
    float deriv = 0.0f;
    if (have_prev_ && dt_s > 0.0f) deriv = (err_ - prev_) / dt_s;
    prev_ = err_;
    have_prev_ = true;
    if (g_.ki > 0.0f) {
      integ_ = clampf(integ_ + err_ * dt_s, -50.0f / g_.ki, 50.0f / g_.ki);  // integral never asks for more than 50 %
    }
    const float u = g_.kp * err_ + g_.ki * integ_ + g_.kd * deriv;
    const float turn = clampf(-u, -100.0f, 100.0f);
    const float slow = 1.0f - 0.5f * clampf(fabsf(err_) / 30.0f, 0.0f, 1.0f);
    return {speed_ * slow, turn, state_};
  }

 private:
  LineGains g_;
  LineEstimator est_;
  State state_ = State::kIdle;
  float speed_ = 0.0f;
  float integ_ = 0.0f, prev_ = 0.0f, err_ = 0.0f;
  bool have_prev_ = false;
  uint32_t seen_ms_ = 0;
};

// ADS1115 single-shot read of input `ch` against GND, +-4.096 V range, 860 samples/s, comparator off.
// Write this to register 1 (config), wait at least 1.2 ms, then read register 0 (signed 16-bit result).
inline uint16_t ads1115_config(int ch) {
  return (uint16_t)(0x8000u                         // OS: start one conversion
                    | (uint16_t)((4 + ch) & 7) << 12  // MUX: AINch against GND
                    | 0x0200u                         // PGA: +-4.096 V (0.125 mV per count)
                    | 0x0100u                         // MODE: single shot
                    | 0x00E0u                         // DR: 860 samples/s
                    | 0x0003u);                       // comparator off
}

}  // namespace rover

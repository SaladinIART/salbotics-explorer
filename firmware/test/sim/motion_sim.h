// Shared simulated robot for the rover motion tests and the FYP guide predictions (CP-P6, CP-P11).
// Plant (Assumptions until CP-9 on the floor): each motor reaches kRpmPerVolt x kFloorSpeedFactor x (V - 0.5 V)
// with a 80 ms lag; encoders give 1496 counts per wheel turn (integers); the robot skids 1.7x the track in a turn
// (the firmware guesses 1.5x, so the encoders alone get turns wrong); 3 % less forward travel than the wheels say;
// the gyro reads the true turn rate + 0.6 deg/s bias + noise. Same loop as main.cpp: 50 Hz scan.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_motion.h"

namespace msim {
using namespace rover;
constexpr float kDt = kTickMs / 1000.0f;
constexpr float kCpr = kDefaultCountsPerRev;
constexpr float kTrueSkid = 1.7f;
constexpr float kTrueSlip = 0.97f;
constexpr float kTrueStiction = 0.5f;
constexpr float kLag = 0.08f;
constexpr float kGyroBias = 0.0105f;   // rad/s, about 0.6 deg/s

struct Sim {
  float x = 0, y = 0, th = 0;          // true pose
  float rpm[kWheels] = {};
  float load = kFloorSpeedFactor;      // speed vs no load: 0.85 on the floor (Assumption), 1.0 with the wheels in the air
  double turns[kWheels] = {};
  uint32_t seed = 777;
  float noise() {
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 16777216.0f - 0.5f);
  }
  void step(const float volts[kWheels]) {
    for (int w = 0; w < kWheels; ++w) {
      const float v = volts[w];
      const float ss = fabsf(v) > kTrueStiction ? kRpmPerVolt * load * (v - (v > 0 ? kTrueStiction : -kTrueStiction)) : 0.0f;
      rpm[w] += (ss - rpm[w]) * kDt / kLag;
      turns[w] += rpm[w] / 60.0 * kDt;
    }
    const float vl = rpm_to_mps(0.5f * (rpm[kFL] + rpm[kRL]));
    const float vr = rpm_to_mps(0.5f * (rpm[kFR] + rpm[kRR]));
    const float v = 0.5f * (vl + vr) * kTrueSlip;
    const float om = (vr - vl) / (kTrackM * kTrueSkid);
    x += v * cosf(th + 0.5f * om * kDt) * kDt;
    y += v * sinf(th + 0.5f * om * kDt) * kDt;
    th += om * kDt;
    last_om = om;
  }
  void counts(int32_t c[kWheels]) const {
    for (int w = 0; w < kWheels; ++w) c[w] = (int32_t)floor(turns[w] * kCpr);
  }
  float gyro() { return last_om + kGyroBias + 0.004f * noise(); }
  float last_om = 0.0f;
};

// The firmware side, as main.cpp wires it.
struct Bot {
  Sim sim;
  Odometry odo;
  GyroBias bias;
  MotionPlanner plan;
  WheelSpeedPid pid[kWheels];
  Ramp ramp[kWheels];
  int32_t prev[kWheels] = {};
  bool use_gyro = true;
  uint32_t now = 0;
  float sum_rpm_err = 0.0f;
  int n_rpm_err = 0;

  void tick(bool settle = false) {
    int32_t c[kWheels];
    sim.counts(c);
    float meas[kWheels];
    bool still = true;
    for (int w = 0; w < kWheels; ++w) {
      meas[w] = counts_to_rpm(c[w] - prev[w], kDt, kCpr);
      prev[w] = c[w];
      if (fabsf(meas[w]) > 0.5f) still = false;
    }
    const float g = bias.update(sim.gyro(), still && !plan.active(), kDt);
    odo.update(c, kCpr, g, use_gyro, kDt);
    const MotionPlanner::Output o = plan.step(odo.pose(), kDt, now);
    if (!settle) last = o.result;
    float volts[kWheels];
    for (int w = 0; w < kWheels; ++w) {
      const float target = mps_to_rpm(is_left(w) ? o.left_mps : o.right_mps);
      if (!settle && o.result == MotionPlanner::Result::kRunning && fabsf(target) > 30.0f) {
        sum_rpm_err += fabsf(target - pid[w].filtered_rpm()) / fabsf(target);
        ++n_rpm_err;
      }
      volts[w] = ramp[w].step(pid[w].step(target, meas[w], kDt), kDt);
      if (o.result != MotionPlanner::Result::kRunning) ramp[w].reset();
    }
    sim.step(volts);
    now += kTickMs;
  }
  MotionPlanner::Result last = MotionPlanner::Result::kIdle;
  MotionPlanner::Result run(int max_ticks = 2000) {
    for (int i = 0; i < max_ticks; ++i) {
      tick();
      if (last == MotionPlanner::Result::kDone || last == MotionPlanner::Result::kTimeout) break;
    }
    const MotionPlanner::Result r = last;
    for (int i = 0; i < 25; ++i) tick(true);   // half a second to stop and settle
    return r;
  }
  void rest(float s) {
    for (int i = 0; i < (int)(s / kDt); ++i) tick(true);
  }
};

inline float pose_err_m(const Bot& b, float x, float y) { return hypotf(b.sim.x - x, b.sim.y - y); }
}  // namespace msim

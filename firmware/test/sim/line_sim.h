// Shared simulated line follower for the line tests and the FYP guide predictions (CP-10, CP-P11).
// Track: an oval of 19 mm black tape, two 600 mm straights joined by 250 mm-radius half circles (the lesson's
// printed track). Robot: skid steering with the base's ramp and a first-order wheel lag; sensor bar 147 mm ahead
// of the centre (CAD). Sensor: reflectance falls off over a 4 mm spot radius around the tape edge, plus noise.
// Plant numbers are Assumptions until the pack is tested on the real track. Sim::drive() is also the open-loop
// drive(speed %, turn %) plant for the wall-following prediction.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_line.h"

namespace lsim {
using namespace rover;
constexpr float kStraight = 0.60f, kRadius = 0.25f, kTape = 0.019f, kSpot = 0.004f;
constexpr float kBarX = 0.147f;       // CAD: sensor heads 147 mm ahead of the body centre
constexpr float kTrackEff = 0.30f;    // skid steering: effective track about 1.5 x the 200 mm wheel track
constexpr float kLag = 0.08f;         // wheel speed time constant, s
constexpr float kLoad = 0.85f;        // speed on the floor vs no load
constexpr float kDt = kTickMs / 1000.0f;

inline float track_distance(float px, float py) {  // distance to the oval's centreline, m
  if (fabsf(px) <= kStraight / 2) return fabsf(fabsf(py) - kRadius);
  const float cx = px > 0 ? kStraight / 2 : -kStraight / 2;
  return fabsf(hypotf(px - cx, py) - kRadius);
}

struct Sim {
  float x = 0, y = -kRadius, th = 0;  // on the bottom straight
  float vl = 0, vr = 0;
  Ramp rl, rr;
  int32_t white = 3000, black = 21000;  // ADS1115 counts (Assumption)
  uint32_t seed = 12345;
  float max_err_mm = 0;

  float noise() {  // +-1 % of the span, deterministic
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 16777216.0f - 0.5f) * 0.02f;
  }
  void sense(int32_t raw[kLineSensors]) {
    const float c = cosf(th), s = sinf(th);
    for (int i = 0; i < kLineSensors; ++i) {
      const float ly = kLineY[i] / 1000.0f;
      const float d = track_distance(x + c * kBarX - s * ly, y + s * kBarX + c * ly);
      const float on = clampf((kTape / 2 + kSpot - d) / (2 * kSpot), 0.0f, 1.0f);
      raw[i] = (int32_t)((float)white + ((float)(black - white)) * (on + noise()));
    }
    const float bar = track_distance(x + c * kBarX, y + s * kBarX) * 1000.0f;
    if (bar > max_err_mm) max_err_mm = bar;
  }
  // Drives with speed and turn in percent for one tick; returns the heading change.
  float drive(float speed, float turn) {
    float l, r;
    mix(speed, turn, &l, &r);
    const float vtl = rpm_to_mps(rl.step(pct_to_volts(l), kDt) * (102.0f / 3.6f) * kLoad);
    const float vtr = rpm_to_mps(rr.step(pct_to_volts(r), kDt) * (102.0f / 3.6f) * kLoad);
    vl += (vtl - vl) * kDt / kLag;
    vr += (vtr - vr) * kDt / kLag;
    const float v = (vl + vr) / 2, w = (vr - vl) / kTrackEff;
    x += v * cosf(th) * kDt;
    y += v * sinf(th) * kDt;
    th += w * kDt;
    return w * kDt;
  }
};

// Spins on the spot over the line like the firmware's lcal, then returns the calibration.
inline int calibrate(Sim& s, LineSensorCal cal[kLineSensors]) {
  LineCalibrator c;
  for (uint32_t t = 0; t < kLineCalMs; t += kTickMs) {
    int32_t raw[kLineSensors];
    s.sense(raw);
    c.add(raw);
    s.drive(0, kLineCalTurnPct);
  }
  for (int i = 0; i < 40; ++i) s.drive(0, 0);  // let it stop
  return c.finish(cal);
}

struct LapResult {
  float lap_s;
  float max_err_mm;
  bool lost;
};

inline LapResult run_laps(Sim& s, float speed, int laps, const LineSensorCal cal[kLineSensors],
                   const LineGains* gains = nullptr) {
  LineFollower f;
  if (gains) f.set_gains(*gains);
  f.start(speed, 0);
  float turned = 0, lap_s = -1;
  s.max_err_mm = 0;
  for (uint32_t t = 0; t < 120000; t += kTickMs) {
    int32_t raw[kLineSensors];
    float n[kLineSensors];
    s.sense(raw);
    for (int i = 0; i < kLineSensors; ++i) n[i] = cal[i].normalise(raw[i]);
    const LineFollower::Output o = f.step(n, kDt, t);
    if (o.state == LineFollower::State::kLost) return {lap_s, s.max_err_mm, true};
    turned += s.drive(o.speed_pct, o.turn_pct);
    if (lap_s < 0 && fabsf(turned) >= 2 * (float)M_PI) lap_s = t / 1000.0f;
    if (fabsf(turned) >= 2 * (float)M_PI * laps) break;
  }
  return {lap_s, s.max_err_mm, false};
}
}  // namespace lsim

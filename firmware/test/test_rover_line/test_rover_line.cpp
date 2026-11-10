// Rover CP-10: line follower against a simulated robot on a simulated printed track.
// Track: an oval of 19 mm black tape, two 600 mm straights joined by 250 mm-radius half circles (the lesson's
// printed track). Robot: skid steering with the base's ramp and a first-order wheel lag; sensor bar 147 mm ahead
// of the centre (CAD). Sensor: reflectance falls off over a 4 mm spot radius around the tape edge, plus noise.
// Plant numbers are Assumptions until the pack is tested on the real track.
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "rover_line.h"

using namespace rover;

void setUp() {}
void tearDown() {}

namespace {
constexpr float kStraight = 0.60f, kRadius = 0.25f, kTape = 0.019f, kSpot = 0.004f;
constexpr float kBarX = 0.147f;       // CAD: sensor heads 147 mm ahead of the body centre
constexpr float kTrackEff = 0.30f;    // skid steering: effective track about 1.5 x the 200 mm wheel track
constexpr float kLag = 0.08f;         // wheel speed time constant, s
constexpr float kLoad = 0.85f;        // speed on the floor vs no load
constexpr float kDt = kTickMs / 1000.0f;

float track_distance(float px, float py) {  // distance to the oval's centreline, m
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
int calibrate(Sim& s, LineSensorCal cal[kLineSensors]) {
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

LapResult run_laps(Sim& s, float speed, int laps, const LineSensorCal cal[kLineSensors]) {
  LineFollower f;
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
}  // namespace

void test_calibration_finds_span_and_polarity() {
  Sim s;
  LineSensorCal cal[kLineSensors];
  TEST_ASSERT_EQUAL_INT(4, calibrate(s, cal));
  for (int i = 0; i < kLineSensors; ++i) {
    TEST_ASSERT_TRUE(cal[i].line_is_high);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, cal[i].normalise(s.black));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, cal[i].normalise(s.white));
  }
}

void test_calibration_handles_modules_that_read_low_on_black() {
  Sim s;
  s.white = 22000;
  s.black = 2500;
  LineSensorCal cal[kLineSensors];
  TEST_ASSERT_EQUAL_INT(4, calibrate(s, cal));
  TEST_ASSERT_FALSE(cal[0].line_is_high);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, cal[0].normalise(2500));
}

void test_dead_sensor_fails_calibration() {
  LineCalibrator c;
  for (int k = 0; k < 100; ++k) {
    int32_t raw[kLineSensors] = {3000 + (k % 2) * 18000, 3000 + (k % 3) * 9000, 4000, 3000 + (k % 2) * 18000};
    c.add(raw);
  }
  LineSensorCal cal[kLineSensors];
  TEST_ASSERT_EQUAL_INT(3, c.finish(cal));
  TEST_ASSERT_FALSE(cal[2].ok);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, cal[2].normalise(30000));
}

void test_position_is_weighted_average_left_positive() {
  LineEstimator e;
  const float centre[4] = {0, 1, 1, 0}, left[4] = {1, 0, 0, 0}, between[4] = {0.5f, 0.5f, 0, 0};
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, e.update(centre).position_mm);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f, e.update(left).position_mm);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, e.update(between).position_mm);
}

void test_lost_line_reports_last_side_and_crossing_holds() {
  LineEstimator e;
  const float right[4] = {0, 0, 0.2f, 1}, none[4] = {0, 0, 0, 0}, all[4] = {1, 1, 1, 1};
  e.update(right);
  LineEstimator::Reading r = e.update(none);
  TEST_ASSERT_FALSE(r.found);
  TEST_ASSERT_EQUAL_FLOAT(-kLineEdgeMm, r.position_mm);
  r = e.update(all);
  TEST_ASSERT_TRUE(r.crossing);
  TEST_ASSERT_TRUE(r.position_mm < -20.0f);  // holds the last seen position, does not jump to 0
}

void test_steers_towards_the_line() {
  LineFollower f;
  f.start(40, 0);
  const float left[4] = {1, 0.3f, 0, 0};
  const LineFollower::Output o = f.step(left, kDt, 20);
  TEST_ASSERT_TRUE(o.turn_pct < 0);   // line on the left: turn left
  TEST_ASSERT_TRUE(o.speed_pct < 40);  // and slow down
}

void test_stops_when_line_lost_for_half_a_second() {
  LineFollower f;
  f.start(40, 0);
  const float none[4] = {0, 0, 0, 0};
  uint32_t t = 0;
  LineFollower::Output o{};
  for (; t <= 600; t += kTickMs) {
    o = f.step(none, kDt, t);
    if (o.state == LineFollower::State::kLost) break;
  }
  TEST_ASSERT_TRUE(o.state == LineFollower::State::kLost);
  TEST_ASSERT_TRUE(t >= kLineLostMs && t < kLineLostMs + 2 * kTickMs);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, f.step(none, kDt, t + 20).speed_pct);
}

void test_follows_two_laps_anticlockwise() {
  Sim s;
  LineSensorCal cal[kLineSensors];
  calibrate(s, cal);
  s.x = 0, s.y = -kRadius, s.th = 0;  // back to the start, on the line
  const LapResult r = run_laps(s, 40, 2, cal);
  printf("anticlockwise at 40 %%: lap %.1f s, worst bar error %.1f mm\n", r.lap_s, r.max_err_mm);
  TEST_ASSERT_FALSE(r.lost);
  TEST_ASSERT_TRUE(r.lap_s > 0);
  TEST_ASSERT_TRUE(r.max_err_mm < 25.0f);
}

void test_follows_two_laps_clockwise() {
  Sim s;
  LineSensorCal cal[kLineSensors];
  calibrate(s, cal);
  s.x = 0, s.y = -kRadius, s.th = (float)M_PI;  // facing the other way: right-hand curves
  const LapResult r = run_laps(s, 40, 2, cal);
  printf("clockwise at 40 %%: lap %.1f s, worst bar error %.1f mm\n", r.lap_s, r.max_err_mm);
  TEST_ASSERT_FALSE(r.lost);
  TEST_ASSERT_TRUE(r.max_err_mm < 25.0f);
}

void test_too_fast_loses_the_line_and_stops() {
  // Lesson point: there is a speed limit for given gains; past it the robot runs off and the lost-line stop acts.
  Sim s;
  LineSensorCal cal[kLineSensors];
  calibrate(s, cal);
  s.x = 0, s.y = -kRadius, s.th = 0;
  LineFollower f;
  LineGains g;
  g.kd = 0.0f;
  g.kp = 0.3f;  // far too soft
  f.set_gains(g);
  f.start(100, 0);
  bool lost = false;
  for (uint32_t t = 0; t < 20000 && !lost; t += kTickMs) {
    int32_t raw[kLineSensors];
    float n[kLineSensors];
    s.sense(raw);
    for (int i = 0; i < kLineSensors; ++i) n[i] = cal[i].normalise(raw[i]);
    const LineFollower::Output o = f.step(n, kDt, t);
    lost = o.state == LineFollower::State::kLost;
    s.drive(o.speed_pct, o.turn_pct);
  }
  TEST_ASSERT_TRUE(lost);
}

void test_ads1115_config_word() {
  TEST_ASSERT_EQUAL_HEX16(0xC3E3, ads1115_config(0));  // AIN0, +-4.096 V, single shot, 860 SPS, comparator off
  TEST_ASSERT_EQUAL_HEX16(0xF3E3, ads1115_config(3));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_calibration_finds_span_and_polarity);
  RUN_TEST(test_calibration_handles_modules_that_read_low_on_black);
  RUN_TEST(test_dead_sensor_fails_calibration);
  RUN_TEST(test_position_is_weighted_average_left_positive);
  RUN_TEST(test_lost_line_reports_last_side_and_crossing_holds);
  RUN_TEST(test_steers_towards_the_line);
  RUN_TEST(test_stops_when_line_lost_for_half_a_second);
  RUN_TEST(test_follows_two_laps_anticlockwise);
  RUN_TEST(test_follows_two_laps_clockwise);
  RUN_TEST(test_too_fast_loses_the_line_and_stops);
  RUN_TEST(test_ads1115_config_word);
  return UNITY_END();
}

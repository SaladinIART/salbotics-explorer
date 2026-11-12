// Rover CP-P6: speed PID, odometry with gyro fusion, and go / turn moves against a simulated robot.
// Plant (Assumptions until CP-9 on the floor): each motor reaches kRpmPerVolt x kFloorSpeedFactor x (V - 0.5 V)
// with a 80 ms lag; encoders give 1496 counts per wheel turn (integers); the robot skids 1.7x the track in a turn
// (the firmware guesses 1.5x, so the encoders alone get turns wrong); 3 % less forward travel than the wheels say;
// the gyro reads the true turn rate + 0.6 deg/s bias + noise. Same loop as main.cpp: 50 Hz scan.
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "rover_motion.h"

using namespace rover;

void setUp() {}
void tearDown() {}

namespace {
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
  double turns[kWheels] = {};
  uint32_t seed = 777;
  float noise() {
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 16777216.0f - 0.5f);
  }
  void step(const float volts[kWheels]) {
    for (int w = 0; w < kWheels; ++w) {
      const float v = volts[w];
      const float ss = fabsf(v) > kTrueStiction ? kRpmPerVolt * kFloorSpeedFactor * (v - (v > 0 ? kTrueStiction : -kTrueStiction)) : 0.0f;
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

float pose_err_m(const Bot& b, float x, float y) { return hypotf(b.sim.x - x, b.sim.y - y); }
}  // namespace

void test_pid_reaches_and_holds_a_wheel_speed() {
  Sim s;
  WheelSpeedPid pid;
  int32_t prev = 0;
  float err_late = 0.0f;
  for (int i = 0; i < 100; ++i) {   // 2 s at 100 rpm
    int32_t c[kWheels];
    s.counts(c);
    const float meas = counts_to_rpm(c[0] - prev, kDt, kCpr);
    prev = c[0];
    const float v = pid.step(100.0f, meas, kDt);
    const float volts[kWheels] = {v, v, v, v};
    s.step(volts);
    if (i > 50) err_late = fmaxf(err_late, fabsf(s.rpm[0] - 100.0f));
  }
  TEST_ASSERT_LESS_THAN_FLOAT(4.0f, err_late);          // within 4 rpm after 1 s
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.step(0.0f, 50.0f, kDt));   // zero target: 0 V at once
}

void test_pid_does_not_wind_up_when_asked_for_too_much() {
  WheelSpeedPid pid;
  for (int i = 0; i < 500; ++i) pid.step(400.0f, 170.0f, kDt);   // impossible target for 10 s
  const float v = pid.step(100.0f, 170.0f, kDt);                  // then a normal target, still going fast
  TEST_ASSERT_LESS_THAN_FLOAT(kMotorMaxVolts, v);                 // output drops at once, not after unwinding
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(kMotorMaxVolts, fabsf(pid.step(400.0f, 0.0f, kDt)));
}

void test_odometry_straight_and_spin() {
  Odometry o;
  int32_t c[kWheels] = {};
  o.update(c, kCpr, 0, false, kDt);
  const int32_t one_m = (int32_t)lroundf(1.0f / ((float)M_PI * kWheelDiameterM) * kCpr);
  for (int w = 0; w < kWheels; ++w) c[w] = one_m;
  o.update(c, kCpr, 0, false, kDt);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 1.0f, o.pose().x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, o.pose().y);
  // spin left on the spot: right side forward, left back. Encoders alone use the skid factor.
  const int32_t arc = (int32_t)lroundf((float)M_PI / 2 * kTrackM * kSkidTrackFactor / 2 / ((float)M_PI * kWheelDiameterM) * kCpr);
  c[kFL] -= arc; c[kRL] -= arc; c[kFR] += arc; c[kRR] += arc;
  o.update(c, kCpr, 0, false, kDt);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, deg(o.pose().th));
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 1.0f, o.pose().x);        // a spin does not move the centre
  // with the gyro: heading = 98 % gyro
  Odometry g;
  int32_t z[kWheels] = {};
  g.update(z, kCpr, 0, true, kDt);
  g.update(z, kCpr, 1.0f, true, 0.5f);                         // gyro says 0.5 rad, encoders say 0
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.49f, g.pose().th);
}

void test_gyro_bias_is_learnt_only_at_rest() {
  GyroBias b;
  for (int i = 0; i < 50 * 5; ++i) b.update(0.012f, false, kDt);    // moving: ignore
  TEST_ASSERT_EQUAL_FLOAT(0.0f, b.bias());
  for (int i = 0; i < 50 * 5; ++i) b.update(0.012f, true, kDt);     // 5 s at rest
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.012f, b.bias());
  b.update(0.5f, true, kDt);                                        // a bump at rest: not a bias
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.012f, b.bias());
}

void test_go_50_cm_stops_on_the_mark() {
  Bot b;
  b.rest(1.0f);
  b.plan.go(50.0f, 50.0f, b.odo.pose(), b.now);
  TEST_ASSERT_TRUE(b.plan.moving_forward());
  TEST_ASSERT_TRUE(b.run() == MotionPlanner::Result::kDone);
  // odometry believes 50 cm; the floor slips 3 %, so the truth is a little short (CP-9: calibrate `cal`)
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.50f, b.odo.pose().x);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.50f, b.sim.x);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b.sim.y);
  TEST_ASSERT_LESS_THAN_FLOAT(0.10f, b.sum_rpm_err / b.n_rpm_err);   // wheels follow the profile: mean error < 10 %
}

void test_go_backwards_and_turn_both_ways() {
  Bot b;
  b.rest(1.0f);
  b.plan.go(-20.0f, 40.0f, b.odo.pose(), b.now);
  TEST_ASSERT_FALSE(b.plan.moving_forward());
  b.run();
  TEST_ASSERT_FLOAT_WITHIN(0.02f, -0.20f, b.sim.x);
  b.plan.turn(-90.0f, 40.0f, b.odo.pose(), b.now);
  b.run();
  TEST_ASSERT_FLOAT_WITHIN(4.0f, -90.0f, deg(b.sim.th));
  b.plan.turn(180.0f, 40.0f, b.odo.pose(), b.now);
  b.run();
  TEST_ASSERT_FLOAT_WITHIN(4.0f, 90.0f, deg(b.sim.th));
}

void test_square_drive_closes_with_the_gyro() {
  Bot b;
  b.rest(2.0f);   // the gyro bias is learnt while the robot waits
  for (int side = 0; side < 4; ++side) {
    b.plan.go(50.0f, 50.0f, b.odo.pose(), b.now);
    b.run();
    b.plan.turn(90.0f, 40.0f, b.odo.pose(), b.now);
    b.run();
  }
  const float gap = pose_err_m(b, 0, 0);
  const float th = deg(wrap_pi(b.sim.th));
  printf("square with gyro: back %.1f mm from the start, heading %+.1f deg; odometry says (%.1f, %.1f) mm, %+.1f deg\n",
         gap * 1000, th, b.odo.pose().x * 1000, b.odo.pose().y * 1000, deg(wrap_pi(b.odo.pose().th)));
  TEST_ASSERT_LESS_THAN_FLOAT(0.06f, gap);           // within 6 cm of the start after 2 m
  TEST_ASSERT_LESS_THAN_FLOAT(5.0f, fabsf(th));       // and within 5 deg
  // odometry knows where it is to within 4 cm (the 3 % floor slip is the main error)
  TEST_ASSERT_LESS_THAN_FLOAT(0.04f, hypotf(b.odo.pose().x - b.sim.x, b.odo.pose().y - b.sim.y));
}

void test_square_without_gyro_turns_wrong() {
  // Same square on encoders only: the skid factor is 1.5 in the firmware but 1.7 on this floor, so every 90 deg
  // turn comes out about 79 deg. This is why the FYP Pro kit has the IMU.
  Bot b;
  b.use_gyro = false;
  b.rest(1.0f);
  for (int side = 0; side < 4; ++side) {
    b.plan.go(50.0f, 50.0f, b.odo.pose(), b.now);
    b.run();
    b.plan.turn(90.0f, 40.0f, b.odo.pose(), b.now);
    b.run();
  }
  const float th = deg(wrap_pi(b.sim.th));
  printf("square without gyro: back %.1f mm from the start, heading %+.1f deg\n", pose_err_m(b, 0, 0) * 1000, th);
  TEST_ASSERT_GREATER_THAN_FLOAT(20.0f, fabsf(th));
}

void test_stuck_wheel_times_out() {
  MotionPlanner p;
  Pose still;
  p.go(50.0f, 50.0f, still, 0);
  MotionPlanner::Output o;
  uint32_t t = 0;
  for (int i = 0; i < 1000 && p.active(); ++i) {
    t += kTickMs;
    o = p.step(still, kDt, t);   // the robot never moves
  }
  TEST_ASSERT_TRUE(o.result == MotionPlanner::Result::kTimeout);
  TEST_ASSERT_TRUE(t > 4000 && t < 7000);     // 2 x the 2.3 s plan + 2 s
}

void test_twist_to_wheels() {
  float l, r;
  twist_to_wheels(0.2f, 0.0f, &l, &r);
  TEST_ASSERT_EQUAL_FLOAT(0.2f, l);
  TEST_ASSERT_EQUAL_FLOAT(0.2f, r);
  twist_to_wheels(0.0f, 1.0f, &l, &r);                        // turn left on the spot: right side forward
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f * kTrackM * kSkidTrackFactor, l);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f * kTrackM * kSkidTrackFactor, r);
  twist_to_wheels(1.0f, 2.0f, &l, &r);                        // too fast: scaled, same turn radius
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, max_wheel_mps(), fmaxf(fabsf(l), fabsf(r)));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, (1.0f + 0.3f) / (1.0f - 0.3f), r / l);   // half = 2 x 0.2 x 1.5 / 2 = 0.3
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_pid_reaches_and_holds_a_wheel_speed);
  RUN_TEST(test_pid_does_not_wind_up_when_asked_for_too_much);
  RUN_TEST(test_odometry_straight_and_spin);
  RUN_TEST(test_gyro_bias_is_learnt_only_at_rest);
  RUN_TEST(test_go_50_cm_stops_on_the_mark);
  RUN_TEST(test_go_backwards_and_turn_both_ways);
  RUN_TEST(test_square_drive_closes_with_the_gyro);
  RUN_TEST(test_square_without_gyro_turns_wrong);
  RUN_TEST(test_stuck_wheel_times_out);
  RUN_TEST(test_twist_to_wheels);
  return UNITY_END();
}

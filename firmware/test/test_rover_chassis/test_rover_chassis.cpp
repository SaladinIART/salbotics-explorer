// CP-O3: the chassis setting (wheel size, motor, counts per turn), the tilt guard and the wheel-slip detector.
#include <math.h>
#include <string.h>
#include <unity.h>

#include "rover_chassis.h"
#include "rover_console.h"
#include "rover_job.h"
#include "rover_odom.h"
#include "rover_selftest.h"
#include "rover_speed.h"

using namespace rover;

void setUp() { set_chassis(ChassisType::kStandard); }
void tearDown() { set_chassis(ChassisType::kStandard); }

void test_standard_chassis_is_unchanged() {
  TEST_ASSERT_EQUAL_STRING("std", chassis().name);
  TEST_ASSERT_EQUAL_FLOAT(kWheelDiameterM, wheel_d_m());
  TEST_ASSERT_EQUAL_FLOAT(kMaxWheelRpm, max_wheel_rpm());
  TEST_ASSERT_EQUAL_FLOAT(kDefaultCountsPerRev, default_counts_per_rev());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, test_rpm_scale());
}

void test_offroad_chassis_changes_speed_and_counts() {
  const float v_std = max_wheel_mps();
  set_chassis(ChassisType::kOffroad);
  TEST_ASSERT_EQUAL_STRING("offroad", chassis().name);
  TEST_ASSERT_EQUAL_FLOAT(11.0f * 4.0f * 78.0f, default_counts_per_rev());          // 3,432
  // 77 rpm at 6 V, 7.2 V cap, x 0.85 on the floor, 100 mm: about 0.41 m/s (sim/offroad_check.py)
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.41f, max_wheel_mps());
  TEST_ASSERT_TRUE(max_wheel_mps() < v_std);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.100f * (float)M_PI / 60.0f * 30.0f, rpm_to_mps(30.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 30.0f, mps_to_rpm(rpm_to_mps(30.0f)));
  // the self-test window follows the motor: 77/170 of 60-140 rpm
  int32_t d[kWheels] = {0, 0, 0, 0};
  d[kFL] = (int32_t)(3432 * 45.0f / 60.0f * 0.6f);                                    // 45 rpm for 0.6 s
  const TestResult r = judge_wheel(kFL, 1, d, 0.6f, 3432.0f);
  TEST_ASSERT_TRUE_MESSAGE(r.pass, "45 rpm is right for the 77 rpm gearbox");
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 60.0f * 77.0f / 170.0f, r.lo);
  // odometry: one wheel turn is pi x 100 mm
  Odometry o;
  int32_t c[kWheels] = {0, 0, 0, 0};
  o.update(c, 3432.0f, 0.0f, false, 0.02f);
  for (int w = 0; w < kWheels; ++w) c[w] = 3432;
  o.update(c, 3432.0f, 0.0f, false, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, (float)M_PI * 0.100f, o.pose().x);
}

void test_chassis_names_parse() {
  ChassisType t;
  TEST_ASSERT_TRUE(parse_chassis("offroad", &t) && t == ChassisType::kOffroad);
  TEST_ASSERT_TRUE(parse_chassis("std", &t) && t == ChassisType::kStandard);
  TEST_ASSERT_FALSE(parse_chassis("off", &t));
  TEST_ASSERT_FALSE(parse_chassis("offroads", &t));
  TEST_ASSERT_TRUE(parse_chassis("sixwheel", &t) && t == ChassisType::kRover2);   // CP-R9
}

void test_crawler_chassis_counts_and_speed() {    // CP-B3: N20 150:1, 7-pulse encoders, 60 mm wheels
  set_chassis(ChassisType::kCrawler);
  TEST_ASSERT_TRUE(is_crawler() && !is_rover2());
  TEST_ASSERT_EQUAL_FLOAT(4200.0f, default_counts_per_rev());
  const float top = max_wheel_rpm() / 60.0f * (float)M_PI * wheel_d_m();
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.32f, top);
  ChassisType t;
  TEST_ASSERT_TRUE(parse_chassis("crawler", &t) && t == ChassisType::kCrawler);
  set_chassis(ChassisType::kStandard);
  TEST_ASSERT_EQUAL_FLOAT(11.0f * 4.0f * 34.0f, default_counts_per_rev());   // the kit's motor is unchanged
}

void test_rover2_chassis_top_speed() {             // CP-R9: the virtual skid robot's volts give about 0.52 m/s
  set_chassis(ChassisType::kRover2);
  TEST_ASSERT_TRUE(is_rover2());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.130f, wheel_d_m());
  const float top = max_wheel_rpm() / 60.0f * (float)M_PI * wheel_d_m();
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.52f, top);
}

static TiltGuard level_guard(float ax, float ay, float az) {
  TiltGuard g;
  for (int i = 0; i < kTiltLevelSamples; ++i) g.learn_level(ax, ay, az);
  return g;
}

static TiltGuard::State settle(TiltGuard& g, float deg, float about_x = 1.0f) {
  // gravity tilted by deg about x (about_x) or about y, starting from "level" = +z
  const float r = deg * (float)M_PI / 180.0f;
  const float ax = about_x > 0 ? 0.0f : sinf(r), ay = about_x > 0 ? sinf(r) : 0.0f, az = cosf(r);
  TiltGuard::State s = g.state();
  for (int i = 0; i < 100; ++i) s = g.update(ax * 9.81f, ay * 9.81f, az * 9.81f, 0.02f);
  return s;
}

void test_tilt_guard_warns_and_stops() {
  TiltGuard g;
  TEST_ASSERT_TRUE(g.update(0, 0, 9.81f, 0.02f) == TiltGuard::State::kUnknown);   // not levelled yet
  g = level_guard(0, 0, 9.81f);
  TEST_ASSERT_TRUE(g.level_known());
  TEST_ASSERT_TRUE(settle(g, 5) == TiltGuard::State::kOk);
  TEST_ASSERT_TRUE(settle(g, kTiltWarnDeg + 1) == TiltGuard::State::kWarn);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, kTiltWarnDeg + 1, g.angle_deg());
  TEST_ASSERT_TRUE(settle(g, kTiltStopDeg + 1, -1) == TiltGuard::State::kStop);      // pitch counts as well as roll
  TEST_ASSERT_TRUE(settle(g, kTiltWarnDeg - 1, -1) == TiltGuard::State::kWarn);      // hysteresis: still warning
  TEST_ASSERT_TRUE(settle(g, kTiltWarnDeg - kTiltHysteresisDeg - 1, -1) == TiltGuard::State::kOk);
  TEST_ASSERT_EQUAL_STRING("stop", tilt_state_name(TiltGuard::State::kStop));
}

void test_tilt_guard_shocks_do_not_add_up_to_a_tilt() {     // E6_GAPS A8: driving over stones
  TiltGuard g = level_guard(0, 0, 9.81f);
  for (int i = 0; i < 50; ++i) g.update(0, 0, 9.81f, 0.02f);  // standing level first, as at start-up
  float top = 0.0f;
  for (int i = 0; i < 500; ++i) {                             // 6 m/s^2 forward, back, left, right in turn: 31 deg each
    const float a = 6.0f, s = i & 1 ? a : -a;
    g.update(i & 2 ? s : 0.0f, i & 2 ? 0.0f : s, 9.81f, 0.02f);
    top = fmaxf(top, g.angle_deg());
  }
  TEST_ASSERT_LESS_THAN_FLOAT(kTiltWarnDeg / 2, top);
  // a real tilt still stops it: 35 deg within half a second
  const float r = 35.0f * (float)M_PI / 180.0f;
  int n = 0;
  while (g.state() != TiltGuard::State::kStop && n < 100) {
    g.update(9.81f * sinf(r), 0, 9.81f * cosf(r), 0.02f);
    ++n;
  }
  TEST_ASSERT_LESS_OR_EQUAL_INT(25, n);
}

void test_tilt_guard_ignores_a_bump_and_the_mounting() {
  TiltGuard g = level_guard(0, 9.81f, 0);                     // IMU mounted on its side: "level" is +y
  for (int i = 0; i < 50; ++i) g.update(0, 9.81f, 0, 0.02f);
  TEST_ASSERT_TRUE(g.state() == TiltGuard::State::kOk);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, g.angle_deg());
  const float r = 40.0f * (float)M_PI / 180.0f;               // one 20 ms jolt at 40 deg
  g.update(0, 9.81f * cosf(r), 9.81f * sinf(r), 0.02f);
  TEST_ASSERT_TRUE(g.state() != TiltGuard::State::kStop);     // the filter keeps a single bump from tripping it
}

void test_slip_between_partners_and_against_the_gyro() {
  SlipDetector s;
  float rpm[kWheels] = {60, 60, 60, 60};
  for (int i = 0; i < 50; ++i) s.update(rpm, 0.0f, true, 0.02f);
  TEST_ASSERT_EQUAL_UINT8(0, s.mask());                       // all agree: no slip
  rpm[kRL] = 120;                                             // the rear-left spins on gravel
  for (int i = 0; i < 10; ++i) s.update(rpm, 0.0f, false, 0.02f);
  TEST_ASSERT_EQUAL_UINT8(0, s.mask());                       // 0.2 s: not yet
  for (int i = 0; i < 20; ++i) s.update(rpm, 0.0f, false, 0.02f);
  TEST_ASSERT_EQUAL_UINT8(1u << kRL, s.mask());               // 0.6 s: the faster one is named
  rpm[kRL] = 60;
  for (int i = 0; i < 30; ++i) s.update(rpm, 0.0f, false, 0.02f);
  TEST_ASSERT_EQUAL_UINT8(0, s.mask());                       // clears after 0.5 s
  const float turn[kWheels] = {-60, -60, 60, 60};             // encoders say a fast left turn, the gyro says none
  for (int i = 0; i < 30; ++i) s.update(turn, 0.0f, true, 0.02f);
  TEST_ASSERT_EQUAL_UINT8(SlipDetector::kYawBit, s.mask());
  for (int i = 0; i < 30; ++i) s.update(turn, 0.0f, false, 0.02f);   // without the gyro only partners count
  TEST_ASSERT_EQUAL_UINT8(0, s.mask());
}

// --- CP-T1: traction control and the tip lock ---
void test_traction_holds_back_a_spinning_wheel() {
  float rpm[kWheels] = {60, 140, 60, 62};                       // rear-left in the air, spinning
  float v[kWheels] = {4, 4, 4, 4};
  TEST_ASSERT_EQUAL_UINT8(1u << kRL, traction_limit(rpm, v));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f * (60 * (1 + kTractionMargin) + kTractionMinRpm) / 140.0f, v[kRL]);
  TEST_ASSERT_EQUAL_FLOAT(4.0f, v[kFL]);                       // the gripping wheels keep their drive
  TEST_ASSERT_EQUAL_FLOAT(4.0f, v[kFR]);
  float same[kWheels] = {60, 70, 60, 60};                       // small differences: untouched
  float v2[kWheels] = {4, 4, 4, 4};
  TEST_ASSERT_EQUAL_UINT8(0, traction_limit(same, v2));
  float back[kWheels] = {-60, -140, -60, -60};                  // backwards works the same way
  float v3[kWheels] = {-4, -4, -4, -4};
  TEST_ASSERT_EQUAL_UINT8(1u << kRL, traction_limit(back, v3));
  TEST_ASSERT_TRUE(v3[kRL] > -4.0f && v3[kRL] < 0.0f);
  float coast[kWheels] = {0, 120, 0, 0};                        // a wheel turned by hand, not driven: left alone
  float v4[kWheels] = {0, 0, 0, 0};
  TEST_ASSERT_EQUAL_UINT8(0, traction_limit(coast, v4));
}

void test_tip_lock_latches_until_upright() {
  TipLock t;
  TEST_ASSERT_FALSE(t.update(45, true, 0.02f));                 // steep, still on its wheels
  TEST_ASSERT_TRUE(t.update(kTippedDeg + 5, true, 0.02f));      // on its side
  TEST_ASSERT_TRUE(t.update(40, true, 1.0f));                   // between: still tipped
  for (int i = 0; i < 90; ++i) t.update(10, true, 0.02f);       // 1.8 s upright: not yet
  TEST_ASSERT_TRUE(t.tipped());
  for (int i = 0; i < 15; ++i) t.update(10, true, 0.02f);       // past 2 s: moves allowed again
  TEST_ASSERT_FALSE(t.tipped());
  TEST_ASSERT_FALSE(t.update(90, false, 0.02f));                // no IMU reading: no change
}

void test_traction_command_and_a_job_failed_from_outside() {
  TEST_ASSERT_TRUE(parse_command("traction").cmd == Cmd::kTraction && parse_command("traction").a == 0.0f);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, parse_command("traction on").a);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, parse_command("traction off").a);
  TEST_ASSERT_TRUE(parse_command("traction maybe").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "  traction [on|off]"));
  Job j;
  JobInputs in;
  in.lift_homed = true;
  TEST_ASSERT_TRUE(j.start(JobParams(), in));
  j.fail_from_outside("tipped over");
  TEST_ASSERT_TRUE(j.state() == JobState::kFailed);
  TEST_ASSERT_EQUAL_STRING("tipped over", j.note());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_standard_chassis_is_unchanged);
  RUN_TEST(test_offroad_chassis_changes_speed_and_counts);
  RUN_TEST(test_chassis_names_parse);
  RUN_TEST(test_rover2_chassis_top_speed);
  RUN_TEST(test_crawler_chassis_counts_and_speed);
  RUN_TEST(test_tilt_guard_warns_and_stops);
  RUN_TEST(test_tilt_guard_shocks_do_not_add_up_to_a_tilt);
  RUN_TEST(test_tilt_guard_ignores_a_bump_and_the_mounting);
  RUN_TEST(test_slip_between_partners_and_against_the_gyro);
  RUN_TEST(test_traction_holds_back_a_spinning_wheel);
  RUN_TEST(test_tip_lock_latches_until_upright);
  RUN_TEST(test_traction_command_and_a_job_failed_from_outside);
  return UNITY_END();
}

// Rover CP-7: the self-test against a simulated robot (wheels off the ground), healthy and with the wiring
// faults students make: reversed motor, swapped encoder A/B, swapped ports, dead encoder, weak battery.
#include <string.h>
#include <unity.h>

#include "rover_selftest.h"

using namespace rover;

void setUp() {}
void tearDown() {}

namespace {
constexpr float kCpr = 1496.0f;
constexpr float kRpmPerVolt = 102.0f / 3.6f;  // healthy motor: 102 rpm at the 3.6 V test voltage

struct Robot {
  int motor_to_wheel[kWheels] = {0, 1, 2, 3};  // which wheel each motor port actually turns
  int enc_to_wheel[kWheels] = {0, 1, 2, 3};    // which wheel each encoder port actually reads
  float motor_sign[kWheels] = {1, 1, 1, 1};    // -1 = motor wires reversed
  float enc_sign[kWheels] = {1, 1, 1, 1};      // -1 = encoder A/B swapped, 0 = encoder dead
  float wheel_scale[kWheels] = {1, 1, 1, 1};   // < 1 = stiff gearbox
  float vbat_rest = 7.8f;
  float sag_per_volt = 0.1f;  // battery drop per volt of motor demand
  float wheel_turns[kWheels] = {};
  float volts[kWheels] = {};

  float vbat() const {
    float load = 0;
    for (float v : volts) load += v < 0 ? -v : v;
    return vbat_rest - sag_per_volt * load;
  }
  void advance(float dt_s) {
    for (int m = 0; m < kWheels; ++m)
      wheel_turns[motor_to_wheel[m]] +=
          motor_sign[m] * volts[m] * kRpmPerVolt * wheel_scale[motor_to_wheel[m]] / 60.0f * dt_s;
  }
  void counts(int32_t out[kWheels]) const {
    for (int e = 0; e < kWheels; ++e) out[e] = (int32_t)(enc_sign[e] * wheel_turns[enc_to_wheel[e]] * kCpr);
  }
};

// Runs the whole self-test; returns the test object. Fails the test if any motor runs after the end.
SelfTest run(Robot& r) {
  SelfTest t;
  t.start(0, kCpr);
  uint32_t now = 0;
  for (; now < 20000 && (now == 0 || t.running()); now += kTickMs) {
    int32_t c[kWheels];
    r.counts(c);
    t.step(now, r.vbat(), c, r.volts);
    r.advance(kTickMs / 1000.0f);
  }
  TEST_ASSERT_FALSE_MESSAGE(t.running(), "self-test did not finish in 20 s");
  for (float v : r.volts) TEST_ASSERT_EQUAL_FLOAT(0.0f, v);
  return t;
}

const TestResult* find(const SelfTest& t, const char* name) {
  for (int i = 0; i < t.count(); ++i)
    if (strcmp(t.result(i).name, name) == 0) return &t.result(i);
  return nullptr;
}
}  // namespace

void test_healthy_robot_passes_all_ten_checks() {
  Robot r;
  SelfTest t = run(r);
  TEST_ASSERT_EQUAL_INT(10, t.count());  // battery, 4 wheels x 2 directions, sag
  TEST_ASSERT_EQUAL_INT(0, t.failures());
  TEST_ASSERT_TRUE(t.finished());
  const TestResult* fl = find(t, "front-left forward");
  TEST_ASSERT_NOT_NULL(fl);
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 102.0f, fl->value);
  TEST_ASSERT_FLOAT_WITHIN(5.0f, -102.0f, find(t, "rear-right reverse")->value);
}

void test_only_one_motor_runs_at_a_time_and_never_above_test_volts() {
  Robot r;
  SelfTest t;
  t.start(0, kCpr);
  for (uint32_t now = 0; t.running(); now += kTickMs) {
    int32_t c[kWheels];
    r.counts(c);
    t.step(now, r.vbat(), c, r.volts);
    int on = 0;
    for (float v : r.volts) {
      on += v != 0.0f;
      TEST_ASSERT_TRUE(v <= kTestVolts && v >= -kTestVolts);
    }
    TEST_ASSERT_TRUE(on <= 1);
    r.advance(kTickMs / 1000.0f);
  }
}

void test_reversed_motor_wires_fail_backwards() {
  Robot r;
  r.motor_sign[kRL] = -1;
  SelfTest t = run(r);
  TEST_ASSERT_EQUAL_INT(2, t.failures());
  TEST_ASSERT_TRUE(find(t, "rear-left forward")->hint == Hint::kBackwards);
  TEST_ASSERT_TRUE(find(t, "rear-left reverse")->hint == Hint::kBackwards);
}

void test_swapped_encoder_ab_fails_backwards() {
  Robot r;
  r.enc_sign[kFR] = -1;
  SelfTest t = run(r);
  TEST_ASSERT_TRUE(find(t, "front-right forward")->hint == Hint::kBackwards);
}

void test_swapped_motor_ports_name_the_other_wheel() {
  Robot r;
  r.motor_to_wheel[kFL] = kRL;  // front-left motor cable in the rear-left port and the other way round
  r.motor_to_wheel[kRL] = kFL;
  SelfTest t = run(r);
  const TestResult* fl = find(t, "front-left forward");
  TEST_ASSERT_TRUE(fl->hint == Hint::kOtherWheel);
  TEST_ASSERT_EQUAL_INT(kRL, fl->other);
  TEST_ASSERT_EQUAL_INT(kFL, find(t, "rear-left forward")->other);
  TEST_ASSERT_TRUE(find(t, "front-right forward")->pass);
}

void test_dead_encoder_fails_no_counts() {
  Robot r;
  r.enc_sign[kRR] = 0;
  SelfTest t = run(r);
  TEST_ASSERT_TRUE(find(t, "rear-right forward")->hint == Hint::kNoCounts);
  TEST_ASSERT_EQUAL_INT(2, t.failures());
}

void test_encoder_wired_to_two_ports_fails_crossed() {
  Robot r;
  r.enc_to_wheel[kRL] = kFL;  // rear-left encoder port also reads the front-left wheel
  SelfTest t = run(r);
  const TestResult* fl = find(t, "front-left forward");
  TEST_ASSERT_TRUE(fl->hint == Hint::kCrossed);
  TEST_ASSERT_EQUAL_INT(kRL, fl->other);
}

void test_stiff_gearbox_fails_too_slow() {
  Robot r;
  r.wheel_scale[kFR] = 0.4f;  // about 41 rpm
  SelfTest t = run(r);
  TEST_ASSERT_TRUE(find(t, "front-right forward")->hint == Hint::kTooSlow);
}

void test_wrong_counts_per_turn_fails_too_fast() {
  Robot r;
  SelfTest t;
  t.start(0, kCpr / 2.0f);  // setting half the real counts: every speed reads double
  for (uint32_t now = 0; now == 0 || t.running(); now += kTickMs) {
    int32_t c[kWheels];
    r.counts(c);
    t.step(now, r.vbat(), c, r.volts);
    r.advance(kTickMs / 1000.0f);
  }
  TEST_ASSERT_TRUE(find(t, "front-left forward")->hint == Hint::kTooFast);
}

void test_no_battery_skips_motor_tests() {
  Robot r;
  r.vbat_rest = 0.4f;  // USB only
  SelfTest t = run(r);
  TEST_ASSERT_EQUAL_INT(1, t.count());
  TEST_ASSERT_TRUE(t.result(0).hint == Hint::kNoBattery);
  TEST_ASSERT_TRUE(t.finished());
}

void test_weak_battery_fails_sag() {
  Robot r;
  r.sag_per_volt = 0.3f;  // 1.08 V drop with one motor at 3.6 V
  SelfTest t = run(r);
  TEST_ASSERT_TRUE(find(t, "motor pack under load")->hint == Hint::kSag);
}

void test_abort_stops_at_once() {
  Robot r;
  SelfTest t;
  t.start(0, kCpr);
  int32_t c[kWheels] = {};
  t.step(0, 7.8f, c, r.volts);
  t.step(100, 7.8f, c, r.volts);
  TEST_ASSERT_TRUE(r.volts[0] != 0.0f);
  t.abort();
  t.step(120, 7.8f, c, r.volts);
  for (float v : r.volts) TEST_ASSERT_EQUAL_FLOAT(0.0f, v);
  TEST_ASSERT_FALSE(t.finished());
}

void test_result_line_shows_expected_range_and_other_wheel() {
  int32_t d[kWheels] = {0, 1000, 0, 0};
  const TestResult r = judge_wheel(kFL, 1, d, 0.6f, kCpr);
  char line[160];
  format_result(r, line, sizeof line);
  TEST_ASSERT_NOT_NULL(strstr(line, "FAIL  front-left forward"));
  TEST_ASSERT_NOT_NULL(strstr(line, "(expected 60.0 to 140.0 rpm)"));
  TEST_ASSERT_NOT_NULL(strstr(line, "other wheel: rear-left"));
  TEST_ASSERT_TRUE(strlen(hint_text(r.hint)) > 20);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_healthy_robot_passes_all_ten_checks);
  RUN_TEST(test_only_one_motor_runs_at_a_time_and_never_above_test_volts);
  RUN_TEST(test_reversed_motor_wires_fail_backwards);
  RUN_TEST(test_swapped_encoder_ab_fails_backwards);
  RUN_TEST(test_swapped_motor_ports_name_the_other_wheel);
  RUN_TEST(test_dead_encoder_fails_no_counts);
  RUN_TEST(test_encoder_wired_to_two_ports_fails_crossed);
  RUN_TEST(test_stiff_gearbox_fails_too_slow);
  RUN_TEST(test_wrong_counts_per_turn_fails_too_fast);
  RUN_TEST(test_no_battery_skips_motor_tests);
  RUN_TEST(test_weak_battery_fails_sag);
  RUN_TEST(test_abort_stops_at_once);
  RUN_TEST(test_result_line_shows_expected_range_and_other_wheel);
  return UNITY_END();
}

// Rover CP-7: drive mixing, 7.2 V cap, MDD3A pin mapping, soft start, motion hold (lost link), calibration.
#include <unity.h>

#include "rover_drive.h"

using namespace rover;

void setUp() {}
void tearDown() {}

void test_mix_straight_turn_and_spin() {
  float l, r;
  mix(50, 0, &l, &r);
  TEST_ASSERT_EQUAL_FLOAT(50, l);
  TEST_ASSERT_EQUAL_FLOAT(50, r);
  mix(0, 40, &l, &r);  // spin right on the spot
  TEST_ASSERT_EQUAL_FLOAT(40, l);
  TEST_ASSERT_EQUAL_FLOAT(-40, r);
  mix(80, 40, &l, &r);  // 120 / 40 -> scaled together to 100 / 33.3
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, l);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 33.33f, r);
}

void test_duty_keeps_the_motor_at_or_below_7v2() {
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.2f / 8.4f, volts_to_duty(7.2f, 8.4f));   // full battery: 86 % max
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.2f / 8.4f, volts_to_duty(12.0f, 8.4f));  // asked for more: still capped
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -7.2f / 8.4f, volts_to_duty(-9.0f, 8.4f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, volts_to_duty(7.2f, 6.6f));          // tired battery: 100 %, no more
  TEST_ASSERT_EQUAL_FLOAT(0.0f, volts_to_duty(3.6f, 4.5f));                   // USB only: motors off
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.2f, pct_to_volts(100));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -3.6f, pct_to_volts(-50));
}

void test_mdd3a_pins_forward_reverse_brake_and_invert() {
  PinPwm p = mdd3a(0.5f, false);
  TEST_ASSERT_EQUAL_INT(512, p.a);
  TEST_ASSERT_EQUAL_INT(0, p.b);
  p = mdd3a(-1.0f, false);
  TEST_ASSERT_EQUAL_INT(0, p.a);
  TEST_ASSERT_EQUAL_INT(kPwmMax, p.b);
  p = mdd3a(0.5f, true);  // right side: same command, other pin
  TEST_ASSERT_EQUAL_INT(0, p.a);
  TEST_ASSERT_EQUAL_INT(512, p.b);
  p = mdd3a(0.0f, false);  // both low = brake
  TEST_ASSERT_EQUAL_INT(0, p.a);
  TEST_ASSERT_EQUAL_INT(0, p.b);
}

void test_ramp_soft_start_takes_half_a_second_to_full() {
  Ramp r;
  float v = 0;
  for (int i = 0; i < 12; ++i) v = r.step(7.2f, 0.02f);  // 0.24 s
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.456f, v);
  for (int i = 0; i < 20; ++i) v = r.step(7.2f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.2f, v);
  r.reset();  // safe stop is immediate
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.value());
}

void test_motion_hold_runs_out_and_reports_once() {
  MotionGuard g;
  TEST_ASSERT_FALSE(g.allowed(0));  // nothing commanded at boot
  g.command(100, 1000);
  TEST_ASSERT_TRUE(g.allowed(1099));
  TEST_ASSERT_FALSE(g.allowed(1100));
  TEST_ASSERT_TRUE(g.take_timeout());
  TEST_ASSERT_FALSE(g.take_timeout());
}

void test_remote_must_repeat_or_link_is_lost() {
  MotionGuard g;
  uint32_t t = 0;
  for (; t < 2000; t += 100) {  // remote sends every 100 ms: keeps moving
    g.command(t, kRemoteHoldMs);
    TEST_ASSERT_TRUE(g.allowed(t + 50));
  }
  // remote goes quiet after the last command at t = 1900
  TEST_ASSERT_TRUE(g.allowed(1900 + kRemoteHoldMs - 1));
  TEST_ASSERT_FALSE(g.allowed(1900 + kRemoteHoldMs));
  TEST_ASSERT_TRUE(g.take_timeout());
}

void test_motion_hold_survives_millis_wrap() {
  MotionGuard g;
  g.command(0xFFFFFF00u, 300);
  TEST_ASSERT_TRUE(g.allowed(0x00000010u));   // 272 ms later, across the wrap
  TEST_ASSERT_FALSE(g.allowed(0x00000030u));  // 304 ms
}

void test_stop_does_not_count_as_timeout() {
  MotionGuard g;
  g.command(0, 1000);
  g.stop();
  TEST_ASSERT_FALSE(g.allowed(10));
  TEST_ASSERT_FALSE(g.take_timeout());
}

void test_speed_and_calibration() {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 60.0f, counts_to_rpm(1496, 1.0f, 1496.0f));  // 1 turn per second
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.2042f, rpm_to_mps(60.0f));               // 65 mm wheel
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1496.0f, calibrate_counts_per_rev(-14960, 10));  // turned backwards: still ok
  TEST_ASSERT_EQUAL_FLOAT(0.0f, calibrate_counts_per_rev(30, 10));      // encoder not counting
  TEST_ASSERT_EQUAL_FLOAT(0.0f, calibrate_counts_per_rev(1000, 0));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_mix_straight_turn_and_spin);
  RUN_TEST(test_duty_keeps_the_motor_at_or_below_7v2);
  RUN_TEST(test_mdd3a_pins_forward_reverse_brake_and_invert);
  RUN_TEST(test_ramp_soft_start_takes_half_a_second_to_full);
  RUN_TEST(test_motion_hold_runs_out_and_reports_once);
  RUN_TEST(test_remote_must_repeat_or_link_is_lost);
  RUN_TEST(test_motion_hold_survives_millis_wrap);
  RUN_TEST(test_stop_does_not_count_as_timeout);
  RUN_TEST(test_speed_and_calibration);
  return UNITY_END();
}

// Rover CP-7: battery divider, low-battery warning, latched cut-off, USB-only detection.
#include <unity.h>

#include "rover_battery.h"

using namespace rover;

void setUp() {}
void tearDown() {}

// Feeds a constant voltage for `ms` at 50 Hz from `t`; returns the end time.
static uint32_t hold(BatteryMonitor& b, float v, uint32_t t, uint32_t ms) {
  for (uint32_t end = t + ms; t < end; t += 20) b.update(v, t);
  return t;
}

void test_divider_full_battery_reads_8v4() {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.4f, divider_to_battery_v(8400.0f * 33.0f / 133.0f));
}

void test_full_battery_is_ok_and_allows_motors() {
  BatteryMonitor b;
  hold(b, 8.2f, 0, 500);
  TEST_ASSERT_TRUE(b.state() == BattState::kOk);
  TEST_ASSERT_TRUE(b.motors_allowed());
}

void test_usb_only_means_no_battery_and_no_motors() {
  BatteryMonitor b;
  hold(b, 0.3f, 0, 200);
  TEST_ASSERT_TRUE(b.state() == BattState::kAbsent);
  TEST_ASSERT_FALSE(b.motors_allowed());
}

void test_short_sag_from_motor_start_does_not_trip() {
  BatteryMonitor b;
  uint32_t t = hold(b, 7.4f, 0, 1000);
  t = hold(b, 6.0f, t, 1000);  // 1 s dip under the cut-off
  t = hold(b, 7.4f, t, 1000);
  TEST_ASSERT_TRUE(b.state() == BattState::kOk);
}

void test_low_warns_but_keeps_driving() {
  BatteryMonitor b;
  hold(b, 6.6f, 0, 3000);
  TEST_ASSERT_TRUE(b.state() == BattState::kLow);
  TEST_ASSERT_TRUE(b.motors_allowed());
}

void test_cutoff_latches_until_recharged() {
  BatteryMonitor b;
  uint32_t t = hold(b, 6.2f, 0, 3000);
  TEST_ASSERT_TRUE(b.state() == BattState::kCutoff);
  TEST_ASSERT_FALSE(b.motors_allowed());
  t = hold(b, 6.8f, t, 3000);  // cells bounce back with no load: still off
  TEST_ASSERT_TRUE(b.state() == BattState::kCutoff);
  t = hold(b, 8.3f, t, 1000);  // charged cells put back
  TEST_ASSERT_TRUE(b.state() == BattState::kOk);
}

void test_switch_off_after_cutoff_clears_latch_for_fresh_cells() {
  BatteryMonitor b;
  uint32_t t = hold(b, 6.2f, 0, 3000);
  t = hold(b, 0.0f, t, 200);  // switch off, swap cells
  TEST_ASSERT_TRUE(b.state() == BattState::kAbsent);
  hold(b, 8.4f, t, 200);
  TEST_ASSERT_TRUE(b.state() == BattState::kOk);
}

void test_switch_on_reads_full_voltage_at_once() {
  BatteryMonitor b;
  uint32_t t = hold(b, 0.2f, 0, 200);  // USB only
  b.update(8.1f, t);                    // switch on: no slow climb through the low-battery band
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.1f, b.volts());
  TEST_ASSERT_TRUE(b.state() == BattState::kOk);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_divider_full_battery_reads_8v4);
  RUN_TEST(test_full_battery_is_ok_and_allows_motors);
  RUN_TEST(test_usb_only_means_no_battery_and_no_motors);
  RUN_TEST(test_short_sag_from_motor_start_does_not_trip);
  RUN_TEST(test_low_warns_but_keeps_driving);
  RUN_TEST(test_cutoff_latches_until_recharged);
  RUN_TEST(test_switch_off_after_cutoff_clears_latch_for_fresh_cells);
  RUN_TEST(test_switch_on_reads_full_voltage_at_once);
  return UNITY_END();
}

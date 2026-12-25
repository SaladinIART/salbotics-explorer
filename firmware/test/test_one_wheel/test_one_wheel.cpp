// The one-wheel bench test program (one_wheel.h) against the motor model: time limits, any-key stop, the laptop and supply
// permissives, the blocked and reversed stops, and the separate stall command with its rest.
#include <initializer_list>
#include <unity.h>

#include "one_wheel.h"

using namespace rover;
using namespace rover::onewheel;

void setUp() {}
void tearDown() {}

struct Rig {
  OneWheel w;
  link::MotorModel m;
  In in;
  uint32_t now = 1000;
  float rpm = 0.0f, duty = 0.0f, max_a = 0.0f, max_v = 0.0f;
  double counts = 0.0;
  bool held = false, swapped = false;
  char out[400] = "";
  Rig() {
    in.supply_v = 12.0f;
    in.host = true;
    run(0.1f);
  }
  void run(float s) {
    for (int i = 0; i < (int)lroundf(s * 100.0f); ++i) {
      now += 10;
      in.count = (int32_t)lround(swapped ? -counts : counts);
      duty = w.scan(in, now, 0.01f);
      const float v = duty * in.supply_v, a = fabsf(m.current_a(v, rpm));
      if (w.running() && a > max_a) max_a = a;
      if (fabsf(v) > max_v) max_v = fabsf(v);
      rpm = held ? 0.0f : rpm + (v / m.ke_v_per_rpm() - rpm) * 0.01f / 0.05f;   // 50 ms lag (Assumption)
      counts += rpm / 60.0 * 4480.0 * 0.01;
    }
  }
  const char* cmd(const char* s) {
    w.command(s, now, out, sizeof out);
    return out;
  }
  bool says(const char* s) const { return strstr(out, s) != nullptr; }
};

#define SAYS(r, s) TEST_ASSERT_TRUE_MESSAGE((r).says(s), (r).out)

void test_a_run_reaches_its_speed_and_stops_by_itself() {
  Rig r;
  r.cmd("speed 60");
  SAYS(r, "# start speed 60.0 rpm 5.0 s");
  r.run(4.9f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 60.0f, r.rpm);
  TEST_ASSERT_NULL(r.w.ended());
  r.run(1.2f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.rpm);
  TEST_ASSERT_EQUAL_STRING("time limit", r.w.ended());
  TEST_ASSERT_NULL(r.w.ended());
}

void test_limits_on_speed_and_time() {
  Rig r;
  for (const char* c : {"speed 151", "speed -151", "speed 0", "speed 20 331", "speed 20 0.1", "speed 20 -5", "speed nan", "speed 20 inf",
                        "speed", "speed 20 5 9", "speed 20 abc", "speed20", "stall 2", "stall x", "turns 0", "gains 2 1", "gains 0.1", "xyz"}) {
    r.cmd(c);
    TEST_ASSERT_FALSE_MESSAGE(r.w.running(), c);
    TEST_ASSERT_TRUE_MESSAGE(r.says("refused") || r.says("not understood"), c);
  }
  r.cmd("speed 20 330");
  TEST_ASSERT_TRUE(r.w.running());
  r.run(329.0f);
  TEST_ASSERT_TRUE(r.w.running());
  r.run(2.2f);
  TEST_ASSERT_FALSE(r.w.running());
}

void test_any_key_stops_and_a_new_command_is_needed() {
  Rig r;
  r.cmd("speed 75 60");
  r.run(1.0f);
  r.w.key(r.now);
  r.run(1.1f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_EQUAL_STRING("stopped by a key", r.w.ended());
  r.run(3.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
}

void test_a_closed_port_brakes_at_once() {
  Rig r;
  r.cmd("speed 60 60");
  r.run(1.0f);
  r.in.host = false;
  r.run(0.01f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
  TEST_ASSERT_FALSE(r.w.running());
  r.cmd("speed 60");
  SAYS(r, "no laptop");
  r.in.host = true;
  r.run(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
}

void test_the_supply_must_be_12_volts() {
  Rig r;
  for (float v : {0.0f, 6.0f, 10.9f, 13.1f, 24.0f}) {
    r.in.supply_v = v;
    r.run(0.05f);
    r.cmd("speed 20");
    SAYS(r, "refused: supply");
    TEST_ASSERT_FALSE(r.w.running());
  }
  for (float v : {8.0f, 15.0f}) {
    r.in.supply_v = 12.0f;
    r.run(0.1f);
    r.cmd("speed 20 60");
    r.run(1.0f);
    TEST_ASSERT_TRUE(r.w.running());
    r.in.supply_v = v;
    r.run(0.04f);
    TEST_ASSERT_FALSE(r.w.running());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
    TEST_ASSERT_NOT_NULL(strstr(r.w.ended(), "supply"));
  }
}

void test_a_blocked_wheel_is_stopped_after_half_a_second() {
  Rig r;
  r.held = true;
  r.cmd("speed 60 60");
  r.run(0.45f);
  TEST_ASSERT_TRUE(r.w.running());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, r.max_a);
  r.run(0.15f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
  TEST_ASSERT_NOT_NULL(strstr(r.w.ended(), "blocked"));
}

void test_swapped_wires_are_stopped_and_named() {
  Rig r;
  r.swapped = true;
  r.cmd("speed 20 60");
  r.run(0.8f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_NOT_NULL(strstr(r.w.ended(), "swapped"));
}

void test_stall_needs_yes_holds_3_amps_for_2_seconds_then_rests() {
  Rig r;
  r.held = true;
  r.cmd("yes");
  SAYS(r, "nothing to confirm");
  r.cmd("stall");
  SAYS(r, "Type yes");
  TEST_ASSERT_FALSE(r.w.running());
  r.cmd("yes");
  r.run(1.9f);
  TEST_ASSERT_TRUE(r.w.running());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, r.max_a);
  r.run(0.2f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.duty);
  TEST_ASSERT_EQUAL_STRING("time limit", r.w.ended());
  for (const char* c : {"speed 20", "stall"}) {
    r.cmd(c);
    SAYS(r, "cooling");
  }
  r.run(30.0f);
  r.held = false;
  r.cmd("speed 60 60");
  TEST_ASSERT_TRUE(r.w.running());
  r.held = true;                                    // the half-second guard is back after a stall
  r.run(0.7f);
  TEST_ASSERT_FALSE(r.w.running());
}

void test_stall_stops_if_the_shaft_is_not_held() {
  Rig r;
  r.cmd("stall -1");
  SAYS(r, "backward");
  r.cmd("yes");
  r.run(0.5f);
  TEST_ASSERT_FALSE(r.w.running());
  TEST_ASSERT_NOT_NULL(strstr(r.w.ended(), "not held"));
  TEST_ASSERT_LESS_THAN(0, r.in.count);
  TEST_ASSERT_LESS_THAN(4480 / 4, abs(r.in.count));   // under a quarter turn
  r.cmd("speed 20");
  SAYS(r, "cooling");
}

void test_a_late_or_different_answer_does_not_stall() {
  Rig r;
  r.held = true;
  r.cmd("stall");
  r.run(16.0f);
  r.cmd("yes");
  TEST_ASSERT_FALSE(r.w.running());
  r.cmd("stall");
  r.cmd("status");
  r.cmd("yes");
  TEST_ASSERT_FALSE(r.w.running());
}

void test_counts_a_turn_and_gains() {
  Rig r;
  r.counts = 500;
  r.run(0.02f);
  r.cmd("zero");
  r.counts += 44800;
  r.run(0.02f);
  r.cmd("turns 10");
  SAYS(r, "4480.0 counts a turn over 10.0 turns (robot uses 4480: +0.0 %)");
  r.cmd("gains");
  SAYS(r, "kp 0.200 ki 2.000");
  r.cmd("gains 0.3 0");
  SAYS(r, "kp 0.300 ki 0.001");
}

void test_rows_are_fast_in_short_runs_and_slow_in_long_ones() {
  char b[120];
  for (int k = 0; k < 2; ++k) {
    Rig r;
    r.cmd(k ? "speed 20 60" : "speed 20 5");
    int rows = 0;
    for (int i = 0; i < 100; ++i) {
      r.run(0.01f);
      rows += r.w.row(r.now, b, sizeof b);
    }
    TEST_ASSERT_INT_WITHIN(1, k ? 10 : 100, rows);
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_a_run_reaches_its_speed_and_stops_by_itself);
  RUN_TEST(test_limits_on_speed_and_time);
  RUN_TEST(test_any_key_stops_and_a_new_command_is_needed);
  RUN_TEST(test_a_closed_port_brakes_at_once);
  RUN_TEST(test_the_supply_must_be_12_volts);
  RUN_TEST(test_a_blocked_wheel_is_stopped_after_half_a_second);
  RUN_TEST(test_swapped_wires_are_stopped_and_named);
  RUN_TEST(test_stall_needs_yes_holds_3_amps_for_2_seconds_then_rests);
  RUN_TEST(test_stall_stops_if_the_shaft_is_not_held);
  RUN_TEST(test_a_late_or_different_answer_does_not_stall);
  RUN_TEST(test_counts_a_turn_and_gains);
  RUN_TEST(test_rows_are_fast_in_short_runs_and_slow_in_long_ones);
  return UNITY_END();
}

// CP-S7: forklift lift (homing onto the bottom switch, time-based height, limits, stall time-out), the load
// sensor on the fork carriage, the lift's 6 V cap, servo trim, console commands and the forklift obstacle rule.
#include <string.h>
#include <unity.h>

#include "rover_console.h"
#include "rover_lift.h"
#include "rover_steer.h"
#include "rover_tof.h"

using namespace rover;

void setUp() {}
void tearDown() {}

static bool always_open(uint32_t) { return true; }
static bool always_closed(uint32_t) { return false; }

// Runs the lift at 50 Hz while `open(t)` gives the limit input. Returns the end time.
static uint32_t run(Lift& l, uint32_t t, uint32_t ms, bool (*open)(uint32_t)) {
  for (uint32_t end = t + ms; t < end; t += 20) l.step(open(t), t, 0.02f);
  return t;
}

static uint32_t homed(Lift& l) {
  l.begin(true, true);
  TEST_ASSERT_TRUE(l.home(0));
  uint32_t t = run(l, 0, 400, always_closed);    // lowering
  t = run(l, t, 100, always_open);               // the bottom switch opens
  t = run(l, t, 100, always_closed);             // lifted off it: closed again
  return t;
}

void test_start_up_states() {
  Lift l;
  l.begin(true, true);
  TEST_ASSERT_TRUE(l.state() == Lift::State::kUnhomed);
  l.begin(false, true);                       // open at power-on with the forklift: locked (owner rule)
  TEST_ASSERT_TRUE(l.state() == Lift::State::kLocked);
  TEST_ASSERT_FALSE(l.home(0));
  l.begin(false, false);                      // no pack: the pull-up reads open
  TEST_ASSERT_FALSE(l.present());
}

void test_homing_finds_the_bottom_then_rests_just_above() {
  Lift l;
  homed(l);
  TEST_ASSERT_TRUE(l.homed());
  TEST_ASSERT_TRUE(l.state() == Lift::State::kIdle);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, l.height_mm());
}

void test_fork_needs_homing_first() {
  Lift l;
  l.begin(true, true);
  TEST_ASSERT_FALSE(l.move_to(40, 0));
  TEST_ASSERT_NOT_NULL(strstr(l.note(), "fhome"));
}

void test_move_up_takes_the_calculated_time() {
  Lift l;
  uint32_t t = homed(l);
  TEST_ASSERT_TRUE(l.move_to(52.0f, t));
  const uint32_t start = t;
  for (; l.busy() && t < start + 20000; t += 20) l.step(false, t, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 52.0f, l.height_mm());
  TEST_ASSERT_UINT32_WITHIN(60, (uint32_t)(52.0f / kLiftMmPerS * 1000.0f), t - start);   // 5 s at 10.4 mm/s
  TEST_ASSERT_TRUE(l.raised());
}

void test_targets_stop_short_of_the_top_switch() {
  Lift l;
  uint32_t t = homed(l);
  l.move_to(200.0f, t);
  for (const uint32_t start = t; l.busy() && t < start + 20000; t += 20) l.step(false, t, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, kLiftMaxTargetMm, l.height_mm());
}

void test_top_switch_backs_off_and_sets_the_top() {
  Lift l;
  uint32_t t = homed(l);
  l.move_to(78.0f, t);
  t = run(l, t, 3000, always_closed);
  t = run(l, t, 100, always_open);               // the switch opened early (height drift)
  TEST_ASSERT_TRUE(l.state() == Lift::State::kBackingOff);
  TEST_ASSERT_EQUAL_INT(-1, l.step(true, t, 0.02f));
  t = run(l, t + 20, 100, always_closed);
  TEST_ASSERT_TRUE(l.state() == Lift::State::kIdle);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, kLiftTopMm, l.height_mm());
}

void test_a_loose_wire_faults_instead_of_hiding_a_limit() {
  Lift l;
  uint32_t t = homed(l);
  l.move_to(60.0f, t);
  t = run(l, t, 1000, always_closed);
  t = run(l, t, kLiftBackOffMs + 200, always_open);   // opens and never closes again
  TEST_ASSERT_TRUE(l.state() == Lift::State::kFault);
  TEST_ASSERT_EQUAL_INT(0, l.step(true, t, 0.02f));
  TEST_ASSERT_NOT_NULL(strstr(l.note(), "wire"));
  TEST_ASSERT_FALSE(l.homed());
}

void test_idle_loop_opening_is_a_fault() {
  Lift l;
  const uint32_t t = homed(l);
  l.step(true, t, 0.02f);
  TEST_ASSERT_TRUE(l.state() == Lift::State::kFault);
}

void test_stall_times_out() {
  Lift l;
  l.begin(true, true);
  l.home(0);
  run(l, 0, kLiftTimeoutMs + 100, always_closed);    // the bottom switch never opens
  TEST_ASSERT_TRUE(l.state() == Lift::State::kFault);
  TEST_ASSERT_NOT_NULL(strstr(l.note(), "bottom switch"));
}

void test_stop_keeps_the_height_and_homing() {
  Lift l;
  uint32_t t = homed(l);
  l.move_to(40.0f, t);
  t = run(l, t, 1000, always_closed);
  l.stop();
  TEST_ASSERT_TRUE(l.state() == Lift::State::kIdle && l.homed());
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 10.4f, l.height_mm());
  TEST_ASSERT_EQUAL_INT(0, l.step(false, t, 0.02f));
}

void test_load_sensor_needs_a_steady_reading() {
  LoadSensor s;
  TEST_ASSERT_FALSE(s.update(40, 0));
  TEST_ASSERT_FALSE(s.update(40, 400));
  TEST_ASSERT_TRUE(s.update(40, 520));           // 0.5 s close: a load
  TEST_ASSERT_TRUE(s.update(800, 600));          // one far reading does not drop it
  TEST_ASSERT_TRUE(s.update(40, 700));
  s.update(800, 800);
  TEST_ASSERT_FALSE(s.update(800, 1320));
}

void test_lift_voltage_cap() {
  TEST_ASSERT_EQUAL_UINT8(182, lift_density(8.4f));   // 6.0 / 8.4 of 255
  TEST_ASSERT_EQUAL_UINT8(255, lift_density(5.5f));
}

void test_servo_trim_moves_the_centre_and_flips() {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1520.0f, servo_us(0.0f, 1520.0f, 1.0f));
  const float a = 10.0f * (float)M_PI / 180.0f;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 3000.0f, servo_us(a, 1500.0f, 1.0f) + servo_us(a, 1500.0f, -1.0f));
}

void test_console_parses_the_forklift_commands() {
  Command c = parse_command("fork 40");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kFork);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 40.0f, c.a);
  TEST_ASSERT_TRUE(parse_command("fork 79").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("fork -1").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("fhome").cmd == Cmd::kForkHome);
  c = parse_command("strim");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kServoTrim && c.a == 0.0f);
  c = parse_command("strim 1520 -1");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kServoTrim && c.a == 1520.0f && c.b == -1.0f);
  TEST_ASSERT_TRUE(parse_command("strim 1800").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("strim 1500 2").cmd == Cmd::kBadArgs);
}

void test_forklift_front_laser_does_not_stop_the_robot() {
  const uint16_t box_on_forks[3] = {1200, 1200, 30};
  TEST_ASSERT_EQUAL_INT(2, obstacle_ahead(box_on_forks, 0.2f, true));          // base robot: an obstacle
  TEST_ASSERT_EQUAL_INT(-1, obstacle_ahead(box_on_forks, 0.2f, true, true));   // forklift: the load sensor
  const uint16_t wall_left[3] = {60, 1200, 30};
  TEST_ASSERT_EQUAL_INT(0, obstacle_ahead(wall_left, 0.2f, true, true));       // side sensors still stop it
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_start_up_states);
  RUN_TEST(test_homing_finds_the_bottom_then_rests_just_above);
  RUN_TEST(test_fork_needs_homing_first);
  RUN_TEST(test_move_up_takes_the_calculated_time);
  RUN_TEST(test_targets_stop_short_of_the_top_switch);
  RUN_TEST(test_top_switch_backs_off_and_sets_the_top);
  RUN_TEST(test_a_loose_wire_faults_instead_of_hiding_a_limit);
  RUN_TEST(test_idle_loop_opening_is_a_fault);
  RUN_TEST(test_stall_times_out);
  RUN_TEST(test_stop_keeps_the_height_and_homing);
  RUN_TEST(test_load_sensor_needs_a_steady_reading);
  RUN_TEST(test_lift_voltage_cap);
  RUN_TEST(test_servo_trim_moves_the_centre_and_flips);
  RUN_TEST(test_console_parses_the_forklift_commands);
  RUN_TEST(test_forklift_front_laser_does_not_stop_the_robot);
  return UNITY_END();
}

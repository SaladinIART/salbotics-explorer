// CP-V8b (D-046, D-045 6): the Explorer 6 surface setups (rover_setups.h): the data table, the selector gates, the
// speed cap, the steering rule in the drive frame, the laser floor rule, the kerb forward gate, the stall time sent
// in Config, and the stuck detector on six measured wheels.
#include <math.h>
#include <unity.h>

#include "rover_console.h"
#include "rover_setups.h"
#include "rover_stuck.h"

using namespace rover;
using namespace rover::setups;

void setUp() {}
void tearDown() {}

static Context still_straight_level() {
  Context c;
  c.tilt_known = true;
  return c;
}

void test_the_table_matches_e6_motion() {
  TEST_ASSERT_EQUAL_FLOAT(0.50f, row(Setup::kFlat).speed_mps);
  TEST_ASSERT_EQUAL_FLOAT(0.35f, row(Setup::kRough).speed_mps);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, row(Setup::kSlope).speed_mps);
  TEST_ASSERT_EQUAL_FLOAT(0.15f, row(Setup::kKerb).speed_mps);
  TEST_ASSERT_EQUAL_UINT16(500, row(Setup::kFlat).stall_ms);
  TEST_ASSERT_EQUAL_UINT16(800, row(Setup::kRough).stall_ms);
  TEST_ASSERT_EQUAL_UINT16(500, row(Setup::kSlope).stall_ms);
  TEST_ASSERT_EQUAL_UINT16(1500, row(Setup::kKerb).stall_ms);
  TEST_ASSERT_TRUE(row(Setup::kSlope).steer == r2::Steering::kArcs);
  TEST_ASSERT_TRUE(row(Setup::kKerb).steer == r2::Steering::kStraight);
  TEST_ASSERT_FALSE(row(Setup::kKerb).obstacle_stop);
  for (int i = 0; i < kSetupCount; ++i) TEST_ASSERT_EQUAL_UINT16(3000, kRows[i].current_limit_ma);
  Setup s;
  TEST_ASSERT_TRUE(from_name("kerb", &s) && s == Setup::kKerb);
  TEST_ASSERT_FALSE(from_name("ice", &s));
}

void test_power_up_flat_and_the_console_words() {
  Selector sel;
  TEST_ASSERT_TRUE(sel.active() == Setup::kFlat);
  Command c = parse_command("setup slope");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kSetup);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, parse_command("setup").a);
  TEST_ASSERT_TRUE(parse_command("setup ice").cmd == Cmd::kBadArgs);
}

void test_while_moving_only_slower_and_never_kerb() {
  Selector sel;
  Context c = still_straight_level();
  c.moving = true;
  TEST_ASSERT_NULL(sel.request(Source::kPhone, Setup::kRough, c));          // slower: fine
  TEST_ASSERT_NOT_NULL(sel.request(Source::kPhone, Setup::kFlat, c));       // faster: stop first
  TEST_ASSERT_NOT_NULL(sel.request(Source::kConsole, Setup::kKerb, c));     // Kerb: stop first
  TEST_ASSERT_NULL(sel.request(Source::kAuto, Setup::kSlope, c));           // the detector's way is the same
  TEST_ASSERT_TRUE(sel.active() == Setup::kSlope);
  TEST_ASSERT_NULL(sel.request(Source::kPhone, Setup::kSlope, c));          // already active
  c.moving = false;
  TEST_ASSERT_NULL(sel.request(Source::kPhone, Setup::kFlat, c));           // stopped: faster is fine
}

void test_kerb_needs_straight_corners_and_a_shallow_tilt() {
  Selector sel;
  Context c = still_straight_level();
  c.max_corner_deg = 10.0f;
  TEST_ASSERT_EQUAL_STRING("straighten the wheels first", sel.request(Source::kConsole, Setup::kKerb, c));
  c.max_corner_deg = 1.0f;
  c.tilt_deg = 14.0f;
  TEST_ASSERT_EQUAL_STRING("too steep for a kerb (over 13.7 deg)", sel.request(Source::kConsole, Setup::kKerb, c));
  c.tilt_known = false;
  TEST_ASSERT_NOT_NULL(sel.request(Source::kConsole, Setup::kKerb, c));
  c.tilt_known = true;
  c.tilt_deg = 13.0f;
  TEST_ASSERT_NULL(sel.request(Source::kConsole, Setup::kKerb, c));
  TEST_ASSERT_TRUE(sel.active() == Setup::kKerb);                            // and it stays there
}

void test_speed_cap_and_the_flat_tilt_cap() {
  TEST_ASSERT_EQUAL_FLOAT(0.50f, speed_limit(Setup::kFlat, true, 5.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.50f, speed_limit(Setup::kFlat, true, 11.0f));   // a hard stop reads 10 deg (CP-V11b)
  TEST_ASSERT_EQUAL_FLOAT(0.25f, speed_limit(Setup::kFlat, true, 13.0f));   // over 12 deg in Flat: Slope's speed
  TEST_ASSERT_EQUAL_FLOAT(0.35f, speed_limit(Setup::kRough, true, 15.0f));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, speed_cap_factor(0.2f, 0.3f, 0.35f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, speed_cap_factor(0.3f, -0.6f, 0.30f));   // the faster wheel to the limit
}

void test_slope_turns_a_spin_into_the_tightest_arc_and_kerb_drops_the_turn() {
  r2::Rover2 a, b, k;
  const r2::Rover2::Out spin = a.step(-0.2f, 0.2f, false, link::kKneeHold, false, 0.02f, r2::Steering::kSpin);
  TEST_ASSERT_TRUE(spin.spin && !spin.steer_limited);
  const r2::Rover2::Out arc = b.step(-0.2f, 0.2f, false, link::kKneeHold, false, 0.02f, r2::Steering::kArcs);
  TEST_ASSERT_FALSE(arc.spin);
  TEST_ASSERT_TRUE(arc.steer_limited);
  TEST_ASSERT_TRUE(arc.drive.steer_cdeg[0] > 0);                             // turning left, forward
  for (int i = 0; i < 20; ++i) b.step(-0.2f, 0.2f, false, link::kKneeHold, false, 0.02f, r2::Steering::kArcs);
  const r2::Rover2::Out arc2 = b.step(-0.2f, 0.2f, false, link::kKneeHold, false, 0.02f, r2::Steering::kArcs);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, arc2.v / r2::min_radius(), arc2.w);        // on the tightest arc
  TEST_ASSERT_TRUE(arc2.v > 0.0f && arc2.v <= 0.2f + 1e-4f);
  const r2::Rover2::Out st = k.step(0.10f, 0.14f, false, link::kKneeHold, false, 0.02f, r2::Steering::kStraight);
  TEST_ASSERT_TRUE(st.steer_limited);
  for (int s = 0; s < r2::kServos; ++s) TEST_ASSERT_EQUAL_INT(0, st.drive.steer_cdeg[s]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, st.w);
}

void test_floor_rule_ignores_the_floor_at_each_knee_height() {
  // CP-V11b (Simulated): a line 5 % under where the lasers' cones meet the floor (0.54 m knees down, 1.29 m at 500)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.07f, floor_m(500));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.57f, floor_m(1000));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.45f, floor_m(0));                       // CP-V14 F5 (Gazebo): was 0.57 m
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.76f, floor_m(250));                     // straight from 0 to 500
  // floor never an obstacle: knees down it reads 0.449 m at nearest while driving (Gazebo), 1.29 m at 500 (SIL)
  TEST_ASSERT_TRUE(kFloorFrac * floor_m(0) < 0.449f && kFloorFrac * floor_m(500) < 1.285f);
  const uint16_t in[3] = {600, 420, 300};
  uint16_t out[3];
  floor_mask(in, out, 3, 0, 1200);                                           // knees down: floor at 405 mm and past
  TEST_ASSERT_EQUAL_UINT16(1200, out[0]);
  TEST_ASSERT_EQUAL_UINT16(1200, out[1]);
  TEST_ASSERT_EQUAL_UINT16(300, out[2]);
  floor_mask(in, out, 3, 500, 1200);                                         // drive height: all real
  TEST_ASSERT_EQUAL_UINT16(600, out[0]);
  // with the knees low the speed cap keeps the stop gap (120 mm + 0.4 s + the 145 mm setback) inside the floor limit
  // at every knee position under 400 (325 < 405 mm at 0); at 400 and up the full 0.50 m/s gap (465 mm) fits
  for (uint16_t k = 0; k < kKneeLowPm; k += 10)
    TEST_ASSERT_TRUE(kLaserSetbackMm + 120.0f + 0.4f * kKneeLowCapMps * 1000.0f < kFloorFrac * floor_m(k) * 1000.0f);
  TEST_ASSERT_TRUE(kLaserSetbackMm + 120.0f + 0.4f * 500.0f < kFloorFrac * floor_m(kKneeLowPm) * 1000.0f);
}

void test_knees_low_cap_the_speed_and_mute_the_flat_warning() {
  // CP-V14 F5 (owner grill 2026-12-08): under 400 the knees are low: 0.15 m/s in every setup, no Flat tilt note
  TEST_ASSERT_TRUE(knees_low(399));
  TEST_ASSERT_FALSE(knees_low(400));
  TEST_ASSERT_EQUAL_FLOAT(0.15f, speed_limit(Setup::kFlat, true, 5.0f, 0));
  TEST_ASSERT_EQUAL_FLOAT(0.15f, speed_limit(Setup::kRough, true, 5.0f, 399));
  TEST_ASSERT_EQUAL_FLOAT(0.50f, speed_limit(Setup::kFlat, true, 5.0f, 400));
  TEST_ASSERT_EQUAL_FLOAT(0.50f, speed_limit(Setup::kFlat, true, 5.0f, 1000));   // knees up: the floor is out of range
  TEST_ASSERT_EQUAL_FLOAT(0.15f, speed_limit(Setup::kKerb, true, 5.0f, 0));
  TEST_ASSERT_TRUE(flat_warn(Setup::kFlat, true, 13.0f, 500));
  TEST_ASSERT_FALSE(flat_warn(Setup::kFlat, true, 13.0f, 0));               // 7.9 deg nose down + braking on a flat floor
  TEST_ASSERT_EQUAL_FLOAT(0.15f, speed_limit(Setup::kFlat, true, 13.0f, 0));
}

void test_kerb_gate_refuses_forward_when_steep_until_the_wheels_touch() {
  KerbGate g;
  TEST_ASSERT_FALSE(g.step(false, 0.1f, true, true, 20.0f, 1200, 0.2f, 0.02f));   // not in Kerb: nothing
  TEST_ASSERT_TRUE(g.step(true, 0.1f, true, true, 14.0f, 1200, 0.2f, 0.02f));     // steep, not touching: refused
  TEST_ASSERT_FALSE(g.step(true, -0.1f, true, true, 14.0f, 1200, 0.2f, 0.02f));   // backing off is fine
  TEST_ASSERT_FALSE(g.step(true, 0.1f, true, true, 10.0f, 1200, 0.2f, 0.02f));    // shallow: fine
  TEST_ASSERT_FALSE(g.step(true, 0.1f, true, true, 10.0f, 70, 0.2f, 0.02f));      // laser under 80 mm: touched
  TEST_ASSERT_TRUE(g.touched());
  TEST_ASSERT_FALSE(g.step(true, 0.1f, true, true, 25.0f, 1200, 0.2f, 0.02f));    // climbing: no gate
  for (int i = 0; i < 60; ++i) g.step(true, 0.0f, false, true, 2.0f, 1200, 0.0f, 0.02f);   // stood still 1.2 s
  TEST_ASSERT_FALSE(g.touched());                                                 // armed again
  TEST_ASSERT_TRUE(g.step(true, 0.1f, true, true, 14.0f, 1200, 2.0f, 0.02f));     // a start's 2.0 A: not a touch
  TEST_ASSERT_FALSE(g.touched());
  TEST_ASSERT_FALSE(g.step(true, 0.1f, true, true, 5.0f, 1200, 2.6f, 0.02f));     // a front wheel pushing: touched
  TEST_ASSERT_TRUE(g.touched());
}

void test_config_carries_the_setup_stall_time_and_kerb_for_the_inchworm() {
  link::Config saved;
  saved.servo_us_centre[0] = 1520;
  TEST_ASSERT_EQUAL_UINT16(800, config_for(saved, Setup::kRough, false).wheel_stall_ms);
  TEST_ASSERT_EQUAL_UINT16(1500, config_for(saved, Setup::kFlat, true).wheel_stall_ms);   // crawling
  TEST_ASSERT_EQUAL_UINT16(1520, config_for(saved, Setup::kSlope, false).servo_us_centre[0]);   // the rest kept
}

void test_edge_fires_once_per_rise() {
  Edge e;
  TEST_ASSERT_TRUE(e.rose(true));
  TEST_ASSERT_FALSE(e.rose(true));
  TEST_ASSERT_FALSE(e.rose(false));
  TEST_ASSERT_TRUE(e.rose(true));
}

void test_stuck_reads_six_wheels_and_the_measured_twist() {
  StuckDetector d;
  float volts[6] = {6, 6, 6, 6, 6, 6}, rpm[6] = {0, 0, 0, 0, 0, 0.5f};
  StuckInputs in;
  in.volts = volts;
  in.rpm = rpm;
  in.wheels = 6;
  in.twist_given = true;
  in.dt_s = 0.02f;
  StuckSign s = StuckSign::kNone;
  for (int i = 0; i < 45 && s == StuckSign::kNone; ++i) s = d.update(in);
  TEST_ASSERT_TRUE(s == StuckSign::kNone);                                    // 0.9 s: not yet
  for (int i = 0; i < 10 && s == StuckSign::kNone; ++i) s = d.update(in);
  TEST_ASSERT_TRUE(s == StuckSign::kStalled);                                 // ~1 s, all six driven, none turning
  rpm[4] = 60.0f;                                                             // one real wheel turning: not stalled
  for (int i = 0; i < 100; ++i) TEST_ASSERT_TRUE(d.update(in) == StuckSign::kNone);
  for (float& v : volts) v = 2.0f;                                            // under the stall volts
  in.w_rads = 1.0f;                                                           // the measured twist turns 1 rad/s...
  in.gyro_ok = true;                                                          // ...the gyro sees nothing
  s = StuckSign::kNone;
  int n = 0;
  for (; n < 40 && s == StuckSign::kNone; ++n) s = d.update(in);
  TEST_ASSERT_TRUE(s == StuckSign::kNoTurn);
  TEST_ASSERT_INT_WITHIN(2, 27, n);                                           // 30 deg at 1 rad/s = 0.52 s
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_table_matches_e6_motion);
  RUN_TEST(test_power_up_flat_and_the_console_words);
  RUN_TEST(test_while_moving_only_slower_and_never_kerb);
  RUN_TEST(test_kerb_needs_straight_corners_and_a_shallow_tilt);
  RUN_TEST(test_speed_cap_and_the_flat_tilt_cap);
  RUN_TEST(test_slope_turns_a_spin_into_the_tightest_arc_and_kerb_drops_the_turn);
  RUN_TEST(test_floor_rule_ignores_the_floor_at_each_knee_height);
  RUN_TEST(test_knees_low_cap_the_speed_and_mute_the_flat_warning);
  RUN_TEST(test_kerb_gate_refuses_forward_when_steep_until_the_wheels_touch);
  RUN_TEST(test_config_carries_the_setup_stall_time_and_kerb_for_the_inchworm);
  RUN_TEST(test_edge_fires_once_per_rise);
  RUN_TEST(test_stuck_reads_six_wheels_and_the_measured_twist);
  return UNITY_END();
}

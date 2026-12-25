// CP-R9: rover 2A on the brain (rover2.h): twist -> six wheels and four corners, the tight-turn clamp, the spin,
// the servo tracker, the measured twist, traction and the drive-link adapter.
#include <math.h>
#include <unity.h>

#include "rover2.h"
#include "rover_stuck.h"
#include "drive_core.h"

using namespace rover;
using namespace rover::r2;

void setUp() {}
void tearDown() {}

static float degf(float r) { return r * 180.0f / (float)M_PI; }

void test_tightest_arc_from_the_lock() {
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.400f, min_radius());          // 0.250 + 0.260 / tan 60
}

void test_straight_ahead() {
  const Cmd c = kinematics(0.4f, 0.0f);
  for (int i = 0; i < kWheels6; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f, c.wheel_mps[i]);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, c.steer_rad[s]);
  TEST_ASSERT_FALSE(c.clamped || c.spin || c.idle);
}

void test_an_arc_turns_every_wheel_about_one_centre() {
  const float v = 0.5f, w = 0.5f, R = v / w;                       // 1 m left of the middle axle's centre
  const Cmd c = kinematics(v, w);
  for (int i = 0; i < kWheels6; ++i) {
    const float a = kWheel[i].servo < 0 ? 0.0f : c.steer_rad[kWheel[i].servo];
    const float dx = kWheel[i].x, dy = kWheel[i].y - R;            // from the centre to the wheel
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, dx * cosf(a) + dy * sinf(a));   // heading square to the radius
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, w * sqrtf(dx * dx + dy * dy), fabsf(c.wheel_mps[i]));
  }
  TEST_ASSERT_TRUE(c.steer_rad[0] > c.steer_rad[1] && c.steer_rad[1] > 0.0f);   // inner front turns more
  TEST_ASSERT_TRUE(c.steer_rad[2] < 0.0f);                          // rear corners turn the other way
}

void test_a_too_tight_turn_is_clamped_to_the_lock() {
  const Cmd c = kinematics(0.2f, 2.0f);
  TEST_ASSERT_TRUE(c.clamped);
  float worst = 0.0f;
  for (int s = 0; s < kServos; ++s) worst = fmaxf(worst, fabsf(c.steer_rad[s]));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, kLockRad, worst);
  TEST_ASSERT_FALSE(kinematics(0.2f, 0.4f).clamped);
}

void test_turn_only_is_a_spin_on_the_spot() {
  const Cmd c = kinematics(0.0f, 1.0f);
  TEST_ASSERT_TRUE(c.spin && !c.clamped);
  for (int s = 0; s < kServos; ++s) {
    TEST_ASSERT_TRUE(fabsf(degf(c.steer_rad[s])) > 40.0f && fabsf(degf(c.steer_rad[s])) < 50.0f);
  }
  float v, w;
  TEST_ASSERT_TRUE(measured_twist(c.wheel_mps, c.steer_rad, 0x3F, &v, &w));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, v);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, w);
  TEST_ASSERT_TRUE(kinematics(0.0f, 0.0f).idle);
}

void test_measured_twist_round_trip_and_without_a_wheel() {
  const Cmd c = kinematics(-0.3f, 0.25f);
  float v, w;
  TEST_ASSERT_TRUE(measured_twist(c.wheel_mps, c.steer_rad, 0x3F, &v, &w));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.3f, v);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.25f, w);
  TEST_ASSERT_TRUE(measured_twist(c.wheel_mps, c.steer_rad, 0x3F & ~(1u << 2), &v, &w));   // one wheel left out
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.25f, w);
}

void test_the_wheels_wait_while_the_corners_swing() {
  SteerTracker t;
  const Cmd spin = kinematics(0.0f, 1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, t.step(spin, 0.02f));              // corners 46 deg away: wheels stand
  float f = 0.0f;
  int n = 0;
  while (f < 1.0f && n < 100) {
    f = t.step(spin, 0.02f);
    ++n;
  }
  TEST_ASSERT_TRUE(n * 0.02f < 0.25f);                             // about 0.16 s at 5 rad/s
  const Cmd idle = kinematics(0.0f, 0.0f);
  t.step(idle, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, spin.steer_rad[0], t.angle(0));   // idle: the corners hold
}

void test_traction_holds_back_a_spinning_wheel() {
  const Cmd c = kinematics(0.3f, 0.0f);
  float s[kWheels6], tgt[kWheels6];
  for (int i = 0; i < kWheels6; ++i) s[i] = tgt[i] = 0.3f;
  s[1] = 0.6f;                                                      // middle-left spins at twice the speed
  const uint8_t held = traction(s, c.steer_rad, tgt);
  TEST_ASSERT_EQUAL_HEX8(1u << 1, held);
  TEST_ASSERT_TRUE(tgt[1] < 0.3f);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, tgt[0]);
}

void test_adapter_builds_the_drive_frame_and_reads_the_status() {
  Rover2 r;
  Rover2::Out o;
  for (int i = 0; i < 20; ++i) o = r.step(0.3f, 0.3f, false, link::kKneeHold, true, 0.02f);
  TEST_ASSERT_INT_WITHIN(2, mps_to_rpm_x10(0.3f), o.drive.wheel_rpm_x10[0]);
  TEST_ASSERT_EQUAL_UINT16(link::kKneeHold, o.drive.knee_target_pm[1]);
  TEST_ASSERT_FALSE(r.link_ok(100));                                // no status yet
  link::Status s;
  for (int i = 0; i < kWheels6; ++i) s.wheel_rpm_x10[i] = mps_to_rpm_x10(0.25f);
  r.status(s, 100);
  TEST_ASSERT_TRUE(r.link_ok(250) && !r.link_ok(301));
  float l, rr;
  r.virtual_wheels(&l, &rr);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.25f, l);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.25f, rr);
  o = r.step(0.3f, 0.3f, true, 500, true, 0.02f);
  TEST_ASSERT_EQUAL_INT16(0, o.drive.wheel_rpm_x10[3]);
  TEST_ASSERT_EQUAL_UINT8(link::kFlagBrake, o.drive.flags);
  TEST_ASSERT_EQUAL_UINT16(500, o.drive.knee_target_pm[0]);
}

void test_adapter_turn_from_the_virtual_skid_wheels() {
  Rover2 r;
  Rover2::Out o;
  const float half = 0.5f * 0.4f * kTrackM * kSkidTrackFactor;      // w = 0.4 rad/s at v = 0.3 m/s
  for (int i = 0; i < 30; ++i) o = r.step(0.3f - half, 0.3f + half, false, link::kKneeHold, false, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.3f, o.v);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.4f, o.w);
  TEST_ASSERT_TRUE(o.drive.steer_cdeg[0] > 0);                      // front-left turns left
}

// A beached rover for the inchworm: the knees follow their target at the L16's speed; the rover gains half the
// rolling end's travel per phase when the ground grips (grip 0: it does not move at all).
struct Beached {
  float knee = 0.0f, gained = 0.0f;
  float grip = 1.0f;
  bool knee_stuck = false;
  Inchworm::Result run(Inchworm& w, int max_scans, float dt = 0.02f) {
    Inchworm::Result r = Inchworm::Result::kRunning;
    for (int n = 0; n < max_scans && r == Inchworm::Result::kRunning; ++n) {
      float wheel[kWheels6];
      uint16_t tgt;
      r = w.step((uint16_t)lroundf(knee), false, gained, dt, wheel, &tgt);
      const float rate = 1000.0f / kKneeStrokeS * dt;
      if (!knee_stuck) knee += fabsf(tgt - knee) <= rate ? tgt - knee : copysignf(rate, tgt - knee);
      float roll = 0.0f;
      for (int i = 0; i < kWheels6; ++i) roll = fmaxf(roll, wheel[i]);
      gained += 0.5f * roll * dt * grip;
    }
    return r;
  }
};

void test_a_spin_command_ignores_the_speed_loops_leftover() {     // E6_GAPS.md A1: the corners swung at 5 mm/s
  Rover2 a, b;
  for (int i = 0; i < 100; ++i) {                                   // the leftover wanders across kSpinBelowMps
    const float left = -0.20f, right = 0.20f + (i % 2 ? 0.014f : 0.006f);
    const auto o = a.step(left, right, false, 500, false, 0.02f, Steering::kSpin, Turn::kSpin);
    const auto ref = b.step(-0.20f, 0.20f, false, 500, false, 0.02f);
    for (int s = 0; s < kServos; ++s)                               // always the spin's corner angles
      TEST_ASSERT_INT_WITHIN(1, ref.drive.steer_cdeg[s], o.drive.steer_cdeg[s]);
  }
}

void test_reachable_tells_a_spin_from_an_arc_by_the_command() {
  float v = 0.0f, w = 2.0f;
  TEST_ASSERT_TRUE(reachable(&v, &w) == Turn::kSpin);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, w);                                 // a spin keeps its rate
  v = 0.05f, w = -0.5f;                                             // tighter than the lock: the tightest arc, same way
  TEST_ASSERT_TRUE(reachable(&v, &w) == Turn::kArc);
  TEST_ASSERT_EQUAL_FLOAT(0.05f, v);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.05f / min_radius(), w);
  v = -0.3f, w = 0.5f;                                              // inside the lock: untouched, backwards too
  TEST_ASSERT_TRUE(reachable(&v, &w) == Turn::kArc);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, w);
  v = 0.3f, w = 0.0f;
  TEST_ASSERT_TRUE(reachable(&v, &w) == Turn::kArc);
  v = 0.0f, w = 0.0f;
  TEST_ASSERT_TRUE(reachable(&v, &w) == Turn::kFromSpeeds);         // nothing asked
}

void test_inchworm_crawls_four_cycles() {
  Inchworm w;
  Beached b;
  w.start(Recovery::kInchCycles);
  TEST_ASSERT_TRUE(w.active());
  const Inchworm::Result r = b.run(w, 100000);
  TEST_ASSERT_TRUE(r == Inchworm::Result::kDone);
  TEST_ASSERT_EQUAL_INT(4, w.cycles_done());
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 4 * kInchStrideM, b.gained);       // about 6 cm a cycle
  TEST_ASSERT_FALSE(w.active());
}

void test_inchworm_stops_early_without_progress() {
  Inchworm w;
  Beached b;
  b.grip = 0.0f;                                                     // dug in: the crawl gains nothing
  w.start(Recovery::kInchCycles);
  TEST_ASSERT_TRUE(b.run(w, 100000) == Inchworm::Result::kNoProgress);
  TEST_ASSERT_EQUAL_INT(2, w.cycles_done());
}

void test_inchworm_faults_when_the_knees_do_not_move() {
  Inchworm w;
  Beached b;
  b.knee_stuck = true;
  w.start(2);
  TEST_ASSERT_TRUE(b.run(w, 100000) == Inchworm::Result::kFault);
}

void test_inchworm_brakes_one_end_while_the_other_rolls() {
  Inchworm w;
  w.start(1);
  float wheel[kWheels6];
  uint16_t k;
  w.step(1000, false, 0.0f, 0.02f, wheel, &k);                       // knees already up: on to the stretch
  w.step(1000, false, 0.0f, 0.02f, wheel, &k);
  TEST_ASSERT_EQUAL_UINT16(0, k);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, wheel[0]);                           // rear-left brakes
  TEST_ASSERT_EQUAL_FLOAT(kInchRollMps, wheel[2]);                   // front-left rolls
  Rover2 r;
  const Rover2::Out o = r.step_wheels(wheel, k, 0.02f);
  TEST_ASSERT_EQUAL_INT16(0, o.drive.steer_cdeg[0]);
  TEST_ASSERT_EQUAL_UINT16(0, o.drive.knee_target_pm[0]);
}

void test_three_cell_pack_judged_per_cell() {     // the 3S motor pack against the 2S thresholds
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, kBattCutoffV, pack_as_2s(9.6f));   // 3.2 V a cell
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, kBattWarnV, pack_as_2s(10.2f));    // 3.4 V a cell
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, kBattFullV, pack_as_2s(12.6f));    // 4.2 V a cell
}

// The self-test against a board whose wheels follow their targets (wheel `swap` turns backwards, `dead` gives no
// counts, `cross` moves wheel cross_to instead).
static WheelTest run_test(int swap, int dead, int cross, int cross_to) {
  WheelTest t;
  t.start();
  float tgt[kWheels6];
  int16_t rpm[kWheels6] = {};
  for (int n = 0; n < 5000 && t.running(); ++n) {
    t.step(rpm, 0.02f, tgt);
    for (int i = 0; i < kWheels6; ++i) rpm[i] = 0;
    for (int i = 0; i < kWheels6; ++i) {
      float r = tgt[i] * 60.0f / ((float)M_PI * kWheelD);
      if (i == swap) r = -r;
      if (i == dead) r = 0.0f;
      const int16_t v = (int16_t)lroundf(r * 10.0f);
      if (i == cross) rpm[cross_to] = v;               // its cable is in another wheel's plug
      else if (i != cross_to) rpm[i] = v;
      else if (cross < 0) rpm[i] = v;
    }
  }
  return t;
}

void test_self_test_passes_a_good_board_and_names_faults() {
  WheelTest ok = run_test(-1, -1, -1, -1);
  TEST_ASSERT_FALSE(ok.running());
  TEST_ASSERT_EQUAL_INT(WheelTest::kSteps, ok.count());
  TEST_ASSERT_EQUAL_INT(0, ok.failures());
  WheelTest sw = run_test(4, -1, -1, -1);                            // middle-right reversed
  TEST_ASSERT_EQUAL_INT(2, sw.failures());
  TEST_ASSERT_TRUE(sw.result(8).hint == WheelTest::Hint::kReversed && sw.result(8).wheel == 4);
  WheelTest dd = run_test(-1, 0, -1, -1);                            // rear-left: no counts
  TEST_ASSERT_TRUE(dd.result(0).hint == WheelTest::Hint::kNoCounts);
  WheelTest cr = run_test(-1, -1, 2, 5);                             // front-left's cable in front-right's plug
  TEST_ASSERT_TRUE(cr.result(4).hint == WheelTest::Hint::kOtherWheel);
}

void test_azero_takes_the_reading_as_the_new_zero() {
  TEST_ASSERT_EQUAL_UINT16(2048 + 102, zero_here(2048, 900));           // read 9 deg: zero moves by 9 deg
  TEST_ASSERT_EQUAL_UINT16(4096 - 50, zero_here(10, -527));            // wraps below 0
  const uint16_t z = zero_here(2048, 1234);
  TEST_ASSERT_INT_WITHIN(5, 0, (int)drive::angle_cdeg(2048 + 1234 * 4096 / 36000, z));   // the board now reads 0
}

void test_kpot_takes_the_reading_at_an_end() {
  TEST_ASSERT_EQUAL_UINT16(287, pot_raw_here(0, 4095, 70));           // not calibrated: permille of the whole range
  TEST_ASSERT_EQUAL_UINT16(3800, pot_raw_here(300, 3800, 1000));
  TEST_ASSERT_EQUAL_UINT16(1350, pot_raw_here(300, 3800, 300));
  TEST_ASSERT_TRUE(pot_calibrated(300, 3800));
  TEST_ASSERT_FALSE(pot_calibrated(0, 4095));                         // the defaults: not calibrated
  TEST_ASSERT_FALSE(pot_calibrated(300, 4095));                       // only the bottom end taken
  TEST_ASSERT_FALSE(pot_calibrated(300, 1000));                       // too close: an end was not reached
  TEST_ASSERT_FALSE(pot_calibrated(3800, 300));                       // reversed: the pot falls as the knee extends
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_kpot_takes_the_reading_at_an_end);
  RUN_TEST(test_tightest_arc_from_the_lock);
  RUN_TEST(test_azero_takes_the_reading_as_the_new_zero);
  RUN_TEST(test_self_test_passes_a_good_board_and_names_faults);
  RUN_TEST(test_three_cell_pack_judged_per_cell);
  RUN_TEST(test_straight_ahead);
  RUN_TEST(test_an_arc_turns_every_wheel_about_one_centre);
  RUN_TEST(test_a_too_tight_turn_is_clamped_to_the_lock);
  RUN_TEST(test_turn_only_is_a_spin_on_the_spot);
  RUN_TEST(test_measured_twist_round_trip_and_without_a_wheel);
  RUN_TEST(test_the_wheels_wait_while_the_corners_swing);
  RUN_TEST(test_traction_holds_back_a_spinning_wheel);
  RUN_TEST(test_adapter_builds_the_drive_frame_and_reads_the_status);
  RUN_TEST(test_adapter_turn_from_the_virtual_skid_wheels);
  RUN_TEST(test_a_spin_command_ignores_the_speed_loops_leftover);
  RUN_TEST(test_reachable_tells_a_spin_from_an_arc_by_the_command);
  RUN_TEST(test_inchworm_crawls_four_cycles);
  RUN_TEST(test_inchworm_stops_early_without_progress);
  RUN_TEST(test_inchworm_faults_when_the_knees_do_not_move);
  RUN_TEST(test_inchworm_brakes_one_end_while_the_other_rolls);
  return UNITY_END();
}

// E6_GAPS B5: does every wheel motor pull? motor_check.h through the real drive::Board, against a simple motor model whose
// pack current is what the motors really take: a motor with a broken wire is dragged along at its neighbours' speed.
#include <math.h>
#include <unity.h>

#include "drive_core.h"
#include "rover_safety.h"

using namespace rover;
using namespace rover::drive;

void setUp() {}
void tearDown() {}

static const uint8_t kMany[] = {0x07, 0x15, 0x33, 0x1F, 0x3E};

struct Robot {
  Board b;
  link::MotorModel m;
  float r_factor = 1.0f, ke_factor = 1.0f;     // the real motors against the model (hot: more resistance)
  float load_a = 0.6f;                         // each motor's share of the drag, as a current
  uint8_t cut = 0, stuck = 0;                  // bit w: wire broken; bit w: driver channel stays off (motor braked)
  bool sensor = true;                          // the pack current sensor works
  float duty[kWheels6] = {}, speed = 0.0f, pack_a = 0.0f, shake = 0.0f;
  double counts = 0.0;
  uint32_t now = 0, rnd = 1;
  uint8_t seen = 0;                            // every wheel ever reported
  uint8_t first = 0;                           // what the first report named
  float noise(float a) {
    rnd = rnd * 1664525u + 1013904223u;
    return a * ((float)(rnd >> 16) / 32768.0f - 1.0f);
  }
  void run(float rpm, float seconds, uint8_t flags = 0) {
    for (int i = 0; i < (int)(seconds * 100.0f); ++i) {
      link::Drive d;
      for (int w = 0; w < kWheels6; ++w) d.wheel_rpm_x10[w] = (int16_t)lroundf(rpm * 10.0f);
      d.flags = flags;
      now += 10;
      b.drive(d, now);
      const float volts = 11.1f, ke = m.ke_v_per_rpm() * ke_factor, r = m.r_ohm() * r_factor;
      float pull = 0.0f;                       // one rigid robot: all wheels turn at one speed
      pack_a = 0.0f;
      for (int w = 0; w < kWheels6; ++w) {
        const float v = (stuck >> w & 1) ? 0.0f : duty[w] * volts;
        const float a = (cut >> w & 1) ? 0.0f : (v - ke * speed) / r;
        pull += a;
        if (!(stuck >> w & 1)) pack_a += duty[w] * a;
      }
      const float drag = 6.0f * load_a * (speed > 0.5f ? 1.0f : (speed < -0.5f ? -1.0f : speed * 2.0f));
      speed += (pull - drag) * 8.0f * 0.01f;   // about 0.1 s to speed up
      counts += speed / 60.0 * 4480.0 * 0.01;
      Inputs in;
      for (int w = 0; w < kWheels6; ++w) in.counts[w] = (int32_t)llround(counts);
      for (int a = 0; a < kAngles; ++a) in.angle_raw[a] = 2048, in.angle_ok[a] = true;
      for (int k = 0; k < kKnees; ++k) in.knee_raw[k] = 2048;
      in.pack_v = volts;
      in.pack_a = sensor ? pack_a + noise(0.05f + shake) : 1.0f;
      const Outputs o = b.step(in, now, 0.01f);
      for (int w = 0; w < kWheels6; ++w) duty[w] = o.duty[w];
      seen |= b.status().dead_motors;
      if (!first) first = b.status().dead_motors;
    }
  }
};

void test_each_dead_motor_is_named_within_ten_seconds() {
  for (int w = 0; w < kWheels6; ++w) {
    Robot r;
    r.cut = (uint8_t)(1u << w);
    r.run(40.0f, 10.0f);
    TEST_ASSERT_EQUAL_HEX8(1u << w, r.seen);
  }
}

// How many are dead decides what the robot may still do, so the first report must be complete (2026-12-29).
void test_the_first_report_names_all_of_them() {
  for (uint8_t cut : kMany)
    for (uint32_t seed = 1; seed <= 20; ++seed) {
      Robot r;
      r.cut = cut;
      r.rnd = seed * 7919u;
      r.shake = 0.1f;
      r.load_a = 0.15f;                        // as below: one motor alone must be able to move it
      r.run(40.0f, 20.0f);
      TEST_ASSERT_EQUAL_HEX8(cut, r.first);
    }
}

void test_a_stop_ends_the_wait_and_tells_what_is_known() {
  MotorCheck c;
  c.pause();
  TEST_ASSERT_EQUAL_HEX8(0, c.dead());
}

void test_healthy_motors_cold_or_hot_never_raise_it() {
  const float rf[] = {0.8f, 1.0f, 1.45f}, kf[] = {1.05f, 1.0f, 0.92f};
  for (int k = 0; k < 3; ++k)
    for (int i = 0; i < 3; ++i) {
      const float rpms[] = {15.0f, 45.0f, -40.0f}, rpm = rpms[i];
      Robot r;
      r.r_factor = rf[k];
      r.ke_factor = kf[k];
      r.run(rpm, 60.0f);
      TEST_ASSERT_EQUAL_HEX8(0, r.seen);
    }
}

void test_a_motor_that_dies_on_the_way_is_found() {
  Robot r;
  r.run(40.0f, 30.0f);
  TEST_ASSERT_EQUAL_HEX8(0, r.seen);
  r.cut = 1u << 4;
  r.run(40.0f, 10.0f);
  TEST_ASSERT_EQUAL_HEX8(1u << 4, r.seen);
}

void test_a_dead_driver_channel_counts_as_a_dead_motor() {
  Robot r;
  r.stuck = 1u << 2;
  r.run(40.0f, 10.0f);
  TEST_ASSERT_EQUAL_HEX8(1u << 2, r.seen);
}

void test_two_motors_on_one_driver_are_both_named() {
  Robot r;
  r.cut = 0x03;
  r.run(40.0f, 14.0f);
  TEST_ASSERT_EQUAL_HEX8(0x03, r.seen);
}

void test_even_with_five_dead_the_last_one_proves_the_sensor() {
  for (uint8_t cut : kMany) {
    Robot r;
    r.load_a = 0.15f;
    r.cut = cut;
    r.run(20.0f, 30.0f);
    TEST_ASSERT_EQUAL_HEX8(cut, r.seen);
  }
}

void test_a_repaired_motor_is_cleared() {
  Robot r;
  r.cut = 1u << 1;
  r.run(40.0f, 10.0f);
  TEST_ASSERT_EQUAL_HEX8(1u << 1, r.b.status().dead_motors);
  r.cut = 0;
  r.run(40.0f, 12.0f);
  TEST_ASSERT_EQUAL_HEX8(0, r.b.status().dead_motors);
}

void test_a_silent_current_sensor_accuses_no_motor() {
  Robot r;
  r.sensor = false;
  r.run(40.0f, 60.0f);
  TEST_ASSERT_EQUAL_HEX8(0, r.seen);
}

void test_wild_current_noise_is_not_a_dead_motor() {
  Robot r;
  r.shake = 1.0f;
  r.run(40.0f, 120.0f);
  TEST_ASSERT_EQUAL_HEX8(0, r.seen);
}

void test_no_nudge_when_asked_not_to_and_none_at_standstill() {
  Robot r;
  r.cut = 1u << 3;
  r.run(40.0f, 20.0f, link::kFlagNoMotorCheck);
  TEST_ASSERT_EQUAL_HEX8(0, r.seen);
  float lo = 9.0f, hi = -9.0f;
  for (int i = 0; i < 200; ++i) {
    r.run(40.0f, 0.01f, link::kFlagNoMotorCheck);
    lo = fminf(lo, r.duty[0]), hi = fmaxf(hi, r.duty[0]);
  }
  TEST_ASSERT_TRUE(hi - lo < 0.03f);                       // steady volts; a nudge is 0.1
  r.run(0.0f, 2.0f);
  for (int i = 0; i < 200; ++i) {
    r.run(0.0f, 0.01f);
    for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_TRUE(fabsf(r.duty[w]) < 0.03f);
  }
}

void test_the_nudge_stays_inside_the_current_limit_and_the_pack() {
  MotorCheck c;
  const link::MotorModel m;
  const bool go[kWheels6] = {true, true, true, true, true, true};
  const float rpm[kWheels6] = {};
  for (int i = 0; i < 300; ++i) {
    float v[kWheels6];
    for (float& x : v) x = 3.0f * m.r_ohm();               // already at 3 A
    c.step(go, rpm, 11.1f, 0.0f, 3.0f, m, v);
    for (float x : v) TEST_ASSERT_TRUE(m.current_a(x, 0.0f) <= 3.001f);
    for (float& x : v) x = -11.0f;
    c.step(go, rpm, 11.1f, 0.0f, 9.0f, m, v);
    for (float x : v) TEST_ASSERT_TRUE(x >= -11.1f);
  }
}

void test_the_brain_crawls_while_a_motor_is_dead() {
  TEST_ASSERT_TRUE(isinf(safety::dead_motor_cap(0)));
  TEST_ASSERT_EQUAL_FLOAT(0.15f, safety::dead_motor_cap(1));
  TEST_ASSERT_EQUAL_FLOAT(0.15f, safety::dead_motor_cap(0x15));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, safety::dead_motor_cap(0x0F));
  const safety::DeadStep want[] = {safety::DeadStep::kNone, safety::DeadStep::kCrawl, safety::DeadStep::kCrawl,
                                   safety::DeadStep::kNoClimb, safety::DeadStep::kNoDrive, safety::DeadStep::kNoDrive,
                                   safety::DeadStep::kNoDrive};
  for (int m = 0; m < 64; ++m) TEST_ASSERT_TRUE(safety::dead_step((uint8_t)m) == want[safety::dead_count((uint8_t)m)]);
  TEST_ASSERT_TRUE(safety::dead_too_steep(0x07, 0.1f, 0.25f));      // three dead, nose up 14 deg: not forward
  TEST_ASSERT_FALSE(safety::dead_too_steep(0x07, -0.1f, 0.25f));    // down is allowed
  TEST_ASSERT_TRUE(safety::dead_too_steep(0x07, -0.1f, -0.25f));
  TEST_ASSERT_FALSE(safety::dead_too_steep(0x07, 0.1f, 0.10f));     // 6 deg is fine
  TEST_ASSERT_FALSE(safety::dead_too_steep(0x03, 0.1f, 0.25f));     // two dead still climbs
  link::Status s, t;
  s.dead_motors = 0x2A;
  uint8_t buf[link::kMaxPayload];
  link::pack(s, buf);
  link::unpack(buf, &t);
  TEST_ASSERT_EQUAL_HEX8(0x2A, t.dead_motors);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_each_dead_motor_is_named_within_ten_seconds);
  RUN_TEST(test_the_first_report_names_all_of_them);
  RUN_TEST(test_a_stop_ends_the_wait_and_tells_what_is_known);
  RUN_TEST(test_healthy_motors_cold_or_hot_never_raise_it);
  RUN_TEST(test_a_motor_that_dies_on_the_way_is_found);
  RUN_TEST(test_a_dead_driver_channel_counts_as_a_dead_motor);
  RUN_TEST(test_two_motors_on_one_driver_are_both_named);
  RUN_TEST(test_even_with_five_dead_the_last_one_proves_the_sensor);
  RUN_TEST(test_a_repaired_motor_is_cleared);
  RUN_TEST(test_a_silent_current_sensor_accuses_no_motor);
  RUN_TEST(test_wild_current_noise_is_not_a_dead_motor);
  RUN_TEST(test_no_nudge_when_asked_not_to_and_none_at_standstill);
  RUN_TEST(test_the_nudge_stays_inside_the_current_limit_and_the_pack);
  RUN_TEST(test_the_brain_crawls_while_a_motor_is_dead);
  return UNITY_END();
}

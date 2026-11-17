// CP-R8: the rover 2A drive board's control core (drive_core.h) against a simple motor model: speed loops, the
// current clamp, the watchdog, the brake, the servos, the knees on today's PCB, the angle sensors and the status.
#include <math.h>
#include <unity.h>

#include "drive_core.h"

using namespace rover;
using namespace rover::drive;

void setUp() {}
void tearDown() {}

// A wheel and its motor: the speed follows the steady-state speed for the applied volts with a 50 ms lag
// (Assumption), from the same Pololu 12 V model the clamp uses; the encoder counts x4 at 4480 per wheel turn.
struct Plant {
  link::MotorModel m;
  float rpm[kWheels6] = {};
  double counts[kWheels6] = {};
  bool stalled[kWheels6] = {};
  void step(const Outputs& o, float pack_v, float dt) {
    for (int w = 0; w < kWheels6; ++w) {
      const float v = o.duty[w] * pack_v;
      const float ss = v / m.ke_v_per_rpm();
      rpm[w] = stalled[w] ? 0.0f : rpm[w] + (ss - rpm[w]) * dt / 0.05f;
      counts[w] += rpm[w] / 60.0f * 4480.0 * dt;
    }
  }
  Inputs inputs(float pack_v = 12.0f) const {
    Inputs in;
    for (int w = 0; w < kWheels6; ++w) in.counts[w] = (int32_t)lround(counts[w]);
    for (int a = 0; a < kAngles; ++a) {
      in.angle_raw[a] = 2048;
      in.angle_ok[a] = true;
    }
    in.pack_v = pack_v;
    in.pack_a = 1.0f;
    return in;
  }
};

static link::Drive drive_at(float rpm) {
  link::Drive d;
  for (int w = 0; w < kWheels6; ++w) d.wheel_rpm_x10[w] = (int16_t)lroundf(rpm * 10.0f);
  return d;
}

// Run t seconds at 100 Hz, sending the same Drive frame every scan; returns the last outputs.
static Outputs run(Board& b, Plant& p, const link::Drive& d, float t, uint32_t* now, bool send = true,
                   bool home = false, float pack_v = 12.0f) {
  Outputs o;
  const float dt = 0.01f;
  for (int i = 0; i < (int)lroundf(t / dt); ++i) {
    *now += 10;
    if (send) b.drive(d, *now);
    Inputs in = p.inputs(pack_v);
    in.knee_home = home;
    o = b.step(in, *now, dt);
    p.step(o, pack_v, dt);
  }
  return o;
}

void test_speed_loops_reach_the_target() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(100.0f), 1.0f, &now);
  const link::Status s = b.status();
  for (int w = 0; w < kWheels6; ++w) {
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 100.0f, p.rpm[w]);
    TEST_ASSERT_INT_WITHIN(30, 1000, s.wheel_rpm_x10[w]);
  }
  TEST_ASSERT_EQUAL_INT(0, s.faults & (link::kLinkLost | link::kCurrentLimit));
}

void test_reverse_and_stop_brakes() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(-60.0f), 1.0f, &now);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, -60.0f, p.rpm[0]);
  const Outputs o = run(b, p, drive_at(0.0f), 1.0f, &now);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, p.rpm[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);                 // stopped: both inputs low (MDD3A brake)
}

void test_a_stalled_wheel_is_held_to_the_current_limit() {
  Board b;
  Plant p;
  p.stalled[2] = true;
  uint32_t now = 0;
  const Outputs o = run(b, p, drive_at(120.0f), 1.0f, &now);
  const link::Status s = b.status();
  TEST_ASSERT_TRUE(s.faults & link::kCurrentLimit);
  TEST_ASSERT_TRUE(s.current_ma[2] <= 3001);                // the MDD3A's 3 A, though the motor would stall at 5.5 A
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.0f * p.m.r_ohm() / 12.0f, o.duty[2]);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 120.0f, p.rpm[0]);         // the other wheels still run
}

void test_watchdog_brakes_and_holds_the_servos_when_the_brain_goes_quiet() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d = drive_at(80.0f);
  d.steer_cdeg[0] = 3000;
  run(b, p, d, 0.5f, &now);
  Outputs o = run(b, p, d, 0.09f, &now, false);             // 90 ms quiet: still running
  TEST_ASSERT_TRUE(o.duty[0] > 0.1f);
  o = run(b, p, d, 0.05f, &now, false);                     // past 100 ms: safe
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  TEST_ASSERT_TRUE(b.status().faults & link::kLinkLost);
  TEST_ASSERT_EQUAL_UINT16(servo_us(3000, 1500), o.servo_us[0]);   // held where it was
  o = run(b, p, d, 0.05f, &now);                            // the next frame clears it
  TEST_ASSERT_FALSE(b.status().faults & link::kLinkLost);
}

void test_brake_flag_and_limp_flag() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(80.0f), 0.5f, &now);
  link::Drive d = drive_at(80.0f);
  d.flags = link::kFlagBrake | link::kFlagServosLimp;
  const Outputs o = run(b, p, d, 0.02f, &now);
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_EQUAL_UINT16(0, o.servo_us[s]);
}

void test_servos_are_limp_until_the_first_frame_then_mapped_and_clamped() {
  Board b;
  Inputs in;
  in.pack_v = 12.0f;
  Outputs o = b.step(in, 10, 0.01f);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_EQUAL_UINT16(0, o.servo_us[s]);
  link::Drive d;
  d.steer_cdeg[0] = 0;
  d.steer_cdeg[1] = 4500;                                   // 45 deg left
  d.steer_cdeg[2] = -9000;                                  // past the 60 deg lock
  b.drive(d, 20);
  o = b.step(in, 20, 0.01f);
  TEST_ASSERT_EQUAL_UINT16(1500, o.servo_us[0]);
  TEST_ASSERT_EQUAL_UINT16(2000, o.servo_us[1]);
  TEST_ASSERT_EQUAL_UINT16(833, o.servo_us[2]);
}

void test_knees_hold_until_asked_then_home_and_go_to_mid_stroke() {
  Board b;
  Plant p;
  uint32_t now = 0;
  Outputs o = run(b, p, link::Drive(), 1.0f, &now);         // default target: hold: nothing moves at power-up
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir);
  link::Drive d;
  d.knee_target_pm[0] = d.knee_target_pm[1] = link::kKneeDrive;
  o = run(b, p, d, 0.5f, &now);
  TEST_ASSERT_EQUAL_INT(-1, o.knee_dir);                    // homing: down to the switch first
  run(b, p, d, 0.02f, &now, true, true);                    // switch closes
  TEST_ASSERT_INT_WITHIN(5, 0, b.status().knee_pm[0]);       // re-zeroed (one scan of travel since)
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeHome);
  o = run(b, p, d, 1.0f, &now);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir);                     // then up toward 500
  o = run(b, p, d, 3.0f, &now);                             // 0.5 x 6.25 s from the switch
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir);
  TEST_ASSERT_INT_WITHIN(link::kKneeDrive / 20 + 20, link::kKneeDrive, b.status().knee_pm[0]);
  TEST_ASSERT_EQUAL_UINT16(b.status().knee_pm[0], b.status().knee_pm[1]);   // one channel for both on this PCB
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeEstimated);
}

void test_knees_fault_when_the_switch_never_closes_and_hold_clears_it() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d;
  d.knee_target_pm[0] = d.knee_target_pm[1] = 1000;
  Outputs o = run(b, p, d, 6.25f * 1.3f + 0.1f, &now);       // homing longer than 1.3 x the stroke
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
  run(b, p, link::Drive(), 0.02f, &now);                   // "hold" acknowledges it
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);
}

void test_knees_stop_when_the_link_is_lost() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d;
  d.knee_target_pm[0] = d.knee_target_pm[1] = link::kKneeDrive;
  run(b, p, d, 0.2f, &now);
  const Outputs o = run(b, p, d, 0.2f, &now, false);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir);
}

void test_angles_wrap_and_missing_sensor_is_a_fault() {
  TEST_ASSERT_EQUAL_INT(0, angle_cdeg(2048, 2048));
  TEST_ASSERT_INT_WITHIN(5, 9000, angle_cdeg(3072, 2048));   // a quarter turn
  TEST_ASSERT_INT_WITHIN(5, -9000, angle_cdeg(1024, 2048));
  TEST_ASSERT_INT_WITHIN(5, -1758, angle_cdeg(4096 - 200, 0));          // wraps through 0 / 4095
  Board b;
  Plant p;
  uint32_t now = 10;
  b.drive(link::Drive(), now);
  Inputs in = p.inputs();
  in.angle_ok[1] = false;
  b.step(in, now, 0.01f);
  TEST_ASSERT_TRUE(b.status().faults & link::kAngleSensor);
}

void test_pack_low_and_status_fields() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d = drive_at(50.0f);
  d.seq = 77;
  run(b, p, d, 0.3f, &now, true, false, 9.3f);
  const link::Status s = b.status();
  TEST_ASSERT_TRUE(s.faults & link::kPackLow);
  TEST_ASSERT_EQUAL_INT(77, s.seq);
  TEST_ASSERT_EQUAL_UINT16(9300, s.pack_mv);
  TEST_ASSERT_TRUE(s.counts[0] > 0);
  uint8_t buf[link::kMaxPayload];
  TEST_ASSERT_EQUAL_INT(link::kStatusLen, link::pack(s, buf));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_speed_loops_reach_the_target);
  RUN_TEST(test_reverse_and_stop_brakes);
  RUN_TEST(test_a_stalled_wheel_is_held_to_the_current_limit);
  RUN_TEST(test_watchdog_brakes_and_holds_the_servos_when_the_brain_goes_quiet);
  RUN_TEST(test_brake_flag_and_limp_flag);
  RUN_TEST(test_servos_are_limp_until_the_first_frame_then_mapped_and_clamped);
  RUN_TEST(test_knees_hold_until_asked_then_home_and_go_to_mid_stroke);
  RUN_TEST(test_knees_fault_when_the_switch_never_closes_and_hold_clears_it);
  RUN_TEST(test_knees_stop_when_the_link_is_lost);
  RUN_TEST(test_angles_wrap_and_missing_sensor_is_a_fault);
  RUN_TEST(test_pack_low_and_status_fields);
  return UNITY_END();
}

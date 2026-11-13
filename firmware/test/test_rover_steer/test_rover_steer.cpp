// Forklift steering bogie (D-024, CP-S4): bogie angle, wheel speeds on the steering geometry, coordinated bogie
// turning, safe stop, servo pulses, PCA9685 registers and the steered odometry.
#include <math.h>
#include <unity.h>

#include "rover_motion.h"
#include "rover_steer.h"

using namespace rover;

void setUp() {}
void tearDown() {}

static const float L = kSteerWheelbaseM, B = 0.5f * kBogieTrackM, F = 0.5f * kTrackM;

void test_bogie_angle_straight_arc_pivot_and_reverse() {
  float t = 1.0f;
  TEST_ASSERT_FALSE(steer_angle_for(0.0f, 0.0f, &t));          // standing still: keep the bogie where it is
  TEST_ASSERT_TRUE(steer_angle_for(0.3f, 0.0f, &t));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, t);                     // straight
  steer_angle_for(0.3f, 0.5f, &t);                              // forward arc to the left: bogie points right
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, atanf(-L * 0.5f / 0.3f), t);
  TEST_ASSERT_TRUE(t < 0.0f);
  steer_angle_for(0.0f, 1.0f, &t);                              // pivot left about the front axle's centre
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -(float)M_PI / 2, t);
  steer_angle_for(0.0f, -1.0f, &t);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, (float)M_PI / 2, t);
  steer_angle_for(-0.3f, 0.5f, &t);                             // reversing while turning left: bogie points left
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, atanf(L * 0.5f / 0.3f), t);
}

// Every wheel must roll at (its distance from the turn centre) x w, with the sign of its travel: no wheel scrubs.
void test_wheels_follow_the_turn_centre() {
  const float v = 0.3f, w = 0.6f;
  float t, out[kWheels];
  steer_angle_for(v, w, &t);
  steer_wheels(v, w, t, 0.0f, out);
  const float yc = v / w;                                       // turn centre, left of the front axle's centre
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, w * (yc - F), out[kFL]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, w * (yc + F), out[kFR]);
  // rear wheels: at the kingpin (-L, 0) plus (0, +-B) turned by the bogie angle
  for (int side = -1; side <= 1; side += 2) {
    const float x = -L - side * B * sinf(t), y = side * B * cosf(t);
    const float r = hypotf(x, y - yc);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, w * r, out[side > 0 ? kRL : kRR]);
  }
}

void test_pivot_turn_and_rolling_the_bogie_at_standstill() {
  float out[kWheels];
  steer_wheels(0.0f, 1.0f, -(float)M_PI / 2, 0.0f, out);       // pivot about the front axle's centre at 1 rad/s
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -F, out[kFL]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, F, out[kFR]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, L - B, out[kRL]);             // the bogie's wheels stand on the centre line
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, L + B, out[kRR]);
  steer_wheels(0.0f, 0.0f, 0.3f, 2.0f, out);                    // body still, bogie turning left at 2 rad/s
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out[kFL]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out[kFR]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f * B, out[kRL]);         // the rear motors roll the bogie round
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f * B, out[kRR]);
}

void test_body_waits_while_the_bogie_swings_then_drives() {
  SteerController c;
  c.reset();
  float out[kWheels];
  const float dt = 0.02f;
  c.step(0.0f, 1.0f, dt, out);                                  // ask for a pivot: bogie must swing to -90 deg
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -rad(kSteerRateDegS) * dt, c.angle());   // rate-limited
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, c.body_fraction());     // far off: the body waits
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out[kFL]);
  TEST_ASSERT_TRUE(out[kRR] < 0.0f && out[kRL] > 0.0f);         // rear wheels roll the bogie clockwise
  int scans = 1;
  while (c.angle() > -rad(kSteerMaxDeg) + 1e-4f && scans < 1000) {
    c.step(0.0f, 1.0f, dt, out);
    ++scans;
  }
  TEST_ASSERT_INT_WITHIN(2, (int)(90.0f / kSteerRateDegS / dt), scans);   // 90 deg at the rate limit
  c.step(0.0f, 1.0f, dt, out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, c.body_fraction());     // lined up: full pivot
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, F, out[kFR]);
}

void test_angle_limit_top_speed_and_safe_stop() {
  SteerController c;
  c.reset();
  float out[kWheels];
  for (int i = 0; i < 200; ++i) c.step(0.0f, -1.0f, 0.02f, out);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, rad(kSteerMaxDeg), c.angle());   // never past 90 deg
  for (int i = 0; i < 200; ++i) c.step(5.0f, 3.0f, 0.02f, out);    // asks for far more than the wheels can do
  for (int w = 0; w < kWheels; ++w) TEST_ASSERT_TRUE(fabsf(out[w]) <= max_wheel_mps() + 1e-4f);
  c.reset(0.0f);
  c.step(0.0f, 1.0f, 0.02f, out);                               // swinging...
  const float a = c.angle();
  c.hold();                                                      // ...safe stop: the bogie stays put
  for (int i = 0; i < 10; ++i) c.step(0.0f, 0.0f, 0.02f, out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, a, c.angle());
  for (int w = 0; w < kWheels; ++w) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out[w]);
}

void test_servo_pulse_and_pca9685_registers() {
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, kServoCentreUs, servo_us(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-2f, kServoCentreUs + kSteerServoSign * 1000.0f, servo_us(rad(90.0f)));
  TEST_ASSERT_FLOAT_WITHIN(1e-2f, servo_us(rad(90.0f)), servo_us(rad(120.0f)));   // clamped
  TEST_ASSERT_EQUAL_UINT8(121, pca9685::prescale(50.0f));                        // datasheet example value
  TEST_ASSERT_EQUAL_UINT16(307, pca9685::us_to_counts(1500.0f, 50.0f));
  const pca9685::RegWrite* p = pca9685::init_plan(50.0f);
  TEST_ASSERT_EQUAL_UINT8(pca9685::kMode1, p[0].reg);
  TEST_ASSERT_EQUAL_UINT8(pca9685::kSleep, p[0].val);                            // asleep before the prescaler
  TEST_ASSERT_EQUAL_UINT8(pca9685::kPrescale, p[1].reg);
  TEST_ASSERT_EQUAL_UINT8(0xA0, p[pca9685::kInitWrites - 1].val);                // restart + auto-increment
  uint8_t b[4];
  pca9685::channel_bytes(307, b);
  TEST_ASSERT_EQUAL_UINT8(0x06 + 4 * 3, pca9685::channel_reg(3));
  TEST_ASSERT_EQUAL_UINT8(307 & 0xFF, b[2]);
  TEST_ASSERT_EQUAL_UINT8(1, b[3]);
}

void test_steered_odometry_pivots_about_the_front_axle() {
  Odometry o;
  o.set_steered(true);
  const float cpr = 1000.0f, m_per_count = (float)M_PI * kWheelDiameterM / cpr;
  int32_t c[kWheels] = {0, 0, 0, 0};
  o.update(c, cpr, 0.0f, false, 0.02f);
  // pivot 90 deg left about the front axle's centre: front wheels +-F x pi/2, rear wheels anything (not used)
  const int steps = 100;
  const float arc = F * (float)M_PI / 2;
  for (int i = 1; i <= steps; ++i) {
    c[kFL] = (int32_t)lroundf(-arc * i / steps / m_per_count);
    c[kFR] = (int32_t)lroundf(arc * i / steps / m_per_count);
    c[kRL] = c[kRR] = 12345 * i;
    o.update(c, cpr, 0.0f, false, 0.02f);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, (float)M_PI / 2, o.pose().th);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, kFrontAxleXM, o.pose().x);   // the centre swings round the front axle
  TEST_ASSERT_FLOAT_WITHIN(0.002f, -kFrontAxleXM, o.pose().y);
}

void test_planner_wheels_back_to_twist() {
  float v, w, l, r;
  twist_to_wheels(0.2f, 0.8f, &l, &r);
  wheels_to_twist(l, r, &v, &w);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, v);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f, w);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_bogie_angle_straight_arc_pivot_and_reverse);
  RUN_TEST(test_wheels_follow_the_turn_centre);
  RUN_TEST(test_pivot_turn_and_rolling_the_bogie_at_standstill);
  RUN_TEST(test_body_waits_while_the_bogie_swings_then_drives);
  RUN_TEST(test_angle_limit_top_speed_and_safe_stop);
  RUN_TEST(test_servo_pulse_and_pca9685_registers);
  RUN_TEST(test_steered_odometry_pivots_about_the_front_axle);
  RUN_TEST(test_planner_wheels_back_to_twist);
  return UNITY_END();
}

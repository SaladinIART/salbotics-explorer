// CP-V8c (D-045, E6_COMMISSIONING.md G1-G7): the commissioning commands' arithmetic and parsing, on the PC.
#include <math.h>
#include <string.h>
#include <unity.h>

#include "drive_core.h"
#include "rover_chassis.h"
#include "rover_commission.h"
#include "rover_console.h"
#include "rover_modes.h"
#include "rover2.h"
#include "rover_safety.h"

using namespace rover;
using namespace rover::commission;

void setUp() {}
void tearDown() {}

void test_g1_counts_a_turn_from_a_hand_turn() {
  TEST_ASSERT_EQUAL_UINT16(4480, cpr_from_turns(44800, 10.0f));
  TEST_ASSERT_EQUAL_UINT16(4480, cpr_from_turns(-44800, 10.0f));        // turned backwards: same count
  TEST_ASSERT_EQUAL_UINT16(0, cpr_from_turns(5000, 10.0f));             // 500 a turn: a dead channel or a miss
  TEST_ASSERT_EQUAL_UINT16(0, cpr_from_turns(250000, 10.0f));
  Command c = parse_command("cal mr 10");                               // the middle wheels have codes too
  TEST_ASSERT_TRUE(c.cmd == Cmd::kCal);
  TEST_ASSERT_EQUAL_INT(4, c.wheel6);
  TEST_ASSERT_EQUAL_INT(-1, c.wheel);
  c = parse_command("cal fl 5");                                        // the kit's codes still work
  TEST_ASSERT_EQUAL_INT(2, c.wheel6);
  TEST_ASSERT_TRUE(c.wheel >= 0);
  TEST_ASSERT_TRUE(parse_command("cal xx 5").cmd == Cmd::kBadArgs);
}

void test_g2_board_step_command_and_timing() {
  Command c = parse_command("bstep ml 60");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kBoardStep);
  TEST_ASSERT_EQUAL_INT(1, c.wheel6);
  TEST_ASSERT_EQUAL_FLOAT(60.0f, c.a);
  TEST_ASSERT_EQUAL_UINT32(3000, c.ms);
  c = parse_command("bstep fr 170 2000 60");
  TEST_ASSERT_EQUAL_INT(5, c.wheel6);
  TEST_ASSERT_EQUAL_UINT32(2000, c.ms);
  TEST_ASSERT_EQUAL_FLOAT(60.0f, c.b);
  TEST_ASSERT_TRUE(parse_command("bstep ml 300").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("bstep zz 60").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(is_motion_cmd(Cmd::kBoardStep));
  TEST_ASSERT_TRUE(is_bench_cmd(c));                                    // service only: wheel off the ground

  BoardStep s;
  float t[kWheels6];
  s.start(1, 170.0f, 2000, 60.0f);
  TEST_ASSERT_TRUE(s.step(10, t));
  TEST_ASSERT_EQUAL_FLOAT(60.0f, t[1]);                                 // the start speed first...
  TEST_ASSERT_EQUAL_FLOAT(0.0f, t[0]);
  for (int i = 0; i < 99; ++i) s.step(10, t);
  TEST_ASSERT_EQUAL_FLOAT(170.0f, t[1]);                                // ...the step at 1 s
  int n = 0;
  while (s.step(10, t)) ++n;
  TEST_ASSERT_INT_WITHIN(1, 199, n);                                    // then 2 s at the new speed
  TEST_ASSERT_FALSE(s.active());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, t[1]);
  s.start(1, 60.0f, 1000, 0.0f);                                        // CP-V11d (F5): one row = 10 ms
  TEST_ASSERT_EQUAL_UINT32(0, s.next_row_ms());
  TEST_ASSERT_EQUAL_UINT32(10, s.next_row_ms());
  TEST_ASSERT_EQUAL_UINT32(20, s.next_row_ms());
}

void test_g2_csv_row_rebuilds_the_applied_volts() {
  link::Status st;
  const link::MotorModel m;
  st.wheel_rpm_x10[2] = 600;                                            // 60 rpm
  const float v = 6.0f;
  st.current_ma[2] = (int16_t)lroundf(m.current_a(v, 60.0f) * 1000.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, v, applied_volts(st, 2));
  char row[64];
  step_row(row, sizeof row, 120, 60.0f, st, 2);
  TEST_ASSERT_EQUAL_STRING_LEN("120,60,60.0,6.00,", row, 17);
  TEST_ASSERT_EQUAL_STRING("t_ms,target_rpm,rpm,volts,current_a", step_header());
}

void test_g3_corner_scale() {
  Command c = parse_command("cscale rl 11.85");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kCornerScale);
  TEST_ASSERT_EQUAL_INT(2, c.wheel);
  TEST_ASSERT_EQUAL_UINT16(1185, scale_x100(c.a));
  TEST_ASSERT_TRUE(parse_command("cscale rl 20").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("cscale").cmd == Cmd::kCornerScale);   // show
  TEST_ASSERT_FALSE(is_bench_cmd(parse_command("cscale")));
  TEST_ASSERT_TRUE(is_bench_cmd(c));
  TEST_ASSERT_EQUAL_FLOAT(drive::kServoUsPerDeg, kServoBuiltinUsPerDeg); // the brain prints the board's built-in
}

void test_g4_angle_sign() {
  Command c = parse_command("asign right reversed");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kAngleSign);
  TEST_ASSERT_EQUAL_INT(2, c.wheel);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, c.a);
  c = parse_command("asign bar normal");
  TEST_ASSERT_EQUAL_INT(0, c.wheel);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.a);
  TEST_ASSERT_TRUE(parse_command("asign left up").cmd == Cmd::kBadArgs);
  // azero on a reversed sensor: the raw zero moves the right way, so it then reads 0
  const uint16_t raw = 2048 + 300;
  const int16_t a = drive::angle_cdeg(raw, 2048, true);
  const uint16_t z = r2::zero_here(2048, a, true);
  TEST_ASSERT_EQUAL_INT(0, drive::angle_cdeg(raw, z, true));
}

void test_g5_level_taken_and_checked() {
  Command c = parse_command("level");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kLevel);
  TEST_ASSERT_TRUE(is_bench_cmd(c));
  LevelTaker lt;
  for (int i = 0; i < kLevelSamples - 1; ++i) TEST_ASSERT_FALSE(lt.add(0.0f, 0.0f, 9.81f));
  TEST_ASSERT_TRUE(lt.add(0.0f, 0.0f, 9.81f));
  TEST_ASSERT_TRUE(lt.done());
  float flat[3];
  lt.ref(flat);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, flat[2]);
  const float a = 20.0f * (float)M_PI / 180.0f;
  const float ramp[3] = {sinf(a), 0.0f, cosf(a)};
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 20.0f, angle_between_deg(flat, ramp));
  // with the saved flat level, a start on the 20 deg ramp reads 20 deg at once (not 0, the G5 risk)
  TiltGuard g;
  g.set_level(flat);
  TEST_ASSERT_TRUE(g.level_known());
  for (int i = 0; i < 300; ++i) g.update(ramp[0] * 9.81f, 0.0f, ramp[2] * 9.81f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, g.angle_deg());
}

void test_g6_current_zero() {
  TEST_ASSERT_TRUE(parse_command("izero").cmd == Cmd::kCurrentZero);
  int16_t off = 0;
  TEST_ASSERT_TRUE(izero_offset(35, 0, &off));
  TEST_ASSERT_EQUAL_INT(35, off);
  TEST_ASSERT_TRUE(izero_offset(-5, 35, &off));                         // read again with the offset in: trims it
  TEST_ASSERT_EQUAL_INT(30, off);
  off = 7;
  TEST_ASSERT_FALSE(izero_offset(250, 0, &off));                        // a load, not an offset: card C5
  TEST_ASSERT_EQUAL_INT(7, off);
}

void test_g7_raw_counts_since_zero() {
  WheelZero z;
  int32_t c[kWheels6] = {100, 200, 300, -400, 500, 600};
  TEST_ASSERT_EQUAL_INT32(300, z.since(c, 2));
  z.zero(c);
  c[4] += 4480;
  TEST_ASSERT_EQUAL_INT32(4480, z.since(c, 4));
  TEST_ASSERT_EQUAL_INT32(0, z.since(c, 3));
  TEST_ASSERT_EQUAL_STRING("mr", wheel6_code(4));
  TEST_ASSERT_EQUAL_INT(4, parse_wheel6("mr"));
}

void test_old_config_is_rejected_cleanly() {
  TEST_ASSERT_TRUE(saved_block_fits(sizeof(link::Config)));
  TEST_ASSERT_FALSE(saved_block_fits(34));                              // an older firmware's block
  // a 34-byte Config frame (an old brain) fails the length check on the board: dropped
  uint8_t payload[34] = {}, f[link::kMaxPayload + 6];
  const int n = link::frame(link::Type::kConfig, payload, 34, f);
  link::Parser p;
  int frames = 0;
  for (int i = 0; i < n; ++i) frames += p.feed(f[i]);
  TEST_ASSERT_EQUAL_INT(0, frames);
}

void test_a_failed_self_test_still_allows_bstep_in_service() {
  safety::Permissives pm;
  pm.test_failed = true;
  pm.service = true;
  TEST_ASSERT_NULL(safety::motion_refused(parse_command("bstep ml 60"), pm));
  pm.service = false;
  TEST_ASSERT_NOT_NULL(safety::motion_refused(parse_command("bstep ml 60"), pm));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_g1_counts_a_turn_from_a_hand_turn);
  RUN_TEST(test_g2_board_step_command_and_timing);
  RUN_TEST(test_g2_csv_row_rebuilds_the_applied_volts);
  RUN_TEST(test_g3_corner_scale);
  RUN_TEST(test_g4_angle_sign);
  RUN_TEST(test_g5_level_taken_and_checked);
  RUN_TEST(test_g6_current_zero);
  RUN_TEST(test_g7_raw_counts_since_zero);
  RUN_TEST(test_old_config_is_rejected_cleanly);
  RUN_TEST(test_a_failed_self_test_still_allows_bstep_in_service);
  return UNITY_END();
}

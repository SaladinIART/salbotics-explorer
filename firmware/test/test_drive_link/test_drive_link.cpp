// CP-R4: the brain <-> drive board link (drive_link.h): frames, the byte parser, the watchdog, the current limit.
#include <math.h>
#include <string.h>
#include <unity.h>

#include "drive_link.h"

using namespace rover::link;

void setUp() {}
void tearDown() {}

// Feed bytes; returns how many valid frames came out (the last one stays in the parser).
static int feed_all(Parser& p, const uint8_t* b, int n) {
  int frames = 0;
  for (int i = 0; i < n; ++i) frames += p.feed(b[i]);
  return frames;
}

void test_payload_lengths_match_the_structs() {
  uint8_t buf[kMaxPayload];
  TEST_ASSERT_EQUAL_INT(kDriveLen, pack(Drive(), buf));
  TEST_ASSERT_EQUAL_INT(kConfigLen, pack(Config(), buf));
  TEST_ASSERT_EQUAL_INT(kStatusLen, pack(Status(), buf));
  TEST_ASSERT_TRUE(kStatusLen <= kMaxPayload);
  // at 460800 baud (10 bits a byte) both frames at 100 Hz use a small part of the line
  const float load = (kDriveLen + 6 + kStatusLen + 6) * 10.0f * 100.0f / kBaud;
  TEST_ASSERT_TRUE(load < 0.25f);
}

void test_drive_round_trip_through_the_parser() {        // brain -> board
  Drive d;
  for (int i = 0; i < kWheels6; ++i) d.wheel_rpm_x10[i] = (int16_t)(-1200 + 450 * i);
  d.steer_cdeg[0] = 2500;
  d.steer_cdeg[3] = -4500;
  d.knee_target_pm[0] = 250;
  d.knee_target_pm[1] = kKneeDrive;
  d.flags = 2;
  d.seq = 200;
  uint8_t f[80];
  const int n = frame(Type::kDrive, d, f);
  Parser p;
  TEST_ASSERT_EQUAL_INT(1, feed_all(p, f, n));
  TEST_ASSERT_TRUE(p.type() == Type::kDrive);
  Drive e;
  unpack(p.payload(), &e);
  TEST_ASSERT_EQUAL_MEMORY(d.wheel_rpm_x10, e.wheel_rpm_x10, sizeof d.wheel_rpm_x10);
  TEST_ASSERT_EQUAL_MEMORY(d.steer_cdeg, e.steer_cdeg, sizeof d.steer_cdeg);
  TEST_ASSERT_EQUAL_UINT16(250, e.knee_target_pm[0]);
  TEST_ASSERT_EQUAL_UINT16(kKneeDrive, e.knee_target_pm[1]);
  TEST_ASSERT_EQUAL_INT(2, e.flags);
  TEST_ASSERT_EQUAL_INT(200, e.seq);
}

void test_status_and_config_round_trip() {               // board -> brain, and the settings
  Status s;
  s.counts[0] = -123456789;
  s.counts[5] = 2147483000;
  s.wheel_rpm_x10[2] = -1500;
  s.current_ma[4] = 2999;
  s.angle_cdeg[1] = -3520;
  s.pack_mv = 11850;
  s.pack_ma = -150;
  s.faults = kCurrentLimit | kWheelStall;
  s.seq = 7;
  uint8_t f[80];
  Parser p;
  TEST_ASSERT_EQUAL_INT(1, feed_all(p, f, frame(Type::kStatus, s, f)));
  Status t;
  unpack(p.payload(), &t);
  TEST_ASSERT_EQUAL_INT32(-123456789, t.counts[0]);
  TEST_ASSERT_EQUAL_INT32(2147483000, t.counts[5]);
  TEST_ASSERT_EQUAL_INT(-1500, t.wheel_rpm_x10[2]);
  TEST_ASSERT_EQUAL_INT(2999, t.current_ma[4]);
  TEST_ASSERT_EQUAL_INT(-3520, t.angle_cdeg[1]);
  TEST_ASSERT_EQUAL_INT(11850, t.pack_mv);
  TEST_ASSERT_EQUAL_INT(-150, t.pack_ma);
  TEST_ASSERT_EQUAL_INT(kCurrentLimit | kWheelStall, t.faults);
  Config c;
  c.counts_per_rev = 4480;
  c.current_limit_ma = 2500;
  c.servo_us_centre[2] = 1530;
  c.knee_pot_lo[1] = 287;                                   // CP-V2c: the pot ends and the stall time travel too
  c.knee_pot_hi[0] = 3811;
  c.wheel_stall_ms = 700;
  c.servo_us_per_deg_x100[3] = 1185;                        // CP-V8c: G3, G4, G6 travel too
  c.angle_reversed = 5;
  c.pack_ma_offset = -35;
  TEST_ASSERT_EQUAL_INT(1, feed_all(p, f, frame(Type::kConfig, c, f)));
  Config d;
  unpack(p.payload(), &d);
  TEST_ASSERT_EQUAL_INT(4480, d.counts_per_rev);
  TEST_ASSERT_EQUAL_INT(2500, d.current_limit_ma);
  TEST_ASSERT_EQUAL_INT(1530, d.servo_us_centre[2]);
  TEST_ASSERT_EQUAL_INT(287, d.knee_pot_lo[1]);
  TEST_ASSERT_EQUAL_INT(3811, d.knee_pot_hi[0]);
  TEST_ASSERT_EQUAL_INT(4095, d.knee_pot_hi[1]);
  TEST_ASSERT_EQUAL_INT(700, d.wheel_stall_ms);
  TEST_ASSERT_EQUAL_INT(1185, d.servo_us_per_deg_x100[3]);
  TEST_ASSERT_EQUAL_INT(0, d.servo_us_per_deg_x100[0]);
  TEST_ASSERT_EQUAL_INT(5, d.angle_reversed);
  TEST_ASSERT_EQUAL_INT(-35, d.pack_ma_offset);
  TEST_ASSERT_EQUAL_INT(46, kConfigLen);                    // grew once, 34 -> 46 (CP-V8c)
  TEST_ASSERT_TRUE(kConfigLen <= kMaxPayload);
}

void test_corrupted_frames_are_dropped_and_the_parser_resyncs() {
  Drive d;
  d.wheel_rpm_x10[0] = 500;
  uint8_t f[80], line[400];
  const int n = frame(Type::kDrive, d, f);
  int k = 0;
  const uint8_t noise[] = {0x00, 0xA5, 0x13, 0xA5, 0xA5, 0x5A};   // junk, a false start, a sync with nothing after
  memcpy(line + k, noise, sizeof noise);
  k += sizeof noise;
  memcpy(line + k, f, n);                                         // a good frame
  line[k + 6] ^= 0x01;                                            // ...with one bit flipped in its payload
  k += n;
  memcpy(line + k, f, n);                                         // then a good one
  k += n;
  memcpy(line + k, f, n - 3);                                     // and half of another (the line breaks)
  k += n - 3;
  memcpy(line + k, f, n);                                         // the next complete one still gets through
  k += n;
  Parser p;
  TEST_ASSERT_EQUAL_INT(2, feed_all(p, line, k));
  TEST_ASSERT_TRUE(p.bad() >= 1);
  // a wrong length for the type is refused before any payload is collected
  uint8_t bad_len[] = {kSync0, kSync1, (uint8_t)Type::kDrive, 5, 1, 2, 3, 4, 5, 0, 0};
  Parser q;
  TEST_ASSERT_EQUAL_INT(0, feed_all(q, bad_len, sizeof bad_len));
  TEST_ASSERT_EQUAL_UINT32(1, q.bad());
}

void test_watchdog_makes_the_outputs_safe_after_100_ms() {
  Watchdog w;
  TEST_ASSERT_FALSE(w.ok(0));                                     // nothing received yet: safe
  w.fed(1000);
  TEST_ASSERT_TRUE(w.ok(1050));
  TEST_ASSERT_TRUE(w.ok(1000 + kTimeoutMs));
  TEST_ASSERT_FALSE(w.ok(1000 + kTimeoutMs + 1));                 // 10 frames missed: brake
  w.fed(1200);
  TEST_ASSERT_TRUE(w.ok(1210));                                   // the next good frame re-arms it
  w.fed(0xFFFFFFF0u);                                             // millis() wraps after 49 days
  TEST_ASSERT_TRUE(w.ok(0x00000020u));
}

void test_current_limit_from_the_motor_table() {
  MotorModel m;                                                   // Pololu 37D 12 V 70:1
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.18f, m.r_ohm());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, m.stall_a, m.current_a(12.0f, 0.0f));          // stalled at 12 V: 5.5 A
  TEST_ASSERT_FLOAT_WITHIN(0.02f, m.no_load_a, m.current_a(12.0f, m.no_load_wheel_rpm));
  bool held = false;
  // a stalled wheel asked for full voltage gets only 3 A worth
  const float v = limit_volts(m, 12.0f, 0.0f, 3.0f, &held);
  TEST_ASSERT_TRUE(held);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.0f, m.current_a(v, 0.0f));
  // turning freely at 100 rpm, a normal request is untouched
  const float free_v = 0.7f * 12.0f;
  TEST_ASSERT_EQUAL_FLOAT(free_v, limit_volts(m, free_v, 100.0f, 3.0f, &held));
  TEST_ASSERT_FALSE(held);
  // reversing hard at speed (plugging) is limited too
  const float r = limit_volts(m, -12.0f, 120.0f, 3.0f, &held);
  TEST_ASSERT_TRUE(held);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -3.0f, m.current_a(r, 120.0f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_payload_lengths_match_the_structs);
  RUN_TEST(test_drive_round_trip_through_the_parser);
  RUN_TEST(test_status_and_config_round_trip);
  RUN_TEST(test_corrupted_frames_are_dropped_and_the_parser_resyncs);
  RUN_TEST(test_watchdog_makes_the_outputs_safe_after_100_ms);
  RUN_TEST(test_current_limit_from_the_motor_table);
  return UNITY_END();
}

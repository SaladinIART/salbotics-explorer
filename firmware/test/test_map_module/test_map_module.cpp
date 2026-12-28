// CP-L9 (D-049): the lidar module's logic on made-up lidar data: checks, broken bytes, packets, who listens, when Wi-Fi may start.
#include <unity.h>

#include "map_module.h"

using namespace rover::mapmodule;

void setUp() {}
void tearDown() {}

static void make(uint8_t* f, uint16_t speed, uint16_t start, uint16_t end, uint16_t mm) {
  f[0] = kHead;
  f[1] = kVer;
  put16(f + 2, speed);
  put16(f + 4, start);
  for (int i = 0; i < kPoints; ++i) { put16(f + 6 + 3 * i, (uint16_t)(mm + i)); f[8 + 3 * i] = (uint8_t)(200 + i); }
  put16(f + 42, end);
  put16(f + 44, 1234);
  f[46] = crc8(f, 46);
}

static int feed(Parser& p, const uint8_t* d, int n) {
  int got = 0;
  for (int i = 0; i < n; ++i) got += p.push(d[i]);
  return got;
}

void test_crc_gives_the_makers_table() {
  const uint8_t want[8] = {0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae};   // the first values of lipkg.cpp's CrcTable
  for (int i = 0; i < 8; ++i) {
    const uint8_t b = (uint8_t)i;
    TEST_ASSERT_EQUAL_HEX8(want[i], crc8(&b, 1));
  }
}

void test_a_good_frame_is_read() {
  uint8_t f[47];
  make(f, 3600, 35900, 692, 1500);               // over the zero mark
  Parser p;
  TEST_ASSERT_EQUAL_INT(1, feed(p, f, 47));
  TEST_ASSERT_EQUAL_UINT16(3600, p.frame().speed);
  TEST_ASSERT_EQUAL_UINT16(35900, p.frame().start);
  TEST_ASSERT_EQUAL_UINT16(692, p.frame().end);
  TEST_ASSERT_EQUAL_UINT16(1511, get16(p.frame().points + 33));
  TEST_ASSERT_EQUAL_UINT8(211, p.frame().points[35]);
}

void test_every_single_broken_byte_is_noticed_and_the_next_frame_is_not_lost() {
  uint8_t d[94];
  for (int k = 0; k < 47; ++k) {
    make(d, 3600, 1000, 1792, 0x2C54);           // distances that look like a start of a frame
    make(d + 47, 3600, 1864, 2656, 900);
    d[k] ^= 0x10;
    Parser p;
    TEST_ASSERT_EQUAL_INT(1, feed(p, d, 94));
    TEST_ASSERT_EQUAL_UINT16(1864, p.frame().start);
  }
}

void test_starting_in_the_middle_and_missing_bytes() {
  uint8_t d[141];
  for (int i = 0; i < 3; ++i) make(d + 47 * i, 3600, (uint16_t)(1000 + 864 * i), (uint16_t)(1792 + 864 * i), 700);
  Parser p;
  TEST_ASSERT_EQUAL_INT(2, feed(p, d + 20, 121));
  Parser q;
  feed(q, d, 60);                                // 13 bytes of the second one, then a hole of 10
  TEST_ASSERT_EQUAL_INT(1, feed(q, d + 70, 71));
  TEST_ASSERT_EQUAL_UINT32(2, q.good());
}

void test_a_frame_that_spans_too_much_is_refused() {
  uint8_t f[47];
  make(f, 3600, 1000, 2400, 700);                // 14 deg: at most 12.96
  Parser p;
  TEST_ASSERT_EQUAL_INT(0, feed(p, f, 47));
  TEST_ASSERT_EQUAL_UINT32(1, p.bad());
}

void test_packet_layout_and_numbers() {
  uint8_t f[47];
  Parser p;
  Packer k(0x11223344);
  for (int i = 0; i < kPerPacket; ++i) {
    TEST_ASSERT_FALSE(k.due(1000 + 2 * i));
    make(f, 3600, (uint16_t)(864 * i), (uint16_t)(864 * i + 792), 500);
    feed(p, f, 47);
    k.add(p.frame(), 1000 + 2 * i);
  }
  TEST_ASSERT_TRUE(k.due(1040));
  k.add(p.frame(), 1041);                        // one too many must not overrun
  TEST_ASSERT_EQUAL_INT(kPacketBytes, k.close(1050, 3));
  const uint8_t* d = k.data();
  const uint8_t head[20] = {'E', '6', 'L', '1', 0x44, 0x33, 0x22, 0x11, 0, 0, 0, 0, 0x1A, 4, 0, 0, 0x10, 0x0E, 21, 3};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(head, d, 20);
  TEST_ASSERT_EQUAL_UINT16(50, get16(d + 20));
  TEST_ASSERT_EQUAL_UINT16(10, get16(d + 20 + 20 * kEntryBytes));
  TEST_ASSERT_EQUAL_UINT16(864 * 20, get16(d + 22 + 20 * kEntryBytes));
  k.add(p.frame(), 2000);
  TEST_ASSERT_FALSE(k.due(2079));
  TEST_ASSERT_TRUE(k.due(2080));                 // it does not fill up: send it anyway
  k.close(2080, 3);
  TEST_ASSERT_EQUAL_UINT8(1, d[8]);
  TEST_ASSERT_EQUAL_UINT8(0, d[19]);             // bad frames are told once
  TEST_ASSERT_EQUAL_INT(kHeadBytes, k.close(3000, 3));   // "I am here", the lidar is silent
}

void test_the_distance_straight_ahead() {
  Frame f;
  for (int i = 0; i < kPoints; ++i) put16(f.points + 3 * i, (uint16_t)(1000 + i));
  f.start = 35640; f.end = 432;                  // 5 readings before the zero mark, 6 after it
  TEST_ASSERT_EQUAL_INT(1005, ahead_mm(f));
  f.start = 0; f.end = 792;
  TEST_ASSERT_EQUAL_INT(1000, ahead_mm(f));
  f.start = 864; f.end = 1656;
  TEST_ASSERT_EQUAL_INT(-1, ahead_mm(f));
  f.start = f.end = 0;
  TEST_ASSERT_EQUAL_INT(-1, ahead_mm(f));
}

void test_a_busy_moment_does_not_shift_the_time_stamps() {
  TEST_ASSERT_EQUAL_UINT32(5000, came_in(5000, 0));
  TEST_ASSERT_EQUAL_UINT32(4980, came_in(5000, 470));   // ten more frames wait: this one came in 20 ms ago
}

void test_one_laptop_at_a_time_and_silence_when_nobody_asks() {
  const uint8_t ask[] = {'E', '6', 'L', '?'};
  Listener l;
  TEST_ASSERT_FALSE(l.active(0));
  TEST_ASSERT_FALSE(l.hear((const uint8_t*)"hello", 5, 7, 9, 100));
  TEST_ASSERT_TRUE(l.hear(ask, 4, 7, 9, 100));
  TEST_ASSERT_FALSE(l.hear(ask, 4, 8, 9, 3000));
  TEST_ASSERT_TRUE(l.active(3099));
  TEST_ASSERT_FALSE(l.active(3100));
  TEST_ASSERT_TRUE(l.hear(ask, 4, 8, 9, 3100));  // the first one is gone
  TEST_ASSERT_TRUE(l.hear(ask, 4, 8, 10, 3200)); // the same laptop, its program started again
  TEST_ASSERT_EQUAL_UINT16(10, l.port());
}

void test_wifi_waits_for_a_steady_lidar_but_not_for_ever() {
  RadioGate g;
  uint32_t t = 500;
  for (; t < 1500; t += 2) { g.frame((uint16_t)(t * 2), t); TEST_ASSERT_FALSE(g.on(t)); }   // speeding up
  for (; t < 2430; t += 2) { g.frame(3600, t); TEST_ASSERT_FALSE(g.on(t)); }
  for (; t < 2600; t += 2) g.frame(3600, t);
  TEST_ASSERT_TRUE(g.on(t));
  RadioGate dead;
  TEST_ASSERT_FALSE(dead.on(9999));
  TEST_ASSERT_TRUE(dead.on(10000));
  RadioGate gaps;
  for (t = 0; t < 5000; t += 300) gaps.frame(3600, t);
  TEST_ASSERT_FALSE(gaps.on(5000));
}

void test_the_wifi_line() {
  char n[33] = "old", p[33] = "old";
  TEST_ASSERT_TRUE(parse_wifi("wifi My Robot 12 secret-123", n, p));
  TEST_ASSERT_EQUAL_STRING("My Robot 12", n);
  TEST_ASSERT_EQUAL_STRING("secret-123", p);
  TEST_ASSERT_FALSE(parse_wifi("wifi Robot short", n, p));
  TEST_ASSERT_FALSE(parse_wifi("wifi secret-123", n, p));
  TEST_ASSERT_FALSE(parse_wifi("hello", n, p));
  TEST_ASSERT_EQUAL_STRING("My Robot 12", n);    // a wrong line changes nothing
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_crc_gives_the_makers_table);
  RUN_TEST(test_a_good_frame_is_read);
  RUN_TEST(test_every_single_broken_byte_is_noticed_and_the_next_frame_is_not_lost);
  RUN_TEST(test_starting_in_the_middle_and_missing_bytes);
  RUN_TEST(test_a_frame_that_spans_too_much_is_refused);
  RUN_TEST(test_packet_layout_and_numbers);
  RUN_TEST(test_the_distance_straight_ahead);
  RUN_TEST(test_a_busy_moment_does_not_shift_the_time_stamps);
  RUN_TEST(test_one_laptop_at_a_time_and_silence_when_nobody_asks);
  RUN_TEST(test_wifi_waits_for_a_steady_lidar_but_not_for_ever);
  RUN_TEST(test_the_wifi_line);
  return UNITY_END();
}

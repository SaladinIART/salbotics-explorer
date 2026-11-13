// Rover CP-P7: phone dashboard logic (Wi-Fi name and password, driver lock, allowed commands, telemetry, CSV log).
#include <math.h>
#include <string.h>
#include <unity.h>

#include "rover_web.h"

using namespace rover;

void setUp() {}
void tearDown() {}

void test_wifi_name_and_password_come_from_the_mac() {
  const uint8_t a[6] = {0x34, 0x85, 0x18, 0x01, 0xAB, 0x12};
  const uint8_t b[6] = {0x34, 0x85, 0x18, 0x01, 0xAB, 0x13};
  char sa[17], pa[9], sb[17], pb[9], sa2[17], pa2[9];
  wifi_defaults(a, sa, pa);
  wifi_defaults(b, sb, pb);
  wifi_defaults(a, sa2, pa2);
  TEST_ASSERT_EQUAL_STRING("Salbotics-AB12", sa);
  TEST_ASSERT_EQUAL_STRING(sa, sa2);              // same board, same name and password every start
  TEST_ASSERT_EQUAL_STRING(pa, pa2);
  TEST_ASSERT_TRUE(strcmp(sa, sb) != 0 && strcmp(pa, pb) != 0);   // neighbour robots differ
  TEST_ASSERT_EQUAL_INT(kPassLen, (int)strlen(pa));
  for (int i = 0; i < kPassLen; ++i) TEST_ASSERT_NOT_NULL(strchr(kPassAlphabet, pa[i]));
  TEST_ASSERT_NULL(strpbrk(kPassAlphabet, "0O1lI"));   // no look-alike letters
  TEST_ASSERT_TRUE(wifi_pass_ok(pa));
}

void test_passwords_spread_over_many_boards() {
  // 200 boards in a row (last byte counting): no two share a password, and channels use 1, 6 and 11
  char seen[200][9];
  int ch[12] = {};
  for (int k = 0; k < 200; ++k) {
    const uint8_t m[6] = {0x34, 0x85, 0x18, 0x01, (uint8_t)(k >> 8), (uint8_t)k};
    char s[17];
    wifi_defaults(m, s, seen[k]);
    for (int j = 0; j < k; ++j) TEST_ASSERT_TRUE(strcmp(seen[j], seen[k]) != 0);
    ++ch[wifi_channel(m)];
  }
  TEST_ASSERT_TRUE(ch[1] > 50 && ch[6] > 50 && ch[11] > 50);
  TEST_ASSERT_EQUAL_INT(200, ch[1] + ch[6] + ch[11]);
}

void test_password_rules() {
  TEST_ASSERT_TRUE(wifi_pass_ok("abcdefgh"));
  TEST_ASSERT_FALSE(wifi_pass_ok("short"));
  TEST_ASSERT_FALSE(wifi_pass_ok("has space1"));
  TEST_ASSERT_FALSE(wifi_pass_ok("123456789012345678901234567890123"));   // 33 characters
}

void test_first_phone_drives_others_watch() {
  DriverLock lock;
  TEST_ASSERT_FALSE(lock.may_drive(5));
  TEST_ASSERT_TRUE(lock.take(5));
  TEST_ASSERT_FALSE(lock.take(7));               // second phone: watch only
  TEST_ASSERT_TRUE(lock.may_drive(5));
  TEST_ASSERT_FALSE(lock.may_drive(7));
  TEST_ASSERT_FALSE(lock.release(7));             // a watcher cannot release someone else
  TEST_ASSERT_TRUE(lock.closed(5));               // driver's phone disconnects: caller stops the motors
  TEST_ASSERT_TRUE(lock.take(7));                 // now the other phone may drive
  TEST_ASSERT_FALSE(lock.closed(5));
}

void test_phones_cannot_run_bench_only_commands() {
  TEST_ASSERT_TRUE(web_allowed(parse_command("rc 50 0").cmd));
  TEST_ASSERT_TRUE(web_allowed(parse_command("").cmd));          // stop
  TEST_ASSERT_TRUE(web_allowed(parse_command("go 50").cmd));
  TEST_ASSERT_TRUE(web_allowed(parse_command("spid 0.02 0.2").cmd));
  TEST_ASSERT_TRUE(web_allowed(parse_command("lpid 1.6 0 0.1").cmd));
  TEST_ASSERT_FALSE(web_allowed(parse_command("test").cmd));      // self-test needs the stand
  TEST_ASSERT_FALSE(web_allowed(parse_command("motor fl 50").cmd));
  TEST_ASSERT_FALSE(web_allowed(parse_command("cal fl 10").cmd));
  TEST_ASSERT_FALSE(web_allowed(parse_command("wifi pass abcdefgh").cmd));
  TEST_ASSERT_FALSE(web_allowed(parse_command("go 0").cmd));      // bad numbers
  TEST_ASSERT_TRUE(web_allowed(parse_command("vel 0.2 0.5").cmd));  // the ROS 2 bridge drives with vel
}

void test_telemetry_json() {
  Telemetry t;
  t.t_ms = 12345;
  t.batt_v = 7.84f;
  t.batt = "ok";
  t.mode = "move";
  t.rpm[0] = 101.4f;
  t.th = (float)M_PI / 2;
  t.line_ok = false;
  t.tof_ok = true;
  t.tof_mm[2] = 250;
  t.note_id = 3;
  t.note = "STOP: obstacle \"250\" mm";
  char buf[512];
  const int n = telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_GREATER_THAN_INT(0, n);
  TEST_ASSERT_EQUAL_INT(n, (int)strlen(buf));
  TEST_ASSERT_EQUAL_CHAR('{', buf[0]);
  TEST_ASSERT_EQUAL_CHAR('}', buf[n - 1]);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"t\":12345,\"v\":7.84,\"rpm\":[101,0,0,0]"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"th\":90.0"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"vx\":0.000,\"wz\":0.000"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"line\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"tof\":[0,0,250]"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"you\":1,\"taken\":1,\"nid\":3"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"mode\":\"move\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ma\":null,\"cv\":0.00"));             // D-025: no INA219 -> null current
  t.motor_a = 1.25f;
  t.control_v = 8.1f;
  t.control = "ok";
  telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ma\":1.25,\"cv\":8.10,\"cbatt\":\"ok\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"note\":\"STOP: obstacle \\\"250\\\" mm\""));   // quotes escaped
  t.line_ok = true;
  t.line_mm = -12.25f;
  telemetry_json(t, false, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"line\":-12.2"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"you\":0,\"taken\":1"));
  TEST_ASSERT_EQUAL_INT(0, telemetry_json(t, false, false, buf, 40));   // too small: refuses, no overflow
}

void test_csv_log_keeps_the_newest_rows_in_order() {
  LogRow mem[5];
  LogRing ring(mem, 5);
  for (uint32_t i = 0; i < 8; ++i) {
    LogRow r = {};
    r.t_ms = i * 100;
    r.line_mm = NAN;
    ring.add(r);
  }
  TEST_ASSERT_EQUAL_UINT32(5, ring.size());
  for (uint32_t i = 0; i < 5; ++i) TEST_ASSERT_EQUAL_UINT32((i + 3) * 100, ring.at(i).t_ms);   // oldest first
  char line[160];
  LogRow r = {};
  r.t_ms = 1500;
  r.batt_v = 7.5f;
  r.rpm[0] = 120;
  r.line_mm = NAN;
  r.tof_mm[2] = 300;
  r.mode = 3;
  r.motor_a = 0.42f;                             // D-025: motor pack current and the control pack's volts
  r.control_v = 8.05f;
  csv_row(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("1.50,7.50,120,0,0,0,0.000,0.000,0.0,,0,0,300,move,0.42,8.05\n", line);
  r.motor_a = NAN;                               // no INA219: the current column stays empty
  csv_row(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("1.50,7.50,120,0,0,0,0.000,0.000,0.0,,0,0,300,move,,8.05\n", line);
  int commas = 0;
  for (const char* p = csv_header(); *p; ++p) commas += *p == ',';
  int row_commas = 0;
  for (const char* p = line; *p; ++p) row_commas += *p == ',';
  TEST_ASSERT_EQUAL_INT(commas, row_commas);     // same number of columns as the header
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_wifi_name_and_password_come_from_the_mac);
  RUN_TEST(test_passwords_spread_over_many_boards);
  RUN_TEST(test_password_rules);
  RUN_TEST(test_first_phone_drives_others_watch);
  RUN_TEST(test_phones_cannot_run_bench_only_commands);
  RUN_TEST(test_telemetry_json);
  RUN_TEST(test_csv_log_keeps_the_newest_rows_in_order);
  return UNITY_END();
}

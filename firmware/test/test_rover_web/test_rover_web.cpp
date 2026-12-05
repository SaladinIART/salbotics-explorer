// Rover CP-P7: phone dashboard logic (Wi-Fi name and password, driver lock, allowed commands, telemetry, CSV log).
#include <math.h>
#include <string.h>
#include <unity.h>

#include "rover_lift.h"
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
  TEST_ASSERT_TRUE(web_allowed(parse_command("fork 20").cmd));    // CP-F1: the Forklift card lifts
  TEST_ASSERT_TRUE(web_allowed(parse_command("fhome").cmd));
  TEST_ASSERT_TRUE(web_allowed(parse_command("job 45 90 40").cmd));   // CP-F8: the Forklift card runs the job
  TEST_ASSERT_TRUE(web_allowed(parse_command("job take").cmd));
  TEST_ASSERT_FALSE(web_allowed(parse_command("service").cmd));      // service mode: console only
  TEST_ASSERT_FALSE(web_allowed(parse_command("strim 1520").cmd));  // servo trim is a bench setting, like cal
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
  char buf[896];                                 // the robot's own size (CP-V8a: the six-wheel gate)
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
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"lift\":null,\"r2\":null,\"wall\":null,\"bog\":null,\"opm\":\"manual\",\"job\":null,\"tilt\":null,\"slip\":0,\"chas\":\"std\",\"tst\":\"unknown\"}"));   // CP-F1, CP-F6
  TEST_ASSERT_EQUAL_INT(0, telemetry_json(t, false, false, buf, 40));   // too small: refuses, no overflow
  t.r2 = true;                                    // CP-R9: rover 2A linkage angles, knees, corners, faults
  t.r2_link = true;
  t.r2_ang[0] = 12.5f;
  t.r2_ang[1] = -3.0f;
  t.r2_knee[0] = t.r2_knee[1] = 500;
  t.r2_corner[0] = 46.0f;
  t.r2_faults = 0x20;
  TEST_ASSERT_GREATER_THAN_INT(0, telemetry_json(t, false, true, buf, sizeof buf));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"r2\":{\"link\":1,\"ang\":[12.5,-3.0,0.0],\"knee\":[500,500],\"cor\":[46,0,0,0],\"df\":32,\"set\":\"flat\",\"gate\":\"\"}"));
  t.r2_gate = "reset needed";                     // CP-V8a: what holds motion back, shown on every phone
  TEST_ASSERT_GREATER_THAN_INT(0, telemetry_json(t, false, true, buf, sizeof buf));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"df\":32,\"set\":\"flat\",\"gate\":\"reset needed\"},\"wall\""));
  TEST_ASSERT_TRUE(web_allowed(Cmd::kReset));
  TEST_ASSERT_TRUE(web_allowed(Cmd::kSetup));                // CP-V8b: the four setup buttons
  t.r2 = false;                                  // the wall crawler: heading, module, guard state
  t.wall = true;
  t.wall_on = true;
  t.wall_up_deg = -12.4f;
  t.wall_module = true;
  t.wall_state = "sliding";
  TEST_ASSERT_GREATER_THAN_INT(0, telemetry_json(t, false, true, buf, sizeof buf));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"wall\":{\"on\":1,\"up\":-12,\"mod\":1,\"st\":\"sliding\"}"));
}

void test_telemetry_json_forklift() {
  Telemetry t;
  t.batt = "ok";
  t.control = "ok";
  t.lift = true;
  t.lift_state = "not homed";
  t.fork_mm = 0.0f;
  t.loop_closed = true;
  char buf[896];
  TEST_ASSERT_GREATER_THAN_INT(0, telemetry_json(t, true, true, buf, sizeof buf));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"lift\":{\"h\":null,\"homed\":0,\"loop\":1,\"load\":null,\"st\":\"not homed\"}"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"bog\":null,"));
  t.homed = true;
  t.fork_mm = 42.04f;
  t.lift_state = lift_state_name(Lift::State::kMoving);
  t.load = 1;
  t.bogie = true;
  t.bogie_deg = -90.0f;
  telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"lift\":{\"h\":42.0,\"homed\":1,\"loop\":1,\"load\":1,\"st\":\"moving\"}"));
  TEST_ASSERT_NOT_NULL(strstr(buf, ",\"bog\":-90.0,\"opm\":\"manual\",\"job\":null,\"tilt\":null,\"slip\":0,\"chas\":\"std\",\"tst\":\"unknown\"}"));
  t.op_mode = "taken over";                     // CP-F6: who is in charge
  telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, ",\"opm\":\"taken over\",\"job\":null,\"tilt\":null,\"slip\":0,\"chas\":\"std\",\"tst\":\"unknown\"}"));
  t.job = true;                                  // CP-F8: the Auto job and its saved settings
  t.job_step = "carry";
  t.job_state = "paused";
  t.job_a = 45.0f;
  t.job_t = -90.0f;
  t.job_d = 40.0f;
  telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, ",\"job\":{\"a\":45,\"t\":-90,\"d\":40,\"step\":\"carry\",\"st\":\"paused\"},\"tilt\""));
  // The longest frame the robot sends must fit its 896-byte buffer: a 159-character note (g_note) with quotes,
  // the forklift's longest state word, and every number at its widest.
  char note[160];
  for (int i = 0; i < 159; ++i) note[i] = (i % 10 == 0) ? '"' : 'x';
  note[159] = '\0';
  t.note = note;
  t.lift_state = lift_state_name(Lift::State::kBackingOff);
  t.t_ms = 4294967295u;
  t.note_id = 4294967295u;
  t.batt = "monitor lost";
  t.control = "low: charge soon";
  for (int w = 0; w < kWheels; ++w) t.rpm[w] = -999.0f;
  t.x = t.y = -999.999f;
  t.th = -3.14f;
  t.tof_ok = true;
  for (int k = 0; k < 3; ++k) t.tof_mm[k] = 65535;
  t.line_ok = true;
  t.line_mm = -999.9f;
  t.motor_a = -99.99f;
  t.fork_mm = -999.9f;
  t.bogie_deg = -180.0f;
  t.op_mode = "taken over";                     // the longest mode word
  t.job_step = "withdraw";                      // and the longest job words, with 3-digit settings
  t.job_state = "taken over";
  t.job_a = 100.0f;
  t.job_t = -180.0f;
  t.job_d = 100.0f;
  t.chassis = "offroad";                        // CP-O3: the longest chassis and tilt words, a 3-digit tilt
  t.tilt_deg = -179.9f;
  t.tilt_state = "warning";
  t.slip = 255;
  const int n = telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_GREATER_THAN_INT(0, n);
  TEST_ASSERT_LESS_THAN_INT(860, n);             // fits the robot's 896-byte buffer
  {                                              // CP-V8a: the six-wheel's widest frame, with its longest gate text
    Telemetry r = t;
    r.lift = r.job = false;
    r.r2 = true;
    r.chassis = "sixwheel";
    for (int k = 0; k < 3; ++k) r.r2_ang[k] = -179.9f;
    r.r2_knee[0] = r.r2_knee[1] = 1000;
    for (int k = 0; k < 4; ++k) r.r2_corner[k] = -60.0f;
    r.r2_faults = 255;
    r.r2_gate = "the IMU was not found: check it, then restart";
    r.r2_setup = "rough";
    const int m = telemetry_json(r, true, true, buf, sizeof buf);
    TEST_ASSERT_GREATER_THAN_INT(0, m);
    TEST_ASSERT_LESS_THAN_INT(860, m);
  }
  t.tilt_deg = 12.34f;                           // CP-O3: tilt, slip and chassis as the phone reads them
  t.slip = 2;
  t.tilt_state = "ok";
  telemetry_json(t, true, true, buf, sizeof buf);
  TEST_ASSERT_NOT_NULL(strstr(buf, ",\"tilt\":12.3,\"slip\":2,\"chas\":\"offroad\",\"tst\":\"ok\"}"));
}

void test_lift_state_words() {
  TEST_ASSERT_EQUAL_STRING("absent", lift_state_name(Lift::State::kAbsent));
  TEST_ASSERT_EQUAL_STRING("locked", lift_state_name(Lift::State::kLocked));
  TEST_ASSERT_EQUAL_STRING("not homed", lift_state_name(Lift::State::kUnhomed));
  TEST_ASSERT_EQUAL_STRING("homing down", lift_state_name(Lift::State::kHomingDown));
  TEST_ASSERT_EQUAL_STRING("homing up", lift_state_name(Lift::State::kHomingUp));
  TEST_ASSERT_EQUAL_STRING("idle", lift_state_name(Lift::State::kIdle));
  TEST_ASSERT_EQUAL_STRING("moving", lift_state_name(Lift::State::kMoving));
  TEST_ASSERT_EQUAL_STRING("backing off", lift_state_name(Lift::State::kBackingOff));
  TEST_ASSERT_EQUAL_STRING("fault", lift_state_name(Lift::State::kFault));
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
  const float kNone = NAN;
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
  r.opm = 1;                                     // CP-F6: manual
  r.tilt_deg = kNone;                            // CP-O3: no IMU: empty tilt, no slip
  r.fork_mm = kNone;                             // CP-F1: no forklift pack: the 3 forklift columns stay empty
  r.load = -1;
  r.bogie_deg = kNone;
  for (int k = 0; k < 3; ++k) r.r2_ang_cdeg[k] = INT16_MIN;   // CP-R9: not rover 2A: empty angle cells
  csv_row(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("1.50,7.50,120,0,0,0,0.000,0.000,0.0,,0,0,300,move,0.42,8.05,,,,manual,,0,,,\n", line);
  r.fork_mm = 78.0f;                             // forklift with the lasers: height, a box on the forks, bogie
  r.load = 1;
  r.bogie_deg = -90.0f;
  r.tilt_deg = 12.5f;
  r.slip = 3;
  r.r2_ang_cdeg[0] = 1250;                       // CP-R9: rover 2A bar and bogie angles
  r.r2_ang_cdeg[1] = -300;
  r.r2_ang_cdeg[2] = 0;
  csv_row(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("1.50,7.50,120,0,0,0,0.000,0.000,0.0,,0,0,300,move,0.42,8.05,78.0,1,-90.0,manual,12.5,3,"
                           "12.5,-3.0,0.0\n", line);
  r.fork_mm = kNone;
  r.load = -1;
  r.bogie_deg = kNone;
  r.tilt_deg = kNone;
  r.slip = 0;
  for (int k = 0; k < 3; ++k) r.r2_ang_cdeg[k] = INT16_MIN;
  r.motor_a = NAN;                               // no INA219: the current column stays empty
  csv_row(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("1.50,7.50,120,0,0,0,0.000,0.000,0.0,,0,0,300,move,,8.05,,,,manual,,0,,,\n", line);
  int commas = 0;
  for (const char* p = csv_header(); *p; ++p) commas += *p == ',';
  int row_commas = 0;
  for (const char* p = line; *p; ++p) row_commas += *p == ',';
  TEST_ASSERT_EQUAL_INT(commas, row_commas);     // same number of columns as the header
  // CP-F1: the widest row must fit the 224-character buffers in the firmware and the web server.
  LogRow w = {};
  w.t_ms = 4294967295u;
  w.batt_v = w.control_v = w.motor_a = -99.99f;
  for (int k = 0; k < kWheels; ++k) w.rpm[k] = -32768;
  w.x = w.y = -9999.999f;
  w.th = -3.14f;
  w.line_mm = -999.9f;
  for (int k = 0; k < 3; ++k) w.tof_mm[k] = 65535;
  w.mode = 0;
  w.fork_mm = -999.9f;
  w.load = 1;
  w.bogie_deg = -180.0f;
  w.tilt_deg = -179.9f;
  w.slip = 255;
  w.opm = 3;                                     // "taken over": the longest mode word
  for (int k = 0; k < 3; ++k) w.r2_ang_cdeg[k] = -18000;      // CP-R9: rover 2A angles
  char wide[224];
  const int k = csv_row(w, wide, sizeof wide);
  TEST_ASSERT_GREATER_THAN_INT(0, k);
  TEST_ASSERT_LESS_THAN_INT(224, k);
  TEST_ASSERT_EQUAL_UINT(72, sizeof(LogRow));     // CP-R9: 6,000 rows = 432 KB in PSRAM, 1,200 = 86 KB in RAM
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_wifi_name_and_password_come_from_the_mac);
  RUN_TEST(test_passwords_spread_over_many_boards);
  RUN_TEST(test_password_rules);
  RUN_TEST(test_first_phone_drives_others_watch);
  RUN_TEST(test_phones_cannot_run_bench_only_commands);
  RUN_TEST(test_telemetry_json);
  RUN_TEST(test_telemetry_json_forklift);
  RUN_TEST(test_lift_state_words);
  RUN_TEST(test_csv_log_keeps_the_newest_rows_in_order);
  return UNITY_END();
}

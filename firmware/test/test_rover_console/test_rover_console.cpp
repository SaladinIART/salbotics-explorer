// Rover CP-7: console command parser and line reader.
#include <string.h>
#include <unity.h>

#include "rover_console.h"

using namespace rover;

void setUp() {}
void tearDown() {}

void test_empty_line_is_stop() {
  TEST_ASSERT_TRUE(parse_command("").cmd == Cmd::kStop);
  TEST_ASSERT_TRUE(parse_command("   ").cmd == Cmd::kStop);
  TEST_ASSERT_TRUE(parse_command("STOP").cmd == Cmd::kStop);
}

void test_drive_with_default_and_capped_time() {
  Command c = parse_command("drive 50 -20");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kDrive);
  TEST_ASSERT_EQUAL_FLOAT(50, c.a);
  TEST_ASSERT_EQUAL_FLOAT(-20, c.b);
  TEST_ASSERT_EQUAL_UINT32(kDriveDefaultMs, c.ms);
  c = parse_command("Drive 30 0 99999");
  TEST_ASSERT_EQUAL_UINT32(kDriveMaxMs, c.ms);
  c = parse_command("drive 30 0 1500");
  TEST_ASSERT_EQUAL_UINT32(1500, c.ms);
}

void test_drive_rejects_bad_numbers() {
  TEST_ASSERT_TRUE(parse_command("drive 150 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("drive fast 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("drive 50").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("drive 50 0 -5").cmd == Cmd::kBadArgs);
}

void test_motor_names_a_wheel() {
  Command c = parse_command("motor rr -40");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kMotor);
  TEST_ASSERT_EQUAL_INT(kRR, c.wheel);
  TEST_ASSERT_EQUAL_FLOAT(-40, c.a);
  TEST_ASSERT_TRUE(parse_command("motor xx 40").cmd == Cmd::kBadArgs);
}

void test_remote_holds_300_ms_only() {
  Command c = parse_command("rc 60 10");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kRemote);
  TEST_ASSERT_EQUAL_UINT32(kRemoteHoldMs, c.ms);
  TEST_ASSERT_TRUE(parse_command("rc 60 10 5000").cmd == Cmd::kBadArgs);  // a remote cannot ask for a long hold
}

void test_cal_and_simple_commands() {
  Command c = parse_command("cal fl 10");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kCal);
  TEST_ASSERT_EQUAL_INT(kFL, c.wheel);
  TEST_ASSERT_EQUAL_FLOAT(10, c.a);
  TEST_ASSERT_TRUE(parse_command("cal fl 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("test").cmd == Cmd::kTest);
  TEST_ASSERT_TRUE(parse_command("zero").cmd == Cmd::kZero);
  TEST_ASSERT_TRUE(parse_command("watch").cmd == Cmd::kWatch);
  TEST_ASSERT_TRUE(parse_command("help").cmd == Cmd::kHelp);
  TEST_ASSERT_TRUE(parse_command("status").cmd == Cmd::kStatus);
  TEST_ASSERT_TRUE(parse_command("fly 10").cmd == Cmd::kUnknown);
}

static int feed_all(LineReader& r, const char* s, char lines[][64]) {
  int n = 0;
  for (; *s; ++s)
    if (r.feed(*s)) strcpy(lines[n++], r.line());
  return n;
}

void test_line_reader_handles_cr_lf_without_extra_stop() {
  LineReader r;
  char lines[4][64];
  TEST_ASSERT_EQUAL_INT(2, feed_all(r, "drive 50 0\r\nstatus\r\n", lines));  // CR LF: no empty line between
  TEST_ASSERT_EQUAL_STRING("drive 50 0", lines[0]);
  TEST_ASSERT_EQUAL_STRING("status", lines[1]);
  TEST_ASSERT_EQUAL_INT(1, feed_all(r, "test\r", lines));  // CR only
  TEST_ASSERT_EQUAL_INT(2, feed_all(r, "zero\n\n", lines));  // LF then Enter on an empty line = stop
  TEST_ASSERT_EQUAL_STRING("", lines[1]);
}

void test_help_lists_every_command() {
  const char* h = help_text();
  const char* const names[] = {"status", "watch", "test", "drive", "motor", "rc ", "zero", "cal", "stop"};
  for (const char* n : names) TEST_ASSERT_NOT_NULL_MESSAGE(strstr(h, n), n);
}

void test_line_pack_commands() {
  TEST_ASSERT_TRUE(parse_command("lcal").cmd == Cmd::kLineCal);
  TEST_ASSERT_TRUE(parse_command("lshow").cmd == Cmd::kLineShow);
  Command c = parse_command("lgo 40");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kLineGo);
  TEST_ASSERT_EQUAL_FLOAT(40, c.a);
  TEST_ASSERT_TRUE(parse_command("lgo 5").cmd == Cmd::kBadArgs);   // too slow to steer
  TEST_ASSERT_TRUE(parse_command("lgo").cmd == Cmd::kBadArgs);
  c = parse_command("lpid 1.6 0 0.1");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kLinePid);
  TEST_ASSERT_EQUAL_FLOAT(1.6f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(0.1f, c.c);
  TEST_ASSERT_TRUE(parse_command("lpid 1 -1 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("lpid 1 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "lgo <speed>"));
}

void test_closed_loop_commands() {
  Command c = parse_command("go 50");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kGo);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, c.b);          // default speed
  c = parse_command("GO -20 30");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kGo);
  TEST_ASSERT_EQUAL_FLOAT(-20.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(30.0f, c.b);
  TEST_ASSERT_TRUE(parse_command("go 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("go 400").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("go 50 5").cmd == Cmd::kBadArgs);
  c = parse_command("turn -90");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kTurn);
  TEST_ASSERT_EQUAL_FLOAT(-90.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(40.0f, c.b);
  TEST_ASSERT_TRUE(parse_command("turn 800").cmd == Cmd::kBadArgs);
  c = parse_command("square 50");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kSquare);
  TEST_ASSERT_TRUE(parse_command("square 5").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("pose").cmd == Cmd::kPose);
  TEST_ASSERT_TRUE(parse_command("home").cmd == Cmd::kHome);
  TEST_ASSERT_TRUE(parse_command("laser").cmd == Cmd::kLaser);
  c = parse_command("obst off");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kObstacle);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, parse_command("obst on").a);
  TEST_ASSERT_TRUE(parse_command("obst maybe").cmd == Cmd::kBadArgs);
  c = parse_command("spid 0.02 0.2");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kSpeedPid);
  TEST_ASSERT_TRUE(parse_command("spid 2 0.2").cmd == Cmd::kBadArgs);
  const char* const words[] = {"go <cm>", "turn <deg>", "square <cm>", "pose", "home", "laser", "obst <on|off>",
                               "spid <kp>"};
  for (const char* w : words) TEST_ASSERT_NOT_NULL_MESSAGE(strstr(help_text(), w), w);
}

void test_wifi_commands_keep_the_password_case() {
  TEST_ASSERT_TRUE(parse_command("wifi").cmd == Cmd::kWifi);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, parse_command("wifi").a);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, parse_command("wifi on").a);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, parse_command("WIFI OFF").a);
  const Command c = parse_command("wifi pass MyRobot42");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kWifi);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, c.a);
  TEST_ASSERT_EQUAL_STRING("MyRobot42", c.text);
  TEST_ASSERT_TRUE(parse_command("wifi pass short").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("wifi maybe").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "wifi pass <password>"));
  TEST_ASSERT_TRUE(parse_command("resume").cmd == Cmd::kResume);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "resume"));
}

void test_vel_command_for_ros2() {
  Command c = parse_command("vel 0.25 -0.5");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kVelocity);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, c.b);
  TEST_ASSERT_EQUAL_UINT32(kRemoteHoldMs, c.ms);          // must repeat like rc, or the robot stops
  TEST_ASSERT_TRUE(parse_command("vel 2 0").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("vel 0.2").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "vel <m/s> <rad/s>"));
}

void test_wstep_command_for_the_fyp_step_test() {
  Command c = parse_command("wstep 100");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kWheelStep);
  TEST_ASSERT_EQUAL_FLOAT(100.0f, c.a);
  TEST_ASSERT_EQUAL_UINT32(kWheelStepMs, c.ms);
  c = parse_command("wstep -60 3000");
  TEST_ASSERT_EQUAL_FLOAT(-60.0f, c.a);
  TEST_ASSERT_EQUAL_UINT32(3000u, c.ms);
  TEST_ASSERT_TRUE(parse_command("wstep 10").cmd == Cmd::kBadArgs);     // too slow to measure
  TEST_ASSERT_TRUE(parse_command("wstep 400").cmd == Cmd::kBadArgs);    // faster than the motors can go
  TEST_ASSERT_TRUE(parse_command("wstep").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "wstep <rpm> [ms]"));
}

void test_knee_and_rover2_chassis_commands() {    // CP-R9
  Command c = parse_command("knee 500");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kKnee);
  TEST_ASSERT_EQUAL_FLOAT(500.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(65535.0f, parse_command("knee hold").a);
  TEST_ASSERT_EQUAL_FLOAT(1000.0f, parse_command("knee up").a);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, parse_command("knee down").a);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, parse_command("knee").a);
  TEST_ASSERT_TRUE(parse_command("knee 1200").cmd == Cmd::kBadArgs);
  TEST_ASSERT_EQUAL_FLOAT(4.0f, parse_command("chassis crawler").a);   // CP-B3
  c = parse_command("chassis sixwheel");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kChassis);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, c.a);
}

void test_six_wheel_settings_commands() {
  Command c = parse_command("ctrim fr 1520");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kCornerTrim);
  TEST_ASSERT_EQUAL_INT(1, c.wheel);
  TEST_ASSERT_EQUAL_FLOAT(1520.0f, c.a);
  TEST_ASSERT_EQUAL_INT(-1, parse_command("ctrim").wheel);            // show
  TEST_ASSERT_TRUE(parse_command("ctrim fl 1900").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("ctrim xx 1500").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("azero").cmd == Cmd::kAngleZero);
  TEST_ASSERT_EQUAL_FLOAT(6400.0f, parse_command("kstroke 6400").a);
  TEST_ASSERT_TRUE(parse_command("kstroke 100").cmd == Cmd::kBadArgs);
  c = parse_command("bpid 0.08 0.6");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kBoardPid);
  TEST_ASSERT_EQUAL_FLOAT(0.08f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(0.6f, c.b);
  TEST_ASSERT_TRUE(parse_command("bpid 0 1").cmd == Cmd::kBadArgs);
  c = parse_command("kpot");                                          // CP-V2c
  TEST_ASSERT_TRUE(c.cmd == Cmd::kKneePot);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.a);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, parse_command("kpot down").a);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, parse_command("kpot up").a);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, parse_command("kpot reset").a);
  TEST_ASSERT_TRUE(parse_command("kpot middle").cmd == Cmd::kBadArgs);
}

void test_grid_command() {
  TEST_ASSERT_TRUE(parse_command("grid").cmd == Cmd::kGrid);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, parse_command("grid").a);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, parse_command("grid on").a);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, parse_command("grid off").a);
  TEST_ASSERT_TRUE(parse_command("grid maybe").cmd == Cmd::kBadArgs);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, parse_command("grid show fl").a);
  TEST_ASSERT_EQUAL_FLOAT(6.0f, parse_command("grid show rr").a);
  TEST_ASSERT_TRUE(parse_command("grid show").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(parse_command("grid show xx").cmd == Cmd::kBadArgs);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_six_wheel_settings_commands);
  RUN_TEST(test_knee_and_rover2_chassis_commands);
  RUN_TEST(test_empty_line_is_stop);
  RUN_TEST(test_drive_with_default_and_capped_time);
  RUN_TEST(test_drive_rejects_bad_numbers);
  RUN_TEST(test_motor_names_a_wheel);
  RUN_TEST(test_remote_holds_300_ms_only);
  RUN_TEST(test_cal_and_simple_commands);
  RUN_TEST(test_line_reader_handles_cr_lf_without_extra_stop);
  RUN_TEST(test_help_lists_every_command);
  RUN_TEST(test_line_pack_commands);
  RUN_TEST(test_closed_loop_commands);
  RUN_TEST(test_wifi_commands_keep_the_password_case);
  RUN_TEST(test_vel_command_for_ros2);
  RUN_TEST(test_wstep_command_for_the_fyp_step_test);
  RUN_TEST(test_grid_command);
  return UNITY_END();
}

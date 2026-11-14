// CP-F6: who is in charge (start-up, manual, auto job, taken over, service), the service command, and what each
// mode lets the console, the phones and a sketch do.
#include <unity.h>

#include <string.h>

#include "rover_modes.h"

using namespace rover;

void setUp() {}
void tearDown() {}

static Command cmd(const char* line) { return parse_command(line); }

void test_start_up_then_manual() {
  ModeMachine m;
  TEST_ASSERT_TRUE(m.mode() == OpMode::kStartup);
  TEST_ASSERT_FALSE(m.console_allows(cmd("go 50")));            // nothing moves while starting
  TEST_ASSERT_EQUAL_STRING("still starting", m.why());
  TEST_ASSERT_FALSE(m.console_allows(cmd("fork 20")));
  TEST_ASSERT_TRUE(m.console_allows(cmd("status")));
  TEST_ASSERT_TRUE(m.console_allows(cmd("")));                  // stop works in every mode
  TEST_ASSERT_FALSE(m.remote_may_move());
  m.started();
  TEST_ASSERT_TRUE(m.mode() == OpMode::kManual);
  TEST_ASSERT_TRUE(m.console_allows(cmd("go 50")) && m.remote_may_move() && m.sketch_may_move());
  m.started();                                                   // only once
  TEST_ASSERT_TRUE(m.mode() == OpMode::kManual);
}

void test_service_command_parses() {
  TEST_ASSERT_TRUE(cmd("service").cmd == Cmd::kService && cmd("service").a == 1.0f);
  TEST_ASSERT_TRUE(cmd("service off").cmd == Cmd::kService && cmd("service off").a == 0.0f);
  TEST_ASSERT_TRUE(cmd("service on").cmd == Cmd::kBadArgs);
  TEST_ASSERT_TRUE(cmd("service off now").cmd == Cmd::kBadArgs);
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "  service "));
}

void test_bench_commands_only_in_service() {
  ModeMachine m;
  m.started();
  const char* const bench[] = {"test", "cal fl 10", "motor fl 50", "strim 1520", "strim 1520 -1"};
  for (const char* b : bench) {
    TEST_ASSERT_TRUE_MESSAGE(is_bench_cmd(cmd(b)), b);
    TEST_ASSERT_FALSE_MESSAGE(m.console_allows(cmd(b)), b);
    TEST_ASSERT_EQUAL_STRING("type service first (robot on its stand)", m.why());
  }
  TEST_ASSERT_FALSE(is_bench_cmd(cmd("strim")));                // showing the trim is fine anywhere
  TEST_ASSERT_TRUE(m.console_allows(cmd("strim")));
  TEST_ASSERT_FALSE(m.enter_service(true, false));              // still moving
  TEST_ASSERT_EQUAL_STRING("the robot is still moving: stop it first", m.why());
  TEST_ASSERT_FALSE(m.enter_service(false, true));              // forks still moving
  TEST_ASSERT_TRUE(m.enter_service(false, false));
  TEST_ASSERT_TRUE(m.mode() == OpMode::kService);
  for (const char* b : bench) TEST_ASSERT_TRUE_MESSAGE(m.console_allows(cmd(b)), b);
  TEST_ASSERT_TRUE(m.console_allows(cmd("go 20")));             // the console may still drive on the stand
  TEST_ASSERT_FALSE(m.remote_may_move());                       // phones and ROS only watch (and STOP)
  TEST_ASSERT_EQUAL_STRING("service mode: phones may only watch and STOP", m.why());
  TEST_ASSERT_FALSE(m.sketch_may_move());                       // a program waits
  TEST_ASSERT_TRUE(m.enter_service(false, false));              // again: no change
  TEST_ASSERT_FALSE(m.start_job());
  TEST_ASSERT_TRUE(m.leave_service());
  TEST_ASSERT_TRUE(m.mode() == OpMode::kManual);
  TEST_ASSERT_FALSE(m.leave_service());                         // not in service
}

void test_auto_job_take_over_and_resume() {
  ModeMachine m;
  TEST_ASSERT_FALSE(m.start_job());                             // still starting
  m.started();
  TEST_ASSERT_FALSE(m.take_over());                             // no job
  TEST_ASSERT_TRUE(m.start_job());
  TEST_ASSERT_TRUE(m.mode() == OpMode::kAuto);
  TEST_ASSERT_FALSE(m.start_job());                             // one job at a time
  TEST_ASSERT_FALSE(m.console_allows(cmd("go 50")));            // the job drives
  TEST_ASSERT_FALSE(m.console_allows(cmd("fork 20")));
  TEST_ASSERT_TRUE(m.console_allows(cmd("")));                  // STOP always
  TEST_ASSERT_FALSE(m.remote_may_move());
  TEST_ASSERT_FALSE(m.sketch_may_move());
  TEST_ASSERT_FALSE(m.enter_service(false, false));
  TEST_ASSERT_EQUAL_STRING("finish or stop the job first", m.why());
  TEST_ASSERT_TRUE(m.take_over());                              // a person drives mid-job
  TEST_ASSERT_TRUE(m.mode() == OpMode::kTakenOver);
  TEST_ASSERT_TRUE(m.console_allows(cmd("go 50")) && m.remote_may_move());
  TEST_ASSERT_TRUE(m.resume_job());
  TEST_ASSERT_TRUE(m.mode() == OpMode::kAuto);
  TEST_ASSERT_FALSE(m.resume_job());
  m.job_ended();
  TEST_ASSERT_TRUE(m.mode() == OpMode::kManual);
}

void test_mode_words() {
  TEST_ASSERT_EQUAL_STRING("start-up", op_mode_name(OpMode::kStartup));
  TEST_ASSERT_EQUAL_STRING("manual", op_mode_name(OpMode::kManual));
  TEST_ASSERT_EQUAL_STRING("auto job", op_mode_name(OpMode::kAuto));
  TEST_ASSERT_EQUAL_STRING("taken over", op_mode_name(OpMode::kTakenOver));
  TEST_ASSERT_EQUAL_STRING("service", op_mode_name(OpMode::kService));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_start_up_then_manual);
  RUN_TEST(test_service_command_parses);
  RUN_TEST(test_bench_commands_only_in_service);
  RUN_TEST(test_auto_job_take_over_and_resume);
  RUN_TEST(test_mode_words);
  return UNITY_END();
}

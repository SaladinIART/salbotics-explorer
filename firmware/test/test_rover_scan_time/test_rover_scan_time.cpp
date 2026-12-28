// The brain's scan time: longest, late scans, and when to say so.
#include <string.h>
#include <unity.h>

#include "rover_scan_time.h"

using namespace rover;

void setUp() {}
void tearDown() {}

// n scans, one every `ms`, each working 3 ms. Returns how often it wanted to say something.
static int scans(ScanTime& s, uint32_t& t, int n, uint32_t ms, bool moving = true) {
  int said = 0;
  for (int i = 0; i < n; ++i) {
    t += ms * 1000u;
    said += s.start(t);
    s.end(t + 3000u, moving);
  }
  return said;
}

void test_normal_scans_are_quiet() {
  ScanTime s;
  uint32_t t = 0;
  TEST_ASSERT_EQUAL(0, scans(s, t, 5000, 20));
  TEST_ASSERT_EQUAL_FLOAT(20.0f, s.longest_ms());
  TEST_ASSERT_EQUAL_FLOAT(3.0f, s.work_ms());
  TEST_ASSERT_EQUAL_UINT32(0, s.late());
}

void test_the_time_before_the_first_scan_does_not_count() {
  ScanTime s;
  uint32_t t = 9000000u;                       // the start-up took 9 s
  TEST_ASSERT_EQUAL(0, scans(s, t, 1, 20));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.longest_ms());
}

void test_a_late_scan_is_kept_and_said_once() {
  ScanTime s;
  uint32_t t = 0;
  scans(s, t, 10, 20);
  TEST_ASSERT_EQUAL(0, scans(s, t, 1, kScanLateMs));       // just in time
  TEST_ASSERT_EQUAL(1, scans(s, t, 1, kScanLateMs + 1));
  TEST_ASSERT_EQUAL(0, scans(s, t, 20, 70));               // again and again: counted, not said
  TEST_ASSERT_EQUAL_UINT32(21, s.late());
  scans(s, t, 500, 20);                                    // 10 s later
  TEST_ASSERT_EQUAL(1, scans(s, t, 1, 60));
  TEST_ASSERT_EQUAL_FLOAT(70.0f, s.longest_ms());
}

void test_the_message_says_when_the_wheels_were_braked() {
  ScanTime s;
  uint32_t t = 0;
  char m[80];
  scans(s, t, 2, 20);
  scans(s, t, 1, 80);
  s.warning(m, sizeof m, true);
  TEST_ASSERT_EQUAL_STRING("The brain was busy for 80 ms", m);
  scans(s, t, 1, link::kTimeoutMs + 20);
  s.warning(m, sizeof m, true);
  TEST_ASSERT_EQUAL_STRING("The brain was busy for 120 ms: the drive board braked the wheels", m);
  s.warning(m, sizeof m, false);               // the small rover has no drive board
  TEST_ASSERT_EQUAL_STRING("The brain was busy for 120 ms", m);
  s.status(m, sizeof m);
  TEST_ASSERT_EQUAL_STRING("scan 120 ms, longest 120 ms (work 3 ms), late 2", m);
}

void test_at_rest_it_counts_but_says_nothing() {
  ScanTime s;
  uint32_t t = 0;
  scans(s, t, 5, 20, false);
  TEST_ASSERT_EQUAL(0, scans(s, t, 3, 200, false));
  TEST_ASSERT_EQUAL_UINT32(3, s.late());
}

void test_the_clock_may_run_over() {           // micros() starts again at 0 after 71 minutes
  ScanTime s;
  uint32_t t = UINT32_MAX - 30000u;
  TEST_ASSERT_EQUAL(0, scans(s, t, 100, 20));
  TEST_ASSERT_EQUAL_FLOAT(20.0f, s.longest_ms());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_normal_scans_are_quiet);
  RUN_TEST(test_the_time_before_the_first_scan_does_not_count);
  RUN_TEST(test_a_late_scan_is_kept_and_said_once);
  RUN_TEST(test_the_message_says_when_the_wheels_were_braked);
  RUN_TEST(test_at_rest_it_counts_but_says_nothing);
  RUN_TEST(test_the_clock_may_run_over);
  return UNITY_END();
}

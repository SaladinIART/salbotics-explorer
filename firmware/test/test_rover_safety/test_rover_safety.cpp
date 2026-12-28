// CP-V8a (D-042, D-045): Explorer 6 stops, latches and permissives in rover_safety.h and rover_modes.h: the reset
// after motor power, the drive board faults that STOP, the start-up gate, the held tilt stop with its 20 % creep,
// the saved self-test flag, Service-only settings and `job` refused on the six-wheel.
#include <unity.h>

#include <initializer_list>

#include "rover_modes.h"
#include "rover_safety.h"

using namespace rover;
using namespace rover::safety;

void setUp() {}
void tearDown() {}

static Command cmd(const char* line) { return parse_command(line); }

void test_reset_needed_at_power_up_and_after_motor_power_off() {
  ResetLatch r;
  const char* why = "";
  TEST_ASSERT_TRUE(r.needed());                                       // power-up
  TEST_ASSERT_FALSE(r.reset(false, 12000, &why));                     // board silent: refused
  TEST_ASSERT_EQUAL_STRING("the drive board is not answering", why);
  TEST_ASSERT_FALSE(r.reset(true, 300, &why));                        // e-stop still pressed
  TEST_ASSERT_TRUE(r.needed());
  TEST_ASSERT_TRUE(r.reset(true, 11800, &why));
  TEST_ASSERT_FALSE(r.needed());
  TEST_ASSERT_FALSE(r.update(true, 11800));                           // power on: nothing
  TEST_ASSERT_FALSE(r.update(false, 0));                              // a stale reading with the link lost: ignored
  TEST_ASSERT_FALSE(r.needed());
  TEST_ASSERT_TRUE(r.update(true, 4900));                             // e-stop: the pack reads under 5 V
  TEST_ASSERT_TRUE(r.needed());
  TEST_ASSERT_FALSE(r.update(true, 0));                               // reported once
  TEST_ASSERT_FALSE(r.update(true, 11800));                           // power back alone does not clear it
  TEST_ASSERT_TRUE(r.needed());
  TEST_ASSERT_TRUE(r.reset(true, 11800, &why));
}

void test_stall_knee_output_and_reversed_faults_stop_the_others_only_report() {
  TEST_ASSERT_EQUAL_UINT8(link::kWheelStall, new_stop_faults(link::kWheelStall | link::kCurrentLimit, 0));
  TEST_ASSERT_EQUAL_UINT8(link::kKneeFault, new_stop_faults(link::kKneeFault, 0));
  TEST_ASSERT_EQUAL_UINT8(link::kOutputFault, new_stop_faults(link::kOutputFault, 0));
  TEST_ASSERT_EQUAL_UINT8(link::kWheelReversed, new_stop_faults(link::kWheelReversed, 0));
  TEST_ASSERT_EQUAL_UINT8(0, new_stop_faults(link::kCurrentLimit | link::kAngleSensor | link::kPackLow, 0));
  TEST_ASSERT_EQUAL_UINT8(0, new_stop_faults(link::kWheelStall, link::kWheelStall));   // rising edge only
  TEST_ASSERT_EQUAL_UINT8(link::kLinkLost, new_stop_faults(link::kLinkLost, 0));        // CP-V11c: a stop too
  TEST_ASSERT_EQUAL_STRING("the drive board lost our frames: wheels braked; send a new command",
                           stop_fault_why(link::kLinkLost));
  TEST_ASSERT_EQUAL_STRING("a wheel stalled: check it", stop_fault_why(link::kWheelStall));
  TEST_ASSERT_TRUE(*stop_fault_why(link::kOutputFault | link::kWheelStall) == 'd');    // the output fault first
}

void test_tilt_creep_goes_only_the_way_off_the_tilt() {
  float v[4] = {6.0f, 6.0f, -6.0f, -6.0f};
  tilt_creep(v, 4, 12.0f, 0.5f);                             // nose up 30 deg: reverse only, at up to 20 %
  TEST_ASSERT_EQUAL_FLOAT(0.0f, v[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.4f, v[2]);
  float d[2] = {6.0f, -6.0f};
  tilt_creep(d, 2, 12.0f, -0.5f);                            // nose down: forward only
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.4f, d[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, d[1]);
  float r[2] = {6.0f, -6.0f};
  tilt_creep(r, 2, 12.0f, 0.05f);                            // mostly roll: either way
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.4f, r[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.4f, r[1]);
}

void test_a_silent_drive_board_refuses_motion_but_not_stop_or_show() {
  Permissives pm;
  pm.board_silent = true;
  TEST_ASSERT_NOT_NULL(motion_refused(parse_command("vel 0.3 0"), pm));
  TEST_ASSERT_NOT_NULL(motion_refused(parse_command("knee 600"), pm));
  TEST_ASSERT_NULL(motion_refused(parse_command("stop"), pm));
  TEST_ASSERT_NULL(motion_refused(parse_command("status"), pm));
  pm.board_silent = false;
  TEST_ASSERT_NULL(motion_refused(parse_command("vel 0.3 0"), pm));
}

void test_a_sensor_is_lost_after_a_quarter_second_of_silence() {
  SensorWatch w;
  for (int i = 0; i < 100; ++i) TEST_ASSERT_FALSE(w.update(i % 4 == 0, 0.01f));   // a laser: one reading in four scans
  w.update(true, 0.01f);                                              // the last good reading
  int trips = 0, at = -1;
  for (int i = 0; i < 100; ++i)
    if (w.update(false, 0.01f)) {
      ++trips;
      at = i;
    }
  TEST_ASSERT_EQUAL_INT(1, trips);                                    // reported once
  TEST_ASSERT_INT_WITHIN(2, 24, at);
  TEST_ASSERT_TRUE(w.lost());
  TEST_ASSERT_FALSE(w.update(true, 0.01f));                           // back
  TEST_ASSERT_FALSE(w.lost());
  for (int i = 0; i < 10; ++i) TEST_ASSERT_FALSE(w.update(false, 1.0f));   // slow scans of the brain are not silence
}

void test_a_lost_sensor_trips_the_reset_latch_with_its_own_reason() {
  ResetLatch r;
  const char* why = "";
  TEST_ASSERT_TRUE(r.reset(true, 11800, &why));
  TEST_ASSERT_FALSE(r.brake());
  r.trip(tof_lost_why(2));
  TEST_ASSERT_TRUE(r.needed());
  TEST_ASSERT_FALSE(r.brake());                                       // the power never left: hold the place, do not just brake
  Permissives pm;
  pm.reset_needed = r.needed();
  pm.reset_why = r.why();
  TEST_ASSERT_EQUAL_STRING("front laser not answering: check it, then reset", motion_refused(parse_command("vel 0.3 0"), pm));
  TEST_ASSERT_NULL(motion_refused(parse_command("stop"), pm));
  TEST_ASSERT_TRUE(r.reset(true, 11800, &why));
  TEST_ASSERT_TRUE(r.update(true, 300));                              // the e-stop afterwards: its own reason again
  TEST_ASSERT_TRUE(r.brake());
  TEST_ASSERT_EQUAL_STRING("reset needed: motor power was off. Type reset (or Reset on the phone)", r.why());
  TEST_ASSERT_TRUE(r.reset(true, 11800, &why));
  r.trip(tof_lost_why(2));
  TEST_ASSERT_FALSE(r.update(true, 300));                             // the e-stop while already waiting: not said twice ...
  TEST_ASSERT_TRUE(r.brake());                                        // ... but the returning power moves nothing
}

void test_start_up_waits_for_the_board_then_the_imu_not_the_lasers() {
  TEST_ASSERT_TRUE(start_wait(false, true) == StartWait::kBoard);
  TEST_ASSERT_TRUE(start_wait(true, false) == StartWait::kImu);
  TEST_ASSERT_TRUE(start_wait(true, true) == StartWait::kNone);
  TEST_ASSERT_EQUAL_STRING("waiting for the drive board (J18)", start_wait_why(StartWait::kBoard));
}

void test_service_from_start_up_returns_to_start_up_until_the_gate_passes() {
  ModeMachine m;
  TEST_ASSERT_TRUE(m.enter_service(false, false));                    // bench work before the gate
  TEST_ASSERT_TRUE(m.mode() == OpMode::kService);
  TEST_ASSERT_TRUE(m.leave_service());
  TEST_ASSERT_TRUE(m.mode() == OpMode::kStartup);                     // not Manual: the gate has not passed
  TEST_ASSERT_TRUE(m.enter_service(false, false));
  m.started();                                                        // the gate passes while on the stand
  TEST_ASSERT_TRUE(m.mode() == OpMode::kService);
  TEST_ASSERT_TRUE(m.leave_service());
  TEST_ASSERT_TRUE(m.mode() == OpMode::kManual);
}

void test_tilt_hold_trips_over_30_releases_under_27_and_caps_at_20_percent() {
  TiltHold t;
  TEST_ASSERT_EQUAL_INT(0, t.update(false, 45.0f));                   // no "level" yet: nothing
  TEST_ASSERT_EQUAL_INT(0, t.update(true, 29.9f));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, t.cap());
  TEST_ASSERT_EQUAL_INT(1, t.update(true, 30.5f));
  TEST_ASSERT_TRUE(t.held());
  TEST_ASSERT_EQUAL_FLOAT(0.2f, t.cap());
  TEST_ASSERT_EQUAL_INT(0, t.update(true, 28.0f));                    // held: under 30 is not enough
  TEST_ASSERT_TRUE(t.held());
  TEST_ASSERT_EQUAL_INT(-1, t.update(true, 26.9f));
  TEST_ASSERT_FALSE(t.held());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, t.cap());
}

void test_reset_needed_refuses_every_move_but_not_stop_show_or_knee_hold() {
  Permissives p;
  p.reset_needed = true;
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("rc 20 0"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("go 50"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("knee 500"), p));
  TEST_ASSERT_NULL(motion_refused(cmd("knee hold"), p));
  TEST_ASSERT_NULL(motion_refused(cmd("knee"), p));
  TEST_ASSERT_NULL(motion_refused(cmd(""), p));
  TEST_ASSERT_NULL(motion_refused(cmd("status"), p));
  TEST_ASSERT_NULL(motion_refused(cmd("reset"), p));
  TEST_ASSERT_TRUE(cmd("reset").cmd == Cmd::kReset);
}

void test_tilt_held_allows_only_a_persons_repeated_moves() {
  Permissives p;
  p.tilt_held = true;
  TEST_ASSERT_NULL(motion_refused(cmd("rc 50 0"), p));                // phone pad / rc, capped by the caller
  TEST_ASSERT_NULL(motion_refused(cmd("vel 0.2 0"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("drive 20 0"), p));         // a 1 s console drive is not repeated
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("go 50"), p));              // self-driven
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("lgo 30"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("knee up"), p));            // no knee moves
  TEST_ASSERT_NULL(motion_refused(cmd("knee hold"), p));
}

void test_a_failed_self_test_refuses_motion_except_bench_work_in_service() {
  Permissives p;
  p.test_failed = true;
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("rc 20 0"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("knee 500"), p));
  p.service = true;
  TEST_ASSERT_NULL(motion_refused(cmd("test"), p));                   // how it is cleared
  TEST_ASSERT_NULL(motion_refused(cmd("motor fl 20"), p));
  TEST_ASSERT_NULL(motion_refused(cmd("knee 500"), p));
  TEST_ASSERT_NOT_NULL(motion_refused(cmd("wstep 60"), p));
}

void test_six_wheel_settings_change_only_in_service_and_show_anywhere() {
  ModeMachine m;
  m.started();
  for (const char* set : {"ctrim fl 1520", "azero", "bpid 0.05 0.5", "kpot down", "kstroke 6000"}) {
    TEST_ASSERT_FALSE_MESSAGE(m.console_allows(cmd(set)), set);
  }
  for (const char* show : {"ctrim", "bpid", "kpot", "kstroke", "knee 500"}) {
    TEST_ASSERT_TRUE_MESSAGE(m.console_allows(cmd(show)), show);
  }
  TEST_ASSERT_TRUE(m.enter_service(false, false));
  for (const char* set : {"ctrim fl 1520", "azero", "bpid 0.05 0.5", "kpot down", "kstroke 6000"}) {
    TEST_ASSERT_TRUE_MESSAGE(m.console_allows(cmd(set)), set);
  }
}

void test_job_refused_on_the_six_wheel() {
  Permissives p;
  TEST_ASSERT_EQUAL_STRING("no Explorer 6 job yet", motion_refused(cmd("job"), p));
  p.sixwheel = false;
  TEST_ASSERT_NULL(motion_refused(cmd("job"), p));                    // the forklift keeps its job
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_reset_needed_at_power_up_and_after_motor_power_off);
  RUN_TEST(test_stall_knee_output_and_reversed_faults_stop_the_others_only_report);
  RUN_TEST(test_a_sensor_is_lost_after_a_quarter_second_of_silence);
  RUN_TEST(test_a_lost_sensor_trips_the_reset_latch_with_its_own_reason);
  RUN_TEST(test_start_up_waits_for_the_board_then_the_imu_not_the_lasers);
  RUN_TEST(test_service_from_start_up_returns_to_start_up_until_the_gate_passes);
  RUN_TEST(test_tilt_hold_trips_over_30_releases_under_27_and_caps_at_20_percent);
  RUN_TEST(test_reset_needed_refuses_every_move_but_not_stop_show_or_knee_hold);
  RUN_TEST(test_tilt_held_allows_only_a_persons_repeated_moves);
  RUN_TEST(test_a_failed_self_test_refuses_motion_except_bench_work_in_service);
  RUN_TEST(test_six_wheel_settings_change_only_in_service_and_show_anywhere);
  RUN_TEST(test_job_refused_on_the_six_wheel);
  RUN_TEST(test_a_silent_drive_board_refuses_motion_but_not_stop_or_show);
  RUN_TEST(test_tilt_creep_goes_only_the_way_off_the_tilt);
  return UNITY_END();
}

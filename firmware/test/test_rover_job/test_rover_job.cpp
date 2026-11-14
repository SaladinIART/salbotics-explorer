// CP-F7: the Auto job's step chain against a simulated robot: a full job, no box, an obstacle pause and resume,
// blocked 30 s, a box that falls off, a takeover and resume, no lasers, and a person's pause.
#include <math.h>
#include <string.h>
#include <unity.h>

#include "rover_console.h"
#include "rover_job.h"

using namespace rover;

void setUp() {}
void tearDown() {}

// A simple robot: moves at 0.15 m/s or 90 deg/s, the lift at 10 mm/s, a box at x = box_x on the floor.
struct World {
  Job job;
  JobInputs in;
  float go_left_m = 0.0f, turn_left_rad = 0.0f, fork_mm = 0.0f, fork_target = 0.0f;
  bool lifting = false, homing = false;
  float box_x = 0.30f;                // where the forks meet the box (m, along x)
  bool box_on = false, dropped = false, box_falls_in_carry = false;
  float odo_since_drop = 0.0f;
  int beeps = 0, stops = 0;
  char log[400] = "";

  World(bool lasers = true, bool homed = false) {
    in.lasers = lasers;
    in.lift_homed = homed;
    in.now_ms = 1000;
  }
  void note(const char* s) {
    if (strlen(log) + strlen(s) + 2 < sizeof log) {
      strcat(log, s);
      strcat(log, " ");
    }
  }
  void apply(const JobAction& a) {
    char b[32];
    switch (a.kind) {
      case JobAction::Kind::kBeep: ++beeps; note("beep"); break;
      case JobAction::Kind::kHome: homing = lifting = true; fork_target = 0.0f; note("home"); break;
      case JobAction::Kind::kLift:
        lifting = true;
        fork_target = a.amount;
        snprintf(b, sizeof b, "lift%.0f", a.amount);
        note(b);
        break;
      case JobAction::Kind::kGo:
        go_left_m = a.amount / 100.0f;
        in.move_result = 1;
        snprintf(b, sizeof b, "go%.0f", a.amount);
        note(b);
        break;
      case JobAction::Kind::kTurn:
        turn_left_rad = a.amount * (float)M_PI / 180.0f;
        in.move_result = 1;
        snprintf(b, sizeof b, "turn%.0f", a.amount);
        note(b);
        break;
      case JobAction::Kind::kStop:
        ++stops;
        if (go_left_m != 0.0f || turn_left_rad != 0.0f) in.move_result = 3;
        go_left_m = turn_left_rad = 0.0f;
        lifting = homing = false;
        note("stop");
        break;
      default: break;
    }
  }
  void physics() {
    const float dt = 0.02f;
    in.now_ms += 20;
    if (go_left_m != 0.0f) {
      const float ds = fminf(fabsf(go_left_m), 0.15f * dt) * (go_left_m > 0 ? 1.0f : -1.0f);
      in.x += ds * cosf(in.th);
      in.y += ds * sinf(in.th);
      go_left_m -= ds;
      if (dropped) odo_since_drop += fabsf(ds);
      if (fabsf(go_left_m) < 1e-5f) {
        go_left_m = 0.0f;
        in.move_result = 2;
      }
    } else if (turn_left_rad != 0.0f) {
      const float dth = fminf(fabsf(turn_left_rad), 1.57f * dt) * (turn_left_rad > 0 ? 1.0f : -1.0f);
      in.th += dth;
      turn_left_rad -= dth;
      if (fabsf(turn_left_rad) < 1e-5f) {
        turn_left_rad = 0.0f;
        in.move_result = 2;
      }
    }
    if (lifting) {
      const float step = 10.0f * dt;
      if (fabsf(fork_target - fork_mm) <= step) {
        fork_mm = fork_target;
        lifting = false;
        if (homing) in.lift_homed = true;
        homing = false;
      } else {
        fork_mm += fork_target > fork_mm ? step : -step;
      }
    }
    in.move_active = go_left_m != 0.0f || turn_left_rad != 0.0f;
    in.wheels_moving = in.move_active;
    in.lift_busy = lifting;
    if (!box_on && !dropped && fork_mm < 1.0f && in.x >= box_x && fabsf(in.th) < 0.1f) box_on = true;
    if (box_on && fork_mm < 1.0f && job.step() == JobStep::kDrop) {
      box_on = false;
      dropped = true;
    }
    if (box_on && box_falls_in_carry && job.step() == JobStep::kCarry) box_on = false;
    in.load = in.lasers && (box_on || (dropped && odo_since_drop < 0.05f));
  }
  void run(int scans) {
    for (int i = 0; i < scans && job.active(); ++i) {
      apply(job.step(in));
      physics();
    }
  }
};

void test_full_job_with_the_lasers() {
  World w(true, false);
  JobParams p;
  TEST_ASSERT_TRUE(w.job.start(p, w.in));
  TEST_ASSERT_TRUE(w.job.state() == JobState::kWarning);
  TEST_ASSERT_TRUE(w.job.step() == JobStep::kHome);          // not homed yet: home first
  w.run(100);                                                  // 2 s of warning: nothing moves
  TEST_ASSERT_EQUAL_STRING("beep ", w.log);
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
  TEST_ASSERT_EQUAL_STRING("beep home lift0 go45 stop lift20 go-15 turn90 go40 lift0 go-20 beep ", w.log);
  TEST_ASSERT_TRUE(w.dropped && !w.box_on);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.30f - 0.15f, w.in.x);    // stopped at the box, backed out 15 cm, turned left
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.40f - 0.20f, w.in.y);    // carried 40 cm, withdrew 20 cm
  TEST_ASSERT_EQUAL_STRING("job finished: box set down", w.job.note());
}

void test_no_box_fails() {
  World w(true, true);
  w.box_x = 2.0f;                                              // the box is out of reach
  JobParams p;
  TEST_ASSERT_TRUE(w.job.start(p, w.in));
  w.run(5000);
  TEST_ASSERT_TRUE(w.job.state() == JobState::kFailed);
  TEST_ASSERT_EQUAL_STRING("no box found on the forks", w.job.note());
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.45f, w.in.x);             // drove the whole approach, no further
}

void test_obstacle_pauses_then_carries_on() {
  World w(true, true);
  JobParams p;
  w.job.start(p, w.in);
  for (int i = 0; i < 5000 && w.job.step() != JobStep::kCarry; ++i) {
    w.apply(w.job.step(w.in));
    w.physics();
  }
  w.run(60);                                                   // 0.06 m into the carry
  const float y_at_stop = w.in.y;
  w.in.obstacle = true;
  w.run(5);
  TEST_ASSERT_TRUE(w.job.state() == JobState::kPaused);
  TEST_ASSERT_EQUAL_STRING("paused: obstacle ahead (side laser); carries on 3 s after it clears", w.job.note());
  w.run(500);                                                  // 10 s blocked: still paused, not moving
  TEST_ASSERT_TRUE(w.job.state() == JobState::kPaused);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, y_at_stop, w.in.y);
  w.in.obstacle = false;
  w.run(100);                                                  // 2 s clear: not yet
  TEST_ASSERT_TRUE(w.job.state() == JobState::kPaused);
  w.run(60);                                                   // past 3 s: the warning beep, then on
  TEST_ASSERT_TRUE(w.job.state() == JobState::kWarning || w.job.state() == JobState::kRunning);
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.40f - 0.20f, w.in.y);    // the carry still totals 40 cm (resumed, not restarted)
  TEST_ASSERT_EQUAL_INT(3, w.beeps);                           // start, resume, finish
}

void test_blocked_30_s_waits_for_a_person() {
  World w(true, true);
  JobParams p;
  w.job.start(p, w.in);
  for (int i = 0; i < 5000 && w.job.step() != JobStep::kCarry; ++i) {
    w.apply(w.job.step(w.in));
    w.physics();
  }
  w.in.obstacle = true;
  w.run(1600);                                                 // 32 s
  TEST_ASSERT_TRUE(w.job.state() == JobState::kRetriable);
  TEST_ASSERT_EQUAL_STRING("still blocked after 30 s: clear the way, then job resume", w.job.note());
  w.in.obstacle = false;
  w.run(500);                                                  // clear, but it waits for a person
  TEST_ASSERT_TRUE(w.job.state() == JobState::kRetriable);
  TEST_ASSERT_TRUE(w.job.resume(w.in));
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
}

void test_box_falling_off_fails_the_job() {
  World w(true, true);
  w.box_falls_in_carry = true;
  JobParams p;
  w.job.start(p, w.in);
  w.run(5000);
  TEST_ASSERT_TRUE(w.job.state() == JobState::kFailed);
  TEST_ASSERT_EQUAL_STRING("the box fell off the forks", w.job.note());
}

void test_take_over_and_resume_restarts_the_step() {
  World w(true, true);
  JobParams p;
  w.job.start(p, w.in);
  for (int i = 0; i < 5000 && w.job.step() != JobStep::kCarry; ++i) {
    w.apply(w.job.step(w.in));
    w.physics();
  }
  w.run(60);
  TEST_ASSERT_TRUE(w.job.take_over());
  TEST_ASSERT_TRUE(w.job.state() == JobState::kTakenOver);
  w.apply(JobAction{JobAction::Kind::kStop, 0, 0});
  w.run(50);                                                   // the job does nothing while a person drives
  TEST_ASSERT_TRUE(w.job.state() == JobState::kTakenOver);
  w.in.y += 0.10f;                                             // the person drove 10 cm further
  const float y_handback = w.in.y;
  TEST_ASSERT_TRUE(w.job.resume(w.in));
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
  TEST_ASSERT_FLOAT_WITHIN(0.02f, y_handback + 0.40f - 0.20f, w.in.y);   // the carry restarted: a full 40 cm
}

void test_without_lasers_runs_open_loop() {
  World w(false, true);
  JobParams p;
  p.approach_cm = 30.0f;
  TEST_ASSERT_TRUE(w.job.start(p, w.in));
  TEST_ASSERT_EQUAL_STRING("job started without the lasers: fixed distances, the box is not checked", w.job.note());
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
  TEST_ASSERT_EQUAL_STRING("beep lift0 go30 lift20 go-15 turn90 go40 lift0 go-20 beep ", w.log);
}

void test_settings_and_a_persons_pause() {
  World w(true, true);
  JobParams bad;
  bad.approach_cm = 5.0f;
  TEST_ASSERT_FALSE(w.job.start(bad, w.in));
  bad.approach_cm = 45.0f;
  bad.turn_deg = 200.0f;
  TEST_ASSERT_FALSE(w.job.start(bad, w.in));
  JobParams p;
  p.turn_deg = 0.0f;                                           // straight on: no turn step
  TEST_ASSERT_TRUE(w.job.start(p, w.in));
  TEST_ASSERT_FALSE(w.job.start(p, w.in));                    // one job at a time
  w.run(300);
  TEST_ASSERT_TRUE(w.job.pause("paused by a person: job resume carries on"));
  w.apply(JobAction{JobAction::Kind::kStop, 0, 0});
  w.run(1000);
  TEST_ASSERT_TRUE(w.job.state() == JobState::kRetriable);
  TEST_ASSERT_TRUE(w.job.resume(w.in));
  w.run(5000);
  TEST_ASSERT_TRUE_MESSAGE(w.job.state() == JobState::kFinished, w.job.note());
  TEST_ASSERT_NULL(strstr(w.log, "turn"));
  w.job.stop("stopped");                                      // a finished job cannot be stopped again
  TEST_ASSERT_TRUE(w.job.state() == JobState::kFinished);
  TEST_ASSERT_EQUAL_STRING("retriable", job_state_name(JobState::kRetriable));
  TEST_ASSERT_EQUAL_STRING("withdraw", job_step_name(JobStep::kWithdraw));
}

void test_console_job_command() {
  Command c = parse_command("job");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kJob && c.a == 0.0f && c.ms == 0);             // start, saved settings
  c = parse_command("job 40 -90 30");
  TEST_ASSERT_TRUE(c.cmd == Cmd::kJob && c.a == 0.0f && c.ms == 1);             // new settings: save and start
  TEST_ASSERT_TRUE(c.b == 40.0f && c.c == -90.0f && c.d == 30.0f);
  const char* const subs[] = {"job pause", "job resume", "job stop", "job take"};
  for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_FLOAT((float)(i + 1), parse_command(subs[i]).a);
  const char* const bad[] = {"job 5 90 40", "job 45 200 40", "job 45 90 150", "job 45 90", "job go"};
  for (const char* b : bad) TEST_ASSERT_TRUE_MESSAGE(parse_command(b).cmd == Cmd::kBadArgs, b);
  TEST_ASSERT_FALSE(is_motion_cmd(Cmd::kJob));                                   // pause/resume never wait
  TEST_ASSERT_NOT_NULL(strstr(help_text(), "  job take "));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_full_job_with_the_lasers);
  RUN_TEST(test_no_box_fails);
  RUN_TEST(test_obstacle_pauses_then_carries_on);
  RUN_TEST(test_blocked_30_s_waits_for_a_person);
  RUN_TEST(test_box_falling_off_fails_the_job);
  RUN_TEST(test_take_over_and_resume_restarts_the_step);
  RUN_TEST(test_without_lasers_runs_open_loop);
  RUN_TEST(test_settings_and_a_persons_pause);
  RUN_TEST(test_console_job_command);
  return UNITY_END();
}

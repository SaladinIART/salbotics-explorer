// CP-T2: stuck detection and self-recovery, on a simulated robot (rover_stuck.h).
#include <math.h>
#include <unity.h>

#include "rover_chassis.h"
#include "rover_motion.h"
#include "rover_stuck.h"

using namespace rover;

void setUp() { set_chassis(ChassisType::kStandard); }
void tearDown() {}

// A simulated robot: the wheels get `volts`; how they turn and what the laser and gyro see depends on the ground.
struct SimRobot {
  enum class Ground { kFree, kWall, kBeached, kDugInTurn } ground = Ground::kFree;
  bool lasers = true, imu = true;
  float front_m = 0.8f;          // a wall (or anything) ahead
  float volts[kWheels] = {};
  float rpm[kWheels] = {};
  float t = 0.0f;
  StuckDetector det;

  void drive(float left_v, float right_v) {
    for (int w = 0; w < kWheels; ++w) volts[w] = is_left(w) ? left_v : right_v;
  }
  // One 10 ms scan: returns the stuck sign the detector reports.
  StuckSign scan() {
    const float dt = 0.01f;
    float gyro = 0.0f;
    for (int w = 0; w < kWheels; ++w) {
      const float free_rpm = volts[w] * rpm_per_volt() * 0.8f;   // a loaded motor
      rpm[w] = ground == Ground::kWall ? 0.0f : free_rpm;        // a wall: stalled; beached / dug in: they spin
    }
    const float vl = 0.5f * (rpm_to_mps(rpm[kFL]) + rpm_to_mps(rpm[kRL]));
    const float vr = 0.5f * (rpm_to_mps(rpm[kFR]) + rpm_to_mps(rpm[kRR]));
    if (ground == Ground::kFree) {
      front_m -= 0.5f * (vl + vr) * dt;                          // it really moves
      gyro = 0.9f * (vr - vl) / (kTrackM * kSkidTrackFactor);    // and really turns (a little less: skidding)
    }
    StuckInputs in;
    in.volts = volts;
    in.rpm = rpm;
    in.front_ok = lasers && front_m < kTofFarMm / 1000.0f;
    in.front_m = front_m;
    in.gyro_ok = imu;
    in.gyro = gyro;
    in.dt_s = dt;
    t += dt;
    return det.update(in);
  }
  // Scan for up to `s` seconds; returns the first sign (t says when).
  StuckSign run(float s) {
    const float until = t + s;
    while (t < until) {
      const StuckSign k = scan();
      if (k != StuckSign::kNone) return k;
    }
    return StuckSign::kNone;
  }
};

void test_driving_and_turning_freely_is_never_stuck() {
  SimRobot r;
  r.drive(4.0f, 4.0f);
  TEST_ASSERT_TRUE(r.run(1.5f) == StuckSign::kNone);       // forward toward the wall, the laser sees it come closer
  r.drive(-3.5f, 3.5f);
  TEST_ASSERT_TRUE(r.run(2.0f) == StuckSign::kNone);       // turn on the spot, the gyro agrees
  r.drive(1.0f, 1.0f);                                     // a slow creep against the wall: too little power to call
  r.ground = SimRobot::Ground::kWall;
  TEST_ASSERT_TRUE(r.run(3.0f) == StuckSign::kNone);
}

void test_blocked_by_a_wall_is_stalled_after_1_s() {
  SimRobot r;
  r.ground = SimRobot::Ground::kWall;
  r.drive(6.0f, 6.0f);
  TEST_ASSERT_TRUE(r.run(2.0f) == StuckSign::kStalled);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, kStallHoldS, r.t);
}

void test_beached_wheels_spin_and_the_laser_sees_no_progress() {
  SimRobot r;
  r.ground = SimRobot::Ground::kBeached;
  r.front_m = 0.5f;
  r.drive(4.0f, 4.0f);
  TEST_ASSERT_TRUE(r.run(2.0f) == StuckSign::kNoProgress);
  const float v = rpm_to_mps(4.0f * rpm_per_volt() * 0.8f);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, kStuckLaserTravelM / v, r.t);   // after 10 cm on the encoders
  SimRobot starter;                                               // no lasers (Starter): this sign is not there
  starter.lasers = false;
  starter.ground = SimRobot::Ground::kBeached;
  starter.drive(4.0f, 4.0f);
  TEST_ASSERT_TRUE(starter.run(3.0f) == StuckSign::kNone);
}

// Explorer 6 (E6_GAPS A3): forward at 0.25 m/s, the front distance and one bogie changing by this much for each metre
// driven. Returns how far it drove before "no progress", or -1 if it never said so within 0.6 m.
float e6_no_progress_after(float closer_m_per_m, float bogie_deg_per_m, float climb_from_m, float jitter_deg = 0.0f) {
  StuckDetector det;
  float link[3] = {0.0f, 0.4f, 0.4f}, front = 0.9f, x = 0.0f;
  for (int i = 0; x < 0.6f; ++i) {
    const float volts[6] = {}, rpm[6] = {};
    StuckInputs in;
    in.volts = volts;
    in.rpm = rpm;
    in.wheels = 6;
    in.twist_given = true;
    in.v_mps = 0.25f;
    in.front_ok = true;
    in.front_m = front;
    in.six_wheel = true;
    in.link_deg = link;
    if (det.update(in) == StuckSign::kNoProgress) return x;
    const float dx = 0.25f * in.dt_s;
    x += dx;
    const bool climbing = x > climb_from_m;
    front += (climbing ? closer_m_per_m : -closer_m_per_m) * dx;       // the nose lifts: the distance opens again
    if (climbing) link[1] = 0.4f - bogie_deg_per_m * (x - climb_from_m);
    link[2] = 0.4f + (i % 2 ? jitter_deg : -jitter_deg);
  }
  return -1.0f;
}

void test_explorer_6_a_gentle_ramp_is_not_stuck() {
  for (int mm = 0; mm < 100; mm += 5) {                                // the foot anywhere in the 10 cm window
    const float foot = 0.2f + mm / 1000.0f;
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, e6_no_progress_after(0.34f, 13.0f, foot));   // 5 deg (Simulated)
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, e6_no_progress_after(0.51f, 26.0f, foot));   // 10 deg
  }
}

void test_explorer_6_spinning_wheels_are_still_stuck() {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.10f, e6_no_progress_after(0.0f, 0.0f, 9.0f));         // after 10 cm, as before
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.20f, e6_no_progress_after(0.0f, 0.0f, 9.0f, 0.1f));   // the arms shake: 20 cm
}

void test_explorer_6_only_the_front_laser_shows_no_progress() {   // E6_GAPS A11: a wall alongside
  TEST_ASSERT_FALSE(stuck_laser(0, true));
  TEST_ASSERT_FALSE(stuck_laser(1, true));
  TEST_ASSERT_TRUE(stuck_laser(2, true));
  for (int k = 0; k < 3; ++k) TEST_ASSERT_TRUE(stuck_laser(k, false));                    // the other robots: as before
}

void test_dug_in_in_a_turn_the_gyro_sees_no_turn() {
  SimRobot r;
  r.ground = SimRobot::Ground::kDugInTurn;
  r.drive(-3.5f, 3.5f);
  TEST_ASSERT_TRUE(r.run(2.0f) == StuckSign::kNoTurn);
  SimRobot no_imu;
  no_imu.imu = false;
  no_imu.ground = SimRobot::Ground::kDugInTurn;
  no_imu.drive(-3.5f, 3.5f);
  TEST_ASSERT_TRUE(no_imu.run(3.0f) == StuckSign::kNone);
}

// Runs one go's recovery on the simulated robot: the wall stays in the way until try `free_on`.
// Returns the try that freed it (or the tries used before giving up) and checks the aims and the final restore.
int recover_a_go(int free_on, int* gave_up) {
  SimRobot r;
  r.ground = SimRobot::Ground::kWall;
  r.drive(6.0f, 6.0f);
  Recovery rec;
  const float base = 0.3f;
  *gave_up = 0;
  int tries = 0;
  TEST_ASSERT_TRUE(r.run(2.0f) == StuckSign::kStalled);         // the go is stuck
  for (int guard = 0; guard < 20; ++guard) {
    Recovery::Step s = rec.stuck(StuckMove::kGo, base);
    if (s.kind == Recovery::Step::Kind::kGiveUp) {
      *gave_up = 1;
      TEST_ASSERT_FALSE(rec.active());
      return tries;
    }
    tries = rec.tries();
    TEST_ASSERT_TRUE(s.kind == Recovery::Step::Kind::kBack);
    TEST_ASSERT_EQUAL_FLOAT(-kRecoverBackCm, s.amount);
    s = rec.done();                                              // backed off
    TEST_ASSERT_TRUE(s.kind == Recovery::Step::Kind::kAim);
    const float side = tries % 2 ? 1.0f : -1.0f;                 // left, right, left
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, base + side * rad(kRecoverTurnDeg), s.amount);
    s = rec.done();                                              // aimed
    TEST_ASSERT_TRUE(s.kind == Recovery::Step::Kind::kResume);
    if (tries >= free_on) r.ground = SimRobot::Ground::kFree;    // this aim missed the obstacle
    if (r.run(1.5f) == StuckSign::kStalled) continue;            // the resumed go stuck again: the next try
    s = rec.done();                                              // the go finished...
    TEST_ASSERT_TRUE(s.kind == Recovery::Step::Kind::kRestore);  // ...turn back to the planned heading
    TEST_ASSERT_EQUAL_FLOAT(base, s.amount);
    s = rec.done();
    TEST_ASSERT_TRUE(s.kind == Recovery::Step::Kind::kFreed);
    TEST_ASSERT_FALSE(rec.active());
    TEST_ASSERT_EQUAL_INT(0, rec.tries());
    return rec.freed_on();
  }
  return -1;
}

void test_freed_on_try_2() {
  int gave_up = 0;
  TEST_ASSERT_EQUAL_INT(2, recover_a_go(2, &gave_up));
  TEST_ASSERT_EQUAL_INT(0, gave_up);
  TEST_ASSERT_EQUAL_INT(1, recover_a_go(1, &gave_up));
}

void test_gives_up_after_3_tries() {
  int gave_up = 0;
  TEST_ASSERT_EQUAL_INT(kRecoverTries, recover_a_go(99, &gave_up));
  TEST_ASSERT_EQUAL_INT(1, gave_up);
}

void test_turns_and_line_following_skip_the_aim() {
  Recovery rec;
  TEST_ASSERT_TRUE(rec.stuck(StuckMove::kTurn, 1.0f).kind == Recovery::Step::Kind::kBack);
  TEST_ASSERT_TRUE(rec.done().kind == Recovery::Step::Kind::kResume);   // the turn goes on to its own target
  TEST_ASSERT_TRUE(rec.done().kind == Recovery::Step::Kind::kFreed);    // no restore after a turn
  TEST_ASSERT_TRUE(rec.stuck(StuckMove::kLine, 0.0f).kind == Recovery::Step::Kind::kBack);
  TEST_ASSERT_TRUE(rec.done().kind == Recovery::Step::Kind::kResume);   // the line sets the heading
  TEST_ASSERT_FALSE(rec.line_ok(kRecoverFreeS - 0.1f));
  TEST_ASSERT_TRUE(rec.active());
  TEST_ASSERT_TRUE(rec.line_ok(0.2f));                                   // 5 s of following: freed
  TEST_ASSERT_FALSE(rec.active());
  TEST_ASSERT_EQUAL_INT(1, rec.freed_on());
}

void test_only_a_self_driving_robot_recovers() {
  TEST_ASSERT_TRUE(stuck_response(true, false, false) == StuckResponse::kRecover);    // go, turn, square, job
  TEST_ASSERT_TRUE(stuck_response(false, true, false) == StuckResponse::kRecover);    // line following
  TEST_ASSERT_TRUE(stuck_response(false, false, true) == StuckResponse::kReport);     // pad, drive, rc, ROS 2
  TEST_ASSERT_TRUE(stuck_response(false, false, false) == StuckResponse::kNone);
  TEST_ASSERT_EQUAL_STRING("the wheels get power but do not turn", stuck_sign_text(StuckSign::kStalled));
  MotionPlanner p;
  Pose start;
  start.th = 0.5f;
  p.go(40.0f, 60.0f, start, 0);
  TEST_ASSERT_EQUAL_FLOAT(0.4f, p.dist_m());
  TEST_ASSERT_EQUAL_FLOAT(60.0f, p.speed_pct());
  TEST_ASSERT_EQUAL_FLOAT(0.5f, p.from().th);
}

void test_six_wheel_ladder_quick_then_lift_then_inchworm() {   // CP-R10 (owner)
  Recovery rec;
  rec.set_knees(true);
  using K = Recovery::Step::Kind;
  Recovery::Step s = rec.stuck(StuckMove::kGo, 0.0f);          // try 1: the quick one
  TEST_ASSERT_TRUE(s.kind == K::kBack);
  s = rec.stuck(StuckMove::kGo, 0.0f);                          // try 2: knees up first
  TEST_ASSERT_TRUE(s.kind == K::kKnees);
  TEST_ASSERT_EQUAL_FLOAT(1000.0f, s.amount);
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kBack);
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kAim);
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kResume);
  s = rec.stuck(StuckMove::kGo, 0.0f);                          // try 3: the inchworm
  TEST_ASSERT_TRUE(s.kind == K::kInchworm);
  TEST_ASSERT_EQUAL_FLOAT((float)Recovery::kInchCycles, s.amount);
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kResume);                       // then carry on with the move
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kRestore);                      // back to the heading try 2 left
  s = rec.done();
  TEST_ASSERT_TRUE(s.kind == K::kFreed);
  TEST_ASSERT_EQUAL_INT(3, rec.freed_on());
}

void test_six_wheel_ladder_gives_up_after_the_inchworm() {
  Recovery rec;
  rec.set_knees(true);
  for (int i = 0; i < 3; ++i) rec.stuck(StuckMove::kLine, 0.0f);
  TEST_ASSERT_TRUE(rec.stuck(StuckMove::kLine, 0.0f).kind == Recovery::Step::Kind::kGiveUp);
  Recovery plain;                                               // without knees: unchanged
  plain.stuck(StuckMove::kGo, 0.0f);
  TEST_ASSERT_TRUE(plain.stuck(StuckMove::kGo, 0.0f).kind == Recovery::Step::Kind::kBack);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_six_wheel_ladder_quick_then_lift_then_inchworm);
  RUN_TEST(test_six_wheel_ladder_gives_up_after_the_inchworm);
  RUN_TEST(test_driving_and_turning_freely_is_never_stuck);
  RUN_TEST(test_blocked_by_a_wall_is_stalled_after_1_s);
  RUN_TEST(test_beached_wheels_spin_and_the_laser_sees_no_progress);
  RUN_TEST(test_explorer_6_a_gentle_ramp_is_not_stuck);
  RUN_TEST(test_explorer_6_spinning_wheels_are_still_stuck);
  RUN_TEST(test_explorer_6_only_the_front_laser_shows_no_progress);
  RUN_TEST(test_dug_in_in_a_turn_the_gyro_sees_no_turn);
  RUN_TEST(test_freed_on_try_2);
  RUN_TEST(test_gives_up_after_3_tries);
  RUN_TEST(test_turns_and_line_following_skip_the_aim);
  RUN_TEST(test_only_a_self_driving_robot_recovers);
  return UNITY_END();
}

// CP-R8: the rover 2A drive board's control core (drive_core.h) against a simple motor model: speed loops, the
// current clamp, the watchdog, the brake, the servos, the knees, the angle sensors and the status.
// CP-V2c (D-041): each knee on its own channel, positioned from its pot; broken-wire, stall and time-out stops; the
// wheel stall stop.
// CP-V8a (D-045 10): the reversed-wheel stop (H8) and the output fault (H15 PCA9685 write, H5 watchdog restart).
#include <math.h>
#include <unity.h>

#include "drive_core.h"

using namespace rover;
using namespace rover::drive;

void setUp() {}
void tearDown() {}

// A wheel and its motor: the speed follows the steady-state speed for the applied volts with a 50 ms lag
// (Assumption), from the same Pololu 12 V model the clamp uses; the encoder counts x4 at 4480 per wheel turn.
struct Plant {
  link::MotorModel m;
  float rpm[kWheels6] = {};
  double counts[kWheels6] = {};
  bool stalled[kWheels6] = {};
  bool reversed[kWheels6] = {};                          // motor leads swapped: it turns against the volts
  bool pca_ok = true;                                    // the PCA9685 write succeeds
  // Knees: the actuator's place in its own stroke (permille), its speed as a fraction of the free 8 mm/s (0 = jammed),
  // and its pot's readings at the two mechanical ends; a forced reading stands for a broken wire.
  float knee[kKnees] = {100.0f, 100.0f};
  float knee_speed[kKnees] = {1.0f, 1.0f};               // negative: motor wires swapped (runs the wrong way)
  float pot_lo = 300.0f, pot_hi = 3800.0f;
  int forced_raw[kKnees] = {-1, -1};
  void step(const Outputs& o, float pack_v, float dt) {
    for (int w = 0; w < kWheels6; ++w) {
      const float v = o.duty[w] * pack_v;
      const float ss = v / m.ke_v_per_rpm();
      const float go = reversed[w] ? -ss : ss;
      rpm[w] = stalled[w] ? 0.0f : rpm[w] + (go - rpm[w]) * dt / 0.05f;
      counts[w] += rpm[w] / 60.0f * 4480.0 * dt;
    }
    for (int k = 0; k < kKnees; ++k) {
      knee[k] += o.knee_dir[k] * 1000.0f / 6.25f * knee_speed[k] * dt;
      knee[k] = knee[k] < 0.0f ? 0.0f : (knee[k] > 1000.0f ? 1000.0f : knee[k]);
    }
  }
  Inputs inputs(float pack_v = 12.0f) const {
    Inputs in;
    for (int w = 0; w < kWheels6; ++w) in.counts[w] = (int32_t)lround(counts[w]);
    for (int a = 0; a < kAngles; ++a) {
      in.angle_raw[a] = 2048;
      in.angle_ok[a] = true;
    }
    in.pack_v = pack_v;
    in.pack_a = 1.0f;
    in.outputs_ok = pca_ok;
    for (int k = 0; k < kKnees; ++k)
      in.knee_raw[k] = forced_raw[k] >= 0 ? (uint16_t)forced_raw[k]
                                          : (uint16_t)lroundf(pot_lo + knee[k] * (pot_hi - pot_lo) / 1000.0f);
    return in;
  }
};

// The pot ends as calibrated (`kpot`): the plant's readings at its two mechanical ends.
static void calibrate(Board& b, const Plant& p) {
  link::Config c;
  for (int k = 0; k < kKnees; ++k) {
    c.knee_pot_lo[k] = (uint16_t)p.pot_lo;
    c.knee_pot_hi[k] = (uint16_t)p.pot_hi;
  }
  b.config(c);
}

static link::Drive knees_to(uint16_t left, uint16_t right) {
  link::Drive d;
  d.knee_target_pm[0] = left;
  d.knee_target_pm[1] = right;
  return d;
}

static link::Drive drive_at(float rpm) {
  link::Drive d;
  for (int w = 0; w < kWheels6; ++w) d.wheel_rpm_x10[w] = (int16_t)lroundf(rpm * 10.0f);
  return d;
}

// Run t seconds at 100 Hz, sending the same Drive frame every scan; returns the last outputs.
static Outputs run(Board& b, Plant& p, const link::Drive& d, float t, uint32_t* now, bool send = true,
                   float pack_v = 12.0f) {
  Outputs o;
  const float dt = 0.01f;
  for (int i = 0; i < (int)lroundf(t / dt); ++i) {
    *now += 10;
    if (send) b.drive(d, *now);
    Inputs in = p.inputs(pack_v);
    o = b.step(in, *now, dt);
    p.step(o, pack_v, dt);
  }
  return o;
}

void test_speed_loops_reach_the_target() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d = drive_at(100.0f);
  d.flags = link::kFlagNoMotorCheck;                        // the speed loop alone: a nudge moves a free wheel a few rpm
  run(b, p, d, 1.0f, &now);
  const link::Status s = b.status();
  for (int w = 0; w < kWheels6; ++w) {
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 100.0f, p.rpm[w]);
    TEST_ASSERT_INT_WITHIN(30, 1000, s.wheel_rpm_x10[w]);
  }
  TEST_ASSERT_EQUAL_INT(0, s.faults & (link::kLinkLost | link::kCurrentLimit));
}

void test_reverse_and_stop_brakes() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(-60.0f), 1.0f, &now);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, -60.0f, p.rpm[0]);
  const Outputs o = run(b, p, drive_at(0.0f), 1.0f, &now);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, p.rpm[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);                 // stopped: both inputs low (MDD3A brake)
}

// CP-V11c (F3): at a zero target the wheel holds its count: pushed off it (down a slope), it pushes back; inside the
// deadband it is braked; asked to brake, it does not hold.
void test_a_stopped_wheel_holds_its_count_and_brake_does_not() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(60.0f), 1.0f, &now);
  Outputs o = run(b, p, drive_at(0.0f), 1.0f, &now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);                 // at its count: both inputs low
  p.counts[0] -= 40.0;                                       // rolled back 40 counts
  o = run(b, p, drive_at(0.0f), 0.01f, &now);
  TEST_ASSERT_TRUE(o.duty[0] > 0.1f);                        // 40 counts x 0.05 V = 2 V forward, toward its count
  TEST_ASSERT_EQUAL_INT(0, b.status().faults & link::kWheelStall);
  run(b, p, drive_at(0.0f), 1.0f, &now);
  p.counts[1] += 40.0;
  link::Drive brake = drive_at(0.0f);
  brake.flags = link::kFlagBrake;
  o = run(b, p, brake, 0.01f, &now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[1]);                  // brake: shorted, no hold (before reset)
}

void test_a_stalled_wheel_is_held_to_the_current_limit() {
  Board b;
  Plant p;
  p.stalled[2] = true;
  uint32_t now = 0;
  link::Drive d = drive_at(120.0f);
  d.flags = link::kFlagNoMotorCheck;                        // the clamp alone: a nudge takes some of it off for 80 ms
  const Outputs o = run(b, p, d, 0.4f, &now);   // inside the 0.5 s stall time
  const link::Status s = b.status();
  TEST_ASSERT_TRUE(s.faults & link::kCurrentLimit);
  TEST_ASSERT_FALSE(s.faults & link::kWheelStall);
  TEST_ASSERT_TRUE(s.current_ma[2] <= 3001);                // the MDD3A's 3 A, though the motor would stall at 5.5 A
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.0f * p.m.r_ohm() / 12.0f, o.duty[2]);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 120.0f, p.rpm[0]);         // the other wheels still run
}

void test_a_wheel_driven_but_not_turning_stops_after_half_a_second_and_zero_clears_it() {
  Board b;
  Plant p;
  p.stalled[2] = true;
  uint32_t now = 0;
  Outputs o = run(b, p, drive_at(120.0f), 0.45f, &now);
  TEST_ASSERT_TRUE(o.duty[2] > 0.1f);                       // still pushing (held to 3 A)
  o = run(b, p, drive_at(120.0f), 0.1f, &now);              // past 0.5 s
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[2]);                 // that wheel stopped (both MDD3A inputs low)
  TEST_ASSERT_TRUE(b.status().faults & link::kWheelStall);
  TEST_ASSERT_EQUAL_INT(0, b.status().current_ma[2]);
  TEST_ASSERT_TRUE(o.duty[0] > 0.1f && o.duty[5] > 0.1f);   // the others still run
  o = run(b, p, drive_at(120.0f), 1.0f, &now);              // stays off while the brain still asks for speed
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[2]);
  p.stalled[2] = false;
  link::Drive d = drive_at(120.0f);
  d.wheel_rpm_x10[2] = 0;                                   // the brain asks it for 0: acknowledged
  run(b, p, d, 0.05f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kWheelStall);
  run(b, p, drive_at(120.0f), 1.0f, &now);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 120.0f, p.rpm[2]);         // freed, it runs again
}

void test_a_wheel_turning_against_its_command_stops_after_half_a_second() {
  Board b;
  Plant p;
  p.reversed[4] = true;                                     // middle-right motor leads swapped
  uint32_t now = 0;
  Outputs o = run(b, p, drive_at(60.0f), 0.3f, &now);
  TEST_ASSERT_TRUE(p.rpm[4] < -2.0f);                       // it runs backwards ...
  TEST_ASSERT_FALSE(b.status().faults & link::kWheelReversed);   // ... not yet 0.5 s
  o = run(b, p, drive_at(60.0f), 0.4f, &now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[4]);                 // stopped
  TEST_ASSERT_TRUE(b.status().faults & link::kWheelReversed);
  TEST_ASSERT_FALSE(b.status().faults & link::kWheelStall);
  TEST_ASSERT_TRUE(o.duty[0] > 0.05f);                      // the others still run
  link::Drive d = drive_at(60.0f);
  d.wheel_rpm_x10[4] = 0;                                   // the brain asks it for 0: acknowledged
  run(b, p, d, 0.05f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kWheelReversed);
}

void test_a_normal_reversal_is_not_a_reversed_wheel() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(100.0f), 1.0f, &now);
  for (int i = 0; i <= 50; ++i) {                           // the brain's ramp: 100 to -100 rpm in 0.5 s
    run(b, p, drive_at(100.0f - 4.0f * i), 0.01f, &now);
    TEST_ASSERT_FALSE(b.status().faults & link::kWheelReversed);
  }
  run(b, p, drive_at(-100.0f), 1.0f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kWheelReversed);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, -100.0f, p.rpm[0]);
}

void test_a_failed_output_write_brakes_until_the_brain_stops_everything() {
  Board b;
  Plant p;
  calibrate(b, p);
  uint32_t now = 0;
  link::Drive d = drive_at(80.0f);
  d.knee_target_pm[0] = d.knee_target_pm[1] = 900;
  run(b, p, d, 0.5f, &now);
  p.pca_ok = false;                                         // the PCA9685 stops answering
  Outputs o = run(b, p, d, 0.02f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kOutputFault);
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);
  p.pca_ok = true;                                          // writes work again, but the brain still drives
  o = run(b, p, d, 0.2f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kOutputFault); // latched
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);
  run(b, p, knees_to(link::kKneeHold, link::kKneeHold), 0.02f, &now);   // the brain's STOP: acknowledged
  TEST_ASSERT_FALSE(b.status().faults & link::kOutputFault);
  o = run(b, p, drive_at(80.0f), 0.5f, &now);
  TEST_ASSERT_TRUE(o.duty[0] > 0.05f);
}

void test_a_watchdog_restart_is_reported_until_acknowledged() {
  Board b;
  Plant p;
  b.watchdog_restart();
  uint32_t now = 0;
  Outputs o = run(b, p, drive_at(80.0f), 0.2f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kOutputFault);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);
  run(b, p, drive_at(0.0f), 0.02f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kOutputFault);
}

void test_the_stall_time_comes_from_the_config() {
  Board b;
  Plant p;
  link::Config c;
  c.wheel_stall_ms = 1500;
  b.config(c);
  p.stalled[0] = true;
  uint32_t now = 0;
  Outputs o = run(b, p, drive_at(100.0f), 1.4f, &now);
  TEST_ASSERT_TRUE(o.duty[0] > 0.1f);
  o = run(b, p, drive_at(100.0f), 0.2f, &now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[0]);
}

void test_watchdog_brakes_and_holds_the_servos_when_the_brain_goes_quiet() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d = drive_at(80.0f);
  d.steer_cdeg[0] = 3000;
  run(b, p, d, 0.5f, &now);
  Outputs o = run(b, p, d, 0.09f, &now, false);             // 90 ms quiet: still running
  TEST_ASSERT_TRUE(o.duty[0] > 0.1f);
  o = run(b, p, d, 0.05f, &now, false);                     // past 100 ms: safe
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  TEST_ASSERT_TRUE(b.status().faults & link::kLinkLost);
  TEST_ASSERT_EQUAL_UINT16(servo_us(3000, 1500), o.servo_us[0]);   // held where it was
  o = run(b, p, d, 0.05f, &now);                            // the next frame clears it
  TEST_ASSERT_FALSE(b.status().faults & link::kLinkLost);
}

// CP-V11d (V11a finding 3): no "lost our frames" before the first Drive frame; the outputs are safe all the same
void test_no_link_lost_before_the_first_drive_frame() {
  Board b;
  Plant p;
  uint32_t now = 0;
  Outputs o = run(b, p, drive_at(80.0f), 0.5f, &now, false);
  TEST_ASSERT_FALSE(b.status().faults & link::kLinkLost);
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_EQUAL_UINT16(0, o.servo_us[s]);
}

void test_brake_flag_and_limp_flag() {
  Board b;
  Plant p;
  uint32_t now = 0;
  run(b, p, drive_at(80.0f), 0.5f, &now);
  link::Drive d = drive_at(80.0f);
  d.flags = link::kFlagBrake | link::kFlagServosLimp;
  const Outputs o = run(b, p, d, 0.02f, &now);
  for (int w = 0; w < kWheels6; ++w) TEST_ASSERT_EQUAL_FLOAT(0.0f, o.duty[w]);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_EQUAL_UINT16(0, o.servo_us[s]);
}

void test_servos_are_limp_until_the_first_frame_then_mapped_and_clamped() {
  Board b;
  Inputs in;
  in.pack_v = 12.0f;
  Outputs o = b.step(in, 10, 0.01f);
  for (int s = 0; s < kServos; ++s) TEST_ASSERT_EQUAL_UINT16(0, o.servo_us[s]);
  link::Drive d;
  d.steer_cdeg[0] = 0;
  d.steer_cdeg[1] = 4500;                                   // 45 deg left
  d.steer_cdeg[2] = -9000;                                  // past the 60 deg lock
  b.drive(d, 20);
  o = b.step(in, 20, 0.01f);
  TEST_ASSERT_EQUAL_UINT16(1500, o.servo_us[0]);
  TEST_ASSERT_EQUAL_UINT16(2000, o.servo_us[1]);
  TEST_ASSERT_EQUAL_UINT16(833, o.servo_us[2]);
}

void test_knees_hold_until_asked_then_each_goes_to_its_own_target() {
  Board b;
  Plant p;
  calibrate(b, p);
  uint32_t now = 0;
  Outputs o = run(b, p, link::Drive(), 1.0f, &now);         // default target: hold: nothing moves at power-up
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);
  TEST_ASSERT_INT_WITHIN(2, 100, b.status().knee_pm[0]);    // read from the pot, not a guess
  o = run(b, p, knees_to(link::kKneeDrive, 800), 0.5f, &now);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[0]);                  // both up, no homing first
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[1]);
  o = run(b, p, knees_to(link::kKneeDrive, 800), 5.0f, &now);   // 700 permille at 160 a second, with time to spare
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);
  TEST_ASSERT_INT_WITHIN(10, 500, b.status().knee_pm[0]);   // each to its own target, within 1 %
  TEST_ASSERT_INT_WITHIN(10, 800, b.status().knee_pm[1]);
  TEST_ASSERT_FLOAT_WITHIN(10.0f, 500.0f, p.knee[0]);       // and the actuator is really there
  TEST_ASSERT_FLOAT_WITHIN(10.0f, 800.0f, p.knee[1]);
  TEST_ASSERT_FALSE(b.status().faults & (link::kOutputFault | link::kKneeFault));
  o = run(b, p, knees_to(link::kKneeHold, 0), 0.5f, &now);  // one down, the other held
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(-1, o.knee_dir[1]);
}

void test_a_knee_pushed_off_its_target_is_brought_back() {
  Board b;
  Plant p;
  calibrate(b, p);
  uint32_t now = 0;
  run(b, p, knees_to(500, 500), 3.0f, &now);
  p.knee[0] -= 40.0f;                                       // the body's weight back-drives it 4 %
  const Outputs o = run(b, p, knees_to(500, 500), 0.05f, &now);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[0]);
  run(b, p, knees_to(500, 500), 1.0f, &now);
  TEST_ASSERT_INT_WITHIN(10, 500, b.status().knee_pm[0]);
}

void test_a_broken_pot_wire_stops_both_knees_and_hold_clears_it_once_mended() {
  Board b;
  Plant p;
  calibrate(b, p);
  uint32_t now = 0;
  run(b, p, knees_to(900, 900), 0.5f, &now);
  p.forced_raw[0] = 4095;                                   // the left pot's ground wire opens: wiper to 3.3 V
  Outputs o = run(b, p, knees_to(900, 900), 0.02f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);  // two scans: not yet (noise filter)
  o = run(b, p, knees_to(900, 900), 0.01f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);                  // the right one stops too: one alone twists the body
  run(b, p, knees_to(link::kKneeHold, link::kKneeHold), 0.05f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);   // hold cannot clear it while the wire is still open
  p.forced_raw[0] = -1;                                     // mended
  run(b, p, knees_to(link::kKneeHold, link::kKneeHold), 0.02f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);
  p.forced_raw[1] = 3;                                      // the right pot's 3.3 V wire opens: wiper to 0 V
  run(b, p, knees_to(900, 900), 0.05f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
}

void test_a_reading_past_a_calibrated_end_is_a_fault_but_a_small_overshoot_is_not() {
  Board b;
  Plant p;
  calibrate(b, p);
  uint32_t now = 0;
  p.forced_raw[0] = 3800 + 60;                              // inside the 100-count margin
  run(b, p, knees_to(link::kKneeHold, link::kKneeHold), 0.1f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_EQUAL_UINT16(1000, b.status().knee_pm[0]);   // clamped to the end
  p.forced_raw[0] = 3800 + 150;                             // past it
  run(b, p, knees_to(link::kKneeHold, link::kKneeHold), 0.1f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
}

void test_a_jammed_knee_stops_within_about_a_second() {
  Board b;
  Plant p;
  calibrate(b, p);
  p.knee_speed[1] = 0.0f;                                   // the right actuator jammed
  uint32_t now = 0;
  Outputs o = run(b, p, knees_to(800, 800), 0.9f, &now);
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[1]);
  o = run(b, p, knees_to(800, 800), 0.2f, &now);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);
  run(b, p, link::Drive(), 0.02f, &now);                   // "hold" acknowledges it
  TEST_ASSERT_FALSE(b.status().faults & link::kKneeFault);
}

void test_a_knee_running_the_wrong_way_stops_within_about_a_second() {
  Board b;
  Plant p;
  calibrate(b, p);
  p.knee[0] = 500.0f;
  p.knee_speed[0] = -1.0f;                                  // its motor wires swapped at the plug
  uint32_t now = 0;
  Outputs o = run(b, p, knees_to(900, link::kKneeHold), 1.1f, &now);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_TRUE(p.knee[0] > 300.0f);                     // stopped after about 160 permille the wrong way
}

void test_a_slow_knee_stops_after_1_3_strokes() {
  Board b;
  Plant p;
  calibrate(b, p);
  p.knee[0] = p.knee[1] = 0.0f;
  p.knee_speed[0] = 0.1f;                                   // moving (16 permille a second) but far too slowly
  uint32_t now = 0;
  Outputs o = run(b, p, knees_to(1000, 0), 6.25f * 1.3f - 0.1f, &now);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[0]);
  o = run(b, p, knees_to(1000, 0), 0.2f, &now);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
}

void test_uncalibrated_knees_still_move_and_stop_at_their_mechanical_end() {
  // The defaults (whole ADC range) are how `kpot` finds the ends: drive down, the actuator stops at its end, the
  // no-travel check stops the motor, and the brain records the reading.
  Board b;
  Plant p;
  uint32_t now = 0;
  Outputs o = run(b, p, knees_to(0, link::kKneeHold), 0.3f, &now);
  TEST_ASSERT_EQUAL_INT(-1, o.knee_dir[0]);
  o = run(b, p, knees_to(0, link::kKneeHold), 2.0f, &now);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, p.knee[0]);
  TEST_ASSERT_TRUE(b.status().faults & link::kKneeFault);
  TEST_ASSERT_INT_WITHIN(2, (int)lroundf(300 * 1000.0f / 4095), b.status().knee_pm[0]);   // the raw end, x 1000 / 4095
}

void test_knees_stop_when_the_link_is_lost() {
  Board b;
  Plant p;
  uint32_t now = 0;
  calibrate(b, p);
  const link::Drive d = knees_to(link::kKneeDrive, link::kKneeDrive);
  Outputs o = run(b, p, d, 0.2f, &now);
  TEST_ASSERT_EQUAL_INT(1, o.knee_dir[0]);
  o = run(b, p, d, 0.2f, &now, false);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[0]);
  TEST_ASSERT_EQUAL_INT(0, o.knee_dir[1]);
}

void test_angles_wrap_and_missing_sensor_is_a_fault() {
  TEST_ASSERT_EQUAL_INT(0, angle_cdeg(2048, 2048));
  TEST_ASSERT_INT_WITHIN(5, 9000, angle_cdeg(3072, 2048));   // a quarter turn
  TEST_ASSERT_INT_WITHIN(5, -9000, angle_cdeg(1024, 2048));
  TEST_ASSERT_INT_WITHIN(5, -1758, angle_cdeg(4096 - 200, 0));          // wraps through 0 / 4095
  Board b;
  Plant p;
  uint32_t now = 10;
  b.drive(link::Drive(), now);
  Inputs in = p.inputs();
  in.angle_ok[1] = false;
  b.step(in, now, 0.01f);
  TEST_ASSERT_TRUE(b.status().faults & link::kAngleSensor);
}

void test_pack_low_and_status_fields() {
  Board b;
  Plant p;
  uint32_t now = 0;
  link::Drive d = drive_at(50.0f);
  d.seq = 77;
  run(b, p, d, 0.3f, &now, true, 9.3f);
  const link::Status s = b.status();
  TEST_ASSERT_TRUE(s.faults & link::kPackLow);
  TEST_ASSERT_EQUAL_INT(77, s.seq);
  TEST_ASSERT_EQUAL_UINT16(9300, s.pack_mv);
  TEST_ASSERT_TRUE(s.counts[0] > 0);
  uint8_t buf[link::kMaxPayload];
  TEST_ASSERT_EQUAL_INT(link::kStatusLen, link::pack(s, buf));
}

// CP-V8c (G3, G4, G6): servo scale per corner, angle sign bits and the pack current offset come from the Config.
void test_config_scale_sign_and_current_offset() {
  TEST_ASSERT_EQUAL_UINT16(servo_us(3000, 1500), servo_us(3000, 1500, 0));                 // 0 = built-in
  TEST_ASSERT_EQUAL_UINT16(1500 + 360, servo_us(3000, 1500, 1200));                        // 12.00 us/deg x 30 deg
  TEST_ASSERT_INT_WITHIN(5, -9000, angle_cdeg(3072, 2048, true));                          // reversed: negated
  Board b;
  Plant p;
  link::Config c;
  c.servo_us_per_deg_x100[1] = 1000;
  c.angle_reversed = 1u << 2;                                    // the right bogie's sensor fitted the other way
  c.pack_ma_offset = 40;
  b.config(c);
  uint32_t now = 10;
  link::Drive d;
  d.steer_cdeg[1] = 2000;
  b.drive(d, now);
  Inputs in = p.inputs();
  in.angle_raw[1] = in.angle_raw[2] = 2048 + 512;              // both bogies turned the same way at the magnet
  const Outputs o = b.step(in, now, 0.01f);
  TEST_ASSERT_EQUAL_UINT16(1500 + 200, o.servo_us[1]);          // 10.00 us/deg x 20 deg
  const link::Status s = b.status();
  TEST_ASSERT_INT_WITHIN(5, 4500, s.angle_cdeg[1]);
  TEST_ASSERT_INT_WITHIN(5, -4500, s.angle_cdeg[2]);
  TEST_ASSERT_EQUAL_INT(1000 - 40, s.pack_ma);                  // 1 A read, 40 mA offset
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_speed_loops_reach_the_target);
  RUN_TEST(test_config_scale_sign_and_current_offset);
  RUN_TEST(test_reverse_and_stop_brakes);
  RUN_TEST(test_a_stalled_wheel_is_held_to_the_current_limit);
  RUN_TEST(test_a_wheel_driven_but_not_turning_stops_after_half_a_second_and_zero_clears_it);
  RUN_TEST(test_the_stall_time_comes_from_the_config);
  RUN_TEST(test_watchdog_brakes_and_holds_the_servos_when_the_brain_goes_quiet);
  RUN_TEST(test_brake_flag_and_limp_flag);
  RUN_TEST(test_servos_are_limp_until_the_first_frame_then_mapped_and_clamped);
  RUN_TEST(test_knees_hold_until_asked_then_each_goes_to_its_own_target);
  RUN_TEST(test_a_knee_pushed_off_its_target_is_brought_back);
  RUN_TEST(test_a_broken_pot_wire_stops_both_knees_and_hold_clears_it_once_mended);
  RUN_TEST(test_a_reading_past_a_calibrated_end_is_a_fault_but_a_small_overshoot_is_not);
  RUN_TEST(test_a_jammed_knee_stops_within_about_a_second);
  RUN_TEST(test_a_knee_running_the_wrong_way_stops_within_about_a_second);
  RUN_TEST(test_a_slow_knee_stops_after_1_3_strokes);
  RUN_TEST(test_uncalibrated_knees_still_move_and_stop_at_their_mechanical_end);
  RUN_TEST(test_knees_stop_when_the_link_is_lost);
  RUN_TEST(test_angles_wrap_and_missing_sensor_is_a_fault);
  RUN_TEST(test_pack_low_and_status_fields);
  RUN_TEST(test_a_wheel_turning_against_its_command_stops_after_half_a_second);
  RUN_TEST(test_a_normal_reversal_is_not_a_reversed_wheel);
  RUN_TEST(test_a_failed_output_write_brakes_until_the_brain_stops_everything);
  RUN_TEST(test_a_watchdog_restart_is_reported_until_acknowledged);
  RUN_TEST(test_a_stopped_wheel_holds_its_count_and_brake_does_not);
  RUN_TEST(test_no_link_lost_before_the_first_drive_frame);
  return UNITY_END();
}

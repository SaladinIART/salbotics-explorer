// Explorer 6 stops, latches and permissives (CP-V8a; D-042, D-045), host-testable. The brain (SalboticsRobot.cpp)
// feeds them each scan on the six-wheel chassis; nothing here touches hardware.
//
// PLC view: the safety rung in front of every motion rung.
//   - ResetLatch: a seal-in that drops out when the motor power goes off (the e-stop, D-042) and at power-up; only a
//     reset push-button (console `reset`, phone Reset) seals it in again, and only with the power back.
//   - Board stop faults: the drive board's fault word, rising edges that need a STOP (the others stay messages).
//   - Start-up gate: the permissive that ends Start-up (drive board answering, IMU found).
//   - TiltHold: a latched trip with a lower release point (30 deg on, 27 deg off) and a creep speed while tripped.
//   - motion_refused(): every interlock asked in one place before a command may move anything.
#pragma once
#include <math.h>
#include <stdint.h>

#include "drive_link.h"
#include "rover_console.h"

namespace rover {
namespace safety {

constexpr uint16_t kMotorPowerOffMv = 5000;   // Design (D-042): the 3S pack reads under 5 V only when it is cut off
constexpr float kTiltHoldDeg = 30.0f;         // Owner (D-045 3): the held stop
constexpr float kTiltReleaseDeg = 27.0f;      // Owner (D-045 3): full speed again under this
constexpr float kTiltCreep = 0.2f;            // Owner (D-045 3): a person's moves at up to 20 % while held

// ---------------------------------------------------------------- reset after motor power (D-042, E1)
class ResetLatch {
 public:
  // Each fresh drive board Status. Returns true on the scan the latch drops out (motor power just went off).
  bool update(bool link_ok, uint16_t pack_mv) {
    if (!link_ok || pack_mv >= kMotorPowerOffMv) return false;
    power_was_off_ = true;
    if (needed_) return false;
    needed_ = true;
    return true;
  }
  // `reset` / phone Reset. Refused (with *why) while the board is silent or the motor power is still off.
  bool reset(bool link_ok, uint16_t pack_mv, const char** why) {
    if (!link_ok) return refuse(why, "the drive board is not answering");
    if (pack_mv < kMotorPowerOffMv)
      return refuse(why, "motor power is still off: release the e-stop and press RESET on the robot first");
    needed_ = power_was_off_ = false;
    why_ = nullptr;
    *why = "";
    return true;
  }
  bool needed() const { return needed_; }
  // Waiting for `reset`, are the wheels only braked? Yes once the motor power has been off: the power that comes back must not
  // move anything. After a fault stop the power never left, so the wheels hold their place: brake alone lets the robot creep
  // down a slope (66 cm in 5 s at 20 deg with one dead motor, Simulated).
  bool brake() const { return needed_ && power_was_off_; }
  // A sensor died while running (SensorWatch): the same latch, with its own reason.
  void trip(const char* why) {
    needed_ = true;
    why_ = why;
  }
  const char* why() const { return why_ ? why_ : "reset needed: motor power was off. Type reset (or Reset on the phone)"; }

 private:
  static bool refuse(const char** why, const char* w) {
    *why = w;
    return false;
  }
  bool needed_ = true, power_was_off_ = true;  // set at power-up
  const char* why_ = nullptr;                 // a tripped sensor's reason; none: the motor power
};

// ---------------------------------------------------------------- a sensor that dies while running (E6_GAPS A4, A5)
// PLC view: a watchdog on each input card. Every scan: did a believable reading come in? After kSensorLostS without
// one the sensor is lost; a good reading brings it back. A long scan counts as one normal one, so a slow moment of
// the brain itself does not trip it.
constexpr float kSensorLostS = 0.25f;         // Design: about 7 laser readings (33 ms each)
constexpr float kSensorScanMaxS = 0.02f;
class SensorWatch {
 public:
  // Returns true on the scan the sensor is lost.
  bool update(bool good, float dt_s) {
    if (good) {
      quiet_s_ = 0.0f;
      lost_ = false;
      return false;
    }
    quiet_s_ += dt_s < kSensorScanMaxS ? dt_s : kSensorScanMaxS;
    if (lost_ || quiet_s_ < kSensorLostS) return false;
    lost_ = true;
    return true;
  }
  bool lost() const { return lost_; }

 private:
  float quiet_s_ = 0.0f;
  bool lost_ = false;
};
constexpr const char* kImuLostWhy = "tilt sensor (IMU) not answering: check it, then restart";
inline const char* tof_lost_why(int k) {      // the sensor order of rover_tof.h
  static const char* const kWhy[] = {"front-left laser not answering: check it, then reset",
                                     "front-right laser not answering: check it, then reset",
                                     "front laser not answering: check it, then reset"};
  return kWhy[k];
}

// ---------------------------------------------------------------- drive board faults (CP-V3, E3-E6)
// These faults stop the whole robot (the board already stopped the wheel or the knees); kCurrentLimit, kAngleSensor
// and kPackLow stay messages. CP-V11c (V11a finding 1, owner grill 2026-12-06): kLinkLost too, so when the brain's
// frames come back the old command is gone and the robot moves only on a fresh one.
constexpr uint8_t kStopFaults =
    link::kWheelStall | link::kKneeFault | link::kOutputFault | link::kWheelReversed | link::kLinkLost;
inline uint8_t new_stop_faults(uint8_t now, uint8_t before) { return now & ~before & kStopFaults; }

// ---------------------------------------------------------------- dead wheel motors (motor_check.h; Owner, 2026-12-28)
// The robot stops once and names them; what `reset` then allows depends on how many (Simulated, manual_e6/what_to_do.md):
//   1 or 2: it still climbs and holds 20 deg: crawl home.   3: slips a little on 20 deg, hardly climbs it: none over 10 deg.
//   4 or more: on a slope it can roll away even after STOP: no driving, carry it.
constexpr float kDeadMotorMps = 0.15f;        // Owner: the crawl, as after a lost floor sensor
constexpr float kDeadClimbSin = 0.17f;        // Owner: sin 10 deg
constexpr uint32_t kDeadCountMs = 1200;       // Design: one more round of the check, so that all of them are counted
enum class DeadStep : uint8_t { kNone, kCrawl, kNoClimb, kNoDrive };
inline int dead_count(uint8_t dead) {
  int n = 0;
  for (; dead; dead &= (uint8_t)(dead - 1)) ++n;
  return n;
}
inline DeadStep dead_step(uint8_t dead) {
  const int n = dead_count(dead);
  return n == 0 ? DeadStep::kNone : (n <= 2 ? DeadStep::kCrawl : (n == 3 ? DeadStep::kNoClimb : DeadStep::kNoDrive));
}
inline float dead_motor_cap(uint8_t dead) {
  const DeadStep s = dead_step(dead);
  return s == DeadStep::kNone ? INFINITY : (s == DeadStep::kNoDrive ? 0.0f : kDeadMotorMps);
}
// What the person does next: in the stop message and on the phone.
inline const char* dead_todo(uint8_t dead) {
  switch (dead_step(dead)) {
    case DeadStep::kCrawl: return "Reset, then drive it back slowly";
    case DeadStep::kNoClimb: return "Reset, then drive back on flat ground";
    case DeadStep::kNoDrive: return "Do not drive: block wheels, switch off, carry (2 people)";
    default: return "";
  }
}
// Three dead: is this command uphill on more than 10 deg? forward: the command's sign; nose_up: sine of the pitch.
inline bool dead_too_steep(uint8_t dead, float forward, float nose_up) {
  return dead_step(dead) == DeadStep::kNoClimb &&
         ((nose_up > kDeadClimbSin && forward > 0.0f) || (nose_up < -kDeadClimbSin && forward < 0.0f));
}

inline const char* stop_fault_why(uint8_t on) {
  if (on & link::kOutputFault) return "drive board outputs fault (PCA9685 write failed or the board restarted)";
  if (on & link::kKneeFault) return "knee fault: check the knees, then knee hold";
  if (on & link::kWheelReversed) return "a wheel turned against its command (motor or encoder leads, or pushed back)";
  if (on & link::kWheelStall) return "a wheel stalled: check it";
  if (on & link::kLinkLost) return "the drive board lost our frames: wheels braked; send a new command";
  return "";
}

// CP-V11c (owner grill 2026-12-06): while the tilt hold is on, a person's 20 % moves go only the way that lowers the
// tilt when it is mostly pitch: nose up = reverse only, nose down = forward only (a held forward up a wall face no
// longer climbs on past 30 deg). Mostly roll: either way. volts = the wheels' volts, clamped in place.
constexpr float kCreepPitchSin = 0.17f;       // Design: sin 10 deg of pitch decides the direction
inline void tilt_creep(float volts[], int n, float max_v, float nose_up) {
  const float lim = kTiltCreep * max_v;
  for (int w = 0; w < n; ++w) {
    float v = volts[w] > lim ? lim : (volts[w] < -lim ? -lim : volts[w]);
    if (nose_up > kCreepPitchSin && v > 0.0f) v = 0.0f;
    if (nose_up < -kCreepPitchSin && v < 0.0f) v = 0.0f;
    volts[w] = v;
  }
}

// ---------------------------------------------------------------- start-up gate (D-045 2)
enum class StartWait : uint8_t { kNone, kBoard, kImu };
// What Start-up still waits for (kNone: it may end). Missing lasers do not hold it: they only warn.
inline StartWait start_wait(bool board_answers, bool imu_found) {
  if (!board_answers) return StartWait::kBoard;
  if (!imu_found) return StartWait::kImu;
  return StartWait::kNone;
}
inline const char* start_wait_why(StartWait w) {
  switch (w) {
    case StartWait::kBoard: return "waiting for the drive board (J18)";
    case StartWait::kImu: return "the IMU was not found: check it, then restart";
    case StartWait::kNone: return "";
  }
  return "";
}

// ---------------------------------------------------------------- held tilt stop (D-045 3)
class TiltHold {
 public:
  // Each scan with a tilt reading. Returns +1 on the scan it trips, -1 on the scan it releases, else 0.
  int update(bool level_known, float deg) {
    if (!level_known) return 0;
    if (!held_ && deg > kTiltHoldDeg) {
      held_ = true;
      return 1;
    }
    if (held_ && deg < kTiltReleaseDeg) {
      held_ = false;
      return -1;
    }
    return 0;
  }
  bool held() const { return held_; }
  // The largest part of full drive a person may ask for: 1, or 0.2 while held.
  float cap() const { return held_ ? kTiltCreep : 1.0f; }

 private:
  bool held_ = false;
};

// ---------------------------------------------------------------- permissives for a command
struct Permissives {
  bool reset_needed = false;   // ResetLatch
  const char* reset_why = "reset needed: motor power was off. Type reset (or Reset on the phone)";
  bool test_failed = false;    // the saved self-test fail flag (D-045 4)
  bool tilt_held = false;      // TiltHold
  bool service = false;        // in Service mode (the robot on its stand)
  bool sixwheel = true;        // the six-wheel chassis: `job` has no task there (D-045 7)
  bool board_silent = false;   // CP-V11c (V11a finding 2): the six-wheel's drive board is not answering
};

// Does this command ask something to move? Wheels, the lift, a knee target (not "hold" or show), a job start.
inline bool moves(const Command& c) {
  if (is_motion_cmd(c.cmd) || is_lift_cmd(c.cmd)) return true;
  if (c.cmd == Cmd::kKnee) return c.a >= 0.0f && c.a <= 1000.5f;
  if (c.cmd == Cmd::kJob) return c.a == 0.0f;
  return false;
}

// nullptr if the command may run; else why not. Stopping, showing and settings are never refused here.
inline const char* motion_refused(const Command& c, const Permissives& p) {
  if (p.sixwheel && c.cmd == Cmd::kJob && c.a == 0.0f) return "no Explorer 6 job yet";
  if (!moves(c)) return nullptr;
  if (p.reset_needed) return p.reset_why;
  if (p.board_silent) return "the drive board is not answering (J18 cable, its power)";
  if (p.tilt_held && c.cmd != Cmd::kRemote && c.cmd != Cmd::kVelocity)
    return "tilted over 30 deg: only rc / vel or the phone pad, at up to 20 %, until under 27 deg";
  // Service bench commands (test, motor, cal) and knee moves on the stand still run: they are how it is fixed
  if (p.test_failed && !(p.service && (is_motion_cmd(c.cmd) ? c.cmd == Cmd::kTest || c.cmd == Cmd::kMotor ||
                                                                 c.cmd == Cmd::kBoardStep
                                                             : c.cmd == Cmd::kKnee)))
    return "the last self-test failed: fix it, then service and test until it passes";
  return nullptr;
}

}  // namespace safety
}  // namespace rover

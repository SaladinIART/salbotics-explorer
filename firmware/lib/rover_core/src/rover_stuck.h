// Keep moving (CP-T2, owner 2026-11-15): stuck detection and self-recovery, host-testable.
// Stuck is read from signs the spinning wheels cannot fake (the encoders alone would say the robot is moving):
//   stalled      every driven wheel gets power but does not turn, for 1 s (against a wall, wedged)
//   no progress  driving forward, the encoders count 10 cm but the front laser distance has hardly changed
//                (beached on a hump, or dug in: the wheels spin) - lasers needed (FYP Pro)
//   no turn      the wheels turn the robot 30 deg but the gyro sees less than a quarter of that - IMU needed
//   timed out    a go / turn took twice its planned time + 2 s (the planner says so)
// What happens then depends on who drives (rover_stuck_response): the robot driving itself (go, turn, square, line
// following, a sketch's move, the Auto job) tries to free itself 3 times; a person driving gets "stuck" and the
// wheels stop. PLC view: the detector is a set of watchdog timers, the recovery a small step chain.
// CP-V8b (D-045 6): on Explorer 6 it reads the six measured wheels with the drive board's applied volts, and the
// measured body twist, instead of the four virtual side-average wheels.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_config.h"
#include "rover_drive.h"

namespace rover {

enum class StuckSign : uint8_t { kNone, kStalled, kNoProgress, kNoTurn, kTimedOut };

inline const char* stuck_sign_text(StuckSign s) {
  switch (s) {
    case StuckSign::kStalled: return "the wheels get power but do not turn";
    case StuckSign::kNoProgress: return "the wheels turn but the front laser shows no progress";
    case StuckSign::kNoTurn: return "the wheels turn but the gyro shows no turn";
    case StuckSign::kTimedOut: return "the move took far too long";
    default: return "-";
  }
}

// Which lasers can show "no progress". The side ones (0 left, 1 right) look 45 deg out: along a wall or a table their
// distance stays the same while the robot drives well (E6_GAPS A11), so on Explorer 6 only the front one (2) counts.
inline bool stuck_laser(int k, bool six_wheel) { return !six_wheel || k == 2; }

// What the detector reads every scan.
struct StuckInputs {
  const float* volts = nullptr;   // the wheels' commanded voltage (`wheels` of them)
  const float* rpm = nullptr;     // their measured speed (forward positive)
  int wheels = kWheels;           // 4 on the kit; 6 on Explorer 6 (CP-V8b)
  bool twist_given = false;       // Explorer 6: the measured twist below, not the four-wheel sums
  float v_mps = 0.0f, w_rads = 0.0f;
  bool front_ok = false;          // a front laser sees something within reach...
  float front_m = 0.0f;           // ...this far away (Explorer 6: also while it only sees the floor; 0 = nothing)
  bool six_wheel = false;         // Explorer 6: a finer look at the laser, so a gentle ramp is not "no progress"
  const float* link_deg = nullptr;   // Explorer 6: the suspension angles (bar, bogies), or none
  bool gyro_ok = false;           // the IMU's yaw rate is valid...
  float gyro = 0.0f;              // ...rad/s, + = left
  float track_m = kTrackM * kSkidTrackFactor;   // effective track (the steered forklift: kTrackM)
  float dt_s = 0.01f;
};

class StuckDetector {
 public:
  // Returns the sign the first scan it is seen (then starts afresh), else kNone.
  StuckSign update(const StuckInputs& in) {
    int driven = 0, stalled = 0;
    for (int w = 0; w < in.wheels; ++w) {
      if (fabsf(in.volts[w]) >= kStallVolts) {
        ++driven;
        if (fabsf(in.rpm[w]) < kStallRpm) ++stalled;
      }
    }
    // 1. stalled: at least two wheels driven, none of them turning
    stall_s_ = (driven >= 2 && stalled == driven) ? stall_s_ + in.dt_s : 0.0f;
    if (stall_s_ >= kStallHoldS) return found(StuckSign::kStalled);

    float v = in.v_mps, w_enc = in.w_rads;
    if (!in.twist_given) {
      const float vl = 0.5f * (rpm_to_mps(in.rpm[kFL]) + rpm_to_mps(in.rpm[kRL]));
      const float vr = 0.5f * (rpm_to_mps(in.rpm[kFR]) + rpm_to_mps(in.rpm[kRR]));
      v = 0.5f * (vl + vr);
      w_enc = (vr - vl) / in.track_m;
    }

    // 2. no progress: forward along the encoders, the front distance unchanged
    if (in.front_m <= 0.0f || front_ <= 0.0f) front_ = in.front_m;
    front_ += (in.front_m - front_) * (in.six_wheel ? in.dt_s / (kStuckLaserSmoothS + in.dt_s) : 1.0f);
    if (in.front_ok && v > kStuckForwardMps && fabsf(w_enc) < kStuckTurnRadS) {
      if (!laser_on_) {
        laser_on_ = true;
        d0_ = front_;
        s_ = 0.0f;
        links_from(in);
        again_ = false;
      }
      links_watch(in);
      s_ += v * in.dt_s;
      if (s_ >= kStuckLaserTravelM) {
        const float min_m = in.six_wheel ? kStuckLaserMinE6M : kStuckLaserMinM;
        if (fabsf(d0_ - front_) >= min_m || link_move_ >= kStuckLinkMoveDeg) {
          again_ = false;              // it moved
        } else {
          if (again_ || link_move_ < kStuckLinkStirDeg) return found(StuckSign::kNoProgress);
          again_ = true;               // the suspension just started to move: one more look
        }
        d0_ = front_;                  // watch the next 10 cm
        s_ = 0.0f;
        links_from(in);
      }
    } else {
      laser_on_ = false;
    }

    // 3. no turn: the wheels turn the robot, the gyro does not agree
    if (in.gyro_ok && fabsf(w_enc) >= kStuckTurnRadS) {
      a_enc_ += w_enc * in.dt_s;
      a_gyro_ += in.gyro * in.dt_s;
      if (fabsf(a_enc_) >= kStuckTurnEncDeg * (float)M_PI / 180.0f) {
        const bool agrees = a_gyro_ * a_enc_ > 0.0f && fabsf(a_gyro_) >= kStuckTurnGyroFrac * fabsf(a_enc_);
        if (!agrees) return found(StuckSign::kNoTurn);
        a_enc_ = a_gyro_ = 0.0f;
      }
    } else {
      a_enc_ = a_gyro_ = 0.0f;
    }
    return StuckSign::kNone;
  }
  void reset() {
    stall_s_ = 0.0f;
    laser_on_ = false;
    a_enc_ = a_gyro_ = 0.0f;
  }

 private:
  StuckSign found(StuckSign s) {
    reset();
    return s;
  }
  // A nose going up a ramp holds the laser distance for a moment; the moving suspension shows it is climbing.
  void links_from(const StuckInputs& in) {
    link_move_ = 0.0f;
    for (int i = 0; in.link_deg && i < kLinks; ++i) link0_[i] = in.link_deg[i];
  }
  void links_watch(const StuckInputs& in) {
    for (int i = 0; in.link_deg && i < kLinks; ++i)
      link_move_ = fmaxf(link_move_, fabsf(in.link_deg[i] - link0_[i]));
  }
  static constexpr int kLinks = 3;
  float link0_[kLinks] = {};
  float link_move_ = 0.0f;       // the largest move of any suspension arm in this 10 cm
  bool again_ = false;
  float stall_s_ = 0.0f;
  bool laser_on_ = false;
  float d0_ = 0.0f, front_ = 0.0f, s_ = 0.0f;
  float a_enc_ = 0.0f, a_gyro_ = 0.0f;
};

// Who drives decides what a stuck robot does (owner: self-recovery only while it drives itself).
enum class StuckResponse : uint8_t { kNone, kRecover, kReport };
inline StuckResponse stuck_response(bool planned_move, bool line_following, bool person_driving) {
  if (planned_move || line_following) return StuckResponse::kRecover;
  return person_driving ? StuckResponse::kReport : StuckResponse::kNone;
}

// What was interrupted.
enum class StuckMove : uint8_t { kGo, kTurn, kLine };

// The recovery step chain: each try backs off 10 cm, aims 20 deg off the original heading (left, right, left; a go
// only: a turn's target and the line already set the heading), carries on with the interrupted move, and after a go
// turns back to the original heading. Stuck again (during any of it) is the next try; after 3 the robot gives up.
// CP-R10 (owner): with knees (the six-wheel chassis) try 2 first raises the knees (belly lift) and then does the
// same, and try 3 is an inchworm crawl forward (up to kInchCycles) before carrying on. The robot puts the knees back
// to drive height once the recovery ends (freed or given up).
class Recovery {
 public:
  struct Step {
    enum class Kind : uint8_t { kNone, kBack, kAim, kResume, kRestore, kGiveUp, kFreed, kKnees, kInchworm };
    Kind kind = Kind::kNone;
    float amount = 0.0f;   // kBack: cm (negative); kAim / kRestore: the heading to turn to, rad; kKnees: permille;
                           // kInchworm: cycles
  };
  static constexpr int kInchCycles = 4;   // owner (CP-R10): up to 4 cycles, about 24 cm
  void set_knees(bool on) { knees_ = on; }
  bool knees() const { return knees_; }
  bool active() const { return phase_ != Phase::kIdle; }
  int tries() const { return tries_; }
  StuckMove move() const { return move_; }

  // The robot, driving itself, got stuck. base_th: the heading the interrupted move set out on (taken the first
  // time only).
  Step stuck(StuckMove m, float base_th) {
    if (!active() && tries_ == 0) {
      move_ = m;
      base_ = aim_ = base_th;
    }
    if (tries_ >= kRecoverTries) {
      clear();
      return make(Step::Kind::kGiveUp, 0.0f);
    }
    ++tries_;
    if (knees_ && tries_ == 2) {                       // belly lift: knees up, then the usual try
      phase_ = Phase::kKneesUp;
      return make(Step::Kind::kKnees, 1000.0f);
    }
    if (knees_ && tries_ == 3) {                       // inchworm forward, then carry on
      phase_ = Phase::kInch;
      return make(Step::Kind::kInchworm, (float)kInchCycles);
    }
    phase_ = Phase::kBack;
    return make(Step::Kind::kBack, -kRecoverBackCm);
  }
  // The step running now has finished (the back-off, the aim, the resumed move or the restore).
  Step done() {
    switch (phase_) {
      case Phase::kKneesUp:
        phase_ = Phase::kBack;
        return make(Step::Kind::kBack, -kRecoverBackCm);
      case Phase::kInch:
        phase_ = move_ == StuckMove::kLine ? Phase::kLineRun : Phase::kResume;
        line_s_ = 0.0f;
        return make(Step::Kind::kResume, 0.0f);
      case Phase::kBack:
        if (move_ == StuckMove::kGo) {
          phase_ = Phase::kAim;
          aim_ = base_ + (tries_ % 2 ? 1.0f : -1.0f) * kRecoverTurnDeg * (float)M_PI / 180.0f;
          return make(Step::Kind::kAim, aim_);
        }
        phase_ = move_ == StuckMove::kLine ? Phase::kLineRun : Phase::kResume;
        line_s_ = 0.0f;
        return make(Step::Kind::kResume, 0.0f);
      case Phase::kAim:
        phase_ = Phase::kResume;
        return make(Step::Kind::kResume, 0.0f);
      case Phase::kResume:
        if (move_ == StuckMove::kGo && aim_ != base_) {
          phase_ = Phase::kRestore;
          return make(Step::Kind::kRestore, base_);
        }
        return freed();
      case Phase::kRestore: return freed();
      default: return make(Step::Kind::kNone, 0.0f);
    }
  }
  // Line following carries on with no end: it counts as freed after kRecoverFreeS of following without a stuck.
  bool line_ok(float dt_s) {
    if (phase_ != Phase::kLineRun) return false;
    line_s_ += dt_s;
    if (line_s_ < kRecoverFreeS) return false;
    freed();
    return true;
  }
  int freed_on() const { return freed_on_; }
  void clear() {
    phase_ = Phase::kIdle;
    tries_ = 0;
  }

 private:
  enum class Phase : uint8_t { kIdle, kBack, kAim, kResume, kRestore, kLineRun, kKneesUp, kInch };
  static Step make(Step::Kind k, float a) {
    Step s;
    s.kind = k;
    s.amount = a;
    return s;
  }
  Step freed() {
    freed_on_ = tries_;
    clear();
    return make(Step::Kind::kFreed, 0.0f);
  }
  Phase phase_ = Phase::kIdle;
  StuckMove move_ = StuckMove::kGo;
  int tries_ = 0, freed_on_ = 0;
  float base_ = 0.0f, aim_ = 0.0f, line_s_ = 0.0f;
  bool knees_ = false;
};

}  // namespace rover

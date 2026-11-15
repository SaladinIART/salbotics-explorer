// Auto job: pick up a box, carry it, set it down (CP-F7, owner 2026-11-14 on study/FORKLIFT_MODES.md), host-testable.
// A step chain like a PLC sequence, with the job states of VDA 5050 (the open AGV interface):
//   steps  HOME (if not homed) -> LOWER -> APPROACH -> LIFT -> BACK OUT -> TURN -> CARRY -> DROP -> WITHDRAW -> done
//   states warning (beep, 2 s before moving) -> running -> paused (obstacle; carries on 3 s after it clears) ->
//          retriable (blocked 30 s, phone gone, or paused by a person: waits for `job resume`) ->
//          taken over (a person drives; `job resume` restarts the current step) -> finished / failed / stopped
// The job never drives the hardware itself: step() returns one action per scan (start a move, move the lift, stop,
// beep) and the firmware does it. With the lasers the job checks the box: on the forks after the lift and during the
// carry, gone after the withdraw. Without them it runs open-loop (fixed distances) and says so.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rover_config.h"

namespace rover {

struct JobParams {
  float approach_cm = kJobApproachCm;   // furthest the robot drives looking for the box
  float turn_deg = kJobTurnDeg;         // after backing out, + = left
  float drop_cm = kJobDropCm;           // then this far to the drop-off
};
inline bool job_params_ok(const JobParams& p) {
  return p.approach_cm >= 10.0f && p.approach_cm <= 100.0f && fabsf(p.turn_deg) <= 180.0f && p.drop_cm >= 0.0f &&
         p.drop_cm <= 100.0f;
}

enum class JobStep : uint8_t { kNone, kHome, kLower, kApproach, kLift, kBackOut, kTurn, kCarry, kDrop, kWithdraw, kDone };
enum class JobState : uint8_t { kIdle, kWarning, kRunning, kPaused, kRetriable, kTakenOver, kFinished, kFailed, kStopped };

inline const char* job_step_name(JobStep s) {
  static const char* const k[] = {"-", "home", "lower", "approach", "lift", "back out", "turn", "carry", "drop",
                                  "withdraw", "done"};
  return (uint8_t)s <= (uint8_t)JobStep::kDone ? k[(uint8_t)s] : "?";
}
inline const char* job_state_name(JobState s) {
  static const char* const k[] = {"idle", "warning", "running", "paused", "retriable", "taken over", "finished",
                                  "failed", "stopped"};
  return (uint8_t)s <= (uint8_t)JobState::kStopped ? k[(uint8_t)s] : "?";
}

// What the firmware tells the job every scan.
struct JobInputs {
  uint32_t now_ms = 0;
  float x = 0.0f, y = 0.0f, th = 0.0f;   // pose, m and rad
  bool wheels_moving = false;
  bool move_active = false;              // the planner is running a move
  int move_result = 0;                   // firmware g_move_result: 1 running, 2 done, 3 stopped or refused
  bool lift_homed = false, lift_busy = false, lift_fault = false;
  bool lasers = false;                   // the FYP Pro lasers: the load can be checked
  bool load = false;                     // a box on the forks (front laser, steady 0.5 s)
  bool obstacle = false;                 // a side laser sees something ahead
  bool motors_ok = true;
};

// What the job asks the firmware to do this scan.
struct JobAction {
  enum class Kind : uint8_t { kNone, kBeep, kHome, kLift, kGo, kTurn, kStop };
  Kind kind = Kind::kNone;
  float amount = 0.0f;                   // mm for kLift, cm for kGo, deg for kTurn
  float speed = 0.0f;                    // % for kGo / kTurn
};

class Job {
 public:
  JobState state() const { return state_; }
  JobStep step() const { return step_; }
  const char* note() const { return note_; }
  const JobParams& params() const { return p_; }
  bool active() const {
    return state_ == JobState::kWarning || state_ == JobState::kRunning || state_ == JobState::kPaused ||
           state_ == JobState::kRetriable || state_ == JobState::kTakenOver;
  }
  // Is the robot meant to be driving forward in this step (the obstacle check applies)?
  bool forward_step() const { return step_ == JobStep::kApproach || step_ == JobStep::kCarry; }

  bool start(const JobParams& p, const JobInputs& in) {
    if (active()) return say("a job is already running"), false;
    if (!job_params_ok(p)) return say("bad job settings (approach 10-100 cm, turn -180..180 deg, drop 0-100 cm)"), false;
    p_ = p;
    lasers_ = in.lasers;
    enter(in.lift_homed ? JobStep::kLower : JobStep::kHome, in, true);
    warn(in.now_ms);
    say(lasers_ ? "job started: forks down, then slowly to the box" :
                  "job started without the lasers: fixed distances, the box is not checked");
    return true;
  }
  // A person (or the phone leaving) pauses it: it waits for `job resume`.
  bool pause(const char* why) {
    if (state_ != JobState::kWarning && state_ != JobState::kRunning && state_ != JobState::kPaused) return false;
    state_ = JobState::kRetriable;
    issued_ = false;
    say(why);
    return true;
  }
  bool take_over() {
    if (!active() || state_ == JobState::kTakenOver) return false;
    state_ = JobState::kTakenOver;
    issued_ = false;
    say("taken over: a person drives; job resume restarts this step");
    return true;
  }
  bool resume(const JobInputs& in) {
    if (state_ != JobState::kPaused && state_ != JobState::kRetriable && state_ != JobState::kTakenOver) return false;
    if (state_ == JobState::kTakenOver) enter(step_, in, true);   // the robot was driven: start the step afresh
    warn(in.now_ms);
    say("job resumes");
    return true;
  }
  // Something outside the job ended it badly (the robot tipped over, CP-T1): failed, not stopped by a person.
  void fail_from_outside(const char* why) {
    if (!active()) return;
    state_ = JobState::kFailed;
    say(why);
  }
  void stop(const char* why) {
    if (!active()) return;
    state_ = JobState::kStopped;
    say(why);
  }

  JobAction step(const JobInputs& in) {
    JobAction a;
    switch (state_) {
      case JobState::kWarning:
        if (!beeped_) {
          beeped_ = true;
          a.kind = JobAction::Kind::kBeep;
          return a;
        }
        if ((int32_t)(in.now_ms - warn_until_) >= 0) state_ = JobState::kRunning;
        return a;
      case JobState::kPaused:                   // an obstacle: carry on 3 s after it clears, give up after 30 s
        if (in.obstacle) {
          clear_since_ = 0;
          if (in.now_ms - blocked_since_ >= kJobRetriableMs) {
            state_ = JobState::kRetriable;
            say("still blocked after 30 s: clear the way, then job resume");
          }
        } else {
          if (!clear_since_) clear_since_ = in.now_ms ? in.now_ms : 1;
          if (in.now_ms - clear_since_ >= kJobClearMs) resume(in);
        }
        return a;
      case JobState::kRunning:
        return run(in);
      default:
        return a;
    }
  }

 private:
  JobAction run(const JobInputs& in) {
    JobAction a;
    if (!in.motors_ok) return fail("the motors are off (motor switch or a flat pack)");
    if (lasers_ && carrying() && !in.load) return fail("the box fell off the forks");
    if (forward_step() && in.obstacle && (in.move_active || !issued_)) {   // pause before or during a forward move
      state_ = JobState::kPaused;
      blocked_since_ = in.now_ms;
      clear_since_ = 0;
      issued_ = false;
      say("paused: obstacle ahead (side laser); carries on 3 s after it clears");
      a.kind = JobAction::Kind::kStop;
      return a;
    }
    switch (step_) {
      case JobStep::kHome:
        return lift_step(in, -1.0f, JobStep::kLower, "homing failed: the bottom switch was not found");
      case JobStep::kLower:
        return lift_step(in, 0.0f, JobStep::kApproach, "the forks did not go down");
      case JobStep::kApproach:
        if (issued_ && lasers_ && in.load) {          // the box is on the forks: stop and lift
          next(JobStep::kLift, in);
          a.kind = JobAction::Kind::kStop;
          return a;
        }
        if (issued_ && done_moving(in)) {
          if (lasers_) return fail("no box found on the forks");
          if (in.move_result != 2) return fail("the approach move did not finish");
          next(JobStep::kLift, in);
          return a;
        }
        return issued_ ? a : go(in, p_.approach_cm, kJobApproachPct);
      case JobStep::kLift:
        if (!issued_) return lift_step(in, kCarryMm, JobStep::kBackOut, "");
        if (!done_lifting(in)) return a;
        if (in.lift_fault) return fail("the lift did not reach the carry height (see the Lift line)");
        if (lasers_ && !in.load) return fail("the box slipped off while lifting");
        next(JobStep::kBackOut, in);
        return a;
      case JobStep::kBackOut:
        return move_step(in, false, -kJobBackOutCm, JobStep::kTurn);
      case JobStep::kTurn:
        if (p_.turn_deg == 0.0f) return next(JobStep::kCarry, in), a;
        return move_step(in, true, p_.turn_deg, JobStep::kCarry);
      case JobStep::kCarry:
        if (p_.drop_cm == 0.0f) return next(JobStep::kDrop, in), a;
        return move_step(in, false, p_.drop_cm, JobStep::kDrop);
      case JobStep::kDrop:
        return lift_step(in, 0.0f, JobStep::kWithdraw, "the forks did not go down");
      case JobStep::kWithdraw:
        if (issued_ && done_moving(in)) {
          if (in.move_result != 2) return fail("the withdraw move did not finish");
          if (lasers_ && in.load) return fail("the box is still on the forks");
          step_ = JobStep::kDone;
          state_ = JobState::kFinished;
          say("job finished: box set down");
          a.kind = JobAction::Kind::kBeep;
          return a;
        }
        return issued_ ? a : go(in, -kJobWithdrawCm, kJobSpeedPct);
      default:
        return a;
    }
  }

  // A lift step: wait for the wheels to stand, ask once, then wait for the lift to finish.
  JobAction lift_step(const JobInputs& in, float mm, JobStep then, const char* fail_why) {
    JobAction a;
    if (!issued_) {
      if (in.wheels_moving) return a;
      issued_ = true;
      a.kind = mm < 0.0f ? JobAction::Kind::kHome : JobAction::Kind::kLift;
      a.amount = mm;
      return a;
    }
    if (!done_lifting(in)) return a;
    if (in.lift_fault || (mm < 0.0f && !in.lift_homed)) return fail(fail_why);
    next(then, in);
    return a;
  }
  // A go or turn step, resumed from where it stopped after a pause.
  JobAction move_step(const JobInputs& in, bool turn, float target, JobStep then) {
    JobAction a;
    if (issued_) {
      if (!done_moving(in)) return a;
      if (in.move_result != 2) return fail("a move did not finish");
      next(then, in);
      return a;
    }
    return turn ? turn_by(in, target) : go(in, target, kJobSpeedPct);
  }
  JobAction go(const JobInputs& in, float target_cm, float pct) {
    JobAction a;
    target_ = target_cm;
    const float c = cosf(th0_), s = sinf(th0_);
    const float done_cm = ((in.x - x0_) * c + (in.y - y0_) * s) * 100.0f;   // progress along the step's heading
    const float left = target_cm - done_cm;
    if (fabsf(left) < 1.0f || (target_cm > 0 ? left < 0 : left > 0)) {      // already there (resumed at the mark)
      issued_ = true;
      wait_scans_ = 0;
      return a;
    }
    issued_ = true;
    wait_scans_ = 1;
    a.kind = JobAction::Kind::kGo;
    a.amount = left;
    a.speed = pct;
    return a;
  }
  JobAction turn_by(const JobInputs& in, float target_deg) {
    JobAction a;
    const float left = target_deg - (in.th - th0_) * 180.0f / (float)M_PI;
    issued_ = true;
    if (fabsf(left) < 2.0f) {
      wait_scans_ = 0;
      return a;
    }
    wait_scans_ = 1;
    a.kind = JobAction::Kind::kTurn;
    a.amount = left;
    a.speed = kJobSpeedPct;
    return a;
  }
  bool done_moving(const JobInputs& in) {
    if (wait_scans_ > 0) {                       // the move starts in the scan after the job asked for it
      --wait_scans_;
      return false;
    }
    return !in.move_active;
  }
  bool done_lifting(const JobInputs& in) {
    if (!lift_seen_) {                           // the lift starts in the scan after the job asked for it
      lift_seen_ = true;
      return false;
    }
    return !in.lift_busy;
  }
  bool carrying() const {
    return step_ == JobStep::kBackOut || step_ == JobStep::kTurn || step_ == JobStep::kCarry;
  }
  void next(JobStep s, const JobInputs& in) { enter(s, in, true); }
  void enter(JobStep s, const JobInputs& in, bool fresh) {
    step_ = s;
    issued_ = false;
    lift_seen_ = false;
    wait_scans_ = 0;
    if (fresh) {
      x0_ = in.x;
      y0_ = in.y;
      th0_ = in.th;
    }
  }
  void warn(uint32_t now) {
    state_ = JobState::kWarning;
    beeped_ = false;
    issued_ = false;
    lift_seen_ = false;
    warn_until_ = now + kJobWarnMs;
  }
  JobAction fail(const char* why) {
    state_ = JobState::kFailed;
    say(why);
    JobAction a;
    a.kind = JobAction::Kind::kStop;
    return a;
  }
  void say(const char* s) { snprintf(note_, sizeof note_, "%s", s); }

  JobParams p_;
  JobState state_ = JobState::kIdle;
  JobStep step_ = JobStep::kNone;
  bool lasers_ = false, issued_ = false, beeped_ = false, lift_seen_ = false;
  int wait_scans_ = 0;
  float target_ = 0.0f, x0_ = 0.0f, y0_ = 0.0f, th0_ = 0.0f;
  uint32_t warn_until_ = 0, blocked_since_ = 0, clear_since_ = 0;
  char note_[96] = "";
};

}  // namespace rover

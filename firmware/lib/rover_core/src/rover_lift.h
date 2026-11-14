// Forklift pack lift (CP-11 concept, CP-S7 firmware), host-testable.
// An N20 gear motor turns a 2 mm lead screw; there is no encoder, so the fork height is counted from the time the
// motor runs (Calculated 10.4 mm/s at 6 V; measure at CP-9). Two limit switches, normally closed and in series,
// make one loop on one input: closed = between the limits; open = a limit reached OR a wire loose.
// Home (owner, 2026-11-14): `fhome` lowers until the loop opens at the bottom switch, then lifts until it closes
// again: that point is 0 mm, so at rest the forks sit just above the switch and the loop reads closed. An open loop
// at power-on therefore means "at a limit or a loose wire": the lift locks until the forks are wound off by hand.
// PLC view: a positioning axis without feedback, homed onto a limit, with a travel time-out instead of a drive fault.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "rover_config.h"

namespace rover {

class Lift {
 public:
  enum class State : uint8_t {
    kAbsent,      // no forklift pack (the loop reads open and no steering board answered)
    kLocked,      // loop open at power-on with the forklift fitted: wind the forks off the switch, then restart
    kUnhomed,     // fitted, height unknown: `fhome` first
    kHomingDown,  // lowering to the bottom switch
    kHomingUp,    // lifting off it until the loop closes: that is 0 mm
    kIdle,        // homed, standing
    kMoving,      // driving to a target height
    kBackingOff,  // hit the top switch: lowering until the loop closes again
    kFault,       // stopped: see note(); `fhome` tries again
  };

  // loop_closed: the limit input at power-on; forklift_fitted: the steering board answered (D-024 pack)
  void begin(bool loop_closed, bool forklift_fitted) {
    if (loop_closed) state_ = State::kUnhomed;
    else state_ = forklift_fitted ? State::kLocked : State::kAbsent;
    note_ = state_ == State::kLocked ? "lift locked: limit loop open at start (forks at a limit or a wire loose); "
                                       "wind the forks off the switch by hand (turn the coupler), then restart"
                                     : "";
  }

  bool present() const { return state_ != State::kAbsent; }
  bool homed() const { return homed_; }
  bool busy() const {
    return state_ == State::kHomingDown || state_ == State::kHomingUp || state_ == State::kMoving ||
           state_ == State::kBackingOff;
  }
  State state() const { return state_; }
  float height_mm() const { return height_; }
  const char* note() const { return note_; }
  // Raised forks: normal stops ramp down (a hard stop could slide the load off the forks).
  bool raised() const { return homed_ && height_ > kForkRaisedMm; }

  // Returns false (and note() says why) when the lift cannot start.
  bool home(uint32_t now_ms) {
    if (state_ == State::kAbsent || state_ == State::kLocked) return refuse();
    begin_run(State::kHomingDown, -1, now_ms);
    homed_ = false;
    note_ = "homing: lowering to the bottom switch";
    return true;
  }

  bool move_to(float mm, uint32_t now_ms) {
    if (state_ == State::kAbsent || state_ == State::kLocked) return refuse();
    if (!homed_ || state_ == State::kFault || state_ == State::kUnhomed) {
      note_ = "lift not homed: type fhome first";
      return false;
    }
    target_ = fminf(fmaxf(mm, 0.0f), kLiftMaxTargetMm);
    if (fabsf(target_ - height_) < 0.5f) {
      state_ = State::kIdle;
      note_ = "forks already there";
      return true;
    }
    begin_run(State::kMoving, target_ > height_ ? 1 : -1, now_ms);
    note_ = "";
    return true;
  }

  // Any stop (Enter, STOP, battery): the motor stops at once; the screw is self-locking, so the forks stay put.
  void stop() {
    if (busy()) {
      // stopped while moving between the switches: still homed. Stopped while homing or on the top switch
      // (backing off): the loop may be open and the height unsure, so home again.
      if (state_ == State::kMoving && homed_) {
        state_ = State::kIdle;
      } else {
        state_ = State::kUnhomed;
        homed_ = false;
        note_ = "lift stopped before it was homed: type fhome";
      }
    }
    dir_ = 0;
  }

  // Every scan. loop_open: the limit input reads high. Returns the motor direction: +1 up, -1 down, 0 off.
  int step(bool loop_open, uint32_t now_ms, float dt_s) {
    const uint32_t run_ms = now_ms - since_ms_;
    switch (state_) {
      case State::kAbsent:
      case State::kLocked:
      case State::kUnhomed:
      case State::kFault:
        dir_ = 0;
        break;
      case State::kIdle:
        dir_ = 0;
        if (loop_open) fault("limit loop opened while standing: a switch wire is loose");
        break;
      case State::kHomingDown:
        if (loop_open) {
          begin_run(State::kHomingUp, 1, now_ms);
        } else if (run_ms > kLiftTimeoutMs) {
          fault("the bottom switch was not reached: check the switch, the motor wires (direction: kLiftUpSign) "
                "and the coupler");
        }
        break;
      case State::kHomingUp:
        if (!loop_open) {
          height_ = 0.0f;
          homed_ = true;
          stand("forks homed (0 mm, just above the bottom switch)");
        } else if (run_ms > kLiftBackOffMs) {
          fault("the limit loop stays open: a switch wire is loose");
        }
        break;
      case State::kMoving:
        height_ += (float)dir_ * kLiftMmPerS * dt_s;
        if (loop_open) {
          if (dir_ > 0) {
            begin_run(State::kBackingOff, -1, now_ms);         // the top switch: back off it, then height = top
          } else {
            homed_ = false;                                      // reached the bottom switch early: home again
            begin_run(State::kHomingUp, 1, now_ms);
          }
        } else if ((dir_ > 0 && height_ >= target_) || (dir_ < 0 && height_ <= target_)) {
          height_ = target_;
          stand("forks at the target");
        } else if (run_ms > kLiftTimeoutMs) {
          fault("the lift ran 12 s without arriving: stalled? check the screw, the nut and the coupler");
        }
        break;
      case State::kBackingOff:
        if (!loop_open) {
          height_ = kLiftTopMm;
          stand("top switch reached: forks at the top");
        } else if (run_ms > kLiftBackOffMs) {
          fault("the limit loop stays open: a switch wire is loose");
        }
        break;
    }
    return dir_;
  }

 private:
  bool refuse() {
    if (state_ == State::kAbsent) note_ = "no forklift lift found (pack header GPIO 47 reads open)";
    return false;
  }
  void begin_run(State s, int dir, uint32_t now_ms) {
    state_ = s;
    dir_ = dir;
    since_ms_ = now_ms;
  }
  void stand(const char* why) {
    state_ = State::kIdle;
    dir_ = 0;
    note_ = why;
  }
  void fault(const char* why) {
    state_ = State::kFault;
    dir_ = 0;
    homed_ = false;
    note_ = why;
  }

  State state_ = State::kAbsent;
  bool homed_ = false;
  int dir_ = 0;
  float height_ = 0.0f, target_ = 0.0f;
  uint32_t since_ms_ = 0;
  const char* note_ = "";
};

// The front laser on the fork carriage (FYP Pro + forklift): a box on the forks reads closer than the fork length.
// The state only changes after the reading has stayed on the other side for kForkLoadSteadyMs.
class LoadSensor {
 public:
  bool update(uint16_t front_mm, uint32_t now_ms) {
    const bool near = front_mm < kForkLoadMm;
    if (near == load_) {
      timing_ = false;
    } else if (!timing_) {
      timing_ = true;
      since_ms_ = now_ms;
    } else if (now_ms - since_ms_ >= kForkLoadSteadyMs) {
      load_ = near;
      timing_ = false;
    }
    return load_;
  }
  bool load() const { return load_; }

 private:
  bool load_ = false, timing_ = false;
  uint32_t since_ms_ = 0;
};

// ---------------- Forklift safety locks (CP-F5) ----------------
// OSHA: lift or lower only with the truck stopped. A lift command that arrives while the wheels turn waits until
// they stand still; a move command that arrives while the lift runs waits until the forks stop. One of each is
// kept (the newest wins, so a phone's 20-a-second rc lines do not pile up). A stop with a reason clears both.
// PLC view: two one-deep request latches with permissives.
class LiftTravelInterlock {
 public:
  static constexpr int kLineLen = 48;
  // true when this request is new (the caller says "waiting" once, not 20 times a second)
  bool queue_lift(const char* line) { return latch(lift_, &lift_pending_, line); }
  bool queue_move(const char* line) { return latch(move_, &move_pending_, line); }
  bool lift_pending() const { return lift_pending_; }
  bool move_pending() const { return move_pending_; }
  void clear() { lift_pending_ = move_pending_ = false; }
  // Each scan: the queued line that may run now, or nullptr. The lift goes first once the wheels stand still;
  // a move waits for the lift (queued or running) to finish.
  const char* release(bool wheels_moving, bool lift_busy) {
    if (lift_pending_ && !wheels_moving) {
      lift_pending_ = false;
      return copy(lift_);
    }
    if (move_pending_ && !lift_busy && !lift_pending_) {
      move_pending_ = false;
      return copy(move_);
    }
    return nullptr;
  }

 private:
  static bool latch(char* buf, bool* pending, const char* line) {
    const bool fresh = !*pending;
    strncpy(buf, line, kLineLen - 1);
    buf[kLineLen - 1] = '\0';
    *pending = true;
    return fresh;
  }
  const char* copy(const char* src) {
    memcpy(out_, src, kLineLen);
    return out_;
  }
  char lift_[kLineLen] = {}, move_[kLineLen] = {}, out_[kLineLen] = {};
  bool lift_pending_ = false, move_pending_ = false;
};

// Travel caps (INFINITY = none). Above kCarryMm: half the top speed and turn rate, every direction (a raised load
// stays on). With the forklift's front laser on the carriage reading under kCreepZoneMm (a load ahead or on the
// forks: the front obstacle check is muted), forward speed creeps at kCreepMps.
struct TravelCaps {
  float v_mps = INFINITY;
  float w_rads = INFINITY;
  float fwd_mps = INFINITY;
};
inline TravelCaps travel_caps(bool lift_present, bool homed, float fork_mm, bool front_ok, uint16_t front_mm,
                              float top_mps, float top_rads) {
  TravelCaps c;
  if (!lift_present) return c;
  if (homed && fork_mm > kCarryMm) {
    c.v_mps = kRaisedSpeedFactor * top_mps;
    c.w_rads = kRaisedSpeedFactor * top_rads;
  }
  if (front_ok && front_mm < kCreepZoneMm) c.fwd_mps = kCreepMps;
  return c;
}
// One factor for both v and w, so a curve keeps its radius while it slows down.
inline float twist_cap_factor(float v, float w, const TravelCaps& c) {
  float f = 1.0f;
  if (fabsf(v) > c.v_mps) f = fminf(f, c.v_mps / fabsf(v));
  if (fabsf(w) > c.w_rads) f = fminf(f, c.w_rads / fabsf(w));
  if (v > c.fwd_mps) f = fminf(f, c.fwd_mps / v);
  return f;
}

// Short state words for the phone and the ROS 2 bridge (CP-F1).
inline const char* lift_state_name(Lift::State s) {
  switch (s) {
    case Lift::State::kAbsent: return "absent";
    case Lift::State::kLocked: return "locked";
    case Lift::State::kUnhomed: return "not homed";
    case Lift::State::kHomingDown: return "homing down";
    case Lift::State::kHomingUp: return "homing up";
    case Lift::State::kIdle: return "idle";
    case Lift::State::kMoving: return "moving";
    case Lift::State::kBackingOff: return "backing off";
    case Lift::State::kFault: return "fault";
  }
  return "?";
}

// Average voltage cap for the lift motor: sigma-delta density 0..255 from the motor pack's voltage.
inline uint8_t lift_density(float pack_v) {
  if (pack_v <= kLiftMaxVolts) return 255;
  return (uint8_t)lroundf(255.0f * kLiftMaxVolts / pack_v);
}

}  // namespace rover

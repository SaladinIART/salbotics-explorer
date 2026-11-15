// Rover CP-P6: closed-loop moves, host-testable. drive_cm (straight, with heading hold) and turn_deg (on the spot).
// PLC view: a step sequencer. Each move runs a speed profile (ramp up, cruise, ramp down so it arrives at 0 speed),
// turns it into left and right wheel speeds every scan, and finishes on position, never on time. A time-out
// (twice the planned time + 2 s) catches a stuck wheel.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_odom.h"
#include "rover_speed.h"

namespace rover {

constexpr float kGoTolM = 0.005f;              // go: done within 5 mm
constexpr float kTurnTolRad = 0.026f;          // turn: done within 1.5 deg...
constexpr float kTurnSettleRadS = 0.15f;       // ...and turning slower than this
constexpr float kHeadingKp = 4.0f;             // go: rad/s of correction per rad of heading error
constexpr float kMinMps = 0.04f;               // creep speed at the end of a move (the motor needs some speed)
constexpr float kMinTurnRadS = 0.35f;

// ROS 2 style velocity (forward m/s, turn rad/s, + = left) -> left and right wheel surface speeds (m/s). If a side
// would exceed the top wheel speed, both are scaled down together so the turn radius is kept.
inline void twist_to_wheels(float v, float w, float* left, float* right) {
  const float half = 0.5f * w * kTrackM * kSkidTrackFactor;
  float l = v - half, r = v + half;
  const float m = fmaxf(fabsf(l), fabsf(r)), top = max_wheel_mps();
  if (m > top) {
    l *= top / m;
    r *= top / m;
  }
  *left = l;
  *right = r;
}

class MotionPlanner {
 public:
  enum class Kind : uint8_t { kNone, kGo, kTurn };
  enum class Result : uint8_t { kRunning, kDone, kTimeout, kIdle };
  struct Output {
    float left_mps = 0.0f;
    float right_mps = 0.0f;
    Result result = Result::kIdle;
  };

  // Drive `cm` (negative = backwards) at `speed_pct` of the top wheel speed, holding the start heading.
  void go(float cm, float speed_pct, const Pose& from, uint32_t now_ms) {
    begin(Kind::kGo, from, now_ms);
    speed_pct_ = fabsf(speed_pct);
    dist_ = cm / 100.0f;
    vmax_ = fmaxf(kMinMps, fabsf(speed_pct) / 100.0f * max_wheel_mps());
    const float t_ramp = vmax_ / kMoveAccel;
    plan_s_ = fabsf(dist_) / vmax_ + t_ramp;
  }
  // Turn `deg` (positive = left, counter-clockwise) on the spot at `speed_pct`.
  void turn(float deg_, float speed_pct, const Pose& from, uint32_t now_ms) {
    begin(Kind::kTurn, from, now_ms);
    speed_pct_ = fabsf(speed_pct);
    target_th_ = from.th + rad(deg_);
    const float v = fabsf(speed_pct) / 100.0f * max_wheel_mps();
    wmax_ = fmaxf(kMinTurnRadS, 2.0f * v / (kTrackM * kSkidTrackFactor));
    plan_s_ = fabsf(rad(deg_)) / wmax_ + wmax_ / kTurnAccel;
  }
  void stop() { kind_ = Kind::kNone; }
  // CP-F5: the caller ran this scan at `factor` of the planned speed (a forklift speed cap): the time-out only
  // counts the progress-equivalent time, so a capped move does not time out.
  void slowed(float factor, float dt_s) {
    if (factor < 1.0f && factor >= 0.0f) slowed_s_ += dt_s * (1.0f - factor);
  }
  Kind kind() const { return kind_; }
  // CP-T2: what the running move set out to do, so a stuck recovery can carry it on
  const Pose& from() const { return from_; }
  float dist_m() const { return dist_; }
  float target_th() const { return target_th_; }
  float speed_pct() const { return speed_pct_; }
  bool active() const { return kind_ != Kind::kNone; }
  bool moving_forward() const { return kind_ == Kind::kGo && dist_ > 0.0f; }

  Output step(const Pose& p, float dt_s, uint32_t now_ms) {
    Output o;
    if (kind_ == Kind::kNone) return o;
    if ((float)(now_ms - start_ms_) / 1000.0f - slowed_s_ > 2.0f * plan_s_ + 2.0f) {
      kind_ = Kind::kNone;
      o.result = Result::kTimeout;
      return o;
    }
    o.result = Result::kRunning;
    if (kind_ == Kind::kGo) {
      const float c = cosf(from_.th), s = sinf(from_.th);
      const float along = (p.x - from_.x) * c + (p.y - from_.y) * s;   // progress along the start heading
      const float left = dist_ - along;                                 // signed distance still to go
      if (fabsf(left) < kGoTolM || (dist_ > 0 ? left < 0 : left > 0)) {  // arrived (or just past): stop
        kind_ = Kind::kNone;
        o.result = Result::kDone;
        return o;
      }
      cmd_ = fminf(cmd_ + kMoveAccel * dt_s, vmax_);                   // ramp up...
      const float v = fmaxf(kMinMps, fminf(cmd_, sqrtf(2.0f * kMoveAccel * fabsf(left))));   // ...and down
      const float vs = left > 0 ? v : -v;
      const float w = kHeadingKp * wrap_pi(from_.th - p.th);           // hold the start heading
      const float half = 0.5f * w * kTrackM * kSkidTrackFactor;
      o.left_mps = vs - half;
      o.right_mps = vs + half;
    } else {
      const float err = target_th_ - p.th;
      const float rate = (p.th - last_th_) / (dt_s > 0 ? dt_s : 1.0f);
      last_th_ = p.th;
      if (fabsf(err) < kTurnTolRad && fabsf(rate) < kTurnSettleRadS) {
        kind_ = Kind::kNone;
        o.result = Result::kDone;
        return o;
      }
      cmd_ = fminf(cmd_ + kTurnAccel * dt_s, wmax_);
      const float w = fmaxf(kMinTurnRadS * fminf(1.0f, fabsf(err) / kTurnTolRad),
                            fminf(cmd_, sqrtf(2.0f * kTurnAccel * fabsf(err))));
      const float ws = err > 0 ? w : -w;
      const float half = 0.5f * ws * kTrackM * kSkidTrackFactor;
      o.left_mps = -half;
      o.right_mps = half;
    }
    return o;
  }

 private:
  void begin(Kind k, const Pose& from, uint32_t now_ms) {
    kind_ = k;
    from_ = from;
    start_ms_ = now_ms;
    slowed_s_ = 0.0f;
    cmd_ = 0.0f;
    last_th_ = from.th;
  }
  Kind kind_ = Kind::kNone;
  Pose from_;
  uint32_t start_ms_ = 0;
  float slowed_s_ = 0.0f;   // CP-F5: time lost to a speed cap (see slowed())
  float speed_pct_ = 0.0f, dist_ = 0.0f, vmax_ = 0.0f, target_th_ = 0.0f, wmax_ = 0.0f, plan_s_ = 0.0f, cmd_ = 0.0f, last_th_ = 0.0f;
};

}  // namespace rover

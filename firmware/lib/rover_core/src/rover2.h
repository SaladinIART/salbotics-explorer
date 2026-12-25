// Rover 2A on the brain (CP-R9, D-027 .. D-029), host-testable: six wheels and four steered corners behind the drive
// board link.
//
// The brain keeps its whole 4-wheel world (moves, line following, vel, rc, jobs, recovery, the stuck and tip guards)
// and drives rover 2A as a "virtual skid robot": its left and right wheel commands become a body twist (forward
// speed v, turn rate w), this file turns the twist into six wheel speeds and four corner steering angles for the
// drive board, and turns the six measured wheel speeds back into the twist and the virtual left / right wheels the
// rest of the brain reads. PLC view: an adapter block between the old axis interface and a new drive rack.
//
// Geometry (CAD, cad/rover/out/rover2_checks.json; frame x forward, y left, from the middle axle's centre):
// corners at x +0.260 (front) and -0.230 m (rear), wheels at y +/-0.250 m (track 500 mm, D-039), 130 mm wheels.
// The middle wheels do not steer, so every turn is about a point on the middle-axle line.
// Owner (CP-R9): moving, a turn tighter than the corners' +/-60 deg lock allows is clamped to the tightest arc; a
// turn with no forward speed is a spin on the spot (corners at about 46 deg).
#pragma once
#include <math.h>
#include <stdint.h>

#include <initializer_list>

#include "drive_link.h"
#include "rover_config.h"

namespace rover {
namespace r2 {

constexpr int kWheels6 = link::kWheels6;          // order: RL, ML, FL, RR, MR, FR (drive_link.h)
constexpr int kServos = link::kServos;            // order: FL, FR, RL, RR
constexpr float kFrontX = 0.260f;                 // Calculated (CP-R7 CAD): front axle ahead of the middle axle
constexpr float kRearX = -0.230f;                 // Calculated (CP-R7 CAD)
constexpr float kHalfTrack = 0.250f;              // Owner (D-039): 500 mm track
constexpr float kWheelD = 0.130f;                 // Calculated (CP-R1): 130 mm crawler wheels
constexpr float kLockRad = 60.0f * (float)M_PI / 180.0f;    // Owner (D-028)
constexpr float kSpinBelowMps = 0.005f;           // Design: slower than this, a turn command is a spin on the spot
constexpr float kServoRadS = 5.0f;                // Assumption: MG996R about 0.2 s per 60 deg at 6 V, loaded
constexpr float kAlignFullRad = 5.0f * (float)M_PI / 180.0f;    // Design: wheels at full speed within 5 deg...
constexpr float kAlignStopRad = 25.0f * (float)M_PI / 180.0f;   // ...and stopped while a corner is 25 deg off
constexpr uint32_t kLinkLostMs = 200;             // Design: no Status for 200 ms = the drive board is gone

// CP-V8b (D-046): what the surface setup lets the steering do. kArcs: a spin asked for becomes the tightest arc
// forward; kStraight: the turn part is dropped and the corners stay at 0.
enum class Steering : uint8_t { kSpin, kArcs, kStraight };

struct WheelPos {
  float x, y;
  int servo;                                      // -1: a middle wheel (not steered)
};
constexpr WheelPos kWheel[kWheels6] = {
    {kRearX, kHalfTrack, 2},  {0.0f, kHalfTrack, -1},  {kFrontX, kHalfTrack, 0},
    {kRearX, -kHalfTrack, 3}, {0.0f, -kHalfTrack, -1}, {kFrontX, -kHalfTrack, 1},
};

// Tightest arc (radius from the turn centre to the middle axle's centre) the steering lock allows.
inline float min_radius() {
  return kHalfTrack + fmaxf(fabsf(kFrontX), fabsf(kRearX)) / tanf(kLockRad);
}

// What the closed-loop command asked for. The left and right speed loops never give exactly opposite outputs, so a
// spin leaves a few mm/s of forward speed: judging spin or arc on the loops' outputs flips the corners between the
// two. PLC view: the mode comes from the setpoint, never from the noisy output.
enum class Turn : uint8_t { kFromSpeeds, kSpin, kArc };   // kFromSpeeds: open loop (exact outputs), judged by v

// The twist the corners can really follow, before it goes to the speed loops: a turn tighter than the lock becomes the
// tightest arc here, so the loops do not wind up against a turn rate the robot cannot make.
inline Turn reachable(float* v, float* w) {
  if (fabsf(*v) < kSpinBelowMps) {
    *v = 0.0f;
    return fabsf(*w) >= 1e-4f ? Turn::kSpin : Turn::kFromSpeeds;
  }
  if (fabsf(*w) * min_radius() > fabsf(*v)) *w = copysignf(fabsf(*v) / min_radius(), *w);
  return Turn::kArc;
}

struct Cmd {
  float wheel_mps[kWheels6] = {};                 // surface speed along each wheel's heading (forward positive)
  float steer_rad[kServos] = {};                  // corner angles, + = left
  bool clamped = false;                           // the turn was opened up to the tightest arc
  bool spin = false;                              // turning on the spot
  bool idle = true;                               // v = w = 0: the corners hold where they are
};

// Body twist (v at the middle axle's centre, w) -> wheels and corners.
inline Cmd kinematics(float v, float w) {
  Cmd c;
  if (fabsf(v) < kSpinBelowMps) v = 0.0f;
  if (v == 0.0f && fabsf(w) < 1e-4f) return c;
  c.idle = false;
  c.spin = v == 0.0f;
  if (!c.spin && fabsf(w) * min_radius() > fabsf(v)) {
    w = copysignf(fabsf(v) / min_radius(), w);
    c.clamped = true;
  }
  for (int i = 0; i < kWheels6; ++i) {
    const float vx = v - w * kWheel[i].y, vy = w * kWheel[i].x;   // that wheel's velocity in the body frame
    float a = atan2f(vy, vx), s = sqrtf(vx * vx + vy * vy);
    if (a > (float)M_PI_2) {                      // roll backwards rather than turn the wheel round
      a -= (float)M_PI;
      s = -s;
    } else if (a < -(float)M_PI_2) {
      a += (float)M_PI;
      s = -s;
    }
    if (kWheel[i].servo < 0) {                    // middle wheels: along the body (vy is 0 there)
      c.wheel_mps[i] = vx;
      continue;
    }
    c.wheel_mps[i] = s;
    c.steer_rad[kWheel[i].servo] = a;
  }
  return c;
}

// Where the corners are, estimated from the servo's turning speed, and how fast the wheels may run meanwhile.
class SteerTracker {
 public:
  void reset() {
    for (float& a : at_) a = 0.0f;
  }
  // target: wanted corner angles (ignored while idle: the corners hold). Returns the wheel speed factor 0..1.
  float step(const Cmd& c, float dt) {
    float worst = 0.0f;
    for (int s = 0; s < kServos; ++s) {
      if (!c.idle) tgt_[s] = c.steer_rad[s];
      const float e = tgt_[s] - at_[s], step = kServoRadS * dt;
      at_[s] += fabsf(e) <= step ? e : copysignf(step, e);
      worst = fmaxf(worst, fabsf(tgt_[s] - at_[s]));
    }
    if (worst <= kAlignFullRad) return 1.0f;
    if (worst >= kAlignStopRad) return 0.0f;
    return (kAlignStopRad - worst) / (kAlignStopRad - kAlignFullRad);
  }
  float angle(int s) const { return at_[s]; }
  float target(int s) const { return tgt_[s]; }

 private:
  float at_[kServos] = {}, tgt_[kServos] = {};
};

// Measured wheel surface speeds + corner angles -> the body twist, by least squares over the wheels in `use` (bit
// per wheel). Each wheel sees s = v cos(a) + w (x sin(a) - y cos(a)).
inline bool measured_twist(const float s[kWheels6], const float steer[kServos], uint8_t use, float* v, float* w) {
  float aa = 0, ab = 0, bb = 0, as = 0, bs = 0;
  int n = 0;
  for (int i = 0; i < kWheels6; ++i) {
    if (!(use & (1u << i))) continue;
    const float a = kWheel[i].servo < 0 ? 0.0f : steer[kWheel[i].servo];
    const float ca = cosf(a), sa = sinf(a);
    const float k1 = ca, k2 = kWheel[i].x * sa - kWheel[i].y * ca;
    aa += k1 * k1;
    ab += k1 * k2;
    bb += k2 * k2;
    as += k1 * s[i];
    bs += k2 * s[i];
    ++n;
  }
  const float det = aa * bb - ab * ab;
  if (n < 2 || fabsf(det) < 1e-6f) return false;
  *v = (as * bb - bs * ab) / det;
  *w = (aa * bs - ab * as) / det;
  return true;
}

// Traction (CP-T1 on six wheels): a wheel turning faster than the fitted twist says it should (spinning, or in the
// air) by more than the margin gets its target lowered to that speed plus the margin. Returns a bit mask.
inline uint8_t traction(const float s[kWheels6], const float steer[kServos], float target[kWheels6]) {
  float v, w;
  if (!measured_twist(s, steer, 0x3F, &v, &w)) return 0;
  const float min_mps = kTractionMinRpm / 60.0f * (float)M_PI * kWheelD;
  uint8_t held = 0;
  for (int i = 0; i < kWheels6; ++i) {
    const float a = kWheel[i].servo < 0 ? 0.0f : steer[kWheel[i].servo];
    const float p = v * cosf(a) + w * (kWheel[i].x * sinf(a) - kWheel[i].y * cosf(a));
    const float allowed = fabsf(p) * (1.0f + kTractionMargin) + min_mps;
    if (target[i] * s[i] > 0.0f && fabsf(s[i]) > allowed) {
      target[i] *= allowed / fabsf(s[i]);
      held |= (uint8_t)(1u << i);
    }
  }
  return held;
}

// Inchworm crawl (CP-R10, owner): the rocker knees open and close while one end brakes. Start with the knees up
// (body high, wheelbase short); "stretch": the rear wheels brake and the bogie wheels roll forward while the knees
// go down (the wheelbase grows); "gather": the bogie wheels brake and the rear wheels roll forward while the knees
// go up again. One cycle moves the rover about the wheelbase change (CP-R7: -34.6 to +24.7 mm, 59.3 mm). The
// rolling wheels run at that change over the stroke time. Stops early when two cycles gained under 2 cm.
constexpr float kInchStrideM = 0.0593f;            // Calculated (CP-R7 knee_lift: wheelbase -34.6 / +24.7 mm)
constexpr float kKneeStrokeS = 6.25f;              // Supplier-published (L16: 50 mm at 8 mm/s)
constexpr float kInchRollMps = kInchStrideM / kKneeStrokeS;
constexpr uint16_t kKneeNear = 50;                 // Design: a knee move is done within 5 % of the stroke
constexpr float kInchPhaseTimeoutS = 1.5f * kKneeStrokeS;   // Design
constexpr float kInchMinGainM = 0.02f;             // Design: two cycles must gain 2 cm

class Inchworm {
 public:
  enum class Result : uint8_t { kRunning, kDone, kNoProgress, kFault };
  enum class Phase : uint8_t { kIdle, kUp, kStretch, kGather };

  void start(int cycles) {
    cycles_ = cycles;
    done_ = 0;
    phase_ = Phase::kUp;
    t_ = 0.0f;
  }
  void stop() { phase_ = Phase::kIdle; }
  bool active() const { return phase_ != Phase::kIdle; }
  int cycles_done() const { return done_; }
  Phase phase() const { return phase_; }

  // knee_pm: the knees' position (Status); knee_fault: the board stopped them; gained_m: how far the rover has come
  // along the crawl's heading since start(). Writes six wheel speeds (drive-link order) and the knee target.
  Result step(uint16_t knee_pm, bool knee_fault, float gained_m, float dt, float wheel[kWheels6], uint16_t* knee) {
    for (int i = 0; i < kWheels6; ++i) wheel[i] = 0.0f;
    *knee = link::kKneeDrive;
    if (phase_ == Phase::kIdle) return Result::kDone;
    if (knee_fault) return finish(Result::kFault);
    t_ += dt;
    if (t_ > kInchPhaseTimeoutS) return finish(Result::kFault);
    switch (phase_) {
      case Phase::kUp:
        *knee = 1000;
        if (knee_pm + kKneeNear >= 1000) next(Phase::kStretch);
        break;
      case Phase::kStretch:                         // rear wheels (0, 3) brake, the bogie wheels roll forward
        *knee = 0;
        for (int i : {1, 2, 4, 5}) wheel[i] = kInchRollMps;
        if (knee_pm <= kKneeNear) next(Phase::kGather);
        break;
      case Phase::kGather:                          // the bogie wheels brake, the rear wheels roll forward
        *knee = 1000;
        for (int i : {0, 3}) wheel[i] = kInchRollMps;
        if (knee_pm + kKneeNear >= 1000) {
          ++done_;
          if (done_ == 2) {
            if (gained_m < kInchMinGainM) return finish(Result::kNoProgress);
          }
          if (done_ >= cycles_) return finish(Result::kDone);
          next(Phase::kStretch);
        }
        break;
      case Phase::kIdle:
        break;
    }
    return Result::kRunning;
  }

 private:
  void next(Phase p) {
    phase_ = p;
    t_ = 0.0f;
  }
  Result finish(Result r) {
    phase_ = Phase::kIdle;
    return r;
  }
  Phase phase_ = Phase::kIdle;
  int cycles_ = 0, done_ = 0;
  float t_ = 0.0f;
};

// The motor pack is 3S on the six-wheel chassis; the brain's battery monitor has the kit's 2S thresholds (6.8 V
// warning, 6.4 V cut-off: 3.4 / 3.2 V a cell). Judge the 3S pack per cell: its volts x 2/3.
constexpr int kPackCells = 3;                     // Design (D-027): 3S2P motor pack
inline float pack_as_2s(float pack_v) { return pack_v * 2.0f / kPackCells; }

// Six-wheel self-test (wheels in the air): each wheel in turn runs forward, then backward, at kTestRpm on the drive
// board's own speed loop; its measured speed must have the right sign and size while the other five stay still.
// PLC view: a commissioning sequence that jogs each axis and checks its feedback, one axis at a time.
constexpr float kTestRpm = 40.0f;                 // Design: a slow wheel speed every motor reaches easily
constexpr float kTestTol = 0.3f;                  // Design: the measured speed within 30 % of it
constexpr float kTestStillRpm = 5.0f;             // Design: the other wheels count as still under this
constexpr float kTestSettleS = 0.6f, kTestMeasureS = 1.0f, kTestRestS = 0.3f;   // Design

inline const char* wheel6_name(int i) {
  static const char* const k[kWheels6] = {"rear-left", "middle-left", "front-left", "rear-right", "middle-right",
                                          "front-right"};
  return i >= 0 && i < kWheels6 ? k[i] : "?";
}

class WheelTest {
 public:
  enum class Hint : uint8_t { kPass, kNoCounts, kReversed, kOtherWheel, kTooSlow, kTooFast };
  struct Result {
    int wheel = 0, dir = 1;
    float rpm = 0.0f;
    Hint hint = Hint::kPass;
  };
  static constexpr int kSteps = kWheels6 * 2;

  void start() {
    step_ = 0;
    t_ = 0.0f;
    n_ = 0;
    running_ = true;
    count_ = 0;
  }
  void abort() { running_ = false; }
  bool running() const { return running_; }
  int count() const { return count_; }
  const Result& result(int i) const { return res_[i]; }
  int failures() const {
    int f = 0;
    for (int i = 0; i < count_; ++i) f += res_[i].hint != Hint::kPass;
    return f;
  }

  // rpm_x10: the drive board's measured speeds; writes the wheel speed targets (m/s). Returns true while running.
  bool step(const int16_t rpm_x10[kWheels6], float dt, float target_mps[kWheels6]) {
    for (int i = 0; i < kWheels6; ++i) target_mps[i] = 0.0f;
    if (!running_) return false;
    const int w = step_ / 2, dir = step_ % 2 ? -1 : 1;
    t_ += dt;
    if (t_ < kTestSettleS + kTestMeasureS) {
      target_mps[w] = dir * kTestRpm / 60.0f * (float)M_PI * kWheelD;
      if (t_ >= kTestSettleS) {                      // average the measured speeds over the window
        for (int i = 0; i < kWheels6; ++i) sum_[i] += rpm_x10[i] / 10.0f;
        ++n_;
      }
      return true;
    }
    if (n_ > 0) {                                    // judge once, at the end of the window
      Result r;
      r.wheel = w;
      r.dir = dir;
      float other = 0.0f;
      for (int i = 0; i < kWheels6; ++i) {
        const float m = sum_[i] / n_;
        if (i == w) r.rpm = m;
        else other = fmaxf(other, fabsf(m));
        sum_[i] = 0.0f;
      }
      n_ = 0;
      const float own = fabsf(r.rpm);
      if (own < kTestStillRpm) r.hint = other >= kTestStillRpm ? Hint::kOtherWheel : Hint::kNoCounts;
      else if (other >= kTestStillRpm) r.hint = Hint::kOtherWheel;
      else if (r.rpm * dir < 0.0f) r.hint = Hint::kReversed;
      else if (own < kTestRpm * (1.0f - kTestTol)) r.hint = Hint::kTooSlow;
      else if (own > kTestRpm * (1.0f + kTestTol)) r.hint = Hint::kTooFast;
      res_[count_++] = r;
    }
    if (t_ >= kTestSettleS + kTestMeasureS + kTestRestS) {
      t_ = 0.0f;
      if (++step_ >= kSteps) running_ = false;
    }
    return running_;
  }

 private:
  Result res_[kSteps];
  float sum_[kWheels6] = {};
  float t_ = 0.0f;
  int step_ = 0, n_ = 0, count_ = 0;
  bool running_ = false;
};

inline const char* wheel_test_hint(WheelTest::Hint h) {
  switch (h) {
    case WheelTest::Hint::kPass: return "";
    case WheelTest::Hint::kNoCounts: return "No encoder counts: check its plug (J10-J15) and its 5 V";
    case WheelTest::Hint::kReversed: return "Turns the wrong way: swap the two motor wires at its driver, or the "
                                            "encoder's A and B";
    case WheelTest::Hint::kOtherWheel: return "Another wheel moved: a motor or encoder cable is in the wrong plug";
    case WheelTest::Hint::kTooSlow: return "Too slow: a stiff wheel, a rubbing hub, or the 3 A limit";
    case WheelTest::Hint::kTooFast: return "Too fast: the counts per turn setting is wrong for this gearbox";
  }
  return "";
}

// azero: the raw AS5600 reading that makes the angle read now 0 (the board reports the angle from the old zero).
inline uint16_t zero_here(uint16_t old_zero, int16_t angle_cdeg, bool reversed = false) {   // CP-V8c: G4 sign
  const int32_t raw = (int32_t)old_zero + (int32_t)lroundf((reversed ? -angle_cdeg : angle_cdeg) * 4096.0f / 36000.0f);
  return (uint16_t)(((raw % 4096) + 4096) % 4096);
}

// kpot (CP-V2c, D-041): the pot reading at a knee's present place, from the permille the drive board reports between
// the ends it has now (the whole ADC range until calibrated). Taken with the knee stopped at an end, it is that end.
inline uint16_t pot_raw_here(uint16_t lo, uint16_t hi, uint16_t pm) {
  return (uint16_t)lroundf(lo + pm * ((float)hi - (float)lo) / 1000.0f);
}
constexpr int kPotMinSpanRaw = 1000;                // Design: ends closer than a quarter of the ADC range = not found
// Both ends taken (a real end never reads exactly 0 or 4095: the board faults within 1 % of a rail), far enough
// apart and the right way round (the reading rises as the knee extends).
inline bool pot_calibrated(uint16_t lo, uint16_t hi) {
  return lo != 0 && hi != 4095 && (int)hi - (int)lo >= kPotMinSpanRaw;
}

inline int16_t mps_to_rpm_x10(float mps) {
  return (int16_t)lroundf(mps * 60.0f / ((float)M_PI * kWheelD) * 10.0f);
}
inline float rpm_x10_to_mps(int16_t r) { return r / 10.0f / 60.0f * (float)M_PI * kWheelD; }
inline int16_t rad_to_cdeg(float a) { return (int16_t)lroundf(a * 18000.0f / (float)M_PI); }

// The brain's side of the drive board link: builds the Drive frame from the virtual skid robot's left / right wheel
// speeds and reads the Status back into the twist and the virtual wheels. One per robot; call step() every scan.
class Rover2 {
 public:
  struct Out {
    link::Drive drive;
    float v = 0, w = 0;                           // the twist sent (after the clamp and the alignment pause)
    bool clamped = false, spin = false;
    bool steer_limited = false;                   // CP-V8b: the setup changed the turn (spin to arc, or dropped)
    uint8_t traction = 0;                         // wheels held back this scan (bit per wheel, drive-link order)
  };
  // left / right: the virtual skid robot's wheel surface speeds (m/s); brake: all wheels to 0 at once.
  // steer: the surface setup's steering rule (CP-V8b).
  Out step(float left, float right, bool brake, uint16_t knee_pm, bool traction_on, float dt,
           Steering steer = Steering::kSpin, Turn asked = Turn::kFromSpeeds) {
    Out o;
    float v = 0.5f * (left + right), w = (right - left) / (kTrackM * kSkidTrackFactor);
    if (asked == Turn::kSpin) v = 0.0f;           // the loops' leftover forward speed is not a command
    if (steer == Steering::kStraight && fabsf(w) >= 1e-4f) {
      w = 0.0f;
      o.steer_limited = true;
    } else if (steer == Steering::kArcs && fabsf(v) < kSpinBelowMps && fabsf(w) >= 1e-4f) {
      // no spin: the tightest arc forward, no faster than the faster virtual wheel was asked to go
      const float arc_v = fminf(fabsf(w) * min_radius(), fmaxf(fabsf(left), fabsf(right)));
      w = copysignf(arc_v / min_radius(), w);
      v = arc_v;
      o.steer_limited = true;
    }
    const Cmd c = kinematics(v, w);
    const float f = steer_.step(c, dt);
    o.clamped = c.clamped;
    o.spin = c.spin;
    float tgt[kWheels6];
    for (int i = 0; i < kWheels6; ++i) tgt[i] = brake ? 0.0f : c.wheel_mps[i] * f;
    if (traction_on && !brake && have_status_) o.traction = traction(meas_, steer_now(), tgt);
    for (int i = 0; i < kWheels6; ++i) o.drive.wheel_rpm_x10[i] = mps_to_rpm_x10(tgt[i]);
    for (int s = 0; s < kServos; ++s) o.drive.steer_cdeg[s] = rad_to_cdeg(steer_.target(s));
    o.drive.knee_target_pm[0] = o.drive.knee_target_pm[1] = knee_pm;
    o.drive.flags = brake ? link::kFlagBrake : 0;
    o.drive.seq = ++seq_;
    o.v = c.idle ? 0.0f : v * f;
    o.w = c.idle ? 0.0f : (c.clamped ? copysignf(fabsf(v) / min_radius(), w) : w) * f;
    return o;
  }

  // Explicit wheel speeds with the corners straight (the inchworm).
  Out step_wheels(const float wheel_mps[kWheels6], uint16_t knee_pm, float dt) {
    Out o;
    Cmd straight;
    straight.idle = false;                          // corners to 0
    const float f = steer_.step(straight, dt);
    for (int i = 0; i < kWheels6; ++i) o.drive.wheel_rpm_x10[i] = mps_to_rpm_x10(wheel_mps[i] * f);
    for (int s = 0; s < kServos; ++s) o.drive.steer_cdeg[s] = 0;
    o.drive.knee_target_pm[0] = o.drive.knee_target_pm[1] = knee_pm;
    o.drive.seq = ++seq_;
    return o;
  }

  // A Status frame arrived.
  void status(const link::Status& s, uint32_t now_ms) {
    st_ = s;
    have_status_ = true;
    last_ms_ = now_ms;
    for (int i = 0; i < kWheels6; ++i) meas_[i] = rpm_x10_to_mps(s.wheel_rpm_x10[i]);
    float v = 0, w = 0;
    if (measured_twist(meas_, steer_now(), 0x3F, &v, &w)) {
      v_ = v;
      w_ = w;
    }
  }
  bool link_ok(uint32_t now_ms) const { return have_status_ && now_ms - last_ms_ <= kLinkLostMs; }
  bool seen() const { return have_status_; }
  const link::Status& last() const { return st_; }
  float v() const { return v_; }                  // measured twist
  float w() const { return w_; }
  // The virtual skid robot's measured left / right wheel speeds (m/s) for the rest of the brain.
  void virtual_wheels(float* left, float* right) const {
    const float half = 0.5f * w_ * kTrackM * kSkidTrackFactor;
    *left = v_ - half;
    *right = v_ + half;
  }
  float corner_deg(int s) const { return steer_.angle(s) * 180.0f / (float)M_PI; }
  void reset() {
    steer_.reset();
    v_ = w_ = 0.0f;
  }

 private:
  const float* steer_now() const {
    for (int s = 0; s < kServos; ++s) now_[s] = steer_.angle(s);
    return now_;
  }
  SteerTracker steer_;
  link::Status st_;
  float meas_[kWheels6] = {};
  mutable float now_[kServos] = {};
  float v_ = 0.0f, w_ = 0.0f;
  bool have_status_ = false;
  uint32_t last_ms_ = 0;
  uint8_t seq_ = 0;
};

}  // namespace r2
}  // namespace rover

// Chassis setting, tilt guard and wheel-slip detector (CP-O3, D-026), host-testable.
//
// Chassis: the off-road pack changes the wheels (65 -> 100 mm) and the gearbox (JGA25-370 1:34, 170 rpm -> 1:78,
// 77 rpm at 6 V, sim/offroad_check.py). Wheel size, speed per volt and counts per wheel turn come from the active
// chassis, set with the console's `chassis std|offroad|sixwheel` (sixwheel = rover 2A; customer text never says rover) in service mode and saved; everything that turns rpm into
// m/s (speed loop, odometry, moves, telemetry) reads it here.
// Tilt: the IMU's accelerometer. The gravity direction at rest after start-up is "level"; the tilt is the angle
// from it, so the IMU may sit in any orientation. Warning at kTiltWarnDeg, stop at kTiltStopDeg (offroad_check.py:
// the off-road robot tips at 45.5 deg at the earliest; 30 keeps 15.5 deg for bumps).
// Slip: on loose ground a wheel spins faster than the ground moves. Two cross-checks, both warnings only:
// a wheel against its partner on the same side (they are driven together), and the encoders' turn rate against the
// gyro's (FYP Pro). PLC view: a discrepancy alarm between two measurements of the same thing.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_config.h"

namespace rover {

enum class ChassisType : uint8_t { kStandard, kOffroad, kRover2, kCrawler };

struct Chassis {
  ChassisType type;
  const char* name;
  float wheel_d_m;
  float motor_rpm_6v;     // no-load at 6 V
  float gear_ratio;       // counts per wheel turn = pulses x 4 edges x ratio
  float pulses = 11.0f;   // encoder pulses per motor turn (the kit motor 11; CP-B3: N20 encoders 7)
};

inline const Chassis& chassis_spec(ChassisType t) {
  static const Chassis kStd = {ChassisType::kStandard, "std", kWheelDiameterM, kMotorRpmAt6V, 34.0f};
  static const Chassis kOff = {ChassisType::kOffroad, "offroad", kOffroadWheelDiameterM, kOffroadMotorRpmAt6V,
                               kOffroadGearRatio};
  // CP-R9 (D-027): rover 2A behind the drive board. Its "volts" are the virtual skid robot's: 12.5 rpm per volt
  // (Pololu 37D 70:1, 150 rpm at 12 V, Supplier-published) so 7.2 x 0.85 gives 76 rpm, 0.52 m/s on 130 mm wheels.
  static const Chassis kR2 = {ChassisType::kRover2, "sixwheel", 0.130f, 75.0f, 70.0f};
  // CP-B3 (D-032): crawler 2B, four 60 mm wheels on N20 6 V 150:1 gearmotors (about 100 rpm, 7-pulse encoders:
  // Assumption, typical listings; `cal` measures the counts).
  static const Chassis kCr = {ChassisType::kCrawler, "crawler", 0.060f, 100.0f, 150.0f, 7.0f};
  if (t == ChassisType::kCrawler) return kCr;
  return t == ChassisType::kOffroad ? kOff : (t == ChassisType::kRover2 ? kR2 : kStd);
}

namespace detail {
inline const Chassis*& active_chassis() {
  static const Chassis* c = &chassis_spec(ChassisType::kStandard);
  return c;
}
}  // namespace detail

inline const Chassis& chassis() { return *detail::active_chassis(); }
inline void set_chassis(ChassisType t) { detail::active_chassis() = &chassis_spec(t); }
inline bool parse_chassis(const char* s, ChassisType* t) {
  const ChassisType all[] = {ChassisType::kStandard, ChassisType::kOffroad, ChassisType::kRover2,
                             ChassisType::kCrawler};
  for (ChassisType c : all) {
    const char* n = chassis_spec(c).name;
    int i = 0;
    while (n[i] && s[i] == n[i]) ++i;
    if (!n[i] && !s[i]) {
      *t = c;
      return true;
    }
  }
  return false;
}

inline float wheel_d_m() { return chassis().wheel_d_m; }
inline bool is_rover2() { return chassis().type == ChassisType::kRover2; }
inline bool is_crawler() { return chassis().type == ChassisType::kCrawler; }
inline float rpm_per_volt() { return chassis().motor_rpm_6v / 6.0f; }
inline float max_wheel_rpm() { return rpm_per_volt() * kMotorMaxVolts * kFloorSpeedFactor; }
inline float default_counts_per_rev() { return chassis().pulses * 4.0f * chassis().gear_ratio; }
// The self-test's rpm window scales with the motor: unchanged for the standard chassis.
inline float test_rpm_scale() { return rpm_per_volt() / kRpmPerVolt; }

// ---------------------------------------------------------------- tilt guard
class TiltGuard {
 public:
  enum class State : uint8_t { kUnknown, kOk, kWarn, kStop };

  // Called while the robot stands still after start-up: averages the gravity direction ("level").
  void learn_level(float ax, float ay, float az) {
    const float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 0.5f) return;                       // no reading
    ref_[0] += ax / n;
    ref_[1] += ay / n;
    ref_[2] += az / n;
    ++samples_;
  }
  bool level_known() const { return samples_ >= kTiltLevelSamples; }
  // CP-V8c (G5): a level saved on a flat floor (`level`), used from power-up instead of the start-up guess.
  void set_level(const float ref[3]) {
    for (int i = 0; i < 3; ++i) ref_[i] = ref[i];
    samples_ = kTiltLevelSamples;
  }

  // Each scan with a fresh accelerometer reading (any unit). Returns the state after this reading.
  State update(float ax, float ay, float az, float dt_s) {
    if (!level_known()) return state_ = State::kUnknown;
    const float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 0.5f) return state_;
    const float rn = sqrtf(ref_[0] * ref_[0] + ref_[1] * ref_[1] + ref_[2] * ref_[2]);
    nose_up_ = ax / n - ref_[0] / rn;            // CP-V11c: + = the nose is higher than level (x forward)
    // The low-pass is on the reading, not on the angle: an angle is never negative, so shocks from opposite sides
    // would add up to a tilt that is not there (E6_GAPS A8).
    const float in[3] = {ax, ay, az};
    const float k = have_ ? dt_s / (kTiltFilterS + dt_s) : 1.0f;
    for (int i = 0; i < 3; ++i) g_[i] += k * (in[i] - g_[i]);
    have_ = true;
    const float gn = sqrtf(g_[0] * g_[0] + g_[1] * g_[1] + g_[2] * g_[2]);
    if (gn < 0.5f) return state_;
    float c = (g_[0] * ref_[0] + g_[1] * ref_[1] + g_[2] * ref_[2]) / (gn * rn);
    c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
    deg_ = acosf(c) * 180.0f / (float)M_PI;
    if (deg_ >= kTiltStopDeg) state_ = State::kStop;
    else if (deg_ >= kTiltWarnDeg) state_ = State::kWarn;
    else if (deg_ < kTiltWarnDeg - kTiltHysteresisDeg) state_ = State::kOk;
    else if (state_ == State::kUnknown || state_ == State::kStop) state_ = State::kWarn;
    return state_;
  }
  float angle_deg() const { return deg_; }
  // CP-V11c: how much of the tilt is pitch, nose up positive (about sin of the pitch from level), unfiltered.
  float nose_up() const { return nose_up_; }
  State state() const { return state_; }

 private:
  float ref_[3] = {};
  float g_[3] = {};
  int samples_ = 0;
  float deg_ = 0.0f;
  float nose_up_ = 0.0f;
  bool have_ = false;
  State state_ = State::kUnknown;
};

// ---------------------------------------------------------------- keep moving (CP-T1)
// Traction control: each wheel has its own motor and speed loop, so a wheel that lost its grip (or is in the air)
// spins up without taking drive from the others; left alone it digs in and wastes the motor pack. Each scan, a wheel
// running faster than its same-side partner (driven the same way) by more than the margin has its voltage scaled
// down to the partner's speed plus the margin. Returns a bit mask of the wheels it held back. Not for the forklift's
// steered bogie (its rear wheels run off the front ones' speed on purpose).
inline uint8_t traction_limit(const float rpm[kWheels], float volts[kWheels]) {
  uint8_t held = 0;
  const int pairs[2][2] = {{kFL, kRL}, {kFR, kRR}};
  for (const auto& p : pairs) {
    for (int k = 0; k < 2; ++k) {
      const int w = p[k], o = p[1 - k];
      if (volts[w] * rpm[w] <= 0.0f || rpm[w] * rpm[o] < 0.0f) continue;        // not driven forward, or opposite
      const float fast = fabsf(rpm[w]), slow = fabsf(rpm[o]);
      const float allowed = slow * (1.0f + kTractionMargin) + kTractionMinRpm;
      if (fast > allowed) {
        volts[w] *= allowed / fast;
        held |= (uint8_t)(1u << w);
      }
    }
  }
  return held;
}

// Tipped over (FYP Pro IMU): above kTippedDeg the robot lies on its side or roof; it stays "tipped" until it has been
// under kUprightDeg for kUprightHoldS. PLC view: a latched alarm with a reset condition.
class TipLock {
 public:
  // angle_deg: tilt from level; valid: the tilt is known (IMU, levelled). Returns true while tipped.
  bool update(float angle_deg, bool valid, float dt_s) {
    if (!valid) return tipped_;
    if (angle_deg >= kTippedDeg) {
      tipped_ = true;
      upright_s_ = 0.0f;
    } else if (tipped_) {
      upright_s_ = angle_deg < kUprightDeg ? upright_s_ + dt_s : 0.0f;
      if (upright_s_ >= kUprightHoldS) tipped_ = false;
    }
    return tipped_;
  }
  bool tipped() const { return tipped_; }

 private:
  bool tipped_ = false;
  float upright_s_ = 0.0f;
};

inline const char* tilt_state_name(TiltGuard::State s) {
  switch (s) {
    case TiltGuard::State::kOk: return "ok";
    case TiltGuard::State::kWarn: return "warning";
    case TiltGuard::State::kStop: return "stop";
    default: return "unknown";
  }
}

// ---------------------------------------------------------------- slip detector
class SlipDetector {
 public:
  // rpm: measured wheel speeds (kFL, kRL, kFR, kRR, forward positive); gyro: yaw rate rad/s (+ = left), used when
  // gyro_ok. Returns a bit mask: bit w = wheel w spins against its partner, bit 4 = the turn does not match the gyro.
  uint8_t update(const float rpm[kWheels], float gyro, bool gyro_ok, float dt_s) {
    uint8_t now = 0;
    const int pairs[2][2] = {{kFL, kRL}, {kFR, kRR}};
    for (const auto& p : pairs) {
      const float a = rpm[p[0]], b = rpm[p[1]];
      const float diff = fabsf(a - b);
      if (diff > kSlipMinRpm && diff > kSlipPairFraction * fmaxf(fabsf(a), fabsf(b)))
        now |= (uint8_t)(1u << (fabsf(a) > fabsf(b) ? p[0] : p[1]));   // the faster one spins
    }
    if (gyro_ok) {
      const float k = (float)M_PI * wheel_d_m() / 60.0f;              // rpm -> m/s
      const float vl = 0.5f * (rpm[kFL] + rpm[kRL]) * k, vr = 0.5f * (rpm[kFR] + rpm[kRR]) * k;
      const float w_enc = (vr - vl) / (kTrackM * kSkidTrackFactor);
      if (fabsf(w_enc - gyro) > fmaxf(kSlipYawMinRadS, kSlipYawFraction * fabsf(w_enc))) now |= kYawBit;
    }
    // a slip must last kSlipHoldS before it is reported, and clear for as long before it goes
    if (now) {
      clear_s_ = 0.0f;
      seen_s_ += dt_s;
      pending_ |= now;
      if (seen_s_ >= kSlipHoldS) mask_ = pending_;
    } else {
      seen_s_ = 0.0f;
      pending_ = 0;
      clear_s_ += dt_s;
      if (clear_s_ >= kSlipHoldS) mask_ = 0;
    }
    return mask_;
  }
  uint8_t mask() const { return mask_; }
  static constexpr uint8_t kYawBit = 1u << 4;

 private:
  float seen_s_ = 0.0f, clear_s_ = 0.0f;
  uint8_t pending_ = 0, mask_ = 0;
};

}  // namespace rover

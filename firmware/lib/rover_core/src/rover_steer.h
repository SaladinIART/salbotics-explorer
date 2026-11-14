// Forklift steering bogie (D-024, CP-S4): kinematics, coordinated bogie turning and the PCA9685 servo board,
// host-testable (no Arduino calls).
//
// The forklift pack moves both rear motors and wheels onto a bogie that a servo turns +/-90 deg about a kingpin
// behind the body (cad/rover/build_steering.py). The front wheels do not steer, so the robot turns about a point on
// the front axle line, like a forklift: the turn centre is v / w to the left of the front axle's centre.
// Frame: x forward, y left, angles + = left (counter-clockwise from above). Bogie angle 0 = straight.
//
// PLC view: SteerController is one function block per scan. Inputs: the wanted body speed v (m/s, the front axle
// centre's forward speed) and turn rate w (rad/s). Outputs: 4 wheel speed setpoints (to the per-wheel PID loops) and
// the servo angle. The servo moves at a limited rate; while the bogie is far from its angle, the body waits and the
// 2 rear motors roll the bogie round (each runs at +/- the bogie's turn rate x half its track), so the servo only
// holds the angle (CP-S3: 0.65 kg.cm instead of 9.57 kg.cm dragging the tyres).
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_odom.h"
#include "rover_speed.h"

namespace rover {

// Bogie angle that the body twist (v, w) needs. Returns false when both are zero: the bogie stays where it is.
// The kingpin moves at (v, -L w) in the body frame; the bogie wheels must roll along it (forwards when v >= 0,
// backwards when v < 0). v = 0 and w != 0 gives +-90 deg: the robot pivots about its front axle's centre.
inline bool steer_angle_for(float v, float w, float* theta) {
  if (fabsf(v) < 1e-4f && fabsf(w) < 1e-4f) return false;
  const float lat = -kSteerWheelbaseM * w;
  *theta = v >= 0.0f ? atan2f(lat, v) : atan2f(-lat, -v);
  return true;
}

// Wheel surface speeds (m/s, order kFL, kRL, kFR, kRR) for body twist (v, w) with the bogie at theta, turning at
// theta_rate (rad/s, relative to the body). Front wheels: a fixed axle. Rear wheels: the kingpin's speed along the
// bogie's heading, plus or minus the bogie's own turn rate (body + steering) x half the bogie track.
inline void steer_wheels(float v, float w, float theta, float theta_rate, float out[kWheels]) {
  const float hf = 0.5f * kTrackM, hb = 0.5f * kBogieTrackM;
  out[kFL] = v - w * hf;
  out[kFR] = v + w * hf;
  const float along = v * cosf(theta) - kSteerWheelbaseM * w * sinf(theta);
  const float spin = w + theta_rate;
  out[kRL] = along - spin * hb;
  out[kRR] = along + spin * hb;
}

class SteerController {
 public:
  // theta: where the bogie is now (0 at start-up: the servo centres it, see FORKLIFT.md).
  void reset(float theta = 0.0f) {
    theta_ = target_ = theta;
    rate_ = 0.0f;
    scale_ = 1.0f;
  }
  // Safe stop: keep the bogie exactly where it is (a stop must not swing it while the wheels are braked).
  void hold() {
    target_ = theta_;
    rate_ = 0.0f;
  }

  // v, w: wanted body twist. Writes the 4 wheel speed setpoints (m/s). Call once per scan.
  void step(float v, float w, float dt_s, float wheels[kWheels]) {
    float t;
    const float lim = rad(kSteerMaxDeg);
    if (steer_angle_for(v, w, &t)) target_ = clampf(t, -lim, lim);
    const float before = theta_;
    const float max_step = rad(kSteerRateDegS) * dt_s;
    theta_ += clampf(target_ - theta_, -max_step, max_step);
    rate_ = dt_s > 0.0f ? (theta_ - before) / dt_s : 0.0f;
    // The body waits while the bogie is far off its angle and speeds up as it lines up.
    const float k = clampf(1.0f - fabsf(target_ - theta_) / rad(kSteerAlignDeg), 0.0f, 1.0f);
    float body[kWheels];
    steer_wheels(v * k, w * k, theta_, 0.0f, body);
    // Keep every wheel under the top speed: scale the body motion, never the bogie's own roll.
    const float roll = fabsf(rate_) * 0.5f * kBogieTrackM;
    float m = 0.0f;
    for (int i = 0; i < kWheels; ++i) m = fmaxf(m, fabsf(body[i]));
    const float top = max_wheel_mps();
    scale_ = (m > 1e-6f && m + roll > top) ? fmaxf(0.0f, (top - roll) / m) : 1.0f;
    steer_wheels(v * k * scale_, w * k * scale_, theta_, rate_, wheels);
    body_k_ = k * scale_;
  }
  float angle() const { return theta_; }          // servo angle now (rad)
  float target() const { return target_; }        // where the bogie is going (rad)
  float rate() const { return rate_; }            // rad/s
  float body_fraction() const { return body_k_; } // 0 = waiting for the bogie, 1 = full wanted motion

 private:
  float theta_ = 0.0f, target_ = 0.0f, rate_ = 0.0f, scale_ = 1.0f, body_k_ = 1.0f;
};

// Bogie angle -> servo pulse (us). Clamped to +-kSteerMaxDeg. centre / sign: the bench trim (`strim`, CP-S7).
inline float servo_us(float theta_rad, float centre_us = kServoCentreUs, float sign = kSteerServoSign) {
  const float d = clampf(deg(theta_rad), -kSteerMaxDeg, kSteerMaxDeg);
  return centre_us + sign * d * kServoUsPerDeg;
}

// PCA9685 16-channel PWM board (forklift pack, on carrier I2C plug J14). Register map and the prescaler formula
// are Supplier-published (NXP PCA9685 datasheet: 25 MHz oscillator, prescale = round(25 MHz / (4096 x rate)) - 1).
namespace pca9685 {
constexpr uint8_t kMode1 = 0x00, kMode2 = 0x01, kLed0OnL = 0x06, kPrescale = 0xFE;
constexpr uint8_t kSleep = 0x10, kAutoIncrement = 0x20, kRestart = 0x80, kTotemPole = 0x04;
struct RegWrite {
  uint8_t reg;
  uint8_t val;
};
inline uint8_t prescale(float hz) { return (uint8_t)(lroundf(25000000.0f / (4096.0f * hz)) - 1); }
inline uint16_t us_to_counts(float us, float hz) { return (uint16_t)lroundf(us * hz * 4096.0f / 1e6f); }
// Start-up: the prescaler can only be written while asleep. After the wake write, wait at least 0.5 ms (the
// oscillator starts) before the restart write.
constexpr int kInitWrites = 5;
inline const RegWrite* init_plan(float hz) {
  static RegWrite plan[kInitWrites];
  plan[0] = {kMode1, kSleep};
  plan[1] = {kPrescale, prescale(hz)};
  plan[2] = {kMode2, kTotemPole};
  plan[3] = {kMode1, kAutoIncrement};
  plan[4] = {kMode1, (uint8_t)(kRestart | kAutoIncrement)};
  return plan;
}
// One channel: on at count 0, off at `off` (0..4095). Writes 4 bytes from LEDn_ON_L (auto-increment).
inline uint8_t channel_reg(uint8_t ch) { return (uint8_t)(kLed0OnL + 4 * ch); }
inline void channel_bytes(uint16_t off, uint8_t bytes[4]) {
  if (off > 4095) off = 4095;
  bytes[0] = 0;
  bytes[1] = 0;
  bytes[2] = (uint8_t)(off & 0xFF);
  bytes[3] = (uint8_t)((off >> 8) & 0x0F);
}
}  // namespace pca9685

// Planner wheel speeds (left, right, made for skid steering) -> the body twist they mean.
inline void wheels_to_twist(float left, float right, float* v, float* w) {
  *v = 0.5f * (left + right);
  *w = (right - left) / (kTrackM * kSkidTrackFactor);
}

}  // namespace rover

// Rover CP-P6: odometry (x, y, heading) from the 4 encoders and the IMU's gyro, host-testable.
// Frame: x forward, y left, heading counter-clockwise from the start direction (radians), like the CAD.
// Why fuse: skid steering scrubs the wheels sideways in a turn, so the encoders over-count the turn by a factor
// that changes with the floor (kSkidTrackFactor is only a guess). The gyro measures the turn directly but drifts
// slowly. Heading = 98 % gyro + 2 % encoders; the gyro's drift (bias) is re-learnt whenever the robot stands still.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_chassis.h"
#include "rover_config.h"

namespace rover {

struct Pose {
  float x = 0.0f;   // m
  float y = 0.0f;   // m
  float th = 0.0f;  // rad, unwrapped (360 deg = 2 pi; it keeps counting)
};

inline float wrap_pi(float a) {
  while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
  while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
  return a;
}
inline float deg(float rad) { return rad * 180.0f / (float)M_PI; }
inline float rad(float deg_) { return deg_ * (float)M_PI / 180.0f; }

// Learns the gyro's zero-rate offset while the wheels are still. PLC view: an averaging block that is only
// enabled while a "standstill" permissive is true.
class GyroBias {
 public:
  // rate: raw gyro yaw rate (rad/s); still: wheels not turning. Returns the rate with the bias removed.
  float update(float rate, bool still, float dt_s) {
    if (still && fabsf(rate - bias_) < 0.05f) {         // 0.05 rad/s = 3 deg/s: a bump is not a bias
      still_s_ += dt_s;
      if (still_s_ > 0.5f) bias_ += 0.02f * (rate - bias_);   // slow average after half a second of rest
    } else {
      still_s_ = 0.0f;
    }
    return rate - bias_;
  }
  float bias() const { return bias_; }
  void set(float b) { bias_ = b; }

 private:
  float bias_ = 0.0f;
  float still_s_ = 0.0f;
};

class Odometry {
 public:
  // Forklift steering bogie (D-024): the front axle does not skid any more, so the turn comes from the 2 front
  // wheels over the true track, and the body centre (kFrontAxleXM behind the front axle) also slides sideways
  // when the robot turns about its front axle.
  void set_steered(bool on) { steered_ = on; }
  bool steered() const { return steered_; }
  void reset(const Pose& p = Pose()) {
    pose_ = p;
    have_prev_ = false;
  }
  // counts: encoder totals per wheel (kFL, kRL, kFR, kRR, already sign-corrected so forward is positive).
  // gyro: bias-corrected yaw rate (rad/s), used when gyro_ok. Call once per scan.
  void update(const int32_t counts[kWheels], float counts_per_rev, float gyro, bool gyro_ok, float dt_s) {
    if (!have_prev_) {
      for (int w = 0; w < kWheels; ++w) prev_[w] = counts[w];
      have_prev_ = true;
      return;
    }
    const float m_per_count = (float)M_PI * wheel_d_m() / counts_per_rev;   // CP-O3: active chassis
    float d[kWheels];
    for (int w = 0; w < kWheels; ++w) {
      d[w] = (float)(counts[w] - prev_[w]) * m_per_count;
      prev_[w] = counts[w];
    }
    const float dl = steered_ ? d[kFL] : 0.5f * (d[kFL] + d[kRL]);
    const float dr = steered_ ? d[kFR] : 0.5f * (d[kFR] + d[kRR]);
    const float ds = 0.5f * (dl + dr);
    const float dth_enc = (dr - dl) / (steered_ ? kTrackM : kTrackM * kSkidTrackFactor);
    const float dth = gyro_ok ? kGyroWeight * gyro * dt_s + (1.0f - kGyroWeight) * dth_enc : dth_enc;
    const float side = steered_ ? -kFrontAxleXM * dth : 0.0f;   // centre's sideways move (front-axle pivot)
    const float mid = pose_.th + 0.5f * dth;
    pose_.x += ds * cosf(mid) - side * sinf(mid);
    pose_.y += ds * sinf(mid) + side * cosf(mid);
    pose_.th += dth;
    last_v_ = dt_s > 0 ? ds / dt_s : 0.0f;
  }
  const Pose& pose() const { return pose_; }
  float speed_mps() const { return last_v_; }   // forward speed over the last scan

 private:
  Pose pose_;
  int32_t prev_[kWheels] = {};
  bool have_prev_ = false;
  bool steered_ = false;
  float last_v_ = 0.0f;
};

// MPU6050 (GY-521) registers: wake it, +-500 deg/s gyro range, 44 Hz low-pass, then read the yaw rate (gyro Z).
namespace mpu6050 {
constexpr uint8_t kWhoAmI = 0x75, kWhoAmIValue = 0x68;
constexpr uint8_t kPwrMgmt1 = 0x6B, kPwrClockPllX = 0x01;   // clock from the X gyro: steadier than the RC clock
constexpr uint8_t kConfig = 0x1A, kDlpf44Hz = 0x03;
constexpr uint8_t kGyroConfig = 0x1B, kGyro500Dps = 0x08;
constexpr uint8_t kGyroZOutH = 0x47;                        // then 0x48 (low byte)
constexpr uint8_t kAccelXOutH = 0x3B;                       // CP-O3: X, Y, Z high/low bytes (default +-2 g)
constexpr float kLsbPerDps = 65.5f;                          // Supplier-published (MPU-6000/6050 datasheet) at 500 dps
inline float raw_to_rad_s(int16_t raw) { return kImuYawSign * (float)raw / kLsbPerDps * (float)M_PI / 180.0f; }
}  // namespace mpu6050

}  // namespace rover

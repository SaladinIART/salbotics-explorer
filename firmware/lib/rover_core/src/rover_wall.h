// Crawler 2B on a steel wall (CP-B3, D-032), host-testable: which way is up, a slide and fall guard, a speed cap
// going down, and the adhesion module's presence.
//
// On a wall gravity lies in the robot's own plane, so the floor robot's tilt guard and tip lock (which would see
// 90 deg and lock everything) give way to these. The IMU's accelerometer at rest reads 1 g pointing away from the
// ground: on a wall facing up the wall, that is +x. So the angle of the reading in the x-y plane is the robot's
// heading against "up the wall" (0 = nose up, +/-180 = nose down). If the magnet lets go, the robot slides or falls:
// the reading along "up" drops below 1 g (it accelerates downward) or the whole reading collapses (free fall): the
// wheels stop and the tether catches it. PLC view: a load-holding brake with a slip monitor on the hoist.
#pragma once
#include <math.h>
#include <stdint.h>

namespace rover {
namespace wall {

constexpr float kLsbPerG = 16384.0f;          // Supplier-published: MPU6050 at +/-2 g
constexpr float kOnWallSin = 0.707f;          // Design: more than 45 deg of gravity in the robot's plane = on a wall
constexpr float kSlideDropG = 0.3f;           // Design: the reading along "up" 0.3 g under its rest value = sliding
constexpr float kSlideHoldS = 0.10f;          // Design: for 0.1 s (bumps are shorter)
constexpr float kFallG = 0.5f;                // Design: under 0.5 g in total = falling
constexpr float kFallHoldS = 0.05f;
constexpr float kClearS = 1.0f;               // Design: normal again for 1 s before moves are allowed
constexpr float kDownSpeedFactor = 0.5f;      // Design: half speed while driving down the wall
constexpr uint8_t kModulePin = 47;            // Design: pack header J18 GPIO 47, the bay's module-present wire

struct Reading {
  bool on_wall = false;
  float climb_deg = 0.0f;                     // heading against up the wall: 0 nose up, 90 nose left, 180 nose down
  float total_g = 0.0f;
  float along_up_g = 0.0f;                    // the reading along "up the wall" (1 g at rest)
};

// ax, ay, az: raw accelerometer counts (x forward, y left, z out of the wall).
inline Reading read(float ax, float ay, float az) {
  Reading r;
  const float gx = ax / kLsbPerG, gy = ay / kLsbPerG, gz = az / kLsbPerG;
  r.total_g = sqrtf(gx * gx + gy * gy + gz * gz);
  const float plane = sqrtf(gx * gx + gy * gy);
  r.on_wall = r.total_g > 0.5f && plane / r.total_g > kOnWallSin;
  r.climb_deg = atan2f(gy, gx) * 180.0f / (float)M_PI;
  r.along_up_g = plane;
  return r;
}

// The speed factor for a move: v > 0 forward, v < 0 backward; half speed whenever it carries the robot downward.
inline float down_cap(const Reading& r, float v) {
  if (!r.on_wall || v == 0.0f) return 1.0f;
  const bool nose_down = fabsf(r.climb_deg) > 90.0f;
  const bool going_down = (v > 0.0f) == nose_down;
  return going_down ? kDownSpeedFactor : 1.0f;
}

// Slide and fall guard: trips (and stays tripped) when the reading along "up" drops 0.3 g for 0.1 s, or the total
// drops under 0.5 g for 0.05 s; clears after 1 s of normal readings.
class SlideGuard {
 public:
  bool update(const Reading& r, float dt) {
    const bool fall = r.total_g < kFallG;
    const bool slide = r.on_wall && r.along_up_g < 1.0f - kSlideDropG;
    fall_s_ = fall ? fall_s_ + dt : 0.0f;
    slide_s_ = slide ? slide_s_ + dt : 0.0f;
    if (fall_s_ >= kFallHoldS || slide_s_ >= kSlideHoldS) {
      tripped_ = true;
      why_ = fall_s_ >= kFallHoldS ? "falling" : "sliding";
      ok_s_ = 0.0f;
    } else if (tripped_) {
      ok_s_ = (fall || slide) ? 0.0f : ok_s_ + dt;
      if (ok_s_ >= kClearS) tripped_ = false;
    }
    return tripped_;
  }
  bool tripped() const { return tripped_; }
  const char* why() const { return why_; }

 private:
  float fall_s_ = 0.0f, slide_s_ = 0.0f, ok_s_ = 0.0f;
  bool tripped_ = false;
  const char* why_ = "";
};

}  // namespace wall
}  // namespace rover

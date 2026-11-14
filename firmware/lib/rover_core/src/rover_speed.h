// Rover CP-P6: per-wheel speed control, host-testable (no Arduino calls).
// PLC view: one PID loop per wheel. Process value = wheel rpm from the encoder, setpoint = wheel rpm from the
// motion planner, output = motor volts (then the 7.2 V cap and the MDD3A PWM, rover_drive.h).
// Feedforward does most of the work (volts = rpm / 28.3 + a start-up kick); the PI part removes what load and
// battery sag leave over.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_drive.h"

namespace rover {

struct SpeedGains {
  float kp = 0.02f;   // volts per rpm of error
  float ki = 0.20f;   // volts per rpm·s
};

inline float mps_to_rpm(float mps) { return mps * 60.0f / ((float)M_PI * wheel_d_m()); }   // CP-O3: active chassis
inline float max_wheel_mps() { return rpm_to_mps(max_wheel_rpm()); }

class WheelSpeedPid {
 public:
  void set_gains(const SpeedGains& g) { g_ = g; }
  const SpeedGains& gains() const { return g_; }
  void reset() {
    integ_ = 0.0f;
    filt_ = 0.0f;
  }

  // target and measured in wheel rpm; returns motor volts (-kMotorMaxVolts..kMotorMaxVolts).
  // A zero target returns 0 V at once (the MDD3A brakes), and clears the integral.
  float step(float target_rpm, float measured_rpm, float dt_s) {
    filt_ += 0.5f * (measured_rpm - filt_);           // light filter: encoder counts per 20 ms are coarse
    if (target_rpm == 0.0f) {
      integ_ = 0.0f;
      return 0.0f;
    }
    const float sgn = target_rpm > 0 ? 1.0f : -1.0f;
    const float ff = target_rpm / rpm_per_volt() + sgn * kStictionVolts;
    const float err = target_rpm - filt_;
    const float u_try = ff + g_.kp * err + g_.ki * (integ_ + err * dt_s);
    // Anti-windup: only integrate while the output is not pinned at the cap (or when the error pulls it back).
    if (fabsf(u_try) < kMotorMaxVolts || err * u_try < 0.0f) integ_ += err * dt_s;
    return clampf(ff + g_.kp * err + g_.ki * integ_, -kMotorMaxVolts, kMotorMaxVolts);
  }
  float filtered_rpm() const { return filt_; }

 private:
  SpeedGains g_;
  float integ_ = 0.0f;
  float filt_ = 0.0f;
};

}  // namespace rover

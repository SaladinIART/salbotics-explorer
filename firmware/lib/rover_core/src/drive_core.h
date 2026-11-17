// Rover 2A drive board control core (CP-R8, D-027 / D-029), host-testable: everything the RP2040 decides, with no
// hardware calls. The platform (firmware/drive_board/main.cpp, pico-sdk) reads the encoders (PIO), the switch, the
// angle sensors and the pack monitor into Inputs, calls Board::step() at 100 Hz and writes the Outputs to the PWM
// slices and the PCA9685.
//
// PLC view: one scan of a drive rack: read inputs, run six speed loops (feed-forward + PI, like a VFD in speed
// mode), clamp each motor's voltage so its current stays under the limit, sequence the knees, build the status
// word; the watchdog drops every output to its safe state when the master (the brain) goes quiet.
#pragma once
#include <math.h>
#include <stdint.h>

#include "drive_link.h"

namespace rover {
namespace drive {

using link::kAngles;
using link::kKnees;
using link::kServos;
using link::kWheels6;

// ---------------------------------------------------------------- numbers (every one labelled)
constexpr float kLoopHz = 100.0f;                 // Design (CP-R4): the link rate
constexpr float kKpDefault = 0.05f;               // Assumption: V per rpm of error (until bench-tuned, CP-R12)
constexpr float kKiDefault = 0.5f;                // Assumption: V per rpm.s
constexpr float kSpeedFilter = 0.5f;              // Design: first-order filter on the measured speed (one loop)
constexpr float kStopRpm = 1.0f;                  // Design: under this, with a zero target, the wheel is braked
constexpr float kServoUsPerDeg = 1000.0f / 90.0f; // Assumption: MG996R about 1000 us per 90 deg (trim per servo)
constexpr float kSteerLockDeg = 60.0f;            // Owner (D-028)
constexpr float kPackLowV = 9.6f;                 // Design: 3.2 V per cell on the 3S pack
constexpr int kKneeDeadbandPm = 20;               // Design: the knees stop within 2 % of the target
constexpr float kKneeTimeout = 1.3f;              // Design: a move longer than 1.3 x the full stroke time is a fault

struct Inputs {
  int32_t counts[kWheels6] = {};                  // encoder counts (x4, PIO), since start
  uint16_t angle_raw[kAngles] = {};               // AS5600 raw angles, 0-4095
  bool angle_ok[kAngles] = {};                    // the sensor answered this scan
  float pack_v = 0.0f, pack_a = 0.0f;             // INA219
  bool knee_home = false;                         // home switch closed (knees fully down)
};

struct Outputs {
  float duty[kWheels6] = {};                      // -1 .. 1 of the pack voltage; 0 = both MDD3A inputs low (brake)
  uint16_t servo_us[kServos] = {};                // 0 = no pulse (limp)
  int8_t knee_dir = 0;                            // +1 extend (body up), -1 retract (body down), 0 stop
};

// One wheel: feed-forward from the motor's back-EMF constant plus a PI on the speed error, then the current clamp.
class WheelLoop {
 public:
  void reset() {
    i_ = 0.0f;
  }
  // target and measured in wheel rpm; returns the volts to apply (after the current clamp); *held if clamped.
  float step(float target, float measured, float pack_v, float kp, float ki, float limit_a, const link::MotorModel& m,
             float dt, bool* held) {
    if (target == 0.0f && fabsf(measured) < kStopRpm) {
      i_ = 0.0f;
      *held = false;
      return 0.0f;
    }
    const float err = target - measured;
    const float ff = m.ke_v_per_rpm() * target;
    float v = ff + kp * err + i_;
    const float v_cl = link::limit_volts(m, v, measured, limit_a, held);
    const float v_out = v_cl > pack_v ? pack_v : (v_cl < -pack_v ? -pack_v : v_cl);
    // anti-windup: integrate only while the output is not clamped (or the error pulls it back)
    if (v_out == v || (v > v_out && err < 0) || (v < v_out && err > 0)) i_ += ki * err * dt;
    return v_out;
  }

 private:
  float i_ = 0.0f;
};

// The two knees on today's PCB: one MDD3A channel drives both actuators together and there is no pot input, so the
// position is estimated from time, homed on the switch at the fully-down end (D-029; a PCB revision adds the pots).
// Nothing moves until the brain asks for a target (the default is "hold"), so power-up never drops the body.
class Knees {
 public:
  enum class St : uint8_t { kUnknown, kHoming, kReady, kFault };

  int8_t step(uint16_t target_pm, bool home, bool link_ok, uint32_t stroke_ms, float dt) {
    const float rate = stroke_ms ? 1000.0f / (stroke_ms / 1000.0f) : 0.0f;   // permille per second
    const float limit = kKneeTimeout * stroke_ms / 1000.0f;
    int8_t dir = 0;
    if (!link_ok || st_ == St::kFault) {
      moving_s_ = 0.0f;
      return 0;
    }
    if (home && st_ != St::kHoming) pos_ = 0.0f;              // passing the switch re-zeroes the estimate
    switch (st_) {
      case St::kUnknown:
        if (target_pm != link::kKneeHold) st_ = St::kHoming;
        break;
      case St::kHoming:
        if (home) {
          pos_ = 0.0f;
          st_ = St::kReady;
          moving_s_ = 0.0f;
        } else {
          dir = -1;
        }
        break;
      case St::kReady:
        if (target_pm != link::kKneeHold) {
          const float t = target_pm > 1000 ? 1000.0f : target_pm;
          if (t - pos_ > kKneeDeadbandPm) dir = 1;
          else if (pos_ - t > kKneeDeadbandPm && !home) dir = -1;
        }
        break;
      case St::kFault:
        break;
    }
    if (dir) {
      moving_s_ += dt;
      if (moving_s_ > limit) {
        st_ = St::kFault;
        return 0;
      }
      pos_ += dir * rate * dt;
      if (pos_ < 0.0f) pos_ = 0.0f;
      if (pos_ > 1000.0f) pos_ = 1000.0f;
    } else {
      moving_s_ = 0.0f;
    }
    return dir;
  }
  St state() const { return st_; }
  uint16_t pos_pm() const { return (uint16_t)(pos_ + 0.5f); }
  void clear_fault() {
    if (st_ == St::kFault) st_ = St::kUnknown;
  }

 private:
  St st_ = St::kUnknown;
  float pos_ = 0.0f;
  float moving_s_ = 0.0f;
};

// AS5600 raw (0-4095) to 0.01 deg from the rest-pose zero, wrapped to +/-180 deg.
inline int16_t angle_cdeg(uint16_t raw, uint16_t zero) {
  int32_t d = ((int32_t)raw - (int32_t)zero) & 0x0FFF;
  if (d >= 2048) d -= 4096;
  return (int16_t)(d * 36000 / 4096);
}

inline uint16_t servo_us(int16_t cdeg, uint16_t centre) {
  float deg = cdeg / 100.0f;
  if (deg > kSteerLockDeg) deg = kSteerLockDeg;
  if (deg < -kSteerLockDeg) deg = -kSteerLockDeg;
  return (uint16_t)lroundf(centre + deg * kServoUsPerDeg);
}

class Board {
 public:
  void config(const link::Config& c) {
    cfg_ = c;
    if (cfg_.counts_per_rev == 0) cfg_.counts_per_rev = 4480;
  }
  // A valid Drive frame arrived.
  void drive(const link::Drive& d, uint32_t now_ms) {
    cmd_ = d;
    wd_.fed(now_ms);
    got_drive_ = true;
  }
  const link::Config& cfg() const { return cfg_; }
  const Knees& knees() const { return knees_; }

  Outputs step(const Inputs& in, uint32_t now_ms, float dt) {
    Outputs o;
    faults_ = 0;
    const bool link_ok = wd_.ok(now_ms);
    if (!link_ok) faults_ |= link::kLinkLost;
    const bool brake = !link_ok || (cmd_.flags & link::kFlagBrake);
    const float kp = cfg_.kp_x1000 ? cfg_.kp_x1000 / 1000.0f : kKpDefault;
    const float ki = cfg_.ki_x1000 ? cfg_.ki_x1000 / 1000.0f : kKiDefault;
    const float lim = cfg_.current_limit_ma / 1000.0f;
    for (int w = 0; w < kWheels6; ++w) {
      const int32_t dc = first_ ? 0 : in.counts[w] - last_counts_[w];
      last_counts_[w] = in.counts[w];
      const float rpm = dt > 0 ? dc * 60.0f / (cfg_.counts_per_rev * dt) : 0.0f;
      rpm_[w] = first_ ? rpm : rpm_[w] + kSpeedFilter * (rpm - rpm_[w]);
      float v = 0.0f;
      bool held = false;
      if (brake) {
        loops_[w].reset();
      } else {
        v = loops_[w].step(cmd_.wheel_rpm_x10[w] / 10.0f, rpm_[w], in.pack_v, kp, ki, lim, model_, dt, &held);
      }
      if (held) faults_ |= link::kCurrentLimit;
      o.duty[w] = in.pack_v > 1.0f ? v / in.pack_v : 0.0f;
      amps_[w] = brake ? 0.0f : model_.current_a(v, rpm_[w]);
    }
    first_ = false;
    // servos: limp until the first Drive frame and when asked; hold the last angles while the link is lost
    for (int s = 0; s < kServos; ++s) {
      if (!got_drive_ || (cmd_.flags & link::kFlagServosLimp)) o.servo_us[s] = 0;
      else o.servo_us[s] = servo_us(cmd_.steer_cdeg[s], cfg_.servo_us_centre[s]);
    }
    // knees: one channel for both on this board, so they follow the mean of the two targets
    uint16_t t = link::kKneeHold;
    if (cmd_.knee_target_pm[0] != link::kKneeHold && cmd_.knee_target_pm[1] != link::kKneeHold)
      t = (uint16_t)((cmd_.knee_target_pm[0] + cmd_.knee_target_pm[1]) / 2);
    else if (cmd_.knee_target_pm[0] != link::kKneeHold) t = cmd_.knee_target_pm[0];
    else if (cmd_.knee_target_pm[1] != link::kKneeHold) t = cmd_.knee_target_pm[1];
    if (t == link::kKneeHold) knees_.clear_fault();            // "hold" from the brain acknowledges a knee fault
    o.knee_dir = knees_.step(t, in.knee_home, link_ok, cfg_.knee_stroke_ms, dt);
    faults_ |= link::kKneeEstimated;
    if (in.knee_home) faults_ |= link::kKneeHome;
    if (knees_.state() == Knees::St::kFault) faults_ |= link::kKneeFault;
    for (int a = 0; a < kAngles; ++a) {
      angle_[a] = in.angle_ok[a] ? angle_cdeg(in.angle_raw[a], cfg_.angle_zero_raw[a]) : 0;
      if (!in.angle_ok[a]) faults_ |= link::kAngleSensor;
    }
    if (in.pack_v < kPackLowV) faults_ |= link::kPackLow;
    in_ = in;
    return o;
  }

  link::Status status() const {
    link::Status s;
    for (int w = 0; w < kWheels6; ++w) {
      s.counts[w] = last_counts_[w];
      s.wheel_rpm_x10[w] = (int16_t)lroundf(rpm_[w] * 10.0f);
      s.current_ma[w] = (int16_t)lroundf(amps_[w] * 1000.0f);
    }
    for (int a = 0; a < kAngles; ++a) s.angle_cdeg[a] = angle_[a];
    s.pack_mv = (uint16_t)lroundf(in_.pack_v * 1000.0f);
    s.pack_ma = (int16_t)lroundf(in_.pack_a * 1000.0f);
    s.faults = faults_;
    s.seq = cmd_.seq;
    for (int k = 0; k < kKnees; ++k) s.knee_pm[k] = knees_.pos_pm();
    return s;
  }

 private:
  link::Config cfg_;
  link::Drive cmd_;
  link::Watchdog wd_;
  link::MotorModel model_;
  WheelLoop loops_[kWheels6];
  Knees knees_;
  Inputs in_;
  int32_t last_counts_[kWheels6] = {};
  float rpm_[kWheels6] = {}, amps_[kWheels6] = {};
  int16_t angle_[kAngles] = {};
  uint8_t faults_ = 0;
  bool first_ = true, got_drive_ = false;
};

}  // namespace drive
}  // namespace rover

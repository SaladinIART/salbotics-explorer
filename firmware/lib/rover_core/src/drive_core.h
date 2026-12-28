// Rover 2A drive board control core (CP-R8, D-027 / D-029), host-testable: everything the RP2040 decides, with no
// hardware calls. The platform (firmware/drive_board/main.cpp, pico-sdk) reads the encoders (PIO), the two knee pots
// (ADC), the angle sensors and the pack monitor into Inputs, calls Board::step() at 100 Hz and writes the Outputs to
// the PWM slices and the PCA9685.
//
// PLC view: one scan of a drive rack: read inputs, run six speed loops (feed-forward + PI, like a VFD in speed
// mode), clamp each motor's voltage so its current stays under the limit, trip a wheel that is driven but not
// turning, position each knee from its pot (like an on/off positioner with a feedback pot), build the status word;
// the watchdog drops every output to its safe state when the master (the brain) goes quiet.
// CP-V8a (D-045 10): a wheel turning against its command is stopped like a stalled one; a failed PCA9685 write or a
// hardware watchdog restart latches kOutputFault (wheels braked, knees stopped) until the brain acknowledges it.
// CP-V2c (D-041): each knee has its own channel and pot; the home switch and the time estimate are gone.
#pragma once
#include <math.h>
#include <stdint.h>

#include "drive_link.h"
#include "motor_check.h"

namespace rover {
namespace drive {

using link::kAngles;
using link::kKnees;
using link::kServos;
using link::kWheels6;

// ---------------------------------------------------------------- numbers (every one labelled)
constexpr float kLoopHz = 100.0f;                 // Design (CP-R4): the link rate
// Simulated (CP-V11b, sim/sil/e6_sil_checks.py): the middle of the kp x ki region that passes the E6_COMMISSIONING
// section 8 step test on the stand and holds speed on the ground (0.05 / 0.5 sat on its edge). Bench retunes (bpid).
constexpr float kKpDefault = 0.2f;                // Simulated: V per rpm of error
constexpr float kKiDefault = 2.0f;                // Simulated: V per rpm.s
constexpr float kSpeedFilter = 0.5f;              // Design: first-order filter on the measured speed (one loop)
constexpr float kStopRpm = 1.0f;                  // Design: under this, with a zero target, the wheel holds its count
// CP-V11c (F3, owner grill 2026-12-06): at a zero target the wheel holds the count it stopped at, so a parked robot
// does not creep down a slope (a shorted motor only slows it). Only after `reset`: before it the brain sends brake.
constexpr float kHoldVPerCount = 0.05f;           // Design: volts per count of drift (20 counts = 1 V; 4480 a turn)
constexpr int32_t kHoldDeadband = 2;              // Design: counts of drift ignored (no hunting on one count)
constexpr float kServoUsPerDeg = 1000.0f / 90.0f; // Assumption: MG996R about 1000 us per 90 deg (trim per servo)
constexpr float kSteerLockDeg = 60.0f;            // Owner (D-028)
constexpr float kPackLowV = 9.6f;                 // Design: 3.2 V per cell on the 3S pack
constexpr int kKneeDeadbandPm = 20;               // Design: a knee starts moving when over 2 % from its target
constexpr int kKneeArrivePm = 5;                  // Design: and stops within 0.5 % (it moves 1.6 permille a scan)
constexpr float kKneeTimeout = 1.3f;              // Design: a move longer than 1.3 x the full stroke time is a fault
constexpr float kKneeProgressS = 1.0f;            // Design: driven this long ...
constexpr int kKneeProgressPm = 10;               // ... with under 1 % of travel = stalled (a free knee does 160)
constexpr int kPotRailRaw = 40;                   // Design: within 1 % of an ADC rail = the pot's 3.3 V or GND open
constexpr int kPotMarginRaw = 100;                // Design: 2.5 % of the range past a calibrated end = a wire fault
constexpr int kPotBadScans = 3;                   // Design: 30 ms out of range before the fault (noise)
constexpr float kWheelStallV = 2.0f;              // Assumption: volts that turn a free wheel (no-load needs 0.44 V)
constexpr float kWheelStallRpm = 2.0f;            // Assumption: under this the wheel is not turning
constexpr float kWheelReverseS = 0.5f;            // Design (CP-V3 H8): turning against its command this long = stop
constexpr float kWheelReverseRpm = 2.0f;          // Assumption: over this the wheel is really turning (as the stall)

struct Inputs {
  int32_t counts[kWheels6] = {};                  // encoder counts (x4, PIO), since start
  uint16_t angle_raw[kAngles] = {};               // AS5600 raw angles, 0-4095
  bool angle_ok[kAngles] = {};                    // the sensor answered this scan
  float pack_v = 0.0f, pack_a = 0.0f;             // INA219
  uint16_t knee_raw[kKnees] = {};                 // knee pot ADC readings, 0-4095 (left, right)
  bool outputs_ok = true;                         // CP-V8a: the last PCA9685 write (servos, knees, LED) succeeded
};

struct Outputs {
  float duty[kWheels6] = {};                      // -1 .. 1 of the pack voltage; 0 = both MDD3A inputs low (brake)
  uint16_t servo_us[kServos] = {};                // 0 = no pulse (limp)
  int8_t knee_dir[kKnees] = {};                   // per knee: +1 extend (body up), -1 retract (body down), 0 stop
};

// One wheel: feed-forward from the motor's back-EMF constant plus a PI on the speed error, then the current clamp.
// At a zero target, once under kStopRpm, it holds the encoder count it stopped at (P on counts, damped by kp on the
// speed), through the same current clamp.
class WheelLoop {
 public:
  void reset() {
    i_ = 0.0f;
    hold_ = false;
  }
  bool holding() const { return hold_; }
  // target and measured in wheel rpm; count = the encoder count; returns the volts to apply (after the current
  // clamp); *held if clamped.
  float step(float target, float measured, int32_t count, float pack_v, float kp, float ki, float limit_a,
             const link::MotorModel& m, float dt, bool* held) {
    if (target != 0.0f) hold_ = false;
    if (target == 0.0f && (hold_ || fabsf(measured) < kStopRpm)) {
      if (!hold_) {
        hold_ = true;
        hold_count_ = count;
      }
      i_ = 0.0f;
      const int32_t e = hold_count_ - count;
      float v = (e > kHoldDeadband || e < -kHoldDeadband) ? kHoldVPerCount * (float)e - kp * measured : 0.0f;
      v = link::limit_volts(m, v, measured, limit_a, held);
      return v > pack_v ? pack_v : (v < -pack_v ? -pack_v : v);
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
  bool hold_ = false;
  int32_t hold_count_ = 0;
};

// One knee (D-041): its own MDD3A channel (on / off) and the pot inside its L16 actuator. The position is the pot
// reading between the calibrated ends (Config knee_pot_lo / hi), 0 = body fully down, 1000 = fully up. The knee moves
// when the target is over 2 % away and stops within 0.5 %; "hold" never moves it, so power-up never drops the body.
// Stops, latched as a fault: the pot reading off its ends (broken wire), under 1 % of travel the right way in 1 s
// while driven (stalled, or motor or pot wires swapped: the pot must rise as the knee extends), or a move
// longer than 1.3 x the full stroke (stall). A "hold" target clears the fault once the pot reads in range again.
class Knee {
 public:
  // inhibit: the other knee is faulted (both lift one body: one alone would twist it), so this one stays still.
  int8_t step(uint16_t target_pm, uint16_t raw, uint16_t lo, uint16_t hi, bool link_ok, bool inhibit,
              uint32_t stroke_ms, float dt) {
    const int wlo = lo > kPotRailRaw + kPotMarginRaw ? lo - kPotMarginRaw : kPotRailRaw;
    const int whi = hi + kPotMarginRaw < 4095 - kPotRailRaw ? hi + kPotMarginRaw : 4095 - kPotRailRaw;
    if (raw < wlo || raw > whi) {
      if (bad_ < kPotBadScans) ++bad_;
    } else {
      bad_ = 0;
    }
    if (bad_ >= kPotBadScans) fault_ = true;
    if (hi > lo) {
      const float pm = ((float)raw - lo) * 1000.0f / (hi - lo);
      pos_ = pm < 0.0f ? 0.0f : (pm > 1000.0f ? 1000.0f : pm);
    }
    if (!link_ok || fault_ || inhibit || target_pm == link::kKneeHold) return stop();
    const float t = target_pm > 1000 ? 1000.0f : target_pm;
    const float err = t - pos_;
    if (dir_ == 0) {
      if (err > kKneeDeadbandPm) dir_ = 1;
      else if (err < -kKneeDeadbandPm) dir_ = -1;
      moving_s_ = mark_s_ = 0.0f;
      mark_pos_ = pos_;
    } else if ((dir_ > 0 && err <= kKneeArrivePm) || (dir_ < 0 && err >= -kKneeArrivePm)) {
      return stop();
    }
    if (dir_) {
      moving_s_ += dt;
      if (moving_s_ - mark_s_ >= kKneeProgressS) {
        if ((pos_ - mark_pos_) * dir_ < kKneeProgressPm) return trip();   // stalled, or going the wrong way
        mark_s_ = moving_s_;
        mark_pos_ = pos_;
      }
      if (moving_s_ > kKneeTimeout * stroke_ms / 1000.0f) return trip();
    }
    return dir_;
  }
  bool faulted() const { return fault_; }
  uint16_t pos_pm() const { return (uint16_t)(pos_ + 0.5f); }
  void clear_fault() {
    if (bad_ == 0) fault_ = false;
  }

 private:
  int8_t stop() {
    dir_ = 0;
    moving_s_ = 0.0f;
    return 0;
  }
  int8_t trip() {
    fault_ = true;
    return stop();
  }
  bool fault_ = false;
  int8_t dir_ = 0;
  int bad_ = 0;
  float pos_ = 0.0f;
  float moving_s_ = 0.0f, mark_s_ = 0.0f, mark_pos_ = 0.0f;
};

// AS5600 raw (0-4095) to 0.01 deg from the rest-pose zero, wrapped to +/-180 deg.
// CP-V8c (G4): reversed = the sensor is fitted the other way; its angle is negated (right-hand rule, D-045 9).
inline int16_t angle_cdeg(uint16_t raw, uint16_t zero, bool reversed = false) {
  int32_t d = ((int32_t)raw - (int32_t)zero) & 0x0FFF;
  if (d >= 2048) d -= 4096;
  const int16_t a = (int16_t)(d * 36000 / 4096);
  return reversed ? (int16_t)-a : a;
}

// CP-V8c (G3): scale_x100 = this corner's us/deg x 100; 0 = the built-in kServoUsPerDeg.
inline uint16_t servo_us(int16_t cdeg, uint16_t centre, uint16_t scale_x100 = 0) {
  float deg = cdeg / 100.0f;
  if (deg > kSteerLockDeg) deg = kSteerLockDeg;
  if (deg < -kSteerLockDeg) deg = -kSteerLockDeg;
  const float k = scale_x100 ? scale_x100 / 100.0f : kServoUsPerDeg;
  return (uint16_t)lroundf(centre + deg * k);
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
  const Knee& knee(int k) const { return knees_[k]; }
  // CP-V8a (CP-V3 H5): the board restarted because its hardware watchdog ran out (the scan hung). The outputs are
  // not trusted until the brain acknowledges, as after a failed PCA9685 write.
  void watchdog_restart() { out_fault_ = true; }

  Outputs step(const Inputs& in, uint32_t now_ms, float dt) {
    Outputs o;
    faults_ = 0;
    const bool link_ok = wd_.ok(now_ms);
    // CP-V11d (V11a finding 3): reported only once a Drive frame has arrived; before that the outputs are safe anyway
    // (wheels braked, servos limp) and "lost our frames" at start-up was a false alarm
    if (!link_ok && got_drive_) faults_ |= link::kLinkLost;
    // CP-V8a (CP-V3 H15): a failed PCA9685 write latches the output fault. The brain acknowledges it by asking for
    // every wheel at 0 and both knees "hold" while the writes succeed again; until then wheels brake, knees stop.
    if (!in.outputs_ok) out_fault_ = true;
    else if (out_fault_ && link_ok && all_stopped(cmd_)) out_fault_ = false;
    if (out_fault_) faults_ |= link::kOutputFault;
    const bool brake = !link_ok || (cmd_.flags & link::kFlagBrake) || out_fault_;
    const float kp = cfg_.kp_x1000 ? cfg_.kp_x1000 / 1000.0f : kKpDefault;
    const float ki = cfg_.ki_x1000 ? cfg_.ki_x1000 / 1000.0f : kKiDefault;
    const float lim = cfg_.current_limit_ma / 1000.0f;
    const float stall_s = (cfg_.wheel_stall_ms ? cfg_.wheel_stall_ms : 500) / 1000.0f;
    float volts[kWheels6] = {};
    bool go[kWheels6] = {};
    for (int w = 0; w < kWheels6; ++w) {
      const int32_t dc = first_ ? 0 : in.counts[w] - last_counts_[w];
      last_counts_[w] = in.counts[w];
      const float rpm = dt > 0 ? dc * 60.0f / (cfg_.counts_per_rev * dt) : 0.0f;
      rpm_[w] = first_ ? rpm : rpm_[w] + kSpeedFilter * (rpm - rpm_[w]);
      float v = 0.0f;
      bool held = false;
      // a stalled (or reversed) wheel stays off until the brain asks it for 0 (or brakes): that acknowledges it
      if (brake || cmd_.wheel_rpm_x10[w] == 0) stalled_[w] = reversed_[w] = false;
      if (brake || stalled_[w] || reversed_[w]) {
        loops_[w].reset();
        stall_s_[w] = reverse_s_[w] = 0.0f;
      } else {
        v = loops_[w].step(cmd_.wheel_rpm_x10[w] / 10.0f, rpm_[w], in.counts[w], in.pack_v, kp, ki, lim, model_, dt,
                           &held);
        // drive applied but the wheel not turning (jammed, motor or encoder fault): stop it after wheel_stall_ms.
        // Not while holding at a zero target (CP-V11c): holding still against a slope is the point.
        stall_s_[w] = !loops_[w].holding() && fabsf(v) >= kWheelStallV && fabsf(rpm_[w]) < kWheelStallRpm
                          ? stall_s_[w] + dt : 0.0f;
        // CP-V8a (H8): the wheel turns against its command (pushed back down a slope, motor or encoder reversed)
        const float tgt = cmd_.wheel_rpm_x10[w] / 10.0f;
        const bool against = (tgt > 0.0f && rpm_[w] <= -kWheelReverseRpm) || (tgt < 0.0f && rpm_[w] >= kWheelReverseRpm);
        reverse_s_[w] = against ? reverse_s_[w] + dt : 0.0f;
        if (stall_s_[w] >= stall_s) stalled_[w] = true;
        if (reverse_s_[w] >= kWheelReverseS) reversed_[w] = true;
        if (stalled_[w] || reversed_[w]) {
          loops_[w].reset();
          v = 0.0f;
          held = false;
        }
      }
      if (stalled_[w]) faults_ |= link::kWheelStall;
      if (reversed_[w]) faults_ |= link::kWheelReversed;
      if (held) faults_ |= link::kCurrentLimit;
      volts[w] = v;
      go[w] = !brake && !stalled_[w] && !reversed_[w] && cmd_.wheel_rpm_x10[w] != 0;
      // without the nudge below (it averages to zero), so the brain's stuck check sees a steady value
      amps_[w] = brake || stalled_[w] || reversed_[w] ? 0.0f : model_.current_a(v, rpm_[w]);
    }
    first_ = false;
    if (brake || (cmd_.flags & link::kFlagNoMotorCheck)) check_.pause();
    else check_.step(go, rpm_, in.pack_v, in.pack_a, lim, model_, volts);
    for (int w = 0; w < kWheels6; ++w) o.duty[w] = in.pack_v > 1.0f ? volts[w] / in.pack_v : 0.0f;
    // servos: limp until the first Drive frame and when asked; hold the last angles while the link is lost
    for (int s = 0; s < kServos; ++s) {
      if (!got_drive_ || (cmd_.flags & link::kFlagServosLimp)) o.servo_us[s] = 0;
      else o.servo_us[s] = servo_us(cmd_.steer_cdeg[s], cfg_.servo_us_centre[s], cfg_.servo_us_per_deg_x100[s]);
    }
    // knees: each on its own channel to its own target; a fault on either holds both
    for (int k = 0; k < kKnees; ++k)
      if (cmd_.knee_target_pm[k] == link::kKneeHold) knees_[k].clear_fault();   // "hold" acknowledges a knee fault
    const bool faulted[kKnees] = {knees_[0].faulted(), knees_[1].faulted()};
    for (int k = 0; k < kKnees; ++k)
      o.knee_dir[k] = knees_[k].step(cmd_.knee_target_pm[k], in.knee_raw[k], cfg_.knee_pot_lo[k], cfg_.knee_pot_hi[k],
                                     link_ok && !out_fault_, faulted[1 - k], cfg_.knee_stroke_ms, dt);
    for (int k = 0; k < kKnees; ++k)
      if (knees_[k].faulted()) faults_ |= link::kKneeFault;
    if (faults_ & link::kKneeFault)                             // one faulted this scan: the other stops now too
      for (int k = 0; k < kKnees; ++k) o.knee_dir[k] = 0;
    for (int a = 0; a < kAngles; ++a) {
      angle_[a] = in.angle_ok[a] ? angle_cdeg(in.angle_raw[a], cfg_.angle_zero_raw[a], cfg_.angle_reversed >> a & 1) : 0;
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
    s.pack_ma = (int16_t)(lroundf(in_.pack_a * 1000.0f) - cfg_.pack_ma_offset);   // CP-V8c (G6)
    s.faults = faults_;
    s.seq = cmd_.seq;
    for (int k = 0; k < kKnees; ++k) s.knee_pm[k] = knees_[k].pos_pm();
    s.dead_motors = check_.dead();
    return s;
  }

 private:
  static bool all_stopped(const link::Drive& d) {
    for (int w = 0; w < kWheels6; ++w)
      if (d.wheel_rpm_x10[w] != 0) return false;
    for (int k = 0; k < kKnees; ++k)
      if (d.knee_target_pm[k] != link::kKneeHold) return false;
    return true;
  }
  link::Config cfg_;
  link::Drive cmd_;
  link::Watchdog wd_;
  link::MotorModel model_;
  WheelLoop loops_[kWheels6];
  Knee knees_[kKnees];
  MotorCheck check_;
  Inputs in_;
  int32_t last_counts_[kWheels6] = {};
  float rpm_[kWheels6] = {}, amps_[kWheels6] = {}, stall_s_[kWheels6] = {}, reverse_s_[kWheels6] = {};
  bool stalled_[kWheels6] = {}, reversed_[kWheels6] = {};
  bool out_fault_ = false;
  int16_t angle_[kAngles] = {};
  uint8_t faults_ = 0;
  bool first_ = true, got_drive_ = false;
};

}  // namespace drive
}  // namespace rover

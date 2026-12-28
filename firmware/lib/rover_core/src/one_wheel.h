// Explorer 6 one-wheel bench test (bench stage 2 without the drive board, the brain or the servo board): every decision
// of the Raspberry Pi Pico program, host-testable, with no hardware calls. The platform is firmware/one_wheel/main.cpp.
// The motor is run by the robot's own drive::Board (drive_core.h) as wheel 0, so the speed loop, the 3 A limit and the
// blocked and reversed stops are the ones the robot will use.
//
// PLC view: one scan: check the permissives (laptop there, supply in range), run the selected job with its own timer,
// then let the drive rack turn the speed command into volts. No job, or a lost permissive = brake.
//
// Design agreed with the owner (2026-12-25): USB console, every run has a time limit, a separate `stall` command that
// asks for `yes`, and any key stops a run.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drive_core.h"

namespace rover {
namespace onewheel {

constexpr float kMaxRpm = 150.0f;          // Supplier-published: no-load speed of the 12 V, 70:1 motor
constexpr float kRunDefaultS = 5.0f;       // Owner: a run stops by itself after this
constexpr float kRunMaxS = 330.0f;         // Owner: the longest run (the 5 minute heat test and a margin)
constexpr float kStallS = 2.0f;            // Owner: a held shaft, at most
constexpr float kStallRestS = 30.0f;       // Owner (the time is an Assumption): no run after a stall for this long
constexpr float kStallRpm = 60.0f;         // Design: the speed asked for in `stall`; the 3 A limit holds it back
constexpr float kStallMoveDeg = 30.0f;     // Design: the shaft moved further than this = it is not held: stop
constexpr float kConfirmS = 15.0f;         // Design: time to type `yes`
constexpr float kSupplyStartLo = 11.0f, kSupplyStartHi = 13.0f;   // Design: the bench supply must be set to 12 V
constexpr float kSupplyRunLo = 9.0f, kSupplyRunHi = 14.0f;        // Design: outside it while running = stop
constexpr int kSupplyBadScans = 3;         // Design: 30 ms (noise)
constexpr float kEndS = 1.0f;              // Design: brought to 0 under the current limit for this long at most, then brake
constexpr float kFastLogS = 10.0f;         // Design: rows at 100 Hz up to a run this long, then at 10 Hz

struct In {
  int32_t count = 0;                       // encoder, x4
  float supply_v = 0.0f;                   // measured at the driver's supply terminals
  bool host = false;                       // the laptop has the USB port open
};

class OneWheel {
 public:
  OneWheel() { board_.config(cfg_); }

  bool running() const { return job_ != Job::kIdle; }
  bool ending() const { return job_ == Job::kEnding; }

  // Any key while a run is on: bring the wheel to 0.
  void key(uint32_t now) {
    if (job_ == Job::kSpeed || job_ == Job::kStall) finish("stopped by a key", now);
  }

  // One command line. The answer is in out (one or more lines, each starting with '#').
  void command(const char* line, uint32_t now, char* out, size_t n) {
    char w[12] = "";
    float a = 0.0f, b = 0.0f;
    char extra = 0;
    const int got = sscanf(line, " %11s %f %f %c", w, &a, &b, &extra);
    const int args = got < 1 ? 0 : (got > 3 ? 3 : got) - 1;
    const bool clean = got < 4 && words(line) == args + (got > 0 ? 1 : 0) && isfinite(a) && isfinite(b);
    const bool confirm = confirm_ != 0.0f && now - confirm_at_ <= (uint32_t)(kConfirmS * 1000.0f);
    const float dir = confirm_;
    confirm_ = 0.0f;                       // whatever is typed next uses the question up
    if (running()) {                       // the platform turns every byte into key() while a run is on
      snprintf(out, n, "# busy\n");
    } else if (got < 1) {
      snprintf(out, n, "# ready\n");
    } else if (!strcmp(w, "yes") && args == 0 && clean) {
      if (!confirm) snprintf(out, n, "# nothing to confirm\n");
      else if (permit(now, out, n)) start(Job::kStall, dir * kStallRpm, kStallS, now, out, n);
    } else if (!strcmp(w, "speed") && args >= 1 && clean) {
      const float s = args > 1 ? b : kRunDefaultS;
      if (fabsf(a) > kMaxRpm || a == 0.0f) snprintf(out, n, "# refused: speed is -%.0f to %.0f rpm, not 0\n", kMaxRpm, kMaxRpm);
      else if (s < 0.5f || s > kRunMaxS) snprintf(out, n, "# refused: a run is 0.5 to %.0f s\n", kRunMaxS);
      else if (permit(now, out, n)) start(Job::kSpeed, a, s, now, out, n);
    } else if (!strcmp(w, "stall") && args <= 1 && clean && (args == 0 || a == 1.0f || a == -1.0f)) {
      if (permit(now, out, n)) {
        confirm_ = args && a < 0.0f ? -1.0f : 1.0f;
        confirm_at_ = now;
        snprintf(out, n, "# stall %s: up to %.1f A for %.0f s. The arm presses the scale? Hands and face clear? Type yes\n",
                 confirm_ > 0 ? "forward" : "backward", cfg_.current_limit_ma / 1000.0f, kStallS);
      }
    } else if (!strcmp(w, "zero") && args == 0 && clean) {
      zero_ = count_;
      snprintf(out, n, "# count is 0 here\n");
    } else if (!strcmp(w, "turns") && args == 1 && clean && a >= 1.0f && a <= 100.0f) {
      const float per = fabsf((float)(count_ - zero_)) / a;
      snprintf(out, n, "# %.1f counts a turn over %.1f turns (robot uses %u: %+.1f %%)\n", per, a, cfg_.counts_per_rev,
               100.0f * (per / cfg_.counts_per_rev - 1.0f));
    } else if (!strcmp(w, "gains") && (args == 0 || args == 2) && clean) {
      if (args == 2 && (a < 0.0f || a > 1.0f || b < 0.0f || b > 10.0f)) {
        snprintf(out, n, "# refused: kp 0 to 1, ki 0 to 10\n");
        return;
      }
      if (args == 2) {                     // Config reads 0 as "built-in", so an exact 0 becomes the smallest step
        cfg_.kp_x1000 = a > 0.0005f ? (uint16_t)lroundf(a * 1000.0f) : 1;
        cfg_.ki_x1000 = b > 0.0005f ? (uint16_t)lroundf(b * 1000.0f) : 1;
      }
      snprintf(out, n, "# gains kp %.3f ki %.3f (lost when the Pico restarts)\n",
               cfg_.kp_x1000 ? cfg_.kp_x1000 / 1000.0f : drive::kKpDefault, cfg_.ki_x1000 ? cfg_.ki_x1000 / 1000.0f : drive::kKiDefault);
    } else if (!strcmp(w, "status") && args == 0 && clean) {
      snprintf(out, n, "# count %ld, supply %.2f V, rest left %.0f s\n", (long)(count_ - zero_), supply_, rest_left(now));
    } else if (!strcmp(w, "help") && args == 0) {
      snprintf(out, n, "# speed <rpm> [seconds] | stall [1 or -1] | zero | turns <n> | gains [kp ki] | status | any key stops\n");
    } else {
      snprintf(out, n, "# not understood: type help\n");
    }
  }

  // Every 10 ms. Returns the duty, -1 to 1 of the supply; 0 = both driver inputs low (brake).
  float scan(const In& in, uint32_t now, float dt) {
    count_ = in.count;
    supply_ = in.supply_v;
    host_ = in.host;
    if (!host_) confirm_ = 0.0f;
    const bool supply_bad = supply_ < kSupplyRunLo || supply_ > kSupplyRunHi;
    bad_ = supply_bad ? bad_ + 1 : 0;
    const float t = (now - t0_) / 1000.0f;
    if (job_ == Job::kSpeed || job_ == Job::kStall) {
      if (t >= limit_s_) finish("time limit", now);
      else if (job_ == Job::kStall && fabsf((float)(count_ - start_count_)) * 360.0f / cfg_.counts_per_rev > kStallMoveDeg)
        finish("the shaft moved: it is not held", now);
    }
    if (running() && !host_) brake("the laptop closed the port", now);
    if (running() && bad_ >= kSupplyBadScans) brake("supply outside 9 to 14 V", now);
    if (job_ == Job::kEnding && ((now - end_at_) / 1000.0f >= kEndS || fabsf(rpm_) < 2.0f)) close(now);

    link::Drive d;                         // knees on hold, corners centred: not used here
    d.flags = link::kFlagNoMotorCheck | (running() ? 0 : link::kFlagBrake);   // one motor: no others to compare
    d.wheel_rpm_x10[0] = (int16_t)lroundf((job_ == Job::kEnding ? 0.0f : target_) * 10.0f);
    board_.drive(d, now);
    drive::Inputs bi;
    bi.counts[0] = count_;
    bi.pack_v = supply_;
    for (bool& ok : bi.angle_ok) ok = true;
    for (uint16_t& k : bi.knee_raw) k = 2048;
    float duty = board_.step(bi, now, dt).duty[0];
    const link::Status s = board_.status();
    rpm_ = s.wheel_rpm_x10[0] / 10.0f;
    amps_ = s.current_ma[0] / 1000.0f;
    volts_ = duty * supply_;
    if (job_ == Job::kSpeed || job_ == Job::kStall) {
      if (s.faults & link::kWheelReversed) brake("the count runs against the command: motor or encoder wires swapped", now);
      else if (s.faults & link::kWheelStall) brake("the wheel is blocked, or its encoder is silent", now);
    }
    return running() ? duty : 0.0f;
  }

  // A row for this scan: t_ms,target_rpm,rpm,count,supply_v,volts,current_a (the current is the model's estimate).
  bool row(uint32_t now, char* out, size_t n) {
    if (!running()) return false;
    if (limit_s_ > kFastLogS && now - row_at_ < 100) return false;
    row_at_ = now;
    snprintf(out, n, "%lu,%.1f,%.1f,%ld,%.2f,%.2f,%.2f\n", (unsigned long)(now - t0_), job_ == Job::kEnding ? 0.0f : target_,
             rpm_, (long)(count_ - zero_), supply_, volts_, amps_);
    return true;
  }

  // Once after each run: why it ended.
  const char* ended() {
    const char* w = closed_ ? why_ : nullptr;
    closed_ = false;
    return w;
  }

 private:
  enum class Job : uint8_t { kIdle, kSpeed, kStall, kEnding };

  static int words(const char* s) {
    int k = 0;
    for (bool in = false; *s; ++s) {
      const bool sp = *s == ' ' || *s == '\t';
      if (!sp && !in) ++k;
      in = !sp;
    }
    return k;
  }
  float rest_left(uint32_t now) const {
    const float left = kStallRestS - (now - stall_end_) / 1000.0f;
    return rest_ && left > 0.0f ? left : 0.0f;
  }
  bool permit(uint32_t now, char* out, size_t n) {
    if (!host_) snprintf(out, n, "# refused: no laptop\n");
    else if (supply_ < kSupplyStartLo || supply_ > kSupplyStartHi)
      snprintf(out, n, "# refused: supply reads %.1f V, set it to 12 V (%.0f to %.0f)\n", supply_, kSupplyStartLo, kSupplyStartHi);
    else if (rest_left(now) > 0.0f) snprintf(out, n, "# refused: cooling after a stall, %.0f s left\n", ceilf(rest_left(now)));
    else return true;
    return false;
  }
  void start(Job j, float rpm, float seconds, uint32_t now, char* out, size_t n) {
    job_ = j;
    stalling_ = j == Job::kStall;
    target_ = rpm;
    limit_s_ = seconds;
    t0_ = now;
    row_at_ = now - 100;
    start_count_ = count_;
    // only `stall` may hold a blocked wheel: its own 2 s timer ends it before this longer guard would
    cfg_.wheel_stall_ms = stalling_ ? (uint16_t)(kStallS * 1000.0f + 500.0f) : link::Config().wheel_stall_ms;
    board_.config(cfg_);
    snprintf(out, n, "# start %s %.1f rpm %.1f s\nt_ms,target_rpm,rpm,count,supply_v,volts,current_a\n", stalling_ ? "stall" : "speed",
             rpm, seconds);
  }
  void finish(const char* why, uint32_t now) {   // an orderly stop: to 0 under the current limit, then brake
    job_ = Job::kEnding;
    why_ = why;
    end_at_ = now;
  }
  void brake(const char* why, uint32_t now) {    // at once
    if (job_ != Job::kEnding) why_ = why;
    close(now);
  }
  void close(uint32_t now) {
    if (stalling_) {
      rest_ = true;
      stall_end_ = now;
    }
    stalling_ = false;
    job_ = Job::kIdle;
    target_ = 0.0f;
    closed_ = true;
  }

  link::Config cfg_;
  drive::Board board_;
  Job job_ = Job::kIdle;
  bool host_ = false, stalling_ = false, rest_ = false, closed_ = false;
  float target_ = 0.0f, limit_s_ = 0.0f, supply_ = 0.0f, rpm_ = 0.0f, amps_ = 0.0f, volts_ = 0.0f, confirm_ = 0.0f;
  uint32_t t0_ = 0, end_at_ = 0, row_at_ = 0, stall_end_ = 0, confirm_at_ = 0;
  int32_t count_ = 0, zero_ = 0, start_count_ = 0;
  int bad_ = 0;
  const char* why_ = "";
};

}  // namespace onewheel
}  // namespace rover

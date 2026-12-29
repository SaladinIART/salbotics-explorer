// Is every wheel motor pulling? (E6_GAPS B5.) The drive board has no current sensor per motor: a motor with a broken wire is
// dragged along by the others, its encoder still turns and nothing looks wrong. The total pack current alone cannot tell it
// from hot, healthy motors (Simulated). So the board asks each motor in turn: its volts go a little up, down, down, up, and
// the measured pack current must follow by what the motor model expects. The ratio is about 0.7 to 1 for a live motor, hot
// or cold, and about 0 for a dead one or a dead driver channel. The other wheels' steady draw cancels out.
// PLC view: a broken-wire check on an output card: a short test pulse, and the common supply current must answer.
//
// No hardware calls. Three answers per wheel: live, dead, or not known (a wheel doing little work on a steep downhill
// answers too weakly to judge); "not known" never raises an alarm. It does hold a report back for a moment: how many motors
// are dead decides what the robot may still do, so while a wheel is in doubt it asks on, up to kTellScans (2026-12-29).
#pragma once
#include <math.h>
#include <stdint.h>

#include "drive_link.h"

namespace rover {
namespace drive {

constexpr float kNudgeA = 0.5f;          // Design: size of the nudge; moves the robot's speed about 4 mm/s (Simulated)
constexpr int kNudgePart = 4;            // Design: scans per part (40 ms); four parts, 0.16 s per wheel, about 1 s for all six
constexpr float kNudgeMinA = 0.10f;      // Design: a smaller expected change is not judged
constexpr int kNudgeKeep = 12;           // Design: answers kept per wheel
constexpr int kNudgeJudge = 6;           // Simulated: answers needed before judging; with 5 some alarms were false
constexpr float kNudgeRatio = 0.5f;      // Design: halfway between dead (0) and live (about 1)
constexpr float kNudgeSigma = 4.0f;      // Simulated: how sure, in standard errors; 3 gave a false alarm every 2 h with restless servos
constexpr float kNudgeMinErr = 0.03f;    // Design: six answers that happen to agree are not trusted further than this
constexpr int kTellScans = 200;           // Simulated: 2 s at most to settle the wheels in doubt before the dead ones are told
constexpr float kOthersRatio = 0.25f;    // Design: another motor must answer at least this well, or it is the current sensor that is silent

class MotorCheck {
 public:
  // One 10 ms scan. go[w]: the wheel is driven now (not braked, stalled or at a zero target). volts[w]: what the speed loops
  // want; the nudged wheel's is changed in place, still inside the current limit and the pack voltage.
  void step(const bool go[link::kWheels6], const float rpm[link::kWheels6], float pack_v, float pack_a, float limit_a,
            const link::MotorModel& m, float volts[link::kWheels6]) {
    tell(go);
    const int w = kOrder[at_];
    if (!go[w] || pack_v <= 1.0f) {      // nothing to ask here: drop a half-finished nudge, try the next wheel
      if (go_any(go)) next();
      k_ = 0;
      clear_sums();
    } else {
      // pack_a was measured while last scan's volts were on. The first scan of each part is left out (the change itself).
      if (k_ > 0 && (k_ - 1) % kNudgePart > 0) {
        const int part = (k_ - 1) / kNudgePart;
        float others = 0.0f;
        for (int i = 0; i < link::kWheels6; ++i)
          if (i != w) others += draw(m, last_v_[i], rpm[i], pack_v);
        const float sign = kSign[part];
        got_ += sign * (pack_a - others);
        want_ += sign * draw(m, last_v_[w], rpm[w], pack_v);
      }
      if (k_ < 4 * kNudgePart) {
        const float dir = volts[w] < 0.0f ? -1.0f : 1.0f;
        float v = link::limit_volts(m, volts[w] + kSign[k_ / kNudgePart] * dir * kNudgeA * m.r_ohm(), rpm[w], limit_a, nullptr);
        volts[w] = v > pack_v ? pack_v : (v < -pack_v ? -pack_v : v);
        ++k_;
      } else {
        const float n = 2.0f * (kNudgePart - 1);       // readings on each side
        add(w, got_ / n, want_ / n);
        judge(w);
        next();
        k_ = 0;
        clear_sums();
      }
    }
    for (int i = 0; i < link::kWheels6; ++i) last_v_[i] = volts[i];
  }
  // Not checking now (brake, link lost, bench test): forget the half-finished nudge, keep what is known about the motors.
  void pause() {
    told_ = dead_;                       // it stands: no more answers to wait for
    wait_ = 0;
    k_ = 0;
    clear_sums();
    for (float& v : last_v_) v = 0.0f;
  }
  uint8_t dead() const { return told_; }               // bit w: that wheel's motor does not pull (link wheel order)

 private:
  static constexpr int kOrder[link::kWheels6] = {0, 4, 2, 3, 1, 5};   // left and right in turn: the robot does not swing
  static constexpr float kSign[4] = {1.0f, -1.0f, -1.0f, 1.0f};       // a steady change in load cancels out

  struct Fit { float ratio, err; };
  // What the pack gives a motor: PWM duty times its modelled current (negative when the slope drives the motor).
  static float draw(const link::MotorModel& m, float v, float rpm, float pack_v) { return v / pack_v * m.current_a(v, rpm); }
  static bool go_any(const bool go[link::kWheels6]) {
    for (int i = 0; i < link::kWheels6; ++i)
      if (go[i]) return true;
    return false;
  }
  // Passes the dead motors on once no driven wheel is in doubt, or after kTellScans. A motor that pulls again is told at once.
  void tell(const bool go[link::kWheels6]) {
    told_ &= dead_;
    if (told_ == dead_) {
      wait_ = 0;
      return;
    }
    if (++wait_ < kTellScans && in_doubt(go)) return;
    told_ = dead_;
    wait_ = 0;
  }
  bool in_doubt(const bool go[link::kWheels6]) const {
    const float sc = scatter();
    for (int w = 0; w < link::kWheels6; ++w) {
      if (!go[w] || (dead_ >> w & 1)) continue;
      const Fit f = fit(sums((uint8_t)(1u << w), kNudgeKeep), sc);
      if (n_[w] < kNudgeJudge || f.ratio - kNudgeSigma * f.err <= kNudgeRatio) return true;      // not proven to pull
    }
    return false;
  }
  void next() { at_ = (at_ + 1) % link::kWheels6; }
  void clear_sums() { got_ = want_ = 0.0f; }
  void add(int w, float got, float want) {
    if (fabsf(want) < kNudgeMinA) return;
    got_a_[w][head_[w]] = got;
    want_a_[w][head_[w]] = want;
    head_[w] = (uint8_t)((head_[w] + 1) % kNudgeKeep);
    if (n_[w] < kNudgeKeep) ++n_[w];
  }
  // Sums over the last `last` answers of the wheels in mask.
  struct Sums { float xx = 0.0f, xy = 0.0f, yy = 0.0f; int n = 0; };
  Sums sums(uint8_t mask, int last) const {
    Sums s;
    for (int w = 0; w < link::kWheels6; ++w) {
      if (!(mask >> w & 1)) continue;
      for (int i = 1; i <= last && i <= n_[w]; ++i, ++s.n) {
        const int j = (head_[w] + kNudgeKeep - i) % kNudgeKeep;
        s.xx += want_a_[w][j] * want_a_[w][j];
        s.xy += want_a_[w][j] * got_a_[w][j];
        s.yy += got_a_[w][j] * got_a_[w][j];
      }
    }
    return s;
  }
  // How much one answer scatters (A squared), from all six wheels, each about its own ratio. A wheel's own six answers can
  // agree by luck and look surer than they are (Simulated: that gave false alarms), so they are never judged alone.
  float scatter() const {
    float left = 0.0f;
    int free = 0;
    for (int w = 0; w < link::kWheels6; ++w) {
      const Sums s = sums((uint8_t)(1u << w), kNudgeKeep);
      if (s.n < 2) continue;
      left += fmaxf(0.0f, s.yy - s.xy * s.xy / s.xx);
      free += s.n - 1;
    }
    return free ? left / free : 1e9f;
  }
  // Best ratio got / want and its standard error.
  static Fit fit(const Sums& s, float scatter) {
    if (s.n < 2) return {0.0f, 1e9f};
    const float g = s.xy / s.xx, own = fmaxf(0.0f, s.yy - g * s.xy) / (s.n - 1);
    return {g, fmaxf(kNudgeMinErr, sqrtf(fmaxf(own, scatter) / s.xx))};
  }
  void judge(int w) {
    if (n_[w] < kNudgeJudge) return;
    const uint8_t me = (uint8_t)(1u << w);
    const float sc = scatter();
    const Fit now = fit(sums(me, kNudgeJudge), sc);
    if (dead_ & me) {                                  // it pulls again (a loose plug pushed home)
      if (now.ratio - kNudgeSigma * now.err > kNudgeRatio) dead_ &= (uint8_t)~me;
      return;
    }
    bool bad = now.ratio + kNudgeSigma * now.err < kNudgeRatio;
    if (!bad && n_[w] == kNudgeKeep) {                 // on rough ground six are not enough to be sure: use them all
      const Fit all = fit(sums(me, kNudgeKeep), sc);
      bad = all.ratio + kNudgeSigma * all.err < kNudgeRatio;
    }
    if (!bad) return;
    for (int i = 0; i < link::kWheels6; ++i) {         // one motor that answers proves the current sensor works, even with
      if (i == w || n_[i] < kNudgeJudge) continue;     // the other five dead
      const Fit f = fit(sums((uint8_t)(1u << i), kNudgeKeep), sc);
      if (f.ratio - kNudgeSigma * f.err > kOthersRatio) dead_ |= me;
    }
  }

  int at_ = 0, k_ = 0;
  float got_ = 0.0f, want_ = 0.0f;
  float last_v_[link::kWheels6] = {};
  float got_a_[link::kWheels6][kNudgeKeep] = {}, want_a_[link::kWheels6][kNudgeKeep] = {};
  uint8_t head_[link::kWheels6] = {}, n_[link::kWheels6] = {};
  uint8_t dead_ = 0, told_ = 0;                        // found, and passed on
  int wait_ = 0;
};

}  // namespace drive
}  // namespace rover

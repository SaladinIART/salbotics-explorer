// Rover base CP-7: battery monitor, host-testable.
// PLC view: a filtered analogue input with two timed low-level alarms (TON); the cut-off alarm latches.
#pragma once
#include <stdint.h>

#include "rover_config.h"

namespace rover {

// ADC millivolts at the divider tap -> battery volts.
inline float divider_to_battery_v(float adc_mv) { return adc_mv / 1000.0f * kDividerRatio; }

enum class BattState : uint8_t {
  kAbsent,  // below 5 V: switch off or no cells, board powered from USB. Motors off, console still works.
  kOk,
  kLow,     // below 6.8 V for 2 s: beep, keep driving
  kCutoff,  // below 6.4 V for 2 s: motors off until the cells are recharged (above 7.0 V)
};

inline const char* batt_state_name(BattState s) {
  switch (s) {
    case BattState::kAbsent: return "no battery (USB power only)";
    case BattState::kOk: return "ok";
    case BattState::kLow: return "low: charge soon";
    case BattState::kCutoff: return "cut-off: motors off, charge the cells";
  }
  return "?";
}

class BatteryMonitor {
 public:
  // alpha: filter weight per sample. 0.1 at 50 Hz smooths over about 0.2 s.
  explicit BatteryMonitor(float alpha = 0.1f) : alpha_(alpha) {}

  BattState update(float vbat, uint32_t now_ms) {
    if (!primed_ || vbat < kBattAbsentV || filt_ < kBattAbsentV) {
      filt_ = vbat;  // first sample, or the battery was just switched off or on: no smoothing
      primed_ = true;
    } else {
      filt_ += alpha_ * (vbat - filt_);
    }

    if (filt_ < kBattAbsentV) {
      state_ = BattState::kAbsent;
      low_timing_ = cut_timing_ = false;
      cut_latched_ = false;  // cells removed: a fresh pack may go in
      return state_;
    }
    if (cut_latched_) {
      if (filt_ > kBattRecoverV) cut_latched_ = false;
      else return state_ = BattState::kCutoff;
    }

    cut_latched_ = timer(filt_ < kBattCutoffV, &cut_timing_, &cut_since_, now_ms);
    if (cut_latched_) return state_ = BattState::kCutoff;
    const bool low = timer(filt_ < kBattWarnV, &low_timing_, &low_since_, now_ms);
    state_ = low ? BattState::kLow : BattState::kOk;
    return state_;
  }

  BattState state() const { return state_; }
  float volts() const { return filt_; }
  bool motors_allowed() const { return state_ == BattState::kOk || state_ == BattState::kLow; }

 private:
  // On-delay timer: true once `cond` has held for kBattTripMs.
  static bool timer(bool cond, bool* timing, uint32_t* since, uint32_t now_ms) {
    if (!cond) {
      *timing = false;
      return false;
    }
    if (!*timing) {
      *timing = true;
      *since = now_ms;
    }
    return now_ms - *since >= kBattTripMs;
  }

  float alpha_;
  float filt_ = 0.0f;
  bool primed_ = false;
  BattState state_ = BattState::kAbsent;
  bool low_timing_ = false, cut_timing_ = false, cut_latched_ = false;
  uint32_t low_since_ = 0, cut_since_ = 0;
};

}  // namespace rover

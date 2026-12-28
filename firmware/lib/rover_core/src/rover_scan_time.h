// The brain's own scan time, host-testable. It only measures and warns: it never stops the robot. If the brain is late, the
// drive board brakes the wheels by itself after link::kTimeoutMs without a Drive frame; this says why.
// PLC view: the "current / longest cycle time" page of a PLC, with a warning before the watchdog trips.
#pragma once
#include <stdint.h>
#include <stdio.h>

#include "drive_link.h"

namespace rover {

constexpr uint32_t kScanLateMs = link::kTimeoutMs / 2;   // Design: half the drive board's watchdog; a normal scan starts every 20 ms
constexpr uint32_t kScanSayMs = 10000;                   // Design: say it at most this often

class ScanTime {
 public:
  // At the start of every scan. True: this one came late, the robot was moving, and it is time to say so.
  bool start(uint32_t now_us) {
    const bool first = !seen_;
    const uint32_t gap = now_us - start_us_;
    seen_ = true;
    start_us_ = now_us;
    if (first) return false;
    last_us_ = gap;
    if (gap > longest_us_) longest_us_ = gap;
    if (gap <= kScanLateMs * 1000u) return false;
    if (late_ < UINT32_MAX) ++late_;
    if (!moving_ || (said_ && now_us - said_us_ < kScanSayMs * 1000u)) return false;
    said_ = true;
    said_us_ = now_us;
    return true;
  }
  // At its end: how long the scan itself worked, and whether the robot may be moving. At rest a late scan (saving a setting,
  // a wait in a sketch) is counted but not said.
  void end(uint32_t now_us, bool moving) {
    moving_ = moving;
    const uint32_t w = now_us - start_us_;
    if (w > work_us_) work_us_ = w;
  }

  float last_ms() const { return last_us_ / 1000.0f; }          // from one scan's start to the next
  float longest_ms() const { return longest_us_ / 1000.0f; }    // since power-up
  float work_ms() const { return work_us_ / 1000.0f; }          // the longest scan's own work, since power-up
  uint32_t late() const { return late_; }                       // how many came late

  void status(char* out, int n) const {
    snprintf(out, n, "scan %.0f ms, longest %.0f ms (work %.0f ms), late %lu", last_ms(), longest_ms(), work_ms(), (unsigned long)late_);
  }
  void warning(char* out, int n, bool drive_board) const {
    snprintf(out, n, "The brain was busy for %.0f ms%s", last_ms(),
             drive_board && last_us_ > link::kTimeoutMs * 1000u ? ": the drive board braked the wheels" : "");
  }

 private:
  bool seen_ = false, said_ = false, moving_ = false;
  uint32_t start_us_ = 0, last_us_ = 0, longest_us_ = 0, work_us_ = 0, late_ = 0, said_us_ = 0;
};

}  // namespace rover

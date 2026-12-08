// Explorer 6 surface setups (CP-V8b; D-040, D-046), host-testable: the four operator-selected setups as one data
// table, the one selector every source calls, and the per-scan guards that slow, warn or stop the robot. The design
// and every value: product/rover/E6_MOTION.md. CP-V11b settled them on the simulated robot through this firmware
// (sim/sil/e6_sil_checks.py, product/rover/E6_SIL_CHECKS.md); the bench rechecks them.
//
// PLC view: a recipe table (one row per surface) and a recipe-select rung with permissives; the guards are the
// limit rungs that run every scan whatever recipe is loaded.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "drive_link.h"
#include "rover2.h"

namespace rover {
namespace setups {

enum class Setup : uint8_t { kFlat, kRough, kSlope, kKerb };
constexpr int kSetupCount = 4;

struct Row {
  const char* name;
  float speed_mps;              // the fastest virtual wheel, m/s
  r2::Steering steer;           // spin allowed / arcs only / straight only
  uint16_t current_limit_ma;    // per motor, sent in Config
  uint16_t stall_ms;            // Config wheel_stall_ms
  float warn_deg;               // tilt warning
  bool obstacle_stop;           // the laser obstacle stop (off in Kerb: a warning instead)
};

// E6_MOTION.md section 1. Labels: speeds Owner 0.50 / Calculated 0.35 (CP-R2; the simulator cannot settle it: a 30 mm
// bump's load peak is set by the tyre, not the speed) / Simulated 0.25 (a powered stop down 20 deg within 23 mm, CP-V11c hold) /
// Owner 0.15; current Supplier-published (MDD3A 3 A); stall Owner 500 (D-041) / Simulated 800 (stones: longest
// stall-like run 10 ms) / 500 / Simulated 1500 (a good kerb climb: longest 780 ms); warn Simulated 12 (Flat: a hard
// stop from 0.50 m/s reads 10 deg on the accelerometer) / Owner 20. Knees stay at drive height in every setup (D-029).
constexpr Row kRows[kSetupCount] = {
    {"flat", 0.50f, r2::Steering::kSpin, 3000, 500, 12.0f, true},
    {"rough", 0.35f, r2::Steering::kSpin, 3000, 800, 20.0f, true},
    {"slope", 0.25f, r2::Steering::kArcs, 3000, 500, 20.0f, true},
    {"kerb", 0.15f, r2::Steering::kStraight, 3000, 1500, 20.0f, false},
};
inline const Row& row(Setup s) { return kRows[(int)s]; }
inline bool from_name(const char* n, Setup* s) {
  for (int i = 0; i < kSetupCount; ++i)
    if (!strcmp(n, kRows[i].name)) {
      *s = (Setup)i;
      return true;
    }
  return false;
}

constexpr float kKerbMaxTiltDeg = 13.7f;      // Calculated (CP-R2): over this the front wheels would lift on a kerb
constexpr float kKerbStraightDeg = 2.0f;      // Design: "corners straight" = every corner within 2 deg of 0
constexpr float kMovingRpm = 0.5f;            // Design (E6_MOTION 3): any wheel over this = moving
constexpr float kFlatTiltCapMps = 0.25f;      // Owner (D-046): in Flat over its warn angle, capped to Slope's speed
// Simulated (CP-V11b): near a 150 mm kerb the middle laser's cone passes over the edge and reads the kerb top at
// 405-450 mm, never less, so the warning is set there (Owner's intent, D-046: about 300 mm from the tyre).
constexpr uint16_t kKerbWarnMm = 450;
constexpr uint16_t kKerbTouchMm = 80;         // Design: front laser under this (never fires on a 150 mm kerb, CP-V11b)
// Simulated (CP-V11b): a start from rest peaks at 1.6 A (2.0 A 10 deg uphill); the kerb face pushes it to the 3 A
// limit, over 2.5 A 0.13 s after the touch. 1.5 A fired on every start and disarmed the 13.7 deg gate.
constexpr float kKerbTouchA = 2.5f;
constexpr float kKerbRearmS = 1.0f;           // Design: stood still this long, the kerb gate arms again
// Calculated (CP-V11b F1, CP-V9 links): the front lasers sit 145 mm behind the front tyres' fronts (laser x 170 mm,
// tyre front x 315 mm); the six-wheel adds it to the obstacle gap (rover_tof.h obstacle_ahead).
constexpr float kLaserSetbackMm = 145.0f;
constexpr float kFloorFrac = 0.9f;            // Assumption (D-046): readings past 90 % of the floor distance ignored
// Simulated (CP-V11b): the lasers' 25 deg cones on a level floor meet it at 0.54 m with the knees down (0), 1.29 m at
// drive height (500) and past range when raised (raising pitches the nose up 7 deg; CP-V2b had the two ends
// swapped). A straight line 5 % under that reach, so the floor is never an obstacle: 0.57 m at 0, 1.07 m at 500.
constexpr float kFloorDriveM = 1.07f;         // Simulated: the line at drive height (500)
constexpr float kFloorUpM = 1.57f;            // Simulated: the same line carried to 1000 (the floor is out of range)
// Simulated (CP-V14 F5, Gazebo): knees down (0) the body sits 7.9 deg nose down; the cones meet the floor at 0.49-0.51 m
// standing and as near as 0.449 m driving, inside the old 0.57 m line's 513 mm. The line at 0 is now 0.45 m (floor
// ignored from 405 mm), straight to kFloorDriveM at 500. That is inside the 0.50 m/s stop gap (465 mm), so with the
// knees low the speed is capped (kKneeLowCapMps: 120 + 60 + 145 = 325 mm, inside 405).
constexpr float kFloorLowM = 0.45f;           // Simulated: the line at knees 0
constexpr uint16_t kKneeLowPm = 400;          // Owner (F5 grill 2026-12-08): under this the knees are "low"
constexpr float kKneeLowCapMps = 0.15f;       // Owner (F5 grill 2026-12-08): the speed with the knees low

enum class Source : uint8_t { kConsole, kPhone, kAuto };

struct Context {
  bool moving = false;          // any wheel over kMovingRpm
  float max_corner_deg = 0.0f;  // the largest corner angle, either side
  bool tilt_known = false;
  float tilt_deg = 0.0f;
};

// The selector (E6_MOTION section 3). Power-up: Flat, not saved. Every source goes through request(); the gates do
// not care who asked, so an automatic detector added later gets no way around them.
class Selector {
 public:
  // nullptr: applied (or already active); else why it was refused (the setup stays as it was).
  const char* request(Source src, Setup s, const Context& c) {
    (void)src;
    if (s == active_) return nullptr;
    if (c.moving) {
      if (s == Setup::kKerb || row(s).speed_mps >= row(active_).speed_mps)
        return "stop first to pick a faster setup or Kerb";
    } else if (s == Setup::kKerb) {
      if (c.max_corner_deg > kKerbStraightDeg) return "straighten the wheels first";
      if (!c.tilt_known) return "the tilt is not known yet";
      if (c.tilt_deg > kKerbMaxTiltDeg) return "too steep for a kerb (over 13.7 deg)";
    }
    active_ = s;
    return nullptr;
  }
  Setup active() const { return active_; }
  const Row& row_now() const { return row(active_); }

 private:
  Setup active_ = Setup::kFlat;
};

// The knees under kKneeLowPm (measured, the two knees' average): the floor comes inside the full-speed stop gap.
inline bool knees_low(uint16_t knee_pm) { return knee_pm < kKneeLowPm; }

// The Flat tilt warning this scan: over Flat's warn angle, not with the knees low (they pitch the body 7.9 deg nose
// down, so braking read 13 deg on a flat floor; the knees-low cap is slower than the warning's anyway).
inline bool flat_warn(Setup s, bool tilt_known, float tilt_deg, uint16_t knee_pm) {
  return s == Setup::kFlat && tilt_known && tilt_deg > row(s).warn_deg && !knees_low(knee_pm);
}

// The speed limit this scan: the setup's, or Slope's in Flat over the Flat warn angle, and 0.15 m/s with the knees low.
inline float speed_limit(Setup s, bool tilt_known, float tilt_deg, uint16_t knee_pm = 500) {
  float v = row(s).speed_mps;
  if (flat_warn(s, tilt_known, tilt_deg, knee_pm)) v = fminf(v, kFlatTiltCapMps);
  if (knees_low(knee_pm)) v = fminf(v, kKneeLowCapMps);
  return v;
}

// Scale both virtual wheels so the faster one stays inside the limit (keeps the turn's shape). Returns 0..1.
inline float speed_cap_factor(float left_mps, float right_mps, float limit_mps) {
  const float m = fmaxf(fabsf(left_mps), fabsf(right_mps));
  return m > limit_mps && m > 0.0f ? limit_mps / m : 1.0f;
}

// Laser floor rule (D-046, settled CP-V11b): a line under where the three front lasers' cones meet the floor, by knee
// position; a reading at 90 % of that or further is the floor, not an obstacle.
inline float floor_m(uint16_t knee_pm) {
  const float k = knee_pm > 1000 ? 1000.0f : (float)knee_pm;
  if (k < 500.0f) return kFloorLowM + k * (kFloorDriveM - kFloorLowM) / 500.0f;
  return kFloorDriveM + (k - 500.0f) * (kFloorUpM - kFloorDriveM) / 500.0f;
}
inline void floor_mask(const uint16_t in_mm[], uint16_t out_mm[], int n, uint16_t knee_pm, uint16_t far_mm) {
  const float lim = kFloorFrac * floor_m(knee_pm) * 1000.0f;
  for (int i = 0; i < n; ++i) out_mm[i] = in_mm[i] >= lim ? far_mm : in_mm[i];
}

// The kerb forward gate (E6_MOTION section 5): in Kerb, forward is refused while the tilt is over 13.7 deg before
// the front wheels touch. A touch (front laser under 80 mm, or a front wheel pushing over 1.5 A) disarms it for the
// climb; it arms again after backing up, leaving Kerb, or standing still for 1 s.
class KerbGate {
 public:
  // Returns true when forward must be refused this scan.
  bool step(bool in_kerb, float v_cmd, bool moving, bool tilt_known, float tilt_deg, uint16_t front_mm,
            float front_wheel_a, float dt) {
    if (!in_kerb || v_cmd < 0.0f) {
      touched_ = false;
      still_s_ = 0.0f;
      return false;
    }
    still_s_ = moving ? 0.0f : still_s_ + dt;
    if (still_s_ >= kKerbRearmS) touched_ = false;
    if (front_mm < kKerbTouchMm || front_wheel_a > kKerbTouchA) touched_ = true;
    if (touched_ || v_cmd <= 0.0f) return false;
    return !tilt_known || tilt_deg > kKerbMaxTiltDeg;
  }
  bool touched() const { return touched_; }

 private:
  bool touched_ = false;
  float still_s_ = 0.0f;
};

// A warning that fires once when its condition comes on, again only after it went off (a message, not a stop).
class Edge {
 public:
  bool rose(bool on) {
    const bool r = on && !was_;
    was_ = on;
    return r;
  }

 private:
  bool was_ = false;
};

// Config the drive board gets for this setup: the stall time and current limit replace the saved ones (the setup
// is not saved). The inchworm crawl uses Kerb's stall time: its wheels push against the ground while the knees move.
inline link::Config config_for(const link::Config& saved, Setup s, bool inchworm) {
  link::Config c = saved;
  const Row& r = row(inchworm ? Setup::kKerb : s);
  c.wheel_stall_ms = r.stall_ms;
  c.current_limit_ma = r.current_limit_ma;
  return c;
}

}  // namespace setups
}  // namespace rover

// Explorer 6 surface setups (CP-V8b; D-040, D-046), host-testable: the four operator-selected setups as one data
// table, the one selector every source calls, and the per-scan guards that slow, warn or stop the robot. The design
// and every starting value: product/rover/E6_MOTION.md. The simulator settles the values in CP-V11.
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

// E6_MOTION.md section 1. Labels: speeds Owner 0.50 / Calculated 0.35 / Assumption 0.25 / Owner 0.15; current
// Supplier-published (MDD3A 3 A); stall Owner 500 (D-041) / Assumption 800 / 500 / Assumption 1500; warn Design 10
// (Flat) / Owner 20. Knees stay at drive height in every setup (D-029): the setup does not move them.
constexpr Row kRows[kSetupCount] = {
    {"flat", 0.50f, r2::Steering::kSpin, 3000, 500, 10.0f, true},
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
constexpr uint16_t kKerbWarnMm = 300;         // Owner (D-046): kerb close, keep straight
constexpr uint16_t kKerbTouchMm = 80;         // Design: front laser under this = front wheels at the kerb face
constexpr float kKerbTouchA = 1.5f;           // Assumption: a front wheel over half its 3 A limit = pushing the face
constexpr float kKerbRearmS = 1.0f;           // Design: stood still this long, the kerb gate arms again
constexpr float kFloorFrac = 0.9f;            // Assumption (D-046): readings past 90 % of the floor distance ignored
constexpr float kFloorDriveM = 1.33f;         // Calculated (CP-V2b): lasers meet the floor at drive height (500)
constexpr float kFloorUpM = 0.54f;            // Calculated (CP-V2b): and with the knees fully up (1000)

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

// The speed limit this scan: the setup's, or Slope's in Flat over the Flat warn angle.
inline float speed_limit(Setup s, bool tilt_known, float tilt_deg) {
  const float v = row(s).speed_mps;
  if (s == Setup::kFlat && tilt_known && tilt_deg > row(s).warn_deg) return fminf(v, kFlatTiltCapMps);
  return v;
}

// Scale both virtual wheels so the faster one stays inside the limit (keeps the turn's shape). Returns 0..1.
inline float speed_cap_factor(float left_mps, float right_mps, float limit_mps) {
  const float m = fmaxf(fabsf(left_mps), fabsf(right_mps));
  return m > limit_mps && m > 0.0f ? limit_mps / m : 1.0f;
}

// Laser floor rule (D-046): where the three front lasers (3 deg up) meet the floor, straight between drive height
// and knees up, extrapolated below drive height; a reading at 90 % of that or further is the floor, not an obstacle.
inline float floor_m(uint16_t knee_pm) {
  const float k = knee_pm > 1000 ? 1000.0f : (float)knee_pm;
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

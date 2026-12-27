// CP-N4 (D-048): what the robot does about what the four grid sensors see (rover_floor.h). Host-testable, no hardware calls.
// It can only stop or slow the robot; nothing here ever adds motion.
//
//   Seen in the way it is about to drive  | Flat           | Rough, Slope          | Kerb
//   low thing                             | stop, 50 mm    | warn; a wall behind: stop | warn
//   floor edge                            | stop: only straight away from it is allowed (every setup)
//   unsure (drop or ramp top)             | stop           | 0.05 m/s; daylight: stop | the same
//   strong daylight                       | 0.10 m/s at most forwards (every setup)
//   sensor lost, covered, frozen          | STOP and `reset`; then, as when missing at power-up, 0.15 m/s that way
//   reverse                               | 0.25 m/s at most
#pragma once
#include "rover_floor.h"
#include "rover_safety.h"
#include "rover_setups.h"

namespace rover {
namespace lookout {

constexpr int kEyes = 4;                      // front-left, front-right, rear-left, rear-right, as the robot sees them
inline const floorlogic::Mount& mount(int k) {
  static const floorlogic::Mount* const m[kEyes] = {&floorlogic::kFrontLeft, &floorlogic::kFrontRight, &floorlogic::kRearLeft,
                                                    &floorlogic::kRearRight};
  return *m[k];
}
inline const char* eye_name(int k) {
  static const char* const n[kEyes] = {"front-left", "front-right", "rear-left", "rear-right"};
  return n[k];
}
inline const char* lost_why(int k) {
  static const char* const n[kEyes] = {"front-left floor sensor lost or covered: check it, then reset",
                                       "front-right floor sensor lost or covered: check it, then reset",
                                       "rear-left floor sensor lost or covered: check it, then reset",
                                       "rear-right floor sensor lost or covered: check it, then reset"};
  return n[k];
}

constexpr float kReverseMps = 0.25f;          // Owner (D-048)
constexpr float kBlindMps = 0.15f;            // Owner (D-048): a sensor that way is lost or missing
constexpr float kUnsureMps = 0.05f;           // Simulated (CP-N5), kept by the owner (D-048): 50 mm left at an edge met at 20 deg (0.08 left 43 mm)
constexpr float kDaylightMps = 0.10f;       // Simulated (CP-N5), kept by the owner (D-048): a dark floor in 5 klux, a 50 mm block at a tyre's outer side
constexpr float kKeepMm = 50.0f;              // Owner (D-048)
constexpr float kSpareMm = 30.0f;             // Design: for the reading's own error and the step from zone to zone
constexpr float kBrakeMmPerMps = 240.0f;      // Simulated: 120 mm from 0.50 m/s (CP-V11b)
constexpr float kLateMmPerMps = 90.0f;        // Calculated: one frame on its way (67 ms) and one scan (20 ms)
constexpr int kClearFrames = 8;               // Design: gone only after 8 clear frames (0.5 s), so a flicker frees nothing
constexpr int kAliveFrames = 8;               // Design: a lost sensor is back after 8 good frames
constexpr float kForgetTurnDeg = 3.0f;        // Design: turned this much, the floor seen before is not straight ahead any more

inline float gap_mm(float speed_mps) { return kKeepMm + kSpareMm + fabsf(speed_mps) * (kBrakeMmPerMps + kLateMmPerMps); }

inline floorlogic::Ground ground(setups::Setup s) {
  return s == setups::Setup::kFlat ? floorlogic::Ground::kFlat
                                   : (s == setups::Setup::kKerb ? floorlogic::Ground::kKerb : floorlogic::Ground::kSloped);
}

enum class Why : uint8_t { kNone, kEdge, kUnsure, kThing };
inline const char* why_text(Why w, bool rear) {
  switch (w) {
    case Why::kEdge: return rear ? "floor edge behind: only straight forward" : "floor edge ahead: only straight back";
    case Why::kUnsure: return rear ? "no floor seen behind (a drop or a ramp top): only straight forward"
                                   : "no floor seen ahead (a drop or a ramp top): only straight back";
    case Why::kThing: return rear ? "something low or a wall behind" : "something low ahead";
    default: return "";
  }
}

struct Verdict {
  Why stop = Why::kNone;
  bool rear = false;                          // which end the stop or the limit is about
  float limit_mps = 9.0f;
  bool slow_unsure = false, blind = false, warn_thing = false;
};

// Tells a message when its condition comes on, and again only after it was off for a while (a speed near 0 makes it flicker).
class Say {
 public:
  bool now(bool on, float dt_s) {
    const bool tell = on && off_s_ >= kQuietS;
    off_s_ = on ? 0.0f : off_s_ + dt_s;
    return tell;
  }

 private:
  static constexpr float kQuietS = 2.0f;      // Design
  float off_s_ = kQuietS;
};

class Lookout {
 public:
  Lookout() { for (int k = 0; k < kEyes; ++k) eye_[k].logic.set(mount(k)); }

  // fitted: the robot has these sensors (saved setting). found: which ones answered at start-up.
  void begin(bool fitted, const bool found[kEyes]) {
    on_ = fitted;
    for (int k = 0; k < kEyes; ++k) eye_[k].found = found[k];
  }
  bool on() const { return on_; }
  bool lost(int k) const { return on_ && (!eye_[k].found || eye_[k].watch.lost() || eye_[k].fault); }
  const floorlogic::Answer& last(int k) const { return eye_[k].a; }

  // Every scan: how the robot moved (m/s forward, deg/s) and the nose (deg, + up).
  void moved(float speed_mps, float turn_dps, float nose_up_deg, float dt_s) {
    const float ds = speed_mps * dt_s * 1000.0f;
    nose_ += (nose_up_deg - nose_) * dt_s / (kNoseFilterS + dt_s);
    turned_ += turn_dps * dt_s;
    for (int k = 0; k < kEyes; ++k) eye_[k].travel += k < 2 ? ds : -ds;
    if (fabsf(turned_) >= kForgetTurnDeg) {
      turned_ = 0.0f;
      for (Eye& e : eye_) e.logic.forget();
    }
  }

  // A new frame of sensor k.
  void frame(int k, const uint16_t mm[floorlogic::kZones], const bool ok[floorlogic::kZones], bool daylight, float knee_pm,
             setups::Setup s) {
    Eye& e = eye_[k];
    if (!on_ || !e.found) return;
    e.fresh = true;
    e.daylight = daylight;
    e.a = e.logic.frame(mm, ok, knee_pm, nose_, daylight, e.travel, ground(s));
    e.thing_mm -= e.travel;
    e.travel = 0.0f;
    if (e.a.kind == floorlogic::Kind::kFault) {
      e.bad = true;
      e.good = 0;
      return;
    }
    if (e.good < kAliveFrames) ++e.good;
    hold(e.a.edge, &e.edge);
    hold(e.a.unsure, &e.unsure);
    hold(e.a.thing, &e.thing);
    if (e.a.thing) {
      e.thing_mm = e.a.thing_mm;
      e.wall = e.a.over_view;
    }
    // On the middle line the pair confirm each other: one column of each, in two frames running.
    const Eye& other = eye_[k ^ 1];
    const bool both = e.a.inner + other.a.inner >= 1.5f && e.a.inner > 0 && other.a.inner > 0 && !lost(k ^ 1);
    e.middle = both ? e.middle + 1 : 0;
    if (e.middle >= 2) {
      e.thing = kClearFrames;
      e.thing_mm = fminf(e.a.thing ? e.thing_mm : 9999.0f, fminf(e.a.inner_mm, other.a.inner_mm));
    }
  }

  // Every scan: returns the sensor that was lost now (STOP and `reset`), or -1.
  int watch(float dt_s) {
    int now = -1;
    if (!on_) return now;
    for (int k = 0; k < kEyes; ++k) {
      Eye& e = eye_[k];
      if (!e.found) continue;
      const bool was = e.watch.lost() || e.fault;
      e.watch.update(e.fresh, dt_s);
      e.fresh = false;
      if (e.bad) e.fault = true;
      if (e.fault && e.good >= kAliveFrames) e.fault = false;
      e.bad = false;
      if (!was && (e.watch.lost() || e.fault)) {
        now = k;
        e.logic.reset();
        e.edge = e.unsure = e.thing = 0;
      }
    }
    return now;
  }

  // What the command (m/s forward, + = left turn) may do now. speed: measured.
  Verdict judge(setups::Setup s, float v_cmd, float turn_cmd, float speed_mps) const {
    Verdict r;
    if (!on_) return r;
    const bool flat = s == setups::Setup::kFlat;
    const bool spin = fabsf(v_cmd) < kStillMps;
    if (spin && turn_cmd == 0.0f) return r;
    for (int end = 0; end < 2; ++end) {
      const bool rear = end == 1;
      if (!spin && rear != (v_cmd < 0.0f)) continue;
      for (int k = end * 2; k < end * 2 + 2; ++k) {
        const Eye& e = eye_[k];
        if (lost(k)) {
          if (!spin) slow(&r, kBlindMps, rear), r.blind = true;
          continue;
        }
        if (e.daylight && !rear && !spin) slow(&r, kDaylightMps, false);      // in strong light it sees low things too late
        if (e.edge) stop(&r, Why::kEdge, rear);
        if (e.unsure) {
          if (flat || e.daylight) stop(&r, Why::kUnsure, rear);
          else if (!spin) slow(&r, kUnsureMps, rear), r.slow_unsure = true;
        }
        if (e.thing && !spin) {               // beside a thing it may still turn on the spot, as with the lasers
          const bool guard = flat || (rear && e.wall && s != setups::Setup::kKerb);
          if (!guard) r.warn_thing = true, r.rear = r.stop == Why::kNone ? rear : r.rear;
          else if (e.thing_mm - e.travel < gap_mm(speed_mps)) stop(&r, Why::kThing, rear);
        }
      }
      if (rear && !spin) slow(&r, kReverseMps, true);
    }
    return r;
  }

 private:
  static constexpr float kNoseFilterS = 0.1f; // Design: bumps out, a climb in
  static constexpr float kStillMps = 0.005f;
  struct Eye {
    floorlogic::Sensor logic;
    floorlogic::Answer a;
    safety::SensorWatch watch;
    bool found = false, fresh = false, bad = false, fault = false, daylight = false, wall = false;
    int edge = 0, unsure = 0, thing = 0, middle = 0, good = 0;            // frames left before it counts as gone
    float thing_mm = 9999, travel = 0;                        // travel: driven towards where it looks since its last frame
  };
  static void hold(bool seen, int* n) { *n = seen ? kClearFrames : (*n > 0 ? *n - 1 : 0); }
  static void slow(Verdict* r, float lim, bool rear) {
    if (lim < r->limit_mps) r->limit_mps = lim, r->rear = r->stop == Why::kNone ? rear : r->rear;
  }
  static void stop(Verdict* r, Why w, bool rear) {
    if (r->stop == Why::kNone || (int)w < (int)r->stop) r->stop = w, r->rear = rear;   // the most serious reason is told
  }

  Eye eye_[kEyes];
  bool on_ = false;
  float nose_ = 0, turned_ = 0;
};

}  // namespace lookout
}  // namespace rover

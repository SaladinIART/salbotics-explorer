// CP-N3 (D-048): the floor logic for the v1.1 grid sensors (VL53L5CX, 8 x 8 distances). Host-testable, no hardware calls.
// It only says what one sensor sees. Stopping, slowing and warning are the firmware's rules (CP-N4).
//
// How it reads a frame. Each of the 8 columns is walked outwards from the tyre's contact point, nearest zone first. The floor
// may bend by up to kConeDeg from one zone to the next (a 20 deg ramp starting or ending, plus a little). So from the last
// floor point there is a cone of places where the floor can be:
//   above the cone  -> a thing (a foot, a block, a wall)
//   inside it       -> floor, and the walk goes on from there
//   below it        -> an edge
//   no answer at all, although even the steepest allowed ramp would have answered        -> an edge
//   no answer, a level floor would have answered but a ramp going down might not have    -> unsure: slow down, look again
//   no answer, and a level floor would not have answered either                          -> out of reach, no news
// Two columns side by side and two frames running must agree.
#pragma once
#include <math.h>
#include <stdint.h>

namespace rover {
namespace floorlogic {

constexpr int kN = 8, kZones = 64;            // zone 0 = top left of the scene, row by row (the driver undoes the lens flip)

constexpr float kConeDeg = 23.0f;             // Design: 20 deg ramps (Owner, D-048 pass limit) + 3 deg for a bracket and the knees
constexpr float kFlatConeDeg = 10.0f;          // Design: in Flat the floor may rise less, so a 50 mm block is told sooner
constexpr float kThingMm = 13.0f;             // Simulated: in Flat, a zone only partly on a 50 mm block reads less than 50
constexpr float kThingSlopedMm = 32.0f;       // Simulated: elsewhere it only warns, so ramps and 30 mm stones should stay quiet
constexpr float kDropMm = 50.0f;              // Design: a step down smaller than this is not an edge (the same 50 mm as a thing)
constexpr float kNoiseShare = 2.1f;          // Simulated: and this many standard deviations of the reading on top
constexpr float kZeroMaxMm = 12.0f;           // Design: a zone may learn at most this much of its own error (a quarter of a 50 mm block)
constexpr float kZeroRate = 0.05f;            // Design: learnt over about 20 frames (1.3 s)
constexpr int kZeroFrames = 45;               // Design: until then (3 s) the test for things is blunter
constexpr float kPauseDeg = 22.0f;            // Simulated: a 20 deg ramp reads 20, a 150 mm kerb climb 26: over this, no edge check
constexpr float kKerbPauseDeg = 11.0f;        // Simulated: in Kerb it rests earlier, as the climb passes through 12 to 26 deg
constexpr float kHalfWidthMm = 300.0f;        // Calculated: half the robot (275 mm) + 25 mm; what lies outside is passed, not hit
constexpr float kOwnPartsMm = 180.0f;        // Simulated (CP-N5): beside this and behind the tyres' face is our own tyre (steered, knees low)
constexpr int kRearMask = 2;                 // Simulated (CP-N5): our own frame fills the rear sensors' top outer corner (row + column up to this)
constexpr uint16_t kCoveredMm = 80;           // Calculated: the tyres reach 110 mm past the sensor, so nothing real is this near
constexpr int kCoveredZones = 16;             // Design: a quarter of the view
constexpr int kFrozenFrames = 5;              // Design: 5 identical frames (0.33 s at 15 Hz); real readings always flicker
constexpr float kSureSignal = 1.1f;           // Design: "would have answered" = 10 % more light than the sensor needs
constexpr float kNewFloorSignal = 1.6f;       // Design: before a zone has shown that it sees this floor, 60 % more
constexpr float kSeenRate = 0.1f;             // Design: a zone has shown it after about 16 frames (1 s) of floor
constexpr float kSeenEnough = 0.8f;
constexpr float kSeenLostMm = 1000.0f;        // Design: and it forgets that over 1 m of driving without an answer (a darker floor)
constexpr float kContactMm = 65.0f;           // CAD: the tyre touches the floor one radius behind its front

struct Mount {                                // Simulated best places (CP-N2); the real brackets are CP-N6
  float ahead_mm, left_mm, up_mm;             // from the body's centre towards the way it looks, to ITS left, from the floor
  float yaw_deg, pitch_deg;                   // + = to its left, + = down
  bool rear;
};
constexpr Mount kFrontLeft = {200, 20, 225, 27, 30.0f, false}, kFrontRight = {200, -20, 225, -27, 30.0f, false};
// Named from the robot's seat: its rear-left sensor sits on the right of the way it looks.
constexpr Mount kRearLeft = {190, -30, 195, -25, 35.0f, true}, kRearRight = {190, 30, 195, 25, 35.0f, true};

// Where the body sits by knee position 0, 500, 1000 (Simulated, CP-N2 poses; straight lines between).
struct Stance { float nose_down_deg, up_mm, tyre_front_mm, tyre_rear_mm; };
constexpr Stance kStance[3] = {{7.93f, -31.8f, 351.0f, 293.7f}, {0.16f, 0.0f, 315.9f, 304.8f}, {-6.86f, 29.9f, 276.0f, 311.1f}};
inline Stance stance(float knee_pm) {
  const float k = knee_pm < 0 ? 0 : knee_pm > 1000 ? 1000 : knee_pm;
  const int i = k < 500 ? 0 : 1;
  const float f = k / 500.0f - i;
  const Stance &a = kStance[i], &b = kStance[i + 1];
  return {a.nose_down_deg + f * (b.nose_down_deg - a.nose_down_deg), a.up_mm + f * (b.up_mm - a.up_mm),
          a.tyre_front_mm + f * (b.tyre_front_mm - a.tyre_front_mm), a.tyre_rear_mm + f * (b.tyre_rear_mm - a.tyre_rear_mm)};
}

enum class Ground : uint8_t { kFlat, kSloped, kKerb };  // the setup: Flat; Rough and Slope; Kerb

enum class Kind : uint8_t { kFloor, kUnsure, kThing, kEdge, kFault };
inline const char* kind_name(Kind k) {
  static const char* const n[] = {"floor", "unsure", "low thing", "floor edge", "sensor fault"};
  return n[(int)k];
}

struct Answer {
  Kind kind = Kind::kFloor;                   // the most serious of what is seen: fault, edge, thing, unsure, floor
  bool edge = false, thing = false, unsure = false;
  float edge_mm = 9999, thing_mm = 9999, unsure_mm = 9999;  // from the leading tyre; an edge: the last floor seen before it
  float top_mm = 0;                           // the highest point seen on the thing
  bool over_view = false;                     // the thing goes on above the view: its height is not known (a wall?)
  bool paused = false;                        // the nose is well up: the edge check rests
  // The middle line is seen by one column of each sensor of a pair: together they are the two that must agree (rover_lookout.h).
  float inner = 0, inner_mm = 9999;           // how clearly the column next to the middle sees a thing (1 = just enough), and where
};

class Sensor {
 public:
  explicit Sensor(const Mount& m = kFrontLeft) { set(m); }

  void set(const Mount& m) {
    m_ = m;
    const float p = rad(m.pitch_deg), y = rad(m.yaw_deg), t = tanf(rad(22.5f));
    for (int r = 0; r < kN; ++r)
      for (int c = 0; c < kN; ++c) {
        const float up = t * (1 - (r + 0.5f) / 4), left = t * (1 - (c + 0.5f) / 4);
        const float x = cosf(p) + up * sinf(p), z = -sinf(p) + up * cosf(p);
        ux_[r][c] = x * cosf(y) - left * sinf(y);             // where the zone looks, for 1 mm of reported distance
        uy_[r][c] = x * sinf(y) + left * cosf(y);
        uz_[r][c] = z;
        const float a = fabsf(r - 3.5f), b = fabsf(c - 3.5f);
        out_[r][c] = (sqrtf(a * a + b * b) - 0.7071f) / (4.9497f - 0.7071f);  // 0 inner zones, 1 corner zones
      }
    reset();
  }

  void reset() {
    for (int i = 0; i < kZones; ++i) zero_[i] = seen_[i] = 0;
    learnt_ = 0;
    same_ = 0; have_ = false; was_edge_ = was_thing_ = was_unsure_ = 0;
    forget();
  }

  // The robot turned or was moved: the floor seen before is no longer straight ahead.
  void forget() {
    for (int c = 0; c < kN; ++c) known_x_[c] = -9999, known_z_[c] = 0;
  }

  // One new frame. mm: distance straight ahead of the sensor; ok: the chip calls the zone's reading good.
  // knee_pm: measured, the two knees' average. nose_up_deg: against gravity, + = nose up. daylight: strong ambient light.
  // travel_mm: driven towards where it looks since the last frame. ground: the setup.
  Answer frame(const uint16_t mm[kZones], const bool ok[kZones], float knee_pm, float nose_up_deg, bool daylight,
               float travel_mm, Ground ground) {
    Answer a;
    if (broken(mm, ok)) {
      a.kind = Kind::kFault;
      return a;
    }
    const Stance s = stance(knee_pm);
    const float th = rad(m_.rear ? -s.nose_down_deg : s.nose_down_deg), ct = cosf(th), st = sinf(th);
    tyre_ = m_.rear ? s.tyre_rear_mm : s.tyre_front_mm;
    x0_ = m_.ahead_mm * ct + m_.up_mm * st - tyre_;
    z0_ = -m_.ahead_mm * st + m_.up_mm * ct + s.up_mm;
    a.paused = (m_.rear ? -nose_up_deg : nose_up_deg) > (ground == Ground::kKerb ? kKerbPauseDeg : kPauseDeg);

    rise_ = tanf(rad(ground == Ground::kFlat ? kFlatConeDeg : kConeDeg));
    travel_ = fmaxf(travel_mm, 0.0f);
    learn_ = ground == Ground::kFlat;         // only there is the tyres' plane the floor ahead
    if (learn_ && learnt_ < kZeroFrames) ++learnt_;
    bump_ = learn_ ? kThingMm : kThingSlopedMm;
    share_ = kNoiseShare * (1.0f + 2.5f * (1.0f - (float)learnt_ / kZeroFrames));
    Column col[kN];
    for (int c = 0; c < kN; ++c) {
      known_x_[c] -= travel_mm;
      col[c] = walk(mm, ok, c, ct, st, daylight);
    }
    uint8_t e = 0, t = 0, u = 0;               // one bit a pair of columns
    for (int c = 0; c + 1 < kN; ++c) {        // two columns side by side
      const Column &p = col[c], &q = col[c + 1];
      if (p.thing && q.thing && p.over_floor + q.over_floor >= 2.0f) {
        t |= 1 << c;
        a.thing_mm = fminf(a.thing_mm, fminf(p.thing_mm, q.thing_mm));
        a.top_mm = fmaxf(a.top_mm, fmaxf(p.top_mm, q.top_mm));
        a.over_view = a.over_view || (p.over && q.over);
      }
      if (a.paused) continue;
      if (p.edge && q.edge) {
        e |= 1 << c;
        a.edge_mm = fminf(a.edge_mm, fminf(p.edge_mm, q.edge_mm));
      }
      if ((p.edge || p.unsure) && (q.edge || q.unsure)) {
        u |= 1 << c;
        a.unsure_mm = fminf(a.unsure_mm, fminf(p.edge_mm, q.edge_mm));
      }
    }
    const Column& in = col[m_.yaw_deg > 0 ? kN - 1 : 0];      // the column next to the robot's middle line
    if (in.thing) a.inner = in.over_floor, a.inner_mm = in.thing_mm;
    a.edge = again(e, was_edge_);             // two frames running, in the same place
    a.thing = again(t, was_thing_);
    a.unsure = again(u, was_unsure_);
    was_edge_ = e, was_thing_ = t, was_unsure_ = u;
    a.kind = a.edge ? Kind::kEdge : a.thing ? Kind::kThing : a.unsure ? Kind::kUnsure : Kind::kFloor;
    return a;
  }

 private:
  struct Column {
    bool thing = false, edge = false, unsure = false, over = false;
    float thing_mm = 9999, edge_mm = 9999, top_mm = 0;
    float over_floor = 0;                     // how clearly it stands out: 1 = just enough, averaged over two columns
  };
  static bool again(uint8_t now, uint8_t before) { return now & (before | before << 1 | before >> 1); }
  static float rad(float d) { return d * 0.017453293f; }

  bool broken(const uint16_t mm[kZones], const bool ok[kZones]) {
    int covered = 0, good = 0, same = 0;
    for (int i = 0; i < kZones; ++i) {
      good += ok[i];
      covered += ok[i] && mm[i] < kCoveredMm;
      same += have_ && ok[i] == last_ok_[i] && (!ok[i] || mm[i] == last_[i]);
      last_[i] = mm[i], last_ok_[i] = ok[i];
    }
    have_ = true;
    same_ = (same == kZones && good > 0) ? same_ + 1 : 0;     // nothing answers at all: that is an edge, not a frozen frame
    return covered >= kCoveredZones || same_ >= kFrozenFrames - 1;
  }

  // Light back from a dark grey floor met at sin_inc, over what this zone needs (ST's guaranteed ranges, table 20).
  float signal(int r, int c, float dist_mm, float len, float sin_inc, bool daylight) const {
    const float reach = daylight ? 600.0f - 200.0f * out_[r][c] : 900.0f - 300.0f * out_[r][c];
    const float slant = dist_mm * len;
    return sin_inc * reach * reach * (len * len * len) / (slant * slant);
  }

  Column walk(const uint16_t mm[kZones], const bool ok[kZones], int c, float ct, float st, bool daylight) {
    static const float kSlope = tanf(rad(kConeDeg)), kCosCone = cosf(rad(kConeDeg));
    Column k;
    float ax = -kContactMm, az = 0;           // the last floor point; first the tyre's contact point
    float gx = ax, gz = 0;                    // the last point things are measured from; in Flat it never climbs a slope
    for (int r = kN - 1; r >= 0; --r) {       // the bottom row looks nearest
      const float dx = ux_[r][c] * ct + uz_[r][c] * st, dz = -ux_[r][c] * st + uz_[r][c] * ct, dy = uy_[r][c];
      const float len = sqrtf(dx * dx + dy * dy + dz * dz);
      const int i = r * kN + c;
      if (m_.rear && r + (m_.yaw_deg > 0 ? c : kN - 1 - c) <= kRearMask) break;   // masked, like a light curtain's corner
      if (ok[i]) {
        const float q = mm[i], x = x0_ + dx * q, z_raw = z0_ + dz * q, z = z_raw - zero_[i];
        if (fabsf(m_.left_mm + dy * q) > kHalfWidthMm) break; // beside the robot from here on
        const float sd = (daylight ? 0.044f : 0.02f) * q * fabsf(dz) / len;            // 1 sigma of the reading, as height
        if (x < 0 && z > bump_ && fabsf(m_.left_mm + dy * q) > kOwnPartsMm) break;
        const float run = fmaxf(x - ax, 0.0f);
        float rx = gx, rz = gz;               // the floor seen a moment ago may reach nearer to it than this frame's last zone
        if (known_x_[c] > gx && known_x_[c] < x && (!learn_ || known_z_[c] < kZeroMaxMm)) rx = known_x_[c], rz = known_z_[c];
        const float over = (z - rz - fmaxf(x - rx, 0.0f) * rise_) / (bump_ + share_ * sd);
        if (over > 0.5f && over > k.over_floor) {
          k.thing = true;
          k.over_floor = over;
          k.thing_mm = x;
          k.top_mm = fmaxf(k.top_mm, z);
          k.over = r == 0;
          for (int up = r - 1; up >= 0 && !k.over; --up) {    // how far up does it go
            if (!ok[up * kN + c]) break;
            const float q2 = mm[up * kN + c], x2 = x0_ + q2 * (ux_[up][c] * ct + uz_[up][c] * st);
            const float z2 = z0_ + q2 * (-ux_[up][c] * st + uz_[up][c] * ct);
            if (x2 > x + 150.0f) break;
            k.top_mm = fmaxf(k.top_mm, z2);
            k.over = up == 0;
          }
          if (over >= 1.0f) break;            // behind it is its shadow
        }
        if (over > 0.5f) continue;            // half sure: the next zone may tell
        if (z < -kDropMm && z - az < -(run * kSlope + 5.0f + 3 * sd)) {
          k.edge = true;
          k.edge_mm = ax;
          break;
        }
        if (learn_ && fabsf(z_raw) < 2 * kZeroMaxMm)          // like zeroing an analogue input, slowly and capped
          zero_[i] = fmaxf(-kZeroMaxMm, fminf(kZeroMaxMm, zero_[i] + kZeroRate * (z_raw - zero_[i])));
        if (fabsf(z_raw) < 2 * kZeroMaxMm) seen_[i] += kSeenRate * (1.0f - seen_[i]);
        ax = x, az = z;
        if (!learn_ || z < kZeroMaxMm) gx = x, gz = z;
        if (x >= known_x_[c]) known_x_[c] = x, known_z_[c] = z;
        continue;
      }
      if (dz >= -0.05f) break;                // looks over the horizon
      const float far_level = (az - z0_) / dz;                // where this zone meets a level floor through the last point
      if (fabsf(m_.left_mm + dy * far_level) > kHalfWidthMm) break;
      const bool seen = seen_[i] >= kSeenEnough;              // it has answered on this floor until now
      seen_[i] = fmaxf(0.0f, seen_[i] - travel_ / kSeenLostMm * (1.0f - kSeenEnough));
      if (signal(r, c, far_level, len, -dz / len, daylight) < (seen ? kSureSignal : kNewFloorSignal)) break;  // out of reach
      // the steepest allowed ramp, starting right at the last floor point: z = az - slope * (x - ax)
      if (known_x_[c] > ax) ax = known_x_[c], az = known_z_[c];  // floor seen a moment ago, now nearer by the way driven
      const float den = dz + kSlope * dx, far_ramp = den < -0.01f ? (az + kSlope * (ax - x0_) - z0_) / den : 1e6f;
      const float sin_ramp = (-dz * kCosCone - dx * sinf(rad(kConeDeg))) / len;
      k.edge_mm = ax;
      if (sin_ramp > 0 && signal(r, c, far_ramp, len, sin_ramp, daylight) >= kSureSignal) {
        k.edge = true;
        break;
      }
      k.unsure = true;
      break;
    }
    return k;
  }

  Mount m_;
  float ux_[kN][kN], uy_[kN][kN], uz_[kN][kN], out_[kN][kN];
  float known_x_[kN], known_z_[kN];           // the furthest floor seen in each column
  float x0_ = 0, z0_ = 0, tyre_ = 0, rise_ = 0, share_ = kNoiseShare, bump_ = kThingMm;
  float zero_[kZones] = {};                   // what each zone reads over a level floor, mm of height
  float seen_[kZones] = {};                   // 0..1: has this zone been seeing the floor lately
  float travel_ = 0;
  int learnt_ = 0;
  bool learn_ = false;
  uint16_t last_[kZones] = {};
  bool last_ok_[kZones] = {};
  bool have_ = false;
  uint8_t was_edge_ = 0, was_thing_ = 0, was_unsure_ = 0;
  int same_ = 0;
};

}  // namespace floorlogic
}  // namespace rover

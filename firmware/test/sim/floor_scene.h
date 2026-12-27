// Hand-made scenes for the floor logic's host tests (CP-N3, CP-N4): simple height profiles seen by one ray a zone.
#pragma once
#include <math.h>

#include "rover_floor.h"

namespace scene {
using namespace rover::floorlogic;

typedef float (*Height)(float x, float y);    // height over the plane the robot stands on; x from the leading tyre, mm
inline float g_at = 200;                      // where the thing, edge or ramp starts
inline float level(float, float) { return 0; }
inline float block50(float x, float y) { return x > g_at && x < g_at + 250 && fabsf(y - 100) < 60 ? 50 : 0; }
inline float block100(float x, float y) { return 2 * block50(x, y); }
inline float at_track_edge(float x, float y) { return x > g_at && x < g_at + 250 && fabsf(y - 280) < 50 ? 50 : 0; }
inline float own_tyre(float x, float y) { return x > -90 && x < -10 && fabsf(y) > 200 && fabsf(y) < 290 ? 110 : 0; }
inline float beside(float x, float y) { return x > g_at && fabsf(y - 420) < 60 ? 200 : 0; }
inline float wall(float x, float) { return x > g_at ? 1000 : 0; }
inline float cliff(float x, float) { return x > g_at ? -1000 : 0; }
inline float down20(float x, float) { return x > g_at ? -(x - g_at) * 0.364f : 0; }
inline float up8(float x, float) { return x > g_at ? (x - g_at) * 0.141f : 0; }
inline float up20(float x, float) { return x > g_at ? (x - g_at) * 0.364f : 0; }

struct Frame { uint16_t mm[kZones]; bool ok[kZones]; };
inline int g_flicker = 0;

// One ray a zone, answered only when enough light comes back from a dark grey floor (as in sim/e6_grid.py).
inline Frame look(const Mount& m, Height h, float knee, bool sun) {
  Frame f;
  const Stance s = stance(knee);
  const float d2r = 0.0174533f, th = (m.rear ? -s.nose_down_deg : s.nose_down_deg) * d2r, t = tanf(22.5f * d2r);
  const float p = m.pitch_deg * d2r, y = m.yaw_deg * d2r;
  const float ox = m.ahead_mm * cosf(th) + m.up_mm * sinf(th) - (m.rear ? s.tyre_rear_mm : s.tyre_front_mm);
  const float oz = -m.ahead_mm * sinf(th) + m.up_mm * cosf(th) + s.up_mm;
  ++g_flicker;
  for (int i = 0; i < kZones; ++i) {
    const float up = t * (1 - (i / 8 + 0.5f) / 4), left = t * (1 - (i % 8 + 0.5f) / 4);
    const float a = cosf(p) + up * sinf(p), c = -sinf(p) + up * cosf(p);
    const float bx = a * cosf(y) - left * sinf(y), dy = a * sinf(y) + left * cosf(y);
    const float dx = bx * cosf(th) + c * sinf(th), dz = -bx * sinf(th) + c * cosf(th), len = sqrtf(dx * dx + dy * dy + dz * dz);
    f.mm[i] = 0, f.ok[i] = false;
    for (float q = 100; q < 2000; q += 1) {
      const float x = ox + dx * q, yy = m.left_mm + dy * q, z = oz + dz * q;
      if (z > h(x, yy)) continue;
      const float back = h(x - dx * 3, yy);   // a face if the profile jumped, else a slope
      const float rise = (h(x, yy) - back) / (dx * 3);
      const float sin_inc = fabsf(rise) > 3 ? dx / len : (dx * rise - dz) / sqrtf(1 + rise * rise) / len;
      const float ry = i / 8 - 3.5f, rx = i % 8 - 3.5f, out = (sqrtf(rx * rx + ry * ry) - 0.7071f) / 4.2426f;
      const float reach = sun ? 600 - 200 * out : 900 - 300 * out;
      f.ok[i] = sin_inc * reach * reach * len / (q * q) >= 1;
      f.mm[i] = f.ok[i] ? (uint16_t)(q + (g_flicker * 7 / 4 + i) % 2) : 0;   // differs from call to call, also with 4 sensors in turn
      break;
    }
  }
  return f;
}

}  // namespace scene

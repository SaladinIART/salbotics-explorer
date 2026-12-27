// C interface to rover_floor.h for sim/e6_floor.py (CP-N3): one call reads a whole recorded drive.
#include "rover_floor.h"
using namespace rover::floorlogic;
extern "C" __declspec(dllexport) void floor_run(int which, int n, const uint16_t* mm, const uint8_t* ok, const float* knee,
                                                const float* nose_up, const float* travel, int daylight, int ground, float* out) {
  static const Mount kM[4] = {kFrontLeft, kFrontRight, kRearLeft, kRearRight};
  Sensor s(kM[which]);
  for (int i = 0; i < n; ++i) {
    bool good[kZones];
    for (int z = 0; z < kZones; ++z) good[z] = ok[i * kZones + z] != 0;
    const Answer a = s.frame(mm + i * kZones, good, knee[i], nose_up[i], daylight != 0, travel[i], (Ground)ground);
    const float v[9] = {(float)a.kind, (float)a.edge, a.edge_mm, (float)a.thing, a.thing_mm, a.top_mm, (float)a.unsure, a.unsure_mm,
                        (float)(a.over_view + 2 * a.paused)};
    for (int k = 0; k < 9; ++k) out[i * 9 + k] = v[k];
  }
}

// C interface to the lidar module's logic (map_module.h) and to the robot's dashboard message (rover_web.h), for sim/sil/e6_map_link_checks.py.
#include "map_module.h"
#include "rover_web.h"
using namespace rover::mapmodule;
struct Mod {
  Parser p;
  Packer k;
  explicit Mod(uint32_t boot) : k(boot) {}
};
#define OUT extern "C" __declspec(dllexport)
OUT void* mm_new(uint32_t boot) { return new Mod(boot); }
OUT void mm_free(void* m) { delete (Mod*)m; }
// Serial bytes in, as in the module's loop(). Returns the length of the packet that became due, else 0.
OUT int mm_bytes(void* v, const uint8_t* b, int n, uint32_t now, uint8_t* out) {
  Mod* m = (Mod*)v;
  int len = 0;
  for (int i = 0; i < n; ++i) {
    if (!m->p.push(b[i])) continue;
    m->k.add(m->p.frame(), now);
    if (m->k.due(now)) {
      len = m->k.close(now, m->p.bad());
      memcpy(out, m->k.data(), len);
    }
  }
  return len;
}
OUT uint8_t mm_crc(const uint8_t* b, int n) { return crc8(b, n); }
OUT int robot_json(uint32_t t_ms, float x, float y, float th, float tilt_deg, char* out, int size) {
  rover::Telemetry t;
  t.t_ms = t_ms;
  t.x = x;
  t.y = y;
  t.th = th;
  t.tilt_deg = tilt_deg;
  t.r2 = true;
  return rover::telemetry_json(t, false, false, out, size);
}

// CP-N4: no driver yet. It says "none found", so `grid on` gives the blind limit of 0.15 m/s. CP-N7 adds the real driver.
#include "grid_sensors.h"

namespace gridhw {
void begin(bool found[4]) {
  for (int k = 0; k < 4; ++k) found[k] = false;
}
bool frame(int, uint16_t*, bool*, bool*) { return false; }
}  // namespace gridhw

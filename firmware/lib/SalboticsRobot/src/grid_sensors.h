// The four VL53L5CX grid sensors as the robot code sees them (D-048). grid_sensors.cpp is the hardware side; the simulator has
// its own (sim/sil/sil_hw.cpp).
#pragma once
#include <stdint.h>

namespace gridhw {
// Starts the sensors on brain plug J14; found[k] says which answered (front-left, front-right, rear-left, rear-right).
void begin(bool found[4]);
// A new frame of sensor k? 64 distances (mm, top left of the scene first, row by row), a "good" flag for each, and whether the
// sensor sees strong daylight.
bool frame(int k, uint16_t mm[64], bool ok[64], bool* daylight);
}  // namespace gridhw

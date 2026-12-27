// The four VL53L5CX grid sensors as the robot code sees them (D-048). grid_sensors.cpp is the hardware side; the simulator has
// its own (sim/sil/sil_hw.cpp).
#pragma once
#include <stdint.h>

namespace gridhw {
// Closes every channel of the sensors' hub. Before the lasers start: after a restart of the brain alone the hub may still be open, and then a
// floor sensor and a laser would both answer at 0x29. Harmless without a hub.
void close_hub();
// Starts the sensors on brain plug J14, about 10 s; found[k] says which answered (front-left, front-right, rear-left, rear-right).
void begin(bool found[4]);
// A new frame of sensor k? 64 distances (mm, top left of the scene first, row by row), a "good" flag for each, and whether the
// sensor sees strong daylight. Never waits: call it for k = 0 to 3 on every loop pass.
bool frame(int k, uint16_t mm[64], bool ok[64], bool* daylight);
// For the bench: sensor k's last frame again, and how much ambient light it measured (kcps per SPAD).
uint32_t last(int k, uint16_t mm[64], bool ok[64]);
}  // namespace gridhw

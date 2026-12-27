// How ST's driver reaches the sensor and waits. Written for this project (CP-N7); ST leaves this file to the user.
#pragma once
#include <stdint.h>
#include <string.h>

#define VL53L5CX_NB_TARGET_PER_ZONE 1U
// Only what the robot uses is sent over the bus: distance, status, number of targets, ambient light.
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

struct VL53L5CX_Port {                          // true = the sensor answered
  virtual ~VL53L5CX_Port() {}
  virtual bool write(uint16_t reg, const uint8_t* data, uint32_t n) = 0;
  virtual bool read(uint16_t reg, uint8_t* data, uint32_t n) = 0;
  virtual void wait_ms(uint32_t ms) = 0;
};

typedef struct {
  uint16_t address;                             // ST's functions use it; the port knows the real one
  VL53L5CX_Port* port;
  bool dead;                                    // it stopped answering: every further step fails at once
} VL53L5CX_Platform;

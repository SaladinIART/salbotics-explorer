// Rover CP-P6 (FYP Pro): 3 VL53L0X laser distance sensors, host-testable parts.
// All 3 start at I2C address 0x29. The carrier PCB's XSHUT lines (GPIO 0 and 3, open-drain) hold sensors 1 and 2
// off while each sensor in turn gets its own address (pcb/CARRIER.md, "Laser sensor start-up").
// Sensor order everywhere: 0 = front-left, 1 = front-right, 2 = front.
#pragma once
#include <math.h>
#include <stdint.h>

#include "rover_config.h"

namespace rover {

constexpr int kTofSensors = 3;
constexpr uint8_t kTofDefaultAddr = 0x29;
inline const char* tof_name(int i) {
  static const char* const kNames[kTofSensors] = {"front-left", "front-right", "front"};
  return (i >= 0 && i < kTofSensors) ? kNames[i] : "?";
}

// One step of the start-up sequence. GPIO 0 and 3 are boot pins: the firmware may only pull them low or release
// them (input, the 10k pull-up lifts XSHUT). There is deliberately no "drive high" step.
struct TofStep {
  enum class Kind : uint8_t { kPullLow, kRelease, kWaitMs, kInitAndAddress } kind;
  uint8_t pin_or_sensor;  // GPIO for pull/release, sensor index for init
  uint8_t addr;           // new address (kInitAndAddress) or wait time in ms (kWaitMs)
};

// The plan main.cpp runs at start-up. Sensor 2 (front, no XSHUT line) is addressed first while 0 and 1 are held off.
constexpr int kTofSteps = 9;
inline const TofStep* tof_startup_plan() {
  static const TofStep kPlan[kTofSteps] = {
      {TofStep::Kind::kPullLow, kTofXshutPins[0], 0},  // sensor 0 off
      {TofStep::Kind::kPullLow, kTofXshutPins[1], 0},  // sensor 1 off
      {TofStep::Kind::kWaitMs, 0, 10},
      {TofStep::Kind::kInitAndAddress, 2, kTofAddr[2]},  // only sensor 2 answers at 0x29: move it to 0x2A
      {TofStep::Kind::kRelease, kTofXshutPins[0], 0},    // sensor 0 boots at 0x29
      {TofStep::Kind::kWaitMs, 0, 10},
      {TofStep::Kind::kInitAndAddress, 0, kTofAddr[0]},  // move it to 0x2B
      {TofStep::Kind::kRelease, kTofXshutPins[1], 0},    // sensor 1 boots at 0x29: move it to 0x2C
      {TofStep::Kind::kInitAndAddress, 1, kTofAddr[1]},
  };
  return kPlan;
}

// A reading the sensor really made. 65535 is what a dead I2C read or a timeout looks like, 0 a sensor without power;
// 8190 / 8191 is a healthy "nothing within reach".
inline bool tof_believable(uint16_t mm) { return mm != 0 && mm != 65535; }

// Median of the last 3 readings, so one bad echo does not stop the robot. Errors and "out of range" (the sensor
// reports 8190 / 8191 or 65535) count as far away.
class TofFilter {
 public:
  uint16_t add(uint16_t mm) {
    if (mm == 0 || mm > kTofFarMm) mm = kTofFarMm;
    buf_[n_++ % 3] = mm;
    const uint16_t a = buf_[0], b = buf_[1], c = buf_[2];
    if (n_ < 3) return mm;
    return a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
  }
  void reset() { n_ = 0; }

 private:
  uint16_t buf_[3] = {kTofFarMm, kTofFarMm, kTofFarMm};
  uint32_t n_ = 0;
};

// Stopping gap grows with speed: kStopBaseMm plus the distance travelled in kStopTimeS.
inline float stop_distance_mm(float speed_mps) {
  return (float)kStopBaseMm + fmaxf(speed_mps, 0.0f) * kStopTimeS * 1000.0f;
}

// Obstacle check for forward motion. Side sensors look 45 deg out, so they see a wall ahead later and closer:
// they stop the robot at 70 % of the front gap. Returns the sensor index that tripped, or -1.
// front_is_load_sensor (forklift, CP-S7 owner): the front laser rides on the fork carriage and only senses the
// load, so only the two 45 deg side sensors stop the robot.
// setback_mm (CP-V11c, F1): how far the lasers sit behind the robot's front (Explorer 6's tyres: 145 mm), added to
// every sensor's gap so the gap is the clearance at the front, not at the lasers.
inline int obstacle_ahead(const uint16_t mm[kTofSensors], float speed_mps, bool moving_forward,
                          bool front_is_load_sensor = false, float setback_mm = 0.0f) {
  if (!moving_forward) return -1;
  const float gap = stop_distance_mm(speed_mps);
  if (!front_is_load_sensor && mm[2] < gap + setback_mm) return 2;
  for (int i = 0; i < 2; ++i)
    if (mm[i] < 0.7f * gap + setback_mm) return i;
  return -1;
}

}  // namespace rover

// Rover CP-P6 (FYP Pro): laser sensor start-up sequence, reading filter and obstacle stop.
#include <unity.h>

#include "rover_tof.h"

using namespace rover;

void setUp() {}
void tearDown() {}

// Simulates the 3 sensors on the bus: who answers at which address after each step.
struct Bus {
  bool off[kTofSensors] = {false, false, false};   // XSHUT low
  uint8_t addr[kTofSensors] = {kTofDefaultAddr, kTofDefaultAddr, kTofDefaultAddr};
  int pin_state[48] = {};   // 0 = floating/input (pulled high), 1 = driven low, 2 = driven high
  int answering(uint8_t a) const {
    int n = 0;
    for (int i = 0; i < kTofSensors; ++i) n += (!off[i] && addr[i] == a);
    return n;
  }
};

void test_startup_gives_every_sensor_its_own_address() {
  Bus bus;
  const TofStep* plan = tof_startup_plan();
  bool init_done[kTofSensors] = {};
  for (int i = 0; i < kTofSteps; ++i) {
    const TofStep& s = plan[i];
    switch (s.kind) {
      case TofStep::Kind::kPullLow:
        TEST_ASSERT_TRUE(s.pin_or_sensor == kTofXshutPins[0] || s.pin_or_sensor == kTofXshutPins[1]);
        bus.pin_state[s.pin_or_sensor] = 1;
        bus.off[s.pin_or_sensor == kTofXshutPins[0] ? 0 : 1] = true;
        break;
      case TofStep::Kind::kRelease:
        bus.pin_state[s.pin_or_sensor] = 0;
        bus.off[s.pin_or_sensor == kTofXshutPins[0] ? 0 : 1] = false;
        break;
      case TofStep::Kind::kWaitMs:
        TEST_ASSERT_TRUE(s.addr >= 2);   // the sensor needs about 2 ms after XSHUT rises (Assumption: 10 ms used)
        break;
      case TofStep::Kind::kInitAndAddress: {
        const int k = s.pin_or_sensor;
        TEST_ASSERT_FALSE(bus.off[k]);
        TEST_ASSERT_EQUAL_INT(1, bus.answering(kTofDefaultAddr));   // exactly one sensor at 0x29: the one we set
        TEST_ASSERT_EQUAL_UINT8(kTofDefaultAddr, bus.addr[k]);
        bus.addr[k] = s.addr;
        init_done[k] = true;
        break;
      }
    }
  }
  for (int k = 0; k < kTofSensors; ++k) {
    TEST_ASSERT_TRUE(init_done[k]);
    TEST_ASSERT_FALSE(bus.off[k]);
    TEST_ASSERT_EQUAL_UINT8(kTofAddr[k], bus.addr[k]);
    TEST_ASSERT_EQUAL_INT(1, bus.answering(kTofAddr[k]));
  }
  TEST_ASSERT_EQUAL_INT(0, bus.pin_state[0]);   // both boot pins released at the end (input)
  TEST_ASSERT_EQUAL_INT(0, bus.pin_state[3]);
}

void test_boot_pins_are_never_driven_high() {
  // There is no "drive high" step kind at all: release (input) is the only way up.
  const TofStep* plan = tof_startup_plan();
  for (int i = 0; i < kTofSteps; ++i)
    TEST_ASSERT_TRUE(plan[i].kind != TofStep::Kind::kInitAndAddress || plan[i].pin_or_sensor < kTofSensors);
  TEST_ASSERT_EQUAL_UINT8(0, kTofXshutPins[0]);
  TEST_ASSERT_EQUAL_UINT8(3, kTofXshutPins[1]);
}

void test_addresses_are_distinct_and_0x29_stays_free() {
  TEST_ASSERT_TRUE(kTofAddr[0] != kTofAddr[1] && kTofAddr[1] != kTofAddr[2] && kTofAddr[0] != kTofAddr[2]);
  for (int k = 0; k < kTofSensors; ++k) TEST_ASSERT_TRUE(kTofAddr[k] != kTofDefaultAddr);   // the floor sensors use it (CP-N6)
  for (int k = 0; k < kTofSensors; ++k) TEST_ASSERT_TRUE(kTofAddr[k] != kImuAddr && kTofAddr[k] != 0x48);  // IMU, ADS1115
}

void test_filter_takes_the_median_and_treats_errors_as_far() {
  TofFilter f;
  f.add(300);
  f.add(310);
  TEST_ASSERT_EQUAL_UINT16(300, f.add(40));       // one short echo among 300 / 310: median 300
  TEST_ASSERT_EQUAL_UINT16(310, f.add(8190));     // out of range counts as far, median of 310, 40, far
  TofFilter g;
  TEST_ASSERT_EQUAL_UINT16(kTofFarMm, g.add(0));
  TEST_ASSERT_EQUAL_UINT16(kTofFarMm, g.add(65535));
}

void test_obstacle_stop_gap_grows_with_speed() {
  TEST_ASSERT_EQUAL_FLOAT(120.0f, stop_distance_mm(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 240.0f, stop_distance_mm(0.3f));
  uint16_t clear[kTofSensors] = {1200, 1200, 1200};
  TEST_ASSERT_EQUAL_INT(-1, obstacle_ahead(clear, 0.3f, true));
  uint16_t wall[kTofSensors] = {1200, 1200, 200};
  TEST_ASSERT_EQUAL_INT(2, obstacle_ahead(wall, 0.3f, true));     // 200 mm < 240 mm at 0.3 m/s
  TEST_ASSERT_EQUAL_INT(-1, obstacle_ahead(wall, 0.0f, true));    // creeping: 200 mm > 120 mm, fine
  // CP-V11c (F1): lasers 145 mm behind the front: the gap is the clearance at the front
  TEST_ASSERT_EQUAL_INT(2, obstacle_ahead(wall, 0.0f, true, false, 145.0f));   // 200 < 265 mm: the tyre is 55 away
  TEST_ASSERT_EQUAL_INT(-1, obstacle_ahead(wall, 0.3f, false));   // reversing away: never stops
  uint16_t side[kTofSensors] = {150, 1200, 1200};
  TEST_ASSERT_EQUAL_INT(0, obstacle_ahead(side, 0.3f, true));     // 150 < 0.7 x 240
  TEST_ASSERT_EQUAL_STRING("front-left", tof_name(0));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_startup_gives_every_sensor_its_own_address);
  RUN_TEST(test_boot_pins_are_never_driven_high);
  RUN_TEST(test_addresses_are_distinct_and_0x29_stays_free);
  RUN_TEST(test_filter_takes_the_median_and_treats_errors_as_far);
  RUN_TEST(test_obstacle_stop_gap_grows_with_speed);
  return UNITY_END();
}

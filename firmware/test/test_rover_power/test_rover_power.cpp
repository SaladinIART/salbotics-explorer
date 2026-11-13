// D-025 (CP-B4): two battery packs. INA219 register maths for the motor pack, state words and the drive gate.
#include <unity.h>

#include "rover_power.h"

using namespace rover;

void setUp() {}
void tearDown() {}

void test_config_word_is_16v_range_gain8_16_samples_continuous() {
  TEST_ASSERT_EQUAL_HEX16(0x1E67, ina219::kConfig);
  TEST_ASSERT_EQUAL_HEX8(0x41, kInaAddr);
}

void test_bus_register_to_volts() {
  const uint8_t b[2] = {0x3D, 0x48};                 // 0x3D48 >> 3 = 1961 counts x 4 mV
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.844f, ina219::bus_volts(ina219::be16(b)));
  TEST_ASSERT_FALSE(ina219::overflow(0x3D48));
  TEST_ASSERT_TRUE(ina219::overflow(0x3D49));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, ina219::bus_volts(0x0000));   // motor switch off
}

void test_shunt_counts_to_amps_on_10_milliohm() {
  // 1 count = 10 uV = 1 mA through 0.01 ohm
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.001f, ina219::shunt_amps(1));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.2f, ina219::shunt_amps(8200));      // 4 motors stalled
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, ina219::shunt_amps((uint16_t)(int16_t)-500));   // braking: charge flows back
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.05f, ina219::shunt_amps(1000, 0.01f, 1.05f));       // bench calibration
}

void test_motor_switch_off_reads_as_off_not_no_battery() {
  TEST_ASSERT_EQUAL_STRING("off (motor switch)", motor_state_name(BattState::kAbsent));
  TEST_ASSERT_EQUAL_STRING("ok", motor_state_name(BattState::kOk));
}

void test_gate_needs_the_motor_pack() {
  PowerGate g;
  g.ina_present = true;
  g.control = BattState::kOk;
  g.motor = BattState::kAbsent;                       // motor switch off: robot on, nothing moves
  TEST_ASSERT_FALSE(g.motors_allowed());
  TEST_ASSERT_FALSE(g.motor_switch_on());
  g.motor = BattState::kLow;
  TEST_ASSERT_TRUE(g.motors_allowed());
  g.motor = BattState::kCutoff;
  TEST_ASSERT_FALSE(g.motors_allowed());
}

void test_gate_control_pack_on_usb_is_fine_but_cutoff_stops() {
  PowerGate g;
  g.ina_present = true;
  g.motor = BattState::kOk;
  g.control = BattState::kAbsent;                     // control switch off, ESP32 on USB: the bench may drive
  TEST_ASSERT_TRUE(g.motors_allowed());
  g.control = BattState::kCutoff;                     // the controllers are about to lose power
  TEST_ASSERT_FALSE(g.motors_allowed());
}

void test_gate_lost_monitor_stops_everything() {
  PowerGate g;
  g.ina_present = true;
  g.control = g.motor = BattState::kOk;
  g.ina_fault = true;
  TEST_ASSERT_FALSE(g.motors_allowed());
  TEST_ASSERT_FALSE(g.motor_switch_on());
}

void test_gate_without_ina_uses_the_control_pack_as_before() {
  PowerGate g;                                        // an older carrier: one pack, read on GPIO 1
  g.control = BattState::kOk;
  TEST_ASSERT_TRUE(g.motors_allowed());
  TEST_ASSERT_TRUE(g.motor_switch_on());
  g.control = BattState::kAbsent;
  TEST_ASSERT_FALSE(g.motors_allowed());
}

void test_current_filter_settles() {
  CurrentFilter f;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f, f.update(2.0f));   // first reading taken as is
  for (int i = 0; i < 50; ++i) f.update(0.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, f.value());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_config_word_is_16v_range_gain8_16_samples_continuous);
  RUN_TEST(test_bus_register_to_volts);
  RUN_TEST(test_shunt_counts_to_amps_on_10_milliohm);
  RUN_TEST(test_motor_switch_off_reads_as_off_not_no_battery);
  RUN_TEST(test_gate_needs_the_motor_pack);
  RUN_TEST(test_gate_control_pack_on_usb_is_fine_but_cutoff_stops);
  RUN_TEST(test_gate_lost_monitor_stops_everything);
  RUN_TEST(test_gate_without_ina_uses_the_control_pack_as_before);
  RUN_TEST(test_current_filter_settles);
  return UNITY_END();
}

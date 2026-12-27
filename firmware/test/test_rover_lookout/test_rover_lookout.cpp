// CP-N4 (D-048): what the robot does about what the grid sensors see (rover_lookout.h), rule by rule.
#include <unity.h>

#include "../sim/floor_scene.h"
#include "rover_lookout.h"

using namespace rover;
using namespace rover::lookout;
using namespace scene;
using setups::Setup;

void setUp() {}
void tearDown() {}

constexpr float kFrameS = 0.066f;
static const Setup kSetups[4] = {Setup::kFlat, Setup::kRough, Setup::kSlope, Setup::kKerb};

struct Rig {
  Lookout look;
  Setup setup = Setup::kFlat;
  bool sun = false;
  Height at[2] = {level, level};              // what the front and the rear pair look at
  int newly_lost = -1;
  bool silent[4] = {};
  explicit Rig(Setup s = Setup::kFlat, bool fitted = true, bool all = true) : setup(s) {
    const bool found[4] = {all, true, true, true};
    look.begin(fitted, found);
    run(60);
  }
  void run(int frames, float speed = 0) {
    for (int i = 0; i < frames; ++i) {
      for (int k = 0; k < 4; ++k) {
        if (silent[k]) continue;
        const Frame f = scene::look(mount(k), at[k / 2], 500, sun);
        look.frame(k, f.mm, f.ok, sun, 500, setup);
      }
      for (int j = 0; j < 3; ++j) {
        look.moved(speed, 0, 0, kFrameS / 3);
        const int l = look.watch(kFrameS / 3);
        if (l >= 0) newly_lost = l;
      }
    }
  }
  Verdict go(float v, float turn = 0, float speed = 0) const { return look.judge(setup, v, turn, speed); }
};

void test_without_the_sensors_nothing_changes() {
  Rig r(Setup::kFlat, false);
  r.at[0] = r.at[1] = cliff;
  g_at = 100;
  r.run(10);
  for (float v : {0.5f, -0.5f}) {
    TEST_ASSERT_TRUE(r.go(v).stop == Why::kNone);
    TEST_ASSERT_TRUE(r.go(v).limit_mps > 1);
  }
}

void test_a_clear_floor_only_limits_reverse() {
  for (Setup s : kSetups) {
    Rig r(s);
    TEST_ASSERT_TRUE(r.go(0.5f).stop == Why::kNone && r.go(0.5f).limit_mps > 1);
    TEST_ASSERT_TRUE(r.go(-0.5f).stop == Why::kNone);
    TEST_ASSERT_EQUAL_FLOAT(0.25f, r.go(-0.5f).limit_mps);
  }
}

void test_a_low_thing_stops_in_flat_and_warns_elsewhere() {
  for (Setup s : kSetups) {
    Rig r(s);
    g_at = 150;
    r.at[0] = s == Setup::kFlat ? block50 : block100;        // outside Flat 50 mm is not told (stones, ramps)
    r.run(3);
    const Verdict near = r.go(0.5f, 0, 0.5f), slow = r.go(0.2f, 0, 0.05f), back = r.go(-0.2f), spin = r.go(0, 1);
    TEST_ASSERT_EQUAL(s == Setup::kFlat, near.stop == Why::kThing);
    TEST_ASSERT_EQUAL(s != Setup::kFlat, near.warn_thing);
    TEST_ASSERT_TRUE(slow.stop == Why::kNone);                // 150 mm away and hardly moving: not yet
    TEST_ASSERT_TRUE(back.stop == Why::kNone && spin.stop == Why::kNone);
    g_at = 55;
    r.run(3);
    TEST_ASSERT_EQUAL(s == Setup::kFlat, r.go(0.2f).stop == Why::kThing);   // it may not start either
  }
}

inline float narrow(float x, float y) { return x > g_at && x < g_at + 250 && fabsf(y) < 30 ? 50 : 0; }

void test_on_the_middle_line_the_two_sensors_confirm_each_other() {
  Rig r;
  g_at = 120;
  r.at[0] = narrow;
  r.run(4);
  TEST_ASSERT_TRUE(r.go(0.5f, 0, 0.5f).stop == Why::kThing);
}

void test_a_wall_behind_stops_in_all_but_kerb() {
  for (Setup s : kSetups) {
    Rig r(s);
    g_at = 100;
    r.at[1] = wall;
    r.run(3);
    TEST_ASSERT_EQUAL(s != Setup::kKerb, r.go(-0.25f, 0, 0.25f).stop == Why::kThing);
    TEST_ASSERT_TRUE(r.go(0.25f).stop == Why::kNone);
  }
}

void test_an_edge_stops_in_every_setup_and_only_straight_away_is_allowed() {
  for (Setup s : kSetups)
    for (int end = 0; end < 2; ++end) {
      Rig r(s);
      const float to = end ? -0.1f : 0.1f;
      g_at = 80;
      r.at[end] = cliff;
      r.run(3);
      const Verdict v = r.go(to);
      TEST_ASSERT_TRUE(v.stop == Why::kEdge && v.rear == (end == 1));
      TEST_ASSERT_TRUE(r.go(0, 1).stop == Why::kEdge);        // a turn on the spot swings a tyre over it
      TEST_ASSERT_TRUE(r.go(-to).stop == Why::kNone);
    }
}

void test_unsure_stops_in_flat_and_in_daylight_and_slows_elsewhere() {
  for (Setup s : kSetups)
    for (bool sun : {false, true}) {
      Rig r(s);
      r.sun = sun;
      r.run(30);
      g_at = sun ? 150 : 300;
      r.at[0] = cliff;
      r.run(3);
      const Verdict v = r.go(0.15f);
      if (s == Setup::kFlat || sun) {
        TEST_ASSERT_TRUE(v.stop == Why::kUnsure || v.stop == Why::kEdge);
      } else {
        TEST_ASSERT_TRUE(v.stop == Why::kNone && v.slow_unsure);
        TEST_ASSERT_EQUAL_FLOAT(kUnsureMps, v.limit_mps);
      }
      TEST_ASSERT_TRUE(r.go(-0.15f).stop == Why::kNone);
    }
}

void test_strong_daylight_limits_the_speed_forwards() {
  for (Setup s : kSetups) {
    Rig r(s);
    TEST_ASSERT_TRUE(r.go(0.5f).limit_mps > 1.0f);
    r.sun = true;
    r.run(2);
    TEST_ASSERT_EQUAL_FLOAT(kDaylightMps, r.go(0.5f).limit_mps);
    TEST_ASSERT_EQUAL_FLOAT(kReverseMps, r.go(-0.5f).limit_mps);
  }
}

void test_a_flicker_frees_nothing_but_half_a_second_does() {
  Rig r(Setup::kSlope);
  g_at = 80;
  r.at[0] = cliff;
  r.run(3);
  r.at[0] = level;
  r.run(5);
  TEST_ASSERT_TRUE(r.go(0.1f).stop == Why::kEdge);
  r.run(5);
  TEST_ASSERT_TRUE(r.go(0.1f).stop == Why::kNone);
}

void test_a_lost_sensor_is_told_once_then_that_way_is_slow() {
  Rig r;
  r.silent[1] = true;
  r.run(8);
  TEST_ASSERT_EQUAL(1, r.newly_lost);
  TEST_ASSERT_TRUE(r.look.lost(1));
  TEST_ASSERT_TRUE(r.go(0.5f).blind && r.go(0.5f).stop == Why::kNone);
  TEST_ASSERT_EQUAL_FLOAT(0.15f, r.go(0.5f).limit_mps);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, r.go(-0.5f).limit_mps);
  r.newly_lost = -1;
  r.run(20);
  TEST_ASSERT_EQUAL(-1, r.newly_lost);        // not again and again, or `reset` could never win
  r.silent[1] = false;
  r.run(12);
  TEST_ASSERT_FALSE(r.look.lost(1));
}

void test_the_other_sensor_still_stops_when_one_is_lost() {
  Rig r;
  r.silent[0] = true;
  r.run(8);
  g_at = 80;
  r.at[0] = cliff;
  r.run(3);
  TEST_ASSERT_TRUE(r.go(0.15f).stop == Why::kEdge);
}

void test_missing_at_power_up_is_slow_without_a_stop() {
  Rig r(Setup::kFlat, true, false);
  TEST_ASSERT_EQUAL(-1, r.newly_lost);
  TEST_ASSERT_TRUE(r.look.lost(0));
  TEST_ASSERT_EQUAL_FLOAT(0.15f, r.go(0.5f).limit_mps);
}

void test_a_covered_sensor_is_lost() {
  Rig r;
  uint16_t mm[64];
  bool ok[64];
  for (int f = 0; f < 3 && r.newly_lost < 0; ++f) {
    for (int i = 0; i < 64; ++i) mm[i] = 25 + (i + f) % 4, ok[i] = true;
    r.look.frame(2, mm, ok, false, 500, r.setup);
    r.newly_lost = r.look.watch(0.02f);
  }
  TEST_ASSERT_EQUAL(2, r.newly_lost);
  TEST_ASSERT_EQUAL_FLOAT(0.15f, r.go(-0.5f).limit_mps);
}

void test_the_gap_leaves_50_mm_after_braking() {
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 80, gap_mm(0));
  TEST_ASSERT_TRUE(gap_mm(0.5f) >= 50 + 120 + 0.5f * 87);     // braking 120 mm + a frame and a scan late
  TEST_ASSERT_TRUE(gap_mm(-0.25f) == gap_mm(0.25f));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_without_the_sensors_nothing_changes);
  RUN_TEST(test_a_clear_floor_only_limits_reverse);
  RUN_TEST(test_a_low_thing_stops_in_flat_and_warns_elsewhere);
  RUN_TEST(test_on_the_middle_line_the_two_sensors_confirm_each_other);
  RUN_TEST(test_a_wall_behind_stops_in_all_but_kerb);
  RUN_TEST(test_an_edge_stops_in_every_setup_and_only_straight_away_is_allowed);
  RUN_TEST(test_unsure_stops_in_flat_and_in_daylight_and_slows_elsewhere);
  RUN_TEST(test_strong_daylight_limits_the_speed_forwards);
  RUN_TEST(test_a_flicker_frees_nothing_but_half_a_second_does);
  RUN_TEST(test_a_lost_sensor_is_told_once_then_that_way_is_slow);
  RUN_TEST(test_the_other_sensor_still_stops_when_one_is_lost);
  RUN_TEST(test_missing_at_power_up_is_slow_without_a_stop);
  RUN_TEST(test_a_covered_sensor_is_lost);
  RUN_TEST(test_the_gap_leaves_50_mm_after_braking);
  return UNITY_END();
}

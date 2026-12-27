// CP-N3 (D-048): the floor logic (rover_floor.h) on hand-made scenes: level, block, wall, edge, ramps, nose up, bad and
// frozen readings. The scenes are simple height profiles; the drives with noise are in sim/e6_floor.py.
#include <math.h>
#include <unity.h>

#include <initializer_list>

#include "rover_floor.h"

using namespace rover::floorlogic;

void setUp() {}
void tearDown() {}

typedef float (*Height)(float x, float y);    // height over the plane the robot stands on; x from the leading tyre, mm
static float g_at = 200;                      // where the thing, edge or ramp starts
static float level(float, float) { return 0; }
static float block50(float x, float y) { return x > g_at && x < g_at + 250 && fabsf(y - 100) < 60 ? 50 : 0; }
static float beside(float x, float y) { return x > g_at && fabsf(y - 420) < 60 ? 200 : 0; }
static float wall(float x, float) { return x > g_at ? 1000 : 0; }
static float cliff(float x, float) { return x > g_at ? -1000 : 0; }
static float down20(float x, float) { return x > g_at ? -(x - g_at) * 0.364f : 0; }
static float up8(float x, float) { return x > g_at ? (x - g_at) * 0.141f : 0; }
static float up20(float x, float) { return x > g_at ? (x - g_at) * 0.364f : 0; }

struct Frame { uint16_t mm[kZones]; bool ok[kZones]; };
static int g_flicker = 0;

// One ray a zone, answered only when enough light comes back from a dark grey floor (as in sim/e6_grid.py).
static Frame look(const Mount& m, Height h, float knee, bool sun) {
  Frame f;
  const Stance s = stance(knee);
  const float d2r = 0.0174533f, th = (m.rear ? -s.nose_down_deg : s.nose_down_deg) * d2r, t = tanf(22.5f * d2r);
  const float p = m.pitch_deg * d2r, y = m.yaw_deg * d2r;
  const float ox = m.ahead_mm * cosf(th) + m.up_mm * sinf(th) - (m.rear ? s.tyre_rear_mm : s.tyre_front_mm);
  const float oz = -m.ahead_mm * sinf(th) + m.up_mm * cosf(th) + s.up_mm;
  ++g_flicker;
  for (int i = 0; i < kZones; ++i) {
    const float up = t * (1 - (i / 8 + 0.5f) / 4), left = t * (1 - (i % 8 + 0.5f) / 4);
    const float a = cosf(p) + up * sinf(p), c = -sinf(p) + up * cosf(p);
    const float bx = a * cosf(y) - left * sinf(y), dy = a * sinf(y) + left * cosf(y);
    const float dx = bx * cosf(th) + c * sinf(th), dz = -bx * sinf(th) + c * cosf(th), len = sqrtf(dx * dx + dy * dy + dz * dz);
    f.mm[i] = 0, f.ok[i] = false;
    for (float q = 100; q < 2000; q += 1) {
      const float x = ox + dx * q, yy = m.left_mm + dy * q, z = oz + dz * q;
      if (z > h(x, yy)) continue;
      const float back = h(x - dx * 3, yy);   // a face if the profile jumped, else a slope
      const float rise = (h(x, yy) - back) / (dx * 3);
      const float sin_inc = fabsf(rise) > 3 ? dx / len : (dx * rise - dz) / sqrtf(1 + rise * rise) / len;
      const float ry = i / 8 - 3.5f, rx = i % 8 - 3.5f, out = (sqrtf(rx * rx + ry * ry) - 0.7071f) / 4.2426f;
      const float reach = sun ? 600 - 200 * out : 900 - 300 * out;
      f.ok[i] = sin_inc * reach * reach * len / (q * q) >= 1;
      f.mm[i] = f.ok[i] ? (uint16_t)(q + (g_flicker + i) % 2) : 0;
      break;
    }
  }
  return f;
}

static Answer run(Sensor& s, const Mount& m, Height h, int frames, Ground g = Ground::kFlat, float knee = 500, bool sun = false,
                  float nose_up = 0, float travel = 0) {
  Answer a;
  for (int i = 0; i < frames; ++i) {
    const Frame f = look(m, h, knee, sun);
    a = s.frame(f.mm, f.ok, knee, nose_up, sun, travel, g);
  }
  return a;
}

static const Mount kAll[4] = {kFrontLeft, kFrontRight, kRearLeft, kRearRight};

void test_level_floor_is_floor_at_every_knee_height() {
  for (const Mount& m : kAll)
    for (float knee : {0.0f, 250.0f, 500.0f, 750.0f, 1000.0f})
      for (bool sun : {false, true})
        for (Ground g : {Ground::kFlat, Ground::kSloped, Ground::kKerb}) {
          Sensor s(m);
          for (int i = 0; i < 60; ++i) TEST_ASSERT_TRUE(run(s, m, level, 1, g, knee, sun, 0, 16).kind == Kind::kFloor);
        }
}

void test_a_block_is_a_low_thing_and_two_frames_must_agree() {
  Sensor s(kFrontLeft);
  run(s, kFrontLeft, level, 60);
  g_at = 200;
  TEST_ASSERT_TRUE(run(s, kFrontLeft, block50, 1).kind == Kind::kFloor);
  const Answer a = run(s, kFrontLeft, block50, 1);
  TEST_ASSERT_TRUE(a.kind == Kind::kThing);
  TEST_ASSERT_FLOAT_WITHIN(30, 200, a.thing_mm);
  TEST_ASSERT_FLOAT_WITHIN(15, 50, a.top_mm);
  TEST_ASSERT_FALSE(a.over_view);
}

void test_standing_in_front_of_a_foot_never_makes_it_floor() {
  Sensor s(kFrontLeft);
  g_at = 150;
  run(s, kFrontLeft, level, 60);
  for (int i = 0; i < 1500; ++i) {            // 100 s
    const Answer a = run(s, kFrontLeft, block50, 1);
    if (i > 0) TEST_ASSERT_TRUE(a.kind == Kind::kThing);
  }
}

void test_a_wall_goes_on_above_the_view_and_what_is_beside_does_not_count() {
  g_at = 200;
  for (const Mount& m : kAll) {
    Sensor s(m);
    run(s, m, level, 60);
    const Answer a = run(s, m, wall, 2);
    TEST_ASSERT_TRUE(a.kind == Kind::kThing);
    TEST_ASSERT_TRUE(a.over_view);
  }
  Sensor s(kRearLeft);
  run(s, kRearLeft, level, 60);
  TEST_ASSERT_TRUE(run(s, kRearLeft, beside, 5).kind == Kind::kFloor);
}

// Drive at 0.10 m/s (about 7 mm a frame) up to an edge: first unsure, then edge, never "floor" again in between.
void test_an_edge_is_first_unsure_then_sure() {
  for (const Mount& m : kAll) {
    Sensor s(m);
    run(s, m, level, 60);
    float unsure_at = 0, edge_at = 0;
    for (g_at = 600; g_at > 40; g_at -= 7) {
      const Answer a = run(s, m, cliff, 1, Ground::kSloped, 500, false, 0, 7);
      TEST_ASSERT_FALSE(a.thing);
      if (a.unsure && !unsure_at) unsure_at = g_at;
      if (a.edge && !edge_at) edge_at = g_at;
      if (unsure_at) TEST_ASSERT_TRUE(a.edge || a.unsure);
      if (edge_at) TEST_ASSERT_TRUE(a.edge);
    }
    TEST_ASSERT_TRUE(unsure_at > 200);
    TEST_ASSERT_TRUE(edge_at > 75);           // 50 mm left + what 0.10 m/s needs to brake, for a frame that says it in time
    TEST_ASSERT_TRUE(edge_at < unsure_at);
  }
}

void test_a_20_degree_ramp_is_never_an_edge() {
  for (const Mount& m : kAll)
    for (bool sun : {false, true})
      for (float step : {7.0f, 17.0f}) {
        Sensor s(m);
        run(s, m, level, 60, Ground::kSloped, 500, sun);
        bool unsure = false;
        for (g_at = 600; g_at > 0; g_at -= step) {
          const Answer a = run(s, m, down20, 1, Ground::kSloped, 500, sun, 0, step);
          TEST_ASSERT_FALSE(a.edge);
          unsure = unsure || a.unsure;
        }
        TEST_ASSERT_TRUE(unsure);             // far off it looks like an edge: the logic must say so, not guess
        s.reset();
        run(s, m, level, 60, Ground::kSloped, 500, sun);
        for (g_at = 600; g_at > 0; g_at -= step) {
          const Answer a = run(s, m, up20, 1, Ground::kSloped, 500, sun, 0, step);
          TEST_ASSERT_FALSE(a.edge || a.thing);
        }
      }
}

void test_in_flat_a_steep_ramp_is_a_thing() {
  Sensor s(kFrontLeft);
  run(s, kFrontLeft, level, 60);
  g_at = 100;
  TEST_ASSERT_TRUE(run(s, kFrontLeft, up20, 2).kind == Kind::kThing);   // so is a shoe with a sloping toe
}

void test_in_flat_a_gentle_ramp_is_floor() {
  Sensor s(kFrontLeft);
  run(s, kFrontLeft, level, 60);
  for (g_at = 500; g_at > 0; g_at -= 17) TEST_ASSERT_FALSE(run(s, kFrontLeft, up8, 1, Ground::kFlat, 500, false, 0, 17).thing);
}

void test_the_edge_check_rests_with_the_nose_well_up() {
  g_at = 90;
  struct { Mount m; Ground g; float nose_up; bool rests; } const kCase[] = {
      {kFrontLeft, Ground::kSloped, 20, false}, {kFrontLeft, Ground::kSloped, 25, true}, {kFrontLeft, Ground::kFlat, 25, true},
      {kFrontLeft, Ground::kKerb, 9, false},    {kFrontLeft, Ground::kKerb, 13, true},   {kFrontLeft, Ground::kSloped, -25, false},
      {kRearLeft, Ground::kSloped, -25, true},  {kRearLeft, Ground::kSloped, 25, false}};
  for (const auto& c : kCase) {
    Sensor s(c.m);
    run(s, c.m, level, 60);
    const Answer a = run(s, c.m, cliff, 3, c.g, 500, false, c.nose_up);
    TEST_ASSERT_EQUAL(c.rests, a.paused);
    TEST_ASSERT_EQUAL(!c.rests, a.edge || a.unsure);
  }
}

void test_no_answer_at_all_is_an_edge_not_a_fault() {
  Sensor s(kFrontLeft);
  run(s, kFrontLeft, level, 60);
  Frame f = {};
  Answer a;
  for (int i = 0; i < 20; ++i) a = s.frame(f.mm, f.ok, 500, 0, false, 0, Ground::kFlat);
  TEST_ASSERT_TRUE(a.kind == Kind::kEdge);    // a fault may be reset and crawled on (D-048 rule 6); an edge may not
}

void test_one_mad_zone_changes_nothing() {
  Sensor s(kFrontLeft);
  run(s, kFrontLeft, level, 60);
  for (int z = 0; z < kZones; ++z)
    for (int bad = 0; bad < 3; ++bad) {
      Answer a;
      for (int i = 0; i < 3; ++i) {
        Frame f = look(kFrontLeft, level, 500, false);
        f.ok[z] = bad != 0, f.mm[z] = bad == 0 ? 0 : bad == 1 ? 150 : 1500;
        a = s.frame(f.mm, f.ok, 500, 0, false, 0, Ground::kFlat);
      }
      TEST_ASSERT_TRUE(a.kind == Kind::kFloor);
    }
}

void test_covered_and_frozen_are_faults() {
  Sensor s(kFrontLeft);
  Frame f = look(kFrontLeft, level, 500, false);
  for (int i = 1; i <= 8; ++i)
    TEST_ASSERT_EQUAL(i >= kFrozenFrames, s.frame(f.mm, f.ok, 500, 0, false, 0, Ground::kFlat).kind == Kind::kFault);
  f.mm[60] ^= 1;                              // one zone moves again: alive
  TEST_ASSERT_FALSE(s.frame(f.mm, f.ok, 500, 0, false, 0, Ground::kFlat).kind == Kind::kFault);
  for (int i = 0; i < kZones; ++i) f.ok[i] = true, f.mm[i] = 20 + i % 3;    // a hand on it
  TEST_ASSERT_TRUE(s.frame(f.mm, f.ok, 500, 0, false, 0, Ground::kFlat).kind == Kind::kFault);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_level_floor_is_floor_at_every_knee_height);
  RUN_TEST(test_a_block_is_a_low_thing_and_two_frames_must_agree);
  RUN_TEST(test_standing_in_front_of_a_foot_never_makes_it_floor);
  RUN_TEST(test_a_wall_goes_on_above_the_view_and_what_is_beside_does_not_count);
  RUN_TEST(test_an_edge_is_first_unsure_then_sure);
  RUN_TEST(test_a_20_degree_ramp_is_never_an_edge);
  RUN_TEST(test_in_flat_a_steep_ramp_is_a_thing);
  RUN_TEST(test_in_flat_a_gentle_ramp_is_floor);
  RUN_TEST(test_the_edge_check_rests_with_the_nose_well_up);
  RUN_TEST(test_no_answer_at_all_is_an_edge_not_a_fault);
  RUN_TEST(test_one_mad_zone_changes_nothing);
  RUN_TEST(test_covered_and_frozen_are_faults);
  return UNITY_END();
}

// CP-B3: crawler 2B on a wall (rover_wall.h): which way is up, the speed cap going down, the slide and fall guard.
#include <math.h>
#include <unity.h>

#include "rover_wall.h"

using namespace rover::wall;

void setUp() {}
void tearDown() {}

static Reading at(float gx, float gy, float gz) { return read(gx * kLsbPerG, gy * kLsbPerG, gz * kLsbPerG); }

void test_floor_and_wall_and_the_climb_angle() {
  TEST_ASSERT_FALSE(at(0, 0, 1).on_wall);                            // lying on the floor
  Reading r = at(1, 0, 0);                                           // nose up the wall
  TEST_ASSERT_TRUE(r.on_wall);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, r.climb_deg);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, at(0, 1, 0).climb_deg);     // nose pointing left along the wall
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 180.0f, fabsf(at(-1, 0, 0).climb_deg));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, r.along_up_g);
}

void test_half_speed_whenever_it_goes_down() {
  const Reading up = at(1, 0, 0), down = at(-1, 0, 0), floor = at(0, 0, 1);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, down_cap(up, 0.2f));                 // forward, nose up: climbing
  TEST_ASSERT_EQUAL_FLOAT(kDownSpeedFactor, down_cap(up, -0.2f));    // backing down
  TEST_ASSERT_EQUAL_FLOAT(kDownSpeedFactor, down_cap(down, 0.2f));   // nose down, forward
  TEST_ASSERT_EQUAL_FLOAT(1.0f, down_cap(down, -0.2f));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, down_cap(floor, -0.2f));
}

void test_slide_trips_after_a_tenth_of_a_second_not_on_a_bump() {
  SlideGuard g;
  const Reading ok = at(1, 0, 0.1f), slide = at(0.6f, 0, 0.1f);
  for (int i = 0; i < 4; ++i) g.update(slide, 0.02f);                // 80 ms: a bump
  TEST_ASSERT_FALSE(g.update(ok, 0.02f));
  for (int i = 0; i < 6; ++i) g.update(slide, 0.02f);                // 120 ms: sliding
  TEST_ASSERT_TRUE(g.tripped());
  TEST_ASSERT_EQUAL_STRING("sliding", g.why());
  for (int i = 0; i < 40; ++i) g.update(ok, 0.02f);
  TEST_ASSERT_TRUE(g.tripped());                                     // still within the 1 s
  for (int i = 0; i < 20; ++i) g.update(ok, 0.02f);
  TEST_ASSERT_FALSE(g.tripped());
}

void test_free_fall_trips_fast() {
  SlideGuard g;
  const Reading fall = at(0.1f, 0, 0.05f);
  g.update(fall, 0.02f);
  g.update(fall, 0.02f);
  TEST_ASSERT_TRUE(g.update(fall, 0.02f));
  TEST_ASSERT_EQUAL_STRING("falling", g.why());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_floor_and_wall_and_the_climb_angle);
  RUN_TEST(test_half_speed_whenever_it_goes_down);
  RUN_TEST(test_slide_trips_after_a_tenth_of_a_second_not_on_a_bump);
  RUN_TEST(test_free_fall_trips_fast);
  return UNITY_END();
}

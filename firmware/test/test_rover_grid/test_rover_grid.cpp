// CP-N7 (D-048): the floor sensors' start-up and reading, with the real grid_sensors.cpp, rover_grid.h and ST's driver, on a made-up I2C bus
// with a hub and four sensors that follow ST's protocol as its driver shows it. Made up from the same documents as the code: only a
// real sensor can prove that both read them right (bench checks S5.11 and S5.12).
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <unity.h>

#include <map>
#include <vector>

#include "../../lib/SalboticsRobot/src/st_vl53l5cx/vl53l5cx_class.h"
#include "rover_safety.h"
#include "../../lib/SalboticsRobot/src/st_vl53l5cx/vl53l5cx_buffers.h"

static double g_us = 0;                       // the bus's own clock
static uint32_t millis() { return (uint32_t)(g_us / 1000); }
static void delay(uint32_t ms) { g_us += 1000.0 * ms; }
struct FakeSerial {
  void println(const char*) {}
  void printf(const char*, ...) {}
};
static FakeSerial Serial;

struct Chip {
  bool there = true, loaded = false, ranging = false, sun = false;
  bool no_jump = false;                       // fault: a read from a register in the middle of a frame starts at 0 all the same
  double dies_at_us = 1e18;                   // fault: no answer from then on
  int dies_after = -1;                        // fault: no answer after this many bus jobs
  uint8_t bad_status = 5;                     // zone 9 (chip's own number) reports this
  int page = 2;
  std::vector<uint8_t> program[3];
  std::map<int, uint8_t> dci;                 // ST's parameter space, a byte each, words turned
  uint8_t ui[0x400] = {};                     // 0x2C00 to 0x2FFF
  double started_us = 0;
  uint32_t light = 0;

  void power_cut() {
    loaded = ranging = false;
    dci.clear();
    for (auto& p : program) p.clear();
  }
  bool answers() {
    if (dies_after > 0) --dies_after;
    return there && g_us < dies_at_us && dies_after != 0;
  }
  void write(int reg, const uint8_t* b, int n) {
    if (page >= 9 && page <= 11 && !(n == 1 && reg == 0x7FFF && program[page - 9].size() >= (page == 11 ? 0x5000u : 0x8000u))) {
      auto& p = program[page - 9];
      if ((int)p.size() < reg + n) p.resize(reg + n);
      memcpy(&p[reg], b, n);
      return;
    }
    if (n == 1 && reg == 0x7FFF) { page = b[0]; return; }
    if (page == 0 && reg == 0x0B && b[0] == 1) {   // the sensor's processor starts: is its program right?
      loaded = true;
      for (int i = 0, at = 0; i < 3; at += (int)program[i++].size())
        loaded = loaded && program[i].size() == (i == 2 ? 0x5000u : 0x8000u) && !memcmp(program[i].data(), VL53L5CX_FIRMWARE + at, program[i].size());
    }
    if (page != 2 || reg < 0x2C00 || reg + n > 0x3000) return;
    memcpy(ui + (reg - 0x2C00), b, n);
    if (reg + n != 0x3000) return;            // a command is complete with its last byte
    if (ui[0x3FF - 3 + 1] == 0x03 && ui[0x3FC] == 0x00) { ranging = loaded; started_us = g_us; return; }
    if (ui[0x3FF] == 0x08 && ui[0x3FD] == 0x02) {  // read a parameter
      const uint8_t* c = ui + 0x400 - 12;
      const int idx = c[0] << 8 | c[1], size = c[2] << 4 | c[3] >> 4;
      uint8_t* out = ui + 4;
      memcpy(out, c, 4);
      for (int i = 0; i < size; ++i) out[4 + i] = dci.count(idx + i) ? dci[idx + i] : 0;
      return;
    }
    const int total = (ui[0x3FE] << 8 | ui[0x3FF]) + 4;   // write one: header, data, 8 bytes of tail
    if (total < 13 || total > 0x3F0) return;
    const uint8_t* c = ui + 0x400 - total;
    const int idx = c[0] << 8 | c[1], size = c[2] << 4 | c[3] >> 4;
    if (size == total - 12)
      for (int i = 0; i < size; ++i) dci[idx + i] = c[4 + i];
  }
  uint32_t param(int idx) { return (uint32_t)dci[idx] << 24 | dci[idx + 1] << 16 | dci[idx + 2] << 8 | dci[idx + 3]; }
  int frame_no() { return ranging ? (int)((g_us - started_us) / (1e6 / 15)) : 0; }

  // The scene: place p (0 = top left) is 300 + 10 p mm away, plus the frame's number, so mixed-up zones and mixed frames show.
  static int scene(int p, int frame) { return 300 + 10 * p + frame % 8; }
  std::vector<uint8_t> frame() {
    const int no = frame_no();
    std::vector<uint8_t> f;
    auto put = [&](uint32_t w) { for (int s = 24; s >= 0; s -= 8) f.push_back((uint8_t)(w >> s)); };
    f = {(uint8_t)(no == 0 ? 255 : (no - 1) % 255), 5, 5, 0x10};
    while (f.size() < 16) f.push_back(0);
    const uint32_t on = param(0xCD68);
    for (int i = 0; i < 12; ++i) {
      if (!(on >> i & 1)) continue;
      const uint32_t h = param(0xCD78 + 4 * i);
      const int type = h & 15, size = h >> 4 & 0xFFF, idx = h >> 16;
      put(h);
      std::vector<uint8_t> d(type > 1 && type < 13 ? type * size : size, 0);
      for (int z = 0; z < 64; ++z) {
        const int place = z / 8 * 8 + 7 - z % 8;   // the lens turns the picture: zone 0 looks at the top right
        const int mm4 = scene(place, no) * 4;
        if (idx == VL53L5CX_NB_TARGET_DETECTED_IDX) d[z] = z == 11 ? 0 : 1;           // zone 11: no target
        if (idx == VL53L5CX_TARGET_STATUS_IDX) d[z] = z == 9 ? bad_status : 5;
        if (idx == VL53L5CX_DISTANCE_IDX) d[2 * z] = mm4 & 255, d[2 * z + 1] = mm4 >> 8;
        if (idx == VL53L5CX_DISTANCE_IDX && z == 13) d[2 * z] = 0xF0, d[2 * z + 1] = 0xFF;   // zone 13: a negative distance
        if (idx == VL53L5CX_AMBIENT_RATE_IDX) for (int b = 0; b < 4; ++b) d[4 * z + b] = (uint8_t)(light * 2048 >> 8 * b);
      }
      for (size_t k = 0; k + 3 < d.size(); k += 4) f.insert(f.end(), {d[k + 3], d[k + 2], d[k + 1], d[k]});
    }
    while ((uint32_t)f.size() < param(0xCD60)) f.push_back(0);
    return f;
  }
  uint8_t read(int reg) {
    if (page == 0) return reg == 0 ? 0xF0 : reg == 1 ? 0x02 : reg == 6 ? !loaded : 0;
    if (page == 1) return reg == 0x21 ? 0x10 : 0;
    if (reg >= 0x2C00 && reg < 0x2C04) return reg == 0x2C00 ? 2 : reg == 0x2C01 ? 3 : 0;
    if (reg >= 0x2C00 && reg < 0x3000) return ui[reg - 0x2C00];
    if (!ranging) return 0;
    if (cache_no_ != frame_no() || cache_.empty()) cache_ = frame(), cache_no_ = frame_no();
    return reg < (int)cache_.size() ? cache_[reg] : 0;
  }
  int at = 0;

 private:
  std::vector<uint8_t> cache_;
  int cache_no_ = -1;
};

// The ESP32's Wire: 128 byte buffers, and endTransmission(false) sends nothing yet: the read does it all, and is where a missing device shows.
struct FakeWire {
  Chip chip[4];
  bool hub_there = true;
  int stuck = -1;                             // this chip's branch hangs the bus: 50 ms until the ESP32 gives up
  uint8_t open = 0x0F;                        // as after a restart of the brain alone
  int clashes = 0;
  double busy_us = 0;

  void beginTransmission(uint8_t a) { addr_ = a; tx_.clear(); }
  size_t write(uint8_t b) { if (tx_.size() < 128) tx_.push_back(b); return 1; }
  size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; ++i) write(b[i]); return n; }
  uint8_t endTransmission(bool stop = true) {
    if (!stop) { pending_ = true; return 0; }
    spend((int)tx_.size() + 1);
    if (addr_ == 0x71) {
      if (!hub_there) return 2;
      open = tx_[0];
      return 0;
    }
    Chip* c = who();
    if (!c) return 2;
    const int reg = tx_[0] << 8 | tx_[1];
    if (tx_.size() > 2) c->write(reg, &tx_[2], (int)tx_.size() - 2);
    return 0;
  }
  size_t requestFrom(int, int n) {
    rx_.clear();
    TEST_ASSERT_TRUE(n <= 128);
    spend(n + 1 + (pending_ ? 3 : 0));
    Chip* c = who();
    const bool set = pending_;
    pending_ = false;
    if (!c) return 0;
    if (set) {
      c->at = tx_[0] << 8 | tx_[1];
      if (c->no_jump && c->at < 1000 && c->page == 2) c->at = 0;
    }
    for (int i = 0; i < n; ++i) rx_.push_back(c->read(c->at++));
    next_ = 0;
    return n;
  }
  int read() { return next_ < rx_.size() ? rx_[next_++] : -1; }

 private:
  void spend(int bytes) { g_us += 22.5 * bytes, busy_us += 22.5 * bytes; }
  Chip* who() {
    Chip* c = nullptr;
    int n = 0;
    for (int k = 0; k < 4; ++k)
      if (hub_there && open >> k & 1) {
        if (k == stuck) { g_us += 50000, busy_us += 50000; return nullptr; }
        if (chip[k].there) c = &chip[k], ++n;
      }
    if (n > 1) ++clashes;
    return c && c->answers() ? c : nullptr;
  }
  uint8_t addr_ = 0;
  bool pending_ = false;
  std::vector<uint8_t> tx_, rx_;
  size_t next_ = 0;
};
static FakeWire Wire;

#include "../../lib/SalboticsRobot/src/grid_sensors.cpp"
#include "../../lib/SalboticsRobot/src/st_vl53l5cx/vl53l5cx_api.cpp"

struct Seen {
  int frames[4] = {};
  double last_us[4] = {};
  double longest_us = 0, longest_gap_us = 0, oldest_us = 0;
  uint16_t mm[4][64];
  bool ok[4][64];
  bool sun[4] = {};
};
// The robot's loop for a while: other work on every pass, then the four frame() calls. Every picture is checked.
static Seen drive(double seconds, double other_us = 300, double scan_us = 0) {   // scan_us: a longer block of work every 20 ms
  Seen s;
  double next_scan = g_us;
  const double end = g_us + seconds * 1e6;
  for (double& t : s.last_us) t = g_us;
  while (g_us < end) {
    g_us += other_us;
    if (scan_us > 0 && g_us >= next_scan) next_scan += 20000, g_us += scan_us;
    const double t0 = g_us;
    for (int k = 0; k < 4; ++k) {
      if (!gridhw::frame(k, s.mm[k], s.ok[k], &s.sun[k])) continue;
      ++s.frames[k];
      s.longest_gap_us = fmax(s.longest_gap_us, g_us - s.last_us[k]);
      s.last_us[k] = g_us;
      const int no = s.mm[k][0] - 300;        // the frame's number, from place 0
      TEST_ASSERT_TRUE(no >= 0 && no < 8);
      const double born = fmod(g_us - Wire.chip[k].started_us, 1e6 / 15) + (Wire.chip[k].frame_no() - no + 8) % 8 * 1e6 / 15;
      s.oldest_us = fmax(s.oldest_us, born);  // since the sensor had this frame ready
      for (int p = 0; p < 64; ++p) {
        const int z = p / 8 * 8 + 7 - p % 8;
        const bool good = z != 11 && z != 13 && (z != 9 || rover::grid::status_ok(Wire.chip[k].bad_status));
        TEST_ASSERT_EQUAL(good, s.ok[k][p]);
        TEST_ASSERT_EQUAL(good ? Chip::scene(p, no) : 0, s.mm[k][p]);   // right zone, and all of one frame
      }
    }
    s.longest_us = fmax(s.longest_us, g_us - t0);
  }
  return s;
}
static void begin(bool found[4]) {
  Wire.clashes = 0;
  gridhw::close_hub();
  gridhw::begin(found);
}

void setUp() {
  g_us = 0;
  Wire = FakeWire();
}
void tearDown() {}

void test_four_sensors_start_and_every_zone_lands_in_its_place() {
  bool found[4];
  begin(found);
  for (int k = 0; k < 4; ++k) TEST_ASSERT_TRUE(found[k] && Wire.chip[k].loaded && Wire.chip[k].ranging);
  TEST_ASSERT_EQUAL(0, Wire.clashes);         // never two sensors at 0x29 at once
  TEST_ASSERT_EQUAL(576, Wire.chip[0].param(0xCD60));
  printf("start-up %.1f s\n", g_us / 1e6);
  TEST_ASSERT_TRUE(g_us < 12e6);
  const Seen s = drive(0.5);                  // drive() checks every zone
  for (int f : s.frames) TEST_ASSERT_TRUE(f >= 5);
}
void test_the_bus_has_room_and_no_pass_is_held_up() {
  bool found[4];
  begin(found);
  drive(1);
  Wire.busy_us = 0;
  const double t0 = g_us;
  const Seen s = drive(10);
  const double load = Wire.busy_us / (g_us - t0);
  printf("bus %.0f %%, longest call %.1f ms, longest wait %.0f ms, oldest picture %.0f ms\n", 100 * load, s.longest_us / 1000,
         s.longest_gap_us / 1000, s.oldest_us / 1000);
  for (int f : s.frames) TEST_ASSERT_TRUE(f >= 146);          // 15 a second, at most 3 % lost
  TEST_ASSERT_TRUE(load < 0.55);
  TEST_ASSERT_TRUE(s.longest_us < 3000);
  TEST_ASSERT_TRUE(s.longest_gap_us < 140e3);                 // never two in a row lost
}
void test_with_the_robots_scan_running_it_still_keeps_up() {
  bool found[4];
  begin(found);
  drive(1);
  const Seen s = drive(10, 300, 8000);        // Assumption: an 8 ms scan every 20 ms; to measure on the bench (S5.11)
  printf("with an 8 ms scan: %d frames in 10 s, longest wait %.0f ms, oldest picture %.0f ms\n", s.frames[0], s.longest_gap_us / 1000,
         s.oldest_us / 1000);
  for (int f : s.frames) TEST_ASSERT_TRUE(f >= 130);
  TEST_ASSERT_TRUE(s.oldest_us <= 66e3);      // the simulator drives with this delay (sim/sil/sil.py, GRID_LATE_MS)
}
void test_a_very_slow_loop_gets_fewer_frames_but_no_mixed_one_and_no_false_stop() {
  bool found[4];
  begin(found);
  drive(2, 6000);
  for (int ms : {4, 6, 9, 12, 16}) {          // other work on every pass: a frame often changes while it is read
    const Seen s = drive(20, 1000 * ms);
    printf("%d ms a pass: %d frames in 20 s, longest wait %.0f ms\n", ms, s.frames[0], s.longest_gap_us / 1000);
    if (ms <= 6) TEST_ASSERT_TRUE(s.longest_gap_us < 0.8e6 * rover::safety::kSensorLostS);   // slower than that it may STOP: the safe side
  }
}
void test_a_missing_sensor_or_hub_is_said_and_does_not_hang() {
  bool found[4];
  Wire.chip[2].there = false;
  begin(found);
  TEST_ASSERT_TRUE(found[0] && found[1] && !found[2] && found[3]);
  const Seen s = drive(2);
  TEST_ASSERT_TRUE(s.frames[0] > 25 && s.frames[1] > 25 && s.frames[2] == 0 && s.frames[3] > 25);

  Wire = FakeWire();
  Wire.hub_there = false;
  const double t0 = g_us;
  begin(found);
  for (int k = 0; k < 4; ++k) TEST_ASSERT_FALSE(found[k]);
  TEST_ASSERT_TRUE(g_us - t0 < 0.1e6);
  drive(0.2);
}
void test_a_sensor_that_goes_quiet_at_any_step_of_the_start_never_hangs_the_brain() {
  Wire.chip[1].there = Wire.chip[2].there = Wire.chip[3].there = false;
  bool found[4];
  double worst = 0;
  int tried = 0;
  for (int n = 1; n < 900; n += n < 120 || n > 740 ? 1 : 25) {   // ST's start takes about 850 bus jobs, 700 of them the program
    const FakeWire fresh = Wire;
    Wire.chip[0].dies_after = n;
    const double t0 = g_us;
    begin(found);
    if (Wire.chip[0].dies_after == 0) {
      TEST_ASSERT_FALSE(found[0]);
      ++tried;
    }
    worst = fmax(worst, g_us - t0);
    Wire = fresh;
  }
  printf("%d places, longest start %.1f s\n", tried, worst / 1e6);
  TEST_ASSERT_TRUE(tried > 150);
  TEST_ASSERT_TRUE(worst < 5e6);
}
void test_a_cable_pulled_while_driving() {
  bool found[4];
  begin(found);
  drive(1);
  Wire.chip[0].there = false;                 // signal lost, power kept
  Seen s = drive(2);
  TEST_ASSERT_EQUAL(0, s.frames[0]);
  for (int k = 1; k < 4; ++k) TEST_ASSERT_TRUE(s.frames[k] >= 28);
  Wire.chip[0].there = true;
  s = drive(2);
  TEST_ASSERT_TRUE(s.frames[0] >= 20);        // back within half a second
  Wire.chip[0].power_cut();                   // power lost: its program is gone, so it stays silent until the robot restarts
  s = drive(2);
  TEST_ASSERT_EQUAL(0, s.frames[0]);
  for (int k = 1; k < 4; ++k) TEST_ASSERT_TRUE(s.frames[k] >= 28);
}
void test_a_stuck_bus_does_not_hold_the_loop_for_long() {
  bool found[4];
  begin(found);
  drive(1);
  Wire.stuck = 1;                             // each try costs 50 ms
  drive(2);
  Wire.busy_us = 0;
  const double t0 = g_us;
  const Seen s = drive(5);
  TEST_ASSERT_EQUAL(0, s.frames[1]);
  TEST_ASSERT_TRUE(s.longest_us < 60e3);
  TEST_ASSERT_TRUE(s.frames[0] >= 55 && s.frames[2] >= 55 && s.frames[3] >= 55);
  TEST_ASSERT_TRUE(Wire.busy_us / (g_us - t0) < 0.65);
}
void test_if_skipping_the_light_does_not_work_it_reads_whole_frames() {
  bool found[4];
  for (Chip& c : Wire.chip) c.no_jump = true;
  begin(found);
  drive(1);
  for (int k = 0; k < 4; ++k) TEST_ASSERT_TRUE(g_reader.whole_only(k));
  const Seen s = drive(5);                    // slower, but right (drive() checks every zone)
  for (int f : s.frames) TEST_ASSERT_TRUE(f >= 60);
}
void test_which_answers_count_as_good() {
  bool found[4];
  for (int k = 0; k < 4; ++k) Wire.chip[k].bad_status = (uint8_t[]){6, 9, 4, 255}[k];
  begin(found);
  const Seen seen = drive(0.5);               // drive() knows: 6 and 9 count, 4 and 255 do not
  for (int f : seen.frames) TEST_ASSERT_TRUE(f >= 5);
  for (int s = 0; s < 256; ++s) TEST_ASSERT_EQUAL(s == 5 || s == 6 || s == 9, rover::grid::status_ok((uint8_t)s));
}
void test_daylight_does_not_flicker() {
  bool found[4];
  for (Chip& c : Wire.chip) c.light = 2;
  begin(found);
  TEST_ASSERT_FALSE(drive(1.2).sun[0]);
  Wire.chip[0].light = 8;
  TEST_ASSERT_FALSE(drive(1.2).sun[0]);       // between the two limits it stays as it was
  Wire.chip[0].light = 12;
  const Seen s = drive(1.2);
  TEST_ASSERT_TRUE(s.sun[0] && !s.sun[1]);
  Wire.chip[0].light = 8;
  TEST_ASSERT_TRUE(drive(1.2).sun[0]);
  uint16_t mm[64];
  bool ok[64];
  TEST_ASSERT_EQUAL(8, gridhw::last(0, mm, ok));
  Wire.chip[0].light = 5;
  TEST_ASSERT_FALSE(drive(1.2).sun[0]);
}
void test_a_turned_carrier_can_be_corrected() {
  using rover::grid::place_of;
  TEST_ASSERT_EQUAL(7, place_of(0, 0));       // zone 0 looks at the top right
  TEST_ASSERT_EQUAL(63, place_of(0, 1));      // a quarter turn clockwise: bottom right
  TEST_ASSERT_EQUAL(56, place_of(0, 2));
  TEST_ASSERT_EQUAL(0, place_of(0, 3));
  for (int t = 0; t < 4; ++t) {
    int seen = 0;
    bool had[64] = {};
    for (int z = 0; z < 64; ++z) seen += !had[place_of(z, t)], had[place_of(z, t)] = true;
    TEST_ASSERT_EQUAL(64, seen);
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_four_sensors_start_and_every_zone_lands_in_its_place);
  RUN_TEST(test_the_bus_has_room_and_no_pass_is_held_up);
  RUN_TEST(test_with_the_robots_scan_running_it_still_keeps_up);
  RUN_TEST(test_a_very_slow_loop_gets_fewer_frames_but_no_mixed_one_and_no_false_stop);
  RUN_TEST(test_a_missing_sensor_or_hub_is_said_and_does_not_hang);
  RUN_TEST(test_a_sensor_that_goes_quiet_at_any_step_of_the_start_never_hangs_the_brain);
  RUN_TEST(test_a_cable_pulled_while_driving);
  RUN_TEST(test_a_stuck_bus_does_not_hold_the_loop_for_long);
  RUN_TEST(test_if_skipping_the_light_does_not_work_it_reads_whole_frames);
  RUN_TEST(test_which_answers_count_as_good);
  RUN_TEST(test_daylight_does_not_flicker);
  RUN_TEST(test_a_turned_carrier_can_be_corrected);
  return UNITY_END();
}

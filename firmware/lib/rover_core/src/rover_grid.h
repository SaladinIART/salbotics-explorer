// CP-N7 (D-048): reads the four VL53L5CX floor sensors through their hub without holding up the robot. Host-testable: the bus is a
// template. ST's own driver (SalboticsRobot/src/st_vl53l5cx) only starts the sensors; its read function takes a whole frame at once.
//
// Like the line sensors: each call reads one short piece at most and comes back. A frame is 576 bytes, 13 ms on a 400 kHz bus; four
// sensors at 15 frames/s would fill 78 % of it (Calculated). 304 of those bytes are headers and the ambient light, which changes slowly. So a
// picture is read from behind the light (272 bytes), and the light only with every 8th, after the picture is handed over: an old
// picture costs stopping distance.
// Never trusted blindly: where the light block sits is learnt from a whole first frame, and every later one must show the right block
// there. If it does not, the reader goes back to whole frames. A frame that a newer one overtook while it was read is thrown away, and the
// newer one is read at once. When the loop was busy with other work for a few ms, two pieces are read, to catch up.
#pragma once
#include <stdint.h>
#include <string.h>

namespace rover {
namespace grid {

constexpr int kSensors = 4;
constexpr int kZones = 64;
constexpr uint8_t kHubAddr = 0x71;            // Design (CP-N6): TCA9548A with A0 high; 0x70 is the servo board's all-call address
constexpr uint8_t kSensorAddr = 0x29;         // Supplier-published: 0x52 in ST's 8-bit way of writing
constexpr uint8_t kFrameHz = 15;              // Supplier-published: the most in 8 x 8
constexpr int kChunk = 96;                    // Design: bytes in one bus job: 2.2 ms (Calculated, 400 kHz)
constexpr int kMaxFrame = 640;                // a whole frame is 576 bytes (Calculated from ST's driver)
constexpr int kLightEvery = 8;                // Design: the light is read twice a second
constexpr uint32_t kRestMs = 45;              // Design: the next frame comes 67 ms after the last; look from here on,
constexpr uint32_t kLookMs = 5;               // Design: every 5 ms
constexpr uint32_t kErrorMs = 20;             // Design: after a bus error
constexpr uint32_t kGoneMs = 500;             // Design: after kGoneErrors of them in a row: a broken cable must not eat the bus
constexpr int kGoneErrors = 10;
constexpr uint32_t kSlowMs = 4;               // Design: this long since the last call: read two pieces now
// Assumption: ST gives no number for this. To measure on the bench (S5.12): lit room against sunny window.
constexpr uint32_t kSunKcps = 10;             // ambient light, kcps per SPAD, average of the 64 zones: daylight from here
constexpr uint32_t kSunOffKcps = 7;           // and no daylight under this

// ST's block numbers for one target a zone (vl53l5cx_api.h has a second set for more); grid_sensors.cpp checks them against ST's.
constexpr uint16_t kAmbientIdx = 0x54D0, kTargetsIdx = 0xCF7C, kDistanceIdx = 0xD33C, kStatusIdx = 0xD47C;

// Supplier-published (UM2884, table 4): 5 = valid, 6 and 9 = 50 % sure; every other status is less.
inline bool status_ok(uint8_t s) { return s == 5 || s == 6 || s == 9; }

// Which place in the picture (0 = top left, row by row, as the sensor sees the scene) does the chip's zone z look at?
// Supplier-published (UM2884, 2.2): the lens turns the picture, so zone 0 looks at the top right. Assumption: the carrier board sits
// the way ST draws the chip. If the bench check S5.11 shows the picture turned, set the quarter turns here.
constexpr int kQuarterTurns = 0;              // clockwise, as the sensor sees the scene
inline int place_of(int z, int turns = kQuarterTurns) {
  int r = z / 8, c = 7 - z % 8;
  for (int i = 0; i < (turns & 3); ++i) {
    const int r0 = r;
    r = c;
    c = 7 - r0;
  }
  return r * 8 + c;
}

struct Picture {
  uint16_t mm[kZones] = {};
  bool ok[kZones] = {};
  uint32_t ambient_kcps = 0;                  // the last time the light was read
  bool daylight = false;
};

// The bus must offer: bool open(int k)                              hub channel k and no other
//                     bool read_at(uint16_t reg, uint8_t* b, int n)  from register reg
//                     bool read_on(uint8_t* b, int n)                goes on where the last read ended, as ST's driver does
template <class Bus>
class Reader {
 public:
  // bytes: the length of a whole frame, from ST's driver; 0 = this sensor was not found.
  void begin(const int bytes[kSensors]) {
    for (int k = 0; k < kSensors; ++k) {
      s_[k] = Eye();
      s_[k].bytes = bytes[k] <= kMaxFrame ? bytes[k] : 0;
    }
    at_ = -1;
    channel_ = -1;
    last_ = 0;
  }
  bool found(int k) const { return s_[k].bytes > 0; }
  const Picture& picture(int k) const { return s_[k].pic; }
  bool whole_only(int k) const { return s_[k].whole_only; }

  // Call on every loop pass. One piece at most, two if the last call was kSlowMs ago. Returns the sensor with a new picture, or -1.
  int poll(Bus& bus, uint32_t now_ms) {
    const bool slow = now_ms - called_ms_ >= kSlowMs;
    called_ms_ = now_ms;
    if (at_ < 0) find(bus, now_ms);
    if (at_ < 0) return -1;
    const int k = go_on(bus, now_ms);
    return slow && k < 0 && at_ >= 0 ? go_on(bus, now_ms) : k;
  }

 private:
  void find(Bus& bus, uint32_t now_ms) {
    for (int i = 1; i <= kSensors; ++i) {     // the next one in turn that is due
      const int k = (last_ + i) % kSensors;
      if (!found(k) || (int32_t)(now_ms - s_[k].next_ms) < 0) continue;
      last_ = k;
      look(bus, k, now_ms);
      break;
    }
  }

  struct Eye {
    int bytes = 0;
    uint32_t next_ms = 0;
    int errors = 0, bad_gaps = 0;
    int since_light = 0;                      // pictures since the light was read
    int light_at = 0, gap_to = 0;             // where the light block starts and ends, learnt from a whole frame
    uint32_t after_gap = 0;                   // the block header there
    int count = -1;                           // the sensor's frame counter at the last picture
    bool whole_only = false, overtaken = false;
    Picture pic;
  };

  bool open(Bus& bus, int k) {
    if (channel_ == k) return true;
    channel_ = bus.open(k) ? k : -1;
    return channel_ == k;
  }
  void failed(int k, uint32_t now_ms) {
    Eye& e = s_[k];
    if (e.errors < kGoneErrors) ++e.errors;
    e.next_ms = now_ms + (e.errors >= kGoneErrors ? kGoneMs : kErrorMs);
    channel_ = -1;                            // the hub may have restarted: open the channel again
    at_ = -1;
  }

  void look(Bus& bus, int k, uint32_t now_ms) {
    Eye& e = s_[k];
    uint8_t h[4];
    if (!open(bus, k) || !bus.read_at(0, h, 4)) return failed(k, now_ms);
    e.errors = 0;
    // ST's test for a new frame (vl53l5cx_check_data_ready)
    const bool fresh = h[0] != e.count && h[0] != 255 && h[1] == 5 && (h[2] & 5) == 5 && (h[3] & 0x10) == 0x10;
    if (!fresh) {
      e.next_ms = now_ms + kLookMs;
      return;
    }
    e.next_ms = now_ms + kRestMs;             // from now, not from the end of reading: a late picture must not make the next one late
    start(k, h[0], picture_job(e));
  }
  enum class Job : uint8_t { kWhole, kPicture, kLight };
  void start(int k, int count, Job job) {
    const Eye& e = s_[k];
    at_ = k;
    count_ = count;
    job_ = job;
    pos_ = first_ = job == Job::kWhole ? 0 : job == Job::kPicture ? e.gap_to : e.light_at;
    end_ = job == Job::kLight ? e.gap_to : e.bytes;
  }
  Job picture_job(const Eye& e) const { return e.whole_only || e.gap_to == 0 ? Job::kWhole : Job::kPicture; }

  int go_on(Bus& bus, uint32_t now_ms) {
    const int k = at_;
    Eye& e = s_[k];
    const int n = end_ - pos_ < kChunk ? end_ - pos_ : kChunk;
    if (!(pos_ == first_ ? bus.read_at((uint16_t)pos_, raw_ + pos_, n) : bus.read_on(raw_ + pos_, n))) return failed(k, now_ms), -1;
    pos_ += n;
    if (pos_ < end_) return -1;
    uint8_t h[4];                             // all read: was it still the same frame?
    if (!bus.read_at(0, h, 4)) return failed(k, now_ms), -1;
    at_ = -1;
    const bool same = h[0] == count_;
    if (job_ == Job::kLight) {
      if (same && word(e.light_at) >> 16 == kAmbientIdx) measure_light(e, e.light_at + 4);
      return -1;                              // overtaken: with the next picture then
    }
    if (!same) {                              // a new one came in between: this one may be half old, half new
      const bool again = !e.overtaken;        // once: the other sensors want their turn
      e.overtaken = true;
      e.next_ms = now_ms;
      if (again) start(k, h[0], picture_job(e)), e.next_ms = now_ms + kRestMs;
      return -1;
    }
    e.overtaken = false;
    e.count = count_;
    if (!unpack(e)) {
      e.next_ms = now_ms + kLookMs;
      return -1;
    }
    if (job_ == Job::kPicture && ++e.since_light >= kLightEvery) start(k, count_, Job::kLight);
    return k;
  }
  void measure_light(Eye& e, int at) {
    uint64_t sum = 0;
    for (int z = 0; z < kZones; ++z) sum += word(at + 4 * z) / 2048;
    e.since_light = 0;
    e.pic.ambient_kcps = (uint32_t)(sum / kZones);
    e.pic.daylight = e.pic.ambient_kcps >= (e.pic.daylight ? kSunOffKcps : kSunKcps);
  }

  // The sensor sends 32-bit words, high byte first.
  uint32_t word(int i) const { return (uint32_t)raw_[i] << 24 | (uint32_t)raw_[i + 1] << 16 | (uint32_t)raw_[i + 2] << 8 | raw_[i + 3]; }
  uint8_t byte(int i) const { return raw_[i ^ 3]; }
  int16_t half(int i) const { return (int16_t)(byte(i) | byte(i + 1) << 8); }

  bool unpack(Eye& e) {
    const bool whole = job_ == Job::kWhole;
    if (!whole && word(e.gap_to) != e.after_gap) {      // reading on behind the gap does not work: whole frames from now on
      if (++e.bad_gaps >= 3) e.whole_only = true;
      return false;
    }
    int targets = -1, distance = -1, status = -1, ambient = -1;
    for (int i = whole ? 16 : e.gap_to; i + 4 <= e.bytes;) {   // the first 16 bytes are the frame's own header
      const uint32_t w = word(i);
      const int type = w & 15, size = w >> 4 & 0xFFF, idx = w >> 16;
      const int len = type > 1 && type < 13 ? type * size : size;
      if (i + 4 + len > e.bytes) break;                  // the frame's tail is no block
      if (idx == kTargetsIdx && len == kZones) targets = i + 4;
      if (idx == kDistanceIdx && len == 2 * kZones) distance = i + 4;
      if (idx == kStatusIdx && len == kZones) status = i + 4;
      if (idx == kAmbientIdx && len == 4 * kZones) {
        ambient = i + 4;
        if (i + 8 + len <= e.bytes) e.light_at = i, e.gap_to = i + 4 + len, e.after_gap = word(e.gap_to);
      }
      i += 4 + len;
    }
    if (targets < 0 || distance < 0 || status < 0) return false;
    if (targets < ambient || distance < ambient || status < ambient) e.whole_only = true;   // skipping the light would lose them
    if (!whole) e.bad_gaps = 0;
    for (int z = 0; z < kZones; ++z) {
      const int p = place_of(z), mm = half(distance + 2 * z) / 4;
      const bool ok = byte(targets + z) > 0 && status_ok(byte(status + z)) && mm > 0;
      e.pic.ok[p] = ok;
      e.pic.mm[p] = ok ? (uint16_t)mm : 0;
    }
    if (ambient >= 0) measure_light(e, ambient);
    return true;
  }

  Eye s_[kSensors];
  uint8_t raw_[kMaxFrame] = {};
  int at_ = -1, first_ = 0, end_ = 0, pos_ = 0, count_ = -1, last_ = 0, channel_ = -1;
  uint32_t called_ms_ = 0;
  Job job_ = Job::kWhole;
};

}  // namespace grid
}  // namespace rover

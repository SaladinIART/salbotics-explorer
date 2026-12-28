// Explorer 6 map pack (CP-L9, D-049): the lidar module's logic, without any hardware, so it can be tested on a laptop.
// The module reads the lidar's serial data, checks it, and sends it in small numbered packets to the one laptop that asks for it.
// It only makes maps: it has no wire to the robot's brain or motors, and no safety function may use it.
//
// Lidar data (LDROBOT's open driver ldlidar_stl_sdk, lipkg.h / lipkg.cpp, read 2026-12-28: Supplier-published; written for the LD06 and
// LD19, Assumption: the STL-19P sends the same): 47 bytes, 0x54 0x2C, speed (deg/s), start angle (0.01 deg), 12 x (distance, strength),
// end angle, the lidar's own clock, CRC-8 over the first 46. Assumption: lowest byte first, distance in mm. Check both on the first real unit.
//
// Packet to the laptop, lowest byte first:
//   "E6L1", boot number (4), packet number (4), sent at, ms (4), speed deg/s (2), frames (1), bad frames since the last packet (1),
//   then per frame: age when sent, ms (2), start angle (2), end angle (2), 12 x (distance mm (2), strength (1)).
#pragma once
#include <stdint.h>
#include <string.h>

namespace rover {
namespace mapmodule {

constexpr int kPoints = 12, kFrameBytes = 47;
constexpr uint8_t kHead = 0x54, kVer = 0x2C;
constexpr uint32_t kReadingsPerS = 5000;        // Supplier-published (STL-19P datasheet)
constexpr uint16_t kPort = 5906;                // Design: the module listens here (UDP)
constexpr char kAsk[] = "E6L?";                 // Design: the laptop asks once a second

constexpr int kPerPacket = 21;                  // Design: 50 ms of readings, about 20 packets a second
constexpr int kHeadBytes = 20, kEntryBytes = 6 + 3 * kPoints;
constexpr int kPacketBytes = kHeadBytes + kPerPacket * kEntryBytes;   // 902: fits one Wi-Fi packet
constexpr uint32_t kMaxAgeMs = 80;              // Design: a packet that does not fill up goes out anyway
constexpr uint32_t kListenerMs = 3000;          // Design: the laptop asked at most this long ago
constexpr uint32_t kAliveMs = 1000;             // Design: with a silent lidar an empty packet says "I am here"

inline uint8_t crc8(const uint8_t* p, int n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; ++i) c = (uint8_t)(c & 0x80 ? (c << 1) ^ 0x4D : c << 1);
  }
  return c;
}

// When a byte came in, if `waiting` later ones are still in the buffer: a busy moment of the program must not shift the time stamps.
inline uint32_t came_in(uint32_t now, int waiting) { return now - (uint32_t)(waiting * 10 / 230); }   // 230400 baud, 10 bits a byte

inline uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
inline void put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void put32(uint8_t* p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

struct Frame {
  uint16_t speed = 0, start = 0, end = 0;       // deg/s, 0.01 deg, 0.01 deg
  uint8_t points[3 * kPoints] = {};             // as received: distance (2), strength (1)
};

// For the bench check with a tape measure: the distance straight ahead in mm (0 = nothing came back), or -1 if this frame does not pass it.
inline int ahead_mm(const Frame& f) {
  const uint32_t span = (f.end + 36000u - f.start) % 36000u, to_zero = (36000u - f.start) % 36000u;
  if (span == 0 || to_zero > span) return -1;
  return get16(f.points + 3 * ((to_zero * (kPoints - 1) + span / 2) / span));
}

// Bytes in, checked frames out. After a broken frame it looks for the next start inside what it already has.
class Parser {
 public:
  bool push(uint8_t b) {
    buf_[n_++] = b;
    while (n_ > 0) {
      if (buf_[0] != kHead || (n_ > 1 && buf_[1] != kVer)) { drop(); continue; }
      if (n_ < kFrameBytes) return false;
      if (crc8(buf_, kFrameBytes - 1) == buf_[kFrameBytes - 1] && decode()) {
        n_ = 0;
        ++good_;
        return true;
      }
      ++bad_;
      drop();
    }
    return false;
  }
  const Frame& frame() const { return f_; }
  uint32_t good() const { return good_; }
  uint32_t bad() const { return bad_; }

 private:
  void drop() { memmove(buf_, buf_ + 1, --n_); }
  bool decode() {
    f_.speed = get16(buf_ + 2);
    f_.start = get16(buf_ + 4);
    f_.end = get16(buf_ + 6 + 3 * kPoints);
    memcpy(f_.points, buf_ + 6, 3 * kPoints);
    // as the maker's driver: 12 readings cannot span more than 1.5 times what the speed allows
    const uint32_t span = (f_.end + 36000u - f_.start) % 36000u;
    return f_.start < 36000 && f_.end < 36000 && span * kReadingsPerS <= (uint32_t)f_.speed * 100u * kPoints * 3u / 2u;
  }
  uint8_t buf_[kFrameBytes] = {};
  int n_ = 0;
  Frame f_;
  uint32_t good_ = 0, bad_ = 0;
};

// Checked frames in, packets out.
class Packer {
 public:
  explicit Packer(uint32_t boot) : boot_(boot) {}
  void add(const Frame& f, uint32_t now) {
    if (n_ == kPerPacket) return;                 // the caller sends when due(); never overrun
    uint8_t* e = buf_ + kHeadBytes + n_ * kEntryBytes;
    put16(e + 2, f.start);
    put16(e + 4, f.end);
    memcpy(e + 6, f.points, 3 * kPoints);
    t_[n_++] = now;
    speed_ = f.speed;
  }
  int frames() const { return n_; }
  bool due(uint32_t now) const { return n_ == kPerPacket || (n_ > 0 && now - t_[0] >= kMaxAgeMs); }
  // Closes the packet (also an empty one). bad_total: the parser's count since the start. Returns its length; data() holds it.
  int close(uint32_t now, uint32_t bad_total) {
    memcpy(buf_, "E6L1", 4);
    put32(buf_ + 4, boot_);
    put32(buf_ + 8, seq_++);
    put32(buf_ + 12, now);
    put16(buf_ + 16, n_ ? speed_ : 0);
    buf_[18] = (uint8_t)n_;
    const uint32_t bad = bad_total - bad_sent_;
    buf_[19] = (uint8_t)(bad > 255 ? 255 : bad);
    bad_sent_ = bad_total;
    for (int i = 0; i < n_; ++i) put16(buf_ + kHeadBytes + i * kEntryBytes, (uint16_t)(now - t_[i]));
    const int len = kHeadBytes + n_ * kEntryBytes;
    n_ = 0;
    return len;
  }
  void clear() { n_ = 0; }
  const uint8_t* data() const { return buf_; }

 private:
  uint8_t buf_[kPacketBytes] = {};
  uint32_t t_[kPerPacket] = {};
  uint32_t boot_, seq_ = 0, bad_sent_ = 0;
  uint16_t speed_ = 0;
  int n_ = 0;
};

// Who gets the packets: the laptop that asked first, for as long as it goes on asking. Nobody asks: nothing is sent.
class Listener {
 public:
  bool hear(const uint8_t* text, int n, uint32_t ip, uint16_t port, uint32_t now) {
    if (n != 4 || memcmp(text, kAsk, 4) != 0) return false;
    if (active(now) && ip != ip_) return false;
    ip_ = ip;
    port_ = port;
    at_ = now;
    on_ = true;
    return true;
  }
  bool active(uint32_t now) const { return on_ && now - at_ < kListenerMs; }
  uint32_t ip() const { return ip_; }
  uint16_t port() const { return port_; }

 private:
  uint32_t ip_ = 0, at_ = 0;
  uint16_t port_ = 0;
  bool on_ = false;
};

// Wi-Fi goes on only once the lidar turns steadily, so that its start and the radio's peaks do not add up (CP-L6: 0.95 of 1.0 A).
// A lidar that never starts must not keep the module silent for ever.
class RadioGate {
 public:
  static constexpr uint16_t kTurning = 2880;      // deg/s, 8 turns a second. Design
  static constexpr uint32_t kSteadyMs = 1000, kGiveUpMs = 10000;   // Design
  void frame(uint16_t speed, uint32_t now) {
    if (speed < kTurning || (steady_ && now - last_ > 200)) steady_ = false;
    if (speed >= kTurning && !steady_) { steady_ = true; since_ = now; }
    last_ = now;
  }
  bool on(uint32_t now) {
    if (!on_ && ((steady_ && last_ - since_ >= kSteadyMs) || now >= kGiveUpMs)) on_ = true;
    return on_;
  }

 private:
  bool steady_ = false, on_ = false;
  uint32_t since_ = 0, last_ = 0;
};

// "wifi <hotspot name> <password>": the name may hold spaces, the password may not. 8 to 32 characters, as the robot's own rule.
inline bool parse_wifi(const char* line, char name[33], char pass[33]) {
  if (strncmp(line, "wifi ", 5) != 0) return false;
  const char* a = line + 5;
  const char* sp = strrchr(a, ' ');
  if (!sp) return false;
  const int n = (int)(sp - a), p = (int)strlen(sp + 1);
  if (n < 1 || n > 32 || p < 8 || p > 32) return false;
  memcpy(name, a, n);
  name[n] = 0;
  memcpy(pass, sp + 1, p + 1);
  return true;
}

}  // namespace mapmodule
}  // namespace rover

// Rover 2A drive link (CP-R4, D-027), host-testable: the ESP32-S3 brain <-> the 12 V drive board (RP2040).
// The brain says what the wheels, steering and the two rocker knees should do; the drive board closes the wheel speed loops,
// counts the encoders, reads the linkage angles and reports back. Both ends use this one header, so the frame
// format cannot drift apart.
//
// Wire: UART 460800 baud 8N1, 3.3 V, 100 frames per second each way (Design).
// Frame: 0xA5 0x5A | type | length | payload (length bytes, little-endian) | CRC-16/CCITT-FALSE over type..payload.
// PLC view: like a fieldbus cyclic exchange (outputs one way, inputs back), with a watchdog on each end: no fresh
// frame for 100 ms and the outputs go to their safe state (motors braked, knees stopped, servos held).
// CP-R8 (D-029): the old lift byte became two knee targets, and the status carries the knee positions.
// CP-V2c (D-041): Config carries each knee pot's calibrated ends and the wheel stall time; kKneeHome is retired (the
// switch is gone) and kWheelStall added.
// CP-V8c (D-045, G3 G4 G6): Config grows once, 34 -> 46 bytes: a servo scale per corner, the angle sign bits and the
// motor pack current offset. Both ends read this header, so the length changes on both together; a frame of the old
// length fails the length check and is dropped.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace rover {
namespace link {

constexpr uint8_t kSync0 = 0xA5, kSync1 = 0x5A;
constexpr uint32_t kBaud = 460800;
constexpr uint32_t kTimeoutMs = 100;      // Design: 10 missed frames at 100 Hz
constexpr int kWheels6 = 6;               // order: rear-left, middle-left, front-left, rear-right, middle-right, front-right
constexpr int kServos = 4;                // front-left, front-right, rear-left, rear-right corner steering
constexpr int kAngles = 3;                // differential bar, left bogie, right bogie
constexpr int kMaxPayload = 72;

enum class Type : uint8_t { kDrive = 1, kConfig = 2, kStatus = 0x81 };

constexpr int kKnees = 2;                 // left, right rocker knee (D-029)
constexpr uint16_t kKneeHold = 0xFFFF;    // knee target "hold where you are" (no motion; the default)
constexpr uint16_t kKneeDrive = 500;      // mid-stroke: the CP-R6 geometry, where the rover drives (D-029)

// Brain -> board, 100 Hz.
struct Drive {
  int16_t wheel_rpm_x10[kWheels6] = {};   // target wheel speeds, 0.1 rpm (forward positive)
  int16_t steer_cdeg[kServos] = {};       // corner steering angles, 0.01 deg (+ = left)
  uint16_t knee_target_pm[kKnees] = {kKneeHold, kKneeHold};   // 0 = body fully down, 1000 = fully up (permille)
  uint8_t flags = 0;                      // bit0 brake (all wheels to 0 at once), bit1 servos limp, bit2 no motor check
  uint8_t seq = 0;                        // echoed in the status
};
constexpr int kDriveLen = kWheels6 * 2 + kServos * 2 + kKnees * 2 + 2;
constexpr uint8_t kFlagBrake = 1 << 0, kFlagServosLimp = 1 << 1;
constexpr uint8_t kFlagNoMotorCheck = 1 << 2;   // bench tests and the self-test: no nudges (motor_check.h)

// Brain -> board when settings change (saved on the brain, sent at start and on change).
struct Config {
  uint16_t counts_per_rev = 4480;         // counts per wheel turn: Pololu 37D, 64 CPR x 70:1 (set per gearbox)
  uint16_t kp_x1000 = 0, ki_x1000 = 0;    // speed PI gains
  uint16_t current_limit_ma = 3000;       // per motor (the MDD3A's continuous rating)
  uint16_t servo_us_centre[kServos] = {1500, 1500, 1500, 1500};
  uint16_t knee_stroke_ms = 6250;         // full knee stroke time (L16: 50 mm at 8 mm/s, Supplier-published)
  uint16_t angle_zero_raw[kAngles] = {2048, 2048, 2048};   // AS5600 raw reading (0-4095) at the rest pose
  // Knee pot ADC readings (0-4095) at fully down and fully up, per knee (left, right). The defaults are the whole ADC
  // range, "not calibrated": the knees still move (to find their ends, `kpot`), checked only against the rails.
  uint16_t knee_pot_lo[kKnees] = {0, 0};        // Owner (bench): pot reading with the knee fully down, `kpot down`
  uint16_t knee_pot_hi[kKnees] = {4095, 4095};  // Owner (bench): pot reading with the knee fully up, `kpot up`
  uint16_t wheel_stall_ms = 500;          // Owner (D-041): drive applied but the wheel not turning this long -> stop it
  // G4: a reversed sensor's reading is negated, so every angle follows the right-hand rule (x forward, y left, z up).
  uint16_t servo_us_per_deg_x100[kServos] = {0, 0, 0, 0};   // CP-V8c (G3): 0.01 us/deg; 0 = built-in 11.1. `cscale`
  uint16_t angle_reversed = 0;            // CP-V8c (G4, D-045 9): bit k = angle k's sensor fitted the other way. `asign`
  int16_t pack_ma_offset = 0;             // CP-V8c (G6): INA219 reading with nothing running, subtracted. `izero`
};
constexpr int kConfigLen = 2 * 4 + kServos * 2 + 2 + kAngles * 2 + kKnees * 2 * 2 + 2 + kServos * 2 + 2 + 2;

// Board -> brain, 100 Hz.
struct Status {
  int32_t counts[kWheels6] = {};          // encoder counts since start
  int16_t wheel_rpm_x10[kWheels6] = {};   // measured speeds
  int16_t current_ma[kWheels6] = {};      // estimated motor currents (model, see CurrentLimit)
  int16_t angle_cdeg[kAngles] = {};       // linkage angles, 0.01 deg
  uint16_t pack_mv = 0;                   // motor pack voltage
  int16_t pack_ma = 0;                    // motor pack current (INA219)
  uint8_t faults = 0;                     // Fault bits
  uint8_t seq = 0;                        // the last Drive seq received
  uint16_t knee_pm[kKnees] = {};          // knee positions, permille, from the pots between their calibrated ends
  uint8_t dead_motors = 0;                // bit w: wheel w's motor does not pull (motor_check.h, wheel order above)
};
constexpr int kStatusLen = kWheels6 * 4 + kWheels6 * 2 * 2 + kAngles * 2 + 2 + 2 + 2 + kKnees * 2 + 1;

enum Fault : uint8_t {
  kLinkLost = 1 << 0,      // no Drive frame for kTimeoutMs: outputs safe
  kCurrentLimit = 1 << 1,  // a motor is being held to its current limit
  // CP-V8a (D-045 10, CP-V3 H5 / H15): a PCA9685 write failed, or the board restarted on its hardware watchdog.
  // Acknowledged when the brain asks for all wheels 0 and knees "hold" with a good write. (This bit was kKneeHome,
  // the knees' home switch, which D-041 removed.)
  kOutputFault = 1 << 2,   // a PCA9685 write failed or the board restarted on its watchdog: wheels braked, knees stopped
  kAngleSensor = 1 << 3,   // an angle sensor did not answer
  kPackLow = 1 << 4,       // motor pack under its cut-off
  // CP-V8a (CP-V3 H8). (This bit was kKneeEstimated, the time-estimated knee position, never set since CP-V2c.)
  kWheelReversed = 1 << 5, // a wheel turned against its command for 0.5 s: that wheel stopped (CP-V8a)
  kKneeFault = 1 << 6,     // a knee pot off its ends (wire), or a knee stalled or ran the wrong way: both stop
  kWheelStall = 1 << 7,    // a wheel had drive but did not turn for wheel_stall_ms: that wheel stopped (CP-V2c)
};

// ---------------------------------------------------------------- CRC and byte packing
inline uint16_t crc16(const uint8_t* d, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; ++i) {
    c ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; ++b) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

struct Writer {
  uint8_t* p;
  int n = 0;
  void u8(uint8_t v) { p[n++] = v; }
  void i8(int8_t v) { p[n++] = (uint8_t)v; }
  void u16(uint16_t v) { p[n++] = v & 0xFF; p[n++] = v >> 8; }
  void i16(int16_t v) { u16((uint16_t)v); }
  void i32(int32_t v) { u16((uint16_t)(v & 0xFFFF)); u16((uint16_t)((uint32_t)v >> 16)); }
};
struct Reader {
  const uint8_t* p;
  int n = 0;
  uint8_t u8() { return p[n++]; }
  int8_t i8() { return (int8_t)p[n++]; }
  uint16_t u16() { uint16_t v = p[n] | (p[n + 1] << 8); n += 2; return v; }
  int16_t i16() { return (int16_t)u16(); }
  int32_t i32() { uint32_t lo = u16(), hi = u16(); return (int32_t)(lo | (hi << 16)); }
};

inline int pack(const Drive& d, uint8_t* out) {
  Writer w{out};
  for (int i = 0; i < kWheels6; ++i) w.i16(d.wheel_rpm_x10[i]);
  for (int i = 0; i < kServos; ++i) w.i16(d.steer_cdeg[i]);
  for (int i = 0; i < kKnees; ++i) w.u16(d.knee_target_pm[i]);
  w.u8(d.flags);
  w.u8(d.seq);
  return w.n;
}
inline void unpack(const uint8_t* in, Drive* d) {
  Reader r{in};
  for (int i = 0; i < kWheels6; ++i) d->wheel_rpm_x10[i] = r.i16();
  for (int i = 0; i < kServos; ++i) d->steer_cdeg[i] = r.i16();
  for (int i = 0; i < kKnees; ++i) d->knee_target_pm[i] = r.u16();
  d->flags = r.u8();
  d->seq = r.u8();
}
inline int pack(const Config& c, uint8_t* out) {
  Writer w{out};
  w.u16(c.counts_per_rev);
  w.u16(c.kp_x1000);
  w.u16(c.ki_x1000);
  w.u16(c.current_limit_ma);
  for (int i = 0; i < kServos; ++i) w.u16(c.servo_us_centre[i]);
  w.u16(c.knee_stroke_ms);
  for (int i = 0; i < kAngles; ++i) w.u16(c.angle_zero_raw[i]);
  for (int i = 0; i < kKnees; ++i) w.u16(c.knee_pot_lo[i]);
  for (int i = 0; i < kKnees; ++i) w.u16(c.knee_pot_hi[i]);
  w.u16(c.wheel_stall_ms);
  for (int i = 0; i < kServos; ++i) w.u16(c.servo_us_per_deg_x100[i]);
  w.u16(c.angle_reversed);
  w.i16(c.pack_ma_offset);
  return w.n;
}
inline void unpack(const uint8_t* in, Config* c) {
  Reader r{in};
  c->counts_per_rev = r.u16();
  c->kp_x1000 = r.u16();
  c->ki_x1000 = r.u16();
  c->current_limit_ma = r.u16();
  for (int i = 0; i < kServos; ++i) c->servo_us_centre[i] = r.u16();
  c->knee_stroke_ms = r.u16();
  for (int i = 0; i < kAngles; ++i) c->angle_zero_raw[i] = r.u16();
  for (int i = 0; i < kKnees; ++i) c->knee_pot_lo[i] = r.u16();
  for (int i = 0; i < kKnees; ++i) c->knee_pot_hi[i] = r.u16();
  c->wheel_stall_ms = r.u16();
  for (int i = 0; i < kServos; ++i) c->servo_us_per_deg_x100[i] = r.u16();
  c->angle_reversed = r.u16();
  c->pack_ma_offset = r.i16();
}
inline int pack(const Status& s, uint8_t* out) {
  Writer w{out};
  for (int i = 0; i < kWheels6; ++i) w.i32(s.counts[i]);
  for (int i = 0; i < kWheels6; ++i) w.i16(s.wheel_rpm_x10[i]);
  for (int i = 0; i < kWheels6; ++i) w.i16(s.current_ma[i]);
  for (int i = 0; i < kAngles; ++i) w.i16(s.angle_cdeg[i]);
  w.u16(s.pack_mv);
  w.i16(s.pack_ma);
  w.u8(s.faults);
  w.u8(s.seq);
  for (int i = 0; i < kKnees; ++i) w.u16(s.knee_pm[i]);
  w.u8(s.dead_motors);
  return w.n;
}
inline void unpack(const uint8_t* in, Status* s) {
  Reader r{in};
  for (int i = 0; i < kWheels6; ++i) s->counts[i] = r.i32();
  for (int i = 0; i < kWheels6; ++i) s->wheel_rpm_x10[i] = r.i16();
  for (int i = 0; i < kWheels6; ++i) s->current_ma[i] = r.i16();
  for (int i = 0; i < kAngles; ++i) s->angle_cdeg[i] = r.i16();
  s->pack_mv = r.u16();
  s->pack_ma = r.i16();
  s->faults = r.u8();
  s->seq = r.u8();
  for (int i = 0; i < kKnees; ++i) s->knee_pm[i] = r.u16();
  s->dead_motors = r.u8();
}

inline int expected_len(Type t) {
  switch (t) {
    case Type::kDrive: return kDriveLen;
    case Type::kConfig: return kConfigLen;
    case Type::kStatus: return kStatusLen;
  }
  return -1;
}

// A whole frame (sync, header, payload, CRC) into out; returns its length.
inline int frame(Type t, const uint8_t* payload, int len, uint8_t* out) {
  out[0] = kSync0;
  out[1] = kSync1;
  out[2] = (uint8_t)t;
  out[3] = (uint8_t)len;
  memcpy(out + 4, payload, len);
  const uint16_t c = crc16(out + 2, len + 2);
  out[4 + len] = c & 0xFF;
  out[5 + len] = c >> 8;
  return len + 6;
}
template <class T>
inline int frame(Type t, const T& msg, uint8_t* out) {
  uint8_t buf[kMaxPayload];
  return frame(t, buf, pack(msg, buf), out);
}

// ---------------------------------------------------------------- receiving: one byte at a time
// A byte-by-byte state machine: finds the sync bytes, checks the type and length against the table, then the CRC.
// Anything wrong drops back to hunting for sync and looks again through the bytes it had taken for that frame, so
// a frame cut short by a glitch cannot swallow the start of the next one: it costs only itself.
class Parser {
 public:
  // Feed one byte; returns true when a whole, valid frame has arrived (then type() and payload() hold it).
  bool feed(uint8_t b) {
    uint8_t pend[2 * (kMaxPayload + 6)];
    int head = 0, tail = 0;
    pend[tail++] = b;
    bool any = false;
    while (head < tail) {
      const uint8_t x = pend[head++];
      if (st_ == St::kSync0) raw_n_ = 0;
      if (raw_n_ < (int)sizeof raw_) raw_[raw_n_++] = x;
      rejected_ = false;
      if (step(x)) {
        any = true;
        raw_n_ = 0;
      } else if (rejected_ && raw_n_ > 1) {          // look for a sync inside the bytes of the failed frame
        const int n = raw_n_ - 1;
        const int left = tail - head;
        uint8_t rest[2 * (kMaxPayload + 6)];
        memcpy(rest, pend + head, left);
        memcpy(pend, raw_ + 1, n);
        memcpy(pend + n, rest, left);
        head = 0;
        tail = n + left;
        raw_n_ = 0;
      } else if (st_ == St::kSync0) {
        raw_n_ = 0;
      }
    }
    return any;
  }
  Type type() const { return (Type)type_; }
  const uint8_t* payload() const { return buf_; }
  uint32_t good() const { return good_; }
  uint32_t bad() const { return bad_; }

 private:
  bool step(uint8_t b) {
    switch (st_) {
      case St::kSync0: if (b == kSync0) st_ = St::kSync1; return false;
      case St::kSync1: st_ = b == kSync1 ? St::kType : (b == kSync0 ? St::kSync1 : St::kSync0); return false;
      case St::kType: type_ = b; st_ = St::kLen; return false;
      case St::kLen:
        len_ = b;
        if (len_ != expected_len((Type)type_) || len_ > kMaxPayload) return reject();
        got_ = 0;
        st_ = len_ ? St::kPayload : St::kCrc0;
        return false;
      case St::kPayload: buf_[got_++] = b; if (got_ == len_) st_ = St::kCrc0; return false;
      case St::kCrc0: crc_ = b; st_ = St::kCrc1; return false;
      case St::kCrc1: {
        crc_ |= (uint16_t)b << 8;
        uint8_t hdr[2 + kMaxPayload];
        hdr[0] = type_;
        hdr[1] = len_;
        memcpy(hdr + 2, buf_, len_);
        st_ = St::kSync0;
        if (crc16(hdr, len_ + 2) != crc_) return reject();
        ++good_;
        return true;
      }
    }
    return false;
  }
  enum class St : uint8_t { kSync0, kSync1, kType, kLen, kPayload, kCrc0, kCrc1 };
  bool reject() {
    ++bad_;
    rejected_ = true;
    st_ = St::kSync0;
    return false;
  }
  uint8_t raw_[kMaxPayload + 6] = {};
  int raw_n_ = 0;
  bool rejected_ = false;
  St st_ = St::kSync0;
  uint8_t type_ = 0, len_ = 0, got_ = 0;
  uint16_t crc_ = 0;
  uint8_t buf_[kMaxPayload] = {};
  uint32_t good_ = 0, bad_ = 0;
};

// ---------------------------------------------------------------- watchdog (both ends)
// The drive board: no valid Drive frame for kTimeoutMs -> safe outputs (wheels braked, knees stopped, servos held)
// and kLinkLost set; the next valid frame clears it. The brain: no Status frame -> its all_stop.
class Watchdog {
 public:
  void fed(uint32_t now_ms) {
    last_ = now_ms;
    seen_ = true;
  }
  // True while the link is good; false before the first frame and after a time-out.
  bool ok(uint32_t now_ms) const { return seen_ && now_ms - last_ <= kTimeoutMs; }

 private:
  uint32_t last_ = 0;
  bool seen_ = false;
};

// ---------------------------------------------------------------- per-motor current limit (no current sensor)
// A brushed motor's current follows from its voltage and speed: I = (V - Ke w) / R. From the motor's published
// table (stall current at the rated voltage, no-load speed), R = V / I_stall and Ke = (V - I0 R) / w0. The board
// caps each motor's voltage at I_max R + Ke w, so a stalled or blocked wheel never draws more than I_max (the
// MDD3A's 3 A continuous) even though the Pololu motor would stall at 5.5 A. PLC view: a drive's torque limit set
// from the nameplate, without a current transducer. The motor pack's own INA219 still watches the total.
struct MotorModel {
  float rated_v = 12.0f;                  // Supplier-published (Pololu 37D 12 V)
  float stall_a = 5.5f;
  float no_load_a = 0.2f;
  float no_load_wheel_rpm = 150.0f;       // 70:1 gearbox
  float r_ohm() const { return rated_v / stall_a; }
  float ke_v_per_rpm() const { return (rated_v - no_load_a * r_ohm()) / no_load_wheel_rpm; }   // at the wheel
  float current_a(float volts, float wheel_rpm) const { return (volts - ke_v_per_rpm() * wheel_rpm) / r_ohm(); }
};

// The voltage the motor may get at this speed so its current stays within +/- limit_a (same sign as the request).
inline float limit_volts(const MotorModel& m, float volts, float wheel_rpm, float limit_a, bool* held) {
  const float back = m.ke_v_per_rpm() * wheel_rpm;
  const float hi = back + limit_a * m.r_ohm(), lo = back - limit_a * m.r_ohm();
  float v = volts;
  if (v > hi) v = hi;
  if (v < lo) v = lo;
  if (held) *held = fabsf(v - volts) > 1e-4f;
  return v;
}

}  // namespace link
}  // namespace rover

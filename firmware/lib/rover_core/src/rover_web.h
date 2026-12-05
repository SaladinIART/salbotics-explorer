// Rover CP-P7: Wi-Fi phone dashboard, host-testable parts (no Arduino or ESP-IDF calls).
// The robot is its own Wi-Fi hotspot: name Salbotics-XXXX and an 8-character password, both made from the board's
// MAC address, so every robot in a lab is different (owner's choice). The phone opens http://192.168.4.1, which
// serves one page; the page talks over a WebSocket: it sends the same command lines as the serial console, and the
// robot sends a telemetry line (JSON) 10 times a second.
// One phone drives at a time (owner's choice): the first to ask gets control; the others watch.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rover_console.h"

namespace rover {

// ---------------- Wi-Fi name, password, channel ----------------
// Password letters avoid look-alikes (no 0/O, 1/l/I), so a student can copy it from the console.
constexpr char kPassAlphabet[] = "abcdefghjkmnpqrstuvwxyz23456789";
constexpr int kPassLen = 8;

inline uint32_t fnv1a(const uint8_t* d, int n, uint32_t h = 2166136261u) {
  for (int i = 0; i < n; ++i) h = (h ^ d[i]) * 16777619u;
  return h;
}

// ssid: "Salbotics-" + last 2 MAC bytes in hex (16 chars + NUL); pass: 8 letters (9 bytes).
inline void wifi_defaults(const uint8_t mac[6], char ssid[17], char pass[kPassLen + 1]) {
  snprintf(ssid, 17, "Salbotics-%02X%02X", mac[4], mac[5]);
  uint32_t h = fnv1a(mac, 6);
  const uint32_t n = sizeof(kPassAlphabet) - 1;
  for (int i = 0; i < kPassLen; ++i) {
    if (i == 4) h = fnv1a(mac, 6, h ^ 0x5A17B07Cu);     // fresh bits for the second half
    pass[i] = kPassAlphabet[h % n];
    h /= n;
  }
  pass[kPassLen] = '\0';
}

// Spread robots over the 3 channels that do not overlap (1, 6, 11), so a lab of robots shares the air better.
inline uint8_t wifi_channel(const uint8_t mac[6]) {
  static const uint8_t kCh[3] = {1, 6, 11};
  return kCh[mac[5] % 3];
}

// A password set with `wifi pass`: 8-32 printable characters without spaces (WPA2 needs at least 8).
inline bool wifi_pass_ok(const char* p) {
  const size_t n = strlen(p);
  if (n < 8 || n > 32) return false;
  for (size_t i = 0; i < n; ++i)
    if (p[i] <= ' ' || p[i] > '~') return false;
  return true;
}

// ---------------- Who may drive ----------------
// PLC view: a single-owner interlock. Socket numbers identify the phones.
class DriverLock {
 public:
  bool take(int fd) {
    if (owner_ < 0) owner_ = fd;
    return owner_ == fd;
  }
  // true if this phone was driving (the caller stops the motors)
  bool release(int fd) {
    if (owner_ != fd) return false;
    owner_ = -1;
    return true;
  }
  bool closed(int fd) { return release(fd); }
  bool may_drive(int fd) const { return fd >= 0 && owner_ == fd; }
  int owner() const { return owner_; }

 private:
  int owner_ = -1;
};

// Commands a phone may send. Not from a phone: the self-test (robot must be on its stand), single motors,
// encoder calibration, servo trim, and Wi-Fi settings (a phone must not lock everyone out). The forklift's lift
// (CP-F1) may: like every move, only from the phone that has control, and STOP on any phone stops it.
inline bool web_allowed(Cmd c) {
  switch (c) {
    case Cmd::kStop: case Cmd::kRemote: case Cmd::kGo: case Cmd::kTurn: case Cmd::kSquare: case Cmd::kHome:
    case Cmd::kZero: case Cmd::kObstacle: case Cmd::kSpeedPid: case Cmd::kLinePid: case Cmd::kLineGo:
    case Cmd::kLineCal: case Cmd::kResume: case Cmd::kVelocity: case Cmd::kFork: case Cmd::kForkHome:
    case Cmd::kJob:                     // CP-F8: start, pause, resume, stop, take over the Auto job
    case Cmd::kReset:                   // CP-V8a: Reset on the phone after the motor power was off (D-042)
    case Cmd::kSetup:                   // CP-V8b: the four setup buttons (D-046)
      return true;
    default:
      return false;
  }
}

// ---------------- Telemetry ----------------
struct Telemetry {
  uint32_t t_ms = 0;
  float batt_v = 0.0f;               // motor pack volts (D-025; the only pack before it)
  const char* batt = "";
  float motor_a = NAN;               // motor pack current, A (NAN: no INA219)
  float control_v = 0.0f;            // control pack volts
  const char* control = "";
  const char* mode = "idle";        // idle, drive, remote, move, line, test
  float rpm[kWheels] = {};
  float x = 0, y = 0, th = 0;       // m, m, rad
  float vx = 0, wz = 0;             // forward speed m/s, yaw rate rad/s (CP-P9: ROS 2 odometry and IMU)
  bool line_ok = false;
  float line_mm = 0.0f;             // line position, valid when line_ok
  bool tof_ok = false;
  uint16_t tof_mm[3] = {};          // front-left, front-right, front
  bool imu = false, obstacle_on = true;
  float spid[2] = {};               // wheel speed kp, ki
  float lpid[3] = {};               // line kp, ki, kd
  uint32_t note_id = 0;             // increases with every new note (STOP messages, move results)
  const char* note = "";
  // Forklift pack (CP-F1). JSON "lift": null without a lift; "bog": null without the steering board.
  bool lift = false;
  const char* lift_state = "";      // lift_state_name()
  bool homed = false;               // fork_mm is only known once homed (else "h":null)
  float fork_mm = 0.0f;
  bool loop_closed = false;         // the limit loop: closed = between the switches
  int8_t load = -1;                 // -1: no laser to tell; 0 / 1: a box on the forks
  bool bogie = false;
  float bogie_deg = 0.0f;
  const char* op_mode = "manual";   // CP-F6: who is in charge (op_mode_name)
  // CP-F8: the Auto job for the phone's Forklift card. JSON "job": null without a lift.
  bool job = false;
  const char* job_step = "-";       // job_step_name
  const char* job_state = "idle";   // job_state_name
  float job_a = 0.0f, job_t = 0.0f, job_d = 0.0f;   // the saved settings: approach cm, turn deg, drop cm
  // CP-O3: chassis, tilt (FYP Pro IMU) and wheel slip
  const char* chassis = "std";
  float tilt_deg = NAN;             // NAN: no IMU, or not levelled yet ("tilt":null)
  const char* tilt_state = "unknown";
  uint8_t slip = 0;                 // bit per wheel (kFL..kRR), bit 4: the turn does not match the gyro
  // CP-R9: rover 2A. JSON "r2": null on the other chassis.
  bool r2 = false;
  bool r2_link = false;             // the drive board answers
  float r2_ang[3] = {};             // differential bar, left bogie, right bogie, deg
  uint16_t r2_knee[2] = {};         // knee positions, permille
  float r2_corner[4] = {};          // corner steering FL, FR, RL, RR, deg
  uint8_t r2_faults = 0;            // drive board fault bits (drive_link.h)
  const char* r2_gate = "";         // CP-V8a: what holds motion back ("reset needed", ...), "" = nothing
  const char* r2_setup = "flat";    // CP-V8b: the active surface setup
  // the wall crawler (chassis crawler). JSON "wall": null on the other chassis.
  bool wall = false;
  bool wall_on = false;             // on a wall (gravity in the robot's plane)
  float wall_up_deg = 0.0f;         // heading against up the wall
  bool wall_module = false;         // the adhesion module is plugged in
  const char* wall_state = "holding";   // holding / sliding / falling
};

namespace detail {
inline void json_str(char*& p, char* end, const char* s) {  // writes "s" with quotes and backslashes escaped
  if (p < end) *p++ = '"';
  for (; *s && p < end - 1; ++s) {
    if (*s == '"' || *s == '\\') *p++ = '\\';
    if (p < end - 1) *p++ = (*s < ' ') ? ' ' : *s;
  }
  if (p < end) *p++ = '"';
}
}  // namespace detail

// One JSON object per frame. `you_drive` differs per phone. Returns the length (0 if the buffer was too small).
inline int telemetry_json(const Telemetry& t, bool you_drive, bool someone_drives, char* buf, int size) {
  char* p = buf;
  char* end = buf + size;
  char line[16], tof[24];
  if (t.line_ok) snprintf(line, sizeof line, "%.1f", t.line_mm);
  else snprintf(line, sizeof line, "null");
  if (t.tof_ok) snprintf(tof, sizeof tof, "[%u,%u,%u]", t.tof_mm[0], t.tof_mm[1], t.tof_mm[2]);
  else snprintf(tof, sizeof tof, "null");
  int n = snprintf(p, end - p,
                   "{\"t\":%lu,\"v\":%.2f,\"rpm\":[%.0f,%.0f,%.0f,%.0f],\"x\":%.3f,\"y\":%.3f,\"th\":%.1f,"
                   "\"vx\":%.3f,\"wz\":%.3f,"
                   "\"line\":%s,\"tof\":%s,\"imu\":%d,\"obst\":%d,\"spid\":[%.3f,%.3f],"
                   "\"lpid\":[%.2f,%.2f,%.2f],\"you\":%d,\"taken\":%d,\"nid\":%lu,\"batt\":",
                   (unsigned long)t.t_ms, t.batt_v, t.rpm[0], t.rpm[1], t.rpm[2], t.rpm[3], t.x, t.y,
                   t.th * 180.0f / (float)M_PI, t.vx, t.wz, line, tof, t.imu ? 1 : 0, t.obstacle_on ? 1 : 0, t.spid[0], t.spid[1],
                   t.lpid[0], t.lpid[1], t.lpid[2], you_drive ? 1 : 0, someone_drives ? 1 : 0,
                   (unsigned long)t.note_id);
  if (n < 0 || n >= end - p) return 0;
  p += n;
  detail::json_str(p, end, t.batt);
  char amps[16];
  if (isnan(t.motor_a)) snprintf(amps, sizeof amps, "null");
  else snprintf(amps, sizeof amps, "%.2f", t.motor_a);
  n = snprintf(p, end - p, ",\"ma\":%s,\"cv\":%.2f,\"cbatt\":", amps, t.control_v);
  if (n < 0 || n >= end - p) return 0;
  p += n;
  detail::json_str(p, end, t.control);
  if (end - p < 10) return 0;
  memcpy(p, ",\"mode\":", 8);
  p += 8;
  detail::json_str(p, end, t.mode);
  if (end - p < 10) return 0;
  memcpy(p, ",\"note\":", 8);
  p += 8;
  detail::json_str(p, end, t.note);
  if (t.lift) {
    char h[16], load[8];
    if (t.homed) snprintf(h, sizeof h, "%.1f", t.fork_mm);
    else snprintf(h, sizeof h, "null");
    if (t.load < 0) snprintf(load, sizeof load, "null");
    else snprintf(load, sizeof load, "%d", t.load ? 1 : 0);
    n = snprintf(p, end - p, ",\"lift\":{\"h\":%s,\"homed\":%d,\"loop\":%d,\"load\":%s,\"st\":", h,
                 t.homed ? 1 : 0, t.loop_closed ? 1 : 0, load);
    if (n < 0 || n >= end - p) return 0;
    p += n;
    detail::json_str(p, end, t.lift_state);
    if (end - p < 2) return 0;
    *p++ = '}';
  } else {
    n = snprintf(p, end - p, ",\"lift\":null");
    if (n < 0 || n >= end - p) return 0;
    p += n;
  }
  if (t.r2)
    n = snprintf(p, end - p, ",\"r2\":{\"link\":%d,\"ang\":[%.1f,%.1f,%.1f],\"knee\":[%u,%u],"
                 "\"cor\":[%.0f,%.0f,%.0f,%.0f],\"df\":%u", t.r2_link ? 1 : 0, t.r2_ang[0], t.r2_ang[1], t.r2_ang[2],
                 t.r2_knee[0], t.r2_knee[1], t.r2_corner[0], t.r2_corner[1], t.r2_corner[2], t.r2_corner[3],
                 (unsigned)t.r2_faults);
  if (t.r2 && n >= 0 && n < end - p) {  // CP-V8a: ,"gate":"..."}
    p += n;
    n = snprintf(p, end - p, ",\"set\":\"%s\",\"gate\":", t.r2_setup);
    if (n < 0 || n >= end - p) return 0;
    p += n;
    detail::json_str(p, end, t.r2_gate);
    if (end - p < 2) return 0;
    *p++ = '}';
    n = 0;
  } else if (!t.r2)
    n = snprintf(p, end - p, ",\"r2\":null");
  if (n < 0 || n >= end - p) return 0;
  p += n;
  if (t.wall)
    n = snprintf(p, end - p, ",\"wall\":{\"on\":%d,\"up\":%.0f,\"mod\":%d,\"st\":\"%s\"}", t.wall_on ? 1 : 0,
                 t.wall_up_deg, t.wall_module ? 1 : 0, t.wall_state);
  else
    n = snprintf(p, end - p, ",\"wall\":null");
  if (n < 0 || n >= end - p) return 0;
  p += n;
  if (t.bogie) n = snprintf(p, end - p, ",\"bog\":%.1f", t.bogie_deg);
  else n = snprintf(p, end - p, ",\"bog\":null");
  if (n < 0 || n >= end - p) return 0;
  p += n;
  if (end - p < 10) return 0;
  memcpy(p, ",\"opm\":", 7);
  p += 7;
  detail::json_str(p, end, t.op_mode);
  if (t.job) {
    n = snprintf(p, end - p, ",\"job\":{\"a\":%.0f,\"t\":%.0f,\"d\":%.0f,\"step\":", t.job_a, t.job_t, t.job_d);
    if (n < 0 || n >= end - p) return 0;
    p += n;
    detail::json_str(p, end, t.job_step);
    if (end - p < 8) return 0;
    memcpy(p, ",\"st\":", 6);
    p += 6;
    detail::json_str(p, end, t.job_state);
    if (end - p < 2) return 0;
    *p++ = '}';
  } else {
    n = snprintf(p, end - p, ",\"job\":null");
    if (n < 0 || n >= end - p) return 0;
    p += n;
  }
  {                                                       // CP-O3
    char tilt[16];
    if (isnan(t.tilt_deg)) snprintf(tilt, sizeof tilt, "null");
    else snprintf(tilt, sizeof tilt, "%.1f", t.tilt_deg);
    n = snprintf(p, end - p, ",\"tilt\":%s,\"slip\":%u,\"chas\":", tilt, (unsigned)t.slip);
    if (n < 0 || n >= end - p) return 0;
    p += n;
    detail::json_str(p, end, t.chassis);
    if (end - p < 8) return 0;
    memcpy(p, ",\"tst\":", 7);
    p += 7;
    detail::json_str(p, end, t.tilt_state);
  }
  if (end - p < 2) return 0;
  *p++ = '}';
  *p = '\0';
  return (int)(p - buf);
}

// ---------------- CSV log ----------------
// One row per telemetry frame (10 per second), kept in a ring buffer; the phone downloads it as log.csv.
struct LogRow {
  uint32_t t_ms;
  float batt_v;      // motor pack volts
  float motor_a;     // NAN without the INA219 (D-025)
  float control_v;
  int16_t rpm[kWheels];
  float x, y, th;
  float line_mm;     // NAN when no line is seen
  uint16_t tof_mm[3];
  uint8_t mode;
  int8_t load;       // -1: unknown (no lift or no laser) (CP-F1; next to mode, so the row stays 56 bytes)
  uint8_t opm;       // CP-F6: OpMode (rover_modes.h); the row is now 60 bytes (6,000 rows = 360 KB of PSRAM)
  uint8_t slip;      // CP-O3: slip bits (SlipDetector)
  float tilt_deg;    // CP-O3: NAN without the IMU; the row is now 64 bytes
  float fork_mm;     // NAN without a homed lift
  float bogie_deg;   // NAN without the steering board
  int16_t r2_ang_cdeg[3];   // CP-R9: rover 2A linkage angles (bar, left bogie, right bogie), 0.01 deg; INT16_MIN: none
  uint16_t r2_pad;          // the row is now 72 bytes (6,000 rows = 432 KB of PSRAM)
};

inline const char* csv_header() {
  return "t_s,battery_v,rpm_fl,rpm_rl,rpm_fr,rpm_rr,x_m,y_m,heading_deg,line_mm,laser_fl_mm,laser_fr_mm,"
         "laser_f_mm,mode,motor_a,control_v,fork_mm,load,bogie_deg,op_mode,tilt_deg,slip,bar_deg,bogie_l_deg,"
         "bogie_r_deg\n";
}
inline const char* mode_name(uint8_t m) {
  static const char* const kModes[] = {"idle", "drive", "remote", "move", "line", "test"};
  return m < 6 ? kModes[m] : "?";
}
inline int csv_row(const LogRow& r, char* buf, int size) {
  char line[24], amps[16], fork[16], load[4], bogie[16];
  if (isnan(r.line_mm)) line[0] = '\0';
  else snprintf(line, sizeof line, "%.1f", r.line_mm);
  if (isnan(r.motor_a)) amps[0] = '\0';
  else snprintf(amps, sizeof amps, "%.2f", r.motor_a);
  if (isnan(r.fork_mm)) fork[0] = '\0';                  // empty cell: no forklift, or not homed yet
  else snprintf(fork, sizeof fork, "%.1f", r.fork_mm);
  if (r.load < 0) load[0] = '\0';
  else snprintf(load, sizeof load, "%d", r.load ? 1 : 0);
  if (isnan(r.bogie_deg)) bogie[0] = '\0';
  else snprintf(bogie, sizeof bogie, "%.1f", r.bogie_deg);
  static const char* const kOpModes[] = {"start-up", "manual", "auto job", "taken over", "service"};
  char ang[3][12];
  for (int k = 0; k < 3; ++k) {
    if (r.r2_ang_cdeg[k] == INT16_MIN) ang[k][0] = '\0';
    else snprintf(ang[k], sizeof ang[k], "%.1f", r.r2_ang_cdeg[k] / 100.0f);
  }
  char tilt[16];
  if (isnan(r.tilt_deg)) tilt[0] = '\0';
  else snprintf(tilt, sizeof tilt, "%.1f", r.tilt_deg);
  return snprintf(buf, size, "%.2f,%.2f,%d,%d,%d,%d,%.3f,%.3f,%.1f,%s,%u,%u,%u,%s,%s,%.2f,%s,%s,%s,%s,%s,%u,%s,%s,%s\n",
                  r.t_ms / 1000.0f, r.batt_v, r.rpm[0], r.rpm[1], r.rpm[2], r.rpm[3], r.x, r.y,
                  r.th * 180.0f / (float)M_PI, line, r.tof_mm[0], r.tof_mm[1], r.tof_mm[2], mode_name(r.mode), amps,
                  r.control_v, fork, load, bogie, r.opm < 5 ? kOpModes[r.opm] : "?", tilt, (unsigned)r.slip, ang[0],
                  ang[1], ang[2]);
}

// Ring buffer on memory the caller owns (PSRAM on the robot). Oldest rows are overwritten.
class LogRing {
 public:
  LogRing(LogRow* buf, uint32_t cap) : buf_(buf), cap_(cap) {}
  void add(const LogRow& r) {
    if (!buf_ || !cap_) return;
    buf_[head_] = r;
    head_ = (head_ + 1) % cap_;
    if (n_ < cap_) ++n_;
  }
  uint32_t size() const { return n_; }
  uint32_t capacity() const { return cap_; }
  // i = 0 is the oldest row
  const LogRow& at(uint32_t i) const { return buf_[(head_ + cap_ - n_ + i) % cap_]; }
  void clear() { n_ = head_ = 0; }

 private:
  LogRow* buf_;
  uint32_t cap_;
  uint32_t head_ = 0, n_ = 0;
};

}  // namespace rover

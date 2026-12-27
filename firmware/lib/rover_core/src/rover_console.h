// Rover base CP-7: serial test console parser, host-testable. 115200 baud, one command per line.
// An empty line (just Enter) stops the motors: the student's emergency stop at the keyboard.
#pragma once
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "rover_chassis.h"
#include "rover_config.h"

namespace rover {

enum class Cmd : uint8_t {
  kStop,     // "" or "stop"
  kHelp,     // help
  kStatus,   // status
  kWatch,    // watch          toggle a 5 Hz status line
  kTest,     // test           run the self-test (wheels off the ground)
  kDrive,    // drive <speed%> <turn%> [ms]
  kMotor,    // motor <fl|rl|fr|rr> <percent> [ms]
  kRemote,   // rc <speed%> <turn%>  for a program or remote; must repeat within 300 ms
  kZero,     // zero           encoder totals to 0
  kCal,      // cal <wheel> <turns>   counts per wheel turn from a hand-turn
  kLineCal,  // lcal           line pack: spin over the line to calibrate the 4 sensors
  kLineShow, // lshow          line pack: sensor readings 5 times a second (again to turn off)
  kLineGo,   // lgo <speed%>   line pack: follow the line until Enter, stop, or the line is lost
  kLinePid,  // lpid <kp> <ki> <kd>   line pack: steering gains (saved)
  kGo,       // go <cm> [speed%]      closed loop: drive straight this far (CP-P6)
  kTurn,     // turn <deg> [speed%]   closed loop: turn on the spot, + = left
  kSquare,   // square <cm>           4 x (go, turn 90): the odometry test
  kPose,     // pose                  where the robot thinks it is
  kHome,     // home                  pose to 0, 0, 0 here
  kLaser,    // laser                 laser distances 5 times a second (again to turn off)
  kGrid,    // grid [on|off|show s]  six-wheel: the four floor sensors of v1.1 are fitted (saved; CP-N4); show: one picture
  kObstacle, // obst <on|off>         obstacle stop for forward moves (on at start)
  kSpeedPid, // spid <kp> <ki>        wheel speed gains (saved)
  kWifi,     // wifi [on|off|pass <p>]  phone dashboard hotspot (CP-P7)
  kResume,   // resume                 let a student program move the robot again after STOP (CP-P8)
  kVelocity, // vel <m/s> <rad/s>      ROS 2 cmd_vel: closed-loop speed, must repeat within 300 ms (CP-P9)
  kWheelStep, // wstep <rpm> [ms]      all 4 wheels: speed step, prints rpm every scan (FYP experiment 1, CP-P11)
  kFork,      // fork <mm>             forklift: forks to this height above home, 0..78 (CP-S7)
  kForkHome,  // fhome                 forklift: find the bottom switch, then home just above it
  kServoTrim, // strim [us] [sign]     forklift steering: show or set the servo centre and direction (saved)
  kService,   // service [off]         service mode on the stand: self-test, cal, motor, strim (CP-F6)
  kJob,       // job [cm deg cm] | job pause|resume|stop|take   forklift Auto job (CP-F7)
  kChassis,   // chassis [std|offroad|sixwheel]  wheels and gearbox (CP-O3, CP-R9; setting it: service mode, saved)
  kTraction,  // traction [on|off]     traction control (CP-T1, saved; on at first start)
  kKnee,      // knee [0-1000|drive|up|down|hold]   rover 2A knees, permille (CP-R9)
  kCornerTrim, // ctrim [fl|fr|rl|rr <us>]   six-wheel: a corner servo's centre pulse (saved)
  kAngleZero, // azero                six-wheel: the linkage angles read 0 here (on a flat floor; saved)
  kKneeStroke, // kstroke [ms]         six-wheel: the knees' full stroke time (saved)
  kBoardPid,  // bpid [kp ki]          six-wheel: the drive board's wheel speed loop gains (saved)
  kKneePot,   // kpot [down|up|reset]  six-wheel: the knee pots' ends, taken where the knees stand (saved, CP-V2c)
  kReset,     // reset                six-wheel: motion allowed again after motor power was off (CP-V8a, D-042)
  kSetup,     // setup [flat|rough|slope|kerb]   six-wheel: show or pick the surface setup (CP-V8b, D-046)
  kBoardStep, // bstep <wheel> <rpm> [ms] [from]   six-wheel: one wheel's speed step, 100 Hz CSV (CP-V8c, G2)
  kCornerScale, // cscale [fl|fr|rl|rr <us/deg>]  six-wheel: a corner servo's scale (saved, CP-V8c, G3)
  kAngleSign, // asign [bar|left|right normal|reversed]   six-wheel: an angle sensor's direction (saved, G4)
  kLevel,     // level                 six-wheel: save "level" here, on a flat floor (CP-V8c, G5)
  kCurrentZero, // izero               six-wheel: motor pack current offset, nothing running (saved, G6)
  kUnknown,
  kBadArgs,
};

// CP-F5: commands that move the wheels (they wait while the lift runs) and the lift commands (they wait until the
// wheels stand still).
inline bool is_motion_cmd(Cmd c) {
  switch (c) {
    case Cmd::kDrive: case Cmd::kMotor: case Cmd::kRemote: case Cmd::kLineCal: case Cmd::kLineGo: case Cmd::kGo:
    case Cmd::kTurn: case Cmd::kSquare: case Cmd::kVelocity: case Cmd::kWheelStep: case Cmd::kTest:
    case Cmd::kBoardStep:
      return true;
    default:
      return false;
  }
}
inline bool is_lift_cmd(Cmd c) { return c == Cmd::kFork || c == Cmd::kForkHome; }

struct Command {
  Cmd cmd = Cmd::kUnknown;
  int wheel = -1;
  int wheel6 = -1;  // CP-V8c: a six-wheel wheel (rl ml fl rr mr fr, link order) for cal and bstep
  float a = 0.0f;  // speed % or motor %, or turns for cal
  float b = 0.0f;  // turn %
  float c = 0.0f;  // third number (lpid kd)
  float d = 0.0f;  // fourth number (job drop cm)
  uint32_t ms = 0;
  char text[33] = {};  // wifi pass: the new password, case kept
};

inline const char* help_text() {
  return "Commands (Enter on an empty line stops the motors):\n"
         "  status                    battery, encoders, speeds\n"
         "  watch                     status 5 times a second (again to turn off)\n"
         "  service                   service mode, robot on its stand: test, cal, motor, strim work\n"
         "  service off               back to manual: phones and programs may drive again\n"
         "  chassis [std|offroad|sixwheel|crawler]  show or set the chassis (setting: service mode)\n"
         "  knee [0-1000|drive|up|down|hold]  six-wheel: knee target, permille of the stroke (500 = drive)\n"
         "  ctrim [fl|fr|rl|rr <us>]  six-wheel: show or set a corner servo's centre (1300-1700 us, saved)\n"
         "  azero                     six-wheel: zero the bar and bogie angles here (flat floor, saved)\n"
         "  kstroke [ms]              six-wheel: show or set the knees' full stroke time (saved)\n"
         "  bpid [kp ki]              six-wheel: show or set the drive board's speed loop (V/rpm, V/rpm.s)\n"
         "  kpot [down|up|reset]      six-wheel: knee pot ends: knees stopped fully down / up, or forget (saved)\n"
         "  reset                     six-wheel: allow motion again after the motor power was off (e-stop)\n"
         "  setup [flat|rough|slope|kerb]  six-wheel: show or pick the surface setup (Flat at power-up)\n"
         "  bstep <wheel> <rpm> [ms] [from]  six-wheel, service: one wheel (rl ml fl rr mr fr) steps to rpm, CSV 100 Hz\n"
         "  cscale [fl|fr|rl|rr <us/deg>]  six-wheel: show or set a corner servo's scale (8-14 us/deg, saved)\n"
         "  asign [bar|left|right normal|reversed]  six-wheel: show or set an angle sensor's direction (saved)\n"
         "  level                     six-wheel, service: save 'level' here (robot still on a flat floor)\n"
         "  izero                     six-wheel, service: zero the motor pack current (nothing running, saved)\n"
         "  traction [on|off]         traction control: a spinning wheel is slowed to its partner's speed (saved)\n"
         "Forklift Auto job:\n"
         "  job                       start the pick-and-drop job with the saved settings\n"
         "  job <cm> <deg> <cm>       approach 10..100 cm, turn -180..180 deg, drop 0..100 cm: save and start\n"
         "  job pause|resume|stop     pause (waits for resume), carry on, end the job\n"
         "  job take                  take over: you drive, the job waits for job resume\n"
         "  test                      self-test (service mode): wheels off the ground\n"
         "  drive <speed> <turn> [ms] drive, -100..100 %, default 1000 ms, max 5000 ms\n"
         "  motor <fl|rl|fr|rr> <percent> [ms]   one motor only\n"
         "  rc <speed> <turn>         remote drive: stops if not repeated within 300 ms\n"
         "  vel <m/s> <rad/s>         speed control (ROS 2 cmd_vel): + = forward / left; repeat within 300 ms\n"
         "  wstep <rpm> [ms]          wheel speed step on the stand (20..170 rpm, - = back), default 2000 ms; CSV\n"
         "  zero                     encoder totals to 0\n"
         "  cal <fl|rl|fr|rr> <turns> after zero, turn that wheel by hand, then save counts per turn\n"
         "  stop\n"
         "  resume                    after STOP, let your own program move the robot again\n"
         "Line follower pack:\n"
         "  lcal                      robot on the track: spins 4 s over the line to calibrate\n"
         "  lshow                     sensor readings and line position (again to turn off)\n"
         "  lgo <speed>               follow the line, 10..100 %; Enter stops\n"
         "  lpid <kp> <ki> <kd>       steering gains, 0..20 (saved)\n"
         "Forklift pack:\n"
         "  fhome                     find the bottom switch and home the forks just above it\n"
         "  fork <mm>                 forks to this height, 0..78 mm (after fhome)\n"
         "  strim [us] [1|-1]         steering servo centre 1300..1700 us and direction (saved)\n"
         "Closed loop (encoders + IMU):\n"
         "  go <cm> [speed]           drive straight, -300..300 cm, speed 10..100 % (default 50)\n"
         "  turn <deg> [speed]        turn on the spot, -720..720, + = left (default speed 40)\n"
         "  square <cm>               4 x go and turn 90: should end where it started\n"
         "  pose                      x, y (cm) and heading (deg) since start or home\n"
         "  home                      pose to 0 here\n"
         "  laser                     laser distances (again to turn off)\n"
         "  grid [on|off]             six-wheel v1.1: the four floor sensors are fitted (saved)\n"
         "  grid show fl|fr|rl|rr     what one floor sensor sees, 8 x 8 distances in mm\n"
         "  obst <on|off>             stop before obstacles on forward moves (on at start)\n"
         "  spid <kp> <ki>            wheel speed gains, kp 0..1, ki 0..5 (saved)\n"
         "Phone dashboard (Wi-Fi):\n"
         "  wifi                      hotspot name, password and address\n"
         "  wifi <on|off>             hotspot on or off (saved)\n"
         "  wifi pass <password>      new password, 8-32 characters, no spaces (saved)\n";
}

namespace detail {
inline bool parse_float(const char* s, float* out) {
  if (!s) return false;
  char* end = nullptr;
  const float v = strtof(s, &end);
  if (end == s || *end != '\0') return false;
  *out = v;
  return true;
}
inline int parse_wheel(const char* s) {
  if (!s) return -1;
  for (int w = 0; w < kWheels; ++w)
    if (strcmp(s, wheel_code(w)) == 0) return w;
  return -1;
}
inline int parse_wheel6(const char* s) {               // CP-V8c: link order, as rover_commission.h
  static const char* const k[6] = {"rl", "ml", "fl", "rr", "mr", "fr"};
  if (!s) return -1;
  for (int w = 0; w < 6; ++w)
    if (strcmp(s, k[w]) == 0) return w;
  return -1;
}
inline bool parse_ms(const char* s, uint32_t* ms) {
  if (!s) {
    *ms = kDriveDefaultMs;
    return true;
  }
  float v;
  if (!parse_float(s, &v) || v <= 0.0f) return false;
  *ms = v > (float)kDriveMaxMs ? kDriveMaxMs : (uint32_t)v;
  return true;
}
inline bool in_pct(float v) { return v >= -100.0f && v <= 100.0f; }
}  // namespace detail

// Parses one line. Case does not matter; extra spaces are fine.
inline Command parse_command(const char* line) {
  char buf[64];
  size_t n = 0;
  for (; line[n] && n < sizeof buf - 1; ++n) buf[n] = (char)tolower((unsigned char)line[n]);
  buf[n] = '\0';
  const char* tok[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  int nt = 0;
  for (char* p = strtok(buf, " \t\r\n"); p && nt < 5; p = strtok(nullptr, " \t\r\n")) tok[nt++] = p;

  Command c;
  if (nt == 0) {
    c.cmd = Cmd::kStop;
    return c;
  }
  const char* w = tok[0];
  const auto bad = [&c]() {
    c.cmd = Cmd::kBadArgs;
    return c;
  };
  if (!strcmp(w, "stop")) c.cmd = Cmd::kStop;
  else if (!strcmp(w, "help") || !strcmp(w, "?")) c.cmd = Cmd::kHelp;
  else if (!strcmp(w, "status")) c.cmd = Cmd::kStatus;
  else if (!strcmp(w, "watch")) c.cmd = Cmd::kWatch;
  else if (!strcmp(w, "test")) c.cmd = Cmd::kTest;
  else if (!strcmp(w, "zero")) c.cmd = Cmd::kZero;
  else if (!strcmp(w, "resume")) c.cmd = Cmd::kResume;
  else if (!strcmp(w, "reset")) c.cmd = Cmd::kReset;
  else if (!strcmp(w, "level")) {
    c.cmd = Cmd::kLevel;
    if (nt != 1) return bad();
  } else if (!strcmp(w, "izero")) {
    c.cmd = Cmd::kCurrentZero;
    if (nt != 1) return bad();
  } else if (!strcmp(w, "bstep")) {
    c.cmd = Cmd::kBoardStep;                               // wheel6; a: rpm; ms; b: start rpm (0 = from rest)
    c.wheel6 = detail::parse_wheel6(tok[1]);
    c.ms = 3000;
    if (nt < 3 || c.wheel6 < 0 || !detail::parse_float(tok[2], &c.a) || fabsf(c.a) < 1.0f || fabsf(c.a) > 250.0f)
      return bad();
    float ms = 0.0f;
    if (nt >= 4) {
      if (!detail::parse_float(tok[3], &ms) || ms < 100.0f || ms > 10000.0f) return bad();
      c.ms = (uint32_t)ms;
    }
    if (nt == 5 && (!detail::parse_float(tok[4], &c.b) || fabsf(c.b) > 250.0f)) return bad();
  } else if (!strcmp(w, "cscale")) {
    c.cmd = Cmd::kCornerScale;                             // wheel: corner 0-3 (FL, FR, RL, RR) or -1 show; a: us/deg
    const char* const corners[] = {"fl", "fr", "rl", "rr"};
    if (nt == 1) return c;
    if (nt != 3) return bad();
    for (int k = 0; k < 4; ++k)
      if (!strcmp(tok[1], corners[k])) c.wheel = k;
    if (c.wheel < 0 || !detail::parse_float(tok[2], &c.a) || c.a < 8.0f || c.a > 14.0f) return bad();
  } else if (!strcmp(w, "asign")) {
    c.cmd = Cmd::kAngleSign;                               // wheel: angle 0-2 (bar, left, right) or -1 show; a: 1 reversed
    const char* const angles[] = {"bar", "left", "right"};
    if (nt == 1) return c;
    if (nt != 3) return bad();
    for (int k = 0; k < 3; ++k)
      if (!strcmp(tok[1], angles[k])) c.wheel = k;
    if (c.wheel < 0) return bad();
    if (!strcmp(tok[2], "reversed")) c.a = 1.0f;
    else if (strcmp(tok[2], "normal")) return bad();
  }
  else if (!strcmp(w, "setup")) {
    c.cmd = Cmd::kSetup;                                   // a: 0 show, 1 flat, 2 rough, 3 slope, 4 kerb
    if (nt > 2) return bad();
    if (nt == 2) {
      const char* const names[] = {"flat", "rough", "slope", "kerb"};
      for (int k = 0; k < 4; ++k)
        if (!strcmp(tok[1], names[k])) c.a = (float)(k + 1);
      if (c.a == 0.0f) return bad();
    }
  }
  else if (!strcmp(w, "drive")) {
    c.cmd = Cmd::kDrive;
    if (nt < 3 || nt > 4 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) ||
        !detail::in_pct(c.a) || !detail::in_pct(c.b) || !detail::parse_ms(nt == 4 ? tok[3] : nullptr, &c.ms))
      return bad();
  } else if (!strcmp(w, "motor")) {
    c.cmd = Cmd::kMotor;
    c.wheel = detail::parse_wheel(tok[1]);
    if (nt < 3 || nt > 4 || c.wheel < 0 || !detail::parse_float(tok[2], &c.a) || !detail::in_pct(c.a) ||
        !detail::parse_ms(nt == 4 ? tok[3] : nullptr, &c.ms))
      return bad();
  } else if (!strcmp(w, "rc")) {
    c.cmd = Cmd::kRemote;
    c.ms = kRemoteHoldMs;
    if (nt != 3 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) ||
        !detail::in_pct(c.a) || !detail::in_pct(c.b))
      return bad();
  } else if (!strcmp(w, "vel")) {
    c.cmd = Cmd::kVelocity;
    c.ms = kRemoteHoldMs;
    if (nt != 3 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) || fabsf(c.a) > 1.0f ||
        fabsf(c.b) > 6.0f)
      return bad();
  } else if (!strcmp(w, "wstep")) {
    c.cmd = Cmd::kWheelStep;
    c.ms = kWheelStepMs;
    if (nt < 2 || nt > 3 || !detail::parse_float(tok[1], &c.a) || fabsf(c.a) < 20.0f || fabsf(c.a) > max_wheel_rpm() ||
        (nt == 3 && !detail::parse_ms(tok[2], &c.ms)))
      return bad();
  } else if (!strcmp(w, "cal")) {
    c.cmd = Cmd::kCal;
    c.wheel = detail::parse_wheel(tok[1]);
    c.wheel6 = detail::parse_wheel6(tok[1]);               // CP-V8c (G1): the six-wheel's middle wheels too
    if (nt != 3 || (c.wheel < 0 && c.wheel6 < 0) || !detail::parse_float(tok[2], &c.a) || c.a < 1.0f || c.a > 100.0f)
      return bad();
  } else if (!strcmp(w, "lcal")) {
    c.cmd = Cmd::kLineCal;
  } else if (!strcmp(w, "lshow")) {
    c.cmd = Cmd::kLineShow;
  } else if (!strcmp(w, "lgo")) {
    c.cmd = Cmd::kLineGo;
    if (nt != 2 || !detail::parse_float(tok[1], &c.a) || c.a < 10.0f || c.a > 100.0f) return bad();
  } else if (!strcmp(w, "lpid")) {
    c.cmd = Cmd::kLinePid;
    if (nt != 4 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) ||
        !detail::parse_float(tok[3], &c.c))
      return bad();
    if (c.a < 0 || c.a > 20 || c.b < 0 || c.b > 20 || c.c < 0 || c.c > 20) return bad();
  } else if (!strcmp(w, "go")) {
    c.cmd = Cmd::kGo;
    c.b = 50.0f;
    if (nt < 2 || nt > 3 || !detail::parse_float(tok[1], &c.a) || c.a == 0.0f || fabsf(c.a) > 300.0f ||
        (nt == 3 && !detail::parse_float(tok[2], &c.b)) || c.b < 10.0f || c.b > 100.0f)
      return bad();
  } else if (!strcmp(w, "turn")) {
    c.cmd = Cmd::kTurn;
    c.b = 40.0f;
    if (nt < 2 || nt > 3 || !detail::parse_float(tok[1], &c.a) || c.a == 0.0f || fabsf(c.a) > 720.0f ||
        (nt == 3 && !detail::parse_float(tok[2], &c.b)) || c.b < 10.0f || c.b > 100.0f)
      return bad();
  } else if (!strcmp(w, "square")) {
    c.cmd = Cmd::kSquare;
    if (nt != 2 || !detail::parse_float(tok[1], &c.a) || c.a < 10.0f || c.a > 200.0f) return bad();
  } else if (!strcmp(w, "pose")) {
    c.cmd = Cmd::kPose;
  } else if (!strcmp(w, "home")) {
    c.cmd = Cmd::kHome;
  } else if (!strcmp(w, "laser")) {
    c.cmd = Cmd::kLaser;
  } else if (!strcmp(w, "grid")) {
    c.cmd = Cmd::kGrid;                // a: 0 = state, 1 = fitted, 2 = not fitted, 3 to 6 = one sensor's picture (CP-N7)
    if (nt == 3 && !strcmp(tok[1], "show")) {
      static const char* const kEye[4] = {"fl", "fr", "rl", "rr"};
      for (int k = 0; k < 4; ++k)
        if (!strcmp(tok[2], kEye[k])) c.a = 3.0f + k;
      return c.a > 0.0f ? c : bad();
    }
    if (nt > 2 || (nt == 2 && strcmp(tok[1], "on") && strcmp(tok[1], "off"))) return bad();
    c.a = nt == 1 ? 0.0f : (strcmp(tok[1], "on") == 0 ? 1.0f : 2.0f);
  } else if (!strcmp(w, "obst")) {
    c.cmd = Cmd::kObstacle;
    if (nt != 2 || (strcmp(tok[1], "on") && strcmp(tok[1], "off"))) return bad();
    c.a = strcmp(tok[1], "on") == 0 ? 1.0f : 0.0f;
  } else if (!strcmp(w, "spid")) {
    c.cmd = Cmd::kSpeedPid;
    if (nt != 3 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) || c.a < 0 ||
        c.a > 1.0f || c.b < 0 || c.b > 5.0f)
      return bad();
  } else if (!strcmp(w, "fork")) {
    c.cmd = Cmd::kFork;
    if (nt != 2 || !detail::parse_float(tok[1], &c.a) || c.a < 0.0f || c.a > kLiftMaxTargetMm) return bad();
  } else if (!strcmp(w, "fhome")) {
    c.cmd = Cmd::kForkHome;
  } else if (!strcmp(w, "strim")) {
    c.cmd = Cmd::kServoTrim;
    c.b = 0.0f;                                            // 0 = keep the direction
    if (nt > 3 || (nt >= 2 && (!detail::parse_float(tok[1], &c.a) || c.a < kServoTrimMinUs ||
                                c.a > kServoTrimMaxUs)))
      return bad();
    if (nt == 3 && (!detail::parse_float(tok[2], &c.b) || (c.b != 1.0f && c.b != -1.0f))) return bad();
    if (nt == 1) c.a = 0.0f;                               // show only
  } else if (!strcmp(w, "traction")) {
    c.cmd = Cmd::kTraction;                                // a: 0 show, 1 on, 2 off
    if (nt > 2 || (nt == 2 && strcmp(tok[1], "on") && strcmp(tok[1], "off"))) return bad();
    c.a = nt == 1 ? 0.0f : (!strcmp(tok[1], "on") ? 1.0f : 2.0f);
  } else if (!strcmp(w, "chassis")) {
    c.cmd = Cmd::kChassis;                                 // a: 0 show, 1 std, 2 offroad, 3 rover2
    ChassisType t;
    if (nt > 2 || (nt == 2 && !parse_chassis(tok[1], &t))) return bad();
    c.a = nt == 1 ? 0.0f : (t == ChassisType::kOffroad ? 2.0f : (t == ChassisType::kRover2 ? 3.0f :
                            (t == ChassisType::kCrawler ? 4.0f : 1.0f)));
  } else if (!strcmp(w, "ctrim")) {
    c.cmd = Cmd::kCornerTrim;                              // wheel: corner 0-3 (FL, FR, RL, RR) or -1 show; a: us
    const char* const corners[] = {"fl", "fr", "rl", "rr"};
    if (nt == 1) return c;
    if (nt != 3) return bad();
    for (int k = 0; k < 4; ++k)
      if (!strcmp(tok[1], corners[k])) c.wheel = k;
    if (c.wheel < 0 || !detail::parse_float(tok[2], &c.a) || c.a < kServoTrimMinUs || c.a > kServoTrimMaxUs) return bad();
  } else if (!strcmp(w, "azero")) {
    c.cmd = Cmd::kAngleZero;
    if (nt != 1) return bad();
  } else if (!strcmp(w, "bpid")) {
    c.cmd = Cmd::kBoardPid;                                // a: kp, b: ki (V per rpm, V per rpm.s); none: show
    if (nt == 1) return c;
    if (nt != 3 || !detail::parse_float(tok[1], &c.a) || !detail::parse_float(tok[2], &c.b) || c.a <= 0.0f ||
        c.a > 1.0f || c.b < 0.0f || c.b > 10.0f)
      return bad();
  } else if (!strcmp(w, "kpot")) {
    c.cmd = Cmd::kKneePot;                                 // a: 0 show, 1 down, 2 up, 3 reset
    if (nt > 2) return bad();
    if (nt == 2) {
      if (!strcmp(tok[1], "down")) c.a = 1.0f;
      else if (!strcmp(tok[1], "up")) c.a = 2.0f;
      else if (!strcmp(tok[1], "reset")) c.a = 3.0f;
      else return bad();
    }
  } else if (!strcmp(w, "kstroke")) {
    c.cmd = Cmd::kKneeStroke;                              // a: 0 show, else ms
    if (nt > 2) return bad();
    if (nt == 2 && (!detail::parse_float(tok[1], &c.a) || c.a < 2000.0f || c.a > 20000.0f)) return bad();
  } else if (!strcmp(w, "knee")) {
    c.cmd = Cmd::kKnee;                                    // a: -1 show, 0..1000 target, 65535 hold
    if (nt > 2) return bad();
    c.a = -1.0f;
    if (nt == 2) {
      if (!strcmp(tok[1], "hold")) c.a = 65535.0f;
      else if (!strcmp(tok[1], "drive")) c.a = 500.0f;
      else if (!strcmp(tok[1], "up")) c.a = 1000.0f;
      else if (!strcmp(tok[1], "down")) c.a = 0.0f;
      else if (!detail::parse_float(tok[1], &c.a) || c.a < 0.0f || c.a > 1000.0f) return bad();
    }
  } else if (!strcmp(w, "job")) {
    c.cmd = Cmd::kJob;                                     // a: 0 start, 1 pause, 2 resume, 3 stop, 4 take over
    if (nt == 2) {
      const char* const subs[] = {"pause", "resume", "stop", "take"};
      c.a = -1.0f;
      for (int i = 0; i < 4; ++i)
        if (!strcmp(tok[1], subs[i])) c.a = (float)(i + 1);
      if (c.a < 0.0f) return bad();
    } else if (nt == 4) {                                  // job <approach cm> <turn deg> <drop cm>: save and start
      if (!detail::parse_float(tok[1], &c.b) || !detail::parse_float(tok[2], &c.c) ||
          !detail::parse_float(tok[3], &c.d) || c.b < 10.0f || c.b > 100.0f || fabsf(c.c) > 180.0f ||
          c.d < 0.0f || c.d > 100.0f)
        return bad();
      c.ms = 1;                                            // new settings given
    } else if (nt != 1) {
      return bad();
    }
  } else if (!strcmp(w, "service")) {
    c.cmd = Cmd::kService;
    if (nt > 2 || (nt == 2 && strcmp(tok[1], "off"))) return bad();
    c.a = nt == 2 ? 0.0f : 1.0f;                          // 1 = enter, 0 = leave
  } else if (!strcmp(w, "wifi")) {
    c.cmd = Cmd::kWifi;
    if (nt == 1) {
      c.a = 0.0f;
    } else if (nt == 2 && !strcmp(tok[1], "on")) {
      c.a = 1.0f;
    } else if (nt == 2 && !strcmp(tok[1], "off")) {
      c.a = 2.0f;
    } else if (nt == 3 && !strcmp(tok[1], "pass")) {
      c.a = 3.0f;
      const size_t off = (size_t)(tok[2] - buf), len = strlen(tok[2]);   // copy from the original: keep capitals
      if (len < 8 || len > 32) return bad();
      for (size_t k = 0; k < len; ++k) {
        const char ch = line[off + k];
        if (ch <= ' ' || ch > '~') return bad();
        c.text[k] = ch;
      }
      c.text[len] = '\0';
    } else {
      return bad();
    }
  } else {
    c.cmd = Cmd::kUnknown;
  }
  return c;
}

// Collects characters into lines without blocking. Returns true when a full line is ready in line().
class LineReader {
 public:
  // A line ends with CR, LF or CR LF (serial monitors differ). The LF of a CR LF pair is skipped, so it does
  // not count as an empty line (which would stop the motors right after every command).
  bool feed(char ch) {
    const bool after_cr = last_cr_;
    last_cr_ = ch == '\r';
    if (ch == '\n' && after_cr) return false;
    if (ch == '\r' || ch == '\n') {
      buf_[n_] = '\0';
      n_ = 0;
      return true;
    }
    if (n_ < sizeof buf_ - 1) buf_[n_++] = ch;
    return false;
  }
  const char* line() const { return buf_; }

 private:
  char buf_[64] = {};
  size_t n_ = 0;
  bool last_cr_ = false;
};

}  // namespace rover

// SalboticsRobot library (CP-P8, D-023): everything the robot does, behind the student API in SalboticsRobot.h.
// This file grew from the rover firmware's main.cpp (CP-7 to CP-P7); its sections keep their CP history below.
// Rover base (D-021) CP-7: drive, encoders, battery guard, serial test console and self-test.
// CP-P6 (D-023): wheel speed PID, odometry with the IMU's gyro, go / turn / square moves, laser sensors and the
// obstacle stop. The closed-loop logic is in lib/rover_core (rover_speed.h, rover_odom.h, rover_motion.h, rover_tof.h).
// CP-S4 (D-024): forklift steering bogie. When a PCA9685 servo board answers on J14 at start-up, every closed-loop
// path (moves, vel, and drive()/rc turned closed-loop) goes through SteerController (rover_steer.h): 4 wheel speeds
// on the steering geometry plus the servo angle; the rear motors roll the bogie round while it swings.
// CP-P7: Wi-Fi phone dashboard (web_server.cpp, rover_web.h). Phones send console lines; one phone drives at a time,
// any phone can STOP; a phone's drive lines are `rc` lines, so a lost link stops the robot within 300 ms.
// Board: ESP32-S3-DevKitC-1 N16R8, USB cable in the "COM" (UART) port, 115200 baud. Build: pio run -e rover
//
// Scan cycle (50 Hz, like a PLC scan):
//   read battery -> read encoders, gyro, pose -> read console -> self-test, line, move or manual drive
//   -> safety gates (battery, hold timer, obstacle) -> motor outputs
// Safety gates, any one stops the motors at once (no ramp):
//   - battery cut-off (6.4 V for 2 s) or no battery
//   - motion hold ran out: console commands end on time; a remote (rc) that goes quiet for 300 ms = lost link
//   - Enter on an empty line, or "stop"
//   - a laser sensor sees an obstacle inside the stopping gap on a forward move (FYP Pro, `obst off` to disable)
// All logic lives in lib/rover_core (host-tested: pio test -e native). This file only connects it to the pins.
#include <Arduino.h>

#include "SalboticsRobot.h"
#include "grid_sensors.h"
#include "rover_lookout.h"
#include <Preferences.h>
#include <Wire.h>

#include <VL53L0X.h>
#include <esp_mac.h>

#include "driver/pulse_cnt.h"
#include "rover_battery.h"
#include "rover_power.h"
#include "rover_config.h"
#include "rover_console.h"
#include "rover_drive.h"
#include "rover_line.h"
#include "rover_chassis.h"
#include "rover_commission.h"
#include "rover_job.h"
#include "rover_modes.h"
#include "rover_motion.h"
#include "rover_safety.h"
#include "rover_selftest.h"
#include "rover_setups.h"
#include "rover_steer.h"
#include "rover_stuck.h"
#include "rover_lift.h"
#include "rover_scan_time.h"
#include "rover_tof.h"
#include "rover_web.h"
#include "rover2.h"
#include "rover_wall.h"
#include "web_server.h"

namespace {
using namespace rover;

constexpr uint32_t kWatchMs = 200;
constexpr uint32_t kLookSayMs = 2000;    // Design (CP-N4): a stop by the floor sensors is told again after this long
constexpr uint32_t kTestDelayMs = 3000;
constexpr uint32_t kLowBeepEveryMs = 5000;
constexpr int kPcntLimit = 30000;  // hardware counter wraps here; the driver adds it to a 32-bit total

pcnt_unit_handle_t g_unit[kWheels] = {};
Preferences g_prefs;
BatteryMonitor g_batt;
MotionGuard g_guard;
SelfTest g_test;
LineReader g_reader;
Ramp g_ramp[kWheels];

float g_target_v[kWheels] = {};
float g_cpr = kDefaultCountsPerRev;
int32_t g_offset[kWheels] = {};
int32_t g_counts[kWheels] = {};
int32_t g_prev[kWheels] = {};
float g_rpm[kWheels] = {};
bool g_remote = false;  // current motion came from rc (so a timeout means a lost link)
bool g_watch = false;
uint32_t g_last_tick = 0, g_last_watch = 0, g_last_low_beep = 0, g_test_at = 0;
int g_results_printed = 0;
int g_prompted = -1;
BattState g_last_state = BattState::kAbsent;
bool g_batt_reported = false;
// D-025 (CP-B4): two packs. g_batt is the control pack (GPIO 1 divider); the motor pack is read by the INA219 (U3).
BatteryMonitor g_mbatt;
PowerGate g_power;
CurrentFilter g_mamps;
int g_ina_fails = 0;
BattState g_last_mstate = BattState::kAbsent;
bool g_mbatt_reported = false;

// --- Line follower pack (CP-10): ADS1115 on the pack I2C bus, 4 IR modules on AIN0-3 ---
constexpr uint8_t kAdsAddr = 0x48;      // ADDR pin to GND
constexpr uint8_t kPackSda = rover::kI2cSda, kPackScl = rover::kI2cScl;
constexpr uint32_t kAdsConvUs = 1300;   // one conversion at 860 samples/s takes 1.17 ms
constexpr uint32_t kLineHoldMs = 200;   // line modes refresh the motion hold every scan
enum class LineMode : uint8_t { kOff, kCal, kFollow };
bool g_line_present = false, g_line_cal_ok = false, g_line_show = false;
LineMode g_line_mode = LineMode::kOff;
uint32_t g_line_since = 0, g_last_line_show = 0;
int32_t g_line_raw[kLineSensors] = {};
int g_ads_ch = 0;
bool g_ads_busy = false;
uint32_t g_ads_started_us = 0;
LineSensorCal g_line_cal[kLineSensors];
LineCalibrator g_calib;
LineFollower g_follow;

// --- Closed loop (CP-P6) ---
Odometry g_odo;
GyroBias g_gbias;
MotionPlanner g_plan;
WheelSpeedPid g_pid[kWheels];
// Forklift steering bogie (D-024): found at start-up when a PCA9685 answers on J14
bool g_steer_ok = false;
bool g_steer_fault = false;            // the servo board stopped answering: no motion until restart
int g_servo_fails = 0;
uint16_t g_servo_counts = 0xFFFF;      // last pulse written (only changes are sent)
SteerController g_steer;
void lift_write(int dir);
bool any_tof();
float motor_volts();
float g_servo_centre = kServoCentreUs;   // CP-S7: bench trim from the console (`strim`, saved)
float g_servo_sign = kSteerServoSign;
uint32_t g_servo_last_ms = 0;            // heartbeat: the board is written at least every kServoRefreshMs

// Forklift lift (CP-S7): H-bridge on pack header GPIO 41 / 42 (sigma-delta outputs), limit loop on GPIO 47
Lift g_lift;
LoadSensor g_load;
Job g_job;                              // CP-F7: the forklift Auto job (step chain)
JobParams g_job_p;                      // its settings (saved: job_a, job_t, job_d)
ModeMachine g_modes;                    // CP-F6: who is in charge (start-up, manual, auto job, taken over, service)
LiftTravelInterlock g_ilock;            // CP-F5: lift only when stopped, moves wait for the lift
TravelCaps g_caps;                      // CP-F5: this scan's speed caps (forks raised, creep near a load)
const char* g_lift_note = "";
bool g_imu_ok = false;
float g_gyro = 0.0f;                   // bias-corrected yaw rate, rad/s
TiltGuard g_tilt;                       // CP-O3: accelerometer tilt against "level" learnt after start-up
SlipDetector g_slip;                    // CP-O3: wheel slip warnings
uint8_t g_slip_shown = 0;
bool g_traction_on = true;              // CP-T1: traction control (prefs "traction")
uint8_t g_traction_held = 0;            // wheels held back this scan
// CP-R9: rover 2A behind the drive board (chassis rover2): the link on the pack header J18 (5 V, GND, GPIO 41 TX,
// GPIO 42 RX; the forklift lift uses those pins, so rover 2A has no forklift).
constexpr uint8_t kLinkTxPin = 41, kLinkRxPin = 42;
constexpr uint32_t kR2ConfigEveryMs = 2000;   // Design: Config resent every 2 s (a drive board reset gets it back)
r2::Rover2 g_r2;
link::Parser g_r2_parser;
uint16_t g_knee_pm = link::kKneeHold;   // knee target (hold: nothing moves); `knee` in the console
uint8_t g_r2_faults_shown = 0;
bool g_r2_link_shown = false;
double g_r2_counts[kWheels] = {};       // the virtual skid robot's encoder totals
uint32_t g_r2_config_ms = 0;
// CP-V8a (D-042, D-045): Explorer 6 stops, latches and permissives (rover_safety.h)
safety::ResetLatch g_reset;             // motion only after `reset` (or phone Reset), at power-up and after the e-stop
safety::SensorWatch g_tof_watch[kTofSensors], g_imu_watch;   // E6_GAPS A4, A5: a sensor that dies while running
bool g_tof_fresh[kTofSensors] = {};      // a believable reading since the last scan
safety::TiltHold g_tilt_hold;           // over 30 deg: held stop, a person's moves at up to 20 %, released under 27
bool g_test_failed = false;             // the last six-wheel self-test failed (prefs "r2testfail")
safety::StartWait g_start_shown = safety::StartWait::kNone;
// CP-V8b (D-046): the surface setup and its guards (rover_setups.h)
setups::Selector g_setup;               // Flat at power-up, not saved
setups::KerbGate g_kerb_gate;
setups::Edge g_flat_warn, g_kerb_close, g_kerb_refused, g_steer_note, g_knees_low;
uint16_t g_sent_stall = 0;              // the wheel_stall_ms the drive board has now
// CP-B3: crawler 2B on a wall (chassis crawler)
wall::Reading g_wall;
wall::SlideGuard g_slide;
bool g_module_ok = true;                // the adhesion module's present wire (GPIO 47, low = fitted)
r2::Inchworm g_inch;                    // CP-R10: the inchworm crawl (recovery try 3)
r2::WheelTest g_r2test;                 // the six-wheel self-test (wheels in the air)
// CP-V8c (D-045, G1-G7): commissioning
commission::BoardStep g_bstep;          // G2: one wheel's speed step, CSV of the drive board's Status at 100 Hz
commission::WheelZero g_r2_zero;        // G7: the six raw counts at the last `zero`
commission::LevelTaker g_level_take;    // G5: `level` averages 0.5 s of gravity...
bool g_level_taking = false;
commission::LevelTaker g_level_check;   // ...and at start-up, 0.5 s at rest is checked against the saved level
bool g_level_saved = false;
int g_r2test_shown = 0;
Pose g_inch_from;                       // where the crawl started
uint16_t g_r2_wait_knee = link::kKneeHold;   // a recovery step waits for the knees to reach this
bool g_r2_lifted = false;               // the recovery raised the knees: back to drive height when it ends
TipLock g_tip;                          // CP-T1: tipped over (on its side or roof)
StuckDetector g_stuck;                  // CP-T2: stuck detection...
Recovery g_recover;                     // ...and the robot freeing itself
StuckMove g_rec_move = StuckMove::kGo;  // the interrupted move, to carry on with
Pose g_rec_from;
float g_rec_dist = 0.0f, g_rec_target = 0.0f, g_rec_speed = kRecoverSpeedPct;
int g_square_left = 0;                 // square: moves still to queue (go, turn, go, turn, ...)
float g_square_cm = 0.0f;
VL53L0X g_tof[kTofSensors];
bool g_tof_ok[kTofSensors] = {};
TofFilter g_tof_f[kTofSensors];
uint16_t g_tof_mm[kTofSensors] = {kTofFarMm, kTofFarMm, kTofFarMm};
lookout::Lookout g_look;               // CP-N4 (D-048): the four floor sensors of v1.1
lookout::Say g_look_slow, g_look_warn;
uint32_t g_look_said = 0;
lookout::Why g_look_why = lookout::Why::kNone;
bool g_laser_show = false, g_obstacle_on = true;
uint16_t g_obst_mm[kTofSensors] = {kTofFarMm, kTofFarMm, kTofFarMm};   // CP-V8b: the floor rule applied (six-wheel)
uint32_t g_last_laser_show = 0;
constexpr uint32_t kMoveHoldMs = 200;  // closed-loop moves refresh the motion hold every scan

// --- Student API state (CP-P8) ---
bool g_sketch_drive = false;           // drive() from the sketch: refreshed every scan until stop() or a safety stop
float g_sketch_v[kWheels] = {};
int g_move_result = 0;                 // 0 none, 1 running, 2 done, 3 stopped or refused
uint32_t g_serial_log_ms = 0, g_last_serial_log = 0;
bool g_serial_log_header = false;
bool g_hold = false;
bool g_vel = false;                    // `vel` (ROS 2 cmd_vel) running: closed-loop wheel speeds
bool g_wstep = false;                  // `wstep`: the vel loop at a fixed wheel rpm, printing rpm every scan (CP-P11)
uint32_t g_wstep_t0 = 0;
float g_wstep_rpm = 0.0f;
float g_vel_v = 0.0f, g_vel_w = 0.0f;                   // a person pressed STOP: the sketch's moves stay refused until `resume`

// --- Phone dashboard (CP-P7) ---
char g_ssid[17] = "", g_wifi_pass[33] = "";
uint8_t g_wifi_ch = 1;
bool g_wifi_on = true;
DriverLock g_driver;
char g_note[160] = "";                         // CP-F1: long enough for the lift's notes
uint32_t g_note_id = 0, g_last_telemetry = 0;
constexpr uint32_t kTelemetryMs = 100;           // 10 frames a second to the phones and into the log
constexpr uint32_t kLogRowsPsram = 6000;         // 10 minutes at 10 rows a second (PSRAM)
constexpr uint32_t kLogRowsRam = 1200;           // 2 minutes if there is no PSRAM
LogRing* g_log = nullptr;

void note(const char* fmt, const char* arg = "") {   // the last message, shown on every phone
  snprintf(g_note, sizeof g_note, fmt, arg);
  ++g_note_id;
}

ScanTime g_scan_time;                            // the brain's own cycle time: shown by `status`, said when late

// --- Buzzer: n beeps of on_ms, without blocking the scan ---
int g_beeps_left = 0;
uint32_t g_beep_ms = 0, g_beep_next = 0;
bool g_beep_on = false;
void beep(int n, uint32_t on_ms) {
  g_beeps_left = n;
  g_beep_ms = on_ms;
  g_beep_next = millis();
  g_beep_on = false;
}
void beeper_update(uint32_t now) {
  if (g_beeps_left <= 0 || (int32_t)(now - g_beep_next) < 0) return;
  g_beep_on = !g_beep_on;
  digitalWrite(kBuzzerPin, g_beep_on ? HIGH : LOW);
  if (!g_beep_on) --g_beeps_left;
  g_beep_next = now + g_beep_ms;
}

// --- Encoders: one hardware pulse counter unit per wheel, both channels = 4 counts per encoder pulse ---
bool on_reach(pcnt_unit_handle_t, const pcnt_watch_event_data_t*, void*) { return false; }

void setup_encoder(int w) {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -kPcntLimit;
  ucfg.high_limit = kPcntLimit;
  ucfg.flags.accum_count = 1;
  ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &g_unit[w]));
  pcnt_glitch_filter_config_t fcfg = {};
  fcfg.max_glitch_ns = 1000;  // ignore spikes shorter than 1 us (motor noise on the encoder wires)
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(g_unit[w], &fcfg));
  const int a = kEncoderPins[w][0], b = kEncoderPins[w][1];
  pcnt_chan_config_t ca = {};
  ca.edge_gpio_num = a;
  ca.level_gpio_num = b;
  pcnt_chan_config_t cb = {};
  cb.edge_gpio_num = b;
  cb.level_gpio_num = a;
  pcnt_channel_handle_t cha = nullptr, chb = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(g_unit[w], &ca, &cha));
  ESP_ERROR_CHECK(pcnt_new_channel(g_unit[w], &cb, &chb));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(g_unit[w], kPcntLimit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(g_unit[w], -kPcntLimit));
  pcnt_event_callbacks_t cbs = {};
  cbs.on_reach = on_reach;  // registering a callback makes the driver install the interrupt that keeps the total
  ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(g_unit[w], &cbs, nullptr));
  ESP_ERROR_CHECK(pcnt_unit_enable(g_unit[w]));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(g_unit[w]));
  ESP_ERROR_CHECK(pcnt_unit_start(g_unit[w]));
}

int32_t read_encoder_raw(int w) {
  int c = 0;
  pcnt_unit_get_count(g_unit[w], &c);
  return kEncoderInvert[w] ? -c : c;
}

float read_battery() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; ++i) mv += analogReadMilliVolts(kBatteryPin);
  return divider_to_battery_v(mv / 8.0f);
}

void write_motor(int w, float duty) {
  const PinPwm p = mdd3a(duty, kMotorInvert[w]);
  ledcWrite(kMotorPins[w][0], p.a);
  ledcWrite(kMotorPins[w][1], p.b);
}

// Safe stop: outputs to 0 at once (MDD3A brakes), no ramp.
void all_stop(const char* why) {
  g_recover.clear();                   // CP-T2: a stop ends a recovery too
  g_inch.stop();                       // CP-R10: and a crawl or a knee move it waited for
  g_r2test.abort();
  if (g_bstep.active()) Serial.println("bstep stopped.");
  g_bstep.stop();                      // CP-V8c (G2)
  g_r2_wait_knee = link::kKneeHold;
  g_stuck.reset();
  if (why) g_ilock.clear();            // CP-F5: a stop with a reason also drops a waiting lift or move
  if (why && g_job.active()) {         // CP-F7: STOP, battery, a lost servo board... end the job
    g_job.stop(why);
    g_modes.job_ended();
  }
  if (g_plan.active() || g_square_left > 0) g_move_result = 3;
  g_sketch_drive = false;
  g_vel = false;
  g_wstep = false;
  g_guard.stop();
  g_remote = false;
  g_plan.stop();
  g_square_left = 0;
  for (WheelSpeedPid& p : g_pid) p.reset();
  g_steer.hold();                      // the bogie stays exactly where it is
  if (why) {                           // a stop with a reason (Enter, STOP, battery, obstacle...) stops the lift
    g_lift.stop();
    lift_write(0);
    g_knee_pm = link::kKneeHold;       // CP-R9: and the rover 2A knees
  }
  if (why) note("STOP: %s", why);
  for (int w = 0; w < kWheels; ++w) {
    g_target_v[w] = 0.0f;
    g_ramp[w].reset();
    write_motor(w, 0.0f);
  }
  if (why) Serial.printf("STOP: %s\n", why);
}

// A normal stop with the forks raised: the targets go to 0 but the soft-start ramp brings the wheels down to 0
// over at most 0.5 s instead of braking at once (FORKLIFT.md firmware rule 1). Safety stops still use all_stop().
void soft_stop() {
  g_sketch_drive = false;
  g_vel = false;
  g_guard.stop();
  g_remote = false;
  for (WheelSpeedPid& p : g_pid) p.reset();
  g_steer.hold();
  for (int w = 0; w < kWheels; ++w) g_target_v[w] = 0.0f;
}

// ---------------------------------------------------------------- rover 2A (CP-R9)
r2::Turn g_r2_asked = r2::Turn::kFromSpeeds;   // this scan's closed-loop command: a spin or an arc
bool motors_ok();
bool recover_apply(Recovery::Step s, uint32_t now);
void recover_give_up(StuckSign why);
link::Config g_r2cfg;                  // the six-wheel settings sent to the drive board (corner trims, angle zeros,
                                        // knee stroke: saved as "r2cfg"); the rest are the defaults

void r2_send_config() {
  uint8_t f[link::kMaxPayload + 6];
  // CP-V8b: the saved settings with the active setup's stall time and current limit (Kerb's while crawling)
  const link::Config c = setups::config_for(g_r2cfg, g_setup.active(), g_inch.active());
  g_sent_stall = c.wheel_stall_ms;
  const int n = link::frame(link::Type::kConfig, c, f);
  Serial1.write(f, n);
}

// CP-V8b: what the setup gates read (E6_MOTION section 3)
bool r2_moving() {
  for (int i = 0; i < r2::kWheels6; ++i)
    if (fabsf(g_r2.last().wheel_rpm_x10[i] / 10.0f) > setups::kMovingRpm) return true;
  return false;
}
const char* r2_request_setup(setups::Source src, setups::Setup want) {
  setups::Context cx;
  cx.moving = r2_moving();
  for (int k = 0; k < r2::kServos; ++k) cx.max_corner_deg = fmaxf(cx.max_corner_deg, fabsf(g_r2.corner_deg(k)));
  cx.tilt_known = g_tilt.level_known();
  cx.tilt_deg = g_tilt.angle_deg();
  const setups::Setup was = g_setup.active();
  const char* why = g_setup.request(src, want, cx);
  if (!why && g_setup.active() != was) r2_send_config();   // the new stall time and current limit, now
  return why;
}

void r2_setup() {
  link::Config saved;
  const size_t stored = g_prefs.getBytesLength("r2cfg");
  if (commission::saved_block_fits(stored) && g_prefs.getBytes("r2cfg", &saved, sizeof saved) == sizeof saved)
    g_r2cfg = saved;
  else if (stored)                     // CP-V8c: Config grew (G3, G4, G6); an old block is not guessed at
    Serial.printf("Six-wheel: the saved settings are from an older firmware (%u bytes, now %u): NOT used, defaults "
                  "sent. Commission again (E6_COMMISSIONING).\n", (unsigned)stored, (unsigned)sizeof g_r2cfg);
  float lv[3];                         // CP-V8c (G5): the level saved on a flat floor
  if (g_prefs.getBytes("r2level", lv, sizeof lv) == sizeof lv) {
    g_tilt.set_level(lv);
    g_level_saved = true;
  } else {
    Serial.println("Six-wheel: no saved level: the tilt is taken from start-up. In service, on a flat floor: level.");
  }
  Serial1.begin(link::kBaud, SERIAL_8N1, kLinkRxPin, kLinkTxPin);
  r2_send_config();
  Serial.println("Six-wheel: drive board link on J18 (GPIO 41 TX, 42 RX, 460800 baud). Knees hold until `knee`.");
  Serial.printf("Six-wheel: %u counts per wheel turn on the drive board (cal sets it).\n",
                (unsigned)g_r2cfg.counts_per_rev);
  Serial.println("Six-wheel: type reset (or Reset on the phone) once the motor power is on: nothing moves before.");
  g_test_failed = g_prefs.getBool("r2testfail", false);   // CP-V8a (D-045 4): a restart does not clear it
  if (g_test_failed) Serial.println("Six-wheel: the last self-test FAILED: motion refused until service, test passes.");
}

void r2_poll(uint32_t now) {
  while (Serial1.available() > 0) {
    if (!g_r2_parser.feed((uint8_t)Serial1.read())) continue;
    if (g_r2_parser.type() != link::Type::kStatus) continue;
    link::Status st;
    link::unpack(g_r2_parser.payload(), &st);
    g_r2.status(st, now);
    if (g_bstep.active()) {            // CP-V8c (G2): the drive board's own rpm and applied volts, 100 Hz
      char row[64];
      commission::step_row(row, sizeof row, g_bstep.next_row_ms(), g_bstep.target(), st, g_bstep.wheel());
      Serial.println(row);
    }
    // the motor pack is on the drive board (its INA219): it gates the motors here as the carrier's does on the kit
    g_power.ina_present = true;
    g_mamps.update(st.pack_ma / 1000.0f);
    g_power.motor = g_mbatt.update(r2::pack_as_2s(st.pack_mv / 1000.0f), now);
    if (g_reset.update(true, st.pack_mv)) {       // CP-V8a (D-042): the e-stop cut the motor power
      all_stop("motor power off (e-stop): when it is back, RESET on the robot, then reset here");
      beep(3, 150);
    }
  }
  if (now - g_r2_config_ms >= kR2ConfigEveryMs) {
    g_r2_config_ms = now;
    r2_send_config();
  }
  const bool ok = g_r2.link_ok(now);
  if (ok != g_r2_link_shown) {
    g_r2_link_shown = ok;
    Serial.printf("Six-wheel: drive board %s.\n", ok ? "answering" : "NOT answering (check the J18 cable and its power)");
    if (!ok) note("Drive board not answering");
  }
  const uint8_t f = ok ? g_r2.last().faults : 0;
  if (f != g_r2_faults_shown) {
    const uint8_t on = f & ~g_r2_faults_shown;
    uint8_t stop = safety::new_stop_faults(f, g_r2_faults_shown);
    if (g_reset.needed()) stop &= (uint8_t)~link::kLinkLost;   // before reset nothing moves (and start-up's own)
    g_r2_faults_shown = f;
    if (on & link::kCurrentLimit) Serial.println("Six-wheel: a wheel is held to its 3 A limit (blocked or stalled).");
    if (on & link::kAngleSensor) Serial.println("Six-wheel: an angle sensor does not answer (J19-J21).");
    if (on & link::kPackLow) Serial.println("Six-wheel: motor pack low (drive board).");
    if (on & link::kKneeFault)
      Serial.println("Six-wheel: knees stopped: a knee pot reads off its ends (wire), or a knee stalled or ran the "
                     "wrong way. `knee hold` clears.");
    if (on & link::kWheelStall)
      Serial.printf("Six-wheel: a wheel had drive but did not turn for %u ms: the robot stopped.\n", g_sent_stall);
    if (on & link::kWheelReversed)
      Serial.println("Six-wheel: a wheel turned against its command for 0.5 s (motor or encoder leads swapped, or "
                     "pushed back): the robot stopped.");
    if (on & link::kOutputFault) {
      Serial.println("Six-wheel: drive board outputs fault: a PCA9685 write failed or the board restarted on its "
                     "watchdog. Wheels braked, knees stopped; settings sent again.");
      r2_send_config();                // a restarted board has lost its settings
    }
    if (on & link::kLinkLost) Serial.println("Six-wheel: the drive board lost our frames (watchdog).");
    if (stop) {                        // CP-V8a (E3-E6): these stop the whole robot; STOP acknowledges them
      all_stop(safety::stop_fault_why(stop));
      beep(3, 150);
    }
  }
}

// The drive board's motor check (motor_check.h): a motor that newly does not pull stops the robot like a lost sensor does.
uint8_t g_dead_shown = 0;
const char* dead_motor_names(uint8_t dead) {
  static char s[80];                   // all six names with commas: 73
  int n = 0;
  s[0] = 0;
  for (int w = 0; w < r2::kWheels6; ++w)
    if ((dead >> w & 1) && n < (int)sizeof s) n += snprintf(s + n, sizeof s - n, "%s%s", n ? ", " : "", r2::wheel6_name(w));
  return s;
}
void r2_motor_watch() {
  if (!g_r2.link_ok(millis())) return;
  const uint8_t dead = g_r2.last().dead_motors;
  if (dead == g_dead_shown) return;
  const uint8_t on = dead & ~g_dead_shown, off = g_dead_shown & ~dead;
  static bool counting = false;        // several can die at once: count for one more round, then stop once with all of them
  static uint32_t since = 0;
  if (on) {
    if (!counting) since = millis();
    counting = true;
    if (r2_moving() && millis() - since < safety::kDeadCountMs) return;
  }
  counting = false;
  g_dead_shown = dead;
  if (off) {
    Serial.printf("Motor pulling again: %s.\n", dead_motor_names(off));
    note("Motor pulling again: %s", dead_motor_names(off));
  }
  if (!on) return;
  static char why[150];                // the reset latch keeps the pointer
  snprintf(why, sizeof why, "motor not pulling: %s. %s", dead_motor_names(dead), safety::dead_todo(dead));
  g_reset.trip(why);
  all_stop(why);
  beep(3, 150);
}

// The six measured wheels -> the virtual skid robot's four wheels (rpm and encoder totals) for the rest of the brain.
void r2_virtual_encoders(float dt_s) {
  float l = 0.0f, r = 0.0f;
  if (g_r2.seen()) g_r2.virtual_wheels(&l, &r);
  for (int w = 0; w < kWheels; ++w) {
    const float mps = is_left(w) ? l : r;
    g_rpm[w] = mps_to_rpm(mps);
    g_r2_counts[w] += g_rpm[w] / 60.0 * g_cpr * dt_s;
    g_counts[w] = (int32_t)llround(g_r2_counts[w]);
  }
}

// The brain's (ramped) wheel volts -> a Drive frame.
void r2_output(const float out_v[kWheels], float dt_s, uint32_t now) {
  const float k = max_wheel_mps() / kMotorMaxVolts;
  float left = 0.5f * (out_v[kFL] + out_v[kRL]) * k, right = 0.5f * (out_v[kFR] + out_v[kRR]) * k;
  const bool brake = !motors_ok() || g_tip.tipped() || g_reset.brake();    // CP-V8a: no motion before `reset`
  const bool still = brake || g_reset.needed();   // after a fault stop: no motion either, but the wheels hold their place
  if (g_tilt_hold.held() || g_reset.needed()) g_knee_pm = link::kKneeHold;  // and no knee moves (D-045 3)
  r2::Rover2::Out o;
  if (g_bstep.active()) {              // CP-V8c (G2): one wheel's step; the others 0, corners straight, knees hold
    float rpm6[r2::kWheels6], mps6[r2::kWheels6];
    const bool on = !still && g_r2.link_ok(now) && g_bstep.step((uint32_t)lroundf(dt_s * 1000.0f), rpm6);
    for (int i = 0; i < r2::kWheels6; ++i) mps6[i] = on ? rpm6[i] / 60.0f * (float)M_PI * r2::kWheelD : 0.0f;
    o = g_r2.step_wheels(mps6, link::kKneeHold, dt_s);
    if (!on) {
      g_bstep.stop();
      Serial.println(still || !g_r2.link_ok(now) ? "bstep stopped." : "bstep done.");
    }
  } else if (g_r2test.running()) {     // the six-wheel self-test drives one wheel at a time
    float tgt[r2::kWheels6];
    const bool on = g_r2.link_ok(now) && g_r2test.step(g_r2.last().wheel_rpm_x10, dt_s, tgt);
    o = g_r2.step_wheels(tgt, link::kKneeHold, dt_s);
    for (; g_r2test_shown < g_r2test.count(); ++g_r2test_shown) {
      const r2::WheelTest::Result& r = g_r2test.result(g_r2test_shown);
      const bool pass = r.hint == r2::WheelTest::Hint::kPass;
      Serial.printf("%s  %-12s %-8s %6.1f rpm  (expected %.0f)%s%s\n", pass ? "PASS" : "FAIL", r2::wheel6_name(r.wheel),
                    r.dir > 0 ? "forward" : "backward", r.rpm, r.dir * r2::kTestRpm, pass ? "" : ": ",
                    r2::wheel_test_hint(r.hint));
    }
    if (!on) {
      g_r2test.abort();
      const int f = g_r2test.failures();
      if (!g_r2.link_ok(now)) {
        Serial.println("SELF-TEST stopped: the drive board is not answering.");
      } else {
        Serial.printf("SELF-TEST %s: %d of %d checks passed\n", f ? "FAIL" : "PASS", g_r2test.count() - f,
                      g_r2test.count());
        g_test_failed = f != 0;          // CP-V8a (D-045 4): saved; motion refused until a test passes
        g_prefs.putBool("r2testfail", g_test_failed);
        if (g_test_failed) note("Self-test FAILED: motion refused until a test passes");
      }
      beep(f ? 3 : 1, f ? 150 : 600);
    }
  } else if (g_inch.active() && !still) {     // CP-R10: the crawl drives the wheels and the knees itself
    const Pose& at = g_odo.pose();
    const float gained = (at.x - g_inch_from.x) * cosf(g_inch_from.th) + (at.y - g_inch_from.y) * sinf(g_inch_from.th);
    float wheel[r2::kWheels6];
    uint16_t knee = link::kKneeDrive;
    const link::Status& st = g_r2.last();
    const r2::Inchworm::Result res =
        g_inch.step(st.knee_pm[0], st.faults & link::kKneeFault, gained, dt_s, wheel, &knee);
    g_knee_pm = knee;
    o = g_r2.step_wheels(wheel, g_knee_pm, dt_s);
    if (res == r2::Inchworm::Result::kDone) {
      Serial.printf("Inchworm: %d cycles, %.0f cm.\n", g_inch.cycles_done(), gained * 100.0f);
      if (!recover_apply(g_recover.done(), now)) recover_give_up(StuckSign::kNoProgress);
    } else if (res != r2::Inchworm::Result::kRunning) {
      Serial.printf("Inchworm: %s.\n", res == r2::Inchworm::Result::kNoProgress ? "two cycles gained under 2 cm"
                                                                                 : "the knees did not move");
      recover_give_up(StuckSign::kNoProgress);
    }
  } else {
    if (still) left = right = 0.0f;
    o = g_r2.step(left, right, brake, g_knee_pm, g_traction_on, dt_s, setups::row(g_setup.active()).steer,
                  g_r2_asked);
    if (g_steer_note.rose(o.steer_limited)) {   // CP-V8b: said once each time it starts
      const bool kerb = g_setup.active() == setups::Setup::kKerb;
      Serial.println(kerb ? "Kerb: steering locked straight." : "Slope: no spin on a slope; the tightest arc instead.");
      note(kerb ? "Kerb: steering locked straight" : "Slope: no spin, tightest arc instead");
    }
  }
  g_traction_held = o.traction;
  if (g_bstep.active() || g_r2test.running()) o.drive.flags |= link::kFlagNoMotorCheck;   // on the stand, measured alone
  uint8_t f[link::kMaxPayload + 6];
  const int n = link::frame(link::Type::kDrive, o.drive, f);
  Serial1.write(f, n);
  if (!g_r2.link_ok(now) && (g_guard.allowed(now) || left != 0.0f || right != 0.0f))
    all_stop("drive board not answering (six-wheel link, J18)");
}

void r2_print_status() {
  if (!is_rover2()) return;
  const link::Status& s = g_r2.last();
  if (!g_r2.link_ok(millis())) {
    Serial.println("six-wheel | drive board NOT answering");
    return;
  }
  Serial.printf("six-wheel | bar %.1f, bogies L %.1f R %.1f deg | knees %u / %u permille | corners FL %.0f FR %.0f "
                "RL %.0f RR %.0f deg | pack %.2f V %.2f A | faults 0x%02X | setup %s%s%s%s\n", s.angle_cdeg[0] / 100.0f,
                s.angle_cdeg[1] / 100.0f, s.angle_cdeg[2] / 100.0f, s.knee_pm[0], s.knee_pm[1], g_r2.corner_deg(0),
                g_r2.corner_deg(1), g_r2.corner_deg(2), g_r2.corner_deg(3), s.pack_mv / 1000.0f, s.pack_ma / 1000.0f,
                s.faults, g_setup.row_now().name, g_reset.needed() ? " | RESET NEEDED" : "", g_tilt_hold.held() ? " | TILT HOLD (20 %)" : "",
                g_test_failed ? " | SELF-TEST FAILED" : "");
  if (s.dead_motors) Serial.printf("six-wheel motors not pulling: %s\n", dead_motor_names(s.dead_motors));
  Serial.print("six-wheel counts since zero |");   // CP-V8c (G7): each wheel's own drive-board count
  for (int i = 0; i < r2::kWheels6; ++i) Serial.printf(" %s %ld", commission::wheel6_code(i), (long)g_r2_zero.since(s.counts, i));
  Serial.printf(" | %u counts/turn\n", g_r2cfg.counts_per_rev);
}

void print_status() {
  r2_print_status();
  if (is_crawler())                    // CP-B3
    Serial.printf("crawler | %s, heading %.0f deg from up | module %s | %s\n",
                  g_wall.on_wall ? "on the wall" : "not on a wall", g_wall.climb_deg, g_module_ok ? "fitted" : "MISSING",
                  g_slide.tripped() ? g_slide.why() : "holding");
  Serial.printf("control %.2f V (%s) | ", g_batt.volts(), batt_state_name(g_batt.state()));
  if (g_power.ina_present) {
    Serial.printf("motors %.2f V %.2f A (%s) | counts", motor_volts(), g_mamps.value(),
                  g_power.ina_fault ? "monitor lost" : motor_state_name(g_mbatt.state()));
  } else {
    Serial.print("motors not measured | counts");
  }
  for (int w = 0; w < kWheels; ++w) Serial.printf(" %s %ld", wheel_code(w), (long)g_counts[w]);
  Serial.print(" | rpm");
  for (int w = 0; w < kWheels; ++w) Serial.printf(" %s %.0f", wheel_code(w), g_rpm[w]);
  if (g_steer_ok) Serial.printf(" | bogie %.0f deg%s", deg(g_steer.angle()), g_steer_fault ? " (servo board lost)" : "");
  if (g_lift.present()) {
    Serial.printf(" | fork %.0f mm%s, loop %s", g_lift.height_mm(), g_lift.homed() ? "" : " (not homed)",
                  digitalRead(kLiftLimitPin) == HIGH ? "OPEN" : "closed");
    if (any_tof()) Serial.printf(", load %s", g_load.load() ? "yes" : "no");
  }
  if (g_job.active())
    Serial.printf(" | job %s (%s)", job_step_name(g_job.step()), job_state_name(g_job.state()));
  if (g_tilt.level_known()) Serial.printf(" | tilt %.0f deg (%s)", g_tilt.angle_deg(), tilt_state_name(g_tilt.state()));
  if (g_slip.mask()) Serial.printf(" | slip 0x%02X", g_slip.mask());
  if (g_tip.tipped()) Serial.print(" | TIPPED OVER");
  if (g_recover.active()) Serial.printf(" | stuck: try %d of %d", g_recover.tries(), kRecoverTries);
  if (!g_traction_on) Serial.print(" | traction off");
  if (chassis().type != ChassisType::kStandard) Serial.printf(" | chassis %s", chassis().name);
  char st[80];
  g_scan_time.status(st, sizeof st);
  Serial.printf(" | %s", st);
  Serial.printf(" | %.0f counts/turn | %s | mode %s\n", g_cpr,
                g_test.running() ? "self-test" : (g_guard.allowed(millis()) ? "moving" : "idle"),
                op_mode_name(g_modes.mode()));
}

void print_new_results() {
  char line[160];
  while (g_results_printed < g_test.count()) {
    const TestResult& r = g_test.result(g_results_printed++);
    format_result(r, line, sizeof line);
    Serial.println(line);
    if (!r.pass) Serial.printf("      fix: %s\n", hint_text(r.hint));
  }
}

// --- IMU (MPU6050 on the carrier's I2C port J13) ---
bool i2c_write8(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool i2c_read(uint8_t addr, uint8_t reg, uint8_t* buf, int n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, n) != n) return false;
  for (int i = 0; i < n; ++i) buf[i] = (uint8_t)Wire.read();
  return true;
}

// --- Motor pack monitor (D-025, CP-B4): INA219 in carrier socket U3, across shunt R11 ---
void ina_setup() {
  Wire.beginTransmission(kInaAddr);
  Wire.write(ina219::kRegConfig);
  Wire.write((uint8_t)(ina219::kConfig >> 8));
  Wire.write((uint8_t)(ina219::kConfig & 0xFF));
  g_power.ina_present = Wire.endTransmission() == 0;
  if (g_power.ina_present) {
    Serial.println("Motor pack monitor found (INA219 at 0x41, carrier socket U3).");
  } else {
    Serial.println("Motor pack monitor not found (INA219 at 0x41, U3): the motor pack is not measured; "
                   "the motors follow the control pack reading.");
  }
}

// Every scan: motor pack volts (after the shunt: 0 V with the motor switch off) and current.
void ina_poll(uint32_t now) {
  if (is_rover2()) return;             // six-wheel: the drive board reports the motor pack (r2_poll)
  if (!g_power.ina_present || g_power.ina_fault) return;
  uint8_t bus[2], sh[2];
  if (!i2c_read(kInaAddr, ina219::kRegBus, bus, 2) || !i2c_read(kInaAddr, ina219::kRegShunt, sh, 2)) {
    if (++g_ina_fails >= kInaFailScans) g_power.ina_fault = true;
    return;
  }
  g_ina_fails = 0;
  g_mamps.update(ina219::shunt_amps(ina219::be16(sh)));
  g_power.motor = g_mbatt.update(ina219::bus_volts(ina219::be16(bus)), now);
}

bool obst_on() {                        // CP-V8b: the setup decides on the six-wheel (Kerb: off, a warning instead)
  return g_obstacle_on && any_tof() && (!is_rover2() || g_setup.row_now().obstacle_stop);
}
// CP-V11c (F1): how far the lasers sit behind the robot's front; the obstacle gap is the clearance at the front.
float tof_setback_mm() { return is_rover2() ? setups::kLaserSetbackMm : 0.0f; }
bool motors_ok() { return g_power.motors_allowed() && (!is_crawler() || (g_module_ok && !g_slide.tripped())); }

// CP-F5: anything turning or about to turn the wheels (the lift waits for this to be false). A wheel under
// kStillRpm (the self-test's "not turning", 5 rpm) counts as standing.
bool wheels_moving(uint32_t now) {
  if (g_guard.allowed(now) || g_plan.active() || g_vel || g_sketch_drive || g_wstep || g_test.running() || g_test_at ||
      g_r2test.running() || g_bstep.active() ||
      g_line_mode != LineMode::kOff)
    return true;
  for (int w = 0; w < kWheels; ++w)
    if (fabsf(g_rpm[w]) > kStillRpm) return true;
  return false;
}

// The motor PWM is scaled by the voltage of the pack that drives the motors
float motor_volts() {
  if (is_rover2() && g_r2.seen()) return g_r2.last().pack_mv / 1000.0f;   // the real 3S volts, not the per-cell 2S
  return g_power.ina_present ? g_mbatt.volts() : g_batt.volts();
}

const char* motors_off_why() {
  static char why[96];
  if (is_crawler() && !g_module_ok) {   // CP-B3
    snprintf(why, sizeof why, "no adhesion module (its bay plug is not in): fit the magnet module first");
  } else if (is_crawler() && g_slide.tripped()) {
    snprintf(why, sizeof why, "it was %s on the wall: check the magnet and the wall, then wait 1 s", g_slide.why());
  } else if (g_power.ina_fault) {
    snprintf(why, sizeof why, "motor pack monitor (INA219, U3) not answering: check it, then restart");
  } else if (g_power.ina_present && g_power.control != BattState::kCutoff) {
    snprintf(why, sizeof why, "motor pack %s (%.2f V)", motor_state_name(g_mbatt.state()), motor_volts());
  } else {
    snprintf(why, sizeof why, "control pack %s (%.2f V)", batt_state_name(g_batt.state()), g_batt.volts());
  }
  return why;
}

// --- Forklift steering bogie (D-024, CP-S4): PCA9685 servo board on carrier plug J14 ---
void servo_write(float theta) {
  const uint16_t n = pca9685::us_to_counts(servo_us(theta, g_servo_centre, g_servo_sign), kServoHz);
  const uint32_t now = millis();
  // written on every change, and at least every 0.2 s: a lost board is then noticed even when driving straight
  if (g_steer_fault || (n == g_servo_counts && now - g_servo_last_ms < kServoRefreshMs)) return;
  g_servo_last_ms = now;
  uint8_t b[4];
  pca9685::channel_bytes(n, b);
  Wire.beginTransmission(kServoBoardAddr);
  Wire.write(pca9685::channel_reg(kSteerServoChannel));
  Wire.write(b, 4);
  if (Wire.endTransmission() == 0) {
    g_servo_counts = n;
    g_servo_fails = 0;
  } else if (++g_servo_fails >= 5) {   // 5 scans (0.1 s) without the board: the bogie is no longer steered
    g_steer_fault = true;
  }
}

// --- Forklift lift (CP-S7) ---
void lift_setup() {
  pinMode(kLiftLimitPin, INPUT_PULLUP);
  delay(2);
  const bool closed = digitalRead(kLiftLimitPin) == LOW;
  g_lift.begin(closed, g_steer_ok);
  if (!g_lift.present()) return;
  for (int i = 0; i < 2; ++i) {
    sigmaDeltaAttach(kLiftPins[i], kLiftSdmHz);
    sigmaDeltaWrite(kLiftPins[i], 0);
  }
  if (closed) Serial.println("Forklift lift found (limit loop closed): type fhome before fork.");
  else Serial.printf("Forklift lift: %s.\n", g_lift.note());
}

// dir: +1 up, -1 down, 0 off (both inputs low: the motor coasts; the screw holds the load)
void lift_write(int dir) {
  if (!g_lift.present()) return;
  const uint8_t d = lift_density(motor_volts());          // average voltage capped at 6 V
  const int s = (int)(dir * kLiftUpSign);
  sigmaDeltaWrite(kLiftPins[0], s > 0 ? d : 0);
  sigmaDeltaWrite(kLiftPins[1], s < 0 ? d : 0);
}

void steer_setup() {
  Wire.beginTransmission(kServoBoardAddr);
  if (Wire.endTransmission() != 0) return;   // no forklift steering: skid steering as before
  const pca9685::RegWrite* p = pca9685::init_plan(kServoHz);
  for (int i = 0; i < pca9685::kInitWrites; ++i) {
    if (!i2c_write8(kServoBoardAddr, p[i].reg, p[i].val)) return;
    if (i == pca9685::kInitWrites - 2) delay(1);   // the oscillator needs 0.5 ms before the restart
  }
  g_steer_ok = true;
  g_steer.reset(0.0f);
  g_odo.set_steered(true);
  servo_write(0.0f);
  Serial.println("Forklift steering found (servo board on J14): bogie straight, the rear wheels steer.");
}

// Body twist -> 4 wheel speeds on the steering geometry -> per-wheel PID volts
void steer_volts(float v, float w, float dt_s, float volts[kWheels]) {
  float mps[kWheels];
  g_steer.step(v, w, dt_s, mps);
  for (int i = 0; i < kWheels; ++i) volts[i] = g_pid[i].step(mps_to_rpm(mps[i]), g_rpm[i], dt_s);
}

void imu_setup() {
  uint8_t who = 0;
  g_imu_ok = i2c_read(kImuAddr, mpu6050::kWhoAmI, &who, 1) && who == mpu6050::kWhoAmIValue &&
             i2c_write8(kImuAddr, mpu6050::kPwrMgmt1, mpu6050::kPwrClockPllX) &&
             i2c_write8(kImuAddr, mpu6050::kConfig, mpu6050::kDlpf44Hz) &&
             i2c_write8(kImuAddr, mpu6050::kGyroConfig, mpu6050::kGyro500Dps);
  Serial.println(g_imu_ok ? "IMU found (MPU6050): heading from the gyro. Keep the robot still for 1 s after start."
                          : "No IMU: heading from the encoders only (less accurate in turns).");
}

// CP-O3: the accelerometer (raw counts; the tilt guard only needs the direction)
bool imu_accel(float a[3]) {
  uint8_t b[6];
  if (!i2c_read(kImuAddr, mpu6050::kAccelXOutH, b, 6)) return false;
  for (int i = 0; i < 3; ++i) a[i] = (float)(int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}

const char* cpr_key() {   // one cal per chassis (CP-B3: the crawler has its own)
  return chassis().type == ChassisType::kOffroad ? "cpr_o" : (chassis().type == ChassisType::kCrawler ? "cpr_c" : "cpr");
}

bool imu_read(float* rate) {
  uint8_t b[2];
  if (!i2c_read(kImuAddr, mpu6050::kGyroZOutH, b, 2)) return false;
  *rate = mpu6050::raw_to_rad_s((int16_t)((b[0] << 8) | b[1]));
  return true;
}

// --- Laser sensors (FYP Pro, VL53L0X x 3). Start-up plan in rover_tof.h; GPIO 0 and 3 are only pulled low or
// released (input), never driven high. ---
void tof_setup() {
  const TofStep* plan = tof_startup_plan();
  for (int i = 0; i < kTofSteps; ++i) {
    const TofStep& st = plan[i];
    switch (st.kind) {
      case TofStep::Kind::kPullLow:
        digitalWrite(st.pin_or_sensor, LOW);   // latch low first, so the pin never goes high on the way
        pinMode(st.pin_or_sensor, OUTPUT);
        break;
      case TofStep::Kind::kRelease:
        pinMode(st.pin_or_sensor, INPUT);      // the carrier's 10k pull-up lifts XSHUT
        break;
      case TofStep::Kind::kWaitMs:
        delay(st.addr);
        break;
      case TofStep::Kind::kInitAndAddress: {
        VL53L0X& t = g_tof[st.pin_or_sensor];
        t.setBus(&Wire);
        t.setTimeout(50);
        g_tof_ok[st.pin_or_sensor] = t.init();
        if (g_tof_ok[st.pin_or_sensor]) {
          t.setAddress(st.addr);
          t.startContinuous(0);                // back-to-back readings, about 30 ms each
        }
        break;
      }
    }
  }
  const int n = (int)g_tof_ok[0] + g_tof_ok[1] + g_tof_ok[2];
  if (n) Serial.printf("Laser sensors: %d of 3 found (front-left %s, front-right %s, front %s).\n", n,
                       g_tof_ok[0] ? "ok" : "missing", g_tof_ok[1] ? "ok" : "missing", g_tof_ok[2] ? "ok" : "missing");
}

// Never waits: reads a sensor only when it has a new result.
void tof_poll() {
  for (int k = 0; k < kTofSensors; ++k) {
    if (!g_tof_ok[k]) continue;
    VL53L0X& t = g_tof[k];
    if ((t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) continue;
    const uint16_t mm = t.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    t.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (is_rover2() && !tof_believable(mm)) continue;   // not a distance: tof_watch() counts the silence
    g_tof_fresh[k] = true;
    g_tof_mm[k] = g_tof_f[k].add(mm);
  }
}

bool tof_live(int k) { return g_tof_ok[k] && !g_tof_watch[k].lost(); }
bool any_tof() { return tof_live(0) || tof_live(1) || tof_live(2); }

// E6_GAPS A4 (six-wheel): a laser found at start-up that goes silent must not read as "nothing ahead". STOP, and no
// motion before `reset`; after it the robot drives on the lasers it has left, as when it starts without one.
void tof_watch(float dt_s) {
  for (int k = 0; k < kTofSensors; ++k) {
    if (!g_tof_ok[k]) continue;
    const bool was = g_tof_watch[k].lost();
    if (g_tof_watch[k].update(g_tof_fresh[k], dt_s)) {
      g_tof_mm[k] = kTofFarMm;
      g_tof_f[k].reset();
      g_reset.trip(safety::tof_lost_why(k));
      all_stop(safety::tof_lost_why(k));
      beep(3, 150);
    } else if (was && !g_tof_watch[k].lost()) {
      Serial.printf("Laser back: %s.\n", tof_name(k));
    }
    g_tof_fresh[k] = false;
  }
}
// CP-N4 (D-048): the floor sensors. A frame is read when there is one; a sensor that goes silent, is covered or freezes stops
// the robot like a laser does, and after `reset` the robot may only crawl that way.
void grid_setup() {
  bool found[lookout::kEyes] = {};
  const bool fitted = is_rover2() && g_prefs.getBool("grid", false);
  if (fitted) gridhw::begin(found);
  g_look.begin(fitted, found);
  if (!fitted) return;
  for (int k = 0; k < lookout::kEyes; ++k)
    if (!found[k])
      Serial.printf("No %s floor sensor: %.2f m/s at most that way.\n", lookout::eye_name(k), lookout::kBlindMps);
}
uint32_t g_grid_frames[lookout::kEyes] = {}, g_grid_since = 0;   // for `grid`: pictures a second since it was last typed
void grid_poll() {
  if (!g_look.on()) return;
  static uint16_t mm[floorlogic::kZones];
  static bool ok[floorlogic::kZones];
  bool sun = false;
  const link::Status& s = g_r2.last();
  const float knee = g_r2.seen() ? 0.5f * (s.knee_pm[0] + s.knee_pm[1]) : (float)link::kKneeDrive;
  for (int k = 0; k < lookout::kEyes; ++k)
    if (gridhw::frame(k, mm, ok, &sun)) {
      ++g_grid_frames[k];
      g_look.frame(k, mm, ok, sun, knee, g_setup.active());
    }
}
void grid_state() {
  const float s = fmaxf(0.001f, (millis() - g_grid_since) / 1000.0f);
  for (int k = 0; k < lookout::kEyes; ++k) {
    Serial.printf("  %-11s %-6s %4.1f pictures/s\n", lookout::eye_name(k),
                  g_look.lost(k) ? "LOST" : floorlogic::kind_name(g_look.last(k).kind), g_grid_frames[k] / s);
    g_grid_frames[k] = 0;
  }
  g_grid_since = millis();
}
// `grid show fl`: the picture of one sensor, for the bench (S5.11, S5.12). One at a time: 0.03 s of text.
void grid_show(int k) {
  if (!g_look.on() || g_look.lost(k)) {
    Serial.printf("No %s floor sensor.\n", lookout::eye_name(k));
    return;
  }
  uint16_t mm[floorlogic::kZones];
  bool ok[floorlogic::kZones];
  const uint32_t light = gridhw::last(k, mm, ok);
  Serial.printf("%s, mm, light %u:\n", lookout::eye_name(k), (unsigned)light);
  for (int r = 0; r < floorlogic::kN; ++r) {
    for (int c = 0; c < floorlogic::kN; ++c) {
      const int i = r * floorlogic::kN + c;
      if (ok[i]) Serial.printf("%5u", (unsigned)mm[i]);
      else Serial.print("    -");
    }
    Serial.println();
  }
}
void grid_watch(float dt_s) {
  const float up = fmaxf(-1.0f, fminf(1.0f, g_tilt.level_known() ? g_tilt.nose_up() : 0.0f));
  g_look.moved(g_odo.speed_mps(), deg(g_gyro), deg(asinf(up)), dt_s);
  const int k = g_look.watch(dt_s);
  if (k < 0) return;
  g_reset.trip(lookout::lost_why(k));
  all_stop(lookout::lost_why(k));
  beep(3, 150);
}
bool obst_on();                         // CP-V8b: the obstacle stop is on (off in the Kerb setup)

// --- Line pack I/O ---
bool ads_write(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(kAdsAddr);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)(v & 0xFF));
  return Wire.endTransmission() == 0;
}

bool ads_read(uint8_t reg, int16_t* v) {
  Wire.beginTransmission(kAdsAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)kAdsAddr, 2) != 2) return false;
  const int hi = Wire.read(), lo = Wire.read();
  *v = (int16_t)((hi << 8) | lo);
  return true;
}

// Called on every loop pass, never waits: start a conversion, come back 1.3 ms later for the result, next channel.
// A full set of 4 sensors takes about 5.2 ms, so every 20 ms scan sees fresh readings.
void line_poll() {
  if (!g_line_present) return;
  const uint32_t now = micros();
  if (!g_ads_busy) {
    if (ads_write(1, ads1115_config(g_ads_ch))) {
      g_ads_busy = true;
      g_ads_started_us = now;
    }
    return;
  }
  if (now - g_ads_started_us < kAdsConvUs) return;
  int16_t v;
  if (ads_read(0, &v)) g_line_raw[g_ads_ch] = v;
  g_ads_busy = false;
  g_ads_ch = (g_ads_ch + 1) % kLineSensors;
}

void line_setup() {
  Wire.beginTransmission(kAdsAddr);
  g_line_present = Wire.endTransmission() == 0;
  if (!g_line_present) return;
  g_line_cal_ok = g_prefs.getBytes("lcal", g_line_cal, sizeof g_line_cal) == sizeof g_line_cal;
  for (const LineSensorCal& c : g_line_cal) g_line_cal_ok = g_line_cal_ok && c.ok;
  LineGains g;
  if (g_prefs.getBytes("lpid", &g, sizeof g) == sizeof g) g_follow.set_gains(g);
  Serial.printf("Line pack found (ADS1115 at 0x%02X), %s.\n", kAdsAddr,
                g_line_cal_ok ? "calibration loaded" : "not calibrated: put it on the track and type lcal");
}

void print_line() {
  float n[kLineSensors];
  for (int i = 0; i < kLineSensors; ++i) n[i] = g_line_cal[i].normalise(g_line_raw[i]);
  LineEstimator e;
  const LineEstimator::Reading r = e.update(n);
  Serial.printf("line raw %6ld %6ld %6ld %6ld | 0-1 %.2f %.2f %.2f %.2f | ", (long)g_line_raw[0],
                (long)g_line_raw[1], (long)g_line_raw[2], (long)g_line_raw[3], n[0], n[1], n[2], n[3]);
  if (!g_line_cal_ok) Serial.println("not calibrated");
  else if (!r.found) Serial.println("no line");
  else Serial.printf("line at %+.1f mm%s\n", r.position_mm, r.crossing ? " (crossing)" : "");
}

void line_stop(const char* why) {
  g_line_mode = LineMode::kOff;
  g_follow.stop();
  all_stop(why);
}

// Line modes set the wheel targets every scan and keep the motion hold alive; anything else stops them.
void line_scan(uint32_t now, float dt_s) {
  if (!motors_ok()) {
    g_line_mode = LineMode::kOff;  // the battery gate has already stopped the motors
    return;
  }
  float speed = 0.0f, turn = 0.0f;
  if (g_line_mode == LineMode::kCal) {
    g_calib.add(g_line_raw);
    turn = kLineCalTurnPct;
    if (now - g_line_since >= kLineCalMs) {
      LineSensorCal cal[kLineSensors];
      const int good = g_calib.finish(cal);
      line_stop(nullptr);
      for (int i = 0; i < kLineSensors; ++i)
        Serial.printf("  sensor %d: %ld to %ld, line reads %s: %s\n", i, (long)cal[i].lo, (long)cal[i].hi,
                      cal[i].line_is_high ? "high" : "low", cal[i].ok ? "ok" : "FAIL (too little difference)");
      if (good == kLineSensors) {
        for (int i = 0; i < kLineSensors; ++i) g_line_cal[i] = cal[i];
        g_line_cal_ok = true;
        g_prefs.putBytes("lcal", g_line_cal, sizeof g_line_cal);
        Serial.println("Line calibration saved.");
      } else {
        Serial.println("Line calibration NOT saved: check the failed sensor's height, wiring and the track.");
      }
      return;
    }
  } else {
    float n[kLineSensors];
    for (int i = 0; i < kLineSensors; ++i) n[i] = g_line_cal[i].normalise(g_line_raw[i]);
    const LineFollower::Output o = g_follow.step(n, dt_s, now);
    if (o.state == LineFollower::State::kLost) {
      line_stop("line lost (not seen for 0.5 s)");
      return;
    }
    speed = o.speed_pct;
    turn = o.turn_pct;
  }
  float l, r;
  mix(speed, turn, &l, &r);
  for (int w = 0; w < kWheels; ++w) g_target_v[w] = pct_to_volts(is_left(w) ? l : r);
  g_remote = false;
  g_guard.command(now, kLineHoldMs);
}

bool line_ready_to_move() {
  if (!g_line_present) {
    Serial.println("Line pack not found: check its 4 wires (3.3 V, GND, SDA 39, SCL 40) and restart.");
    return false;
  }
  if (!motors_ok()) {
    Serial.printf("Motors off: %s\n", motors_off_why());
    return false;
  }
  return true;
}

void start_motion(const float volts[kWheels], uint32_t hold_ms, bool remote) {
  if (!motors_ok()) {
    Serial.printf("Motors off: %s\n", motors_off_why());
    return;
  }
  for (int w = 0; w < kWheels; ++w) g_target_v[w] = volts[w];
  g_remote = remote;
  g_guard.command(millis(), hold_ms);
}

void print_pose() {
  const Pose& p = g_odo.pose();
  Serial.printf("pose x %.1f cm  y %.1f cm  heading %.1f deg  (%s)\n", p.x * 100.0f, p.y * 100.0f, deg(p.th),
                g_imu_ok ? "gyro + encoders" : "encoders only");
}

bool blocked_ahead(const char* what) {
  if (!obst_on()) return false;
  const int k = obstacle_ahead(g_obst_mm, 0.0f, true, g_lift.present(), tof_setback_mm());
  if (k < 0) return false;
  Serial.printf("%s refused: obstacle %u mm ahead (%s sensor).\n", what, g_obst_mm[k], tof_name(k));
  return true;
}

// Queues the next leg of a square: go, turn 90, go, turn 90, ...
void next_square_leg() {
  const bool go_leg = g_square_left % 2 == 0;
  --g_square_left;
  if (go_leg) g_plan.go(g_square_cm, 50.0f, g_odo.pose(), millis());
  else g_plan.turn(90.0f, 40.0f, g_odo.pose(), millis());
}

void start_move(const Command& c) {
  if (!motors_ok()) {
    Serial.printf("Motors off: %s\n", motors_off_why());
    return;
  }
  const bool forward = (c.cmd == Cmd::kGo && c.a > 0) || c.cmd == Cmd::kSquare;
  if (forward && blocked_ahead("Move")) return;
  g_recover.clear();                   // CP-T2: a new move starts with 3 fresh tries
  g_stuck.reset();
  for (WheelSpeedPid& p : g_pid) p.reset();
  g_remote = false;
  if (c.cmd == Cmd::kGo) {
    g_plan.go(c.a, c.b, g_odo.pose(), millis());
    Serial.printf("GO %.0f cm at %.0f %%. Enter stops.\n", c.a, c.b);
  } else if (c.cmd == Cmd::kTurn) {
    g_plan.turn(c.a, c.b, g_odo.pose(), millis());
    Serial.printf("TURN %.0f deg at %.0f %%. Enter stops.\n", c.a, c.b);
  } else {
    g_square_cm = c.a;
    g_square_left = 8;
    next_square_leg();
    Serial.printf("SQUARE %.0f cm: 4 x (go, turn 90). Enter stops.\n", c.a);
  }
  g_guard.command(millis(), kMoveHoldMs);
}

// ---------------- Keep moving: stuck (CP-T2) ----------------
// The robot driving itself (go, turn, square, a sketch's move, line following, the Auto job) tries to free itself
// 3 times; a person driving is told and the wheels stop (rover_stuck.h).
bool recover_apply(Recovery::Step s, uint32_t now) {
  for (WheelSpeedPid& p : g_pid) p.reset();
  const Pose& at = g_odo.pose();
  switch (s.kind) {
    case Recovery::Step::Kind::kBack:
      g_plan.go(s.amount, kRecoverSpeedPct, at, now);
      break;
    case Recovery::Step::Kind::kAim:
    case Recovery::Step::Kind::kRestore: {
      const float d = deg(wrap_pi(s.amount - at.th));
      if (fabsf(d) < 1.0f) return recover_apply(g_recover.done(), now);
      g_plan.turn(d, kRecoverSpeedPct, at, now);
      break;
    }
    case Recovery::Step::Kind::kResume:
      if (g_rec_move == StuckMove::kLine) {            // follow the line again; freed after 5 s without a stuck
        g_follow.start(g_rec_speed, now);
        g_line_mode = LineMode::kFollow;
        return true;
      }
      if (g_rec_move == StuckMove::kTurn) {            // on to the turn's own target
        const float d = deg(g_rec_target - at.th);
        if (fabsf(d) < 1.5f) return recover_apply(g_recover.done(), now);
        g_plan.turn(d, g_rec_speed, at, now);
      } else {                                         // the rest of the go, measured along its planned line
        const float c = cosf(g_rec_from.th), sn = sinf(g_rec_from.th);
        const float left = g_rec_dist - ((at.x - g_rec_from.x) * c + (at.y - g_rec_from.y) * sn);
        if (fabsf(left) < 0.01f || (g_rec_dist > 0.0f ? left < 0.0f : left > 0.0f))
          return recover_apply(g_recover.done(), now);
        g_plan.go(left * 100.0f, g_rec_speed, at, now);
      }
      break;
    case Recovery::Step::Kind::kKnees:   // CP-R10: belly lift; the scan waits until the knees get there
      g_knee_pm = (uint16_t)lroundf(s.amount);
      g_r2_wait_knee = g_knee_pm;
      g_r2_lifted = true;
      return true;
    case Recovery::Step::Kind::kInchworm:
      g_inch_from = at;
      g_inch.start((int)lroundf(s.amount));
      g_r2_lifted = true;
      return true;
    case Recovery::Step::Kind::kFreed:
      Serial.printf("Free again (try %d): carrying on.\n", g_recover.freed_on());
      char m[40];
      snprintf(m, sizeof m, "Free again (try %d): carrying on.", g_recover.freed_on());
      note("%s", m);
      return false;
    default:
      return false;
  }
  g_guard.command(now, kMoveHoldMs);
  return true;
}

void recover_give_up(StuckSign why) {
  const bool job = g_job.active();
  if (job) {                           // the job waits for a person: job resume once it is free
    g_job.pause("stuck: help me (3 tries did not free it); free it, then job resume");
    all_stop(nullptr);                 // wheels and lift stop, the job stays
    g_lift.stop();
    lift_write(0);
  } else {
    all_stop("Stuck: help me");
  }
  g_move_result = 3;
  g_line_mode = LineMode::kOff;
  g_follow.stop();
  if (is_rover2()) {                   // CP-R10: knees back to drive height while it waits for help
    g_inch.stop();
    g_r2_wait_knee = link::kKneeHold;
    g_knee_pm = link::kKneeDrive;
    g_r2_lifted = false;
  }
  Serial.printf("Stuck: help me (%s; %d tries did not free it).\n", stuck_sign_text(why), kRecoverTries);
  if (job) note("Stuck: help me");
  beep(3, 150);
}

void recover_stuck(StuckSign why, uint32_t now) {
  const bool line = g_line_mode == LineMode::kFollow;
  if (!g_recover.active()) {           // the first stuck of this move: remember what to carry on with
    if (line) {
      g_rec_move = StuckMove::kLine;
      g_rec_speed = g_follow.speed_pct();
      g_rec_from = g_odo.pose();
    } else {
      g_rec_move = g_plan.kind() == MotionPlanner::Kind::kTurn ? StuckMove::kTurn : StuckMove::kGo;
      g_rec_from = g_plan.from();
      g_rec_dist = g_plan.dist_m();
      g_rec_target = g_plan.target_th();
      g_rec_speed = g_plan.speed_pct();
    }
  }
  if (line) {
    g_line_mode = LineMode::kOff;      // the recovery moves drive; following starts again after them
    g_follow.stop();
  }
  g_plan.stop();
  g_stuck.reset();
  const Recovery::Step s = g_recover.stuck(g_rec_move, g_rec_move == StuckMove::kTurn ? g_rec_target : g_rec_from.th);
  if (s.kind == Recovery::Step::Kind::kGiveUp) {
    recover_give_up(why);
    return;
  }
  char what[64] = ", then carry on";
  if (s.kind == Recovery::Step::Kind::kKnees) {      // CP-R10
    Serial.printf("Stuck: %s. Try %d of %d: knees up (belly lift), back %.0f cm, carry on.\n", stuck_sign_text(why),
                  g_recover.tries(), kRecoverTries, kRecoverBackCm);
  } else if (s.kind == Recovery::Step::Kind::kInchworm) {
    Serial.printf("Stuck: %s. Try %d of %d: inchworm forward, up to %d cycles (about 12 s each).\n",
                  stuck_sign_text(why), g_recover.tries(), kRecoverTries, Recovery::kInchCycles);
  } else if (g_rec_move == StuckMove::kGo)
    snprintf(what, sizeof what, ", aim %.0f deg %s, carry on", kRecoverTurnDeg, g_recover.tries() % 2 ? "left" : "right");
  if (s.kind != Recovery::Step::Kind::kKnees && s.kind != Recovery::Step::Kind::kInchworm)
    Serial.printf("Stuck: %s. Try %d of %d: back %.0f cm%s.\n", stuck_sign_text(why), g_recover.tries(), kRecoverTries,
                  kRecoverBackCm, what);
  char m[48];
  snprintf(m, sizeof m, "Stuck: try %d of %d to free itself.", g_recover.tries(), kRecoverTries);
  note("%s", m);
  if (!recover_apply(s, now)) recover_give_up(why);
}

// A person drives: no recovery, the wheels stop so they do not dig in.
void stuck_report(StuckSign why) {
  all_stop(nullptr);
  Serial.printf("Stuck: %s: wheels stopped. Drive another way (back off or turn).\n", stuck_sign_text(why));
  note("Stuck: %s: wheels stopped.", stuck_sign_text(why));
  beep(1, 300);
}

// The surface setup's speed limit applied to the COMMAND, before the speed loops. Capping only their outputs let both
// sides wind up to the same ceiling, and the difference that makes the turn was lost (E6_GAPS A10).
float r2_setup_factor(float v, float w) {
  const link::Status& st = g_r2.last();
  const uint16_t kpm = g_r2.seen() ? (uint16_t)((st.knee_pm[0] + st.knee_pm[1]) / 2) : link::kKneeDrive;
  float l, r;
  twist_to_wheels(v, w, &l, &r);
  const float lim = fminf(setups::speed_limit(g_setup.active(), g_tilt.level_known(), g_tilt.angle_deg(), kpm),
                          safety::dead_motor_cap(st.dead_motors));
  return setups::speed_cap_factor(l, r, fminf(lim, g_look.judge(g_setup.active(), v, w, g_odo.speed_mps()).limit_mps));
}

// Closed-loop move: planner -> wheel speeds -> speed PID per wheel -> volts. Runs inside the scan.
void move_scan(uint32_t now, float dt_s, float volts[kWheels]) {
  // In an Auto job the job pauses for obstacles itself (it sees the same lasers every scan)
  if (obst_on() && g_plan.moving_forward() && g_modes.mode() != OpMode::kAuto) {
    const int k = obstacle_ahead(g_obst_mm, g_odo.speed_mps(), true, g_lift.present(), tof_setback_mm());
    if (k >= 0) {
      char why[64];
      snprintf(why, sizeof why, "obstacle %u mm ahead (%s sensor)", g_obst_mm[k], tof_name(k));
      all_stop(why);
      beep(2, 100);
      return;
    }
  }
  const MotionPlanner::Output o = g_plan.step(g_odo.pose(), dt_s, now);
  if (o.result == MotionPlanner::Result::kTimeout) {   // CP-T2: a planned move is the robot driving itself
    recover_stuck(StuckSign::kTimedOut, now);
    return;
  }
  if (o.result == MotionPlanner::Result::kDone) {
    if (g_recover.active() && recover_apply(g_recover.done(), now)) return;   // CP-T2: the next recovery step
    for (WheelSpeedPid& p : g_pid) p.reset();
    if (g_square_left > 0) {
      next_square_leg();
    } else {
      g_guard.stop();
      g_move_result = 2;
      Serial.print("Done. ");
      print_pose();
      char done[64];
      snprintf(done, sizeof done, "Done: x %.1f cm, y %.1f cm, heading %.1f deg", g_odo.pose().x * 100.0f,
               g_odo.pose().y * 100.0f, deg(g_odo.pose().th));
      note("%s", done);
      return;
    }
  }
  float lm = o.left_mps, rm = o.right_mps;
  {                                    // CP-F5: forklift speed caps; the planner's time-out allows for them
    float v, w;
    wheels_to_twist(lm, rm, &v, &w);
    float f = twist_cap_factor(v, w, g_caps);
    if (is_rover2()) {
      float rv = v * f, rw = w * f;
      r2::reachable(&rv, &rw);
      f *= r2_setup_factor(rv, rw);
    }
    lm *= f;
    rm *= f;
    g_plan.slowed(f, dt_s);
    if (is_rover2()) {
      v *= f;
      w *= f;
      g_r2_asked = r2::reachable(&v, &w);
      twist_to_wheels(v, w, &lm, &rm);
    }
  }
  if (g_steer_ok) {                    // forklift: the same move, driven on the steering geometry
    float v, w;
    wheels_to_twist(lm, rm, &v, &w);
    steer_volts(v, w, dt_s, volts);
  } else {
    for (int w = 0; w < kWheels; ++w) {
      const float target = mps_to_rpm(is_left(w) ? lm : rm);
      volts[w] = g_pid[w].step(target, g_rpm[w], dt_s);
    }
  }
  g_guard.command(now, kMoveHoldMs);
}

// --- Phone dashboard ---
void wifi_start() {
  if (web::running()) return;
  if (web::begin(g_ssid, g_wifi_pass, g_wifi_ch))
    Serial.printf("Phone dashboard: join Wi-Fi %s, password %s, then open http://192.168.4.1\n", g_ssid, g_wifi_pass);
  else
    Serial.println("Wi-Fi hotspot did not start.");
}

void wifi_command(const Command& c) {
  if (c.a == 1.0f || c.a == 2.0f) {
    g_wifi_on = c.a == 1.0f;
    g_prefs.putBool("wifi_on", g_wifi_on);
    if (g_wifi_on) {
      wifi_start();
    } else {
      web::end();
      g_driver = DriverLock();
      Serial.println("Wi-Fi off (saved). `wifi on` turns it back on.");
    }
  } else if (c.a == 3.0f) {
    strncpy(g_wifi_pass, c.text, sizeof g_wifi_pass - 1);
    g_prefs.putString("wifi_pass", g_wifi_pass);
    Serial.println("New Wi-Fi password saved. Restarting the hotspot: phones must join again.");
    web::end();
    if (g_wifi_on) wifi_start();
  } else {
    int fds[4];
    Serial.printf("Wi-Fi %s: name %s, password %s, channel %u, http://192.168.4.1, %d phone(s)\n",
                  web::running() ? "on" : "off", g_ssid, g_wifi_pass, g_wifi_ch, web::clients(fds, 4));
  }
}

void handle_line(const char* line);
// ---------------- Tilt guard and wheel slip (CP-O3) ----------------
void tilt_and_slip(uint32_t now, bool still, bool gyro_ok, float dt_s) {
  (void)now;
  float a[3];
  bool acc_ok = false;                 // a real reading: gravity is never 0 on all three axes
  if (is_crawler()) {                  // CP-B3: on a wall the tilt guard and the tip lock give way to the wall guards
    g_module_ok = digitalRead(wall::kModulePin) == LOW;
    if (g_imu_ok && imu_accel(a)) {
      g_wall = wall::read(a[0], a[1], a[2]);
      const bool was = g_slide.tripped();
      if (g_slide.update(g_wall, dt_s) && !was) {
        char why[64];
        snprintf(why, sizeof why, "Wall: %s! Wheels stopped; the tether holds it", g_slide.why());
        all_stop(why);
        beep(3, 150);
      }
    }
  } else if (g_imu_ok && (acc_ok = imu_accel(a) && (a[0] != 0.0f || a[1] != 0.0f || a[2] != 0.0f))) {
    if (g_level_taking && still && g_level_take.add(a[0], a[1], a[2])) {   // CP-V8c (G5): `level`
      float ref[3];
      g_level_take.ref(ref);
      g_prefs.putBytes("r2level", ref, sizeof ref);
      g_tilt.set_level(ref);
      g_level_taking = false;
      g_level_saved = true;
      Serial.println("Level saved: the tilt reads from here from now on, also after a restart.");
    }
    if (g_level_saved && !g_level_check.done() && still && g_level_check.add(a[0], a[1], a[2])) {
      float now_ref[3], saved_ref[3];   // CP-V8c (G5): start-up at rest against the saved level
      g_level_check.ref(now_ref);
      g_prefs.getBytes("r2level", saved_ref, sizeof saved_ref);
      const float d = commission::angle_between_deg(now_ref, saved_ref);
      if (d > commission::kLevelCheckDeg) {
        Serial.printf("Start-up: %.0f deg off the saved level: on a slope (the tilt is right), or the IMU moved. "
                      "On a flat floor: service, level.\n", d);
        char m[48];
        snprintf(m, sizeof m, "Started %.0f deg off the saved level", d);
        note("%s", m);
      }
    }
    if (!g_tilt.level_known()) {
      if (still) g_tilt.learn_level(a[0], a[1], a[2]);  // "level" = gravity while standing after start-up
    } else {
      const TiltGuard::State before = g_tilt.state();
      const TiltGuard::State s = g_tilt.update(a[0], a[1], a[2], dt_s);
      const bool was_tipped = g_tip.tipped();
      if (g_tip.update(g_tilt.angle_deg(), true, dt_s) && !was_tipped) {   // CP-T1: on its side or roof
        if (g_job.active()) {
          g_job.fail_from_outside("tipped over");
          g_modes.job_ended();
        }
        all_stop("Tipped over: set me back on my wheels");
        beep(3, 150);
      } else if (was_tipped && !g_tip.tipped()) {
        Serial.println("Back on its wheels: moves allowed again.");
        note("Back on its wheels.");
      }
      if (is_rover2()) {               // CP-V8a (D-045 3): held stop over 30 deg, released under 27
        const int th = g_tilt_hold.update(true, g_tilt.angle_deg());
        if (th > 0) {
          char why[96];
          snprintf(why, sizeof why, "tilted %.0f deg: held; drive it off by hand (rc / pad) at up to 20 %%",
                   g_tilt.angle_deg());
          all_stop(why);
          beep(3, 150);
        } else if (th < 0) {
          Serial.println("Tilt under 27 deg: full speed again.");
          note("Tilt under 27 deg: full speed again.");
        }
      }
      if (!is_rover2() && s != before && s == TiltGuard::State::kStop) {
        char why[64];
        snprintf(why, sizeof why, "tilted %.0f deg: rollover guard (stop at %.0f deg)", g_tilt.angle_deg(), kTiltStopDeg);
        if (wheels_moving(now) || g_lift.busy()) all_stop(why);
        else note("Tilt: %s", why);
        beep(3, 150);
      } else if (s != before && s == TiltGuard::State::kWarn && before == TiltGuard::State::kOk) {
        char w[48];
        snprintf(w, sizeof w, "%.0f deg, warning at %.0f", g_tilt.angle_deg(), kTiltWarnDeg);
        Serial.printf("Tilt warning: %s.\n", w);
        note("Tilt warning: %s.", w);
        beep(1, 80);
      }
    }
  }
  if (is_rover2() && g_imu_ok && g_imu_watch.update(acc_ok, dt_s)) {   // E6_GAPS A5: the tilt guard went blind
    g_reset.trip(safety::kImuLostWhy);
    all_stop(safety::kImuLostWhy);
    beep(3, 150);
  }
  const uint8_t m = g_slip.update(g_rpm, g_gyro, gyro_ok, dt_s);
  if (m && m != g_slip_shown) {
    char w[64] = "";
    for (int k = 0; k < kWheels; ++k)
      if (m & (1u << k)) snprintf(w + strlen(w), sizeof w - strlen(w), "%s%s", *w ? ", " : "", wheel_name(k));
    if (m & SlipDetector::kYawBit) snprintf(w + strlen(w), sizeof w - strlen(w), "%sthe turn", *w ? ", " : "");
    Serial.printf("Wheel slip: %s.\n", w);
    note("Wheel slip: %s.", w);
  }
  g_slip_shown = m;
}


// ---------------- Forklift Auto job (CP-F7) ----------------
// Stop the wheels and the lift without ending anything (a pause, a takeover, a job's own stop).
void job_halt() {
  all_stop(nullptr);
  g_lift.stop();
  lift_write(0);
}

JobInputs job_inputs(uint32_t now) {
  JobInputs in;
  in.now_ms = now;
  in.x = g_odo.pose().x;
  in.y = g_odo.pose().y;
  in.th = g_odo.pose().th;
  in.wheels_moving = wheels_moving(now);
  in.move_active = g_plan.active();
  in.move_result = g_move_result;
  in.lift_homed = g_lift.homed();
  in.lift_busy = g_lift.busy();
  in.lift_fault = g_lift.state() == Lift::State::kFault;
  in.lasers = any_tof();
  in.load = any_tof() && g_load.load();
  in.obstacle = g_obstacle_on && any_tof() &&
                obstacle_ahead(g_tof_mm, g_odo.speed_mps(), true, true, tof_setback_mm()) >= 0;
  in.motors_ok = motors_ok();
  return in;
}

// Print and show the job's note once each time it changes.
void job_report() {
  static char last[96] = "";
  if (!strcmp(last, g_job.note())) return;
  snprintf(last, sizeof last, "%s", g_job.note());
  Serial.printf("Job: %s (step %s, %s)\n", g_job.note(), job_step_name(g_job.step()), job_state_name(g_job.state()));
  note("Job: %s", g_job.note());
}

void job_start_move(Cmd kind, float amount, float speed) {
  Command c;
  c.cmd = kind;
  c.a = amount;
  c.b = speed;
  g_move_result = 1;
  start_move(c);
  if (!g_plan.active()) g_move_result = 3;
}

void job_scan(uint32_t now) {
  if (!g_job.active() || g_job.state() == JobState::kTakenOver) return;
  const JobAction a = g_job.step(job_inputs(now));
  switch (a.kind) {
    case JobAction::Kind::kBeep: beep(2, 100); break;
    case JobAction::Kind::kHome: g_lift.home(now); break;
    case JobAction::Kind::kLift: g_lift.move_to(a.amount, now); break;
    case JobAction::Kind::kGo: job_start_move(Cmd::kGo, a.amount, a.speed); break;
    case JobAction::Kind::kTurn: job_start_move(Cmd::kTurn, a.amount, a.speed); break;
    case JobAction::Kind::kStop: job_halt(); break;
    default: break;
  }
  job_report();
  if (!g_job.active()) {               // finished, failed or stopped: back to manual
    g_modes.job_ended();
    if (g_job.state() == JobState::kFailed) beep(3, 150);
  }
}

void job_command(const Command& c) {
  const uint32_t now = millis();
  switch ((int)c.a) {
    case 0: {                          // start
      if (!g_lift.present()) {
        Serial.println("Job refused: the job needs the forklift pack (lift not found).");
        note("Job refused: no forklift lift found.");
        return;
      }
      if (!motors_ok()) {
        Serial.printf("Job refused: motors off: %s\n", motors_off_why());
        return;
      }
      JobParams p = g_job_p;
      if (c.ms) {
        p.approach_cm = c.b;
        p.turn_deg = c.c;
        p.drop_cm = c.d;
      }
      if (wheels_moving(now) || g_lift.busy()) {
        Serial.println("Job refused: the robot is still moving: stop it first.");
        note("Job refused: the robot is still moving.");
        return;
      }
      if (!g_modes.start_job()) {
        Serial.printf("Job refused: %s.\n", g_modes.why());
        note("Job refused: %s.", g_modes.why());
        return;
      }
      if (!g_job.start(p, job_inputs(now))) {
        g_modes.job_ended();
        Serial.printf("Job refused: %s.\n", g_job.note());
        return;
      }
      if (c.ms) {
        g_job_p = p;
        g_prefs.putFloat("job_a", p.approach_cm);
        g_prefs.putFloat("job_t", p.turn_deg);
        g_prefs.putFloat("job_d", p.drop_cm);
      }
      Serial.printf("JOB: approach up to %.0f cm, turn %.0f deg, drop %.0f cm. Enter stops; job pause / job take.\n",
                    p.approach_cm, p.turn_deg, p.drop_cm);
      job_report();
      break;
    }
    case 1:                            // pause by a person
      if (g_job.pause("paused by a person: job resume carries on")) job_halt();
      else Serial.println("No job to pause.");
      job_report();
      break;
    case 2:                            // resume (also after a takeover)
      if (g_modes.mode() == OpMode::kTakenOver) {
        if (wheels_moving(now)) {
          Serial.println("Job resume refused: stop driving first.");
          return;
        }
        g_modes.resume_job();
      }
      if (!g_job.resume(job_inputs(now))) Serial.println("No paused job to resume.");
      job_report();
      break;
    case 3:                            // stop
      if (g_job.active()) {
        g_job.stop("stopped by a person");
        job_halt();
        g_modes.job_ended();
        job_report();
      } else {
        Serial.println("No job running.");
      }
      break;
    case 4:                            // take over
      if (g_modes.take_over() && g_job.take_over()) {
        job_halt();
        job_report();
      } else {
        Serial.println("No job to take over.");
      }
      break;
  }
}


// A line from a phone. "take" / "release" ask for or give up control; "stop" works from every phone; everything
// else only from the phone that drives, and only commands that are safe without the bench (web_allowed).
void handle_phone(const web::Incoming& m) {
  if (m.closed) {
    const bool was_driver = g_driver.closed(m.fd);
    if (was_driver && g_job.active()) {  // CP-F7: the driving phone left: the job waits for a person
      g_job.pause("the driving phone left: job resume carries on");
      job_halt();
      return;
    }
    if (was_driver &&
        (g_guard.allowed(millis()) || g_plan.active() || g_line_mode != LineMode::kOff || g_lift.busy())) {
      g_line_mode = LineMode::kOff;
      g_follow.stop();
      all_stop("the driving phone disconnected");
    }
    return;
  }
  const Command c = parse_command(m.line);
  if (!strcmp(m.line, "take")) {
    if (g_driver.take(m.fd)) note("A phone has control.");
    return;
  }
  if (!strcmp(m.line, "release")) {
    if (g_driver.release(m.fd)) {
      g_ilock.clear();                 // CP-F5: nothing queued by this phone runs after it let go
      if (g_guard.allowed(millis()) || g_plan.active() || g_lift.busy()) all_stop("phone released control");
      note("Control released.");
    }
    return;
  }
  if (c.cmd == Cmd::kStop) {
    g_line_mode = LineMode::kOff;
    g_follow.stop();
    g_test.abort();
    g_test_at = 0;
    g_hold = true;
    all_stop("STOP pressed on a phone");
    return;
  }
  if (!g_driver.may_drive(m.fd) || !web_allowed(c.cmd)) return;
  if (c.cmd == Cmd::kRemote && g_modes.mode() == OpMode::kAuto && g_modes.take_over()) {   // CP-F7: the pad
    g_job.take_over();                 // touched during a job: the person drives, the job waits
    job_halt();
    note("Job taken over: you drive. Resume job hands it back.");
  }
  if ((is_motion_cmd(c.cmd) || is_lift_cmd(c.cmd)) && !g_modes.remote_may_move()) {   // CP-F6
    note("Refused: %s.", g_modes.why());
    return;
  }
  handle_line(m.line);
}

uint8_t mode_code() {
  if (g_test.running() || g_test_at) return 5;
  if (g_line_mode != LineMode::kOff) return 4;
  if (g_plan.active() || g_vel) return 3;
  if (g_guard.allowed(millis())) return g_remote ? 2 : 1;
  return 0;
}

bool line_reading(float* mm) {
  if (!g_line_present || !g_line_cal_ok) return false;
  float n[kLineSensors];
  for (int i = 0; i < kLineSensors; ++i) n[i] = g_line_cal[i].normalise(g_line_raw[i]);
  LineEstimator e;
  const LineEstimator::Reading r = e.update(n);
  *mm = r.position_mm;
  return r.found;
}

LogRow current_row(uint32_t now) {
  LogRow r = {};
  r.t_ms = now;
  r.batt_v = motor_volts();
  r.motor_a = g_power.ina_present ? g_mamps.value() : NAN;
  r.control_v = g_batt.volts();
  for (int w = 0; w < kWheels; ++w) r.rpm[w] = (int16_t)lroundf(g_rpm[w]);
  r.x = g_odo.pose().x;
  r.y = g_odo.pose().y;
  r.th = g_odo.pose().th;
  float mm = 0.0f;
  r.line_mm = line_reading(&mm) ? mm : NAN;
  for (int k = 0; k < kTofSensors; ++k) r.tof_mm[k] = any_tof() ? g_tof_mm[k] : 0;
  r.mode = mode_code();
  r.fork_mm = g_lift.present() && g_lift.homed() ? g_lift.height_mm() : NAN;
  r.load = g_lift.present() && any_tof() ? (g_load.load() ? 1 : 0) : -1;
  r.bogie_deg = g_steer_ok ? deg(g_steer.angle()) : NAN;
  r.opm = (uint8_t)g_modes.mode();
  r.slip = g_slip.mask();
  r.tilt_deg = g_tilt.level_known() ? g_tilt.angle_deg() : NAN;
  for (int k = 0; k < 3; ++k)                     // CP-R9: rover 2A linkage angles
    r.r2_ang_cdeg[k] = is_rover2() && g_r2.link_ok(now) ? g_r2.last().angle_cdeg[k] : INT16_MIN;
  return r;
}

void telemetry(uint32_t now) {
  Telemetry t;
  t.t_ms = now;
  t.batt_v = motor_volts();                       // "v": the motor pack (D-025; ROS 2 battery_state)
  t.batt = g_power.ina_present ? (g_power.ina_fault ? "monitor lost" : motor_state_name(g_mbatt.state()))
                               : batt_state_name(g_batt.state());
  t.motor_a = g_power.ina_present ? g_mamps.value() : NAN;
  t.control_v = g_batt.volts();
  t.control = batt_state_name(g_batt.state());
  const uint8_t mode = mode_code();
  t.mode = mode_name(mode);
  for (int w = 0; w < kWheels; ++w) t.rpm[w] = g_rpm[w];
  t.x = g_odo.pose().x;
  t.y = g_odo.pose().y;
  t.th = g_odo.pose().th;
  t.vx = g_odo.speed_mps();
  t.wz = g_imu_ok ? g_gyro : 0.0f;
  if (g_line_present && g_line_cal_ok) {
    float n[kLineSensors];
    for (int i = 0; i < kLineSensors; ++i) n[i] = g_line_cal[i].normalise(g_line_raw[i]);
    LineEstimator e;
    const LineEstimator::Reading r = e.update(n);
    t.line_ok = r.found;
    t.line_mm = r.position_mm;
  }
  t.tof_ok = any_tof();
  for (int k = 0; k < kTofSensors; ++k) t.tof_mm[k] = g_tof_mm[k];
  t.imu = g_imu_ok;
  t.obstacle_on = g_obstacle_on;
  t.spid[0] = g_pid[0].gains().kp;
  t.spid[1] = g_pid[0].gains().ki;
  t.lpid[0] = g_follow.gains().kp;
  t.lpid[1] = g_follow.gains().ki;
  t.lpid[2] = g_follow.gains().kd;
  t.note_id = g_note_id;
  t.note = g_note;
  t.lift = g_lift.present();                      // CP-F1: the phone's Forklift card
  if (t.lift) {
    t.lift_state = lift_state_name(g_lift.state());
    t.homed = g_lift.homed();
    t.fork_mm = g_lift.height_mm();
    t.loop_closed = digitalRead(kLiftLimitPin) == LOW;
    t.load = any_tof() ? (g_load.load() ? 1 : 0) : -1;
  }
  t.op_mode = op_mode_name(g_modes.mode());       // CP-F6
  t.chassis = chassis().name;                     // CP-O3
  t.tilt_deg = g_tilt.level_known() ? g_tilt.angle_deg() : NAN;
  t.tilt_state = tilt_state_name(g_tilt.state());
  t.slip = g_slip.mask();
  t.job = g_lift.present();                       // CP-F8: the Auto job on the phone
  t.job_step = job_step_name(g_job.step());
  t.job_state = job_state_name(g_job.state());
  t.job_a = g_job_p.approach_cm;
  t.job_t = g_job_p.turn_deg;
  t.job_d = g_job_p.drop_cm;
  t.r2 = is_rover2();                             // CP-R9
  if (t.r2) {
    const link::Status& s = g_r2.last();
    t.r2_link = g_r2.link_ok(now);
    for (int k = 0; k < 3; ++k) t.r2_ang[k] = s.angle_cdeg[k] / 100.0f;
    for (int k = 0; k < 2; ++k) t.r2_knee[k] = s.knee_pm[k];
    for (int k = 0; k < 4; ++k) t.r2_corner[k] = g_r2.corner_deg(k);
    t.r2_faults = s.faults;
    t.r2_setup = g_setup.row_now().name;   // CP-V8b
    if (!g_modes.start_done()) t.r2_gate = safety::start_wait_why(safety::start_wait(t.r2_link, g_imu_ok));
    else if (g_imu_watch.lost()) t.r2_gate = "tilt sensor (IMU) lost";
    else if (safety::dead_step(g_dead_shown) == safety::DeadStep::kNoDrive) t.r2_gate = "too many dead motors: do not drive, carry it";
    else if (g_reset.needed()) t.r2_gate = "reset needed";
    else if (g_tilt_hold.held()) t.r2_gate = "tilt over 30 deg: 20 % by hand";
    else if (g_test_failed) t.r2_gate = "self-test failed";
    else if (s.dead_motors) t.r2_gate = safety::dead_step(s.dead_motors) == safety::DeadStep::kNoClimb ? "3 motors not pulling: 0.15 m/s, no climbing"
                                                                                      : "a motor is not pulling: 0.15 m/s";
    else if (!any_tof()) t.r2_gate = "no lasers: obstacle stop off";
    else if (g_look.lost(0) || g_look.lost(1) || g_look.lost(2) || g_look.lost(3)) t.r2_gate = "a floor sensor is lost: 0.15 m/s that way";
    else if (g_tof_watch[0].lost() || g_tof_watch[1].lost() || g_tof_watch[2].lost()) t.r2_gate = "a laser is lost";
  }
  t.wall = is_crawler();
  if (t.wall) {
    t.wall_on = g_wall.on_wall;
    t.wall_up_deg = g_wall.climb_deg;
    t.wall_module = g_module_ok;
    t.wall_state = g_slide.tripped() ? g_slide.why() : "holding";
  }
  t.bogie = g_steer_ok;
  t.bogie_deg = g_steer_ok ? deg(g_steer.angle()) : 0.0f;
  if (g_log && !web::log_paused()) {
    LogRow r = current_row(now);
    r.mode = mode;
    g_log->add(r);
  }
  int fds[4];
  const int n = web::clients(fds, 4);
  char json[896];                        // CP-O3: room for tilt, slip and chassis
  for (int i = 0; i < n; ++i)
    if (telemetry_json(t, g_driver.may_drive(fds[i]), g_driver.owner() >= 0, json, sizeof json))
      web::send_text(fds[i], json);
}

void handle_line(const char* line) {
  {                                    // CP-F6: the mode decides what may run
    const Command pc = parse_command(line);
    if (!g_modes.console_allows(pc)) {
      Serial.printf("Refused: %s.\n", g_modes.why());
      note("Refused: %s.", g_modes.why());
      if (g_plan.active() || g_line_mode != LineMode::kOff || g_test.running() || g_test_at)
        all_stop("move stopped");      // any key still stops a move, even a refused one
      return;
    }
  }
  if (is_rover2()) {                   // CP-V8a (D-042, D-045): the six-wheel's interlocks
    const Command sc = parse_command(line);
    safety::Permissives pm;
    pm.reset_needed = g_reset.needed();
    pm.reset_why = g_reset.why();
    pm.test_failed = g_test_failed;
    pm.tilt_held = g_tilt_hold.held();
    pm.service = g_modes.mode() == OpMode::kService;
    pm.board_silent = !g_r2.link_ok(millis());
    if (const char* why = safety::motion_refused(sc, pm)) {
      Serial.printf("Refused: %s.\n", why);
      note("Refused: %s.", why);
      return;
    }
  }
  if (g_tip.tipped()) {                // CP-T1: no moves while it lies on its side or roof
    const Cmd tc = parse_command(line).cmd;
    if (is_motion_cmd(tc) || is_lift_cmd(tc) || tc == Cmd::kJob) {
      Serial.println("Refused: tipped over: set me back on my wheels.");
      note("Refused: tipped over: set me back on my wheels.");
      return;
    }
  }
  if (g_lift.present()) {              // CP-F5: lift only when stopped; moves wait for the lift
    const Cmd pre = parse_command(line).cmd;
    if (is_lift_cmd(pre) && wheels_moving(millis())) {
      if (g_ilock.queue_lift(line)) {
        Serial.println("Lift waits: the robot is still moving (the forks start once the wheels stand still).");
        note("Lift waits: the robot is still moving.");
      }
      return;
    }
    if (is_motion_cmd(pre) && (g_lift.busy() || g_ilock.lift_pending())) {
      if (g_ilock.queue_move(line)) {
        Serial.println("Waiting for the lift: that move starts when the forks stop.");
        note("Waiting for the lift: the move starts when the forks stop.");
      }
      return;
    }
  }
  // CP-F7: during a job, the job commands and the read-outs do not count as "any key stops"
  const Cmd jc = parse_command(line).cmd;
  const bool keep = (g_modes.mode() == OpMode::kAuto || g_modes.mode() == OpMode::kTakenOver) &&
                    (jc == Cmd::kJob || jc == Cmd::kStatus || jc == Cmd::kHelp || jc == Cmd::kLaser ||
                     jc == Cmd::kWatch || jc == Cmd::kPose);
  if (!keep && (g_test.running() || g_test_at || g_r2test.running())) {  // any key cancels the self-test
    g_test.abort();
    g_test_at = 0;
    all_stop("self-test cancelled");
    return;
  }
  if (!keep && g_line_mode != LineMode::kOff) {  // any key stops line following or calibration
    line_stop("line mode stopped");
    return;
  }
  if (!keep && g_plan.active()) {                // any key stops a go / turn / square
    all_stop("move stopped");
    return;
  }
  const Command c = parse_command(line);
  float v[kWheels] = {};
  switch (c.cmd) {
    case Cmd::kStop:
      g_hold = true;
      all_stop("stop command");
      break;
    case Cmd::kResume:
      g_hold = false;
      Serial.println("Resumed: the program may move the robot again.");
      break;
    case Cmd::kHelp:
      Serial.print(help_text());
      break;
    case Cmd::kStatus:
      print_status();
      break;
    case Cmd::kWatch:
      g_watch = !g_watch;
      break;
    case Cmd::kTest:
      all_stop(nullptr);
      Serial.println("SELF-TEST: put the robot on its stand, wheels off the ground.");
      Serial.println("Starting in 3 s. Press Enter to cancel at any time.");
      g_test_at = millis() + kTestDelayMs;
      if (g_test_at == 0) g_test_at = 1;
      break;
    case Cmd::kVelocity:
      if (!motors_ok()) {
        Serial.printf("Motors off: %s\n", motors_off_why());
        break;
      }
      if (!g_vel)
        for (WheelSpeedPid& p : g_pid) p.reset();
      g_vel = c.a != 0.0f || c.b != 0.0f;
      g_vel_v = c.a;
      g_vel_w = c.b;
      g_remote = true;                 // a silent link stops it like rc
      if (g_vel) g_guard.command(millis(), c.ms);
      else all_stop(nullptr);
      break;
    case Cmd::kWheelStep:   // FYP experiment 1: a speed step on all 4 wheels, robot on its stand
      if (!motors_ok()) {
        Serial.printf("Motors off: %s\n", motors_off_why());
        break;
      }
      all_stop(nullptr);
      for (WheelSpeedPid& p : g_pid) p.reset();
      g_vel = true;
      g_vel_v = rpm_to_mps(c.a);
      g_vel_w = 0.0f;
      g_remote = false;
      g_wstep = true;
      g_wstep_rpm = c.a;
      g_wstep_t0 = millis();
      g_guard.command(g_wstep_t0, c.ms);
      Serial.printf("wstep %.0f rpm for %lu ms (gains kp %.3f ki %.3f). Columns:\n", c.a, (unsigned long)c.ms,
                    g_pid[0].gains().kp, g_pid[0].gains().ki);
      Serial.println("t_ms,target_rpm,fl_rpm,rl_rpm,fr_rpm,rr_rpm,fl_volts");
      break;
    case Cmd::kDrive:
    case Cmd::kRemote: {
      float l, r;
      mix(c.a, c.b, &l, &r);
      for (int w = 0; w < kWheels; ++w) v[w] = pct_to_volts(is_left(w) ? l : r);
      start_motion(v, c.ms, c.cmd == Cmd::kRemote);
      break;
    }
    case Cmd::kMotor:
      v[c.wheel] = pct_to_volts(c.a);
      start_motion(v, c.ms, false);
      break;
    case Cmd::kZero:
      if (is_rover2()) g_r2_zero.zero(g_r2.last().counts);   // CP-V8c (G7)
      for (int w = 0; w < kWheels; ++w) g_offset[w] = read_encoder_raw(w);
      g_odo.reset(g_odo.pose());        // keep the pose; the jump in the totals is not a move
      Serial.println("Encoder totals set to 0.");
      break;
    case Cmd::kGo:
    case Cmd::kTurn:
    case Cmd::kSquare:
      start_move(c);
      break;
    case Cmd::kPose:
      print_pose();
      break;
    case Cmd::kHome:
      g_odo.reset();
      Serial.println("Pose set to 0, 0, 0 here.");
      break;
    case Cmd::kLaser:
      if (!any_tof()) Serial.println("No laser sensors found (FYP Pro kit, plugs J15-J17).");
      else g_laser_show = !g_laser_show;
      break;
    case Cmd::kForkHome:
    case Cmd::kFork:
      if (!motors_ok()) {
        Serial.printf("Motors off: %s\n", motors_off_why());
        note("Motors off: %s", motors_off_why());       // CP-F1: the phone sees why too
        break;
      }
      if (c.cmd == Cmd::kForkHome ? !g_lift.home(millis()) : !g_lift.move_to(c.a, millis())) {
        Serial.printf("Lift refused: %s\n", *g_lift.note() ? g_lift.note() : "no forklift lift found");
        note("Lift refused: %s", *g_lift.note() ? g_lift.note() : "no forklift lift found");
      } else if (c.cmd == Cmd::kFork) {
        Serial.printf("Lift: forks to %.0f mm (about %.1f s)\n", c.a,
                      fabsf(c.a - g_lift.height_mm()) / kLiftMmPerS);
      }
      break;
    case Cmd::kJob:
      job_command(c);
      break;
    case Cmd::kCornerTrim:
    case Cmd::kAngleZero:
    case Cmd::kBoardPid:
    case Cmd::kKneePot:
    case Cmd::kKneeStroke: {
      if (!is_rover2()) {
        Serial.println("Six-wheel chassis only (chassis sixwheel).");
        break;
      }
      static const char* const kCorner[4] = {"front-left", "front-right", "rear-left", "rear-right"};
      if (c.cmd == Cmd::kCornerTrim && c.wheel >= 0) g_r2cfg.servo_us_centre[c.wheel] = (uint16_t)lroundf(c.a);
      if (c.cmd == Cmd::kKneeStroke && c.a > 0.0f) g_r2cfg.knee_stroke_ms = (uint16_t)lroundf(c.a);
      if (c.cmd == Cmd::kBoardPid && c.a > 0.0f) {         // the board keeps x1000; 0 means its own defaults
        g_r2cfg.kp_x1000 = (uint16_t)lroundf(c.a * 1000.0f);
        g_r2cfg.ki_x1000 = (uint16_t)lroundf(c.b * 1000.0f);
      }
      bool pot_set = false;
      if (c.cmd == Cmd::kKneePot && c.a > 0.0f) {         // CP-V2c: take the ends where the knees stand
        if (c.a == 3.0f) {
          const link::Config d;
          for (int k = 0; k < link::kKnees; ++k) {
            g_r2cfg.knee_pot_lo[k] = d.knee_pot_lo[k];
            g_r2cfg.knee_pot_hi[k] = d.knee_pot_hi[k];
          }
          pot_set = true;
        } else if (!g_r2.link_ok(millis())) {
          Serial.println("kpot: the drive board is not answering.");
          break;
        } else {
          for (int k = 0; k < link::kKnees; ++k) {
            const uint16_t raw = r2::pot_raw_here(g_r2cfg.knee_pot_lo[k], g_r2cfg.knee_pot_hi[k],
                                                  g_r2.last().knee_pm[k]);
            if (c.a == 1.0f) g_r2cfg.knee_pot_lo[k] = raw;
            else g_r2cfg.knee_pot_hi[k] = raw;
          }
          pot_set = true;
        }
      }
      if (c.cmd == Cmd::kAngleZero) {
        if (!g_r2.link_ok(millis())) {
          Serial.println("azero: the drive board is not answering.");
          break;
        }
        for (int k = 0; k < link::kAngles; ++k)
          g_r2cfg.angle_zero_raw[k] = r2::zero_here(g_r2cfg.angle_zero_raw[k], g_r2.last().angle_cdeg[k],
                                                    g_r2cfg.angle_reversed >> k & 1);
      }
      const bool changed = c.cmd == Cmd::kAngleZero || (c.cmd == Cmd::kCornerTrim && c.wheel >= 0) ||
                           (c.cmd == Cmd::kKneeStroke && c.a > 0.0f) || (c.cmd == Cmd::kBoardPid && c.a > 0.0f) ||
                           pot_set;
      if (changed) {
        g_prefs.putBytes("r2cfg", &g_r2cfg, sizeof g_r2cfg);
        r2_send_config();
      }
      Serial.printf("Six-wheel settings%s: corners", changed ? " (saved, sent)" : "");
      for (int k = 0; k < 4; ++k) Serial.printf(" %s %u us", kCorner[k], g_r2cfg.servo_us_centre[k]);
      Serial.printf(" | knee stroke %u ms | angle zeros %u %u %u", g_r2cfg.knee_stroke_ms, g_r2cfg.angle_zero_raw[0],
                    g_r2cfg.angle_zero_raw[1], g_r2cfg.angle_zero_raw[2]);
      for (int k = 0; k < link::kKnees; ++k)
        Serial.printf(" | %s knee pot %u-%u%s", k ? "right" : "left", g_r2cfg.knee_pot_lo[k], g_r2cfg.knee_pot_hi[k],
                      r2::pot_calibrated(g_r2cfg.knee_pot_lo[k], g_r2cfg.knee_pot_hi[k]) ? "" : " (NOT calibrated)");
      if (g_r2cfg.kp_x1000) Serial.printf(" | speed loop kp %.3f ki %.3f\n", g_r2cfg.kp_x1000 / 1000.0f,
                                          g_r2cfg.ki_x1000 / 1000.0f);
      else Serial.println(" | speed loop: the board's defaults (kp 0.2, ki 2.0)");
      break;
    }
    case Cmd::kReset: {                  // CP-V8a (D-042): motion allowed again after the motor power was off
      if (!is_rover2()) {
        Serial.println("reset: six-wheel chassis only (chassis sixwheel).");
        break;
      }
      const char* why = "";
      if (g_imu_watch.lost()) {        // E6_GAPS A5: no driving without the tilt guard, as at start-up
        Serial.printf("Reset refused: %s.\n", safety::kImuLostWhy);
        note("Reset refused: %s.", safety::kImuLostWhy);
      } else if (safety::dead_step(g_dead_shown) == safety::DeadStep::kNoDrive) {
        Serial.printf("Reset refused: motors not pulling: %s. %s. After the repair, restart it.\n",
                      dead_motor_names(g_dead_shown), safety::dead_todo(g_dead_shown));
        note("Reset refused: too many dead motors. %s", safety::dead_todo(g_dead_shown));
      } else if (g_reset.reset(g_r2.link_ok(millis()), g_r2.last().pack_mv, &why)) {
        Serial.println("Reset: motion allowed.");
        note("Reset: motion allowed.");
        for (int k = 0; k < kTofSensors; ++k)
          if (g_tof_watch[k].lost()) {
            Serial.printf("Driving without the %s laser: it cannot stop for what only that laser sees.\n", tof_name(k));
            note("No %s laser: drive with care", tof_name(k));
          }
        if (!any_tof()) Serial.println("No lasers left: the obstacle stop is OFF. Drive with care.");
        for (int k = 0; k < lookout::kEyes; ++k)
          if (g_look.lost(k))
            Serial.printf("Driving without the %s floor sensor: %.2f m/s at most that way.\n", lookout::eye_name(k),
                          lookout::kBlindMps);
        if (g_dead_shown)
          Serial.printf("Driving without these motors: %s. %.2f m/s at most%s.\n", dead_motor_names(g_dead_shown),
                        safety::kDeadMotorMps,
                        safety::dead_step(g_dead_shown) == safety::DeadStep::kNoClimb ? ", no climbing over 10 deg" : "");
      } else {
        Serial.printf("Reset refused: %s.\n", why);
        note("Reset refused: %s.", why);
      }
      break;
    }
    case Cmd::kBoardStep: {              // CP-V8c (G2)
      if (!is_rover2()) {
        Serial.println("bstep: six-wheel chassis only (wstep on the kit).");
        break;
      }
      if (!motors_ok() || !g_r2.link_ok(millis())) {
        Serial.println(!motors_ok() ? "bstep: the motors are off." : "bstep: the drive board is not answering.");
        break;
      }
      all_stop(nullptr);
      g_bstep.start(c.wheel6, c.a, c.ms, c.b);
      Serial.printf("bstep %s: %s%.0f rpm for %lu ms (others 0, corners straight). Wheel off the ground. Columns:\n",
                    r2::wheel6_name(c.wheel6), c.b != 0.0f ? "1 s at the start speed, then " : "", c.a,
                    (unsigned long)c.ms);
      Serial.println(commission::step_header());
      break;
    }
    case Cmd::kCornerScale:              // CP-V8c (G3, G4)
    case Cmd::kAngleSign: {
      if (!is_rover2()) {
        Serial.println("Six-wheel chassis only (chassis sixwheel).");
        break;
      }
      static const char* const kCornerName[4] = {"front-left", "front-right", "rear-left", "rear-right"};
      static const char* const kAngleName[3] = {"bar", "left bogie", "right bogie"};
      if (c.wheel >= 0) {
        if (c.cmd == Cmd::kCornerScale) {
          g_r2cfg.servo_us_per_deg_x100[c.wheel] = commission::scale_x100(c.a);
        } else {
          const uint16_t bit = (uint16_t)(1u << c.wheel);
          g_r2cfg.angle_reversed = c.a > 0.0f ? (g_r2cfg.angle_reversed | bit) : (g_r2cfg.angle_reversed & ~bit);
        }
        g_prefs.putBytes("r2cfg", &g_r2cfg, sizeof g_r2cfg);
        r2_send_config();
      }
      Serial.printf("Six-wheel%s: servo scale", c.wheel >= 0 ? " (saved, sent)" : "");
      for (int k = 0; k < 4; ++k) {
        const uint16_t x = g_r2cfg.servo_us_per_deg_x100[k];
        Serial.printf(" %s %.2f%s", kCornerName[k], x ? x / 100.0f : commission::kServoBuiltinUsPerDeg, x ? "" : " (built-in)");
      }
      Serial.print(" us/deg | angles");
      for (int k = 0; k < 3; ++k)
        Serial.printf(" %s %s", kAngleName[k], (g_r2cfg.angle_reversed >> k & 1) ? "reversed" : "normal");
      Serial.println(" (right-hand rule: a bogie's front wheel up reads negative)");
      break;
    }
    case Cmd::kLevel:                    // CP-V8c (G5)
      if (!is_rover2() || !g_imu_ok) {
        Serial.println(!g_imu_ok ? "level: no IMU." : "level: six-wheel chassis only.");
        break;
      }
      g_level_take.reset();
      g_level_taking = true;
      Serial.println("level: keep the robot still on the flat floor for half a second...");
      break;
    case Cmd::kCurrentZero: {            // CP-V8c (G6)
      if (!is_rover2() || !g_r2.link_ok(millis())) {
        Serial.println(!is_rover2() ? "izero: six-wheel chassis only." : "izero: the drive board is not answering.");
        break;
      }
      if (wheels_moving(millis()) || g_knee_pm != link::kKneeHold) {
        Serial.println("izero: stop everything first (wheels still, knee hold).");
        break;
      }
      int16_t off;
      if (!commission::izero_offset(g_r2.last().pack_ma, g_r2cfg.pack_ma_offset, &off)) {
        Serial.printf("izero refused: %.2f A with nothing running is a load, not an offset (card C5).\n",
                      (g_r2.last().pack_ma + g_r2cfg.pack_ma_offset) / 1000.0f);
        break;
      }
      g_r2cfg.pack_ma_offset = off;
      g_prefs.putBytes("r2cfg", &g_r2cfg, sizeof g_r2cfg);
      r2_send_config();
      Serial.printf("izero: offset %d mA saved and sent.\n", off);
      break;
    }
    case Cmd::kSetup: {                  // CP-V8b (D-046)
      if (!is_rover2()) {
        Serial.println("setup: six-wheel chassis only (chassis sixwheel).");
        break;
      }
      if (c.a > 0.0f) {
        const setups::Setup want = (setups::Setup)((int)c.a - 1);
        if (const char* why = r2_request_setup(setups::Source::kConsole, want)) {
          Serial.printf("Setup %s refused: %s.\n", setups::row(want).name, why);
          note("Setup refused: %s.", why);
          break;
        }
        note("Setup: %s.", g_setup.row_now().name);
      }
      const setups::Row& sr = g_setup.row_now();
      Serial.printf("Setup %s: up to %.2f m/s, %s, stall %u ms, tilt warning %.0f deg, obstacle stop %s.\n", sr.name,
                    sr.speed_mps, sr.steer == r2::Steering::kSpin ? "arcs and spins" :
                    (sr.steer == r2::Steering::kArcs ? "arcs only" : "straight only"), sr.stall_ms, sr.warn_deg,
                    sr.obstacle_stop ? "on" : "off (a warning under 450 mm on the laser)");
      break;
    }
    case Cmd::kKnee:                     // CP-R9
      if (!is_rover2()) {
        Serial.println("knee: six-wheel chassis only (chassis sixwheel).");
        break;
      }
      if (c.a >= 0.0f) g_knee_pm = c.a > 1000.5f ? link::kKneeHold : (uint16_t)lroundf(c.a);
      if (g_knee_pm == link::kKneeHold) Serial.println("Knees: hold (no motion).");
      else Serial.printf("Knees: to %u permille (0 body down, 500 drive, 1000 up).\n", g_knee_pm);
      r2_print_status();
      break;
    case Cmd::kTraction:                 // CP-T1
      if (c.a > 0.0f) {
        g_traction_on = c.a < 1.5f;
        g_prefs.putBool("traction", g_traction_on);
      }
      Serial.printf("Traction control %s%s\n", g_traction_on ? "on" : "off",
                    g_traction_on ? ": a wheel spinning faster than its partner is slowed to the partner's speed."
                                  : " (saved): wheels may spin freely.");
      break;
    case Cmd::kChassis:                  // CP-O3
      if (c.a > 0.0f) {
        const ChassisType t = c.a > 3.5f ? ChassisType::kCrawler : (c.a > 2.5f ? ChassisType::kRover2
                              : (c.a > 1.5f ? ChassisType::kOffroad : ChassisType::kStandard));
        set_chassis(t);
        g_prefs.putUChar("chassis", t == ChassisType::kCrawler ? 4 : (t == ChassisType::kRover2 ? 3 :
                                    (t == ChassisType::kOffroad ? 2 : 1)));
        if (t == ChassisType::kCrawler) Serial.println("Crawler: restart to read the adhesion module plug (GPIO 47).");
        if (t == ChassisType::kRover2) Serial.println("Six-wheel: restart to open the drive board link on J18.");
        g_cpr = g_prefs.getFloat(cpr_key(), default_counts_per_rev());
        g_odo.reset(g_odo.pose());
      }
      Serial.printf("Chassis: %s (%.0f mm wheels, %.0f rpm gearbox at 6 V, %.0f counts per wheel turn, top speed "
                    "%.2f m/s).%s\n", chassis().name, wheel_d_m() * 1000, chassis().motor_rpm_6v, g_cpr,
                    max_wheel_mps(), c.a > 0.0f ? " Saved; run cal and test for the new wheels." : "");
      break;
    case Cmd::kService:
      if (c.a > 0.0f) {
        if (g_modes.mode() != OpMode::kService) {
          if (!g_modes.enter_service(wheels_moving(millis()), g_lift.busy())) {
            Serial.printf("Service mode refused: %s.\n", g_modes.why());
            break;
          }
          g_ilock.clear();
        }
        Serial.println("Service mode: robot on its stand. test, cal, motor and strim work; phones and programs may "
                       "only watch. Type service off to leave.");
        note("Service mode: phones may only watch and STOP.");
      } else if (g_modes.leave_service()) {
        all_stop(nullptr);
        Serial.println("Manual mode: phones and programs may drive again.");
        note("Manual mode.");
      } else {
        Serial.printf("Service off refused: %s.\n", g_modes.why());
      }
      break;
    case Cmd::kServoTrim:
      if (c.a > 0.0f) {
        g_servo_centre = c.a;
        if (c.b != 0.0f) g_servo_sign = c.b;
        const float trim[2] = {g_servo_centre, g_servo_sign};
        g_prefs.putBytes("strim", trim, sizeof trim);
      }
      Serial.printf("Steering servo: centre %.0f us, direction %+.0f%s\n", g_servo_centre, g_servo_sign,
                    c.a > 0.0f ? " (saved)" : "");
      break;
    case Cmd::kGrid:                     // CP-N4: saved, so a robot with the sensors never forgets that it has them
      if (!is_rover2()) {
        Serial.println("grid: six-wheel chassis only (chassis sixwheel).");
        break;
      }
      if (c.a > 2.5f) {
        grid_show((int)c.a - 3);
        break;
      }
      if (c.a > 0.0f) {
        g_prefs.putBool("grid", c.a < 1.5f);
        Serial.printf("Floor sensors: %s, saved. Restart the robot.\n", c.a < 1.5f ? "fitted" : "not fitted");
        break;
      }
      if (!g_look.on()) Serial.println("Floor sensors: not fitted (`grid on` once they are).");
      else grid_state();
      break;
    case Cmd::kObstacle:
      g_obstacle_on = c.a > 0.5f;
      Serial.printf("Obstacle stop %s.\n", g_obstacle_on ? "on" : "OFF: the robot will drive into things");
      break;
    case Cmd::kWifi:
      wifi_command(c);
      break;
    case Cmd::kSpeedPid: {
      SpeedGains g;
      g.kp = c.a;
      g.ki = c.b;
      for (WheelSpeedPid& p : g_pid) p.set_gains(g);
      g_prefs.putBytes("spid", &g, sizeof g);
      Serial.printf("Speed gains saved: kp %.3f ki %.3f\n", g.kp, g.ki);
      break;
    }
    case Cmd::kCal: {
      if (is_rover2()) {                 // CP-V8c (G1): the drive board counts; one value for all six
        if (c.wheel6 < 0) {
          Serial.println("cal: a six-wheel wheel: rl ml fl rr mr fr.");
          break;
        }
        const int32_t n6 = g_r2_zero.since(g_r2.last().counts, c.wheel6);
        const uint16_t cpr6 = commission::cpr_from_turns(n6, c.a);
        if (!cpr6) {
          Serial.printf("Not saved: %ld counts for %.1f turns is outside %ld-%ld per turn. Type zero, turn the wheel, "
                        "try again.\n", (long)n6, c.a, (long)commission::kCprMin, (long)commission::kCprMax);
          break;
        }
        g_r2cfg.counts_per_rev = cpr6;
        g_prefs.putBytes("r2cfg", &g_r2cfg, sizeof g_r2cfg);
        r2_send_config();
        g_cpr = cpr6;                    // the brain's rebuilt side counts use it too
        g_prefs.putFloat(cpr_key(), g_cpr);
        Serial.printf("Saved and sent: %u counts per wheel turn (%ld counts / %.1f turns, %s).\n", cpr6, (long)n6, c.a,
                      r2::wheel6_name(c.wheel6));
        break;
      }
      if (c.wheel < 0) {
        Serial.println("cal: a wheel: fl rl fr rr.");
        break;
      }
      const int32_t n = g_counts[c.wheel];
      const float cpr = calibrate_counts_per_rev(n, c.a);
      if (cpr <= 0.0f) {
        Serial.printf("Not saved: %ld counts for %.1f turns of %s is outside %.0f-%.0f per turn. "
                      "Type zero, turn the wheel, try again.\n",
                      (long)n, c.a, wheel_name(c.wheel), kMinCountsPerRev, kMaxCountsPerRev);
      } else {
        g_cpr = cpr;
        g_prefs.putFloat(cpr_key(), g_cpr);
        Serial.printf("Saved: %.1f counts per wheel turn (%ld counts / %.1f turns).\n", g_cpr, (long)n, c.a);
      }
      break;
    }
    case Cmd::kLineCal:
      if (!line_ready_to_move()) break;
      Serial.println("LINE CALIBRATION: robot on the track, line under the sensor bar. Spinning for 4 s; "
                     "Enter stops.");
      g_calib.reset();
      g_line_mode = LineMode::kCal;
      g_line_since = millis();
      break;
    case Cmd::kLineShow:
      if (!g_line_present) Serial.println("Line pack not found.");
      else g_line_show = !g_line_show;
      break;
    case Cmd::kLineGo:
      if (!line_ready_to_move()) break;
      if (!g_line_cal_ok) {
        Serial.println("Not calibrated: type lcal first.");
        break;
      }
      Serial.printf("LINE FOLLOW at %.0f %%, kp %.2f ki %.2f kd %.2f. Enter stops.\n", c.a, g_follow.gains().kp,
                    g_follow.gains().ki, g_follow.gains().kd);
      g_follow.start(c.a, millis());
      g_line_mode = LineMode::kFollow;
      break;
    case Cmd::kLinePid: {
      LineGains g;
      g.kp = c.a;
      g.ki = c.b;
      g.kd = c.c;
      g_follow.set_gains(g);
      g_prefs.putBytes("lpid", &g, sizeof g);
      Serial.printf("Line gains saved: kp %.2f ki %.2f kd %.2f\n", g.kp, g.ki, g.kd);
      break;
    }
    case Cmd::kBadArgs:
      Serial.println("Numbers missing or out of range. Type help.");
      break;
    case Cmd::kUnknown:
      Serial.println("Unknown command. Type help.");
      break;
  }
}

void scan(uint32_t now, float dt_s) {
  // 1. Battery
  const BattState st = g_batt.update(read_battery(), now);
  g_power.control = st;
  if (st != g_last_state || !g_batt_reported) {  // also once at boot, so the first state is always shown
    g_batt_reported = true;
    Serial.printf("Control pack: %s (%.2f V)\n", batt_state_name(st), g_batt.volts());
    if (st == BattState::kCutoff) beep(3, 150);
    g_last_state = st;
  }
  ina_poll(now);                                   // D-025: the motor pack
  const BattState mst = g_mbatt.state();
  if (g_power.ina_present && !g_power.ina_fault && (mst != g_last_mstate || !g_mbatt_reported)) {
    g_mbatt_reported = true;
    Serial.printf("Motor pack: %s (%.2f V)\n", motor_state_name(mst), motor_volts());
    if (mst == BattState::kCutoff) beep(3, 150);
    g_last_mstate = mst;
  }
  if (!motors_ok() && (g_guard.allowed(now) || g_test.running())) {
    g_test.abort();
    all_stop(motors_off_why());
    if (g_power.ina_fault) beep(3, 150);
  }
  const bool low = st == BattState::kLow || (g_power.ina_present && mst == BattState::kLow);
  if (low && now - g_last_low_beep >= kLowBeepEveryMs) {
    beep(1, 100);
    g_last_low_beep = now;
  }

  // 2. Encoders
  bool still = !g_plan.active();
  if (is_rover2()) {                   // CP-R9: the wheels come from the drive board
    r2_poll(now);
    r2_virtual_encoders(dt_s);
    if (!g_modes.start_done()) {       // CP-V8a (D-045 2): Start-up ends when the board answers and the IMU is found
      const safety::StartWait sw = safety::start_wait(g_r2.link_ok(now), g_imu_ok);
      if (sw == safety::StartWait::kNone) {
        g_modes.started();
        Serial.println("Start-up done: manual.");
        if (!any_tof()) {
          g_obstacle_on = false;
          Serial.println("No lasers found: the obstacle stop is OFF. Drive with care.");
          note("No lasers: obstacle stop OFF");
        }
      } else if (sw != g_start_shown) {
        Serial.printf("Start-up: %s.\n", safety::start_wait_why(sw));
        note("Start-up: %s.", safety::start_wait_why(sw));
      }
      g_start_shown = sw;
    }
    if (g_r2_wait_knee != link::kKneeHold) {        // CP-R10: a recovery step waits for the knees
      const link::Status& ks = g_r2.last();
      if (ks.faults & link::kKneeFault) {
        g_r2_wait_knee = link::kKneeHold;
        recover_give_up(StuckSign::kNoProgress);
      } else if (abs((int)ks.knee_pm[0] - (int)g_r2_wait_knee) <= r2::kKneeNear) {
        g_r2_wait_knee = link::kKneeHold;
        if (!recover_apply(g_recover.done(), now)) recover_give_up(StuckSign::kNoProgress);
      }
    }
    if (g_r2_lifted && !g_recover.active()) {       // freed (or stopped): knees back to drive height
      g_r2_lifted = false;
      if (g_knee_pm != link::kKneeHold) g_knee_pm = link::kKneeDrive;
    }
    for (int w = 0; w < kWheels; ++w)
      if (fabsf(g_rpm[w]) > 0.5f) still = false;
  } else {
    for (int w = 0; w < kWheels; ++w) {
      g_counts[w] = read_encoder_raw(w) - g_offset[w];
      g_rpm[w] = counts_to_rpm(g_counts[w] - g_prev[w], dt_s, g_cpr);
      g_prev[w] = g_counts[w];
      if (fabsf(g_rpm[w]) > 0.5f) still = false;
    }
  }
  if (is_rover2()) tof_watch(dt_s);
  if (is_rover2()) r2_motor_watch();
  if (is_rover2()) grid_watch(dt_s);
  if (is_rover2()) {                   // CP-V8b (D-046): the floor at the knees' present height is not an obstacle
    const link::Status& ks = g_r2.last();
    setups::floor_mask(g_tof_mm, g_obst_mm, kTofSensors, (uint16_t)((ks.knee_pm[0] + ks.knee_pm[1]) / 2), kTofFarMm);
    if (setups::config_for(g_r2cfg, g_setup.active(), g_inch.active()).wheel_stall_ms != g_sent_stall)
      r2_send_config();                // the crawl started or ended: its stall time
  } else {
    for (int k = 0; k < kTofSensors; ++k) g_obst_mm[k] = g_tof_mm[k];
  }
  float raw = 0.0f;
  const bool gyro_ok = g_imu_ok && imu_read(&raw);
  g_gyro = gyro_ok ? g_gbias.update(raw, still, dt_s) : 0.0f;
  g_odo.update(g_counts, g_cpr, g_gyro, gyro_ok, dt_s);
  tilt_and_slip(now, still, gyro_ok, dt_s);              // CP-O3

  g_r2_asked = r2::Turn::kFromSpeeds;
  // 3. Self-test or manual drive
  float volts[kWheels] = {};
  if (g_test_at && is_rover2() && (int32_t)(now - g_test_at) >= 0) {   // the six-wheel self-test
    g_test_at = 0;
    g_r2test.start();
    g_r2test_shown = 0;
    Serial.printf("SELF-TEST (six-wheel): each wheel runs forward, then backward, at %.0f rpm; the others must stay "
                  "still.\n", r2::kTestRpm);
  }
  if (g_test_at && (int32_t)(now - g_test_at) >= 0) {
    g_test_at = 0;
    g_results_printed = 0;
    g_prompted = -1;
    g_test.start(now, g_cpr);
  }
  if (g_test.running()) {
    g_test.step(now, motor_volts(), g_counts, volts);
    const int w = g_test.wheel_under_test();
    const int key = w < 0 ? -1 : w * 2 + (g_test.direction() > 0 ? 0 : 1);
    if (key >= 0 && key != g_prompted) {
      Serial.printf("  watch the %s wheel: it should turn %s\n", wheel_name(w),
                    g_test.direction() > 0 ? "FORWARD" : "BACKWARD");
      g_prompted = key;
    }
    print_new_results();
    if (g_test.finished()) {  // the step that finished the test also ended running(), so this prints once
      const int f = g_test.failures();
      Serial.printf("SELF-TEST %s: %d of %d checks passed\n", f ? "FAIL" : "PASS", g_test.count() - f,
                    g_test.count());
      beep(f ? 3 : 1, f ? 150 : 600);
    }
  } else {
    const bool r2_held = is_rover2() && (g_reset.needed() || g_test_failed || g_tilt_hold.held());   // CP-V8a
    if (r2_held && (g_sketch_drive || g_plan.active())) all_stop("a program may not move the robot now (see status)");
    if (g_sketch_drive && motors_ok() && !g_plan.active() && g_line_mode == LineMode::kOff) {
      for (int w = 0; w < kWheels; ++w) g_target_v[w] = g_sketch_v[w];
      g_remote = false;
      g_guard.command(now, kMoveHoldMs);
    }
    if (g_line_mode != LineMode::kOff) line_scan(now, dt_s);
    float move_v[kWheels] = {};
    const bool closed = g_plan.active() || g_vel;
    if (g_plan.active()) {
      move_scan(now, dt_s, move_v);
    } else if (g_vel && g_guard.allowed(now)) {
      if (obst_on() && g_vel_v > 0.0f) {
        const int k = obstacle_ahead(g_obst_mm, g_odo.speed_mps(), true, g_lift.present(), tof_setback_mm());
        if (k >= 0) {
          char why[64];
          snprintf(why, sizeof why, "obstacle %u mm ahead (%s sensor)", g_obst_mm[k], tof_name(k));
          all_stop(why);
          beep(2, 100);
        }
      }
      const float f = twist_cap_factor(g_vel_v, g_vel_w, g_caps) * (is_rover2() ? g_tilt_hold.cap() : 1.0f);
      if (g_steer_ok) {
        steer_volts(g_vel_v * f, g_vel_w * f, dt_s, move_v);
      } else {
        float l, r, v = g_vel_v * f, w = g_vel_w * f;
        if (is_rover2()) {
          g_r2_asked = r2::reachable(&v, &w);
          const float c = r2_setup_factor(v, w);
          v *= c;
          w *= c;
        }
        twist_to_wheels(v, w, &l, &r);
        for (int w = 0; w < kWheels; ++w) move_v[w] = g_pid[w].step(mps_to_rpm(is_left(w) ? l : r), g_rpm[w], dt_s);
      }
    }
    // Open-loop drive / rc forward: the obstacle stop applies too (FYP Pro)
    if (!closed && obst_on() && g_guard.allowed(now) && g_line_mode == LineMode::kOff &&
        g_target_v[kFL] + g_target_v[kFR] > 0.5f) {
      const int k = obstacle_ahead(g_obst_mm, g_odo.speed_mps(), true, g_lift.present(), tof_setback_mm());
      if (k >= 0) {
        char why[64];
        snprintf(why, sizeof why, "obstacle %u mm ahead (%s sensor)", g_obst_mm[k], tof_name(k));
        all_stop(why);
        beep(2, 100);
      }
    }
    const bool moving = g_guard.allowed(now);
    if (g_guard.take_timeout()) {
      if (g_remote) {
        all_stop("link lost (no rc command for 300 ms)");
      } else if (g_lift.raised()) {
        soft_stop();                   // forks raised: ramp down over 0.5 s so the load does not slide (CP-S7)
      } else {
        all_stop(nullptr);
      }
    }
    if (moving && g_steer_ok && !closed) {
      // forklift: drive() / rc / console drive become closed-loop on the steering geometry (left and right
      // percent -> wheel speeds -> body twist)
      float v, w;
      const float k = max_wheel_mps() / kMotorMaxVolts;
      wheels_to_twist(g_target_v[kFL] * k, g_target_v[kFR] * k, &v, &w);
      const float f = twist_cap_factor(v, w, g_caps);                // CP-F5
      steer_volts(v * f, w * f, dt_s, volts);
    } else if (moving) {
      for (int w = 0; w < kWheels; ++w) volts[w] = closed && (g_plan.active() || g_vel) ? move_v[w] : g_target_v[w];
      if (!closed) {                   // CP-F5: open-loop percent drive with a lift but no steering board
        float v, tw;
        const float k = max_wheel_mps() / kMotorMaxVolts;
        wheels_to_twist(g_target_v[kFL] * k, g_target_v[kFR] * k, &v, &tw);
        const float f = twist_cap_factor(v, tw, g_caps);
        for (int w = 0; w < kWheels; ++w) volts[w] *= f;
      }
    }
  }

  // 3b. Steering: write the servo; if its board stops answering, nothing may move (the bogie is not steered)
  if (g_steer_ok) {
    servo_write(g_steer.angle());
    if (g_steer_fault) {
      if (g_guard.allowed(now) || g_test.running()) {
        g_test.abort();
        all_stop("steering servo board not answering (J14): check the cable, then restart");
        beep(3, 150);
      }
      for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    }
  }

  // 3c. Forklift lift and the load on the forks (CP-S7)
  if (g_lift.present()) {
    int dir = g_lift.step(digitalRead(kLiftLimitPin) == HIGH, now, dt_s);
    if (dir && !motors_ok()) {
      g_lift.stop();
      dir = 0;
    }
    lift_write(dir);
    if (g_lift.note() != g_lift_note) {
      g_lift_note = g_lift.note();
      if (*g_lift_note) {
        Serial.printf("Lift: %s (%.0f mm)\n", g_lift_note, g_lift.height_mm());
        note("Lift: %s", g_lift_note);              // CP-F1: shown on every phone
      }
      if (g_lift.state() == Lift::State::kFault) beep(3, 150);
    }
    if (any_tof()) g_load.update(g_tof_mm[2], now);
    if (g_lift.busy())                 // CP-F5: the wheels stand while the forks move (a sketch's drive() too)
      for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    if (const char* line = g_ilock.release(wheels_moving(now), g_lift.busy())) handle_line(line);
  }
  job_scan(now);                       // CP-F7: the Auto job's step chain
  g_caps = travel_caps(g_lift.present(), g_lift.homed(), g_lift.height_mm(), any_tof(), g_tof_mm[2],
                       max_wheel_mps(), 2.0f * max_wheel_mps() / (kTrackM * kSkidTrackFactor));

  // 3d. Keep moving (CP-T1): nothing turns while tipped; a spinning wheel is held back to its partner's speed
  if (g_tip.tipped()) {
    for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    if (g_lift.busy()) {
      g_lift.stop();
      lift_write(0);
    }
  } else if (g_traction_on && !g_steer_ok && !g_test.running() && !is_rover2()) {
    g_traction_held = traction_limit(g_rpm, volts);   // (rover 2A: on its six real wheels, in r2_output)
  } else {
    g_traction_held = 0;
  }

  // 3e. Stuck (CP-T2): not while tipped, in the self-test or in service mode (wheels on the stand)
  if (!g_tip.tipped() && !g_test.running() && !g_r2test.running() && !g_bstep.active() &&
      g_modes.mode() != OpMode::kService &&
      !g_inch.active() &&
      g_r2_wait_knee == link::kKneeHold) {
    StuckInputs si;
    si.volts = volts;
    si.rpm = g_rpm;
    // CP-V11c (F2): not in Kerb, where the lasers read the kerb top at a near-steady distance on a good approach;
    // the "stalled" sign and the board's wheel stall still stop a jam
    const bool laser_sign = !(is_rover2() && g_setup.active() == setups::Setup::kKerb);
    for (int k = 0; laser_sign && k < kTofSensors; ++k) {   // the front lasers; the forklift's middle one: the load
      if (!stuck_laser(k, is_rover2()) || !tof_live(k) || (k == 2 && g_lift.present()) || g_obst_mm[k] >= kTofFarMm) continue;
      const float m = g_obst_mm[k] / 1000.0f;
      si.front_m = si.front_ok ? fminf(si.front_m, m) : m;
      si.front_ok = true;
    }
    if (is_rover2() && !si.front_ok)   // the floor's distance too, so the smoothing has settled when a ramp comes near
      for (int k = 0; k < kTofSensors; ++k)
        if (stuck_laser(k, true) && tof_live(k) && g_tof_mm[k] < kTofFarMm &&
            (si.front_m <= 0.0f || g_tof_mm[k] / 1000.0f < si.front_m))
          si.front_m = g_tof_mm[k] / 1000.0f;
    float v6[r2::kWheels6] = {}, rpm6[r2::kWheels6] = {}, link_deg[link::kAngles] = {};
    if (is_rover2()) {                 // CP-V8b (D-045 6): the six measured wheels, the board's applied volts
      const link::Status& ws = g_r2.last();
      const link::MotorModel mm;       // volts back from the board's model current: V = I R + Ke rpm
      for (int i = 0; i < r2::kWheels6; ++i) {
        rpm6[i] = ws.wheel_rpm_x10[i] / 10.0f;
        v6[i] = ws.current_ma[i] / 1000.0f * mm.r_ohm() + mm.ke_v_per_rpm() * rpm6[i];
      }
      si.volts = v6;
      si.rpm = rpm6;
      si.wheels = r2::kWheels6;
      si.twist_given = true;
      si.v_mps = g_r2.v();
      si.w_rads = g_r2.w();
      si.six_wheel = true;              // a gentle ramp must not read as "no progress" (E6_GAPS A3)
      for (int i = 0; i < link::kAngles; ++i) link_deg[i] = ws.angle_cdeg[i] / 100.0f;
      if (!(ws.faults & link::kAngleSensor)) si.link_deg = link_deg;
    }
    si.gyro_ok = gyro_ok;
    si.gyro = g_gyro;
    si.track_m = g_steer_ok ? kTrackM : kTrackM * kSkidTrackFactor;
    si.dt_s = dt_s;
    const StuckSign k = g_stuck.update(si);
    if (k != StuckSign::kNone) {
      const StuckResponse r = stuck_response(g_plan.active(), g_line_mode == LineMode::kFollow, g_guard.allowed(now));
      if (r == StuckResponse::kRecover) recover_stuck(k, now);
      if (r == StuckResponse::kReport) stuck_report(k);
      if (r != StuckResponse::kNone)
        for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;   // this scan: the next one drives the recovery move
    }
    if (g_line_mode == LineMode::kFollow && g_recover.line_ok(dt_s)) {
      Serial.printf("Free again (try %d): carrying on.\n", g_recover.freed_on());
      char m[40];
      snprintf(m, sizeof m, "Free again (try %d): carrying on.", g_recover.freed_on());
      note("%s", m);
    }
  }

  // 4. Outputs: soft start through the ramp; stops (all_stop) skip it
  if (is_crawler() && g_wall.on_wall) {   // CP-B3: half speed whenever the move carries it down the wall
    const float v = 0.25f * (volts[kFL] + volts[kRL] + volts[kFR] + volts[kRR]);
    const float f = wall::down_cap(g_wall, v);
    for (int w = 0; w < kWheels; ++w) volts[w] *= f;
  }
  if (is_rover2()) {                   // CP-V8b (D-046): the setup's guards, every scan (E6_MOTION section 4)
    const bool tk = g_tilt.level_known();
    const float td = g_tilt.angle_deg();
    const setups::Setup su = g_setup.active();
    const float k = max_wheel_mps() / kMotorMaxVolts;
    const link::Status& kst = g_r2.last();                 // CP-V14 F5: the measured knees (as the floor rule)
    const uint16_t kpm = g_r2.seen() ? (uint16_t)((kst.knee_pm[0] + kst.knee_pm[1]) / 2) : link::kKneeDrive;
    // CP-N4 (D-048): every way of driving ends here, so this is the one place the floor sensors stop or slow it. The
    // self-test and the bench step turn wheels on the stand, where there is no floor to see.
    const float left = 0.5f * (volts[kFL] + volts[kRL]) * k, right = 0.5f * (volts[kFR] + volts[kRR]) * k;
    if (g_dead_shown && !g_r2test.running() && !g_bstep.active() && g_tilt.level_known() &&
        safety::dead_too_steep(g_dead_shown, left + right, g_tilt.nose_up())) {
      static bool ever = false;                            // a held stick would repeat it 10 times a second
      static uint32_t told = 0;
      const bool said = ever && now - told < kLookSayMs;
      all_stop(said ? nullptr : "too steep with 3 dead motors: it only drives down here");
      if (!said) beep(2, 100);
      ever = true;
      told = now;
      for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    }
    lookout::Verdict look;
    if (!g_r2test.running() && !g_bstep.active()) look = g_look.judge(su, 0.5f * (left + right), right - left, g_odo.speed_mps());
    if (look.stop != lookout::Why::kNone) {
      const bool said = look.stop == g_look_why && now - g_look_said < kLookSayMs;   // a held stick would repeat it 10 times a second
      all_stop(said ? nullptr : lookout::why_text(look.stop, look.rear));
      if (!said) beep(2, 100);
      g_look_why = look.stop;
      g_look_said = now;
      for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    }
    if (g_look_slow.now(look.slow_unsure, dt_s)) {
      Serial.printf("Drop or ramp top %s? Slowed to %.2f m/s until it is sure.\n", look.rear ? "behind" : "ahead", lookout::kUnsureMps);
      note("Drop or ramp top? Slowed until it is sure");
    }
    if (g_look_warn.now(look.warn_thing, dt_s)) {
      Serial.printf("Low thing or step %s: it does not stop for it in this setup.\n", look.rear ? "behind" : "ahead");
      note("Low thing or step: no stop for it in this setup");
    }
    float lim = fminf(setups::speed_limit(su, tk, td, kpm), look.limit_mps);
    if (!g_r2test.running() && !g_bstep.active()) lim = fminf(lim, safety::dead_motor_cap(kst.dead_motors));
    const float f = setups::speed_cap_factor(0.5f * (volts[kFL] + volts[kRL]) * k,
                                             0.5f * (volts[kFR] + volts[kRR]) * k, lim);
    for (int w = 0; w < kWheels; ++w) volts[w] *= f;   // the ramp brings the speed down at the soft-start rate
    if (g_knees_low.rose(setups::knees_low(kpm))) {
      Serial.printf("Knees low: speed capped to %.2f m/s.\n", setups::kKneeLowCapMps);
      note("Knees low: speed capped to 0.15 m/s");
    }
    if (g_flat_warn.rose(setups::flat_warn(su, tk, td, kpm))) {
      Serial.printf("Tilt %.0f deg: select Slope. Speed capped to %.2f m/s.\n", td, setups::kFlatTiltCapMps);
      note("Tilt warning: select Slope (speed capped)");
    }
    const bool kerb = su == setups::Setup::kKerb;
    const uint16_t near_mm = g_obst_mm[0] < g_obst_mm[1] ? (g_obst_mm[0] < g_obst_mm[2] ? g_obst_mm[0] : g_obst_mm[2])
                                                         : (g_obst_mm[1] < g_obst_mm[2] ? g_obst_mm[1] : g_obst_mm[2]);
    if (g_kerb_close.rose(kerb && any_tof() && near_mm < setups::kKerbWarnMm)) {
      Serial.println("Kerb close: keep straight.");
      note("Kerb close: keep straight");
    }
    const link::Status& ks = g_r2.last();
    const float front_a = (ks.current_ma[2] > ks.current_ma[5] ? ks.current_ma[2] : ks.current_ma[5]) / 1000.0f;
    const float vcmd = 0.25f * (volts[kFL] + volts[kRL] + volts[kFR] + volts[kRR]) * k;
    const bool refuse = g_kerb_gate.step(kerb, vcmd, r2_moving(), tk, td, any_tof() ? g_obst_mm[2] : kTofFarMm,
                                         front_a, dt_s) && vcmd > 0.0f;
    if (refuse)
      for (int w = 0; w < kWheels; ++w) volts[w] = 0.0f;
    if (g_kerb_refused.rose(refuse)) {
      Serial.println("Forward refused: tilt over 13.7 deg before the front wheels touch the kerb; back off.");
      note("Forward refused: too steep for the kerb; back off");
    }
  }
  if (is_rover2() && g_tilt_hold.held())     // CP-V8a (D-045 3): a person's moves at up to 20 % while held,
    safety::tilt_creep(volts, kWheels, kMotorMaxVolts, g_tilt.nose_up());   // CP-V11c: only the way off the tilt
  if (is_rover2()) {                   // CP-R9: one Drive frame to the drive board
    float out_v[kWheels];
    for (int w = 0; w < kWheels; ++w) out_v[w] = g_ramp[w].step(volts[w], dt_s);
    r2_output(out_v, dt_s, now);
  } else {
    for (int w = 0; w < kWheels; ++w) {
      const float v = g_ramp[w].step(volts[w], dt_s);
      write_motor(w, volts_to_duty(v, motor_volts()));
    }
  }
  if (g_wstep) {   // wstep: one CSV row per scan (50 Hz) until the step ends
    Serial.printf("%lu,%.0f,%.1f,%.1f,%.1f,%.1f,%.2f\n", (unsigned long)(now - g_wstep_t0), g_wstep_rpm,
                  g_rpm[kFL], g_rpm[kRL], g_rpm[kFR], g_rpm[kRR], g_ramp[kFL].value());
  }

  if (g_watch && now - g_last_watch >= kWatchMs) {
    g_last_watch = now;
    print_status();
  }
  if (g_line_show && now - g_last_line_show >= kWatchMs) {
    g_last_line_show = now;
    print_line();
  }
  if (now - g_last_telemetry >= kTelemetryMs) {
    g_last_telemetry = now;
    telemetry(now);
  }
  if (g_serial_log_ms && now - g_last_serial_log >= g_serial_log_ms) {
    g_last_serial_log = now;
    if (!g_serial_log_header) {
      Serial.print(csv_header());
      g_serial_log_header = true;
    }
    char row[224];
    const int k = csv_row(current_row(now), row, sizeof row);
    if (k > 0 && k < (int)sizeof row) Serial.print(row);
  }
  if (g_laser_show && now - g_last_laser_show >= kWatchMs) {
    g_last_laser_show = now;
    Serial.printf("laser front-left %4u  front %4u  front-right %4u mm (%u = nothing within reach)\n", g_tof_mm[0],
                  g_tof_mm[2], g_tof_mm[1], kTofFarMm);
  }
  beeper_update(now);
}

void core_setup() {
  Serial.begin(115200);
  pinMode(kBuzzerPin, OUTPUT);
  digitalWrite(kBuzzerPin, LOW);
  for (int w = 0; w < kWheels; ++w) {
    ledcAttach(kMotorPins[w][0], kPwmHz, kPwmBits);
    ledcAttach(kMotorPins[w][1], kPwmHz, kPwmBits);
    write_motor(w, 0.0f);
    setup_encoder(w);
  }
  analogSetPinAttenuation(kBatteryPin, ADC_11db);
  g_prefs.begin("rover", false);
  g_traction_on = g_prefs.getBool("traction", true);       // CP-T1
  {
    const uint8_t ch = g_prefs.getUChar("chassis", 0);        // CP-O3; CP-R9: 3 = rover2; CP-B3: 4 = crawler
    set_chassis(ch == 2 ? ChassisType::kOffroad : (ch == 3 ? ChassisType::kRover2 :
                (ch == 4 ? ChassisType::kCrawler : ChassisType::kStandard)));
  }
  g_cpr = g_prefs.getFloat(cpr_key(), default_counts_per_rev());
  if (is_rover2())                     // CP-V11d (V11a finding 4): the drive board's counts, printed by r2_setup()
    Serial.printf("Chassis: %s (%.0f mm wheels).\n", chassis().name, wheel_d_m() * 1000);
  else if (chassis().type != ChassisType::kStandard)
    Serial.printf("Chassis: %s (%.0f mm wheels, %.0f rpm gearbox, %.0f counts per wheel turn).\n", chassis().name,
                  wheel_d_m() * 1000, chassis().motor_rpm_6v, g_cpr);
  g_job_p.approach_cm = g_prefs.getFloat("job_a", kJobApproachCm);   // CP-F7: the Auto job's saved settings
  g_job_p.turn_deg = g_prefs.getFloat("job_t", kJobTurnDeg);
  g_job_p.drop_cm = g_prefs.getFloat("job_d", kJobDropCm);
  if (!job_params_ok(g_job_p)) g_job_p = JobParams();
  SpeedGains sg;
  if (g_prefs.getBytes("spid", &sg, sizeof sg) == sizeof sg)
    for (WheelSpeedPid& p : g_pid) p.set_gains(sg);
  delay(300);
  Serial.println("\nSalbotics robot, SalboticsRobot library " SALBOTICS_ROBOT_VERSION ". Type help.");
  Wire.begin(kPackSda, kPackScl, 400000);   // one I2C bus: carrier ports, IMU, laser sensors, pack header
  ina_setup();
  line_setup();
  imu_setup();
  if (is_rover2()) gridhw::close_hub();   // CP-N7: no floor sensor at 0x29 while the lasers get their addresses
  tof_setup();
  steer_setup();
  g_recover.set_knees(is_rover2());    // CP-R10: lift and inchworm in the stuck recovery
  grid_setup();
  if (is_rover2()) r2_setup();         // CP-R9: GPIO 41 / 42 carry the link, so no forklift lift
  else if (is_crawler()) pinMode(wall::kModulePin, INPUT_PULLUP);   // CP-B3: GPIO 47 = the module's present wire
  else lift_setup();
  {
    float trim[2];
    if (g_prefs.getBytes("strim", trim, sizeof trim) == sizeof trim) {
      g_servo_centre = trim[0];
      g_servo_sign = trim[1];
    }
  }
  uint8_t mac[6] = {};
  esp_efuse_mac_get_default(mac);
  char pass[kPassLen + 1];
  wifi_defaults(mac, g_ssid, pass);
  g_wifi_ch = wifi_channel(mac);
  const String saved = g_prefs.getString("wifi_pass", "");
  strncpy(g_wifi_pass, wifi_pass_ok(saved.c_str()) ? saved.c_str() : pass, sizeof g_wifi_pass - 1);
  g_wifi_on = g_prefs.getBool("wifi_on", true);
  uint32_t rows = kLogRowsPsram;
  LogRow* mem = psramFound() ? (LogRow*)ps_malloc(sizeof(LogRow) * rows) : nullptr;
  if (!mem) {
    rows = kLogRowsRam;
    mem = (LogRow*)malloc(sizeof(LogRow) * rows);
  }
  if (mem) {
    g_log = new LogRing(mem, rows);
    web::set_log(g_log);
  }
  if (g_wifi_on) wifi_start();
  else Serial.println("Wi-Fi off (`wifi on` to start the phone dashboard).");
  g_last_tick = millis();
  if (!is_rover2()) g_modes.started(); // CP-F6: start-up checks done: manual (six-wheel: its gate, CP-V8a)
  beep(1, 80);
}

void core_loop() {
  while (Serial.available() > 0)
    if (g_reader.feed((char)Serial.read())) handle_line(g_reader.line());
  line_poll();
  tof_poll();
  grid_poll();
  web::Incoming m;
  while (web::pop(&m)) handle_phone(m);

  const uint32_t now = millis();
  if (now - g_last_tick >= kTickMs) {
    const float dt_s = (now - g_last_tick) / 1000.0f;
    g_last_tick = now;
    if (g_scan_time.start(micros())) {
      char m[80];
      g_scan_time.warning(m, sizeof m, is_rover2());
      Serial.printf("%s.\n", m);
      note("%s", m);
    }
    scan(now, dt_s);
    g_scan_time.end(micros(), g_guard.allowed(now));
  }
}

}  // namespace

// ================================================================ student API (SalboticsRobot.h)
SalboticsRobot robot;

void SalboticsRobot::begin() { core_setup(); }
void SalboticsRobot::update() { core_loop(); }

void SalboticsRobot::wait(uint32_t ms) {
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    core_loop();
    delay(1);
  }
}

namespace {
bool held() {
  if (g_tip.tipped()) {                // CP-T1: a program waits while the robot lies tipped over
    static uint32_t told_tip = 0;
    if (millis() - told_tip > 3000) {
      told_tip = millis();
      Serial.println("Program waits: tipped over: set me back on my wheels.");
    }
    return true;
  }
  if (!g_modes.sketch_may_move()) {    // CP-F6: service mode or a job: the program waits
    static uint32_t told_mode = 0;
    if (millis() - told_mode > 3000) {
      told_mode = millis();
      Serial.printf("Program waits: %s mode (type service off, or let the job end).\n", op_mode_name(g_modes.mode()));
    }
    return true;
  }
  if (!g_hold) return false;
  static uint32_t told = 0;
  if (millis() - told > 3000) {       // remind now and then, not every loop
    told = millis();
    Serial.println("Program paused after STOP: type resume to let it move the robot again.");
  }
  return true;
}

void start_closed(Cmd kind, float amount, float speed) {
  g_line_mode = LineMode::kOff;
  g_follow.stop();
  g_sketch_drive = false;
  if (g_plan.active()) all_stop(nullptr);
  Command c;
  c.cmd = kind;
  c.a = amount;
  c.b = clampf(fabsf(speed), 10.0f, 100.0f);
  if (held()) {
    g_move_result = 3;
    return;
  }
  g_move_result = 1;
  if (amount == 0.0f) {
    g_move_result = 2;   // nothing to do
    return;
  }
  start_move(c);
  if (!g_plan.active()) g_move_result = 3;   // refused: battery, or an obstacle ahead
}
}  // namespace

void SalboticsRobot::startGo(float cm, float speed) { start_closed(Cmd::kGo, clampf(cm, -300.0f, 300.0f), speed); }
void SalboticsRobot::startTurn(float deg_, float speed) {
  start_closed(Cmd::kTurn, clampf(deg_, -720.0f, 720.0f), speed);
}
bool SalboticsRobot::busy() const { return g_plan.active() || g_square_left > 0; }
bool SalboticsRobot::lastMoveOk() const { return g_move_result == 2; }

bool SalboticsRobot::go(float cm, float speed) {
  startGo(cm, speed);
  while (busy()) wait(1);
  return lastMoveOk();
}
bool SalboticsRobot::turn(float deg_, float speed) {
  startTurn(deg_, speed);
  while (busy()) wait(1);
  return lastMoveOk();
}

void SalboticsRobot::drive(float speed, float turn_) {
  if (held()) return;
  if (g_plan.active()) all_stop(nullptr);
  g_line_mode = LineMode::kOff;
  float l, r;
  mix(speed, turn_, &l, &r);
  for (int w = 0; w < kWheels; ++w) g_sketch_v[w] = pct_to_volts(is_left(w) ? l : r);
  g_sketch_drive = true;
}

void SalboticsRobot::stop() {
  g_line_mode = LineMode::kOff;
  g_follow.stop();
  all_stop(nullptr);
}

bool SalboticsRobot::followLine(float speed) {
  g_sketch_drive = false;
  if (held()) return false;
  if (g_plan.active()) all_stop(nullptr);
  if (!line_ready_to_move() || !g_line_cal_ok) return false;
  g_follow.start(clampf(speed, 10.0f, 100.0f), millis());
  g_line_mode = LineMode::kFollow;
  return true;
}
bool SalboticsRobot::following() const { return g_line_mode == LineMode::kFollow; }

float SalboticsRobot::batteryVolts() const { return motor_volts(); }
bool SalboticsRobot::motorsAllowed() const { return motors_ok(); }
float SalboticsRobot::controlVolts() const { return g_batt.volts(); }
float SalboticsRobot::motorAmps() const { return g_power.ina_present ? g_mamps.value() : NAN; }
bool SalboticsRobot::motorSwitchOn() const { return g_power.motor_switch_on(); }
float SalboticsRobot::x() const { return g_odo.pose().x * 100.0f; }
float SalboticsRobot::y() const { return g_odo.pose().y * 100.0f; }
float SalboticsRobot::heading() const { return deg(g_odo.pose().th); }
void SalboticsRobot::resetPose() { g_odo.reset(); }
float SalboticsRobot::wheelRpm(int wheel) const { return (wheel >= 0 && wheel < kWheels) ? g_rpm[wheel] : 0.0f; }
long SalboticsRobot::encoderCount(int wheel) const {
  return (wheel >= 0 && wheel < kWheels) ? (long)g_counts[wheel] : 0L;
}
int SalboticsRobot::distance(int laser) const {
  if (laser < 0 || laser >= kTofSensors || !tof_live(laser)) return -1;
  return g_tof_mm[laser];
}
bool SalboticsRobot::hasLasers() const { return any_tof(); }
bool SalboticsRobot::hasImu() const { return g_imu_ok; }
bool SalboticsRobot::hasLinePack() const { return g_line_present; }
bool SalboticsRobot::hasSteering() const { return g_steer_ok; }
bool SalboticsRobot::hasLift() const { return g_lift.present(); }
float SalboticsRobot::tiltDegrees() const { return g_tilt.level_known() ? g_tilt.angle_deg() : NAN; }   // CP-O3
bool SalboticsRobot::wheelSlip() const { return g_slip.mask() != 0; }
bool SalboticsRobot::hasLoad() const { return g_lift.present() && any_tof() && g_load.load(); }
float SalboticsRobot::forkHeight() const { return g_lift.homed() ? g_lift.height_mm() : NAN; }
// CP-F5: a sketch's lift waits up to kLiftWaitStopMs for the wheels to stand still (stop() first).
bool wait_wheels_still() {
  const uint32_t t0 = millis();
  while (wheels_moving(millis())) {
    if (millis() - t0 > kLiftWaitStopMs) {
      Serial.println("Lift refused: the robot is still moving (call robot.stop() first).");
      note("Lift refused: the robot is still moving.");
      return false;
    }
    robot.wait(1);
  }
  return true;
}

bool SalboticsRobot::homeLift() {
  if (held() || !motors_ok() || !wait_wheels_still() || !g_lift.home(millis())) return false;
  while (g_lift.busy()) wait(1);
  return g_lift.homed();
}
bool SalboticsRobot::liftTo(float mm) {
  if (held() || !motors_ok() || !wait_wheels_still() || !g_lift.move_to(mm, millis())) return false;
  while (g_lift.busy()) wait(1);
  return g_lift.state() == Lift::State::kIdle;
}
float SalboticsRobot::steeringAngle() const { return g_steer_ok ? deg(g_steer.angle()) : 0.0f; }
bool SalboticsRobot::lineSeen() const {
  float mm;
  return line_reading(&mm);
}
float SalboticsRobot::linePosition() const {
  float mm = 0.0f;
  line_reading(&mm);
  return mm;
}

void SalboticsRobot::obstacleStop(bool on) { g_obstacle_on = on; }
void SalboticsRobot::beep(int times) { ::beep(times, 120); }
void SalboticsRobot::logToSerial(uint32_t everyMs) {
  g_serial_log_ms = everyMs;
  g_serial_log_header = false;
}
const char* SalboticsRobot::lastMessage() const { return g_note; }
const char* SalboticsRobot::wifiName() const { return g_ssid; }
const char* SalboticsRobot::wifiPassword() const { return g_wifi_pass; }
bool SalboticsRobot::paused() const { return g_hold; }

// Rover base (D-021) CP-7: drive, encoders, battery guard, serial test console and self-test.
// Board: ESP32-S3-DevKitC-1 N16R8, USB cable in the "COM" (UART) port, 115200 baud. Build: pio run -e rover
//
// Scan cycle (50 Hz, like a PLC scan):
//   read battery -> read encoders -> read console -> self-test or manual drive -> safety gates -> motor outputs
// Safety gates, any one stops the motors at once (no ramp):
//   - battery cut-off (6.4 V for 2 s) or no battery
//   - motion hold ran out: console commands end on time; a remote (rc) that goes quiet for 300 ms = lost link
//   - Enter on an empty line, or "stop"
// All logic lives in lib/rover_core (host-tested: pio test -e native). This file only connects it to the pins.
#include <Arduino.h>
#include <Preferences.h>

#include "driver/pulse_cnt.h"
#include "rover_battery.h"
#include "rover_config.h"
#include "rover_console.h"
#include "rover_drive.h"
#include "rover_selftest.h"

namespace {
using namespace rover;

constexpr uint32_t kWatchMs = 200;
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
  g_guard.stop();
  g_remote = false;
  for (int w = 0; w < kWheels; ++w) {
    g_target_v[w] = 0.0f;
    g_ramp[w].reset();
    write_motor(w, 0.0f);
  }
  if (why) Serial.printf("STOP: %s\n", why);
}

void print_status() {
  Serial.printf("battery %.2f V (%s) | counts", g_batt.volts(), batt_state_name(g_batt.state()));
  for (int w = 0; w < kWheels; ++w) Serial.printf(" %s %ld", wheel_code(w), (long)g_counts[w]);
  Serial.print(" | rpm");
  for (int w = 0; w < kWheels; ++w) Serial.printf(" %s %.0f", wheel_code(w), g_rpm[w]);
  Serial.printf(" | %.0f counts/turn | %s\n", g_cpr, g_test.running() ? "self-test" : (g_guard.allowed(millis()) ? "moving" : "idle"));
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

void start_motion(const float volts[kWheels], uint32_t hold_ms, bool remote) {
  if (!g_batt.motors_allowed()) {
    Serial.printf("Motors off: battery %s (%.2f V)\n", batt_state_name(g_batt.state()), g_batt.volts());
    return;
  }
  for (int w = 0; w < kWheels; ++w) g_target_v[w] = volts[w];
  g_remote = remote;
  g_guard.command(millis(), hold_ms);
}

void handle_line(const char* line) {
  if (g_test.running() || g_test_at) {  // any key cancels the self-test
    g_test.abort();
    g_test_at = 0;
    all_stop("self-test cancelled");
    return;
  }
  const Command c = parse_command(line);
  float v[kWheels] = {};
  switch (c.cmd) {
    case Cmd::kStop:
      all_stop("stop command");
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
      for (int w = 0; w < kWheels; ++w) g_offset[w] = read_encoder_raw(w);
      Serial.println("Encoder totals set to 0.");
      break;
    case Cmd::kCal: {
      const int32_t n = g_counts[c.wheel];
      const float cpr = calibrate_counts_per_rev(n, c.a);
      if (cpr <= 0.0f) {
        Serial.printf("Not saved: %ld counts for %.1f turns of %s is outside %.0f-%.0f per turn. "
                      "Type zero, turn the wheel, try again.\n",
                      (long)n, c.a, wheel_name(c.wheel), kMinCountsPerRev, kMaxCountsPerRev);
      } else {
        g_cpr = cpr;
        g_prefs.putFloat("cpr", g_cpr);
        Serial.printf("Saved: %.1f counts per wheel turn (%ld counts / %.1f turns).\n", g_cpr, (long)n, c.a);
      }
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
  if (st != g_last_state || !g_batt_reported) {  // also once at boot, so the first state is always shown
    g_batt_reported = true;
    Serial.printf("Battery: %s (%.2f V)\n", batt_state_name(st), g_batt.volts());
    if (st == BattState::kCutoff) beep(3, 150);
    g_last_state = st;
  }
  if (!g_batt.motors_allowed() && (g_guard.allowed(now) || g_test.running())) {
    g_test.abort();
    all_stop("battery");
  }
  if (st == BattState::kLow && now - g_last_low_beep >= kLowBeepEveryMs) {
    beep(1, 100);
    g_last_low_beep = now;
  }

  // 2. Encoders
  for (int w = 0; w < kWheels; ++w) {
    g_counts[w] = read_encoder_raw(w) - g_offset[w];
    g_rpm[w] = counts_to_rpm(g_counts[w] - g_prev[w], dt_s, g_cpr);
    g_prev[w] = g_counts[w];
  }

  // 3. Self-test or manual drive
  float volts[kWheels] = {};
  if (g_test_at && (int32_t)(now - g_test_at) >= 0) {
    g_test_at = 0;
    g_results_printed = 0;
    g_prompted = -1;
    g_test.start(now, g_cpr);
  }
  if (g_test.running()) {
    g_test.step(now, g_batt.volts(), g_counts, volts);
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
    const bool moving = g_guard.allowed(now);
    if (g_guard.take_timeout()) {
      if (g_remote) {
        all_stop("link lost (no rc command for 300 ms)");
      } else {
        all_stop(nullptr);
      }
    }
    if (moving)
      for (int w = 0; w < kWheels; ++w) volts[w] = g_target_v[w];
  }

  // 4. Outputs: soft start through the ramp; stops (all_stop) skip it
  for (int w = 0; w < kWheels; ++w) {
    const float v = g_ramp[w].step(volts[w], dt_s);
    write_motor(w, volts_to_duty(v, g_batt.volts()));
  }

  if (g_watch && now - g_last_watch >= kWatchMs) {
    g_last_watch = now;
    print_status();
  }
  beeper_update(now);
}

}  // namespace

void setup() {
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
  g_cpr = g_prefs.getFloat("cpr", kDefaultCountsPerRev);
  delay(300);
  Serial.println("\nSalbotics rover base, firmware CP-7. Type help.");
  g_last_tick = millis();
  beep(1, 80);
}

void loop() {
  while (Serial.available() > 0)
    if (g_reader.feed((char)Serial.read())) handle_line(g_reader.line());

  const uint32_t now = millis();
  if (now - g_last_tick >= kTickMs) {
    const float dt_s = (now - g_last_tick) / 1000.0f;
    g_last_tick = now;
    scan(now, dt_s);
  }
}

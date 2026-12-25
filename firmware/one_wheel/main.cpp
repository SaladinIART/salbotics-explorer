// Explorer 6 one-wheel bench test: the Raspberry Pi Pico hardware layer around one_wheel.h (all decisions are there).
// Wiring and steps: product/rover/BENCH_ONE_WHEEL.md. Build: python firmware/tools/build_one_wheel.py
// The motor uses the drive board's rear-left pins and its PIO encoder counter, so the same code paths are tried.
// If the USB cable comes out, the Pico has no power: the 10k pull-downs then hold the driver's inputs low (brake).
#include <initializer_list>
#include <math.h>
#include <stdio.h>

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#include "../drive_board/quad4.pio.h"
#include "one_wheel.h"

using namespace rover;

namespace {

constexpr uint kEncA = 2;                  // B = 3; through 10k / 15k dividers (the encoder's outputs are 5 V)
constexpr uint kPwmA = 14;                 // B = 15, the same PWM slice; a 10k pull-down on each
constexpr uint kSupplyAdc = 26;            // the 12 V supply through 47k / 10k
constexpr uint kLed = 25;                  // on the Pico
constexpr float kSupplyScale = 3.3f / 4096.0f * (47.0f + 10.0f) / 10.0f;   // Design
constexpr uint32_t kPwmHz = 20000;         // the MDD3A's limit
constexpr uint32_t kHwWatchdogMs = 100;    // Design: 10 missed scans restart the Pico (outputs low)
constexpr uint32_t kQuietMs = 300;         // Design: after a stop key, the rest of that line is ignored

uint16_t g_wrap = 0;

void pwm_init_wheel() {
  g_wrap = (uint16_t)(clock_get_hz(clk_sys) / kPwmHz - 1);
  const uint slice = pwm_gpio_to_slice_num(kPwmA);
  pwm_set_wrap(slice, g_wrap);
  pwm_set_both_levels(slice, 0, 0);        // both low: brake
  pwm_set_enabled(slice, true);
  for (uint pin : {kPwmA, kPwmA + 1}) gpio_set_function(pin, GPIO_FUNC_PWM);
}

void pwm_write(float duty) {
  if (!(duty >= -1.0f)) duty = duty < 0.0f ? -1.0f : 0.0f;   // also catches "not a number"
  if (duty > 1.0f) duty = 1.0f;
  const uint16_t lvl = (uint16_t)(fabsf(duty) * g_wrap);
  pwm_set_both_levels(pwm_gpio_to_slice_num(kPwmA), duty > 0 ? lvl : 0, duty < 0 ? lvl : 0);
}

void encoder_init() {
  pio_program_t prog = {quad4::kProgram, (uint8_t)(sizeof quad4::kProgram / sizeof quad4::kProgram[0]), 0, 0};
  pio_add_program_at_offset(pio0, &prog, 0);
  for (uint pin : {kEncA, kEncA + 1}) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);
  }
  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, 0, quad4::kWrap);
  sm_config_set_in_pins(&c, kEncA);
  sm_config_set_in_shift(&c, false, false, 32);
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
  pio_sm_init(pio0, 0, quad4::kStart, &c);
  pio_sm_set_enabled(pio0, 0, true);
}

float supply_read() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; ++i) sum += adc_read();
  return sum / 16.0f * kSupplyScale;
}

onewheel::OneWheel g_wheel;

}  // namespace

int main() {
  pwm_init_wheel();                        // outputs first
  adc_init();
  adc_gpio_init(kSupplyAdc);
  adc_select_input(kSupplyAdc - 26);
  gpio_init(kLed);
  gpio_set_dir(kLed, GPIO_OUT);
  encoder_init();
  const bool restarted = watchdog_enable_caused_reboot();
  stdio_init_all();

  char line[64], out[400];
  size_t len = 0;
  int32_t count = 0;
  uint32_t tick = 0, quiet_from = 0;
  bool host = false, quiet = false, after_cr = false;
  watchdog_enable(kHwWatchdogMs, true);
  uint64_t next = time_us_64();
  while (true) {
    const uint32_t now = (uint32_t)(time_us_64() / 1000);
    if (quiet && now - quiet_from > kQuietMs) quiet = false;
    for (int c = getchar_timeout_us(0); c >= 0; c = getchar_timeout_us(0)) {
      const bool pair = after_cr && c == '\n';   // CR LF is one line end, not a line end and a stop key
      after_cr = c == '\r';
      if (pair) continue;
      if (g_wheel.running()) {             // any key stops a run
        g_wheel.key(now);
        quiet = true;
        quiet_from = now;
        len = 0;
      } else if (quiet) {
        continue;
      } else if (c == '\n' || c == '\r') {
        line[len] = 0;
        if (len || c == '\n') {
          g_wheel.command(line, now, out, sizeof out);
          fputs(out, stdout);
        }
        len = 0;
        if (g_wheel.running()) break;      // what follows is a key press
      } else if (len < sizeof line - 1) {
        line[len++] = (char)c;
      }
    }
    if (time_us_64() < next) continue;
    next += 10000;                         // 100 Hz
    watchdog_update();

    const bool was = host;
    host = stdio_usb_connected();
    if (host && !was) {
      len = 0;
      printf("# Explorer 6 one-wheel bench%s\n", restarted ? " (restarted by its watchdog)" : "");
    }
    while (!pio_sm_is_rx_fifo_empty(pio0, 0)) count = (int32_t)pio_sm_get(pio0, 0);
    onewheel::In in;
    in.count = count;
    in.supply_v = supply_read();
    in.host = host;
    pwm_write(g_wheel.scan(in, now, 0.01f));
    gpio_put(kLed, (++tick / (g_wheel.running() ? 10 : 50)) & 1);   // 1 Hz idle, 5 Hz while the motor may turn
    if (g_wheel.row(now, out, sizeof out)) fputs(out, stdout);
    if (const char* why = g_wheel.ended()) printf("# end %s\n", why);
  }
}

// Rover 2A drive board firmware (CP-R8, D-027 / D-029): the RP2040 hardware layer around drive_core.h.
// Pin map: product/rover/DRIVE_BOARD.md (drive_board.json). Build: firmware/drive_board/README.md (pico-sdk, BSD-3).
//
// Every 10 ms: read the six encoder counts (PIO), the two knee pots (ADC), three AS5600 (through the TCA9548A) and
// the INA219; run Board::step(); write the twelve PWM lines and the PCA9685 (servos, the two knee channels, the
// heartbeat LED); send a Status frame.
// UART bytes are taken by an interrupt into a ring and parsed in the loop; a Drive frame feeds the watchdog.
// CP-V2c (D-041, rev 2 board): knee pots on GPIO 28 / 29, right knee on MDD3A 4 M2, LED on PCA9685 LED8; no switch.
// CP-V8a (D-045 10): the RP2040 hardware watchdog restarts a hung scan; a restart by it, or a failed PCA9685 write,
// is reported as kOutputFault (drive_core.h).
#include <initializer_list>
#include <math.h>
#include <stdio.h>

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#include "drive_core.h"
#include "quad4.pio.h"

using namespace rover;

namespace {

// ---------------------------------------------------------------- pins and parts (DRIVE_BOARD.md)
constexpr uint kUartTx = 0, kUartRx = 1;
constexpr uint kEncA[drive::kWheels6] = {2, 4, 6, 8, 10, 12};        // RL, ML, FL, RR, MR, FR; B = A + 1
constexpr uint kPwmA[drive::kWheels6] = {14, 16, 18, 20, 22, 24};    // B = A + 1, same PWM slice
constexpr bool kRightSide[drive::kWheels6] = {false, false, false, true, true, true};   // Design: mirrored motors
constexpr uint kSda = 26, kScl = 27;
constexpr uint kKneePot[drive::kKnees] = {28, 29};                   // left, right pot wipers: ADC2, ADC3 (D-041)
constexpr uint32_t kPwmHz = 20000;                                  // the MDD3A's limit
constexpr uint8_t kPca = 0x40, kIna = 0x41, kMux = 0x71, kAs5600 = 0x36;
// PCA9685 channel of each link servo (link order FL, FR, RL, RR, drive_link.h). The PCB wires channels 0-3 to
// J23-J26 = rear-left, front-left, rear-right, front-right (pcb/DRIVE.md), so the order differs: map it here.
constexpr uint8_t kServoChannel[drive::kServos] = {1, 3, 0, 2};
constexpr uint8_t kKneeChannel[drive::kKnees] = {4, 6};               // MDD3A 4 M1A (M1B = +1), M2A (M2B = +1)
constexpr uint8_t kHeartbeatChannel = 8;                             // PCA9685 LED8 drives the LED (D-041)
constexpr int kPcaChannels = 9;                                      // 0-8 written each scan
constexpr float kShuntOhm = 0.002f;                                 // CP-R5
constexpr uint kI2cTimeoutUs = 2000;
constexpr uint32_t kHwWatchdogMs = 100;                              // Design (CP-V3 H5): 10 missed 10 ms scans

uart_inst_t* const kUart = uart0;
i2c_inst_t* const kI2c = i2c1;

// ---------------------------------------------------------------- UART receive ring
volatile uint8_t g_ring[512];
volatile uint16_t g_head = 0, g_tail = 0;

void on_uart_rx() {
  while (uart_is_readable(kUart)) {
    const uint8_t b = (uint8_t)uart_getc(kUart);
    const uint16_t n = (uint16_t)((g_head + 1) % sizeof g_ring);
    if (n != g_tail) {
      g_ring[g_head] = b;
      g_head = n;
    }
  }
}

bool ring_pop(uint8_t* b) {
  if (g_tail == g_head) return false;
  *b = g_ring[g_tail];
  g_tail = (uint16_t)((g_tail + 1) % sizeof g_ring);
  return true;
}

// ---------------------------------------------------------------- encoders on PIO (3 state machines per block)
PIO pio_of(int w) { return w < 3 ? pio0 : pio1; }
uint sm_of(int w) { return (uint)(w % 3); }
int32_t g_counts[drive::kWheels6] = {};

void encoders_init() {
  pio_program_t prog = {quad4::kProgram, (uint8_t)(sizeof quad4::kProgram / sizeof quad4::kProgram[0]), 0, 0};
  for (PIO p : {pio0, pio1}) pio_add_program_at_offset(p, &prog, 0);
  for (int w = 0; w < drive::kWheels6; ++w) {
    PIO p = pio_of(w);
    const uint sm = sm_of(w);
    for (uint pin : {kEncA[w], kEncA[w] + 1}) {
      gpio_init(pin);
      gpio_set_dir(pin, GPIO_IN);
      gpio_disable_pulls(pin);                                       // 10k / 15k dividers on the board
    }
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, 0, quad4::kWrap);
    sm_config_set_in_pins(&c, kEncA[w]);
    sm_config_set_in_shift(&c, false, false, 32);                    // shift left, no autopush
    sm_config_set_out_shift(&c, true, false, 32);                    // shift right, no autopull
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(p, sm, quad4::kStart, &c);
    pio_sm_set_enabled(p, sm, true);
  }
}

void encoders_read() {
  for (int w = 0; w < drive::kWheels6; ++w) {
    PIO p = pio_of(w);
    const uint sm = sm_of(w);
    while (!pio_sm_is_rx_fifo_empty(p, sm)) g_counts[w] = (int32_t)pio_sm_get(p, sm);
  }
}

// ---------------------------------------------------------------- motor PWM (sign-magnitude into the MDD3A)
uint16_t g_wrap = 0;

void pwm_init_all() {
  g_wrap = (uint16_t)(clock_get_hz(clk_sys) / kPwmHz - 1);
  for (int w = 0; w < drive::kWheels6; ++w) {
    for (uint pin : {kPwmA[w], kPwmA[w] + 1}) gpio_set_function(pin, GPIO_FUNC_PWM);
    const uint slice = pwm_gpio_to_slice_num(kPwmA[w]);
    pwm_set_wrap(slice, g_wrap);
    pwm_set_both_levels(slice, 0, 0);                                 // both low: braked
    pwm_set_enabled(slice, true);
  }
}

void pwm_write(int w, float duty) {
  if (kRightSide[w]) duty = -duty;
  if (duty > 1.0f) duty = 1.0f;
  if (duty < -1.0f) duty = -1.0f;
  const uint16_t lvl = (uint16_t)(fabsf(duty) * g_wrap);
  const uint slice = pwm_gpio_to_slice_num(kPwmA[w]);
  // kPwmA is an even GPIO, so it is channel A of its slice
  pwm_set_both_levels(slice, duty > 0 ? lvl : 0, duty < 0 ? lvl : 0);
}

// ---------------------------------------------------------------- I2C parts
bool i2c_wr(uint8_t addr, const uint8_t* d, size_t n) {
  return i2c_write_timeout_us(kI2c, addr, d, n, false, kI2cTimeoutUs) == (int)n;
}
bool i2c_rd_reg(uint8_t addr, uint8_t reg, uint8_t* d, size_t n) {
  if (i2c_write_timeout_us(kI2c, addr, &reg, 1, true, kI2cTimeoutUs) != 1) return false;
  return i2c_read_timeout_us(kI2c, addr, d, n, false, kI2cTimeoutUs) == (int)n;
}

bool pca_init() {
  const uint8_t sleep[] = {0x00, 0x10};                               // MODE1: sleep, all-call off
  const uint8_t pre[] = {0xFE, 121};                                 // 25 MHz / (4096 x 50 Hz) - 1
  const uint8_t wake[] = {0x00, 0x20};                                // auto-increment, awake, all-call off
  bool ok = i2c_wr(kPca, sleep, 2);
  ok = i2c_wr(kPca, pre, 2) && ok;
  ok = i2c_wr(kPca, wake, 2) && ok;
  sleep_ms(1);
  return ok;
}

// Channels 0-3 servo pulses (us, 0 = off); 4-5 the left knee's MDD3A M1A / M1B and 6-7 the right knee's M2A / M2B
// (full on or full off); 8 the heartbeat LED. Returns false if the write failed (CP-V8a: a fault, H15).
bool pca_write(const uint16_t* servo_us, const int8_t* knee_dir, bool led) {
  uint8_t b[1 + kPcaChannels * 4];
  b[0] = 0x06;                                                        // LED0_ON_L, auto-increment
  for (int ch = 0; ch < kPcaChannels; ++ch) {
    uint16_t on = 0, off = 0;
    if (ch < 4) {
      int link_s = 0;                                                 // which link servo this channel carries
      for (int k = 0; k < drive::kServos; ++k)
        if (kServoChannel[k] == ch) link_s = k;
      if (servo_us[link_s] == 0) off = 0x1000;                        // full off
      else off = (uint16_t)(servo_us[link_s] * 4096u / 20000u);
    } else {
      bool high = ch == kHeartbeatChannel && led;
      for (int k = 0; k < drive::kKnees; ++k)
        high |= (ch == kKneeChannel[k] && knee_dir[k] > 0) || (ch == kKneeChannel[k] + 1 && knee_dir[k] < 0);
      if (high) on = 0x1000;
      else off = 0x1000;
    }
    b[1 + ch * 4] = on & 0xFF;
    b[2 + ch * 4] = on >> 8;
    b[3 + ch * 4] = off & 0xFF;
    b[4 + ch * 4] = off >> 8;
  }
  return i2c_wr(kPca, b, sizeof b);
}

// Knee pot: four ADC samples averaged (the board's 10k / 100 nF already filters at 1 ms). ADC input = GPIO - 26.
uint16_t pot_read(int k) {
  adc_select_input(kKneePot[k] - 26);
  uint32_t sum = 0;
  for (int i = 0; i < 4; ++i) sum += adc_read();
  return (uint16_t)(sum / 4);
}

void ina_read(float* v, float* a) {
  uint8_t d[2];
  if (i2c_rd_reg(kIna, 0x02, d, 2)) *v = ((uint16_t)(d[0] << 8 | d[1]) >> 3) * 0.004f;
  if (i2c_rd_reg(kIna, 0x01, d, 2)) *a = (int16_t)(d[0] << 8 | d[1]) * 10e-6f / kShuntOhm;
}

bool as5600_read(int ch, uint16_t* raw) {
  const uint8_t sel = (uint8_t)(1u << ch);
  if (!i2c_wr(kMux, &sel, 1)) return false;
  uint8_t d[2];
  if (!i2c_rd_reg(kAs5600, 0x0C, d, 2)) return false;                // RAW ANGLE, 12 bits
  *raw = (uint16_t)((d[0] & 0x0F) << 8 | d[1]);
  return true;
}

// ---------------------------------------------------------------- link
link::Parser g_parser;
drive::Board g_board;

void link_poll(uint32_t now_ms) {
  uint8_t b;
  while (ring_pop(&b)) {
    if (!g_parser.feed(b)) continue;
    if (g_parser.type() == link::Type::kDrive) {
      link::Drive d;
      link::unpack(g_parser.payload(), &d);
      g_board.drive(d, now_ms);
    } else if (g_parser.type() == link::Type::kConfig) {
      link::Config c;
      link::unpack(g_parser.payload(), &c);
      g_board.config(c);
    }
  }
}

void link_send(const link::Status& s) {
  uint8_t f[link::kMaxPayload + 6];
  const int n = link::frame(link::Type::kStatus, s, f);
  uart_write_blocking(kUart, f, (size_t)n);
}

}  // namespace

int main() {
  // outputs first: the PWM lines are pulled down on the board, so the MDD3A inputs stay low (braked) until here
  pwm_init_all();
  adc_init();
  for (uint pin : kKneePot) adc_gpio_init(pin);                       // analogue: digital input and pulls off

  uart_init(kUart, link::kBaud);
  gpio_set_function(kUartTx, GPIO_FUNC_UART);
  gpio_set_function(kUartRx, GPIO_FUNC_UART);
  uart_set_fifo_enabled(kUart, true);
  irq_set_exclusive_handler(UART0_IRQ, on_uart_rx);
  irq_set_enabled(UART0_IRQ, true);
  uart_set_irq_enables(kUart, true, false);

  i2c_init(kI2c, 400 * 1000);
  gpio_set_function(kSda, GPIO_FUNC_I2C);
  gpio_set_function(kScl, GPIO_FUNC_I2C);                             // pull-ups on the board
  bool pca_ok = pca_init();
  encoders_init();

  g_board.config(link::Config());
  // CP-V8a (H5): a restart by the hardware watchdog is reported; then the watchdog is armed (paused under a debugger)
  if (watchdog_enable_caused_reboot()) g_board.watchdog_restart();
  watchdog_enable(kHwWatchdogMs, true);
  uint64_t next = time_us_64();
  uint32_t tick = 0;
  float pack_v = 0.0f, pack_a = 0.0f;
  while (true) {
    const uint32_t now_ms = (uint32_t)(time_us_64() / 1000);
    link_poll(now_ms);
    if (time_us_64() < next) continue;
    next += 10000;                                                    // 100 Hz

    watchdog_update();                                                // the scan is alive
    drive::Inputs in;
    in.outputs_ok = pca_ok;                                           // the last PCA9685 write (CP-V8a, H15)
    encoders_read();
    for (int w = 0; w < drive::kWheels6; ++w) in.counts[w] = kRightSide[w] ? -g_counts[w] : g_counts[w];
    for (int a = 0; a < drive::kAngles; ++a) in.angle_ok[a] = as5600_read(a, &in.angle_raw[a]);
    ina_read(&pack_v, &pack_a);
    in.pack_v = pack_v;
    in.pack_a = pack_a;
    for (int k = 0; k < drive::kKnees; ++k) in.knee_raw[k] = pot_read(k);

    const drive::Outputs o = g_board.step(in, now_ms, 1.0f / drive::kLoopHz);
    for (int w = 0; w < drive::kWheels6; ++w) pwm_write(w, o.duty[w]);
    const link::Status s = g_board.status();
    // heartbeat on the PCA9685 (D-041): 1 Hz when all is well, 5 Hz with any fault; it stops if the I2C bus hangs
    ++tick;
    pca_ok = pca_write(o.servo_us, o.knee_dir, (tick / (s.faults ? 10 : 50)) & 1);
    link_send(s);
  }
}

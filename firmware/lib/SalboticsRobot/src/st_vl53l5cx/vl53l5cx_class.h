// The class around ST's functions (vl53l5cx_api.cpp), without Arduino and with only what the robot needs. Written for this project
// (CP-N7); the functions' own names and meaning are ST's.
#pragma once
#include "platform.h"
#include "vl53l5cx_api.h"

class VL53L5CX {
 public:
  // Ready to start another sensor through this port.
  void use(VL53L5CX_Port* port) {
    memset((void*)&dev_, 0, sizeof dev_);
    dev_.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    dev_.platform.port = port;
  }
  uint32_t frame_bytes() const { return dev_.data_read_size; }   // after vl53l5cx_start_ranging()

  uint8_t vl53l5cx_is_alive(uint8_t* p_is_alive);
  uint8_t vl53l5cx_init();
  uint8_t vl53l5cx_set_i2c_address(uint16_t i2c_address);
  uint8_t vl53l5cx_get_power_mode(uint8_t* p_power_mode);
  uint8_t vl53l5cx_set_power_mode(uint8_t power_mode);
  uint8_t vl53l5cx_start_ranging();
  uint8_t vl53l5cx_stop_ranging();
  uint8_t vl53l5cx_check_data_ready(uint8_t* p_isReady);
  uint8_t vl53l5cx_get_ranging_data(VL53L5CX_ResultsData* p_results);
  uint8_t vl53l5cx_get_resolution(uint8_t* p_resolution);
  uint8_t vl53l5cx_set_resolution(uint8_t resolution);
  uint8_t vl53l5cx_get_ranging_frequency_hz(uint8_t* p_frequency_hz);
  uint8_t vl53l5cx_set_ranging_frequency_hz(uint8_t frequency_hz);
  uint8_t vl53l5cx_get_integration_time_ms(uint32_t* p_time_ms);
  uint8_t vl53l5cx_set_integration_time_ms(uint32_t integration_time_ms);
  uint8_t vl53l5cx_get_sharpener_percent(uint8_t* p_sharpener_percent);
  uint8_t vl53l5cx_set_sharpener_percent(uint8_t sharpener_percent);
  uint8_t vl53l5cx_get_target_order(uint8_t* p_target_order);
  uint8_t vl53l5cx_set_target_order(uint8_t target_order);
  uint8_t vl53l5cx_get_ranging_mode(uint8_t* p_ranging_mode);
  uint8_t vl53l5cx_set_ranging_mode(uint8_t ranging_mode);
  uint8_t vl53l5cx_dci_read_data(uint8_t* data, uint32_t index, uint16_t data_size);
  uint8_t vl53l5cx_dci_write_data(uint8_t* data, uint32_t index, uint16_t data_size);
  uint8_t vl53l5cx_dci_replace_data(uint8_t* data, uint32_t index, uint16_t data_size, uint8_t* new_data, uint16_t new_data_size,
                                    uint16_t new_data_pos);

 private:
  uint8_t _vl53l5cx_poll_for_answer(uint8_t size, uint8_t pos, uint16_t address, uint8_t mask, uint8_t expected_value);
  uint8_t _vl53l5cx_send_offset_data(uint8_t resolution);
  uint8_t _vl53l5cx_send_xtalk_data(uint8_t resolution);

  uint8_t RdMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* data, uint32_t n) {
    if (!p->dead && p->port->read(reg, data, n)) return 0;
    memset(data, 0, n);                         // never old data as if it were new
    return 1;
  }
  uint8_t WrMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* data, uint32_t n) {
    return !p->dead && p->port->write(reg, data, n) ? 0 : 1;
  }
  uint8_t RdByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t* v) { return RdMulti(p, reg, v, 1); }
  uint8_t WrByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t v) { return WrMulti(p, reg, &v, 1); }
  uint8_t WaitMs(VL53L5CX_Platform* p, uint32_t ms) {
    if (!p->dead) p->port->wait_ms(ms);
    return 0;
  }
  void SwapBuffer(uint8_t* b, uint16_t n) {     // the sensor sends 32-bit words, high byte first
    for (uint32_t i = 0; i + 3 < n; i += 4) {
      const uint8_t b0 = b[i], b1 = b[i + 1];
      b[i] = b[i + 3], b[i + 1] = b[i + 2], b[i + 2] = b1, b[i + 3] = b0;
    }
  }

  VL53L5CX_Configuration dev_;
  VL53L5CX_Configuration* p_dev = &dev_;
};

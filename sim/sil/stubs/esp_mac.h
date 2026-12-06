// SIL stub (CP-V11a)
#pragma once
#include "Arduino.h"
inline esp_err_t esp_efuse_mac_get_default(uint8_t* mac) {
  const uint8_t m[6] = {0x02, 0x51, 0x4C, 0x00, 0x00, 0x06};   // a fixed, locally administered address
  memcpy(mac, m, 6);
  return ESP_OK;
}

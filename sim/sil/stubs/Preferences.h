// SIL stub (CP-V11a): Preferences (the ESP32 NVS key store) as an in-memory map, reset with each DLL copy.
#pragma once
#include "Arduino.h"

class Preferences {
 public:
  bool begin(const char* ns, bool read_only = false);
  void end() {}
  bool clear();
  bool remove(const char* key);
  bool isKey(const char* key);
  size_t putBool(const char* k, bool v);
  bool getBool(const char* k, bool d = false);
  size_t putUChar(const char* k, uint8_t v);
  uint8_t getUChar(const char* k, uint8_t d = 0);
  size_t putFloat(const char* k, float v);
  float getFloat(const char* k, float d = NAN);
  size_t putString(const char* k, const char* v);
  size_t putString(const char* k, const String& v) { return putString(k, v.c_str()); }
  String getString(const char* k, const String& d = String());
  size_t putBytes(const char* k, const void* v, size_t n);
  size_t getBytes(const char* k, void* buf, size_t n);
  size_t getBytesLength(const char* k);
};

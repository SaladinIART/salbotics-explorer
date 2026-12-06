// SIL stub (CP-V11a, D-040): the slice of the Arduino-ESP32 core that SalboticsRobot.cpp uses, on the PC.
// Time is the simulator's (sil_set_ms); Serial is a console buffer; Serial1 is the link to the simulated drive board.
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string>

#define HIGH 1
#define LOW 0
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05
#define ADC_11db 3
#define SERIAL_8N1 0x800001c

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t v);
int digitalRead(uint8_t pin);
bool ledcAttach(uint8_t pin, uint32_t freq, uint8_t bits);
bool ledcWrite(uint8_t pin, uint32_t duty);
bool sigmaDeltaAttach(uint8_t pin, uint32_t freq);
bool sigmaDeltaWrite(uint8_t pin, uint8_t duty);
void analogSetPinAttenuation(uint8_t pin, int att);
uint32_t analogReadMilliVolts(uint8_t pin);
bool psramFound();
void* ps_malloc(size_t n);

class String {
 public:
  String() {}
  String(const char* s) : s_(s ? s : "") {}
  String(const std::string& s) : s_(s) {}
  const char* c_str() const { return s_.c_str(); }
  size_t length() const { return s_.size(); }
  bool operator==(const char* o) const { return s_ == o; }

 private:
  std::string s_;
};

class HardwareSerial {
 public:
  explicit HardwareSerial(int port) : port_(port) {}
  void begin(unsigned long baud, uint32_t config = SERIAL_8N1, int rx = -1, int tx = -1);
  int available();
  int read();
  size_t write(uint8_t b);
  size_t write(const uint8_t* b, size_t n);
  size_t write(const char* s) { return write((const uint8_t*)s, strlen(s)); }
  size_t print(const char* s) { return write(s); }
  size_t print(const String& s) { return write(s.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v) { return printf("%d", v); }
  size_t print(unsigned v) { return printf("%u", v); }
  size_t print(long v) { return printf("%ld", v); }
  size_t print(unsigned long v) { return printf("%lu", v); }
  size_t print(double v, int digits = 2) { return printf("%.*f", digits, v); }
  size_t println() { return write("\r\n"); }
  template <typename T>
  size_t println(T v) { size_t n = print(v); return n + println(); }
  size_t println(double v, int digits) { size_t n = print(v, digits); return n + println(); }
  size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void flush() {}
  operator bool() const { return true; }

 private:
  int port_;
};

extern HardwareSerial Serial;
extern HardwareSerial Serial1;

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERROR_CHECK(x) ((void)(x))

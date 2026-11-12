// Rover CP-P7: Wi-Fi hotspot + web server for the phone dashboard (ESP-IDF esp_http_server, Apache-2.0).
// The server runs in its own FreeRTOS task. Nothing here touches the robot: received lines and disconnects go into a
// queue that main.cpp's loop() drains, so all robot logic stays in the one scan, like a PLC.
#pragma once
#include <stdint.h>

#include "rover_web.h"

namespace web {

struct Incoming {
  int fd;          // which phone (socket number)
  bool closed;     // the phone disconnected
  char line[64];   // one command line (closed == false)
};

bool begin(const char* ssid, const char* pass, uint8_t channel);   // hotspot + server; false if either failed
void end();
bool running();
bool pop(Incoming* m);                    // non-blocking; true if a message was taken
int clients(int* fds, int max);           // open WebSocket phones
void send_text(int fd, const char* s);    // queued; safe from loop()
void set_log(rover::LogRing* ring);       // the ring loop() fills; served as /log.csv
bool log_paused();                        // true while a phone downloads the log (loop() skips adding rows)

}  // namespace web

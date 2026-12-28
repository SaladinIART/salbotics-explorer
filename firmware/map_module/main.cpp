// Explorer 6 map pack (CP-L9, D-049): the lidar module's program, for a Seeed XIAO ESP32-S3. Built, NOT yet tried on a real board.
//
//   pio run -d firmware -e map_module            (add -t upload with the board on USB)
//   USB console, 115200: wifi <the robot's hotspot> <its password>      saved in the board, never shown again
//
// Wiring (product/rover/e6_map_module_cables.csv): lidar Tx -> D7. The lidar's PWM pin goes to GND. No wire to the robot but power.
// All decisions are in map_module.h, tested by firmware/test/test_map_module.
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_random.h>

#include "map_module.h"

using namespace rover::mapmodule;

namespace {
Parser g_parser;
Packer g_packer(esp_random());
Listener g_listener;
RadioGate g_gate;
WiFiUDP g_udp;
Preferences g_prefs;
char g_name[33] = "", g_pass[33] = "", g_line[96] = "";
int g_len = 0;
bool g_radio = false, g_udp_on = false;
int g_ahead = 0;
uint32_t g_sent_at = 0, g_said_at = 0, g_good_said = 0, g_sent = 0, g_failed = 0;

void send(uint32_t now) {
  const int n = g_packer.close(now, g_parser.bad());
  g_sent_at = now;
  const bool ok = g_udp.beginPacket(IPAddress(g_listener.ip()), g_listener.port()) && g_udp.write(g_packer.data(), n) == (size_t)n && g_udp.endPacket();
  ok ? ++g_sent : ++g_failed;                    // a lost packet is lost: the laptop copes, and old readings are worth nothing
}

void join() {
  g_radio = true;
  if (!g_name[0]) return;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                          // else packets wait for the hotspot's next beacon
  WiFi.setAutoReconnect(true);
  WiFi.begin(g_name, g_pass);
}

void console() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c != '\n' && c != '\r') {
      if (g_len < (int)sizeof g_line - 1) g_line[g_len++] = c;
      continue;
    }
    g_line[g_len] = 0;
    if (g_len && parse_wifi(g_line, g_name, g_pass)) {
      g_prefs.putString("name", g_name);
      g_prefs.putString("pass", g_pass);
      Serial.printf("Saved: hotspot %s. Joining.\n", g_name);
      WiFi.disconnect();
      if (g_radio) join();
    } else if (g_len) {
      Serial.println("Only this command: wifi <hotspot name> <password of 8 to 32 characters>");
    }
    memset(g_line, 0, sizeof g_line);            // it may hold a password
    g_len = 0;
  }
}

void say(uint32_t now) {
  if (now - g_said_at < 5000) return;
  const float s = (now - g_said_at) / 1000.0f;
  Serial.printf("lidar %.0f frames/s, %lu bad, ahead %d mm | Wi-Fi %s | laptop %s | sent %lu, failed %lu\n", (g_parser.good() - g_good_said) / s,
                (unsigned long)g_parser.bad(), g_ahead, !g_name[0] ? "not set: type wifi <name> <password>" : g_udp_on ? "joined" : g_radio ? "joining" : "waits for the lidar",
                g_listener.active(now) ? "listens" : "none", (unsigned long)g_sent, (unsigned long)g_failed);
  g_good_said = g_parser.good();
  g_said_at = now;
}
}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                      // without a laptop on USB the texts are dropped, never waited for
  g_prefs.begin("mapmodule");
  strlcpy(g_name, g_prefs.getString("name", "").c_str(), sizeof g_name);
  strlcpy(g_pass, g_prefs.getString("pass", "").c_str(), sizeof g_pass);
  Serial1.setRxBufferSize(4096);                 // 180 ms of lidar data
  Serial1.begin(230400, SERIAL_8N1, D7, -1);
  Serial1.setRxFIFOFull(32);                     // hand the bytes over after 1.4 ms: the time stamps depend on it
}

void loop() {
  uint32_t now = millis();
  while (Serial1.available()) {
    if (!g_parser.push((uint8_t)Serial1.read())) continue;
    now = millis();
    g_gate.frame(g_parser.frame().speed, now);
    const int ahead = ahead_mm(g_parser.frame());
    if (ahead >= 0) g_ahead = ahead;
    g_packer.add(g_parser.frame(), came_in(now, Serial1.available()));
    if (g_packer.due(now)) {
      if (g_udp_on && g_listener.active(now)) send(now);
      else g_packer.clear();                     // nobody listens: old readings are not kept
    }
  }
  if (!g_radio && g_gate.on(now)) join();
  const bool joined = g_radio && WiFi.status() == WL_CONNECTED;
  if (joined != g_udp_on) {
    if (joined) g_udp.begin(kPort);
    else g_udp.stop();
    g_udp_on = joined;
  }
  if (g_udp_on) {
    if (g_udp.parsePacket() > 0) {
      uint8_t t[8];
      const int n = g_udp.read(t, sizeof t);
      g_listener.hear(t, n, (uint32_t)g_udp.remoteIP(), g_udp.remotePort(), now);
    }
    if (g_listener.active(now)) {
      if (g_packer.due(now)) send(now);
      else if (!g_packer.frames() && now - g_sent_at >= kAliveMs) send(now);
    }
  }
  console();
  say(now);
  delay(1);
}

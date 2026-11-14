// Rover CP-P7: hotspot and web server. See web_server.h.
#include "web_server.h"

#include <WiFi.h>
#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <lwip/sockets.h>
#include <stdlib.h>
#include <string.h>

#include "dashboard_html.h"

namespace web {
namespace {

constexpr int kMaxPhones = 4;
httpd_handle_t s_srv = nullptr;
QueueHandle_t s_q = nullptr;
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
int s_fds[kMaxPhones] = {-1, -1, -1, -1};
rover::LogRing* s_log = nullptr;
volatile bool s_log_paused = false;
char s_name[20] = "Salbotics robot";

void add_fd(int fd) {
  portENTER_CRITICAL(&s_mux);
  for (int& f : s_fds)
    if (f == fd) {
      portEXIT_CRITICAL(&s_mux);
      return;
    }
  for (int& f : s_fds)
    if (f < 0) {
      f = fd;
      break;
    }
  portEXIT_CRITICAL(&s_mux);
}

bool remove_fd(int fd) {
  bool was = false;
  portENTER_CRITICAL(&s_mux);
  for (int& f : s_fds)
    if (f == fd) {
      f = -1;
      was = true;
    }
  portEXIT_CRITICAL(&s_mux);
  return was;
}

void post(int fd, bool closed, const char* line, size_t n) {
  Incoming m = {};
  m.fd = fd;
  m.closed = closed;
  if (n >= sizeof m.line) n = sizeof m.line - 1;
  if (line) memcpy(m.line, line, n);
  m.line[n] = '\0';
  if (s_q) xQueueSend(s_q, &m, 0);   // a full queue drops the line; the phone resends drive lines anyway
}

esp_err_t page_get(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/html");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, kDashboardHtml, HTTPD_RESP_USE_STRLEN);
}

esp_err_t name_get(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/plain");
  return httpd_resp_send(r, s_name, HTTPD_RESP_USE_STRLEN);
}

esp_err_t log_get(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/csv");
  httpd_resp_set_hdr(r, "Content-Disposition", "attachment; filename=\"robot_log.csv\"");
  s_log_paused = true;   // loop() stops adding rows, so the ring holds still while it is sent
  esp_err_t e = httpd_resp_send_chunk(r, rover::csv_header(), HTTPD_RESP_USE_STRLEN);
  static char chunk[1400];
  int used = 0;
  const uint32_t n = s_log ? s_log->size() : 0;
  for (uint32_t i = 0; i < n && e == ESP_OK; ++i) {
    char line[224];                                  // CP-F1: 19 columns; the widest row is about 150 characters
    const int k = rover::csv_row(s_log->at(i), line, sizeof line);
    if (k <= 0 || k >= (int)sizeof line) continue;   // never copy past a cut-off row
    if (used + k >= (int)sizeof chunk) {
      e = httpd_resp_send_chunk(r, chunk, used);
      used = 0;
    }
    memcpy(chunk + used, line, k);
    used += k;
  }
  if (e == ESP_OK && used) e = httpd_resp_send_chunk(r, chunk, used);
  if (e == ESP_OK) e = httpd_resp_send_chunk(r, nullptr, 0);
  s_log_paused = false;
  return e;
}

esp_err_t ws_handler(httpd_req_t* r) {
  const int fd = httpd_req_to_sockfd(r);
  if (r->method == HTTP_GET) {   // the handshake: a new phone
    add_fd(fd);
    return ESP_OK;
  }
  httpd_ws_frame_t f = {};
  f.type = HTTPD_WS_TYPE_TEXT;
  esp_err_t e = httpd_ws_recv_frame(r, &f, 0);   // length only
  if (e != ESP_OK) return e;
  if (f.len > 127) return ESP_FAIL;               // not ours: close the connection
  uint8_t buf[128];
  f.payload = buf;
  if (f.len) {
    e = httpd_ws_recv_frame(r, &f, f.len);
    if (e != ESP_OK) return e;
  }
  if (f.type == HTTPD_WS_TYPE_TEXT) post(fd, false, (const char*)buf, f.len);
  return ESP_OK;
}

void on_close(httpd_handle_t, int fd) {   // with a close_fn set, the app closes the socket itself
  if (remove_fd(fd)) post(fd, true, nullptr, 0);
  close(fd);
}

struct Out {
  int fd;
  size_t n;
  char s[1];   // allocated longer
};

void send_work(void* arg) {
  Out* o = (Out*)arg;
  if (s_srv && httpd_ws_get_fd_info(s_srv, o->fd) == HTTPD_WS_CLIENT_WEBSOCKET) {
    httpd_ws_frame_t f = {};
    f.type = HTTPD_WS_TYPE_TEXT;
    f.payload = (uint8_t*)o->s;
    f.len = o->n;
    httpd_ws_send_frame_async(s_srv, o->fd, &f);
  }
  free(o);
}

}  // namespace

bool begin(const char* ssid, const char* pass, uint8_t channel) {
  if (s_srv) return true;
  strncpy(s_name, ssid, sizeof s_name - 1);
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(ssid, pass, channel, 0, kMaxPhones)) return false;
  if (!s_q) s_q = xQueueCreate(32, sizeof(Incoming));
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.max_open_sockets = kMaxPhones + 2;   // phones + a page or log request
  cfg.lru_purge_enable = true;
  cfg.stack_size = 6144;
  cfg.close_fn = on_close;
  if (httpd_start(&s_srv, &cfg) != ESP_OK) {
    s_srv = nullptr;
    return false;
  }
  httpd_uri_t page = {};
  page.uri = "/";
  page.method = HTTP_GET;
  page.handler = page_get;
  httpd_register_uri_handler(s_srv, &page);
  httpd_uri_t name = {};
  name.uri = "/name";
  name.method = HTTP_GET;
  name.handler = name_get;
  httpd_register_uri_handler(s_srv, &name);
  httpd_uri_t log = {};
  log.uri = "/log.csv";
  log.method = HTTP_GET;
  log.handler = log_get;
  httpd_register_uri_handler(s_srv, &log);
  httpd_uri_t ws = {};
  ws.uri = "/ws";
  ws.method = HTTP_GET;
  ws.handler = ws_handler;
  ws.is_websocket = true;
  httpd_register_uri_handler(s_srv, &ws);
  return true;
}

void end() {
  if (s_srv) httpd_stop(s_srv);
  s_srv = nullptr;
  portENTER_CRITICAL(&s_mux);
  for (int& f : s_fds) f = -1;
  portEXIT_CRITICAL(&s_mux);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
}

bool running() { return s_srv != nullptr; }

bool pop(Incoming* m) { return s_q && xQueueReceive(s_q, m, 0) == pdTRUE; }

int clients(int* fds, int max) {
  int n = 0;
  portENTER_CRITICAL(&s_mux);
  for (int f : s_fds)
    if (f >= 0 && n < max) fds[n++] = f;
  portEXIT_CRITICAL(&s_mux);
  return n;
}

void send_text(int fd, const char* s) {
  if (!s_srv) return;
  const size_t n = strlen(s);
  Out* o = (Out*)malloc(sizeof(Out) + n);
  if (!o) return;
  o->fd = fd;
  o->n = n;
  memcpy(o->s, s, n + 1);
  if (httpd_queue_work(s_srv, send_work, o) != ESP_OK) free(o);
}

void set_log(rover::LogRing* ring) { s_log = ring; }
bool log_paused() { return s_log_paused; }

}  // namespace web

// SIL stub (CP-V11a): the ESP32 pulse counters (the kit's four encoders). The six-wheel robot counts on the drive
// board, so these only have to build and read 0.
#pragma once
#include "../Arduino.h"
typedef struct pcnt_unit_t* pcnt_unit_handle_t;
typedef struct pcnt_chan_t* pcnt_channel_handle_t;
typedef struct { int low_limit, high_limit; int intr_priority; struct { uint32_t accum_count : 1; } flags; } pcnt_unit_config_t;
typedef struct { uint32_t max_glitch_ns; } pcnt_glitch_filter_config_t;
typedef struct { int edge_gpio_num, level_gpio_num; struct { uint32_t invert_edge_input : 1, invert_level_input : 1; } flags; } pcnt_chan_config_t;
typedef struct { int watch_point_value; int zero_cross_mode; } pcnt_watch_event_data_t;
typedef bool (*pcnt_watch_cb_t)(pcnt_unit_handle_t, const pcnt_watch_event_data_t*, void*);
typedef struct { pcnt_watch_cb_t on_reach; } pcnt_event_callbacks_t;
enum { PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE };
enum { PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_HOLD };
inline esp_err_t pcnt_new_unit(const pcnt_unit_config_t*, pcnt_unit_handle_t* u) { *u = nullptr; return ESP_OK; }
inline esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t, const pcnt_glitch_filter_config_t*) { return ESP_OK; }
inline esp_err_t pcnt_new_channel(pcnt_unit_handle_t, const pcnt_chan_config_t*, pcnt_channel_handle_t* c) { *c = nullptr; return ESP_OK; }
inline esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t, int, int) { return ESP_OK; }
inline esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t, int, int) { return ESP_OK; }
inline esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t, int) { return ESP_OK; }
inline esp_err_t pcnt_unit_register_event_callbacks(pcnt_unit_handle_t, const pcnt_event_callbacks_t*, void*) { return ESP_OK; }
inline esp_err_t pcnt_unit_enable(pcnt_unit_handle_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_start(pcnt_unit_handle_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t, int* v) { *v = 0; return ESP_OK; }

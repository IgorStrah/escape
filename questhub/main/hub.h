// QuestHub — общий хаб квестов (ESP32-S3 N16R8, ESP-IDF, брокер Mosquitto).
// Снаружи ведёт себя как Arduino-хаб chronomant/TestHub: те же топики
// quest/<type>/<name>/<sub>, тот же формат кнопок, тот же /api/state и веб-страница.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define HUB_MAX_DEVICES        128   // таблица в PSRAM
#define HUB_MAX_BUTTONS        8
#define HUB_MAX_TABS           8
#define HUB_ONLINE_TIMEOUT_MS  10000
#define HUB_INTERNAL_CLIENT_ID "questhub-internal"

typedef struct {
    char label[24];
    char topic[64];
    char payload[32];
} hub_button_t;

typedef struct {
    bool         used;
    char         type[16];
    char         name[16];
    char         key[32];
    bool         has_state;
    bool         on;
    char         info[64];
    char         listen[64];        // ws://... — звук устройства для кнопки "Слушать"
    int          rssi;
    int          rssi_min;
    int          rssi_max;          // -127 = ещё не было
    int64_t      last_seen_ms;
    uint8_t      button_count;
    hub_button_t buttons[HUB_MAX_BUTTONS];
    int8_t       tab_index;         // -1 = Ungrouped
} hub_device_t;

typedef struct {
    bool used;
    char label[32];
    char power_key[32];
} hub_tab_t;

// --- devices.c ---
extern hub_device_t *g_devices;
extern hub_tab_t     g_tabs[HUB_MAX_TABS];
int64_t       hub_ms(void);
void          hub_lock(void);
void          hub_unlock(void);
esp_err_t     devices_init(void);
void          devices_on_message(const char *topic, const char *payload);
hub_device_t *devices_find(const char *key);   // вызывать под hub_lock()
bool          device_online(const hub_device_t *d);

// --- settings.c ---
void settings_load(void);
void settings_save(void);                       // вызывать под hub_lock()
void settings_load_device_tab(hub_device_t *d);

// --- broker.c ---
esp_err_t broker_start(void);
void      hub_publish(const char *topic, const char *payload);

// --- web.c ---
esp_err_t web_start(void);

// --- cycle (main.c) ---
extern uint32_t g_cycle_number;
uint32_t        cycle_remaining_s(void);

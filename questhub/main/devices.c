// Таблица устройств (в PSRAM) и разбор входящих сообщений quest/<type>/<name>/<sub>.
// Логика повторяет Arduino-хаб chronomant/TestHub.
#include <string.h>
#include <stdlib.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "hub.h"

static const char *TAG = "devices";

hub_device_t *g_devices = NULL;
hub_tab_t     g_tabs[HUB_MAX_TABS];

static SemaphoreHandle_t s_lock;

int64_t hub_ms(void) { return esp_timer_get_time() / 1000; }
void hub_lock(void)   { xSemaphoreTakeRecursive(s_lock, portMAX_DELAY); }
void hub_unlock(void) { xSemaphoreGiveRecursive(s_lock); }

esp_err_t devices_init(void)
{
    s_lock = xSemaphoreCreateRecursiveMutex();
    size_t sz = sizeof(hub_device_t) * HUB_MAX_DEVICES;
    g_devices = heap_caps_calloc(HUB_MAX_DEVICES, sizeof(hub_device_t), MALLOC_CAP_SPIRAM);
    if (!g_devices) {
        ESP_LOGE(TAG, "нет PSRAM под таблицу (%u байт)", (unsigned)sz);
        return ESP_ERR_NO_MEM;
    }
    for (int i = 0; i < HUB_MAX_DEVICES; i++) {
        g_devices[i].rssi_max  = -127;
        g_devices[i].tab_index = -1;
    }
    ESP_LOGI(TAG, "таблица %d устройств: %u байт в PSRAM", HUB_MAX_DEVICES, (unsigned)sz);
    return ESP_OK;
}

static void copy_str(char *dst, size_t n, const char *src)
{
    strncpy(dst, src, n - 1);
    dst[n - 1] = '\0';
}

hub_device_t *devices_find(const char *key)
{
    for (int i = 0; i < HUB_MAX_DEVICES; i++)
        if (g_devices[i].used && strcmp(g_devices[i].key, key) == 0) return &g_devices[i];
    return NULL;
}

static hub_device_t *find_or_create(const char *type, const char *name)
{
    char key[32];
    snprintf(key, sizeof(key), "%s/%s", type, name);
    hub_device_t *d = devices_find(key);
    if (d) return d;
    for (int i = 0; i < HUB_MAX_DEVICES; i++) {
        d = &g_devices[i];
        if (d->used) continue;
        memset(d, 0, sizeof(*d));
        d->used = true;
        copy_str(d->type, sizeof(d->type), type);
        copy_str(d->name, sizeof(d->name), name);
        copy_str(d->key,  sizeof(d->key),  key);
        d->rssi_max     = -127;
        d->tab_index    = -1;
        d->last_seen_ms = hub_ms();
        settings_load_device_tab(d);
        return d;
    }
    return NULL;
}

bool device_online(const hub_device_t *d)
{
    return d->used && (hub_ms() - d->last_seen_ms) < HUB_ONLINE_TIMEOUT_MS;
}

// "метка:топик:payload|метка:топик:payload|..." (ровно как в TestHub — 3 части)
static void parse_buttons(hub_device_t *d, const char *config)
{
    d->button_count = 0;
    char buf[512];
    copy_str(buf, sizeof(buf), config);
    char *sp1 = NULL;
    for (char *b = strtok_r(buf, "|", &sp1); b && d->button_count < HUB_MAX_BUTTONS; b = strtok_r(NULL, "|", &sp1)) {
        char *sp2 = NULL;
        char *label   = strtok_r(b, ":", &sp2);
        char *topic   = strtok_r(NULL, ":", &sp2);
        char *payload = strtok_r(NULL, ":", &sp2);
        if (!label || !topic || !payload) continue;
        hub_button_t *btn = &d->buttons[d->button_count++];
        copy_str(btn->label,   sizeof(btn->label),   label);
        copy_str(btn->topic,   sizeof(btn->topic),   topic);
        copy_str(btn->payload, sizeof(btn->payload), payload);
    }
}

void devices_on_message(const char *topic, const char *payload)
{
    char buf[96];
    copy_str(buf, sizeof(buf), topic);
    char *sp = NULL;
    char *p0 = strtok_r(buf, "/", &sp);
    char *p1 = strtok_r(NULL, "/", &sp);
    char *p2 = strtok_r(NULL, "/", &sp);
    char *p3 = strtok_r(NULL, "/", &sp);
    if (!p0 || !p1 || !p2 || !p3 || strcmp(p0, "quest") != 0) return;

    hub_lock();
    hub_device_t *d = find_or_create(p1, p2);
    if (!d) {
        hub_unlock();
        ESP_LOGW(TAG, "таблица устройств заполнена, %s/%s не добавлен", p1, p2);
        return;
    }
    // cmd/mode — команды ДЛЯ устройства от других, а не признак, что оно живо
    if (strcmp(p3, "cmd") != 0 && strcmp(p3, "mode") != 0) d->last_seen_ms = hub_ms();

    if (strcmp(p3, "state") == 0) {
        d->has_state = true;
        d->on = strcasecmp(payload, "ON") == 0 || strcasecmp(payload, "OPEN") == 0 ||
                strcmp(payload, "1") == 0  || strcasecmp(payload, "TRUE") == 0;
    } else if (strcmp(p3, "info") == 0) {
        copy_str(d->info, sizeof(d->info), payload);
    } else if (strcmp(p3, "listen") == 0) {
        copy_str(d->listen, sizeof(d->listen), payload);
    } else if (strcmp(p3, "buttons") == 0) {
        parse_buttons(d, payload);
        ESP_LOGI(TAG, "%s: кнопок %d", d->key, d->button_count);
    } else if (strcmp(p3, "rssi") == 0) {
        int v = atoi(payload);
        if (v != 0) {
            d->rssi = v;
            if (d->rssi_min == 0 || v < d->rssi_min) d->rssi_min = v;
            if (v > d->rssi_max) d->rssi_max = v;
        }
    }
    hub_unlock();
}

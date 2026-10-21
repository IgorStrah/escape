// Веб-интерфейс: та же страница и тот же API, что у Arduino-хаба TestHub.
//   GET  /             — страница (main/index.html, встроена в прошивку)
//   GET  /api/state    — JSON: вкладки, устройства, цикл (+ поля памяти для контроля нагрузки)
//   POST /api/button?key=..&index=..
//   POST /api/settings — {"tabs":[{label,powerKey}],"deviceTabs":{key:idx}}
//   POST /api/forget   — убрать из таблицы все устройства не в сети ("мёртвые души")
//   POST /ota?pw=...   — прошивка по воздуху (тело = .bin)
#include <string.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_log.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hub.h"

static const char *TAG = "web";
#define OTA_PASSWORD "quest2025"

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

// ---------- JSON-буфер в PSRAM ----------
typedef struct { char *buf; size_t len, cap; } sb_t;

static void sb_add(sb_t *s, const char *str)
{
    size_t n = strlen(str);
    if (s->len + n + 1 > s->cap) return;          // не влезло — обрежется, но не упадёт
    memcpy(s->buf + s->len, str, n);
    s->len += n;
    s->buf[s->len] = '\0';
}
static void sb_addf(sb_t *s, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void sb_addf(sb_t *s, const char *fmt, ...)
{
    char tmp[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    sb_add(s, tmp);
}
static void sb_str(sb_t *s, const char *v)          // JSON-строка с экранированием
{
    sb_add(s, "\"");
    for (const char *p = v; *p; p++) {
        char c[8];
        if (*p == '"' || *p == '\\') { c[0] = '\\'; c[1] = *p; c[2] = 0; }
        else if ((unsigned char)*p < 0x20) snprintf(c, sizeof(c), "\\u%04x", *p);
        else { c[0] = *p; c[1] = 0; }
        sb_add(s, c);
    }
    sb_add(s, "\"");
}

static esp_err_t h_root(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1);
}

static esp_err_t h_state(httpd_req_t *req)
{
    sb_t s = { .cap = 96 * 1024 };
    s.buf = heap_caps_malloc(s.cap, MALLOC_CAP_SPIRAM);
    if (!s.buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
    s.buf[0] = 0;

    sb_addf(&s, "{\"heapFree\":%u,\"heapMin\":%u,\"internalFree\":%u,\"psramFree\":%u,\"maxDevices\":%d",
            (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), HUB_MAX_DEVICES);
    sb_addf(&s, ",\"cycleNumber\":%lu,\"cycleRemaining\":%lu", (unsigned long)g_cycle_number,
            (unsigned long)cycle_remaining_s());

    hub_lock();
    sb_add(&s, ",\"tabs\":[");
    bool first = true;
    for (int t = 0; t < HUB_MAX_TABS; t++) {
        if (!g_tabs[t].used) continue;
        if (!first) sb_add(&s, ",");
        first = false;
        sb_add(&s, "{\"label\":");    sb_str(&s, g_tabs[t].label);
        sb_add(&s, ",\"powerKey\":"); sb_str(&s, g_tabs[t].power_key);
        sb_add(&s, "}");
    }
    sb_add(&s, "],\"devices\":[");
    first = true;
    int online = 0;
    for (int i = 0; i < HUB_MAX_DEVICES; i++) {
        hub_device_t *d = &g_devices[i];
        if (!d->used) continue;
        bool on = device_online(d);
        if (on) online++;
        if (!first) sb_add(&s, ",");
        first = false;
        sb_add(&s, "{\"key\":");  sb_str(&s, d->key);
        sb_add(&s, ",\"type\":"); sb_str(&s, d->type);
        sb_add(&s, ",\"name\":"); sb_str(&s, d->name);
        sb_addf(&s, ",\"online\":%s,\"hasState\":%s,\"on\":%s", on ? "true" : "false",
                d->has_state ? "true" : "false", d->on ? "true" : "false");
        sb_add(&s, ",\"info\":"); sb_str(&s, d->info);
        sb_add(&s, ",\"listen\":"); sb_str(&s, d->listen);
        sb_addf(&s, ",\"rssi\":%d,\"rssiMin\":%d,\"rssiMax\":%d,\"tabIndex\":%d,\"buttons\":[",
                d->rssi, d->rssi_min, d->rssi_max == -127 ? 0 : d->rssi_max, d->tab_index);
        for (int b = 0; b < d->button_count; b++) {
            if (b) sb_add(&s, ",");
            sb_addf(&s, "{\"index\":%d,\"label\":", b);
            sb_str(&s, d->buttons[b].label);
            sb_add(&s, "}");
        }
        sb_add(&s, "]}");
    }
    hub_unlock();
    sb_addf(&s, "],\"devicesOnline\":%d}", online);

    httpd_resp_set_type(req, "application/json");
    esp_err_t r = httpd_resp_send(req, s.buf, s.len);
    free(s.buf);
    return r;
}

static bool query_arg(httpd_req_t *req, const char *name, char *out, size_t n)
{
    char q[256];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    if (httpd_query_key_value(q, name, out, n) != ESP_OK) return false;
    // %2F -> '/', %20 -> ' ' (ключи вида light/room0 приходят закодированными)
    char *w = out;
    for (char *r = out; *r; r++) {
        if (r[0] == '%' && r[1] && r[2]) {
            char hx[3] = { r[1], r[2], 0 };
            *w++ = (char)strtol(hx, NULL, 16);
            r += 2;
        } else *w++ = (*r == '+') ? ' ' : *r;
    }
    *w = 0;
    return true;
}

static esp_err_t h_button(httpd_req_t *req)
{
    char key[40], idx_s[8];
    if (!query_arg(req, "key", key, sizeof(key)) || !query_arg(req, "index", idx_s, sizeof(idx_s)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing args");
    int idx = atoi(idx_s);
    char topic[64], payload[32];
    hub_lock();
    hub_device_t *d = devices_find(key);
    if (!d || idx < 0 || idx >= d->button_count) {
        hub_unlock();
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no such device/button");
    }
    strcpy(topic, d->buttons[idx].topic);
    strcpy(payload, d->buttons[idx].payload);
    ESP_LOGI(TAG, "кнопка %s[%d] '%s' -> %s = %s", key, idx, d->buttons[idx].label, topic, payload);
    hub_unlock();
    hub_publish(topic, payload);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t h_forget(httpd_req_t *req)
{
    int n = 0;
    hub_lock();
    for (int i = 0; i < HUB_MAX_DEVICES; i++) {
        hub_device_t *d = &g_devices[i];
        if (!d->used || device_online(d)) continue;
        ESP_LOGI(TAG, "забыт %s", d->key);
        memset(d, 0, sizeof(*d));
        d->rssi_max  = -127;
        d->tab_index = -1;
        n++;
    }
    hub_unlock();
    char r[48];
    snprintf(r, sizeof(r), "{\"status\":\"ok\",\"removed\":%d}", n);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, r);
}

static esp_err_t h_settings(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > 16 * 1024) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad body");
    char *body = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, body + got, len - got);
        if (r <= 0) { free(body); return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "recv"); }
        got += r;
    }
    body[len] = 0;
    cJSON *root = cJSON_Parse(body);
    free(body);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");

    hub_lock();
    memset(g_tabs, 0, sizeof(g_tabs));
    int tc = 0;
    cJSON *tabs = cJSON_GetObjectItem(root, "tabs"), *t;
    cJSON_ArrayForEach(t, tabs) {
        if (tc >= HUB_MAX_TABS) break;
        cJSON *lbl = cJSON_GetObjectItem(t, "label"), *pk = cJSON_GetObjectItem(t, "powerKey");
        if (!cJSON_IsString(lbl) || !lbl->valuestring[0]) continue;
        g_tabs[tc].used = true;
        strncpy(g_tabs[tc].label, lbl->valuestring, sizeof(g_tabs[tc].label) - 1);
        if (cJSON_IsString(pk)) strncpy(g_tabs[tc].power_key, pk->valuestring, sizeof(g_tabs[tc].power_key) - 1);
        tc++;
    }
    cJSON *dt = cJSON_GetObjectItem(root, "deviceTabs"), *e;
    cJSON_ArrayForEach(e, dt) {
        hub_device_t *d = devices_find(e->string);
        if (d && cJSON_IsNumber(e)) d->tab_index = (int8_t)e->valueint;
    }
    settings_save();
    hub_unlock();
    cJSON_Delete(root);
    ESP_LOGI(TAG, "настройки: вкладок %d", tc);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t h_ota(httpd_req_t *req)
{
    char pw[32];
    if (!query_arg(req, "pw", pw, sizeof(pw)) || strcmp(pw, OTA_PASSWORD) != 0)
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "bad password");
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t h;
    if (!part || esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin");
    ESP_LOGI(TAG, "OTA -> %s, %d байт", part->label, req->content_len);
    char *buf = malloc(4096);
    int left = req->content_len;
    while (left > 0) {
        int r = httpd_req_recv(req, buf, left > 4096 ? 4096 : left);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0 || esp_ota_write(h, buf, r) != ESP_OK) {
            free(buf);
            esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write");
        }
        left -= r;
    }
    free(buf);
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image invalid");
    httpd_resp_sendstr(req, "OK, rebooting\n");
    ESP_LOGI(TAG, "OTA готово, перезагрузка");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

esp_err_t web_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size       = 8192;
    cfg.max_open_sockets = 5;
    cfg.lru_purge_enable = true;
    cfg.max_uri_handlers = 8;
    httpd_handle_t srv;
    esp_err_t err = httpd_start(&srv, &cfg);
    if (err != ESP_OK) return err;
    const httpd_uri_t uris[] = {
        { .uri = "/",             .method = HTTP_GET,  .handler = h_root },
        { .uri = "/api/state",    .method = HTTP_GET,  .handler = h_state },
        { .uri = "/api/button",   .method = HTTP_POST, .handler = h_button },
        { .uri = "/api/settings", .method = HTTP_POST, .handler = h_settings },
        { .uri = "/api/forget",   .method = HTTP_POST, .handler = h_forget },
        { .uri = "/ota",          .method = HTTP_POST, .handler = h_ota },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) httpd_register_uri_handler(srv, &uris[i]);
    ESP_LOGI(TAG, "веб на :80");
    return ESP_OK;
}

// ЗАМИРАНИЕ РУН — хрономаг (chronomage/runes), шаг 1: камера + видео в браузер.
// ESP32-S3 N16R8 с камерой и слотом SD (похоже на Freenove ESP32-S3 WROOM CAM).
//
//   http://<ip>/          — страница с видео
//   http://<ip>:81/stream — MJPEG-поток
//   http://<ip>/capture   — один кадр JPEG
//   POST /ota?pw=chrono   — прошивка по воздуху (тело = .bin), автооткат
//
// Раскладку пинов камеры не угадываем: пробуем по очереди известные
// (ESP32-S3-EYE / Freenove, XIAO ESP32S3 Sense) и берём ту, где камера ответила.
// MQTT: quest/chronomage/runes/{state,info,rssi,frozen,people}, cmd: NEED+ / NEED- / NEED n / STILL x.x
//
// Шаг 2 — распознавание (OpenCV, ядро 1):
//   движение — OpenCV, разница кадров 160x120, % кадра;
//   люди — нейросеть ESP-DL pedestrian_detect по кадру 320x240.
//   "Замерли" (frozen) = движение < still_pct дольше STILL_HOLD_MS
//   И людей в кадре не меньше половины игроков (need): 4→2, 6→3, 8→4 — отсекает грубый чит.
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_http_server.h"
#include "esp_psram.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "mdns.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "vision.h"

static const char *TAG = "runes";

#define WIFI_SSID     "weasgley"
#define WIFI_PASS     "weasgley123"
#define HOSTNAME      "chrono-runes"
#define HUB_HOST      "quest-hub"          // mDNS, без .local
#define HUB_FALLBACK  "192.168.0.136"
#define OTA_PASSWORD  "chrono"
#define TOPIC_BASE    "quest/chronomage/runes/"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5 * 60 * 1000)
static bool s_ota_pending = false;

// ============================================================
//  Раскладки камеры
// ============================================================
typedef struct {
    const char *name;
    int pwdn, reset, xclk, siod, sioc;
    int d7, d6, d5, d4, d3, d2, d1, d0;    // Y9..Y2
    int vsync, href, pclk;
} cam_pins_t;

static const cam_pins_t CAM_LAYOUTS[] = {
    // ESP32-S3-EYE и Freenove ESP32-S3 WROOM CAM (SD на 38/39/40)
    { "S3-EYE/Freenove", -1, -1, 15, 4, 5, 16, 17, 18, 12, 10, 8, 9, 11, 6, 7, 13 },
    // Seeed XIAO ESP32S3 Sense
    { "XIAO-S3-Sense",   -1, -1, 10, 40, 39, 48, 11, 12, 14, 16, 18, 17, 15, 38, 47, 13 },
};

// ============================================================
//  Распознавание
// ============================================================
#define AN_W            320          // кадр для людей (VGA / 2)
#define AN_H            240
#define MO_W            160          // кадр для движения
#define MO_H            120
#define PIXEL_THR       25           // насколько должен измениться пиксель, чтобы считать его "движущимся"
#define PEOPLE_MS       300          // пауза между подсчётами людей
#define STILL_HOLD_MS   1000         // сколько держать неподвижность, чтобы засчитать "замерли"
#define MAX_RECTS       12

static volatile int   s_need       = 6;      // сколько игроков в комнате (хаб)
static volatile float s_still_pct  = 0.5f;   // порог движения, % кадра
static volatile float s_motion     = 0;      // сглаженное движение, %
static volatile int   s_people     = 0;
static volatile bool  s_still      = false;
static volatile bool  s_frozen     = false;
static volatile int   s_hog_ms     = 0;
static volatile int   s_an_ms      = 0;
static vision_rect_t  s_rects[MAX_RECTS];
static volatile int   s_nrects     = 0;

static const char *s_layout = "none";
static char        s_sensor[16] = "none";
static volatile float s_fps = 0;

static esp_err_t camera_try(const cam_pins_t *p)
{
    camera_config_t c = {
        .pin_pwdn = p->pwdn, .pin_reset = p->reset, .pin_xclk = p->xclk,
        .pin_sccb_sda = p->siod, .pin_sccb_scl = p->sioc,
        .pin_d7 = p->d7, .pin_d6 = p->d6, .pin_d5 = p->d5, .pin_d4 = p->d4,
        .pin_d3 = p->d3, .pin_d2 = p->d2, .pin_d1 = p->d1, .pin_d0 = p->d0,
        .pin_vsync = p->vsync, .pin_href = p->href, .pin_pclk = p->pclk,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = esp_psram_get_size() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };
    if (!esp_psram_get_size()) { c.frame_size = FRAMESIZE_QVGA; c.fb_count = 1; }
    return esp_camera_init(&c);
}

static bool camera_start(void)
{
    for (size_t i = 0; i < sizeof(CAM_LAYOUTS) / sizeof(CAM_LAYOUTS[0]); i++) {
        ESP_LOGI(TAG, "камера: пробую раскладку %s", CAM_LAYOUTS[i].name);
        if (camera_try(&CAM_LAYOUTS[i]) == ESP_OK) {
            sensor_t *s = esp_camera_sensor_get();
            camera_sensor_info_t *info = s ? esp_camera_sensor_get_info(&s->id) : NULL;
            snprintf(s_sensor, sizeof(s_sensor), "%s", info ? info->name : "unknown");
            s_layout = CAM_LAYOUTS[i].name;
            ESP_LOGI(TAG, "камера найдена: %s, раскладка %s, PID 0x%x", s_sensor, s_layout, s ? s->id.PID : 0);
            if (s && s->id.PID == OV3660_PID) { s->set_vflip(s, 1); }
            return true;
        }
        esp_camera_deinit();
    }
    ESP_LOGE(TAG, "камера не ответила ни на одной раскладке");
    return false;
}

// jpg2rgb565 из esp32-camera держит ОДИН статический рабочий буфер —
// две задачи одновременно портят друг другу кадр. Распаковка — по очереди.
static SemaphoreHandle_t s_jpeg_lock;

static bool jpeg_decode(const camera_fb_t *fb, uint8_t *out, esp_jpeg_image_scale_t scale)
{
    xSemaphoreTake(s_jpeg_lock, portMAX_DELAY);
    bool ok = jpg2rgb565(fb->buf, fb->len, out, scale);
    xSemaphoreGive(s_jpeg_lock);
    return ok;
}

// RGB565 (младший байт первым) → яркость
static void rgb565_to_gray(const uint8_t *rgb, uint8_t *gray, int n)
{
    const uint16_t *px = (const uint16_t *)rgb;
    for (int i = 0; i < n; i++) {
        uint16_t c = px[i];
        int r = (c >> 11) << 3, g = ((c >> 5) & 0x3F) << 2, b = (c & 0x1F) << 3;
        gray[i] = (uint8_t)((r * 77 + g * 150 + b * 29) >> 8);
    }
}

// Сколько людей должно быть видно: не меньше половины игроков (камера может кого-то не увидеть)
static inline int people_min(void) { return (s_need + 1) / 2; }

static void need_save(void)
{
    nvs_handle_t h;
    if (nvs_open("runes", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "need", s_need);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void need_load(void)
{
    nvs_handle_t h;
    int32_t v;
    if (nvs_open("runes", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "need", &v) == ESP_OK && v >= 1 && v <= 12) s_need = v;
        nvs_close(h);
    }
}

// Движение: постоянно, кадр сразу декодируется в 160x120 (JPEG /4) — быстро.
static void motion_task(void *arg)
{
    uint8_t *rgb   = heap_caps_malloc(MO_W * MO_H * 2, MALLOC_CAP_SPIRAM);
    uint8_t *small = heap_caps_malloc(MO_W * MO_H,     MALLOC_CAP_SPIRAM);
    if (!rgb || !small) { ESP_LOGE(TAG, "нет памяти под движение"); vTaskDelete(NULL); }
    int64_t still_since = 0;
    for (;;) {
        int64_t t0 = esp_timer_get_time();
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        bool ok = fb->format == PIXFORMAT_JPEG && fb->width == MO_W * 4 &&
                  jpeg_decode(fb, rgb, JPG_SCALE_4X);
        esp_camera_fb_return(fb);
        if (!ok) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        rgb565_to_gray(rgb, small, MO_W * MO_H);

        float m = vision_motion(small, MO_W, MO_H, PIXEL_THR);
        s_motion = s_motion * 0.6f + m * 0.4f;

        int64_t now = esp_timer_get_time();
        if (s_motion < s_still_pct) { if (!still_since) still_since = now; }
        else                        still_since = 0;
        s_still  = still_since && (now - still_since) / 1000 >= STILL_HOLD_MS;
        s_frozen = s_still && s_people >= people_min();
        s_an_ms  = (int)((esp_timer_get_time() - t0) / 1000);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

// Люди: нейросеть по 320x240 (~130 мс) — отдельная задача с низким приоритетом,
// движение её вытесняет и не ждёт.
static void people_task(void *arg)
{
    uint8_t *rgb  = heap_caps_malloc(AN_W * AN_H * 2, MALLOC_CAP_SPIRAM);
    if (!rgb) { ESP_LOGE(TAG, "нет памяти под людей"); vTaskDelete(NULL); }
    vision_init();
    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        bool ok = fb->format == PIXFORMAT_JPEG && fb->width == AN_W * 2 &&
                  jpeg_decode(fb, rgb, JPG_SCALE_2X);
        esp_camera_fb_return(fb);
        if (!ok) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        vision_rect_t r[MAX_RECTS];
        int64_t h0 = esp_timer_get_time();
        int n = vision_people(rgb, AN_W, AN_H, r, MAX_RECTS);
        s_hog_ms = (int)((esp_timer_get_time() - h0) / 1000);
        memcpy(s_rects, r, sizeof(r));
        s_nrects = n < MAX_RECTS ? n : MAX_RECTS;
        s_people = n;
        vTaskDelay(pdMS_TO_TICKS(PEOPLE_MS));
    }
}

// ============================================================
//  Веб
// ============================================================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUND = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t h_stream(httpd_req_t *req)
{
    char part[64];
    httpd_resp_set_type(req, STREAM_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    int64_t t0 = esp_timer_get_time();
    int frames = 0;
    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        size_t hl = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
        esp_err_t r = httpd_resp_send_chunk(req, STREAM_BOUND, strlen(STREAM_BOUND));
        if (r == ESP_OK) r = httpd_resp_send_chunk(req, part, hl);
        if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        esp_camera_fb_return(fb);
        if (r != ESP_OK) break;
        if (++frames == 30) {
            int64_t t = esp_timer_get_time();
            s_fps = 30.0f * 1e6f / (float)(t - t0);
            t0 = t;
            frames = 0;
        }
    }
    return ESP_OK;
}

static esp_err_t h_capture(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    httpd_resp_set_type(req, "image/jpeg");
    esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return r;
}

static esp_err_t h_status(httpd_req_t *req)
{
    char buf[512];
    int n = snprintf(buf, sizeof(buf),
        "{\"people\":%d,\"need\":%d,\"motion\":%.2f,\"stillPct\":%.2f,\"still\":%s,\"frozen\":%s,"
        "\"hogMs\":%d,\"anMs\":%d,\"fps\":%.1f,\"w\":%d,\"h\":%d,\"min\":%d,\"rects\":[",
        s_people, s_need, s_motion, s_still_pct, s_still ? "true" : "false", s_frozen ? "true" : "false",
        s_hog_ms, s_an_ms, s_fps, AN_W, AN_H, people_min());
    for (int i = 0; i < s_nrects && n < (int)sizeof(buf) - 40; i++)
        n += snprintf(buf + n, sizeof(buf) - n, "%s[%d,%d,%d,%d]", i ? "," : "",
                      s_rects[i].x, s_rects[i].y, s_rects[i].w, s_rects[i].h);
    snprintf(buf + n, sizeof(buf) - n, "]}");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t h_index(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
        "<title>Руны — камера</title><body style='margin:0;background:#111;color:#ddd;font-family:sans-serif'>"
        "<div id=s style='padding:8px;font-size:18px'>Замирание рун</div>"
        "<div style='position:relative;max-width:960px'>"
        "<img id=v style='width:100%;display:block'>"
        "<canvas id=c style='position:absolute;left:0;top:0;width:100%;height:100%'></canvas></div>"
        "<script>v.src='//'+location.hostname+':81/stream';"
        "function t(){fetch('/api/status').then(r=>r.json()).then(d=>{"
        "s.innerHTML='Люди в кадре: <b>'+d.people+'</b> (игроков '+d.need+', видеть нужно '+d.min+') &nbsp; Движение: <b>'+d.motion.toFixed(2)+'%</b> (порог '+d.stillPct+'%) &nbsp; '+"
        "(d.frozen?'<b style=color:#4f4>ЗАМЕРЛИ</b>':d.still?'<b style=color:#fc4>тихо, но людей мало</b>':'<b style=color:#f44>ДВИЖЕНИЕ</b>')+"
        "' &nbsp; <small>люди '+d.hogMs+' мс, движение '+d.anMs+' мс</small>';"
        "c.width=d.w;c.height=d.h;var g=c.getContext('2d');g.clearRect(0,0,d.w,d.h);g.strokeStyle='#0f0';g.lineWidth=2;"
        "d.rects.forEach(r=>g.strokeRect(r[0],r[1],r[2],r[3]))}).catch(()=>{}).finally(()=>setTimeout(t,500))}t()</script>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, sizeof(page) - 1);
}

static bool query_arg(httpd_req_t *req, const char *key, char *out, size_t n)
{
    char q[64];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    return httpd_query_key_value(q, key, out, n) == ESP_OK;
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

static void web_start(void)
{
    // :80 — страница, кадр, OTA
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 8192;
    c.lru_purge_enable = true;
    httpd_handle_t srv;
    if (httpd_start(&srv, &c) == ESP_OK) {
        httpd_uri_t u[] = {
            { .uri = "/",        .method = HTTP_GET,  .handler = h_index },
            { .uri = "/capture", .method = HTTP_GET,  .handler = h_capture },
            { .uri = "/api/status", .method = HTTP_GET, .handler = h_status },
            { .uri = "/ota",     .method = HTTP_POST, .handler = h_ota },
        };
        for (size_t i = 0; i < sizeof(u) / sizeof(u[0]); i++) httpd_register_uri_handler(srv, &u[i]);
    }
    // :81 — поток (отдельный сервер, чтобы видео не блокировало страницу и OTA)
    httpd_config_t s = HTTPD_DEFAULT_CONFIG();
    s.server_port = 81;
    s.ctrl_port   = 32769;
    s.stack_size  = 8192;
    s.max_open_sockets = 3;
    s.lru_purge_enable = true;
    httpd_handle_t ss;
    if (httpd_start(&ss, &s) == ESP_OK) {
        httpd_uri_t u = { .uri = "/stream", .method = HTTP_GET, .handler = h_stream };
        httpd_register_uri_handler(ss, &u);
    }
    ESP_LOGI(TAG, "веб :80, поток :81/stream");
}

// ============================================================
//  Wi-Fi / mDNS / MQTT
// ============================================================
static EventGroupHandle_t s_ev;
#define WIFI_GOT_IP BIT0
#define MQTT_UP     BIT1
static char s_ip[16] = "0.0.0.0";
static esp_mqtt_client_handle_t s_mqtt;

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_ev, WIFI_GOT_IP);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "IP %s", s_ip);
        xEventGroupSetBits(s_ev, WIFI_GOT_IP);
    }
}

static void wifi_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(sta, HOSTNAME);
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    wifi_config_t wc = { 0 };
    strncpy((char *)wc.sta.ssid, WIFI_SSID, sizeof(wc.sta.ssid));
    strncpy((char *)wc.sta.password, WIFI_PASS, sizeof(wc.sta.password));
    wc.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;          // две точки с одним SSID — берём сильнейшую
    wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);                        // видео — без экономии
}

static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t ev = data;
    if (id == MQTT_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "MQTT подключён");
        xEventGroupSetBits(s_ev, MQTT_UP);
        esp_mqtt_client_subscribe(s_mqtt, TOPIC_BASE "cmd", 0);
        esp_mqtt_client_publish(s_mqtt, TOPIC_BASE "buttons",
            "Need+:" TOPIC_BASE "cmd:NEED+|Need-:" TOPIC_BASE "cmd:NEED-|"
            "Still+:" TOPIC_BASE "cmd:STILL+|Still-:" TOPIC_BASE "cmd:STILL-", 0, 0, 1);
    } else if (id == MQTT_EVENT_DATA) {
        char cmd[32];
        int n = ev->data_len < (int)sizeof(cmd) - 1 ? ev->data_len : (int)sizeof(cmd) - 1;
        memcpy(cmd, ev->data, n);
        cmd[n] = 0;
        if      (!strcmp(cmd, "NEED+") && s_need < 12) { s_need++; need_save(); }
        else if (!strcmp(cmd, "NEED-") && s_need > 1)  { s_need--; need_save(); }
        else if (!strncmp(cmd, "NEED ", 5)) { int v = atoi(cmd + 5); if (v >= 1 && v <= 12) { s_need = v; need_save(); } }
        else if (!strcmp(cmd, "STILL+")) s_still_pct = s_still_pct * 1.5f;
        else if (!strcmp(cmd, "STILL-")) s_still_pct = s_still_pct / 1.5f;
        else if (!strncmp(cmd, "STILL ", 6)) s_still_pct = atof(cmd + 6);
        ESP_LOGI(TAG, "cmd %s → need %d, порог движения %.2f%%", cmd, s_need, s_still_pct);
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        xEventGroupClearBits(s_ev, MQTT_UP);
    }
}

static void mqtt_start(void)
{
    char uri[48];
    esp_ip4_addr_t a = { 0 };
    if (mdns_query_a(HUB_HOST, 3000, &a) == ESP_OK) snprintf(uri, sizeof(uri), "mqtt://" IPSTR, IP2STR(&a));
    else                                            snprintf(uri, sizeof(uri), "mqtt://%s", HUB_FALLBACK);
    ESP_LOGI(TAG, "хаб %s", uri);
    esp_mqtt_client_config_t c = {
        .broker.address.uri = uri,
        .credentials.client_id = HOSTNAME,
    };
    s_mqtt = esp_mqtt_client_init(&c);
    esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, mqtt_event, NULL);
    esp_mqtt_client_start(s_mqtt);
}

static void pub(const char *sub, const char *payload, int retain)
{
    char t[64];
    snprintf(t, sizeof(t), TOPIC_BASE "%s", sub);
    if (xEventGroupGetBits(s_ev) & MQTT_UP) esp_mqtt_client_publish(s_mqtt, t, payload, 0, 0, retain);
}

// ============================================================
void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }

    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        s_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
        ESP_LOGI(TAG, "раздел %s%s", run->label, s_ota_pending ? " (новая прошивка, ждёт подтверждения)" : "");
    }
    ESP_LOGI(TAG, "PSRAM %u КБ", (unsigned)(esp_psram_get_size() / 1024));

    s_ev = xEventGroupCreate();
    need_load();
    bool cam = camera_start();
    s_jpeg_lock = xSemaphoreCreateMutex();
    if (cam) {
        xTaskCreatePinnedToCore(motion_task, "motion", 16 * 1024, NULL, 4, NULL, 1);
        xTaskCreatePinnedToCore(people_task, "people", 32 * 1024, NULL, 2, NULL, 0);   // ядро 0: на ядре 1 движение
    }

    wifi_start();
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(HOSTNAME);
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }
    xEventGroupWaitBits(s_ev, WIFI_GOT_IP, pdFALSE, pdTRUE, pdMS_TO_TICKS(20000));
    web_start();
    mqtt_start();

    int64_t boot = esp_timer_get_time();
    for (;;) {
        EventBits_t b = xEventGroupGetBits(s_ev);
        if (s_ota_pending) {
            if ((b & WIFI_GOT_IP) && (b & MQTT_UP)) {
                esp_ota_mark_app_valid_cancel_rollback();
                s_ota_pending = false;
                ESP_LOGI(TAG, "[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
            } else if ((esp_timer_get_time() - boot) / 1000 > ROLLBACK_TIMEOUT_MS) {
                ESP_LOGE(TAG, "[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку");
                esp_ota_mark_app_invalid_rollback_and_reboot();
            }
        }

        char info[64];
        if (cam) snprintf(info, sizeof(info), "ppl %d/%d(%d) mot %.1f%% %s | http://%s/", s_people, people_min(), s_need, s_motion,
                          s_frozen ? "FROZEN" : s_still ? "still" : "MOVE", s_ip);
        else     snprintf(info, sizeof(info), "CAMERA NOT FOUND | http://%s/", s_ip);
        pub("state", s_frozen ? "ON" : "OFF", 0);
        pub("info", info, 0);
        char v[8];
        snprintf(v, sizeof(v), "%d", s_people);
        pub("people", v, 0);
        pub("frozen", s_frozen ? "1" : "0", 1);
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            char r[8];
            snprintf(r, sizeof(r), "%d", ap.rssi);
            pub("rssi", r, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/*
 * ТЕСТ КАМЕРЫ МАСКИ (OneEye): только камера + Wi-Fi + OTA. Никакого анализа, глаз, MQTT.
 * Цель — понять, сколько света видит OV2640 в комнате и что можно выжать усилением/экспозицией.
 * Плата та же (ESP32-S3 N16R8 + OV2640), имя то же — noblink-room1, OTA тот же:
 *   curl --data-binary @build/camtest.bin "http://noblink-room1.local/ota?pw=chrono"
 * Вернуть рабочую прошивку маски — так же залить chronomant/OneEye (коммит fc64813).
 *
 * Камера в аппаратном JPEG (лёгко по памяти), VGA 640x480.
 *   http://noblink-room1.local/            — страница с живым видео (поток на :81/stream)
 *   http://noblink-room1.local/capture     — один свежий кадр JPEG
 *   http://noblink-room1.local/status      — текущие настройки датчика
 *   http://noblink-room1.local/set?k=v     — настройки: aec 0/1, aec_value 0..1200, aec2 0/1,
 *        ae_level -2..2, agc 0/1, agc_gain 0..30, gainceiling 0..6 (2x..128x), brightness -2..2,
 *        contrast -2..2, quality 4..63, framesize 5 (QVGA)..8 (VGA)..10 (XGA)
 * Автооткат: подтверждаемся, когда есть Wi-Fi и хаб отвечает на 1883; нет за 5 мин — откат.
 */
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_http_server.h"
#include "esp_psram.h"
#include "nvs_flash.h"
#include "mdns.h"
#include "esp_camera.h"
#include "lwip/sockets.h"

static const char *TAG = "camtest";
#define HOSTNAME     "noblink-room1"
#define WIFI_SSID    "weasgley"
#define WIFI_PASS    "weasgley123"
#define OTA_PASSWORD "chrono"
#define HUB_IP       "192.168.0.136"
#define ROLLBACK_TIMEOUT_MS (5 * 60 * 1000)

typedef struct {
    const char *name;
    int pwdn, reset, xclk, siod, sioc;
    int d7, d6, d5, d4, d3, d2, d1, d0;
    int vsync, href, pclk;
} cam_pins_t;

static const cam_pins_t CAM_LAYOUTS[] = {
    { "S3-EYE/Freenove", -1, -1, 15, 4, 5, 16, 17, 18, 12, 10, 8, 9, 11, 6, 7, 13 },
    { "XIAO-S3-Sense",   -1, -1, 10, 40, 39, 48, 11, 12, 14, 16, 18, 17, 15, 38, 47, 13 },
};

static EventGroupHandle_t s_ev;
#define WIFI_GOT_IP BIT0
static bool s_ota_pending = false;
static bool s_cam = false;

static bool camera_start(void)
{
    for (size_t i = 0; i < sizeof(CAM_LAYOUTS) / sizeof(CAM_LAYOUTS[0]); i++) {
        const cam_pins_t *p = &CAM_LAYOUTS[i];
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
        ESP_LOGI(TAG, "камера: раскладка %s", p->name);
        if (esp_camera_init(&c) == ESP_OK) {
            sensor_t *s = esp_camera_sensor_get();
            ESP_LOGI(TAG, "камера найдена, PID 0x%x", s ? s->id.PID : 0);
            if (s) { s->set_vflip(s, 1); s->set_hmirror(s, 1); }   // камера в маске стоит на 180°
            return true;
        }
        esp_camera_deinit();
    }
    ESP_LOGE(TAG, "камера не найдена");
    return false;
}

// ---------- веб ----------
static esp_err_t h_index(httpd_req_t *req)
{
    static const char *page =
        "<!doctype html><meta name=viewport content='width=device-width'><title>camtest</title>"
        "<body style='background:#111;color:#ccc;font-family:sans-serif'>"
        "<p>Тест камеры маски. <a href='/capture'>снимок</a> · <a href='/status'>настройки</a></p>"
        "<img id=v style='max-width:100%'>"
        "<script>v.src='//'+location.hostname+':81/stream'</script>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_sendstr(req, page);
}

static esp_err_t h_capture(httpd_req_t *req)
{
    if (!s_cam) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no camera");
    camera_fb_t *fb = esp_camera_fb_get();          // первый может быть старым — берём второй
    if (fb) esp_camera_fb_return(fb);
    fb = esp_camera_fb_get();
    if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    httpd_resp_set_type(req, "image/jpeg");
    esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return r;
}

static esp_err_t h_status(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no camera");
    camera_status_t *st = &s->status;
    char b[512];
    snprintf(b, sizeof(b),
             "{\"pid\":%d,\"framesize\":%d,\"quality\":%d,\"aec\":%d,\"aec2\":%d,\"ae_level\":%d,\"aec_value\":%d,"
             "\"agc\":%d,\"agc_gain\":%d,\"gainceiling\":%d,\"brightness\":%d,\"contrast\":%d,\"awb\":%d}",
             s->id.PID, st->framesize, st->quality, st->aec, st->aec2, st->ae_level, st->aec_value,
             st->agc, st->agc_gain, st->gainceiling, st->brightness, st->contrast, st->awb);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, b);
}

static esp_err_t h_set(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    char q[128], v[16];
    if (!s || httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "?k=v");
    struct { const char *k; int (*f)(sensor_t *, int); } T[] = {
        {"aec", s->set_exposure_ctrl}, {"aec2", s->set_aec2}, {"ae_level", s->set_ae_level},
        {"aec_value", s->set_aec_value}, {"agc", s->set_gain_ctrl}, {"agc_gain", s->set_agc_gain},
        {"brightness", s->set_brightness}, {"contrast", s->set_contrast}, {"quality", s->set_quality},
    };
    int n = 0;
    for (size_t i = 0; i < sizeof(T) / sizeof(T[0]); i++)
        if (httpd_query_key_value(q, T[i].k, v, sizeof(v)) == ESP_OK) { T[i].f(s, atoi(v)); n++; }
    if (httpd_query_key_value(q, "gainceiling", v, sizeof(v)) == ESP_OK) { s->set_gainceiling(s, (gainceiling_t)atoi(v)); n++; }
    if (httpd_query_key_value(q, "framesize", v, sizeof(v)) == ESP_OK) { s->set_framesize(s, (framesize_t)atoi(v)); n++; }
    return n ? h_status(req) : httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unknown key");
}

static esp_err_t h_ota(httpd_req_t *req)
{
    char q[64], pw[32];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK || httpd_query_key_value(q, "pw", pw, sizeof(pw)) != ESP_OK ||
        strcmp(pw, OTA_PASSWORD) != 0)
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "bad password");
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t h;
    if (!part || esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin");
    char *buf = malloc(4096);
    int left = req->content_len;
    while (left > 0) {
        int r = httpd_req_recv(req, buf, left > 4096 ? 4096 : left);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0 || esp_ota_write(h, buf, r) != ESP_OK) {
            free(buf); esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write");
        }
        left -= r;
    }
    free(buf);
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image invalid");
    httpd_resp_sendstr(req, "OK, rebooting\n");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

#define PART_BOUNDARY "123456789000000000000987654321"
static esp_err_t h_stream(httpd_req_t *req)
{
    if (!s_cam) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no camera");
    httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" PART_BOUNDARY);
    char hdr[96];
    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        int hl = snprintf(hdr, sizeof(hdr), "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
        esp_err_t r = httpd_resp_send_chunk(req, hdr, hl);
        if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        esp_camera_fb_return(fb);
        if (r != ESP_OK) break;
    }
    return ESP_OK;
}

static void web_start(void)
{
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 8192;
    c.lru_purge_enable = true;
    httpd_handle_t srv;
    if (httpd_start(&srv, &c) == ESP_OK) {
        httpd_uri_t u[] = {
            { .uri = "/",        .method = HTTP_GET,  .handler = h_index },
            { .uri = "/capture", .method = HTTP_GET,  .handler = h_capture },
            { .uri = "/status",  .method = HTTP_GET,  .handler = h_status },
            { .uri = "/set",     .method = HTTP_GET,  .handler = h_set },
            { .uri = "/ota",     .method = HTTP_POST, .handler = h_ota },
        };
        for (size_t i = 0; i < sizeof(u) / sizeof(u[0]); i++) httpd_register_uri_handler(srv, &u[i]);
    }
    httpd_config_t sc = HTTPD_DEFAULT_CONFIG();
    sc.server_port = 81;
    sc.ctrl_port = 32769;
    sc.stack_size = 8192;
    sc.max_open_sockets = 2;
    sc.lru_purge_enable = true;
    httpd_handle_t ss;
    if (httpd_start(&ss, &sc) == ESP_OK) {
        httpd_uri_t su = { .uri = "/stream", .method = HTTP_GET, .handler = h_stream };
        httpd_register_uri_handler(ss, &su);
    }
}

// ---------- сеть ----------
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) esp_wifi_connect();
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "Wi-Fi: нет связи, причина %d, сигнал %d dBm", d->reason, d->rssi);
        xEventGroupClearBits(s_ev, WIFI_GOT_IP);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "IP " IPSTR, IP2STR(&e->ip_info.ip));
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
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
}

static bool hub_reachable(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    struct timeval tv = { .tv_sec = 2 };
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(1883) };
    inet_pton(AF_INET, HUB_IP, &a.sin_addr);
    bool ok = connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0;
    close(fd);
    return ok;
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        s_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
    }
    s_ev = xEventGroupCreate();
    s_cam = camera_start();
    wifi_start();
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(HOSTNAME);
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }
    xEventGroupWaitBits(s_ev, WIFI_GOT_IP, pdFALSE, pdTRUE, pdMS_TO_TICKS(20000));
    web_start();
    int64_t boot = esp_timer_get_time();
    while (s_ota_pending) {
        if ((xEventGroupGetBits(s_ev) & WIFI_GOT_IP) && hub_reachable()) {
            esp_ota_mark_app_valid_cancel_rollback();
            s_ota_pending = false;
            ESP_LOGI(TAG, "[OTA] Wi-Fi и хаб есть — прошивка ПОДТВЕРЖДЕНА");
        } else if ((esp_timer_get_time() - boot) / 1000 > ROLLBACK_TIMEOUT_MS) {
            ESP_LOGE(TAG, "[OTA] 5 мин без сети/хаба — ОТКАТ");
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

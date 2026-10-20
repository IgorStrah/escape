// ЗАМИРАНИЕ РУН — хрономаг (chronomage/runes): «Посмотри времени в глаза».
// ESP32-S3 N16R8 + OV2640 (похоже на Freenove ESP32-S3 WROOM CAM), несжатый YUV422 640x480.
// Лицо ищем по уменьшенной вдвое копии, глаза берём из полного кадра — без распаковки JPEG и без потерь.
//
//   http://<ip>/          — страница: статус текстом (видео нет — оно тормозило анализ)
//   http://<ip>/capture   — один кадр JPEG (пережимается по запросу, анализ на это время замирает)
//   http://<ip>/api/status — состояние (JSON)
//   POST /ota?pw=chrono   — прошивка по воздуху (тело = .bin), автооткат
//
// Логика: человек смотрит в камеру с открытыми глазами GAZE_LOCK_MS → "взгляд пойман"
// (gaze=1, время замедляется). Моргнул (оба глаза пропали BLINK_FRAMES кадров подряд)
// или ушёл из кадра (FACE_LOST_MS) → gaze=0, пауза BREAK_MS, потом всё заново.
// Лицо и точки глаз — ESP-DL human_face_detect, открыт ли глаз — OpenCV каскад Хаара.
//
// MQTT: quest/chronomage/runes/{state,info,rssi,gaze}; cmd: BLINK n (кадров), LOCK мс, CLK n (делитель частоты камеры)
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"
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
//  Взгляд: «замри напротив и смотри»
//  Захват: лицо в центральной зоне, голова прямо, держится s_lock_ms.
//  Срыв: отвернулся / наклонил голову / сдвинулся или откачнулся / ушёл / (если включены глаза) моргнул.
//  Все пороги — в долях межглазья, поэтому не зависят от расстояния до камеры.
// ============================================================
#define CAM_W           640          // полный кадр с камеры (YUV422) — из него глаза
#define CAM_H           480
#define AN_W            (CAM_W / 2)  // уменьшенная копия — по ней лицо
#define AN_H            (CAM_H / 2)
#define FACE_LOST_MS    300          // лица нет дольше — "ушёл"
#define BREAK_MS        1500         // после срыва столько ждём, прежде чем ловить снова

typedef enum { G_IDLE, G_LOCK, G_BREAK } gaze_state_t;
static const char *GAZE_NAME[] = { "idle", "LOCK", "break" };

// настройки (меняются командами из хаба)
static volatile int   s_lock_ms      = 500;   // столько стоять ровно, чтобы взгляд "поймался"
static volatile int   s_yaw_max      = 18;    // поворот головы: смещение носа от середины глаз, % межглазья
static volatile int   s_roll_max     = 12;    // наклон головы к плечу, градусы
static volatile int   s_pitch_max    = 20;    // кивок вверх/вниз от позы захвата, % межглазья
static volatile int   s_move_max     = 50;    // сдвиг лица от места захвата, % межглазья
static volatile int   s_dist_max     = 20;    // приблизился/отдалился от захвата, % размера
static volatile int   s_zone         = 25;    // центр лица не дальше этого от центра кадра, % ширины
static volatile int   s_min_eye_d    = 30;    // межглазье меньше — стоит слишком далеко, пикселей
static volatile int   s_bad_frames   = 2;     // столько кадров подряд "не так" = срыв (защита от дрожи детектора)
static volatile int   s_use_eyes     = 1;     // 1 — ещё и следить за морганием
static volatile int   s_blink_frames = 1;     // столько кадров подряд без глаз = моргнул
static volatile int   s_clk_req      = -1;    // команда CLK: новый делитель частоты камеры (0..7), применяет gaze_task
static volatile int   s_clk_div      = -1;    // текущий делитель (-1 — как поставил драйвер)
static volatile float s_cap_fps      = 0;     // сколько кадров в секунду реально отдаёт камера
static volatile int   s_cap_bad      = 0;     // битых кадров (длина не та) за замер

static volatile gaze_state_t s_gaze  = G_IDLE;
static volatile int   s_blinks       = 0;
static volatile int   s_lock_total_ms = 0;    // сколько держится текущий взгляд
static volatile int   s_best_ms      = 0;     // рекорд
static volatile float s_an_fps       = 0;
static char           s_reason[16]   = "";    // почему сорвался
static char           s_why[16]      = "";    // почему сейчас "не так" (для подсказки)
static vision_face_t  s_face;
static volatile int   s_has_face     = 0;
static volatile int   s_yaw = 0, s_roll = 0, s_pitch = 0, s_move = 0, s_dist = 0;  // текущие значения, в тех же единицах
static volatile int   s_eye_open[2]  = {0, 0};
static volatile float s_eye_p[2]     = {0, 0};
static volatile int   s_eye_size     = 0;
static volatile int   s_t_dec = 0, s_t_face = 0, s_t_eyes = 0;   // мс на этапы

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
        .pixel_format = PIXFORMAT_YUV422,     // несжатый: глаза без артефактов JPEG, распаковка не нужна
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = 10,
        .fb_count = 3,
        .fb_location = esp_psram_get_size() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };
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

static void set_gaze(gaze_state_t g, const char *why)
{
    if (s_gaze == g) return;
    s_gaze = g;
    snprintf(s_reason, sizeof(s_reason), "%s", why);
    ESP_LOGI(TAG, "взгляд: %s (%s)", GAZE_NAME[g], why);
}

// Сколько кадров в секунду реально отдаёт камера: берём и сразу отдаём 20 кадров
static void measure_capture(void)
{
    int bad = 0;
    camera_fb_t *fb = esp_camera_fb_get();          // первый — мог лежать в буфере
    if (fb) esp_camera_fb_return(fb);
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < 20; i++) {
        fb = esp_camera_fb_get();
        if (!fb) { bad++; continue; }
        if (fb->len != CAM_W * CAM_H * 2) bad++;
        esp_camera_fb_return(fb);
    }
    s_cap_fps = 20.0f * 1e6f / (float)(esp_timer_get_time() - t0);
    s_cap_bad = bad;
    ESP_LOGI(TAG, "камера: %.1f к/с, битых %d из 20 (делитель %d)", s_cap_fps, bad, s_clk_div);
}

// Снимок по запросу /capture: gaze_task пережимает текущий кадр в JPEG и отдаёт сюда
static SemaphoreHandle_t s_snap_done;
static volatile bool     s_snap_req = false;
static uint8_t          *s_snap_jpg = NULL;
static size_t            s_snap_len = 0;

static void gaze_task(void *arg)
{
    uint8_t *rgb  = heap_caps_aligned_alloc(16, AN_W * AN_H * 2, MALLOC_CAP_SPIRAM);
    if (!rgb) { ESP_LOGE(TAG, "нет памяти под анализ"); vTaskDelete(NULL); }
    vision_init();
    measure_capture();

    int64_t good_since = 0, face_seen = 0, lock_start = 0, break_start = 0;
    int     bad = 0, closed_frames = 0, frames = 0;
    float   base_x = 0, base_y = 0, base_d = 0, base_pitch = 0;   // поза в момент захвата
    int64_t fps_t0 = esp_timer_get_time();

    for (;;) {
        if (s_clk_req >= 0) {                        // CLK n: частота камеры (меньше делитель — быстрее)
            sensor_t *sn = esp_camera_sensor_get();
            s_clk_div = s_clk_req;
            s_clk_req = -1;
            sn->set_reg(sn, 0x111, 0xFF, 0x80 | s_clk_div);   // CLKRC (банк сенсора): удвоение + делитель
            vTaskDelay(pdMS_TO_TICKS(300));
            measure_capture();
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        if (fb->format != PIXFORMAT_YUV422 || fb->len != CAM_W * CAM_H * 2) {
            esp_camera_fb_return(fb);
            continue;
        }
        if (s_snap_req) {
            free(s_snap_jpg);
            s_snap_jpg = NULL;
            if (!frame2jpg(fb, 80, &s_snap_jpg, &s_snap_len)) s_snap_jpg = NULL;
            s_snap_req = false;
            xSemaphoreGive(s_snap_done);
        }
        const uint8_t *yuv = fb->buf;                // кадр держим до конца анализа — глаза берём из него
        int64_t t0 = esp_timer_get_time();
        vision_yuv_half(yuv, CAM_W, CAM_H, rgb);

        int64_t t1 = esp_timer_get_time();
        vision_face_t f;
        int has = vision_face(rgb, AN_W, AN_H, &f);
        int64_t t2 = esp_timer_get_time();
        int64_t now = t2;

        // поза головы
        const char *why = NULL;     // NULL — всё ровно
        float mx = 0, my = 0, d = 0, pitch = 0;
        if (has) {
            face_seen = now;
            s_face = f;
            float ex = f.eye_x[1] - f.eye_x[0], ey = f.eye_y[1] - f.eye_y[0];
            d  = sqrtf(ex * ex + ey * ey);
            mx = (f.eye_x[0] + f.eye_x[1]) * 0.5f;
            my = (f.eye_y[0] + f.eye_y[1]) * 0.5f;
            if (d < 4) d = 4;
            float yaw  = (f.nose_x - mx) / d * 100;
            float roll = atan2f(ey, ex) * 57.3f;
            pitch      = (f.nose_y - my) / d * 100;
            s_yaw = (int)yaw; s_roll = (int)roll; s_pitch = (int)pitch;
            if (s_gaze == G_LOCK) {
                float dx = mx - base_x, dy = my - base_y;
                s_move  = (int)(sqrtf(dx * dx + dy * dy) / base_d * 100);
                s_dist  = (int)((d / base_d - 1) * 100);
                s_pitch = (int)(pitch - base_pitch);
            } else {
                s_move = s_dist = 0;
            }

            if      (d < s_min_eye_d)                                       why = "too far";
            else if (fabsf(mx - AN_W / 2) > AN_W * s_zone / 100)            why = "not centered";
            else if (fabsf(yaw) > s_yaw_max)                                why = "turned";
            else if (fabsf(roll) > s_roll_max)                              why = "tilted";
            else if (s_gaze == G_LOCK && abs(s_pitch) > s_pitch_max)        why = "nodded";
            else if (s_gaze == G_LOCK && s_move > s_move_max)               why = "moved";
            else if (s_gaze == G_LOCK && abs(s_dist) > s_dist_max)          why = "leaned";
        } else {
            why = "no face";
        }

        // глаза — по желанию
        int open = 2;
        if (s_use_eyes && has) {
            int ew = (int)(d * 2 * 0.65f), eh = ew * 3 / 5;      // в пикселях полного кадра; 5:3, как 40x24 у модели
            s_eye_size = ew;
            open = 0;
            for (int i = 0; i < 2; i++) {
                float p = 0;
                s_eye_open[i] = vision_eye_open(yuv, CAM_W, CAM_H, f.eye_x[i] * 2, f.eye_y[i] * 2, ew, eh, &p);
                s_eye_p[i] = p;
                open += s_eye_open[i];
            }
            closed_frames = open == 0 ? closed_frames + 1 : 0;
            if (closed_frames == s_blink_frames) s_blinks++;
            if (!why && closed_frames >= s_blink_frames) why = "blink";
        }
        int64_t t3 = esp_timer_get_time();
        esp_camera_fb_return(fb);
        s_t_dec = (int)((t1 - t0) / 1000); s_t_face = (int)((t2 - t1) / 1000); s_t_eyes = (int)((t3 - t2) / 1000);
        s_has_face = has;
        snprintf(s_why, sizeof(s_why), "%s", why ? why : "");

        bad = why ? bad + 1 : 0;
        bool face_lost = !face_seen || (now - face_seen) / 1000 > FACE_LOST_MS;

        switch (s_gaze) {
        case G_IDLE:
            if (!why) {
                if (!good_since) good_since = now;
                if ((now - good_since) / 1000 >= s_lock_ms) {
                    base_x = mx; base_y = my; base_d = d; base_pitch = pitch;
                    lock_start = now;
                    s_lock_total_ms = 0;
                    set_gaze(G_LOCK, "locked");
                }
            } else {
                good_since = 0;
            }
            break;
        case G_LOCK:
            s_lock_total_ms = (int)((now - lock_start) / 1000);
            if (s_lock_total_ms > s_best_ms) s_best_ms = s_lock_total_ms;
            if (face_lost)                                  { set_gaze(G_BREAK, "left");  break_start = now; }
            else if (has && why && bad >= s_bad_frames)     { set_gaze(G_BREAK, why);     break_start = now; }
            else if (has && why && !strcmp(why, "blink"))   { set_gaze(G_BREAK, why);     break_start = now; }
            break;
        case G_BREAK:
            good_since = 0;
            if ((now - break_start) / 1000 >= BREAK_MS) set_gaze(G_IDLE, "ready");
            break;
        }

        if (++frames == 10) {
            int64_t t = esp_timer_get_time();
            s_an_fps = 10.0f * 1e6f / (float)(t - fps_t0);
            fps_t0 = t;
            frames = 0;
        }
        vTaskDelay(1);
    }
}

// ============================================================
//  Веб
// ============================================================
static esp_err_t h_capture(httpd_req_t *req)
{
    xSemaphoreTake(s_snap_done, 0);
    s_snap_req = true;
    if (xSemaphoreTake(s_snap_done, pdMS_TO_TICKS(3000)) != pdTRUE || !s_snap_jpg)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    httpd_resp_set_type(req, "image/jpeg");
    return httpd_resp_send(req, (const char *)s_snap_jpg, s_snap_len);
}

static esp_err_t h_status(httpd_req_t *req)
{
    char buf[700];
    vision_face_t f = s_face;
    snprintf(buf, sizeof(buf),
        "{\"gaze\":\"%s\",\"reason\":\"%s\",\"why\":\"%s\",\"face\":%d,\"box\":[%d,%d,%d,%d],"
        "\"eyes\":[[%d,%d,%d,%.2f],[%d,%d,%d,%.2f]],\"nose\":[%d,%d],\"eyeSize\":%d,\"useEyes\":%d,\"blinks\":%d,"
        "\"lockMs\":%d,\"bestMs\":%d,\"fps\":%.1f,\"w\":%d,\"h\":%d,"
        "\"yaw\":%d,\"roll\":%d,\"pitch\":%d,\"move\":%d,\"dist\":%d,"
        "\"lim\":{\"yaw\":%d,\"roll\":%d,\"pitch\":%d,\"move\":%d,\"dist\":%d,\"zone\":%d,\"minEye\":%d},"
        "\"tDec\":%d,\"tFace\":%d,\"tEyes\":%d,\"capFps\":%.1f,\"capBad\":%d,\"clk\":%d}",
        GAZE_NAME[s_gaze], s_reason, s_why, s_has_face, f.x, f.y, f.w, f.h,
        f.eye_x[0], f.eye_y[0], s_eye_open[0], s_eye_p[0], f.eye_x[1], f.eye_y[1], s_eye_open[1], s_eye_p[1],
        f.nose_x, f.nose_y, s_eye_size, s_use_eyes, s_blinks,
        s_gaze == G_LOCK ? s_lock_total_ms : 0, s_best_ms, s_an_fps, AN_W, AN_H,
        s_yaw, s_roll, s_pitch, s_move, s_dist,
        s_yaw_max, s_roll_max, s_pitch_max, s_move_max, s_dist_max, s_zone, s_min_eye_d,
        s_t_dec, s_t_face, s_t_eyes, s_cap_fps, s_cap_bad, s_clk_div);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t h_index(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
        "<title>Руны — взгляд</title><body style='margin:0;background:#111;color:#ddd;font-family:sans-serif'>"
        "<div style='display:flex;gap:24px;padding:8px 8px 0;font-size:16px'>"
        "<div>держит взгляд, с<div id=o style='font-size:56px;font-weight:bold;color:#4f4'>0.0</div></div>"
        "<div>рекорд, с<div id=r style='font-size:56px;font-weight:bold;color:#fc4'>0.0</div></div></div>"
        "<div id=s style='padding:8px;font-size:18px'>Посмотри времени в глаза</div>"
        "<div id=m style='padding:0 8px 8px;font-family:monospace'></div>"
        "<div id=e style='padding:0 8px 8px;font-family:monospace'></div>"
        "<div style='padding:0 8px;color:#888'><a style=color:#8af href=/capture target=_blank>снимок</a></div>"
        "<script>"
        "var W={'no face':'нет лица','too far':'подойди ближе','not centered':'встань по центру','turned':'голова повёрнута',"
        "'tilted':'голова наклонена','nodded':'кивнул','moved':'сдвинулся','leaned':'качнулся вперёд/назад','blink':'моргнул','left':'ушёл','locked':''};"
        "function k(n,v,l){return '<span style=color:'+(Math.abs(v)>l?'#f44':'#4f4')+'>'+n+' '+v+'/'+l+'</span> '}"
        "function t(){fetch('/api/status').then(r=>r.json()).then(d=>{"
        "var st=d.gaze=='LOCK'?'<b style=color:#4f4>ВЗГЛЯД ПОЙМАН</b>':"
        "d.gaze=='break'?'<b style=color:#f44>СОРВАЛСЯ: '+(W[d.reason]||d.reason)+'</b>':"
        "'<b style=color:#aaa>ждём взгляд</b>'+(d.why?' — '+(W[d.why]||d.why):'');"
        "s.innerHTML=st+' &nbsp; <small>анализ '+d.fps.toFixed(1)+' к/с (кадр '+d.tDec+' + лицо '+d.tFace+(d.useEyes?' + глаза '+d.tEyes:'')+' мс), камера '+d.capFps.toFixed(1)+' к/с'+(d.capBad?' битых '+d.capBad:'')+(d.clk>=0?' CLK '+d.clk:'')+'</small>';"
        "var L=d.lim;m.innerHTML=k('поворот',d.yaw,L.yaw)+k('наклон',d.roll,L.roll)+k('кивок',d.pitch,d.gaze=='LOCK'?L.pitch:999)+"
        "k('сдвиг',d.move,L.move)+k('вперёд/назад',d.dist,L.dist)+(d.useEyes?' глаза '+Math.round(d.eyes[0][3]*100)+'% / '+Math.round(d.eyes[1][3]*100)+'%, моргания '+d.blinks:'');"
        "o.textContent=(d.lockMs/1000).toFixed(1);r.textContent=(d.bestMs/1000).toFixed(1);"
        "e.innerHTML=d.face?'лицо '+d.box[2]*2+'×'+d.box[3]*2+' px, межглазье '+Math.round(d.eyeSize/0.65)+' px, глаз '+d.eyeSize+' px':'лица нет';"
        "}).catch(()=>{}).finally(()=>setTimeout(t,150))}t()</script>";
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
    ESP_LOGI(TAG, "веб :80");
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
            "EyesOn:" TOPIC_BASE "cmd:EYES 1|EyesOff:" TOPIC_BASE "cmd:EYES 0|ResetBest:" TOPIC_BASE "cmd:BEST 0", 0, 0, 1);
    } else if (id == MQTT_EVENT_DATA) {
        char cmd[32];
        int n = ev->data_len < (int)sizeof(cmd) - 1 ? ev->data_len : (int)sizeof(cmd) - 1;
        memcpy(cmd, ev->data, n);
        cmd[n] = 0;
        // "ИМЯ число": BLINK кадры, LOCK мс, YAW/PITCH/MOVE/DIST/ZONE %, ROLL градусы, MINEYE px, BAD кадры, EYES 0/1, BEST 0, CLK 0..7
        static const struct { const char *k; volatile int *v; int lo, hi; } P[] = {
            {"BLINK", &s_blink_frames, 1, 10}, {"LOCK", &s_lock_ms, 0, 5000}, {"YAW", &s_yaw_max, 1, 100},
            {"ROLL", &s_roll_max, 1, 45}, {"PITCH", &s_pitch_max, 1, 100}, {"MOVE", &s_move_max, 1, 300},
            {"DIST", &s_dist_max, 1, 100}, {"ZONE", &s_zone, 5, 50}, {"MINEYE", &s_min_eye_d, 4, 200},
            {"BAD", &s_bad_frames, 1, 20}, {"EYES", &s_use_eyes, 0, 1}, {"BEST", &s_best_ms, 0, 0},
            {"CLK", &s_clk_req, 0, 7},
        };
        char *sp = strchr(cmd, ' ');
        if (sp) {
            *sp = 0;
            int v = atoi(sp + 1);
            for (size_t i = 0; i < sizeof(P) / sizeof(P[0]); i++)
                if (!strcmp(cmd, P[i].k) && v >= P[i].lo && v <= P[i].hi) { *P[i].v = v; ESP_LOGI(TAG, "cmd %s = %d", cmd, v); }
        }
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
    s_snap_done = xSemaphoreCreateBinary();
    bool cam = camera_start();
    // стек 32 КБ во внутренней RAM не помещается вместе с камерой и Wi-Fi — кладём в PSRAM
    if (cam) xTaskCreatePinnedToCoreWithCaps(gaze_task, "gaze", 32 * 1024, NULL, 3, NULL, 1,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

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

        char info[128];
        if (cam) snprintf(info, sizeof(info), "%s %.1fs best %.0fs | face %s eyes %d/%d%% | an %.0f cam %.0ffps | %s",
                          GAZE_NAME[s_gaze], s_gaze == G_LOCK ? s_lock_total_ms / 1000.0 : 0.0, s_best_ms / 1000.0,
                          s_has_face ? "yes" : "no", (int)(s_eye_p[0] * 100), (int)(s_eye_p[1] * 100),
                          s_an_fps, s_cap_fps, s_ip);
        else     snprintf(info, sizeof(info), "CAMERA NOT FOUND | http://%s/", s_ip);
        pub("state", s_gaze == G_LOCK ? "ON" : "OFF", 0);
        pub("info", info, 0);
        pub("gaze", s_gaze == G_LOCK ? "1" : "0", 1);
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            char r[8];
            snprintf(r, sizeof(r), "%d", ap.rssi);
            pub("rssi", r, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

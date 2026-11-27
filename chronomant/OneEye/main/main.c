// ЗАМИРАНИЕ РУН — хрономаг (chronomage/runes): «Посмотри времени в глаза».
// ESP32-S3 N16R8 + OV2640 (похоже на Freenove ESP32-S3 WROOM CAM), несжатый YUV422 640x480:
// лицо ищем по уменьшенной вдвое копии, глаза берём из полного кадра (распаковка JPEG не нужна).
// Скорость: камера пишет кадры прямо в PSRAM (PDMA) и работает быстрее штатного (CLK).
//
//   http://<ip>/          — страница: статус текстом (видео нет — оно тормозило анализ)
//   http://<ip>/capture   — один кадр JPEG (пережимается по запросу, анализ на это время замирает)
//   http://<ip>/api/status — состояние (JSON)
//   POST /ota?pw=chrono   — прошивка по воздуху (тело = .bin), автооткат
//   USB-порт              — строка "RUNES ..." 5 раз в секунду
//
// Логика: лицо в кадре — глаза следят за ним; захват — лицо по центру (ZONE), не дальше MINEYE и держится LOCK мс;
// срыв — лицо сдвинулось от места захвата больше SHIFT % межглазья или пропало. Глаза людей не проверяем
// (открыт ли глаз, моргание — было нестабильно). Лицо и точки глаз — ESP-DL human_face_detect.
//
// MQTT: quest/noblink/room1/{state,info,rssi,gaze}; cmd "ИМЯ число":
//   LOCK мс, ZONE %, MINEYE px, THR % (глаз открыт), BLINK кадры, JERK 0..255, CHECK мс (лицо в захвате, 0 — каждый кадр),
//   SHIFT % межглазья, BJERK 0..255 (рывок для моргания), BEST 0, CLK 0..7 / 8 штатно, PDMA 0/1,
//   FLIP 0/1 (камера на 180°), GMX 0/1, FULL 0|1|2 (копия 320 / полный кадр / сначала копия, потом полный), LOST мс (лицо пропало дольше — ушёл), MLOOK мс, MOTION ‰ кадра (движение), MHOLD мс, SPIRAL мс (захват → спираль),
//   FINISH 0/1, FINMS мс (захват → финиш, 0 — только командой), EYES N|M|F|L|D|R|AUTO (этап глаз вручную)
//
// Белый свет = семя с белым (seed/hue 255,255,255) стоит на стенде (crbase/seed ON). Без него глаза следят
//   за лицом/движением, но нет ни подсветки, ни захвата; захват при белом дошёл до спирали — quest/noblink/room1/runes ON.
// Подсветка лица (рамка вокруг камеры): GPIO14 → транзистор, ШИМ. Горит только при белом свете: сначала BLLO % (18), после первого лица или движения — BLHI % (85),
//   плавно со скоростью BLSPD %/с (30: 0→60 за 2 с). Белый пропал — плавно гаснет, «поимка» сбрасывается.
//   BL -1 — автоматика, BL 0..100 — вручную; BLINV 1 — инверсия (если транзистор открывается нулём); BLHZ — частота ШИМ.
// Два глаза (ESP32-C3, chronomant/TwoEyes) — провод UART1: S3 GPIO21 (TX) → C3 GPIO1, S3 GPIO47 (RX) ← C3 GPIO0, GND.
//   Руны → глаза 10 раз в секунду "S N|M|F|L|D <0..100>": ничего / движение / лицо / захват ≥ SPIRAL мс / финиш,
//   число — прогресс захвата до спирали (зрачок растёт); "R" — сброс финиша;
//   "G x y" (-100..100) — куда смотреть: на лицо, пока оно видно, иначе на центр движения (не старше MLOOK мс);
//   GMX 1 — по горизонтали зеркально.
//   глаза → Руны раз в секунду "E <режим> <к/с> <память>" — живы. Тишина 5 с — "dead" в хаб.
//   В хабе глаза — отдельное устройство quest/eyes/room1/{state,info}; cmd: N|M|F|L|D (этап вручную), AUTO, R (сброс финиша).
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
#include "driver/uart.h"
#include "driver/ledc.h"
#include "vision.h"

static const char *TAG = "runes";

#define WIFI_SSID     "weasgley"
#define WIFI_PASS     "weasgley123"
#define HOSTNAME      "noblink-room1"     // «Не моргай», комната 1 (Хрономант: room0 / room1)
#define HUB_HOST      "quest-hub"          // mDNS, без .local
#define HUB_FALLBACK  "192.168.0.136"
#define OTA_PASSWORD  "chrono"
#define TOPIC_BASE    "quest/noblink/room1/"
#define EYES_BASE     "quest/eyes/room1/"  // два глаза (C3) — своей сети нет, публикуем за них отсюда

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
//  Взгляд: «замри напротив и смотри в глаза»
//  Ожидание: каждый кадр ищем лицо; лицо близко, по центру, оба глаза открыты s_lock_ms → захват.
//  Захват: каждый кадр — «открыт ли глаз» (OCEC) в зонах глаз и рывок (насколько изменилась картинка
//          в зонах с прошлого кадра). Лицо — раз в s_face_check_ms (0 — каждый кадр): подтверждает, что оно
//          на месте, и ставит зоны на глаза.
//  Срыв:   моргнул — рывок в обеих зонах и хотя бы один глаз «закрыт» (кадр часто ловит моргание наполовину),
//          или оба глаза «закрыты» s_blink_frames кадров подряд (закрыл глаза медленно);
//          дёрнулся — рывок больше s_jerk_max; сдвинулся — глаза уехали из зон; ушёл — лица нет.
//  Повороты и наклоны головы не считаем — по правилам квеста не нужны.
// ============================================================
#define CAM_W           640          // полный кадр с камеры (YUV422) — из него глаза
#define CAM_H           480
#define AN_W            (CAM_W / 2)  // уменьшенная копия (4:3, как вход детектора) — по ней лицо
#define AN_H            (CAM_H / 2)
#define BREAK_MS        1500         // после срыва столько ждём, прежде чем ловить снова
#define ZONE_PREV       4096         // байт на зону глаза для сравнения с прошлым кадром

typedef enum { G_IDLE, G_LOCK, G_BREAK } gaze_state_t;
static const char *GAZE_NAME[] = { "idle", "LOCK", "break" };

// настройки (меняются командами из хаба)
static volatile int   s_lock_ms      = 500;   // столько смотреть с открытыми глазами, чтобы взгляд "поймался"
static volatile int   s_zone         = 30;    // середина между глаз не дальше этого от центра кадра, % ширины
static volatile int   s_min_eye_d    = 40;    // межглазье меньше — стоит слишком далеко, пикселей полного кадра
static volatile int   s_eye_thr      = 50;    // глаз открыт, если OCEC дал не меньше, %
static volatile int   s_blink_frames = 2;     // столько кадров подряд оба глаза закрыты = срыв
static volatile int   s_blink_jerk   = 8;     // моргание: рывок в обеих зонах не меньше этого + хотя бы один глаз закрыт
static volatile int   s_jerk_max     = 15;    // дёрнулся: изменение картинки в зоне глаза за кадр, 0..255 (в покое 2–8)
static volatile int   s_face_check_ms = 0;    // в захвате искать лицо раз в столько мс (0 — каждый кадр)
static volatile int   s_face_full    = 2;     // FULL: 0 — лицо ищем по копии 320x240 (близко), 1 — по полному кадру 640x480 (далеко),
                                              //       2 — сначала копия, не нашли — полный кадр (и близко, и далеко)
static volatile int   s_lost_ms      = 700;   // LOST: лица нет дольше — «ушёл» (детектор иногда пропускает кадр)
static volatile int   s_shift_max    = 40;    // при проверке глаза уехали из зон дальше, % межглазья → срыв
// камера (применяет gaze_task между кадрами)
static volatile int   s_clk_req      = -1;    // CLK n: делитель частоты (0..7, меньше — быстрее), 8 — штатно
static volatile int   s_clk_div      = 5;     // текущий делитель (-1 — как поставил драйвер, ~6 к/с)
static volatile int   s_pdma_req     = -1;    // PDMA 0/1: камера пишет кадры прямо в PSRAM
static volatile int   s_pdma         = 1;     // без неё камера не успевает уже на CLK 3
static volatile int   s_flip         = 1;     // FLIP 1 — камера стоит вверх ногами: картинка на 180°
static volatile int   s_flip_req     = -1;    // FLIP 0/1
// глаза-декорация
static volatile int   s_motion_min   = 20;    // движение: изменилось столько ‰ кадра (сетка 80x60)
static volatile int   s_motion_hold  = 7000;  // после последнего движения глаза ещё столько мс открыты: MLOOK смотрят
                                              // туда, где оно было, остальное — куда попало, потом закрываются
static volatile int   s_spiral_ms    = 5000;  // захват держится столько — глаза в спираль
static volatile int   s_finish_ms    = 0;     // захват держится столько — финиш (0 — только командой FINISH)
static volatile int   s_finished     = 0;     // финиш: глаза демона, пока не сбросят
static volatile char  s_eyes_manual  = 0;     // этап глаз вручную (EYES x), 0 — автоматика
static volatile int   s_eyes_reset   = 0;     // отправить глазам "R"
static volatile int   s_eyes_swap    = 0;     // ESWAP 1: ножки TX/RX к глазам наоборот (если провода перепутаны)
static volatile char  s_eyes_stage   = 'N';   // что сейчас шлём глазам
static volatile int   s_look_x = 0, s_look_y = 0;   // где лицо для глаз, -100..100
static volatile int   s_look_mx      = 1;
static volatile int   s_mlook_x = 0, s_mlook_y = 0;   // центр движения для глаз, -100..100
static volatile int   s_mlook_ms     = 2000;  // MLOOK: лица нет — глаза смотрят на движение, пока оно было не раньше, мс     // GMX 1: по горизонтали зеркально (глаза смотрят на человека)
static volatile int   s_eyes_prog    = 0;     // прогресс захвата до спирали 0..100 — у глаз растёт зрачок
static volatile int   s_motion       = 0;     // ‰ кадра изменилось за кадр
static volatile int64_t s_motion_us  = 0;     // когда последний раз было движение
static volatile int64_t s_face_us    = 0;     // когда последний раз видели лицо
static char           s_eyes_mode[12] = "?";  // что ответили глаза
static volatile float s_eyes_fps     = 0;
static volatile int   s_eyes_heap    = 0;
static volatile int64_t s_eyes_us    = 0;     // когда глаза последний раз отвечали
static volatile float s_cap_fps      = 0;     // сколько кадров в секунду реально отдаёт камера
static volatile int   s_cap_bad      = 0;     // битых кадров за замер

// подсветка лица
#define BL_GPIO        14
#define BL_TOPIC_HUE   "quest/chronomage/seed/hue"
#define BL_TOPIC_SEED  "quest/chronomage/crbase/seed"   // ON — семя стоит на стенде (зарядке)
static volatile int   s_bl_lo        = 18;    // BLLO: белый горит, лица ещё не было, %
static volatile int   s_bl_hi        = 85;    // BLHI: после первого лица/движения, % (2026-11-27: 85)
static volatile int   s_bl_spd       = 30;    // BLSPD: скорость изменения, % в секунду
static volatile int   s_bl_manual    = -1;    // BL: -1 — автоматика, 0..100 — вручную
static volatile int   s_bl_inv       = 0;     // BLINV 1: открывается нулём
static volatile int   s_bl_hz        = 5000;  // BLHZ: частота ШИМ
static volatile int   s_white        = 0;     // семя держит белый
static volatile int   s_seed_on      = 0;     // семя стоит на стенде
#define WHITE_ON()     (s_white && s_seed_on)   // горит белый свет: семя с белым на стенде
static volatile int   s_runes_fire   = 0;     // захват дошёл до спирали при белом — сообщить в хаб (runes ON)
static volatile int   s_bl_caught    = 0;     // при белом уже было лицо или движение
static volatile float s_bl_cur       = 0;     // текущая яркость, %

static volatile gaze_state_t s_gaze  = G_IDLE;
static volatile int   s_blinks       = 0;
static volatile int   s_lock_total_ms = 0;    // сколько держится текущий взгляд
static volatile int   s_best_ms      = 0;     // рекорд
static volatile float s_an_fps       = 0;
static char           s_reason[16]   = "";    // почему сорвался
static char           s_why[16]      = "";    // почему сейчас "не так" (для подсказки)
static vision_face_t  s_face;
static volatile int   s_has_face     = 0;
static volatile int   s_eye_x[2], s_eye_y[2], s_eye_w, s_eye_h, s_eye_d;   // зоны глаз
static volatile float s_eye_p[2]     = {0, 0};
static volatile int   s_jerk[2]      = {0, 0};
static volatile int   s_t_conv = 0, s_t_face = 0, s_t_eyes = 0;   // мс на этапы

static const char *s_layout = "none";
static char        s_sensor[16] = "none";

// Режим наведения (/aim): камера в аппаратном JPEG, живой поток на :81/stream, анализ на паузе
static camera_config_t s_cam_cfg;
static volatile int s_aim = 0, s_aim_req = -1;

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
    esp_camera_set_psram_mode(s_pdma);        // до init: камера ещё не запущена, просто запоминает режим
    s_cam_cfg = c;                            // для режима наведения (переключение YUV ↔ JPEG)
    return esp_camera_init(&c);
}

// Частота камеры — после каждой (пере)инициализации. Слишком быстро — битые кадры (перемешанные полосы
// при той же длине): на 320x320 при PDMA 1 так было уже с CLK 3.
static void cam_clock(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s || s->id.PID != OV2640_PID) return;
    s->set_framesize(s, FRAMESIZE_VGA);                                 // заново ставит штатную частоту
    if (s_clk_div >= 0) s->set_reg(s, 0x111, 0xFF, 0x80 | s_clk_div);   // CLKRC (банк сенсора): удвоение + делитель
    s->set_vflip(s, s_flip);                                            // FLIP: отражение по обеим осям = 180°
    s->set_hmirror(s, s_flip);
    vTaskDelay(pdMS_TO_TICKS(200));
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
            cam_clock();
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

// Сколько кадров в секунду реально отдаёт камера: берём и сразу отдаём 20 кадров.
// false — камера замолчала (кадр не пришёл за 4 с), замер прерван.
static bool measure_capture(void)
{
    int bad = 0, n = 0;
    camera_fb_t *fb = esp_camera_fb_get();          // первый — мог лежать в буфере
    if (fb) esp_camera_fb_return(fb);
    int64_t t0 = esp_timer_get_time();
    for (; n < 20; n++) {
        fb = esp_camera_fb_get();
        if (!fb) break;
        if (fb->len != CAM_W * CAM_H * 2) bad++;
        esp_camera_fb_return(fb);
    }
    s_cap_fps = n ? n * 1e6f / (float)(esp_timer_get_time() - t0) : 0;
    s_cap_bad = bad;
    ESP_LOGI(TAG, "камера: %.1f к/с, битых %d из %d (CLK %d, PDMA %d)", s_cap_fps, bad, n, s_clk_div, s_pdma);
    return n == 20;
}

static void camera_recover(void);

// Команды CLK / PDMA — между кадрами, кадр в это время не держим
static void camera_requests(void)
{
    bool changed = false;
    if (s_pdma_req >= 0) {
        s_pdma = s_pdma_req;
        s_pdma_req = -1;
        esp_err_t e = esp_camera_set_psram_mode(s_pdma);        // переинициализирует камеру
        ESP_LOGI(TAG, "PDMA %d: %s", s_pdma, esp_err_to_name(e));
        changed = true;
    }
    if (s_clk_req >= 0) { s_clk_div = s_clk_req >= 8 ? -1 : s_clk_req; s_clk_req = -1; changed = true; }
    if (s_flip_req >= 0) { s_flip = s_flip_req; s_flip_req = -1; changed = true; }
    if (changed) {
        cam_clock();
        if (!measure_capture()) camera_recover();
    }
}

// Камера замолчала (обычно после CLK/PDMA) — всё штатно и переинициализация
static void camera_recover(void)
{
    ESP_LOGW(TAG, "камера молчит — возвращаю штатную частоту и переинициализирую");
    s_clk_div = -1;
    esp_camera_set_psram_mode(s_pdma);
    cam_clock();
    measure_capture();
}

// Снимок по запросу /capture: gaze_task пережимает текущий кадр в JPEG и отдаёт сюда
static SemaphoreHandle_t s_snap_done;
static volatile bool     s_snap_req = false;
static uint8_t          *s_snap_jpg = NULL;
static size_t            s_snap_len = 0;

// OCEC по обеим зонам; 1 — оба глаза открыты, 0 — оба закрыты, иначе -1
static int check_eyes(const uint8_t *yuv, int *closed_both)
{
    int open = 0;
    for (int i = 0; i < 2; i++) {
        float p = 0;
        vision_eye_open(yuv, CAM_W, CAM_H, s_eye_x[i], s_eye_y[i], s_eye_w, s_eye_h, &p);
        s_eye_p[i] = p;
        open += p * 100 >= s_eye_thr;
    }
    *closed_both = open == 0;
    return open == 2;
}

static void set_zones(const vision_face_t *f, float d)
{
    for (int i = 0; i < 2; i++) { s_eye_x[i] = f->eye_x[i]; s_eye_y[i] = f->eye_y[i]; }
    s_eye_d = (int)d;
    s_eye_w = (int)(d * 0.65f);                 // прямоугольник 5:3, как 40x24 у модели
    s_eye_h = s_eye_w * 3 / 5;
}

// Движение в кадре: сетка 80x60 яркостей (каждый 8-й пиксель), доля точек, изменившихся сильнее 20
// с прошлого кадра (общий сдвиг яркости — автоэкспозиция — не считаем), в ‰; *cx, *cy — центр изменившихся
// точек, -100..100 от центра кадра (глаза смотрят туда, если лица нет).
#define MOT_W 80
#define MOT_H 60
static int motion_permille(const uint8_t *yuv, uint8_t *cur, uint8_t *prev, bool *ok, int *cx, int *cy)
{
    int sc = 0, sp = 0;
    for (int y = 0; y < MOT_H; y++)
        for (int x = 0; x < MOT_W; x++) {
            uint8_t v = yuv[((y * 8 + 4) * CAM_W + x * 8 + 4) * 2];      // Y пикселя x — байт 2x
            cur[y * MOT_W + x] = v;
            sc += v; sp += prev[y * MOT_W + x];
        }
    int r = 0;
    if (*ok) {
        int dm = (sc - sp) / (MOT_W * MOT_H), cnt = 0, sx = 0, sy = 0;
        for (int i = 0; i < MOT_W * MOT_H; i++)
            if (abs(cur[i] - prev[i] - dm) > 20) { cnt++; sx += i % MOT_W; sy += i / MOT_W; }
        r = cnt * 1000 / (MOT_W * MOT_H);
        if (cnt) { *cx = (sx * 2 / cnt - MOT_W) * 100 / MOT_W; *cy = (sy * 2 / cnt - MOT_H) * 100 / MOT_H; }
    }
    memcpy(prev, cur, MOT_W * MOT_H);
    *ok = true;
    return r;
}

// Глаза-декорация (C3) по проводу: шлём этап 10 раз в секунду, принимаем "E <режим> <к/с> <память>"
#define EYES_UART  UART_NUM_1
#define EYES_TX    21
#define EYES_RX    47
#define EYES_DEAD_US (5 * 1000000LL)
static void eyes_task(void *arg)
{
    uart_config_t c = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(EYES_UART, 512, 0, 0, NULL, 0);
    uart_param_config(EYES_UART, &c);
    int swapped = -1;
    char line[48];
    int n = 0;
    for (;;) {
        if (swapped != s_eyes_swap) {
            swapped = s_eyes_swap;
            uart_set_pin(EYES_UART, swapped ? EYES_RX : EYES_TX, swapped ? EYES_TX : EYES_RX,
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            ESP_LOGI(TAG, "глаза: TX GPIO%d, RX GPIO%d", swapped ? EYES_RX : EYES_TX, swapped ? EYES_TX : EYES_RX);
        }
        if (s_eyes_reset) { s_eyes_reset = 0; uart_write_bytes(EYES_UART, "R\n", 2); }
        char out[16];
        int k = snprintf(out, sizeof(out), "S %c %d\n", s_eyes_stage, s_eyes_prog);
        uart_write_bytes(EYES_UART, out, k);
        int64_t tn = esp_timer_get_time();
        if (s_face_us && tn - s_face_us < 500000) {                       // лицо видно — следят за лицом
            k = snprintf(out, sizeof(out), "G %d %d\n", s_look_x, s_look_y);
            uart_write_bytes(EYES_UART, out, k);
        } else if (s_motion_us && tn - s_motion_us < s_mlook_ms * 1000LL) {   // иначе — за движением
            k = snprintf(out, sizeof(out), "G %d %d\n", s_mlook_x, s_mlook_y);
            uart_write_bytes(EYES_UART, out, k);
        }
        uint8_t b[64];
        int r = uart_read_bytes(EYES_UART, b, sizeof(b), pdMS_TO_TICKS(100));
        for (int i = 0; i < r; i++) {
            if (b[i] == '\n' || b[i] == '\r') {
                line[n] = 0;
                char mode[12];
                float fps;
                int heap;
                if (n && sscanf(line, "E %11s %f %d", mode, &fps, &heap) == 3) {   // остальное (лог загрузки C3) — мимо
                    snprintf(s_eyes_mode, sizeof(s_eyes_mode), "%s", mode);
                    s_eyes_fps = fps;
                    s_eyes_heap = heap;
                    s_eyes_us = esp_timer_get_time();
                }
                n = 0;
            } else if (n < (int)sizeof(line) - 1) {
                line[n++] = b[i];
            }
        }
    }
}

// ---------- наведение по USB (UART0 = CH343): кадры JPEG в кабель, смотреть на компьютере tools/usbcam.py ----------
// Команды строкой: "aim 1" — наведение (UART0 → 2 Мбит/с, журнал выключен, кадры: A5 5A 'J' 'P' + длина u32 LE + JPEG),
// "aim 0" — обратно в игру (115200, журнал снова идёт).
#define USBCAM_BAUD 2000000
static void usbcam_task(void *arg)
{
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);
    char line[32];
    int n = 0;
    bool fast = false;
    for (;;) {
        uint8_t b[32];
        int r = uart_read_bytes(UART_NUM_0, b, sizeof(b), s_aim ? 0 : pdMS_TO_TICKS(50));
        for (int i = 0; i < r; i++) {
            if (b[i] == '\n' || b[i] == '\r') {
                line[n] = 0;
                if (!strcmp(line, "aim 1")) s_aim_req = 1;
                if (!strcmp(line, "aim 0")) s_aim_req = 0;
                n = 0;
            } else if (n < (int)sizeof(line) - 1) {
                line[n++] = b[i];
            }
        }
        if (s_aim && !fast) {                      // журнал гасим, скорость поднимаем
            esp_log_level_set("*", ESP_LOG_NONE);
            vTaskDelay(pdMS_TO_TICKS(50));
            uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(200));
            uart_set_baudrate(UART_NUM_0, USBCAM_BAUD);
            fast = true;
        } else if (!s_aim && fast) {
            uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(200));
            uart_set_baudrate(UART_NUM_0, 115200);
            esp_log_level_set("*", ESP_LOG_INFO);
            fast = false;
        }
        if (s_aim && fast) {
            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb) continue;
            if (fb->format == PIXFORMAT_JPEG) {
                uint8_t hdr[8] = {0xA5, 0x5A, 'J', 'P', (uint8_t)fb->len, (uint8_t)(fb->len >> 8),
                                  (uint8_t)(fb->len >> 16), (uint8_t)(fb->len >> 24)};
                uart_write_bytes(UART_NUM_0, hdr, sizeof(hdr));
                uart_write_bytes(UART_NUM_0, fb->buf, fb->len);
            }
            esp_camera_fb_return(fb);
        }
    }
}

// ---------- подсветка лица: ШИМ на GPIO14 (LEDC таймер 1, канал 1 — таймер 0 занят XCLK камеры) ----------
static void bl_task(void *arg)
{
    int hz = s_bl_hz;
    ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
                              .timer_num = LEDC_TIMER_1, .freq_hz = hz, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&t);
    ledc_channel_config_t c = { .gpio_num = BL_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1,
                                .timer_sel = LEDC_TIMER_1, .duty = s_bl_inv ? 1023 : 0, .hpoint = 0 };
    ledc_channel_config(&c);
    ESP_LOGI(TAG, "подсветка: GPIO%d, %d Гц", BL_GPIO, hz);
    const int dt = 20;
    for (;;) {
        if (s_bl_hz != hz) { hz = s_bl_hz; ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_1, hz); }
        int64_t now = esp_timer_get_time();
        if (!WHITE_ON()) s_bl_caught = 0;
        else if (!s_bl_caught && (s_has_face || (s_motion_us && now - s_motion_us < 300000))) {
            s_bl_caught = 1;
            ESP_LOGI(TAG, "подсветка: поймали лицо/движение — до %d%%", s_bl_hi);
        }
        float target = s_bl_manual >= 0 ? s_bl_manual : (!WHITE_ON() ? 0 : (s_bl_caught ? s_bl_hi : s_bl_lo));
        float step = s_bl_spd * dt / 1000.0f;
        float cur = s_bl_cur;
        if (cur < target) cur = fminf(target, cur + step);
        else if (cur > target) cur = fmaxf(target, cur - step);
        s_bl_cur = cur;
        uint32_t duty = (uint32_t)lroundf(cur * 1023.0f / 100.0f);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, s_bl_inv ? 1023 - duty : duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        vTaskDelay(pdMS_TO_TICKS(dt));
    }
}

static bool eyes_alive(void) { return s_eyes_us && esp_timer_get_time() - s_eyes_us < EYES_DEAD_US; }

static void cam_clock(void);
static bool measure_capture(void);
static void aim_apply(int on)
{
    camera_config_t c = s_cam_cfg;
    if (on) { c.pixel_format = PIXFORMAT_JPEG; c.jpeg_quality = 15; c.fb_count = 2; }
    esp_err_t e = esp_camera_reconfigure(&c);
    sensor_t *sn = esp_camera_sensor_get();
    if (on && sn) { sn->set_vflip(sn, s_flip); sn->set_hmirror(sn, s_flip); }
    if (!on) { cam_clock(); measure_capture(); }
    s_aim = on;
    ESP_LOGI(TAG, "наведение %s: %s", on ? "ВКЛ (JPEG, :81/stream)" : "выкл (анализ снова идёт)", esp_err_to_name(e));
}

static void gaze_task(void *arg)
{
    uint8_t *rgb  = heap_caps_aligned_alloc(16, CAM_W * CAM_H * 2, MALLOC_CAP_SPIRAM);   // FULL 1 — полный кадр
    uint8_t *prev = heap_caps_malloc(2 * ZONE_PREV, MALLOC_CAP_SPIRAM);
    uint8_t *mot  = heap_caps_malloc(2 * MOT_W * MOT_H, MALLOC_CAP_SPIRAM);   // сетка движения: текущая + прошлая
    if (!rgb || !prev || !mot) { ESP_LOGE(TAG, "нет памяти под анализ"); vTaskDelete(NULL); }
    bool mot_ok = false;
    vision_init();
    measure_capture();

    int64_t good_since = 0, face_seen = 0, lock_start = 0, break_start = 0, next_check = 0, last_log = 0;
    int     frames = 0, stalls = 0;
    bool    face_missing = false;
    int64_t fps_t0 = esp_timer_get_time();

    for (;;) {
        if (s_aim_req >= 0) { int r = s_aim_req; s_aim_req = -1; if (r != s_aim) aim_apply(r); }
        if (s_aim) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }   // наведение: кадры забирает поток
        camera_requests();
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            if (++stalls >= 2) { camera_recover(); stalls = 0; }
            continue;
        }
        stalls = 0;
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
        const uint8_t *yuv = fb->buf;
        int64_t t0 = esp_timer_get_time(), now = t0;
        int mcx = 0, mcy = 0;
        s_motion = motion_permille(yuv, mot, mot + MOT_W * MOT_H, &mot_ok, &mcx, &mcy);
        if (s_motion >= s_motion_min) {
            if (now - s_motion_us > s_mlook_ms * 1000LL) { s_mlook_x = s_look_mx ? -mcx : mcx; s_mlook_y = mcy; }
            else {                                      // сглаживаем: центр движения скачет от кадра к кадру
                s_mlook_x = (s_mlook_x + (s_look_mx ? -mcx : mcx)) / 2;
                s_mlook_y = (s_mlook_y + mcy) / 2;
            }
            s_motion_us = now;
        }

        // лицо: в ожидании — каждый кадр, в захвате — раз в s_face_check_ms (и подряд, пока не найдётся)
        int has = -1;                                   // -1 — не искали
        vision_face_t f;
        int64_t t1 = t0;
        if (s_gaze != G_LOCK || now >= next_check || face_missing) {
            int mode = s_face_full;
            int full = mode == 1;
            if (full) vision_yuv_full(yuv, CAM_W, CAM_H, rgb);
            else      vision_yuv_half(yuv, CAM_W, CAM_H, rgb);
            t1 = esp_timer_get_time();
            has = full ? vision_face(rgb, CAM_W, CAM_H, &f) : vision_face(rgb, AN_W, AN_H, &f);
            if (!has && mode == 2) {                    // близко не нашли — может, стоит далеко: полный кадр
                full = 1;
                vision_yuv_full(yuv, CAM_W, CAM_H, rgb);
                has = vision_face(rgb, CAM_W, CAM_H, &f);
            }
            if (has && full) {
                s_face = f; face_seen = now; s_face_us = now;
            } else if (has) {                           // координаты копии → координаты полного кадра
                f.x *= 2; f.y *= 2; f.w *= 2; f.h *= 2; f.nose_x *= 2; f.nose_y *= 2;
                for (int i = 0; i < 2; i++) { f.eye_x[i] *= 2; f.eye_y[i] *= 2; }
                s_face = f; face_seen = now; s_face_us = now;
            }
            s_has_face = has;
        }
        int64_t t2 = esp_timer_get_time();

        const char *why = NULL;                         // NULL — всё хорошо
        if (s_gaze != G_LOCK) {
            if (has == 1) {
                float ex = f.eye_x[1] - f.eye_x[0], ey = f.eye_y[1] - f.eye_y[0];
                float d  = sqrtf(ex * ex + ey * ey);
                float mx = (f.eye_x[0] + f.eye_x[1]) * 0.5f;
                set_zones(&f, d);
                if      (d < s_min_eye_d)                                 why = "too far";
                else if (fabsf(mx - CAM_W / 2) > CAM_W * s_zone / 100)    why = "not centered";
            } else {
                why = "no face";
            }
            if (!why && !WHITE_ON()) why = "no white";  // без белого света глаза следят, но захвата нет
            s_jerk[0] = s_jerk[1] = 0;
        } else {
            if (has == 1) {
                face_missing = false;
                next_check = now + s_face_check_ms * 1000LL;
                float mx = (f.eye_x[0] + f.eye_x[1]) * 0.5f, my = (f.eye_y[0] + f.eye_y[1]) * 0.5f;
                float zx = (s_eye_x[0] + s_eye_x[1]) * 0.5f, zy = (s_eye_y[0] + s_eye_y[1]) * 0.5f;
                float shift = hypotf(mx - zx, my - zy);   // от места, где лицо поймали (зоны не двигаем)
                if (shift > s_eye_d * s_shift_max / 100.0f) why = "moved";
            } else if (has == 0) {
                face_missing = true;
                if ((now - face_seen) / 1000 > s_lost_ms) why = "left";
            }
            if (!why && !WHITE_ON()) why = "white off";
            s_jerk[0] = s_jerk[1] = 0;
        }
        // куда смотреть глазам: середина между глаз лица, -100..100 (GMX 1 — зеркально: человек слева в кадре
        // стоит справа от глаз, если смотреть на них)
        if (has == 1) {
            float mx = (f.eye_x[0] + f.eye_x[1]) * 0.5f, my = (f.eye_y[0] + f.eye_y[1]) * 0.5f;
            int gx = (int)((mx - CAM_W / 2) * 200 / CAM_W), gy = (int)((my - CAM_H / 2) * 200 / CAM_H);
            s_look_x = s_look_mx ? -gx : gx;
            s_look_y = gy;
        }
        int64_t t3 = esp_timer_get_time();
        esp_camera_fb_return(fb);

        if (has >= 0) { s_t_conv = (int)((t1 - t0) / 1000); s_t_face = (int)((t2 - t1) / 1000); }
        s_t_eyes = (int)((t3 - t2) / 1000);
        snprintf(s_why, sizeof(s_why), "%s", why ? why : "");

        switch (s_gaze) {
        case G_IDLE:
            if (!why) {
                if (!good_since) good_since = now;
                if ((now - good_since) / 1000 >= s_lock_ms) {
                    lock_start = now;
                    next_check = now + s_face_check_ms * 1000LL;
                    face_missing = false;
                    s_lock_total_ms = 0;
                    set_gaze(G_LOCK, "locked");
                }
            } else if (!(has == 0 && s_face_us && (now - s_face_us) / 1000 < s_lost_ms)) {
                good_since = 0;                         // детектор пропустил кадр — не сбрасываем, остальное — заново
            }
            break;
        case G_LOCK:
            s_lock_total_ms = (int)((now - lock_start) / 1000);
            if (s_lock_total_ms > s_best_ms) s_best_ms = s_lock_total_ms;
            if (why) { set_gaze(G_BREAK, why); break_start = now; }
            break;
        case G_BREAK:
            good_since = 0;
            if ((now - break_start) / 1000 >= BREAK_MS) set_gaze(G_IDLE, "ready");
            break;
        }

        // этап для глаз-декорации
        if (s_finish_ms > 0 && s_gaze == G_LOCK && s_lock_total_ms >= s_finish_ms) s_finished = 1;
        char st = s_finished                                                ? 'D'
                : (s_gaze == G_LOCK && s_lock_total_ms >= s_spiral_ms)      ? 'L'
                : (s_gaze == G_LOCK || (s_face_us && now - s_face_us < 1000000)) ? 'F'
                : (s_motion_us && now - s_motion_us < s_motion_hold * 1000LL) ? 'M' : 'N';
        s_eyes_stage = s_eyes_manual ? s_eyes_manual : st;
        static int runes_sent = 0;                      // одна команда рунам на захват
        if (s_gaze != G_LOCK) runes_sent = 0;
        else if (st == 'L' && !runes_sent && WHITE_ON()) { runes_sent = 1; s_runes_fire = 1; }
        s_eyes_prog  = s_gaze != G_LOCK ? 0 : s_spiral_ms <= 0 ? 100
                     : (s_lock_total_ms >= s_spiral_ms ? 100 : s_lock_total_ms * 100 / s_spiral_ms);

        if (++frames == 10) {
            int64_t t = esp_timer_get_time();
            s_an_fps = 10.0f * 1e6f / (float)(t - fps_t0);
            fps_t0 = t;
            frames = 0;
        }
        if ((now - last_log) / 1000 >= 200) {          // строка в порт 5 раз в секунду
            last_log = now;
            printf("RUNES %s %.1fs | face %c eyes %3d/%3d%% jerk %2d/%2d bl %d | %s | mot %d | EYES %c %s %.0f | %.1f fps conv %d face %d eyes %d\n",
                   GAZE_NAME[s_gaze], s_gaze == G_LOCK ? s_lock_total_ms / 1000.0 : 0.0,
                   has < 0 ? '.' : has ? 'Y' : 'n', (int)(s_eye_p[0] * 100), (int)(s_eye_p[1] * 100),
                   s_jerk[0], s_jerk[1], s_blinks, why ? why : "ok", s_motion,
                   s_eyes_stage, eyes_alive() ? s_eyes_mode : "dead", s_eyes_fps,
                   s_an_fps, s_t_conv, s_t_face, s_t_eyes);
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
    char buf[1200];
    vision_face_t f = s_face;
    snprintf(buf, sizeof(buf),
        "{\"gaze\":\"%s\",\"reason\":\"%s\",\"why\":\"%s\",\"face\":%d,\"box\":[%d,%d,%d,%d],"
        "\"eyes\":[[%d,%d,%.2f],[%d,%d,%.2f]],\"zone\":[%d,%d],\"eyeD\":%d,\"jerk\":[%d,%d],\"blinks\":%d,"
        "\"lockMs\":%d,\"bestMs\":%d,\"fps\":%.1f,\"w\":%d,\"h\":%d,"
        "\"lim\":{\"zone\":%d,\"minEye\":%d,\"thr\":%d,\"jerk\":%d,\"check\":%d,\"shift\":%d},"
        "\"tConv\":%d,\"tFace\":%d,\"tEyes\":%d,\"capFps\":%.1f,\"capBad\":%d,\"clk\":%d,\"pdma\":%d,\"bjerk\":%d,"
        "\"flip\":%d,\"motion\":%d,\"motionMin\":%d,\"stage\":\"%c\",\"manual\":%d,\"finished\":%d,"
        "\"eyesMode\":\"%s\",\"eyesFps\":%.1f,\"eyesHeap\":%d,\"eyesAlive\":%d,"
        "\"white\":%d,\"seedOn\":%d,\"bl\":%.0f,\"blCaught\":%d,\"blManual\":%d,\"blLo\":%d,\"blHi\":%d}",
        GAZE_NAME[s_gaze], s_reason, s_why, s_has_face, f.x, f.y, f.w, f.h,
        s_eye_x[0], s_eye_y[0], s_eye_p[0], s_eye_x[1], s_eye_y[1], s_eye_p[1],
        s_eye_w, s_eye_h, s_eye_d, s_jerk[0], s_jerk[1], s_blinks,
        s_gaze == G_LOCK ? s_lock_total_ms : 0, s_best_ms, s_an_fps, CAM_W, CAM_H,
        s_zone, s_min_eye_d, s_eye_thr, s_jerk_max, s_face_check_ms, s_shift_max,
        s_t_conv, s_t_face, s_t_eyes, s_cap_fps, s_cap_bad, s_clk_div, s_pdma, s_blink_jerk,
        s_flip, s_motion, s_motion_min, s_eyes_stage, s_eyes_manual != 0, s_finished,
        s_eyes_mode, s_eyes_fps, s_eyes_heap, eyes_alive(),
        s_white, s_seed_on, s_bl_cur, s_bl_caught, s_bl_manual, s_bl_lo, s_bl_hi);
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
        "<div id=m style='padding:0 8px 8px;font-family:monospace;line-height:1.6'></div>"
        "<div style='padding:0 8px;color:#888'><a style=color:#8af href=/capture target=_blank>снимок</a></div>"
        "<script>"
        "var W={'no face':'нет лица','no white':'нет белого света','white off':'белый погас','too far':'подойди ближе','not centered':'встань по центру','eyes closed':'открой глаза',"
        "'blink':'моргнул','jerk':'дёрнулся','moved':'сдвинулся','left':'ушёл','locked':''};"
        "function t(){fetch('/api/status').then(r=>r.json()).then(d=>{"
        "var st=d.gaze=='LOCK'?'<b style=color:#4f4>ВЗГЛЯД ПОЙМАН</b>':"
        "d.gaze=='break'?'<b style=color:#f44>СОРВАЛСЯ: '+(W[d.reason]||d.reason)+'</b>':"
        "'<b style=color:#aaa>ждём взгляд</b>'+(d.why?' — '+(W[d.why]||d.why):'');"
        "s.innerHTML=st;"
        "m.innerHTML='лицо: '+(d.face?'да, '+d.box[2]+'×'+d.box[3]+' px, межглазье '+d.eyeD+' px, зона глаза '+d.zone[0]+'×'+d.zone[1]:'нет')+"
        "'<br>глаза: '+Math.round(d.eyes[0][2]*100)+'% / '+Math.round(d.eyes[1][2]*100)+'% (открыт от '+d.lim.thr+'%), моргания '+d.blinks+"
        "'<br>рывок: '+d.jerk[0]+' / '+d.jerk[1]+' (моргание от '+d.bjerk+' + глаз закрыт, срыв от '+d.lim.jerk+')'+"
        "'<br>анализ '+d.fps.toFixed(1)+' к/с: кадр '+d.tConv+' + лицо '+d.tFace+' + глаза '+d.tEyes+' мс'+"
        "'<br>камера '+d.capFps.toFixed(1)+' к/с'+(d.capBad?', битых '+d.capBad:'')+', CLK '+(d.clk<0?'штатно':d.clk)+', PDMA '+d.pdma+(d.flip?', 180°':'')+"
        "'<br>движение '+d.motion+'‰ (от '+d.motionMin+'), глазам: '+d.stage+(d.manual?' (вручную)':'')+(d.finished?' ФИНИШ':'')+"
        "', глаза: '+(d.eyesAlive?d.eyesMode+' '+d.eyesFps.toFixed(0)+' к/с':'<b style=color:#f44>не отвечают</b>');"
        "o.textContent=(d.lockMs/1000).toFixed(1);r.textContent=(d.bestMs/1000).toFixed(1);"
        "}).catch(()=>{}).finally(()=>setTimeout(t,200))}t()</script>";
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

#define PART_BOUNDARY "123456789000000000000987654321"
static esp_err_t h_stream(httpd_req_t *req)
{
    if (!s_aim) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "aim mode off");
    httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" PART_BOUNDARY);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char part[128];
    while (s_aim) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        if (fb->format != PIXFORMAT_JPEG) { esp_camera_fb_return(fb); vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        int n = snprintf(part, sizeof(part), "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                         (unsigned)fb->len);
        esp_err_t r = httpd_resp_send_chunk(req, part, n);
        if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        esp_camera_fb_return(fb);
        if (r != ESP_OK) break;
    }
    return ESP_OK;
}

// /aim — включить наведение и показать поток с перекрестием; /aim?off — вернуть игру
static esp_err_t h_aim(httpd_req_t *req)
{
    char q[16] = "";
    httpd_req_get_url_query_str(req, q, sizeof(q));
    if (strstr(q, "off")) {
        s_aim_req = 0;
        httpd_resp_set_type(req, "text/html");
        return httpd_resp_sendstr(req, "<meta charset=utf-8><body style='background:#111;color:#ddd;font-family:sans-serif'>"
                                       "<h2>Наведение выключено — камера снова в игре</h2><a style=color:#8af href=/aim>включить снова</a>");
    }
    s_aim_req = 1;
    static const char page[] =
        "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
        "<title>Наведение камеры</title><body style='margin:0;background:#111;color:#ddd;font-family:sans-serif'>"
        "<div style='padding:8px'>Наведение: живое видео, анализ на паузе. "
        "<a style='color:#fff;background:#a33;padding:4px 10px;text-decoration:none' href='/aim?off'>Готово — вернуть игру</a></div>"
        "<div style='position:relative;max-width:960px'>"
        "<img id=v style='width:100%;display:block'>"
        // перекрестие и зона, где должна быть середина между глаз (ZONE ±30% ширины от центра)
        "<div style='position:absolute;left:50%;top:0;bottom:0;border-left:1px solid #0f0'></div>"
        "<div style='position:absolute;top:50%;left:0;right:0;border-top:1px solid #0f0'></div>"
        "<div style='position:absolute;left:20%;right:20%;top:0;bottom:0;border-left:1px dashed #ff0;border-right:1px dashed #ff0'></div>"
        "</div><div style='padding:8px;color:#888'>зелёный крест — центр кадра; жёлтые линии — зона, где должно быть лицо</div>"
        "<script>setTimeout(()=>{v.src='//'+location.hostname+':81/stream'},1500)</script>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, sizeof(page) - 1);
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
            { .uri = "/aim",     .method = HTTP_GET,  .handler = h_aim },
        };
        for (size_t i = 0; i < sizeof(u) / sizeof(u[0]); i++) httpd_register_uri_handler(srv, &u[i]);
    }
    // :81 — живой поток для наведения (отдельный сервер, чтобы видео не блокировало страницу)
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
        esp_mqtt_client_subscribe(s_mqtt, EYES_BASE "cmd", 0);
        esp_mqtt_client_subscribe(s_mqtt, BL_TOPIC_HUE, 0);
        esp_mqtt_client_subscribe(s_mqtt, BL_TOPIC_SEED, 0);
        esp_mqtt_client_publish(s_mqtt, TOPIC_BASE "buttons",
            "ResetBest:" TOPIC_BASE "cmd:BEST 0|Finish:" TOPIC_BASE "cmd:FINISH 1|FinishReset:" TOPIC_BASE "cmd:FINISH 0", 0, 0, 1);
        esp_mqtt_client_publish(s_mqtt, EYES_BASE "buttons",
            "Sleep:" EYES_BASE "cmd:N|Search:" EYES_BASE "cmd:M|Stare:" EYES_BASE "cmd:F|Spiral:" EYES_BASE "cmd:L|"
            "Demon:" EYES_BASE "cmd:D|Auto:" EYES_BASE "cmd:AUTO", 0, 0, 1);
    } else if (id == MQTT_EVENT_DATA) {
        char cmd[32];
        int n = ev->data_len < (int)sizeof(cmd) - 1 ? ev->data_len : (int)sizeof(cmd) - 1;
        memcpy(cmd, ev->data, n);
        cmd[n] = 0;
        if (ev->topic_len == (int)strlen(BL_TOPIC_HUE) && !memcmp(ev->topic, BL_TOPIC_HUE, ev->topic_len)) {
            int r = 0, g = 0, b = 0;
            sscanf(cmd, "%d,%d,%d", &r, &g, &b);
            int w = r >= 200 && g >= 200 && b >= 200;
            if (w != s_white) ESP_LOGI(TAG, "семя: %s (%d,%d,%d)", w ? "БЕЛЫЙ — подсветка" : "не белый", r, g, b);
            s_white = w;
            return;
        }
        if (ev->topic_len == (int)strlen(BL_TOPIC_SEED) && !memcmp(ev->topic, BL_TOPIC_SEED, ev->topic_len)) {
            int on = !strcmp(cmd, "ON");
            if (on != s_seed_on) ESP_LOGI(TAG, "семя %s", on ? "на стенде" : "снято со стенда");
            s_seed_on = on;
            return;
        }
        if (ev->topic_len == (int)strlen(EYES_BASE "cmd") && !memcmp(ev->topic, EYES_BASE "cmd", ev->topic_len)) {
            // глаза: N|M|F|L|D — этап вручную, AUTO — автоматика, R — сброс финиша
            if (!strcmp(cmd, "AUTO"))                         s_eyes_manual = 0;
            else if (cmd[0] == 'R')                           { s_finished = 0; s_eyes_manual = 0; s_eyes_reset = 1; }
            else if (cmd[0] && !cmd[1] && strchr("NMFLD", cmd[0])) s_eyes_manual = cmd[0];
            ESP_LOGI(TAG, "глаза cmd %s", cmd);
            return;
        }
        // "ИМЯ число": см. шапку файла
        static const struct { const char *k; volatile int *v; int lo, hi; } P[] = {
            {"LOCK", &s_lock_ms, 0, 5000}, {"ZONE", &s_zone, 5, 50}, {"MINEYE", &s_min_eye_d, 4, 300},
            {"THR", &s_eye_thr, 1, 99}, {"BLINK", &s_blink_frames, 1, 10}, {"JERK", &s_jerk_max, 1, 255},
            {"CHECK", &s_face_check_ms, 0, 10000}, {"SHIFT", &s_shift_max, 5, 300}, {"BEST", &s_best_ms, 0, 0},
            {"BJERK", &s_blink_jerk, 1, 255}, {"CLK", &s_clk_req, 0, 8}, {"PDMA", &s_pdma_req, 0, 1},
            {"FLIP", &s_flip_req, 0, 1}, {"AIM", &s_aim_req, 0, 1}, {"ESWAP", &s_eyes_swap, 0, 1}, {"GMX", &s_look_mx, 0, 1}, {"FULL", &s_face_full, 0, 2}, {"LOST", &s_lost_ms, 100, 5000}, {"MLOOK", &s_mlook_ms, 0, 60000}, {"MOTION", &s_motion_min, 1, 1000}, {"MHOLD", &s_motion_hold, 0, 600000},
            {"BL", &s_bl_manual, -1, 100}, {"BLLO", &s_bl_lo, 0, 100}, {"BLHI", &s_bl_hi, 0, 100},
            {"BLSPD", &s_bl_spd, 1, 1000}, {"BLINV", &s_bl_inv, 0, 1}, {"BLHZ", &s_bl_hz, 100, 40000},
            {"SPIRAL", &s_spiral_ms, 0, 600000}, {"FINISH", &s_finished, 0, 1}, {"FINMS", &s_finish_ms, 0, 3600000},
        };
        char *sp = strchr(cmd, ' ');
        if (sp) {
            *sp = 0;
            const char *a = sp + 1;
            if (!strcmp(cmd, "EYES")) {                     // EYES N|M|F|L|D — этап вручную, R — сброс финиша, AUTO
                if (!strcmp(a, "AUTO"))                      s_eyes_manual = 0;
                else if (a[0] == 'R')                        { s_finished = 0; s_eyes_manual = 0; s_eyes_reset = 1; }
                else if (a[0] && strchr("NMFLD", a[0]))      s_eyes_manual = a[0];
                ESP_LOGI(TAG, "cmd EYES %s", a);
                return;
            }
            if (!strcmp(cmd, "FINISH") && atoi(a) == 0) s_eyes_reset = 1;   // сброс финиша — и глазам
            int v = atoi(a);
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

    xTaskCreatePinnedToCoreWithCaps(eyes_task, "eyes", 4096, NULL, 2, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    xTaskCreatePinnedToCoreWithCaps(bl_task, "bl", 3072, NULL, 2, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    xTaskCreatePinnedToCoreWithCaps(usbcam_task, "usbcam", 4096, NULL, 2, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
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
        if (cam) snprintf(info, sizeof(info), "%s %.1fs best %.0fs | face %s eyes %d/%d%% jerk %d/%d | an %.0f cam %.0ffps | %s",
                          GAZE_NAME[s_gaze], s_gaze == G_LOCK ? s_lock_total_ms / 1000.0 : 0.0, s_best_ms / 1000.0,
                          s_has_face ? "yes" : "no", (int)(s_eye_p[0] * 100), (int)(s_eye_p[1] * 100),
                          s_jerk[0], s_jerk[1], s_an_fps, s_cap_fps, s_ip);
        else     snprintf(info, sizeof(info), "CAMERA NOT FOUND | http://%s/", s_ip);
        pub("state", s_gaze == G_LOCK ? "ON" : "OFF", 0);
        pub("info", info, 0);
        pub("gaze", s_gaze == G_LOCK ? "1" : "0", 1);
        if (s_runes_fire) { s_runes_fire = 0; pub("runes", "ON", 0); ESP_LOGI(TAG, "захват при белом — руны ON"); }
        if (xEventGroupGetBits(s_ev) & MQTT_UP) {          // глаза — отдельным устройством в хабе
            char ey[128];
            bool alive = eyes_alive();
            esp_mqtt_client_publish(s_mqtt, EYES_BASE "state", alive ? s_eyes_mode : "dead", 0, 0, 0);
            if (alive) snprintf(ey, sizeof(ey), "%s | этап %c%s | %.0f fps | ram %dk", s_eyes_mode, s_eyes_stage,
                                s_eyes_manual ? " (вручную)" : "", s_eyes_fps, s_eyes_heap / 1024);
            else       snprintf(ey, sizeof(ey), "dead | этап %c | нет ответа по проводу", s_eyes_stage);
            esp_mqtt_client_publish(s_mqtt, EYES_BASE "info", ey, 0, 0, 0);
        }
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            char r[8];
            snprintf(r, sizeof(r), "%d", ap.rssi);
            pub("rssi", r, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

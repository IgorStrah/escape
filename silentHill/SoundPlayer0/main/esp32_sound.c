// ======================= main.c =======================
// SD + Web UI + MP3 (Helix) -> I2S stereo
// Volume control in percent (0..100)
// + Tone(1..8kHz)->MUX trigger with:
//   - valid tone duration: >100 ms
//   - require silence (no tone) >=100 ms BEFORE tone start
//   - after trigger: disable recognition for (delay_ms + hold_ms), hold_ms = tone_ms * 10
//   - NEW: delay between valid tone end and MUX switching (default 500 ms, adjustable)
// + SD card formatting capability
// + MQTT: state/track/info/buttons/cmd
//   Команды: START, STOP, RESET, P_LV, P_RU, P_EN, VOL+, VOL-
//   Автозапуск start.mp3 после окончания start0/start1/start2
// ESP-IDF v5.5.x
// ======================================================
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdbool.h>
#include <inttypes.h>
#include <errno.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_ota_ops.h"

#include "esp_wifi.h"
#include "esp_http_server.h"
#include "sh_ota.h"
#include "mqtt_client.h"          // +MQTT

#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"
#include "esp_vfs_fat.h"
#include "ff.h"

#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_timer.h"

// Helix MP3
#include "mp3dec.h"

static const char *TAG = "SD_WEB_AUDIO2";

// ---------------- CONFIG ----------------
#define WIFI_SSID "weasgley"
#define WIFI_PASS "weasgley123"

// +MQTT
#define MQTT_BROKER_URI  "mqtt://quest-hub.local:1883"
#define DEVICE_TYPE      "player"
#define DEVICE_NAME      "room0"

#define MOUNT_POINT "/sdcard"

// SDMMC pins (1-bit)
#define SD_PIN_CLK  39
#define SD_PIN_CMD  38
#define SD_PIN_D0   40

// I2S pins
#define I2S_BCLK   GPIO_NUM_15
#define I2S_WS     GPIO_NUM_16
#define I2S_DOUT   GPIO_NUM_17

// I2S defaults (will be reconfigured to MP3 sample rate when known)
#define DEFAULT_SAMPLE_RATE 44100

// Web
#define MAX_URI_HANDLERS 20

// Audio task
#define AUDIO_TASK_STACK   (20 * 1024)
#define AUDIO_TASK_PRIO    15
#define AUDIO_READ_CHUNK   (8 * 1024)

// ---------------- MUX (address lines) ----------------
// S0/S1/S2 -> GPIO 5/6/7
#define MUX_S0   GPIO_NUM_5
#define MUX_S1   GPIO_NUM_6
#define MUX_S2   GPIO_NUM_7

// NEW: S3 wired to GPIO4 (allows 0..15)
#define MUX_S3   GPIO_NUM_4

// Optional INH/EN if wired, else -1.
#define MUX_INH  (-1)

// NEW: "Neutral" channel is 9th (index 9 => bits 1001)
#define MUX_NEUTRAL_CH  9

// NEW: delay between tone end and actual mux switching
#define MUX_SWITCH_DELAY_DEFAULT_MS  400
static volatile int g_mux_switch_delay_ms = MUX_SWITCH_DELAY_DEFAULT_MS;

// ---------------- Tone rules ----------------
#define TONE_MIN_MS_STRICT       100   // valid only if duration > 100 ms
#define TONE_SILENCE_BEFORE_MS   100   // require >=100 ms of "no tone" before tone start

// ---------------- +MQTT: autoplay after startN ----------------
// После окончания любого из этих файлов автоматически запускается start.mp3
#define AUTOPLAY_AFTER_FILE  "start.mp3"
static const char* AUTOSTART_FILES[] = { "start0.mp3", "start1.mp3", "start2.mp3", NULL };
static volatile bool g_autoplay_start_pending = false;

// ---------------- GLOBALS ----------------
static httpd_handle_t     g_http   = NULL;
static sdmmc_card_t      *g_card   = NULL;
static EventGroupHandle_t s_wifi_ev = NULL;

#define WIFI_CONNECTED_BIT BIT0

static i2s_chan_handle_t g_i2s_tx = NULL;

// +MQTT
static esp_mqtt_client_handle_t g_mqtt_client = NULL;
static char topic_state[96];
static char topic_track[96];
static char topic_buttons[96];
static char topic_cmd[96];
static char topic_info[96];
static int64_t g_last_heartbeat_us = 0;
#define HEARTBEAT_INTERVAL_MS 5000

// текущий воспроизводимый файл (имя относительное)
static char g_current_file[64] = "";

// playback control
static TaskHandle_t  g_play_task = NULL;
static volatile bool g_play_run  = false;

// volume percent (0..100)
static volatile int  g_vol_pct   = 20;   // хранится в NVS ("player"/"vol"), меняется VOL+/VOL-/веб

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_US — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_US (5LL * 60LL * 1000000LL)
static volatile bool g_ota_pending = false;

// MUX pulse control
static volatile int      g_mux_cur_ch = MUX_NEUTRAL_CH;
static volatile int64_t  g_mux_until_us = 0;   // esp_timer_get_time() deadline

// Pending (delayed) MUX trigger
static volatile bool     g_mux_pending = false;
static volatile int      g_mux_pending_ch = MUX_NEUTRAL_CH;
static volatile int      g_mux_pending_hold_ms = 0;
static volatile int64_t  g_mux_pending_start_us = 0;

// Recognition suspend (to avoid false triggers during delay+hold)
static volatile int64_t  g_recog_suspend_until_us = 0;

// ---------------- UTILS ----------------

// ======================= 1..8 kHz tone detector (Goertzel, LEFT channel) =======================
typedef struct {
    int sample_rate;
    int N;                 // block size
    int hop;               // advance per update (N)
    int targets_hz[8];     // 1000..8000
    int32_t coeff_q14[8];  // 2*cos(w) in Q14

    // Goertzel state per bin
    int32_t s1[8];
    int32_t s2[8];

    int filled;

    // state machine
    int active_bin;            // 0..7 or -1
    int64_t active_samples;    // duration in samples (left channel samples)
    bool active_valid_started; // started after enough silence
    int64_t silence_samples;   // consecutive "no tone" samples

    // thresholds
    uint32_t pwr_abs_th;
    uint32_t dom_ratio_q8;
} tone8k_det_t;

static inline int32_t q14_from_float(float x) { return (int32_t)(x * 16384.0f + (x >= 0 ? 0.5f : -0.5f)); }

static void tone_det_init(tone8k_det_t *d, int fs, int N)
{
    memset(d, 0, sizeof(*d));
    d->sample_rate = fs;
    d->N = N;
    d->hop = N;
    d->active_bin = -1;
    d->active_valid_started = false;
    d->silence_samples = 0;

    for (int i = 0; i < 8; i++) d->targets_hz[i] = (i + 1) * 1000;

    // Conservative defaults; tune with real PCM levels
    d->pwr_abs_th   = 5000000u; // start point
    d->dom_ratio_q8 = 384;       // ~2.0x in Q8

    for (int i = 0; i < 8; i++) {
        float w = 2.0f * 3.1415926535f * (float)d->targets_hz[i] / (float)fs;
        float c = 2.0f * cosf(w);
        d->coeff_q14[i] = q14_from_float(c);
    }
}

static inline void tone_det_reset_runtime(tone8k_det_t *d)
{
    if (!d) return;
    memset(d->s1, 0, sizeof(d->s1));
    memset(d->s2, 0, sizeof(d->s2));
    d->filled = 0;
    d->active_bin = -1;
    d->active_samples = 0;
    d->active_valid_started = false;
    d->silence_samples = 0;
}

static inline void tone_det_push_sample(tone8k_det_t *d, int16_t x)
{
    int32_t in = (int32_t)x;
    for (int i = 0; i < 8; i++) {
        int32_t s0 = in + (int32_t)(( (int64_t)d->coeff_q14[i] * (int64_t)d->s1[i]) >> 14) - d->s2[i];
        d->s2[i] = d->s1[i];
        d->s1[i] = s0;
    }
    d->filled++;
}

static inline void tone_det_finish_block(tone8k_det_t *d, uint32_t pwr_out[8])
{
    for (int i = 0; i < 8; i++) {
        int64_t s1 = d->s1[i];
        int64_t s2 = d->s2[i];
        int64_t term = ( (int64_t)d->coeff_q14[i] * s1 * s2 ) >> 14;
        int64_t p = (s1*s1) + (s2*s2) - term;
        if (p < 0) p = 0;
        if (p > 0xFFFFFFFFLL) p = 0xFFFFFFFFLL;
        pwr_out[i] = (uint32_t)p;

        d->s1[i] = 0;
        d->s2[i] = 0;
    }
    d->filled = 0;
}

static inline int tone_det_classify(const tone8k_det_t *d, const uint32_t p[8])
{
    int best = 0;
    uint32_t pbest = p[0];
    uint64_t sum = p[0];
    for (int i = 1; i < 8; i++) {
        sum += p[i];
        if (p[i] > pbest) { pbest = p[i]; best = i; }
    }

    if (pbest < d->pwr_abs_th) return -1;

    uint32_t prest = (uint32_t)((sum - pbest) / 7u);
    uint32_t ratio_q8 = (uint32_t)(((uint64_t)pbest << 8) / (uint64_t)(prest + 1u));
    if (ratio_q8 < d->dom_ratio_q8) return -1;

    return best;
}

// ---------------- MUX CONTROL ----------------
static void mux_apply_channel_bits(int ch)
{
    gpio_set_level(MUX_S0, (ch >> 0) & 1);
    gpio_set_level(MUX_S1, (ch >> 1) & 1);
    gpio_set_level(MUX_S2, (ch >> 2) & 1);
    gpio_set_level(MUX_S3, (ch >> 3) & 1);
}

static void mux_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << (int)MUX_S0) | (1ULL << (int)MUX_S1) | (1ULL << (int)MUX_S2) | (1ULL << (int)MUX_S3),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    if (MUX_INH >= 0) {
        gpio_config_t inh = {
            .pin_bit_mask = (1ULL << (uint32_t)MUX_INH),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = 0,
            .pull_down_en = 0,
            .intr_type = GPIO_INTR_DISABLE
        };
        ESP_ERROR_CHECK(gpio_config(&inh));
        gpio_set_level((gpio_num_t)MUX_INH, 0);
    }

    g_mux_cur_ch = MUX_NEUTRAL_CH;
    g_mux_until_us = 0;
    g_mux_pending = false;
    mux_apply_channel_bits(g_mux_cur_ch);
}

static inline void mux_set_channel(int ch)
{
    ch &= 0x0F; // 0..15
    g_mux_cur_ch = ch;
    mux_apply_channel_bits(ch);
}

static inline void mux_set_neutral(void)
{
    if (MUX_INH >= 0) {
        gpio_set_level((gpio_num_t)MUX_INH, 1);
        g_mux_cur_ch = MUX_NEUTRAL_CH;
        return;
    }
    mux_set_channel(MUX_NEUTRAL_CH);
}

static inline void mux_enable_if_inh_used(void)
{
    if (MUX_INH >= 0) gpio_set_level((gpio_num_t)MUX_INH, 0);
}

// NEW: schedule switching with delay, and suspend recognition for (delay+hold)
static inline void mux_trigger_pulse_ch_ms(int ch, int hold_ms)
{
    if (hold_ms <= 0) return;

    int delay_ms = (int)g_mux_switch_delay_ms;
    if (delay_ms < 0) delay_ms = 0;
    if (delay_ms > 5000) delay_ms = 5000;

    int64_t now = esp_timer_get_time();

    g_mux_pending = true;
    g_mux_pending_ch = (ch & 0x0F);
    g_mux_pending_hold_ms = hold_ms;
    g_mux_pending_start_us = now + (int64_t)delay_ms * 1000LL;

    // suspend immediately for delay+hold
    g_recog_suspend_until_us = now + (int64_t)(delay_ms + hold_ms) * 1000LL;

    ESP_LOGI("MUX", "scheduled CH=%d in %d ms for %d ms (recog suspended %d ms)",
             (int)g_mux_pending_ch, delay_ms, hold_ms, delay_ms + hold_ms);
}

static inline void mux_poll_deadline(void)
{
    int64_t now = esp_timer_get_time();

    // start pending trigger when time comes
    if (g_mux_pending) {
        int64_t start_us = g_mux_pending_start_us;
        if (now >= start_us) {
            g_mux_pending = false;

            int ch = (int)g_mux_pending_ch;
            int hold_ms = (int)g_mux_pending_hold_ms;

            g_mux_until_us = now + (int64_t)hold_ms * 1000LL;

            mux_enable_if_inh_used();
            mux_set_channel(ch);

            ESP_LOGI("MUX", "START CH=%d hold=%d ms", ch, hold_ms);
        }
    }

    // finish active pulse
    int64_t until = g_mux_until_us;
    if (until > 0 && now >= until) {
        g_mux_until_us = 0;
        mux_set_neutral();
        ESP_LOGI("MUX", "neutral");
    }
}

static inline bool recog_is_suspended(void)
{
    int64_t until = g_recog_suspend_until_us;
    if (until <= 0) return false;
    return (esp_timer_get_time() < until);
}

// finalize previous active tone (if valid) and trigger mux
static inline void tone_finalize_and_trigger(tone8k_det_t *d)
{
    if (!d) return;
    if (d->active_bin < 0) return;

    if (d->active_valid_started) {
        int ms = (int)((d->active_samples * 1000) / d->sample_rate);
        if (ms > TONE_MIN_MS_STRICT) {
            int hz = d->targets_hz[d->active_bin];
            int hold_ms = ms * 10;
            ESP_LOGI("TONE", "%d Hz duration=%d ms -> hold=%d ms", hz, ms, hold_ms);
            mux_trigger_pulse_ch_ms(d->active_bin, hold_ms);
        }
    }

    d->active_bin = -1;
    d->active_samples = 0;
    d->active_valid_started = false;
}

// process one finished block classification with the rules
static inline void tone_process_block(tone8k_det_t *d, int bin_now)
{
    const int64_t block_samples = d->N;
    const int64_t prev_silence_samples = d->silence_samples;

    if (bin_now < 0) {
        // no tone
        if (d->active_bin >= 0) {
            // end tone
            tone_finalize_and_trigger(d);
        }
        d->silence_samples = prev_silence_samples + block_samples;
        return;
    }

    // tone present
    if (d->active_bin < 0) {
        // possible start; require prior silence
        int silence_ms = (int)((prev_silence_samples * 1000) / d->sample_rate);
        if (silence_ms >= TONE_SILENCE_BEFORE_MS) {
            d->active_bin = bin_now;
            d->active_samples = block_samples;
            d->active_valid_started = true;
        } else {
            // ignore tone (started without enough silence)
            d->active_bin = -1;
            d->active_samples = 0;
            d->active_valid_started = false;
        }
        d->silence_samples = 0;
        return;
    }

    // we are inside some tone already
    if (bin_now == d->active_bin) {
        if (d->active_valid_started) d->active_samples += block_samples;
        d->silence_samples = 0;
        return;
    }

    // tone changed -> end previous, do NOT auto-start new (requires silence first)
    tone_finalize_and_trigger(d);
    d->silence_samples = 0;
}

// ---------------- path / query helpers ----------------
static bool is_safe_relpath(const char *p)
{
    if (!p || !p[0]) return false;
    if (p[0] == '/') return false;
    if (strstr(p, "..")) return false;
    if (strchr(p, '\\')) return false;
    return true;
}

static char *join_path_alloc(const char *base, const char *rel)
{
    if (!base || !rel) return NULL;
    size_t nb = strlen(base), nr = strlen(rel);

    size_t need = nb + 1 + nr + 1;
    char *p = (char*)malloc(need);
    if (!p) return NULL;

    memcpy(p, base, nb);
    p[nb] = '/';
    memcpy(p + nb + 1, rel, nr);
    p[need - 1] = 0;
    return p;
}

static esp_err_t get_query_param(httpd_req_t *req,
                                 const char *key,
                                 char *out,
                                 size_t out_len)
{
    if (!req || !key || !out || out_len == 0) return ESP_ERR_INVALID_ARG;

    out[0] = 0;

    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0) return ESP_ERR_NOT_FOUND;

    char *q = (char*)malloc(qlen + 1);
    if (!q) return ESP_ERR_NO_MEM;

    esp_err_t ret = httpd_req_get_url_query_str(req, q, qlen + 1);
    if (ret != ESP_OK) {
        free(q);
        return ret;
    }

    ret = httpd_query_key_value(q, key, out, out_len);
    free(q);

    return ret;
}

static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// ---------------- WIFI ----------------
static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi disconnected, retrying...");
        esp_wifi_connect();
        return;
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        xEventGroupSetBits(s_wifi_ev, WIFI_CONNECTED_BIT);
        return;
    }
}

static esp_err_t wifi_init_sta(void)
{
    s_wifi_ev = xEventGroupCreate();
    if (!s_wifi_ev) return ESP_ERR_NO_MEM;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = { 0 };
    strncpy((char*)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char*)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password) - 1);
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    return ESP_OK;
}

// ---------------- Forward declarations ----------------
static void stop_playback(void);
static esp_err_t start_play_file(const char *relfile, bool autostart_candidate); // +MQTT: доп. параметр

// ---------------- +MQTT helpers ----------------
static void mqtt_publish_state(void)
{
    if (!g_mqtt_client) return;
    esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
    esp_mqtt_client_publish(g_mqtt_client, topic_track,
                            (g_play_run && g_current_file[0]) ? g_current_file : "", 0, 1, 0);
}

static void vol_load(void)
{
    nvs_handle_t h;
    int32_t v = g_vol_pct;
    if (nvs_open("player", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "vol", &v);
        nvs_close(h);
    }
    g_vol_pct = clamp_int((int)v, 0, 100);
    ESP_LOGI(TAG, "Volume: %d%%", g_vol_pct);
}

static void vol_save(void)
{
    nvs_handle_t h;
    if (nvs_open("player", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", g_vol_pct);
        nvs_commit(h);
        nvs_close(h);
    }
}

// +VOL: публикует текущую громкость в поле info карточки сервера
static void mqtt_publish_vol(void)
{
    if (!g_mqtt_client) return;
    char msg[32];
    snprintf(msg, sizeof(msg), "Vol: %d%%", clamp_int(g_vol_pct, 0, 100));
    esp_mqtt_client_publish(g_mqtt_client, topic_info, msg, 0, 1, 0);
}

static void mqtt_publish_buttons(void)
{
    if (!g_mqtt_client) return;
    char buttons[800];
    snprintf(buttons, sizeof(buttons),
        "START:quest/%s/%s/cmd:START|"
        "Stop:quest/%s/%s/cmd:STOP|"
        "Reset:quest/%s/%s/cmd:RESET|"
        "P_LV:quest/%s/%s/cmd:P_LV|"
        "P_RU:quest/%s/%s/cmd:P_RU|"
        "P_EN:quest/%s/%s/cmd:P_EN|"
        "VOL-:quest/%s/%s/cmd:VOL-|"
        "VOL+:quest/%s/%s/cmd:VOL+",
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME,
        DEVICE_TYPE, DEVICE_NAME);
    esp_mqtt_client_publish(g_mqtt_client, topic_buttons, buttons, 0, 1, 0);
}

static void mqtt_log(const char *msg)
{
    if (g_mqtt_client)
        esp_mqtt_client_publish(g_mqtt_client, topic_info, msg, 0, 1, 0);
    ESP_LOGI(TAG, "[info] %s", msg);
}

static bool check_is_autostart_candidate(const char *relfile)
{
    for (int i = 0; AUTOSTART_FILES[i]; i++)
        if (strcasecmp(relfile, AUTOSTART_FILES[i]) == 0) return true;
    return false;
}

static void mqtt_handle_cmd(const char *data)
{
    if (strcasecmp(data, "START") == 0) {
        mqtt_log("CMD: START -> start.mp3");
        start_play_file("start.mp3", false);
    } else if (strcasecmp(data, "PLAY") == 0) {
        mqtt_log("CMD: PLAY");
        if (g_current_file[0])
            start_play_file(g_current_file, check_is_autostart_candidate(g_current_file));
        else
            mqtt_log("PLAY: no current file");
    } else if (strcasecmp(data, "STOP") == 0) {
        mqtt_log("CMD: STOP");
        stop_playback();
        mqtt_publish_state();
    } else if (strcasecmp(data, "RESET") == 0) {
        mqtt_log("CMD: RESET");
        stop_playback();
        mqtt_publish_state();
    } else if (strcasecmp(data, "P_LV") == 0) {
        mqtt_log("CMD: P_LV -> start0.mp3");
        start_play_file("start0.mp3", true);
    } else if (strcasecmp(data, "P_RU") == 0) {
        mqtt_log("CMD: P_RU -> start1.mp3");
        start_play_file("start1.mp3", true);
    } else if (strcasecmp(data, "P_EN") == 0) {
        mqtt_log("CMD: P_EN -> start2.mp3");
        start_play_file("start2.mp3", true);
    } else if (strcasecmp(data, "VOL+") == 0) {
        // +VOL
        g_vol_pct = clamp_int(g_vol_pct + 10, 0, 100);
        vol_save();
        mqtt_publish_vol();
        ESP_LOGI(TAG, "VOL+ -> %d%%", g_vol_pct);
    } else if (strcasecmp(data, "VOL-") == 0) {
        // +VOL
        g_vol_pct = clamp_int(g_vol_pct - 10, 0, 100);
        vol_save();
        mqtt_publish_vol();
        ESP_LOGI(TAG, "VOL- -> %d%%", g_vol_pct);
    } else {
        char msg[128];
        snprintf(msg, sizeof(msg), "Unknown cmd: %s", data);
        mqtt_log(msg);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT connected");
            if (g_ota_pending) {
                esp_ota_mark_app_valid_cancel_rollback();
                g_ota_pending = false;
                ESP_LOGI(TAG, "[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
            }
            esp_mqtt_client_subscribe(event->client, topic_cmd, 1);
            mqtt_publish_state();
            mqtt_publish_buttons();
            mqtt_publish_vol();                // +VOL: показать громкость при подключении
            mqtt_log("Sound player online");
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT disconnected");
            break;
        case MQTT_EVENT_DATA: {
            char topic[128] = {0};
            char data[256]  = {0};
            int tl = (event->topic_len < (int)sizeof(topic) - 1) ? event->topic_len : (int)sizeof(topic) - 1;
            int dl = (event->data_len  < (int)sizeof(data)  - 1) ? event->data_len  : (int)sizeof(data)  - 1;
            memcpy(topic, event->topic, tl);
            memcpy(data,  event->data,  dl);
            ESP_LOGI(TAG, "MQTT: %s = %s", topic, data);
            if (strcmp(topic, topic_cmd) == 0) mqtt_handle_cmd(data);
            break;
        }
        default: break;
    }
}

static void mqtt_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .network.timeout_ms = 5000,
        .session.keepalive = 10,   // обрыв связи с хабом замечается за ~15 с; принудительных переподключений нет — команды не теряются
        .buffer.size = 1024,
        .buffer.out_size = 1024,
    };
    g_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(g_mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(g_mqtt_client);
    ESP_LOGI(TAG, "MQTT client started, cmd topic: %s", topic_cmd);
}

// ---------------- SD ----------------
static esp_err_t sd_unmount(void)
{
    if (!g_card) return ESP_OK;
    esp_err_t ret = esp_vfs_fat_sdcard_unmount(MOUNT_POINT, g_card);
    if (ret == ESP_OK) g_card = NULL;
    return ret;
}

static esp_err_t sd_mount(void)
{
    if (g_card) return ESP_OK;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();

    slot_config.width = 1;
    slot_config.clk = SD_PIN_CLK;
    slot_config.cmd = SD_PIN_CMD;
    slot_config.d0  = SD_PIN_D0;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 8,
        .allocation_unit_size = 16 * 1024
    };

    ESP_LOGI(TAG, "Mounting SD at %s (CLK=%d CMD=%d D0=%d)...",
             MOUNT_POINT, SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0);

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &g_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(ret));
        g_card = NULL;
        return ret;
    }

    sdmmc_card_print_info(stdout, g_card);
    return ESP_OK;
}

// NEW: Format SD card
static esp_err_t sd_format(void)
{
    ESP_LOGI(TAG, "Starting SD card format...");

    // Stop playback if running
    stop_playback();

    // Unmount if mounted
    if (g_card) {
        esp_err_t ret = sd_unmount();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to unmount SD before format: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    // Wait a bit for unmount to complete
    vTaskDelay(pdMS_TO_TICKS(500));

    // Initialize host and slot config
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();

    slot_config.width = 1;
    slot_config.clk = SD_PIN_CLK;
    slot_config.cmd = SD_PIN_CMD;
    slot_config.d0  = SD_PIN_D0;

    // Mount config with format enabled
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = true,  // Enable formatting
        .max_files = 8,
        .allocation_unit_size = 16 * 1024
    };

    ESP_LOGI(TAG, "Formatting SD card...");

    // This will format the card
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &g_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Format failed: %s", esp_err_to_name(ret));
        g_card = NULL;
        return ret;
    }

    // Unmount after format
    ret = sd_unmount();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to unmount after format: %s", esp_err_to_name(ret));
        return ret;
    }

    // Wait before remount
    vTaskDelay(pdMS_TO_TICKS(500));

    // Remount normally
    ret = sd_mount();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to remount after format: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "SD card formatted successfully!");
    return ESP_OK;
}

// ---------------- I2S ----------------
static esp_err_t i2s_start_once(int sample_rate)
{
    if (!g_i2s_tx) {
        i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        chan_cfg.dma_desc_num  = 20;
        chan_cfg.dma_frame_num = 512;
        chan_cfg.auto_clear    = true;
        ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &g_i2s_tx, NULL));

        i2s_std_config_t std_cfg = {
            .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = I2S_BCLK,
                .ws   = I2S_WS,
                .dout = I2S_DOUT,
                .din  = I2S_GPIO_UNUSED,
                .invert_flags = {0},
            },
        };

        ESP_ERROR_CHECK(i2s_channel_init_std_mode(g_i2s_tx, &std_cfg));
        ESP_ERROR_CHECK(i2s_channel_enable(g_i2s_tx));

        ESP_LOGI(TAG, "I2S started: BCLK=%d WS=%d DOUT=%d SR=%d",
                 I2S_BCLK, I2S_WS, I2S_DOUT, sample_rate);
        return ESP_OK;
    }

    if (sample_rate > 0) {
        ESP_ERROR_CHECK(i2s_channel_disable(g_i2s_tx));
        esp_err_t r = i2s_channel_reconfig_std_clock(g_i2s_tx, &((i2s_std_clk_config_t){
            .sample_rate_hz = (uint32_t)sample_rate,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        }));
        if (r != ESP_OK) {
            ESP_LOGW(TAG, "i2s_channel_reconfig_std_clock failed: %s", esp_err_to_name(r));
        }
        ESP_ERROR_CHECK(i2s_channel_enable(g_i2s_tx));
    }

    return ESP_OK;
}

// ---------------- AUDIO (Helix decode -> I2S) ----------------
static void stop_playback(void)
{
    if (g_play_task) {
        g_play_run = false;
        for (int i = 0; i < 50; i++) {
            if (eTaskGetState(g_play_task) == eDeleted) break;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (eTaskGetState(g_play_task) != eDeleted) {
            vTaskDelete(g_play_task);
        }
        g_play_task = NULL;
    } else {
        g_play_run = false;
    }

    g_mux_until_us = 0;
    g_mux_pending = false;
    g_recog_suspend_until_us = 0;
    mux_set_neutral();

    // +MQTT
    g_current_file[0] = '\0';
    g_autoplay_start_pending = false;
}

static inline int16_t scale70(int16_t s) {
    return (int16_t)(((int32_t)s * 70) / 100);
}
static inline int16_t vol_scale_s16(int16_t s, int vol_pct)
{
    int32_t v = (int32_t)s * (int32_t)vol_pct;
    v /= 100;
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    return (int16_t)v;
}

// +MQTT: аргумент задачи — путь + флаг автозапуска
typedef struct { char *path; bool autostart_candidate; } play_task_arg_t;

static void play_task(void *arg)
{
    // +MQTT: распаковываем аргумент
    play_task_arg_t *ta = (play_task_arg_t*)arg;
    char *path = ta->path;
    bool autostart_candidate = ta->autostart_candidate;
    free(ta);

    g_play_run = true;
    g_autoplay_start_pending = false;   // +MQTT

    g_mux_until_us = 0;
    g_mux_pending = false;
    g_recog_suspend_until_us = 0;
    mux_set_neutral();

    if (sd_mount() != ESP_OK || !g_card) {
        ESP_LOGE(TAG, "SD not mounted");
        free(path);
        g_play_run = false;
        g_current_file[0] = '\0';       // +MQTT
        mqtt_publish_state();           // +MQTT
        vTaskDelete(NULL);
        return;
    }

    FILE *fp = fopen(path, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "open failed: %s (errno=%d)", path, errno);
        free(path);
        g_play_run = false;
        g_current_file[0] = '\0';       // +MQTT
        mqtt_publish_state();           // +MQTT
        vTaskDelete(NULL);
        return;
    }

    HMP3Decoder dec = MP3InitDecoder();
    if (!dec) {
        ESP_LOGE(TAG, "MP3InitDecoder failed");
        fclose(fp);
        free(path);
        g_play_run = false;
        g_current_file[0] = '\0';       // +MQTT
        mqtt_publish_state();           // +MQTT
        vTaskDelete(NULL);
        return;
    }

    uint8_t *inbuf = (uint8_t*)malloc(AUDIO_READ_CHUNK);
    int16_t *out_pcm = (int16_t*)heap_caps_malloc(1152 * 2 * sizeof(int16_t), MALLOC_CAP_8BIT);
    int16_t *i2s_buf = (int16_t*)heap_caps_malloc(1152 * 2 * sizeof(int16_t), MALLOC_CAP_DMA | MALLOC_CAP_8BIT);

    if (!inbuf || !out_pcm || !i2s_buf) {
        ESP_LOGE(TAG, "no mem buffers");
        free(inbuf);
        if (out_pcm) free(out_pcm);
        if (i2s_buf) free(i2s_buf);
        MP3FreeDecoder(dec);
        fclose(fp);
        free(path);
        g_play_run = false;
        g_current_file[0] = '\0';       // +MQTT
        mqtt_publish_state();           // +MQTT
        vTaskDelete(NULL);
        return;
    }

    (void)i2s_start_once(DEFAULT_SAMPLE_RATE);

    int bytes_left = 0;
    int offset = 0;
    bool got_format = false;
    int file_eof = 0;

    tone8k_det_t det;
    bool det_inited = false;
    uint32_t pwr[8];

    bool last_suspended = false;

    while (g_play_run) {

        mux_poll_deadline();

        bool suspended = recog_is_suspended();
        if (suspended) {
            if (!last_suspended && det_inited) {
                // reset detector while suspended => need fresh >=100ms silence after resume
                tone_det_reset_runtime(&det);
            }
            last_suspended = true;
        } else {
            last_suspended = false;
        }

        if (bytes_left < 2048 && !file_eof) {
            if (offset > 0 && bytes_left > 0) {
                memmove(inbuf, inbuf + offset, (size_t)bytes_left);
            }
            offset = 0;

            size_t r = fread(inbuf + bytes_left, 1, (size_t)(AUDIO_READ_CHUNK - bytes_left), fp);
            if (r == 0) file_eof = 1;
            else        bytes_left += (int)r;
        }

        if (bytes_left <= 0) break;

        int sync = MP3FindSyncWord(inbuf + offset, bytes_left);
        if (sync < 0) {
            offset++;
            bytes_left--;
            continue;
        }
        offset += sync;
        bytes_left -= sync;

        unsigned char *read_ptr = (unsigned char*)(inbuf + offset);
        int decode_left = bytes_left;

        int err = MP3Decode(dec, &read_ptr, &decode_left, out_pcm, 0);

        int consumed = bytes_left - decode_left;
        offset += consumed;
        bytes_left = decode_left;

        if (err != 0) {
            if (file_eof) break;
            continue;
        }

        MP3FrameInfo fi;
        MP3GetLastFrameInfo(dec, &fi);

        if (!got_format) {
            got_format = true;
            if (fi.samprate > 0) {
                (void)i2s_start_once(fi.samprate);
                ESP_LOGI(TAG, "MP3 format: %d Hz, %d ch, %d bps",
                         fi.samprate, fi.nChans, fi.bitsPerSample);
            } else {
                ESP_LOGW(TAG, "MP3 format unknown, keep default SR");
            }
        }

        if (!det_inited) {
            int fs = (fi.samprate > 0) ? fi.samprate : DEFAULT_SAMPLE_RATE;
            int N = (fs == 44100) ? 441 : (fs == 48000 ? 480 : 256);
            tone_det_init(&det, fs, N);
            det_inited = true;
            ESP_LOGI("TONE", "Detector init: fs=%d N=%d", fs, det.N);
        }

        int total_samps = fi.outputSamps;
        if (total_samps <= 0) continue;

        int vol = clamp_int(g_vol_pct, 0, 100);

        if (fi.nChans == 2) {
            int frames = total_samps / 2;

            for (int i = 0; i < frames; i++) {
                int16_t l = out_pcm[i*2 + 0];
                int16_t r = out_pcm[i*2 + 1];

                // analyze LEFT channel only when not suspended
                if (det_inited && !suspended) {
                    tone_det_push_sample(&det, l);
                    if (det.filled >= det.N) {
                        tone_det_finish_block(&det, pwr);
                        int bin = tone_det_classify(&det, pwr);
                        tone_process_block(&det, bin);
                    }
                }

                i2s_buf[i*2 + 0] = vol_scale_s16(scale70(l), vol);
                i2s_buf[i*2 + 1] = vol_scale_s16(scale70(r), vol);
            }

            size_t to_write = (size_t)frames * 2 * sizeof(int16_t);
            size_t written = 0;
            esp_err_t wr = i2s_channel_write(g_i2s_tx, i2s_buf, to_write, &written, pdMS_TO_TICKS(200));
            if (wr != ESP_OK) {
                ESP_LOGW(TAG, "i2s write err: %s", esp_err_to_name(wr));
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        } else {
            // mono -> duplicate to stereo
            int frames = total_samps;
            for (int i = 0; i < frames; i++) {
                int16_t m = vol_scale_s16(out_pcm[i], vol);
                i2s_buf[i*2 + 0] = m;
                i2s_buf[i*2 + 1] = m;
            }

            size_t to_write = (size_t)frames * 2 * sizeof(int16_t);
            size_t written = 0;
            esp_err_t wr = i2s_channel_write(g_i2s_tx, i2s_buf, to_write, &written, pdMS_TO_TICKS(200));
            if (wr != ESP_OK) {
                ESP_LOGW(TAG, "i2s write err: %s", esp_err_to_name(wr));
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }

    ESP_LOGI(TAG, "play done: %s", path);

    free(inbuf);
    free(out_pcm);
    free(i2s_buf);
    MP3FreeDecoder(dec);
    fclose(fp);
    free(path);

    g_play_run = false;
    g_play_task = NULL;

    g_mux_until_us = 0;
    g_mux_pending = false;
    g_recog_suspend_until_us = 0;
    mux_set_neutral();

    // +MQTT: сигнал для main loop об автозапуске
    if (autostart_candidate) {
        g_autoplay_start_pending = true;
        ESP_LOGI(TAG, "autoplay pending: %s", AUTOPLAY_AFTER_FILE);
    }

    g_current_file[0] = '\0';   // +MQTT
    mqtt_publish_state();        // +MQTT

    vTaskDelete(NULL);
}

// +MQTT: добавлен параметр autostart_candidate
static esp_err_t start_play_file(const char *relfile, bool autostart_candidate)
{
    if (!relfile || !is_safe_relpath(relfile)) return ESP_ERR_INVALID_ARG;
    if (sd_mount() != ESP_OK || !g_card) return ESP_FAIL;

    stop_playback();

    char *path = join_path_alloc(MOUNT_POINT, relfile);
    if (!path) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "start: %s", path);

    // +MQTT: запоминаем имя файла и сообщаем серверу
    strncpy(g_current_file, relfile, sizeof(g_current_file) - 1);
    g_current_file[sizeof(g_current_file) - 1] = '\0';
    mqtt_publish_state();

    // +MQTT: упаковываем аргументы задачи
    play_task_arg_t *ta = (play_task_arg_t*)malloc(sizeof(play_task_arg_t));
    if (!ta) { free(path); return ESP_ERR_NO_MEM; }
    ta->path = path;
    ta->autostart_candidate = autostart_candidate;

    BaseType_t ok = xTaskCreatePinnedToCore(play_task, "mp3_play",
                                           AUDIO_TASK_STACK, ta,
                                           AUDIO_TASK_PRIO, &g_play_task,
                                           1);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreatePinnedToCore failed");
        free(ta);
        free(path);
        g_play_task = NULL;
        return ESP_FAIL;
    }

    return ESP_OK;
}

// ---------------- WEB UI (HTML) ----------------
static esp_err_t send_html_header(httpd_req_t *req, const char *title)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");

    httpd_resp_sendstr_chunk(req,
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>");

    httpd_resp_sendstr_chunk(req, "<title>");
    httpd_resp_sendstr_chunk(req, title ? title : "Audio");
    httpd_resp_sendstr_chunk(req, "</title>");

    httpd_resp_sendstr_chunk(req,
        "<style>"
        "body{font-family:system-ui,Arial,sans-serif;margin:16px;max-width:980px}"
        "a{color:#0b66c3;text-decoration:none} a:hover{text-decoration:underline}"
        "select,input,button{font-size:14px;padding:6px}"
        ".row{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin:10px 0}"
        ".card{border:1px solid #ddd;border-radius:12px;padding:12px;margin:12px 0}"
        ".btn{border:1px solid #ccc;border-radius:10px;background:#fafafa;cursor:pointer}"
        ".btn-danger{background:#fee;border-color:#c33}"
        "code{background:#f6f6f6;padding:2px 6px;border-radius:6px}"
        "table{border-collapse:collapse;width:100%}"
        "th,td{border-bottom:1px solid #eee;text-align:left;padding:8px}"
        "</style></head><body>");

    httpd_resp_sendstr_chunk(req, "<div class='row'>");
    httpd_resp_sendstr_chunk(req, "<a class='btn' href='/'>Audio</a>");
    httpd_resp_sendstr_chunk(req, "<a class='btn' href='/files'>Files</a>");

    httpd_resp_sendstr_chunk(req,
        "<form method='post' action='/stop' style='display:inline'>"
        "<button class='btn' type='submit'>STOP</button></form>");

    httpd_resp_sendstr_chunk(req, "</div>");
    return ESP_OK;
}

static esp_err_t send_html_footer(httpd_req_t *req)
{
    httpd_resp_sendstr_chunk(req, "</body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static void html_select_mp3(httpd_req_t *req, const char *idname)
{
    httpd_resp_sendstr_chunk(req, "<select id='");
    httpd_resp_sendstr_chunk(req, idname);
    httpd_resp_sendstr_chunk(req, "'>");

    if (sd_mount() != ESP_OK || !g_card) {
        httpd_resp_sendstr_chunk(req, "<option value=''>SD not mounted</option></select>");
        return;
    }

    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) {
        httpd_resp_sendstr_chunk(req, "<option value=''>opendir failed</option></select>");
        return;
    }

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (ent->d_name[0] == '.') continue;

        const char *name = ent->d_name;
        size_t ln = strlen(name);
        if (ln < 5) continue;

        const char *ext = name + (ln - 4);
        if (strcasecmp(ext, ".mp3") != 0) continue;

        httpd_resp_sendstr_chunk(req, "<option value='");
        httpd_resp_sendstr_chunk(req, name);
        httpd_resp_sendstr_chunk(req, "'>");
        httpd_resp_sendstr_chunk(req, name);
        httpd_resp_sendstr_chunk(req, "</option>");
    }

    closedir(dir);
    httpd_resp_sendstr_chunk(req, "</select>");
}

// ---------------- HTTP HANDLERS ----------------
static esp_err_t http_root(httpd_req_t *req)
{
    (void)sd_mount();
    send_html_header(req, "Audio");

    httpd_resp_sendstr_chunk(req, "<h2>MP3 -> I2S Stereo (Helix)</h2>");

    if (g_card) {
        httpd_resp_sendstr_chunk(req, "<p>SD: <b>mounted</b> at <code>");
        httpd_resp_sendstr_chunk(req, MOUNT_POINT);
        httpd_resp_sendstr_chunk(req, "</code></p>");
    } else {
        httpd_resp_sendstr_chunk(req, "<p>SD: <b>NOT mounted</b> (check pins/card)</p>");
    }

    httpd_resp_sendstr_chunk(req, "<div class='card'><h3>Play</h3><div class='row'>");
    html_select_mp3(req, "mp3");

    {
        char vb[16];
        int v = clamp_int(g_vol_pct, 0, 100);
        int n = snprintf(vb, sizeof(vb), "%d", v);
        if (n < 0 || (size_t)n >= sizeof(vb)) strcpy(vb, "5");
        httpd_resp_sendstr_chunk(req,
            "<label>Volume % "
            "<input id='vol' type='number' min='0' max='100' value='");
        httpd_resp_sendstr_chunk(req, vb);
        httpd_resp_sendstr_chunk(req, "' style='width:90px'></label>");
    }

    {
        char db[16];
        int dms = clamp_int((int)g_mux_switch_delay_ms, 0, 5000);
        int n = snprintf(db, sizeof(db), "%d", dms);
        if (n < 0 || (size_t)n >= sizeof(db)) strcpy(db, "500");
        httpd_resp_sendstr_chunk(req,
            "<label>Mux delay ms "
            "<input id='dly' type='number' min='0' max='5000' value='");
        httpd_resp_sendstr_chunk(req, db);
        httpd_resp_sendstr_chunk(req, "' style='width:110px'></label>");
    }

    httpd_resp_sendstr_chunk(req,
        "<button class='btn' onclick='setVol()'>Set volume</button>"
        "<button class='btn' onclick='setDly()'>Set delay</button>"
        "<button class='btn' onclick='play()'>Play</button>"
        "</div>"
        "<p><small>Detector: >100ms tone, >=100ms silence before tone, then recog suspend for (delay+hold).</small></p>"
        "</div>");

    httpd_resp_sendstr_chunk(req,
        "<script>"
        "async function setVol(){"
        "const v=document.getElementById('vol').value;"
        "const r=await fetch('/vol?pct='+encodeURIComponent(v),{method:'POST'});"
        "alert(await r.text());"
        "}"
        "async function setDly(){"
        "const v=document.getElementById('dly').value;"
        "const r=await fetch('/muxdelay?ms='+encodeURIComponent(v),{method:'POST'});"
        "alert(await r.text());"
        "}"
        "async function play(){"
        "const f=document.getElementById('mp3').value;"
        "if(!f){alert('choose mp3');return;}"
        "const r=await fetch('/play?f='+encodeURIComponent(f),{method:'POST'});"
        "alert(await r.text());"
        "}"
        "</script>");

    return send_html_footer(req);
}

static esp_err_t http_files(httpd_req_t *req)
{
    esp_err_t mret = sd_mount();

    send_html_header(req, "Files");
    httpd_resp_sendstr_chunk(req, "<h2>Files</h2>");

    if (mret != ESP_OK || !g_card) {
        httpd_resp_sendstr_chunk(req, "<p><b>SD not mounted.</b> Fix SD pins / card.</p>");
        return send_html_footer(req);
    }

    httpd_resp_sendstr_chunk(req,
        "<div class='row'>"
        "<input id='file' type='file'>"
        "<button class='btn' onclick='up()'>Upload</button>"
        "<button class='btn btn-danger' onclick='formatSD()'>Format SD Card</button>"
        "<span id='st'></span>"
        "</div>"
        "<script>"
        "async function up(){"
        "const f=document.getElementById('file').files[0];"
        "if(!f){alert('Choose file');return;}"
        "document.getElementById('st').textContent=' uploading...';"
        "const r=await fetch('/upload?f='+encodeURIComponent(f.name),{method:'POST',body:f});"
        "document.getElementById('st').textContent=' '+(await r.text());"
        "if(r.ok) location.reload();"
        "}"
        "async function delFile(name){"
        "if(!confirm('Delete '+name+'?')) return;"
        "const r=await fetch('/delete?f='+encodeURIComponent(name),{method:'POST'});"
        "alert(await r.text());"
        "if(r.ok) location.reload();"
        "}"
        "async function formatSD(){"
        "if(!confirm('WARNING: This will DELETE ALL FILES on the SD card!\\n\\nAre you sure you want to format?')) return;"
        "if(!confirm('FINAL WARNING: All data will be lost. Continue?')) return;"
        "document.getElementById('st').textContent=' formatting (may take 30+ seconds)...';"
        "const r=await fetch('/format',{method:'POST'});"
        "const txt=await r.text();"
        "document.getElementById('st').textContent='';"
        "alert(txt);"
        "if(r.ok) location.reload();"
        "}"
        "</script>"
    );

    httpd_resp_sendstr_chunk(req, "<table><tr><th>Name</th><th>Size</th><th>Actions</th></tr>");

    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) {
        httpd_resp_sendstr_chunk(req, "</table><p>opendir failed</p>");
        return send_html_footer(req);
    }

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (ent->d_name[0] == '.') continue;

        char *full = join_path_alloc(MOUNT_POINT, ent->d_name);
        if (!full) continue;

        struct stat st;
        if (stat(full, &st) != 0) {
            free(full);
            continue;
        }
        free(full);

        if (!S_ISREG(st.st_mode)) continue;

        char sbuf[32];
        int nn = snprintf(sbuf, sizeof(sbuf), "%" PRIuMAX, (uintmax_t)st.st_size);
        if (nn < 0 || (size_t)nn >= sizeof(sbuf)) strcpy(sbuf, "?");

        httpd_resp_sendstr_chunk(req, "<tr><td><code>");
        httpd_resp_sendstr_chunk(req, ent->d_name);
        httpd_resp_sendstr_chunk(req, "</code></td><td>");
        httpd_resp_sendstr_chunk(req, sbuf);
        httpd_resp_sendstr_chunk(req, "</td><td>");

        httpd_resp_sendstr_chunk(req, "<a class='btn' href='/download?f=");
        httpd_resp_sendstr_chunk(req, ent->d_name);
        httpd_resp_sendstr_chunk(req, "'>Download</a> ");

        httpd_resp_sendstr_chunk(req, "<button class='btn' onclick=\"delFile('");
        httpd_resp_sendstr_chunk(req, ent->d_name);
        httpd_resp_sendstr_chunk(req, "')\">Delete</button>");

        httpd_resp_sendstr_chunk(req, "</td></tr>");
    }
    closedir(dir);

    httpd_resp_sendstr_chunk(req, "</table>");
    return send_html_footer(req);
}

static esp_err_t http_download(httpd_req_t *req)
{
    if (sd_mount() != ESP_OK || !g_card) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "SD not mounted");
    }

    char f[256] = {0};
    if (get_query_param(req, "f", f, sizeof(f)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing f");
    }
    if (!is_safe_relpath(f)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad path");
    }

    char *path = join_path_alloc(MOUNT_POINT, f);
    if (!path) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No mem");

    FILE *fp = fopen(path, "rb");
    if (!fp) {
        free(path);
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");
    }

    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment");

    char buf[2048];
    while (1) {
        size_t r = fread(buf, 1, sizeof(buf), fp);
        if (r > 0) {
            esp_err_t wr = httpd_resp_send_chunk(req, buf, r);
            if (wr != ESP_OK) break;
        }
        if (r < sizeof(buf)) break;
    }

    fclose(fp);
    free(path);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t http_delete(httpd_req_t *req)
{
    if (sd_mount() != ESP_OK || !g_card) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "SD not mounted");
    }

    char f[256] = {0};
    if (get_query_param(req, "f", f, sizeof(f)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing f");
    }
    if (!is_safe_relpath(f)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad path");
    }

    char *path = join_path_alloc(MOUNT_POINT, f);
    if (!path) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No mem");

    int rc = unlink(path);
    free(path);

    if (rc != 0) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unlink failed");
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t http_upload(httpd_req_t *req)
{
    if (sd_mount() != ESP_OK || !g_card) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "SD not mounted");
    }

    char f[256] = {0};
    if (get_query_param(req, "f", f, sizeof(f)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing f");
    }
    if (!is_safe_relpath(f)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad path");
    }

    char *path = join_path_alloc(MOUNT_POINT, f);
    if (!path) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No mem");

    FILE *fp = fopen(path, "wb");
    if (!fp) {
        free(path);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Open failed");
    }

    const size_t total = (size_t)req->content_len;
    size_t recv = 0;

    char buf[2048];
    while (recv < total) {
        int r = httpd_req_recv(req, buf,
                               (total - recv) > sizeof(buf) ? sizeof(buf) : (total - recv));
        if (r <= 0) {
            fclose(fp);
            free(path);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Recv failed");
        }
        size_t wr = fwrite(buf, 1, (size_t)r, fp);
        if (wr != (size_t)r) {
            fclose(fp);
            free(path);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Write failed");
        }
        recv += (size_t)r;
    }

    fclose(fp);
    free(path);
    return httpd_resp_sendstr(req, "Uploaded");
}

static esp_err_t http_play(httpd_req_t *req)
{
    char f[256] = {0};
    if (get_query_param(req, "f", f, sizeof(f)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing f");
    }

    // +MQTT: передаём флаг автозапуска
    esp_err_t ret = start_play_file(f, check_is_autostart_candidate(f));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "play failed: %s", esp_err_to_name(ret));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Play failed");
    }

    return httpd_resp_sendstr(req, "OK: playing");
}

static esp_err_t http_stop(httpd_req_t *req)
{
    stop_playback();
    mqtt_publish_state();   // +MQTT
    return httpd_resp_sendstr(req, "OK: stopped");
}

static esp_err_t http_vol(httpd_req_t *req)
{
    char pct[16] = {0};
    if (get_query_param(req, "pct", pct, sizeof(pct)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing pct");
    }

    int v = atoi(pct);
    v = clamp_int(v, 0, 100);
    g_vol_pct = v;
    vol_save();
    mqtt_publish_vol();     // +VOL: обновить info на сервере при изменении через веб

    char out[48];
    int n = snprintf(out, sizeof(out), "OK: volume=%d%%", v);
    if (n < 0 || (size_t)n >= sizeof(out)) {
        return httpd_resp_sendstr(req, "OK");
    }
    return httpd_resp_sendstr(req, out);
}

static esp_err_t http_muxdelay(httpd_req_t *req)
{
    char msb[16] = {0};
    if (get_query_param(req, "ms", msb, sizeof(msb)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing ms");
    }
    int v = atoi(msb);
    v = clamp_int(v, 0, 5000);
    g_mux_switch_delay_ms = v;

    char out[64];
    int n = snprintf(out, sizeof(out), "OK: mux_delay=%d ms", v);
    if (n < 0 || (size_t)n >= sizeof(out)) return httpd_resp_sendstr(req, "OK");
    return httpd_resp_sendstr(req, out);
}

// NEW: Format SD card handler
static esp_err_t http_format(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Format request received");

    esp_err_t ret = sd_format();

    if (ret == ESP_OK) {
        return httpd_resp_sendstr(req, "SD card formatted successfully!");
    } else {
        char err_msg[128];
        snprintf(err_msg, sizeof(err_msg), "Format failed: %s", esp_err_to_name(ret));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, err_msg);
    }
}

// ---------------- WEB START ----------------
static esp_err_t web_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = MAX_URI_HANDLERS;

    esp_err_t ret = httpd_start(&g_http, &cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(ret));
        g_http = NULL;
        return ret;
    }

    const httpd_uri_t u_root    = { .uri="/",         .method=HTTP_GET,  .handler=http_root,    .user_ctx=NULL };
    const httpd_uri_t u_files   = { .uri="/files",    .method=HTTP_GET,  .handler=http_files,   .user_ctx=NULL };
    const httpd_uri_t u_dl      = { .uri="/download", .method=HTTP_GET,  .handler=http_download,.user_ctx=NULL };
    const httpd_uri_t u_del     = { .uri="/delete",   .method=HTTP_POST, .handler=http_delete,  .user_ctx=NULL };
    const httpd_uri_t u_up      = { .uri="/upload",   .method=HTTP_POST, .handler=http_upload,  .user_ctx=NULL };
    const httpd_uri_t u_play    = { .uri="/play",     .method=HTTP_POST, .handler=http_play,    .user_ctx=NULL };
    const httpd_uri_t u_stop    = { .uri="/stop",     .method=HTTP_POST, .handler=http_stop,    .user_ctx=NULL };
    const httpd_uri_t u_vol     = { .uri="/vol",      .method=HTTP_POST, .handler=http_vol,     .user_ctx=NULL };
    const httpd_uri_t u_muxdly  = { .uri="/muxdelay", .method=HTTP_POST, .handler=http_muxdelay,.user_ctx=NULL };
    const httpd_uri_t u_format  = { .uri="/format",   .method=HTTP_POST, .handler=http_format,  .user_ctx=NULL };

    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_root));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_files));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_dl));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_del));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_up));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_play));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_stop));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_vol));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_muxdly));
    ESP_ERROR_CHECK(httpd_register_uri_handler(g_http, &u_format));

    return ESP_OK;
}

// ---------------- app_main ----------------
void app_main(void)
{
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
        if (g_ota_pending) ESP_LOGW(TAG, "[OTA] новая прошивка ждёт подтверждения (Wi-Fi + хаб)");
    }
    mux_init();

    esp_err_t nvs = nvs_flash_init();
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES || nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(nvs);
    }

    vol_load();

    ESP_ERROR_CHECK(wifi_init_sta());

    while (!(xEventGroupWaitBits(s_wifi_ev, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(1000)) & WIFI_CONNECTED_BIT)) {
        if (g_ota_pending && esp_timer_get_time() > ROLLBACK_TIMEOUT_US) {
            ESP_LOGE(TAG, "[OTA] нет сети 5 мин — ОТКАТ на предыдущую прошивку");
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
    }

    (void)sd_mount();

    // +MQTT: инициализация топиков и запуск клиента
    snprintf(topic_state,   sizeof(topic_state),   "quest/%s/%s/state",   DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_track,   sizeof(topic_track),   "quest/%s/%s/track",   DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_buttons, sizeof(topic_buttons), "quest/%s/%s/buttons", DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_cmd,     sizeof(topic_cmd),     "quest/%s/%s/cmd",     DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_info,    sizeof(topic_info),    "quest/%s/%s/info",    DEVICE_TYPE, DEVICE_NAME);
    mqtt_start();

    ESP_ERROR_CHECK(web_start());
    sh_ota_init("sh-player0", g_http);

    esp_netif_ip_info_t ip = {0};
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif && esp_netif_get_ip_info(netif, &ip) == ESP_OK) {
        ESP_LOGI(TAG, "Web UI: http://" IPSTR "/", IP2STR(&ip.ip));
        ESP_LOGI(TAG, "Files : http://" IPSTR "/files", IP2STR(&ip.ip));
    } else {
        ESP_LOGI(TAG, "Web UI started (IP unknown)");
    }

    // +MQTT: главный цикл — heartbeat + автозапуск start.mp3
    while (1) {
        int64_t now = esp_timer_get_time();

        if (g_ota_pending && now > ROLLBACK_TIMEOUT_US) {
            ESP_LOGE(TAG, "[OTA] нет хаба 5 мин — ОТКАТ на предыдущую прошивку");
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }

        // Heartbeat
        if (now - g_last_heartbeat_us > (int64_t)HEARTBEAT_INTERVAL_MS * 1000LL) {
            g_last_heartbeat_us = now;
            mqtt_publish_state();
            sh_publish_rssi(g_mqtt_client, "quest/" DEVICE_TYPE "/" DEVICE_NAME "/rssi");
        }

        // Автозапуск start.mp3 после окончания start0/start1/start2
        if (g_autoplay_start_pending && !g_play_run) {
            g_autoplay_start_pending = false;
            ESP_LOGI(TAG, "Autoplay: %s", AUTOPLAY_AFTER_FILE);
            mqtt_log("Autoplay: " AUTOPLAY_AFTER_FILE);
            start_play_file(AUTOPLAY_AFTER_FILE, false);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
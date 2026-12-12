// ======================= main.c (MQTT Sound Player) =======================
// ESP32 Sound Player — Simple 3-track version
// Features:
//  - MP3 playback from SD card via I2S
//  - PLAY:filename.mp3 — direct file playback (external clients)
//  - PLAY0 / PLAY1 / PLAY2 — direct track buttons
//  - STOP — stop playback
//  - RESET — stop + esp_restart()
//  - VOL+ / VOL- / VOL:NN — громкость (0..100, шаг 10), хранится в NVS
//  - No state machine, no stage tracking
// ESP-IDF v5.5.x
// ===========================================================================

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
#include "sh_ota.h"
#include "mqtt_client.h"

#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"
#include "esp_vfs_fat.h"
#include "ff.h"

#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_timer.h"

// Helix MP3
#include "mp3dec.h"

static const char *TAG = "MQTT_SOUND";

// ---------------- CONFIG ----------------
#define WIFI_SSID "weasgley"
#define WIFI_PASS "weasgley123"

// MQTT broker
#define MQTT_BROKER_URI "mqtt://quest-hub.local:1883"

// Device identity
#define DEVICE_TYPE "player"
#define DEVICE_NAME "room1"

#define MOUNT_POINT "/sdcard"

// SDMMC pins (1-bit)
#define SD_PIN_CLK  39
#define SD_PIN_CMD  38
#define SD_PIN_D0   40

// I2S pins
#define I2S_BCLK   GPIO_NUM_15
#define I2S_WS     GPIO_NUM_16
#define I2S_DOUT   GPIO_NUM_17

// I2S defaults
#define DEFAULT_SAMPLE_RATE 44100

// Audio task
#define AUDIO_TASK_STACK   (20 * 1024)
#define AUDIO_TASK_PRIO    15
#define AUDIO_READ_CHUNK   (8 * 1024)

// ---------------- GLOBALS ----------------
static EventGroupHandle_t s_wifi_ev = NULL;
#define WIFI_CONNECTED_BIT BIT0

static sdmmc_card_t      *g_card   = NULL;
static i2s_chan_handle_t  g_i2s_tx = NULL;

// MQTT
static esp_mqtt_client_handle_t g_mqtt_client = NULL;

// playback control
static TaskHandle_t  g_play_task = NULL;
static volatile bool g_play_run  = false;

// volume percent (0..100); хранится в NVS, меняется командами VOL+ / VOL- / VOL:NN
#define VOL_DEFAULT 50
#define VOL_STEP    10
static volatile int  g_vol_pct   = VOL_DEFAULT;

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_US — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_US (5LL * 60LL * 1000000LL)
static volatile bool g_ota_pending = false;

// MQTT topics
static char topic_state[96];
static char topic_track[96];
static char topic_buttons[96];
static char topic_cmd[96];
static char topic_info[96];

// Heartbeat
#define HEARTBEAT_INTERVAL_MS 3000
static int64_t last_heartbeat = 0;

// Forward declarations
static void stop_playback(void);
static esp_err_t start_play_file(const char *relfile);

// MQTT logging
static void mqtt_log(const char* message) {
    if (g_mqtt_client) {
        esp_mqtt_client_publish(g_mqtt_client, topic_info, message, 0, 1, 0);
    }
    ESP_LOGI(TAG, "[Log] %s", message);
}

// ======================= UTILS =======================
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

static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// ======================= WIFI =======================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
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

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               &wifi_event_handler, NULL));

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

// ======================= SD =======================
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

    ESP_LOGI(TAG, "Mounting SD at %s...", MOUNT_POINT);

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot_config,
                                           &mount_config, &g_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(ret));
        g_card = NULL;
        return ret;
    }

    sdmmc_card_print_info(stdout, g_card);
    return ESP_OK;
}

// ======================= I2S =======================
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
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                            I2S_SLOT_MODE_STEREO),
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

        ESP_LOGI(TAG, "I2S started: SR=%d", sample_rate);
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

// ======================= AUDIO (Helix) =======================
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

static void play_task(void *arg)
{
    char *path = (char*)arg;
    g_play_run = true;

    char *filename = strrchr(path, '/');
    if (filename) filename++;
    else filename = path;

    char log_msg[128];
    snprintf(log_msg, sizeof(log_msg), "NOW PLAYING: %s", filename);
    mqtt_log(log_msg);

    if (g_mqtt_client) {
        esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
        esp_mqtt_client_publish(g_mqtt_client, topic_track, filename, 0, 1, 0);
    }

    if (sd_mount() != ESP_OK || !g_card) {
        mqtt_log("ERROR: SD not mounted");
        free(path);
        g_play_run = false;
        vTaskDelete(NULL);
        return;
    }

    FILE *fp = fopen(path, "rb");
    if (!fp) {
        snprintf(log_msg, sizeof(log_msg), "ERROR: File not found: %s", filename);
        mqtt_log(log_msg);
        free(path);
        g_play_run = false;

        if (g_mqtt_client) {
            esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
            esp_mqtt_client_publish(g_mqtt_client, topic_track, "FILE NOT FOUND", 0, 1, 0);
        }

        vTaskDelete(NULL);
        return;
    }

    HMP3Decoder dec = MP3InitDecoder();
    if (!dec) {
        mqtt_log("ERROR: MP3 decoder init failed");
        fclose(fp);
        free(path);
        g_play_run = false;
        vTaskDelete(NULL);
        return;
    }

    uint8_t *inbuf   = (uint8_t*)malloc(AUDIO_READ_CHUNK);
    int16_t *out_pcm = (int16_t*)heap_caps_malloc(1152 * 2 * sizeof(int16_t), MALLOC_CAP_8BIT);
    int16_t *i2s_buf = (int16_t*)heap_caps_malloc(1152 * 2 * sizeof(int16_t),
                                                   MALLOC_CAP_DMA | MALLOC_CAP_8BIT);

    if (!inbuf || !out_pcm || !i2s_buf) {
        mqtt_log("ERROR: Memory allocation failed");
        free(inbuf);
        if (out_pcm) free(out_pcm);
        if (i2s_buf) free(i2s_buf);
        MP3FreeDecoder(dec);
        fclose(fp);
        free(path);
        g_play_run = false;
        vTaskDelete(NULL);
        return;
    }

    (void)i2s_start_once(DEFAULT_SAMPLE_RATE);

    int bytes_left = 0;
    int offset = 0;
    bool got_format = false;
    int file_eof = 0;

    int64_t last_update = esp_timer_get_time();

    while (g_play_run) {
        int64_t now = esp_timer_get_time();
        if (now - last_update > 3000000) {
            if (g_mqtt_client) {
                esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
                esp_mqtt_client_publish(g_mqtt_client, topic_track, filename, 0, 1, 0);
            }
            last_update = now;
        }

        if (bytes_left < 2048 && !file_eof) {
            if (offset > 0 && bytes_left > 0) {
                memmove(inbuf, inbuf + offset, (size_t)bytes_left);
            }
            offset = 0;

            size_t r = fread(inbuf + bytes_left, 1,
                           (size_t)(AUDIO_READ_CHUNK - bytes_left), fp);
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
                snprintf(log_msg, sizeof(log_msg), "MP3: %d Hz, %d ch", fi.samprate, fi.nChans);
                mqtt_log(log_msg);
            }
        }

        int total_samps = fi.outputSamps;
        if (total_samps <= 0) continue;

        int vol = clamp_int(g_vol_pct, 0, 100);

        if (fi.nChans == 2) {
            int frames = total_samps / 2;
            for (int i = 0; i < frames; i++) {
                int16_t l = out_pcm[i*2 + 0];
                int16_t r = out_pcm[i*2 + 1];
                i2s_buf[i*2 + 0] = vol_scale_s16(scale70(l), vol);
                i2s_buf[i*2 + 1] = vol_scale_s16(scale70(r), vol);
            }

            size_t to_write = (size_t)frames * 2 * sizeof(int16_t);
            size_t written = 0;
            esp_err_t wr = i2s_channel_write(g_i2s_tx, i2s_buf, to_write, &written,
                                            pdMS_TO_TICKS(200));
            if (wr != ESP_OK) {
                ESP_LOGW(TAG, "i2s write err: %s", esp_err_to_name(wr));
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        } else {
            int frames = total_samps;
            for (int i = 0; i < frames; i++) {
                int16_t m = vol_scale_s16(out_pcm[i], vol);
                i2s_buf[i*2 + 0] = m;
                i2s_buf[i*2 + 1] = m;
            }

            size_t to_write = (size_t)frames * 2 * sizeof(int16_t);
            size_t written = 0;
            esp_err_t wr = i2s_channel_write(g_i2s_tx, i2s_buf, to_write, &written,
                                            pdMS_TO_TICKS(200));
            if (wr != ESP_OK) {
                ESP_LOGW(TAG, "i2s write err: %s", esp_err_to_name(wr));
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }

    snprintf(log_msg, sizeof(log_msg), "Playback finished: %s", filename);
    mqtt_log(log_msg);

    free(inbuf);
    free(out_pcm);
    free(i2s_buf);
    MP3FreeDecoder(dec);
    fclose(fp);
    free(path);

    g_play_run = false;
    g_play_task = NULL;

    if (g_mqtt_client) {
        esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
        esp_mqtt_client_publish(g_mqtt_client, topic_track, "", 0, 1, 0);
    }

    vTaskDelete(NULL);
}

static esp_err_t start_play_file(const char *relfile)
{
    if (!relfile || !is_safe_relpath(relfile)) return ESP_ERR_INVALID_ARG;
    if (sd_mount() != ESP_OK || !g_card) return ESP_FAIL;

    stop_playback();

    char *path = join_path_alloc(MOUNT_POINT, relfile);
    if (!path) return ESP_ERR_NO_MEM;

    char log_msg[128];
    snprintf(log_msg, sizeof(log_msg), "Starting playback: %s", relfile);
    mqtt_log(log_msg);

    if (g_mqtt_client) {
        esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
        esp_mqtt_client_publish(g_mqtt_client, topic_track, relfile, 0, 1, 0);
    }

    BaseType_t ok = xTaskCreatePinnedToCore(play_task, "mp3_play",
                                           AUDIO_TASK_STACK, path,
                                           AUDIO_TASK_PRIO, &g_play_task, 1);
    if (ok != pdPASS) {
        mqtt_log("ERROR: Failed to create playback task");
        free(path);
        g_play_task = NULL;

        if (g_mqtt_client) {
            esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
            esp_mqtt_client_publish(g_mqtt_client, topic_track, "TASK FAILED", 0, 1, 0);
        }

        return ESP_FAIL;
    }

    return ESP_OK;
}

// ======================= VOLUME =======================
static void vol_load(void)
{
    nvs_handle_t h;
    int32_t v = VOL_DEFAULT;
    if (nvs_open("player", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "vol", &v);
        nvs_close(h);
    }
    g_vol_pct = clamp_int((int)v, 0, 100);
    ESP_LOGI(TAG, "Volume: %d%%", g_vol_pct);
}

static void vol_set(int v)
{
    g_vol_pct = clamp_int(v, 0, 100);
    nvs_handle_t h;
    if (nvs_open("player", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", g_vol_pct);
        nvs_commit(h);
        nvs_close(h);
    }
    char msg[32];
    snprintf(msg, sizeof(msg), "Volume: %d%%", g_vol_pct);
    mqtt_log(msg);
}

// ======================= MQTT =======================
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
            esp_mqtt_client_publish(event->client, topic_state, "ON", 0, 1, 0);
            esp_mqtt_client_publish(event->client, topic_info, "Sound player online", 0, 1, 0);

            // Кнопки оператора
            char buttons[512];
            snprintf(buttons, sizeof(buttons),
                     "Sound0:quest/%s/%s/cmd:PLAY0|"
                     "Sound1:quest/%s/%s/cmd:PLAY1|"
                     "Sound2:quest/%s/%s/cmd:PLAY2|"
                     "Stop:quest/%s/%s/cmd:STOP|"
                     "Vol -:quest/%s/%s/cmd:VOL-|"
                     "Vol +:quest/%s/%s/cmd:VOL+|"
                     "Reset:quest/%s/%s/cmd:RESET",
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME,
                     DEVICE_TYPE, DEVICE_NAME);
            esp_mqtt_client_publish(event->client, topic_buttons, buttons, 0, 1, 0);
            {
                char v[32];
                snprintf(v, sizeof(v), "Volume: %d%%", g_vol_pct);
                esp_mqtt_client_publish(event->client, topic_info, v, 0, 1, 0);
            }

            ESP_LOGI(TAG, "Subscribed to: %s", topic_cmd);
            break;

        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT disconnected");
            break;

        case MQTT_EVENT_DATA: {
            char topic[128] = {0};
            char data[256]  = {0};

            int topic_len = (event->topic_len < (int)sizeof(topic) - 1) ?
                            event->topic_len : (int)sizeof(topic) - 1;
            int data_len  = (event->data_len  < (int)sizeof(data)  - 1) ?
                            event->data_len  : (int)sizeof(data)  - 1;

            memcpy(topic, event->topic, topic_len);
            memcpy(data,  event->data,  data_len);

            ESP_LOGI(TAG, "MQTT: %s = %s", topic, data);

            if (strcmp(topic, topic_cmd) != 0) break;

            // ---- PLAY:filename.mp3 — прямой вызов файла ----
            if (strncasecmp(data, "PLAY:", 5) == 0) {
                const char *filename = data + 5;
                char log_msg[272];
                snprintf(log_msg, sizeof(log_msg), "Command: PLAY:%s", filename);
                mqtt_log(log_msg);
                if (is_safe_relpath(filename)) {
                    start_play_file(filename);
                } else {
                    mqtt_log("ERROR: unsafe filename in PLAY command");
                }
            }
            // ---- PLAY0 / PLAY1 / PLAY2 — кнопки треков ----
            else if (strcasecmp(data, "PLAY0") == 0) {
                mqtt_log("Command: PLAY0");
                start_play_file("sound0.mp3");
            }
            else if (strcasecmp(data, "PLAY1") == 0) {
                mqtt_log("Command: PLAY1");
                start_play_file("sound1.mp3");
            }
            else if (strcasecmp(data, "PLAY2") == 0) {
                mqtt_log("Command: PLAY2");
                start_play_file("sound2.mp3");
            }
            // ---- STOP ----
            else if (strcasecmp(data, "STOP") == 0) {
                mqtt_log("Command: STOP");
                stop_playback();
                if (g_mqtt_client) {
                    esp_mqtt_client_publish(g_mqtt_client, topic_track, "", 0, 1, 0);
                }
            }
            // ---- Громкость: VOL+ / VOL- (шаг VOL_STEP) / VOL:NN (0..100) ----
            else if (strcasecmp(data, "VOL+") == 0) {
                vol_set(g_vol_pct + VOL_STEP);
            }
            else if (strcasecmp(data, "VOL-") == 0) {
                vol_set(g_vol_pct - VOL_STEP);
            }
            else if (strncasecmp(data, "VOL:", 4) == 0) {
                vol_set(atoi(data + 4));
            }
            // ---- RESET — стоп и перезагрузка ----
            else if (strcasecmp(data, "RESET") == 0) {
                mqtt_log("Command: RESET - rebooting");
                stop_playback();
                vTaskDelay(pdMS_TO_TICKS(300));
                esp_restart();
            }

            break;
        }

        default:
            break;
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
    esp_mqtt_client_register_event(g_mqtt_client, ESP_EVENT_ANY_ID,
                                   mqtt_event_handler, NULL);
    esp_mqtt_client_start(g_mqtt_client);

    ESP_LOGI(TAG, "MQTT client started");
}

// ======================= app_main =======================
void app_main(void)
{
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
        if (g_ota_pending) ESP_LOGW(TAG, "[OTA] новая прошивка ждёт подтверждения (Wi-Fi + хаб)");
    }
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

    sh_ota_init("sh-player1", NULL);

    (void)sd_mount();

    snprintf(topic_state,   sizeof(topic_state),   "quest/%s/%s/state",   DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_track,   sizeof(topic_track),   "quest/%s/%s/track",   DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_buttons, sizeof(topic_buttons), "quest/%s/%s/buttons", DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_cmd,     sizeof(topic_cmd),     "quest/%s/%s/cmd",     DEVICE_TYPE, DEVICE_NAME);
    snprintf(topic_info,    sizeof(topic_info),    "quest/%s/%s/info",    DEVICE_TYPE, DEVICE_NAME);

    mqtt_start();

    ESP_LOGI(TAG, "=== MQTT Sound Player Ready ===");
    ESP_LOGI(TAG, "Device: %s/%s", DEVICE_TYPE, DEVICE_NAME);
    ESP_LOGI(TAG, "Commands: PLAY0, PLAY1, PLAY2, PLAY:file.mp3, STOP, VOL+, VOL-, VOL:NN, RESET");

    while (1) {
        int64_t now = esp_timer_get_time();

        if (g_ota_pending && now > ROLLBACK_TIMEOUT_US) {
            ESP_LOGE(TAG, "[OTA] нет хаба 5 мин — ОТКАТ на предыдущую прошивку");
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }

        if (now - last_heartbeat > (HEARTBEAT_INTERVAL_MS * 1000LL)) {
            last_heartbeat = now;

            if (g_mqtt_client) {
                esp_mqtt_client_publish(g_mqtt_client, topic_state, "ON", 0, 1, 0);
                sh_publish_rssi(g_mqtt_client, "quest/" DEVICE_TYPE "/" DEVICE_NAME "/rssi");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
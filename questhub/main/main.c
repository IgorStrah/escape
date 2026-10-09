// QuestHub: старт — NVS, Wi-Fi (с постоянным переподключением), mDNS quest-hub.local,
// брокер Mosquitto, веб, цикл Хрономага.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "mdns.h"
#include "hub.h"

static const char *TAG = "questhub";

#define WIFI_SSID  "weasgley"
#define WIFI_PASS  "weasgley123"
#define HOSTNAME   "quest-hub"

// ---- Цикл Хрономага (как в TestHub): раз в CYCLE_MS — quest/chronomage/cycle/start ----
#define CYCLE_MS      (3UL * 60UL * 1000UL)
#define CYCLE_TICK_MS 5000UL

uint32_t       g_cycle_number;
static int64_t s_cycle_start_ms;

uint32_t cycle_remaining_s(void)
{
    int64_t left = (int64_t)CYCLE_MS - (hub_ms() - s_cycle_start_ms);
    return left > 0 ? (uint32_t)(left / 1000) : 0;
}

static void cycle_task(void *arg)
{
    s_cycle_start_ms = hub_ms();
    int64_t last_tick = s_cycle_start_ms;
    char payload[32];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(200));
        int64_t now = hub_ms();
        if (now - s_cycle_start_ms >= CYCLE_MS) {
            s_cycle_start_ms = now;
            last_tick = now;
            g_cycle_number++;
            snprintf(payload, sizeof(payload), "{\"cycle\":%lu}", (unsigned long)g_cycle_number);
            hub_publish("quest/chronomage/cycle/start", payload);
            ESP_LOGI(TAG, "цикл #%lu", (unsigned long)g_cycle_number);
        } else if (now - last_tick >= CYCLE_TICK_MS) {
            last_tick = now;
            snprintf(payload, sizeof(payload), "{\"remaining\":%lu}", (unsigned long)cycle_remaining_s());
            hub_publish("quest/chronomage/cycle/tick", payload);
        }
    }
}

// ---- Wi-Fi ----
static EventGroupHandle_t s_wifi_ev;
#define WIFI_GOT_IP BIT0

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "Wi-Fi отключён (reason %d) — переподключаюсь", d->reason);
        xEventGroupClearBits(s_wifi_ev, WIFI_GOT_IP);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "IP " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_wifi_ev, WIFI_GOT_IP);
    }
}

static void wifi_start(void)
{
    s_wifi_ev = xEventGroupCreate();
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
    esp_wifi_set_ps(WIFI_PS_NONE);                        // брокеру важна задержка, не экономия
}

static void mdns_start(void)
{
    if (mdns_init() != ESP_OK) return;
    mdns_hostname_set(HOSTNAME);
    mdns_instance_name_set("Quest Hub");
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    mdns_service_add(NULL, "_mqtt", "_tcp", 1883, NULL, 0);
    ESP_LOGI(TAG, "mDNS %s.local", HOSTNAME);
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== QuestHub (ESP-IDF, Mosquitto) ===");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS несовместим (%s) — очищаю", esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(devices_init());
    settings_load();
    // Автооткат OTA (правило ~/.claude/CLAUDE.md): новая прошивка подтверждается ниже,
    // после Wi-Fi + брокера + веба. Нет Wi-Fi 5 мин — откат на предыдущую.
    bool ota_pending = false;
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
        if (ota_pending) ESP_LOGW(TAG, "новая прошивка ждёт подтверждения (Wi-Fi + брокер)");
    }

    wifi_start();
    while (!(xEventGroupWaitBits(s_wifi_ev, WIFI_GOT_IP, pdFALSE, pdTRUE, pdMS_TO_TICKS(1000)) & WIFI_GOT_IP)) {
        if (ota_pending && hub_ms() > 5LL * 60 * 1000) {
            ESP_LOGE(TAG, "нет Wi-Fi 5 мин — ОТКАТ на предыдущую прошивку");
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
    }
    mdns_start();
    ESP_ERROR_CHECK(broker_start());
    ESP_ERROR_CHECK(web_start());
    xTaskCreate(cycle_task, "cycle", 4096, NULL, 4, NULL);

    esp_ota_mark_app_valid_cancel_rollback();
    if (ota_pending) ESP_LOGI(TAG, "прошивка ПОДТВЕРЖДЕНА");
    ESP_LOGI(TAG, "готов. свободно: internal %u, PSRAM %u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

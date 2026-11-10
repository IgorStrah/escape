// WifiTest: только Wi-Fi, без камеры. Каждые 10 с — скан всех сетей (SSID, канал, сигнал),
// затем попытка подключиться к weasgley: причина отказа или IP.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"

#define SSID "weasgley"
#define PASS "weasgley123"
static const char *TAG = "wifitest";
static volatile bool s_conn;

static void ev(void *a, esp_event_base_t b, int32_t id, void *d)
{
    if (b == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *e = d;
        s_conn = false;
        ESP_LOGW(TAG, "подключение: отказ, причина %d, сигнал %d", e->reason, e->rssi);
    } else if (b == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = d;
        s_conn = true;
        ESP_LOGI(TAG, "подключено, IP " IPSTR, IP2STR(&e->ip_info.ip));
    }
}

void app_main(void)
{
    if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(sta, "wifitest");
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, ev, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, ev, NULL);
    esp_wifi_set_mode(WIFI_MODE_STA);
    wifi_config_t wc = { 0 };
    strcpy((char *)wc.sta.ssid, SSID);
    strcpy((char *)wc.sta.password, PASS);
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);
    int8_t pw; esp_wifi_get_max_tx_power(&pw);
    uint8_t mac[6]; esp_wifi_get_mac(WIFI_IF_STA, mac);
    ESP_LOGI(TAG, "MAC %02x:%02x:%02x:%02x:%02x:%02x, мощность %d (x0.25 dBm)", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], pw);
    for (;;) {
        if (!s_conn) {
            esp_wifi_disconnect();
            wifi_scan_config_t sc = { .show_hidden = true };
            esp_err_t r = esp_wifi_scan_start(&sc, true);
            uint16_t n = 0; esp_wifi_scan_get_ap_num(&n);
            ESP_LOGI(TAG, "скан: %s, сетей %d", esp_err_to_name(r), n);
            static wifi_ap_record_t rec[20]; uint16_t m = 20;
            esp_wifi_scan_get_ap_records(&m, rec);
            for (int i = 0; i < m; i++)
                ESP_LOGI(TAG, "  %-24s кан %2d  %4d dBm  %02x:%02x:%02x:%02x:%02x:%02x", rec[i].ssid, rec[i].primary, rec[i].rssi,
                         rec[i].bssid[0], rec[i].bssid[1], rec[i].bssid[2], rec[i].bssid[3], rec[i].bssid[4], rec[i].bssid[5]);
            esp_wifi_connect();
        } else {
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) ESP_LOGI(TAG, "на связи: %s кан %d %d dBm", ap.ssid, ap.primary, ap.rssi);
        }
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

// ======================= sh_ota.c =======================
// OTA по HTTP + mDNS-имя для плееров Silent Hill.
//
// Заливка по воздуху (плата в сети weasgley):
//   curl --data-binary @build/<project>.bin "http://sh-playerN.local/ota?pw=silent"
// Плата пишет прошивку во второй ota-слот и перезагружается.
// ========================================================
#include <string.h>
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mdns.h"
#include "esp_wifi.h"
#include <stdio.h>
#include "sh_ota.h"

#define OTA_PASSWORD "silent"

static const char *TAG = "SH_OTA";

static esp_err_t http_ota(httpd_req_t *req)
{
    char q[64] = {0}, pw[32] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "pw", pw, sizeof(pw)) != ESP_OK ||
        strcmp(pw, OTA_PASSWORD) != 0) {
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Bad password");
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition");

    esp_ota_handle_t h;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
    if (err != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin failed");

    ESP_LOGI(TAG, "OTA start -> %s, %d bytes", part->label, req->content_len);
    static char buf[4096];
    int left = req->content_len;
    while (left > 0) {
        int r = httpd_req_recv(req, buf, left > (int)sizeof(buf) ? (int)sizeof(buf) : left);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0 || esp_ota_write(h, buf, r) != ESP_OK) {
            esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Write failed");
        }
        left -= r;
    }

    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Image invalid");
    }

    ESP_LOGI(TAG, "OTA done, rebooting");
    httpd_resp_sendstr(req, "OK, rebooting\n");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

void sh_publish_rssi(esp_mqtt_client_handle_t c, const char *topic)
{
    wifi_ap_record_t ap;
    if (!c || esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return;
    char v[8];
    snprintf(v, sizeof(v), "%d", ap.rssi);
    esp_mqtt_client_publish(c, topic, v, 0, 0, 0);
}

esp_err_t sh_ota_init(const char *hostname, httpd_handle_t http)
{
    // mDNS: <hostname>.local
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (sta) esp_netif_set_hostname(sta, hostname);
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(hostname);
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }

    // Свой httpd, если у проекта нет веб-морды
    if (!http) {
        httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
        cfg.stack_size = 8192;
        esp_err_t ret = httpd_start(&http, &cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    const httpd_uri_t u_ota = { .uri = "/ota", .method = HTTP_POST, .handler = http_ota, .user_ctx = NULL };
    esp_err_t ret = httpd_register_uri_handler(http, &u_ota);
    ESP_LOGI(TAG, "OTA ready: http://%s.local/ota?pw=...", hostname);
    return ret;
}

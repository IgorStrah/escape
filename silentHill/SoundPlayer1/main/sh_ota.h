#pragma once
#include "esp_err.h"
#include "esp_http_server.h"

// Регистрирует POST /ota (пароль ?pw=) и mDNS-имя <hostname>.local.
// http == NULL — поднимет свой httpd на :80.
esp_err_t sh_ota_init(const char *hostname, httpd_handle_t http);

// Публикует RSSI в <topic> (quest/<type>/<name>/rssi) — признак "жив и в сети" для хаба.
#include "mqtt_client.h"
void sh_publish_rssi(esp_mqtt_client_handle_t c, const char *topic);

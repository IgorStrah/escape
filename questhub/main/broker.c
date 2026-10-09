// Брокер Mosquitto (espressif/mosquitto) + внутренний клиент esp-mqtt для публикаций хаба.
// Входящие: handle_message_cb видит каждое сообщение брокера (замена подписки quest/# в PicoMQTT).
// Исходящие (кнопки веб-страницы, цикл Хрономага): локальный клиент -> 127.0.0.1:1883.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "mosq_broker.h"
#include "hub.h"

static const char *TAG = "broker";
#define BROKER_PORT 1883

static esp_mqtt_client_handle_t s_local;
static volatile bool s_local_ok;

static void on_broker_message(char *client, char *topic, char *data, int len, int qos, int retain)
{
    if (client && strcmp(client, HUB_INTERNAL_CLIENT_ID) == 0) return;   // свои публикации не разбираем
    if (!topic) return;
    char payload[512];
    if (len < 0) len = 0;
    if (len > (int)sizeof(payload) - 1) len = sizeof(payload) - 1;
    if (len) memcpy(payload, data, len);
    payload[len] = '\0';
    devices_on_message(topic, payload);
}

static void broker_task(void *arg)
{
    struct mosq_broker_config cfg = {
        .host = "0.0.0.0",
        .port = BROKER_PORT,
        .tls_cfg = NULL,
        .handle_message_cb = on_broker_message,
        .handle_connect_cb = NULL,
    };
    ESP_LOGI(TAG, "Mosquitto на :%d", BROKER_PORT);
    int rc = mosq_broker_run(&cfg);
    ESP_LOGE(TAG, "брокер завершился (rc=%d) — перезагрузка", rc);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

static void local_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_BEFORE_CONNECT: break;
    case MQTT_EVENT_CONNECTED:    s_local_ok = true;  ESP_LOGI(TAG, "внутренний клиент подключён"); break;
    case MQTT_EVENT_DISCONNECTED: s_local_ok = false; ESP_LOGW(TAG, "внутренний клиент отключён"); break;
    default: break;
    }
}

void hub_publish(const char *topic, const char *payload)
{
    if (!s_local || !s_local_ok) {
        ESP_LOGW(TAG, "публикация %s пропущена: внутренний клиент не подключён", topic);
        return;
    }
    esp_mqtt_client_publish(s_local, topic, payload, 0, 0, 0);
}

esp_err_t broker_start(void)
{
    // брокер работает в вызывающей задаче — отдельная задача, стек с запасом
    if (xTaskCreatePinnedToCore(broker_task, "mosquitto", 12 * 1024, NULL, 5, NULL, 1) != pdPASS)
        return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(500));

    esp_mqtt_client_config_t c = {
        .broker.address.hostname  = "127.0.0.1",
        .broker.address.port      = BROKER_PORT,
        .broker.address.transport = MQTT_TRANSPORT_OVER_TCP,
        .credentials.client_id    = HUB_INTERNAL_CLIENT_ID,
        .session.keepalive        = 30,
        .network.reconnect_timeout_ms = 1000,
    };
    s_local = esp_mqtt_client_init(&c);
    esp_mqtt_client_register_event(s_local, ESP_EVENT_ANY_ID, local_event, NULL);
    return esp_mqtt_client_start(s_local);
}

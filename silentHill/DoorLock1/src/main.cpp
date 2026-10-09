// ======================= LOCK1 =======================
// ESP8266 + реле
// - Мониторит топики, срабатывает на каждую команду
// - Не публикуется на сервере как устройство
// - Защита от самосрабатывания при реконнекте:
//     SUBSCRIBE_DEAF_MS — глухота после подписки (retained пролетает мимо)
//     BOOT_DEAF_MS      — глухота после boot
// ======================================================

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>

// ===================== Wi-Fi =====================
static const char* WIFI_SSID = "weasgley";
static const char* WIFI_PASS = "weasgley123";

// ===================== MQTT ======================
// ESP8266 не резолвит *.local через DNS — поэтому IP хаба (quest-hub.local).
// Если хаб сменит адрес — поправить здесь (или зарезервировать IP в роутере).
static const char* MQTT_HOST            = "192.168.0.136";
static const uint16_t MQTT_PORT         = 1883;

#define OTA_HOSTNAME  "sh-lock1"
#define OTA_PASSWORD  "silent"

static const char* TOPIC_TERMINAL_STATE = "quest/door/main/state";
static const char* TOPIC_LOCK_CMD       = "quest/door/lock1/cmd";

// ===================== Relay =====================
static const uint8_t RELAY_GPIO         = 0;
static const uint32_t RELAY_PULSE_MS    = 1000;

// ===================== Timing =====================
#define WIFI_CHECK_INTERVAL_MS   5000
#define MQTT_RETRY_INTERVAL_MS   5000
#define BOOT_DEAF_MS             5000   // глухота после boot
#define SUBSCRIBE_DEAF_MS        3000   // глухота после подписки (retained)

// ===================== State =====================
WiFiClient   wifi;
PubSubClient mqtt(wifi);

static uint32_t g_boot_ms         = 0;
static uint32_t g_subscribed_ms   = 0;
static bool     g_subscribed      = false;
static uint32_t g_last_wifi_check = 0;
static uint32_t g_last_mqtt_retry = 0;

// ===================== Helpers =====================

static bool isStrictOpen(const char* s) {
  if (!s) return false;
  while (*s == ' ') s++;
  return (strcasecmp(s, "OPEN") == 0 || strcasecmp(s, "ON") == 0);
}

static bool isDeaf() {
  uint32_t now = millis();
  if (now - g_boot_ms < BOOT_DEAF_MS) {
    Serial.printf("[Guard] Boot deaf, %lums left\n", BOOT_DEAF_MS - (now - g_boot_ms));
    return true;
  }
  if (g_subscribed && (now - g_subscribed_ms < SUBSCRIBE_DEAF_MS)) {
    Serial.printf("[Guard] Subscribe deaf, %lums left\n", SUBSCRIBE_DEAF_MS - (now - g_subscribed_ms));
    return true;
  }
  return false;
}

// ===================== Relay =====================

static void doPulse() {
  Serial.println("[Relay] Pulse");
  digitalWrite(RELAY_GPIO, LOW);
  delay(RELAY_PULSE_MS);
  digitalWrite(RELAY_GPIO, HIGH);
  Serial.println("[Relay] Done");
}

// ===================== MQTT callback =====================

static void onMqtt(char* topic, byte* payload, unsigned int length) {
  char buf[64];
  unsigned int n = (length < sizeof(buf) - 1) ? length : (sizeof(buf) - 1);
  memcpy(buf, payload, n);
  buf[n] = '\0';

  Serial.printf("[MQTT] RX %s = \"%s\"\n", topic, buf);

  if (isDeaf()) return;

  bool is_terminal = (strcmp(topic, TOPIC_TERMINAL_STATE) == 0);
  bool is_cmd      = (strcmp(topic, TOPIC_LOCK_CMD)       == 0);
  if (!is_terminal && !is_cmd) return;

  if (!isStrictOpen(buf)) {
    Serial.printf("[Guard] \"%s\" not OPEN/ON, skip\n", buf);
    return;
  }

  Serial.println("[Lock] Accepted -> pulse");
  doPulse();
}

// ===================== WiFi =====================

static void wifiBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] Connecting to %s\n", WIFI_SSID);
}

static void wifiUpdate() {
  if (millis() - g_last_wifi_check < WIFI_CHECK_INTERVAL_MS) return;
  g_last_wifi_check = millis();
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) return;
  if (st == WL_DISCONNECTED || st == WL_IDLE_STATUS) return;
  Serial.printf("[WiFi] Error status=%d, reconnecting\n", st);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

// ===================== MQTT =====================

static void mqttSubscribe() {
  // НЕ чистим retained — глухота SUBSCRIBE_DEAF_MS защитит от них
  // НЕ публикуем своё состояние — замок невидим для сервера
  mqtt.subscribe(TOPIC_TERMINAL_STATE);
  Serial.printf("[MQTT] Subscribed: %s\n", TOPIC_TERMINAL_STATE);
  mqtt.subscribe(TOPIC_LOCK_CMD);
  Serial.printf("[MQTT] Subscribed: %s\n", TOPIC_LOCK_CMD);

  g_subscribed    = true;
  g_subscribed_ms = millis();
  Serial.printf("[Guard] Subscribe deaf for %dms\n", SUBSCRIBE_DEAF_MS);
}

static void mqttUpdate() {
  if (mqtt.connected()) {
    mqtt.loop();
    return;
  }

  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - g_last_mqtt_retry < MQTT_RETRY_INTERVAL_MS) return;
  g_last_mqtt_retry = millis();

  String cid = "lock1-";
  cid += String(ESP.getChipId(), HEX);

  Serial.printf("[MQTT] Connecting to %s as %s...", MQTT_HOST, cid.c_str());

  if (mqtt.connect(cid.c_str())) {
    Serial.println(" OK");
    mqttSubscribe();
  } else {
    Serial.printf(" FAILED rc=%d\n", mqtt.state());
  }
}

// ===================== setup / loop =====================

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== LOCK1 ===");
  g_boot_ms = millis();

  pinMode(RELAY_GPIO, OUTPUT);
  digitalWrite(RELAY_GPIO, HIGH);

  wifiBegin();
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.begin();

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqtt);
  mqtt.setBufferSize(256);
}

void loop() {
  ArduinoOTA.handle();
  wifiUpdate();
  mqttUpdate();
  delay(1);
}
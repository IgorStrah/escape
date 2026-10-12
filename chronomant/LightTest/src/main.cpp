/*
 * ТЕСТ ЛЕНТЫ СВЕТА КОМНАТ — хрономаг (плата chrono-lights, ESP32-C3)
 * Лента на GPIO2, 120 диодов (с запасом к 110 реальным).
 * Вся лента — белый 5 %, по ней туда-обратно бегает яркая белая точка.
 * Живые диоды видно по фону, по точке видно, докуда доходят данные.
 * Wi-Fi weasgley, MQTT quest-hub.local (quest/chronomage/roomlight/info),
 * OTA chrono-lights / chrono, автооткат.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-lights"
#define TOPIC_BASE   "quest/chronomage/roomlight/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define LED_PIN       2
#define LED_COUNT     120
#define BG_LEVEL      13        // 5 % от 255
#define STEP_MS       25        // скорость точки: 120 диодов ~ 3 с в одну сторону

PicoMQTT::Client  mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

static int dot = 0, dir = 1;

static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println("[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

static void render() {
  for (int i = 0; i < LED_COUNT; i++) strip.setPixelColor(i, strip.Color(BG_LEVEL, BG_LEVEL, BG_LEVEL));
  strip.setPixelColor(dot, strip.Color(255, 255, 255));
  strip.show();
}

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== ROOM STRIP TEST 120 LEDs ==="));

  strip.begin();
  strip.setBrightness(255);
  render();                                         // сразу фон, не ждём сети

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_15dBm);                // как в основной прошивке этой платы
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.begin();

  mqtt.connected_callback = []() {
    mqtt.publish(TOPIC_BASE "state", "ON");
    mqtt.publish(TOPIC_BASE "info", "TEST 120 leds: 5% white + running dot");
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();

  static uint32_t lastStep = 0;
  if (millis() - lastStep >= STEP_MS) {
    lastStep = millis();
    dot += dir;
    if (dot >= LED_COUNT - 1) { dot = LED_COUNT - 1; dir = -1; }
    if (dot <= 0)             { dot = 0;             dir =  1; }
    render();
  }

  static uint32_t lastPub = 0;
  if (millis() - lastPub >= 2000) {
    lastPub = millis();
    char buf[64];
    snprintf(buf, sizeof(buf), "TEST 120 leds | dot %d", dot);
    mqtt.publish(TOPIC_BASE "info", buf);
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(2);
}

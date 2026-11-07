/*
 * Голый тест ленты: Wi-Fi + OTA + перебор цветов. Ничего больше (нет MQTT, АЦП, пульса).
 * Лента: DATA → GPIO3, 50 пикселей, GRB, стандартная Adafruit NeoPixel (800 кГц).
 * Цвета по кругу по 2 с: КРАСНЫЙ, ЗЕЛЁНЫЙ, СИНИЙ, БЕЛЫЙ, полутона (128 на канал).
 * Кадр шлётся 50 раз/с, как в рабочей прошивке, — если сигнал портится, будет видно.
 * Автооткат: прошивка подтверждает себя, когда есть Wi-Fi и хаб отвечает на порт 1883;
 * нет за 5 мин — откат на предыдущую.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"

#define LED_PIN   3
#define LED_COUNT 50
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

struct C { uint8_t r, g, b; const char* name; };
static const C COLS[] = {{255, 0, 0, "RED"}, {0, 255, 0, "GREEN"}, {0, 0, 255, "BLUE"},
                         {255, 255, 255, "WHITE"}, {128, 0, 0, "RED/2"}, {0, 128, 0, "GREEN/2"},
                         {0, 0, 128, "BLUE/2"}};
static const int NCOL = sizeof(COLS) / sizeof(COLS[0]);

static void otaCheck() {
  if (!g_ota_pending) return;
  static uint32_t last = 0;
  if (millis() - last < 3000) return;
  last = millis();
  if (WiFi.status() == WL_CONNECTED) {
    WiFiClient c;
    if (c.connect(IPAddress(192, 168, 0, 136), 1883, 1000)) {
      c.stop();
      esp_ota_mark_app_valid_cancel_rollback();
      g_ota_pending = false;
      Serial.println(F("[OTA] Wi-Fi и хаб есть — прошивка ПОДТВЕРЖДЕНА"));
      return;
    }
  }
  if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println(F("[OTA] 5 мин без сети/хаба — ОТКАТ"));
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void setup() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  g_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Голый тест ленты (GPIO3, 50 px, GRB) ==="));
  strip.begin();
  strip.clear();
  strip.show();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin("weasgley", "weasgley123");
  ArduinoOTA.setHostname("chrono-crbase");
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { strip.clear(); strip.show(); });
  ArduinoOTA.begin();
}

void loop() {
  ArduinoOTA.handle();
  otaCheck();
  static int last = -1;
  int i = (millis() / 2000) % NCOL;
  if (i != last) { last = i; Serial.printf("[TEST] %s  Wi-Fi %s %d dBm\n", COLS[i].name, WiFi.status() == WL_CONNECTED ? "OK" : "нет", WiFi.RSSI()); }
  static uint32_t lf = 0;
  if (millis() - lf >= 20) {
    lf = millis();
    strip.fill(strip.Color(COLS[i].r, COLS[i].g, COLS[i].b));
    strip.show();
  }
}

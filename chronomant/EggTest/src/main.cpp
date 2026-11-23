/*
 * Обычный тест адресных светодиодов: Adafruit NeoPixel, штатный strip.show(), ничего своего.
 * DATA → GPIO3, 45 пикселей (6 яиц), порядок RGB, 800 кГц.
 * По кругу: заливка красным, зелёным, синим → белый 5 с (яркость 99 из 255, как Work) → радуга 10 с.
 * Wi-Fi + OTA chrono-light / chrono. Автооткат: прошивка подтверждает себя, когда есть Wi-Fi
 * и хаб отвечает на 1883; нет за 5 мин — откат на предыдущую.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"

#define LED_PIN   3
#define LED_COUNT 45
#define WHITE_LVL 99

extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_RGB + NEO_KHZ800);

static void net() {                       // OTA и подтверждение прошивки — между кадрами
  ArduinoOTA.handle();
  if (!g_ota_pending) return;
  static uint32_t lastTry = 0;
  if (WiFi.status() == WL_CONNECTED && millis() - lastTry > 5000) {
    lastTry = millis();
    WiFiClient c;
    if (c.connect("quest-hub.local", 1883, 1000)) {
      c.stop();
      esp_ota_mark_app_valid_cancel_rollback();
      g_ota_pending = false;
      Serial.println("[OTA] сеть и хаб есть — прошивка подтверждена");
    }
  }
  if (g_ota_pending && millis() > 5UL * 60 * 1000) esp_ota_mark_app_invalid_rollback_and_reboot();
}

static void wait(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) { net(); delay(1); } }

static void colorWipe(uint32_t c, int ms) {
  for (int i = 0; i < strip.numPixels(); i++) { strip.setPixelColor(i, c); strip.show(); wait(ms); }
}

static void rainbow(uint32_t totalMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < totalMs) {
    long first = (millis() - t0) * 65536L / 5000;           // круг радуги за 5 с
    strip.rainbow(first);
    strip.show();
    wait(20);
  }
}

void setup() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  g_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  Serial.begin(115200);
  strip.begin();
  strip.clear();
  strip.show();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin("weasgley", "weasgley123");
  ArduinoOTA.setHostname("chrono-light");
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { strip.clear(); strip.show(); });
  ArduinoOTA.begin();
  Serial.println("=== EggTest: strandtest, GPIO3, 45 px ===");
}

void loop() {
  strip.setBrightness(255);
  colorWipe(strip.Color(255, 0, 0), 30);
  colorWipe(strip.Color(0, 255, 0), 30);
  colorWipe(strip.Color(0, 0, 255), 30);
  strip.fill(strip.Color(WHITE_LVL, WHITE_LVL, WHITE_LVL));
  strip.show();
  wait(5000);
  strip.setBrightness(WHITE_LVL);
  rainbow(10000);
}

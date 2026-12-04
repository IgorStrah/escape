/*
 * Чистая проверка OTA на плате magik_wand: Wi-Fi weasgley + ArduinoOTA (wand-1 / wand) + автооткат.
 * Ничего больше не делает — чтобы понять, рвётся ли OTA из-за платы или из-за прошивки палочки.
 * Этот вариант (8,5 дБм) 2026-12-04 14:25 обновился по воздуху без сбоев.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "esp_ota_ops.h"

// Автооткат (правило ~/.claude/CLAUDE.md): хаба нет — подтверждаем по Wi-Fi.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_pending = false;

void setup() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  g_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;

  Serial.begin(115200);
  delay(300);
  Serial.printf("\n=== OTA test v" TEST_VER " (%s) ===\n", run->label);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("wand-1");
  WiFi.begin("weasgley", "weasgley123");
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // проверка: на полной мощности связь рвётся
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  WiFi.setSleep(false);
  Serial.printf("[WiFi] %s rssi %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname("wand-1");
  ArduinoOTA.setPassword("wand");
  ArduinoOTA.onStart([]() { Serial.println("[OTA] start"); });
  ArduinoOTA.onProgress([](unsigned p, unsigned t) {
    static unsigned last = 0;
    if (p / 65536 != last) { last = p / 65536; Serial.printf("[OTA] %u/%u КБ\n", p / 1024, t / 1024); }
  });
  ArduinoOTA.onEnd([]() { Serial.println("[OTA] done"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();
}

void loop() {
  ArduinoOTA.handle();
  if (g_pending) {
    if (WiFi.status() == WL_CONNECTED) {
      esp_ota_mark_app_valid_cancel_rollback();
      g_pending = false;
      Serial.println("[OTA] подтверждена");
    } else if (millis() > ROLLBACK_TIMEOUT_MS) {
      esp_ota_mark_app_invalid_rollback_and_reboot();
    }
  }
  static uint32_t t = 0;
  if (millis() - t > 10000) { t = millis(); Serial.printf("v" TEST_VER " up %lus rssi %d tx %d\n", millis() / 1000, WiFi.RSSI(), (int)WiFi.getTxPower()); }
  delay(2);
}

#pragma once
/*
 * Сторож платы задания:
 *   - зависание: основной цикл не отметился NETGUARD_HANG_S секунд → аппаратная перезагрузка (task watchdog);
 *   - сеть: нет Wi-Fi/MQTT NETGUARD_OFFLINE_MS подряд → перезагрузка, но только когда задание
 *     не занято игроками (busy == false), чтобы не сбросить прохождение.
 * В setup() (в самом конце): netGuardBegin(); в loop(): netGuardLoop(online, busy);
 * Во время OTA loop() не крутится — в ArduinoOTA.onProgress вызывать netGuardFeed().
 */
#include <Arduino.h>
#include <esp_task_wdt.h>

#define NETGUARD_HANG_S      60
#define NETGUARD_OFFLINE_MS  (3UL * 60UL * 1000UL)

static uint32_t netGuardOfflineSince = 0;   // 0 = в сети

inline void netGuardFeed() { esp_task_wdt_reset(); }

inline void netGuardBegin() {
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms     = NETGUARD_HANG_S * 1000;
  cfg.idle_core_mask = 0;      // idle-задачи не следим, только основной цикл
  cfg.trigger_panic  = true;   // зависло — перезагрузка
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
  esp_task_wdt_add(NULL);
  Serial.printf("[GUARD] зависание %d с, без сети %lu мин → перезагрузка\n",
                NETGUARD_HANG_S, NETGUARD_OFFLINE_MS / 60000UL);
}

inline void netGuardLoop(bool online, bool busy) {
  esp_task_wdt_reset();
  if (online) { netGuardOfflineSince = 0; return; }
  if (!netGuardOfflineSince) netGuardOfflineSince = millis() | 1;
  if (millis() - netGuardOfflineSince >= NETGUARD_OFFLINE_MS && !busy) {
    Serial.println("[GUARD] нет сети 3 мин — перезагрузка");
    delay(100);
    ESP.restart();
  }
}

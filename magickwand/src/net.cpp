#include "net.h"
#include "config.h"
#include "settings.h"
#include "motion.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include "esp_ota_ops.h"
#include "diaglog.h"
#include "feedback.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Палочка к хабу не подключается, поэтому прошивка считается рабочей,
// когда поднялась сеть (своя или квеста) и запущены веб-морда и OTA.
// Не вышло за 5 минут — откат на предыдущую прошивку.
extern "C" bool verifyRollbackLater() { return true; }

namespace net {

static Mode     s_mode = M_CONNECTING;
static uint32_t s_t0 = 0;
static bool     s_services = false;
static bool     s_pending = false;
static String   s_host;
static uint32_t s_apStart = 0;
static bool     s_apUsed = false;   // к своей точке кто-то подключался
static uint32_t s_lostAt = 0;       // когда пропала связь с сетью квеста (0 — связь есть)
static const uint32_t LOST_OFF_MS = 20000;   // столько пытаемся переподключиться, потом Wi-Fi выкл

static void startServices() {
  if (s_services) return;
  MDNS.begin(s_host.c_str());
  MDNS.addService("http", "tcp", 80);
  ArduinoOTA.setHostname(s_host.c_str());
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { motion::pause(true); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]() { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) { static unsigned last = 0; unsigned k = p / 65536; if (k != last) { last = k; Serial.printf("[OTA] %u/%u КБ\n", p / 1024, t / 1024); } });
  ArduinoOTA.onError([](ota_error_t e) { motion::pause(false); Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();
  s_services = true;
}

static void startAp() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(s_host.c_str(), AP_PASS);
  WiFi.setTxPower((wifi_power_t)cfg.txQdBm);
  s_mode = M_AP;
  s_apStart = millis();
  s_apUsed = false;
  Serial.printf("[WiFi] своя точка %s / %s, %s\n", s_host.c_str(), AP_PASS, WiFi.softAPIP().toString().c_str());
  startServices();
}

void begin(bool forceAp) {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  s_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;

  s_host = "wand-" + String(cfg.wandNo);
  pinMode(PIN_STATUS, OUTPUT);
  digitalWrite(PIN_STATUS, HIGH);

  WiFi.setHostname(s_host.c_str());
  if (forceAp) { startAp(); return; }
  WiFi.mode(WIFI_STA);
  feedback::statusSearching();
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(cfg.ssid, cfg.pass);
  WiFi.setTxPower((wifi_power_t)cfg.txQdBm);
  s_mode = M_CONNECTING;
  s_t0 = millis();
}

static void statusLed() {
  uint32_t t = millis();
  bool on = false;
  switch (s_mode) {
    case M_CONNECTING: on = (t / 100) & 1; break;              // часто
    case M_STA:        on = (t % 2000) < 50; break;            // вспышка раз в 2 с
    case M_AP:         on = (t % 500) < 50; break;             // вспышка 2 раза в с
    case M_OFF:        on = false; break;
  }
  digitalWrite(PIN_STATUS, on ? LOW : HIGH);
}

static void rollbackCheck() {
  if (!s_pending) return;
  bool up = s_services && (s_mode == M_AP || WiFi.status() == WL_CONNECTED);
  if (up) {
    esp_ota_mark_app_valid_cancel_rollback();
    s_pending = false;
    Serial.println("[OTA] сеть и морда есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] сети нет 5 мин — ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void loop() {
  if (s_mode == M_CONNECTING) {
    if (WiFi.status() == WL_CONNECTED) {
      s_mode = M_STA;
      WiFi.setSleep(cfg.wifiSleep ? true : false);
      WiFi.setTxPower((wifi_power_t)cfg.txQdBm);   // до подключения не держится — ставим ещё раз
      // Автопереподключение ядра сканирует эфир без остановки, пока сети нет, и душит задачу датчика
      // (C3 одноядерный). Потеряли сеть — Wi-Fi выключается до перезагрузки.
      WiFi.setAutoReconnect(false);
      Serial.printf("[WiFi] %s, %s, rssi %d\n", cfg.ssid, WiFi.localIP().toString().c_str(), WiFi.RSSI());
      diaglog::log("подключилась к %s за %lu мс, rssi %d", cfg.ssid, (unsigned long)(millis() - s_t0), WiFi.RSSI());
      startServices();
      feedback::statusGood();
    } else if (millis() - s_t0 > STA_TIMEOUT_MS) {
      Serial.println("[WiFi] сети нет 35 с");
      diaglog::log("сеть %s не нашлась за 35 с — своя точка", cfg.ssid);
      startAp();
      feedback::statusGood();
    }
  }
  // Связь с сетью квеста пропала: моргание (слабый сигнал, OTA) — переподключаемся до 20 с, кончик красный.
  // Не вернулась — ушли из зоны: Wi-Fi выкл до перезагрузки (поиск сети душит задачу датчика).
  if (s_mode == M_STA) {
    if (WiFi.status() == WL_CONNECTED) {
      if (s_lostAt) {
        diaglog::log("связь вернулась через %lu мс, rssi %d", (unsigned long)(millis() - s_lostAt), WiFi.RSSI());
        s_lostAt = 0;
        feedback::statusGood();
      }
    } else if (!s_lostAt) {
      s_lostAt = millis();
      diaglog::log("связь пропала — пробую переподключиться");
      feedback::statusSearching();
      WiFi.reconnect();
    } else if (millis() - s_lostAt > LOST_OFF_MS) {
      diaglog::wifiOff("сеть квеста не вернулась за 20 с");
      turnOff();
    }
  }
  // Своя точка нужна только для настройки: никто не подключился за 3 мин — гасим радио до перезагрузки.
  if (s_mode == M_AP) {
    if (WiFi.softAPgetStationNum() > 0) {
      if (!s_apUsed) Serial.println("[WiFi] к своей точке подключились — держу её");
      s_apUsed = true;
    } else if (!s_apUsed && !s_pending && millis() - s_apStart > AP_IDLE_OFF_MS) {
      Serial.println("[WiFi] к своей точке никто не подключился за 3 мин");
      diaglog::wifiOff("к своей точке никто не подключился");
      turnOff();
    }
  }
  if (s_services && s_mode != M_OFF) ArduinoOTA.handle();
  rollbackCheck();
  statusLed();
}

void turnOff() {
  if (s_mode == M_OFF) return;
  Serial.println("[WiFi] выключаю до перезагрузки");
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  s_mode = M_OFF;
  s_lostAt = 0;
  feedback::statusGood();
  diaglog::log("Wi-Fi выключен, loop идёт дальше");
}

Mode   mode() { return s_mode; }
String host() { return s_host; }
String ip() {
  if (s_mode == M_AP) return WiFi.softAPIP().toString();
  if (s_mode == M_STA) return WiFi.localIP().toString();
  return "";
}
int  rssi() { return s_mode == M_STA ? WiFi.RSSI() : 0; }
bool otaPending() { return s_pending; }

}

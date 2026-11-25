/*
 * ПЕНТОГРАММА (Хрономант) — ESP32-C3 SuperMini. Базовая прошивка: связь + кнопки + выходы вручную.
 *
 * 6 символов — сенсорные кнопки (модули TTP223: подтяжка внутри, в покое 0, касание — 1):
 *   символ 1 → GPIO0, 2 → GPIO1, 3 → GPIO3, 4 → GPIO4, 5 → GPIO5, 6 → GPIO6
 * Выходы (на транзисторы, 1 = включено), после старта всё выключено:
 *   налив в бутылочку → GPIO7, дверь → GPIO10, УФ-свет → GPIO2
 * I2C датчик температуры — потом: SDA GPIO8, SCL GPIO9 (подтяжки I2C держат загрузочные пины в «1»).
 * GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные: кнопки (в покое 0) на них нельзя.
 *
 * Хаб: quest/chronomage/pentagram/
 *   info    — «нажаты: 1 3 5 | налив off дверь off УФ off»
 *   state   — ON, пока зажат хоть один символ
 *   buttons — Налив / Дверь / УФ вкл-выкл (проверка выходов)
 *   cmd     — POUR 0|1, DOOR 0|1, UV 0|1, UV FADE мс (плавно 0→100 %), ALL 0
 *             УФ — ШИМ 5 кГц на GPIO2; «UV FADE 1000» шлёт база кристалла после синей волны, «UV 0» — когда сняли семя
 *   touch   — при каждом изменении: строка из 6 цифр, например «101000» (символы 1 и 3 зажаты)
 * Wi-Fi weasgley, OTA chrono-pentagram / chrono, автооткат (правило ~/.claude/CLAUDE.md).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"

#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-pentagram"
#define TOPIC_BASE   "quest/chronomage/pentagram/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

static const int TOUCH_PIN[6] = {0, 1, 3, 4, 5, 6};
#define TOUCH_ACTIVE HIGH
#define DEBOUNCE_MS  30

enum { OUT_POUR, OUT_DOOR, OUT_UV, N_OUT };
static const int   OUT_PIN[N_OUT]  = {7, 10, 2};
static const char* OUT_NAME[N_OUT] = {"налив", "дверь", "УФ"};
static bool g_out[N_OUT];

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
static String g_pendingCmd;
static bool   g_touch[6];
static bool   g_dirty = true;

// УФ — ШИМ: плавный разгон
#define UV_BITS  10
#define UV_MAX   ((1 << UV_BITS) - 1)
static float    g_uvFrom = 0, g_uvTo = 0, g_uvNow = 0;    // 0..1
static uint32_t g_uvT0 = 0, g_uvMs = 0;
static void uvWrite(float v) { g_uvNow = v; ledcWrite(OUT_PIN[OUT_UV], (uint32_t)(v * v * UV_MAX + 0.5f)); }   // квадрат — на глаз ровнее
static void uvFade(float to, uint32_t ms) {
  g_uvFrom = g_uvNow; g_uvTo = to; g_uvT0 = millis(); g_uvMs = ms;
  if (!ms) uvWrite(to);
  Serial.printf("[OUT] УФ → %d%% за %u мс\n", (int)(to * 100), ms);
}
static void uvTick() {
  if (!g_uvMs) return;
  float k = min(1.0f, (millis() - g_uvT0) / (float)g_uvMs);
  uvWrite(g_uvFrom + (g_uvTo - g_uvFrom) * k);
  if (k >= 1) g_uvMs = 0;
}

static void setOut(int i, bool on, uint32_t fadeMs = 0) {
  g_out[i] = on;
  if (i == OUT_UV) uvFade(on ? 1 : 0, fadeMs);
  else digitalWrite(OUT_PIN[i], on ? HIGH : LOW);
  Serial.printf("[OUT] %s %s\n", OUT_NAME[i], on ? "ВКЛ" : "выкл");
  g_dirty = true;
}

static String touchStr() { String s; for (int i = 0; i < 6; i++) s += g_touch[i] ? '1' : '0'; return s; }

static String infoLine() {
  String s = "нажаты:";
  bool any = false;
  for (int i = 0; i < 6; i++) if (g_touch[i]) { s += " " + String(i + 1); any = true; }
  if (!any) s += " —";
  s += " |";
  for (int i = 0; i < N_OUT; i++) s += String(" ") + OUT_NAME[i] + (g_out[i] ? " ON" : " off");
  return s;
}

static void handleCmd(String c) {
  c.trim(); c.toUpperCase();
  int sp = c.indexOf(' ');
  String k = sp < 0 ? c : c.substring(0, sp);
  String a = sp < 0 ? "" : c.substring(sp + 1);
  int v = sp < 0 ? -1 : a.toInt();
  int idx = k == "POUR" ? OUT_POUR : k == "DOOR" ? OUT_DOOR : k == "UV" ? OUT_UV : -1;
  if (idx == OUT_UV && a.startsWith("FADE")) setOut(OUT_UV, true, max(0L, a.substring(4).toInt()));
  else if (idx >= 0) setOut(idx, v < 0 ? !g_out[idx] : v > 0);      // без числа — переключить
  else if (k == "ALL") for (int i = 0; i < N_OUT; i++) setOut(i, v > 0);
  else Serial.println(F("? POUR 0|1, DOOR 0|1, UV 0|1, ALL 0"));
}

static void touchTick() {
  static uint32_t since[6];
  static bool raw[6];
  for (int i = 0; i < 6; i++) {
    bool r = digitalRead(TOUCH_PIN[i]) == TOUCH_ACTIVE;
    if (r != raw[i]) { raw[i] = r; since[i] = millis(); }
    if (r != g_touch[i] && millis() - since[i] >= DEBOUNCE_MS) {
      g_touch[i] = r;
      Serial.printf("[TOUCH] символ %d %s\n", i + 1, r ? "ЗАЖАТ" : "отпущен");
      mqtt.publish(TOPIC_BASE "touch", touchStr().c_str());
      g_dirty = true;
    }
  }
}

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

static void wifiBegin() {
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

static void wifiCheck() {
  static uint32_t downSince = 0;
  if (WiFi.status() == WL_CONNECTED) { downSince = 0; return; }
  if (!downSince) { downSince = millis(); return; }
  if (millis() - downSince > 20000) {
    Serial.println(F("[WiFi] нет связи 20 с — переподключаюсь"));
    WiFi.disconnect();
    wifiBegin();
    downSince = millis();
  }
}

void setup() {
  for (int i = 0; i < N_OUT; i++) { pinMode(OUT_PIN[i], OUTPUT); digitalWrite(OUT_PIN[i], LOW); }  // первым делом — выходы выкл
  ledcAttach(OUT_PIN[OUT_UV], 5000, UV_BITS); ledcWrite(OUT_PIN[OUT_UV], 0);
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Pentagram: 6 символов + налив/дверь/УФ ==="));
  for (int i = 0; i < 6; i++) pinMode(TOUCH_PIN[i], INPUT_PULLDOWN);   // модуль не подключён — читаем 0

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { g_uvMs = 0; uvWrite(0); for (int i = 0; i < N_OUT; i++) if (i != OUT_UV) digitalWrite(OUT_PIN[i], LOW); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { g_pendingCmd = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Налив вкл:"  TOPIC_BASE "cmd:POUR 1|"
      "Налив выкл:" TOPIC_BASE "cmd:POUR 0|"
      "Дверь вкл:"  TOPIC_BASE "cmd:DOOR 1|"
      "Дверь выкл:" TOPIC_BASE "cmd:DOOR 0|"
      "УФ вкл:"     TOPIC_BASE "cmd:UV 1|"
      "УФ выкл:"    TOPIC_BASE "cmd:UV 0|"
      "УФ плавно:"  TOPIC_BASE "cmd:UV FADE 1000|"
      "Всё выкл:"   TOPIC_BASE "cmd:ALL 0", 0, true);
    g_dirty = true;
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();
  if (g_pendingCmd.length()) { String c = g_pendingCmd; g_pendingCmd = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
  touchTick();
  uvTick();

  static uint32_t lastPub = 0, lastRssi = 0;
  if (g_dirty || millis() - lastPub >= 1000) {
    g_dirty = false; lastPub = millis();
    bool any = false; for (int i = 0; i < 6; i++) any |= g_touch[i];
    mqtt.publish(TOPIC_BASE "state", any ? "ON" : "OFF");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (millis() - lastRssi >= 5000) { lastRssi = millis(); mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str()); }
  delay(2);
}

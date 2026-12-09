/*
 * Зоотроп — ESP32-C3. 4 мотора DC (MOSFET, ШИМ 20 кГц) на GPIO 10,5,6,7, белая лента-стробоскоп (MOSFET) на GPIO4.
 * Хаб: quest/test/zoetrope/{state,info,cmd,buttons,rssi}. Кнопки (хаб показывает максимум 8): -10 -1 +1 +10 (вспышек/мин), M-.2 M+.2 (мотор 1, %), OFF, ON.
 * Команды (MQTT cmd и USB-консоль, Enter):
 *   F n      частота вспышек, вспышек/мин (= об/мин фигуры, при которой она стоит)
 *   F+ n / F- n   изменить на n
 *   T n      частота раскрытия; ровно на ней — ПАУЗА: 1 вспышка на оборот (T/K − D), фигура стоит и медленно вращается. T 0 — выкл
 *   K n      вспышек на оборот при раскрытии (2.618)   D n  скорость вращения в паузе, об/мин (1.5)
 *   W ms     длительность вспышки
 *   M+ n / M- n  мотор 1 ± n %
 *   M i %    скорость мотора i=1..4 (0 — все), 0..100 %
 *   OFF / ON всё выключить (моторы, лента) / включить обратно с прежними настройками
 *   L 0|1    лента постоянно (отладка)
 *   ?        состояние
 * Настройки в NVS. Wi-Fi weasgley, OTA zoetrope / chrono, автооткат (~/.claude/CLAUDE.md).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include "esp_timer.h"
#include "esp_ota_ops.h"

#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

#define OTA_HOSTNAME "zoetrope"
#define TOPIC_BASE   "quest/test/zoetrope/"
static const char* WIFI_SSID = "weasgley";
static const char* WIFI_PASS = "weasgley123";
PicoMQTT::Client mqtt("quest-hub.local", 1883, OTA_HOSTNAME);
Preferences prefs;

static const int MOT[4] = {10, 5, 6, 7};
static const int LED = 4;

static float g_mot[4] = {0, 0, 0, 0};   // %, шаг 0.1
static float g_rpm = 480;     // вспышек в минуту
static float g_w = 1.0f;      // мс
static float g_tgt = 960;     // T: частота «раскрытия» (золотой угол); ровно на ней — пауза. 0 — выкл.
static float g_k = 2.618f;    // K: вспышек на оборот при раскрытии (360/137.5)
static float g_d = 1.5f;      // D: в паузе фигура медленно вращается, об/мин
static bool  g_steady = false;
static bool  g_off = false;    // OFF: моторы стоят, лента тёмная (настройки сохраняются)
static bool  g_dirty = true;
static uint32_t g_saveAt = 0;
static String g_pending;

static esp_timer_handle_t tPer, tOff;
static void offCb(void*) { if (!g_steady) digitalWrite(LED, LOW); }
static void perCb(void*) {
  digitalWrite(LED, HIGH);
  esp_timer_start_once(tOff, (uint64_t)(g_w * 1000.0f));
}

static bool isPause() { return g_tgt > 0 && fabsf(g_rpm - g_tgt) < 0.5f; }

static void applyFreq() {
  g_rpm = constrain(g_rpm, 30.0f, 6000.0f);
  // пауза: 1 вспышка на оборот (обороты = T / K) чуть медленнее оборотов — фигура стоит и плавно вращается
  float out = isPause() ? g_tgt / g_k - g_d : g_rpm;
  esp_timer_stop(tPer);
  digitalWrite(LED, (g_steady && !g_off) ? HIGH : LOW);
  if (!g_steady && !g_off) esp_timer_start_periodic(tPer, (uint64_t)(60e6f / out));
}

static void setMot(int i, float pct) {
  g_mot[i] = constrain(pct, 0.0f, 100.0f);
  ledcWrite(MOT[i], g_off ? 0 : (uint32_t)(g_mot[i] * 1023 / 100 + 0.5f));
}

static String infoLine() {
  char b[64];
  snprintf(b, sizeof b, "%.0f/min%s w%.1fms M %.1f %.0f %.0f %.0f%s", g_rpm, isPause() ? " PAUSE" : "", g_w,
           g_mot[0], g_mot[1], g_mot[2], g_mot[3], g_off ? " OFF" : g_steady ? " LAMP" : "");
  return b;
}

static void handleCmd(String c) {
  c.trim(); c.toUpperCase();
  float a = 0, b = 0;
  int n = sscanf(c.c_str() + (c.length() > 1 && (c[1] == '+' || c[1] == '-') ? 2 : 1), "%f %f", &a, &b);
  if (c == "OFF" || c == "ON") {
    g_off = c == "OFF";
    for (int i = 0; i < 4; i++) setMot(i, g_mot[i]);
    applyFreq();
  }
  else if (c.startsWith("F+") && n >= 1)      { g_rpm += a; applyFreq(); }
  else if (c.startsWith("F-") && n >= 1) { g_rpm -= a; applyFreq(); }
  else if (c[0] == 'F' && n >= 1)        { g_rpm = a; applyFreq(); }
  else if (c[0] == 'T' && n >= 1)        { g_tgt = a; applyFreq(); }
  else if (c[0] == 'K' && n >= 1)        { g_k = constrain(a, 0.5f, 20.0f); applyFreq(); }
  else if (c[0] == 'D' && n >= 1)        { g_d = a; applyFreq(); }
  else if (c[0] == 'W' && n >= 1)        { g_w = constrain(a, 0.05f, 50.0f); }
  else if (c.startsWith("M+") && n >= 1) { setMot(0, g_mot[0] + a); }   // мотор 1 ± % (кнопки хаба)
  else if (c.startsWith("M-") && n >= 1) { setMot(0, g_mot[0] - a); }
  else if (c[0] == 'M' && n == 2) {
    if ((int)a == 0) for (int i = 0; i < 4; i++) setMot(i, b);
    else if (a >= 1 && a <= 4) setMot((int)a - 1, b);
  }
  else if (c[0] == 'L' && n >= 1)        { g_steady = a != 0; applyFreq(); }
  else if (c != "?") { Serial.println("? OFF | ON | F n | F+ n | F- n | W ms | M i % | L 0|1 | ?"); return; }
  Serial.println(infoLine());
  g_dirty = true;
  g_saveAt = millis() + 3000;
}

static void save() {
  prefs.putFloat("rpm", g_rpm);
  prefs.putFloat("w", g_w);
  prefs.putFloat("tgt", g_tgt);
  prefs.putFloat("k", g_k);
  prefs.putFloat("d", g_d);
  prefs.putBool("off", g_off);
  for (int i = 0; i < 4; i++) prefs.putFloat(("mf" + String(i)).c_str(), g_mot[i]);
}

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);
  prefs.begin("zoe", false);
  g_rpm = prefs.getFloat("rpm", 480);
  g_w = prefs.getFloat("w", 1.0f);
  g_tgt = prefs.getFloat("tgt", 960);
  g_k = prefs.getFloat("k", 2.618f);
  g_d = prefs.getFloat("d", 1.5f);
  g_off = prefs.getBool("off", false);
  for (int i = 0; i < 4; i++) {
    ledcAttach(MOT[i], 20000, 10);
    setMot(i, prefs.getFloat(("mf" + String(i)).c_str(), prefs.getUChar(("m" + String(i)).c_str(), 0)));
  }
  esp_timer_create_args_t p = {}; p.callback = perCb; p.name = "per";
  esp_timer_create(&p, &tPer);
  esp_timer_create_args_t o = {}; o.callback = offCb; o.name = "off";
  esp_timer_create(&o, &tOff);
  applyFreq();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char*, const char* p) { g_pending = p; });
  mqtt.connected_callback = []() {
    mqtt.publish(TOPIC_BASE "buttons",
      "-10:" TOPIC_BASE "cmd:F- 10|"
      "-1:"  TOPIC_BASE "cmd:F- 1|"
      "+1:"  TOPIC_BASE "cmd:F+ 1|"
      "+10:" TOPIC_BASE "cmd:F+ 10|"
      "M-.2:" TOPIC_BASE "cmd:M- 0.2|"
      "M+.2:" TOPIC_BASE "cmd:M+ 0.2|"
      "OFF:" TOPIC_BASE "cmd:OFF|"
      "ON:"  TOPIC_BASE "cmd:ON", 0, true);
    g_dirty = true;
  };
  mqtt.begin();
  Serial.println(infoLine());
}

void loop() {
  ArduinoOTA.handle();
  mqtt.loop();
  if (g_ota_pending) {
    if (WiFi.status() == WL_CONNECTED && mqtt.connected()) { esp_ota_mark_app_valid_cancel_rollback(); g_ota_pending = false; }
    else if (millis() > ROLLBACK_TIMEOUT_MS) esp_ota_mark_app_invalid_rollback_and_reboot();
  }
  if (g_pending.length()) { String c = g_pending; g_pending = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
  if (g_saveAt && (int32_t)(millis() - g_saveAt) >= 0) { g_saveAt = 0; save(); }

  static uint32_t lastPub = 0, lastRssi = 0;
  uint32_t now = millis();
  if (g_dirty || now - lastPub >= 2000) {
    g_dirty = false; lastPub = now;
    mqtt.publish(TOPIC_BASE "state", g_off ? "OFF" : "ON");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (now - lastRssi >= 5000) { lastRssi = now; mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str()); }
  delay(1);
}

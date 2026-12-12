/*
 * Хрономаг, комната 1 — табло: таймер цикла + 3 механики + дверь. ESP32-C3.
 *
 * Одна цепочка WS2812 на GPIO3, по порядку: кольцо-таймер (N0), «ворон» (N1, 26 — механика 1),
 * «фотодатчики» (N2), «кристаллы/вес» (N3). Длины — командой SEG n0 n1 n2 n3 (NVS), по умолчанию 70 20 20 20 (кольцо 70 — проверено).
 * Кольцо: заполняется за цикл хаба (quest/chronomage/cycle/start, синхронизация по cycle/tick),
 *         цвет всей заполненной части по оставшемуся времени: зелёный → белый → синий → красный; следующий светодиод плавно разгорается.
 * Механики: красные; выполнена — зелёная. Все три — все белые + дверь (GPIO4 = HIGH на 1 с).
 *         После открытия ничего не сбрасывается (только RESET или перезагрузка).
 * Хаб: quest/chronomage/room1/{state,info,cmd,buttons,rssi}
 *   cmd: DONE 1|2|3 (механику выполнили — сюда же будут слать маски/фото/весы), UNDO 1|2|3, RESET,
 *        DOOR (импульс двери, тест), TEST [0|1] (все отрезки горят: в каждом 10-й красный, последний синий), SEG n0 n1 n2 n3, BRI 0..255 (140), CYC с (длина цикла, 180), REV 0|1 (направление кольца, 1 — с конца), ?
 * Wi-Fi weasgley, OTA chrono-room1 / chrono, автооткат (~/.claude/CLAUDE.md).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"

#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-room1"
#define TOPIC_BASE   "quest/chronomage/room1/"
static const char* WIFI_SSID = "weasgley";
static const char* WIFI_PASS = "weasgley123";
PicoMQTT::Client mqtt("quest-hub.local", 1883, OTA_HOSTNAME);
Preferences prefs;

#define LED_PIN  3
#define DOOR_PIN 4
#define MAX_LEDS 1000
#define DOOR_MS  1000

Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

static int      g_seg[4] = {70, 26, 30, 30};   // кольцо 70, ворон 26, маски 30 — посчитано на стенде 2026-12-12; 4-я пока 30
static uint8_t  g_bri = 140;
static bool     g_rev = true;        // REV 1: кольцо заполняется с конца к началу
static uint32_t g_cycMs = 180000;
static uint32_t g_cycT0 = 0;          // millis() старта цикла
static uint32_t g_cycNo = 0;
static bool     g_done[3] = {false, false, false};
static bool     g_open = false;       // все выполнены, дверь открывали
static uint32_t g_doorUntil = 0;
static bool     g_dirty = true;
static bool     g_test = false;      // TEST: всё кольцо горит (подсчёт длины)
static String   g_pending;

static int total() { return g_seg[0] + g_seg[1] + g_seg[2] + g_seg[3]; }

static void doorPulse() { digitalWrite(DOOR_PIN, HIGH); g_doorUntil = millis() + DOOR_MS; Serial.println("[DOOR] open pulse"); }

static void checkAll() {
  if (!g_open && g_done[0] && g_done[1] && g_done[2]) { g_open = true; doorPulse(); }
}

// цвет кольца по доле оставшегося времени r (1 → 0): зелёный → белый → синий → красный
static void ringColor(float r, uint8_t& R, uint8_t& G, uint8_t& B) {
  static const uint8_t K[4][3] = {{255, 0, 0}, {0, 0, 255}, {255, 255, 255}, {0, 255, 0}};  // r = 0, 1/3, 2/3, 1
  r = constrain(r, 0.0f, 1.0f) * 3;
  int i = min(2, (int)r); float t = r - i;
  R = K[i][0] + (K[i + 1][0] - K[i][0]) * t;
  G = K[i][1] + (K[i + 1][1] - K[i][1]) * t;
  B = K[i][2] + (K[i + 1][2] - K[i][2]) * t;
}

static void render() {
  uint32_t now = millis();
  if (g_test) {
    // все отрезки горят: зелёный, каждый 10-й (от начала отрезка) красный, последний синий
    int p = 0;
    for (int sg = 0; sg < 4; sg++)
      for (int i = 0; i < g_seg[sg]; i++, p++)
        strip.setPixelColor(p, i == g_seg[sg] - 1 ? strip.Color(0, 0, 255) : i % 10 == 9 ? strip.Color(255, 0, 0) : strip.Color(0, 255, 0));
    for (int i = p; i < MAX_LEDS; i++) strip.setPixelColor(i, 0);
    strip.show();
    return;
  }
  float el = g_cycT0 ? min(1.0f, (now - g_cycT0) / (float)g_cycMs) : 0;
  uint8_t R, G, B; ringColor(1 - el, R, G, B);
  int n0 = g_seg[0];
  float fill = el * n0;
  int head = (int)fill;
  float part = fill - head;                         // следующий светодиод плавно разгорается
  for (int i = 0; i < n0; i++) {
    float k = i < head ? 1.0f : (i == head ? part : 0.0f);
    strip.setPixelColor(g_rev ? n0 - 1 - i : i, strip.Color(R * k, G * k, B * k));   // вся заполненная часть — одним цветом
  }
  int p = n0;
  for (int m = 0; m < 3; m++) {
    uint32_t c = g_open ? strip.Color(255, 255, 255) : g_done[m] ? strip.Color(0, 255, 0) : strip.Color(255, 0, 0);
    for (int i = 0; i < g_seg[m + 1]; i++) strip.setPixelColor(p++, c);
  }
  for (int i = p; i < MAX_LEDS; i++) strip.setPixelColor(i, 0);
  strip.show();
}

static String infoLine() {
  int left = g_cycT0 ? max(0, (int)((g_cycMs - min(g_cycMs, millis() - g_cycT0)) / 1000)) : -1;
  char b[64];
  if (g_test) { snprintf(b, sizeof b, "TEST %d/%d/%d/%d (10th red, last blue)", g_seg[0], g_seg[1], g_seg[2], g_seg[3]); return b; }
  snprintf(b, sizeof b, "%s M%c P%c C%c | %ds | %d/%d/%d/%d", g_open ? "OPEN" : "WAIT",
           g_done[0] ? '+' : '-', g_done[1] ? '+' : '-', g_done[2] ? '+' : '-', left,
           g_seg[0], g_seg[1], g_seg[2], g_seg[3]);
  return b;
}

static void saveCfg() {
  for (int i = 0; i < 4; i++) prefs.putInt(("s" + String(i)).c_str(), g_seg[i]);
  prefs.putUChar("bri", g_bri);
  prefs.putUInt("cyc", g_cycMs);
  prefs.putBool("rev", g_rev);
}

static void handleCmd(String c) {
  c.trim(); c.toUpperCase();
  int a[4] = {0, 0, 0, 0};
  int sp = c.indexOf(' ');
  String k = sp < 0 ? c : c.substring(0, sp);
  int n = sp < 0 ? 0 : sscanf(c.c_str() + sp, "%d %d %d %d", &a[0], &a[1], &a[2], &a[3]);
  if (k == "DONE" && n == 1 && a[0] >= 1 && a[0] <= 3) { g_done[a[0] - 1] = true; checkAll(); }
  else if (k == "UNDO" && n == 1 && a[0] >= 1 && a[0] <= 3 && !g_open) { g_done[a[0] - 1] = false; }
  else if (k == "RESET") { g_done[0] = g_done[1] = g_done[2] = false; g_open = false; }
  else if (k == "DOOR")  { doorPulse(); }
  else if (k == "TEST")  { g_test = n == 1 ? a[0] != 0 : !g_test; }
  else if (k == "SEG" && n == 4) {
    if (a[0] + a[1] + a[2] + a[3] <= MAX_LEDS) { for (int i = 0; i < 4; i++) g_seg[i] = max(0, a[i]); saveCfg(); }
  }
  else if (k == "BRI" && n == 1) { g_bri = constrain(a[0], 0, 255); strip.setBrightness(g_bri); saveCfg(); }
  else if (k == "REV" && n == 1) { g_rev = a[0] != 0; saveCfg(); }
  else if (k == "CYC" && n == 1 && a[0] > 0) { g_cycMs = a[0] * 1000UL; saveCfg(); }
  else if (k != "?") { Serial.println("? DONE n | UNDO n | RESET | DOOR | TEST [0|1] | SEG n0 n1 n2 n3 | BRI n | CYC s | REV 0|1 | ?"); return; }
  Serial.println(infoLine());
  g_dirty = true;
}

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  pinMode(DOOR_PIN, OUTPUT);
  digitalWrite(DOOR_PIN, LOW);
  Serial.begin(115200);
  prefs.begin("room1", false);
  for (int i = 0; i < 4; i++) g_seg[i] = prefs.getInt(("s" + String(i)).c_str(), g_seg[i]);
  g_bri = prefs.getUChar("bri", 140);
  g_cycMs = prefs.getUInt("cyc", 180000);
  g_rev = prefs.getBool("rev", true);
  strip.begin();
  strip.setBrightness(g_bri);
  render();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char*, const char* p) { g_pending = p; });
  mqtt.subscribe("quest/chronomage/cycle/start", [](const char*, const char* p) {
    g_cycT0 = millis(); const char* q = strstr(p, "\"cycle\":"); if (q) g_cycNo = atol(q + 8); g_dirty = true;
  });
  mqtt.subscribe("quest/chronomage/cycle/tick", [](const char*, const char* p) {   // {"remaining":N} — подстройка
    const char* q = strstr(p, "\"remaining\":");
    if (!q) return;
    uint32_t rem = atol(q + 12) * 1000UL;
    if (rem <= g_cycMs) g_cycT0 = millis() - (g_cycMs - rem);
  });
  mqtt.connected_callback = []() {
    mqtt.publish(TOPIC_BASE "buttons",
      "Masks done:"    TOPIC_BASE "cmd:DONE 1|"
      "Photo done:"    TOPIC_BASE "cmd:DONE 2|"
      "Crystals done:" TOPIC_BASE "cmd:DONE 3|"
      "Reset:"         TOPIC_BASE "cmd:RESET|"
      "Door pulse:"    TOPIC_BASE "cmd:DOOR|"
      "Test ring:"     TOPIC_BASE "cmd:TEST", 0, true);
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
  if (g_doorUntil && (int32_t)(millis() - g_doorUntil) >= 0) { g_doorUntil = 0; digitalWrite(DOOR_PIN, LOW); }

  static uint32_t lastFrame = 0, lastPub = 0, lastRssi = 0;
  uint32_t now = millis();
  if (now - lastFrame >= 33) { lastFrame = now; render(); }
  if (g_dirty || now - lastPub >= 2000) {
    g_dirty = false; lastPub = now;
    mqtt.publish(TOPIC_BASE "state", g_open ? "OPEN" : "WAIT");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (now - lastRssi >= 5000) { lastRssi = now; mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str()); }
  delay(1);
}

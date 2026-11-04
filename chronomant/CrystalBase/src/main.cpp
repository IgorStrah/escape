/*
 * БАЗА КРИСТАЛЛА — хрономаг, основной свет. ESP32-C3 SuperMini / PlatformIO (arduino)
 *
 * Лента Lemlux COB-RGB420-10-IC-WP: 24 В, IC WS2811, 10 пикселей/м, 5 м = 50 пикселей.
 * Поделена на 5 отрезков по 1 м (10 пикселей). Горит цветом, который поймал
 * кристалл (quest/chronomage/crystal/color, "R,G,B"): новый цвет — плавный
 * переход за 2 с. Каждый отрезок пульсирует сам по себе — яркость 200..250 из
 * 255, свой период 3..5 с и своя фаза. Цвет 0,0,0 (кристалл погашен) — лента гаснет.
 * Фильтры «когда менять цвет» стоят в кристалле — сюда приходит уже решённое.
 *
 * Подключение:
 *   DATA ленты → резистор 100–330 Ом → GPIO3 (провод ≤ 30–50 см)
 *   БП 24 В ≥ 3 А на ленту, GND БП соединить с GND C3
 *   3,3 В на DATA без сдвига уровня — на грани порога WS2811. Глючит — инвертирующий
 *   сдвиг на BSS138/2N7000 с подтяжкой к 5 В (тогда в прошивке нужен инверсный вывод).
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные.
 *
 * Хаб: quest/chronomage/crbase/
 *   info  — "CRYSTAL 0,40,255 GRB 50px" / "WORK" / "TEST R"
 *   state — ON, когда лента горит
 *   cmd   — AUTO (цвет кристалла), WORK (рабочий свет, белый), OFF,
 *           TEST (по кругу R, G, B на всю ленту — узнать порядок цветов),
 *           ORDER GRB|RGB|BRG|RBG|GBR|BGR, N пикселей (50), SEG пикселей в отрезке (10)
 *   ORDER/N/SEG помнятся после перезагрузки. Режим после старта — AUTO.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-crbase"
#define TOPIC_BASE   "quest/chronomage/crbase/"
#define T_CRYSTAL    "quest/chronomage/seed/color"     // цвет, который поймало семя

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define LED_PIN     3
#define MAX_PIX     150
#define MAX_SEG     15
#define FADE_MS     2000         // переход на новый цвет
#define PULSE_LO    200
#define PULSE_HI    250
#define FRAME_MS    20

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(MAX_PIX, LED_PIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

static int    g_n   = 50;        // пикселей
static int    g_seg = 10;        // пикселей в отрезке (1 м)
static String g_order = "GRB";

enum Mode { M_AUTO, M_WORK, M_OFF, M_TEST };
static Mode g_mode = M_AUTO;

// цвет: плавно от from к target
static float    cur[3], from[3];
static uint8_t  target[3];
static uint8_t  crystal[3];      // последнее, что прислал кристалл
static uint32_t fadeT0 = 0;

// пульс: у каждого отрезка свой период и фаза
static float segPeriod[MAX_SEG], segPhase[MAX_SEG];

static String pendingCmd, pendingColor;

static neoPixelType orderType(const String& o) {
  if (o == "RGB") return NEO_RGB + NEO_KHZ800;
  if (o == "BRG") return NEO_BRG + NEO_KHZ800;
  if (o == "RBG") return NEO_RBG + NEO_KHZ800;
  if (o == "GBR") return NEO_GBR + NEO_KHZ800;
  if (o == "BGR") return NEO_BGR + NEO_KHZ800;
  return NEO_GRB + NEO_KHZ800;
}

static void setTarget(uint8_t r, uint8_t g, uint8_t b) {
  memcpy(from, cur, sizeof(from));
  target[0] = r; target[1] = g; target[2] = b;
  fadeT0 = millis();
}

static void applyMode() {
  if (g_mode == M_AUTO) setTarget(crystal[0], crystal[1], crystal[2]);
  if (g_mode == M_WORK) setTarget(255, 255, 255);
  if (g_mode == M_OFF)  setTarget(0, 0, 0);
}

static void frame() {
  uint32_t now = millis();
  if (g_mode == M_TEST) {                       // R, G, B по 2 с на всю ленту, без пульса
    static const uint32_t C[3] = {0xFF0000, 0x00FF00, 0x0000FF};
    uint32_t c = C[(now / 2000) % 3];
    for (int i = 0; i < MAX_PIX; i++) strip.setPixelColor(i, i < g_n ? c : 0);
    strip.show();
    return;
  }
  float k = min(1.0f, (now - fadeT0) / (float)FADE_MS);
  k = k * k * (3 - 2 * k);
  for (int i = 0; i < 3; i++) cur[i] = from[i] + (target[i] - from[i]) * k;

  float t = now / 1000.0f;
  for (int i = 0; i < MAX_PIX; i++) {
    if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
    int s = min(i / max(g_seg, 1), MAX_SEG - 1);
    float w = 0.5f + 0.5f * sinf(2 * PI * t / segPeriod[s] + segPhase[s]);
    float lvl = (g_mode == M_WORK ? 255 : PULSE_LO + (PULSE_HI - PULSE_LO) * w) / 255.0f;
    strip.setPixelColor(i, (uint8_t)(cur[0] * lvl), (uint8_t)(cur[1] * lvl), (uint8_t)(cur[2] * lvl));
  }
  strip.show();
}

static bool lit() {
  return g_mode == M_TEST || cur[0] + cur[1] + cur[2] > 1 || target[0] + target[1] + target[2] > 0;
}

static String infoLine() {
  char b[64];
  if (g_mode == M_TEST)      snprintf(b, sizeof(b), "TEST %c %s %dpx", "RGB"[(millis() / 2000) % 3], g_order.c_str(), g_n);
  else if (g_mode == M_WORK) snprintf(b, sizeof(b), "WORK %s %dpx", g_order.c_str(), g_n);
  else if (g_mode == M_OFF)  snprintf(b, sizeof(b), "OFF");
  else snprintf(b, sizeof(b), "CRYSTAL %u,%u,%u %s %dx%d", crystal[0], crystal[1], crystal[2], g_order.c_str(),
                (g_n + g_seg - 1) / g_seg, g_seg);
  return b;
}

static void onCrystal(const String& p) {
  int r, g, b;
  if (sscanf(p.c_str(), "%d,%d,%d", &r, &g, &b) != 3) return;
  crystal[0] = constrain(r, 0, 255); crystal[1] = constrain(g, 0, 255); crystal[2] = constrain(b, 0, 255);
  Serial.printf("[BASE] кристалл: %u,%u,%u\n", crystal[0], crystal[1], crystal[2]);
  if (g_mode == M_AUTO) applyMode();
}

static void handleCmd(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  if      (k == "AUTO") { g_mode = M_AUTO; applyMode(); }
  else if (k == "WORK") { g_mode = M_WORK; applyMode(); }
  else if (k == "OFF")  { g_mode = M_OFF;  applyMode(); }
  else if (k == "TEST") { g_mode = M_TEST; }
  else if (k == "ORDER" && a.length() == 3) {
    g_order = a; prefs.putString("order", g_order);
    strip.updateType(orderType(g_order));
  }
  else if (k == "N" && a.toInt() > 0)   { g_n = constrain(a.toInt(), 1, MAX_PIX); prefs.putInt("n", g_n); }
  else if (k == "SEG" && a.toInt() > 0) { g_seg = constrain(a.toInt(), 1, MAX_PIX); prefs.putInt("seg", g_seg); }
  else { Serial.println(F("? AUTO, WORK, OFF, TEST, ORDER GRB|RGB|BRG|RBG|GBR|BGR, N, SEG")); return; }
  Serial.printf("ok: %s\n", infoLine().c_str());
  mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
}

// ---------- сеть ----------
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
  if (downSince == 0) { downSince = millis(); return; }
  if (millis() - downSince > 20000) {
    Serial.println(F("[WiFi] нет связи 20 с — переподключаюсь"));
    WiFi.disconnect();
    wifiBegin();
    downSince = millis();
  }
}

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Crystal base: WS2811 24V, 5 x 1 m ==="));

  prefs.begin("crbase", false);
  g_n     = prefs.getInt("n", g_n);
  g_seg   = prefs.getInt("seg", g_seg);
  g_order = prefs.getString("order", g_order);

  randomSeed(esp_random());
  for (int s = 0; s < MAX_SEG; s++) {
    segPeriod[s] = 3.0f + random(0, 2001) / 1000.0f;      // 3..5 с
    segPhase[s]  = random(0, 6284) / 1000.0f;             // 0..2π
  }

  strip.updateType(orderType(g_order));
  strip.begin();
  strip.clear();
  strip.show();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { strip.clear(); strip.show(); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.subscribe(T_CRYSTAL, [](const char* t, const char* p) { pendingColor = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Auto:"  TOPIC_BASE "cmd:AUTO|"
      "Work:"  TOPIC_BASE "cmd:WORK|"
      "Off:"   TOPIC_BASE "cmd:OFF|"
      "Test:"  TOPIC_BASE "cmd:TEST|"
      "GRB:"   TOPIC_BASE "cmd:ORDER GRB|"
      "RGB:"   TOPIC_BASE "cmd:ORDER RGB|"
      "BRG:"   TOPIC_BASE "cmd:ORDER BRG", 0, true);
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (pendingCmd.length())   { String c = pendingCmd;   pendingCmd = "";   handleCmd(c); }
  if (pendingColor.length()) { String c = pendingColor; pendingColor = ""; onCrystal(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));

  static uint32_t lastFrame = 0;
  if (millis() - lastFrame >= FRAME_MS) { lastFrame = millis(); frame(); }

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= 1000) {
    lastPub = millis();
    mqtt.publish(TOPIC_BASE "state", lit() ? "ON" : "OFF");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(2);
}

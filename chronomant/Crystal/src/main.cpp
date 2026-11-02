/*
 * КРИСТАЛЛ — хрономаг. ESP32-C3 SuperMini / PlatformIO (framework = arduino)
 * Датчик цвета APDS-9960 (GY-9960) + WS2812 внутри кристалла.
 *
 * Кристалл светится своим цветом. Раз в 200 мс лента гаснет, датчик делает
 * один замер (~8 мс) и лента загорается снова — свой свет в замер не попадает.
 * Замер «источник», если он ярче фона в BRIGHT раз (фон — медленное, ~10 с,
 * среднее по всем замерам: постоянный свет комнаты в него уходит). 5 источников подряд с похожим цветом (доли R/G/B отличаются
 * меньше TOL) — цвет принят: кристалл раз в 100 мс сдвигается на 5% к нему
 * (полный переход 2 с). Новый принятый цвет посреди перехода — переход
 * начинается заново от текущего.
 *
 * Фильтр 1: принятый цвет отличается от текущего (|ΔR|+|ΔG|+|ΔB|) меньше DIFF —
 * не перекрашиваемся (иначе кристалл бесконечно «доползает» до своего же цвета).
 * Фильтр 2: цвет уходит базе (CrystalBase, лента 5 × 1 м) только по событию на
 * пине кристалла GATE_PIN — событие ещё не придумано, gateEvent() пока всегда true.
 *
 * Подключение:
 *   GY-9960: VCC → 3V3 (только 3.3 В!), GND, SDA → GPIO4, SCL → GPIO5, INT/VL — нет
 *   WS2812:  DIN → GPIO3, питание 5 В, земля общая с C3
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные.
 *
 * Хаб: quest/chronomage/crystal/
 *   info  — "BLUE 0,40,255 c1200 bg300 3/5" (цвет, RGB ленты, яркость замера,
 *           фон, сколько похожих замеров набрано)
 *   state — ON, когда кристалл горит (не чёрный)
 *   color — "R,G,B" текущий принятый цвет (retained) — для базы
 *   cmd   — COLOR r g b (задать цвет сразу), BRI 0..255, N число диодов,
 *           GAIN 1|4|16|64, TIME мс, BRIGHT k (во сколько раз ярче фона),
 *           TOL доля (0.06), SAT степень насыщенности (2), DIFF (90), RAW 0|1
 *   Те же команды — в мониторе порта (115200). N/BRI/COLOR/GAIN/TIME/BRIGHT/DIFF
 *   помнятся после перезагрузки.
 */
#include <Arduino.h>
#include <Wire.h>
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

#define OTA_HOSTNAME "chrono-crystal"
#define TOPIC_BASE   "quest/chronomage/crystal/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define I2C_SDA     4
#define I2C_SCL     5
#define LED_PIN     3
#define MAX_LEDS    60

#define MEASURE_MS  200      // раз в сколько гасим ленту и меряем
#define FADE_MS     100      // шаг перехода
#define FADE_STEPS  20       // по 5% — 20 шагов
#define NEED_SAME   5        // похожих замеров подряд
#define GATE_PIN    6        // фильтр 2: событие на пине кристалла — ЗАРЕЗЕРВИРОВАН, пока не читается

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

// ---- настройки ----
static int   g_n      = 24;      // диодов в кристалле
static int   g_bri    = 180;
static int   g_gain   = 64;
static float g_timeMs = 5.6;     // время накопления (≈ сколько лента тёмная, + ~2.4 мс старт)
static float g_bright = 2.0;     // источник ярче фона во столько раз
static float g_tol    = 0.06;    // допуск по долям R/G/B
static float g_sat    = 2.0;     // >1 — цвет ленты насыщеннее, чем «мутный» замер
static int   g_diff   = 90;      // фильтр 1: новый цвет принимается, если |ΔR|+|ΔG|+|ΔB| ≥ DIFF
static bool  g_raw    = false;
static int   g_pre    = 0;       // мкс между «погасить ленту» и началом замера

// ---- цвет кристалла ----
static uint8_t  cur[3] = {255, 160, 0};          // что горит сейчас (жёлтый)
static uint8_t  from[3], target[3];
static int      fadeStep = FADE_STEPS;           // == FADE_STEPS — перехода нет
static uint32_t lastFade = 0;

// ---- замеры ----
static bool     g_apdsOk = false;
static uint8_t  g_apdsId = 0;
static uint16_t r_, g_, b_, c_;
static float    bg = 0;                          // фон по C
static int      same = 0;                        // похожих источников подряд
static float    acc[3];                          // сумма долей R/G/B этой серии
static float    ref[3];                          // доли первого замера серии
static const char* g_name = "-";                 // как назвали последний источник
static String   pendingCmd;

// ---------- APDS-9960 по регистрам (клон с ID 0x9E — библиотеки не принимают) ----------
#define APDS_ADDR 0x39
static bool apdsWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(APDS_ADDR); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool apdsRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(APDS_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)APDS_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static void applySensor() {
  int ag = g_gain >= 64 ? 3 : g_gain >= 16 ? 2 : g_gain >= 4 ? 1 : 0;
  apdsWrite(0x81, constrain(256 - (int)lroundf(g_timeMs / 2.78f), 0, 255));  // ATIME
  apdsWrite(0x8F, ag);                                                        // CONTROL: AGAIN
}
static bool apdsInit() {
  uint8_t id;
  if (!apdsRead(0x92, &id, 1)) return false;
  g_apdsId = id;
  apdsWrite(0x80, 0x01);           // только PON: цвет включаем лишь на время замера
  applySensor();
  return true;
}

// ---------- лента ----------
static void showCur() {
  uint32_t col = strip.Color(cur[0], cur[1], cur[2]);
  for (int i = 0; i < MAX_LEDS; i++) strip.setPixelColor(i, i < g_n ? col : 0);
  strip.setBrightness(g_bri);
  strip.show();
}

// Один замер в темноте: лента гаснет → цикл накопления → лента горит снова
static bool measureDark() {
  strip.clear(); strip.show();
  if (g_pre) delayMicroseconds(g_pre);                       // лента гаснет не мгновенно
  apdsWrite(0x80, 0x03);                                      // PON | AEN — цикл пошёл
  uint32_t t0 = millis(), lim = (uint32_t)g_timeMs + 15;
  uint8_t st = 0, d[8];
  bool ok = false;
  delay((uint32_t)g_timeMs + 3);                              // ~2.4 мс старт + накопление
  while (millis() - t0 < lim) {
    if (!apdsRead(0x93, &st, 1)) break;
    if (st & 0x01) { ok = apdsRead(0x94, d, 8); break; }      // AVALID: C, R, G, B
    delay(1);
  }
  apdsWrite(0x80, 0x01);
  showCur();
  if (!ok) return false;
  c_ = d[0] | d[1] << 8; r_ = d[2] | d[3] << 8;
  g_ = d[4] | d[5] << 8; b_ = d[6] | d[7] << 8;
  return true;
}

// Фильтр 2 для ленты базы: «событие на пине кристалла». Какое — ещё не придумано,
// поэтому пока всегда «да». Цвет уходит базе, только когда здесь true.
static bool gateEvent() {
  return true;
}
static bool g_pubPending = false;               // цвет готов, ждёт gateEvent()

static void publishColor() {
  char b[16]; snprintf(b, sizeof(b), "%u,%u,%u", cur[0], cur[1], cur[2]);
  mqtt.publish(TOPIC_BASE "color", b, 0, true);
  g_pubPending = false;
  Serial.printf("[CRYSTAL] базе ушёл цвет %s\n", b);
}

static int colorDiff(const uint8_t a[3], const uint8_t b[3]) {
  return abs(a[0] - b[0]) + abs(a[1] - b[1]) + abs(a[2] - b[2]);
}

static void startFade(const uint8_t to[3]) {
  if (fadeStep >= FADE_STEPS && !memcmp(to, cur, 3)) return;   // уже этот цвет
  memcpy(from, cur, 3); memcpy(target, to, 3);
  fadeStep = 0; lastFade = millis();
}

static void fadeTick() {
  if (fadeStep >= FADE_STEPS || millis() - lastFade < FADE_MS) return;
  lastFade = millis();
  fadeStep++;
  for (int i = 0; i < 3; i++) cur[i] = from[i] + (target[i] - from[i]) * fadeStep / FADE_STEPS;
  showCur();
  if (fadeStep == FADE_STEPS) {
    prefs.putBytes("cur", cur, 3);
    Serial.printf("[CRYSTAL] стал %u,%u,%u\n", cur[0], cur[1], cur[2]);
    g_pubPending = true;                         // базе — когда сработает gateEvent()
  }
}

// ---------- цвет ----------
static const char* nameOf(const float f[3]) {
  float mx = max(f[0], max(f[1], f[2])), mn = min(f[0], min(f[1], f[2]));
  if (mx <= 0 || (mx - mn) / mx < 0.15f) return "WHITE";
  float h;
  if (mx == f[0])      h = 60 * fmodf((f[1] - f[2]) / (mx - mn), 6);
  else if (mx == f[1]) h = 60 * ((f[2] - f[0]) / (mx - mn) + 2);
  else                 h = 60 * ((f[0] - f[1]) / (mx - mn) + 4);
  if (h < 0) h += 360;
  if (h < 20 || h >= 330) return "RED";
  if (h < 45)  return "ORANGE";
  if (h < 70)  return "YELLOW";
  if (h < 160) return "GREEN";
  if (h < 200) return "CYAN";
  if (h < 260) return "BLUE";
  return "PURPLE";
}

// доли R/G/B → цвет ленты: по максимуму до 255, слабые каналы прижаты (SAT)
static void toLed(const float f[3], uint8_t out[3]) {
  float mx = max(f[0], max(f[1], f[2]));
  for (int i = 0; i < 3; i++) out[i] = mx > 0 ? (uint8_t)lroundf(255 * powf(f[i] / mx, g_sat)) : 0;
}

static void onSample() {
  float sum = (float)r_ + g_ + b_;
  bool src = sum > 0 && c_ > 20 && c_ > bg * g_bright;
  // фон — медленно (~10 с) по ВСЕМ замерам: постоянный свет комнаты им становится,
  // а фонарь, поднесённый на 1–2 с, остаётся ярче фона
  bg = bg <= 0 ? c_ : bg * 0.98f + c_ * 0.02f;
  if (!src) { same = 0; return; }
  float f[3] = {r_ / sum, g_ / sum, b_ / sum};
  g_name = nameOf(f);
  bool like = same > 0;
  for (int i = 0; i < 3 && like; i++) like = fabsf(f[i] - ref[i]) < g_tol;
  if (!like) { same = 0; memcpy(ref, f, sizeof(ref)); acc[0] = acc[1] = acc[2] = 0; }
  for (int i = 0; i < 3; i++) acc[i] += f[i];
  if (++same >= NEED_SAME) {
    float avg[3] = {acc[0] / same, acc[1] / same, acc[2] / same};
    uint8_t to[3]; toLed(avg, to);
    const uint8_t* dest = fadeStep < FADE_STEPS ? target : cur;     // куда кристалл уже идёт
    int d = colorDiff(to, dest);
    if (d < g_diff) {                            // фильтр 1: тот же цвет — не перекрашиваемся
      if (g_raw) Serial.printf("[CRYSTAL] %s %u,%u,%u — почти как сейчас (Δ%d < %d), пропуск\n",
                               nameOf(avg), to[0], to[1], to[2], d, g_diff);
    } else {
      Serial.printf("[CRYSTAL] принят %s → %u,%u,%u (Δ%d)\n", nameOf(avg), to[0], to[1], to[2], d);
      startFade(to);
    }
    same = 0;                                       // следующий цвет — снова 5 замеров
  }
}

static String infoLine() {
  if (!g_apdsOk) return "APDS NOT FOUND (SDA4 SCL5)";
  char b[64];
  snprintf(b, sizeof(b), "%s %u,%u,%u c%u bg%.0f %d/%d", g_name, cur[0], cur[1], cur[2], c_, bg, same, NEED_SAME);
  return b;
}

static void handleCmd(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  float v = a.length() ? a.toFloat() : -1;
  if (k == "COLOR") {
    int r, g, b;
    if (sscanf(a.c_str(), "%d %d %d", &r, &g, &b) != 3 && sscanf(a.c_str(), "%d,%d,%d", &r, &g, &b) != 3) return;
    uint8_t to[3] = {(uint8_t)constrain(r, 0, 255), (uint8_t)constrain(g, 0, 255), (uint8_t)constrain(b, 0, 255)};
    fadeStep = FADE_STEPS; memcpy(cur, to, 3); showCur();
    prefs.putBytes("cur", cur, 3);
    publishColor();                              // ручной цвет — базе сразу, без фильтров
  }
  else if (k == "BRI"    && v >= 0) { g_bri = constrain((int)v, 0, 255); prefs.putInt("bri", g_bri); showCur(); }
  else if (k == "N"      && v > 0)  { g_n = constrain((int)v, 1, MAX_LEDS); prefs.putInt("n", g_n); showCur(); }
  else if (k == "GAIN"   && v > 0)  { g_gain = v;   prefs.putInt("gain", g_gain); applySensor(); }
  else if (k == "TIME"   && v > 0)  { g_timeMs = v; prefs.putFloat("time", g_timeMs); applySensor(); }
  else if (k == "BRIGHT" && v > 0)  { g_bright = v; prefs.putFloat("bright", g_bright); }
  else if (k == "TOL"    && v > 0)  g_tol = v;
  else if (k == "PRE"    && v >= 0) g_pre = v;
  else if (k == "DIFF"   && v >= 0) { g_diff = v; prefs.putInt("diff", g_diff); }
  else if (k == "SAT"    && v > 0)  g_sat = v;
  else if (k == "RAW")              g_raw = v > 0;
  else { Serial.println(F("? COLOR r g b, BRI, N, GAIN 1|4|16|64, TIME мс, BRIGHT k, TOL, SAT, DIFF, RAW 0|1")); return; }
  char b[64];
  snprintf(b, sizeof(b), "n%d bri%d g%d t%.0f br%.1f tol%.2f sat%.1f d%d", g_n, g_bri, g_gain, g_timeMs, g_bright, g_tol, g_sat, g_diff);
  Serial.printf("ok: %s\n", b);
  mqtt.publish(TOPIC_BASE "info", b);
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
  Serial.println(F("\n=== Crystal: APDS-9960 + WS2812 ==="));

  prefs.begin("crystal", false);
  g_n      = prefs.getInt("n", g_n);
  g_bri    = prefs.getInt("bri", g_bri);
  g_gain   = prefs.getInt("gain", g_gain);
  g_timeMs = prefs.getFloat("time", g_timeMs);
  g_bright = prefs.getFloat("bright", g_bright);
  g_diff   = prefs.getInt("diff", g_diff);
  prefs.getBytes("cur", cur, 3);

  strip.begin();
  showCur();

  Wire.begin(I2C_SDA, I2C_SCL);
  g_apdsOk = apdsInit();
  if (g_apdsOk) Serial.printf("[APDS] OK 0x39, ID 0x%02X\n", g_apdsId);
  else          Serial.println(F("[APDS] НЕ НАЙДЕН — SDA4/SCL5, питание 3.3 В"));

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
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    char b[16]; snprintf(b, sizeof(b), "%u,%u,%u", cur[0], cur[1], cur[2]);
    mqtt.publish(TOPIC_BASE "color", b, 0, true);
    mqtt.publish(TOPIC_BASE "buttons",
      "Yellow:" TOPIC_BASE "cmd:COLOR 255 160 0|"
      "Off:"    TOPIC_BASE "cmd:COLOR 0 0 0|"
      "Gain 4:"  TOPIC_BASE "cmd:GAIN 4|"
      "Gain 16:" TOPIC_BASE "cmd:GAIN 16|"
      "Gain 64:" TOPIC_BASE "cmd:GAIN 64", 0, true);
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));

  static uint32_t lastMeas = 0;
  if (millis() - lastMeas >= (g_apdsOk ? MEASURE_MS : 3000)) {
    lastMeas = millis();
    if (!g_apdsOk) {
      if ((g_apdsOk = apdsInit())) Serial.printf("[APDS] появился, ID 0x%02X\n", g_apdsId);
    } else if (measureDark()) {
      onSample();
      if (g_raw) Serial.printf("r%u g%u b%u c%u bg%.0f %s %d\n", r_, g_, b_, c_, bg, g_name, same);
    } else {
      g_apdsOk = false;
      Serial.println(F("[APDS] пропал с шины"));
    }
  }
  fadeTick();
  if (g_pubPending && gateEvent()) publishColor();

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= 1000) {
    lastPub = millis();
    mqtt.publish(TOPIC_BASE "state", (cur[0] | cur[1] | cur[2]) ? "ON" : "OFF");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(5);
}

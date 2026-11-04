/*
 * КРИСТАЛЛ — хрономаг. ESP32-C3 SuperMini / PlatformIO (framework = arduino)
 * Датчик цвета APDS-9960 (GY-9960) + WS2812 внутри кристалла.
 *
 * Снят со стенда (пока всегда; пин «на стенде» — потом, сейчас команда STAND 0|1) —
 * горит тусклым дежурным белым DIM% (2%). На стенде:
 * кристалл светится своим цветом и пульсирует: FLOOR% → 100% → FLOOR%, цикл PERIOD
 * (2 с). На дне каждого цикла лента гаснет ПОЛНОСТЬЮ (~50 мс — иначе датчик видит
 * её саму), датчик делает 5 замеров подряд, лента загорается снова.
 * Замер «источник», если C ≥ MIN и C ≥ фон × BRIGHT (фон — медленное, ~10 с,
 * среднее по всем замерам: постоянный свет комнаты в него уходит). Все 5 замеров
 * паузы — источник похожего цвета (доли R/G/B отличаются меньше TOL) — цвет принят:
 * кристалл раз в 100 мс сдвигается на 5% к нему (переход 2 с), пульс не прерывается.
 *
 * Фильтр 1: принятый цвет отличается от текущего (|ΔR|+|ΔG|+|ΔB|) меньше DIFF —
 * не перекрашиваемся (иначе кристалл бесконечно «доползает» до своего же цвета).
 * Фильтр 2: цвет уходит базе (CrystalBase, лента 5 × 1 м) только по событию на
 * пине кристалла GATE_PIN — событие ещё не придумано, gateEvent() пока всегда true.
 *
 * Пока датчик не отвечает — лента НЕ горит (видно снаружи, что с датчиком беда).
 * Проверка проводов без разборки (diag в хаб, раз в 30 с, пока датчика нет):
 * какие пины подтянуты к 3,3 В, какие прижаты к земле + поиск 0x39 на всех парах свободных пинов;
 * нашёлся на других пинах — работаем на них и запоминаем.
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
 *           MIN c (абсолютный порог, 100), PERIOD мс (2000), FLOOR % (30),
 *           TOL доля (0.06), SAT степень насыщенности (2), DIFF (90), RAW 0|1
 *           STAND 0|1 (снят / на стенде), DIM % (дежурный белый, 2),
 *           EXP 1 — эксперимент: ровный свет, 4 раза/с пара замеров «горит/погашена»
 *           (строки EXP в порт), EXP 2 — то же при всегда погашенной ленте,
 *           EXP 3 — лента горит и не гаснет вовсе (только L), EXP 0 — игра;
 *           строки EXP идут и в порт, и в quest/chronomage/crystal/exp
 *   Те же команды — в мониторе порта (115200). N/BRI/COLOR/GAIN/TIME/BRIGHT/DIFF/MIN/PERIOD/FLOOR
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

#define I2C_SDA     4        // по умолчанию; если датчик найдётся на других пинах — запомним их
#define I2C_SCL     5
#define LED_PIN     3
#define MAX_LEDS    60

#define FRAME_MS    20       // кадр пульса
#define FADE_MS     100      // шаг перехода
#define FADE_STEPS  20       // по 5% — 20 шагов
#define NEED_SAME   5        // замеров за одну паузу — все должны быть похожи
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
static int   g_period = 2000;    // мс, цикл пульса; на дне — пауза с замерами
static int   g_floor  = 30;      // %, нижняя яркость пульса
static int   g_min    = 100;     // абсолютный порог C: ниже — никогда не источник
static bool  g_stand  = false;   // кристалл на стенде (пин — потом; пока команда STAND)
static int   g_dim    = 2;       // %, дежурный белый, когда снят со стенда
static int   g_exp    = 0;       // эксперимент: 0 — игра, 1 — пары «горит/погашена», 2 — лента всегда погашена, 3 — горит, не гаснет никогда

// ---- цвет кристалла ----
static uint8_t  cur[3] = {255, 160, 0};          // что горит сейчас (жёлтый)
static uint8_t  from[3], target[3];
static int      fadeStep = FADE_STEPS;           // == FADE_STEPS — перехода нет
static uint32_t lastFade = 0;

// ---- замеры ----
static bool     g_apdsOk = false;
static int      g_sda = I2C_SDA, g_scl = I2C_SCL;
static String   g_diag = "проверка...";                 // что нашла проверка проводов
static uint8_t  g_apdsId = 0;
static uint16_t r_, g_, b_, c_;
static float    bg = 0;                          // фон по C
static int      same = 0;                        // сколько замеров последней паузы — похожий источник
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
// Пульс: дно (g_floor %) в начале каждого цикла g_period, вершина (100%) посередине
static float pulseLevel() {
  if (g_exp) return 1.0f;                                     // в эксперименте — ровный свет
  float ph = (millis() % (uint32_t)g_period) / (float)g_period;
  return (g_floor + (100 - g_floor) * (0.5f - 0.5f * cosf(2 * PI * ph))) / 100.0f;
}

static void showCur() {
  if (!g_apdsOk || g_exp == 2) { strip.clear(); strip.show(); return; }
  if (!g_stand) {                                             // снят со стенда — тусклый дежурный белый
    uint8_t w = 255 * g_dim / 100;
    for (int i = 0; i < MAX_LEDS; i++) strip.setPixelColor(i, i < g_n ? strip.Color(w, w, w) : 0);
    strip.show();
    return;
  }
  float k = g_bri / 255.0f * pulseLevel();
  uint32_t col = strip.Color(cur[0] * k, cur[1] * k, cur[2] * k);
  for (int i = 0; i < MAX_LEDS; i++) strip.setPixelColor(i, i < g_n ? col : 0);
  strip.show();
}

// Один замер (лента уже погашена): цикл накопления → C, R, G, B
static bool sampleOne(uint16_t out[4]) {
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
  if (!ok) return false;
  for (int i = 0; i < 4; i++) out[i] = d[2 * i] | d[2 * i + 1] << 8;
  return true;
}

// Пауза на дне пульса: лента гаснет полностью, NEED_SAME замеров подряд (~50 мс), лента горит снова
static uint16_t smp[NEED_SAME][4];                            // C, R, G, B
static bool measureBurst() {
  strip.clear(); strip.show();
  if (g_pre) delayMicroseconds(g_pre);
  bool ok = true;
  for (int i = 0; i < NEED_SAME && ok; i++) ok = sampleOne(smp[i]);
  showCur();
  return ok;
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

static void onBurst() {
  c_ = smp[NEED_SAME - 1][0]; r_ = smp[NEED_SAME - 1][1];
  g_ = smp[NEED_SAME - 1][2]; b_ = smp[NEED_SAME - 1][3];
  float thr = max((float)g_min, bg * g_bright);
  float mean = 0, avg[3] = {0, 0, 0}, ref[3] = {0, 0, 0};
  same = 0;
  for (int i = 0; i < NEED_SAME; i++) {
    uint16_t c = smp[i][0];
    float sum = (float)smp[i][1] + smp[i][2] + smp[i][3];
    mean += c / (float)NEED_SAME;
    if (c < thr || sum <= 0) continue;                        // не источник
    float f[3] = {smp[i][1] / sum, smp[i][2] / sum, smp[i][3] / sum};
    if (same == 0) memcpy(ref, f, sizeof(ref));
    bool like = true;
    for (int j = 0; j < 3; j++) like &= fabsf(f[j] - ref[j]) < g_tol;
    if (!like) continue;
    same++;
    for (int j = 0; j < 3; j++) avg[j] += f[j];
  }
  // фон — медленно (~10 с = 5 пауз) по всем замерам: постоянный свет комнаты им становится,
  // а фонарь, поднесённый на 1–2 с, остаётся ярче фона. Сравнение — с фоном ДО этой паузы.
  bg = bg <= 0 ? mean : bg * 0.8f + mean * 0.2f;
  if (same == 0) { g_name = "-"; return; }
  for (int j = 0; j < 3; j++) avg[j] /= same;
  g_name = nameOf(avg);
  if (same < NEED_SAME) return;                               // не все 5 похожи — не принимаем
  uint8_t to[3]; toLed(avg, to);
  const uint8_t* dest = fadeStep < FADE_STEPS ? target : cur; // куда кристалл уже идёт
  int d = colorDiff(to, dest);
  if (d < g_diff) {                                           // фильтр 1: тот же цвет — не перекрашиваемся
    if (g_raw) Serial.printf("[CRYSTAL] %s %u,%u,%u — почти как сейчас (Δ%d < %d), пропуск\n",
                             g_name, to[0], to[1], to[2], d, g_diff);
  } else {
    Serial.printf("[CRYSTAL] принят %s → %u,%u,%u (Δ%d)\n", g_name, to[0], to[1], to[2], d);
    startFade(to);
  }
}

// Эксперимент: 4 раза в секунду строка «EXP L c,r,g,b D c,r,g,b» —
// L — замер при горящей ленте (свой свет + внешний), D — при погашенной (только внешний)
static void expTick() {
  static uint32_t last = 0;
  if (millis() - last < 250) return;
  last = millis();
  uint16_t L[4] = {0, 0, 0, 0}, D[4];
  if (g_exp == 3) {                                           // без гашения: только L, D = 0
    if (!sampleOne(L)) return;
    D[0] = D[1] = D[2] = D[3] = 0;
  } else {
    if (g_exp == 1) { showCur(); delay(2); if (!sampleOne(L)) return; }
    strip.clear(); strip.show();
    bool ok = sampleOne(D);
    showCur();
    if (!ok) return;
  }
  char line[80];
  snprintf(line, sizeof(line), "EXP %lu L %u,%u,%u,%u D %u,%u,%u,%u", (unsigned long)millis(),
           L[0], L[1], L[2], L[3], D[0], D[1], D[2], D[3]);
  Serial.println(line);
  mqtt.publish(TOPIC_BASE "exp", line);                       // то же по сети — эксперимент без USB
  // живой показ в хабе: что видит датчик (при горящей ленте; в EXP 2 — при погашенной)
  const uint16_t* m = g_exp == 2 ? D : L;
  float sum = (float)m[1] + m[2] + m[3];
  if (sum > 0) {
    float f[3] = {m[1] / sum, m[2] / sum, m[3] / sum};
    char info[64];
    snprintf(info, sizeof(info), "LIVE c%u R%.0f G%.0f B%.0f %s", m[0], f[0] * 100, f[1] * 100, f[2] * 100, nameOf(f));
    mqtt.publish(TOPIC_BASE "info", info);
  }
}

// ---------- проверка проводов датчика (корпус не разобрать — всё видно из хаба) ----------
// 1) какие пины подтянуты к 3,3 В снаружи: у GY-9960 на SDA/SCL свои подтяжки, значит,
//    подтянутые пины = туда пришли SDA/SCL и на модуль есть питание; ни одного — нет питания/земли.
// 2) ищем 0x39 на всех парах свободных пинов: вдруг SDA/SCL перепутаны или не на тех ножках.
static const int DIAG_PINS[] = {0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 20, 21};  // всё, кроме GPIO3 (лента) и 18/19 (USB)
static void i2cDiag() {
  const int N = sizeof(DIAG_PINS) / sizeof(DIAG_PINS[0]);
  Wire.end();
  String up, low;
  for (int i = 0; i < N; i++) {
    pinMode(DIAG_PINS[i], INPUT_PULLDOWN);
    delay(2);
    if (digitalRead(DIAG_PINS[i])) up += " G" + String(DIAG_PINS[i]);  // тянем вниз, а там 1 — снаружи подтяжка
    pinMode(DIAG_PINS[i], INPUT_PULLUP);
    delay(2);
    if (!digitalRead(DIAG_PINS[i])) low += " G" + String(DIAG_PINS[i]); // тянем вверх, а там 0 — прижат к земле
    pinMode(DIAG_PINS[i], INPUT);
  }
  int fs = -1, fc = -1;
  for (int i = 0; i < N && fs < 0; i++)
    for (int j = 0; j < N && fs < 0; j++) {
      if (i == j) continue;
      Wire.begin(DIAG_PINS[i], DIAG_PINS[j], 100000);
      Wire.beginTransmission(APDS_ADDR);
      if (Wire.endTransmission() == 0) { fs = DIAG_PINS[i]; fc = DIAG_PINS[j]; }
      Wire.end();
    }
  if (fs >= 0) {
    g_diag = "APDS на SDA" + String(fs) + " SCL" + String(fc);
    if (fs != g_sda || fc != g_scl) {
      g_sda = fs; g_scl = fc;
      prefs.putInt("sda", g_sda); prefs.putInt("scl", g_scl);
      g_diag += " (не те пины — перешёл на них)";
    }
  } else {
    g_diag = "NO APDS. up:" + (up.length() ? up : String(" нет")) + " | к земле:" + (low.length() ? low : String(" нет"));
  }
  Serial.printf("[diag] %s\n", g_diag.c_str());
  mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true);
  Wire.begin(g_sda, g_scl);
}

static String infoLine() {
  if (!g_apdsOk) return g_diag.substring(0, 60);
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
  else if (k == "STAND"  && v >= 0) { g_stand = v > 0; showCur(); }
  else if (k == "DIM"    && v >= 0) { g_dim = constrain((int)v, 0, 100); prefs.putInt("dim", g_dim); showCur(); }
  else if (k == "EXP"    && v >= 0) { g_exp = constrain((int)v, 0, 3); showCur(); }
  else if (k == "MIN"    && v >= 0) { g_min = v; prefs.putInt("min", g_min); }
  else if (k == "PERIOD" && v >= 300) { g_period = v; prefs.putInt("period", g_period); }
  else if (k == "FLOOR"  && v >= 0) { g_floor = constrain((int)v, 0, 100); prefs.putInt("floor", g_floor); }
  else if (k == "DIFF"   && v >= 0) { g_diff = v; prefs.putInt("diff", g_diff); }
  else if (k == "SAT"    && v > 0)  g_sat = v;
  else if (k == "RAW")              g_raw = v > 0;
  else { Serial.println(F("? COLOR r g b, BRI, N, GAIN 1|4|16|64, TIME мс, BRIGHT k, MIN c, PERIOD мс, FLOOR %, TOL, SAT, DIFF, RAW 0|1, EXP 0|1|2|3")); return; }
  char b[64];
  snprintf(b, sizeof(b), "n%d bri%d g%d t%.1f br%.1f min%d per%d fl%d d%d", g_n, g_bri, g_gain, g_timeMs, g_bright, g_min, g_period, g_floor, g_diff);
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
  g_min    = prefs.getInt("min", g_min);
  g_period = prefs.getInt("period", g_period);
  g_floor  = prefs.getInt("floor", g_floor);
  g_dim    = prefs.getInt("dim", g_dim);
  prefs.getBytes("cur", cur, 3);

  strip.begin();
  showCur();

  g_sda = prefs.getInt("sda", g_sda);
  g_scl = prefs.getInt("scl", g_scl);
  Wire.begin(g_sda, g_scl);
  g_apdsOk = apdsInit();
  if (!g_apdsOk) { i2cDiag(); g_apdsOk = apdsInit(); }
  else g_diag = "APDS на SDA" + String(g_sda) + " SCL" + String(g_scl) + ", ID 0x" + String(g_apdsId, HEX);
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
    mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true);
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

  // каждый новый цикл пульса — его дно: пауза с замерами
  static uint32_t lastCycle = 0, lastRetry = 0, lastFrame = 0;
  uint32_t cycle = millis() / (uint32_t)g_period;
  if (!g_apdsOk) {
    static uint32_t lastDiag = 0;
    if (millis() - lastRetry >= 3000) {
      lastRetry = millis();
      if (millis() - lastDiag >= 30000) { lastDiag = millis(); i2cDiag(); }   // полная проверка — раз в 30 с
      if ((g_apdsOk = apdsInit())) {
        g_diag = "APDS на SDA" + String(g_sda) + " SCL" + String(g_scl) + ", ID 0x" + String(g_apdsId, HEX);
        Serial.printf("[APDS] появился: %s\n", g_diag.c_str());
        mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true);
      }
    }
  } else if (g_exp) {
    expTick();
  } else if (cycle != lastCycle) {
    lastCycle = cycle;
    if (measureBurst()) {
      onBurst();
      if (g_raw) {
        Serial.printf("[burst] bg%.0f thr%.0f:", bg, max((float)g_min, bg * g_bright));
        for (int i = 0; i < NEED_SAME; i++) Serial.printf(" c%u(%u/%u/%u)", smp[i][0], smp[i][1], smp[i][2], smp[i][3]);
        Serial.printf(" → %s %d/%d\n", g_name, same, NEED_SAME);
      }
    } else {
      g_apdsOk = false;
      Serial.println(F("[APDS] пропал с шины"));
    }
  }
  if (millis() - lastFrame >= FRAME_MS) { lastFrame = millis(); showCur(); }
  fadeTick();
  if (g_pubPending && gateEvent()) publishColor();

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= 1000) {
    lastPub = millis();
    mqtt.publish(TOPIC_BASE "state", (cur[0] | cur[1] | cur[2]) ? "ON" : "OFF");
    if (!g_exp) mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(5);
}

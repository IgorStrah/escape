/*
 * СЕМЯ — хрономаг (бывший «кристалл»). ESP32-C3 SuperMini / PlatformIO (framework = arduino)
 * Датчик цвета APDS-9960 (клон GY-9960, ID 0x9E) + адресная лента MW1838EA внутри.
 *
 * ПРИ ВКЛЮЧЕНИИ — самопроверка: 1) Wi-Fi  2) хаб (MQTT)  3) датчик цвета.
 *   Что-то не прошло — 3 раза мигает красным и уходит в глубокий сон на 30 с,
 *   просыпается и проверяет снова (по кругу). Что именно не прошло — в порт и,
 *   если хаб есть, в quest/chronomage/seed/diag.
 *   Всё прошло — 15 с горит белым и плавно гаснет. Дальше темно и ждёт команду
 *   с хаба STANDBY.
 * STANDBY — тусклый дежурный белый (DIM %, 2) и ловит цвет. Лента не гаснет: свой
 *   свет в датчик почти не попадает (замер: ~4 из ~290 единиц).
 *   Замер «источник», если C ≥ MIN и C ≥ фон × BRIGHT (фон — медленное, ~10 с, среднее
 *   по всем замерам: постоянный свет комнаты в него уходит). 5 замеров подряд — похожий
 *   источник (доли R/G/B отличаются меньше TOL) — цвет принят.
 *   Фильтр 1: цвет отличается от текущего меньше DIFF (|ΔR|+|ΔG|+|ΔB|) — не перекрашиваемся.
 *   Принятый цвет — семя раз в 100 мс сдвигается к нему на 5% (переход 2 с).
 *   Фильтр 2: цвет уходит платформе (quest/chronomage/seed/color, retained) только когда
 *   семя на зарядке (quest/chronomage/crbase/seed ON) — один раз при постановке.
 * Старт: пока ищет сеть — дежурный тусклый белый (DIM %); хаб есть — белый 15 с, потом запомненный цвет
 *   (если семя само перезагрузилось) или дежурный белый. Квест включили (quest/power/chronomant/state
 *   OFF → ON) или кнопка «Сброс цвета» (STANDBY) — цвет забыт, дежурный белый, ждём ноту.
 * НА ЗАРЯДКЕ: ноты не ловит; с цветом — мягко пульсирует 60..100 % волной по диодам и
 *   чуть переливается в соседние оттенки (белый — только пульс); без цвета — дежурный.
 *   STANDBY/OFF (сброс) — платформе 0,0,0 сразу.
 *
 * РЕЖИМ VOICE (по умолчанию) — цвет даёт «тон» (VoiceLight, quest/chronomage/voice/color):
 *   светильник засчитал ноту → семя гаснет на всё время ноты и меряет датчиком (каждые
 *   ~30 мс). Первые 300 мс пропускаем (лампа разгорается). Каждые 300 мс смотрим последние
 *   1,5 с: ≥ 70 % замеров ярче фона × BRIGHT и средний оттенок ближе всего к эталону
 *   ожидаемого цвета (и ближе REFTOL) — семя плавно становится этим цветом (чистый R/G/B/W)
 *   и отдаёт его платформе. Нет — меряем дальше, пока лампа горит. Лампа погасла без
 *   совпадения — возвращаем прежний свет (цвет или дежурный).
 *   Эталоны оттенков — CAL: семя само включает лампе RED/GREEN/BLUE/WHITE (FORCE), меряет
 *   каждый по 1,5 с и запоминает. Семя должно лежать под лампой. Без CAL — грубые эталоны.
 *   MODE FREE — старый режим: ловит любой цвет сам (выше).
 * В работе: датчик пропал или нет Wi-Fi/хаба дольше 60 с — так же 3 красных и сон 30 с.
 *
 * Подключение:
 *   GY-9960: VCC → 3V3 (только 3.3 В!), GND, SDA → GPIO4, SCL → GPIO5, INT/VL — нет
 *   лента MW1838EA (24 шт): DIN → GPIO3, 5 В, земля общая. ВНИМАНИЕ: на этой ленте DIN и
 *   DOUT подписаны наоборот.
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные.
 *
 * Хаб: quest/chronomage/seed/
 *   state — ON, когда семя светится;  color — "R,G,B" (retained) — для платформы
 *   info  — "STANDBY BLUE 0,40,255 c1200 bg300 3/5" или "LIVE c R% G% B% имя" (LIVE 1)
 *   diag  — итог самопроверки / проверки проводов (retained)
 *   batt  — "3.97V 78% FULL charging" раз в 10 с (retained); делитель 100k/100k B+ → GPIO0
 *   cmd   — STANDBY (дежурный свет + ловит цвет), OFF (темно, ждёт), COLOR r g b,
 *           DIM %, BRI 0..255, N диодов, GAIN 1|4|16|64, TIME мс, MIN c, BRIGHT k,
 *           TOL, SAT, DIFF, MODE VOICE|FREE, CAL, REFTOL, LIVE 0|1 (живые показания в info 4 раза/с), DIAG (проверка проводов),
 *           BATT (замер сейчас), BATK <В по мультиметру> (подгонка делителя)
 *   N/BRI/DIM/GAIN/TIME/MIN/BRIGHT/DIFF помнятся после перезагрузки.
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"
#include "esp_sleep.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Семя спит между проверками, millis() каждый раз с нуля — поэтому считаем неудачные
// пробуждения новой прошивки в RTC-памяти: 10 подряд (~5 мин) — откат на предыдущую.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
#define ROLLBACK_FAILS      10
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;
RTC_DATA_ATTR static int rtcPendingFails = 0;

#define OTA_HOSTNAME "chrono-seed"
#define TOPIC_BASE   "quest/chronomage/seed/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define I2C_SDA     4
#define I2C_SCL     5
#define LED_PIN     3
#define MAX_LEDS    60
#define GATE_PIN    6        // фильтр 2: событие на пине — ЗАРЕЗЕРВИРОВАН, пока не читается
#define BATT_PIN    0        // делитель B+ —100k— GPIO0 —100k— GND (напряжение банки / 2)
#define BATT_MS     10000    // как часто отдавать seed/batt
#define BATT_FULL_V 4.15f    // от этого — «FULL»

#define WIFI_WAIT_MS   15000
#define HUB_WAIT_MS    10000
#define SLEEP_S        30
#define HELLO_MS       15000 // белый после удачной проверки
#define HELLO_FADE_MS  3000
#define SAMPLE_MS      150   // замер
#define FADE_MS        100   // шаг перехода цвета
#define FADE_STEPS     20    // по 5%
#define NEED_SAME      5     // похожих источников подряд
#define LOST_MS        60000 // в работе: нет Wi-Fi/хаба столько — ошибка
#define VOICE_TOPIC    "quest/chronomage/voice/"
#define NOTE_SKIP_MS   300   // лампа разгорается — не меряем
#define NOTE_WIN_MS    1500  // окно решения
#define NOTE_EVAL_MS   300   // как часто решаем
#define NOTE_MAX_MS    20000 // страховка: дольше — бросаем
#define NOTE_RING      80

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

// ---- настройки ----
static int   g_n      = 24;
static int   g_bri    = 180;
static int   g_dim    = 2;       // %, дежурный белый
static int   g_gain   = 16;
static float g_timeMs = 25;      // 25 мс — усредняет мерцание ламп 100 Гц
static int   g_min    = 100;     // абсолютный порог C
static float g_bright = 2.0;     // источник ярче фона во столько раз
static float g_tol    = 0.06;
static float g_sat    = 2.0;
static int   g_diff   = 90;
static bool  g_live   = false;
static bool  g_voiceMode = true;
static float g_battK  = 2.0f;    // множитель делителя (подгоняется командой BATK по мультиметру)
static float g_battV  = 0;       // сглаженное напряжение банки, В
static char  g_battStr[24] = ""; // "3.79V 47%" — дописывается в конец info для хаба
static float g_refTol = 0.15;    // |Δr|+|Δg|+|Δb| долей до эталона
// эталоны оттенка лампы (доли R,G,B): RED, GREEN, BLUE, WHITE — уточняются CAL
static float g_ref[4][3] = {{0.60f, 0.20f, 0.20f}, {0.20f, 0.55f, 0.25f}, {0.15f, 0.30f, 0.55f}, {0.33f, 0.36f, 0.31f}};
static bool  g_calibrated = false;
static float g_cRef[4] = {0, 0, 0, 0};   // яркость C лампы каждого цвета при CAL (семя тёмное)
static float g_dark = 0;                 // C при CAL без лампы и без своего света
struct CalBlob { float ref[4][3]; float c[4]; float dark; };
static const char* NOTE_NAME[] = {"RED", "GREEN", "BLUE", "WHITE"};
static const uint8_t NOTE_LED[4][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 255}};

// ---- состояние ----
enum State { S_HELLO, S_WAIT, S_STANDBY };
static State    g_state = S_HELLO;
static uint32_t g_stateT0 = 0;
static bool     g_hasColor = false;                  // поймал цвет (иначе — дежурный белый)
static uint8_t  cur[3], from[3], target[3];
static int      fadeStep = FADE_STEPS;
static uint32_t lastFade = 0;
static bool     g_pubPending = false;
static bool     g_onCharger = false;                 // платформа: quest/chronomage/crbase/seed ON
static String   g_voiceNow = "";                     // последнее, что сказал светильник
#define PULSE_S     3.0f                             // период пульса на зарядке
#define PULSE_LO    0.6f                             // 60..100 % яркости
#define SHIMMER     0.10f                            // перелив в соседние каналы ±10 %

// ---- датчик ----
static bool     g_apdsOk = false;
static uint8_t  g_apdsId = 0;
static uint16_t c_, r_, g_, b_;
static float    bg = 0;
static int      same = 0;
static float    acc[3], ref[3];
static const char* g_name = "-";
static String   g_diag = "-";
static String   pendingCmd;
static bool     g_fresh = false;                     // последний apdsSample дал новый замер

// ---- нота ----
static int      g_note = -1;                         // ожидаемый цвет 0..3, -1 — ноты нет
static uint32_t g_noteT0 = 0, g_noteEval = 0;
static uint32_t nT[NOTE_RING];
static float    nF[NOTE_RING][3];
static bool     nBright[NOTE_RING];
static int      nI = 0, nN = 0;
static String   g_noteInfo = "";
static String   pendingVoice;
static bool     g_voicePending = false;
static bool     g_calRunning = false;

// ---------- лента ----------
static void fillRGB(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < MAX_LEDS; i++) strip.setPixelColor(i, i < g_n ? strip.Color(r, g, b) : 0);
  strip.show();
}

static void showState() {
  if (g_state == S_WAIT || g_note >= 0 || g_calRunning) { fillRGB(0, 0, 0); return; }  // нота — темно, меряем
  if (g_state == S_HELLO) {                                   // 15 с белый, потом плавно в ноль
    uint32_t t = millis() - g_stateT0;
    float k = t < HELLO_MS ? 1.0f : max(0.0f, 1.0f - (t - HELLO_MS) / (float)HELLO_FADE_MS);
    uint8_t w = g_bri * k;
    fillRGB(w, w, w);
    return;
  }
  if (!g_hasColor) { uint8_t w = 255 * g_dim / 100; fillRGB(w, w, w); return; }
  float k = g_bri / 255.0f;
  if (!g_onCharger || fadeStep < FADE_STEPS) { fillRGB(cur[0] * k, cur[1] * k, cur[2] * k); return; }
  // на зарядке: мягкий пульс волной по диодам + лёгкий перелив в соседние каналы
  float t = millis() / 1000.0f;
  bool white = min(cur[0], min(cur[1], cur[2])) > 128;
  for (int i = 0; i < MAX_LEDS; i++) {
    if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
    float ph = 2 * PI * i / max(g_n, 1);
    float lvl = PULSE_LO + (1 - PULSE_LO) * (0.5f + 0.5f * sinf(2 * PI * t / PULSE_S + ph));
    float c[3] = {(float)cur[0], (float)cur[1], (float)cur[2]};
    if (!white) {
      float sh = SHIMMER * 255 * sinf(2 * PI * t / (PULSE_S * 1.7f) + 2 * ph);
      int mc = c[0] >= c[1] && c[0] >= c[2] ? 0 : c[1] >= c[2] ? 1 : 2;
      c[(mc + (sh > 0 ? 1 : 2)) % 3] += fabsf(sh);           // чуть уходит то в одну, то в другую сторону
    }
    strip.setPixelColor(i, strip.Color(min(255.0f, c[0]) * lvl * k, min(255.0f, c[1]) * lvl * k, min(255.0f, c[2]) * lvl * k));
  }
  strip.show();
}

static void blinkRed3() {
  for (int i = 0; i < 3; i++) {
    fillRGB(180, 0, 0); delay(300);
    fillRGB(0, 0, 0);   delay(300);
  }
}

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
  applySensor();
  apdsWrite(0x80, 0x03);                                      // PON | AEN — мерит непрерывно
  return true;
}
// Последний готовый замер; false — датчик не ответил
static bool apdsSample() {
  uint8_t st, d[8];
  if (!apdsRead(0x93, &st, 1)) return false;
  g_fresh = st & 0x01;
  if (!g_fresh) return true;                                  // новый ещё не готов — оставляем старый
  if (!apdsRead(0x94, d, 8)) return false;
  c_ = d[0] | d[1] << 8; r_ = d[2] | d[3] << 8;
  g_ = d[4] | d[5] << 8; b_ = d[6] | d[7] << 8;
  return true;
}

// Проверка проводов: какие пины подтянуты к 3,3 В снаружи (подтяжки модуля на SDA/SCL),
// какие прижаты к земле; датчик ищем на всех парах пинов
static const int DIAG_PINS[] = {1, 2, 4, 5, 6, 7, 10};    // GPIO3 — лента, GPIO0 — батарея, 8/9 — загрузочные, 20/21 — антенна
static String wireDiag() {
  const int N = sizeof(DIAG_PINS) / sizeof(DIAG_PINS[0]);
  Wire.end();
  String up, low;
  for (int i = 0; i < N; i++) {
    pinMode(DIAG_PINS[i], INPUT_PULLDOWN); delay(2);
    if (digitalRead(DIAG_PINS[i])) up += " G" + String(DIAG_PINS[i]);
    pinMode(DIAG_PINS[i], INPUT_PULLUP); delay(2);
    if (!digitalRead(DIAG_PINS[i])) low += " G" + String(DIAG_PINS[i]);
    pinMode(DIAG_PINS[i], INPUT);
  }
  String found;
  for (int i = 0; i < N && !found.length(); i++)
    for (int j = 0; j < N && !found.length(); j++) {
      if (i == j) continue;
      Wire.begin(DIAG_PINS[i], DIAG_PINS[j], 100000);
      Wire.beginTransmission(APDS_ADDR);
      if (Wire.endTransmission() == 0) found = " APDS на SDA" + String(DIAG_PINS[i]) + " SCL" + String(DIAG_PINS[j]) + "!";
      Wire.end();
    }
  Wire.begin(I2C_SDA, I2C_SCL);
  return "up:" + (up.length() ? up : String(" нет")) + " | к земле:" + (low.length() ? low : String(" нет")) + found;
}

// ---------- сеть ----------
static void wifiBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

// Ошибка: 3 красных, гасим всё и спим 30 с. Новая OTA-прошивка, которая не может
// пройти проверку 10 пробуждений подряд, — откатывается.
static void failAndSleep(const String& why) {
  g_diag = "FAIL: " + why;
  Serial.printf("[SEED] %s — 3 красных и сон %d с\n", g_diag.c_str(), SLEEP_S);
  if (mqtt.connected()) { mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true); mqtt.loop(); delay(100); }
  blinkRed3();
  fillRGB(0, 0, 0);
  if (g_ota_pending && ++rtcPendingFails >= ROLLBACK_FAILS) {
    Serial.println(F("[OTA] новая прошивка 10 раз не прошла проверку — ОТКАТ"));
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
  Serial.flush();
  esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_S * 1000000ULL);
  esp_deep_sleep_start();
}

static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected() && g_apdsOk) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false; rtcPendingFails = 0;
    Serial.println("[OTA] сеть, хаб и датчик есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] 5 мин без сети/хаба — ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

// hue — цвет, который семя держит сейчас (для подсказок базы), retained; phase — принимает ли свет
// Цвет, который семя держит, помнится в NVS ("held"): после перезагрузки — приветствие как
// обычно, потом семя возвращается в этот цвет. Сбросить — только с хаба (STANDBY / OFF).
static bool    g_restore = false;
static uint8_t g_held[3];
static void saveHeld(const uint8_t* c) {
  uint8_t z[3] = {0, 0, 0};
  prefs.putBytes("held", c ? c : z, 3);
}
static void publishHue(const uint8_t* c) {
  saveHeld(c);
  char b[16];
  if (c) snprintf(b, sizeof(b), "%u,%u,%u", c[0], c[1], c[2]); else snprintf(b, sizeof(b), "0,0,0");
  mqtt.publish(TOPIC_BASE "hue", b, 0, true);
}
static void publishPhase(const char* p) { mqtt.publish(TOPIC_BASE "phase", p, 0, true); }

static void publishColor() {
  char b[16];
  if (g_hasColor) snprintf(b, sizeof(b), "%u,%u,%u", cur[0], cur[1], cur[2]);
  else            snprintf(b, sizeof(b), "0,0,0");
  mqtt.publish(TOPIC_BASE "color", b, 0, true);
  g_pubPending = false;
  Serial.printf("[SEED] платформе ушёл цвет %s\n", b);
}

// Фильтр 2: цвет уходит на «весь свет» только когда семя стоит на зарядке (платформа
// видит ток заряда) — один раз при постановке. Без цвета — ничего не шлём.
static bool gateEvent() { return g_onCharger && g_hasColor && fadeStep >= FADE_STEPS; }

static void onCharger(bool on) {
  if (on == g_onCharger) return;
  g_onCharger = on;
  Serial.printf("[SEED] %s\n", on ? "на зарядке — пульс, цвет на весь свет" : "сняли с зарядки");
  if (on && g_note >= 0) { g_note = -1; publishPhase("IDLE"); }   // на зарядке ноты не ловим
  if (on && g_hasColor) g_pubPending = true;
  showState();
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

static void toLed(const float f[3], uint8_t out[3]) {      // доли → цвет ленты, слабые каналы прижаты
  float mx = max(f[0], max(f[1], f[2]));
  for (int i = 0; i < 3; i++) out[i] = mx > 0 ? (uint8_t)lroundf(255 * powf(f[i] / mx, g_sat)) : 0;
}

static int colorDiff(const uint8_t a[3], const uint8_t b[3]) {
  return abs(a[0] - b[0]) + abs(a[1] - b[1]) + abs(a[2] - b[2]);
}

static void startFade(const uint8_t to[3]) {
  if (!g_hasColor) {                                          // с дежурного белого — от него
    uint8_t w = 255 * g_dim / 100 * 255 / max(g_bri, 1);
    cur[0] = cur[1] = cur[2] = min(255, (int)w);
    g_hasColor = true;
  }
  memcpy(from, cur, 3); memcpy(target, to, 3);
  fadeStep = 0; lastFade = millis();
}

static void fadeTick() {
  if (fadeStep >= FADE_STEPS || millis() - lastFade < FADE_MS) return;
  lastFade = millis();
  fadeStep++;
  for (int i = 0; i < 3; i++) cur[i] = from[i] + (target[i] - from[i]) * fadeStep / FADE_STEPS;
  showState();
  if (fadeStep == FADE_STEPS) {
    Serial.printf("[SEED] стал %u,%u,%u\n", cur[0], cur[1], cur[2]);
    g_pubPending = true;                                      // платформе — по gateEvent()
  }
}

static void onSample() {
  float sum = (float)r_ + g_ + b_;
  bool src = sum > 0 && c_ >= g_min && c_ >= bg * g_bright;  // сравнение — с фоном ДО этого замера
  bg = bg <= 0 ? c_ : bg * 0.985f + c_ * 0.015f;             // ~10 с при замере раз в 150 мс
  if (!src) { same = 0; return; }
  float f[3] = {r_ / sum, g_ / sum, b_ / sum};
  g_name = nameOf(f);
  bool like = same > 0;
  for (int i = 0; i < 3 && like; i++) like = fabsf(f[i] - ref[i]) < g_tol;
  if (!like) { same = 0; memcpy(ref, f, sizeof(ref)); acc[0] = acc[1] = acc[2] = 0; }
  for (int i = 0; i < 3; i++) acc[i] += f[i];
  if (++same < NEED_SAME) return;
  float avg[3] = {acc[0] / same, acc[1] / same, acc[2] / same};
  same = 0;
  uint8_t to[3]; toLed(avg, to);
  if (g_hasColor) {
    const uint8_t* dest = fadeStep < FADE_STEPS ? target : cur;
    int d = colorDiff(to, dest);
    if (d < g_diff) return;                                   // фильтр 1: тот же цвет
  }
  Serial.printf("[SEED] принят %s → %u,%u,%u\n", nameOf(avg), to[0], to[1], to[2]);
  startFade(to);
  saveHeld(to);                                               // помнить и после перезагрузки
}

// ---------- нота от светильника ----------
static int noteIndex(const String& c) {
  for (int i = 0; i < 4; i++) if (c == NOTE_NAME[i]) return i;
  return -1;
}

static void noteStart(int idx) {
  g_note = idx; g_noteT0 = g_noteEval = millis(); nN = 0; nI = 0;
  g_noteInfo = String("NOTE ") + NOTE_NAME[idx] + " меряю";
  Serial.printf("[SEED] нота %s — гасну и меряю\n", NOTE_NAME[idx]);
  publishPhase((String("NOTE ") + NOTE_NAME[idx]).c_str());
  showState();
}

static void noteEnd(bool ok) {
  int idx = g_note;
  g_note = -1;
  if (ok) {
    cur[0] = cur[1] = cur[2] = 0; g_hasColor = true;          // из темноты — в цвет ноты
    startFade(NOTE_LED[idx]);
    publishHue(NOTE_LED[idx]);
    Serial.printf("[SEED] нота %s подтверждена датчиком → стал %s\n", NOTE_NAME[idx], NOTE_NAME[idx]);
  } else {
    Serial.printf("[SEED] нота %s не подтвердилась — прежний свет\n", idx >= 0 ? NOTE_NAME[idx] : "-");
  }
  publishPhase("IDLE");
  showState();
}

static int noteNearest(const float f[3], float* dist) {
  int best = 0; float bd = 1e9;
  for (int i = 0; i < 4; i++) {
    float d = fabsf(f[0] - g_ref[i][0]) + fabsf(f[1] - g_ref[i][1]) + fabsf(f[2] - g_ref[i][2]);
    if (d < bd) { bd = d; best = i; }
  }
  *dist = bd;
  return best;
}

// средние доли ярких замеров и % ярких за последние NOTE_WIN_MS
static bool noteWindow(float avg[3], int* pct) {
  uint32_t now = millis();
  int total = 0, br = 0; avg[0] = avg[1] = avg[2] = 0;
  for (int j = 0; j < nN; j++) {
    if (now - nT[j] > NOTE_WIN_MS) continue;
    total++;
    if (!nBright[j]) continue;
    br++;
    for (int i = 0; i < 3; i++) avg[i] += nF[j][i];
  }
  *pct = total ? br * 100 / total : 0;
  if (br) for (int i = 0; i < 3; i++) avg[i] /= br;
  return total >= 10;
}

static void noteSample() {                                    // на каждый новый замер
  if (millis() - g_noteT0 < NOTE_SKIP_MS) return;
  float sum = (float)r_ + g_ + b_;
  nT[nI] = millis();
  // ярко = половина яркости лампы этого цвета из CAL (свой свет семени тут не мешает — оно тёмное);
  // без CAL — просто выше MIN × BRIGHT
  float need = g_calibrated ? max((float)g_min, 0.5f * g_cRef[g_note]) : g_min * g_bright;
  nBright[nI] = sum > 0 && c_ >= need;
  nF[nI][0] = sum > 0 ? r_ / sum : 0;
  nF[nI][1] = sum > 0 ? g_ / sum : 0;
  nF[nI][2] = sum > 0 ? b_ / sum : 0;
  nI = (nI + 1) % NOTE_RING;
  if (nN < NOTE_RING) nN++;
}

static void noteTick() {
  if (g_note < 0) return;
  uint32_t now = millis();
  if (now - g_noteT0 > NOTE_MAX_MS) { noteEnd(false); return; }
  if (now - g_noteT0 < NOTE_SKIP_MS + NOTE_WIN_MS || now - g_noteEval < NOTE_EVAL_MS) return;
  g_noteEval = now;
  float avg[3]; int pct;
  if (!noteWindow(avg, &pct)) return;
  float d; int near = noteNearest(avg, &d);
  char b[64];
  snprintf(b, sizeof(b), "NOTE %s ярк%d%% R%.0f G%.0f B%.0f ~%s d%.2f", NOTE_NAME[g_note], pct,
           avg[0] * 100, avg[1] * 100, avg[2] * 100, NOTE_NAME[near], d);
  g_noteInfo = b;
  Serial.printf("[SEED] %s\n", b);
  if (pct >= 70 && near == g_note && d < g_refTol) noteEnd(true);
}

static void onVoice(const String& c) {
  if (g_calRunning || !g_voiceMode || g_state != S_STANDBY || g_onCharger) return;
  int idx = noteIndex(c);
  if (idx >= 0 && idx != g_note) noteStart(idx);              // новая нота (или сменилась)
  else if (idx < 0 && g_note >= 0) noteEnd(false);            // лампа погасла, не подтвердили
}

// CAL: лампе по очереди RED/GREEN/BLUE/WHITE, на каждый — 1,5 с разгон + 1,5 с замер
static void waitLoop(uint32_t ms, float* acc, int* n) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    mqtt.loop(); ArduinoOTA.handle();
    if (!apdsSample()) return;
    if (acc && g_fresh) {
      float sum = (float)r_ + g_ + b_;
      if (sum > 0) { acc[0] += r_ / sum; acc[1] += g_ / sum; acc[2] += b_ / sum; acc[3] += c_; (*n)++; }
    }
    delay(10);
  }
}

// Не сохраняется, если лампа не видна (C не выше темноты × BRIGHT) или цвета неразличимы.
static void calibrate() {
  g_calRunning = true; g_note = -1; showState();
  mqtt.publish(VOICE_TOPIC "cmd", "FORCE OFF");
  waitLoop(800, nullptr, nullptr);
  float acc[4] = {0, 0, 0, 0}; int n = 0;
  waitLoop(1000, acc, &n);
  float dark = n ? acc[3] / n : 0;
  String res = "CAL dark" + String(dark, 0);
  bool ok = n >= 5;
  float ref[4][3], cr[4];
  for (int i = 0; i < 4; i++) {
    mqtt.publish(VOICE_TOPIC "cmd", (String("FORCE ") + NOTE_NAME[i]).c_str());
    for (uint32_t t0 = millis(); g_voiceNow != NOTE_NAME[i] && millis() - t0 < 5000;) waitLoop(20, nullptr, nullptr);
    waitLoop(800, nullptr, nullptr);                          // лампа подтвердила цвет — даём разгореться
    float a[4] = {0, 0, 0, 0}; int m = 0;
    waitLoop(1500, a, &m);
    if (m < 5) { ok = false; res += String(" ") + NOTE_NAME[i][0] + ":нет замеров"; continue; }
    for (int k = 0; k < 3; k++) ref[i][k] = a[k] / m;
    cr[i] = a[3] / m;
    bool seen = cr[i] >= g_min && cr[i] >= dark * g_bright;
    if (!seen) ok = false;
    char b[48];
    snprintf(b, sizeof(b), " %c%.0f/%.0f/%.0f c%.0f%s", NOTE_NAME[i][0], ref[i][0] * 100, ref[i][1] * 100,
             ref[i][2] * 100, cr[i], seen ? "" : "(не видно)");
    res += b;
  }
  mqtt.publish(VOICE_TOPIC "cmd", "AUTO");
  float dmin = 9;                                             // насколько эталоны различимы
  for (int i = 0; i < 4; i++)
    for (int j = i + 1; j < 4; j++)
      dmin = min(dmin, fabsf(ref[i][0] - ref[j][0]) + fabsf(ref[i][1] - ref[j][1]) + fabsf(ref[i][2] - ref[j][2]));
  res += " разн" + String(dmin, 2);
  if (ok && dmin < 0.05f) ok = false;
  if (ok) {
    CalBlob cb;
    memcpy(cb.ref, ref, sizeof(ref)); memcpy(cb.c, cr, sizeof(cr)); cb.dark = dark;
    prefs.putBytes("cal2", &cb, sizeof(cb));
    memcpy(g_ref, ref, sizeof(ref)); memcpy(g_cRef, cr, sizeof(cr)); g_dark = dark;
    g_calibrated = true;
    res += " СОХРАНЕНО";
  } else {
    res += " НЕ сохранено (семя под лампой?)";
  }
  Serial.printf("[SEED] %s\n", res.c_str());
  mqtt.publish(TOPIC_BASE "cal", res.c_str(), 0, true);
  waitLoop(800, nullptr, nullptr);                            // дать лампе погаснуть
  g_calRunning = false;
  showState();
}

static String infoLine() {
  char b[64];
  if (g_live) {
    float sum = (float)r_ + g_ + b_;
    float f[3] = {sum ? r_ / sum : 0, sum ? g_ / sum : 0, sum ? b_ / sum : 0};
    snprintf(b, sizeof(b), "LIVE c%u R%.0f G%.0f B%.0f %s", c_, f[0] * 100, f[1] * 100, f[2] * 100, nameOf(f));
  } else if (g_note >= 0) {
    return g_noteInfo;
  } else {
    const char* st = g_state == S_HELLO ? "HELLO" : g_state == S_WAIT ? "WAIT" : "STANDBY";
    if (g_hasColor) snprintf(b, sizeof(b), "%s%s %u,%u,%u c%u", st, g_onCharger ? " ЗАРЯДКА" : "", cur[0], cur[1], cur[2], c_);
    else            snprintf(b, sizeof(b), "%s%s white%d%% c%u", st, g_onCharger ? " ЗАРЯДКА" : "", g_dim, c_);
  }
  return b;
}

// ---- Батарея: Li-ion 1S через делитель 1:2 на GPIO0 ----
static float battRead() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(BATT_PIN);
  float v = mv / 16.0f / 1000.0f * g_battK;
  g_battV = g_battV < 1 ? v : g_battV * 0.7f + v * 0.3f;     // сглаживание между замерами
  return g_battV;
}
static int battPct(float v) {                                 // напряжение покоя -> %, по таблице Li-ion
  static const float V[] = {3.30f, 3.40f, 3.55f, 3.65f, 3.70f, 3.75f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
  static const int   P[] = {0,     5,     10,    20,    30,    40,    50,    65,    80,    90,    100};
  if (v <= V[0]) return 0;
  for (int i = 1; i < 11; i++)
    if (v < V[i]) return P[i - 1] + (int)((v - V[i - 1]) / (V[i] - V[i - 1]) * (P[i] - P[i - 1]));
  return 100;
}
static void publishBatt() {
  float v = battRead();
  char b[40];
  if (v < 2.5f) snprintf(b, sizeof(b), "no battery (%.2fV)", v);      // делитель не подключён
  else snprintf(b, sizeof(b), "%.2fV %d%%%s%s", v, battPct(v),
                v >= BATT_FULL_V ? " FULL" : "", g_onCharger ? " charging" : "");
  mqtt.publish(TOPIC_BASE "batt", b, 0, true);
  if (v < 2.5f) snprintf(g_battStr, sizeof(g_battStr), "no batt");
  else snprintf(g_battStr, sizeof(g_battStr), "%.2fV %d%%", v, battPct(v));
}

static void handleCmd(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  float v = a.length() ? a.toFloat() : -1;
  if (k == "STANDBY") {                                       // дежурный свет, ловим цвет с нуля
    g_state = S_STANDBY; g_hasColor = false; fadeStep = FADE_STEPS; same = 0; g_restore = false;
    publishColor();                                           // сброс игры — платформе 0,0,0 сразу
    publishHue(nullptr); publishPhase("IDLE");
  }
  else if (k == "OFF") { g_state = S_WAIT; g_hasColor = false; fadeStep = FADE_STEPS; publishColor(); publishHue(nullptr); publishPhase("IDLE"); }
  else if (k == "COLOR") {
    int r, g, b;
    if (sscanf(a.c_str(), "%d %d %d", &r, &g, &b) != 3 && sscanf(a.c_str(), "%d,%d,%d", &r, &g, &b) != 3) return;
    g_state = S_STANDBY; g_hasColor = true; fadeStep = FADE_STEPS;
    cur[0] = constrain(r, 0, 255); cur[1] = constrain(g, 0, 255); cur[2] = constrain(b, 0, 255);
    publishColor();                                           // ручной цвет — платформе сразу
    publishHue(cur);
  }
  else if (k == "DIM"    && v >= 0) { g_dim = constrain((int)v, 0, 100); prefs.putInt("dim", g_dim); }
  else if (k == "BRI"    && v >= 0) { g_bri = constrain((int)v, 0, 255); prefs.putInt("bri", g_bri); }
  else if (k == "N"      && v > 0)  { g_n = constrain((int)v, 1, MAX_LEDS); prefs.putInt("n", g_n); }
  else if (k == "GAIN"   && v > 0)  { g_gain = v;   prefs.putInt("gain", g_gain); applySensor(); }
  else if (k == "TIME"   && v > 0)  { g_timeMs = v; prefs.putFloat("time", g_timeMs); applySensor(); }
  else if (k == "MIN"    && v >= 0) { g_min = v;    prefs.putInt("min", g_min); }
  else if (k == "BRIGHT" && v > 0)  { g_bright = v; prefs.putFloat("bright", g_bright); }
  else if (k == "DIFF"   && v >= 0) { g_diff = v;   prefs.putInt("diff", g_diff); }
  else if (k == "TOL"    && v > 0)  g_tol = v;
  else if (k == "SAT"    && v > 0)  g_sat = v;
  else if (k == "LIVE")             g_live = v > 0;
  else if (k == "BATK"   && v > 0)  {                         // BATK <вольт по мультиметру> — подогнать множитель
    float raw = battRead() / g_battK;
    if (raw > 0.5f) { g_battK = v / raw; g_battV = 0; prefs.putFloat("battk", g_battK); }
    publishBatt();
  }
  else if (k == "BATT")             publishBatt();
  else if (k == "MODE")   { g_voiceMode = a != "FREE"; prefs.putBool("voice", g_voiceMode); if (!g_voiceMode && g_note >= 0) noteEnd(false); }
  else if (k == "REFTOL" && v > 0)  { g_refTol = v; prefs.putFloat("reftol", g_refTol); }
  else if (k == "CAL")              calibrate();
  else if (k == "DIAG") {
    g_diag = wireDiag(); g_apdsOk = apdsInit();
    mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true);
    Serial.printf("[diag] %s\n", g_diag.c_str());
  }
  else { Serial.println(F("? STANDBY, OFF, COLOR r g b, DIM, BRI, N, GAIN, TIME, MIN, BRIGHT, DIFF, TOL, SAT, MODE VOICE|FREE, CAL, REFTOL, LIVE 0|1, DIAG")); return; }
  showState();
  char b[110];
  snprintf(b, sizeof(b), "n%d bri%d dim%d g%d t%.0f min%d br%.1f d%d %s reftol%.2f %s", g_n, g_bri, g_dim, g_gain,
           g_timeMs, g_min, g_bright, g_diff, g_voiceMode ? "VOICE" : "FREE", g_refTol, g_calibrated ? "cal" : "НЕ КАЛИБРОВАН");
  Serial.printf("ok %s: %s\n", k.c_str(), b);
}

// ---------- самопроверка ----------
void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  if (!g_ota_pending) rtcPendingFails = 0;
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n=== СЕМЯ (Seed) — проснулось: %s ===\n",
                esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER ? "после сна" : "включение");

  prefs.begin("seed", false);
  g_n      = prefs.getInt("n", g_n);
  g_bri    = prefs.getInt("bri", g_bri);
  g_dim    = prefs.getInt("dim", g_dim);
  g_gain   = prefs.getInt("gain", g_gain);
  g_timeMs = prefs.getFloat("time", g_timeMs);
  g_min    = prefs.getInt("min", g_min);
  g_bright = prefs.getFloat("bright", g_bright);
  g_diff   = prefs.getInt("diff", g_diff);
  g_voiceMode = prefs.getBool("voice", true);
  g_refTol = prefs.getFloat("reftol", g_refTol);
  g_battK  = prefs.getFloat("battk", g_battK);
  analogSetPinAttenuation(BATT_PIN, ADC_11db);
  // стартовый замер до Wi-Fi и ленты: 10 опросов, ни на что не нагружено — честное напряжение покоя
  for (int i = 0; i < 10; i++) { battRead(); delay(20); }
  Serial.printf("Батарея: %.2f В, %d%%\n", g_battV, battPct(g_battV));
  {
    CalBlob cb;                                               // старый ключ "ref" не читаем
    g_calibrated = prefs.getBytes("cal2", &cb, sizeof(cb)) == sizeof(cb);
    if (g_calibrated) { memcpy(g_ref, cb.ref, sizeof(g_ref)); memcpy(g_cRef, cb.c, sizeof(g_cRef)); g_dark = cb.dark; }
    prefs.remove("ref");
  }

  strip.begin();
  { uint8_t w = 255 * g_dim / 100; fillRGB(w, w, w); }        // пока ищем сеть — уже дежурный тусклый белый

  // 3) датчик — сразу, это быстро
  Wire.begin(I2C_SDA, I2C_SCL);
  g_apdsOk = apdsInit();
  if (g_apdsOk) Serial.printf("[check] датчик OK, ID 0x%02X\n", g_apdsId);

  // 1) Wi-Fi
  wifiBegin();
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_WAIT_MS) delay(100);
  bool wifiOk = WiFi.status() == WL_CONNECTED;
  Serial.printf("[check] Wi-Fi %s %s rssi %d\n", wifiOk ? "OK" : "НЕТ", WiFi.localIP().toString().c_str(), WiFi.RSSI());

  // 2) хаб
  bool hubOk = false;
  if (wifiOk) {
    mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
    mqtt.subscribe(VOICE_TOPIC "color", [](const char* t, const char* p) { pendingVoice = p; g_voiceNow = p; g_voicePending = true; });
    mqtt.subscribe("quest/chronomage/crbase/seed", [](const char* t, const char* p) { onCharger(String(p) == "ON"); });
    // квест включили (питание Хрономага OFF → ON) — новая игра: цвет забываем, дежурный белый
    mqtt.subscribe("quest/power/chronomant/state", [](const char* t, const char* p) {
      static int last = -1;                                   // -1 ещё не знаем, 0 OFF, 1 включён
      int now = String(p) == "OFF" ? 0 : 1;
      if (last == 0 && now == 1) { Serial.println(F("[SEED] квест включили — сброс цвета")); pendingCmd = "STANDBY"; }
      last = now;
    });
    mqtt.begin();
    t0 = millis();
    while (!mqtt.connected() && millis() - t0 < HUB_WAIT_MS) { mqtt.loop(); delay(20); }
    if (mqtt.connected()) publishBatt();                      // сразу при старте: живое или севшее
    hubOk = mqtt.connected();
    Serial.printf("[check] хаб %s\n", hubOk ? "OK" : "НЕТ");
  }

  if (!wifiOk || !hubOk || !g_apdsOk) {
    String why;
    if (!wifiOk)   why += "нет Wi-Fi ";
    if (!hubOk)    why += "нет хаба ";
    if (!g_apdsOk) why += "нет датчика (" + wireDiag() + ")";
    failAndSleep(why);                                        // не возвращается
  }

  static const char* RR[] = {"?", "питание", "внеш", "прог", "сбой", "wdt-int", "wdt-task", "wdt", "сон", "просадка", "sdio"};
  int rr = (int)esp_reset_reason();
  g_diag = "OK: Wi-Fi " + String(WiFi.RSSI()) + " dBm, хаб, датчик ID 0x" + String(g_apdsId, HEX) +
           ", старт: " + (rr >= 0 && rr <= 10 ? RR[rr] : "?");
  Serial.printf("[SEED] %s — белый 15 с\n", g_diag.c_str());
  mqtt.publish(TOPIC_BASE "diag", g_diag.c_str(), 0, true);
  g_restore = prefs.getBytes("held", g_held, 3) == 3 && g_held[0] + g_held[1] + g_held[2] > 0;
  if (g_restore) Serial.printf("[SEED] помню цвет %u,%u,%u — верну после приветствия\n", g_held[0], g_held[1], g_held[2]);
  else { mqtt.publish(TOPIC_BASE "color", "0,0,0", 0, true); publishHue(nullptr); }
  publishPhase("IDLE");
  mqtt.publish(TOPIC_BASE "buttons",
    "Reset color:" TOPIC_BASE "cmd:STANDBY|"
    "Off:"     TOPIC_BASE "cmd:OFF|"
    "Live:"    TOPIC_BASE "cmd:LIVE 1|"
    "Cal:"     TOPIC_BASE "cmd:CAL|"
    "Diag:"    TOPIC_BASE "cmd:DIAG", 0, true);

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { strip.clear(); strip.show(); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  g_state = S_HELLO; g_stateT0 = millis();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();

  // в работе: нет Wi-Fi/хаба дольше минуты — ошибка, сон, на пробуждении — полная проверка
  static uint32_t downSince = 0;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) downSince = 0;
  else if (!downSince) downSince = millis();
  else if (millis() - downSince > LOST_MS) failAndSleep("пропала сеть/хаб в работе");

  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
  if (g_voicePending) { g_voicePending = false; String c = pendingVoice; c.trim(); onVoice(c); }

  if (g_state == S_HELLO && millis() - g_stateT0 > HELLO_MS + HELLO_FADE_MS) {
    g_state = S_STANDBY;                                      // сразу дежурный тусклый свет — семя видно
    Serial.println(F("[SEED] приветствие окончено — дежурный свет"));
    if (g_restore) {                                          // перезагрузились с цветом — возвращаемся в него
      g_restore = false;
      cur[0] = cur[1] = cur[2] = 0; g_hasColor = true;
      startFade(g_held);
      publishHue(g_held);
      g_pubPending = true;                                    // «весь свет» получит, как обычно, на зарядке
      Serial.printf("[SEED] вернул цвет %u,%u,%u\n", g_held[0], g_held[1], g_held[2]);
    }
  }

  static uint32_t lastSample = 0, lastFrame = 0;
  if (millis() - lastSample >= (g_note >= 0 ? 10 : SAMPLE_MS)) {   // во время ноты — каждый замер
    lastSample = millis();
    if (!apdsSample()) failAndSleep("датчик пропал в работе (" + wireDiag() + ")");
    if (g_note >= 0) { if (g_fresh) noteSample(); }
    else if (g_state == S_STANDBY) {
      if (g_voiceMode) { if (g_fresh) bg = bg <= 0 ? c_ : bg * 0.985f + c_ * 0.015f; }  // только фон
      else onSample();
    }
  }
  noteTick();
  fadeTick();
  if (g_pubPending && gateEvent()) publishColor();
  if (millis() - lastFrame >= 20) { lastFrame = millis(); if (fadeStep >= FADE_STEPS) showState(); }

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= (g_live ? 250 : 1000)) {
    lastPub = millis();
    bool lit = g_state == S_HELLO || g_state == S_STANDBY;
    mqtt.publish(TOPIC_BASE "state", lit ? "ON" : "OFF");
    String inf = infoLine();
    if (g_battStr[0]) { inf += " | "; inf += g_battStr; }
    mqtt.publish(TOPIC_BASE "info", inf.c_str());
  }
  static uint32_t lastBatt = 0;
  if (!lastBatt || millis() - lastBatt >= BATT_MS) { lastBatt = millis(); publishBatt(); }
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(2);
}

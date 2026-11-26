/*
 * ГОЛОС → СВЕТ — хрономаг, «засветка семени». ESP32-C3 SuperMini / PlatformIO (arduino)
 *
 * Микрофон INMP441 (I2S) слушает голос. Игрок тянет одну ноту — по её высоте горит
 * один из 4 цветов RGBW-ленты; этим светом засвечивают семя (Seed ловит цвет датчиком).
 *
 * Высота тона — YIN (как в тюнерах), а не пик FFT: у голоса обертоны часто громче
 * основного тона, и пик FFT прыгает на октаву. У C3 нет FPU — разностная функция
 * считается в целых. 16 кГц с микрофона → 8 кГц, окно 512 (64 мс), 70..1000 Гц.
 *
 * Музыка на фоне: (1) порог громкости плавающий — max(GATE, фон × SNR), фон меряется
 * сам, пока ноты нет; (2) YIN-«чистота» q (0 — идеальный тон, 1 — шум): аккорд/музыка
 * дают q 0.2..0.5, тянутая гласная < 0.1 — берём только q < CLEAR; (3) HOLD — музыка
 * редко держит одну ноту 0,8 с. Главное — петь близко: 5 см от микрофона голос на
 * ~25–30 дБ громче колонки в паре метров.
 * Громкость: INMP441 сам режет только на 120 дБ SPL (без АРУ, 24 бита), отсчёт берём во
 * всю ширину (24 бита → 16 без запаса сверху срезано не будет). pk в info — пик в dBFS,
 * pk0 / CLIP — упёрлись в потолок. YIN от громкости не зависит, только от формы.
 *
 * Рассчитано на фальшивящих: нота засчитана, если за HOLD мс голос (громче порога) был
 * в одном диапазоне в MAJ % кадров — плавать внутри диапазона можно сколько угодно.
 * Цвет фиксируется в момент засчитывания и держится, пока поют (не скачет у границы).
 * Провалы голоса до 300 мс прощаются. Диапазоны голоса поделены на 4 примерно равные
 * части по слуху (лог. шкала 90..600 Гц), по частоте основного тона:
 *   < B1 Гц — 1-й,  B1..B2 — 2-й,  B2..B3 — 3-й,  ≥ B3 — 4-й   (180/235/400)
 *   цвета по карте COLORS снизу вверх, по умолчанию RGWB: красный — низ (мужской),
 *   зелёный — мужской верх / женский низ, белый — обычный женский, синий — высоко, сложнее всех.
 * Каждый диапазон — ~8 полутонов: промахнуться на пару нот не страшно.
 * Цвет загорается за 0,3 с и горит, пока нота тянется; голос пропал на RELEASE мс —
 * гаснет за FADE мс (200 + 300: случайный звук не висит).
 *
 * Подключение:
 *   INMP441: VDD → 3V3, GND, SCK → GPIO4, WS → GPIO5, SD → GPIO6, L/R → GND (левый канал)
 *   лента WS2812B (RGB, 50 шт; для RGBW — ORDER GRBW): DIN → 100–330 Ом → GPIO3, 5 В от БП, земля общая
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные. 18/19 — USB.
 *
 * Хаб: quest/chronomage/voice/
 *   info  — "AUTO 220Hz A3 r1200/g240 q.06 pk-14 BLUE72% >BLUE" (LIVE 1 — 4 раза в с):
 *           r — громкость, g — текущий порог, q — чистота тона, pk — пик dBFS, BLUE72% — кто лидирует и с каким %
 *   color — RED|GREEN|BLUE|WHITE|OFF — что горит сейчас (при каждой смене)
 *   state — ON, когда лента горит
 *   cmd   — AUTO (по голосу), FORCE RED|GREEN|BLUE|WHITE|OFF (принудительно),
 *           BANDS b1 b2 b3 (Гц), GATE rms, SNR k, CLEAR q, HOLD мс, MAJ %, RELEASE мс, FADE мс, COLORS RGWB,
 *           BRI 0..255, N диодов, ORDER GRBW|RGBW|GRB|RGB|..., LIVE 0|1
 *   LISTEN AUTO|ON|OFF — AUTO: слушает только пока семя поднято со стенда (crbase/seed OFF);
 *   в info тогда SLEEP. FORCE работает всегда (для CAL семени).
 *   АВТО-РЕГИСТР (REG AUTO, по умолчанию): по первым REGMS мс голоса (600) берётся медиана тона.
 *   Ниже SPLIT Гц (170) — мужской голос, шкала BANDSM (150/210/400), выше — женский, BANDSF (190/260/400).
 *   Решение держится, пока поют; 4 с тишины или семя вернули на стенд — следующий голос определяется заново.
 *   REG M|F — всегда мужская/женская шкала, REG OFF — одна шкала BANDS. В info: AUTO-M / AUTO-F / AUTO-? .
 *   BANDS/BANDSM/BANDSF/SPLIT/REG/GATE/SNR/CLEAR/HOLD/MAJ/RELEASE/FADE/COLORS/BRI/N/ORDER помнятся после перезагрузки.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <ESP_I2S.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-voice"
#define TOPIC_BASE   "quest/chronomage/voice/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define MIC_SCK   4
#define MIC_WS    5
#define MIC_SD    6
#define LED_PIN   3
#define MAX_LEDS  150

#define MIC_RATE  16000
#define RATE      8000           // после прореживания
#define WIN       512            // 64 мс
#define FMIN      70
#define FMAX      1000
#define TAU_MIN   (RATE / FMAX)  // 8
#define TAU_MAX   (RATE / FMIN)  // 114
#define YIN_DIP   0.15f          // классический порог YIN для первого провала
#define GAP_MS    300            // провал голоса, после которого — новая попытка
#define RING      64             // до 2 с истории (кадр 32 мс)
#define FADE_IN   300

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRBW + NEO_KHZ800);
I2SClass i2s;
Preferences prefs;

// ---- настройки ----
static float  g_b1 = 180, g_b2 = 235, g_b3 = 400;   // границы диапазонов, Гц (2026-11-26: середина — мужчины до белого, женщины до красного)
// авто-регистр: мужская / женская шкала (см. шапку)
static float  g_bm[3] = {150, 210, 400}, g_bf[3] = {190, 260, 400};
static float  g_split = 170;                         // медиана ниже — мужской голос
static int    g_regMs = 600;                         // мс голоса на определение
static int    g_regMode = 0;                         // 0 AUTO, 1 M, 2 F, 3 OFF (одна шкала BANDS)
#define REG_RESET_MS 4000                            // столько тишины — новый человек
static char   g_reg = '?';                           // '?' ещё не понятно, 'M', 'F'
static float  regF[32]; static int regN = 0;
static int    g_gate = 80;                           // мин. порог громкости (RMS отсчётов)
static float  g_snr = 3;                             // голос громче фона во столько раз
static float  g_clear = 0.25;                        // YIN: тон чище этого (0..1)
static int    g_hold = 800;                          // мс держать ноту
static int    g_maj = 60;                            // % кадров за HOLD в одном диапазоне
static int    g_release = 200;                       // голос пропал — через столько гасим
static int    g_fade = 300;                          // мс на угасание
static String g_colors = "RGWB";                     // цвета диапазонов снизу вверх: синий — самый верх
static int    g_bri = 200;
static int    g_n = 135;
static String g_order = "GRB";                       // обычные WS2812B (RGB); RGBW — ORDER GRBW
static bool   g_live = false;
// Слушает только когда семя подняли со стенда (crbase/seed OFF). LISTEN AUTO|ON|OFF (не помнится).
static bool   g_seedOnStand = false;
static int    g_listenMode = 0;                     // 0 AUTO, 1 всегда, 2 никогда
static bool listening() { return g_listenMode == 1 || (g_listenMode == 0 && !g_seedOnStand); }

// ---- цвета ----
enum Col { C_OFF, C_RED, C_GREEN, C_BLUE, C_WHITE };
static const char* COL_NAME[] = {"OFF", "RED", "GREEN", "BLUE", "WHITE"};
static const uint8_t COL_RGBW[][4] = {{0, 0, 0, 0}, {255, 0, 0, 0}, {0, 255, 0, 0}, {0, 0, 255, 0}, {0, 0, 0, 255}};

static bool     g_force = false;                     // принудительный цвет с хаба
static Col      g_col = C_OFF;                       // что горит / к чему идём
static float    g_lvl = 0;                           // 0..1 яркость (плавно)
static uint32_t g_lvlT = 0;

// ---- голос ----
static int16_t  buf[WIN];
static int      bufN = 0;
static float    g_pitch = 0;                         // последняя оценка, Гц (0 — нет тона)
static int      g_rms = 0;
static float    g_floor = 80;                        // фон (музыка, шум), меряется сам
static float    g_clar = 1;                          // чистота последнего окна
static int      g_peak = 0;                          // пик за период info
static uint32_t g_clipT = 0;                         // когда последний раз упёрлись
static float    g_ref = 0;                           // частота текущей ноты
static uint32_t g_noteT0 = 0, g_lastVoice = 0;
static bool     g_locked = false;
static Col      g_lockCol = C_OFF;                   // цвет засчитанной ноты — держим до тишины
static uint8_t  ringB[RING];                         // диапазон по кадрам (0 — нет тона)
static float    ringF[RING];
static int      ringN = 0, ringI = 0;
static int      g_topPct = 0;                        // % лидирующего диапазона (для info)
static String   pendingCmd;

static neoPixelType orderType(const String& o) {
  if (o == "GRB")  return NEO_GRB + NEO_KHZ800;     // 3-канальные (WS2812): белый = R+G+B
  if (o == "RGB")  return NEO_RGB + NEO_KHZ800;
  if (o == "BRG")  return NEO_BRG + NEO_KHZ800;
  if (o == "RGBW") return NEO_RGBW + NEO_KHZ800;
  if (o == "GRBW") return NEO_GRBW + NEO_KHZ800;
  if (o == "BRGW") return NEO_BRGW + NEO_KHZ800;
  if (o == "WRGB") return NEO_WRGB + NEO_KHZ800;
  if (o == "WGRB") return NEO_WGRB + NEO_KHZ800;
  return NEO_GRBW + NEO_KHZ800;
}

static const char* noteName(float f) {
  static char b[8];
  static const char* N[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
  if (f <= 0) return "-";
  int m = (int)lroundf(69 + 12 * log2f(f / 440.0f));
  snprintf(b, sizeof(b), "%s%d", N[((m % 12) + 12) % 12], m / 12 - 1);
  return b;
}

static Col colOfLetter(char ch) {
  return ch == 'R' ? C_RED : ch == 'G' ? C_GREEN : ch == 'B' ? C_BLUE : ch == 'W' ? C_WHITE : C_OFF;
}

static const float* curBands() {
  static float one[3];
  if (g_regMode == 3) { one[0] = g_b1; one[1] = g_b2; one[2] = g_b3; return one; }
  char r = g_regMode == 1 ? 'M' : g_regMode == 2 ? 'F' : g_reg;
  return r == 'M' ? g_bm : g_bf;                     // пока не понятно — женская (выше), не засчитываем всё равно
}
static Col bandOf(float f) {                          // диапазон → цвет по карте COLORS
  const float* b = curBands();
  int i = f < b[0] ? 0 : f < b[1] ? 1 : f < b[2] ? 2 : 3;
  return colOfLetter(g_colors[i]);
}

// ---------- высота тона: YIN в целых ----------
static float yin(const int16_t* x) {
  static uint32_t d[TAU_MAX + 1];
  const int W = WIN - TAU_MAX;
  for (int tau = 1; tau <= TAU_MAX; tau++) {
    uint64_t s = 0;
    for (int j = 0; j < W; j++) { int32_t e = x[j] - x[j + tau]; s += (uint64_t)((int64_t)e * e); }
    d[tau] = (uint32_t)min<uint64_t>(s >> 8, 0xFFFFFFFFu);
  }
  // нормированная функция; первый провал ниже порога — период
  float run = 0;
  int best = -1;
  static float dn[TAU_MAX + 1];
  dn[0] = 1;
  for (int tau = 1; tau <= TAU_MAX; tau++) {
    run += d[tau];
    dn[tau] = run > 0 ? (float)d[tau] * tau / run : 1;
  }
  for (int tau = TAU_MIN; tau < TAU_MAX; tau++) {
    if (dn[tau] < YIN_DIP) {
      while (tau + 1 < TAU_MAX && dn[tau + 1] < dn[tau]) tau++;
      best = tau;
      break;
    }
  }
  if (best < 0) {                                     // нет чёткого провала — берём самый
    float m = 1;                                      // глубокий, если голос не слишком «грязный»
    for (int tau = TAU_MIN; tau < TAU_MAX; tau++) if (dn[tau] < m) { m = dn[tau]; best = tau; }
    g_clar = m;
    if (m >= g_clear) return 0;
  }
  g_clar = dn[best];
  // уточнение параболой
  float a = dn[best - 1], b = dn[best], c = dn[best + 1];
  float den = a - 2 * b + c;
  float t = best + (den != 0 ? 0.5f * (a - c) / den : 0);
  return RATE / t;
}

// ---------- микрофон ----------
static void micTick() {
  int32_t raw[64];
  size_t got = i2s.readBytes((char*)raw, sizeof(raw));
  int n = got / 4;
  static int32_t dc = 0;
  for (int i = 0; i + 1 < n; i += 2) {                // 16 → 8 кГц: среднее пары
    int32_t s = ((raw[i] >> 8) + (raw[i + 1] >> 8)) / 2;   // 24 бита в старших
    dc += (s - dc) >> 6;                              // убрать постоянную составляющую
    int32_t v = (s - dc) >> 8;                        // вся шкала 24 бит → int16, без среза
    int32_t av = abs(v);
    if (av > g_peak) g_peak = av;
    if (av >= 32000) g_clipT = millis();
    buf[bufN++] = (int16_t)constrain(v, -32767, 32767);
    if (bufN < WIN) continue;
    // окно готово
    int64_t e = 0;
    for (int k = 0; k < WIN; k++) e += (int32_t)buf[k] * buf[k];
    g_rms = (int)sqrtf((float)(e / WIN));
    int gate = max((float)g_gate, g_floor * g_snr);
    g_pitch = g_rms >= gate && listening() ? yin(buf) : 0;
    if (!g_locked && g_pitch == 0) {                  // фон: вниз быстро, вверх ~10 с
      float r = g_rms;
      g_floor += (r - g_floor) * (r < g_floor ? 0.2f : 0.003f);
      if (g_floor < 1) g_floor = 1;
    }
    // половина окна внахлёст — оценка каждые 32 мс
    memmove(buf, buf + WIN / 2, sizeof(int16_t) * (WIN / 2));
    bufN = WIN / 2;

    // Фальшивят — не беда: не требуем одну ноту, а голосуем. За последние HOLD мс
    // считаем, в какой диапазон попал каждый кадр; диапазон, набравший MAJ % кадров
    // с тоном, и есть цвет. Скачки на октаву и плавание у границы просто проигрывают.
    uint32_t now = millis();
    if (g_reg != '?' && (now - g_lastVoice > REG_RESET_MS || !listening())) { g_reg = '?'; regN = 0; }
    if (g_pitch > 0) {
      if (now - g_lastVoice > GAP_MS && !g_locked) { ringN = 0; g_noteT0 = now; }  // новая попытка
      g_lastVoice = now;
      if (g_reg == '?' && regN < 32) {                 // авто-регистр: копим тон, потом медиана
        regF[regN++] = g_pitch;
        if (regN >= constrain(g_regMs / 32, 3, 32)) {
          float t[32]; memcpy(t, regF, sizeof(float) * regN);
          for (int i = 1; i < regN; i++) for (int j = i; j > 0 && t[j] < t[j - 1]; j--) { float x = t[j]; t[j] = t[j - 1]; t[j - 1] = x; }
          float med = t[regN / 2];
          g_reg = med < g_split ? 'M' : 'F';
          Serial.printf("[VOICE] голос %s (медиана %.0f Гц)\n", g_reg == 'M' ? "МУЖСКОЙ" : "ЖЕНСКИЙ", med);
          mqtt.publish(TOPIC_BASE "reg", g_reg == 'M' ? "M" : "F");
        }
      }
    }
    if (now - g_lastVoice <= GAP_MS || g_locked) {
      ringB[ringI] = g_pitch > 0 ? 1 : 0;              // есть тон; диапазон считаем при голосовании —
      ringF[ringI] = g_pitch;                          // шкала могла смениться после авто-регистра
      ringI = (ringI + 1) % RING;
      if (ringN < RING) ringN++;
    }
    int k = constrain(g_hold / 32, 4, RING);          // кадров в окне HOLD
    int cnt[5] = {0}; float sum[5] = {0};
    int m = min(ringN, k);
    for (int j = 1; j <= m; j++) {
      int i = (ringI - j + RING) % RING;
      int c = ringB[i] ? bandOf(ringF[i]) : 0;
      cnt[c]++; sum[c] += ringF[i];
    }
    int voiced = m - cnt[0], top = 1;
    for (int c = 2; c <= 4; c++) if (cnt[c] > cnt[top]) top = c;
    g_topPct = voiced ? cnt[top] * 100 / voiced : 0;
    if (cnt[top]) g_ref = sum[top] / cnt[top];
    bool regReady = g_regMode != 0 || g_reg != '?';
    if (!g_locked && regReady && m >= k && voiced * 100 >= m * 60 && g_topPct >= g_maj) {
      g_locked = true;
      g_lockCol = (Col)top;
      Serial.printf("[VOICE] засчитано: %.0f Гц %s, %d%% в диапазоне → %s\n",
                    g_ref, noteName(g_ref), g_topPct, COL_NAME[top]);
    }
  }
}

// ---------- свет ----------
static void setCol(Col c) {
  if (c == g_col) return;
  g_col = c;
  mqtt.publish(TOPIC_BASE "color", COL_NAME[c]);
  Serial.printf("[VOICE] цвет %s\n", COL_NAME[c]);
}

static void lightTick() {
  uint32_t now = millis();
  bool on;
  if (!g_force && !listening()) g_locked = false;     // семя на стенде — не слушаем, гаснем
  if (g_force) on = g_col != C_OFF;
  else {
    if (g_locked && now - g_lastVoice > (uint32_t)g_release) g_locked = false;  // голос пропал
    if (g_locked) setCol(g_lockCol);
    on = g_locked;
  }
  float dt = (now - g_lvlT) / 1000.0f;
  g_lvlT = now;
  g_lvl += on ? dt * 1000 / FADE_IN : -dt * 1000 / max(g_fade, 1);
  g_lvl = constrain(g_lvl, 0.0f, 1.0f);
  if (!on && g_lvl == 0 && !g_force && g_col != C_OFF) setCol(C_OFF);
  float k = g_lvl * g_bri / 255.0f;
  const uint8_t* c = COL_RGBW[g_col];
  uint32_t px = g_order.length() == 3                // RGB-лента: белый из трёх каналов
    ? strip.Color((c[0] + c[3]) * k, (c[1] + c[3]) * k, (c[2] + c[3]) * k)
    : strip.Color(c[0] * k, c[1] * k, c[2] * k, c[3] * k);
  for (int i = 0; i < MAX_LEDS; i++) strip.setPixelColor(i, i < g_n ? px : 0);
  strip.show();
}

static String infoLine() {
  char b[64];
  int gate = max((float)g_gate, g_floor * g_snr);
  int pk = g_peak > 0 ? (int)lroundf(20 * log10f(g_peak / 32767.0f)) : -99;
  g_peak = 0;
  bool clip = millis() - g_clipT < 1000 && g_clipT;
  char mode[8];
  if (g_force) strcpy(mode, "FORCE"); else if (!listening()) strcpy(mode, "SLEEP");
  else snprintf(mode, sizeof(mode), "AUTO-%c", g_regMode == 1 ? 'M' : g_regMode == 2 ? 'F' : g_regMode == 3 ? '1' : g_reg);
  snprintf(b, sizeof(b), "%s %.0fHz %s r%d/g%d q%.2f %s%d %s%d%% >%s", mode,
           g_pitch, noteName(g_pitch), g_rms, gate, g_clar, clip ? "CLIP" : "pk", pk,
           COL_NAME[g_topPct ? bandOf(g_ref) : C_OFF], g_topPct, COL_NAME[g_col]);
  return b;
}

static void handleCmd(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  float v = a.length() ? a.toFloat() : -1;
  if (k == "AUTO") { g_force = false; g_locked = false; }
  else if (k == "FORCE") {
    for (int c = 0; c <= C_WHITE; c++)
      if (a == COL_NAME[c]) { g_force = true; setCol((Col)c); }
  }
  else if (k == "BANDS") {
    float a1, a2, a3;
    if (sscanf(a.c_str(), "%f %f %f", &a1, &a2, &a3) == 3 && a1 < a2 && a2 < a3) {
      g_b1 = a1; g_b2 = a2; g_b3 = a3;
      prefs.putFloat("b1", g_b1); prefs.putFloat("b2", g_b2); prefs.putFloat("b3", g_b3);
    }
  }
  else if (k == "BANDSM" || k == "BANDSF") {
    float a1, a2, a3;
    if (sscanf(a.c_str(), "%f %f %f", &a1, &a2, &a3) == 3 && a1 < a2 && a2 < a3) {
      float* d = k == "BANDSM" ? g_bm : g_bf; d[0] = a1; d[1] = a2; d[2] = a3;
      prefs.putBytes(k == "BANDSM" ? "bm" : "bf", d, sizeof(float) * 3);
    }
  }
  else if (k == "SPLIT"   && v > 50) { g_split = v; prefs.putFloat("split", g_split); }
  else if (k == "REGMS"   && v >= 100) { g_regMs = v; prefs.putInt("regms", g_regMs); }
  else if (k == "REG") {
    int m = a == "M" ? 1 : a == "F" ? 2 : a == "OFF" ? 3 : 0;
    g_regMode = m; prefs.putInt("reg", m); g_reg = '?'; regN = 0;
  }
  else if (k == "GATE"    && v >= 0) { g_gate = v;    prefs.putInt("gate", g_gate); }
  else if (k == "SNR"     && v >= 1) { g_snr = v;     prefs.putFloat("snr", g_snr); }
  else if (k == "CLEAR"   && v > 0 && v < 1) { g_clear = v; prefs.putFloat("clear", g_clear); }
  else if (k == "HOLD"    && v >= 0) { g_hold = v;    prefs.putInt("hold", g_hold); }
  else if (k == "MAJ"     && v > 0 && v <= 100) { g_maj = v; prefs.putInt("maj", g_maj); }
  else if (k == "RELEASE" && v >= 0) { g_release = v; prefs.putInt("rel", g_release); }
  else if (k == "FADE"    && v >= 0) { g_fade = v;    prefs.putInt("fade", g_fade); }
  else if (k == "COLORS"  && a.length() == 4) {
    bool ok = true;
    for (char ch : {'R', 'G', 'B', 'W'}) if (a.indexOf(ch) < 0) ok = false;
    if (ok) { g_colors = a; prefs.putString("colors", g_colors); }
  }
  else if (k == "BRI"     && v >= 0) { g_bri = constrain((int)v, 0, 255); prefs.putInt("bri", g_bri); }
  else if (k == "N"       && v > 0)  { g_n = constrain((int)v, 1, MAX_LEDS); prefs.putInt("n", g_n); }
  else if (k == "ORDER"   && (a.length() == 3 || a.length() == 4)) { g_order = a; prefs.putString("order", g_order); strip.updateType(orderType(g_order)); }
  else if (k == "LIVE")              g_live = v > 0;
  else if (k == "LISTEN")            g_listenMode = a == "ON" ? 1 : a == "OFF" ? 2 : 0;
  else { Serial.println(F("? AUTO, FORCE RED|GREEN|BLUE|WHITE|OFF, BANDS b1 b2 b3, GATE, SNR, CLEAR, HOLD, MAJ, RELEASE, FADE, COLORS RGWB, BRI, N, ORDER, LIVE 0|1")); return; }
  char b[200];
  snprintf(b, sizeof(b), "reg %s split%.0f M %.0f/%.0f/%.0f F %.0f/%.0f/%.0f | bands %.0f/%.0f/%.0f gate%d snr%.1f clr%.2f hold%d maj%d rel%d fade%d %s bri%d n%d %s",
           g_regMode == 1 ? "M" : g_regMode == 2 ? "F" : g_regMode == 3 ? "OFF" : "AUTO", g_split,
           g_bm[0], g_bm[1], g_bm[2], g_bf[0], g_bf[1], g_bf[2], g_b1, g_b2, g_b3, g_gate, g_snr, g_clear, g_hold, g_maj, g_release, g_fade, g_colors.c_str(), g_bri, g_n, g_order.c_str());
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
  Serial.println(F("\n=== Голос → свет: INMP441 + RGBW ==="));

  prefs.begin("voice", false);
  g_b1      = prefs.getFloat("b1", g_b1);
  g_b2      = prefs.getFloat("b2", g_b2);
  g_b3      = prefs.getFloat("b3", g_b3);
  prefs.getBytes("bm", g_bm, sizeof(g_bm));
  prefs.getBytes("bf", g_bf, sizeof(g_bf));
  g_split   = prefs.getFloat("split", g_split);
  g_regMs   = prefs.getInt("regms", g_regMs);
  g_regMode = prefs.getInt("reg", g_regMode);
  g_gate    = prefs.getInt("gate", g_gate);
  g_snr     = prefs.getFloat("snr", g_snr);
  g_clear   = prefs.getFloat("clear", g_clear);
  g_floor   = g_gate;
  g_hold    = prefs.getInt("hold", g_hold);
  g_maj     = prefs.getInt("maj", g_maj);
  g_release = prefs.getInt("rel", g_release);
  g_fade    = prefs.getInt("fade", g_fade);
  g_colors  = prefs.getString("colors", g_colors);
  g_bri     = prefs.getInt("bri", g_bri);
  g_n       = prefs.getInt("n", g_n);
  g_order   = prefs.getString("order", g_order);

  strip.updateType(orderType(g_order));
  strip.begin();
  strip.clear();
  strip.show();

  i2s.setPins(MIC_SCK, MIC_WS, -1, MIC_SD);
  if (!i2s.begin(I2S_MODE_STD, MIC_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.println(F("[MIC] I2S не запустился"));
  else
    Serial.println(F("[MIC] I2S 16 кГц, левый канал"));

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
  mqtt.subscribe("quest/chronomage/crbase/seed", [](const char* t, const char* p) {
    g_seedOnStand = String(p) == "ON";
    Serial.printf("[VOICE] семя %s — %s\n", g_seedOnStand ? "на стенде" : "подняли", listening() ? "слушаю" : "не слушаю");
  });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Auto:"  TOPIC_BASE "cmd:AUTO|"
      "Red:"   TOPIC_BASE "cmd:FORCE RED|"
      "Green:" TOPIC_BASE "cmd:FORCE GREEN|"
      "Blue:"  TOPIC_BASE "cmd:FORCE BLUE|"
      "White:" TOPIC_BASE "cmd:FORCE WHITE|"
      "Off:"   TOPIC_BASE "cmd:FORCE OFF|"
      "Live:"  TOPIC_BASE "cmd:LIVE 1", 0, true);
  };
  mqtt.begin();
  g_lvlT = millis();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));

  micTick();
  static uint32_t lastFrame = 0;
  if (millis() - lastFrame >= 20) { lastFrame = millis(); lightTick(); }

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= (g_live ? 250 : 1000)) {
    lastPub = millis();
    mqtt.publish(TOPIC_BASE "state", g_lvl > 0 ? "ON" : "OFF");
    String l = infoLine();                            // один раз: пик обнуляется
    mqtt.publish(TOPIC_BASE "info", l.c_str());
    if (g_live) Serial.println(l);
  }
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
}

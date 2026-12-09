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
 * СЕМЯ НА МЕСТЕ — по току беспроводной зарядки: шунт R (3 Ом) в минусе зарядки, напряжение
 * на нём меряет АЦП (GPIO1, через 10 кОм + 10 мкФ). Заряд идёт (ток > ON мА 0,3 с) —
 * семя стоит; ток < OFF мА 1 с — сняли.
 * AUTO = игра (по crbase/seed, seed/hue, seed/phase):
 *   A семя на стенде без цвета — 1-е яйцо голубоватое ~5 %, остальные красные ~1,5 %
 *   B подняли без цвета — все тёмные;  C семя принимает свет — яйца слегка помигивают цветом ноты
 *   D семя приняло цвет — короткая вспышка всеми, дальше 1-е яйцо пульсирует им 0..20 %
 *   E поставили с цветом — яйца цветом на PULSE hi; одновременно дышат 2 случайных яйца
 *     (каждое: hi → lo → hi за BREATH мс, плавно), остальные ровно
 *   F поставили с СИНИМ — бегущая волна синего по яйцам 1→6 за WAVE мс (6000), внахлёст:
 *     яйцо разгорается за U, гаснет за 2U, следующее стартует, когда предыдущее на пике.
 *     Когда последнее погасло на 20 % — Пентаграмме «UV FADE 1000» (УФ плавно за 1 с).
 *     После волны яйца тёмные. Сняли семя — Пентаграмме «UV 0».
 * (ниже — старое описание:) В AUTO лента горит цветом семени, пока семя
 * стоит; сняли — тем же цветом на LOW % (3, символически). Цвет семя шлёт один раз,
 * когда его ставят на зарядку. Состояние — quest/chronomage/crbase/seed (ON/OFF, retained).
 * Калибровка: CAL EMPTY (зарядка пустая, 5 с), CAL SEED (семя заряжается, 5 с) —
 * пороги ON/OFF считаются сами и запоминаются.
 *
 * Подключение:
 *   DATA ленты → резистор 100–330 Ом → GPIO3 (провод ≤ 30–50 см)
 *   БП 24 В ≥ 3 А на ленту, GND БП соединить с GND C3
 *   3,3 В на DATA без сдвига уровня — на грани порога WS2811. Глючит — инвертирующий
 *   сдвиг на BSS138/2N7000 с подтяжкой к 5 В (тогда в прошивке нужен инверсный вывод).
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные.
 *   Шунт: БП(−) ── 3 Ом ── GND зарядки; точка «GND зарядки» → 10 кОм → GPIO1, 10 мкФ на GND ESP.
 *   GND ESP — только к минусу БП ДО шунта, иначе ток зарядки пойдёт в обход.
 *
 * Хаб: quest/chronomage/crbase/
 *   info  — "CRYSTAL 0,40,255 GRB 50px" / "WORK" / "TEST R"
 *   state — ON, когда лента горит
 *   cmd   — AUTO (цвет кристалла), WORK (рабочий свет, белый), OFF,
 *           TEST (по кругу R, G, B на всю ленту — узнать порядок цветов),
 *           ORDER GRB|RGB|BRG|RBG|GBR|BGR, N пикселей, EGGS концы яиц (7 14 22 30 37 45),
 *           LIVE 0|1 (ток в info 4 раза/с), CAL EMPTY / CAL SEED, ON мА, OFF мА, R Ом, ZERO,
 *           LOW % (сколько цвета оставить, когда семя сняли),
 *           LEADPCT % — жертвенный пиксель повторяет цвет яиц × % (1), LORDER GRB|RGB — его порядок цветов,
 *           WAVE мс — длительность синей волны (6000), REWAVE — прогнать волну ещё раз,
 *           PULSE lo hi [ед/с] — дыхание (185 250 5; ровно — PULSE 250 250),
 *           T0H / T1H — длительность «0»/«1» ×50 нс (5 / 12 — WS2811; WS2812B — 8 / 16),
 *           NOWIFI с — Wi-Fi выключен на N с, лента в TEST (мигает ли без Wi-Fi), потом перезагрузка
 *           (запомнить смещение АЦП: зарядка пустая или выключена)
 *   ORDER/N/SEG/ON/OFF/R/ZERO помнятся после перезагрузки. Режим после старта — AUTO.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

// LIGHT_ONLY (env:light) — отдельная плата прямо у светильника (короткий DATA): тот же свет,
// а «семя на зарядке» берёт из хаба quest/chronomage/crbase/seed, шунта нет.
#ifdef LIGHT_ONLY
#define OTA_HOSTNAME "chrono-light"
#define TOPIC_BASE   "quest/chronomage/light/"
#define T_PRESENCE   "quest/chronomage/crbase/seed"
#else
#define OTA_HOSTNAME "chrono-crbase"
#define TOPIC_BASE   "quest/chronomage/crbase/"
#endif
#define T_CRYSTAL    "quest/chronomage/seed/color"     // цвет, который поймало семя
#define T_HUE        "quest/chronomage/seed/hue"       // цвет, который семя держит сейчас (0,0,0 — нет)
#define T_PHASE      "quest/chronomage/seed/phase"     // NOTE <цвет> — семя принимает свет, IDLE
#define T_PENTA_CMD  "quest/chronomage/pentagram/cmd"  // УФ-свет на Пентаграмме

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define LED_PIN     3
#define MAX_PIX     150
#define MAX_SEG     15
#define FADE_MS     2000         // переход на новый цвет
// дыхание: яркость g_plo..g_phi, скорость не больше g_rate единиц/с. Синус (hi-lo)/2·sin
// меняется быстрее всего на (hi-lo)·π/T в секунду → период T ≥ (hi-lo)·π/rate; у каждого
// отрезка свой период от T до 1,4·T. 185..250 при 5/с — ~41..57 с на вдох-выдох.
static int   g_plo = 185, g_phi = 250;
static float g_rate = 5;
#define FRAME_MS    20
#define SHUNT_PIN   1            // АЦП: напряжение на шунте
#define ADC_EVERY   10           // мс между отсчётами
#define AVG_N       20           // отсчётов в среднем (0,2 с)
#define ON_HOLD_MS  300
#define OFF_HOLD_MS 1000
#define CAL_MS      5000

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel strip(MAX_PIX, LED_PIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

// 6 светильников («яиц») одной цепочкой; концы отрезков посчитаны PixelCount 2026-11-09:
// 7, 7, 8, 8, 7, 8 пикселей. У каждого яйца своё дыхание. Команда EGGS e1 e2 … (концы).
static int    g_n   = 45;        // пикселей = конец последнего яйца
static int    g_nseg = 6;
static int    g_segEnd[MAX_SEG] = {7, 14, 22, 30, 37, 45};
static int segOf(int i) { for (int k = 0; k < g_nseg; k++) if (i < g_segEnd[k]) return k; return g_nseg - 1; }
static String g_order = "RGB";   // 12-вольтные яйца — RGB (проверено 2026-11-09)

// ---- семя на месте (ток зарядки) ----
static float  g_rShunt = 3.0;    // Ом
static float  g_onMa   = 40;     // выше — заряд идёт
static float  g_offMa  = 15;     // ниже — сняли
static float  g_zeroMv = 0;      // смещение АЦП
static float  g_ma     = 0;      // ток, среднее за 0,2 с
static float  g_maPeak = 0;      // максимум за секунду (для LIVE)
static bool   g_seed   = false;  // семя стоит
static bool   g_live   = false;
// калибровка
static int    g_calKind = 0;     // 0 — нет, 1 — EMPTY, 2 — SEED
static uint32_t g_calT0 = 0;
static float  g_calMin, g_calMax, g_calSum; static int g_calCnt;
static float  g_emptyMax = -1, g_seedMin = -1;

enum Mode { M_AUTO, M_WORK, M_OFF, M_TEST, M_DEMO, M_TOUCH };
static char g_ptouch[7] = "000000";   // ВРЕМЕННО: TOUCHTEST — тест сенсоров Пентаграммы (зажат символ N → яйцо N красное)
static Mode g_mode = M_AUTO;

// цвет: плавно от from к target
static float    cur[3], from[3];
static uint8_t  target[3];
static int      g_breath = 5000; // E: один вдох-выдох яйца, мс (BREATH)
static int      g_work = 99;     // WORK n — уровень рабочего белого, помнится (NVS "work"); выше ~110 яйца греются и мигают
static int      g_low = 3;       // % цвета, когда семя сняли («весь свет» не гаснет совсем)
static uint8_t  crystal[3];      // последнее, что прислал кристалл
static uint32_t fadeT0 = 0;

// пульс: у каждого отрезка свой период и фаза
static float segPeriod[MAX_SEG], segPhase[MAX_SEG];

static String pendingCmd, pendingColor;

// ---- игра в AUTO: A старт / B подняли / C принимает свет / D цвет в руках / E поставили ----
static uint8_t  g_hue[3] = {0, 0, 0};
static uint8_t  g_noteRGB[3] = {0, 0, 0};
static bool     g_receiving = false;
static uint32_t g_flashT0 = 0;                        // короткая вспышка, когда семя приняло цвет
static float    eggCur[MAX_SEG][3];
#define FLASH_MS   400
#define FLASH_LVL  0.45f
#define IDLE_RED   4                                  // A: остальные яйца — красный ~1,5 %
static const float EGG1_IDLE[3] = {0.25f * 13, 0.55f * 13, 13};   // A: 1-е яйцо голубоватое ~5 %
#define CALL_MAX   0.20f                              // D: 1-е яйцо пульсирует 0..20 %
#define CALL_S     4.0f
static bool hasHue() { return g_hue[0] + g_hue[1] + g_hue[2] > 0; }
static bool hueBlue() { return g_hue[2] >= 100 && g_hue[2] > 2 * max(g_hue[0], g_hue[1]); }
// F: волна синего + УФ
static int      g_waveMs = 6000;                      // WAVE мс, помнится (NVS "wave")
static uint32_t g_waveT0 = 0;                         // 0 — волны не было с тех пор, как поставили
static bool     g_uvSent = false;                     // УФ уже включили
static float smooth01(float x) { x = constrain(x, 0.0f, 1.0f); return x * x * (3 - 2 * x); }
static void parseRGB(const String& p, uint8_t out[3]) {
  int r, g, b;
  if (sscanf(p.c_str(), "%d,%d,%d", &r, &g, &b) == 3) { out[0] = constrain(r, 0, 255); out[1] = constrain(g, 0, 255); out[2] = constrain(b, 0, 255); }
}

static neoPixelType orderType(const String& o) {
  if (o == "RGB") return NEO_RGB + NEO_KHZ800;
  if (o == "BRG") return NEO_BRG + NEO_KHZ800;
  if (o == "RBG") return NEO_RBG + NEO_KHZ800;
  if (o == "GBR") return NEO_GBR + NEO_KHZ800;
  if (o == "BGR") return NEO_BGR + NEO_KHZ800;
  return NEO_GRB + NEO_KHZ800;
}

// ---------- своя отправка в ленту (вместо strip.show) ----------
// Библиотека шлёт «0» импульсом 0,4 мкс (норма WS2812B); у WS2811 норма 0,25 мкс, 0,4 — край
// допуска: на 12 В лентах с заваленным фронтом «0» читается как «1» — яркость скачет, а
// белый (одни единицы) ровный. Здесь — паспорт WS2811: «0» 0,25 + 1,0 мкс, «1» 0,6 + 0,65 мкс
// (T0H/T1H ×50 нс, бит 1,25 мкс), буфер RMT 192 символа вместо 48 (реже подкачка), приоритет
// прерывания 3, сила выхода GPIO максимальная. Проверено StripTestOTA: белый ровный, цвета
// заметно лучше; плюс резистор 330 Ом у самого GPIO.
static rmt_channel_handle_t g_rmt = nullptr;
static rmt_encoder_handle_t g_enc = nullptr;
static int  g_t0h = 5, g_t1h = 12;   // ×50 нс
#define LED_BIT 25                   // 1,25 мкс
static String g_ledInfo = "-";
static int  g_leadPct = 1;            // LEADPCT % — жертвенный пиксель = цвет яиц × % (NVS "leadpct")
static bool g_leadGrb = true;         // LORDER GRB|RGB — порядок цветов жертвенного (WS2812 — GRB)
static int  g_lead = 0;              // LEAD n — жертвенных пикселей перед яйцами (NVS "lead")

static void ledEncoder() {
  if (g_enc) { rmt_del_encoder(g_enc); g_enc = nullptr; }
  rmt_bytes_encoder_config_t ec = {};
  ec.bit0.level0 = 1; ec.bit0.duration0 = g_t0h; ec.bit0.level1 = 0; ec.bit0.duration1 = LED_BIT - g_t0h;
  ec.bit1.level0 = 1; ec.bit1.duration0 = g_t1h; ec.bit1.level1 = 0; ec.bit1.duration1 = LED_BIT - g_t1h;
  ec.flags.msb_first = 1;
  rmt_new_bytes_encoder(&ec, &g_enc);
}

static bool ledInit() {
  static const size_t MEM[] = {192, 96, 48};
  for (size_t m : MEM) {
    rmt_tx_channel_config_t cc = {};
    cc.gpio_num = (gpio_num_t)LED_PIN;
    cc.clk_src = RMT_CLK_SRC_DEFAULT;
    cc.resolution_hz = 20000000;                              // 50 нс
    cc.mem_block_symbols = m;
    cc.trans_queue_depth = 1;
    cc.intr_priority = 3;
    if (rmt_new_tx_channel(&cc, &g_rmt) == ESP_OK) {
      rmt_enable(g_rmt);
      ledEncoder();
      gpio_set_drive_capability((gpio_num_t)LED_PIN, GPIO_DRIVE_CAP_3);
      g_ledInfo = "rmt" + String((int)m);
      Serial.printf("[LED] RMT канал, буфер %u, T0H %d T1H %d (×50 нс)\n", (unsigned)m, g_t0h, g_t1h);
      return true;
    }
  }
  g_ledInfo = "rmt FAIL";
  Serial.println(F("[LED] RMT не запустился"));
  return false;
}

#ifdef OUT_LGT
// OUT_LGT (env:lgt-ota): лампы не тут, а у LGT8F328P (5 В логика). GPIO3 — TX UART1, 19200, провод
// GPIO3 → RX (D0) LGT + общая земля. Обратного провода нет: 5 В с LGT на C3 не заводим.
// Кадр — цвета яиц (у каждого яйца один цвет): A5 5A N r g b ×N x, x = XOR(N и всех байт) ^ 0x55.
// Не чаще 20 раз/с: LGT успевает зажечь лампы в паузе (пока FastLED шлёт, приём у LGT глухой).
#define LGT_BAUD  19200
#define LGT_EVERY 50
static void ledShow() {
  static uint32_t last = 0;
  if (millis() - last < LGT_EVERY) return;
  last = millis();
  uint8_t pk[3 + 3 * MAX_SEG + 1], n = g_nseg, x = n;
  int k = 0;
  pk[k++] = 0xA5; pk[k++] = 0x5A; pk[k++] = n;
  for (int e = 0; e < n; e++) {
    uint32_t c = strip.getPixelColor(e ? g_segEnd[e - 1] : 0);   // первый пиксель яйца (RGB, порядок не важен)
    uint8_t rgb[3] = {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
    for (int j = 0; j < 3; j++) { pk[k++] = rgb[j]; x ^= rgb[j]; }
  }
  pk[k++] = x ^ 0x55;
  Serial1.write(pk, k);
}
#else
static void ledShow() {
  if (!g_rmt || !g_enc) return;
  rmt_transmit_config_t tc = {};
  // LEAD n: перед яйцами n «жертвенных» 5-вольтовых пикселей у самой платы — принимают 3,3 В и
  // отдают яйцам чистые 5 В. Эталон: горят тем, что сейчас на яйцах (самый яркий R, G, B среди яиц)
  // × LEADPCT %; канал, который на яйцах горит хоть чуть-чуть, — не меньше 1.
  static uint8_t out[(MAX_PIX + 4) * 3];
  const uint8_t* px = strip.getPixels();
  uint8_t mx[3] = {0, 0, 0};
  for (int i = 0; i < g_n; i++) {
    uint32_t c = strip.getPixelColor(i);
    uint8_t v[3] = {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
    for (int j = 0; j < 3; j++) mx[j] = max(mx[j], v[j]);
  }
  uint8_t ld[3];
  for (int j = 0; j < 3; j++) ld[j] = mx[j] ? max(1, (mx[j] * g_leadPct + 50) / 100) : 0;
  for (int i = 0; i < g_lead; i++) {
    uint8_t* o = out + i * 3;
    if (g_leadGrb) { o[0] = ld[1]; o[1] = ld[0]; } else { o[0] = ld[0]; o[1] = ld[1]; }
    o[2] = ld[2];
  }

  memcpy(out + g_lead * 3, px, (size_t)g_n * 3);
  rmt_transmit(g_rmt, g_enc, out, (size_t)(g_n + g_lead) * 3, &tc);
  rmt_tx_wait_all_done(g_rmt, 100);
}
#endif

static uint32_t g_noWifiUntil = 0;                         // NOWIFI: тест без Wi-Fi

static float pulsePeriod(int s) {
  float t = max(1.0f, (float)((g_phi - g_plo) * PI / max(g_rate, 0.1f)));
  return t * (1.0f + 0.4f * ((s * 37) % 11) / 10.0f);       // у отрезков разный
}

static void setTarget(uint8_t r, uint8_t g, uint8_t b) {
  memcpy(from, cur, sizeof(from));
  target[0] = r; target[1] = g; target[2] = b;
  fadeT0 = millis();
}

static void applyMode() {
  if (g_mode == M_AUTO) {                       // семя стоит — цвет; сняли — символически LOW %
    float k = g_seed ? 1.0f : g_low / 100.0f;
    setTarget(crystal[0] * k, crystal[1] * k, crystal[2] * k);
  }
  if (g_mode == M_WORK) setTarget(g_work, g_work, g_work);
  if (g_mode == M_OFF)  setTarget(0, 0, 0);
}

static void frame() {
  uint32_t now = millis();
  if (g_mode == M_TEST) {                       // R, G, B по 2 с на всю ленту, без пульса
    static const uint32_t C[3] = {0xFF0000, 0x00FF00, 0x0000FF};
    uint32_t c = C[(now / 2000) % 3];
    for (int i = 0; i < MAX_PIX; i++) strip.setPixelColor(i, i < g_n ? c : 0);
    ledShow();
    return;
  }
  if (g_mode == M_TOUCH) {                      // ВРЕМЕННО: яйцо N красное, пока зажат символ N Пентаграммы, иначе белое
    for (int i = 0; i < MAX_PIX; i++) {
      if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
      int e = segOf(i);
      bool on = e < 6 && g_ptouch[e] == '1';
      strip.setPixelColor(i, g_work, on ? 0 : g_work, on ? 0 : g_work);
    }
    ledShow();
    return;
  }
  if (g_mode == M_DEMO) {                       // демо: у каждого яйца свой цвет и заметное дыхание
    // цвета сменяются по кругу раз в 10 с (плавно 2 с), дыхание 15..100 % за 4..6 с, у яиц вразнобой
    static const uint8_t PAL[][3] = {{0, 0, 255}, {255, 255, 255}, {255, 160, 0}, {255, 0, 0},
                                     {0, 255, 0}, {160, 0, 255}, {0, 200, 255}, {255, 40, 120}};
    const int NP = sizeof(PAL) / 3;
    float t = now / 1000.0f;
    int step = now / 10000; float mix = min(1.0f, (now % 10000) / 2000.0f);
    for (int i = 0; i < MAX_PIX; i++) {
      if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
      int e = segOf(i);
      const uint8_t* a = PAL[(e + step + NP - 1) % NP];
      const uint8_t* b = PAL[(e + step) % NP];
      float per = 4.0f + 0.4f * e;
      float lvl = 0.15f + 0.85f * (0.5f + 0.5f * sinf(2 * PI * t / per + e * 1.3f));
      strip.setPixelColor(i, (uint8_t)((a[0] + (b[0] - a[0]) * mix) * lvl), (uint8_t)((a[1] + (b[1] - a[1]) * mix) * lvl),
                          (uint8_t)((a[2] + (b[2] - a[2]) * mix) * lvl));
    }
    ledShow();
    return;
  }
  if (g_mode == M_AUTO) {
    float t = now / 1000.0f;
    // E: «волшебное» дыхание — одновременно дышат не больше двух яиц, каждое само по себе:
    // плавно с g_phi вниз до g_plo и обратно за BREATH мс; остальные ровно на g_phi.
    static int slotEgg[2] = {-1, -1}; static uint32_t slotT0[2] = {0, 0}, slotNext[2] = {0, 700};
    static int lastEgg = -1;
    float eggLvl[MAX_SEG];
    for (int e = 0; e < MAX_SEG; e++) eggLvl[e] = g_phi;
    for (int k = 0; k < 2; k++) {
      if (slotEgg[k] >= 0 && now - slotT0[k] >= (uint32_t)g_breath) {        // выдох закончен
        lastEgg = slotEgg[k]; slotEgg[k] = -1; slotNext[k] = now + random(300, 1800);
      }
      if (slotEgg[k] < 0 && (int32_t)(now - slotNext[k]) >= 0 && g_nseg > 2) {
        int e;
        do e = random(0, g_nseg); while (e == slotEgg[1 - k] || e == lastEgg);
        slotEgg[k] = e; slotT0[k] = now;
      }
      if (slotEgg[k] >= 0) {
        float ph = (now - slotT0[k]) / (float)g_breath;                   // 0..1
        float w = 0.5f + 0.5f * cosf(2 * PI * ph);                         // 1 → 0 → 1
        eggLvl[slotEgg[k]] = g_plo + (g_phi - g_plo) * w;
      }
    }
    bool flash = g_flashT0 && now - g_flashT0 < FLASH_MS;
    static uint32_t lastFlick = 0; static float flick[MAX_SEG];
    if (now - lastFlick > 90) { lastFlick = now; for (int e = 0; e < MAX_SEG; e++) flick[e] = random(0, 100) < 35 ? random(2, 9) / 100.0f : 0; }
    // F: синее семя — волна, потом темно, УФ на Пентаграмме
    if (!g_seed) {
      g_waveT0 = 0;
      if (g_uvSent) { g_uvSent = false; mqtt.publish(T_PENTA_CMD, "UV 0"); Serial.println(F("[WAVE] семя сняли — УФ выкл")); }
    } else if (hueBlue() && !g_waveT0) {
      g_waveT0 = now | 1; Serial.println(F("[WAVE] синее семя — волна"));
    }
    bool wave = g_seed && hueBlue() && g_waveT0;
    float U = g_waveMs / (float)(g_nseg + 2);             // шаг = разгон; гаснет 2U; всего (n-1)U + 3U
    for (int e = 0; e < g_nseg; e++) {
      float tg[3] = {0, 0, 0};
      if (wave) {
        float x = (now - g_waveT0) - e * U, env = 0;
        if (x > 0 && x < U)          env = smooth01(x / U);
        else if (x >= U && x < 3 * U) env = smooth01(1 - (x - U) / (2 * U));
        if (e == g_nseg - 1 && x >= U && env <= 0.8f && !g_uvSent) {
          g_uvSent = true; mqtt.publish(T_PENTA_CMD, "UV FADE 1000"); Serial.println(F("[WAVE] УФ плавно вкл"));
        }
        for (int c = 0; c < 3; c++) eggCur[e][c] = g_hue[c] * env * g_phi / 255.0f;   // волна — без сглаживания
        continue;
      }
      if (g_seed) {
        if (hasHue()) {                                         // E: цвет, дышат по два яйца
          float lvl = eggLvl[e] / 255.0f;
          for (int c = 0; c < 3; c++) tg[c] = g_hue[c] * lvl;
        } else if (e == 0) { for (int c = 0; c < 3; c++) tg[c] = EGG1_IDLE[c]; }   // A
        else tg[0] = IDLE_RED;
      } else if (hasHue() && e == 0) {                          // D: зовёт обратно
        float w = 0.5f - 0.5f * cosf(2 * PI * t / CALL_S);
        for (int c = 0; c < 3; c++) tg[c] = g_hue[c] * CALL_MAX * w;
      }
      for (int c = 0; c < 3; c++) eggCur[e][c] += (tg[c] - eggCur[e][c]) * 0.08f;   // ~0,25 с плавно
    }
    for (int i = 0; i < MAX_PIX; i++) {
      if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
      int e = segOf(i);
      float o[3] = {eggCur[e][0], eggCur[e][1], eggCur[e][2]};
      if (!g_seed && g_receiving && flick[e] > 0)               // C: слегка помигивают цветом ноты
        for (int c = 0; c < 3; c++) o[c] = max(o[c], g_noteRGB[c] * flick[e]);
      if (flash) for (int c = 0; c < 3; c++) o[c] = max(o[c], g_hue[c] * FLASH_LVL);
      strip.setPixelColor(i, (uint8_t)min(255.0f, o[0]), (uint8_t)min(255.0f, o[1]), (uint8_t)min(255.0f, o[2]));
    }
    ledShow();
    return;
  }
  float k = min(1.0f, (now - fadeT0) / (float)FADE_MS);
  k = k * k * (3 - 2 * k);
  for (int i = 0; i < 3; i++) cur[i] = from[i] + (target[i] - from[i]) * k;

  float t = now / 1000.0f;
  for (int i = 0; i < MAX_PIX; i++) {
    if (i >= g_n) { strip.setPixelColor(i, 0); continue; }
    int s = segOf(i);
    float w = 0.5f + 0.5f * sinf(2 * PI * t / segPeriod[s] + segPhase[s]);
    float lvl = (g_mode == M_WORK ? 255 : g_plo + (g_phi - g_plo) * w) / 255.0f;   // WORK — ровно g_work
    strip.setPixelColor(i, (uint8_t)(cur[0] * lvl), (uint8_t)(cur[1] * lvl), (uint8_t)(cur[2] * lvl));
  }
  ledShow();
}

static bool lit() {
  return g_mode == M_TEST || g_mode == M_DEMO || g_mode == M_TOUCH || cur[0] + cur[1] + cur[2] > 1 || target[0] + target[1] + target[2] > 0;
}

// ---------- ток зарядки ----------
static void calFinish() {
  float avg = g_calCnt ? g_calSum / g_calCnt : 0;
  char b[64];
  snprintf(b, sizeof(b), "CAL %s: %.0f..%.0f мА, ср %.0f", g_calKind == 1 ? "EMPTY" : "SEED", g_calMin, g_calMax, avg);
  if (g_calKind == 1) g_emptyMax = g_calMax; else g_seedMin = g_calMin;
  Serial.println(b); mqtt.publish(TOPIC_BASE "cal", b, 0, true);
  g_calKind = 0;
  if (g_emptyMax >= 0 && g_seedMin >= 0) {
    if (g_seedMin > g_emptyMax * 1.5f + 5) {                  // есть зазор — пороги в нём
      g_onMa  = g_emptyMax + (g_seedMin - g_emptyMax) * 0.5f;
      g_offMa = g_emptyMax + (g_seedMin - g_emptyMax) * 0.2f;
      prefs.putFloat("on", g_onMa); prefs.putFloat("off", g_offMa);
      snprintf(b, sizeof(b), "CAL OK: ON %.0f мА, OFF %.0f мА (пусто ≤%.0f, заряд ≥%.0f)", g_onMa, g_offMa, g_emptyMax, g_seedMin);
    } else {
      snprintf(b, sizeof(b), "CAL ПЛОХО: пусто до %.0f мА, заряд от %.0f — не разделить", g_emptyMax, g_seedMin);
    }
    Serial.println(b); mqtt.publish(TOPIC_BASE "cal", b, 0, true);
  }
}

static void shuntTick() {
  static uint32_t last = 0, aboveSince = 0, belowSince = 0, peakT = 0;
  static float sum = 0; static int n = 0;
  if (millis() - last < ADC_EVERY) return;
  last = millis();
  sum += analogReadMilliVolts(SHUNT_PIN);
  if (++n < AVG_N) return;
  float mv = sum / n - g_zeroMv;
  sum = 0; n = 0;
  g_ma = max(0.0f, mv / g_rShunt);
  if (millis() - peakT > 1000) { peakT = millis(); g_maPeak = 0; }
  g_maPeak = max(g_maPeak, g_ma);

  if (g_calKind) {
    g_calMin = min(g_calMin, g_ma); g_calMax = max(g_calMax, g_ma); g_calSum += g_ma; g_calCnt++;
    if (millis() - g_calT0 >= CAL_MS) calFinish();
  }

  bool was = g_seed;
  if (g_ma > g_onMa)  { belowSince = 0; if (!aboveSince) aboveSince = millis(); if (millis() - aboveSince >= ON_HOLD_MS)  g_seed = true; }
  else                aboveSince = 0;
  if (g_ma < g_offMa) { if (!belowSince) belowSince = millis(); if (millis() - belowSince >= OFF_HOLD_MS) g_seed = false; }
  else                belowSince = 0;
  if (g_seed != was) {
    Serial.printf("[BASE] семя %s (%.0f мА)\n", g_seed ? "ПОСТАВИЛИ" : "СНЯЛИ", g_ma);
    mqtt.publish(TOPIC_BASE "seed", g_seed ? "ON" : "OFF", 0, true);
    if (g_mode == M_AUTO) applyMode();
  }
}

static String infoLine() {
  char b[64];
  if (g_live) {
    snprintf(b, sizeof(b), "LIVE %.0f мА (пик %.0f) ON>%.0f OFF<%.0f семя %s", g_ma, g_maPeak, g_onMa, g_offMa, g_seed ? "ДА" : "нет");
    return b;
  }
  if (g_mode == M_TEST)      snprintf(b, sizeof(b), "TEST %c %s %dpx t0h%d t1h%d %s", "RGB"[(millis() / 2000) % 3], g_order.c_str(), g_n, g_t0h, g_t1h, g_ledInfo.c_str());
  else if (g_mode == M_WORK) snprintf(b, sizeof(b), "WORK %d %s %dpx+%d", g_work, g_order.c_str(), g_n, g_lead);
  else if (g_mode == M_OFF)  snprintf(b, sizeof(b), "OFF");
  else if (g_mode == M_DEMO) snprintf(b, sizeof(b), "DEMO %d яиц", g_nseg);
  else if (g_mode == M_TOUCH) snprintf(b, sizeof(b), "TOUCHTEST %s", g_ptouch);
  else snprintf(b, sizeof(b), "SEED %s %u,%u,%u %.0fmA %s %d яиц %dpx", g_seed ? "ON" : "off", crystal[0], crystal[1], crystal[2],
                g_ma, g_order.c_str(), g_nseg, g_n);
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
  else if (k == "WORK") { if (a.length()) { g_work = constrain(a.toInt(), 0, 255); prefs.putInt("work", g_work); } g_mode = M_WORK; applyMode(); }
  else if (k == "OFF" && !a.length()) { g_mode = M_OFF; applyMode(); }
  else if (k == "TEST") { g_mode = M_TEST; }
  else if (k == "BREATH" && a.toInt() >= 500) { g_breath = a.toInt(); prefs.putInt("breath", g_breath); }
  else if (k == "DEMO") { g_mode = M_DEMO; }
  else if (k == "TOUCHTEST") { g_mode = M_TOUCH; }
  else if (k == "ORDER" && a.length() == 3) {
    g_order = a; prefs.putString("order", g_order);
    strip.updateType(orderType(g_order));
  }
  else if (k == "WAVE" && a.toInt() >= 500) { g_waveMs = a.toInt(); prefs.putInt("wave", g_waveMs); }
  else if (k == "REWAVE") { g_waveT0 = 0; g_uvSent = false; mqtt.publish(T_PENTA_CMD, "UV 0"); }   // ещё раз волну (семя стоит)
  else if (k == "LEADPCT" && a.length()) { g_leadPct = constrain(a.toInt(), 1, 100); prefs.putInt("leadpct", g_leadPct); }
  else if (k == "LORDER" && (a == "GRB" || a == "RGB")) { g_leadGrb = a == "GRB"; prefs.putBool("lgrb", g_leadGrb); }
  else if (k == "LEAD" && a.length()) { g_lead = constrain(a.toInt(), 0, 4); prefs.putInt("lead", g_lead); }
  else if (k == "N" && a.toInt() > 0)   { g_n = constrain(a.toInt(), 1, MAX_PIX); prefs.putInt("n", g_n); }
  else if (k == "EGGS") {                                     // EGGS 7 14 22 30 37 45 — концы яиц
    int v[MAX_SEG], n = 0; const char* q = a.c_str();
    while (*q && n < MAX_SEG) { while (*q == ' ' || *q == ',') q++; if (!*q) break; v[n++] = atoi(q); while (*q && *q != ' ' && *q != ',') q++; }
    bool ok = n > 0;
    for (int i = 0; i < n && ok; i++) ok = v[i] > (i ? v[i - 1] : 0) && v[i] <= MAX_PIX;
    if (ok) {
      g_nseg = n; memcpy(g_segEnd, v, n * sizeof(int)); g_n = v[n - 1];
      prefs.putBytes("eggs", g_segEnd, sizeof(g_segEnd)); prefs.putInt("neggs", g_nseg); prefs.putInt("n", g_n);
    }
  }
  else if (k == "LIVE")                 g_live = a.toInt() > 0;
  else if (k == "T0H" && a.toInt() >= 1 && a.toInt() < g_t1h) { g_t0h = a.toInt(); prefs.putInt("t0h50", g_t0h); ledEncoder(); }
  else if (k == "T1H" && a.toInt() > g_t0h && a.toInt() <= LED_BIT - 4) { g_t1h = a.toInt(); prefs.putInt("t1h50", g_t1h); ledEncoder(); }
  else if (k == "NOWIFI") {                                   // N с без Wi-Fi, лента в TEST, потом перезагрузка
    int sec = constrain(a.length() ? a.toInt() : 30, 5, 120);
    Serial.printf("[LED] Wi-Fi выключен на %d с, TEST — смотри мигает ли\n", sec);
    mqtt.publish(TOPIC_BASE "info", ("NOWIFI " + String(sec) + " с, потом перезагрузка").c_str());
    mqtt.loop(); delay(200);
    g_mode = M_TEST;
    WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
    g_noWifiUntil = millis() + sec * 1000UL;
  }
  else if (k == "PULSE") {                                    // PULSE lo hi [rate]
    int lo, hi; float rt = g_rate;
    int n = sscanf(a.c_str(), "%d %d %f", &lo, &hi, &rt);
    if (n >= 2 && lo >= 0 && hi <= 255 && lo <= hi && rt > 0) {
      g_plo = lo; g_phi = hi; g_rate = rt;
      prefs.putInt("plo", g_plo); prefs.putInt("phi", g_phi); prefs.putFloat("prate", g_rate);
      for (int i = 0; i < MAX_SEG; i++) segPeriod[i] = pulsePeriod(i);
    }
  }
  else if (k == "LOW" && a.length())    { g_low = constrain(a.toInt(), 0, 100); prefs.putInt("low", g_low); if (g_mode == M_AUTO) applyMode(); }
  else if (k == "CAL" && (a == "EMPTY" || a == "SEED")) {
    g_calKind = a == "EMPTY" ? 1 : 2; g_calT0 = millis();
    g_calMin = 1e9; g_calMax = 0; g_calSum = 0; g_calCnt = 0;
    mqtt.publish(TOPIC_BASE "cal", ("CAL " + a + ": меряю 5 с...").c_str(), 0, true);
  }
  else if (k == "ON"  && a.toFloat() > 0)  { g_onMa = a.toFloat();   prefs.putFloat("on", g_onMa); }
  else if (k == "OFF" && a.length())       { g_offMa = a.toFloat();  prefs.putFloat("off", g_offMa); }
  else if (k == "R"   && a.toFloat() > 0)  { g_rShunt = a.toFloat(); prefs.putFloat("r", g_rShunt); }
  else if (k == "ZERO") {                                     // смещение АЦП — при пустой зарядке
    float sum = 0;
    for (int i = 0; i < 100; i++) { sum += analogReadMilliVolts(SHUNT_PIN); delay(5); }
    g_zeroMv = sum / 100; prefs.putFloat("zero", g_zeroMv);
    Serial.printf("[BASE] ноль АЦП %.1f мВ\n", g_zeroMv);
  }
  else { Serial.println(F("? AUTO, WORK, OFF, TEST, ORDER, N, SEG, LIVE 0|1, CAL EMPTY|SEED, ON мА, OFF мА, R Ом, ZERO")); return; }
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
  if (g_noWifiUntil) return;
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
  g_low   = prefs.getInt("low", g_low);
  g_work  = prefs.getInt("work", g_work);
  g_lead  = prefs.getInt("lead", g_lead);
  g_leadPct = prefs.getInt("leadpct", g_leadPct);
  g_leadGrb = prefs.getBool("lgrb", g_leadGrb);
  g_waveMs = prefs.getInt("wave", g_waveMs);
  if (prefs.getInt("neggs", 0) > 0) {
    g_nseg = prefs.getInt("neggs", g_nseg);
    prefs.getBytes("eggs", g_segEnd, sizeof(g_segEnd));
  } else {
    g_n = g_segEnd[g_nseg - 1];                               // первый запуск с яйцами — старый N 50 не берём
    prefs.putInt("n", g_n);
  }
  g_order = prefs.getString("order", g_order);
  g_onMa   = prefs.getFloat("on", g_onMa);
  g_offMa  = prefs.getFloat("off", g_offMa);
  g_rShunt = prefs.getFloat("r", g_rShunt);
  g_zeroMv = prefs.getFloat("zero", g_zeroMv);
#ifndef LIGHT_ONLY
  analogSetPinAttenuation(SHUNT_PIN, ADC_6db);             // 0..~1,3 В: 3 Ом × 300 мА = 0,9 В
#endif

  randomSeed(esp_random());
  g_plo  = prefs.getInt("plo", g_plo);
  g_breath = prefs.getInt("breath", g_breath);
  g_phi  = prefs.getInt("phi", g_phi);
  g_rate = prefs.getFloat("prate", g_rate);
  for (int s = 0; s < MAX_SEG; s++) {
    segPeriod[s] = pulsePeriod(s);
    segPhase[s]  = random(0, 6284) / 1000.0f;             // 0..2π
  }

  strip.updateType(orderType(g_order));
  strip.begin();
  strip.clear();
  g_t0h = prefs.getInt("t0h50", g_t0h);
  g_t1h = prefs.getInt("t1h50", g_t1h);
#ifdef OUT_LGT
  Serial1.begin(LGT_BAUD, SERIAL_8N1, -1, LED_PIN);           // только TX на GPIO3
  g_ledInfo = "lgt";
#else
  ledInit();
#endif
  ledShow();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { strip.clear(); ledShow(); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.subscribe("quest/chronomage/pentagram/touch", [](const char* t, const char* p) {
    if (strlen(p) == 6) { memcpy(g_ptouch, p, 6); }
  });
  mqtt.subscribe(T_CRYSTAL, [](const char* t, const char* p) { pendingColor = p; });
  mqtt.subscribe(T_HUE, [](const char* t, const char* p) {
    uint8_t h[3] = {0, 0, 0}; parseRGB(p, h);
    bool fresh = h[0] + h[1] + h[2] > 0 && memcmp(h, g_hue, 3) != 0;
    memcpy(g_hue, h, 3);
    if (fresh && !g_seed) g_flashT0 = millis();               // семя приняло цвет — вспышка
    Serial.printf("[BASE] семя держит %u,%u,%u\n", h[0], h[1], h[2]);
  });
  mqtt.subscribe(T_PHASE, [](const char* t, const char* p) {
    String s = p;
    g_receiving = s.startsWith("NOTE");
    static const char* N[] = {"RED", "GREEN", "BLUE", "WHITE"};
    static const uint8_t C[4][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 255}};
    for (int i = 0; i < 4; i++) if (s.endsWith(N[i])) memcpy(g_noteRGB, C[i], 3);
  });
#ifdef LIGHT_ONLY
  mqtt.subscribe(T_PRESENCE, [](const char* t, const char* p) {
    bool on = String(p) == "ON";
    if (on == g_seed) return;
    g_seed = on;
    Serial.printf("[LIGHT] семя %s (от базы)\n", on ? "на зарядке" : "сняли");
    if (g_mode == M_AUTO) applyMode();
  });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Auto:"  TOPIC_BASE "cmd:AUTO|"
      "Work:"  TOPIC_BASE "cmd:WORK|"
      "Touch test:" TOPIC_BASE "cmd:TOUCHTEST|"
      "Off:"   TOPIC_BASE "cmd:OFF|"
      "Test:"  TOPIC_BASE "cmd:TEST|"
      "Demo:"  TOPIC_BASE "cmd:DEMO|"
      "GRB:"   TOPIC_BASE "cmd:ORDER GRB|"
      "RGB:"   TOPIC_BASE "cmd:ORDER RGB|"
      "BRG:"   TOPIC_BASE "cmd:ORDER BRG|"
      "NoWiFi 30s:" TOPIC_BASE "cmd:NOWIFI 30", 0, true);
  };
#else
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "seed", g_seed ? "ON" : "OFF", 0, true);
    mqtt.publish(TOPIC_BASE "buttons",
      "Auto:"  TOPIC_BASE "cmd:AUTO|"
      "Work:"  TOPIC_BASE "cmd:WORK|"
      "Touch test:" TOPIC_BASE "cmd:TOUCHTEST|"
      "Off:"   TOPIC_BASE "cmd:OFF|"
      "Test:"  TOPIC_BASE "cmd:TEST|"
      "Demo:"  TOPIC_BASE "cmd:DEMO|"
      "Live:"  TOPIC_BASE "cmd:LIVE 1|"
      "Cal empty:" TOPIC_BASE "cmd:CAL EMPTY|"
      "Cal seed:"  TOPIC_BASE "cmd:CAL SEED|"
      "Rewave:" TOPIC_BASE "cmd:REWAVE|"
      "GRB:"   TOPIC_BASE "cmd:ORDER GRB|"
      "RGB:"   TOPIC_BASE "cmd:ORDER RGB|"
      "BRG:"   TOPIC_BASE "cmd:ORDER BRG|"
      "NoWiFi 30s:" TOPIC_BASE "cmd:NOWIFI 30", 0, true);
  };
#endif
  mqtt.begin();
}

void loop() {
  if (g_noWifiUntil) {                                        // тест без Wi-Fi: только лента
    if ((int32_t)(millis() - g_noWifiUntil) > 0) { Serial.println(F("[LED] тест окончен — перезагрузка")); delay(100); ESP.restart(); }
    static uint32_t lf = 0;
    if (millis() - lf >= FRAME_MS) { lf = millis(); frame(); }
    if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
    return;
  }
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (pendingCmd.length())   { String c = pendingCmd;   pendingCmd = "";   handleCmd(c); }
  if (pendingColor.length()) { String c = pendingColor; pendingColor = ""; onCrystal(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));

#ifndef LIGHT_ONLY
  shuntTick();
#endif
  static uint32_t lastFrame = 0;
  if (millis() - lastFrame >= FRAME_MS) { lastFrame = millis(); frame(); }

  static uint32_t lastPub = 0, lastRssi = 0;
  if (millis() - lastPub >= (g_live ? 250 : 1000)) {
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

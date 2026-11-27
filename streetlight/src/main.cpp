/*
 * УЛИЧНЫЙ СВЕТ — «огненный фонарь». ESP32-C3 SuperMini + матрица/лента WS2812.
 * Эффект — «Огонь» из GyverLamp (AlexGyver): нижняя половина (8..40 строк) — пламя (маски яркости/оттенка,
 * плавная прокрутка вверх случайной нижней строки), выше — искры, улетающие вверх.
 *
 * Подключение: DIN светодиодов → GPIO3 (через резистор 220–470 Ом), GND платы = GND блока питания светодиодов.
 * Раскладка по умолчанию — лента спиралью вокруг цилиндра, начало СВЕРХУ (FLIP 1), без змейки.
 * Меняется командой с хаба / из монитора порта (UART 115200, USB) и запоминается сразу:
 *   N n      — всего светодиодов (≤ 600), витков = n / W с округлением вверх
 *   W n      — светодиодов на одном витке
 *   SIZE w h — то же парой (N = w*h), ZIG 0|1 — змейка, VERT 0|1 — лента идёт столбцами,
 *   FLIP 0|1 — 1: светодиод 0 наверху.
 *   MAP ...  — разметка камерой (map_scan.py): MAP ALL | MAP BIT k [INV] | MAP PIX i | MAP COL x | MAP ROW y | MAP V n | MAP OFF
 *   GEO 0|1  — 1: экран 16 x витки по снятой камерой геометрии (GEO_CROSS), 0: старая раскладка N/W
 *   TEST     — режим подсчёта (повторно — назад к огню): 0-й зелёный, каждый 10-й красный, каждый 50-й синий,
 *              последний (N-1) жёлтый, остальные тускло-белые. Подбираешь N, пока жёлтый не встанет на последний диод.
 *   ?        — текущие настройки.
 *
 * Хаб: quest/power/streetlight/  (вкладка «Power» → «уличный свет»)
 *   state   — ON / OFF
 *   info    — «ON 255 радуга h65 b70 | 320/11v | rst питание»  (N/на витке, v — начало сверху; rst — причина перезагрузки)
 *   buttons — Вкл / Выкл / Ярче / Тусклее / Цвет ▶ (по кругу) / Огонь / Синий
 *   cmd     — ON, OFF, TOGGLE, BRI n (1..255), BRI+, BRI-, HUE n (оттенок 0..40), SPEED n (мс на кадр),
 *             N n, W n, SIZE w h, ZIG 0|1, VERT 0|1, FLIP 0|1, TEST,
 *             MA n — предел тока ленты в мА (0 — нет), на хабе в info оценка тока «2.3A», «*» — предел включён
 *             FIRE n — высота пламени в % (65), BODY n — затухание кверху в % (70, меньше — плотнее),
 *             MODE n|+ — вариант: 0 огонь, 1 синий, 2 зелёный, 3 фиолет, 4 адский, 5 радуга (по умолчанию),
 *               6 огонёк — статичная 8-битная картинка (SPRITE), нужна геометрия GEO 1,
 *               7 мячик — один яркий мячик скачет по кругу трубки,
 *               8 мышь — летучая мышь машет крыльями и летает по кругу,
 *               9 тень — выворотка: трубка переливается радугой, мышь тёмная (глаза светятся)
 * Включено/выключено и настройки хранятся в NVS — после пропадания питания фонарь вернётся как был.
 * Wi-Fi weasgley, OTA streetlight / chrono, автооткат (правило ~/.claude/CLAUDE.md).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"
#include "esp_system.h"

#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "streetlight"
#define TOPIC_BASE   "quest/power/streetlight/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define LED_PIN   3
#define MAX_LEDS  600
#define MAX_W     64
#define FIRE_ROWS 8          // минимальная высота пламени (как в GyverLamp), выше — искры
#define MAX_FIRE  40         // пламя = FIRE % высоты, но 8..40 строк
#define SPARKLES  1
#define FADE_MS   1500       // плавное включение/выключение

Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
PicoMQTT::Client  mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Preferences       prefs;

// --- настройки (NVS) ---
static bool    g_on    = true;
static uint8_t g_bri   = 255;
static uint8_t g_hue   = 0;     // сдвиг оттенка: 0 — красно-оранжевый, ~20 — оранжево-жёлтый
static uint8_t g_speed = 20;    // мс на кадр
static uint16_t g_n = 320;      // всего светодиодов
static uint8_t  g_w = 11;       // на витке
static uint16_t g_h = 28;       // витков (из N и W)
static bool    g_zig = false, g_vert = false, g_flip = true;
static bool    g_test = false;
static uint8_t g_fire = 65;      // высота пламени, % от высоты фонаря (FIRE n)
static uint8_t g_body = 70;      // сила затухания кверху, % от маски Гайвера (BODY n, меньше — «мяснее»)
static uint8_t g_mode = 5;       // вариант огня (MODE), 5 — радуга

static uint32_t fb[MAX_LEDS + MAX_W];   // кадр в полной яркости, индекс y*W+x (y=0 — низ)
static uint8_t  matrixValue[MAX_FIRE][MAX_W];
static int      g_fh = FIRE_ROWS;   // высота пламени в строках
static uint8_t  line_[MAX_W];
static int      pcnt = 0;
static float    g_level = 0;    // текущая общая яркость 0..255 (плавно идёт к цели)

static String g_pendingCmd;
static const char* g_rst = "?";     // причина последней перезагрузки (видно на хабе)

static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "питание";
    case ESP_RST_BROWNOUT: return "ПРОСАДКА";
    case ESP_RST_PANIC:    return "СБОЙ";
    case ESP_RST_INT_WDT:  case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "ЗАВИС";
    case ESP_RST_SW:       return "прошивка";
    case ESP_RST_USB:      return "usb";
    default:               return "другое";
  }
}
static bool   g_dirty = true;

// ===== маски пламени из GyverLamp (повторяются каждые 16 столбцов) =====
static const uint8_t valueMask[8][16] = {
  {32 , 0  , 0  , 0  , 0  , 0  , 0  , 32 , 32 , 0  , 0  , 0  , 0  , 0  , 0  , 32 },
  {64 , 0  , 0  , 0  , 0  , 0  , 0  , 64 , 64 , 0  , 0  , 0  , 0  , 0  , 0  , 64 },
  {96 , 32 , 0  , 0  , 0  , 0  , 32 , 96 , 96 , 32 , 0  , 0  , 0  , 0  , 32 , 96 },
  {128, 64 , 32 , 0  , 0  , 32 , 64 , 128, 128, 64 , 32 , 0  , 0  , 32 , 64 , 128},
  {160, 96 , 64 , 32 , 32 , 64 , 96 , 160, 160, 96 , 64 , 32 , 32 , 64 , 96 , 160},
  {192, 128, 96 , 64 , 64 , 96 , 128, 192, 192, 128, 96 , 64 , 64 , 96 , 128, 192},
  {255, 160, 128, 96 , 96 , 128, 160, 255, 255, 160, 128, 96 , 96 , 128, 160, 255},
  {255, 192, 160, 128, 128, 160, 192, 255, 255, 192, 160, 128, 128, 160, 192, 255}
};
static const uint8_t hueMask[8][16] = {
  {1 , 11, 19, 25, 25, 22, 11, 1 , 1 , 11, 19, 25, 25, 22, 11, 1 },
  {1 , 8 , 13, 19, 25, 19, 8 , 1 , 1 , 8 , 13, 19, 25, 19, 8 , 1 },
  {1 , 8 , 13, 16, 19, 16, 8 , 1 , 1 , 8 , 13, 16, 19, 16, 8 , 1 },
  {1 , 5 , 11, 13, 13, 13, 5 , 1 , 1 , 5 , 11, 13, 13, 13, 5 , 1 },
  {1 , 5 , 11, 11, 11, 11, 5 , 1 , 1 , 5 , 11, 11, 11, 11, 5 , 1 },
  {0 , 1 , 5 , 8 , 8 , 5 , 1 , 0 , 0 , 1 , 5 , 8 , 8 , 5 , 1 , 0 },
  {0 , 0 , 1 , 5 , 5 , 1 , 0 , 0 , 0 , 0 , 1 , 5 , 5 , 1 , 0 , 0 },
  {0 , 0 , 0 , 1 , 1 , 0 , 0 , 0 , 0 , 0 , 0 , 1 , 1 , 0 , 0 , 0 }
};

static inline uint16_t nLeds() { return g_n; }

// оттенок в шкале FastLED (32 — оранжевый, 64 — жёлтый, 128 — голубой, 160 — синий) → 16-битный оттенок Adafruit
static uint32_t hsv(uint8_t h, uint8_t sat, uint8_t v) {
  uint16_t h16 = h <= 64 ? (uint16_t)(h * 171) : (uint16_t)(h * 256);
  return Adafruit_NeoPixel::ColorHSV(h16, sat, v);
}

// варианты огня: 0 классика, 1 синий магический, 2 зелёный ведьмин, 3 фиолетовый, 4 адский багровый, 5 радужный
#define N_MODES 10
static const char* MODE_NAME[N_MODES] = {"огонь", "синий", "зелёный", "фиолет", "адский", "радуга", "огонёк", "мячик", "мышь", "тень"};
struct Pal { int16_t edge; int8_t core; uint8_t white; uint8_t spark; uint8_t drift; };
// edge — оттенок края (шкала FastLED), core — сдвиг оттенка к сердцевине на единицу hueMask (x0.1),
// white — с какой яркости точка начинает выцветать в белый (0 — никогда), spark — оттенок особых искр, drift — размах «дыхания» оттенка
static const Pal PAL[N_MODES] = {
  {  0,  10,   0,   0,  0},   // классика GyverLamp: красный → оранжево-жёлтый
  {168,  -8, 245, 195,  8},   // насыщенный синий край → лазурная сердцевина, белые только пики, фиолетовые искры
  {100, -12, 230,  64,  8},   // изумрудный край → жёлто-зелёная сердцевина, жёлтые искры
  {195,  12, 230, 160, 10},   // фиолетовый край → розово-малиновая сердцевина, синие искры
  {240,   6,   0,  20,  6},   // малиново-багровый край → тёмно-красная сердцевина, оранжевые искры
  {  0,  -8,   0,   0,  0},   // радуга: весь огонь медленно проходит по кругу цветов
  {  0,   0,   0,   0,  0},   // огонёк — свой рисунок (spriteTick)
  {  0,   0,   0,   0,  0},   // мячик — fliesTick
  {  0,   0,   0,   0,  0},   // мышь — batTick
  {  0,   0,   0,   0,  0},   // тень — batTick(inv)
};

static int16_t g_driftNow = 0;
static void driftTick() {
  static uint32_t lastT = 0;
  if (millis() - lastT < 50) return;
  lastT = millis();
  if (g_mode == 5) g_driftNow = (millis() / 60) % 256;
  else g_driftNow = (int16_t)(PAL[g_mode].drift * sinf(millis() / 2200.0f));
}

// цвет точки пламени: mask — «жар» из hueMask (0 — край, 25 — сердцевина)
static uint32_t flameColor(uint8_t mask, uint8_t v) {
  const Pal& p = PAL[g_mode];
  uint8_t h = (uint8_t)(p.edge + g_hue + g_driftNow + mask * p.core / 10);
  uint8_t sat = (p.white && v > p.white) ? 255 - (v - p.white) * 3 : 255;
  return hsv(h, sat, v);
}

static void generateLine() { for (uint8_t x = 0; x < g_w; x++) line_[x] = random(110, 255); }   // у Гайвера 64..255

static void shiftUp() {
  for (int y = g_fh - 1; y > 0; y--)
    for (uint8_t x = 0; x < g_w; x++) matrixValue[y][x] = matrixValue[y - 1][x];
  for (uint8_t x = 0; x < g_w; x++) matrixValue[0][x] = line_[x];
}

static uint32_t sparkColor(uint32_t below) {
  if (g_mode == 0 || g_mode == 5 || random(0, 3)) return below;
  uint8_t v = max((below >> 16) & 0xFF, max((below >> 8) & 0xFF, below & 0xFF));
  return hsv(PAL[g_mode].spark + random(0, 20), 140, max<uint8_t>(v, 120));   // особая искра
}

static void drawFrame() {
  for (int y = g_h - 1; y > 0; y--) {
    for (int x = 0; x < g_w; x++) {
      uint8_t mx = x % 16, my = y * 8 / g_fh;   // маски растянуты на высоту пламени
      if (y < g_fh) {
        int v = ((100 - pcnt) * matrixValue[y][x] + pcnt * matrixValue[y - 1][x]) / 100 - valueMask[my][mx] * g_body / 100;
        fb[y * g_w + x] = flameColor(hueMask[my][mx], (uint8_t)max(0, v));
      } else if (y == g_fh && SPARKLES) {
        uint32_t below = fb[(y - 1) * g_w + x];
        fb[y * g_w + x] = (random(0, 20) == 0 && below) ? sparkColor(below) : 0;
      } else if (SPARKLES) {
        fb[y * g_w + x] = fb[(y - 1) * g_w + x];
      }
    }
  }
  for (int x = 0; x < g_w; x++) {
    uint8_t v = ((100 - pcnt) * matrixValue[0][x] + pcnt * line_[x]) / 100;
    fb[x] = flameColor(hueMask[0][x % 16], v);
  }
}

// ===== MODE 6 «огонёк»: статичная 8-битная картинка, один светодиод = одна клетка =====
// Рисунки как их видно снаружи, слева направо; низ рисунка — на ряду SPR_Y (0 — нижний виток).
// . пусто  R красный контур  O оранжевый  Y жёлтый  K чёрный (глаза, рот — просто погашено)
// Трубка рассеивает свет: тёмные детали на ярком пропадают, а яркие на тёмном читаются.
// Поэтому тело тусклое (r/o/y — строчные = тусклые), глаза яркие (W).
static const char* SPRITE_FRONT[] = {    // спереди: тусклый огонёк с яркими глазами
  "...r...",
  "..rr...",
  "..ror..",
  ".rorr..",
  ".royor.",
  "royyyor",
  "ryWyWyr",
  "ryWyWyr",
  "ryyyyyr",
  "royyyor",
  ".rooor.",
  "..rrr..",
};
static const char* SPRITE_BACK[] = {     // сзади: только глаза в темноте
  "W.W",
  "W.W",
};
struct SprDef { const char* const* rows; int h; int cx; int y; };   // cx — столбец середины, y — ряд низа
static const SprDef SPRITES[] = {
  {SPRITE_FRONT, sizeof(SPRITE_FRONT) / sizeof(SPRITE_FRONT[0]), 0, 1},
  {SPRITE_BACK,  sizeof(SPRITE_BACK) / sizeof(SPRITE_BACK[0]),   8, 9},   // 8 из 16 — ровно сзади
};

static uint32_t sprColor(char c) {
  switch (c) {
    case 'R': return 0xFF1000;
    case 'O': return 0xFF6000;
    case 'Y': return 0xFFD000;
    case 'W': return 0xFFFFFF;            // глаза — полная яркость
    case 'r': return 0x280200;            // тусклое тело (~1/6)
    case 'o': return 0x2C0E00;
    case 'y': return 0x2C2000;
    default:  return 0;
  }
}

static void spriteTick() {
  for (int i = 0; i < g_w * g_h; i++) fb[i] = 0;
  for (const SprDef& d : SPRITES)
    for (int r = 0; r < d.h; r++) {
      int y = d.y + (d.h - 1 - r);
      if (y < 0 || y >= g_h) continue;
      int w = strlen(d.rows[r]);
      for (int c = 0; c < w; c++) {
        int x = ((d.cx + w / 2 - c) % g_w + g_w) % g_w;   // номера столбцов растут влево (если смотреть на рисунок)
        if (d.rows[r][c] != '.') fb[y * g_w + x] = sprColor(d.rows[r][c]);
      }
    }
}

// ===== MODE 7 «мячик» =====
static float acc[(MAX_LEDS + MAX_W) * 3];       // накопитель с затуханием — отсюда хвост
static bool  fliesInit = false;
static inline float frnd() { return (float)random(0, 10000) / 10000.0f; }

// MODE 7: ОДИН мячик скачет по кругу трубки. Тёмный фон, короткий хвост, цвет медленно меняется.
static void fliesTick() {
  uint32_t now = millis();
  static uint32_t last = now;
  float dt = (now - last) / 1000.0f; if (dt > 0.1f) dt = 0.1f; last = now;
  int n = g_w * g_h;
  static float bx = 0, vx = 3.5f, vxT = 3.5f, by = 0, vy = 0, hop = 7;
  static uint32_t nextChange = 0;
  if (!fliesInit) { memset(acc, 0, sizeof(acc)); by = 0; vy = 0; fliesInit = true; }
  float fade = expf(-dt * 12.0f);                     // хвост ~0.1 с
  for (int i = 0; i < n * 3; i++) acc[i] *= fade;

  if (now >= nextChange) {                            // характер: то бежит, то прыгает на месте, то обратно
    int r = random(0, 10);
    if (r < 2)      { vxT = 0;  hop = 11; }           // стоп, высокие прыжки
    else if (r < 4) { vxT = vx > 0 ? -3.5f : 3.5f; hop = 7; }
    else            { vxT = (vx >= 0 ? 1 : -1) * (2.5f + frnd() * 3); hop = 5 + frnd() * 4; }
    nextChange = now + 2500 + random(0, 3500);
  }
  vx += (vxT - vx) * fminf(1, dt * 2);
  bx += vx * dt; if (bx >= g_w) bx -= g_w; if (bx < 0) bx += g_w;
  vy -= 40 * dt; by += vy * dt;                       // подпрыгивает от нижнего витка
  if (by <= 0) { by = 0; vy = sqrtf(2 * 40 * hop); }
  float y = 0.6f + by;
  uint16_t hue = (uint16_t)(now * 4);                 // цвет медленно по кругу (~16 с)
  uint32_t c = Adafruit_NeoPixel::ColorHSV(hue, 200, 255);
  uint8_t r = c >> 16, g = c >> 8, b = c;
  for (int dy = -1; dy <= 1; dy++)
    for (int dx = -1; dx <= 1; dx++) {
      int yy = (int)floorf(y + 0.5f) + dy; if (yy < 0 || yy >= g_h) continue;
      int xx = (int)floorf(bx + 0.5f) + dx;
      float k = (dx == 0 && dy == 0) ? 1.0f : (dx == 0 || dy == 0) ? 0.18f : 0.0f;   // яркое ядро + тонкий ореол
      if (k <= 0) continue;
      xx = ((xx % g_w) + g_w) % g_w;
      float* p = &acc[(yy * g_w + xx) * 3];
      p[0] = fmaxf(p[0], r * k); p[1] = fmaxf(p[1], g * k); p[2] = fmaxf(p[2], b * k);
    }
  for (int i = 0; i < n; i++)
    fb[i] = ((uint32_t)acc[i * 3] << 16) | ((uint32_t)acc[i * 3 + 1] << 8) | (uint32_t)acc[i * 3 + 2];
}

// ===== MODE 8 «мышь»: летучая мышь машет крыльями и летает по кругу. Узнаётся по взмахам. =====
// B тело, W крыло, E глаз. Кадры 11 шириной, выровнены по ряду глаз (BAT_EYE[кадр]); рисуются с поворотом (крен).
static const char* BAT_UP[]   = {"W.........W", "WW.......WW", "WWW.B.B.WWW", ".WWWEBEWWW.", "...WBBBW...", "....BBB....", ".....B....."};
static const char* BAT_MID[]  = {"....B.B....", "WWWWEBEWWWW", "WWWWBBBWWWW", "W.W.BBB.W.W", ".....B....."};
static const char* BAT_DOWN[] = {"....B.B....", "...WEBEW...", "..WWBBBWW..", ".WWW.B.WWW.", "WW.......WW", "W.........W"};
static const char* const* BAT_F[4] = {BAT_UP, BAT_MID, BAT_DOWN, BAT_MID};
static const uint8_t BAT_H[4] = {7, 5, 6, 5}, BAT_EYE[4] = {3, 1, 1, 1};
#define BAT_W 11

static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }

static void batTick(bool inv) {
  uint32_t now = millis();
  static uint32_t last = now;
  float dt = (now - last) / 1000.0f; if (dt > 0.1f) dt = 0.1f; last = now;
  static float bx = 0, vx = 3.0f, vxT = 3.0f, yc = 9, vy = 0, yT = 9, ang = 0;
  static uint32_t nextTurn = 0, nextY = 0;
  if (now >= nextTurn) {
    vxT = (random(0, 5) == 0 ? -1 : 1) * (vx >= 0 ? 1 : -1) * (2.0f + frnd() * 2.0f);
    nextTurn = now + 3000 + random(0, 3000);
  }
  if (now >= nextY) { yT = 5 + frnd() * (g_h - 10); nextY = now + 1200 + random(0, 1300); }   // наискосок вверх-вниз
  vx += (vxT - vx) * fminf(1, dt * 1.5f);
  bx += vx * dt; if (bx >= g_w) bx -= g_w; if (bx < 0) bx += g_w;
  vy += (clampf((yT - yc) * 1.5f, -4, 4) - vy) * fminf(1, dt * 3);
  yc += vy * dt;
  // крен: вперёд по ходу (~25°) + сильнее на подъёме/спуске. Столбцы растут влево, поэтому «вправо» = vx < 0.
  float dir = vx < 0 ? 1.0f : -1.0f;
  float angT = clampf(dir * 0.45f - dir * vy * 0.12f, -0.8f, 0.8f);
  ang += (angT - ang) * fminf(1, dt * 4);
  float ca = cosf(ang), sa = sinf(ang);

  int f = (now / 110) % 4;                            // взмах ~0.45 с
  float bob = (f == 2) ? 0.6f : (f == 0) ? -0.4f : 0;
  float ey = yc + bob;
  if (inv) {                                           // выворотка: всё переливается, мышь — тень
    for (int y = 0; y < g_h; y++)
      for (int x = 0; x < g_w; x++)
        fb[y * g_w + x] = Adafruit_NeoPixel::ColorHSV((uint16_t)(now * 6 + x * 4096 + y * 1500), 230, 200);
  } else for (int i = 0; i < g_w * g_h; i++) fb[i] = 0;
  const char* const* rows = BAT_F[f];
  int H = BAT_H[f], E = BAT_EYE[f];
  for (int y = (int)ey - 8; y <= (int)ey + 8; y++) {
    if (y < 0 || y >= g_h) continue;
    for (int dxi = -7; dxi <= 7; dxi++) {
      float dx = dxi + (floorf(bx + 0.5f) - bx);       // смещение клетки от центра мыши
      float u = -dx, v = y - ey;                        // u — вправо, v — вверх (как смотрим)
      float su = u * ca + v * sa, sv = -u * sa + v * ca; // поворот обратно в рисунок
      int c = (int)floorf(BAT_W / 2 + su + 0.5f), r = (int)floorf(E - sv + 0.5f);
      if (c < 0 || c >= BAT_W || r < 0 || r >= H) continue;
      char ch = rows[r][c];
      if (ch == '.') continue;
      int x = (((int)floorf(bx + 0.5f) + dxi) % g_w + g_w) % g_w;
      if (inv) fb[y * g_w + x] = ch == 'E' ? 0xFFFFFF : 0;
      else fb[y * g_w + x] = ch == 'E' ? 0xFFD000 : ch == 'B' ? 0x8C28FF : 0x5014C8;
    }
  }
}

static void fireTick() {
  driftTick();
  if (pcnt >= 100) { shiftUp(); generateLine(); pcnt = 0; }
  drawFrame();
  pcnt += 30;
}

// ===== геометрия, снятая камерой (map_scan.py + map_fit.py) =====
// Номера светодиодов (дробные), которые смотрят ровно «вперёд», по виткам сверху вниз. Витки неравные:
// фонарь книзу шире (16.5 → 18.9 на виток). Между соседними — угол растёт равномерно.
static const float GEO_CROSS[] = {8.8, 25.3, 41.8, 58.4, 75.1, 91.8, 108.4, 124.9, 141.5, 158.4,
                                  175.1, 192.6, 210.9, 229.8, 248.6, 267.1, 285.6, 304.1};
#define GEO_NC (sizeof(GEO_CROSS) / sizeof(GEO_CROSS[0]))
#define GEO_W  16                     // точек по кругу у виртуального экрана
static bool    g_geo = true;          // GEO 1 — рисовать по снятой геометрии, GEO 0 — по N/W
static uint8_t geoX[MAX_LEDS], geoY[MAX_LEDS];   // для каждого светодиода — точка экрана (y=0 — низ)

// «номер витка» светодиода: целое — перед цилиндра, дробная часть — доля оборота
static float geoTurn(float i) {
  int k = 0;
  if (i < GEO_CROSS[0]) k = 0;
  else if (i >= GEO_CROSS[GEO_NC - 1]) k = GEO_NC - 2;
  else while (k < (int)GEO_NC - 2 && i >= GEO_CROSS[k + 1]) k++;
  return k + (i - GEO_CROSS[k]) / (GEO_CROSS[k + 1] - GEO_CROSS[k]);
}

// ряд светодиода = ближайший «перед» (round), чтобы шов спирали ушёл назад, а не резал картинку спереди
static int geoRows() {                // сколько рядов у экрана при текущем N
  return (int)floorf(geoTurn(g_n - 1) + 0.5f) - (int)floorf(geoTurn(0) + 0.5f) + 1;
}

static void geoBuild() {
  int top = (int)floorf(geoTurn(0) + 0.5f);
  for (uint16_t i = 0; i < g_n; i++) {
    float t = geoTurn(i);
    float rt = floorf(t + 0.5f);
    int row = (int)rt - top;                          // 0 — верхний ряд
    float u = t - rt;                                 // -0.5..0.5, 0 — перед
    geoX[i] = (uint8_t)(((int)floorf(u * GEO_W + 0.5f) % GEO_W + GEO_W) % GEO_W);
    geoY[i] = (uint8_t)(g_h - 1 - row);
  }
}

// логическая точка (x, y снизу) → номер светодиода
static uint16_t pixIndex(int x, int y) {
  if (g_flip) y = g_h - 1 - y;
  if (g_vert) return x * g_h + ((g_zig && (x & 1)) ? g_h - 1 - y : y);
  return y * g_w + ((g_zig && (y & 1)) ? g_w - 1 - x : x);
}

static uint16_t g_ma = 0;         // предел тока ленты, мА (MA n, 0 — без предела)
static uint16_t g_maNow = 0;      // оценка тока последнего кадра

static void show() {
  uint32_t lv = (uint32_t)g_level;
  // оценка тока: ~20 мА на канал при 255 + ~1 мА покоя на светодиод
  uint32_t sum = 0;
  for (int i = 0; i < g_w * g_h; i++) { uint32_t c = fb[i]; sum += ((c >> 16) & 0xFF) + ((c >> 8) & 0xFF) + (c & 0xFF); }
  uint32_t ma = sum * lv / 255 * 20 / 255 + g_n;
  if (g_ma && ma > g_ma) { lv = lv * (g_ma - min<uint32_t>(g_n, g_ma - 1)) / (ma - g_n); ma = g_ma; }
  g_maNow = ma;
  if (g_geo) {
    for (uint16_t i = 0; i < g_n; i++) {
      uint32_t c = fb[geoY[i] * g_w + geoX[i]];
      strip.setPixelColor(i, ((c >> 16) & 0xFF) * lv / 255, ((c >> 8) & 0xFF) * lv / 255, (c & 0xFF) * lv / 255);
    }
    strip.show();
    return;
  }
  for (int y = 0; y < g_h; y++)
    for (int x = 0; x < g_w; x++) {
      uint16_t i = pixIndex(x, y);
      if (i >= g_n) continue;                    // неполный последний виток
      uint32_t c = fb[y * g_w + x];
      uint8_t r = ((c >> 16) & 0xFF) * lv / 255, g = ((c >> 8) & 0xFF) * lv / 255, b = (c & 0xFF) * lv / 255;
      strip.setPixelColor(i, r, g, b);
    }
  strip.show();
}

static void resetFire() {
  memset(fb, 0, sizeof(fb));
  memset(matrixValue, 0, sizeof(matrixValue));
  generateLine();
  pcnt = 0;
}

static void saveAll() {
  prefs.putBool("on", g_on);   prefs.putUChar("bri", g_bri);  prefs.putUChar("hue", g_hue);
  prefs.putUChar("spd", g_speed); prefs.putUChar("w", g_w);   prefs.putUShort("n", g_n);
  prefs.putBool("zig", g_zig); prefs.putBool("vert", g_vert); prefs.putBool("flip", g_flip); prefs.putUChar("mode", g_mode); prefs.putUChar("fire", g_fire); prefs.putUChar("body", g_body); prefs.putUShort("ma", g_ma);
}

static void applyLayout(int n, int w) {
  if (n < 1 || n > MAX_LEDS || w < 1 || w > MAX_W) { Serial.println(F("? N 1..600, W 1..64")); return; }
  strip.clear(); strip.show();         // погасить старую длину целиком
  g_n = n; g_w = w; g_h = (n + w - 1) / w;
  if (g_geo) { g_w = GEO_W; g_h = geoRows(); geoBuild(); }
  g_fh = constrain(g_h * g_fire / 100, FIRE_ROWS, MAX_FIRE);
  strip.updateLength(g_n);
  strip.clear();
  resetFire();
}

// режим разметки камерой (MAP ...): светодиоды горят белым по шаблону, огонь стоит
static int8_t  g_map = -1;          // -1 выкл; 0 все; 1 бит; 2 один светодиод
static int16_t g_mapArg = 0;        // номер бита или светодиода
static bool    g_mapInv = false;
static uint8_t g_mapV = 40;

static void showMap() {
  for (uint16_t i = 0; i < g_n; i++) {
    bool on = g_map == 0 || (g_map == 1 && (((i >> g_mapArg) & 1) != g_mapInv)) || (g_map == 2 && i == g_mapArg) ||
              (g_map == 3 && geoX[i] == g_mapArg) || (g_map == 4 && geoY[i] == g_mapArg);
    strip.setPixelColor(i, on ? strip.Color(g_mapV, g_mapV, g_mapV) : 0);
  }
  strip.show();
}

static void showTest() {
  for (uint16_t i = 0; i < g_n; i++) {
    uint32_t c = strip.Color(8, 8, 8);
    if (i % 50 == 0)      c = strip.Color(0, 0, 120);
    else if (i % 10 == 0) c = strip.Color(120, 0, 0);
    if (i == 0)           c = strip.Color(0, 120, 0);
    if (i == g_n - 1)     c = strip.Color(120, 100, 0);
    strip.setPixelColor(i, c);
  }
  strip.show();
}

// коротко: в хабе info ≤ 63 байт (кириллица — 2 байта)
static String infoLine() {
  String s = String(g_on ? "ON " : "OFF ") + g_bri + " " + MODE_NAME[g_mode] + " h" + g_fire + " b" + g_body;
  s += String(" | ") + g_n + "/" + g_w + (g_flip ? "v" : "^");
  if (g_zig) s += "z";
  if (g_vert) s += "c";
  if (g_hue) s += String(" hue") + g_hue;
  if (g_test) s += " ТЕСТ";
  s += String(" ") + (g_maNow + 50) / 100 / 10.0f + "A";
  if (g_ma) s += "*";
  s += String(" | rst ") + g_rst;
  return s;
}

static void handleCmd(String c) {
  c.trim(); c.toUpperCase();
  if (!c.length()) return;
  int sp = c.indexOf(' ');
  String k = sp < 0 ? c : c.substring(0, sp);
  String a = sp < 0 ? "" : c.substring(sp + 1);
  int v = a.toInt();
  if      (k == "ON")     g_on = true;
  else if (k == "OFF")    g_on = false;
  else if (k == "TOGGLE") g_on = !g_on;
  else if (k == "BRI+")   { g_bri = min(255, g_bri + 32); g_on = true; }
  else if (k == "BRI-")   g_bri = max(8, g_bri - 32);
  else if (k == "BRI")    g_bri = constrain(v, 1, 255);
  else if (k == "FIRE")   { g_fire = constrain(v, 20, 100); applyLayout(g_n, g_w); }
  else if (k == "GEO")    { g_geo = v > 0; applyLayout(g_n, g_geo ? GEO_W : 11); }
  else if (k == "MA")     g_ma = constrain(v, 0, 20000);
  else if (k == "BODY")   g_body = constrain(v, 20, 150);
  else if (k == "MODE" || k == "MAGIC") {
    if (a == "+") g_mode = (g_mode + 1) % N_MODES;
    else if (v >= 0 && v < N_MODES) g_mode = v;
  }
  else if (k == "HUE")    g_hue = constrain(v, 0, 200);
  else if (k == "SPEED")  g_speed = constrain(v, 5, 200);
  else if (k == "ZIG")    g_zig = v > 0;
  else if (k == "VERT")   g_vert = v > 0;
  else if (k == "FLIP")   g_flip = v > 0;
  else if (k == "SIZE") {
    int sp2 = a.indexOf(' ');
    if (sp2 < 0) { Serial.println(F("? SIZE w h")); return; }
    int w = a.substring(0, sp2).toInt();
    applyLayout(w * a.substring(sp2 + 1).toInt(), w);
  }
  else if (k == "N")      applyLayout(v, g_w);
  else if (k == "W")      applyLayout(g_n, v);
  else if (k == "MAP") {           // MAP OFF | MAP ALL | MAP BIT k [INV] | MAP PIX i | MAP V n  (не сохраняется)
    String m = a; int sp2 = m.indexOf(' ');
    String w = sp2 < 0 ? m : m.substring(0, sp2), r = sp2 < 0 ? "" : m.substring(sp2 + 1);
    if (w == "OFF") { g_map = -1; resetFire(); }
    else if (w == "ALL") g_map = 0;
    else if (w == "BIT") { g_map = 1; g_mapArg = r.toInt(); g_mapInv = r.indexOf("INV") >= 0; }
    else if (w == "PIX") { g_map = 2; g_mapArg = r.toInt(); }
    else if (w == "COL") { g_map = 3; g_mapArg = r.toInt(); }   // вертикальная линия экрана (0 — перед)
    else if (w == "ROW") { g_map = 4; g_mapArg = r.toInt(); }   // кольцо экрана (0 — низ)
    else if (w == "V")   g_mapV = constrain(r.toInt(), 1, 255);
    Serial.printf("MAPOK %d %d %d\n", g_map, g_mapArg, g_mapInv);
    return;
  }
  else if (k == "TEST")   { g_test = !g_test; if (!g_test) resetFire(); }
  else if (k == "?")      { Serial.println(infoLine()); return; } else { Serial.println(F("? ON OFF TOGGLE BRI n BRI+ BRI- HUE n SPEED n N n W n SIZE w h ZIG 0|1 VERT 0|1 FLIP 0|1 MODE 0..5|+ FIRE % BODY % MA n TEST ?")); return; }
  saveAll();
  Serial.printf("[CMD] %s → %s\n", c.c_str(), infoLine().c_str());
  g_dirty = true;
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

// две точки с одним SSID: если сигнал слабый, раз в 30 с фоновый скан (огонь не замирает);
// нашлась точка сильнее на 8 дБ — переходим на неё по BSSID
static void roamCheck() {
  static uint32_t lastScan = 0;
  static bool scanning = false;
  if (WiFi.status() != WL_CONNECTED) { scanning = false; return; }
  if (!scanning) {
    if (WiFi.RSSI() > -72 || millis() - lastScan < 30000) return;
    lastScan = millis();
    WiFi.scanNetworks(true, false, false, 120);
    scanning = true;
    return;
  }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return;
  scanning = false;
  if (n < 0) return;
  int best = -1, bestRssi = -127, cur = WiFi.RSSI();
  String curB = WiFi.BSSIDstr();
  for (int i = 0; i < n; i++)
    if (WiFi.SSID(i) == WIFI_SSID && WiFi.BSSIDstr(i) != curB && WiFi.RSSI(i) > bestRssi) { best = i; bestRssi = WiFi.RSSI(i); }
  if (best >= 0 && bestRssi >= cur + 8) {
    Serial.printf("[WiFi] перехожу на %s (%d дБм, было %s %d)\n", WiFi.BSSIDstr(best).c_str(), bestRssi, curB.c_str(), cur);
    uint8_t bssid[6]; memcpy(bssid, WiFi.BSSID(best), 6);
    int ch = WiFi.channel(best);
    WiFi.scanDelete();
    WiFi.begin(WIFI_SSID, WIFI_PASS, ch, bssid);
    return;
  }
  WiFi.scanDelete();
}

static void wifiCheck() {
  static uint32_t downSince = 0;
  roamCheck();
  if (WiFi.status() == WL_CONNECTED) { downSince = 0; return; }
  if (!downSince) { downSince = millis(); return; }
  if (millis() - downSince > 20000) {
    Serial.println(F("[WiFi] нет связи 20 с — переподключаюсь"));
    WiFi.disconnect();
    wifiBegin();
    downSince = millis();
  }
}

// ===== огонь в своей задаче: сеть (DNS, подключение к хабу) может висеть секундами — огонь не замирает =====
static SemaphoreHandle_t g_ledMux;
static inline void ledLock()   { xSemaphoreTake(g_ledMux, portMAX_DELAY); }
static inline void ledUnlock() { xSemaphoreGive(g_ledMux); }

static void fireTask(void*) {
  uint32_t lastFade = millis();
  bool dark = false;
  for (;;) {
    uint32_t t0 = millis();
    ledLock();
    float target = g_on ? g_bri : 0;
    float step = 255.0f * (t0 - lastFade) / FADE_MS;
    lastFade = t0;
    if (g_level < target) g_level = min(target, g_level + step);
    else if (g_level > target) g_level = max(target, g_level - step);
    if (g_map >= 0) { showMap(); dark = false; }
    else if (g_test) { showTest(); dark = false; }
    else if (g_level > 0) { if (g_mode == 6) spriteTick(); else if (g_mode == 7) fliesTick(); else if (g_mode == 8) batTick(false); else if (g_mode == 9) batTick(true); else fireTick(); show(); dark = false; }
    else if (!dark) { strip.clear(); strip.show(); dark = true; }
    ledUnlock();
    uint32_t used = millis() - t0;
    vTaskDelay(pdMS_TO_TICKS(used < g_speed ? g_speed - used : 1));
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
  esp_reset_reason_t rr = esp_reset_reason();
  g_rst = resetName(rr);
  Serial.printf("\n=== Streetlight: огненный фонарь === (перезагрузка: %s, код %d)\n", g_rst, (int)rr);

  prefs.begin("street", false);
  g_on    = prefs.getBool("on", true);
  g_bri   = prefs.getUChar("bri", 255);
  g_hue   = prefs.getUChar("hue", 0);
  g_speed = prefs.getUChar("spd", 20);
  g_zig   = prefs.getBool("zig", false);
  g_vert  = prefs.getBool("vert", false);
  g_flip  = prefs.getBool("flip", true);
  g_mode  = min<uint8_t>(prefs.getUChar("mode", 5), N_MODES - 1);
  g_fire  = prefs.getUChar("fire", 65);
  g_body  = prefs.getUChar("body", 70);
  g_ma    = prefs.getUShort("ma", 0);
  g_ledMux = xSemaphoreCreateMutex();
  strip.begin();
  applyLayout(prefs.getUShort("n", 320), prefs.getUChar("w", 11));
  randomSeed(esp_random());
  Serial.println(infoLine());

  // огонь не ждёт сети — фонарь горит сразу после подачи питания
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { ledLock(); strip.clear(); strip.show(); Serial.println(F("[OTA] start")); });   // огонь стоит до перезагрузки
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { g_pendingCmd = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Вкл:"      TOPIC_BASE "cmd:ON|"
      "Выкл:"     TOPIC_BASE "cmd:OFF|"
      "Ярче:"     TOPIC_BASE "cmd:BRI+|"
      "Тусклее:"  TOPIC_BASE "cmd:BRI-|"
      "Цвет ▶:"   TOPIC_BASE "cmd:MODE +|"
      "Огонь:"    TOPIC_BASE "cmd:MODE 0|"
      "Синий:"    TOPIC_BASE "cmd:MODE 1", 0, true);
    g_dirty = true;
  };
  mqtt.begin();
  xTaskCreate(fireTask, "fire", 4096, nullptr, 2, nullptr);   // выше loop (1)
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();
  if (g_pendingCmd.length()) { String c = g_pendingCmd; g_pendingCmd = ""; ledLock(); handleCmd(c); ledUnlock(); }
  if (Serial.available()) { String c = Serial.readStringUntil('\n'); ledLock(); handleCmd(c); ledUnlock(); }

  uint32_t now = millis();

  static uint32_t lastPub = 0, lastRssi = 0;
  if (g_dirty || now - lastPub >= 1000) {
    g_dirty = false; lastPub = now;
    mqtt.publish(TOPIC_BASE "state", g_on ? "ON" : "OFF");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }
  if (now - lastRssi >= 5000) { lastRssi = now; mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str()); }
  delay(1);
}

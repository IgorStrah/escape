#include "feedback.h"
#include "config.h"
#include "settings.h"

namespace feedback {

// ---- вибро: подъём → удержание → спад ----
static volatile uint8_t  s_phase = 0;   // 0 выкл, 1 подъём, 2 удержание, 3 спад, 4 слабо до отмены
static volatile bool     s_wait = false;   // после импульса — слабое вибро, пока не отменят
static volatile uint8_t  s_level = 0;
static volatile uint16_t s_rise = 0, s_hold = 0, s_fall = 0;
static volatile uint16_t s_t = 0;
static volatile uint16_t s_quiet = 1000;   // мс после остановки мотора

void begin() {
  ledcAttach(PIN_VIBRO, 20000, 10);   // 20 кГц — не пищит
  ledcWrite(PIN_VIBRO, 0);
  rgbLedWrite(PIN_LED, 0, 0, 0);
}

static void start(uint8_t level, uint16_t rise, uint16_t hold, uint16_t fall) {
  s_phase = 0;
  s_level = level; s_rise = rise; s_hold = hold; s_fall = fall; s_t = 0;
  s_quiet = 0;
  s_wait = false;
  s_phase = 1;
}

void vibroReady() {
  start(cfg.rdyLevel, cfg.rdyRiseMs, cfg.rdyHoldMs, cfg.rdyFallMs);
  s_wait = cfg.waitLevel > 0;
}
void vibroStopWait() {
  if (s_phase == 4 || s_wait) { s_wait = false; if (s_phase != 0) { s_phase = 0; s_quiet = 0; } ledcWrite(PIN_VIBRO, 0); }
}
void vibroOk()    { start(cfg.okLevel, cfg.okRiseMs, 0, 0); }
void vibroTest(uint8_t l, uint16_t r, uint16_t h, uint16_t f) { start(l, r, h, f); }

// Импульс «готов» (подъём и удержание) жест не начинает. Спад в слабое ожидание и само ожидание — можно:
// в руке 20–45% трясёт ≤15–27 °/с, а жест начинается со 120.
bool vibroRunning() { return s_phase != 0 || s_quiet < 150; }

bool vibroBusy() {
  if (s_phase == 1 || s_phase == 2) return true;
  if (s_phase == 3) return !s_wait;
  if (s_phase == 4) return false;
  return s_quiet < 150;
}

void tick(uint16_t dt) {
  float lvl = 0;   // текущая сила, %
  float tgt = s_wait ? cfg.waitLevel : 0;   // куда спадаем: в слабое ожидание или в ноль
  switch (s_phase) {
    case 0:
      ledcWrite(PIN_VIBRO, 0);
      if (s_quiet < 1000) s_quiet += dt;
      return;
    case 1:   // подъём 0 → level
      s_t += dt;
      lvl = s_rise ? (float)s_level * s_t / s_rise : s_level;
      if (s_t >= s_rise) { s_phase = 2; s_t = 0; lvl = s_level; }
      break;
    case 2:   // держать level
      s_t += dt; lvl = s_level;
      if (s_t >= s_hold) { s_phase = 3; s_t = 0; }
      break;
    case 3:   // спад level → tgt («много в мало»)
      s_t += dt;
      lvl = s_fall ? s_level - (s_level - tgt) * s_t / s_fall : tgt;
      if (s_t >= s_fall) {
        if (s_wait) { s_phase = 4; lvl = tgt; }
        else { s_phase = 0; lvl = 0; }
      }
      break;
    case 4:   // слабо ждём начала жеста
      lvl = cfg.waitLevel;
      break;
  }
  if (lvl < 0) lvl = 0;
  if (lvl > 100) lvl = 100;
  ledcWrite(PIN_VIBRO, (uint32_t)(lvl * 1023 / 100));
}

// ---- светодиод на кончике ----
static uint32_t s_ledUntil = 0;
static bool     s_ledOn = false, s_lumos = false;
static uint8_t  s_r, s_g, s_b;

void lumos(uint16_t sec) {
  s_r = cfg.lumR; s_g = cfg.lumG; s_b = cfg.lumB;
  s_ledUntil = millis() + sec * 1000UL;
  s_lumos = true;
  rgbLedWrite(PIN_LED, s_r, s_g, s_b);
  s_ledOn = true;
}

void ledTest(uint8_t r, uint8_t g, uint8_t b, uint16_t ms) {
  s_ledUntil = millis() + ms;
  s_lumos = false;
  rgbLedWrite(PIN_LED, r, g, b);
  s_ledOn = true;
}

bool lumosOn() { return s_ledOn && s_lumos; }

void loop() {
  if (s_ledOn && (int32_t)(millis() - s_ledUntil) >= 0) {
    rgbLedWrite(PIN_LED, 0, 0, 0);
    s_ledOn = false;
    s_lumos = false;
  }
}

}

#include "feedback.h"
#include "config.h"
#include "settings.h"

namespace feedback {

// ---- вибро: подъём → удержание → спад ----
static volatile uint8_t  s_phase = 0;   // 0 выкл, 1 подъём, 2 удержание, 3 спад, 4 слабо до отмены, 5 импульсы «ушло»
static volatile bool     s_wait = false;   // после импульса — слабое вибро, пока не отменят
static volatile uint16_t s_waitLeft = 0;   // сколько ещё ждать (0 — пока не отменят)
static volatile uint8_t  s_pulses = 0;

// ---- вибро: только в коде (2026-12-04, по ощущениям в руке) ----
// «готов»: много → мало: 40 мс до 45%, за 500 мс вниз до 25%, 25% — пока не начат жест (20% почти не чувствуется)
static const uint8_t  RDY_LEVEL   = 45;
static const uint16_t RDY_RISE_MS = 40;
static const uint16_t RDY_FALL_MS = 500;
static const uint8_t  WAIT_LEVEL  = 25;
// заклинание ушло: 3 коротких импульса
static const uint8_t  OK_LEVEL    = 70;
static const uint16_t OK_ON_MS    = 70;
static const uint16_t OK_OFF_MS   = 80;
static const uint8_t  OK_PULSES   = 3;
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

void vibroReady(uint16_t waitMs) {
  start(RDY_LEVEL, RDY_RISE_MS, 0, RDY_FALL_MS);
  s_wait = true;
  s_waitLeft = waitMs;
}
void vibroStopWait() {
  if (s_phase == 4 || s_wait) { s_wait = false; if (s_phase != 0) { s_phase = 0; s_quiet = 0; } ledcWrite(PIN_VIBRO, 0); }
}
void vibroOk() {
  s_phase = 0;
  s_wait = false;
  s_pulses = OK_PULSES; s_t = 0; s_quiet = 0;
  s_phase = 5;
}
void vibroTest(uint8_t l, uint16_t r, uint16_t h, uint16_t f) { start(l, r, h, f); }

bool vibroRunning() { return s_phase != 0 || s_quiet < 150; }

// Импульс «готов» (подъём) жест не начинает. Спад в слабое ожидание и само ожидание — можно:
// гироскоп в руке от мотора ≤36 °/с, а жест начинается со 120 (акселерометр при моторе не смотрим).
bool vibroBusy() {
  if (s_phase == 1 || s_phase == 2 || s_phase == 5) return true;
  if (s_phase == 3) return !s_wait;
  if (s_phase == 4) return false;
  return s_quiet < 150;
}

void tick(uint16_t dt) {
  float lvl = 0;   // текущая сила, %
  float tgt = s_wait ? WAIT_LEVEL : 0;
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
      lvl = WAIT_LEVEL;
      if (s_waitLeft) {
        if (s_waitLeft <= dt) { s_waitLeft = 0; s_wait = false; s_phase = 0; lvl = 0; }
        else s_waitLeft -= dt;
      }
      break;
    case 5: { // заклинание ушло: короткие импульсы
      s_t += dt;
      lvl = s_t < OK_ON_MS ? OK_LEVEL : 0;
      if (s_t >= OK_ON_MS + OK_OFF_MS) {
        s_t = 0;
        if (--s_pulses == 0) { s_phase = 0; lvl = 0; }
      }
      break;
    }
  }
  if (lvl < 0) lvl = 0;
  if (lvl > 100) lvl = 100;
  ledcWrite(PIN_VIBRO, (uint32_t)(lvl * 1023 / 100));
}

// ---- светодиод на кончике ----
static uint32_t s_ledUntil = 0;
static bool     s_ledOn = false, s_lumos = false;
static uint8_t  s_r, s_g, s_b;
static uint8_t  s_stat = 0;        // 0 нет, 1 красный, 2 мигаем синим
static uint32_t s_statT0 = 0;
static uint8_t  s_statShown = 255; // что сейчас горит от статуса (чтобы не дёргать WS2812 каждый цикл)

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

void lumosOff() {
  rgbLedWrite(PIN_LED, 0, 0, 0);
  s_ledOn = false;
  s_lumos = false;
  s_statShown = 255;
}

// ---- состояние сети на кончике: красный — ищем сеть (распознавание может тормозить),
//      3 вспышки синим — всё устоялось. Люмос и тест светодиода важнее. ----

void statusSearching() { if (s_stat != 1) { s_stat = 1; s_statShown = 255; } }
void statusGood() { if (s_stat == 1) { s_stat = 2; s_statT0 = millis(); s_statShown = 255; } }

static void statusLoop() {
  if (s_ledOn || s_stat == 0) return;
  uint8_t want = 0;   // 0 выкл, 1 красный, 2 синий
  if (s_stat == 1) want = 1;
  else {
    uint32_t t = millis() - s_statT0;
    if (t >= 900) { s_stat = 0; want = 0; }
    else want = (t % 300) < 150 ? 2 : 0;
  }
  if (want == s_statShown) return;
  s_statShown = want;
  if (want == 1) rgbLedWrite(PIN_LED, 40, 0, 0);
  else if (want == 2) rgbLedWrite(PIN_LED, 0, 0, 120);
  else rgbLedWrite(PIN_LED, 0, 0, 0);
}

void loop() {
  if (s_ledOn && (int32_t)(millis() - s_ledUntil) >= 0) {
    rgbLedWrite(PIN_LED, 0, 0, 0);
    s_ledOn = false;
    s_lumos = false;
    s_statShown = 255;
  }
  statusLoop();
}

}

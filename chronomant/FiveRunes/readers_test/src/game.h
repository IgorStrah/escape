// Игра «5 рун» — все пять стрелок сразу (2026-12-07).
//
//   ожидание  — стрелки в нулевом положении (конец руны 9 своего стенда);
//   лицо      — глаза начали фокусироваться (quest/noblink/room1/gaze = 1): все стрелки крутятся;
//   спирали   — захват дошёл до спирали (quest/noblink/room1/runes = ON): каждая стрелка встаёт в начало
//               своей (случайной) руны, дальше все вместе щелчками за GAME_WIN_S секунд (20) доходят до её конца;
//   успели    — на каждом считывателе карточка нужной руны ЭТОГО стенда: все стрелки делают круг и встают вверх (180°);
//   не успели — стрелки уходят в ноль.
// Боевой режим: лицо ушло (gaze = 0) в любой момент до победы — всё сбрасывается, стрелки в ноль.
// Тестовый режим: достаточно активировать (лицо или кнопка Start), уход лица не сбивает; после последнего
// щелчка стрелки стоят и ждут, пока карточки не вставят.
// Ход стрелок — как go в hand.h (живой оборот по двум проходам датчика + доезд), но у всех пяти одновременно:
// датчики на прерываниях, пока хоть одна стрелка в пути — считыватели не опрашиваем (стоп должен быть вовремя).
#pragma once

const int   NG = 5;                           // стендов в игре (0..4)
float       GAME_WIN_S   = 20;                // окно руны: от начала до конца, с
const float GAME_SPIN_S  = 5;                 // тест: столько крутимся после активации (в бою — до спиралей)
const float GAME_SPIN_MAX_S = 120;            // бой: спиралей так и нет (нет белого света?) — в ноль
const float GAME_TOP     = 180;               // «вверху» — напротив датчика (датчик внизу)
const float G_COAST_S    = 0.085f;            // доезд после стопа — как в handGo

struct GHand {
  int   ch = -1, pin = -1;
  bool  ok = false;                           // есть калибровка
  int   usRun = 1500;                         // импульс хода (140 °/с по таблице стенда)
  float ex = 2.6f;                            // ожидаемый оборот по таблице, с
  float tick = 7;                             // градусов на щелчок
  float st[SECTORS], en[SECTORS];             // начало / конец рун
  float park = 0;                             // ноль: конец руны 9 (= начало руны 0)
  // датчик (прерывание): середина флажка, как в hand.h
  volatile uint32_t onUs = 0, offUs = 0, passUs = 0, width = 0, count = 0;
  volatile bool pending = false;
  uint32_t seen = 0;
  // ход
  enum { STILL, SPIN, GO } mv = STILL;
  uint32_t t0 = 0, prev = 0, zero = 0, due = 0;
  float target = 0, rev = 0;
  bool  failed = false;
  // руна раунда
  int rune = -1, nTicks = 0, ticksDone = 0;
};
GHand G[NG];

enum GameState { GS_OFF, GS_PARK, GS_IDLE, GS_SPIN, GS_AIM, GS_TICK, GS_WAIT, GS_WIN, GS_TOP };
const char *GS_NAME[] = { "off", "parking", "idle", "spin", "aim", "tick", "wait cards", "win", "top" };
GameState gs = GS_OFF;
bool gameOn = false, gameTest = true;
bool gazeNow = false, gazeRise = false, runesFire = false, startBtn = false;
uint32_t gsSince = 0;

void IRAM_ATTR gCommit(GHand *g) {
  g->width = g->offUs - g->onUs;
  g->passUs = g->onUs + g->width / 2;
  g->onUs = 0; g->pending = false; g->count++;
}
void IRAM_ATTR gIsr(void *arg) {
  GHand *g = (GHand *)arg;
  uint32_t now = micros();
  if (digitalRead(g->pin) == SENSOR_ACTIVE) {
    if (g->pending && now - g->offUs < MERGE_US) g->pending = false;
    else { if (g->pending) gCommit(g); if (!g->onUs) g->onUs = now; }
  } else if (g->onUs && !g->pending) { g->offUs = now; g->pending = true; }
}
bool gNewPass(GHand &g) {
  noInterrupts();
  if (g.pending && micros() - g.offUs >= MERGE_US) gCommit(&g);
  interrupts();
  if (g.count != g.seen) { g.seen = g.count; return true; }
  return false;
}

void gameLog(const char *fmt, ...) {
  char b[128];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  hubLog("[game] %s", b);
}

// Калибровку всех стендов — в G[] (через handSelect, он же грузит NVS), датчики — на свои прерывания
void gameLoad() {
  for (int i = 0; i < NG; i++) {
    handSelect(i, SENSOR_PIN[i]);
    GHand &g = G[i];
    g = GHand();
    g.ch = i; g.pin = SENSOR_PIN[i]; g.ok = H.calibrated && g.pin >= 0;
    g.usRun = usFor(140);
    float sp = fabsf(speedAt(g.usRun)); g.ex = sp > 1 ? 360.0f / sp : 2.6f;
    g.tick = H.tickDeg > 1 ? H.tickDeg : 7;
    for (int k = 0; k < SECTORS; k++) g.st[k] = H.rst[k] >= 0 ? H.rst[k] : wrap360(bndOf(k) + AIM_DEG + H.roff[k]);
    for (int k = 0; k < SECTORS; k++) g.en[k] = H.ren[k] >= 0 ? H.ren[k] : g.st[(k + 1) % SECTORS];
    g.park = g.en[SECTORS - 1];
  }
  if (H.pin >= 0) detachInterrupt(digitalPinToInterrupt(H.pin));
  H.pin = -1;
  for (int i = 0; i < NG; i++) if (G[i].pin >= 0) {
    detachInterrupt(digitalPinToInterrupt(G[i].pin));
    attachInterruptArg(digitalPinToInterrupt(G[i].pin), gIsr, &G[i], CHANGE);
  }
  gameLog("стенды загружены, ноль: %.0f %.0f %.0f %.0f %.0f°", G[0].park, G[1].park, G[2].park, G[3].park, G[4].park);
}
void gameUnload() {
  for (int i = 0; i < NG; i++) { if (G[i].pin >= 0) detachInterrupt(digitalPinToInterrupt(G[i].pin)); servoOut(i, 1500); servoUs[i] = 1500; }
}

void gSpin(GHand &g) { if (!g.ok) return; servoOut(g.ch, g.usRun); g.mv = GHand::SPIN; }
void gStop(GHand &g) { servoOut(g.ch, 1500); g.mv = GHand::STILL; }
void gGo(GHand &g, float a) {
  if (!g.ok) return;
  servoOut(g.ch, g.usRun);
  g.target = wrap360(a); g.t0 = millis(); g.prev = g.zero = 0; g.failed = false;
  g.seen = g.count;
  g.mv = GHand::GO;
}
// Вести ход стрелки; вызывать как можно чаще
void gUpdate(GHand &g) {
  if (g.mv != GHand::GO) { gNewPass(g); return; }
  if (!g.zero) {
    if (millis() - g.t0 > (uint32_t)(g.ex * 4500)) { gStop(g); g.failed = true; gameLog("стенд %d: за 3 оборота датчик не увидел стрелку — стоп", g.ch); return; }
    if (gNewPass(g)) {
      if (g.width >= 300000) return;                   // долгое касание — не в счёт
      if (millis() - g.t0 > 600) {                       // первый проход — на разгоне, пропускаем
        if (g.prev) {
          float r = (g.passUs - g.prev) / 1e6f;
          if (r > g.ex * 1.7f && r < g.ex * 2.6f) r /= 2;    // датчик пропустил проход
          if (r > g.ex * 0.6f && r < g.ex * 1.5f) {
            g.rev = r; g.zero = g.passUs;
            float dt = g.target / 360.0f * r - G_COAST_S;
            if (dt < 0.25f) dt += r;                     // близко за датчиком — на следующем круге
            g.due = g.zero + (uint32_t)(dt * 1e6f);
          }
        }
        g.prev = g.passUs;
      }
    }
    return;
  }
  if ((int32_t)(micros() - g.due) >= 0) gStop(g);
}
bool gMoving() { for (int i = 0; i < NG; i++) if (G[i].mv == GHand::GO) return true; return false; }

// Щелчок вперёд сразу нескольким стрелкам (маска стендов)
void gTicks(uint32_t mask) {
  if (!mask) return;
  for (int i = 0; i < NG; i++) if (mask & (1u << i)) servoOut(i, G[i].usRun);
  delay(TICK_MS);
  for (int i = 0; i < NG; i++) if (mask & (1u << i)) servoOut(i, 1500);
}

// Стенд решён: на его считывателе карточка его руны (карточки уникальны — стенд тоже должен совпасть)
bool gSolved(int i) {
  if (!present[i] || card[i] == "" || G[i].rune < 0) return false;
  int st = cardStand(card[i]);
  return cardRune(card[i]) == G[i].rune && (st == i || st < 0);
}
int gSolvedCount() { int n = 0; for (int i = 0; i < NG; i++) if (!G[i].ok || gSolved(i)) n++; return n; }

void gameState(GameState s) {
  gs = s; gsSince = millis(); infoDirty = true;
  String t = GS_NAME[s];
  if (s == GS_AIM || s == GS_TICK || s == GS_WAIT) {
    t += " runes";
    for (int i = 0; i < NG; i++) t += " " + String(G[i].rune);
  }
  mqtt.publish(TOPIC "game", t.c_str(), 0, true);
  gameLog("%s%s", t.c_str(), gameTest ? " (тест)" : "");
}
void gameAll(float a[]) { for (int i = 0; i < NG; i++) gGo(G[i], a[i]); }
void gamePark() { float a[NG]; for (int i = 0; i < NG; i++) { a[i] = G[i].park; G[i].rune = -1; } gameAll(a); gameState(GS_PARK); }

void gameEnable(bool on) {
  if (on == gameOn) return;
  gameOn = on;
  Preferences p; p.begin("game", false); p.putBool("on", gameOn); p.end();
  if (on) { stopAll(); gameLoad(); gamePark(); }
  else    { gameUnload(); gs = GS_OFF; mqtt.publish(TOPIC "game", "off", 0, true); handSelect(selected, SENSOR_PIN[selected]); hubLog("[game] выкл — режим калибровки"); }
  infoDirty = true;
}
void gameSetTest(bool t) {
  gameTest = t;
  Preferences p; p.begin("game", false); p.putBool("test", gameTest); p.end();
  hubLog("[game] режим: %s", gameTest ? "тест (уход лица не сбивает, ждём карточки)" : "бой");
  infoDirty = true;
}
void gameBegin() {
  Preferences p; p.begin("game", true);
  bool on = p.getBool("on", true); gameTest = p.getBool("test", true); GAME_WIN_S = p.getFloat("win", 20);
  p.end();
  mqtt.subscribe("quest/noblink/room1/gaze", [](const char *t, const char *pl) {
    bool g = pl[0] == '1';
    if (g && !gazeNow) gazeRise = true;
    gazeNow = g;
  });
  mqtt.subscribe("quest/noblink/room1/runes", [](const char *t, const char *pl) { if (!strcmp(pl, "ON")) runesFire = true; });
  if (on) gameEnable(true);
}

// Шаг игры — из loop
void gameStep() {
  if (!gameOn) return;
  for (int i = 0; i < NG; i++) gUpdate(G[i]);
  float el = (millis() - gsSince) / 1000.0f;
  bool active = gs == GS_SPIN || gs == GS_AIM || gs == GS_TICK;
  if (!gameTest && active && !gazeNow) { gameLog("лицо ушло — сброс"); gamePark(); return; }

  switch (gs) {
    case GS_PARK:
      if (!gMoving()) { gameState(GS_IDLE); gazeRise = startBtn = runesFire = false; }
      break;
    case GS_IDLE:
      if (gazeRise || startBtn) {
        gazeRise = startBtn = runesFire = false;
        for (int i = 0; i < NG; i++) gSpin(G[i]);
        gameState(GS_SPIN);
      }
      gazeRise = false;
      break;
    case GS_SPIN:
      if (runesFire || (gameTest && el >= GAME_SPIN_S)) {
        runesFire = false;
        float a[NG];
        for (int i = 0; i < NG; i++) { G[i].rune = esp_random() % SECTORS; a[i] = G[i].st[G[i].rune]; }
        gameAll(a);
        gameState(GS_AIM);
      } else if (!gameTest && el >= GAME_SPIN_MAX_S) { gameLog("спиралей нет %.0f с — в ноль", el); gamePark(); }
      break;
    case GS_AIM:
      if (!gMoving()) {
        for (int i = 0; i < NG; i++) {
          GHand &g = G[i];
          g.nTicks = g.ok ? max(1, (int)lroundf(wrap360(g.en[g.rune] - g.st[g.rune]) / g.tick)) : 0;
          g.ticksDone = 0;
        }
        gameState(GS_TICK);
      }
      break;
    case GS_TICK: {
      if (gSolvedCount() == NG) { gameState(GS_WIN); break; }
      uint32_t mask = 0;
      for (int i = 0; i < NG; i++) {
        GHand &g = G[i];
        if (g.ticksDone < g.nTicks && el >= (g.ticksDone + 1) * GAME_WIN_S / g.nTicks) { mask |= 1u << i; g.ticksDone++; }
      }
      gTicks(mask);
      if (el >= GAME_WIN_S + 0.3f) {
        if (gameTest) gameState(GS_WAIT);
        else { gameLog("не успели (%d/%d)", gSolvedCount(), NG); mqtt.publish(TOPIC "result", "FAIL"); gamePark(); }
      }
      break;
    }
    case GS_WAIT:
      if (gSolvedCount() == NG) gameState(GS_WIN);
      break;
    case GS_WIN: {
      static bool sent = false;
      if (!sent) {
        sent = true;
        mqtt.publish(TOPIC "result", "WIN");
        float a[NG]; for (int i = 0; i < NG; i++) a[i] = GAME_TOP;
        gameAll(a);
      } else if (!gMoving()) { sent = false; gameState(GS_TOP); }
      break;
    }
    case GS_TOP:                                  // пройдено: стоим вверху до Reset (или Start — новый раунд)
      if (startBtn) { startBtn = false; for (int i = 0; i < NG; i++) gSpin(G[i]); gameState(GS_SPIN); }
      break;
    default: break;
  }
}

// Строка для info на хабе
String gameInfo() {
  String s = String("GAME ") + (gameTest ? "test " : "") + GS_NAME[gs];
  if (gs == GS_AIM || gs == GS_TICK || gs == GS_WAIT) {
    s += " ";
    for (int i = 0; i < NG; i++) s += gSolved(i) ? "+" : String(G[i].rune);
  }
  s += gazeNow ? " | face" : " | -";
  return s;
}

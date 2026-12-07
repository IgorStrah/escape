// Стрелка одного (выбранного) стенда: где она сейчас и как поставить её на руну.
// Перенесено из основной прошивки (../src/main.cpp), там это было для одной стрелки на канале 2.
//
// Серва 360° держит не угол, а скорость. Поэтому:
//   • таблица «импульс → скорость» (cal) — снимается по времени оборотов между проходами фотодатчика;
//   • угол = интеграл скорости по таблице, на каждом проходе датчика — обнуляем (0 = середина флажка над датчиком);
//   • edge — стрелку руками ставят на границу секторов, она тикает до датчика: так узнаём, где границы;
//   • go / rune — ход с самой медленной ровной скоростью: два оборота меряем по датчику, потом ждём нужную долю оборота.
// Калибровка хранится в памяти платы (NVS) отдельно для каждого стенда: раздел "hand0".."hand7".
// Для стенда 2 — если своей ещё нет, берётся снятая основной прошивкой (раздел "runes").
#pragma once
#include <Preferences.h>

extern Adafruit_PWMServoDriver pca;
// 1500 = стоп: импульс снимаем совсем — у разных PCA9685 частота чуть разная, и «1500» у сервы
// может оказаться медленным вращением. Без импульса серва 360° стоит всегда.
inline void servoOut(int ch, int us) { if (us == 1500) pca.setPWM(ch, 0, 4096); else pca.writeMicroseconds(ch, us); }
void idle();                                  // хаб и монитор, пока стрелка едет (определено в main.cpp)
void hubLog(const char *fmt, ...);            // строка в монитор и на хаб (топик log)

const int   SECTORS     = 10;                 // 10 рун по кругу, сектор 36°
const uint32_t PASS_MIN_US = 30000;           // проходы чаще — дребезг датчика
const int   OFFS[] = {10, 15, 20, 25, 30, 40, 50, 70, 100, 150, 200, 300, 400};   // смещение импульса от 1500
const int   NOFF = sizeof(OFFS) / sizeof(OFFS[0]);

struct Hand {
  int   ch = -1;                              // стенд: канал PCA9685
  int   pin = -1;                             // его фотодатчик
  int   us = 1500;                            // текущий импульс
  float speed[2][NOFF];                       // [0] — импульс 1500-off, [1] — 1500+off, °/с; 0 — не крутится
  bool  calibrated = false;
  float tickDeg = 3.33f;                      // на сколько градусов уходит стрелка за толчок
  float edge = -1;                            // граница секторов от нуля датчика, -1 — не мерили
  float bnd[SECTORS];                         // обученные границы секторов, <0 — по 36°
  float roff[SECTORS] = {0};                  // поправка точки остановки для каждой руны, ° (roff K D)
  float rst[SECTORS], ren[SECTORS];           // старт / конец руны, ° от датчика, выставлены руками (rs K / re K); <0 — нет
  float angle = 0;                            // где стрелка сейчас (градусы вперёд от нуля датчика)
  bool  angleKnown = false;                   // был проход датчика или home/edge
  uint32_t lastUs = 0;
} H;
const int TICK_MS = 32;                       // длина толчка

// ---------- датчик: прерывание, середина флажка ----------
// Датчик на краю флажка может мигнуть (стенд 1: «пропал» на миг посреди прохода → два прохода подряд).
// Поэтому проход засчитываем, только когда датчик свободен уже MERGE_US; вернулся раньше — тот же проход.
const uint32_t MERGE_US = 150000;
volatile uint32_t passOnUs = 0, passOffUs = 0, passUs = 0, passWidth = 0, passCount = 0;
volatile bool passPending = false;            // флажок ушёл, ждём MERGE_US — не вернётся ли
uint32_t passSeen = 0;
void IRAM_ATTR passCommit() {
  passWidth = passOffUs - passOnUs;
  passUs = passOnUs + passWidth / 2;
  passOnUs = 0;
  passPending = false;
  passCount++;
}
void IRAM_ATTR onHandSensor() {
  uint32_t now = micros();
  bool over = digitalRead(H.pin) == SENSOR_ACTIVE;
  if (over) {
    if (passPending && now - passOffUs < MERGE_US) passPending = false;   // мигнул — проход продолжается
    else {
      if (passPending) passCommit();
      if (!passOnUs) passOnUs = now;
    }
  } else if (passOnUs && !passPending) {
    passOffUs = now;
    passPending = true;
  }
}
void passPoll() {                             // из loop/ожиданий: засчитать проход, если флажок не вернулся
  noInterrupts();
  if (passPending && micros() - passOffUs >= MERGE_US) passCommit();
  interrupts();
}
bool newPass() { passPoll(); if (passCount != passSeen) { passSeen = passCount; return true; } return false; }
bool handOver() { return H.pin >= 0 && digitalRead(H.pin) == SENSOR_ACTIVE; }

// ---------- серва ----------
void handUs(int us) {
  H.us = constrain(us, 500, 2500);
  servoOut(H.ch, H.us);
}

float wrap360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }

// Скорость при импульсе us — по таблице, линейно между точками
float speedAt(int us) {
  if (!H.calibrated) return 0;
  int off = us - 1500, side = off > 0, a = abs(off);
  if (a < OFFS[0]) return 0;
  for (int i = 1; i < NOFF; i++)
    if (a <= OFFS[i]) {
      float k = (a - OFFS[i - 1]) / (float)(OFFS[i] - OFFS[i - 1]);
      return H.speed[side][i - 1] + (H.speed[side][i] - H.speed[side][i - 1]) * k;
    }
  return H.speed[side][NOFF - 1];
}

// Импульс для нужной скорости (°/с, со знаком) — обратная таблица
int usFor(float v) {
  if (!H.calibrated || v == 0) return 1500;
  int side = -1;
  for (int s = 0; s < 2; s++)
    for (int i = 0; i < NOFF; i++)
      if (H.speed[s][i] != 0 && (H.speed[s][i] > 0) == (v > 0)) side = s;
  if (side < 0) return 1500;
  float a = fabsf(v), prevV = 0;
  int prevOff = OFFS[0];
  for (int i = 0; i < NOFF; i++) {
    float sv = fabsf(H.speed[side][i]);
    if (sv == 0) continue;
    if (a <= sv) {
      float k = prevV == 0 ? 1 : (a - prevV) / (sv - prevV);
      int off = prevV == 0 ? OFFS[i] : prevOff + (int)((OFFS[i] - prevOff) * k);
      return side ? 1500 + off : 1500 - off;
    }
    prevV = sv; prevOff = OFFS[i];
  }
  return side ? 1500 + OFFS[NOFF - 1] : 1500 - OFFS[NOFF - 1];
}

// ---------- калибровка в NVS ----------
void handSave() {
  Preferences p;
  p.begin(("hand" + String(H.ch)).c_str(), false);
  p.putBytes("speed", H.speed, sizeof(H.speed));
  p.putFloat("tick", H.tickDeg);
  p.putFloat("edge", H.edge);
  p.putBytes("bnd", H.bnd, sizeof(H.bnd));
  p.putBytes("roff", H.roff, sizeof(H.roff));
  p.putBytes("rst", H.rst, sizeof(H.rst));
  p.putBytes("ren", H.ren, sizeof(H.ren));
  p.end();
  Log.printf("[стрелка %d] калибровка сохранена\n", H.ch);
}

bool handLoadFrom(const char *ns) {
  Preferences p;
  if (!p.begin(ns, true)) return false;
  bool ok = p.getBytes("speed", H.speed, sizeof(H.speed)) == sizeof(H.speed);
  if (ok) {
    H.tickDeg = p.getFloat("tick", 3.33f);
    H.edge = p.getFloat("edge", -1);
    p.getBytes("bnd", H.bnd, sizeof(H.bnd));
    p.getBytes("roff", H.roff, sizeof(H.roff));
    p.getBytes("rst", H.rst, sizeof(H.rst));
    p.getBytes("ren", H.ren, sizeof(H.ren));
  }
  p.end();
  return ok;
}

// Выбрать стенд: подключить его датчик, загрузить его калибровку
void handSelect(int ch, int pin) {
  if (H.pin >= 0) detachInterrupt(digitalPinToInterrupt(H.pin));
  H = Hand();
  H.ch = ch; H.pin = pin;
  for (int i = 0; i < SECTORS; i++) H.bnd[i] = H.rst[i] = H.ren[i] = -1;
  const char *from = "";
  if (handLoadFrom(("hand" + String(ch)).c_str())) from = "своя";
  else if (ch == 2 && handLoadFrom("runes")) from = "из основной прошивки";
  H.calibrated = from[0];
  H.lastUs = micros();
  if (pin >= 0) attachInterrupt(digitalPinToInterrupt(pin), onHandSensor, CHANGE);
  passOnUs = 0; passPending = false; passSeen = passCount;
  Log.printf("[стрелка %d] датчик GPIO%d, калибровка: %s, граница секторов: %s\n", ch, pin,
                H.calibrated ? from : "нет — нужна cal", H.edge < 0 ? "не мерили (edge)" : (String(H.edge, 1) + "°").c_str());
}

void printTable() {
  Log.println("смещение  импульс −     °/с   |  импульс +     °/с");
  for (int i = 0; i < NOFF; i++)
    Log.printf("  %3d      %4d   %8.2f   |   %4d   %8.2f\n", OFFS[i], 1500 - OFFS[i], H.speed[0][i],
                  1500 + OFFS[i], H.speed[1][i]);
}

// Ждать следующий проход через датчик; 0 — не дождались
uint32_t waitPass(uint32_t timeoutMs) {
  uint32_t n0 = passCount, t0 = millis();
  while (passCount == n0) {
    if (millis() - t0 > timeoutMs) return 0;
    idle();
    delay(1);
  }
  return passUs;
}

// cal: на каждом импульсе — время одного оборота между проходами датчика
void handCalibrate() {
  Log.printf("[cal %d] калибровка: время оборота на каждом импульсе (несколько минут)\n", H.ch);
  for (int side = 0; side < 2; side++)
    for (int i = 0; i < NOFF; i++) {
      int us = side ? 1500 + OFFS[i] : 1500 - OFFS[i];
      handUs(us);
      delay(400);                                       // разгон
      float v = 0;
      for (int tries = 0; tries < 3 && v == 0; tries++) {
        uint32_t a = waitPass(8000), b = a ? waitPass(8000) : 0;
        if (!a || !b) break;
        float per = (b - a) / 1e6f;
        if (per >= 0.4f) v = 360.0f / per;              // быстрее 0,4 с на оборот серва не может — дребезг
      }
      H.speed[side][i] = side ? v : -v;
      Log.printf("[cal %d] %4d мкс: %s\n", H.ch, us, v ? (String(360.0f / v, 2) + " с/оборот").c_str() : "стоит");
    }
  handUs(1500);
  H.calibrated = true;
  printTable();
  handSave();
}

// ---------- где стрелка ----------
// Вызывать постоянно: ведём угол по скорости, на проходе датчика — ноль
void handTrack() {
  uint32_t now = micros();
  H.angle += speedAt(H.us) * (now - H.lastUs) / 1e6f;
  H.lastUs = now;
  if (newPass()) {
    float err = wrap360(H.angle + 180) - 180;
    if (H.angleKnown) Log.printf("[стрелка %d] проход датчика, ошибка оценки %+.1f°\n", H.ch, err);
    H.angle = speedAt(H.us) * (micros() - passUs) / 1e6f;   // середина флажка была чуть раньше
    H.angleKnown = true;
  }
  H.angle = wrap360(H.angle);
}

float bndOf(int k) { k = (k % SECTORS + SECTORS) % SECTORS; return H.bnd[k] >= 0 ? H.bnd[k] : wrap360(H.edge + 36.0f * k); }
// Руна под стрелкой: -1 — неизвестно (нет edge или угол ещё не знаем)
int handRune() {
  if (H.edge < 0 || !H.angleKnown) return -1;
  for (int k = 0; k < SECTORS; k++)
    if (wrap360(H.angle - bndOf(k)) < wrap360(bndOf(k + 1) - bndOf(k))) return k;
  return -1;
}

void tickOnce(int dir) {
  handUs(H.calibrated ? usFor(dir > 0 ? 140 : -140) : (dir > 0 ? 1550 : 1475));
  delay(TICK_MS);
  handUs(1500);
}

// Тиками вперёд через датчик: возвращает, на скольких тиках после середины флажка стоим; <0 — не нашли
float tickThroughSensor() {
  newPass();
  int ticks = 0, on = -1;
  while (ticks < 250) {
    tickOnce(+1); ticks++;
    delay(200);
    idle();
    if (handOver() && on < 0) on = ticks;
    if (!handOver() && on >= 0) {
      float center = (on + ticks - 1) / 2.0f;
      newPass();
      H.angle = (ticks - center) * H.tickDeg;
      H.angleKnown = true;
      return center;
    }
  }
  return -1;
}

// home: тиками вперёд до середины флажка — точный ноль
bool handHome() {
  if (tickThroughSensor() < 0) { Log.printf("[home %d] датчик не увидел стрелку за 250 тиков\n", H.ch); return false; }
  Log.printf("[home %d] ноль найден, стою на %.1f° после него\n", H.ch, H.angle);
  return true;
}

// edge: стрелка стоит РОВНО на границе двух секторов (поставили руками) — тикаем до датчика, считаем
bool handEdge() {
  Log.printf("[edge %d] стрелка на границе секторов — тикаю вперёд до датчика\n", H.ch);
  float center = tickThroughSensor();
  if (center < 0) { Log.printf("[edge %d] за 250 тиков датчик не увидел стрелку\n", H.ch); return false; }
  H.edge = wrap360(360.0f - center * H.tickDeg);
  for (int i = 0; i < SECTORS; i++) H.bnd[i] = -1;       // границы — заново по 36° от новой
  Log.printf("[edge %d] граница секторов на %.1f° от нуля датчика\n", H.ch, H.edge);
  handSave();
  return true;
}

// go: доехать до угла a непрерывным ходом.
// Самая медленная ровная скорость вперёд; первый проход над датчиком — точный ноль,
// от него едем a/360 оборота по СРЕДНЕМУ времени оборота и стоп.
// Обороты на стенде плавают на 5–8% — ждать двух одинаковых бесполезно; ошибка на дальних рунах ±10–15°,
// это меньше половины сектора (18°): стрелка в районе своей руны — этого достаточно.
float revS = 2.45f;                         // среднее время оборота на этой скорости, с (замеры 11.11: 2,37–2,57)
float lastGo = -1;                            // куда последний раз ставили стрелку (go A), ° от датчика
bool handGo(float a) {
  if (!H.calibrated) { hubLog("go: нет калибровки — сначала cal"); return false; }
  a = wrap360(a);
  handUs(usFor(140));
  newPass();
  uint32_t t0 = millis(), prev = 0, zero = 0;
  while (!zero) {
    if (millis() - t0 > (uint32_t)(revS * 4500)) {        // три оборота без датчика — что-то не так
      handUs(1500); hubLog("go: за 3 оборота датчик не увидел стрелку — стоп"); return false;
    }
    if (newPass()) {
      if (passWidth >= 300000) { hubLog("go: долгое касание датчика %lu мс — не в счёт", passWidth / 1000); continue; }
      // первые 0,6 с серва разгоняется — тот проход пропускаем; дальше два прохода подряд = замер оборота,
      // ноль — второй из них (оборот берём живой, а не средний: сжатый оборот сжимал все углы)
      if (millis() - t0 > 600) {
        if (prev) {
          float r = (passUs - prev) / 1e6f;
          float sp = fabsf(speedAt(H.us)), ex = sp > 1 ? 360.0f / sp : revS;   // оборот по таблице калибровки
          if (r > ex * 1.7f && r < ex * 2.6f) { hubLog("go: оборот %.2f с — датчик пропустил проход, беру половину", r); r /= 2; }
          if (r > ex * 0.6f && r < ex * 1.5f) { revS = r; zero = passUs; }
          else hubLog("go: оборот %.2f с (ждал ~%.2f) — сбой датчика, жду ещё", r, ex);
        }
        prev = passUs;
      }
    }
    idle();
    delay(1);
  }
  // после стопа серва доезжает по инерции ~17° (замер по фото 2026-12-07, стенд 1, оборот 3 с) — стоп раньше на столько
  const float COAST_S = 0.085f;                           // 0 → +17°, 0.14 → −11° по фото
  float dt = a / 360.0f * revS - COAST_S;
  if (dt < 0.25f) dt += revS;                              // близко за датчиком (ноль ещё не досчитан) — на следующем круге, по живому обороту
  uint32_t due = zero + (uint32_t)(dt * 1e6f);
  while ((int32_t)(micros() - due) < 0) { idle(); delay(1); }
  handUs(1500);
  H.angle = a;
  H.angleKnown = true;
  H.lastUs = micros();
  newPass();
  lastGo = a;
  hubLog("go: оборот %.2f с (замер), стою на %.0f°", revS, a);
  return true;
}

// rune: стрелку в середину сектора руны k
// Встать на T° от датчика. go сразу за датчиком перелетает (ноль известен только на выходе из датчика + доезд),
// поэтому T < GO_MIN берём с прошлого круга: go до датчика и щелчки вперёд (как в игре — только вперёд).
const float GO_MIN = 45;
void ticksFwd(int n);
bool handReach(float T) {
  float w = wrap360(T);
  return handGo(w);                                    // 2026-12-07: малые углы — go через лишний круг (щелчки копили ошибку, стенд 4)
  if (w >= GO_MIN) return handGo(w);
  int m = (int)ceilf((w + 30) / H.tickDeg);           // якорь ≈ 330° — go туда точный
  if (!handGo(wrap360(w + 360 - m * H.tickDeg))) return false;
  ticksFwd(m);
  return true;
}

// Стрелка встаёт в НАЧАЛО руны: граница сектора + AIM_DEG + своя поправка руны (adj/roff).
// Руна в игре «живёт» 5–10 с, пока стрелка тикает дальше, поэтому целимся в начало, а не в середину.
const float AIM_DEG = 5;
int lastRune = -1;                            // на какую руну стрелка ехала последней (для adj)
bool handRuneGo(int k) {
  if (H.edge < 0) { Log.printf("[rune %d] границы секторов не мерили — сначала edge\n", H.ch); return false; }
  lastRune = k;
  if (H.rst[k] >= 0) return handReach(H.rst[k]);        // старт руны выставлен руками (rs K)
  return handGo(bndOf(k) + AIM_DEG + H.roff[k]);
}

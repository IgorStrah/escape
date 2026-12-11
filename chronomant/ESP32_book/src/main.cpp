// Диагностика e-paper GDEH0576T81 (5.76", 920x680, SSD2677) на ESP32-S3 / ESP32-C3 / ESP32
//
// Проводка (ESP32-S3; для C3 и ESP32 см. #if ниже):
//   VCC -> 3V3    GND -> GND
//   DIN -> 11     CLK -> 12
//   CS  -> 10     DC  -> 9
//   RST -> 8      BUSY -> 7
//
// Команды в мониторе порта (115200):
//   d - проверка линий CS/DC/DIN/CLK по реакции BUSY
//   w - залить белым      b - залить чёрным
//   t - тестовый экран    a - стартовая анимация
//   h - рукописный текст + кристалл
//   g - комикс из 4 страниц (как при старте)   p - число перьев 1..6
//   r - перевернуть книжную ориентацию на 180°
//   m - кадр: окно вокруг штриха / весь экран   +/- - чернил за кадр
//   c - очистка перед сценой: мягкая (без вспышки) / полная
//   s - скорость SPI по кругу: 10 МГц / 4 МГц / 500 кГц
//   l - буквы по одной: замер скорости при разной частоте развёртки (PLL)

#include <Arduino.h>
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <GxEPD2_BW_SHM.h>
#include <Fonts/FreeMonoBold12pt7b.h>
#include <Fonts/FreeMonoBold24pt7b.h>
#include "strokes.h"
#include "hints.h"
#include <algorithm>
#ifdef WITH_BEACONS
#include <NimBLEDevice.h>
#endif
// Сеть, OTA и MQTT только при -DWITH_NET (env esp32-c3/ota); env esp32 - только экран
#ifdef WITH_NET
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"

// ---- Сеть и OTA (как в C3Base) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS - откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-book"
#define TOPIC_BASE   "quest/chronomage/book/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
#endif

#if CONFIG_IDF_TARGET_ESP32C3
// На C3 GPIO11-17 заняты флешем, 2/8/9 - strapping-пины загрузки, 18/19 - USB
#define PIN_SCK   4
#define PIN_MOSI  6
#define PIN_CS    7
#define PIN_DC    5
#define PIN_RST  10
#define PIN_BUSY  3
#elif CONFIG_IDF_TARGET_ESP32
// Классический ESP32: стандартная проводка GxEPD2 на VSPI
#define PIN_SCK  18
#define PIN_MOSI 23
#define PIN_CS    5
#define PIN_DC   17
#define PIN_RST  16
#define PIN_BUSY  4
#else
#define PIN_SCK  12
#define PIN_MOSI 11
#define PIN_CS   10
#define PIN_DC    9
#define PIN_RST   8
#define PIN_BUSY  7
#endif

// Полный буфер кадра: 920*680/8 = 78 КБ, плюс столько же в куче под теневой (прошлый) кадр.
// GxEPD2_BW_SHM нужен ради дифференциального обновления: у GDEH0576T81 только оно идёт
// без мигания всего экрана; обычная частичная запись (GxEPD2_BW) мигает целиком.

// Объект с кадровым буфером - в куче: у классического ESP32 статический DRAM его не вмещает.
// Создаётся в setup(): до него ESP32 ещё не отдал в кучу память Bluetooth и 78 КБ одним куском нет.
using Display = GxEPD2_BW_SHM<GxEPD2_576_GDEH0576T81, GxEPD2_576_GDEH0576T81::HEIGHT>;
Display* display = nullptr;

uint32_t spiHz = 10000000;  // 10 МГц; при мусоре на экране - "s" (4 МГц) и проверить провода

// ---------- Низкоуровневая проверка линий ----------

void hwReset() {
  digitalWrite(PIN_RST, LOW);  delay(10);
  digitalWrite(PIN_RST, HIGH); delay(200);  // даём контроллеру отработать сброс
  uint32_t t0 = millis();
  while (digitalRead(PIN_BUSY) == LOW && millis() - t0 < 500) {}
  delay(10);
}

void sendByte(uint8_t b, bool dcLevel, bool assertCs) {
  digitalWrite(PIN_DC, dcLevel);
  if (assertCs) digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(SPISettings(spiHz, MSBFIRST, SPI_MODE0));
  SPI.transfer(b);
  SPI.endTransaction();
  digitalWrite(PIN_CS, HIGH);
  digitalWrite(PIN_DC, HIGH);
}

// Сколько мс BUSY был в LOW (занят) после команды; 0 - контроллер не отреагировал
uint32_t busyTimeMs() {
  uint32_t t0 = micros();
  while (digitalRead(PIN_BUSY) == HIGH) {
    if (micros() - t0 > 20000) return 0;
  }
  uint32_t t1 = millis();
  while (digitalRead(PIN_BUSY) == LOW) {
    if (millis() - t1 > 3000) return 9999;
  }
  return max<uint32_t>(1, millis() - t1);
}

// PON (0x04, UC-совместимый режим SSD2677) заставляет контроллер включить преобразователь -> BUSY уходит в LOW на десятки мс.
// Отправляем её правильно и "неправильно": реагировать контроллер должен только на правильную.
uint32_t tryPowerOn(bool dcLevel, bool assertCs) {
  hwReset();
  sendByte(0x04, dcLevel, assertCs);
  uint32_t t = busyTimeMs();
  sendByte(0x02, LOW, true);  // POF
  busyTimeMs();
  return t;
}

void lineTest() {
  pinMode(PIN_CS, OUTPUT);   digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_DC, OUTPUT);   digitalWrite(PIN_DC, HIGH);
  pinMode(PIN_RST, OUTPUT);  digitalWrite(PIN_RST, HIGH);
  pinMode(PIN_BUSY, INPUT);

  Serial.printf("\n--- Проверка линий (SPI %lu Гц) ---\n", spiHz);

  uint32_t ok    = tryPowerOn(LOW,  true);   // правильно: DC=команда, CS активен
  uint32_t noCs  = tryPowerOn(LOW,  false);  // CS не активен
  uint32_t dcBad = tryPowerOn(HIGH, true);   // DC=данные вместо команды
  uint32_t ok2   = tryPowerOn(LOW,  true);   // повтор правильной

  Serial.printf("PON правильно:       %4lu мс  (ждём 10..500)\n", ok);
  Serial.printf("PON без CS:          %4lu мс  (ждём 0)\n", noCs);
  Serial.printf("PON с DC=данные:     %4lu мс  (справочно: SSD2677 может реагировать и так)\n", dcBad);
  Serial.printf("PON правильно ещё:   %4lu мс  (ждём 10..500)\n", ok2);

  bool reacts = ok > 0 && ok2 > 0 && ok < 9999;
  if (!reacts)
    Serial.printf("!! Нет реакции на PON: проверь DIN(%d), CLK(%d), CS(%d), DC(%d), BUSY(%d), RST(%d), питание 3V3; возможно DIN/CLK перепутаны\n",
                  PIN_MOSI, PIN_SCK, PIN_CS, PIN_DC, PIN_BUSY, PIN_RST);
  else if (noCs > 0)
    Serial.printf("!! Реагирует без CS: CS не на %d или CS на адаптере замкнут на землю\n", PIN_CS);
  else
    Serial.printf("OK Команды и CS работают. Если картинка мусор - проверь DC(%d), шлейф, пробуй 's' (медленный SPI)\n", PIN_DC);

  // Вернуть пины библиотеке: при следующей отрисовке GxEPD2 сделает сброс сама
  SPI.end();
  SPI.begin(PIN_SCK, -1, PIN_MOSI, -1);
}

// ---------- Отрисовка через GxEPD2 ----------

void fill(uint16_t color) {
  uint32_t t0 = millis();
  display->setFullWindow();
  display->firstPage();
  do { display->fillScreen(color); } while (display->nextPage());
  display->hibernate();
  Serial.printf("Заливка готова за %lu мс\n", millis() - t0);
}

// Тестовая сцена по слоям: рисуются слои 1..upTo (для анимации появления)
const int SCENE_LAYERS = 6;

void drawScene(int upTo) {
  display->fillScreen(GxEPD_WHITE);
  display->setTextColor(GxEPD_BLACK);

  if (upTo >= 1) {
    display->drawRect(0, 0, display->width(), display->height(), GxEPD_BLACK);
    display->drawRect(4, 4, display->width() - 8, display->height() - 8, GxEPD_BLACK);
  }
  if (upTo >= 2) {
    display->setFont(&FreeMonoBold24pt7b);
    display->setCursor(40, 80);
    display->print("Chronomant Book");
  }
  if (upTo >= 3) {
    display->setFont(&FreeMonoBold12pt7b);
    display->setCursor(40, 130);
    display->printf("GDEH0576T81  %dx%d", display->width(), display->height());
    display->setCursor(40, 160);
    display->printf("ESP32-S3, SPI %lu Hz", spiHz);
  }
  if (upTo >= 4) display->drawCircle(150, 320, 80, GxEPD_BLACK);
  if (upTo >= 5) {
    display->fillRect(300, 240, 160, 160, GxEPD_BLACK);
    display->drawLine(520, 240, 760, 400, GxEPD_BLACK);
    display->drawLine(520, 400, 760, 240, GxEPD_BLACK);
  }
  if (upTo >= 6) {
    for (int x = 20; x < 900; x += 20)
      for (int y = 600; y < 660; y += 20)
        if (((x + y) / 20) % 2) display->fillRect(x, y, 20, 20, GxEPD_BLACK);
  }
}

void drawTestScreen() {
  uint32_t t0 = millis();
  display->setFullWindow();
  display->firstPage();
  do { drawScene(SCENE_LAYERS); } while (display->nextPage());
  display->hibernate();
  Serial.printf("Тестовый экран готов за %lu мс\n", millis() - t0);
}

// Стартовая анимация: полная очистка в белый, затем слои появляются по одному.
// Частичное окно - на весь экран: у SSD2677 частичная запись в под-область RAM не работает.
void startupAnimation() {
  uint32_t t0 = millis();
  display->setFullWindow();
  display->firstPage();
  do { display->fillScreen(GxEPD_WHITE); } while (display->nextPage());

  for (int layer = 1; layer <= SCENE_LAYERS; layer++) {
    display->setPartialWindow(0, 0, display->width(), display->height());
    display->firstPage();
    do { drawScene(layer); } while (display->nextPage());
  }
  display->hibernate();
  Serial.printf("Анимация готова за %lu мс\n", millis() - t0);
}

// ---------- Рукописная анимация ----------
//
// Траектории пера лежат в strokes.h (генерирует tools/gen_strokes.py).
// Каждый кадр перо проходит inkPerFrame пикселей пути, затем частичное обновление экрана.

// Чернил за кадр, px пути. Меньше - плавнее и медленнее.
float inkText = 50;
float inkCrystal = 70;
// true - на экран уходит только прямоугольник вокруг свежего штриха (быстро);
// false - весь экран каждый кадр (медленнее, запасной вариант)
bool windowed = true;

// Ритм письма
const float JITTER = 0.25f;        // разброс чернил за кадр, ±25%
const float EASE_IN_PX = 12;       // разгон пера в начале штриха
const float EASE_OUT_PX = 8;       // торможение в конце
const float LIFT_SHORT_PX = 30;    // отрыв дальше этого - короткая пауза (новая буква)
const float LIFT_LONG_PX = 60;     // дальше этого - длинная пауза (новое слово/строка)
const uint32_t PAUSE_SHORT_MS = 120;
const uint32_t PAUSE_LONG_MS = 400;
// Форма линии
const float TAPER_PX = 4;          // тонкие кончики штриха (1 px)

struct PenPlayer {
  const int16_t* pts;
  size_t n;           // число int16 в массиве
  size_t i = 0;       // индекс текущей точки (в int16, шаг 2)
  float t = 0;        // пройдено вдоль текущего отрезка, px
  bool penDown = false;
  float strokeLen = 0, strokePos = 0;  // длина текущего штриха и где на нём перо
  float segSpeed = 1;                  // замедление на изгибе в начале отрезка
  float lastX = -1, lastY = -1;        // где перо оторвалось
  uint32_t pauseMs = 0;                // пауза после кадра (отрыв пера)
  int16_t x0, y0, x1, y1;              // область, закрашенная за текущий кадр

  PenPlayer(const int16_t* p, size_t len) : pts(p), n(len) { resetDirty(); }

  bool done() const { return i + 1 >= n; }
  void resetDirty() { x0 = y0 = INT16_MAX; x1 = y1 = INT16_MIN; }
  bool dirty() const { return x1 >= x0; }

  void mark(int16_t x, int16_t y, int16_t r) {
    x0 = min<int16_t>(x0, x - r); x1 = max<int16_t>(x1, x + r + 1);
    y0 = min<int16_t>(y0, y - r); y1 = max<int16_t>(y1, y + r);
  }

  // Мазок пера: тонкий на кончиках штриха, с нажимом на движении вниз
  void dab(float x, float y, float dx, float dy) {
    int16_t cx = lroundf(x), cy = lroundf(y);
    bool tip = strokePos < TAPER_PX || strokeLen - strokePos < TAPER_PX;
    if (tip) {
      display->drawPixel(cx, cy, GxEPD_BLACK);
      mark(cx, cy, 0);
      return;
    }
    display->fillCircle(cx, cy, 1, GxEPD_BLACK);
    if (dy > 0 && dy > fabsf(dx) * 0.7f)  // штрих вниз - нажим, линия на пиксель толще
      display->fillCircle(cx + 1, cy, 1, GxEPD_BLACK);
    mark(cx, cy, 1);
  }

  float strokeLength(size_t from) const {
    float L = 0;
    for (size_t k = from; k + 3 < n && pts[k + 2] != PEN_UP; k += 2)
      L += hypotf(pts[k + 2] - pts[k], pts[k + 3] - pts[k + 1]);
    return L;
  }

  // Замедление на изгибе: чем круче поворот в начале отрезка k, тем медленнее
  float turnSpeed(size_t k) const {
    if (k < 2 || pts[k - 2] == PEN_UP || k + 3 >= n || pts[k + 2] == PEN_UP) return 1;
    float ax = pts[k] - pts[k - 2], ay = pts[k + 1] - pts[k - 1];
    float bx = pts[k + 2] - pts[k], by = pts[k + 3] - pts[k + 1];
    float la = hypotf(ax, ay), lb = hypotf(bx, by);
    if (la < 0.5f || lb < 0.5f) return 1;
    float c = constrain((ax * bx + ay * by) / (la * lb), -1.0f, 1.0f);
    float turn = acosf(c) / HALF_PI;          // 0 - прямо, 1 - поворот на 90°
    return 1.0f - 0.45f * min(1.0f, turn);
  }

  float speedAt() const {
    float v = segSpeed;
    if (strokePos < EASE_IN_PX) v *= 0.5f + 0.5f * strokePos / EASE_IN_PX;
    float left = strokeLen - strokePos;
    if (left < EASE_OUT_PX) v *= 0.6f + 0.4f * left / EASE_OUT_PX;
    return v;
  }

  // Рисует, пока не кончится бюджет кадра, штрих не оборвётся далёким отрывом или путь.
  // Бюджет тратится с учётом скорости: на изгибах и кончиках перо идёт медленнее.
  bool advance(float budget) {
    pauseMs = 0;
    while (budget > 0 && !done()) {
      int16_t ax = pts[i], ay = pts[i + 1];
      if (ax == PEN_UP) { i += 2; penDown = false; t = 0; continue; }

      if (!penDown) {
        // Начало нового штриха: если перо прыгает далеко - кадр заканчиваем и держим паузу
        float jump = lastX < 0 ? 0 : hypotf(ax - lastX, ay - lastY);
        if (jump > LIFT_SHORT_PX && dirty()) {
          pauseMs = jump > LIFT_LONG_PX ? PAUSE_LONG_MS : PAUSE_SHORT_MS;
          lastX = -1;  // пауза уже учтена
          return false;
        }
        strokeLen = strokeLength(i);
        strokePos = 0;
        penDown = true;
        dab(ax, ay, 0, 0);
      }
      if (i + 3 >= n || pts[i + 2] == PEN_UP) {
        lastX = ax; lastY = ay;
        i += 2; t = 0;
        continue;
      }

      int16_t bx = pts[i + 2], by = pts[i + 3];
      float dx = bx - ax, dy = by - ay;
      float len = hypotf(dx, dy);
      if (t == 0) segSpeed = turnSpeed(i);
      // Шаг 1 px: каждый пиксель пути стоит 1/скорость единиц бюджета
      while (t < len && budget > 0) {
        t = min(len, t + 1.0f);
        strokePos += 1.0f;
        budget -= 1.0f / speedAt();
        float k = t / len;
        dab(ax + dx * k, ay + dy * k, dx, dy);
      }
      if (t >= len) { i += 2; t = 0; }
    }
    return done();
  }
};

void showFrame(PenPlayer& pen) {
  if (!pen.dirty()) return;
  if (windowed) {
    // Запас в 8 px: displayWindow сам выравнивает x по 8
    int16_t x = max(0, pen.x0 - 8), y = max(0, pen.y0 - 8);
    int16_t w = min<int16_t>(display->width(), pen.x1 + 9) - x;
    int16_t h = min<int16_t>(display->height(), pen.y1 + 9) - y;
    display->displayWindow(x, y, w, h);
  } else {
    display->display(true);
  }
  pen.resetDirty();
}

void playStrokes(const int16_t* pts, size_t len, float inkPerFrame) {
  PenPlayer pen(pts, len);
  int frames = 0;
  uint32_t t0 = millis(), paused = 0;
  bool finished;
  do {
    float budget = inkPerFrame * (1.0f + JITTER * (random(-1000, 1001) / 1000.0f));
    finished = pen.advance(budget);
    showFrame(pen);
    frames++;
    if (pen.pauseMs) { delay(pen.pauseMs); paused += pen.pauseMs; }
  } while (!finished);
  uint32_t dt = millis() - t0;
  Serial.printf("  %d кадров за %lu мс (%lu мс/кадр без пауз, паузы %lu мс)\n",
                frames, dt, (dt - paused) / frames, paused);
}

// Несколько перьев сразу: траектория режется по отрывам пера на penCount кусков
// примерно равной длины, куски рисуются параллельно. Кадр стоит те же 0.4 с,
// а за него продвигаются все перья - сцена идёт в penCount раз быстрее.
const int MAX_PENS = 6;

void playMulti(const int16_t* pts, size_t len, int penCount, float inkPerFrame) {
  // Полная длина пути и границы штрихов
  float total = 0;
  for (size_t k = 0; k + 3 < len; k += 2)
    if (pts[k] != PEN_UP && pts[k + 2] != PEN_UP) total += hypotf(pts[k + 2] - pts[k], pts[k + 3] - pts[k + 1]);

  penCount = constrain(penCount, 1, MAX_PENS);
  size_t cut[MAX_PENS + 1];
  cut[0] = 0;
  int c = 1;
  float acc = 0;
  for (size_t k = 0; k + 3 < len && c < penCount; k += 2) {
    if (pts[k] != PEN_UP && pts[k + 2] != PEN_UP) acc += hypotf(pts[k + 2] - pts[k], pts[k + 3] - pts[k + 1]);
    if (pts[k + 2] == PEN_UP && acc >= total * c / penCount) cut[c++] = k + 4;  // сразу после маркера
  }
  penCount = c;
  cut[penCount] = len;

  PenPlayer* pens[MAX_PENS];
  for (int p = 0; p < penCount; p++) pens[p] = new PenPlayer(pts + cut[p], cut[p + 1] - cut[p]);

  int frames = 0;
  uint32_t t0 = millis();
  for (;;) {
    bool allDone = true;
    int16_t x0 = INT16_MAX, y0 = INT16_MAX, x1 = INT16_MIN, y1 = INT16_MIN;
    for (int p = 0; p < penCount; p++) {
      PenPlayer& pen = *pens[p];
      if (!pen.done()) {
        float budget = inkPerFrame * (1.0f + JITTER * (random(-1000, 1001) / 1000.0f));
        pen.advance(budget);  // пауза на отрыве здесь просто обрывает кадр этого пера
      }
      if (pen.dirty()) {
        x0 = min(x0, pen.x0); y0 = min(y0, pen.y0);
        x1 = max(x1, pen.x1); y1 = max(y1, pen.y1);
        pen.resetDirty();
      }
      allDone &= pen.done();
    }
    if (x1 >= x0) {
      int16_t x = max(0, x0 - 8), y = max(0, y0 - 8);
      int16_t w = min<int16_t>(display->width(), x1 + 9) - x;
      int16_t h = min<int16_t>(display->height(), y1 + 9) - y;
      display->displayWindow(x, y, w, h);
      frames++;
    }
    if (allDone) break;
  }
  for (int p = 0; p < penCount; p++) delete pens[p];
  Serial.printf("  %d перьев, %d кадров за %lu мс\n", penCount, frames, millis() - t0);
}

// Очистка в белый без чёрной вспышки: быстрым дифференциальным обновлением.
// Что сейчас на экране, после включения неизвестно, поэтому говорим контроллеру
// «было всё чёрное, стало всё белое» - каждый пиксель получает импульс в белый.
// Быстрый waveform чистит хуже полного: при заметных призраках помогает 'w' (полная заливка).
bool softClear = true;

void clearToWhiteSoft() {
  const int16_t W = GxEPD2_576_GDEH0576T81::WIDTH, H = GxEPD2_576_GDEH0576T81::HEIGHT;
  const int16_t STRIP = 40;
  static uint8_t wasBlack[W / 8 * STRIP], nowWhite[W / 8 * STRIP];
  memset(wasBlack, 0x00, sizeof(wasBlack));
  memset(nowWhite, 0xFF, sizeof(nowWhite));
  for (int16_t y = 0; y < H; y += STRIP)
    display->epd2.writeNative(wasBlack, nowWhite, 0, y, W, min<int16_t>(STRIP, H - y), false, false, false);
  display->epd2.refresh(true);
  // Синхронизируем теневой буфер библиотеки с экраном (ещё одно быстрое обновление,
  // визуально ничего не меняет - экран уже белый)
  display->setFullWindow();
  display->fillScreen(GxEPD_WHITE);
  display->display(true);
}

void clearToWhite() {
  uint32_t t0 = millis();
  if (softClear) {
    clearToWhiteSoft();
  } else {
    display->setFullWindow();
    display->fillScreen(GxEPD_WHITE);
    display->display(false);  // полное обновление: мигает, зато чистит призраки
  }
  Serial.printf("Очистка (%s) за %lu мс\n", softClear ? "мягкая" : "полная", millis() - t0);
}

void handwritingScene() {
  Serial.printf("Сцена: кадр - %s, чернил %.0f/%.0f px\n", windowed ? "окно" : "весь экран", inkText, inkCrystal);
  display->setRotation(0);
  clearToWhite();

  Serial.println("Пишу текст...");
  playStrokes(TEXT_STROKES, TEXT_STROKES_len, inkText);
  delay(1500);
  Serial.println("Рисую кристалл...");
  playStrokes(CRYSTAL_STROKES, CRYSTAL_STROKES_len, inkCrystal);
  // Не hibernate: после глубокого сна контроллер забывает быстрый режим, а библиотека
  // считает, что он включён - следующая сцена шла бы медленным миганием.
  // powerOff отключает только питание панели, регистры сохраняются.
  display->powerOff();
}

// Подсказки: картинка не пишется пером, а проявляется - вся сразу, сначала редкими
// точками, потом тонкой линией, потом всё толще. Два слоя: сначала сама сцена,
// потом поверх неё подсказка. Каждая ступень - одно быстрое обновление экрана (~0.4 с).
uint8_t bookRotation = 1;        // 1 или 3 - в какую сторону повёрнут экран в книге
uint32_t pageHoldMs = 3000;      // сколько картинка висит перед следующей (демо)
uint32_t layerPauseMs = 400;     // пауза между сценой и подсказкой

struct DevelopStep { uint8_t every; uint8_t width; };  // точка через every px, толщина 1-3
const DevelopStep DEVELOP_BASE[] = {{4, 1}, {1, 1}, {1, 2}, {1, 3}};
const DevelopStep DEVELOP_TOP[] = {{3, 1}, {1, 1}, {1, 3}};

// Все штрихи слоя одной ступенью проявления
void inkAll(const int16_t* pts, size_t n, const DevelopStep& st) {
  for (size_t i = 0; i + 3 < n; i += 2) {
    if (pts[i] == PEN_UP || pts[i + 2] == PEN_UP) continue;
    float ax = pts[i], ay = pts[i + 1], dx = pts[i + 2] - ax, dy = pts[i + 3] - ay;
    int len = max(1, (int)lroundf(hypotf(dx, dy)));
    for (int t = 0; t <= len; t++) {
      // Шаг точек привязан к координатам, а не к началу отрезка: на стыках нет сгустков
      int16_t x = lroundf(ax + dx * t / len), y = lroundf(ay + dy * t / len);
      if ((x + y) % st.every) continue;
      if (st.width >= 3) display->fillCircle(x, y, 1, GxEPD_BLACK);
      else {
        display->drawPixel(x, y, GxEPD_BLACK);
        if (st.width == 2) display->drawPixel(x + 1, y, GxEPD_BLACK);
      }
    }
  }
}

template <size_t N>
void developLayer(const int16_t* pts, size_t n, const DevelopStep (&steps)[N]) {
  for (const DevelopStep& st : steps) {
    inkAll(pts, n, st);
    display->display(true);
  }
}

// Залить белым многоугольники (то, что подсказка закрывает собой, например ладонь)
void eraseAll(const int16_t* pts, size_t n) {
  for (size_t from = 0; from < n;) {
    size_t to = from;
    while (to < n && pts[to] != PEN_UP) to += 2;
    int cnt = (to - from) / 2;
    if (cnt >= 3) {
      int16_t y0 = INT16_MAX, y1 = INT16_MIN;
      for (int k = 0; k < cnt; k++) { y0 = min(y0, pts[from + 2 * k + 1]); y1 = max(y1, pts[from + 2 * k + 1]); }
      int16_t xs[64];
      for (int16_t y = y0; y <= y1; y++) {   // построчно: точки пересечения с рёбрами, заливка между парами
        int m = 0;
        for (int k = 0; k < cnt && m < 64; k++) {
          int16_t ax = pts[from + 2 * k], ay = pts[from + 2 * k + 1];
          int j = (k + 1) % cnt;
          int16_t bx = pts[from + 2 * j], by = pts[from + 2 * j + 1];
          if ((ay <= y) != (by <= y)) xs[m++] = ax + (int32_t)(y - ay) * (bx - ax) / (by - ay);
        }
        std::sort(xs, xs + m);
        for (int k = 0; k + 1 < m; k += 2) display->drawFastHLine(xs[k], y, xs[k + 1] - xs[k] + 1, GxEPD_WHITE);
      }
    }
    from = to + 2;
  }
}

struct Hint {
  const char* id;            // маячок задания bk:<id>
  const int16_t* base; size_t nBase;
  const int16_t* top; size_t nTop;
  const int16_t* erase; size_t nErase;
};
#define HINT(id, NAME) {id, NAME##_BASE, NAME##_BASE_len, NAME##_TOP, NAME##_TOP_len, NAME##_ERASE, NAME##_ERASE_len}
// У одного маячка может быть несколько картинок подряд - они сменяют друг друга, пока книга рядом
const Hint HINTS[] = {
  HINT("lights", HINT_LIGHTS),
  HINT("scales", HINT_SCALES),
  HINT("masks", HINT_MASKS),
  HINT("candlestermo", HINT_CANDLES),
  HINT("candlestermo", HINT_PELTIER),
};
const size_t N_HINTS = sizeof(HINTS) / sizeof(HINTS[0]);

void developHint(const Hint& h) {
  uint32_t t0 = millis();
  display->setRotation(bookRotation);
  clearToWhite();
  display->setFullWindow();
  developLayer(h.base, h.nBase, DEVELOP_BASE);
  uint32_t t1 = millis();
  delay(layerPauseMs);
  eraseAll(h.erase, h.nErase);           // уходит на экран вместе с первой ступенью подсказки
  developLayer(h.top, h.nTop, DEVELOP_TOP);
  display->powerOff();
  Serial.printf("  сцена за %lu мс, вся картинка за %lu мс\n", t1 - t0, millis() - t0);
}

// Демо: все подсказки по очереди; demoLoop - крутить по кругу без остановки ('x' - вкл/выкл).
// В книге с маячками демо по кругу выключено - картинку выбирает ближайшее задание.
#ifdef WITH_BEACONS
bool demoLoop = false;
#else
bool demoLoop = true;
#endif

void comicScene() {
  for (size_t k = 0; k < N_HINTS; k++) {
    if (k) delay(pageHoldMs);
    Serial.printf("Подсказка %s\n", HINTS[k].id);
    developHint(HINTS[k]);
  }
}

#ifdef WITH_BEACONS
// ---------- Маячки заданий ----------
// Платы заданий шлют BLE-маячок с именем bk:<id> (chronomant/lib/BookBeacon) на минимальной
// мощности - его слышно только вплотную. Логика (см. BookBeaconTest/README.md):
//   услышала bk:<id> при любом уровне -> подсказка этого задания;
//   слышно два сразу -> берём более сильный (сглаженный RSSI);
//   LOST_MS без сигнала -> подсказка гаснет (страница белеет).
#define MAX_BEACONS 8
#define LOST_MS     3500
#define EMA_K       0.3f       // сглаживание ~3 пакета
uint32_t nextPicMs = 8000;     // у задания с несколькими картинками - через сколько показать следующую

struct Beacon { char id[16]; float ema; int last; uint32_t seenMs; uint32_t count; };
static Beacon beacons[MAX_BEACONS];
static int nBeacons = 0;
static portMUX_TYPE beaconMux = portMUX_INITIALIZER_UNLOCKED;

class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    std::string name = dev->getName();
    if (name.rfind("bk:", 0) != 0) return;
    const char* id = name.c_str() + 3;
    int rssi = dev->getRSSI();
    portENTER_CRITICAL(&beaconMux);
    int i = 0;
    while (i < nBeacons && strcmp(beacons[i].id, id) != 0) i++;
    if (i == nBeacons && nBeacons < MAX_BEACONS) {
      strlcpy(beacons[i].id, id, sizeof(beacons[i].id));
      beacons[i].seenMs = 0;
      beacons[i].count = 0;
      nBeacons++;
    }
    if (i < nBeacons) {
      Beacon& b = beacons[i];
      if (millis() - b.seenMs > LOST_MS) b.ema = rssi;   // вернулся после пропажи - с чистого листа
      b.ema += EMA_K * (rssi - b.ema);
      b.last = rssi;
      b.seenMs = millis();
      b.count++;
    }
    portEXIT_CRITICAL(&beaconMux);
  }
} scanCb;

void beaconsBegin() {
  NimBLEDevice::init("");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCb, true);   // true - каждый пакет, не только первый
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(100);                    // слушаем непрерывно
  scan->setDuplicateFilter(false);
  scan->start(0, false, true);             // 0 - без конца
}

// Ближайшее слышимое задание или "" если рядом ничего
void nearestTask(char* out, size_t len) {
  out[0] = 0;
  float best = -1000;
  uint32_t now = millis();
  portENTER_CRITICAL(&beaconMux);
  for (int i = 0; i < nBeacons; i++)
    if (now - beacons[i].seenMs < LOST_MS && beacons[i].ema > best) {
      best = beacons[i].ema;
      strlcpy(out, beacons[i].id, len);
    }
  portEXIT_CRITICAL(&beaconMux);
}

// Следующая картинка задания id после from (по кругу); -1 если у задания картинок нет
int nextHintOf(const char* id, int from) {
  for (size_t k = 1; k <= N_HINTS; k++) {
    int j = (from + k) % N_HINTS;
    if (strcmp(HINTS[j].id, id) == 0) return j;
  }
  return -1;
}

// Отладка: внизу страницы строка со всеми слышимыми маячками (сглаженный уровень, дБм),
// ближайший помечен '*'; раз в секунду то же в порт с последним уровнем и числом пакетов.
bool beaconDebug = true;       // 'v' - вкл/выкл

void beaconDebugTick(const char* nearest) {
  static uint32_t lastLog = 0, lastDraw = 0;
  static char shown[96] = "";
  uint32_t now = millis();
  if (now - lastLog < 1000) return;
  lastLog = now;

  Beacon snap[MAX_BEACONS]; int n;
  portENTER_CRITICAL(&beaconMux);
  n = nBeacons; memcpy(snap, beacons, sizeof(snap));
  for (int i = 0; i < nBeacons; i++) beacons[i].count = 0;   // пакетов за секунду
  portEXIT_CRITICAL(&beaconMux);

  char line[96]; int len = 0;
  line[0] = 0;
  Serial.printf("[%5lu]", (unsigned long)(now / 1000));
  for (int i = 0; i < n; i++) {
    if (now - snap[i].seenMs >= LOST_MS) continue;
    bool best = strcmp(snap[i].id, nearest) == 0;
    Serial.printf("  %s%s %.0f (посл %d, %lu/с)", best ? "*" : "", snap[i].id, snap[i].ema, snap[i].last,
                  (unsigned long)snap[i].count);
    len += snprintf(line + len, sizeof(line) - len, "%s%s%.4s %.0f", len ? " " : "", best ? "*" : "",
                    snap[i].id, snap[i].ema);
  }
  Serial.println(len ? "" : "  нет маячков");

  // На экран - не чаще раза в 2 с и только если строка изменилась (частичное обновление полосы)
  if (!beaconDebug || strcmp(line, shown) == 0 || now - lastDraw < 2000) return;
  lastDraw = now;
  strlcpy(shown, line, sizeof(shown));
  const int16_t Y = 862, HGT = 36;
  display->setRotation(bookRotation);
  display->setPartialWindow(0, Y, display->width(), HGT);
  display->firstPage();
  do {
    display->fillRect(0, Y, display->width(), HGT, GxEPD_WHITE);
    display->setFont(&FreeMonoBold12pt7b);
    display->setTextColor(GxEPD_BLACK);
    display->setCursor(24, Y + 26);
    display->print(len ? line : "---");
  } while (display->nextPage());
  display->setFullWindow();
  display->powerOff();
}

void bookLoop() {
  static char shownTask[16] = "";
  static int shownHint = -1;
  static uint32_t shownMs = 0;
  char task[16];
  nearestTask(task, sizeof(task));
  beaconDebugTick(task);

  if (strcmp(task, shownTask) != 0) {
    if (task[0]) Serial.printf("Рядом задание %s\n", task);
    else Serial.println("Рядом ничего - страница белеет");
    strlcpy(shownTask, task, sizeof(shownTask));
    shownHint = -1;
    if (!task[0]) {
      display->setRotation(bookRotation);
      clearToWhite();
      display->powerOff();
      return;
    }
  } else if (!task[0] || shownHint < 0 || millis() - shownMs < nextPicMs) {
    return;
  }
  // Новое задание - его первая картинка; то же задание - следующая, если их несколько
  int k = nextHintOf(task, shownHint < 0 ? N_HINTS - 1 : shownHint);
  if (k < 0) { Serial.printf("  для %s картинки нет\n", task); shownHint = -2; return; }
  if (k == shownHint) { shownMs = millis(); return; }   // картинка одна - уже на экране
  shownHint = k;
  developHint(HINTS[k]);
  shownMs = millis();
}
#endif

void applySpiSpeed() {
  display->epd2.selectSPI(SPI, SPISettings(spiHz, MSBFIRST, SPI_MODE0));
}

// ---------- Скорость обновления: буквы по одной ----------
// Быстрый (дифференциальный) режим SSD2677 берёт waveform из OTP по датчику температуры.
// Подмена температуры (E0=0x02 + E6) проверена 2026-09-25: выключает быстрый режим, кадр 960 мс вместо 440.
// Другая ручка - PLL (0x30), частота кадров развёртки: waveform задан в кадрах,
// выше частота - короче обновление (ценой контраста). По даташиту: бит 3 - динамическая частота
// (берётся из OTP, FR игнорируется - так 0x08..0x0F и дали одинаковые 397 мс), FR[2:0]:
// 0=12.5, 1=25, 2=50 (POR), 3=65, 4=75, 5=85 Гц.
struct SpeedMode { const char* name; uint8_t pll; };
const SpeedMode SPEED_MODES[] = {
  {"dyn", 0x08},   // штатно (драйвер GxEPD2)
  {"50",  0x02},
  {"65",  0x03},
  {"75",  0x04},
  {"85",  0x05},
  {"x6",  0x06},   // вне таблицы даташита
  {"x7",  0x07},
  {"dyn", 0x08},   // снова штатно - вернуть как было
};
const int SPEED_MODES_N = sizeof(SPEED_MODES) / sizeof(SPEED_MODES[0]);

void sendCmd(uint8_t c) { sendByte(c, LOW, true); }
void sendData(uint8_t d) { sendByte(d, HIGH, true); }
void waitIdle(uint32_t ms) {
  uint32_t t0 = millis();
  while (digitalRead(PIN_BUSY) == LOW && millis() - t0 < ms) delay(1);
}

void applySpeedMode(const SpeedMode& m) {
  sendCmd(0x30); sendData(m.pll);
  waitIdle(200);
}

// Окно вокруг области; displayWindow сам выравнивает x по 8
uint32_t showArea(int16_t x, int16_t y, int16_t w, int16_t h) {
  uint32_t t0 = millis();
  display->displayWindow(max<int16_t>(0, x), max<int16_t>(0, y), w, h);
  return millis() - t0;
}

// Каждая строка - свой режим: подпись, затем буквы по одной (одна буква = одно обновление), в конце - мс на букву
void letterScene() {
  const char* text = "abcdefghijklmnop";
  display->setRotation(0);
  clearToWhite();
  display->setFont(&FreeMonoBold24pt7b);
  display->setTextColor(GxEPD_BLACK);
  const int16_t ADV = 28, LINE = 90, ASC = 34, DESC = 12;
  for (int k = 0; k < SPEED_MODES_N; k++) {
    const SpeedMode& m = SPEED_MODES[k];
    int16_t y = 50 + k * LINE, x = 10;
    display->setCursor(x, y);
    display->print(m.name);
    showArea(x, y - ASC, ADV * 5, ASC + DESC);   // подпись - стандартным режимом, заодно включает быстрый
    applySpeedMode(m);
    x += ADV * 5;
    uint32_t sum = 0;
    for (const char* c = text; *c; c++, x += ADV) {
      display->setCursor(x, y);
      display->print(*c);
      sum += showArea(x - 4, y - ASC, ADV + 8, ASC + DESC);
    }
    uint32_t per = sum / strlen(text);
    Serial.printf("Режим %s (PLL 0x%02X): %lu мс на букву\n", m.name, m.pll, per);
    char b[12]; snprintf(b, sizeof(b), "%lu", per);
    applySpeedMode(SPEED_MODES[0]);              // итог - стандартным, чтобы точно читался
    display->setCursor(x + ADV, y);
    display->print(b);
    showArea(x + ADV - 4, y - ASC, ADV * 4 + 8, ASC + DESC);
  }
  applySpeedMode(SPEED_MODES[0]);
  display->setFont(nullptr);
  display->powerOff();
}

void printHelp() {
  Serial.println("\nКоманды: d - проверка линий, w - белый, b - чёрный, t - тест, a - анимация, h - рукопись, g - подсказки (проявление), x - подсказки по кругу вкл/выкл, v - строка маячков на экране, r - перевернуть книгу, m - режим кадра, c - мягкая/полная очистка, +/- чернил за кадр, s - скорость SPI, l - буквы по одной (скорость режимов)");
}

#ifdef WITH_NET
static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println("[OTA] сеть и хаб есть - прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] нет сети/хаба 5 мин - ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

static void wifiBegin() {
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);   // сильнейшая точка
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

static void wifiCheck() {
  static uint32_t downSince = 0;
  if (WiFi.status() == WL_CONNECTED) { downSince = 0; return; }
  if (downSince == 0) { downSince = millis(); return; }
  if (millis() - downSince > 20000) {
    Serial.println(F("[WiFi] нет связи 20 с - переподключаюсь"));
    WiFi.disconnect();
    wifiBegin();
    downSince = millis();
  }
}

static void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "info", ("book, " + WiFi.localIP().toString()).c_str());
  };
  mqtt.begin();
}

// Сцены на экране блокирующие, сеть обслуживается между ними
static void netLoop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  static uint32_t last = 0;
  if (millis() - last >= 5000) {
    last = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
}
#endif

void setup() {
#ifdef WITH_NET
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
#endif
  Serial.begin(115200);
  display = new Display(GxEPD2_576_GDEH0576T81(PIN_CS, PIN_DC, PIN_RST, PIN_BUSY));
  randomSeed(esp_random());
  delay(1500);
  Serial.println("\n=== Диагностика GDEH0576T81 ===");
#ifdef WITH_NET
  netBegin();   // до экрана: теневой буфер берётся из кучи уже после Wi-Fi
#endif

  SPI.begin(PIN_SCK, -1, PIN_MOSI, -1);  // CS ведём вручную, не отдаём SPI-модулю
  lineTest();

  display->init(115200, true, 2, false);
  Serial.printf("Свободно в куче: %u, крупнейший блок: %u (теневой буфер %u уже взят в init)\n",
                ESP.getFreeHeap(), ESP.getMaxAllocHeap(), 920 * 680 / 8);
  applySpiSpeed();
#ifdef WITH_BEACONS
  display->setRotation(bookRotation);
  clearToWhite();          // книга ждёт задание с чистой страницей
  display->powerOff();
  beaconsBegin();
#else
  comicScene();
#endif
  printHelp();
}

void loop() {
#ifdef WITH_NET
  netLoop();
#endif
  if (!Serial.available()) {
    if (demoLoop) { delay(pageHoldMs); comicScene(); }
#ifdef WITH_BEACONS
    else { bookLoop(); delay(50); }
#else
    else delay(5);
#endif
    return;
  }
  char c = Serial.read();
  switch (c) {
    case 'd': lineTest(); break;
    case 'w': Serial.println("Белый..."); fill(GxEPD_WHITE); break;
    case 'b': Serial.println("Чёрный..."); fill(GxEPD_BLACK); break;
    case 't': Serial.println("Тестовый экран..."); drawTestScreen(); break;
    case 'a': Serial.println("Анимация..."); startupAnimation(); break;
    case 'h': handwritingScene(); break;
    case 'g': comicScene(); break;
    case 'l': letterScene(); break;
#ifdef WITH_BEACONS
    case 'v':
      beaconDebug = !beaconDebug;
      Serial.printf("Строка маячков на экране: %s\n", beaconDebug ? "да" : "нет");
      break;
#endif
    case 'x':
      demoLoop = !demoLoop;
      Serial.printf("Подсказки по кругу: %s\n", demoLoop ? "да" : "нет");
      break;
    case 'r':
      bookRotation = bookRotation == 1 ? 3 : 1;
      Serial.printf("Поворот книги: %d (перезапусти 'g')\n", bookRotation);
      break;
    case 'c':
      softClear = !softClear;
      Serial.printf("Очистка: %s\n", softClear ? "мягкая (без вспышки)" : "полная (с миганием)");
      break;
    case 'm':
      windowed = !windowed;
      Serial.printf("Режим кадра: %s\n", windowed ? "окно вокруг штриха" : "весь экран");
      break;
    case '+': inkText *= 1.5f; inkCrystal *= 1.5f; Serial.printf("Чернил за кадр: %.0f/%.0f\n", inkText, inkCrystal); break;
    case '-': inkText /= 1.5f; inkCrystal /= 1.5f; Serial.printf("Чернил за кадр: %.0f/%.0f\n", inkText, inkCrystal); break;
    case 's':
      spiHz = (spiHz == 10000000) ? 4000000 : (spiHz == 4000000 ? 500000 : 10000000);
      applySpiSpeed();
      Serial.printf("SPI теперь %lu Гц\n", spiHz);
      break;
    case '\r': case '\n': break;
    default: printHelp();
  }
}

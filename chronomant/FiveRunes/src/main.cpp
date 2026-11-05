/*
 * «5 рун» — станция часов (ESP32-C3 SuperMini). ШАГ 1: одна стрелка + фотодатчик «нуля»: калибровка скорости.
 * (8b4ec96 — упрощённый вариант «серва отдельно, датчики отдельно»; здесь калибровка возвращена.)
 * Серва 360° держит не угол, а скорость: где стрелка — считаем по таблице «импульс → скорость»
 * и обнуляем на каждом проходе через фотодатчик. Здесь эту таблицу снимаем и проверяем.
 *
 * Подключение:
 *   I2C SDA GPIO4, SCL GPIO5 → PCA9685 (0x40), серва стрелки 1 — канал 0
 *   фотодатчик стрелки 1 → GPIO0 (цифровой: есть объект / нет)
 *   GPIO20/21 не трогаем — рядом антенна, Wi-Fi глохнет. GPIO2/9 — загрузочные.
 *
 * Команды в мониторе порта (115200):
 *   scan        — найти устройства на I2C
 *   p 1500      — импульс сервы, мкс (1500 ≈ стоп; меньше/больше — в разные стороны)
 *   s 30        — скорость, °/с (+ одна сторона, − другая) — по таблице калибровки
 *   stop        — остановить
 *   cal         — калибровка: обороты на разных импульсах в обе стороны, по датчику
 *   tab         — показать таблицу
 *   crawl 8     — ползти «8 секунд на сектор» (36°/8 с = 4,5 °/с) — плавно по таблице
 *   tick 8      — то же толчками: раз в секунду короткий толчок на 36°/8 = 4,5°
 *   lvl 0|1     — какой уровень датчика значит «стрелка над датчиком» (по умолчанию 0)
 *   log 0|1     — печатать каждый проход через датчик
 *   mux         — проверить мультиплексор TCA9548A (0x70) и что висит за каждым из 8 каналов
 *   sens 0|1    — печатать каждое изменение фотодатчиков всех 5 стрелок (по умолчанию 1)
 *   demo        — демо (включается само при старте, если PCA9685 нашлась): плавный разгон в одну сторону,
 *                 держим, плавное торможение, пауза, то же в другую. Любая другая команда его останавливает.
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include <Adafruit_PN532.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"
#include "nvs.h"

// ---------- сеть: хаб квестов, OTA с автооткатом ----------
// Прошивка по воздуху подтверждает себя только с Wi-Fi и хабом; нет их 5 мин — откат на прошлую.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
#define OTA_HOSTNAME "runes-room1"
#define TOPIC_BASE   "quest/runes/room1/"
static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;
PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
static bool   g_ota_pending = false;
static String g_pending_cmd;

#define I2C_SDA      4
#define I2C_SCL      5
#define I2C_HZ       100000        // PN532 растягивает такт, пока просыпается: на 400 кГц с коротким таймаутом
                                   // C3 обрывал обмен, и PN532 оставался держать SCL в нуле
#define PCA_ADDR     0x40
#define SERVO_CH     2             // стрелка стенда на канале 2 — как её считыватель на мультиплексоре
#define SENSOR_PIN   0
#define SECTORS      10            // 10 символов по кругу, сектор 36°
#define PASS_MIN_US  30000         // проходы чаще — дребезг

Adafruit_PWMServoDriver pca(PCA_ADDR);

// ---------- датчик ----------
static volatile int      g_active = 0;          // уровень «стрелка над датчиком»
static volatile uint32_t g_on_us = 0;           // начало текущего прохода
static volatile uint32_t g_pass_us = 0;         // середина последнего прохода (это и есть «0»)
static volatile uint32_t g_pass_width = 0;      // сколько стрелка была над датчиком, мкс
static volatile uint32_t g_passes = 0;
static uint32_t          g_pass_seen = 0;       // сколько проходов уже обработали в loop
int                      g_sens_log = 1;        // печатать каждое изменение фотодатчиков

static void IRAM_ATTR onSensor() {
  uint32_t now = micros();
  bool over = digitalRead(SENSOR_PIN) == g_active;
  if (over) {
    if (now - g_pass_us > PASS_MIN_US) g_on_us = now;
  } else if (g_on_us) {
    g_pass_width = now - g_on_us;
    g_pass_us = g_on_us + g_pass_width / 2;      // середина флажка
    g_on_us = 0;
    g_passes++;
  }
}

// ---------- серва ----------
static int g_us = 1500;
static void servoUs(int us) {
  g_us = constrain(us, 500, 2500);
  pca.writeMicroseconds(SERVO_CH, g_us);
}

// таблица калибровки: смещение импульса от 1500 → скорость, °/с (со знаком)
static const int OFFS[] = {10, 15, 20, 25, 30, 40, 50, 70, 100, 150, 200, 300, 400};
static const int NOFF = sizeof(OFFS) / sizeof(OFFS[0]);
static float g_speed[2][NOFF];                   // [0] — импульс 1500-off, [1] — 1500+off; 0 — не крутится
static bool  g_calibrated = false;

// Скорость при импульсе us — по таблице, линейно между точками
static float speedAt(int us) {
  if (!g_calibrated) return 0;
  int off = us - 1500, side = off > 0, a = abs(off);
  if (a < OFFS[0]) return 0;
  for (int i = 1; i < NOFF; i++)
    if (a <= OFFS[i]) {
      float k = (a - OFFS[i - 1]) / (float)(OFFS[i] - OFFS[i - 1]);
      return g_speed[side][i - 1] + (g_speed[side][i] - g_speed[side][i - 1]) * k;
    }
  return g_speed[side][NOFF - 1];
}

// Импульс для нужной скорости (°/с, со знаком) — обратная таблица
static int usFor(float v) {
  if (!g_calibrated || v == 0) return 1500;
  int side = -1;
  for (int s = 0; s < 2; s++)                    // какая сторона даёт этот знак скорости
    for (int i = 0; i < NOFF; i++)
      if (g_speed[s][i] != 0 && (g_speed[s][i] > 0) == (v > 0)) side = s;
  if (side < 0) return 1500;
  float a = fabsf(v);
  float prevV = 0; int prevOff = OFFS[0];
  for (int i = 0; i < NOFF; i++) {
    float sv = fabsf(g_speed[side][i]);
    if (sv == 0) continue;                       // тут ещё стоит
    if (a <= sv) {
      float k = prevV == 0 ? 1 : (a - prevV) / (sv - prevV);
      int off = prevV == 0 ? OFFS[i] : prevOff + (int)((OFFS[i] - prevOff) * k);
      return side ? 1500 + off : 1500 - off;
    }
    prevV = sv; prevOff = OFFS[i];
  }
  return side ? 1500 + OFFS[NOFF - 1] : 1500 - OFFS[NOFF - 1];
}

// Ждать следующий проход через датчик; 0 — не дождались
static uint32_t waitPass(uint32_t timeout_ms) {
  uint32_t n0 = g_passes, t0 = millis();
  while (g_passes == n0) {
    if (millis() - t0 > timeout_ms) return 0;
    delay(1);
  }
  return g_pass_us;
}

// ---------- калибровка в памяти платы (NVS) ----------
static float g_tick_deg = 3.33f;     // на сколько градусов уходит стрелка за один тик (замер: 108 тиков на оборот)
static int   g_tick_ms  = 32;        // длина толчка
static float g_edge     = -1;        // граница секторов: угол от «нуля» датчика вперёд, -1 — не мерили
static float g_bnd[SECTORS];         // обученные границы секторов (угол от нуля датчика), <0 — не задана
static bool  g_bnd_init = false;
static Preferences prefs;
// Замер быстрее 1000 °/с — дребезг датчика: заменяем средним соседей
static void sanitizeTable() {
  for (int sd = 0; sd < 2; sd++)
    for (int i = 0; i < NOFF; i++)
      if (fabsf(g_speed[sd][i]) > 1000) {
        float a = i > 0 ? g_speed[sd][i - 1] : 0, b = i < NOFF - 1 ? g_speed[sd][i + 1] : a;
        g_speed[sd][i] = (a + b) / 2;
        Serial.printf("[cal] точка %d мкс была мусором — заменил на %.1f °/с\n", sd ? 1500 + OFFS[i] : 1500 - OFFS[i], g_speed[sd][i]);
      }
}

static void calSave() {
  prefs.begin("runes", false);
  prefs.putBytes("speed", g_speed, sizeof(g_speed));
  prefs.putFloat("tick", g_tick_deg);
  prefs.putFloat("edge", g_edge);
  prefs.putBytes("bnd", g_bnd, sizeof(g_bnd));
  prefs.end();
  Serial.println(F("[nvs] калибровка сохранена"));
}
static void calLoad() {
  prefs.begin("runes", true);
  bool ok = prefs.getBytes("speed", g_speed, sizeof(g_speed)) == sizeof(g_speed);
  g_tick_deg = prefs.getFloat("tick", g_tick_deg);
  g_edge = prefs.getFloat("edge", g_edge);
  for (int i = 0; i < SECTORS; i++) g_bnd[i] = -1;
  prefs.getBytes("bnd", g_bnd, sizeof(g_bnd));
  prefs.end();
  g_calibrated = ok;
  if (ok) sanitizeTable();
  Serial.printf("[nvs] калибровка %s, тик %.2f°, граница секторов %s\n", ok ? "загружена" : "не найдена — нужна cal",
                g_tick_deg, g_edge < 0 ? "не мерили (edge)" : (String(g_edge, 1) + "°").c_str());
}

static void printTable() {
  Serial.println(F("смещение  импульс −     °/с   |  импульс +     °/с"));
  for (int i = 0; i < NOFF; i++)
    Serial.printf("  %3d      %4d   %8.2f   |   %4d   %8.2f\n", OFFS[i], 1500 - OFFS[i], g_speed[0][i],
                  1500 + OFFS[i], g_speed[1][i]);
}

static void calibrate() {
  int sensLog = g_sens_log; g_sens_log = 0;
  Serial.println(F("[cal] калибровка: на каждом импульсе — время одного оборота между проходами датчика"));
  for (int side = 0; side < 2; side++)
    for (int i = 0; i < NOFF; i++) {
      int us = side ? 1500 + OFFS[i] : 1500 - OFFS[i];
      servoUs(us);
      delay(400);                                // разгон
      float v = 0;
      for (int tries = 0; tries < 3 && v == 0; tries++) {
        uint32_t a = waitPass(8000), b = a ? waitPass(8000) : 0;
        if (!a || !b) break;
        float per = (b - a) / 1e6f;
        if (per >= 0.4f) v = 360.0f / per;          // быстрее 0,4 с на оборот серва не может — это дребезг датчика
      }
      // знак: одна сторона импульса — «+», другая — «−» (куда именно — увидим глазами)
      g_speed[side][i] = side ? v : -v;
      Serial.printf("[cal] %4d мкс: %s\n", us, v ? (String(360.0f / v, 2) + " с/оборот, " + String(v, 2) + " °/с").c_str()
                                                 : "за 8 с нет двух проходов — стоит");
    }
  servoUs(1500);
  g_calibrated = true;
  g_sens_log = sensLog;
  printTable();
  calSave();
}

// ---------- режимы ----------
enum Mode { M_RAW, M_SPEED, M_TICK, M_DEMO };
static Mode  g_mode = M_RAW;
static float g_target = 0;        // °/с для M_SPEED / M_TICK
static int   g_log = 1;

// Оценка положения стрелки: интегрируем скорость по таблице, на проходе датчика — сверка с 0
static float g_angle = 0;
static uint32_t g_last_us = 0;

static void track() {
  uint32_t now = micros();
  float dt = (now - g_last_us) / 1e6f;
  g_last_us = now;
  g_angle += speedAt(g_us) * dt;
  if (g_passes != g_pass_seen) {
    g_pass_seen = g_passes;
    float err = fmodf(g_angle, 360.0f);
    if (err > 180) err -= 360;
    if (err < -180) err += 360;
    if (g_log) Serial.printf("[pass] #%lu ширина флажка %.1f мс, ошибка оценки %+.1f°\n",
                             (unsigned long)g_passes, g_pass_width / 1000.0f, err);
    g_angle = 0;
  }
  g_angle = fmodf(g_angle + 360.0f, 360.0f);
}

static void tickMode() {
  // раз в секунду — толчок на g_target градусов умеренной скоростью, потом стоп
  static uint32_t next = 0;
  static uint32_t stopAt = 0;
  uint32_t now = millis();
  if (stopAt && now >= stopAt) { servoUs(1500); stopAt = 0; }
  if (now >= next) {
    next = now + 1000;
    float v = g_target > 0 ? 45 : -45;          // толчок на 45 °/с
    int us = usFor(v);
    float vr = speedAt(us);
    if (vr == 0) return;
    servoUs(us);
    stopAt = now + (uint32_t)(fabsf(g_target / vr) * 1000);
  }
}

// ---------- тест: обороты со случайной скоростью → остановка на начале случайного сектора → тики через сектор ----------
// Угол — вперёд (импульс > покоя) от середины флажка датчика. Сектор k: [g_edge + 36k, g_edge + 36(k+1)).
static bool newPass() { if (g_passes != g_pass_seen) { g_pass_seen = g_passes; return true; } return false; }
static void tickOnce(int dir) {      // один толчок, угол меняем сами
  // без таблицы — импульсы, на которых стрелка 1 уже тикала (покой у неё ~1512)
  servoUs(g_calibrated ? usFor(dir > 0 ? 140 : -140) : (dir > 0 ? 1550 : 1475));
  delay(g_tick_ms);
  servoUs(1500);
}
static float wrap360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }
static int sectorOf(float a) { return (int)(wrap360(a - g_edge) / 36.0f) % SECTORS; }
static float bnd(int k) { k = (k % SECTORS + SECTORS) % SECTORS; return g_bnd[k] >= 0 ? g_bnd[k] : wrap360(g_edge + 36.0f * k); }

// ---------- обучение границ: home → go → j ± → mark ----------
static void tickN(int n) {                       // n тиков (минус — назад), угол ведём сами
  for (int i = 0; i < abs(n); i++) { tickOnce(n > 0 ? 1 : -1); g_angle = wrap360(g_angle + (n > 0 ? g_tick_deg : -g_tick_deg)); delay(200); }
}
static bool homeHand() {                          // тиками вперёд до середины флажка — точный ноль
  int ticks = 0, on = -1;
  while (ticks < 250) {
    tickOnce(+1); ticks++;
    delay(200);
    bool over = digitalRead(SENSOR_PIN) == g_active;
    if (over && on < 0) on = ticks;
    if (!over && on >= 0) {
      float center = (on + ticks - 1) / 2.0f;
      g_angle = (ticks - center) * g_tick_deg;
      newPass();
      Serial.printf("[home] ноль найден, стою на %.1f° после него\n", g_angle);
      return true;
    }
  }
  Serial.println(F("[home] датчик не увидел стрелку за 250 тиков"));
  return false;
}
// Доехать до угла a непрерывным ходом: самая медленная ровная скорость вперёд, два прохода датчика —
// точное время оборота прямо сейчас, от второго прохода ждём a/360 оборота и стоп. Тики тут не копятся.
#define GO_US_OFF 0                      // какой импульс: usFor(140) — самая медленная ровная скорость
static bool goAngle(float a) {
  a = wrap360(a);
  int us = usFor(140);
  servoUs(us);
  newPass();
  uint32_t t0 = millis();
  // Три прохода подряд → два оборота. Отличаются больше чем на 1,5% — оборот «плавал», меряем дальше.
  uint32_t p[3] = {0, 0, 0};
  int np = 0;
  float per = 0;
  while (true) {
    if (millis() - t0 > 20000) { servoUs(1500); Serial.println(F("[go] нет ровных оборотов за 20 с")); return false; }
    // проход с долгим касанием (стрелка стояла над датчиком, напр. после установки на границу у нуля) — не в счёт
    if (newPass() && g_pass_width < 300000) {
      if (np == 3) { p[0] = p[1]; p[1] = p[2]; np = 2; }
      p[np++] = g_pass_us;
      if (np == 3) {
        float a1 = (p[1] - p[0]) / 1e6f, a2 = (p[2] - p[1]) / 1e6f;
        if (fabsf(a1 - a2) / a2 < 0.015f) { per = a2; break; }
        Serial.printf("[go] обороты %.3f и %.3f с — разные, меряю ещё\n", a1, a2);
      }
    }
    delay(1);
  }
  uint32_t p2 = p[2];
  uint32_t due = p2 + (uint32_t)(a / 360.0f * per * 1e6f);
  while ((int32_t)(micros() - due) < 0) delay(1);
  servoUs(1500);
  g_angle = a;
  Serial.printf("[go] оборот %.3f с (%.1f °/с), стою на %.1f°\n", per, 360 / per, a);
  return true;
}
static void printBnd() {
  for (int k = 0; k < SECTORS; k++)
    Serial.printf("  граница %d: %6.1f°%s, сектор %d шириной %.1f°\n", k, bnd(k), g_bnd[k] >= 0 ? "" : " (по 36°)", k,
                  wrap360(bnd(k + 1) - bnd(k)));
}

// Стрелка стоит РОВНО на границе двух секторов: тикаем вперёд до датчика, считаем тики → где границы
static bool measureEdge() {
  Serial.println(F("[edge] стрелка стоит на границе секторов — тикаю вперёд до датчика"));
  newPass();
  int ticks = 0, on = -1;
  while (ticks < 250) {
    tickOnce(+1); ticks++;
    delay(200);
    bool over = digitalRead(SENSOR_PIN) == g_active;
    if (over && on < 0) on = ticks;
    if (!over && on >= 0) {
      float center = (on + ticks - 1) / 2.0f;                    // тик, на котором стрелка над серединой флажка
      g_edge = wrap360(360.0f - center * g_tick_deg);
      g_angle = (ticks - center) * g_tick_deg;                    // где стоим сейчас
      newPass();
      Serial.printf("[edge] до середины датчика %.1f тиков = %.1f°. Граница секторов на %.1f° от нуля датчика\n",
                    center, center * g_tick_deg, g_edge);
      calSave();
      return true;
    }
  }
  Serial.println(F("[edge] за 250 тиков датчик не увидел стрелку — проверь датчик"));
  return false;
}

// Крутимся с непрерывной скоростью ms миллисекунд, ведём угол; на проходе датчика — сверка и ноль
static void spinFor(float v, uint32_t ms) {
  servoUs(usFor(v));
  float vr = speedAt(g_us);
  uint32_t t0 = millis(), last = micros();
  while (millis() - t0 < ms) {
    uint32_t now = micros();
    g_angle += vr * (now - last) / 1e6f;
    last = now;
    if (newPass()) {
      float err = wrap360(g_angle + 180) - 180;
      Serial.printf("[game] проход датчика, ошибка оценки %+.1f°\n", err);
      g_angle = vr * (micros() - g_pass_us) / 1e6f;               // середина флажка была чуть раньше
    }
    delay(1);
  }
}

static String teachInfo();
static int  g_shown_rune = -1;                // на какой руне стоит стрелка (-1 — неизвестно)
// Стрелка в середину сектора руны k (сначала строка на хаб — стрелка едет несколько секунд)
static void showRune(int k) {
  mqtt.publish(TOPIC_BASE "info", teachInfo().c_str());
  g_mode = M_RAW;
  g_shown_rune = goAngle(bnd(k) + wrap360(bnd(k + 1) - bnd(k)) / 2) ? k : -1;
}

static void gameRound(int k);
static void gameTest() { gameRound(-1); }
static void tour() {
  for (int k = 0; k < SECTORS; k++) {
    Serial.printf("\n[tour] ===== символ %d из %d =====\n", k, SECTORS - 1);
    gameRound(k);
    delay(1500);
  }
  Serial.println(F("[tour] круг по всем символам пройден"));
}

static void gameRound(int target) {
  if (!g_calibrated) { Serial.println(F("[game] нет калибровки — сначала cal")); return; }
  if (g_edge < 0 && !measureEdge()) return;
  int sensLog = g_sens_log; g_sens_log = 0;
  // 1) 2–3 оборота, скорость и иногда направление меняются случайно
  float need = 720 + esp_random() % 360, done = 0;
  Serial.printf("[game] кручу ~%.0f° со случайной скоростью\n", need);
  while (done < need) {
    float v = 150 + esp_random() % 250;
    static int dir = 1;
    if (done == 0) dir = esp_random() % 2 ? 1 : -1;              // старт в случайную сторону
    else if (esp_random() % 4 == 0) dir = -dir;                  // и иногда разворот
    v *= dir;
    uint32_t ms = 600 + esp_random() % 900;
    spinFor(v, ms);
    done += fabsf(speedAt(g_us)) * ms / 1000.0f;
  }
  // 2) случайный сектор; до его начала: вперёд до прохода датчика (точный ноль), дальше по времени, хвост тиками
  int k = target >= 0 ? target : esp_random() % SECTORS;
  float start = bnd(k), width = wrap360(bnd(k + 1) - bnd(k));
  Serial.printf("[game] цель: сектор %d (начало на %.1f° от нуля датчика)\n", k, start);
  if (!goAngle(start)) { g_sens_log = sensLog; return; }
  Serial.printf("[game] стою в начале сектора %d (оценка %.1f°). Ползу через сектор: 8 с, тиками\n", k, g_angle);
  delay(1500);
  // 3) ползём через сектор: 36° за 8 с
  int ticks = (int)lroundf(width / g_tick_deg);
  uint32_t period = 8000 / ticks;
  for (int i = 1; i <= ticks; i++) {
    tickOnce(+1);
    g_angle += g_tick_deg;
    Serial.printf("[game] символ %d принимается — тик %d/%d, угол %.1f°\n", k, i, ticks, wrap360(g_angle));
    delay(period - g_tick_ms);
  }
  Serial.printf("[game] конец сектора %d — дальше начался бы сектор %d\n", k, (k + 1) % SECTORS);
  g_sens_log = sensLog;
}

// Демо: 0 → +MAX за RAMP, держим HOLD, MAX → 0 за RAMP, пауза; то же в другую сторону
#define DEMO_MAX   300            // смещение импульса от 1500, мкс
#define DEMO_RAMP  3000           // мс
#define DEMO_HOLD  3000
#define DEMO_PAUSE 1000
static uint32_t g_demo_t0 = 0;
static void demoMode() {
  const uint32_t half = 2 * DEMO_RAMP + DEMO_HOLD + DEMO_PAUSE;
  uint32_t t = (millis() - g_demo_t0) % (2 * half);
  int dir = t < half ? 1 : -1;
  t %= half;
  float k;
  if      (t < DEMO_RAMP)                  k = t / (float)DEMO_RAMP;                       // разгон
  else if (t < DEMO_RAMP + DEMO_HOLD)      k = 1;                                          // держим
  else if (t < 2 * DEMO_RAMP + DEMO_HOLD)  k = 1 - (t - DEMO_RAMP - DEMO_HOLD) / (float)DEMO_RAMP;  // торможение
  else                                     k = 0;                                          // пауза
  k = k * k * (3 - 2 * k);                 // плавно на краях
  servoUs(1500 + dir * (int)(DEMO_MAX * k));
}

static bool g_pca_found = false;
static bool g_bus_dead  = false;              // шина не отвечает (кто-то держит SCL) — видно на хабе «I2C!»

// Шина I2C зависла (устройство на полуслове держит SDA в 0 — после сбоя питания, горячего подключения):
// отпускаем Wire, качаем SCL до 9 раз, пока SDA не отпустят, даём STOP и запускаем Wire заново.
static void pcaInit();
static void i2cRecover() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(10);
  int clocks = 0;
  while (digitalRead(I2C_SDA) == 0 && clocks < 9) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
    clocks++;
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);             // STOP: SDA 0 → 1 при SCL = 1
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, INPUT_PULLUP);                  // читаем с подтяжкой: внешней на SCL может не быть
  delayMicroseconds(50);
  int sda = digitalRead(I2C_SDA), scl = digitalRead(I2C_SCL);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ); Wire.setTimeOut(1000);
  Serial.printf("[i2c] перезапуск шины: импульсов SCL %d, после — SDA=%d SCL=%d%s\n", clocks, sda, scl,
                sda && scl ? "" : " — линия прижата к земле: провод/устройство без питания");
  pcaInit();                                       // PCA могла остаться без питания — частота и общий адрес слетели
}

// ---------- мультиплексор I2C TCA9548A: 5 PN532 с одинаковым адресом — каждый на своём канале ----------
#define MUX_ADDR 0x70
static bool muxSelect(int ch) {                 // ch < 0 — все каналы выключены
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(ch < 0 ? 0 : (1 << ch));
  return Wire.endTransmission() == 0;
}
static int muxRead() {
  if (Wire.requestFrom(MUX_ADDR, 1) != 1) return -1;
  return Wire.read();
}
static void muxTest() {
  // TCA9548A хранит маску каналов: записали — должны прочитать то же. PCA9685 по общему адресу так не ответит.
  bool ok = true;
  for (int m : {0x05, 0xA0, 0x00}) {
    Wire.beginTransmission(MUX_ADDR); Wire.write(m);
    int w = Wire.endTransmission();
    int r = muxRead();
    Serial.printf("[mux] записал 0x%02X → прочитал %s0x%02X\n", m, r < 0 ? "ошибка " : "", r < 0 ? 0 : r);
    if (w != 0 || r != m) ok = false;
  }
  if (!ok) { Serial.println(F("[mux] на 0x70 не TCA9548A (или не отвечает) — проверь адрес/питание")); return; }
  Serial.println(F("[mux] TCA9548A на 0x70 — ОК. Что за каналами:"));
  for (int ch = 0; ch < 8; ch++) {
    muxSelect(ch);
    String list;                                 // только адрес PN532: перебор всех адресов сбивает его с толку
    Wire.beginTransmission(0x24);
    if (Wire.endTransmission() == 0) list = " 0x24(PN532)";
    Serial.printf("  канал %d:%s\n", ch, list.length() ? list.c_str() : " пусто");
  }
  muxSelect(-1);
}

// ---------- считыватели PN532 за мультиплексором ----------
// Один объект на все: перед каждым обращением выбираем канал. IRQ/RESET не подключены — готовность опросом.
// Через преобразователи уровней I2C на 100 кГц (на 400 кГц PN532 за ними сбоит), потом обратно.
static Adafruit_PN532 nfc(255, 255, &Wire);
static bool     g_nfc[8];                     // на канале есть PN532
static char     g_card[8][24];                // UID последней карты на канале, "" — карты нет
static bool     g_cards_on = true;            // постоянный опрос (cards 0 — выключить)
static void onCard(int ch, const char *uid);


static bool muxAlive() {
  if (muxSelect(-1) && muxRead() == 0) { g_bus_dead = false; return true; }
  g_bus_dead = true;
  static uint32_t last = 0;                      // перезапуск не чаще раза в 5 с — иначе лог забит
  if (last && millis() - last < 5000) return false;
  last = millis();
  Serial.println(F("[nfc] мультиплексор не отвечает — перезапускаю шину"));
  i2cRecover();
  return muxSelect(-1) && muxRead() == 0;
}

// Поднять PN532 на канале ch (канал уже выбран). quiet — не писать, если там пусто.
static bool nfcInit(int ch, bool quiet) {
  g_card[ch][0] = 0;
  Wire.beginTransmission(0x24);
  if (Wire.endTransmission() != 0) {
    if (!quiet) Serial.printf("[nfc] канал %d: пусто\n", ch);
    return false;
  }
  nfc.begin();
  uint32_t v = nfc.getFirmwareVersion();
  if (!v) { Serial.printf("[nfc] канал %d: на 0x24 кто-то есть, но PN532 не ответил\n", ch); return false; }
  nfc.SAMConfig();                            // как в примере Adafruit: без setPassiveActivationRetries —
                                              // с одной попыткой PN532 после пустого поиска вешал шину
  Serial.printf("[nfc] канал %d: PN5%02X, прошивка %d.%d\n", ch, (unsigned)(v >> 24) & 0xFF,
                (int)(v >> 16) & 0xFF, (int)(v >> 8) & 0xFF);
  return true;
}

static void nfcFind() {
  muxAlive();
  int n = 0;
  for (int ch = 0; ch < 8; ch++) {
    muxSelect(ch);
    g_nfc[ch] = nfcInit(ch, false);
    if (g_nfc[ch]) n++;
  }
  muxSelect(-1);
  Serial.printf("[nfc] считывателей: %d\n", n);
}

// Опрос — как в примере Adafruit (nfc_test): ждём карту до 500 мс на считыватель.
// Новый считыватель подхватывается командой nfc (горячее подключение и авто-перезапуск шины вешали PN532).
static void nfcPoll() {
  for (int ch = 0; ch < 8; ch++) {
    if (!g_nfc[ch]) continue;
    muxSelect(ch);
    uint8_t uid[10], len = 0;
    char now[24] = "";
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &len, 500))
      for (int i = 0, k = 0; i < len && i < 7; i++) k += snprintf(now + k, sizeof(now) - k, "%02X", uid[i]);
    // одиночный пропуск чтения — не «убрали»: иначе следом та же карта приходит как новая
    static uint8_t misses[8];
    if (!now[0] && g_card[ch][0] && ++misses[ch] < 3) continue;
    if (now[0]) misses[ch] = 0;
    if (strcmp(now, g_card[ch])) {
      if (now[0]) { Serial.printf("[nfc] канал %d: карта %s\n", ch, now); onCard(ch, now); }
      else        Serial.printf("[nfc] канал %d: карту убрали (%s)\n", ch, g_card[ch]);
      strcpy(g_card[ch], now);
    }
  }
}

// ---------- обучение: какая карта — какая руна ----------
// NVS "cards": ключ — UID карты (hex без двоеточий, до 14 знаков), значение — руна 0..9.
// На хабе: «След./Пред. руна» выбирают руну, приложили карту — видно её UID, «Записать» привязывает.
static int  g_teach_rune = 0;                 // какую руну сейчас учим
static char g_last_uid[24] = "";              // последняя приложенная карта (hex без двоеточий)
static int  g_last_ch = -1;                   // на каком канале её прочитали
static uint32_t g_other_ms = 0;               // когда считыватель последний раз видел ДРУГУЮ карту (соседние в поле)
static char g_warn[40] = "";                  // отказ записи — показываем на хабе вместо карты
static bool g_check = false;                  // режим проверки: положили выученную карту — стрелка едет к её руне
static void showRune(int k);

static int cardRune(const char *uid) {        // -1 — карта не выучена
  Preferences p; p.begin("cards", true);
  int r = p.getChar(uid, -1);
  p.end();
  return r;
}
static String teachInfo() {
  char b[96];
  Preferences p; p.begin("cards", true);
  int n = 0;
  nvs_iterator_t it = nullptr;
  if (nvs_entry_find("nvs", "cards", NVS_TYPE_ANY, &it) == ESP_OK)
    do n++; while (nvs_entry_next(&it) == ESP_OK);
  nvs_release_iterator(it);
  p.end();
  int readers = 0;
  for (int ch = 0; ch < 8; ch++) readers += g_nfc[ch];
  char tail[16];
  snprintf(tail, sizeof(tail), g_bus_dead ? " I2C!" : " ч%d", readers);
  if (g_last_uid[0]) {
    int r = cardRune(g_last_uid);
    char rs[4]; snprintf(rs, sizeof(rs), r < 0 ? "?" : "%d", r);
    char head[24];
    if (g_check) snprintf(head, sizeof(head), "проверка");
    else         snprintf(head, sizeof(head), "руна %d", g_teach_rune);
    if (g_warn[0]) snprintf(b, sizeof(b), "%s | %s! | карт %d%s", head, g_warn, n, tail);
    else snprintf(b, sizeof(b), "%s | %s к%d → %s | карт %d%s", head, g_last_uid, g_last_ch, rs, n, tail);
  } else if (g_check) {
    snprintf(b, sizeof(b), "проверка | положи карту | карт %d%s", n, tail);
  } else {
    snprintf(b, sizeof(b), "руна %d | приложи карту | карт %d%s", g_teach_rune, n, tail);
  }
  return b;
}
static void onCard(int ch, const char *uid) {   // приложили карту на канале ch, uid — hex подряд
  if (g_last_uid[0] && strcmp(uid, g_last_uid)) g_other_ms = millis();
  g_warn[0] = 0;
  snprintf(g_last_uid, sizeof(g_last_uid), "%s", uid);
  g_last_ch = ch;
  int r = cardRune(g_last_uid);
  Serial.printf("[teach] карта %s на канале %d: %s%d\n", g_last_uid, ch, r < 0 ? "не выучена, учим руну " : "руна ", r < 0 ? g_teach_rune : r);
  mqtt.publish(TOPIC_BASE "card", (String(ch) + " " + g_last_uid + " " + r).c_str());
  mqtt.publish(TOPIC_BASE "info", teachInfo().c_str());
  if (g_check && r >= 0 && r != g_shown_rune) showRune(r);   // уже стоит на ней — не крутим заново
}
static void teachSave() {
  // пишем только карту, которая лежит на считывателе сейчас, и только если рядом не мелькали другие
  if (g_last_ch < 0 || strcmp(g_card[g_last_ch], g_last_uid)) {
    snprintf(g_warn, sizeof(g_warn), "нет карты");
    Serial.println(F("[teach] карты на считывателе нет — не записал"));
    return;
  }
  if (millis() - g_other_ms < 2000) {
    snprintf(g_warn, sizeof(g_warn), "неск. карт рядом");
    Serial.println(F("[teach] за 2 с считыватель видел разные карты — убери лишние, не записал"));
    return;
  }
  g_warn[0] = 0;
  Preferences p; p.begin("cards", false);
  p.putChar(g_last_uid, g_teach_rune);
  p.end();
  Serial.printf("[teach] карта %s = руна %d — записал\n", g_last_uid, g_teach_rune);
}
static void teachForget() {
  if (!g_last_uid[0]) return;
  Preferences p; p.begin("cards", false);
  p.remove(g_last_uid);
  p.end();
  Serial.printf("[teach] карта %s забыта\n", g_last_uid);
}
static void teachClear() {
  Preferences p; p.begin("cards", false);
  p.clear();
  p.end();
  Serial.println(F("[teach] все карты стёрты"));
}
static void teachList() {
  nvs_iterator_t it = nullptr;
  Preferences p; p.begin("cards", true);
  Serial.println(F("[teach] выученные карты:"));
  if (nvs_entry_find("nvs", "cards", NVS_TYPE_ANY, &it) == ESP_OK)
    do {
      nvs_entry_info_t e; nvs_entry_info(it, &e);
      Serial.printf("  %s = руна %d\n", e.key, p.getChar(e.key, -1));
    } while (nvs_entry_next(&it) == ESP_OK);
  nvs_release_iterator(it);
  p.end();
}

// ---------- фотодатчики всех 5 стрелок ----------
static const int SENS_PINS[5] = {0, 1, 3, 6, 7};
extern int g_sens_log;
#define LED_PIN 8                                   // синий светодиод SuperMini, горит при LOW (потом — лента)
static void sensorsPoll() {
  static int last[5] = {-1, -1, -1, -1, -1};
  bool any = false;
  for (int i = 0; i < 5; i++) {
    int v = digitalRead(SENS_PINS[i]);
    any |= v == g_active;
    if (v != last[i]) {
      if (g_sens_log && last[i] >= 0) Serial.printf("[sens] стрелка %d (GPIO%d): %d → %d\n", i + 1, SENS_PINS[i], last[i], v);
      last[i] = v;
    }
  }
  digitalWrite(LED_PIN, any ? LOW : HIGH);
}

static void pcaInit() {
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  // PCA9685 по умолчанию отвечает ещё и на общий адрес 0x70 — тот же, что у TCA9548A. Отключаем.
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.endTransmission();
  if (Wire.requestFrom(PCA_ADDR, 1) != 1) return;
  uint8_t mode1 = Wire.read();
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(mode1 & ~0x01); Wire.endTransmission();
}

static void scanI2C() {
  Serial.println(F("[scan] I2C:"));
  int n = 0, timeouts = 0;
  Wire.setTimeOut(50);                           // мёртвая шина с таймаутом 1 с — это 2 минуты на перебор
  g_bus_dead = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    uint8_t e = Wire.endTransmission();
    if (e == 5) {                                // таймаут: линия прижата
      if (++timeouts >= 3) { g_bus_dead = true; Serial.println(F("[scan] шина не отвечает (таймауты) — бросаю")); break; }
      continue;
    }
    timeouts = 0;
    if (e == 0) {
      const char *what = a == 0x40 ? "PCA9685 (сервы)?" : (a >= 0x70 && a <= 0x77) ? "TCA9548A (мультиплексор) или общий адрес PCA9685"
                       : (a >= 0x20 && a <= 0x27) ? "PCF8574/HLF8574 (расширитель)?" : a == 0x24 ? "PN532?" : "";
      Serial.printf("  0x%02X  %s\n", a, what);
      if (a == PCA_ADDR) g_pca_found = true;
      n++;
    }
  }
  Wire.setTimeOut(1000);
  Serial.printf("[scan] найдено %d\n", n);
}

// Поиск шины: какие выводы подтянуты к 3,3 В (линии I2C в покое — «1») и на какой паре отвечает устройство
static void findI2C() {
  static const int PINS[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 20, 21};
  const int N = sizeof(PINS) / sizeof(PINS[0]);
  Wire.end();
  detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));
  Serial.print(F("[find] уровни без подтяжки (внешняя подтяжка = стабильно 1): "));
  for (int i = 0; i < N; i++) {
    pinMode(PINS[i], INPUT);
    delay(2);
    int a = digitalRead(PINS[i]);
    pinMode(PINS[i], INPUT_PULLDOWN);            // тянем вниз: если всё равно 1 — снаружи подтяжка
    delay(2);
    int b = digitalRead(PINS[i]);
    pinMode(PINS[i], INPUT);
    Serial.printf("G%d=%d%s ", PINS[i], a, b ? "(подтянут)" : "");
  }
  Serial.println();
  int found = 0;
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) {
      if (i == j) continue;
      Wire.begin(PINS[i], PINS[j], 100000);
      for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) { Serial.printf("[find] SDA GPIO%d, SCL GPIO%d: 0x%02X\n", PINS[i], PINS[j], a); found++; }
      }
      Wire.end();
    }
  Serial.printf("[find] готово, ответов %d\n", found);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ); Wire.setTimeOut(1000);
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onSensor, CHANGE);
}

static void command(String s) {
  s.trim();
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp);
  float v = sp < 0 ? 0 : s.substring(sp + 1).toFloat();
  for (const char *m : {"p", "stop", "s", "crawl", "tick", "cal", "demo", "edge", "game", "tour", "home", "go", "gob", "j"})
    if (c == m) g_shown_rune = -1;               // стрелку двигают руками — где она, уже неизвестно
  if      (c == "scan")  scanI2C();
  else if (c == "find")  findI2C();
  else if (c == "p")     { g_mode = M_RAW; servoUs((int)v); }
  else if (c == "stop")  { g_mode = M_RAW; servoUs(1500); }
  else if (c == "s")     { g_mode = M_SPEED; g_target = v; servoUs(usFor(v)); }
  else if (c == "crawl") { g_mode = M_SPEED; g_target = 36.0f / (v ? v : 8); servoUs(usFor(g_target)); }
  else if (c == "tick")  { g_mode = M_TICK; g_target = 36.0f / (v ? v : 8); }
  else if (c == "cal")   { g_mode = M_RAW; calibrate(); }
  else if (c == "tab")   printTable();
  else if (c == "lvl")   g_active = (int)v;
  else if (c == "log")   g_log = (int)v;
  else if (c == "mux")   muxTest();
  else if (c == "nfc")   nfcFind();
  else if (c == "next" || c == "prev" || c == "rune") {   // выбрать руну для обучения — стрелка показывает её
    g_check = false;
    g_teach_rune = c == "next" ? (g_teach_rune + 1) % SECTORS : c == "prev" ? (g_teach_rune + SECTORS - 1) % SECTORS
                 : constrain((int)v, 0, SECTORS - 1);
    Serial.printf("[teach] учим руну %d\n", g_teach_rune);
    showRune(g_teach_rune);
  }
  else if (c == "check") { g_check = (int)v; Serial.printf("[teach] %s\n", g_check ? "проверка" : "обучение"); }
  else if (c == "clear") teachClear();
  else if (c == "save")  teachSave();
  else if (c == "forget") teachForget();
  else if (c == "cards?") teachList();
  else if (c == "i2c")   { i2cRecover(); scanI2C(); muxTest(); }
  else if (c == "cards") { g_cards_on = (int)v; if (g_cards_on) nfcFind(); }
  else if (c == "sens")  g_sens_log = (int)v;
  else if (c == "demo")  { g_mode = M_DEMO; g_demo_t0 = millis(); }
  else if (c == "edge")  { g_mode = M_RAW; measureEdge(); }
  else if (c == "game")  { g_mode = M_RAW; gameTest(); }
  else if (c == "tour")  { g_mode = M_RAW; tour(); }
  else if (c == "home")  { g_mode = M_RAW; homeHand(); }
  else if (c == "go")    { g_mode = M_RAW; goAngle(v); }
  else if (c == "gob")   { g_mode = M_RAW; goAngle(bnd((int)v)); Serial.printf("[go] это граница %d\n", (int)v); }
  else if (c == "j")     { g_mode = M_RAW; tickN((int)v); Serial.printf("[j] стою на %.1f°\n", g_angle); }
  else if (c == "mark")  { int k = (int)v; if (k >= 0 && k < SECTORS) { g_bnd[k] = g_angle; calSave(); Serial.printf("[mark] граница %d = %.1f°\n", k, g_angle); } }
  else if (c == "bnd")   printBnd();
  else if (c == "bset") {                         // bset K A — граница K = A градусов (не зависит от того, где стрелка)
    int k = (int)v; float a = s.substring(s.lastIndexOf(' ') + 1).toFloat();
    if (k >= 0 && k < SECTORS && s.indexOf(' ') != s.lastIndexOf(' ')) { g_bnd[k] = wrap360(a); calSave(); Serial.printf("[mark] граница %d = %.1f°\n", k, g_bnd[k]); }
  }
  else if (c == "up")    Serial.printf("[up] работаю %lu с, последний сброс: %d\n", millis() / 1000, (int)esp_reset_reason());
  else if (c == "mk") {                           // mk K D — граница K = где стою + D градусов (поправка меньше тика)
    int k = (int)v; float d = s.substring(s.lastIndexOf(' ') + 1).toFloat();
    if (s.indexOf(' ') == s.lastIndexOf(' ')) d = 0;
    if (k >= 0 && k < SECTORS) { g_bnd[k] = wrap360(g_angle + d); calSave(); Serial.printf("[mark] граница %d = %.1f°\n", k, g_bnd[k]); }
  }
  else if (c == "tdeg")  { g_tick_deg = v; calSave(); }
  else Serial.println(F("команды: scan, p <мкс>, s <°/с>, stop, cal, tab, crawl <с/сектор>, tick <с/сектор>, lvl 0|1, log 0|1, nfc, cards 0|1, i2c, next, prev, rune N, save, forget, cards?, check 0|1, clear"));
  if (c == "next" || c == "prev" || c == "rune" || c == "save" || c == "forget" || c == "check" || c == "clear")
    mqtt.publish(TOPIC_BASE "info", teachInfo().c_str());
  if (c == "s" || c == "crawl")
    Serial.printf("[ok] цель %.2f °/с → импульс %d мкс%s\n", g_target, g_us, g_calibrated ? "" : " (нет калибровки — сначала cal)");
}

static void otaConfirmOrRollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println(F("[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА"));
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println(F("[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку"));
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

static void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();                                   // не ждём: стрелки и считыватели работают и без сети
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() {                      // перезагрузка посреди обмена вешает PN532 (держит SCL) — опрос стоп
    g_cards_on = false; muxSelect(-1); servoUs(1500); Serial.println(F("[OTA] start"));
  });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();
  mqtt.subscribe(TOPIC_BASE "cmd", [](const char *t, const char *p) { g_pending_cmd = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] хаб подключён"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Пред. руна:" TOPIC_BASE "cmd:prev|"
      "След. руна:" TOPIC_BASE "cmd:next|"
      "Записать:"   TOPIC_BASE "cmd:save|"
      "Забыть:"     TOPIC_BASE "cmd:forget|"
      "Проверка:"   TOPIC_BASE "cmd:check 1|"
      "Обучение:"   TOPIC_BASE "cmd:check 0", 0, true);
    mqtt.publish(TOPIC_BASE "info", teachInfo().c_str());
  };
  mqtt.begin();
}

void setup() {
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(1500);
  Serial.println(F("\n=== 5 рун: шаг 1 — стрелка + датчик ==="));
  {
    static const char *RR[] = {"?", "питание", "внешний", "программный", "паника", "WDT прерываний", "WDT задач",
                               "WDT", "сон", "ПРОСАДКА ПИТАНИЯ (brownout)", "SDIO", "USB", "JTAG"};
    int r = (int)esp_reset_reason();
    Serial.printf("[boot] причина сброса: %d %s\n", r, r < 13 ? RR[r] : "");
  }
  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ); Wire.setTimeOut(1000);
  // Мультиплексор помнит канал через перезагрузку C3: если был выбран канал с PN532, перебор адресов
  // ниже пройдёт и по нему — PN532 от этого виснет и держит SCL. Сначала отключаем все каналы.
  Wire.setTimeOut(50); muxSelect(-1); Wire.setTimeOut(1000);
  scanI2C();
  if (!g_pca_found) { i2cRecover(); muxSelect(-1); scanI2C(); }   // шина могла зависнуть
  if (!g_pca_found && !g_bus_dead) {                              // вдруг SDA/SCL перепутаны — пробуем наоборот
    Wire.end();
    Wire.begin(I2C_SCL, I2C_SDA, I2C_HZ); Wire.setTimeOut(1000);
    Serial.printf("[scan] пробую наоборот: SDA GPIO%d, SCL GPIO%d\n", I2C_SCL, I2C_SDA);
    scanI2C();
    if (g_pca_found) Serial.println(F("[scan] >>> SDA и SCL перепутаны местами — работаю так, но лучше переставить провода"));
    else { Wire.end(); Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ); Wire.setTimeOut(1000); }
  }
  pcaInit();
  servoUs(1500);

  pinMode(SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onSensor, CHANGE);
  for (int i = 1; i < 5; i++) pinMode(SENS_PINS[i], INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  g_last_us = micros();
  muxTest();
  nfcFind();
  Serial.printf("датчик сейчас: %d (lvl %d = «над датчиком»)\n", digitalRead(SENSOR_PIN), g_active);
  command("help");
  calLoad();
  { Preferences p; p.begin("cards", false); p.end(); }   // создать раздел карт, иначе чтение пишет NOT_FOUND
  netBegin();
  // демо само не включаем: после прошивки стрелка должна остаться там, где её поставили (edge)
  if (g_pca_found) Serial.println(F("[pca] PCA9685 есть. Порядок: edge (стрелка на границе секторов) → cal → game"));
  else Serial.println(F("[demo] PCA9685 на 0x40 не найдена — демо не запускаю, проверь провода I2C и питание"));
}

void loop() {
  ArduinoOTA.handle();
  otaConfirmOrRollback();
  mqtt.loop();
  wifiCheck();
  if (g_pending_cmd.length()) { String c = g_pending_cmd; g_pending_cmd = ""; Serial.printf("[hub] %s\n", c.c_str()); command(c); }
  static uint32_t lastPub = 0;
  if (millis() - lastPub >= 5000) {
    lastPub = millis();
    mqtt.publish(TOPIC_BASE "state", "ON");
    mqtt.publish(TOPIC_BASE "info", teachInfo().c_str());
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (line.length()) command(line); line = ""; }
    else line += ch;
  }
  track();
  if (g_mode == M_TICK) tickMode();
  if (g_mode == M_DEMO) demoMode();
  sensorsPoll();
  static uint32_t lastNfc = 0;
  if (g_cards_on && millis() - lastNfc >= 200) { lastNfc = millis(); nfcPoll(); }

  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("[st] импульс %d мкс (%.2f °/с) | угол ≈ %5.1f°, сектор %d | датчики 1-5: %d%d%d%d%d | проходов %lu\n",
                  g_us, speedAt(g_us), g_angle, (int)(g_angle / (360.0f / SECTORS)),
                  digitalRead(SENS_PINS[0]), digitalRead(SENS_PINS[1]), digitalRead(SENS_PINS[2]),
                  digitalRead(SENS_PINS[3]), digitalRead(SENS_PINS[4]), (unsigned long)g_passes);
  }
  delay(2);
}

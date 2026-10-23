/*
 * «5 рун» — станция часов (ESP32-C3 SuperMini). Тест: серва отдельно, датчики отдельно.
 * Серва крутит демо (плавный разгон в одну сторону, держит, торможение, пауза, то же в другую)
 * и НИКАК не зависит от датчиков. Фотодатчики 5 стрелок только читаются: каждое срабатывание —
 * строка в порт, пока любой датчик видит объект — горит синий светодиод платы (GPIO8).
 * (Калибровка скорости по датчику, crawl/tick, слежение за углом — в истории git, коммит 17cebf0.)
 *
 * Подключение:
 *   I2C SDA GPIO4, SCL GPIO5 → PCA9685 (0x40), серва стрелки 1 — канал 0
 *   фотодатчики стрелок 1-5 → GPIO0, 1, 3, 6, 7 (0 — объект, 1 — пусто)
 *   GPIO8 — синий светодиод платы (потом там будет адресная лента)
 *
 * Команды в мониторе порта (115200):
 *   demo     — демо сервы (включается само при старте)
 *   stop     — остановить серву
 *   p 1500   — импульс сервы, мкс
 *   lvl 0|1  — какой уровень значит «объект» (по умолчанию 0)
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define I2C_SDA   4
#define I2C_SCL   5
#define PCA_ADDR  0x40
#define SERVO_CH  0
#define LED_PIN   8               // синий светодиод SuperMini, горит при LOW

Adafruit_PWMServoDriver pca(PCA_ADDR);
static bool g_pca_found = false;

// ---------- серва ----------
static int g_us = 1500;
static void servoUs(int us) {
  g_us = constrain(us, 500, 2500);
  if (g_pca_found) pca.writeMicroseconds(SERVO_CH, g_us);
}

#define DEMO_MAX   300            // смещение импульса от 1500, мкс
#define DEMO_RAMP  3000           // мс
#define DEMO_HOLD  3000
#define DEMO_PAUSE 1000
static bool     g_demo = false;
static uint32_t g_demo_t0 = 0;
static void demoTick() {
  const uint32_t half = 2 * DEMO_RAMP + DEMO_HOLD + DEMO_PAUSE;
  uint32_t t = (millis() - g_demo_t0) % (2 * half);
  int dir = t < half ? 1 : -1;
  t %= half;
  float k;
  if      (t < DEMO_RAMP)                  k = t / (float)DEMO_RAMP;
  else if (t < DEMO_RAMP + DEMO_HOLD)      k = 1;
  else if (t < 2 * DEMO_RAMP + DEMO_HOLD)  k = 1 - (t - DEMO_RAMP - DEMO_HOLD) / (float)DEMO_RAMP;
  else                                     k = 0;
  k = k * k * (3 - 2 * k);
  servoUs(1500 + dir * (int)(DEMO_MAX * k));
}

// ---------- фотодатчики ----------
static const int SENS_PINS[5] = {0, 1, 3, 6, 7};
static int      g_active = 0;     // уровень «объект»
static uint32_t g_hits[5];        // сколько раз сработал
static uint32_t g_on_ms[5];       // когда начал видеть объект

static void sensorsPoll() {
  static int last[5] = {-1, -1, -1, -1, -1};
  bool any = false;
  for (int i = 0; i < 5; i++) {
    int v = digitalRead(SENS_PINS[i]);
    bool over = v == g_active;
    any |= over;
    if (v == last[i]) continue;
    if (last[i] >= 0) {
      if (over) {
        g_hits[i]++;
        g_on_ms[i] = millis();
        Serial.printf("[sens] стрелка %d (GPIO%d): СРАБОТАЛ #%lu\n", i + 1, SENS_PINS[i], (unsigned long)g_hits[i]);
      } else {
        Serial.printf("[sens] стрелка %d (GPIO%d): отпустил через %lu мс\n", i + 1, SENS_PINS[i],
                      (unsigned long)(millis() - g_on_ms[i]));
      }
    }
    last[i] = v;
  }
  digitalWrite(LED_PIN, any ? LOW : HIGH);
}

static void command(String s) {
  s.trim();
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp);
  float v = sp < 0 ? 0 : s.substring(sp + 1).toFloat();
  if      (c == "demo") { g_demo = true; g_demo_t0 = millis(); }
  else if (c == "stop") { g_demo = false; servoUs(1500); }
  else if (c == "p")    { g_demo = false; servoUs((int)v); }
  else if (c == "lvl")  g_active = (int)v;
  else Serial.println(F("команды: demo, stop, p <мкс>, lvl 0|1"));
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println(F("\n=== 5 рун: серва (демо) + датчики только читаются ==="));
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  for (int i = 0; i < 5; i++) pinMode(SENS_PINS[i], INPUT_PULLUP);

  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.beginTransmission(PCA_ADDR);
  g_pca_found = Wire.endTransmission() == 0;
  if (g_pca_found) {
    pca.begin();
    pca.setOscillatorFrequency(27000000);
    pca.setPWMFreq(50);
    // PCA9685 по умолчанию отвечает ещё и на общий адрес 0x70 — тот же, что у TCA9548A. Отключаем.
    Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.endTransmission();
    Wire.requestFrom(PCA_ADDR, 1);
    uint8_t mode1 = Wire.read();
    Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(mode1 & ~0x01); Wire.endTransmission();
    servoUs(1500);
    g_demo = true; g_demo_t0 = millis();
    Serial.println(F("[pca] 0x40 есть — крутим демо"));
  } else {
    Serial.println(F("[pca] 0x40 не найдена — серва стоит, проверь I2C и питание"));
  }
  command("help");
}

void loop() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (line.length()) command(line); line = ""; }
    else line += ch;
  }
  if (g_demo) demoTick();
  sensorsPoll();

  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("[st] импульс %d мкс | датчики 1-5: %d%d%d%d%d | срабатываний %lu %lu %lu %lu %lu\n", g_us,
                  digitalRead(SENS_PINS[0]), digitalRead(SENS_PINS[1]), digitalRead(SENS_PINS[2]),
                  digitalRead(SENS_PINS[3]), digitalRead(SENS_PINS[4]),
                  (unsigned long)g_hits[0], (unsigned long)g_hits[1], (unsigned long)g_hits[2],
                  (unsigned long)g_hits[3], (unsigned long)g_hits[4]);
  }
  delay(2);
}

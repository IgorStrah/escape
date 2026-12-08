/*
 * ВЕЛОСИПЕД. ESP32-C3 SuperMini + ИК-модуль на колесе + лента WS2812.
 * Крутишь педали: каждый импульс датчика (метка на колесе) добавляет ленте STEP светодиодов,
 * они зажигаются плавно (белый, яркость BRI %). Перестал крутить, и через IDLE мс лента гаснет
 * с той же скоростью, с какой набиралась. Набрал всю ленту: 4 вспышки белым (WINBRI %), лента гаснет,
 * дальше ждём RESET (или REARM секунд, если задано).
 *
 * Скорость: при «нормальной» каденции RPM и MARKS метках на колесе лента заполняется за TIME секунд.
 *   импульсов в секунду = RPM*MARKS/60,  шаг на импульс STEP = LEDS / (TIME * имп/с),
 *   скорость заполнения и гашения V = LEDS / TIME светодиодов в секунду.
 *   Крутишь быстрее нормы — набирается быстрее, медленнее — медленнее.
 *
 * Подключение: DIN ленты → GPIO3 (через 220–470 Ом), OUT ИК-модуля → PIN (по умолчанию GPIO4),
 *   питание модуля 3.3 В, общий GND с блоком питания ленты.
 *
 * Консоль USB 115200, команды (регистр не важен, сохраняются во флеш сразу):
 *   ?            — настройки и состояние
 *   LEDS n       — светодиодов в ленте (1..600)
 *   MARKS n      — меток на колесе (импульсов за оборот)
 *   RPM n        — нормальная каденция, об/мин
 *   TIME s       — за сколько секунд набирается лента при RPM (можно дробное: 15.5)
 *   IDLE ms      — сколько мс без импульсов считается «остановился»
 *   DEB ms       — антидребезг датчика: импульсы чаще этого игнорируются
 *   PIN n        — GPIO датчика;  ACT 0|1 — активный уровень датчика (ИК-модули обычно 0)
 *   BRI p        — яркость заполнения, %;  WINBRI p — яркость вспышек победы, %
 *   REARM s      — через сколько секунд после победы снова играть (0 — только по RESET)
 *   RESET        — сбросить ленту и снова играть;  WIN — проверить победу
 *   MON 0|1      — печатать каждый импульс датчика (номер, интервал, об/мин)
 *   FILL         — залить всю ленту (проверка счёта светодиодов), RESET — обратно
 */
#include <Arduino.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

#define LED_PIN  3
#define MAX_LEDS 600

struct Cfg {
  int   leds   = 300;
  int   marks  = 5;
  int   rpm    = 60;
  float time   = 15.0f;
  int   idle   = 600;
  int   deb    = 15;
  int   pin    = 4;
  int   act    = 0;
  int   bri    = 5;
  int   winbri = 20;
  int   rearm  = 0;
} cfg;

Preferences prefs;
Adafruit_NeoPixel strip(MAX_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

enum State { PLAY, WIN, DONE, FILLTEST };
static State    st = PLAY;
static float    pos = 0, target = 0;          // зажжено и сколько должно быть (в светодиодах)
static uint32_t stT0 = 0;
static bool     mon = false;

static volatile uint32_t isrCount = 0, isrLastUs = 0, isrPrevUs = 0;
static volatile uint32_t isrDebUs = 15000;
static uint32_t seenCount = 0, lastPulseMs = 0;

void IRAM_ATTR onPulse() {
  uint32_t now = micros();
  if (now - isrLastUs < isrDebUs) return;
  isrPrevUs = isrLastUs;
  isrLastUs = now;
  isrCount++;
}

static float pulsesPerSec() { return cfg.rpm * cfg.marks / 60.0f; }
static float stepLeds()     { return cfg.leds / (cfg.time * pulsesPerSec()); }
static float speedLeds()    { return cfg.leds / cfg.time; }

static void attachSensor() {
  pinMode(cfg.pin, INPUT_PULLUP);
  attachInterrupt(cfg.pin, onPulse, cfg.act ? RISING : FALLING);
}

static void loadCfg() {
  prefs.begin("bike", true);
  cfg.leds   = prefs.getInt("leds", cfg.leds);
  cfg.marks  = prefs.getInt("marks", cfg.marks);
  cfg.rpm    = prefs.getInt("rpm", cfg.rpm);
  cfg.time   = prefs.getFloat("time", cfg.time);
  cfg.idle   = prefs.getInt("idle", cfg.idle);
  cfg.deb    = prefs.getInt("deb", cfg.deb);
  cfg.pin    = prefs.getInt("pin", cfg.pin);
  cfg.act    = prefs.getInt("act", cfg.act);
  cfg.bri    = prefs.getInt("bri", cfg.bri);
  cfg.winbri = prefs.getInt("winbri", cfg.winbri);
  cfg.rearm  = prefs.getInt("rearm", cfg.rearm);
  prefs.end();
}

static void saveCfg() {
  prefs.begin("bike", false);
  prefs.putInt("leds", cfg.leds);   prefs.putInt("marks", cfg.marks); prefs.putInt("rpm", cfg.rpm);
  prefs.putFloat("time", cfg.time); prefs.putInt("idle", cfg.idle);   prefs.putInt("deb", cfg.deb);
  prefs.putInt("pin", cfg.pin);     prefs.putInt("act", cfg.act);     prefs.putInt("bri", cfg.bri);
  prefs.putInt("winbri", cfg.winbri); prefs.putInt("rearm", cfg.rearm);
  prefs.end();
}

static void printCfg() {
  Serial.printf("LEDS %d  MARKS %d  RPM %d  TIME %.1f s  IDLE %d ms  DEB %d ms\n",
                cfg.leds, cfg.marks, cfg.rpm, cfg.time, cfg.idle, cfg.deb);
  Serial.printf("PIN %d  ACT %d (сейчас %d)  BRI %d%%  WINBRI %d%%  REARM %d s\n",
                cfg.pin, cfg.act, digitalRead(cfg.pin), cfg.bri, cfg.winbri, cfg.rearm);
  Serial.printf("=> %.2f имп/с, шаг %.2f св. на импульс, скорость %.1f св./с\n",
                pulsesPerSec(), stepLeds(), speedLeds());
  const char* names[] = {"PLAY", "WIN", "DONE", "FILL"};
  Serial.printf("state %s  pos %.1f/%d  импульсов %u\n", names[st], pos, cfg.leds, seenCount);
}

static uint8_t pct2lvl(int p) { return (uint8_t)constrain(p * 255 / 100, 0, 255); }

static void clearAll() { strip.clear(); strip.show(); }

static void resetGame() {
  pos = target = 0;
  st = PLAY;
  lastPulseMs = 0;
  clearAll();
}

static void drawBar() {
  uint8_t full = pct2lvl(cfg.bri);
  int whole = (int)pos;
  for (int i = 0; i < cfg.leds; i++) {
    uint8_t v = 0;
    if (i < whole) v = full;
    else if (i == whole) v = (uint8_t)(full * (pos - whole) + 0.5f);   // крайний — плавно
    strip.setPixelColor(i, v, v, v);
  }
  strip.show();
}

static void fillAll(uint8_t v) {
  for (int i = 0; i < cfg.leds; i++) strip.setPixelColor(i, v, v, v);
  strip.show();
}

static void handleCmd(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmd = (sp < 0 ? line : line.substring(0, sp));
  cmd.toUpperCase();
  String arg = (sp < 0 ? "" : line.substring(sp + 1));
  arg.trim();
  bool has = arg.length() > 0;
  int  ia  = arg.toInt();
  bool changed = true;

  if (cmd == "?" || cmd == "HELP") { printCfg(); return; }
  else if (cmd == "LEDS" && has)   { int old = cfg.leds; cfg.leds = constrain(ia, 1, MAX_LEDS);
                                     for (int i = cfg.leds; i < old; i++) strip.setPixelColor(i, 0);
                                     strip.show(); pos = min(pos, (float)cfg.leds); target = min(target, (float)cfg.leds); }
  else if (cmd == "MARKS" && has)  cfg.marks = max(1, ia);
  else if (cmd == "RPM" && has)    cfg.rpm = max(1, ia);
  else if (cmd == "TIME" && has)   cfg.time = max(0.5f, arg.toFloat());
  else if (cmd == "IDLE" && has)   cfg.idle = max(50, ia);
  else if (cmd == "DEB" && has)    { cfg.deb = constrain(ia, 0, 500); isrDebUs = cfg.deb * 1000UL; }
  else if (cmd == "PIN" && has)    { detachInterrupt(cfg.pin); cfg.pin = ia; attachSensor(); }
  else if (cmd == "ACT" && has)    { detachInterrupt(cfg.pin); cfg.act = ia ? 1 : 0; attachSensor(); }
  else if (cmd == "BRI" && has)    cfg.bri = constrain(ia, 0, 100);
  else if (cmd == "WINBRI" && has) cfg.winbri = constrain(ia, 0, 100);
  else if (cmd == "REARM" && has)  cfg.rearm = max(0, ia);
  else {
    changed = false;
    if (cmd == "RESET")      { resetGame(); Serial.println("reset"); }
    else if (cmd == "WIN")   { pos = target = cfg.leds; st = WIN; stT0 = millis(); }
    else if (cmd == "FILL")  { st = FILLTEST; fillAll(pct2lvl(cfg.bri)); Serial.println("fill (RESET — назад)"); }
    else if (cmd == "MON")   { mon = has ? ia != 0 : !mon; Serial.printf("mon %d\n", mon); }
    else { Serial.println("? команда. ? — настройки, список — в начале main.cpp"); return; }
  }
  if (changed) { saveCfg(); printCfg(); }
}

void setup() {
  Serial.begin(115200);
  loadCfg();
  isrDebUs = cfg.deb * 1000UL;
  strip.begin();
  clearAll();
  attachSensor();
  delay(300);
  Serial.println("\n=== BIKE ===");
  printCfg();
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleCmd(buf); buf = ""; }
    else if (buf.length() < 64) buf += c;
  }

  uint32_t now = millis();

  // импульсы датчика
  noInterrupts();
  uint32_t cnt = isrCount, lastUs = isrLastUs, prevUs = isrPrevUs;
  interrupts();
  if (cnt != seenCount) {
    uint32_t n = cnt - seenCount;
    seenCount = cnt;
    lastPulseMs = now;
    if (st == PLAY) target = min((float)cfg.leds, target + n * stepLeds());
    if (mon) {
      uint32_t dt = lastUs - prevUs;
      Serial.printf("pulse %u  dt %u ms  ~%.0f об/мин  pos %.0f\n", cnt, dt / 1000,
                    dt ? 60e6f / (dt * (float)cfg.marks) : 0.0f, pos);
    }
  }

  static uint32_t lastFrame = 0;
  if (now - lastFrame < 20) return;               // ~50 кадров/с
  float dt = (now - lastFrame) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastFrame = now;

  switch (st) {
    case PLAY: {
      float v = speedLeds();
      bool idle = lastPulseMs == 0 || now - lastPulseMs > (uint32_t)cfg.idle;
      if (idle) {                                    // остановился — гаснет с той же скоростью
        target = max(0.0f, min(target, pos) - v * dt);
        pos = target;
      } else if (pos < target) {                     // догоняем: не медленнее V, при рывке — быстрее
        float rate = max(v, (target - pos) * 5.0f);
        pos = min(target, pos + rate * dt);
      }
      drawBar();
      if (pos >= cfg.leds - 0.01f) {
        st = WIN; stT0 = now;
        Serial.println("WIN");
      }
      break;
    }
    case WIN: {                                      // 4 вспышки: 300 мс горит, 300 мс нет
      uint32_t t = now - stT0;
      if (t >= 8 * 300) { clearAll(); st = DONE; stT0 = now; Serial.println("done, жду RESET"); break; }
      fillAll((t / 300) % 2 == 0 ? pct2lvl(cfg.winbri) : 0);
      break;
    }
    case DONE:
      if (cfg.rearm > 0 && now - stT0 > cfg.rearm * 1000UL) { resetGame(); Serial.println("rearm"); }
      break;
    case FILLTEST:
      break;
  }
}

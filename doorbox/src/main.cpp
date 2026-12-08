/*
 * ДВЕРЬ И КОРОБКА. ESP32-C3 SuperMini + 2x RC522 + 2 кнопочных входа + 2 защёлки + 2 адресных светодиода.
 *
 * Этап 1 (дверь): приложили нужную карту к считывателю 1 (можно сразу убрать) — светодиод №1 горит белым,
 *   WIN секунд (30) ждём кнопки двери (две кнопки последовательно на одном входе — нажать обе).
 *   Нажали — защёлка 1 открыта OPEN секунд (15), светодиод гаснет вместе с ней.
 *   Не успели — светодиод гаснет, прикладывай карту заново.
 * Этап 2 (коробка): то же самое со считывателем 2, кнопкой коробки, светодиодом №2 и защёлкой 2.
 *   При ORDER 1 коробка не реагирует, пока хоть раз не открыли дверь (сбрасывается RESET и перезагрузкой).
 * Открыть повторно можно сколько угодно раз. Чужая карта — светодиод этапа 1 с красный (UID в консоли).
 *
 * Пины:  RC522 SCK 4, MISO 5, MOSI 6, SDA(CS) 7 — дверь, 10 — коробка, RST обоих → 3.3 В, IRQ не нужен.
 *        Защёлки 0 — дверь, 1 — коробка (через MOSFET/реле).  Кнопки (на GND) 2 — дверь, 8 — коробка.
 *        WS2812 DIN → 3 (через 330 Ом), №1 — дверь, №2 — коробка.
 *
 * Консоль USB 115200 (сохраняется во флеш сразу):
 *   ?          — настройки, карты, состояние, версии чипов RC522 (0x91/0x92 — оригинал, 0x88/0xB2 — клоны)
 *   LEARN n    — следующая карта на считывателе n (1 дверь, 2 коробка) станет нужной (до 8 карт на считыватель)
 *   CLEAR n    — забыть все карты считывателя n
 *   WIN s      — сколько секунд действует карта (30);  OPEN s — сколько открыта защёлка (15)
 *   ORDER 0|1  — 1: коробка только после двери
 *   LACT 0|1   — уровень «открыто» на выходе защёлки (1)
 *   BRI p      — яркость светодиодов, %
 *   OPEN1 / OPEN2 — открыть защёлку для проверки;  RESET — всё закрыть, этапы заново
 *   MON 0|1    — печатать нажатия кнопок
 */
#include <Arduino.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

#define PIN_SCK  4
#define PIN_MISO 5
#define PIN_MOSI 6
#define PIN_LED  3
#define MAX_CARDS 8

static const uint8_t CS_PIN[2]   = {7, 10};
static const uint8_t LOCK_PIN[2] = {0, 1};
static const uint8_t BTN_PIN[2]  = {2, 8};
static const char*   NAME[2]     = {"door", "box"};

struct Cfg {
  int win = 30, open = 15, order = 1, lact = 1, bri = 40;
} cfg;

MFRC522 rfid[2] = {MFRC522(CS_PIN[0], MFRC522::UNUSED_PIN), MFRC522(CS_PIN[1], MFRC522::UNUSED_PIN)};
Adafruit_NeoPixel leds(2, PIN_LED, NEO_GRB + NEO_KHZ800);
Preferences prefs;

String cards[2][MAX_CARDS];
int    nCards[2] = {0, 0};

enum StageSt { IDLE, ARMED, OPENED };
struct Stage {
  StageSt  st = IDLE;
  uint32_t t0 = 0;
  bool     btn = false, btnPrev = false;
  uint32_t btnChangeMs = 0;
  bool     btnRaw = false;
} stg[2];

static bool    doorDone = false;
static int     learnFor = -1;
static bool    mon = false;
static uint8_t ver[2] = {0, 0};

// ---------- настройки ----------
static void loadCfg() {
  prefs.begin("doorbox", true);
  cfg.win = prefs.getInt("win", cfg.win);       cfg.open = prefs.getInt("open", cfg.open);
  cfg.order = prefs.getInt("order", cfg.order); cfg.lact = prefs.getInt("lact", cfg.lact);
  cfg.bri = prefs.getInt("bri", cfg.bri);
  for (int r = 0; r < 2; r++) {
    String s = prefs.getString(r ? "cards2" : "cards1", "");
    nCards[r] = 0;
    while (s.length() && nCards[r] < MAX_CARDS) {
      int c = s.indexOf(',');
      cards[r][nCards[r]++] = c < 0 ? s : s.substring(0, c);
      s = c < 0 ? "" : s.substring(c + 1);
    }
  }
  prefs.end();
}

static void saveCfg() {
  prefs.begin("doorbox", false);
  prefs.putInt("win", cfg.win);     prefs.putInt("open", cfg.open); prefs.putInt("order", cfg.order);
  prefs.putInt("lact", cfg.lact);   prefs.putInt("bri", cfg.bri);
  for (int r = 0; r < 2; r++) {
    String s;
    for (int i = 0; i < nCards[r]; i++) { if (i) s += ','; s += cards[r][i]; }
    prefs.putString(r ? "cards2" : "cards1", s);
  }
  prefs.end();
}

// ---------- выходы ----------
static void setLock(int r, bool open) { digitalWrite(LOCK_PIN[r], open == (cfg.lact != 0) ? HIGH : LOW); }

static uint32_t redUntil[2] = {0, 0};

static void setLed(int r, bool on) {
  uint8_t v = (uint8_t)(cfg.bri * 255 / 100);
  if (redUntil[r] && millis() < redUntil[r]) leds.setPixelColor(r, v, 0, 0);   // чужая карта
  else leds.setPixelColor(r, on ? v : 0, on ? v : 0, on ? v : 0);
  leds.show();
}

static void toIdle(int r) {
  stg[r].st = IDLE;
  setLock(r, false);
  setLed(r, false);
}

static void openLock(int r) {
  stg[r].st = OPENED;
  stg[r].t0 = millis();
  setLock(r, true);
  redUntil[r] = 0;
  setLed(r, false);
  if (r == 0) doorDone = true;
  Serial.printf("[%s] OPEN %d s\n", NAME[r], cfg.open);
}

// ---------- RFID ----------
static void initReader(int r) {
  rfid[r].PCD_Init();
  rfid[r].PCD_SetAntennaGain(MFRC522::RxGain_max);
  ver[r] = rfid[r].PCD_ReadRegister(MFRC522::VersionReg);
}

static String uidStr(const MFRC522::Uid& u) {
  String s;
  for (byte i = 0; i < u.size; i++) { char b[3]; sprintf(b, "%02X", u.uidByte[i]); s += b; }
  return s;
}

static bool known(int r, const String& uid) {
  for (int i = 0; i < nCards[r]; i++) if (cards[r][i] == uid) return true;
  return false;
}

static void pollReader(int r) {
  if (!rfid[r].PICC_IsNewCardPresent() || !rfid[r].PICC_ReadCardSerial()) return;
  String uid = uidStr(rfid[r].uid);
  rfid[r].PICC_HaltA();

  if (learnFor == r) {
    if (!known(r, uid) && nCards[r] < MAX_CARDS) { cards[r][nCards[r]++] = uid; saveCfg(); }
    learnFor = -1;
    Serial.printf("[%s] learned %s (%d карт)\n", NAME[r], uid.c_str(), nCards[r]);
    return;
  }
  bool ok = known(r, uid);
  bool locked = (r == 1 && cfg.order && !doorDone);
  Serial.printf("[%s] card %s %s\n", NAME[r], uid.c_str(),
                !ok ? "- чужая" : locked ? "- ок, но дверь ещё не открывали" : "- ок");
  if (!ok) { redUntil[r] = millis() + 1000; setLed(r, stg[r].st == ARMED); return; }
  if (locked || stg[r].st == OPENED) return;
  stg[r].st = ARMED;                      // повторное прикладывание продлевает окно
  stg[r].t0 = millis();
  setLed(r, true);
}

// ---------- кнопки (на GND, антидребезг 30 мс) ----------
static bool pressedEdge(int r) {
  Stage& s = stg[r];
  bool raw = digitalRead(BTN_PIN[r]) == LOW;
  uint32_t now = millis();
  if (raw != s.btnRaw) { s.btnRaw = raw; s.btnChangeMs = now; }
  if (now - s.btnChangeMs > 30) s.btn = raw;
  bool edge = s.btn && !s.btnPrev;
  if (mon && s.btn != s.btnPrev) Serial.printf("[%s] button %s\n", NAME[r], s.btn ? "down" : "up");
  s.btnPrev = s.btn;
  return edge;
}

// ---------- консоль ----------
static void printCfg() {
  Serial.printf("WIN %d s  OPEN %d s  ORDER %d  LACT %d  BRI %d%%\n", cfg.win, cfg.open, cfg.order, cfg.lact, cfg.bri);
  const char* sn[] = {"idle", "armed", "open"};
  for (int r = 0; r < 2; r++) {
    Serial.printf("%s: RC522 ver 0x%02X%s  state %s  button %s  cards:", NAME[r], ver[r],
                  (ver[r] == 0 || ver[r] == 0xFF) ? " (НЕ ОТВЕЧАЕТ)" : "", sn[stg[r].st],
                  digitalRead(BTN_PIN[r]) == LOW ? "down" : "up");
    for (int i = 0; i < nCards[r]; i++) Serial.printf(" %s", cards[r][i].c_str());
    Serial.println(nCards[r] ? "" : " нет (LEARN)");
  }
  Serial.printf("door opened: %s\n", doorDone ? "yes" : "no");
}

static void handleCmd(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  cmd.toUpperCase();
  String arg = sp < 0 ? "" : line.substring(sp + 1);
  arg.trim();
  bool has = arg.length() > 0;
  int ia = arg.toInt();
  int r = ia - 1;

  if (cmd == "?" || cmd == "HELP") { printCfg(); return; }
  if (cmd == "LEARN" && (r == 0 || r == 1)) { learnFor = r; Serial.printf("[%s] приложи карту\n", NAME[r]); return; }
  if (cmd == "CLEAR" && (r == 0 || r == 1)) { nCards[r] = 0; saveCfg(); printCfg(); return; }
  if (cmd == "OPEN1") { openLock(0); return; }
  if (cmd == "OPEN2") { openLock(1); return; }
  if (cmd == "RESET") { toIdle(0); toIdle(1); doorDone = false; learnFor = -1; Serial.println("reset"); return; }
  if (cmd == "MON")   { mon = has ? ia != 0 : !mon; Serial.printf("mon %d\n", mon); return; }

  if (cmd == "WIN" && has)        cfg.win = max(1, ia);
  else if (cmd == "OPEN" && has)  cfg.open = max(1, ia);
  else if (cmd == "ORDER" && has) cfg.order = ia ? 1 : 0;
  else if (cmd == "LACT" && has)  { cfg.lact = ia ? 1 : 0; for (int i = 0; i < 2; i++) setLock(i, stg[i].st == OPENED); }
  else if (cmd == "BRI" && has)   { cfg.bri = constrain(ia, 0, 100); for (int i = 0; i < 2; i++) setLed(i, stg[i].st == ARMED); }
  else { Serial.println("? команда. ? — настройки, список — в начале main.cpp"); return; }
  saveCfg();
  printCfg();
}

void setup() {
  loadCfg();
  for (int r = 0; r < 2; r++) {           // защёлки закрыты с самого старта
    pinMode(LOCK_PIN[r], OUTPUT);
    setLock(r, false);
    pinMode(BTN_PIN[r], INPUT_PULLUP);
    pinMode(CS_PIN[r], OUTPUT);
    digitalWrite(CS_PIN[r], HIGH);         // оба считывателя молчат, пока не спросим
  }
  Serial.begin(115200);
  leds.begin();
  leds.clear();
  leds.show();
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  for (int r = 0; r < 2; r++) initReader(r);
  delay(300);
  Serial.println("\n=== DOORBOX ===");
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
  static uint32_t lastPoll = 0, lastCheck = 0;
  if (now - lastPoll >= 50) {
    lastPoll = now;
    for (int r = 0; r < 2; r++) pollReader(r);
  }
  if (now - lastCheck >= 5000) {          // считыватель завис или отвалился — перезапуск
    lastCheck = now;
    for (int r = 0; r < 2; r++) {
      uint8_t v = rfid[r].PCD_ReadRegister(MFRC522::VersionReg);
      if (v == 0 || v == 0xFF || v != ver[r]) {
        initReader(r);
        Serial.printf("[%s] RC522 reinit, ver 0x%02X\n", NAME[r], ver[r]);
      }
    }
  }

  for (int r = 0; r < 2; r++)              // красный от чужой карты погас — вернуть обычный цвет
    if (redUntil[r] && now >= redUntil[r]) { redUntil[r] = 0; setLed(r, stg[r].st == ARMED); }

  for (int r = 0; r < 2; r++) {
    bool press = pressedEdge(r);
    Stage& s = stg[r];
    if (s.st == ARMED) {
      if (press) openLock(r);
      else if ((int32_t)(now - s.t0) > (int32_t)(cfg.win * 1000)) { toIdle(r); Serial.printf("[%s] время карты вышло\n", NAME[r]); }
    } else if (s.st == OPENED && (int32_t)(now - s.t0) > (int32_t)(cfg.open * 1000)) {
      toIdle(r);
      Serial.printf("[%s] closed\n", NAME[r]);
    }
  }
}

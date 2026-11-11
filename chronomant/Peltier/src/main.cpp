/*
 * ПЛАСТИНЫ ПЕЛЬТЬЕ — хрономаг (chronomage/candlestermo, плата Peltier)
 * ESP32-C3 + PCA9685 (I2C SDA=4, SCL=5, 0x40) → 8× BTS7960. Блок 12 В / 50 А.
 * Wi-Fi weasgley, MQTT quest-hub.local, OTA chrono-candlestermo / chrono, автооткат.
 *
 * Игра:
 *   - каждый круг хаба (quest/chronomage/cycle/start) — новая случайная раскладка:
 *     3 тёплых, 5 холодных. Раскладка → quest/chronomage/candlestermo/pattern (retained),
 *     8 символов, позиция 1..8 слева направо, '1' = тёплая. Сканер свечей сравнивает с ней.
 *   - пластина, сменившая сторону: оба канала 0 → BREAK_MS → 100 % на 3 с →
 *     30 % на 5 с → держим: тёплая 12 %, холодная 20 %.
 *     Не сменившая — продолжает держать свою мощность.
 *   - замок открыт (quest/chronomage/lock/state = OPEN) — всё выключено, круги игнорируются.
 *   - при включении сразу своя раскладка (не ждём круга хаба).
 *
 * Пластина N (1..8): канал 2(N-1) = нагрев (RPWM), 2(N-1)+1 = охлаждение (LPWM).
 * Два канала одной пары никогда не включены одновременно.
 *
 * Кнопки: New (новая раскладка сейчас), Stop (всё выкл), Start (продолжить игру).
 */
#include <Arduino.h>
#include <BookBeacon.h>
#include <WiFi.h>
#include <Wire.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"
#include "driver/gpio.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-candlestermo"
#define TOPIC_BASE   "quest/chronomage/candlestermo/"
#define T_CYCLE      "quest/chronomage/cycle/start"
#define T_LOCK       "quest/chronomage/lock/state"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

// ============ Железо ============
#define I2C_SDA        4
#define I2C_SCL        5
#define I2C_FREQ       100000
#define PCA9685_ADDR   0x40
#define PWM_FREQ_HZ    150
#define N_PLATES       8

// ============ Игра (целые числа, менять смело) ============
#define N_WARM           3
#define BOOST_PCT        100     // рывок при смене стороны
#define BOOST_MS         3000UL
#define MID_PCT          30      // доводка
#define MID_MS           5000UL
#define HOLD_HOT_PCT     12      // держим тёплую (без датчика: 15 % разогрело площадку до 110 °C, 5 % — холодновато)
#define HOLD_COLD_PCT    20     // держим холодную (с той стороны вентилятор)
#define BREAK_MS         75UL    // break-before-make
#define STAGGER_MS       100UL   // разнос старта рывков между пластинами

enum Side  { S_OFF, S_HOT, S_COLD };
enum Phase { P_OFF, P_BREAK, P_BOOST, P_MID, P_HOLD };

struct Plate {
  Side     side;
  Phase    phase;
  uint32_t phaseStart;
  int      pct;          // что сейчас выставлено
};

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);

static Plate    plates[N_PLATES];
static bool     pcaOk      = false;
static bool     gameOn     = true;     // false — Stop или замок открыт
static bool     lockOpen   = false;
static uint32_t cycleNo    = 0;
static char     pattern[N_PLATES + 1] = "00000000";
static volatile bool newRoundRequest = false;
static String   pendingCmd = "";

// ============================================================
//  PCA9685
// ============================================================
static bool pcaWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

static int pcaRead(uint8_t reg) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)PCA9685_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

static void pcaAllOff() { pcaWrite(0xFD, 0x10); pcaWrite(0xFC, 0); pcaWrite(0xFB, 0); pcaWrite(0xFA, 0); }

// После перезагрузки без снятия питания пины шины могут остаться захваченными
// (SCL прижат к 0). Поэтому: полностью отпустить пины → 9 тактов SCL + STOP →
// Wire заново. Не ответил — программный сброс PCA9685 (SWRST) и пониженная частота.
static int  lastI2cErr = 0;
static char lineInfo[24] = "";

// Есть ли внешняя подтяжка (10к на модуле) на каждой линии: с внутренней
// подтяжкой к земле (~45к) линия с внешней подтяжкой всё равно читается как 1.
static void i2cLineCheck() {
  Wire.end();
  gpio_reset_pin((gpio_num_t)I2C_SDA);
  gpio_reset_pin((gpio_num_t)I2C_SCL);
  pinMode(I2C_SDA, INPUT_PULLDOWN);
  pinMode(I2C_SCL, INPUT_PULLDOWN);
  delay(5);
  int sda = digitalRead(I2C_SDA), scl = digitalRead(I2C_SCL);
  snprintf(lineInfo, sizeof(lineInfo), "SDA %s SCL %s", sda ? "ok" : "NOPULL", scl ? "ok" : "NOPULL");
  Serial.printf("[I2C] линии: %s\n", lineInfo);
}

static void i2cReleasePins() {
  Wire.end();
  gpio_reset_pin((gpio_num_t)I2C_SDA);
  gpio_reset_pin((gpio_num_t)I2C_SCL);
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, INPUT_PULLUP);
  delay(2);
}

static void i2cBusRecover() {
  i2cReleasePins();
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);        // STOP: SDA 0→1 при SCL=1
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
  gpio_reset_pin((gpio_num_t)I2C_SDA);
  gpio_reset_pin((gpio_num_t)I2C_SCL);
}

static bool pcaProbe(uint32_t freq) {
  Wire.begin(I2C_SDA, I2C_SCL, freq);
  Wire.setTimeOut(50);
  Wire.beginTransmission(PCA9685_ADDR);
  lastI2cErr = Wire.endTransmission();
  if (lastI2cErr == 0) return true;
  // SWRST: general call 0x00, байт 0x06 — PCA9685 сбрасывается как после включения
  Wire.beginTransmission(0x00);
  Wire.write(0x06);
  Wire.endTransmission();
  delay(2);
  Wire.beginTransmission(PCA9685_ADDR);
  lastI2cErr = Wire.endTransmission();
  return lastI2cErr == 0;
}

static bool pcaInit() {
  i2cLineCheck();
  bool ok = false;
  const uint32_t freqs[] = { I2C_FREQ, 50000, 10000 };
  for (uint32_t f : freqs) {
    i2cBusRecover();
    if (pcaProbe(f)) { ok = true; Serial.printf("[PCA] ответил на %u Гц\n", f); break; }
    Serial.printf("[PCA] нет ответа на %u Гц (err %d, SDA=%d SCL=%d)\n", f, lastI2cErr,
                  digitalRead(I2C_SDA), digitalRead(I2C_SCL));
  }
  if (!ok) return false;
  int m1 = pcaRead(0x00);
  if (m1 < 0) return false;
  pcaAllOff();
  uint8_t pre = (uint8_t)(25000000.0f / (4096.0f * PWM_FREQ_HZ) - 0.5f);
  pcaWrite(0x00, (m1 & 0x7F) | 0x10);   // SLEEP — частоту меняем только во сне
  pcaWrite(0xFE, pre);
  pcaWrite(0x00, (m1 & ~0x10) | 0x20);  // проснуться, auto-increment
  delay(1);
  return pcaRead(0xFE) == pre;
}

// Канал: 0 % — FULL_OFF, 100 % — FULL_ON, иначе ШИМ
static void setChannel(int ch, int pct) {
  uint8_t base = 0x06 + 4 * ch;
  if (pct <= 0) {
    pcaWrite(base + 3, 0x10);
    pcaWrite(base + 0, 0); pcaWrite(base + 1, 0); pcaWrite(base + 2, 0);
  } else if (pct >= 100) {
    pcaWrite(base + 1, 0x10);                    // FULL_ON, потом снять FULL_OFF
    pcaWrite(base + 0, 0); pcaWrite(base + 2, 0);
    pcaWrite(base + 3, 0x00);
  } else {
    uint16_t off = (uint32_t)pct * 4095 / 100;
    pcaWrite(base + 1, 0x00); pcaWrite(base + 0, 0);
    pcaWrite(base + 2, off & 0xFF);
    pcaWrite(base + 3, (off >> 8) & 0x0F);
  }
}

// Выставить пластине мощность на "своём" канале; второй канал всегда 0
static void drivePlate(int i, int pct) {
  Plate& p = plates[i];
  if (!pcaOk) return;
  int hot = 2 * i, cold = 2 * i + 1;
  if (p.side == S_HOT)       { setChannel(cold, 0); setChannel(hot,  pct); }
  else if (p.side == S_COLD) { setChannel(hot,  0); setChannel(cold, pct); }
  else                       { setChannel(hot,  0); setChannel(cold, 0); }
  p.pct = pct;
}

// ============================================================
//  Пластины
// ============================================================
static void plateOff(int i) {
  plates[i].side  = S_OFF;
  plates[i].phase = P_OFF;
  drivePlate(i, 0);
}

static void allOff() {
  for (int i = 0; i < N_PLATES; i++) plateOff(i);
  if (pcaOk) pcaAllOff();
}

// Новая сторона: сначала оба канала в 0, рывок начнётся через BREAK_MS (+разнос)
static void plateFlip(int i, Side s, uint32_t delayMs) {
  Plate& p = plates[i];
  if (pcaOk) { setChannel(2 * i, 0); setChannel(2 * i + 1, 0); }
  p.pct        = 0;
  p.side       = s;
  p.phase      = P_BREAK;
  p.phaseStart = millis() + delayMs;
}

static int holdPct(Side s) { return s == S_HOT ? HOLD_HOT_PCT : HOLD_COLD_PCT; }

// Конечный автомат каждой пластины, зовётся часто
static void platesTick() {
  uint32_t now = millis();
  for (int i = 0; i < N_PLATES; i++) {
    Plate& p = plates[i];
    if ((int32_t)(now - p.phaseStart) < 0) continue;     // ждём своей очереди
    uint32_t el = now - p.phaseStart;
    switch (p.phase) {
      case P_BREAK:
        if (el >= BREAK_MS) { p.phase = P_BOOST; p.phaseStart = now; drivePlate(i, BOOST_PCT); }
        break;
      case P_BOOST:
        if (el >= BOOST_MS) { p.phase = P_MID;   p.phaseStart = now; drivePlate(i, MID_PCT); }
        break;
      case P_MID:
        if (el >= MID_MS)   { p.phase = P_HOLD;  p.phaseStart = now; drivePlate(i, holdPct(p.side)); }
        break;
      default:
        break;
    }
  }
}

// Новая раскладка: случайные N_WARM тёплых, остальные холодные
static void newRound() {
  bool warm[N_PLATES] = {false};
  int  idx[N_PLATES];
  for (int i = 0; i < N_PLATES; i++) idx[i] = i;
  for (int i = N_PLATES - 1; i > 0; i--) {                 // перемешать
    int j = esp_random() % (i + 1);
    int t = idx[i]; idx[i] = idx[j]; idx[j] = t;
  }
  for (int k = 0; k < N_WARM; k++) warm[idx[k]] = true;

  uint32_t stagger = 0;
  for (int i = 0; i < N_PLATES; i++) {
    Side s = warm[i] ? S_HOT : S_COLD;
    pattern[i] = warm[i] ? '1' : '0';
    if (plates[i].side != s) {                              // сменила сторону — рывок
      plateFlip(i, s, stagger);
      stagger += STAGGER_MS;
    }
  }
  pattern[N_PLATES] = 0;
  Serial.printf("[ROUND] cycle %u pattern %s\n", cycleNo, pattern);
  mqtt.publish(TOPIC_BASE "pattern", pattern, 0, true);
}

// ============================================================
//  MQTT
// ============================================================
static String warmList() {
  String s = "";
  for (int i = 0; i < N_PLATES; i++) if (pattern[i] == '1') { if (s.length()) s += ","; s += (i + 1); }
  return s;
}

static String infoLine() {
  if (!pcaOk)   { char b[64]; snprintf(b, sizeof(b), "NO PCA9685 err %d | %s", lastI2cErr, lineInfo); return b; }
  if (lockOpen) return "OFF: lock open";
  if (!gameOn)  return "OFF: stopped";
  int boosting = 0;
  for (int i = 0; i < N_PLATES; i++) if (plates[i].phase == P_BOOST || plates[i].phase == P_MID) boosting++;
  char buf[64];
  snprintf(buf, sizeof(buf), "warm %s | cycle %u | transit %d", warmList().c_str(), cycleNo, boosting);
  return buf;
}

static void publishState() {
  mqtt.publish(TOPIC_BASE "state", (gameOn && !lockOpen && pcaOk) ? "ON" : "OFF");
  mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
}

static void handleCmd(String c) {
  c.trim();
  c.toUpperCase();
  if (c == "NEW") {
    if (gameOn && !lockOpen) newRound();
  } else if (c == "STOP") {
    gameOn = false;
    allOff();
  } else if (c == "START") {
    gameOn = true;
    if (!lockOpen) newRound();
  } else {
    Serial.println("[CMD] ? " + c);
    return;
  }
  Serial.println("[CMD] " + c + " → " + infoLine());
  publishState();
}

// ============================================================
//  OTA / Wi-Fi
// ============================================================
static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println("[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку");
    if (pcaOk) pcaAllOff();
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
    Serial.println(F("[WiFi] нет связи 20 с — переподключаюсь"));
    WiFi.disconnect();
    wifiBegin();
    downSince = millis();
  }
}

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  bookBeaconBegin("candlestermo");   // книга-подсказка узнаёт задание по маячку
  delay(300);
  Serial.println(F("\n=== PELTIER game (chronomage/candlestermo) ==="));

  for (int i = 0; i < N_PLATES; i++) plates[i] = { S_OFF, P_OFF, 0, 0 };
  pcaOk = pcaInit();                                  // первым делом — всё выключено
  Serial.printf("[PCA] %s\n", pcaOk ? "OK, всё выключено" : "НЕ НАЙДЕН (SDA4 SCL5, 0x40)");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { allOff(); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  // команды и события копим, выполняем в loop
  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.subscribe(T_CYCLE, [](const char* t, const char* p) {
    const char* c = strstr(p, "\"cycle\":");
    if (c) cycleNo = strtoul(c + 8, NULL, 10);
    newRoundRequest = true;
  });
  mqtt.subscribe(T_LOCK, [](const char* t, const char* p) {
    bool open = strcasecmp(p, "OPEN") == 0;
    if (open != lockOpen) {
      lockOpen = open;
      Serial.printf("[LOCK] %s\n", open ? "открыт — всё выключаю" : "закрыт — игра продолжается");
      if (open) allOff();
      else      newRoundRequest = true;
    }
  });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "New:"   TOPIC_BASE "cmd:NEW|"
      "Stop:"  TOPIC_BASE "cmd:STOP|"
      "Start:" TOPIC_BASE "cmd:START", 0, true);
    publishState();
  };
  mqtt.begin();

  newRoundRequest = true;                             // сразу своя раскладка
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  // PCA не нашёлся — пробуем снова раз в 5 с
  static uint32_t lastPcaTry = 0;
  if (!pcaOk && millis() - lastPcaTry > 5000) {
    lastPcaTry = millis();
    pcaOk = pcaInit();
    if (pcaOk) { Serial.println(F("[PCA] найден")); newRoundRequest = true; }
  }

  if (pendingCmd.length()) {
    String c = pendingCmd;
    pendingCmd = "";
    handleCmd(c);
  }
  if (newRoundRequest) {
    newRoundRequest = false;
    if (gameOn && !lockOpen && pcaOk) { newRound(); publishState(); }
  }

  platesTick();

  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (line.length()) handleCmd(line); line = ""; }
    else if (line.length() < 32) line += ch;
  }

  static uint32_t last = 0;
  if (millis() - last >= 2000) {
    last = millis();
    // rssi — признак "жив и в сети" для хаба
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
    publishState();
  }
  delay(5);
}

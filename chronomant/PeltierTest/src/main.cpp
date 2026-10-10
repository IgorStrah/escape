/*
 * ПЛАСТИНЫ ПЕЛЬТЬЕ — ТЕСТОВАЯ ПАНЕЛЬ (peltier/test)
 * ESP32-C3 + PCA9685 (I2C SDA=4, SCL=5, 0x40) → 8× BTS7960.
 * Wi-Fi weasgley, MQTT quest-hub.local, OTA esp-a31438 / chrono, автооткат.
 *
 * Пластина N: канал 2N = нагрев (RPWM), 2N+1 = охлаждение (LPWM).
 * Кнопки в хабе (quest/peltier/test/cmd):
 *   HOT / COLD / OFF   — все 8 пластин в нагрев / охлаждение / выкл
 *   SWAP               — горячие ↔ холодные
 *   HOT+ HOT- COLD+ COLD-  — мощность ±5 %
 * Безопасность:
 *   - break-before-make: оба канала пластины в 0 → пауза → нужный канал;
 *     два канала одной пары никогда не включены одновременно;
 *   - пластины включаются по очереди с шагом STAGGER_MS (пусковой ток БП);
 *   - при старте всё выключено; без команд AUTO_OFF_MS — всё выключается.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define OTA_HOSTNAME "esp-a31438"
#define TOPIC_BASE   "quest/peltier/test/"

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

// ============ Режимы ============
#define HOT_DEFAULT_PCT    5
#define COLD_DEFAULT_PCT   15
#define STEP_PCT           5
#define MAX_PCT            100
#define BREAK_MS           75UL          // пауза break-before-make
#define STAGGER_MS         150UL         // шаг включения пластин
#define AUTO_OFF_MS        (10UL * 60UL * 1000UL)

enum Mode { M_OFF, M_HOT, M_COLD };
static const char* MODE_NAME[] = { "OFF", "HOT", "COLD" };

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);

static Mode     mode       = M_OFF;
static int      hotPct     = HOT_DEFAULT_PCT;
static int      coldPct    = COLD_DEFAULT_PCT;
static bool     pcaOk      = false;
static uint32_t lastCmdMs  = 0;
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

// Все выходы — FULL_OFF
static void pcaAllOff() { pcaWrite(0xFD, 0x10); pcaWrite(0xFC, 0); pcaWrite(0xFB, 0); pcaWrite(0xFA, 0); }

// Если плата перезагрузилась посреди обмена, PCA9685 может держать SDA в 0.
// 9 тактов на SCL + STOP отпускают шину.
static void i2cBusRecover() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);        // STOP: SDA 0→1 при SCL=1
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
}

// Диагностика, если PCA не отвечает: уровни линий в покое и кто есть на шине
static String i2cDiag = "";

static void i2cDiagnose() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLDOWN);            // внешняя подтяжка 10к перетянет → 1
  pinMode(I2C_SCL, INPUT_PULLDOWN);
  delay(2);
  int sda = digitalRead(I2C_SDA), scl = digitalRead(I2C_SCL);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  Wire.setTimeOut(20);
  String found = "";
  int n = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { n++; if (n <= 4) { char b[6]; snprintf(b, sizeof(b), " %02X", a); found += b; } }
  }
  char buf[64];
  snprintf(buf, sizeof(buf), "SDA=%d SCL=%d pullup:%s | %d dev%s%s",
           sda, scl, (sda && scl) ? "yes" : "NO", n, found.c_str(), n > 4 ? "..." : "");
  i2cDiag = buf;
  Serial.println("[I2C] " + i2cDiag);
}

static bool pcaInit() {
  i2cBusRecover();
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  Wire.setTimeOut(50);
  int m1 = pcaRead(0x00);
  if (m1 < 0) { i2cDiagnose(); return false; }
  i2cDiag = "";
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
  if (pct <= 0) {                              // сначала OFF, потом остальное
    pcaWrite(base + 3, 0x10);
    pcaWrite(base + 0, 0); pcaWrite(base + 1, 0); pcaWrite(base + 2, 0);
  } else if (pct >= 100) {
    pcaWrite(base + 3, 0x00); pcaWrite(base + 2, 0);
    pcaWrite(base + 0, 0);    pcaWrite(base + 1, 0x10);
  } else {
    uint16_t off = (uint32_t)pct * 4095 / 100;
    pcaWrite(base + 1, 0x00); pcaWrite(base + 0, 0);
    pcaWrite(base + 2, off & 0xFF);
    pcaWrite(base + 3, (off >> 8) & 0x0F);
  }
}

// ============================================================
//  Пластины
// ============================================================
static void service();

// Все пластины в новый режим: сначала гасим все, пауза, потом по очереди включаем
static void applyAll(Mode m) {
  if (!pcaOk) return;
  for (int p = 0; p < N_PLATES; p++) { setChannel(2 * p, 0); setChannel(2 * p + 1, 0); }
  mode = m;
  if (m == M_OFF) return;
  delay(BREAK_MS);
  for (int p = 0; p < N_PLATES; p++) {
    if (m == M_HOT) setChannel(2 * p,     hotPct);
    else            setChannel(2 * p + 1, coldPct);
    uint32_t t = millis();
    while (millis() - t < STAGGER_MS) { service(); delay(1); }
  }
}

// Только мощность, без смены полярности
static void updateDuty() {
  if (!pcaOk || mode == M_OFF) return;
  for (int p = 0; p < N_PLATES; p++) {
    if (mode == M_HOT) setChannel(2 * p,     hotPct);
    else               setChannel(2 * p + 1, coldPct);
  }
}

static String infoLine() {
  char buf[96];
  if (!pcaOk) return "NO PCA | " + i2cDiag;
  uint32_t left = 0;
  if (mode != M_OFF) {
    uint32_t el = millis() - lastCmdMs;
    left = el < AUTO_OFF_MS ? (AUTO_OFF_MS - el) / 1000 : 0;
  }
  if (mode == M_OFF) snprintf(buf, sizeof(buf), "OFF | hot %d%% cold %d%%", hotPct, coldPct);
  else snprintf(buf, sizeof(buf), "%s %d%% x8 | hot %d%% cold %d%% | off in %lus",
                MODE_NAME[mode], mode == M_HOT ? hotPct : coldPct, hotPct, coldPct, left);
  return buf;
}

static void publishState() {
  mqtt.publish(TOPIC_BASE "state", mode == M_OFF ? "OFF" : "ON");
  mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
}

static void handleCmd(String c) {
  c.trim();
  c.toUpperCase();
  lastCmdMs = millis();
  if      (c == "HOT")   applyAll(M_HOT);
  else if (c == "COLD")  applyAll(M_COLD);
  else if (c == "OFF")   applyAll(M_OFF);
  else if (c == "SWAP")  applyAll(mode == M_HOT ? M_COLD : mode == M_COLD ? M_HOT : M_OFF);
  else if (c == "HOT+")  { hotPct  = min(MAX_PCT, hotPct + STEP_PCT);  updateDuty(); }
  else if (c == "HOT-")  { hotPct  = max(0,       hotPct - STEP_PCT);  updateDuty(); }
  else if (c == "COLD+") { coldPct = min(MAX_PCT, coldPct + STEP_PCT); updateDuty(); }
  else if (c == "COLD-") { coldPct = max(0,       coldPct - STEP_PCT); updateDuty(); }
  else { Serial.println("[CMD] ? " + c); return; }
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

static void service() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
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
  delay(300);
  Serial.println(F("\n=== PELTIER test panel (peltier/test) ==="));

  // Первым делом — все выходы выключены
  pcaOk = pcaInit();
  Serial.printf("[PCA] %s\n", pcaOk ? "OK, всё выключено" : "НЕ НАЙДЕН (SDA4 SCL5, 0x40)");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { if (pcaOk) pcaAllOff(); mode = M_OFF; Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  // команды копим и выполняем в loop — applyAll зовёт mqtt.loop изнутри
  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "HOT:"   TOPIC_BASE "cmd:HOT|"
      "COLD:"  TOPIC_BASE "cmd:COLD|"
      "OFF:"   TOPIC_BASE "cmd:OFF|"
      "Swap:"  TOPIC_BASE "cmd:SWAP|"
      "Hot+:"  TOPIC_BASE "cmd:HOT+|"
      "Hot-:"  TOPIC_BASE "cmd:HOT-|"
      "Cold+:" TOPIC_BASE "cmd:COLD+|"
      "Cold-:" TOPIC_BASE "cmd:COLD-", 0, true);
    publishState();
  };
  mqtt.begin();
}

void loop() {
  service();
  wifiCheck();

  // PCA не нашёлся — пробуем снова раз в 5 с
  static uint32_t lastPcaTry = 0;
  if (!pcaOk && millis() - lastPcaTry > 5000) {
    lastPcaTry = millis();
    pcaOk = pcaInit();
    if (pcaOk) { Serial.println(F("[PCA] найден, всё выключено")); mode = M_OFF; publishState(); }
  }

  if (pendingCmd.length()) {
    String c = pendingCmd;
    pendingCmd = "";
    handleCmd(c);
  }

  // защита: без команд AUTO_OFF_MS — всё выключить
  if (mode != M_OFF && millis() - lastCmdMs > AUTO_OFF_MS) {
    Serial.println(F("[SAFE] нет команд 10 мин — всё выключено"));
    applyAll(M_OFF);
    publishState();
  }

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

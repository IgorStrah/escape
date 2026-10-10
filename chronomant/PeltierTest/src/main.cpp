/*
 * ПЛАСТИНЫ ПЕЛЬТЬЕ — ТЕСТ ПЛАТЫ (peltier/test)
 * ESP32-C3. Wi-Fi weasgley, MQTT quest-hub.local, OTA esp-a31438 / chrono, автооткат.
 *
 * Что проверяет (выходы мостов при этом НЕ включаются):
 *   1. Ищет шину I2C: сначала SDA=4/SCL=5, потом перебирает безопасные пины C3.
 *   2. Сканирует адреса 0x08..0x77.
 *   3. PCA9685 (0x40): чтение MODE1, установка частоты, запись/чтение регистров
 *      всех 16 каналов с битом FULL_OFF — выход остаётся выключенным.
 *   Результат — в quest/peltier/test/info (кратко) и .../report (подробно), в Serial.
 *
 * Схема (из спецификации): пластина N → канал 2N = нагрев (RPWM), 2N+1 = охлаждение (LPWM).
 * Кнопка Rescan (cmd RESCAN) — повторить проверку.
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

// ============ I2C / PCA9685 ============
#define PCA9685_ADDR   0x40
#define PWM_FREQ_HZ    150
#define I2C_FREQ       100000

// Безопасные пины C3 SuperMini: не strapping (2, 8, 9), не USB (18, 19), не флеш (11-17)
static const int CANDIDATE_PINS[] = { 4, 5, 6, 7, 0, 1, 3, 10, 20, 21 };
#define N_CANDIDATES (sizeof(CANDIDATE_PINS) / sizeof(CANDIDATE_PINS[0]))

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);

static int     busSda = -1, busScl = -1;
static String  infoLine = "test not run";
static String  report   = "";
static volatile bool rescanRequest = true;

static void ota_confirm_or_rollback();

// Пока идёт долгий перебор пинов — не бросаем хаб и OTA
static void service() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
}

// ============================================================
//  I2C
// ============================================================
static int scanBus(uint8_t* found, int maxFound) {
  int n = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0 && n < maxFound) found[n++] = a;
    if ((a & 15) == 0) service();
  }
  return n;
}

// Ищем пины, на которых шина отвечает. Возвращает число найденных адресов.
static int findBus(uint8_t* found, int maxFound) {
  for (size_t i = 0; i < N_CANDIDATES; i++) {
    for (size_t j = 0; j < N_CANDIDATES; j++) {
      if (i == j) continue;
      int sda = CANDIDATE_PINS[i], scl = CANDIDATE_PINS[j];
      Serial.printf("[SCAN] SDA=%d SCL=%d\n", sda, scl);
      Wire.end();
      Wire.begin(sda, scl, I2C_FREQ);
      Wire.setTimeOut(5);
      int n = scanBus(found, maxFound);
      service();
      if (n > 0) { busSda = sda; busScl = scl; return n; }
    }
  }
  Wire.end();
  busSda = busScl = -1;
  return 0;
}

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

// Все выходы — FULL_OFF (ALL_LED_OFF_H, бит 4)
static void pcaAllOff() { pcaWrite(0xFD, 0x10); }

// Частота: prescale = 25 МГц / (4096 * f) - 1, менять только в SLEEP
static bool pcaSetFreq(int hz) {
  uint8_t pre = (uint8_t)(25000000.0f / (4096.0f * hz) - 0.5f);
  int m1 = pcaRead(0x00);
  if (m1 < 0) return false;
  pcaWrite(0x00, (m1 & 0x7F) | 0x10);   // SLEEP
  pcaWrite(0xFE, pre);
  pcaWrite(0x00, (m1 & ~0x10) | 0x20);  // проснуться, auto-increment
  delay(1);
  return pcaRead(0xFE) == pre;
}

// Регистры канала: ON_L ON_H OFF_L OFF_H = 0x06 + 4*ch. В OFF_H всегда бит 4 (FULL_OFF).
static bool pcaChannelTest(int ch) {
  uint8_t base = 0x06 + 4 * ch;
  const uint8_t pat[][4] = { { 0x55, 0x05, 0xAA, 0x1A }, { 0xAA, 0x0A, 0x55, 0x15 } };
  bool ok = true;
  for (auto& p : pat) {
    pcaWrite(base + 3, p[3]);            // сначала FULL_OFF
    pcaWrite(base + 0, p[0]);
    pcaWrite(base + 1, p[1]);
    pcaWrite(base + 2, p[2]);
    for (int k = 0; k < 4; k++) if (pcaRead(base + k) != p[k]) ok = false;
  }
  pcaWrite(base + 3, 0x10);              // выключен
  pcaWrite(base + 0, 0);
  pcaWrite(base + 1, 0);
  pcaWrite(base + 2, 0);
  return ok;
}

static void runTest() {
  uint8_t found[16];
  char buf[160];
  report = "";

  int n = 0;
  // сначала пины старого стенда
  Wire.end();
  Wire.begin(4, 5, I2C_FREQ);
  Wire.setTimeOut(5);
  n = scanBus(found, 16);
  if (n > 0) { busSda = 4; busScl = 5; }
  else       n = findBus(found, 16);

  if (n == 0) {
    infoLine = "I2C: nothing found on any pins";
    report   = infoLine + " (checked pins 0,1,3,4,5,6,7,10,20,21)";
    Serial.println("[TEST] " + report);
    return;
  }

  snprintf(buf, sizeof(buf), "I2C SDA=%d SCL=%d:", busSda, busScl);
  report = buf;
  bool hasPca = false;
  for (int i = 0; i < n; i++) {
    snprintf(buf, sizeof(buf), " 0x%02X", found[i]);
    report += buf;
    if (found[i] == PCA9685_ADDR) hasPca = true;
  }
  if (!hasPca) {
    snprintf(buf, sizeof(buf), "SDA%d SCL%d: %d dev, NO PCA9685 @0x40", busSda, busScl, n);
    infoLine = buf;
    report  += " | PCA9685 @0x40 НЕ найден";
    Serial.println("[TEST] " + report);
    return;
  }

  Wire.setTimeOut(50);
  pcaAllOff();
  int  mode1  = pcaRead(0x00);
  bool freqOk = pcaSetFreq(PWM_FREQ_HZ);
  int  okCh = 0;
  String bad = "";
  for (int ch = 0; ch < 16; ch++) {
    if (pcaChannelTest(ch)) okCh++;
    else { bad += " "; bad += ch; }
  }
  pcaAllOff();

  snprintf(buf, sizeof(buf), " | PCA9685 MODE1=0x%02X freq %d Hz %s | channels %d/16 OK",
           mode1, PWM_FREQ_HZ, freqOk ? "OK" : "FAIL", okCh);
  report += buf;
  if (bad.length()) report += " | bad:" + bad;

  snprintf(buf, sizeof(buf), "SDA%d SCL%d PCA OK ch %d/16 freq %s%s",
           busSda, busScl, okCh, freqOk ? "ok" : "FAIL", n > 1 ? " +other" : "");
  infoLine = buf;
  Serial.println("[TEST] " + report);
}

static void publishAll() {
  mqtt.publish(TOPIC_BASE "info", infoLine.c_str());
  mqtt.publish(TOPIC_BASE "report", report.c_str(), 0, true);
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
  delay(300);
  Serial.println(F("\n=== PELTIER board test (peltier/test) ==="));

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]()  { pcaAllOff(); Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) {
    if (strcasecmp(p, "RESCAN") == 0) rescanRequest = true;
  });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons", "Rescan:" TOPIC_BASE "cmd:RESCAN", 0, true);
    publishAll();
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (rescanRequest && !g_ota_pending && mqtt.connected()) {
    rescanRequest = false;
    infoLine = "testing...";
    mqtt.publish(TOPIC_BASE "info", infoLine.c_str());
    runTest();
    publishAll();
  }

  static uint32_t last = 0;
  if (millis() - last >= 5000) {
    last = millis();
    // rssi — признак "жив и в сети" для хаба
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
    mqtt.publish(TOPIC_BASE "info", infoLine.c_str());
  }
  delay(5);
}

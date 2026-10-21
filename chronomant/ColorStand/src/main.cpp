/*
 * СТЕНД ЦВЕТА — хрономаг. ШАГ 1: тест датчика цвета APDS-9960 (GY-9960)
 * ESP32-C3 SuperMini / PlatformIO (framework = arduino)
 *
 * Просто показывает в хабе, что видит датчик: название цвета + сырые R G B C
 * и приближение. Ни ленты, ни кристалла пока нет.
 *
 * Подключение GY-9960 (питание ТОЛЬКО 3.3 В, от 5 В сгорит):
 *   VCC → 3V3, GND → GND, SDA → GPIO4, SCL → GPIO5
 *   (драйвер свой, без библиотеки: Adafruit/SparkFun отвергают клоны с ID не 0xAB)
 *   INT, VL — не подключать (перемычка PS на плате запаяна — ИК-диод
 *   приближения питается от VCC).
 *   GPIO20/21 не трогаем — рядом антенна. GPIO2/8/9 — загрузочные.
 *
 * Хаб: quest/chronomage/colorstand/
 *   info  — "RED  r812 g140 b95 c1050 p3" (цвет, сырые каналы, приближение 0..255)
 *   state — ON, если видит цвет (не DARK), иначе OFF
 *   cmd   — GAIN 1|4|16|64, TIME мс (2.78..712), DARK c (порог «темно»),
 *           WHITE % (насыщенность ниже — белый), RAW 0|1 (печать в порт каждые 200 мс)
 *   Те же команды — в мониторе порта (115200).
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

#define OTA_HOSTNAME "chrono-color"
#define TOPIC_BASE   "quest/chronomage/colorstand/"

static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

#define I2C_SDA 4
#define I2C_SCL 5

PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
static bool    g_apdsOk = false;
static uint8_t g_apdsId = 0;           // 0xAB — оригинал, у клонов GY-9960 бывает 0xA8/0x9C
static String  g_i2cFound;             // что нашлось на шине, если датчика нет

// ---- настройки (меняются командами) ----
static int   g_gain   = 4;        // 1/4/16/64
static float g_timeMs = 100;      // время накопления
static int   g_dark   = 30;       // C ниже — «темно»
static int   g_white  = 15;       // насыщенность ниже, % — «белый»
static bool  g_raw    = false;

// ---- последнее измерение ----
static uint16_t r_, g_, b_, c_;
static uint8_t  prox_;
static const char* g_color = "DARK";
static String   pendingCmd;

// ---- APDS-9960 напрямую по регистрам: библиотеки отвергают клоны с «чужим» ID ----
#define APDS_ADDR 0x39
static bool apdsWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(APDS_ADDR); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool apdsRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(APDS_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)APDS_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void applySensor() {
  int ag = g_gain >= 64 ? 3 : g_gain >= 16 ? 2 : g_gain >= 4 ? 1 : 0;
  int at = 256 - (int)lroundf(g_timeMs / 2.78f);          // ATIME: 2.78 мс на шаг
  apdsWrite(0x81, constrain(at, 0, 255));
  apdsWrite(0x8F, (2 << 2) | ag);                        // CONTROL: ИК 100 мА, PGAIN 4x, AGAIN
}

static bool apdsInit() {
  uint8_t id;
  if (!apdsRead(0x92, &id, 1)) return false;
  g_apdsId = id;
  apdsWrite(0x80, 0x00);                                 // выкл перед настройкой
  apdsWrite(0x8E, 0x87);                                 // PPULSE: 16 мкс × 8 импульсов
  applySensor();
  apdsWrite(0x80, 0x07);                                 // PON | AEN (цвет) | PEN (приближение)
  return true;
}

static void i2cScan() {
  g_i2cFound = "";
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { char b[6]; snprintf(b, sizeof(b), " %02X", a); g_i2cFound += b; }
  }
  if (!g_i2cFound.length()) g_i2cFound = " none";
}

// Название цвета по сырым каналам: тон по нормированным R G B, «белый» — малая насыщенность
static const char* classify(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
  if (c < g_dark) return "DARK";
  float mx = max(r, max(g, b)), mn = min(r, min(g, b));
  if (mx <= 0) return "DARK";
  float sat = (mx - mn) / mx * 100;
  if (sat < g_white) return "WHITE";
  float h;
  if (mx == r)      h = 60 * fmodf((g - b) / (mx - mn), 6);
  else if (mx == g) h = 60 * ((b - r) / (mx - mn) + 2);
  else              h = 60 * ((r - g) / (mx - mn) + 4);
  if (h < 0) h += 360;
  if (h < 20 || h >= 330) return "RED";
  if (h < 45)  return "ORANGE";
  if (h < 70)  return "YELLOW";
  if (h < 160) return "GREEN";
  if (h < 200) return "CYAN";
  if (h < 260) return "BLUE";
  return "PURPLE";
}

static String infoLine() {
  if (!g_apdsOk) return "APDS NOT FOUND, i2c:" + g_i2cFound;
  char buf[64];
  snprintf(buf, sizeof(buf), "%-6s r%u g%u b%u c%u p%u", g_color, r_, g_, b_, c_, prox_);
  return buf;
}

static void handleCmd(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp);
  float v = sp < 0 ? -1 : s.substring(sp + 1).toFloat();
  if      (k == "GAIN"  && v > 0)  { g_gain = v;   applySensor(); }
  else if (k == "TIME"  && v > 0)  { g_timeMs = v; applySensor(); }
  else if (k == "DARK"  && v >= 0) g_dark = v;
  else if (k == "WHITE" && v >= 0) g_white = v;
  else if (k == "RAW")             g_raw = v > 0;
  else { Serial.println(F("? GAIN 1|4|16|64, TIME мс, DARK c, WHITE %, RAW 0|1")); return; }
  Serial.printf("ok: gain %d, time %.0f мс, dark %d, white %d%%, raw %d\n",
                g_gain, g_timeMs, g_dark, g_white, g_raw);
  mqtt.publish(TOPIC_BASE "info", ("gain " + String(g_gain) + " time " + String(g_timeMs, 0) +
                                   " dark " + String(g_dark) + " white " + String(g_white)).c_str());
}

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

void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== ColorStand step 1: APDS-9960 test ==="));

  Wire.begin(I2C_SDA, I2C_SCL);
  g_apdsOk = apdsInit();
  if (g_apdsOk) Serial.printf("[APDS] OK 0x39, ID 0x%02X\n", g_apdsId);
  else { i2cScan(); Serial.printf("[APDS] НЕ НАЙДЕН, на шине:%s\n", g_i2cFound.c_str()); }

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

  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "buttons",
      "Gain 1:"  TOPIC_BASE "cmd:GAIN 1|"
      "Gain 4:"  TOPIC_BASE "cmd:GAIN 4|"
      "Gain 16:" TOPIC_BASE "cmd:GAIN 16|"
      "Gain 64:" TOPIC_BASE "cmd:GAIN 64", 0, true);
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; handleCmd(c); }
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));

  static uint32_t lastRead = 0, lastPub = 0;
  static const char* lastColor = "";
  if (g_apdsOk && millis() - lastRead >= 200) {
    lastRead = millis();
    uint8_t st, d[8];
    if (!apdsRead(0x93, &st, 1)) {
      g_apdsOk = false; i2cScan();
      Serial.println(F("[APDS] пропал с шины"));
    } else {
      if ((st & 0x01) && apdsRead(0x94, d, 8)) {          // AVALID: C, R, G, B по 16 бит
        c_ = d[0] | d[1] << 8; r_ = d[2] | d[3] << 8;
        g_ = d[4] | d[5] << 8; b_ = d[6] | d[7] << 8;
        g_color = classify(r_, g_, b_, c_);
      }
      apdsRead(0x9C, &prox_, 1);
      if (g_raw) Serial.println(infoLine());
    }
  } else if (!g_apdsOk && millis() - lastRead >= 3000) {  // датчика нет — пробуем снова (можно подключить на ходу)
    lastRead = millis();
    if ((g_apdsOk = apdsInit())) Serial.printf("[APDS] появился, ID 0x%02X\n", g_apdsId);
    else i2cScan();
  }

  // цвет сменился — сразу в хаб, иначе раз в секунду
  bool changed = strcmp(g_color, lastColor) != 0;
  if (changed || millis() - lastPub >= 1000) {
    lastPub = millis();
    lastColor = g_color;
    if (changed) Serial.printf("[COLOR] %s\n", infoLine().c_str());
    mqtt.publish(TOPIC_BASE "state", strcmp(g_color, "DARK") ? "ON" : "OFF");
    mqtt.publish(TOPIC_BASE "info", infoLine().c_str());
  }

  static uint32_t lastRssi = 0;
  if (millis() - lastRssi >= 5000) {
    lastRssi = millis();
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
  }
  delay(5);
}

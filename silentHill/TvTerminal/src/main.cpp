/*
 * ТЕРМИНАЛ + BLE БАЗА — ESP32D
 * ============================================================
 * ПИНЫ:
 *   GPIO14 — выходная дверь (финишная, маяк)   HIGH=закрыто LOW=открыто
 *   GPIO27 — стол                               импульс при финише лабиринта
 *   GPIO26 — CVBS видео
 *   GPIO21/22 — I2C (PN532)
 *   GPIO32/33 — PS/2 клавиатура
 *
 * RFID КАРТЫ:
 *   UID_A — таблица PATIENT | DOCTOR
 *   UID_B — таблица DOCTOR  | ROOM
 *   UID_C — текст о пожаре 1976 + пиксельный огонь
 *
 * MQTT ТОПИКИ (quest/main/room0/...):
 *   Публикует:
 *     quest/main/room0/state    — состояние системы
 *     quest/main/room0/info     — подробности
 *     quest/main/room0/buttons  — кнопки для веб-интерфейса
 *   Слушает:
 *     quest/main/room0/cmd      — DOOR_OPEN / TABLE_OPEN / EXIT_OPEN / RESET / FDD1 / FDD2
 *                                  FDD1/FDD2 — показать дискету A/B без считывателя (если он завис)
 *     quest/maze/room0/finish    — финиш лабиринта → открыть стол
 *
 * ============================================================
 * НЕБЛОКИРУЮЩИЙ WiFi/MQTT:
 *   setup() не ждёт подключения — NFC, клавиатура, BLE стартуют сразу.
 *   ensureWifi()  — вызывается из loop(), попытка раз в 10 сек, не блокирует.
 *   ensureMqtt()  — вызывается из loop(), попытка раз в 5 сек, не блокирует.
 *   Оба используют millis()-таймеры, никаких delay() внутри.
 *   При потере связи устройство продолжает работать автономно.
 * ============================================================
 */

// ============================================================
// INCLUDES
// ============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <NimBLEDevice.h>

#include <M5ModuleRCA.h>

#include <Wire.h>
#include <Adafruit_PN532.h>
#include <esp_system.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#include <PS2KeyAdvanced.h>
#include <PS2KeyMap.h>

// ============================================================
// НАСТРОЙКИ
// ============================================================

#define EXIT_DOOR_PIN 14
#define TABLE_PIN     27
#define CVBS_PIN      26
#define I2C_SDA       21
#define I2C_SCL       22
#define PS2_DATA      32
#define PS2_CLK       33
#define PN532_IRQ_PIN   4
#define PN532_RESET_PIN 5

const char* WIFI_SSID     = "weasgley";
const char* WIFI_PASSWORD = "weasgley123";
const char* MQTT_HOST     = "quest-hub.local";
const uint16_t MQTT_PORT  = 1883;

const char* T_STATE       = "quest/main/room0/state";
const char* T_INFO        = "quest/main/room0/info";
const char* T_CMD         = "quest/main/room0/cmd";
const char* T_BUTTONS     = "quest/main/room0/buttons";
const char* T_LOCK1_STATE = "quest/door/main/state";
const char* T_MAZE_FINISH = "quest/maze/room0/finish";

static const char* PASS_PHRASE_LOWER = "alessa gillespie 014";

#define BLE_BASE_NAME       "BLE_BASE"
#define BLE_TAG_NAME        "BLE_TAG"
#define OPEN_DISTANCE_RSSI  -70
#define OPEN_HYSTERESIS     8
#define OPEN_CONFIRM_SEC    1
#define TAG_TIMEOUT_MS      2000
#define TABLE_PULSE_MS      100

#define OUTPUT_LEVEL  220
#define CHROMA_LEVEL  200
#define I2C_FREQ      400000

// Интервалы переподключения (мс) — не блокируют loop()
#define WIFI_RETRY_INTERVAL_MS  10000
#define MQTT_RETRY_INTERVAL_MS   5000
#define MQTT_STATUS_INTERVAL_MS  5000

// ============================================================
// BLE — скользящее среднее RSSI
// ============================================================

#define BLE_AVG_N 8
int bleAvgBuf[BLE_AVG_N];
int bleAvgIdx   = 0;
bool bleAvgFull = false;
int bleRssiAvg  = -100;

unsigned long bleLastTagMs      = 0;
bool          bleConfirmActive  = false;
unsigned long bleConfirmStartMs = 0;
const unsigned long BLE_CONFIRM_MS = (unsigned long)OPEN_CONFIRM_SEC * 1000UL;

NimBLEAdvertising* bleAdv  = nullptr;
NimBLEScan*        bleScan = nullptr;

void bleAddSample(int v) {
  bleAvgBuf[bleAvgIdx] = v;
  bleAvgIdx = (bleAvgIdx + 1) % BLE_AVG_N;
  if (bleAvgIdx == 0) bleAvgFull = true;
}
int bleGetAvg() {
  int cnt = bleAvgFull ? BLE_AVG_N : (bleAvgIdx == 0 ? 1 : bleAvgIdx);
  long s = 0;
  for (int i = 0; i < cnt; i++) s += bleAvgBuf[i];
  return (int)(s / cnt);
}
void bleUpdateAdvPayload(int rssi) {
  uint8_t mf[4] = { 0xBB, 0xAA, (uint8_t)(rssi + 128), 0x00 };
  bleAdv->stop();
  NimBLEAdvertisementData d;
  d.setName(BLE_BASE_NAME);
  d.setManufacturerData(std::string((char*)mf, 4));
  bleAdv->setAdvertisementData(d);
  bleAdv->start();
}

// ============================================================
// СОСТОЯНИЕ СИСТЕМЫ
// ============================================================

bool g_doorPasswordOk  = false;
bool g_tableOpen       = false;
bool g_exitDoorOpen    = false;
bool g_mazeFinishDone  = false;
bool g_bleActive       = false;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================

void mqttPublishAll(const char* info);
void setExitDoor(bool open, const char* reason);
void triggerTableOpen();
void onPasswordGranted();

// ============================================================
// MQTT — неблокирующее подключение
// ============================================================

WiFiClient   wifiClient;
PubSubClient mqttClient(wifiClient);

// Флаг: нужно ли опубликовать кнопки и состояние после (пере)подключения
static bool mqttNeedPublishOnConnect = false;

extern bool pn532_ok;     // считыватель дискет (PN532) жив — объявлен ниже, у дисплея
const char* nfcStatus();  // "OK" / "RETRY" / "DEAD"
void showDisk(int id);    // показать дискету 1/2/3 (кнопки FDD1/FDD2 из хаба)

void mqttPublishAll(const char* info) {
  if (!mqttClient.connected()) return;

  mqttClient.publish(T_STATE, g_doorPasswordOk ? "ON" : "OFF", true);
  // rssi — доп. признак "жив и в сети" для хаба
  mqttClient.publish("quest/main/room0/rssi", String(WiFi.RSSI()).c_str());

  char buf[160];
  if (info && info[0]) {
    snprintf(buf, sizeof(buf), "pwd=%s table=%s exit=%s nfc=%s | %s | BLE_RSSI=%d",
             g_doorPasswordOk ? "OPEN" : "LOCKED",
             g_tableOpen      ? "OPEN" : "CLOSED",
             g_exitDoorOpen   ? "OPEN" : "CLOSED",
             nfcStatus(),
             info, bleRssiAvg);
  } else {
    snprintf(buf, sizeof(buf), "pwd=%s table=%s exit=%s nfc=%s | BLE_RSSI=%d",
             g_doorPasswordOk ? "OPEN" : "LOCKED",
             g_tableOpen      ? "OPEN" : "CLOSED",
             g_exitDoorOpen   ? "OPEN" : "CLOSED",
             nfcStatus(),
             bleRssiAvg);
  }
  mqttClient.publish(T_INFO, buf);
}

void mqttPublishButtons() {
  if (!mqttClient.connected()) return;
  char buf[400];
  snprintf(buf, sizeof(buf),
           "DOOR_OPEN:%s:DOOR_OPEN|TABLE_OPEN:%s:TABLE_OPEN|EXIT_OPEN:%s:EXIT_OPEN|"
           "FDD1:%s:FDD1|FDD2:%s:FDD2|RESET:%s:RESET",
           T_CMD, T_CMD, T_CMD, T_CMD, T_CMD, T_CMD);
  mqttClient.publish(T_BUTTONS, buf, true);
}

// ============================================================
// УПРАВЛЕНИЕ ПИНАМИ
// ============================================================

void setExitDoor(bool open, const char* reason) {
  if (open && g_exitDoorOpen) return;
  g_exitDoorOpen = open;
  digitalWrite(EXIT_DOOR_PIN, open ? LOW : HIGH);
  Serial.printf("[EXIT] %s <- %s\n", open ? "OPEN (LOW)" : "CLOSED (HIGH)", reason);
  mqttPublishAll(reason);
}

void triggerTableOpen() {
  if (g_mazeFinishDone) {
    Serial.println("[TABLE] Already opened");
    return;
  }
  g_mazeFinishDone = true;
  g_tableOpen      = true;
  Serial.println("[TABLE] Opening sequence...");
  // Импульсы управления столом — короткие delay() здесь допустимы,
  // это физический привод которому нужно время. NFC/клавиатура
  // пропустят ~4 секунды — это приемлемо для одноразового события.
  digitalWrite(TABLE_PIN, HIGH); delay(TABLE_PULSE_MS);
  digitalWrite(TABLE_PIN, LOW);  delay(TABLE_PULSE_MS);
  digitalWrite(TABLE_PIN, HIGH); delay(TABLE_PULSE_MS);
  digitalWrite(TABLE_PIN, LOW);
  Serial.println("[TABLE] Done");
  mqttPublishAll("table opened");
}

void bleStart() {
  if (g_bleActive) return;
  g_bleActive = true;
  bleAdv->start();
  bleScan->start(0);
  Serial.println("[BLE] Started after password!");
}

void onPasswordGranted() {
  g_doorPasswordOk = true;
  Serial.println("[PASSWORD] Granted");
  if (mqttClient.connected()) {
    mqttClient.publish(T_LOCK1_STATE, "OPEN", false);
    Serial.println("[LOCK1] quest/door/main/state = OPEN");
    mqttClient.publish("quest/player/room1/cmd", "PLAY:sound1.mp3");
    Serial.println("[SOUND] PLAY:sound1.mp3");
    mqttClient.publish("quest/light/room1/cmd",  "ON",         false);
    mqttClient.publish("quest/light/room1/mode", "SOFT_WHITE", false);
    Serial.println("[LIGHT] room1 -> ON / SOFT_WHITE");
  }
  mqttPublishAll("password granted");
  bleStart();
}

void doReset() {
  g_doorPasswordOk  = false;
  g_tableOpen       = false;
  g_exitDoorOpen    = false;
  g_mazeFinishDone  = false;
  g_bleActive       = false;
  bleConfirmActive  = false;
  bleScan->stop();
  bleAdv->stop();
  setExitDoor(false, "reset");
  Serial.println("[RESET] Done");
  mqttPublishAll("reset");
}

// ============================================================
// MQTT CALLBACK
// ============================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char buf[64] = {};
  unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
  memcpy(buf, payload, n);
  Serial.printf("[MQTT] %s -> '%s'\n", topic, buf);

  if (strcmp(topic, T_MAZE_FINISH) == 0) {
    if (strcasecmp(buf, "FINISHED") == 0) triggerTableOpen();
    return;
  }
  if (strcmp(topic, T_CMD) != 0) return;

  if      (strcasecmp(buf, "DOOR_OPEN")  == 0) onPasswordGranted();
  else if (strcasecmp(buf, "TABLE_OPEN") == 0) { g_mazeFinishDone = false; triggerTableOpen(); }
  else if (strcasecmp(buf, "EXIT_OPEN")  == 0) setExitDoor(true, "mqtt_manual");
  else if (strcasecmp(buf, "RESET")      == 0) doReset();
  else if (strcasecmp(buf, "FDD1")       == 0) showDisk(1);
  else if (strcasecmp(buf, "FDD2")       == 0) showDisk(2);
}

// ============================================================
// ensureWifi() — неблокирующий WiFi watchdog
// Вызывается из loop(). Попытка раз в WIFI_RETRY_INTERVAL_MS.
// Никаких while/delay — просто проверяет статус и стартует если нужно.
// ============================================================

void ensureWifi() {
  static unsigned long lastTry = 0;
  static bool connecting = false;

  if (WiFi.status() == WL_CONNECTED) {
    connecting = false;
    return;
  }

  unsigned long now = millis();

  // Если уже запустили попытку — ждём результата без блокировки
  if (connecting) {
    if (WiFi.status() == WL_CONNECTED) {
      connecting = false;
      Serial.printf("[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
      MDNS.end();
      MDNS.begin("sh-tv");
    }
    // Таймаут попытки — если через 15 сек не подключились, попробуем снова
    else if (now - lastTry > 15000) {
      connecting = false;
      Serial.println("[WiFi] Attempt timeout, will retry");
    }
    return;
  }

  // Новая попытка — не чаще чем раз в WIFI_RETRY_INTERVAL_MS
  if (now - lastTry < WIFI_RETRY_INTERVAL_MS) return;
  lastTry = now;
  connecting = true;

  Serial.println("[WiFi] Connecting...");
  WiFi.disconnect(true);
  delay(100);   // минимальный сброс стека — не блокирует значимо
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);      // две точки weasgley — берём сильнейшую
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// ============================================================
// ensureMqtt() — неблокирующий MQTT watchdog
// Вызывается из loop(). Одна попытка connect() раз в MQTT_RETRY_INTERVAL_MS.
// connect() у PubSubClient сам по себе неблокирующий (TCP connect с таймаутом).
// ============================================================

void ensureMqtt() {
  if (!mqttClient.connected()) {
    static unsigned long lastTry = 0;
    unsigned long now = millis();
    if (now - lastTry < MQTT_RETRY_INTERVAL_MS) return;
    lastTry = now;

    if (WiFi.status() != WL_CONNECTED) return;  // WiFi ещё не готов

    Serial.print("[MQTT] Connecting...");
    String cid = "room0-terminal-";
    cid += String((uint32_t)ESP.getEfuseMac(), HEX);

    if (mqttClient.connect(cid.c_str())) {
      Serial.println(" OK");
      mqttClient.subscribe(T_CMD);
      mqttClient.subscribe(T_MAZE_FINISH);
      // Публикуем кнопки и состояние сразу после подключения
      mqttPublishButtons();
      mqttPublishAll("reconnected");
    } else {
      Serial.printf(" FAILED rc=%d\n", mqttClient.state());
    }
  }
}

// ============================================================
// BLE SCAN CALLBACK
// ============================================================

class BleScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev->haveName()) return;
    if (dev->getName() != BLE_TAG_NAME) return;
    int rssi = dev->getRSSI();
    if (dev->haveManufacturerData()) {
      auto mdata = dev->getManufacturerData();
      const uint8_t* raw = (const uint8_t*)mdata.data();
      size_t len = mdata.size();
      if (len >= 3 && raw[0] == 0xBB && raw[1] == 0xAA)
        rssi = (rssi + (int)(raw[2]) - 128) / 2;
    }
    bleAddSample(rssi);
    bleRssiAvg    = bleGetAvg();
    bleLastTagMs  = millis();
    Serial.printf("[BLE] RSSI=%d avg=%d %s\n", rssi, bleRssiAvg,
                  bleRssiAvg >= OPEN_DISTANCE_RSSI ? "NEAR" : "far");
    bleUpdateAdvPayload(bleRssiAvg);
  }
};

// ============================================================
// BLE ЛОГИКА ДВЕРИ
// ============================================================

void updateBleDoor() {
  if (!g_bleActive) return;
  unsigned long now = millis();
  bool tagVisible = bleLastTagMs > 0 && (now - bleLastTagMs) < TAG_TIMEOUT_MS;
  bool tagNear    = bleConfirmActive
                    ? tagVisible && (bleRssiAvg >= OPEN_DISTANCE_RSSI - OPEN_HYSTERESIS)
                    : tagVisible && (bleRssiAvg >= OPEN_DISTANCE_RSSI);

  if (tagNear) {
    if (!g_exitDoorOpen) {
      if (!bleConfirmActive) {
        bleConfirmActive    = true;
        bleConfirmStartMs   = now;
        Serial.printf("[BLE] Near RSSI=%d — timer %ds\n", bleRssiAvg, OPEN_CONFIRM_SEC);
      } else {
        unsigned long elapsed = now - bleConfirmStartMs;
        static unsigned long lastPrint = 0;
        if (now - lastPrint > 500) {
          Serial.printf("[BLE] Opening in %.1fs RSSI=%d\n",
                        (float)(BLE_CONFIRM_MS - min(elapsed, BLE_CONFIRM_MS)) / 1000.0f,
                        bleRssiAvg);
          lastPrint = now;
        }
        if (elapsed >= BLE_CONFIRM_MS) {
          bleConfirmActive = false;
          setExitDoor(true, "ble_proximity");
        }
      }
    }
  } else {
    if (bleConfirmActive) {
      Serial.printf("[BLE] Lost RSSI=%d — timer reset\n", bleRssiAvg);
      bleConfirmActive = false;
    }
  }
}

// ============================================================
// ДИСПЛЕЙ
// ============================================================

M5ModuleRCA lcd;
Adafruit_PN532 nfc(PN532_IRQ_PIN, PN532_RESET_PIN);
bool pn532_ok = false;

static int cols, rows, charW, charH;
static uint32_t TERM_GREEN;

static inline int imax_int(int a, int b) { return (a > b) ? a : b; }
static inline int imin_int(int a, int b) { return (a < b) ? a : b; }

const int TOP_MARGIN_ROWS    = 3;
const int BOTTOM_MARGIN_ROWS = 2;
int row_bottom_name = 0;
int row_bottom_cur  = 0;
static int LEFT_MARGIN_COLS  = 2;
static int RIGHT_MARGIN_COLS = 2;

inline int usable_cols() { return imax_int(1, cols - LEFT_MARGIN_COLS - RIGHT_MARGIN_COLS); }
inline int PX(int col)   { return (LEFT_MARGIN_COLS + col) * charW; }
inline int PY(int row)   { return row * charH; }

static int rows_top  = 0;
static int lineY_top = 0;

void clearTopArea() {
  lcd.fillRect(0, PY(TOP_MARGIN_ROWS), lcd.width(), rows_top * charH, TFT_BLACK);
  lineY_top = 0;
}

void termPrintTop(const String& s) {
  if (lineY_top >= rows_top) clearTopArea();
  lcd.setTextColor(TERM_GREEN, TFT_BLACK);
  lcd.setCursor(PX(0), PY(TOP_MARGIN_ROWS + lineY_top));
  String t = s;
  if ((int)t.length() > imax_int(1, usable_cols() - 1)) t.remove(imax_int(1, usable_cols() - 1));
  lcd.print(t);
  lineY_top++;
}

void showFullscreenMessage(const String& msg) {
  int contentY = PY(TOP_MARGIN_ROWS);
  int contentH = PY(row_bottom_name) - contentY;
  lcd.fillRect(0, contentY, lcd.width(), contentH, TFT_BLACK);
  lcd.setTextColor(TERM_GREEN, TFT_BLACK);
  lcd.setTextSize(2);
  int w = lcd.textWidth(msg);
  int h = lcd.fontHeight();
  int x = imax_int(0, (lcd.width() - w) / 2);
  int y = contentY + imax_int(0, (contentH - h) / 2);
  lcd.setCursor(x, y);
  lcd.print(msg);
  lcd.setTextSize(1);
}

// ============================================================
// ТЕЛЕТАЙП
// ============================================================

static String tableLines[50];
static int    tableLineCount = 0;
static int    tw_line = 0, tw_char = 0;
static unsigned long tw_prev      = 0;
static unsigned long tw_char_delay = 20;
static bool   tableTyping         = false;

void twPush(const char* s) {
  if (tableLineCount < 50) tableLines[tableLineCount++] = String(s);
}

void twStart() {
  tw_line       = 0;
  tw_char       = 0;
  tw_prev       = millis();
  tw_char_delay = tableLineCount > 0
                  ? (unsigned long)imax_int(1, 40 / imax_int(1, (int)tableLines[0].length()))
                  : 2;
  tableTyping   = true;
}

#define TW_INDENT 3

void updateTypewriter() {
  if (!tableTyping) return;
  if (millis() - tw_prev < tw_char_delay) return;
  tw_prev = millis();
  lcd.setTextColor(TERM_GREEN, TFT_BLACK);
  if (tw_char < (int)tableLines[tw_line].length()) {
    lcd.setCursor(PX(TW_INDENT + tw_char), PY(TOP_MARGIN_ROWS + tw_line));
    lcd.print(tableLines[tw_line][tw_char]);
    tw_char++;
    return;
  }
  if (++tw_line >= tableLineCount) {
    tableTyping = false;
    return;
  }
  tw_char       = 0;
  tw_char_delay = (unsigned long)imax_int(1, 40 / imax_int(1, (int)tableLines[tw_line].length()));
}

// ============================================================
// КАРТЫ
// ============================================================

static const uint8_t UID_A[] = { 0x04, 0xB8, 0xCB, 0x6D, 0xBC, 0x2A, 0x81 };
static const uint8_t UID_B[] = { 0x04, 0xB7, 0xCB, 0x6D, 0xBC, 0x2A, 0x81 };
static const uint8_t UID_C[] = { 0x04, 0xB6, 0xCB, 0x6D, 0xBC, 0x2A, 0x81 };

void showCardA() {
  clearTopArea(); tableLineCount = 0;
  twPush("+----------------+------------------+");
  twPush("|PATIENT         |DOCTOR            |");
  twPush("+================+==================+");
  twPush("|John Smith      |Dr. Alice Baker   |");
  twPush("|Emma Johnson    |Dr. Charles Dawson|");
  twPush("|Michael Brown   |Dr. Emily Foster  |");
  twPush("|Olivia Davis    |Dr. Gregory Hayes |");
  twPush("|Daniel Wilson   |Dr. Julia Kennedy |");
  twPush("|Sophia Miller   |Dr. Lucas Morgan  |");
  twPush("|Ethan Taylor    |Dr. Nora Owens    |");
  twPush("|Ava Anderson    |Dr. Patrick Quinn |");
  twPush("|Benjamin Thomas |Dr. Samuel Rogers |");
  twPush("|Charlotte Moore |Dr. Theresa Scott |");
  twPush("|Lucas Martin    |Dr. Victor Turner |");
  twPush("|Alessa Gillespie|Dr. Wendy Cooper  |");
  twPush("|Jack Lee        |Dr. Xavier Price  |");
  twPush("|Harper White    |Dr. Yvonne Brooks |");
  twPush("|Henry Harris    |Dr. Zachary Perry |");
  twPush("+----------------+------------------+");
  twStart();
}

void showCardB() {
  clearTopArea(); tableLineCount = 0;
  twPush("+------------------+------+");
  twPush("|DOCTOR            | ROOM |");
  twPush("+==================+======+");
  twPush("|Dr. Alice Baker   |  011 |");
  twPush("|Dr. Charles Dawson|  012 |");
  twPush("|Dr. Emily Foster  |  013 |");
  twPush("|Dr. Wendy Cooper  |  014 |");
  twPush("|Dr. Julia Kennedy |  211 |");
  twPush("|Dr. Lucas Morgan  |  212 |");
  twPush("|Dr. Nora Owens    |  213 |");
  twPush("|Dr. Patrick Quinn |  214 |");
  twPush("|Dr. Samuel Rogers |  311 |");
  twPush("|Dr. Theresa Scott |  312 |");
  twPush("|Dr. Victor Turner |  313 |");
  twPush("|Dr. Cendy Looper  |  314 |");
  twPush("|Dr. Xavier Price  | ICU1 |");
  twPush("|Dr. Yvonne Brooks | ICU2 |");
  twPush("|Dr. Zachary Perry |  ER  |");
  twPush("+------------------+------+");
  twStart();
}

void showCardC() {
  clearTopArea(); tableLineCount = 0;
  twPush("   ) ) )   ( ( (   ) ) )  ");
  twPush("  (  *^*  ) *** (  *^*  ) ");
  twPush(" ) '\\|/`( * \\|/ * )'\\|/`( ");
  twPush("  ( _|_ )  (_|_)  ( _|_ ) ");
  twPush("~~~~~~~~~~~~~~~~~~~~~~~~~~~");
  twPush("");
  twPush("  INCIDENT REPORT #1***-08");
  twPush("");
  twPush("  Aug 26. Silent Hill church");
  twPush("  engulfed in unexplained fire.");
  twPush("  One child found unharmed");
  twPush("  among the ruins. No remains");
  twPush("  of others were recovered.");
  twPush("  Investigation closed: cause");
  twPush("  unknown. File sealed.");
  twPush("");
  twPush("  4 digits in the books.");
  twPush("  The patient, doctor and fire");
  twPush("  are connected.");
  twPush("  The maze is controlled by");
  twPush("  someone who cannot see it.");
  twStart();
}

// ============================================================
// NFC
// ============================================================

bool uidEquals(const uint8_t* a, uint8_t al, const uint8_t* b, uint8_t bl) {
  if (al != bl) return false;
  for (uint8_t i = 0; i < al; i++) if (a[i] != b[i]) return false;
  return true;
}

bool card_prev  = false;
int  miss_count = 0;
const int MISS_THRESHOLD = 6;
static int lastCardId = 0;

// Показать дискету по номеру — как будто её вставили в считыватель.
// Для кнопок FDD1/FDD2 в хабе на случай, если считыватель завис.
void showDisk(int id) {
  Serial.printf("[FDD] show disk %d (from hub)\n", id);
  lastCardId = id;
  if      (id == 1) showCardA();
  else if (id == 2) showCardB();
  else if (id == 3) showCardC();
  mqttPublishAll(id == 1 ? "FDD1 shown" : id == 2 ? "FDD2 shown" : "FDD3 shown");
}

// ============================================================
// СЧИТЫВАТЕЛЬ: проверка и восстановление во время игры
// ============================================================
// Раз в NFC_CHECK_MS (когда дискеты в считывателе нет) спрашиваем версию PN532.
// NFC_FAILS_TO_RESET неудач подряд → считыватель «отвалился»: освобождаем шину I2C,
// дёргаем его аппаратный сброс (GPIO5), запускаем заново. Не ожил — ещё попытки
// каждые NFC_RETRY_MS, всего NFC_MAX_RETRIES; дальше бесполезно — ждём обесточивания.
// Состояние в хабе: nfc=OK / nfc=RETRY / nfc=DEAD (нужно обесточить ТВ).
#define NFC_CHECK_MS        3000
#define NFC_RETRY_MS        5000
#define NFC_FAILS_TO_RESET  2
#define NFC_MAX_RETRIES     3

static unsigned long nfcLastCheck = 0;
static int           nfcFails     = 0;
static int           nfcRetries   = 0;      // попытки перезапуска подряд
bool                 nfcDead      = false;  // попытки кончились

const char* nfcStatus() { return pn532_ok ? "OK" : (nfcDead ? "DEAD" : "RETRY"); }

// Если PN532 завис посреди передачи и держит SDA в нуле — 9 тактов SCL его отпускают.
static void i2cBusRecover() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(I2C_SDA) == LOW; i++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
  }
  // STOP: SDA LOW→HIGH при SCL HIGH
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, INPUT_PULLUP);
}

// Запуск считывателя (при старте и при восстановлении). true — ответил.
bool nfcStart(bool recoverBus) {
  if (recoverBus) i2cBusRecover();
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  nfc.begin();                         // внутри — аппаратный сброс через PN532_RESET_PIN
  if (!nfc.getFirmwareVersion()) return false;
  nfc.SAMConfig();
  return true;
}

void nfcWatchdog() {
  unsigned long now = millis();
  if (pn532_ok) {
    if (card_prev) return;                           // дискета в считывателе — не мешаем
    if (now - nfcLastCheck < NFC_CHECK_MS) return;
    nfcLastCheck = now;
    if (nfc.getFirmwareVersion()) { nfcFails = 0; return; }
    if (++nfcFails < NFC_FAILS_TO_RESET) return;
    Serial.println("[NFC] считыватель не отвечает — перезапуск");
    pn532_ok   = false;
    nfcRetries = 0;
    mqttPublishAll("NFC lost - restarting reader");
  } else {
    if (nfcDead) return;                              // попытки кончились — ждём обесточивания
    if (now - nfcLastCheck < NFC_RETRY_MS) return;
    nfcLastCheck = now;
  }
  nfcFails = 0;
  nfcRetries++;
  if (nfcStart(true)) {
    pn532_ok   = true;
    nfcRetries = 0;
    Serial.println("[NFC] считыватель снова работает");
    mqttPublishAll("NFC restored");
  } else if (nfcRetries >= NFC_MAX_RETRIES) {
    nfcDead = true;
    Serial.println("[NFC] считыватель не ожил за 3 попытки — нужно обесточить ТВ");
    mqttPublishAll("NFC DEAD - power cycle TV, use FDD1/FDD2");
  } else {
    Serial.printf("[NFC] считыватель не ожил (попытка %d из %d), повтор через 5 с\n", nfcRetries, NFC_MAX_RETRIES);
  }
}

void handleNfc() {
  uint8_t uid[10] = { 0 };
  uint8_t uidLen  = 0;
  bool ok = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLen, 50);
  if (ok && uidLen > 0) {
    if (!card_prev) {
      Serial.print("[NFC] UID: { ");
      for (uint8_t i = 0; i < uidLen; i++)
        Serial.printf("0x%02X%s", uid[i], i < uidLen - 1 ? ", " : " ");
      Serial.printf("} len=%d\n", uidLen);
      if      (uidEquals(uid, uidLen, UID_A, sizeof(UID_A))) { lastCardId = 1; showCardA(); }
      else if (uidEquals(uid, uidLen, UID_B, sizeof(UID_B))) { lastCardId = 2; showCardB(); }
      else if (uidEquals(uid, uidLen, UID_C, sizeof(UID_C))) { lastCardId = 3; showCardC(); }
      else Serial.println("[NFC] Unknown card");
    }
    miss_count = 0;
    card_prev  = true;
  } else {
    if (card_prev && ++miss_count >= MISS_THRESHOLD) {
      clearTopArea();
      tableTyping = false;
      card_prev   = false;
      miss_count  = 0;
      lastCardId  = 0;   // FIX: сброс при уходе карты — иначе Enter повторял таблицу
    }
  }
}

// ============================================================
// PS/2 КЛАВИАТУРА
// ============================================================

PS2KeyAdvanced keyboard;
PS2KeyMap       keymap;

static inline bool isLockMake(uint16_t raw) {
  uint8_t code = raw & 0xFF;
  return (code == 0x77 || code == 0x58 || code == 0x7E);
}
static void ps2_recover() {
  delay(2);
  keyboard.begin(PS2_DATA, PS2_CLK);
  keyboard.setNoBreak(1);
  keyboard.setNoRepeat(1);
  keymap.selectMap((char*)"US");
}

const unsigned long CURSOR_BLINK_MS = 1000;
unsigned long tCursor  = 0;
bool cursor_on         = false;
static String inputLine;
static const int MAX_INPUT_LEN  = 20;
static const int COL_AFTER_ARROW = 4;

String toLowerAscii(const String& s) {
  String t = s;
  for (int i = 0; i < (int)t.length(); i++) {
    char c = t[i];
    if (c >= 'A' && c <= 'Z') t.setCharAt(i, c + 32);
  }
  return t;
}

void drawBottomPanel(bool force_clear = true) {
  if (force_clear) lcd.fillRect(0, PY(row_bottom_name), lcd.width(), 2 * charH, TFT_BLACK);
  lcd.setTextColor(TERM_GREEN, TFT_BLACK);
  lcd.setCursor(PX(0), PY(row_bottom_name));
  lcd.print(" Patient full name and room");
  lcd.setCursor(PX(0), PY(row_bottom_cur));
  lcd.print(" -> ");
  lcd.setCursor(PX(COL_AFTER_ARROW), PY(row_bottom_cur));
  String t = inputLine.substring(0, imin_int(inputLine.length(), MAX_INPUT_LEN));
  int maxCols = usable_cols() - COL_AFTER_ARROW;
  if ((int)t.length() > maxCols) t.remove(maxCols);
  lcd.print(t);
}

void drawCursorBottom(bool on) {
  int cur_col = COL_AFTER_ARROW + imin_int((int)inputLine.length(), MAX_INPUT_LEN);
  lcd.fillRect(PX(cur_col), PY(row_bottom_cur), charW, charH, TFT_BLACK);
  if (on) {
    lcd.setTextColor(TERM_GREEN, TFT_BLACK);
    lcd.setCursor(PX(cur_col), PY(row_bottom_cur));
    lcd.print('_');
  }
}

void clearInputLine() {
  inputLine.remove(0);
  drawBottomPanel(true);
  drawCursorBottom(cursor_on);
}

void handleKeyboardInput() {
  while (keyboard.available()) {
    uint16_t raw = keyboard.read();
    if ((raw & 0xFF) == 0xFA) { ps2_recover(); continue; }
    if (isLockMake(raw)) continue;
    uint16_t u = keymap.remapKey(raw);

    if (u == '\n' || u == '\r') {
      String lower = toLowerAscii(inputLine);
      lower.trim();
      if (lower == PASS_PHRASE_LOWER) {
        Serial.println("[PASSWORD] GRANTED");
        showFullscreenMessage("ACCESS GRANTED");
        onPasswordGranted();
      } else {
        Serial.println("[PASSWORD] DENIED");
        showFullscreenMessage("ACCESS DENIED");
        mqttPublishAll("wrong password");
      }
      clearInputLine();
      delay(1500);  // пауза для показа сообщения — приемлемо
      lcd.fillRect(0, PY(TOP_MARGIN_ROWS), lcd.width(),
                   PY(row_bottom_name) - PY(TOP_MARGIN_ROWS), TFT_BLACK);
      if      (lastCardId == 1) showCardA();
      else if (lastCardId == 2) showCardB();
      else if (lastCardId == 3) showCardC();
      drawBottomPanel(true);
      drawCursorBottom(cursor_on);
      return;
    }
    if (u == 8 || u == 127) {
      if (!inputLine.isEmpty()) inputLine.remove(inputLine.length() - 1);
      drawBottomPanel(true);
      drawCursorBottom(cursor_on);
      continue;
    }
    if (u >= 32 && u <= 126 && (int)inputLine.length() < MAX_INPUT_LEN) {
      inputLine += (char)u;
      lcd.setTextColor(TERM_GREEN, TFT_BLACK);
      lcd.setCursor(PX(COL_AFTER_ARROW), PY(row_bottom_cur));
      String t = inputLine;
      if ((int)t.length() > usable_cols() - COL_AFTER_ARROW)
        t.remove(usable_cols() - COL_AFTER_ARROW);
      lcd.print(t);
      drawCursorBottom(cursor_on);
    }
  }
}

// ============================================================
// SETUP
// ============================================================

static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqttClient.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println("[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void setup() {
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  Serial.println("\n=== TERMINAL + BLE BASE (ESP32D) ===");

  pinMode(EXIT_DOOR_PIN, OUTPUT);
  digitalWrite(EXIT_DOOR_PIN, HIGH);
  pinMode(TABLE_PIN, OUTPUT);
  digitalWrite(TABLE_PIN, LOW);
  Serial.printf("[PINS] EXIT_DOOR=%d TABLE=%d\n", EXIT_DOOR_PIN, TABLE_PIN);

  for (int i = 0; i < BLE_AVG_N; i++) bleAvgBuf[i] = -100;

  // Экран — инициализируется всегда, не зависит от сети
  lcd.setup(256, 240, 256, 240,
            M5ModuleRCA::signal_type_t::PAL,
            M5ModuleRCA::use_psram_t::psram_no_use,
            CVBS_PIN, OUTPUT_LEVEL);
  lcd.init();
  lcd.setRotation(1);
  lcd.setColorDepth(8);
  lcd.fillScreen(TFT_BLACK);
  lcd.setFont(&fonts::Font0);
  lcd.setTextWrap(false);
  charH = imax_int(1, (int)lcd.fontHeight());
  charW = imax_int(1, (int)lcd.textWidth("W"));
  cols  = imax_int(1, (int)(lcd.width()  / charW));
  rows  = imax_int(1, (int)(lcd.height() / charH));
  TERM_GREEN      = lcd.color888(80, 255, 80);
  row_bottom_name = rows - BOTTOM_MARGIN_ROWS - 2;
  row_bottom_cur  = rows - BOTTOM_MARGIN_ROWS - 1;
  rows_top        = row_bottom_name - TOP_MARGIN_ROWS;

  lcd.setTextColor(TERM_GREEN, TFT_BLACK);
  lcd.setCursor(PX(5), PY(0));
  lcd.print("***** Alchemilla Hospital ***");
  lcd.setCursor(PX(4), PY(1));
  lcd.print("Alchemilla Medical Center, 1986");
  lcd.setCursor(PX(3), PY(2));
  lcd.print("---------------------------------");

  drawBottomPanel(true);
  cursor_on = true;
  tCursor   = millis();
  drawCursorBottom(cursor_on);

  // NFC — инициализируется всегда
  // При старте шину I2C тоже освобождаем: после RESET кнопкой считыватель мог остаться зависшим.
  if (nfcStart(true)) {
    pn532_ok = true;
    Serial.println("[NFC] PN532 OK");
  } else {
    Serial.println("[NFC] PN532 NOT FOUND — ещё 3 попытки по 5 с");
  }
  nfcLastCheck = millis();

  // PS/2 — инициализируется всегда
  pinMode(PS2_CLK,  INPUT_PULLUP);
  pinMode(PS2_DATA, INPUT_PULLUP);
  keyboard.begin(PS2_DATA, PS2_CLK);
  keyboard.setNoBreak(1);
  keyboard.setNoRepeat(1);
  keymap.selectMap((char*)"US");
  Serial.println("[PS2] Ready");

  // WiFi — запускаем без ожидания, ensureWifi() в loop() довёдет до конца
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);  // сами управляем реконнектом через ensureWifi()
  WiFi.persistent(false);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);      // две точки weasgley — берём сильнейшую
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("[WiFi] Connecting (non-blocking)...");

  // MQTT — только инициализация клиента, подключение в ensureMqtt() в loop()
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);

  // OTA — инициализируется сразу, но работает только когда WiFi есть
  ArduinoOTA.setHostname("sh-tv");
  ArduinoOTA.setPassword("silent");
  ArduinoOTA.onStart([]()   { Serial.println("[OTA] Start"); });
  ArduinoOTA.onEnd([]()     { Serial.println("[OTA] Done!"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("[OTA] %u%%\r", p / (t / 100));
  });
  ArduinoOTA.begin();

  // BLE — инициализируется всегда
  NimBLEDevice::init(BLE_BASE_NAME);
  NimBLEDevice::setPower(9);
  bleAdv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setName(BLE_BASE_NAME);
  bleAdv->setAdvertisementData(advData);
  bleAdv->setMinInterval(200);
  bleAdv->setMaxInterval(300);
  bleScan = NimBLEDevice::getScan();
  bleScan->setScanCallbacks(new BleScanCB(), true);
  bleScan->setActiveScan(false);
  bleScan->setInterval(200);
  bleScan->setWindow(100);

  Serial.println("[BLE] Initialized — starts after password");
  Serial.printf("[BLE] RSSI_THRESHOLD=%d  CONFIRM=%ds\n", OPEN_DISTANCE_RSSI, OPEN_CONFIRM_SEC);
  Serial.println("\n=== Ready (WiFi/MQTT connecting in background) ===\n");
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  // Сеть — всегда первыми, неблокирующие
  ensureWifi();
  ensureMqtt();
  ota_confirm_or_rollback();

  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
    mqttClient.loop();
  }

  unsigned long now = millis();

  // Публикация состояния раз в 5 секунд — сервер видит устройство онлайн
  static unsigned long lastStatePub = 0;
  if (now - lastStatePub >= MQTT_STATUS_INTERVAL_MS) {
    lastStatePub = now;
    mqttPublishAll("heartbeat");
  }

  // Публикация кнопок раз в 3 минуты — если сервер перезагрузился,
  // он получит кнопки при следующей публикации без участия оператора
  static unsigned long lastButtonsPub = 0;
  if (now - lastButtonsPub >= 3UL * 60UL * 1000UL) {
    lastButtonsPub = now;
    mqttPublishButtons();
    Serial.println("[MQTT] Buttons re-published (periodic)");
  }

  updateBleDoor();

  // Мигание курсора
  if (now - tCursor >= CURSOR_BLINK_MS) {
    tCursor   = now;
    cursor_on = !cursor_on;
    drawCursorBottom(cursor_on);
  }

  updateTypewriter();
  handleKeyboardInput();

  if (pn532_ok) handleNfc();
  nfcWatchdog();

  delay(3);
}
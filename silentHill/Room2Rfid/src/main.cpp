// ======================= ESP32 RFID Controller v3 =======================
// Hardware: ESP32 WROOM + PN532 RFID (I2C)
// Features:
//  - RFID card reading with whitelist
//  - GPIO event handling (automatic + manual)
//  - MQTT status reporting
//  - Control lights via MQTT
//  - Control sound player via MQTT (PLAY:filename.mp3)
//  - Web interface buttons for manual event triggering
//  - OTA updates
//  - WiFi auto-reconnect
// ===========================================================================

#include <Arduino.h>
#include <WiFi.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;
#include <Wire.h>
#include <Adafruit_PN532.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Preferences.h>

// ======================= CONFIGURATION =======================

const char* WIFI_SSID     = "weasgley";
const char* WIFI_PASSWORD = "weasgley123";

const char* MQTT_BROKER_HOST = "quest-hub.local";
const uint16_t MQTT_BROKER_PORT = 1883;

const char* DEVICE_TYPE = "box";
const char* DEVICE_NAME = "room1";

#define SDA_PIN 21
#define SCL_PIN 22

#define OUTPUT_RELAY_1  13
#define OUTPUT_RELAY_2  14
#define OUTPUT_RELAY_3  15   // защёлка: LOW=держит, HIGH=отпускает (греется)
#define OUTPUT_RELAY_4  26
#define OUTPUT_RELAY_5  25

#define INPUT_TRIGGER_1   16
#define INPUT_TRIGGER_2   17
#define INPUT_SPARE       19

#define INPUT_BUTTON_A    34
#define INPUT_BUTTON_B    35

#define RELAY3_OPEN_DURATION_MS  (180UL * 1000UL)   // 180 секунд = 6 минут

struct CardUID {
  uint8_t uid[7];
  uint8_t length;
  bool    valid;
};

CardUID g_card = { {0}, 0, false };
Preferences prefs;

// Диагностика загрузки карты при старте — публикуется в info
// сразу после первого подключения к MQTT (на старте MQTT ещё не готов)
bool g_boot_load_ok  = false;
char g_boot_load_msg[40] = "";
bool g_boot_diag_sent = false;

// Последняя замеченная карта НЕ из whitelist — кандидат для SAVE_TAG
uint8_t  g_unknown_uid[7] = {0};
uint8_t  g_unknown_len    = 0;
bool     g_unknown_valid  = false;

uint8_t event_stage = 0;  // 0=ready, 1=event1 done, 2=event2 done, 3=all done

#define MQTT_RETRY_ATTEMPTS 5
#define MQTT_RETRY_DELAY_MS 500

#define HEARTBEAT_INTERVAL_MS 3000
unsigned long last_heartbeat = 0;

#define WIFI_RECONNECT_INTERVAL_MS 30000
unsigned long last_wifi_check = 0;

// forward-декларации (в .ino их генерировала Arduino IDE)
void mqtt_log(const char* message);

// ======================= GLOBALS =======================

Adafruit_PN532 nfc(SDA_PIN, SCL_PIN);
WiFiClient espClient;
PubSubClient mqtt(espClient);

char topic_state[96];
char topic_info[96];
char topic_buttons[96];
char topic_cmd[96];

// ======================= RELAY3 ЗАЩЁЛКА =======================

static bool     relay3_open       = false;
static uint32_t relay3_open_ms    = 0;
static uint32_t relay3_last_pub_ms = 0;

void relay3_open_latch() {
  relay3_open        = true;
  relay3_open_ms     = millis();
  relay3_last_pub_ms = millis();
  digitalWrite(OUTPUT_RELAY_3, HIGH);
  Serial.print("[RELAY3] OPEN (HIGH) — auto-close in ");
  Serial.print(RELAY3_OPEN_DURATION_MS / 1000);
  Serial.println("s");
  if (mqtt.connected()) mqtt.publish(topic_info, "RELAY3 open", false);
}

void relay3_close_latch() {
  relay3_open = false;
  digitalWrite(OUTPUT_RELAY_3, LOW);
  Serial.println("[RELAY3] CLOSED (LOW)");
  if (mqtt.connected()) mqtt.publish(topic_info, "RELAY3 closed", false);
}

void relay3_update() {
  if (!relay3_open) return;
  uint32_t now = millis();
  uint32_t elapsed = now - relay3_open_ms;
  if (elapsed >= RELAY3_OPEN_DURATION_MS) {
    relay3_close_latch();
    Serial.println("[RELAY3] Auto-closed after timeout");
    if (mqtt.connected()) mqtt.publish(topic_info, "RELAY3 timeout closed", false);
    return;
  }
  if (now - relay3_last_pub_ms >= 5000) {
    relay3_last_pub_ms = now;
    uint32_t remaining_sec = (RELAY3_OPEN_DURATION_MS - elapsed) / 1000;
    char buf[48];
    snprintf(buf, sizeof(buf), "RELAY3 open, closing in %lus", remaining_sec);
    Serial.println(buf);
    if (mqtt.connected()) mqtt.publish(topic_info, buf, false);
  }
}

// ======================= WIFI FUNCTIONS =======================

void wifi_reconnect() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.println("[WiFi] Connection lost, reconnecting...");
  WiFi.disconnect();
  delay(100);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);  /* сильнейшая точка */
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 20) {
    delay(500);
    Serial.print(".");
    retries++;
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Reconnected! IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WiFi] Reconnect failed, will retry later");
  }
}

// ======================= HELPER: MQTT KEEPALIVE =======================

void mqtt_keepalive() {
  mqtt.loop();
  delay(10);
}

void smart_delay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    mqtt.loop();
    ArduinoOTA.handle();
    relay3_update();
    delay(50);
  }
}

bool pin_confirmed_low(uint8_t pin) {
  for (int i = 0; i < 3; i++) {
    if (digitalRead(pin) != LOW) return false;
    delay(200);
  }
  return true;
}

// ======================= CARD STORAGE (Preferences / NVS) =======================

void uidToHexStr(const uint8_t* uid, uint8_t len, char* out, size_t outsize) {
  out[0] = '\0';
  for (uint8_t i = 0; i < len; i++) {
    char b[4];
    snprintf(b, sizeof(b), (i ? ":%02X" : "%02X"), uid[i]);
    strncat(out, b, outsize - strlen(out) - 1);
  }
}

void saveCardToPrefs(const uint8_t* uid, uint8_t len) {
  // Диагностика: что собираемся записать (без разделителей, чистый hex)
  char dbg[32];
  int p = 0;
  for (uint8_t i = 0; i < len; i++) p += snprintf(dbg+p, sizeof(dbg)-p, "%02X", uid[i]);
  char msg1[80];
  snprintf(msg1, sizeof(msg1), "SAVE: writing len=%u uid=%s", len, dbg);
  mqtt_log(msg1);

  prefs.begin("rfid", false);
  size_t wb = prefs.putBytes("uid", uid, len);
  size_t wl = prefs.putUChar("len", len);
  prefs.end();

  char msg2[80];
  snprintf(msg2, sizeof(msg2), "SAVE: putBytes returned=%u putUChar returned=%u", (unsigned)wb, (unsigned)wl);
  mqtt_log(msg2);
}

bool loadCardFromPrefs() {
  prefs.begin("rfid", true);
  uint8_t len = prefs.getUChar("len", 0);

  char msg1[64];
  snprintf(msg1, sizeof(msg1), "LOAD: read len=%u from prefs", len);
  mqtt_log(msg1);

  if (len == 0 || len > 7) {
    prefs.end();
    mqtt_log("LOAD: no valid len stored, treating as empty");
    return false;
  }
  uint8_t uid[7] = {0};
  size_t got = prefs.getBytes("uid", uid, len);
  prefs.end();

  char dbg[32];
  int p = 0;
  for (uint8_t i = 0; i < len; i++) p += snprintf(dbg+p, sizeof(dbg)-p, "%02X", uid[i]);
  char msg2[80];
  snprintf(msg2, sizeof(msg2), "LOAD: getBytes returned=%u expected=%u uid=%s", (unsigned)got, len, dbg);
  mqtt_log(msg2);

  if (got != len) {
    mqtt_log("LOAD: MISMATCH got != len, rejecting");
    return false;
  }
  memcpy(g_card.uid, uid, len);
  g_card.length = len;
  g_card.valid  = true;
  return true;
}

bool isCardMatch(const uint8_t* uid, uint8_t length) {
  if (!g_card.valid) return false;
  if (g_card.length != length) return false;
  for (uint8_t j = 0; j < length; j++) {
    if (g_card.uid[j] != uid[j]) return false;
  }
  return true;
}

void doSaveTag() {
  if (!g_unknown_valid) {
    mqtt_log("SAVE_TAG: no unknown card scanned yet - place card on reader first");
    return;
  }
  saveCardToPrefs(g_unknown_uid, g_unknown_len);
  memcpy(g_card.uid, g_unknown_uid, g_unknown_len);
  g_card.length = g_unknown_len;
  g_card.valid  = true;

  char hex[32];
  uidToHexStr(g_card.uid, g_card.length, hex, sizeof(hex));
  char msg[64];
  snprintf(msg, sizeof(msg), "SAVE_TAG: card saved -> %s", hex);
  mqtt_log(msg);

  g_unknown_valid = false;
}

// ======================= MQTT FUNCTIONS =======================

bool mqtt_publish_with_retry(const char* topic, const char* payload) {
  if (!mqtt.connected()) {
    Serial.println("[MQTT] Not connected, cannot publish");
    return false;
  }
  for (int attempt = 0; attempt < MQTT_RETRY_ATTEMPTS; attempt++) {
    if (mqtt.publish(topic, payload)) {
      Serial.print("[MQTT] OK "); Serial.print(topic);
      Serial.print(" = "); Serial.println(payload);
      return true;
    }
    Serial.print("[MQTT] Retry "); Serial.print(attempt + 1);
    Serial.print("/"); Serial.println(MQTT_RETRY_ATTEMPTS);
    smart_delay(MQTT_RETRY_DELAY_MS);
  }
  Serial.println("[MQTT] All retries failed!");
  return false;
}

void mqtt_log(const char* message) {
  mqtt_publish_with_retry(topic_info, message);
  Serial.print("[Log] "); Serial.println(message);
}

void mqtt_reconnect() {
  static unsigned long last_attempt = 0;
  if (millis() - last_attempt < 5000) return;
  last_attempt = millis();
  if (!mqtt.connected()) {
    Serial.print("[MQTT] Reconnecting...");
    char client_id[32];
    snprintf(client_id, sizeof(client_id), "rfid_%s", DEVICE_NAME);
    if (mqtt.connect(client_id)) {
      Serial.println(" OK!");
      mqtt.subscribe(topic_cmd);
      mqtt_publish_with_retry(topic_state, "ON");
      mqtt_log("RFID controller online");

      if (!g_boot_diag_sent) {
        g_boot_diag_sent = true;
        char diag[80];
        snprintf(diag, sizeof(diag), "BOOT: card load %s -> %s",
          g_boot_load_ok ? "OK" : "EMPTY", g_boot_load_msg);
        mqtt_log(diag);
      }
      char buttons_config[512];
      snprintf(buttons_config, sizeof(buttons_config),
               "Event 1:quest/%s/%s/cmd:EVENT1|Event 2:quest/%s/%s/cmd:EVENT2|Event 3:quest/%s/%s/cmd:EVENT3|Save Tag:quest/%s/%s/cmd:SAVE_TAG|Latch Open:quest/%s/%s/cmd:LATCH_OPEN|Reset:quest/%s/%s/cmd:RESET",
               DEVICE_TYPE, DEVICE_NAME,
               DEVICE_TYPE, DEVICE_NAME,
               DEVICE_TYPE, DEVICE_NAME,
               DEVICE_TYPE, DEVICE_NAME,
               DEVICE_TYPE, DEVICE_NAME,
               DEVICE_TYPE, DEVICE_NAME);
      mqtt_publish_with_retry(topic_buttons, buttons_config);
    } else {
      Serial.print(" FAILED, rc="); Serial.println(mqtt.state());
    }
  }
}

// ======================= EVENT EXECUTION FUNCTIONS =======================

void handle_event1() {
  if (event_stage != 0) return;

  uint8_t uid[7];
  uint8_t uidLength;
  if (!nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLength, 100)) return;

  Serial.print("[NFC] Card detected, UID (");
  Serial.print(uidLength);
  Serial.print(" bytes): ");
  for (uint8_t i = 0; i < uidLength; i++) {
    Serial.print("0x");
    if (uid[i] < 0x10) Serial.print("0");
    Serial.print(uid[i], HEX);
    if (i < uidLength - 1) Serial.print(", ");
  }
  Serial.println();

  if (!isCardMatch(uid, uidLength)) {
    // Не совпадает (или карта ещё не настроена) — запоминаем как кандидата для SAVE_TAG
    memcpy(g_unknown_uid, uid, uidLength);
    g_unknown_len   = uidLength;
    g_unknown_valid = true;

    char hex[32];
    uidToHexStr(uid, uidLength, hex, sizeof(hex));
    char msg[64];
    snprintf(msg, sizeof(msg), "Unknown card: %s (press Save Tag to use it)", hex);
    mqtt_log(msg);
    return;
  }
  Serial.println("[NFC] Card matches saved tag - OK");
  mqtt_log("book veref");

  uint32_t start_time = millis();
  bool pins_held = true;
  while (millis() - start_time < 200) {
    if (digitalRead(INPUT_BUTTON_A) == LOW || digitalRead(INPUT_BUTTON_B) == LOW) {
      pins_held = false;
      break;
    }
    mqtt_keepalive();
    delay(50);
  }
  if (!pins_held) {
    mqtt_log("Event1: Buttons not held - cancelled");
    return;
  }
  mqtt_log("Event1: Card + Buttons OK - executing");

  event_stage = 1;
  mqtt_log("Event1: STARTING");
  mqtt_log("Event1: Waiting 2 sec...");
  smart_delay(2000);

  mqtt_log("Event1: Pulse 1/2 on RELAY_1");
  digitalWrite(OUTPUT_RELAY_1, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_1, LOW);
  smart_delay(500);

  mqtt_log("Event1: Pulse 2/2 on RELAY_1");
  digitalWrite(OUTPUT_RELAY_1, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_1, LOW);

  mqtt_log("Event1: Sending HORROR to light/room0...");
  bool light_ok = true;
  light_ok &= mqtt_publish_with_retry("quest/light/room0/mode", "HORROR");
  mqtt_keepalive();
  light_ok &= mqtt_publish_with_retry("quest/light/room0/cmd", "ON");
  mqtt_keepalive();
  if (light_ok) mqtt_log("Event1: Light HORROR sent OK");
  else          mqtt_log("Event1: WARNING - Light command failed!");

  mqtt_log("Event1: COMPLETED");
}

void handle_event1_server() {
  if (event_stage != 0) {
    mqtt_log("Event1: BLOCKED - not ready");
    return;
  }
  event_stage = 1;
  mqtt_log("Event1: STARTING (server)");
  mqtt_log("Event1: Waiting 2 sec...");
  smart_delay(1000);

  mqtt_log("Event1: Pulse 1/2 on RELAY_1");
  digitalWrite(OUTPUT_RELAY_1, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_1, LOW);
  smart_delay(500);

  mqtt_log("Event1: Pulse 2/2 on RELAY_1");
  digitalWrite(OUTPUT_RELAY_1, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_1, LOW);

  mqtt_log("Event1: Sending HORROR to light/room0...");
  bool light_ok = true;
  light_ok &= mqtt_publish_with_retry("quest/light/room0/mode", "HORROR");
  mqtt_keepalive();
  light_ok &= mqtt_publish_with_retry("quest/light/room0/cmd", "ON");
  mqtt_keepalive();
  if (light_ok) mqtt_log("Event1: Light HORROR sent OK");
  else          mqtt_log("Event1: WARNING - Light command failed!");

  mqtt_log("Event1: COMPLETED");
}

void handle_event2() {
  if (event_stage != 1) return;
  if (!pin_confirmed_low(INPUT_TRIGGER_1)) return;
  event_stage = 2;
  mqtt_log("Event2: STARTING");

  mqtt_log("Event2: Pulse 1/2 on RELAY_2");
  digitalWrite(OUTPUT_RELAY_2, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_2, LOW);
  smart_delay(500);

  mqtt_log("Event2: Pulse 2/2 on RELAY_2");
  digitalWrite(OUTPUT_RELAY_2, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_2, LOW);

  mqtt_log("Event2: COMPLETED");
}

void handle_event2_server() {
  if (event_stage != 1) {
    mqtt_log("Event2: BLOCKED - stage not 1 (EVENT1 not completed)");
    return;
  }
  event_stage = 2;
  mqtt_log("Event2: STARTING (server)");

  mqtt_log("Event2: Pulse 1/2 on RELAY_2");
  digitalWrite(OUTPUT_RELAY_2, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_2, LOW);
  smart_delay(500);

  mqtt_log("Event2: Pulse 2/2 on RELAY_2");
  digitalWrite(OUTPUT_RELAY_2, HIGH);
  smart_delay(1000);
  digitalWrite(OUTPUT_RELAY_2, LOW);

  mqtt_log("Event2: COMPLETED");
}

void handle_event3() {
  if (event_stage != 2) return;
  if (!pin_confirmed_low(INPUT_TRIGGER_2)) return;
  event_stage = 3;
  mqtt_log("Event3: STARTING");

  mqtt_log("Event3: Sending PLAY:sound2.mp3...");
  mqtt_publish_with_retry("quest/player/room1/cmd", "PLAY:sound2.mp3");
  mqtt_publish_with_retry("quest/player/room0/cmd", "STOP");
  bool sound_ok = mqtt_publish_with_retry("quest/player/room1/cmd", "PLAY:sound2.mp3");
  if (sound_ok) mqtt_log("Event3: Sound command sent OK");
  else          mqtt_log("Event3: WARNING - Sound command failed!");
  mqtt_publish_with_retry("quest/player/room0/cmd", "STOP");

  mqtt_log("Event3: Lights OFF...");
  mqtt_publish_with_retry("quest/light/room0/cmd", "OFF");
  mqtt_keepalive();
  mqtt_publish_with_retry("quest/light/room1/cmd", "OFF");
  mqtt_keepalive();

  mqtt_log("Event3: Sending HORROR to lights...");
  bool success = true;
  success &= mqtt_publish_with_retry("quest/light/room0/mode", "HORROR");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room0/cmd", "ON");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room1/mode", "HORROR");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room1/cmd", "ON");
  mqtt_keepalive();
  if (success) mqtt_log("Event3: HORROR sent OK");
  else         mqtt_log("Event3: WARNING - Some light commands failed!");

  mqtt_log("Event3: RELAY_4 = HIGH");
  digitalWrite(OUTPUT_RELAY_4, HIGH);
  smart_delay(1000);
  mqtt_log("Event3: RELAY_5 = HIGH");
  digitalWrite(OUTPUT_RELAY_5, HIGH);
  smart_delay(13000);

  mqtt_log("Event3: Waiting 4 sec...");
  for (int i = 0; i < 4; i++) smart_delay(1000);

  mqtt_log("Event3: RELAY_5 = LOW");
  digitalWrite(OUTPUT_RELAY_5, LOW);
  smart_delay(4000);
  mqtt_log("Event3: RELAY_4 = LOW");
  digitalWrite(OUTPUT_RELAY_4, LOW);

  relay3_open_latch();
  mqtt_log("Event3: RELAY_3 open (latch release)");
  mqtt_log("Event3: COMPLETED");
}

void handle_event3_server() {
  if (event_stage != 2) {
    mqtt_log("Event3: BLOCKED - stage not 2 (EVENT2 not completed)");
    return;
  }
  event_stage = 3;
  mqtt_log("Event3: STARTING (server)");

  mqtt_log("Event3: Sending PLAY:sound2.mp3...");
  bool sound_ok = mqtt_publish_with_retry("quest/player/room1/cmd", "PLAY:sound2.mp3");
  if (sound_ok) mqtt_log("Event3: Sound command sent OK");
  else          mqtt_log("Event3: WARNING - Sound command failed!");

  mqtt_log("Event3: Lights OFF...");
  mqtt_publish_with_retry("quest/light/room0/cmd", "OFF");
  mqtt_keepalive();
  mqtt_publish_with_retry("quest/light/room1/cmd", "OFF");
  mqtt_keepalive();

  mqtt_log("Event3: RELAY_4 = HIGH");
  digitalWrite(OUTPUT_RELAY_4, HIGH);
  smart_delay(1000);
  mqtt_log("Event3: RELAY_5 = HIGH");
  digitalWrite(OUTPUT_RELAY_5, HIGH);
  smart_delay(13000);

  mqtt_log("Event3: Sending HORROR to lights...");
  bool success = true;
  success &= mqtt_publish_with_retry("quest/light/room0/mode", "HORROR");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room0/cmd", "ON");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room1/mode", "HORROR");
  mqtt_keepalive();
  success &= mqtt_publish_with_retry("quest/light/room1/cmd", "ON");
  mqtt_keepalive();
  if (success) mqtt_log("Event3: HORROR sent OK");
  else         mqtt_log("Event3: WARNING - Some light commands failed!");

  mqtt_log("Event3: Waiting 4 sec...");
  for (int i = 0; i < 4; i++) smart_delay(1000);

  mqtt_log("Event3: RELAY_5 = LOW");
  digitalWrite(OUTPUT_RELAY_5, LOW);
  smart_delay(4000);
  mqtt_log("Event3: RELAY_4 = LOW");
  digitalWrite(OUTPUT_RELAY_4, LOW);

  relay3_open_latch();
  mqtt_log("Event3: RELAY_3 open (latch release)");
  mqtt_log("Event3: COMPLETED");
}

// ======================= MQTT CALLBACK =======================

void mqtt_callback(char* topic, byte* payload, unsigned int length) {
  char msg[300];
  if (length >= sizeof(msg)) length = sizeof(msg) - 1;
  memcpy(msg, payload, length);
  msg[length] = '\0';

  Serial.print("[MQTT] "); Serial.print(topic);
  Serial.print(" -> "); Serial.println(msg);

  if (strcmp(topic, topic_cmd) == 0) {
    if (strcasecmp(msg, "EVENT1") == 0) {
      mqtt_log("Manual trigger: EVENT1");
      handle_event1_server();
    } else if (strcasecmp(msg, "EVENT2") == 0) {
      mqtt_log("Manual trigger: EVENT2");
      handle_event2_server();
    } else if (strcasecmp(msg, "EVENT3") == 0) {
      mqtt_log("Manual trigger: EVENT3");
      handle_event3_server();
    } else if (strcasecmp(msg, "SAVE_TAG") == 0) {
      mqtt_log("Manual: SAVE_TAG");
      doSaveTag();
    } else if (strcasecmp(msg, "LATCH_OPEN") == 0) {
      mqtt_log("Manual: LATCH_OPEN");
      relay3_open_latch();
    } else if (strcasecmp(msg, "RESET") == 0) {
      event_stage = 0;
      relay3_close_latch();
      mqtt_log("All events reset - ready");
    }
  }
}

// ======================= SETUP =======================

void setup() {
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("=== ESP32 RFID Controller v3 ===");

  pinMode(OUTPUT_RELAY_1, OUTPUT);
  pinMode(OUTPUT_RELAY_2, OUTPUT);
  pinMode(OUTPUT_RELAY_3, OUTPUT);
  pinMode(OUTPUT_RELAY_4, OUTPUT);
  pinMode(OUTPUT_RELAY_5, OUTPUT);
  // Реле события 1: выход на максимальную силу (~40 мА вместо ~20 по умолчанию) —
  // на GPIO13 периодически пропадал «+» на входе модуля реле.
  gpio_set_drive_capability((gpio_num_t)OUTPUT_RELAY_1, GPIO_DRIVE_CAP_3);
  digitalWrite(OUTPUT_RELAY_1, LOW);
  digitalWrite(OUTPUT_RELAY_2, LOW);
  digitalWrite(OUTPUT_RELAY_3, LOW);
  digitalWrite(OUTPUT_RELAY_4, LOW);
  digitalWrite(OUTPUT_RELAY_5, LOW);
  Serial.println("[GPIO] Outputs initialized (LOW)");

  pinMode(INPUT_TRIGGER_1, INPUT_PULLUP);
  pinMode(INPUT_TRIGGER_2, INPUT_PULLUP);
  pinMode(INPUT_SPARE, INPUT_PULLUP);
  pinMode(INPUT_BUTTON_A, INPUT);
  pinMode(INPUT_BUTTON_B, INPUT);
  Serial.println("[GPIO] Inputs initialized");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  nfc.begin();
  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.println("[RFID] ERROR: PN532 not found!");
    while (1) delay(1000);
  }
  Serial.print("[RFID] Found PN5");
  Serial.println((versiondata >> 24) & 0xFF, HEX);
  nfc.SAMConfig();
  Serial.println("[RFID] Ready for card reading");

  // Захардкоженной карты больше нет — только то, что сохранено через SAVE_TAG
  // ВАЖНО: MQTT ещё не подключён здесь, диагностика из loadCardFromPrefs()
  // (через mqtt_log) физически не уйдёт. Дублируем результат и публикуем
  // повторно сразу после первого подключения к MQTT.
  g_boot_load_ok = loadCardFromPrefs();
  if (g_boot_load_ok) {
    uidToHexStr(g_card.uid, g_card.length, g_boot_load_msg, sizeof(g_boot_load_msg));
  } else {
    strncpy(g_boot_load_msg, "EMPTY", sizeof(g_boot_load_msg));
  }
  Serial.print("[RFID] Boot load: "); Serial.println(g_boot_load_msg);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);  /* сильнейшая точка */
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WiFi] Connecting...");
  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 60) {
    delay(500);
    Serial.print(".");
    retries++;
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Initial connection failed - will retry in loop");
  } else {
    Serial.print("[WiFi] Connected! IP: ");
    Serial.println(WiFi.localIP());
  }

  char hostname[32];
  snprintf(hostname, sizeof(hostname), "sh-room2");
  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.setPassword("silent");
  ArduinoOTA.onStart([]() {
    String type = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
    Serial.println("[OTA] Start updating " + type);
  });
  ArduinoOTA.onEnd([]()   { Serial.println("\n[OTA] Update complete!"); });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("[OTA] Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA] Error[%u]: ", error);
    if      (error == OTA_AUTH_ERROR)    Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR)   Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR)     Serial.println("End Failed");
  });
  ArduinoOTA.begin();
  Serial.print("[OTA] Ready! Hostname: ");
  Serial.println(hostname);

  snprintf(topic_state,   sizeof(topic_state),   "quest/%s/%s/state",   DEVICE_TYPE, DEVICE_NAME);
  snprintf(topic_info,    sizeof(topic_info),    "quest/%s/%s/info",    DEVICE_TYPE, DEVICE_NAME);
  snprintf(topic_buttons, sizeof(topic_buttons), "quest/%s/%s/buttons", DEVICE_TYPE, DEVICE_NAME);
  snprintf(topic_cmd,     sizeof(topic_cmd),     "quest/%s/%s/cmd",     DEVICE_TYPE, DEVICE_NAME);
  mqtt.setServer(MQTT_BROKER_HOST, MQTT_BROKER_PORT);
  mqtt.setCallback(mqtt_callback);
  mqtt.setBufferSize(512);

  Serial.println("=== Ready! ===");
  Serial.print("  State:   "); Serial.println(topic_state);
  Serial.print("  Info:    "); Serial.println(topic_info);
  Serial.print("  Command: "); Serial.println(topic_cmd);
  Serial.print("  Buttons: "); Serial.println(topic_buttons);
  Serial.print("[RELAY3] Latch timeout = ");
  Serial.print(RELAY3_OPEN_DURATION_MS / 1000);
  Serial.println("s");
}

// ======================= LOOP =======================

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

void loop() {
  yield();
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  relay3_update();

  if (millis() - last_wifi_check > WIFI_RECONNECT_INTERVAL_MS) {
    last_wifi_check = millis();
    if (WiFi.status() != WL_CONNECTED) wifi_reconnect();
  }

  if (!mqtt.connected()) mqtt_reconnect();
  mqtt.loop();

  if (millis() - last_heartbeat > HEARTBEAT_INTERVAL_MS) {
    if (mqtt.connected()) {
      mqtt_publish_with_retry(topic_state, "ON");
      // rssi — доп. признак "жив и в сети" для хаба
      char t_rssi[96];
      snprintf(t_rssi, sizeof(t_rssi), "quest/%s/%s/rssi", DEVICE_TYPE, DEVICE_NAME);
      mqtt.publish(t_rssi, String(WiFi.RSSI()).c_str());
    }
    last_heartbeat = millis();
  }

  handle_event1();
  handle_event2();
  handle_event3();

  delay(100);
}
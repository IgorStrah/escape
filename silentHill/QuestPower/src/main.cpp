// ======================= QUEST POWER CONTROLLER =======================
// ESP8266 + реле
// Управляет включением/выключением квеста
//
// ТОПИКИ:
//   Публикует:
//     quest/power/main/state    — ON / OFF / UNLOCK_READY
//     quest/power/main/info     — статус
//     quest/power/main/buttons  — кнопки для веб-интерфейса
//   Слушает:
//     quest/power/main/cmd      — START / UNLOCK / OFF
//   То же для реле 2: quest/power/chronomant/{state,info,buttons,cmd}
//
// ЛОГИКА:
//   START  — просто включает реле (без защиты)
//   OFF    — игнорируется если UNLOCK не был нажат менее 15 сек назад
//   UNLOCK — активирует окно 15 сек в течение которого OFF сработает
//            через 3 сек после UNLOCK кнопка OFF становится "горячей"
//
// ЗАЩИТА ОТ СЛУЧАЙНОГО OFF:
//   1. Нажать UNLOCK → ждать 3 сек → нажать OFF
//   2. Если OFF не нажат в течение 15 сек — UNLOCK сбрасывается
//   3. OFF без UNLOCK игнорируется, в info пишет "UNLOCK required"
//
// РЕЛЕ:
//   GPIO0 — реле (LOW = включено, HIGH = выключено)
//            или поменяй RELAY_ACTIVE_LOW на false если наоборот
// ======================================================================

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <Ticker.h>
#include <ArduinoOTA.h>

// ======================= НАСТРОЙКИ =======================

static const char* WIFI_SSID = "weasgley";
static const char* WIFI_PASS = "weasgley123";

// ESP8266 не резолвит *.local через DNS — поэтому IP хаба (quest-hub.local).
// Если хаб сменит адрес — поправить здесь (или зарезервировать IP в роутере).
static const char* MQTT_HOST = "192.168.0.136";
static const uint16_t MQTT_PORT = 1883;

#define OTA_HOSTNAME  "sh-power"
#define OTA_PASSWORD  "silent"

// Silent Hill — реле 1.
// Сервер по tabs[0].powerKey = "power/main" ставит плашку вверху вкладки Silent Hill.
static const char* T_SH_STATE   = "quest/power/main/state";
static const char* T_SH_INFO    = "quest/power/main/info";
static const char* T_SH_BUTTONS = "quest/power/main/buttons";
static const char* T_SH_CMD     = "quest/power/main/cmd";

// Chronomant (огонь некроманта) — реле 2, та же логика START / UNLOCK / OFF.
// Сервер по tabs[1].powerKey = "power/chronomant" ставит плашку вверху вкладки Chronomant.
static const char* T_CH_STATE   = "quest/power/chronomant/state";
static const char* T_CH_INFO    = "quest/power/chronomant/info";
static const char* T_CH_BUTTONS = "quest/power/chronomant/buttons";
static const char* T_CH_CMD     = "quest/power/chronomant/cmd";

// Реле управляются через UART (STM8), GPIO не используются

// Защита OFF
#define UNLOCK_WINDOW_MS  15000   // окно после UNLOCK в течение которого OFF работает
#define UNLOCK_WARMUP_MS   3000   // минимальная пауза между UNLOCK и OFF

// Защита от retained / boot
#define BOOT_DEAF_MS      5000
#define SUBSCRIBE_DEAF_MS 3000

// Таймеры
#define WIFI_CHECK_MS     5000
#define MQTT_RETRY_MS     5000
#define HEARTBEAT_MS     10000

// ======================= СОСТОЯНИЕ =======================

WiFiClient   wifi;
PubSubClient mqtt(wifi);

struct QuestState {
  bool     on;             // квест включён
  bool     unlock_active;  // UNLOCK нажат, окно активно
  uint32_t unlock_ms;      // когда был нажат UNLOCK
};
QuestState sh = {false, false, 0};   // Silent Hill  (реле 1)
QuestState ch = {false, false, 0};   // Chronomant   (реле 2)

static uint32_t g_boot_ms        = 0;
static uint32_t g_subscribed_ms  = 0;
static bool     g_subscribed     = false;

static uint32_t g_last_wifi_check = 0;
static uint32_t g_last_mqtt_retry = 0;
static uint32_t g_last_heartbeat  = 0;

// Watchdog: если MQTT не подключен дольше этого времени — жёсткий reboot
// (страхует от зависания PubSubClient::connect(), сработает только
//  если loop() ещё выполняется — НЕ спасает от полного зависания чипа)
#define MQTT_DEAD_REBOOT_MS  (10UL * 60UL * 1000UL)  // 10 минут
static uint32_t g_mqtt_last_connected_ms = 0;

// ===== АППАРАТНЫЙ WATCHDOG =====
// ESP8266 hardware WDT перезагружает чип если основной поток выполнения
// не "кормит" его дольше ~8 сек. Это работает ДАЖЕ если loop() завис
// намертво (Hard Fault, бесконечный цикл в библиотеке, и т.д.) —
// потому что ESP.wdtFeed() вызывается из отдельного прерывания Ticker,
// а не из loop(). Если loop() реально мёртв — Ticker тоже перестанет
// тикать (он тоже на основном стеке) и через 8 сек чип перезагрузится сам.
Ticker wdtFeeder;
void feedHardwareWdt() {
  ESP.wdtFeed();
}

// ======================= РЕЛЕ =======================

// Команды STM8 по UART (4 байта). Serial открывается только на момент
// отправки и сразу закрывается — иначе конфликт с WiFi стеком ESP-01.
const uint8_t RELAY1_ON[]  = {0xA0, 0x01, 0x01, 0xA2};
const uint8_t RELAY1_OFF[] = {0xA0, 0x01, 0x00, 0xA1};
const uint8_t RELAY2_ON[]  = {0xA0, 0x02, 0x01, 0xA3};
const uint8_t RELAY2_OFF[] = {0xA0, 0x02, 0x00, 0xA2};

static void relayWrite(const uint8_t* cmd) {
  // Serial уже открыт (Serial.begin в setup после WiFi).
  // Просто пишем 4 байта и ждём отправки.
  Serial.write(cmd, 4);
  Serial.flush();
}

static void relay1Set(bool on) { relayWrite(on ? RELAY1_ON : RELAY1_OFF); }
static void relay2Set(bool on) { relayWrite(on ? RELAY2_ON : RELAY2_OFF); }

// ======================= MQTT PUBLISH =======================

static void publishState(QuestState& q, const char* t_state, const char* t_info) {
  if (!mqtt.connected()) return;

  const char* state;
  if (!q.on) {
    state = "OFF";
  } else if (q.unlock_active) {
    uint32_t elapsed = millis() - q.unlock_ms;
    state = (elapsed >= UNLOCK_WARMUP_MS) ? "UNLOCK_READY" : "UNLOCKING";
  } else {
    state = "ON";
  }

  mqtt.publish(t_state, state, true);

  char info[80];
  if (!q.on) {
    snprintf(info, sizeof(info), "Quest OFF — press START to begin");
  } else if (q.unlock_active) {
    uint32_t elapsed = millis() - q.unlock_ms;
    uint32_t remaining = (UNLOCK_WINDOW_MS > elapsed) ? (UNLOCK_WINDOW_MS - elapsed) / 1000 : 0;
    if (elapsed < UNLOCK_WARMUP_MS) {
      snprintf(info, sizeof(info), "UNLOCKING — wait %lus then press OFF",
        (UNLOCK_WARMUP_MS - elapsed) / 1000 + 1);
    } else {
      snprintf(info, sizeof(info), "UNLOCK active — press OFF now (%lus remaining)", remaining);
    }
  } else {
    snprintf(info, sizeof(info), "Quest ON — press UNLOCK then OFF to stop");
  }
  mqtt.publish(t_info, info, false);
}

static void publishButtons(const char* t_cmd, const char* t_buttons) {
  if (!mqtt.connected()) return;
  char buf[256];
  snprintf(buf, sizeof(buf),
    "START:%s:START|UNLOCK:%s:UNLOCK|OFF:%s:OFF",
    t_cmd, t_cmd, t_cmd);
  mqtt.publish(t_buttons, buf, true);
}

// ======================= ЗАЩИТА =======================

static bool isDeaf() {
  uint32_t now = millis();
  if (now - g_boot_ms < BOOT_DEAF_MS) return true;
  if (g_subscribed && (now - g_subscribed_ms < SUBSCRIBE_DEAF_MS)) return true;
  return false;
}

static void checkOneUnlock(QuestState& q, const char* t_state, const char* t_info) {
  if (!q.unlock_active) return;
  if (millis() - q.unlock_ms >= UNLOCK_WINDOW_MS) {
    q.unlock_active = false;
    if (mqtt.connected()) mqtt.publish(t_info, "UNLOCK expired — press UNLOCK again", false);
    publishState(q, t_state, t_info);
  }
}

static void checkUnlockExpiry() {
  checkOneUnlock(sh, T_SH_STATE, T_SH_INFO);
  checkOneUnlock(ch, T_CH_STATE, T_CH_INFO);
}

// ======================= КОМАНДЫ =======================

// isRelay1: true = реле 1 (SH), false = реле 2 (Chronomant)
static void doStart(QuestState& q, bool isRelay1,
                    const char* t_state, const char* t_info) {
  q.on            = true;
  q.unlock_active = false;
  if (isRelay1) relay1Set(true);
  else          relay2Set(true);
  publishState(q, t_state, t_info);
  if (mqtt.connected()) mqtt.publish(t_info, "Quest STARTED", false);
}

static void doUnlock(QuestState& q,
                     const char* t_state, const char* t_info) {
  if (!q.on) {
    if (mqtt.connected()) mqtt.publish(t_info, "UNLOCK ignored — quest is not running", false);
    return;
  }
  q.unlock_active = true;
  q.unlock_ms     = millis();
  publishState(q, t_state, t_info);
}

static void doOff(QuestState& q, bool isRelay1,
                  const char* t_state, const char* t_info) {
  if (!q.on) return;
  if (!q.unlock_active) {
    if (mqtt.connected()) mqtt.publish(t_info, "OFF ignored — press UNLOCK first!", false);
    return;
  }
  uint32_t elapsed = millis() - q.unlock_ms;
  if (elapsed < UNLOCK_WARMUP_MS) {
    char buf[64];
    snprintf(buf, sizeof(buf), "OFF too fast — wait %lus after UNLOCK",
      (UNLOCK_WARMUP_MS - elapsed) / 1000 + 1);
    if (mqtt.connected()) mqtt.publish(t_info, buf, false);
    return;
  }
  q.on            = false;
  q.unlock_active = false;
  if (isRelay1) relay1Set(false);
  else          relay2Set(false);
  publishState(q, t_state, t_info);
  if (mqtt.connected()) mqtt.publish(t_info, "Quest STOPPED", false);
}

// ======================= MQTT CALLBACK =======================

static void onMqtt(char* topic, byte* payload, unsigned int length) {
  char buf[64] = {};
  unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
  memcpy(buf, payload, n);

  Serial.print("[MQTT] "); Serial.print(topic);
  Serial.print(" -> '"); Serial.print(buf); Serial.println("'");

  if (isDeaf()) { return; }

  // Silent Hill (реле 1)
  if (strcmp(topic, T_SH_CMD) == 0) {
    if      (strcasecmp(buf, "START")  == 0) doStart (sh, true,  T_SH_STATE, T_SH_INFO);
    else if (strcasecmp(buf, "UNLOCK") == 0) doUnlock(sh,        T_SH_STATE, T_SH_INFO);
    else if (strcasecmp(buf, "OFF")    == 0) doOff   (sh, true,  T_SH_STATE, T_SH_INFO);
    return;
  }

  // Chronomant (реле 2)
  if (strcmp(topic, T_CH_CMD) == 0) {
    if      (strcasecmp(buf, "START")  == 0) doStart (ch, false, T_CH_STATE, T_CH_INFO);
    else if (strcasecmp(buf, "UNLOCK") == 0) doUnlock(ch,        T_CH_STATE, T_CH_INFO);
    else if (strcasecmp(buf, "OFF")    == 0) doOff   (ch, false, T_CH_STATE, T_CH_INFO);
    return;
  }
}

// ======================= WiFi =======================

// Максимальная дальность: 802.11b (передатчик до 20 dBm, приёмник чувствительнее
// на низких скоростях), полная мощность, без энергосбережения радио.
// Реле скорость не нужна — важно только дотянуться до точки.
static void wifiRadioMax() {
  WiFi.setPhyMode(WIFI_PHY_MODE_11B);
  WiFi.setOutputPower(20.5);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
}

static void wifiBegin() {
  WiFi.mode(WIFI_STA);
  wifiRadioMax();
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[WiFi] Connecting to "); Serial.println(WIFI_SSID);
}

static void wifiUpdate() {
  if (millis() - g_last_wifi_check < WIFI_CHECK_MS) return;
  g_last_wifi_check = millis();
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) return;
  if (st == WL_DISCONNECTED || st == WL_IDLE_STATUS) return;
  Serial.print("[WiFi] Error, restarting. status="); Serial.println(st);
  WiFi.disconnect();
  delay(100);
  wifiRadioMax();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

// ======================= MQTT =======================

static void mqttSubscribe() {
  // Чистим retained на cmd топиках
  mqtt.publish(T_SH_CMD, "", true);
  mqtt.publish(T_CH_CMD, "", true);

  mqtt.subscribe(T_SH_CMD);
  mqtt.subscribe(T_CH_CMD);

  g_subscribed    = true;
  g_subscribed_ms = millis();

  publishButtons(T_SH_CMD, T_SH_BUTTONS);
  publishButtons(T_CH_CMD, T_CH_BUTTONS);
  publishState(sh, T_SH_STATE, T_SH_INFO);
  publishState(ch, T_CH_STATE, T_CH_INFO);
}

static void mqttUpdate() {
  if (mqtt.connected()) {
    mqtt.loop();
    g_mqtt_last_connected_ms = millis();  // обновляем таймер живости
    return;
  }

  // WATCHDOG: MQTT мёртв дольше 10 минут — жёсткий reboot
  // Защита от зависания PubSubClient::connect() который иногда
  // виснет на TCP уровне без возврата OK/FAILED (известный баг библиотеки)
  if (millis() - g_mqtt_last_connected_ms > MQTT_DEAD_REBOOT_MS) {
    Serial.println("[WATCHDOG] MQTT dead for 10+ min — REBOOTING");
    delay(100);
    ESP.restart();
  }

  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - g_last_mqtt_retry < MQTT_RETRY_MS) return;
  g_last_mqtt_retry = millis();

  String cid = "quest-power-";
  cid += String(ESP.getChipId(), HEX);

  Serial.print("[MQTT] Connecting...");
  if (mqtt.connect(cid.c_str())) {
    Serial.println(" OK");
    g_mqtt_last_connected_ms = millis();
    mqttSubscribe();
  } else {
    Serial.print(" FAILED rc="); Serial.println(mqtt.state());
  }
}

static void heartbeatUpdate() {
  if (!mqtt.connected()) return;
  if (millis() - g_last_heartbeat < HEARTBEAT_MS) return;
  g_last_heartbeat = millis();
  publishState(sh, T_SH_STATE, T_SH_INFO);
  publishState(ch, T_CH_STATE, T_CH_INFO);

  // rssi — доп. признак "жив и в сети" для хаба
  String rssi = String(WiFi.RSSI());
  mqtt.publish("quest/power/main/rssi", rssi.c_str());
  mqtt.publish("quest/power/chronomant/rssi",   rssi.c_str());
}

// ======================= SETUP / LOOP =======================

void setup() {
  Serial.setDebugOutput(false);
  delay(200);

  g_boot_ms = millis();

  wifiBegin();

  // Ждём подключения WiFi ДО открытия Serial (иначе STM8 мешает WiFi стеку)
  {
    int r = 0;
    while (WiFi.status() != WL_CONNECTED && r < 40) { delay(250); r++; }
  }

  // Теперь WiFi поднят — открываем Serial для STM8 и держим открытым
  Serial.begin(115200);   // если не сработает — поменяй на 9600
  delay(50);

  relay1Set(false);   // оба реле выключены при старте
  delay(100);
  relay2Set(false);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.begin();

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqtt);
  mqtt.setBufferSize(512);

  g_mqtt_last_connected_ms = millis();

  // Включаем аппаратный watchdog ESP8266.
  // ESP.wdtEnable() запускает встроенный hardware WDT чипа.
  // Если основной поток (loop + все прерывания) застрянет дольше
  // таймаута — чип перезагрузится сам, на уровне железа,
  // независимо от состояния нашего кода.
  ESP.wdtEnable(8000);  // 8 сек — максимум для software-управляемого WDT на ESP8266
  wdtFeeder.attach(2.0, feedHardwareWdt);  // кормим каждые 2 сек, есть запас
  Serial.println("[WDT] Hardware watchdog enabled (8s timeout)");
}

void loop() {
  ArduinoOTA.handle();
  wifiUpdate();
  mqttUpdate();
  heartbeatUpdate();
  checkUnlockExpiry();  // следим за истечением окна UNLOCK
  delay(10);
}
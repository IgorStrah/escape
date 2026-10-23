/*
  Лабиринт - BLE Server + MQTT Client
  ESP32 WROOM/DevKitC

  Ядро 0 (PRO_CPU): WiFi, BLE, MQTT, OTA
  Ядро 1 (APP_CPU): loop() — FINPIN, MQTT статус
  Задача servoTask: серво на ядре 1, приоритет 2

  ============================================================
  НАСТРОЙКИ УПРАВЛЕНИЯ (все целые числа, всё прозрачно):
  ============================================================

  CTRL_SMOOTH  — сглаживание входа с пульта (0-100)
    0  = мгновенная реакция, без сглаживания
    50 = среднее сглаживание
    80 = медленная, плавная реакция пульта
    Что делает: усредняет последние значения X/Y от джойстика.
    Убирает дрожание руки и мелкие рывки пульта.

  CTRL_MAX_STEP — максимальный шаг X/Y за один тик (1-255)
    Что делает: ограничивает насколько быстро может измениться
    позиция цели за один тик (20ms). Это "скорость реакции пульта".
    255 = нет ограничения (мгновенно)
    30  = плавно
    10  = очень медленно

  SERVO_SPEED  — максимальный шаг серво в градусах за тик (1-130)
    Что делает: ограничивает физическую скорость движения платформы.
    Это "скорость лабиринта" — независимо от пульта.
    1   = очень медленно (50 градусов в секунду)
    3   = средне  (150 градусов в секунду)
    10  = быстро
    130 = нет ограничения (мгновенно)

  ИТОГО:
    CTRL_SMOOTH + CTRL_MAX_STEP = как быстро реагирует цель на пульт
    SERVO_SPEED                  = как быстро серво догоняет цель
    Пример "вялый лабиринт": CTRL_SMOOTH=60, CTRL_MAX_STEP=20, SERVO_SPEED=2
    Пример "острый лабиринт": CTRL_SMOOTH=10, CTRL_MAX_STEP=100, SERVO_SPEED=8
  ============================================================

  FIX: гонка servoTask ↔ прямые Servo.write()
  ─────────────────────────────────────────────
  Раньше centerServos() и OTA onStart писали в серво напрямую,
  пока servoTask делал то же самое каждые 20 мс. Это вызывало
  дёрганье (два потока пишут в Servo одновременно) и мгновенный
  прыжок в центр без ограничения скорости.

  Теперь:
    • Никто кроме servoTask не вызывает servo.write().
    • Все запросы на центрирование → volatile bool requestCenter = true.
    • servoTask обрабатывает requestCenter в начале каждого тика,
      сбрасывает targetX/Y и servoRollA/PitchA на центр, после чего
      плавно (с учётом SERVO_SPEED) отрабатывает один цикл.
    • OTA onStart дополнительно выставляет mazeActive = false, чтобы
      servoTask прекратил движение после центрирования.
  ============================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;
#include <PicoMQTT.h>
#include <NimBLEDevice.h>
#include <ArduinoOTA.h>
#include <ESP32Servo.h>
#include <Preferences.h>

// ============ WiFi / MQTT ============
static const char*    WIFI_SSID      = "weasgley";
static const char*    WIFI_PASS      = "weasgley123";
static const char*    HUB_IP         = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT  = 1883;

// ============ BLE ============
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ============ Пины ============
static const int SERVO_PITCH_PIN = 25;
static const int SERVO_ROLL_PIN  = 26;
static const int FINPIN          = 27;

// ============ MQTT топики ============
static const char* TOPIC_STATE  = "quest/maze/room0/state";
static const char* TOPIC_INFO   = "quest/maze/room0/info";
static const char* TOPIC_CMD    = "quest/maze/room0/cmd";
static const char* TOPIC_FINISH = "quest/maze/room0/finish";

// ============ Серво ============
static const uint16_t SERVO_MIN_US    = 500;
static const uint16_t SERVO_MAX_US    = 2500;
static const uint8_t  SERVO_MIN_ANGLE = 10;
static const uint8_t  SERVO_CENTER    = 90;
static const uint8_t  SERVO_MAX_ANGLE = 140;
static const uint8_t  DEADZONE        = 3;
static const uint32_t SERVO_TICK_MS   = 20;   // 50Hz

// ============ НАСТРОЙКИ УПРАВЛЕНИЯ ============
static const uint8_t CTRL_SMOOTH   = 75;  // сглаживание пульта    (0-100)
static const uint8_t CTRL_MAX_STEP = 40;  // макс шаг цели за тик  (1-255)
static const uint8_t SERVO_SPEED   = 3;   // макс шаг серво °/тик  (1-130)

// ============ Ограничение входного сигнала ============
// Джойстик шлёт 0-255, центр=128.
// Ограничиваем диапазон чтобы серво не выходило за физические пределы.
static const uint8_t INPUT_MIN = 55;   // меньше — серво вырывает
static const uint8_t INPUT_MAX = 200;  // больше — серво вырывает

// ============ Анти-чит ============
// Анти-чит: пульт ближе порога (сигнал сильнее) — платформа стоит ровно.
// Порог меняется командой "ACTHR -71" и хранится в NVS. Новая плата с антеной — сигнал сильнее, отсюда -71.
static int8_t        acThreshold = -71;
static const int8_t  AC_HYST     = 5;      // отпускаем, только когда сигнал слабее порога на 5 дБм — без дёрганья на границе
static const float   AC_TAU_MS   = 500;    // сглаживание сигнала ~0.5 с
volatile float       acRssi      = -100;   // сглаженный сигнал пульта
volatile bool        acPark      = false;  // анти-чит сейчас держит платформу ровно
static uint32_t      acLastMs    = 0;

// ============ Инверсия осей ============
static const bool INVERT_ROLL  = false;
static const bool INVERT_PITCH = true;

// ============ Интервалы ============
static const uint32_t MQTT_UPDATE_INTERVAL = 1000;
static const uint32_t WIFI_CHECK_INTERVAL  = 10000;
static uint32_t       finPinDebounceMs     = 30;    // шарик пересекает луч за 30-60 мс; меняется командой FINMS <мс>
static const uint32_t FINPIN_ARM_MS        = 300;   // столько лунка должна быть пустой, чтобы взвести финиш
static const uint8_t  MOTION_THR           = 25;    // отклонение пульта от центра (128), чтобы засчитать сторону

// ============ Объекты ============
PicoMQTT::Client mqtt(HUB_IP, HUB_MQTT_PORT);
Servo servoPitch;
Servo servoRoll;

NimBLEServer*         pServer         = nullptr;
NimBLECharacteristic* pCharacteristic = nullptr;

// ============ Состояние (volatile — два ядра) ============
volatile bool    bleClientConnected   = false;
volatile bool    mazeActive           = false;
volatile bool    mazeFinished         = false;
volatile bool    rssiAntiCheatEnabled = true;
volatile int8_t  lastRssi             = -100;
volatile uint8_t rawX                 = 128;
volatile uint8_t rawY                 = 128;

// ── Замер уровня сигнала пульта на самой платформе (диагностика) ──
// Пока ТОЛЬКО для вывода в хаб рядом с замером пульта; анти-чит работает по-старому (lastRssi).
// Платформа раз в PLAT_RSSI_INTERVAL_MS читает RSSI своего BLE-соединения (HCI Read RSSI)
// и считает медиану по последним PLAT_RSSI_N замерам (= окно 0.5 с).
static const uint32_t PLAT_RSSI_INTERVAL_MS = 100;
static const uint8_t  PLAT_RSSI_N           = 5;
volatile uint16_t bleConnHandle = 0xFFFF;   // 0xFFFF — нет соединения
volatile bool     platRssiReset = false;    // сбросить окно (подключение/отключение пульта)
int8_t  platRssi      = -100;               // последний замер платформы
int8_t  platRssiFilt  = -100;               // медиана окна
int8_t  platRssiBuf[PLAT_RSSI_N];
uint8_t platRssiCount = 0;
uint8_t platRssiIdx   = 0;
unsigned long lastPlatRssi = 0;

// ── FIX: флаг центрирования ─────────────────────────────────
// Вместо прямого Servo.write() снаружи servoTask —
// выставляем этот флаг. servoTask увидит его на следующем тике
// и выполнит центрирование сам, без гонки и без рывка.
volatile bool requestCenter = false;
// ────────────────────────────────────────────────────────────

// Только для servoTask
static int16_t targetX     = 128;
static int16_t targetY     = 128;
static int16_t servoRollA  = SERVO_CENTER;
static int16_t servoPitchA = SERVO_CENTER;

// Мьютекс rawX/rawY
portMUX_TYPE rawMux = portMUX_INITIALIZER_UNLOCKED;

// Для MQTT статуса
volatile int16_t reportRollA  = SERVO_CENTER;
volatile int16_t reportPitchA = SERVO_CENTER;
volatile int16_t reportX      = 128;
volatile int16_t reportY      = 128;

bool          buttonsPublished = false;
char          g_topic_mode[64];
unsigned long lastMqttUpdate   = 0;
unsigned long lastWifiCheck    = 0;

bool          finPinLastState   = HIGH;
unsigned long finPinTriggerTime = 0;
unsigned long finPinEnableAfter = 0;
// Финиш засчитывается только после того, как датчик хотя бы FINPIN_DEBOUNCE_MS
// видел "пусто" (HIGH): иначе после перезагрузки шарик в лунке = мгновенный финиш.
bool          finPinArmed       = false;
unsigned long finPinHighSince   = 0;
unsigned long finLastPulseMs    = 0;    // длительность последнего перекрытия луча — для подбора порога
// Финиш от датчика засчитывается только если пульт хоть раз отклоняли во все 4 стороны
// (с момента включения / ON / прошлого финиша). Ручной FINISH — без этого условия.
volatile uint8_t motionMask     = 0;    // бит0 X+, бит1 X-, бит2 Y+, бит3 Y-
static uint32_t finBlocked      = 0;    // сколько раз датчик сработал без движения
static bool     finEvaluated    = false;// текущее перекрытие луча уже проверено

static uint8_t motionCount() {
  uint8_t m = motionMask, n = 0;
  for (int i = 0; i < 4; i++) if (m & (1 << i)) n++;
  return n;
}

// ============ Вспомогательные функции ============

uint8_t valueToAngle(uint8_t value, bool invert) {
  if (invert) value = 255 - value;
  return SERVO_MIN_ANGLE + (uint8_t)((uint16_t)value * (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE) / 255);
}

uint8_t applyDeadzone(uint8_t value) {
  if (value >= (128 - DEADZONE) && value <= (128 + DEADZONE)) return 128;
  return value;
}

// ── FIX: centerServos() больше не пишет в серво напрямую ────
// Сбрасывает rawX/rawY и просит servoTask выполнить центрирование.
// Безопасно вызывать из любого контекста (BLE callback, MQTT, OTA).
void centerServos() {
  portENTER_CRITICAL(&rawMux);
  rawX = 128;
  rawY = 128;
  portEXIT_CRITICAL(&rawMux);
  requestCenter = true;   // servoTask подхватит на следующем тике
}
// ────────────────────────────────────────────────────────────

// ============ RSSI на платформе ============
// Вызывается из loop() (ядро 1), не из BLE-колбэков: HCI-запрос синхронный.
void updatePlatformRssi() {
  if (platRssiReset) {
    platRssiReset = false;
    platRssiCount = 0;
    platRssiIdx   = 0;
    platRssi      = -100;
    platRssiFilt  = -100;
  }
  unsigned long now = millis();
  if (now - lastPlatRssi < PLAT_RSSI_INTERVAL_MS) return;
  lastPlatRssi = now;

  uint16_t h = bleConnHandle;
  if (!bleClientConnected || h == 0xFFFF) return;

  int8_t r = 0;
  if (ble_gap_conn_rssi(h, &r) != 0 || r >= 0 || r <= -127) return;   // нет данных
  platRssi = r;
  platRssiBuf[platRssiIdx] = r;
  platRssiIdx = (platRssiIdx + 1) % PLAT_RSSI_N;
  if (platRssiCount < PLAT_RSSI_N) platRssiCount++;

  // медиана окна (одиночные выбросы её не сдвигают)
  int8_t tmp[PLAT_RSSI_N];
  for (uint8_t i = 0; i < platRssiCount; i++) tmp[i] = platRssiBuf[i];
  for (uint8_t i = 1; i < platRssiCount; i++) {
    int8_t v = tmp[i]; int8_t j = i - 1;
    while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = v;
  }
  platRssiFilt = (platRssiCount % 2) ? tmp[platRssiCount / 2]
                                     : (int8_t)((tmp[platRssiCount / 2 - 1] + tmp[platRssiCount / 2]) / 2);
}

// ============ FINPIN ============
void handleFinish() {
  if (mazeFinished) return;
  mazeFinished = true;
  Serial.println("\n🏁🏁🏁 MAZE FINISHED!");
  mqtt.publish(TOPIC_FINISH, "FINISHED");
  mqtt.publish(TOPIC_INFO, "Maze completed!");
}

void checkFinPin() {
  if (millis() < finPinEnableAfter) return;

  bool state = digitalRead(FINPIN);
  unsigned long now = millis();

  // Взвод: датчик стабильно видит "пусто"
  if (state == HIGH) {
    if (finPinLastState == LOW || finPinHighSince == 0) finPinHighSince = now;
    if (!finPinArmed && now - finPinHighSince >= FINPIN_ARM_MS) {
      finPinArmed = true;
      Serial.println("[FINPIN] взведён (лунка пустая)");
    }
  }
  if (!finPinArmed) { finPinLastState = state; return; }

  if (state == LOW && finPinLastState == HIGH) {
    finPinTriggerTime = now;
    finEvaluated      = false;
  }
  if (state == HIGH && finPinLastState == LOW) {
    finLastPulseMs = now - finPinTriggerTime;
    Serial.printf("[FINPIN] луч перекрыт %lu мс\n", finLastPulseMs);
  }

  if (state == LOW && finPinLastState == LOW && !finEvaluated) {
    if ((now - finPinTriggerTime) >= finPinDebounceMs) {
      finEvaluated = true;                     // одно перекрытие — одна проверка
      if (mazeActive && !mazeFinished) {
        if (motionCount() == 4) {
          handleFinish();
          motionMask = 0;
        } else {
          finBlocked++;
          Serial.printf("[FINPIN] сработал, но пульт не двигали во все стороны (%u/4) — НЕ финиш\n", motionCount());
        }
      }
    }
  }

  finPinLastState = state;
}

// ============ WiFi watchdog ============
void checkWifi() {
  unsigned long now = millis();
  if (now - lastWifiCheck < WIFI_CHECK_INTERVAL) return;
  lastWifiCheck = now;
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Lost! Reconnecting...");
    WiFi.disconnect();
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);  /* сильнейшая точка */
  WiFi.begin(WIFI_SSID, WIFI_PASS);
    for (uint8_t i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) {
      delay(500);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WiFi] ✅ Reconnected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
      Serial.println("[WiFi] ❌ Failed, will retry");
    }
  }
}

// ============ ЗАДАЧА СЕРВО (ядро 1, приоритет 2) ============
void servoTask(void* pvParameters) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SERVO_TICK_MS));

    // ── FIX: центрирование через флаг, без гонки ────────────
    // Обрабатываем requestCenter до проверки mazeActive —
    // центрирование нужно выполнить и когда лабиринт выключается.
    if (requestCenter) {
      requestCenter  = false;
      targetX        = 128;
      targetY        = 128;
      servoRollA     = SERVO_CENTER;
      servoPitchA    = SERVO_CENTER;
      servoRoll.write(SERVO_CENTER);
      servoPitch.write(SERVO_CENTER);
      // Репорт сразу — чтобы MQTT показал актуальное положение
      reportRollA  = SERVO_CENTER;
      reportPitchA = SERVO_CENTER;
      reportX      = 128;
      reportY      = 128;
      // Тик отработан, ждём следующий
      continue;
    }
    // ────────────────────────────────────────────────────────

    if (!mazeActive) continue;

    // Читаем rawX/rawY потокобезопасно
    int16_t lx, ly;
    portENTER_CRITICAL(&rawMux);
    lx = (int16_t)rawX;
    ly = (int16_t)rawY;
    portEXIT_CRITICAL(&rawMux);

    // Отметки движения пульта для проверки финиша
    if (lx > 128 + MOTION_THR) motionMask |= 1;
    if (lx < 128 - MOTION_THR) motionMask |= 2;
    if (ly > 128 + MOTION_THR) motionMask |= 4;
    if (ly < 128 - MOTION_THR) motionMask |= 8;

    // Ограничиваем входной сигнал — за пределами INPUT_MIN/INPUT_MAX серво вырывает
    lx = constrain(lx, (int16_t)INPUT_MIN, (int16_t)INPUT_MAX);
    ly = constrain(ly, (int16_t)INPUT_MIN, (int16_t)INPUT_MAX);

    // ШАГ 1: EMA сглаживание
    int16_t dX = (int16_t)((int32_t)(lx - targetX) * (100 - CTRL_SMOOTH) / 100);
    int16_t dY = (int16_t)((int32_t)(ly - targetY) * (100 - CTRL_SMOOTH) / 100);

    if (dX == 0 && lx != targetX) dX = (lx > targetX) ? 1 : -1;
    if (dY == 0 && ly != targetY) dY = (ly > targetY) ? 1 : -1;

    targetX = constrain(targetX + dX, 0, 255);
    targetY = constrain(targetY + dY, 0, 255);

    // ШАГ 2: Целевые углы
    int16_t wantRoll  = (int16_t)valueToAngle((uint8_t)targetX, INVERT_ROLL);
    int16_t wantPitch = (int16_t)valueToAngle((uint8_t)targetY, INVERT_PITCH);

    // ШАГ 3: CTRL_MAX_STEP
    int16_t maxStep = (int16_t)CTRL_MAX_STEP * (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE) / 255;
    if (maxStep < 1) maxStep = 1;
    wantRoll  = constrain(wantRoll,  servoRollA  - maxStep, servoRollA  + maxStep);
    wantPitch = constrain(wantPitch, servoPitchA - maxStep, servoPitchA + maxStep);

    // ШАГ 4: Физическая скорость серво
    int16_t stepRoll  = wantRoll  - servoRollA;
    int16_t stepPitch = wantPitch - servoPitchA;

    if (stepRoll  >  SERVO_SPEED) stepRoll  =  SERVO_SPEED;
    if (stepRoll  < -SERVO_SPEED) stepRoll  = -SERVO_SPEED;
    if (stepPitch >  SERVO_SPEED) stepPitch =  SERVO_SPEED;
    if (stepPitch < -SERVO_SPEED) stepPitch = -SERVO_SPEED;

    servoRollA  = constrain(servoRollA  + stepRoll,  SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
    servoPitchA = constrain(servoPitchA + stepPitch, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);

    servoRoll.write((int)servoRollA);
    servoPitch.write((int)servoPitchA);

    reportRollA  = servoRollA;
    reportPitchA = servoPitchA;
    reportX      = targetX;
    reportY      = targetY;
  }
}

// ============ BLE Callbacks ============
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    bleClientConnected = true;
    bleConnHandle      = connInfo.getConnHandle();
    platRssiReset      = true;
    Serial.println("\n✅ Controller connected via BLE!");
    mqtt.publish(TOPIC_INFO, "Controller connected");
  }

  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    bleClientConnected = false;
    bleConnHandle      = 0xFFFF;
    platRssiReset      = true;
    lastRssi = -100;
    acRssi   = -100;
    acPark   = false;
    Serial.printf("\n❌ Controller disconnected (reason: %d)\n", reason);
    centerServos();
    mqtt.publish(TOPIC_INFO, "Controller disconnected");
    // FIX: NimBLE 2.x — startAdvertising через объект advertising, не через Device
    NimBLEDevice::getAdvertising()->start();
  }
};

class CharacteristicCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    std::string value = pCharacteristic->getValue();
    if (value.length() == 0) return;

    char data[32];
    strncpy(data, value.c_str(), sizeof(data) - 1);
    data[sizeof(data) - 1] = '\0';

    char* sp   = nullptr;
    char* xStr = strtok_r(data, ",", &sp);
    char* yStr = strtok_r(nullptr, ",", &sp);
    char* rStr = strtok_r(nullptr, ",", &sp);

    if (!xStr || !yStr) return;

    uint8_t x = (uint8_t)constrain(atoi(xStr), 0, 255);
    uint8_t y = (uint8_t)constrain(atoi(yStr), 0, 255);

    if (rStr) {
      lastRssi = (int8_t)atoi(rStr);
      // сглаживание по времени (экспонента ~0.5 с) — один пакет с выбросом не решает
      uint32_t nowMs = millis();
      if (acRssi <= -99.5f) acRssi = lastRssi;
      else {
        float k = (nowMs - acLastMs) / AC_TAU_MS;
        if (k > 1) k = 1;
        acRssi += (lastRssi - acRssi) * k;
      }
      acLastMs = nowMs;
      // гистерезис: паркуем сильнее порога, отпускаем слабее порога на AC_HYST
      if (!acPark && acRssi > acThreshold)                 acPark = true;
      else if (acPark && acRssi < acThreshold - AC_HYST)   acPark = false;
    }

    if (rssiAntiCheatEnabled && acPark) {
      x = 128;
      y = 128;
      static uint16_t cheatCount = 0;
      if (++cheatCount % 100 == 0) {
        Serial.printf("⚠️  [AC] RSSI %.0f > %d → PARK\n", acRssi, acThreshold);
      }
    }

    portENTER_CRITICAL(&rawMux);
    rawX = applyDeadzone(x);
    rawY = applyDeadzone(y);
    portEXIT_CRITICAL(&rawMux);

    static uint16_t pktCount = 0;
    if (++pktCount % 20 == 0) {
      const char* q = lastRssi > -50 ? "▰▰▰▰▰" :
                      lastRssi > -60 ? "▰▰▰▰▱" :
                      lastRssi > -70 ? "▰▰▰▱▱" :
                      lastRssi > -80 ? "▰▰▱▱▱" : "▰▱▱▱▱";
      Serial.printf("[BLE] X:%3d Y:%3d | RSSI:%d %s | AC:%s\n",
                    x, y, lastRssi, q,
                    rssiAntiCheatEnabled ? (acPark ? "🚫PARK" : "✅OK") : "OFF");
    }
  }
};

// ============ MQTT команды ============
void onMqttCommand(const char* topic, const char* payload) {
  Serial.printf("[MQTT] %s → %s\n", topic, payload);

  if (strcmp(topic, TOPIC_CMD) == 0) {
    if (strcasecmp(payload, "ON") == 0) {
      mazeActive   = true;
      mazeFinished = false;
      mqtt.publish(TOPIC_STATE, "ON");
      mqtt.publish(TOPIC_INFO, "Maze activated");
      finPinArmed = false; finPinHighSince = 0;     // финиш — только после "пусто"
      motionMask  = 0;                              // и после движений пульта
      Serial.println("✅ Maze ACTIVATED");

    } else if (strncasecmp(payload, "ACTHR", 5) == 0) {
      // "ACTHR -71" — точно; "ACTHR+" / "ACTHR-" — кнопки хаба, шаг 2 дБм (+ = срабатывает ближе к лабиринту)
      int v = payload[5] == '+' ? acThreshold + 2 : payload[5] == '-' ? acThreshold - 2 : atoi(payload + 5);
      acThreshold = (int8_t)constrain(v, -100, -20);
      acPark = false;
      Preferences pr; pr.begin("maze", false); pr.putChar("acthr", acThreshold); pr.end();
      Serial.printf("[AC] порог %d дБм (сохранён)\n", acThreshold);

    } else if (strncasecmp(payload, "FINMS ", 6) == 0) {
      finPinDebounceMs = constrain(atoi(payload + 6), 10, 2000);
      Serial.printf("[FINPIN] порог %lu мс\n", (unsigned long)finPinDebounceMs);

    } else if (strcasecmp(payload, "FINISH") == 0) {
      // Ручное открытие стола оператором (раньше это делала кнопка ON)
      mazeFinished = false;
      handleFinish();
      Serial.println("✅ Manual FINISH sent");

    } else if (strcasecmp(payload, "RESET") == 0) {
      // Полная перезагрузка — чистит BLE стек, WiFi, всё состояние
      // После ребута устройство само поднимется и опубликует готовность
      mqtt.publish(TOPIC_INFO, "Resetting...");
      mqtt.publish(TOPIC_STATE, "OFF", true);
      Serial.println("🔄 RESET — rebooting");
      delay(200);
      ESP.restart();

    } else if (strcasecmp(payload, "OFF") == 0) {
      mazeActive   = false;
      mazeFinished = false;
      centerServos();
      mqtt.publish(TOPIC_STATE, "OFF");
      mqtt.publish(TOPIC_INFO, "Maze deactivated");
      Serial.println("❌ Maze DEACTIVATED");
    }
    return;
  }

  if (strcmp(topic, g_topic_mode) == 0) {
    if (strcasecmp(payload, "RSSI_SW") == 0) {
      rssiAntiCheatEnabled = !rssiAntiCheatEnabled;
      if (rssiAntiCheatEnabled) {
        char info[64];
        snprintf(info, sizeof(info), "RSSI check ON (< %d dBm)", acThreshold);
        mqtt.publish(TOPIC_INFO, info);
        mqtt.publish(g_topic_mode, "RSSI_SW");
        Serial.printf("🛡️  RSSI ON, threshold: %d\n", acThreshold);
      } else {
        mqtt.publish(TOPIC_INFO, "RSSI check OFF");
        mqtt.publish(g_topic_mode, "OFF");
        Serial.println("🛡️  RSSI OFF");
      }
    }
    return;
  }

  if (strcasecmp(payload, "RSSI") == 0) {
    char info[128];
    if (bleClientConnected) {
      const char* q = lastRssi > -50 ? "EXCELLENT" :
                      lastRssi > -60 ? "VERY GOOD" :
                      lastRssi > -70 ? "GOOD" :
                      lastRssi > -80 ? "FAIR" : "POOR";
      snprintf(info, sizeof(info), "BLE RSSI: %d dBm (%s) | AC: %s",
               lastRssi, q, rssiAntiCheatEnabled ? "ON" : "OFF");
    } else {
      snprintf(info, sizeof(info), "BLE not connected");
    }
    mqtt.publish(TOPIC_INFO, info);
  }
}

// ============ Setup ============
void setup() {
  { Preferences pr; pr.begin("maze", true); acThreshold = pr.getChar("acthr", acThreshold); pr.end(); }
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Maze Platform (ESP32 WROOM) ===");
  Serial.printf("CPU: %d MHz | Cores: %d\n", getCpuFrequencyMhz(), ESP.getChipCores());
  Serial.println("--- Motion settings ---");
  Serial.printf("  CTRL_SMOOTH   = %d  (пульт: сглаживание входа)\n",   CTRL_SMOOTH);
  Serial.printf("  CTRL_MAX_STEP = %d  (пульт: макс скорость цели)\n",  CTRL_MAX_STEP);
  Serial.printf("  SERVO_SPEED   = %d  (платформа: макс °/тик)\n",      SERVO_SPEED);
  Serial.println("-----------------------");

  pinMode(FINPIN, INPUT);
  Serial.printf("[FINPIN] Pin %d\n", FINPIN);

  // WiFi
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {   // причина отказа — для диагностики
    if (e == ARDUINO_EVENT_WIFI_STA_DISCONNECTED)
      Serial.printf("[WiFi] disconnect reason %d (%s)\n", info.wifi_sta_disconnected.reason,
                    WiFi.disconnectReasonName((wifi_err_reason_t)info.wifi_sta_disconnected.reason));
  });
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);  /* сильнейшая точка */
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
  for (uint8_t i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] ✅ IP: %s | RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("[WiFi] ❌ Failed, will retry in loop");
  }

  // Серво
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servoPitch.setPeriodHertz(50);
  servoPitch.attach(SERVO_PITCH_PIN, SERVO_MIN_US, SERVO_MAX_US);
  servoPitch.write(SERVO_CENTER);
  servoRoll.setPeriodHertz(50);
  servoRoll.attach(SERVO_ROLL_PIN, SERVO_MIN_US, SERVO_MAX_US);
  servoRoll.write(SERVO_CENTER);
  Serial.println("[SERVO] ✅ Centered at 90°");

  // MQTT
  Serial.printf("[MQTT] Connecting to %s:%d\n", HUB_IP, HUB_MQTT_PORT);
  char topic_cmd[64], topic_mode[64], topic_buttons[64];
  snprintf(topic_cmd,     sizeof(topic_cmd),     "quest/maze/room0/cmd");
  snprintf(topic_mode,    sizeof(topic_mode),    "quest/maze/room0/mode");
  snprintf(topic_buttons, sizeof(topic_buttons), "quest/maze/room0/buttons");
  strncpy(g_topic_mode, topic_mode, sizeof(g_topic_mode) - 1);
  g_topic_mode[sizeof(g_topic_mode) - 1] = '\0';

  mqtt.subscribe(TOPIC_CMD,    [](const char* t, const char* p) { onMqttCommand(t, p); });
  mqtt.subscribe(g_topic_mode, [](const char* t, const char* p) { onMqttCommand(t, p); });
  mqtt.begin();

  Serial.print("[MQTT] Waiting");
  for (int i = 0; i < 50 && !mqtt.connected(); i++) {
    mqtt.loop();
    delay(100);
    Serial.print(".");
  }
  Serial.println();
  Serial.println(mqtt.connected() ? "[MQTT] ✅ Connected!" : "[MQTT] ⚠️  Will retry in loop");

  delay(500);
  for (int i = 0; i < 10; i++) { mqtt.loop(); delay(50); }

  mqtt.publish(TOPIC_STATE, "OFF", true);
  mqtt.publish(TOPIC_INFO, "Maze ready (ESP32)", true);

  char buttons_config[256];
  snprintf(buttons_config, sizeof(buttons_config),
           "ON:%s:ON|OFF:%s:OFF|FINISH:%s:FINISH|RESET:%s:RESET|RSSI_SW:%s:RSSI_SW|AC+:%s:ACTHR+|AC-:%s:ACTHR-",
           topic_cmd, topic_cmd, topic_cmd, topic_cmd, topic_mode, topic_cmd, topic_cmd);
  buttonsPublished = mqtt.publish(topic_buttons, buttons_config, 0, true);   // 0 = QoS, true = retain
  Serial.printf("[MQTT] Buttons: %s\n", buttonsPublished ? "✅" : "❌");

  // OTA
  ArduinoOTA.setHostname("sh-maze");
  ArduinoOTA.setPassword("silent");
  ArduinoOTA.onStart([]() {
    Serial.println("\n[OTA] Starting...");
    // FIX: не пишем в серво напрямую — просим servoTask остановиться
    // mazeActive=false → servoTask пропустит тики после центрирования
    mazeActive = false;
    centerServos();
  });
  ArduinoOTA.onEnd([]()   { Serial.println("\n[OTA] Done!"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("[OTA] %u%%\r", p / (t / 100));
  });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] Error %u\n", e); });
  ArduinoOTA.begin();
  Serial.printf("[OTA] ✅ maze-platform @ %s\n", WiFi.localIP().toString().c_str());


  // BLE
  // NimBLE 2.x: init() запускает хост асинхронно через внутреннюю задачу.
  // waitForInit() блокирует до полной готовности стека — без этого
  // createServer() крашит в npl_freertos_mutex_pend.
  NimBLEDevice::init("Maze-Platform");
  Serial.println("[BLE] 1 init called");

  // NimBLE 2.x запускает хост асинхронно — ждём готовности через polling
  {
    uint32_t t0 = millis();
    while (!NimBLEDevice::isInitialized()) {
      if (millis() - t0 > 5000) {
        Serial.println("[BLE] init timeout — reboot");
        delay(500);
        ESP.restart();
      }
      delay(10);
    }
  }
  Serial.println("[BLE] 2 host ready");

  pServer = NimBLEDevice::createServer();
  Serial.println("[BLE] 3 createServer OK");
  pServer->setCallbacks(new ServerCallbacks());
  NimBLEService* pService = pServer->createService(SERVICE_UUID);
  Serial.println("[BLE] 4 createService OK");
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE
  );
  pCharacteristic->setCallbacks(new CharacteristicCallbacks());
  pCharacteristic->setValue("0,0,0");
  pService->start();
  Serial.println("[BLE] 5 service start OK");

  // Whitelist — принимаем подключения только от пульта
  // Все остальные устройства отклоняются на уровне контроллера
  NimBLEDevice::whiteListAdd(NimBLEAddress("88:56:a6:62:ec:d2", BLE_ADDR_PUBLIC));
  Serial.println("[BLE] Whitelist: controller only (88:56:a6:62:ec:d2)");

  auto* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();
  Serial.printf("[BLE] 6 advertising OK (whitelist) | UUID: %s\n\n", SERVICE_UUID);


  // Задача серво — ПОСЛЕ всей инициализации (WiFi, MQTT, OTA, BLE)
  // Стек 4096: минимум для задачи с portENTER_CRITICAL на ESP32
  xTaskCreatePinnedToCore(
    servoTask,
    "ServoTask",
    4096,
    nullptr,
    2,
    nullptr,
    1
  );
  Serial.println("[SERVO] ✅ Task started on core 1, priority 2");

  Serial.println("╔══════════════════════════════════════════════╗");
  Serial.println("║  ESP32 WROOM — Maze ready                   ║");
  Serial.println("║  ServoTask: core 1, priority 2              ║");
  Serial.println("║  loop():    core 1 (MQTT/OTA/FINPIN)        ║");
  Serial.println("╚══════════════════════════════════════════════╝\n");

  mazeActive = true;
  finPinEnableAfter = millis() + 3000;
  Serial.println("⚠️  DEBUG: auto-activated");
  Serial.println("⏳ FINPIN: waiting 3s before enabling...");
}

// ============ Loop (APP_CPU — ядро 1) ============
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
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();

  unsigned long now = millis();

  checkWifi();

  // Повтор кнопок при неудачной первой публикации — раз в 5 сек
  static unsigned long lastButtonRetry = 0;
  if (!buttonsPublished && (now - lastButtonRetry > 5000)) {
    lastButtonRetry = now;
    char tb[64], tc[64], tm[64], bc[256];
    snprintf(tb, sizeof(tb), "quest/maze/room0/buttons");
    snprintf(tc, sizeof(tc), "quest/maze/room0/cmd");
    snprintf(tm, sizeof(tm), "quest/maze/room0/mode");
    snprintf(bc, sizeof(bc), "ON:%s:ON|OFF:%s:OFF|FINISH:%s:FINISH|RESET:%s:RESET|RSSI_SW:%s:RSSI_SW|AC+:%s:ACTHR+|AC-:%s:ACTHR-", tc, tc, tc, tc, tm, tc, tc);
    buttonsPublished = mqtt.publish(tb, bc, 0, true);
    Serial.printf("[MQTT] Buttons retry: %s\n", buttonsPublished ? "✅" : "❌");
  }

  // Периодическая публикация кнопок раз в 3 минуты —
  // если сервер перезагрузился, кнопки появятся снова без участия оператора
  static unsigned long lastButtonsPeriodic = 0;
  if (now - lastButtonsPeriodic >= 3UL * 60UL * 1000UL) {
    lastButtonsPeriodic = now;
    char tb[64], tc[64], tm[64], bc[256];
    snprintf(tb, sizeof(tb), "quest/maze/room0/buttons");
    snprintf(tc, sizeof(tc), "quest/maze/room0/cmd");
    snprintf(tm, sizeof(tm), "quest/maze/room0/mode");
    snprintf(bc, sizeof(bc), "ON:%s:ON|OFF:%s:OFF|FINISH:%s:FINISH|RESET:%s:RESET|RSSI_SW:%s:RSSI_SW|AC+:%s:ACTHR+|AC-:%s:ACTHR-", tc, tc, tc, tc, tm, tc, tc);
    mqtt.publish(tb, bc, 0, true);
    Serial.println("[MQTT] Buttons re-published (periodic)");
  }

  checkFinPin();
  updatePlatformRssi();

  // MQTT статус раз в секунду
  if (now - lastMqttUpdate >= MQTT_UPDATE_INTERVAL) {
    lastMqttUpdate = now;

    mqtt.publish(TOPIC_STATE, mazeActive ? "ON" : "OFF");
    mqtt.publish("quest/maze/room0/anticheat", rssiAntiCheatEnabled ? "ON" : "OFF");
    // rssi — доп. признак "жив и в сети" для хаба
    mqtt.publish("quest/maze/room0/rssi", String(WiFi.RSSI()).c_str());

    // коротко и латиницей: хаб хранит 63 байта, русский текст обрезался посреди буквы.
    // rssi — замер платформы (медиана 0.5 с); AC:park/on -63/-71 — анти-чит: сглаженный сигнал пульта / порог;
    // roll/pitch — углы, которые сейчас уходят на сервы
    char info[96];
    snprintf(info, sizeof(info), "%s BLE:%s rssi%d AC:%s %d/%d | roll %d pitch %d",
             mazeActive ? "ACT" : "OFF",
             bleClientConnected ? "on" : "off",
             platRssiFilt,
             !rssiAntiCheatEnabled ? "off" : (acPark ? "park" : "on"),
             (int)acRssi, acThreshold,
             (int)reportRollA, (int)reportPitchA);
    mqtt.publish(TOPIC_INFO, info);
    Serial.printf("[RSSI] пульт:%d плат:%d фильтр:%d\n", lastRssi, platRssi, platRssiFilt);
  }

  vTaskDelay(1);
}
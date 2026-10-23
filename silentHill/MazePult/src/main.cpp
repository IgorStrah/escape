/*
  Пульт управления лабиринтом (BLE Client)
  ESP32-C3 + LSM6DS3

  Отправляет X,Y,RSSI в лабиринт по BLE.
  RSSI нужен для анти-чит системы (контроль расстояния).

  Правки vs предыдущей версии:
  ─────────────────────────────
  1. setActiveScan(false) — пассивный скан. Активный шлёт запросы
     каждому устройству рядом; при 4-6 телефонах стек BLE захлёбывается
     и роняет соединение с лабиринтом.

  2. Интервал/окно скана уменьшены (200/80 вместо 100/99).
     Duty cycle 40% вместо 99% — стек успевает обработать очередь.

  3. RSSI читается раз в 500мс, не каждые 50мс.
     pClient->getRssi() — это синхронный HCI запрос; при перегруженном
     эфире может подвисать и рвать соединение.
     Между пакетами отправляем последнее известное значение.

  4. Фильтр filterIndex инкрементируется правильно — в предыдущей
     версии он рос один раз на весь loop(), сейчас внутри блока отправки.
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_LSM6DS3.h>
#include <NimBLEDevice.h>

// ============ Конфигурация ============
static const uint8_t  I2C_SDA          = 8;
static const uint8_t  I2C_SCL          = 9;
static const uint32_t I2C_HZ           = 400000;

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

static const uint8_t  CENTER_VALUE        = 128;
static const float    MAX_ANGLE           = 45.0f;
static const uint32_t UPDATE_INTERVAL_MS  = 50;    // 20Hz — частота отправки
static const uint32_t RSSI_INTERVAL_MS    = 500;   // RSSI читаем раз в 500мс
static const uint8_t  FILTER_SAMPLES      = 3;

// ============ Объекты ============
Adafruit_LSM6DS3 imu;

static NimBLEClient*              pClient     = nullptr;
static NimBLERemoteCharacteristic* pRemoteChar = nullptr;
static const NimBLEAdvertisedDevice* targetDevice = nullptr;
static bool doConnect = false;
static bool connected = false;

// ============ Калибровка — фиксированные значения ============
// Получены один раз при наладке, вписаны в код.
// Чтобы перекалибровать: временно включи CALIBRATE_ON_BOOT,
// запиши значения из Serial Monitor, выключи и впиши сюда.
#define CALIBRATE_ON_BOOT false
static const float PITCH_OFFSET = -0.59f;
static const float ROLL_OFFSET  = -1.09f;

float pitchOffset = PITCH_OFFSET;
float rollOffset  = ROLL_OFFSET;

float   pitchBuffer[FILTER_SAMPLES] = {0};
float   rollBuffer[FILTER_SAMPLES]  = {0};
uint8_t filterIndex = 0;

unsigned long lastSendTime = 0;
unsigned long lastRssiTime = 0;
int8_t        lastRssi     = -100;  // кешируем RSSI между опросами

// ============ IMU ============
float applyFilter(float newValue, float* buffer) {
  buffer[filterIndex] = newValue;
  float sum = 0;
  for (uint8_t i = 0; i < FILTER_SAMPLES; i++) sum += buffer[i];
  return sum / FILTER_SAMPLES;
}

void calculateAngles(float ax, float ay, float az, float& pitch, float& roll) {
  pitch = atan2(ay, sqrt(ax * ax + az * az)) * 180.0f / PI;
  roll  = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
}

uint8_t angleToValue(float angle) {
  if (angle >  MAX_ANGLE) angle =  MAX_ANGLE;
  if (angle < -MAX_ANGLE) angle = -MAX_ANGLE;
  int16_t value = CENTER_VALUE + (int16_t)(angle / MAX_ANGLE * 127.0f);
  if (value < 0)   value = 0;
  if (value > 255) value = 255;
  return (uint8_t)value;
}

// ============ BLE Callbacks ============
class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* c) override {
    Serial.println("\n✅ Connected to maze!");
    connected = true;
  }
  void onDisconnect(NimBLEClient* c, int reason) override {
    Serial.printf("\n❌ Disconnected (reason: %d), restarting scan...\n", reason);
    connected  = false;
    lastRssi   = -100;
    // FIX: пассивный скан с нормальным duty cycle
    NimBLEDevice::getScan()->start(0, false, true);
  }
};

class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (dev->haveServiceUUID() &&
        dev->getServiceUUID().equals(NimBLEUUID(SERVICE_UUID))) {
      Serial.printf("\n🎯 Found maze! RSSI: %d dBm\n", dev->getRSSI());
      targetDevice = dev;
      doConnect    = true;
      NimBLEDevice::getScan()->stop();
    }
  }
} scanCallbacks;

bool connectToMaze() {
  Serial.println("[BLE] Connecting...");
  pClient = NimBLEDevice::createClient();
  pClient->setClientCallbacks(new ClientCallbacks());
  if (!pClient->connect(targetDevice)) {
    Serial.println("[BLE] Connection failed");
    return false;
  }
  NimBLERemoteService* pSvc = pClient->getService(SERVICE_UUID);
  if (!pSvc) {
    Serial.println("[BLE] Service not found");
    pClient->disconnect();
    return false;
  }
  pRemoteChar = pSvc->getCharacteristic(CHARACTERISTIC_UUID);
  if (!pRemoteChar) {
    Serial.println("[BLE] Characteristic not found");
    pClient->disconnect();
    return false;
  }
  Serial.println("[BLE] ✅ Ready!");
  return true;
}

// ============ Setup ============
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Maze Controller ===");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_HZ);

  if (!imu.begin_I2C(0x6B)) {
    Serial.println("[IMU] ERROR: not found!");
    while (1) delay(100);
  }
  imu.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  imu.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);
  imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
  imu.setGyroDataRate(LSM6DS_RATE_104_HZ);
  Serial.println("[IMU] LSM6DS3 OK");
  Serial.printf("[CAL] Fixed offsets: Pitch %.2f° Roll %.2f°\n", pitchOffset, rollOffset);

  NimBLEDevice::init("Maze-Controller");
  Serial.printf("[BLE] My MAC: %s\n", NimBLEDevice::getAddress().toString().c_str());

  // Whitelist — сканируем только лабиринт, все остальные BLE устройства
  // игнорируются на уровне контроллера, не попадают в стек вообще
  // плата лабиринта (BT-адрес = MAC платы + 2; прежняя плата была 78:1c:3c:f5:93:2e)
  NimBLEDevice::whiteListAdd(NimBLEAddress("38:3e:51:d4:0a:3e", BLE_ADDR_PUBLIC));
  Serial.println("[BLE] Whitelist: maze only (38:3e:51:d4:0a:3e)");

  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setScanCallbacks(&scanCallbacks);

  // FIX 1: пассивный скан — не шлём запросы каждому телефону рядом
  pScan->setActiveScan(false);

  // FIX 2: duty cycle ~40% вместо 99% — стек успевает разгрести очередь
  pScan->setInterval(200);
  pScan->setWindow(80);

  // Whitelist фильтр — контроллер на уровне железа отбрасывает
  // все пакеты кроме лабиринта. Телефоны рядом не нагружают стек.
  pScan->setFilterPolicy(BLE_HCI_SCAN_FILT_USE_WL);

  Serial.printf("[BLE] Scanning (passive, whitelist)...\n");
  pScan->start(0, false, true);
}

// ============ Loop ============
void loop() {
  if (doConnect) {
    doConnect = false;
    if (connectToMaze()) {
      Serial.println("🎉 Ready!");
    } else {
      Serial.println("[BLE] Retry scan...");
      NimBLEDevice::getScan()->start(0, false, true);
    }
  }

  if (connected && pRemoteChar) {
    unsigned long now = millis();

    // FIX 3: RSSI читаем раз в 500мс, не каждые 50мс
    // Между опросами используем кешированное значение
    if (now - lastRssiTime >= RSSI_INTERVAL_MS) {
      lastRssiTime = now;
      lastRssi = (int8_t)pClient->getRssi();
    }

    if (now - lastSendTime >= UPDATE_INTERVAL_MS) {
      lastSendTime = now;

      sensors_event_t accel, gyro, temp;
      if (!imu.getEvent(&accel, &gyro, &temp)) return;

      float rawPitch, rawRoll;
      calculateAngles(accel.acceleration.x, accel.acceleration.y, accel.acceleration.z,
                      rawPitch, rawRoll);
      rawPitch -= pitchOffset;
      rawRoll  -= rollOffset;

      float pitch = applyFilter(rawPitch, pitchBuffer);
      float roll  = applyFilter(rawRoll,  rollBuffer);

      // FIX 4: filterIndex инкрементируется здесь, внутри блока отправки
      filterIndex = (filterIndex + 1) % FILTER_SAMPLES;

      uint8_t xValue = angleToValue(roll);
      uint8_t yValue = angleToValue(pitch);

      char payload[32];
      snprintf(payload, sizeof(payload), "%d,%d,%d", xValue, yValue, lastRssi);
      pRemoteChar->writeValue(payload, strlen(payload), false);

      static uint16_t pktCount = 0;
      if (++pktCount % 20 == 0) {
        const char* q = lastRssi > -50 ? "▰▰▰▰▰" :
                        lastRssi > -60 ? "▰▰▰▰▱" :
                        lastRssi > -70 ? "▰▰▰▱▱" :
                        lastRssi > -80 ? "▰▰▱▱▱" : "▰▱▱▱▱";
        Serial.printf("[TX] P:%.1f° R:%.1f° X:%d Y:%d | RSSI:%d %s\n",
                      pitch, roll, xValue, yValue, lastRssi, q);
      }
    }
  }

  delay(1);
}
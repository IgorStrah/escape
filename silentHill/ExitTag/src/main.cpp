/*
 * BLE PROXIMITY — МАЯК (TAG)
 * Плата:    ESP32-C3 DevKitM
 * NimBLE:   2.3.7  |  Adafruit NeoPixel
 *
 * ЖИЗНЕННЫЙ ЦИКЛ:
 *   1. Ведущий касается магнитом геркона на RST → reboot
 *   2. Маяк стартует → LED оживает → BLE advertising + scan
 *   3. Квест идёт: LED показывает близость к базе
 *      Белый(далеко) → Синий → Фиолетовый → Зелёный(вплотную)
 *   4. База открыла дверь → кладёт флаг 0x01 в BLE payload
 *   5. Маяк читает флаг → плавно гасит LED → deep sleep
 *   6. Хранение: deep sleep ~5-10 мкА → до следующего reboot магнитом
 *
 * ============================================================
 *  НАСТРОЙКИ:
 *
 *   RSSI_NEAR  — RSSI при котором LED становится зелёным (вплотную)
 *   RSSI_FAR   — RSSI при котором LED белый (далеко/нет сигнала)
 *                Калибруй по Serial Monitor: смотри "RSSI avg"
 *
 *   FADE_DURATION_MS — время плавного угасания LED после открытия двери
 *
 *   NO_BASE_SLEEP_MS — если база не видна X мс после старта → sleep
 *                      защита от случайного reboot без квеста
 * ============================================================
 *
 * Пины:
 *   GPIO8 — Data WS2812B
 *   RST   — геркон NO → GND (+ конденсатор 100нФ параллельно)
 */

#include <NimBLEDevice.h>
#include <Adafruit_NeoPixel.h>
#include "esp_sleep.h"

// ============================================================
// НАСТРОЙКИ
// ============================================================

#define LED_PIN       8
#define LED_COUNT     1
#define DEVICE_NAME   "BLE_TAG"
#define BASE_NAME     "BLE_BASE"

// RSSI пороги (калибровать по Serial Monitor!)
#define RSSI_NEAR     -65    // вплотную → зелёный яркий
#define RSSI_FAR      -90    // далеко   → белый тусклый

// Плавное угасание после открытия двери
#define FADE_DURATION_MS   5000   // 5 секунд fade

// BLE scan настройки (50/50 с потенциальным Wi-Fi не нужен здесь,
// маяк без Wi-Fi — можно слушать активнее)
#define BLE_SCAN_INTERVAL  160
#define BLE_SCAN_WINDOW    140

// ============================================================
// ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ
// ============================================================

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

NimBLEAdvertising* pAdv  = nullptr;
NimBLEScan*        pScan = nullptr;

// RSSI скользящее среднее
#define AVG_N 6
int  avgBuf[AVG_N];
int  avgIdx  = 0;
bool avgFull = false;
int  rssiAvg = RSSI_FAR;

unsigned long lastBaseSeenMs = 0;  // когда последний раз видели базу
bool          doorOpened     = false; // флаг от базы "дверь открылась"

// Состояния маяка
enum TagState {
  STATE_WAITING,    // ждём базу после старта
  STATE_ACTIVE,     // квест идёт, LED работает
  STATE_FADING,     // дверь открылась, гасим LED
  STATE_SLEEPING    // уходим в deep sleep
};

TagState state     = STATE_WAITING;
unsigned long stateStartMs = 0;

// ============================================================
// УТИЛИТЫ
// ============================================================

float clampf(float v, float a, float b) {
  return v < a ? a : (v > b ? b : v);
}

int lerpi(int a, int b, float t) {
  return (int)(a + (b - a) * t);
}

void addSample(int v) {
  avgBuf[avgIdx] = v;
  avgIdx = (avgIdx + 1) % AVG_N;
  if (avgIdx == 0) avgFull = true;
}

int getAvg() {
  int cnt = avgFull ? AVG_N : (avgIdx == 0 ? 1 : avgIdx);
  long s = 0;
  for (int i = 0; i < cnt; i++) s += avgBuf[i];
  return (int)(s / cnt);
}

// ============================================================
// LED
// ============================================================

// Белый(далеко) → Синий → Фиолетовый → Зелёный(вплотную)
// Яркость: 20 (далеко) → 255 (вплотную)
void setLedByRssi(int rssi) {
  // Яркость всегда 255 — только цвет меняется
  // t=0.0 (далеко) → Белый (255,255,255)
  // t=0.5          → Синий (0,0,255)
  // t=1.0 (близко) → Зелёный (0,255,0)
  float t = clampf(
    (float)(rssi - RSSI_FAR) / (float)(RSSI_NEAR - RSSI_FAR),
    0.0f, 1.0f
  );

  uint8_t r, g, b;

  if (t < 0.5f) {
    // Белый → Синий
    float u = t / 0.5f;
    r = (uint8_t)lerpi(255, 0,   u);
    g = (uint8_t)lerpi(255, 0,   u);
    b = 255;
  } else {
    // Синий → Зелёный
    float u = (t - 0.5f) / 0.5f;
    r = 0;
    g = (uint8_t)lerpi(0,   255, u);
    b = (uint8_t)lerpi(255, 0,   u);
  }

  strip.setBrightness(255);  // яркость фиксированная
  strip.setPixelColor(0, strip.Color(r, g, b));
  strip.show();
}

// Плавное угасание: берём текущий цвет и тянем яркость к 0
// progress: 0.0 = начало fade, 1.0 = полностью погас
void setLedFade(float progress) {
  // progress идёт от 0 до 1 — яркость от текущей до 0
  uint8_t brightness = (uint8_t)lerpi(255, 0, progress);
  // Цвет оставляем последний (зелёный если был вплотную)
  // просто гасим яркость
  strip.setBrightness(brightness);
  strip.show(); // цвет пикселя не меняем — только яркость
}

void setLedOff() {
  strip.setBrightness(0);
  strip.setPixelColor(0, 0);
  strip.show();
}

// Старт — белый 100% сразу
void startupAnimation() {
  strip.setBrightness(255);
  strip.setPixelColor(0, strip.Color(255, 255, 255));
  strip.show();
}

// ============================================================
// DEEP SLEEP
// ============================================================

void goToSleep() {
  Serial.println("[TAG] Going to deep sleep...");
  Serial.println("[TAG] Wake up: touch magnet to RST pin");
  Serial.flush();

  setLedOff();

  // Останавливаем BLE
  pScan->stop();
  pAdv->stop();
  NimBLEDevice::deinit(true);

  delay(100);

  // Deep sleep без таймера — только RST (магнит) разбудит
  // esp_deep_sleep_start() — проснуться только через RST
  esp_deep_sleep_start();
}

// ============================================================
// BLE SCAN CALLBACK
// ============================================================

class ScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev->haveName()) return;
    if (dev->getName() != BASE_NAME) return;

    int rssi = dev->getRSSI();

    // Читаем manufacturer data от базы
    // Формат: [0xBB][0xAA][rssi+128][door_flag]
    // door_flag: 0x00 = дверь закрыта, 0x01 = дверь открылась
    if (dev->haveManufacturerData()) {
      auto mdata = dev->getManufacturerData();
      const uint8_t* raw = (const uint8_t*)mdata.data();
      size_t len = mdata.size();

      if (len >= 3 && raw[0] == 0xBB && raw[1] == 0xAA) {
        // Байт 2: RSSI от базы
        int rssiFromBase = (int)(raw[2]) - 128;
        rssi = (rssi + rssiFromBase) / 2;

        // Байт 3: флаг двери (если есть)
        if (len >= 4 && raw[3] == 0x01) {
          if (!doorOpened) {
            Serial.println("[TAG] *** DOOR OPENED signal from BASE ***");
            doorOpened = true;
          }
        }
      }
    }

    addSample(rssi);
    rssiAvg      = getAvg();
    lastBaseSeenMs = millis();

    Serial.print("[TAG] RSSI avg: ");
    Serial.print(rssiAvg);
    Serial.print("  door: ");
    Serial.println(doorOpened ? "OPENED" : "closed");
  }
};

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("[TAG] ===== BLE TAG wakeup =====");

  for (int i = 0; i < AVG_N; i++) avgBuf[i] = RSSI_FAR;

  // LED — анимация старта
  strip.begin();
  strip.setBrightness(0);
  strip.setPixelColor(0, 0);
  strip.show();
  startupAnimation();

  // BLE
  NimBLEDevice::init(DEVICE_NAME);
  NimBLEDevice::setPower(9);

  // Advertising
  pAdv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setName(DEVICE_NAME);
  pAdv->setAdvertisementData(advData);
  pAdv->setMinInterval(160);
  pAdv->setMaxInterval(200);
  pAdv->start();

  // Scanning
  pScan = NimBLEDevice::getScan();
  pScan->setScanCallbacks(new ScanCB(), true);
  pScan->setActiveScan(false);
  pScan->setInterval(BLE_SCAN_INTERVAL);
  pScan->setWindow(BLE_SCAN_WINDOW);
  pScan->start(0);

  state        = STATE_WAITING;
  stateStartMs = millis();

  Serial.println("[TAG] Ready. Waiting for BASE...");
  Serial.print("[TAG] RSSI_NEAR="); Serial.print(RSSI_NEAR);
  Serial.print("  RSSI_FAR=");  Serial.println(RSSI_FAR);
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  unsigned long now = millis();
  bool baseVisible  = lastBaseSeenMs > 0 && (now - lastBaseSeenMs) < 2000;

  switch (state) {

    // --------------------------------------------------------
    case STATE_WAITING:
      // Ждём базу — белый на 100%
      {
        strip.setBrightness(255);
        strip.setPixelColor(0, strip.Color(255, 255, 255));
        strip.show();

        if (baseVisible) {
          Serial.println("[TAG] Base found! → ACTIVE");
          state        = STATE_ACTIVE;
          stateStartMs = now;
        }
      }
      break;

    // --------------------------------------------------------
    case STATE_ACTIVE:
      // Квест идёт — LED по RSSI
      {
        if (baseVisible) {
          setLedByRssi(rssiAvg);
        } else {
          // Потеряли базу — белый 100%
          strip.setBrightness(255);
          strip.setPixelColor(0, strip.Color(255, 255, 255));
          strip.show();
        }

        // Проверяем флаг от базы — дверь открылась?
        if (doorOpened) {
          Serial.println("[TAG] Door opened → FADING");
          // Устанавливаем зелёный перед fade (финальный цвет)
          strip.setBrightness(255);
          strip.setPixelColor(0, strip.Color(0, 255, 0));
          strip.show();
          state        = STATE_FADING;
          stateStartMs = now;
        }
      }
      break;

    // --------------------------------------------------------
    case STATE_FADING:
      // Плавно гасим LED
      {
        unsigned long elapsed = now - stateStartMs;
        if (elapsed >= FADE_DURATION_MS) {
          // Fade завершён
          setLedOff();
          state        = STATE_SLEEPING;
          stateStartMs = now;
        } else {
          float progress = (float)elapsed / (float)FADE_DURATION_MS;
          setLedFade(progress);
        }
      }
      break;

    // --------------------------------------------------------
    case STATE_SLEEPING:
      // Небольшая пауза после fade — потом sleep
      if ((now - stateStartMs) > 1000) {
        goToSleep();
      }
      break;
  }

  delay(30);  // ~33 кадра в секунду для плавной анимации
}
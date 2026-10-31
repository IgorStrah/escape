/*
 * Тест маячков для книги-подсказки.
 * Слушает BLE-маячки заданий "bk:<id>" и раз в секунду рисует на экране:
 * сверху крупно — самый сильный, ниже — все слышимые с уровнем (сглаженный / последний, дБм).
 * Маячок, не слышный 3 с, пропадает из списка. То же — в Serial.
 */
#include <Arduino.h>
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <GxEPD2_BW_SHM.h>
#include <Fonts/FreeMonoBold12pt7b.h>
#include <Fonts/FreeMonoBold24pt7b.h>
#include <NimBLEDevice.h>

#define PIN_SCK   4
#define PIN_MOSI  6
#define PIN_CS    7
#define PIN_DC    5
#define PIN_RST  10
#define PIN_BUSY  3

#define MAX_BEACONS  8
#define LOST_MS      3000
#define EMA_K        0.3f      // сглаживание ~3 пакета
#define DRAW_MS      1000

using Display = GxEPD2_BW_SHM<GxEPD2_576_GDEH0576T81, GxEPD2_576_GDEH0576T81::HEIGHT>;
Display* display = nullptr;

struct Beacon { char id[16]; float ema; int last; uint32_t seenMs; uint32_t count; };
static Beacon beacons[MAX_BEACONS];
static int nBeacons = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    std::string name = dev->getName();
    if (name.rfind("bk:", 0) != 0) return;
    const char* id = name.c_str() + 3;
    int rssi = dev->getRSSI();
    portENTER_CRITICAL(&mux);
    int i = 0;
    while (i < nBeacons && strcmp(beacons[i].id, id) != 0) i++;
    if (i == nBeacons && nBeacons < MAX_BEACONS) {
      strlcpy(beacons[i].id, id, sizeof(beacons[i].id));
      beacons[i].ema = rssi; beacons[i].count = 0;
      nBeacons++;
    }
    if (i < nBeacons) {
      Beacon& b = beacons[i];
      if (millis() - b.seenMs > LOST_MS) b.ema = rssi;   // вернулся после пропажи — с чистого листа
      b.ema += EMA_K * (rssi - b.ema);
      b.last = rssi; b.seenMs = millis(); b.count++;
    }
    portEXIT_CRITICAL(&mux);
  }
} scanCb;

void draw() {
  Beacon snap[MAX_BEACONS]; int n;
  portENTER_CRITICAL(&mux);
  n = nBeacons; memcpy(snap, beacons, sizeof(snap));
  portEXIT_CRITICAL(&mux);

  uint32_t now = millis();
  Beacon live[MAX_BEACONS]; int m = 0;
  for (int i = 0; i < n; i++) if (now - snap[i].seenMs < LOST_MS) live[m++] = snap[i];
  for (int i = 0; i < m; i++)                      // по убыванию силы
    for (int j = i + 1; j < m; j++)
      if (live[j].ema > live[i].ema) { Beacon t = live[i]; live[i] = live[j]; live[j] = t; }

  // Экран: только крупно и только при изменении — быстрый режим копит призраки
  char text[160]; int len = 0;
  if (m) len += snprintf(text + len, sizeof(text) - len, "%s|%d", live[0].id, (int)lroundf(live[0].ema));
  for (int i = 1; i < m && i < 4; i++)
    len += snprintf(text + len, sizeof(text) - len, "|%s %d", live[i].id, (int)lroundf(live[i].ema));
  static char shown[160] = "?";
  static char shownTop[16] = "";
  static int partials = 0;
  if (strcmp(text, shown) != 0) {
    const char* top = m ? live[0].id : "";
    bool full = strcmp(top, shownTop) != 0 || ++partials >= 10;   // сменился ближайший / раз в 10 — полная очистка
    strlcpy(shown, text, sizeof(shown));
    strlcpy(shownTop, top, sizeof(shownTop));

    display->setFullWindow();
    display->fillScreen(GxEPD_WHITE);
    display->setTextColor(GxEPD_BLACK);
    display->setFont(&FreeMonoBold24pt7b);
    if (m) {
      display->setCursor(40, 110); display->print(live[0].id);
      display->setCursor(40, 200); display->printf("%d dBm", (int)lroundf(live[0].ema));
    } else {
      display->setCursor(40, 150); display->print("---");
    }
    display->setFont(&FreeMonoBold12pt7b);
    for (int i = 1; i < m && i < 4; i++) {
      display->setCursor(40, 300 + (i - 1) * 50);
      display->printf("%s  %d", live[i].id, (int)lroundf(live[i].ema));
    }
    if (full) partials = 0;
    display->display(!full);   // false — полное обновление с миганием, чистит призраки
  }

  Serial.printf("[%6lu]", (unsigned long)(now / 1000));
  for (int i = 0; i < m; i++) Serial.printf("  %s %.0f(%d)", live[i].id, live[i].ema, live[i].last);
  Serial.println(m ? "" : "  нет маячков");
}

void setup() {
  Serial.begin(115200);
  display = new Display(GxEPD2_576_GDEH0576T81(PIN_CS, PIN_DC, PIN_RST, PIN_BUSY));
  delay(1000);
  Serial.println("\n=== Тест маячков книги ===");

  SPI.begin(PIN_SCK, -1, PIN_MOSI, -1);
  display->init(115200, true, 2, false);
  display->epd2.selectSPI(SPI, SPISettings(10000000, MSBFIRST, SPI_MODE0));
  display->setRotation(0);
  display->setFullWindow();
  display->fillScreen(GxEPD_WHITE);
  display->display(false);  // один раз полностью — чистим старую картинку

  NimBLEDevice::init("");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCb, true);   // true — каждый пакет, не только первый
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(100);                    // слушаем непрерывно
  scan->setDuplicateFilter(false);
  scan->start(0, false, true);             // 0 — без конца
}

void loop() {
  static uint32_t lastDraw = 0;
  if (millis() - lastDraw >= DRAW_MS) {
    lastDraw = millis();
    draw();
  }
  delay(10);
}

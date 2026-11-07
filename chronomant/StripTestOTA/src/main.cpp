/*
 * Голый тест ленты: Wi-Fi + OTA + перебор цветов. Ничего больше (нет MQTT, АЦП, пульса).
 * Лента: DATA → GPIO3, 50 пикселей, GRB. Отправка — своя, через RMT, с таймингом WS2811 по
 * паспорту: «0» = 0,25 мкс high + 1,0 low, «1» = 0,6 + 0,65 (у Adafruit «0» = 0,4 мкс —
 * норма WS2812B, для WS2811 край). Буфер пикселей — от Adafruit, show() не зовём.
 * Цвета по кругу по 2 с: КРАСНЫЙ, ЗЕЛЁНЫЙ, СИНИЙ, БЕЛЫЙ, полутона (128 на канал).
 * Кадр шлётся 50 раз/с, как в рабочей прошивке, — если сигнал портится, будет видно.
 * Wi-Fi-тест: 60 с с Wi-Fi (OTA работает) → 3 белые вспышки → 40 с Wi-Fi ВЫКЛ (цвета те же)
 * → перезагрузка, по кругу. Без Wi-Fi горит только ПЕРВАЯ ПОЛОВИНА ленты (видно без цветов).
 * GPIO3 — максимальная сила выхода (GPIO_DRIVE_CAP_3). Мигает только с Wi-Fi — виноват радиомодуль/прерывания.
 * Автооткат: прошивка подтверждает себя, когда есть Wi-Fi и хаб отвечает на порт 1883;
 * нет за 5 мин — откат на предыдущую.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Adafruit_NeoPixel.h>
#include "esp_ota_ops.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"

#define LED_PIN   3
#define LED_COUNT 50
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// тики по 50 нс (20 МГц)
#define T0H 5
#define T0L 20
#define T1H 12
#define T1L 13
static rmt_channel_handle_t g_rmt = nullptr;
static rmt_encoder_handle_t g_enc = nullptr;

static void ledInit() {
  static const size_t MEM[] = {192, 96, 48};
  for (size_t m : MEM) {
    rmt_tx_channel_config_t cc = {};
    cc.gpio_num = (gpio_num_t)LED_PIN;
    cc.clk_src = RMT_CLK_SRC_DEFAULT;
    cc.resolution_hz = 20000000;
    cc.mem_block_symbols = m;
    cc.trans_queue_depth = 1;
    cc.intr_priority = 3;
    if (rmt_new_tx_channel(&cc, &g_rmt) == ESP_OK) {
      rmt_enable(g_rmt);
      Serial.printf("[LED] RMT буфер %u\n", (unsigned)m);
      break;
    }
  }
  rmt_bytes_encoder_config_t ec = {};
  ec.bit0.level0 = 1; ec.bit0.duration0 = T0H; ec.bit0.level1 = 0; ec.bit0.duration1 = T0L;
  ec.bit1.level0 = 1; ec.bit1.duration0 = T1H; ec.bit1.level1 = 0; ec.bit1.duration1 = T1L;
  ec.flags.msb_first = 1;
  rmt_new_bytes_encoder(&ec, &g_enc);
  gpio_set_drive_capability((gpio_num_t)LED_PIN, GPIO_DRIVE_CAP_3);   // ~40 мА: круче фронты на длинном проводе
}

static void ledShow() {
  if (!g_rmt || !g_enc) return;
  rmt_transmit_config_t tc = {};
  rmt_transmit(g_rmt, g_enc, strip.getPixels(), LED_COUNT * 3, &tc);
  rmt_tx_wait_all_done(g_rmt, 100);
}

struct C { uint8_t r, g, b; const char* name; };
static const C COLS[] = {{255, 0, 0, "RED"}, {0, 255, 0, "GREEN"}, {0, 0, 255, "BLUE"},
                         {255, 255, 255, "WHITE"}, {128, 0, 0, "RED/2"}, {0, 128, 0, "GREEN/2"},
                         {0, 0, 128, "BLUE/2"}};
static const int NCOL = sizeof(COLS) / sizeof(COLS[0]);

static void otaCheck() {
  if (!g_ota_pending) return;
  static uint32_t last = 0;
  if (millis() - last < 3000) return;
  last = millis();
  if (WiFi.status() == WL_CONNECTED) {
    WiFiClient c;
    if (c.connect(IPAddress(192, 168, 0, 136), 1883, 1000)) {
      c.stop();
      esp_ota_mark_app_valid_cancel_rollback();
      g_ota_pending = false;
      Serial.println(F("[OTA] Wi-Fi и хаб есть — прошивка ПОДТВЕРЖДЕНА"));
      return;
    }
  }
  if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println(F("[OTA] 5 мин без сети/хаба — ОТКАТ"));
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void setup() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  g_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Голый тест ленты (GPIO3, 50 px, GRB, тайминг WS2811) ==="));
  strip.begin();
  strip.clear();
  ledInit();
  ledShow();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin("weasgley", "weasgley123");
  ArduinoOTA.setHostname("chrono-crbase");
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { strip.clear(); ledShow(); });
  ArduinoOTA.begin();
}

#define WIFI_ON_MS  60000
#define WIFI_OFF_MS 40000
static bool g_wifiOff = false;

void loop() {
  if (!g_wifiOff) { ArduinoOTA.handle(); otaCheck(); }
  if (!g_wifiOff && !g_ota_pending && millis() > WIFI_ON_MS) {
    Serial.println(F("[TEST] 3 вспышки — Wi-Fi ВЫКЛ на 40 с"));
    for (int k = 0; k < 3; k++) {
      strip.fill(strip.Color(255, 255, 255)); ledShow(); delay(250);
      strip.clear(); ledShow(); delay(250);
    }
    WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
    g_wifiOff = true;
  }
  if (g_wifiOff && millis() > WIFI_ON_MS + 1500 + WIFI_OFF_MS) {
    Serial.println(F("[TEST] Wi-Fi-тест окончен — перезагрузка"));
    delay(100);
    ESP.restart();
  }
  static int last = -1;
  int i = (millis() / 2000) % NCOL;
  if (i != last) { last = i; Serial.printf("[TEST] %s  Wi-Fi %s %d dBm\n", COLS[i].name, WiFi.status() == WL_CONNECTED ? "OK" : "нет", WiFi.RSSI()); }
  static uint32_t lf = 0;
  if (millis() - lf >= 20) {
    lf = millis();
    strip.clear();
    strip.fill(strip.Color(COLS[i].r, COLS[i].g, COLS[i].b), 0, g_wifiOff ? LED_COUNT / 2 : LED_COUNT);
    ledShow();
  }
}

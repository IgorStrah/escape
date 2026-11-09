/*
 * ПОДСЧЁТ ПИКСЕЛЕЙ в 6 светильниках («яйцах»), сидящих одной цепочкой на GPIO3 платы базы.
 * Только Wi-Fi + OTA (автооткат) + MQTT + лента. Тайминг WS2811 по паспорту (как в базе).
 * Цвет не важен (пользователь дальтоник) — всё белым, только «горит / не горит».
 *
 * quest/chronomage/crbase/cmd:
 *   K n        — горят первые n пикселей, остальные тёмные (поиск границы светильника)
 *   SEG a b c… — границы найдены: светильники горят через один (1-й, 3-й, 5-й; 2-й, 4-й тёмные)
 *   SEGI a b c… — наоборот (2-й, 4-й, 6-й)
 *   ONE i a b c… — горит только i-й светильник (1..6) по этим границам
 *   ALL / OFF  — все MAXPIX / ничего;  BRI 0..255 (60 — чтобы не грузить БП)
 * info — что горит сейчас.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"

#define LED_PIN 3
#define MAXPIX  600
#define TOPIC   "quest/chronomage/crbase/"
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }
static bool g_ota_pending = false;

PicoMQTT::Client mqtt("quest-hub.local", 1883, "chrono-crbase");
static uint8_t px[MAXPIX * 3];
static int g_bri = 60;
static String pendingCmd, g_info = "OFF";
static rmt_channel_handle_t g_rmt = nullptr;
static rmt_encoder_handle_t g_enc = nullptr;

static void ledInit() {
  static const size_t MEM[] = {192, 96, 48};
  for (size_t m : MEM) {
    rmt_tx_channel_config_t cc = {};
    cc.gpio_num = (gpio_num_t)LED_PIN; cc.clk_src = RMT_CLK_SRC_DEFAULT;
    cc.resolution_hz = 20000000; cc.mem_block_symbols = m; cc.trans_queue_depth = 1; cc.intr_priority = 3;
    if (rmt_new_tx_channel(&cc, &g_rmt) == ESP_OK) { rmt_enable(g_rmt); break; }
  }
  rmt_bytes_encoder_config_t ec = {};
  ec.bit0.level0 = 1; ec.bit0.duration0 = 5;  ec.bit0.level1 = 0; ec.bit0.duration1 = 20;
  ec.bit1.level0 = 1; ec.bit1.duration0 = 12; ec.bit1.level1 = 0; ec.bit1.duration1 = 13;
  ec.flags.msb_first = 1;
  rmt_new_bytes_encoder(&ec, &g_enc);
  gpio_set_drive_capability((gpio_num_t)LED_PIN, GPIO_DRIVE_CAP_3);
}
static void ledShow() {
  if (!g_rmt || !g_enc) return;
  rmt_transmit_config_t tc = {};
  rmt_transmit(g_rmt, g_enc, px, sizeof(px), &tc);
  rmt_tx_wait_all_done(g_rmt, 200);
}
static void setRange(int a, int b) { for (int i = max(a, 0); i < min(b, MAXPIX); i++) memset(px + i * 3, g_bri, 3); }

static int parseList(const String& s, int* v, int maxn) {
  int n = 0; const char* p = s.c_str();
  while (*p && n < maxn) { while (*p == ' ' || *p == ',') p++; if (!*p) break; v[n++] = atoi(p); while (*p && *p != ' ' && *p != ',') p++; }
  return n;
}

static void handle(String s) {
  s.trim(); s.toUpperCase();
  int sp = s.indexOf(' ');
  String k = sp < 0 ? s : s.substring(0, sp), a = sp < 0 ? "" : s.substring(sp + 1);
  int v[16]; int n = parseList(a, v, 16);
  if (k == "BRI" && n) { g_bri = constrain(v[0], 0, 255); return; }
  memset(px, 0, sizeof(px));
  if (k == "K" && n)        { setRange(0, v[0]); g_info = "K " + String(v[0]) + " — горят первые " + String(v[0]); }
  else if (k == "ALL")      { setRange(0, MAXPIX); g_info = "ALL " + String(MAXPIX); }
  else if (k == "OFF")      { g_info = "OFF"; }
  else if ((k == "SEG" || k == "SEGI") && n) {            // границы: v = концы светильников 1..n
    int start = 0;
    for (int i = 0; i < n; i++) { if ((i % 2 == 0) == (k == "SEG")) setRange(start, v[i]); start = v[i]; }
    g_info = k + " " + a;
  }
  else if (k == "ONE" && n >= 2) {
    int i = v[0]; int start = i >= 2 && i - 2 < n - 1 ? v[i - 1] : 0;   // v[1..] — концы
    int end = i - 1 < n - 1 ? v[i] : start;
    setRange(start, end);
    g_info = "ONE " + String(i) + ": " + String(start) + ".." + String(end - 1);
  }
  ledShow();
  Serial.println(g_info);
  mqtt.publish(TOPIC "info", g_info.c_str(), 0, true);
}

void setup() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  g_ota_pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  Serial.begin(115200);
  ledInit(); memset(px, 0, sizeof(px)); ledShow();
  WiFi.mode(WIFI_STA); WiFi.setAutoReconnect(true); WiFi.begin("weasgley", "weasgley123");
  ArduinoOTA.setHostname("chrono-crbase"); ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() { memset(px, 0, sizeof(px)); ledShow(); });
  ArduinoOTA.begin();
  mqtt.subscribe(TOPIC "cmd", [](const char* t, const char* p) { pendingCmd = p; });
  mqtt.connected_callback = []() {
    mqtt.publish(TOPIC "buttons", "All:" TOPIC "cmd:ALL|Off:" TOPIC "cmd:OFF|K 50:" TOPIC "cmd:K 50", 0, true);
    mqtt.publish(TOPIC "info", "PIXELCOUNT готов", 0, true);
  };
  mqtt.begin();
}

void loop() {
  ArduinoOTA.handle();
  mqtt.loop();
  if (g_ota_pending) {
    if (WiFi.status() == WL_CONNECTED && mqtt.connected()) { esp_ota_mark_app_valid_cancel_rollback(); g_ota_pending = false; }
    else if (millis() > ROLLBACK_TIMEOUT_MS) esp_ota_mark_app_invalid_rollback_and_reboot();
  }
  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; handle(c); }
  if (Serial.available()) handle(Serial.readStringUntil('\n'));
}

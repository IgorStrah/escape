/*
 * Silent Hill — ПУЛЬТ оператора для рации (radio/mic)
 * ESP32 (classic). Wi-Fi weasgley, MQTT quest-hub.local, OTA sh-radiomic / silent, автооткат.
 *
 * Пины:
 *   Микрофон INMP441: BCK=26, WS=25, DIN=27, L/R → GND
 *   Кнопка: GPIO4 → GND (INPUT_PULLUP, нажата = LOW)
 *   Лампа WS2812B: GPIO2
 *
 * Кнопка нажата → микрофон → АРУ → OPUS → UDP на рацию :5005.
 * Адрес рации берётся из retained-топика quest/radio/radio/ip.
 *
 * Лампа:
 *   красный          — нет Wi-Fi/хаба или рация молчит > 6 с
 *   синий            — рация в сети
 *   мигает белым     — вызов оператора: игроки постучали по рации 3 раза (radio state=ON)
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Adafruit_NeoPixel.h>
#include <driver/i2s.h>
#include <lwip/sockets.h>
#include <opus.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

// ============ Устройство ============
#define TOPIC_BASE   "quest/radio/mic/"
#define OTA_HOSTNAME "sh-radiomic"
#define RADIO_BASE   "quest/radio/radio/"     // рация, с которой работает пульт

// ============ WiFi / MQTT ============
static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

// ============ Пины ============
#define I2S_BCK_PIN   26
#define I2S_WS_PIN    25
#define I2S_DIN_PIN   27
#define PTT_PIN       4
#define LED_PIN       2

// ============ Звук ============
#define UDP_PORT          5005
#define SAMPLE_RATE       16000
#define FRAME_MS          20
#define FRAME_SAMPLES     (SAMPLE_RATE / 1000 * FRAME_MS)   // 320
#define OPUS_BITRATE      24000   // ~60 байт на кадр
#define OPUS_COMPLEXITY   5
#define OPUS_MAX_PKT_SIZE 200

// АРУ
#define AGC_TARGET             20000
#define AGC_MAX_GAIN           1024
#define AGC_MIN_GAIN           128
#define AGC_ATTACK             2
#define AGC_RELEASE            1
#define AGC_SILENCE_THRESHOLD  1000

#define RADIO_TIMEOUT_MS  6000    // рация шлёт state раз в 2 с

// ============ Объекты ============
PicoMQTT::Client  mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
Adafruit_NeoPixel pixel(1, LED_PIN, NEO_GRB + NEO_KHZ800);
static OpusEncoder*  encoder  = nullptr;
static QueueHandle_t pcmQueue = nullptr;

typedef struct { int16_t data[FRAME_SAMPLES]; } PcmFrame;

// ============ Состояние ============
static volatile bool     talking      = false;   // кнопка нажата
static volatile uint32_t radioIp      = 0;       // адрес рации (network order), 0 = неизвестен
static volatile uint32_t lastRadioMs  = 0;
static volatile bool     radioLoud    = false;
static volatile uint32_t sentOk       = 0;
static volatile uint32_t sentFail     = 0;
static volatile int32_t  lastGain     = 256;

// ============================================================
//  ЯДРО 0: микрофон → АРУ → очередь (только пока нажата кнопка)
// ============================================================
void micTask(void* arg) {
  static int32_t raw[FRAME_SAMPLES];
  int32_t agcGain = 256;

  for (;;) {
    size_t n = 0;
    i2s_read(I2S_NUM_0, raw, sizeof(raw), &n, portMAX_DELAY);
    if (n == 0) continue;

    bool ptt = (digitalRead(PTT_PIN) == LOW);
    if (ptt != talking) {
      talking = ptt;
      Serial.println(ptt ? F("[PTT] говорю") : F("[PTT] отпущена"));
    }
    if (!ptt) {
      agcGain = 256;
      continue;
    }

    int count = n / 4;
    if (count > FRAME_SAMPLES) count = FRAME_SAMPLES;

    PcmFrame frame;
    int32_t peak = 0;
    for (int i = 0; i < count; i++) {
      int32_t s = raw[i] >> 11;
      if (s >  32767) s =  32767;
      if (s < -32768) s = -32768;
      s = (s * agcGain) >> 8;
      if (s >  32767) s =  32767;
      if (s < -32768) s = -32768;
      int32_t a = s < 0 ? -s : s;
      if (a > peak) peak = a;
      frame.data[i] = (int16_t)s;
    }
    for (int i = count; i < FRAME_SAMPLES; i++) frame.data[i] = 0;

    // АРУ только вне тишины
    if (peak > AGC_SILENCE_THRESHOLD) {
      if (peak > AGC_TARGET)          agcGain -= AGC_ATTACK;
      else if (peak < AGC_TARGET / 2) agcGain += AGC_RELEASE;
      if (agcGain > AGC_MAX_GAIN) agcGain = AGC_MAX_GAIN;
      if (agcGain < AGC_MIN_GAIN) agcGain = AGC_MIN_GAIN;
    }
    lastGain = agcGain;

    xQueueSend(pcmQueue, &frame, pdMS_TO_TICKS(100));
  }
}

// ============================================================
//  ЯДРО 1: очередь → OPUS → UDP на рацию
// ============================================================
void sendTask(void* arg) {
  int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  static PcmFrame frame;
  static uint8_t  pkt[4 + OPUS_MAX_PKT_SIZE];
  uint16_t seq = 0;
  pkt[0] = 'S';
  pkt[1] = 'H';

  for (;;) {
    xQueueReceive(pcmQueue, &frame, portMAX_DELAY);
    uint32_t ip = radioIp;
    if (s < 0 || ip == 0) { sentFail++; continue; }

    int enc = opus_encode(encoder, frame.data, FRAME_SAMPLES, pkt + 4, OPUS_MAX_PKT_SIZE);
    if (enc < 0) { sentFail++; continue; }
    pkt[2] = seq & 0xFF;
    pkt[3] = seq >> 8;
    seq++;

    sockaddr_in to = {};
    to.sin_family      = AF_INET;
    to.sin_port        = htons(UDP_PORT);
    to.sin_addr.s_addr = ip;
    if (sendto(s, pkt, 4 + enc, 0, (sockaddr*)&to, sizeof(to)) == 4 + enc) sentOk++;
    else                                                                    sentFail++;
  }
}

// ============================================================
//  Лампа
// ============================================================
static void setLed(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t last = 0xFFFFFFFF;
  uint32_t c = pixel.Color(r, g, b);
  if (c == last) return;
  last = c;
  pixel.setPixelColor(0, c);
  pixel.show();
}

static bool radioOnline() {
  return WiFi.status() == WL_CONNECTED && mqtt.connected() &&
         lastRadioMs != 0 && millis() - lastRadioMs < RADIO_TIMEOUT_MS;
}

static void updateLed() {
  if (!radioOnline())  { setLed(255, 0, 0); return; }
  if (radioLoud) {
    bool on = (millis() / 250) % 2;     // мигает белым 2 раза в секунду
    if (on) setLed(255, 255, 255);
    else    setLed(0, 0, 0);
    return;
  }
  setLed(0, 0, 255);
}

// ============================================================
//  MQTT
// ============================================================
static void setupMqtt() {
  mqtt.subscribe(RADIO_BASE "state", [](const char* t, const char* p) {
    lastRadioMs = millis();
    radioLoud   = (strcasecmp(p, "ON") == 0);
  });
  mqtt.subscribe(RADIO_BASE "ip", [](const char* t, const char* p) {
    IPAddress a;
    if (a.fromString(p)) {
      if ((uint32_t)a != radioIp) Serial.printf("[RADIO] адрес %s\n", p);
      radioIp = (uint32_t)a;
    }
  });
  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    mqtt.publish(TOPIC_BASE "state", talking ? "ON" : "OFF");
  };
  mqtt.begin();
}

// ============================================================
//  OTA / откат / Wi-Fi
// ============================================================
static void setupOta() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword("silent");
  ArduinoOTA.onStart([]()  { Serial.println(F("[OTA] start")); });
  ArduinoOTA.onEnd([]()    { Serial.println(F("\n[OTA] done")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", e); });
  ArduinoOTA.begin();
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
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);   // сильнейшая точка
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

static void setupI2S() {
  i2s_config_t c = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate          = SAMPLE_RATE,
    .bits_per_sample      = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count        = 8,
    .dma_buf_len          = 512,
    .use_apll             = false,
    .tx_desc_auto_clear   = false,
    .fixed_mclk           = 0
  };
  i2s_pin_config_t p = {};
  p.bck_io_num   = I2S_BCK_PIN;
  p.ws_io_num    = I2S_WS_PIN;
  p.data_out_num = I2S_PIN_NO_CHANGE;
  p.data_in_num  = I2S_DIN_PIN;
  p.mck_io_num   = I2S_PIN_NO_CHANGE;
  i2s_driver_install(I2S_NUM_0, &c, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &p);
}

// ============================================================
void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Silent Hill RADIO MIC (radio/mic) ==="));
  if (g_ota_pending) Serial.println(F("[OTA] новая прошивка, жду Wi-Fi и хаб для подтверждения"));

  pinMode(PTT_PIN, INPUT_PULLUP);
  pixel.begin();
  pixel.setBrightness(60);
  setLed(255, 0, 0);

  pcmQueue = xQueueCreate(50, sizeof(PcmFrame));   // ~1 с речи в запасе
  int err;
  encoder = opus_encoder_create(SAMPLE_RATE, 1, OPUS_APPLICATION_VOIP, &err);
  if (!pcmQueue || err != OPUS_OK) {
    Serial.printf("[INIT] FAILED (opus %d)\n", err);
    while (1) delay(1000);
  }
  opus_encoder_ctl(encoder, OPUS_SET_BITRATE(OPUS_BITRATE));
  opus_encoder_ctl(encoder, OPUS_SET_COMPLEXITY(OPUS_COMPLEXITY));
  opus_encoder_ctl(encoder, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));

  // ПОРЯДОК: радио поднимается ДО I2S
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  setupI2S();
  setupOta();
  setupMqtt();

  xTaskCreatePinnedToCore(micTask,  "mic",  8192,  NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(sendTask, "send", 32768, NULL, 2, NULL, 1);

  Serial.println(F("[READY]"));
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();
  updateLed();

  uint32_t now = millis();

  // state: ON = оператор говорит
  static bool     lastTalk  = false;
  static uint32_t lastState = 0;
  if (talking != lastTalk || now - lastState >= 5000) {
    lastTalk  = talking;
    lastState = now;
    mqtt.publish(TOPIC_BASE "state", lastTalk ? "ON" : "OFF");
  }

  static uint32_t lastSlow = 0;
  if (now - lastSlow >= 5000) {
    lastSlow = now;
    char info[64];
    snprintf(info, sizeof(info), "radio %s | sent %u fail %u | AGC x%.1f",
             radioOnline() ? "online" : "OFFLINE", sentOk, sentFail, lastGain / 256.0f);
    mqtt.publish(TOPIC_BASE "info", info);
    // rssi — доп. признак "жив и в сети" для хаба
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
    Serial.printf("MIC: %s | wifi %d mqtt %d\n", info, WiFi.RSSI(), mqtt.connected());
    sentOk = sentFail = 0;
  }

  delay(5);
}

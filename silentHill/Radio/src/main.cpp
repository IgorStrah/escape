/*
 * Silent Hill — РАЦИЯ у игроков (radio/radio)
 * ESP32 (classic). Wi-Fi weasgley, MQTT quest-hub.local, OTA sh-radio / silent, автооткат.
 *
 * Пины:
 *   Динамик MAX98357A (I2S0): BCK=25, WS=26, DOUT=22
 *   Микрофон INMP441  (I2S1): BCK=32, WS=33, DIN=34, L/R → GND
 *
 * Что делает:
 *   - Голос с пульта (RadioMic) приходит по UDP :5005 (OPUS) → эффекты рации → динамик.
 *   - Микрофон → VOX: игроки громко говорят → state=ON (плитка в хабе, лампа на пульте).
 *     Пока играет динамик (и lock мс после) — VOX заблокирован, чтобы не слышать себя.
 *   - Микрофон → ws://<ip>/ws (PCM 16 бит, 16 кГц): кнопка "Слушать" в хабе.
 *     Хаб показывает её сам по топику .../listen — у любого устройства, которое его шлёт.
 *   - Открылась дверь (door/main OPEN, RFID RELAY3 open, выход exit=OPEN) →
 *     через 5 с жуткие помехи 5 с с затуханием. Каждый раз разные.
 *
 * Команды: quest/radio/radio/cmd (кнопки хаба) или Serial:
 *   NOISE, SPK+ SPK-, MIC+ MIC-, THR+ THR-, VOX,
 *   abs <dB>, margin <dB>, hyst <dB>, attack <кадры>, hang <мс>, lock <мс>, m (индикатор), help
 *   Все изменения сразу сохраняются в NVS.
 *
 * Пакет UDP: 'S' 'H' seq(2, LE) + OPUS-кадр 20 мс.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <esp_http_server.h>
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
#define DEVICE_TYPE  "radio"
#define DEVICE_NAME  "radio"
#define OTA_HOSTNAME "sh-radio"
#define TOPIC_BASE   "quest/" DEVICE_TYPE "/" DEVICE_NAME "/"

// ============ WiFi / MQTT ============
static const char*    WIFI_SSID     = "weasgley";
static const char*    WIFI_PASS     = "weasgley123";
static const char*    HUB_HOST      = "quest-hub.local";
static const uint16_t HUB_MQTT_PORT = 1883;

// ============ Двери → помехи ============
static const char* T_DOOR1 = "quest/door/main/state";   // ТВ: пароль → OPEN
static const char* T_BOX   = "quest/box/room1/info";    // RFID-бокс: "RELAY3 open"
static const char* T_TV    = "quest/main/room0/info";   // ТВ: "... exit=OPEN ..."

// ============ Пины ============
#define SPK_BCK_PIN   25
#define SPK_WS_PIN    26
#define SPK_DOUT_PIN  22
#define MIC_BCK_PIN   32
#define MIC_WS_PIN    33
#define MIC_DIN_PIN   34

// ============ Звук ============
#define UDP_PORT          5005
#define SAMPLE_RATE       16000
#define FRAME_MS          20
#define FRAME_SAMPLES     (SAMPLE_RATE / 1000 * FRAME_MS)   // 320
#define OPUS_MAX_PKT_SIZE 200
#define PREFILL_FRAMES    6        // ~120 мс буфер против рывков сети
#define PLC_MAX_FRAMES    3        // столько пропусков подряд "дорисовывает" OPUS

// Эффекты рации на голосе пульта
#define VOICE_GAIN        2.0f
#define HISS_AMP          500      // белый шум: 0=выкл, 300=тихо, 800=сильно
#define ECHO_DELAY_MS     50
#define ECHO_VOL          25       // эхо: 0=выкл, из 256
#define ECHO_SAMPLES      ((SAMPLE_RATE * ECHO_DELAY_MS) / 1000)

#define WS_MAX_CLIENTS    4

// ============ Настройки (NVS) ============
typedef struct {
  uint8_t  version;
  uint8_t  spkVol;        // 0..10, громкость динамика (5 = как было)
  uint8_t  micVol;        // 0..10, громкость прослушки (шаг 3 дБ, 5 = 0 дБ)
  uint8_t  voxOn;
  float    absDb;         // абсолютный порог VOX, dBFS
  float    marginDb;      // насколько громче фона
  float    hystDb;        // гистерезис удержания
  uint16_t attackFrames;  // кадров по 20 мс выше порога для включения
  uint16_t hangMs;        // удержание после затихания
  uint16_t lockMs;        // блокировка VOX после звука из динамика
  uint16_t doorDelayMs;   // дверь → помехи через
  uint16_t noiseMs;       // длительность помех
} Cfg;

static const Cfg CFG_DEFAULTS = { 1, 5, 5, 1, -30.0f, 12.0f, 6.0f, 3, 700, 500, 5000, 5000 };
static Cfg cfg = CFG_DEFAULTS;
static Preferences prefs;

// ============ Объекты ============
PicoMQTT::Client mqtt(HUB_HOST, HUB_MQTT_PORT, OTA_HOSTNAME);
static OpusDecoder*   decoder    = nullptr;
static QueueHandle_t  audioQueue = nullptr;   // OPUS-пакеты от пульта
static QueueHandle_t  webQueue   = nullptr;   // PCM-кадры для прослушки
static httpd_handle_t httpd      = nullptr;

typedef struct { uint8_t len; uint8_t data[OPUS_MAX_PKT_SIZE]; } OpusPkt;
typedef struct { int16_t data[FRAME_SAMPLES]; } PcmFrame;

// ============ Состояние (несколько задач) ============
static volatile bool     voxOpen      = false;
static volatile uint32_t lastAudioMs  = 0;      // последний звук в динамике / приём
static volatile float    lastLevelDb  = -100.0f;
static volatile float    floorDb      = -100.0f;
static volatile float    lastThrDb    = 0.0f;
static volatile bool     meterOn      = false;
static volatile bool     noiseRequest = false;
static volatile uint32_t rxPackets    = 0;
static volatile uint32_t rxLost       = 0;
static volatile uint32_t noiseAtMs    = 0;      // 0 = помехи не запланированы

static uint32_t rngState = 54321;
static inline uint32_t xrand() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return rngState;
}
static inline float frand() { return (int32_t)xrand() * (1.0f / 2147483648.0f); }   // -1..1
static inline float urand() { return (xrand() >> 8) * (1.0f / 16777216.0f); }       // 0..1

// ============================================================
//  Биквад (RBJ), используется в VOX и в помехах
// ============================================================
typedef struct { float b0, b1, b2, a1, a2, x1, x2, y1, y2; } Biquad;

static void biquadInit(Biquad& f, bool highpass, float fc, float q = 0.7071f) {
  float w  = 2.0f * PI * fc / SAMPLE_RATE;
  float c  = cosf(w);
  float al = sinf(w) / (2.0f * q);
  float a0 = 1.0f + al;
  if (highpass) { f.b0 = (1 + c) / 2; f.b1 = -(1 + c); f.b2 = (1 + c) / 2; }
  else          { f.b0 = (1 - c) / 2; f.b1 =   1 - c;  f.b2 = (1 - c) / 2; }
  f.a1 = -2 * c;
  f.a2 = 1 - al;
  f.b0 /= a0; f.b1 /= a0; f.b2 /= a0; f.a1 /= a0; f.a2 /= a0;
  f.x1 = f.x2 = f.y1 = f.y2 = 0;
}

static inline float biquadRun(Biquad& f, float x) {
  float y = f.b0 * x + f.b1 * f.x1 + f.b2 * f.x2 - f.a1 * f.y1 - f.a2 * f.y2;
  f.x2 = f.x1; f.x1 = x;
  f.y2 = f.y1; f.y1 = y;
  return y;
}

// ============================================================
//  Жуткие помехи: шипение с замираниями, треск, завывание,
//  свист "настройки на волну". Параметры случайные при каждом старте.
// ============================================================
struct Creepy {
  bool     active = false;
  uint32_t pos = 0, len = 0, fadeOut = 0;

  // шипение
  Biquad hissLp, hissHp;
  float  hissLevel, fadePh, fadeF;
  // треск
  float  crackRate, crEnv, crAmp, crDecay;
  // завывание: два расстроенных генератора с вибрато
  bool     howlOn;
  float    hPh1, hPh2, hFreq, hTarget, hDetune, vibPh, vibF, vibDepth, hAmp, hAmpTarget;
  uint32_t hNextChange;
  // свист настройки
  bool     sweepOn;
  uint32_t sAt, sLen;
  float    sPh, sFreq, sMul;
  // "радио" полоса на выходе
  Biquad outHp, outLp;

  void start(uint32_t ms) {
    rngState ^= esp_random();
    len     = (uint32_t)ms * SAMPLE_RATE / 1000;
    fadeOut = min<uint32_t>(len / 2, 2 * SAMPLE_RATE);   // плавное затухание до 2 с
    pos     = 0;

    biquadInit(hissLp, false, 1800 + 1500 * urand());
    biquadInit(hissHp, true,  200 + 300 * urand());
    hissLevel = 0.25f + 0.25f * urand();
    fadePh    = 0;
    fadeF     = 0.3f + 1.2f * urand();

    crackRate = (8 + 30 * urand()) / SAMPLE_RATE;
    crEnv = 0; crAmp = 0; crDecay = 0.9f;

    howlOn      = urand() < 0.8f;
    hPh1 = hPh2 = 0;
    hFreq       = 200 + 500 * urand();
    hTarget     = hFreq;
    hDetune     = 1.5f + 3.0f * urand();
    vibPh       = 0;
    vibF        = 4.5f + 3.0f * urand();
    vibDepth    = 0.015f + 0.03f * urand();
    hAmp        = 0;
    hAmpTarget  = 0.5f + 0.5f * urand();
    hNextChange = 0;

    sweepOn = urand() < 0.8f;
    sLen    = (uint32_t)((0.8f + 1.4f * urand()) * SAMPLE_RATE);
    sAt     = (uint32_t)((0.2f + 1.8f * urand()) * SAMPLE_RATE);
    float f0 = 400 + 2000 * urand(), f1 = 400 + 2000 * urand();
    sFreq   = f0;
    sMul    = powf(f1 / f0, 1.0f / sLen);
    sPh     = 0;

    biquadInit(outHp, true,  300);
    biquadInit(outLp, false, 3400);
    active = true;
  }

  // Один сэмпл в масштабе int16
  float next() {
    if (!active) return 0;
    const float dt = 1.0f / SAMPLE_RATE;

    // огибающая: вход 100 мс, выход — плавно (cos) за fadeOut
    float env = 1.0f;
    uint32_t fin = SAMPLE_RATE / 10;
    if (pos < fin) env = (float)pos / fin;
    if (pos + fadeOut > len) {
      float x = (float)(len - pos) / fadeOut;          // 1 → 0
      env *= 0.5f - 0.5f * cosf(PI * x);
    }

    // шипение с замираниями сигнала
    fadePh += 2 * PI * fadeF * dt;
    if (fadePh > 2 * PI) { fadePh -= 2 * PI; fadeF = 0.3f + 1.2f * urand(); }
    float fade = 0.35f + 0.65f * (0.5f + 0.5f * sinf(fadePh));
    float hiss = biquadRun(hissHp, biquadRun(hissLp, frand())) * hissLevel * fade * 2.0f;

    // треск: короткие щелчки и редкие "хрусты"
    if (urand() < crackRate) {
      crEnv = 1.0f;
      crAmp = 0.3f + 0.7f * urand();
      crDecay = (urand() < 0.15f) ? 0.995f : 0.9f;
    }
    float crack = frand() * crEnv * crAmp;
    crEnv *= crDecay;

    // завывание
    float howl = 0;
    if (howlOn) {
      if (pos >= hNextChange) {
        hTarget     = 180 + 720 * urand();
        hAmpTarget  = (urand() < 0.25f) ? 0.0f : 0.4f + 0.6f * urand();
        hNextChange = pos + (uint32_t)((0.4f + 0.9f * urand()) * SAMPLE_RATE);
      }
      hFreq += (hTarget - hFreq) * 0.0002f;
      hAmp  += (hAmpTarget - hAmp) * 0.0003f;
      vibPh += 2 * PI * vibF * dt;
      if (vibPh > 2 * PI) vibPh -= 2 * PI;
      float f = hFreq * (1.0f + vibDepth * sinf(vibPh));
      hPh1 += 2 * PI * f * dt;
      hPh2 += 2 * PI * (f + hDetune) * dt;
      if (hPh1 > 2 * PI) hPh1 -= 2 * PI;
      if (hPh2 > 2 * PI) hPh2 -= 2 * PI;
      howl = tanhf(1.5f * (sinf(hPh1) + 0.7f * sinf(hPh2))) * hAmp * 0.45f;
    }

    // свист настройки на волну
    float sweep = 0;
    if (sweepOn && pos >= sAt && pos < sAt + sLen) {
      float x = (float)(pos - sAt) / sLen;
      sPh += 2 * PI * sFreq * dt;
      if (sPh > 2 * PI) sPh -= 2 * PI;
      sFreq *= sMul;
      sweep = (sinf(sPh) + 0.2f * sinf(2 * sPh)) * sinf(PI * x) * 0.35f;
    }

    float s = hiss + crack * 0.7f + howl + sweep;
    s = biquadRun(outLp, biquadRun(outHp, s));

    if (++pos >= len) active = false;
    return s * env * 14000.0f;
  }
};

static Creepy creepy;

// ============================================================
//  Настройки
// ============================================================
static void cfgLoad() {
  prefs.begin("radio", true);
  if (prefs.getBytesLength("cfg") == sizeof(Cfg)) {
    Cfg c;
    prefs.getBytes("cfg", &c, sizeof(Cfg));
    if (c.version == CFG_DEFAULTS.version) cfg = c;
  }
  prefs.end();
}

static void cfgSave() {
  prefs.begin("radio", false);
  prefs.putBytes("cfg", &cfg, sizeof(Cfg));
  prefs.end();
}

static void cfgInfo(char* buf, size_t n) {
  snprintf(buf, n, "spk %u mic %u thr %.0f vox %s | L %.0f F %.0f",
           cfg.spkVol, cfg.micVol, cfg.absDb, cfg.voxOn ? "on" : "off",
           (float)lastLevelDb, (float)floorDb);
}

// ============================================================
//  UDP: голос с пульта
// ============================================================
void udpTask(void* arg) {
  int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  sockaddr_in a = {};
  a.sin_family      = AF_INET;
  a.sin_port        = htons(UDP_PORT);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (s < 0 || bind(s, (sockaddr*)&a, sizeof(a)) < 0) {
    Serial.println(F("[UDP] bind FAILED"));
    vTaskDelete(NULL);
  }
  Serial.printf("[UDP] listen :%d\n", UDP_PORT);

  static uint8_t buf[256];
  static OpusPkt pkt, dummy;
  bool     first   = true;
  uint16_t lastSeq = 0;

  for (;;) {
    int n = recvfrom(s, buf, sizeof(buf), 0, NULL, NULL);
    if (n < 5 || buf[0] != 'S' || buf[1] != 'H') continue;
    int len = n - 4;
    if (len > OPUS_MAX_PKT_SIZE) continue;

    uint16_t seq = buf[2] | (buf[3] << 8);
    if (!first) {
      uint16_t diff = seq - lastSeq;
      if (diff == 0 || diff > 0x8000) continue;     // дубль или старый пакет
      if (diff > 1) rxLost += diff - 1;
    }
    first   = false;
    lastSeq = seq;
    rxPackets++;
    lastAudioMs = millis();

    pkt.len = len;
    memcpy(pkt.data, buf + 4, len);
    if (xQueueSend(audioQueue, &pkt, 0) != pdTRUE) {   // полна — выбрасываем самый старый
      xQueueReceive(audioQueue, &dummy, 0);
      xQueueSend(audioQueue, &pkt, 0);
    }
  }
}

// ============================================================
//  ЯДРО 1: голос пульта + помехи → I2S0 (динамик)
// ============================================================
void playTask(void* arg) {
  static int16_t voice[FRAME_SAMPLES];
  static int16_t out[FRAME_SAMPLES];
  static int16_t echoBuf[ECHO_SAMPLES];
  int     echoPos = 0;
  bool    started = false;
  int     misses  = 0;
  OpusPkt pkt;

  for (;;) {
    if (noiseRequest) {
      noiseRequest = false;
      creepy.start(cfg.noiseMs);
      Serial.println(F("[NOISE] start"));
    }

    // ——— голос: ждём запас, потом по кадру, пропуски дорисовывает OPUS ———
    bool haveVoice = false;
    if (!started && uxQueueMessagesWaiting(audioQueue) >= PREFILL_FRAMES) {
      started = true;
      misses  = 0;
      Serial.println(F("[SPK] voice start"));
    }
    if (started) {
      int n = 0;
      if (xQueueReceive(audioQueue, &pkt, 0) == pdTRUE) {
        n = opus_decode(decoder, pkt.data, pkt.len, voice, FRAME_SAMPLES, 0);
        misses = 0;
      } else if (++misses <= PLC_MAX_FRAMES) {
        n = opus_decode(decoder, NULL, 0, voice, FRAME_SAMPLES, 0);
      } else {
        started = false;
        memset(echoBuf, 0, sizeof(echoBuf));
        echoPos = 0;
        Serial.println(F("[SPK] voice stop"));
      }
      haveVoice = (n == FRAME_SAMPLES);
    }

    // ——— микс: голос с эффектами + помехи, общая громкость ———
    float vol = cfg.spkVol / 5.0f;
    bool  noiseOn = creepy.active;
    for (int i = 0; i < FRAME_SAMPLES; i++) {
      float s = 0;
      if (haveVoice) {
        int32_t v = (int32_t)(voice[i] * VOICE_GAIN);
        v += (echoBuf[echoPos] * ECHO_VOL) >> 8;
        v += ((int32_t)(xrand() >> 16) - 32768) * HISS_AMP >> 15;
        if (v >  32767) v =  32767;
        if (v < -32768) v = -32768;
        echoBuf[echoPos] = (int16_t)v;
        echoPos = (echoPos + 1) % ECHO_SAMPLES;
        s = v;
      }
      if (noiseOn) s += creepy.next();
      s *= vol;
      if (s >  32767) s =  32767;
      if (s < -32768) s = -32768;
      out[i] = (int16_t)s;
    }
    if (haveVoice || noiseOn) lastAudioMs = millis();

    size_t w;
    i2s_write(I2S_NUM_0, out, sizeof(out), &w, portMAX_DELAY);   // темп задаёт DMA
  }
}

// ============================================================
//  ЯДРО 0: микрофон → VOX + прослушка
// ============================================================
void micTask(void* arg) {
  static int32_t raw[FRAME_SAMPLES];
  static PcmFrame web;
  Biquad hp, lp;
  biquadInit(hp, true,  300);    // уровень меряем в полосе голоса:
  biquadInit(lp, false, 3000);   // бас музыки не мешает
  bool     floorInit  = false;
  int      aboveCount = 0;
  uint32_t lastLoudMs = 0;
  float    dcX = 0, dcY = 0;

  for (;;) {
    size_t n = 0;
    i2s_read(I2S_NUM_1, raw, sizeof(raw), &n, portMAX_DELAY);
    int count = n / 4;
    if (count == 0) continue;
    if (count > FRAME_SAMPLES) count = FRAME_SAMPLES;

    float webGain = powf(10.0f, (cfg.micVol - 5) * 3.0f / 20.0f);
    float acc = 0;
    for (int i = 0; i < count; i++) {
      float s = (float)(raw[i] >> 11);
      if (s >  32767) s =  32767;
      if (s < -32768) s = -32768;
      float f = biquadRun(lp, biquadRun(hp, s));
      acc += f * f;

      // прослушка: без постоянной составляющей, со своей громкостью
      float y = s - dcX + 0.995f * dcY;
      dcX = s; dcY = y;
      y *= webGain;
      if (y >  32767) y =  32767;
      if (y < -32768) y = -32768;
      web.data[i] = (int16_t)y;
    }
    for (int i = count; i < FRAME_SAMPLES; i++) web.data[i] = 0;

    // слушает кто-то — отдаём кадр, не успевает — выбрасываем
    if (httpd) xQueueSend(webQueue, &web, 0);

    float    levelDb = 10.0f * log10f(acc / count / (32768.0f * 32768.0f) + 1e-12f);
    uint32_t now     = millis();
    bool     rxLock  = (now - lastAudioMs) < cfg.lockMs;

    // фон: вниз быстро, вверх медленно (~4 с); не учим на речи и на своём динамике
    if (!floorInit) {
      floorDb   = levelDb;
      floorInit = true;
    } else if (!voxOpen && !rxLock) {
      float k = (levelDb < floorDb) ? 0.1f : 0.005f;
      floorDb = floorDb + k * (levelDb - floorDb);
    }
    float thr = max(cfg.absDb, floorDb + cfg.marginDb);

    bool open = voxOpen;
    if (!cfg.voxOn || rxLock) {
      open       = false;
      aboveCount = 0;
    } else if (!open) {
      aboveCount = (levelDb > thr) ? aboveCount + 1 : 0;
      if (aboveCount >= cfg.attackFrames) {
        open       = true;
        lastLoudMs = now;
      }
    } else {
      if (levelDb > thr - cfg.hystDb)          lastLoudMs = now;
      else if (now - lastLoudMs > cfg.hangMs)  open = false;
    }
    if (open != voxOpen) {
      voxOpen = open;
      Serial.printf("[VOX] %s L=%.1f thr=%.1f floor=%.1f\n",
                    open ? "open " : "close", levelDb, thr, (float)floorDb);
    }
    lastLevelDb = levelDb;
    lastThrDb   = thr;
  }
}

// ============================================================
//  Прослушка: HTTP :80, websocket /ws
// ============================================================
static SemaphoreHandle_t wsLock;
static int wsFds[WS_MAX_CLIENTS];

static void wsAdd(int fd) {
  xSemaphoreTake(wsLock, portMAX_DELAY);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (wsFds[i] < 0) { wsFds[i] = fd; break; }
  xSemaphoreGive(wsLock);
}

static void wsRemove(int fd) {
  xSemaphoreTake(wsLock, portMAX_DELAY);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (wsFds[i] == fd) wsFds[i] = -1;
  xSemaphoreGive(wsLock);
}

static void httpClose(httpd_handle_t hd, int fd) {
  wsRemove(fd);
  close(fd);
}

static esp_err_t wsHandler(httpd_req_t* req) {
  if (req->method == HTTP_GET) {          // рукопожатие — новый слушатель
    wsAdd(httpd_req_to_sockfd(req));
    Serial.println(F("[WS] listener +1"));
    return ESP_OK;
  }
  // от браузера ничего не ждём — читаем и выбрасываем
  uint8_t tmp[64];
  httpd_ws_frame_t f = {};
  if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK) return ESP_FAIL;
  if (f.len && f.len <= sizeof(tmp)) {
    f.payload = tmp;
    httpd_ws_recv_frame(req, &f, f.len);
  }
  return ESP_OK;
}

static const char PAGE[] =
  "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
  "<title>" DEVICE_TYPE "/" DEVICE_NAME "</title><body style='font-family:sans-serif;background:#111;color:#eee'>"
  "<h3>" DEVICE_TYPE "/" DEVICE_NAME "</h3><button id=b style='font-size:20px'>Слушать</button>"
  "<script>var L=null;b.onclick=function(){if(L){L.ws.close();L.c.close();L=null;b.textContent='Слушать';return}"
  "var c=new(window.AudioContext||window.webkitAudioContext)({sampleRate:16000}),"
  "ws=new WebSocket('ws://'+location.host+'/ws'),n=0;ws.binaryType='arraybuffer';"
  "ws.onmessage=function(e){var p=new Int16Array(e.data),u=c.createBuffer(1,p.length,16000),d=u.getChannelData(0);"
  "for(var i=0;i<p.length;i++)d[i]=p[i]/32768;var s=c.createBufferSource();s.buffer=u;s.connect(c.destination);"
  "var t=c.currentTime;if(n<t||n>t+.5)n=t+.15;s.start(n);n+=u.duration};"
  "L={ws:ws,c:c};b.textContent='Стоп'}</script>";

static esp_err_t pageHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, sizeof(PAGE) - 1);
}

static void webStart() {
  for (int i = 0; i < WS_MAX_CLIENTS; i++) wsFds[i] = -1;
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port       = 80;
  c.max_open_sockets  = WS_MAX_CLIENTS + 2;
  c.lru_purge_enable  = true;
  c.send_wait_timeout = 1;
  c.close_fn          = httpClose;
  c.core_id           = 0;
  if (httpd_start(&httpd, &c) != ESP_OK) {
    Serial.println(F("[WEB] start FAILED"));
    httpd = nullptr;
    return;
  }
  httpd_uri_t page = {};
  page.uri = "/"; page.method = HTTP_GET; page.handler = pageHandler;
  httpd_register_uri_handler(httpd, &page);
  httpd_uri_t ws = {};
  ws.uri = "/ws"; ws.method = HTTP_GET; ws.handler = wsHandler; ws.is_websocket = true;
  httpd_register_uri_handler(httpd, &ws);
  Serial.println(F("[WEB] :80, ws /ws"));
}

// Рассылка кадров прослушки (по 2 кадра = 40 мс в пакете)
void wsTask(void* arg) {
  static PcmFrame f[2];
  for (;;) {
    xQueueReceive(webQueue, &f[0], portMAX_DELAY);
    if (xQueueReceive(webQueue, &f[1], pdMS_TO_TICKS(40)) != pdTRUE) continue;

    int fds[WS_MAX_CLIENTS];
    xSemaphoreTake(wsLock, portMAX_DELAY);
    memcpy(fds, wsFds, sizeof(fds));
    xSemaphoreGive(wsLock);

    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
      if (fds[i] < 0) continue;
      if (httpd_ws_get_fd_info(httpd, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET) {
        wsRemove(fds[i]);
        continue;
      }
      httpd_ws_frame_t fr = {};
      fr.final   = true;
      fr.type    = HTTPD_WS_TYPE_BINARY;
      fr.payload = (uint8_t*)f;
      fr.len     = sizeof(f);
      if (httpd_ws_send_frame_async(httpd, fds[i], &fr) != ESP_OK) {
        wsRemove(fds[i]);
        Serial.println(F("[WS] listener -1"));
      }
    }
  }
}

// ============================================================
//  I2S
// ============================================================
static void setupSpeaker() {
  i2s_config_t c = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate          = SAMPLE_RATE,
    .bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count        = 8,
    .dma_buf_len          = 256,
    .use_apll             = false,
    .tx_desc_auto_clear   = true,
    .fixed_mclk           = 0
  };
  i2s_pin_config_t p = {};
  p.bck_io_num   = SPK_BCK_PIN;
  p.ws_io_num    = SPK_WS_PIN;
  p.data_out_num = SPK_DOUT_PIN;
  p.data_in_num  = I2S_PIN_NO_CHANGE;
  p.mck_io_num   = I2S_PIN_NO_CHANGE;
  i2s_driver_install(I2S_NUM_0, &c, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &p);
  i2s_zero_dma_buffer(I2S_NUM_0);
}

static void setupMic() {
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
  p.bck_io_num   = MIC_BCK_PIN;
  p.ws_io_num    = MIC_WS_PIN;
  p.data_out_num = I2S_PIN_NO_CHANGE;
  p.data_in_num  = MIC_DIN_PIN;
  p.mck_io_num   = I2S_PIN_NO_CHANGE;
  i2s_driver_install(I2S_NUM_1, &c, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &p);
}

// ============================================================
//  MQTT
// ============================================================
static void publishInfo() {
  char buf[96];
  cfgInfo(buf, sizeof(buf));
  mqtt.publish(TOPIC_BASE "info", buf);
}

static void publishAddress() {
  String ip = WiFi.localIP().toString();
  mqtt.publish(TOPIC_BASE "ip", ip.c_str(), 0, true);
  mqtt.publish(TOPIC_BASE "listen", (String("ws://") + ip + "/ws").c_str(), 0, true);
}

static void publishButtons() {
  mqtt.publish(TOPIC_BASE "buttons",
    "Помехи:"     TOPIC_BASE "cmd:NOISE|"
    "Динамик +:"  TOPIC_BASE "cmd:SPK+|"
    "Динамик -:"  TOPIC_BASE "cmd:SPK-|"
    "Микрофон +:" TOPIC_BASE "cmd:MIC+|"
    "Микрофон -:" TOPIC_BASE "cmd:MIC-|"
    "Порог +:"    TOPIC_BASE "cmd:THR+|"
    "Порог -:"    TOPIC_BASE "cmd:THR-|"
    "VOX вкл/выкл:" TOPIC_BASE "cmd:VOX", 0, true);
}

static void printHelp() {
  Serial.println(F(
    "Команды (Serial или " TOPIC_BASE "cmd), всё сохраняется сразу:\n"
    "  NOISE          помехи сейчас\n"
    "  SPK+ / SPK-    громкость динамика (0..10)\n"
    "  MIC+ / MIC-    громкость прослушки (0..10, шаг 3 дБ)\n"
    "  THR+ / THR-    порог VOX ±3 дБ\n"
    "  VOX            VOX вкл/выкл\n"
    "  abs -30        порог VOX, dBFS\n"
    "  margin 12      насколько громче фона, дБ\n"
    "  hyst 6         гистерезис удержания, дБ\n"
    "  attack 3       кадров по 20 мс для включения\n"
    "  hang 700       удержание после затихания, мс\n"
    "  lock 500       блокировка VOX после динамика, мс\n"
    "  doordelay 5000 / noisems 5000   дверь → помехи\n"
    "  m              индикатор уровня вкл/выкл\n"
    "  defaults       заводские настройки"));
}

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  int sp = line.indexOf(' ');
  String cmd = (sp < 0) ? line : line.substring(0, sp);
  String arg = (sp < 0) ? String("") : line.substring(sp + 1);
  arg.trim();
  cmd.toUpperCase();
  bool hasArg = arg.length() > 0;

  if      (cmd == "HELP" || cmd == "?")    { printHelp(); return; }
  else if (cmd == "M")                      { meterOn = !meterOn; return; }
  else if (cmd == "NOISE")                  { noiseRequest = true; return; }
  else if (cmd == "SPK+")                   { if (cfg.spkVol < 10) cfg.spkVol++; }
  else if (cmd == "SPK-")                   { if (cfg.spkVol > 0)  cfg.spkVol--; }
  else if (cmd == "MIC+")                   { if (cfg.micVol < 10) cfg.micVol++; }
  else if (cmd == "MIC-")                   { if (cfg.micVol > 0)  cfg.micVol--; }
  else if (cmd == "THR+")                   cfg.absDb += 3;
  else if (cmd == "THR-")                   cfg.absDb -= 3;
  else if (cmd == "VOX")                    cfg.voxOn = !cfg.voxOn;
  else if (cmd == "ABS"       && hasArg)    cfg.absDb        = arg.toFloat();
  else if (cmd == "MARGIN"    && hasArg)    cfg.marginDb     = arg.toFloat();
  else if (cmd == "HYST"      && hasArg)    cfg.hystDb       = arg.toFloat();
  else if (cmd == "ATTACK"    && hasArg)    cfg.attackFrames = constrain(arg.toInt(), 1, 50);
  else if (cmd == "HANG"      && hasArg)    cfg.hangMs       = constrain(arg.toInt(), 0, 10000);
  else if (cmd == "LOCK"      && hasArg)    cfg.lockMs       = constrain(arg.toInt(), 0, 10000);
  else if (cmd == "DOORDELAY" && hasArg)    cfg.doorDelayMs  = constrain(arg.toInt(), 0, 60000);
  else if (cmd == "NOISEMS"   && hasArg)    cfg.noiseMs      = constrain(arg.toInt(), 500, 30000);
  else if (cmd == "DEFAULTS")               cfg = CFG_DEFAULTS;
  else { Serial.printf("? %s (help — список)\n", line.c_str()); return; }

  cfgSave();
  char buf[96];
  cfgInfo(buf, sizeof(buf));
  Serial.printf("[CFG] %s | margin %.0f hyst %.0f attack %u hang %u lock %u door %u/%u\n",
                buf, cfg.marginDb, cfg.hystDb, cfg.attackFrames, cfg.hangMs, cfg.lockMs,
                cfg.doorDelayMs, cfg.noiseMs);
  if (mqtt.connected()) publishInfo();
}

static void scheduleNoise(const char* why) {
  noiseAtMs = millis() + cfg.doorDelayMs;
  if (noiseAtMs == 0) noiseAtMs = 1;
  Serial.printf("[DOOR] %s → помехи через %u мс\n", why, cfg.doorDelayMs);
}

static void setupMqtt() {
  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { handleCommand(String(p)); });

  mqtt.subscribe(T_DOOR1, [](const char* t, const char* p) {
    if (strcasecmp(p, "OPEN") == 0) scheduleNoise("дверь 1 (ТВ)");
  });
  mqtt.subscribe(T_BOX, [](const char* t, const char* p) {
    if (strncmp(p, "RELAY3 open", 11) == 0) scheduleNoise("RFID-бокс RELAY3");
  });
  // Выход: ТВ шлёт info с "exit=CLOSED"/"exit=OPEN" — ловим переход в OPEN
  mqtt.subscribe(T_TV, [](const char* t, const char* p) {
    static int8_t prev = -1;
    int8_t now = strstr(p, "exit=OPEN") ? 1 : (strstr(p, "exit=CLOSED") ? 0 : -1);
    if (now < 0) return;
    if (prev == 0 && now == 1) scheduleNoise("выходная дверь");
    prev = now;
  });

  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    publishAddress();
    publishButtons();
    mqtt.publish(TOPIC_BASE "state", voxOpen ? "ON" : "OFF");
    publishInfo();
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

// ============================================================
void setup() {
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Silent Hill RADIO (" DEVICE_TYPE "/" DEVICE_NAME ") ==="));
  if (g_ota_pending) Serial.println(F("[OTA] новая прошивка, жду Wi-Fi и хаб для подтверждения"));

  cfgLoad();
  rngState ^= esp_random();

  audioQueue = xQueueCreate(50, sizeof(OpusPkt));     // ~1 с
  webQueue   = xQueueCreate(8, sizeof(PcmFrame));
  wsLock     = xSemaphoreCreateMutex();
  int err;
  decoder = opus_decoder_create(SAMPLE_RATE, 1, &err);
  if (!audioQueue || !webQueue || !wsLock || err != OPUS_OK) {
    Serial.printf("[INIT] FAILED (opus %d)\n", err);
    while (1) delay(1000);
  }

  // ПОРЯДОК: радио поднимается ДО I2S — калибровка PHY, поднятая после I2S, даёт фон
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                // без энергосбережения — иначе звук рвётся
  WiFi.setAutoReconnect(true);
  wifiBegin();
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  Serial.printf("[WiFi] %s %s rssi %d\n", WiFi.status() == WL_CONNECTED ? "OK" : "нет",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  setupSpeaker();
  setupMic();
  webStart();
  setupOta();
  setupMqtt();

  xTaskCreatePinnedToCore(udpTask,  "udp",  4096,  NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(micTask,  "mic",  8192,  NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(wsTask,   "ws",   4096,  NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(playTask, "play", 32768, NULL, 3, NULL, 1);

  printHelp();
  Serial.println(F("[READY]"));
}

void loop() {
  ArduinoOTA.handle();
  ota_confirm_or_rollback();
  mqtt.loop();
  wifiCheck();

  uint32_t now = millis();

  // дверь → помехи
  if (noiseAtMs && (int32_t)(now - noiseAtMs) >= 0) {
    noiseAtMs    = 0;
    noiseRequest = true;
  }

  // state: ON = игроки громко говорят. Сразу при смене + раз в 2 с (пульт по нему видит рацию)
  static bool     lastVox   = false;
  static uint32_t lastState = 0;
  if (voxOpen != lastVox || now - lastState >= 2000) {
    lastVox   = voxOpen;
    lastState = now;
    mqtt.publish(TOPIC_BASE "state", lastVox ? "ON" : "OFF");
  }

  static uint32_t lastSlow = 0;
  if (now - lastSlow >= 5000) {
    lastSlow = now;
    publishInfo();
    // rssi — доп. признак "жив и в сети" для хаба
    mqtt.publish(TOPIC_BASE "rssi", String(WiFi.RSSI()).c_str());
    static uint8_t n = 0;
    if (++n % 6 == 0) publishAddress();      // раз в 30 с: retained мог пропасть при рестарте хаба
    Serial.printf("RADIO: rx %u lost %u | vox %s L %.1f F %.1f T %.1f | wifi %d mqtt %d\n",
                  rxPackets, rxLost, voxOpen ? "ON" : "off",
                  (float)lastLevelDb, (float)floorDb, (float)lastThrDb,
                  WiFi.RSSI(), mqtt.connected());
    rxPackets = rxLost = 0;
  }

  // индикатор уровня для настройки
  static uint32_t lastMeter = 0;
  if (meterOn && now - lastMeter >= 100) {
    lastMeter = now;
    const int W = 40;
    const float LO = -70.0f, HI = 0.0f;
    int li = (int)((constrain((float)lastLevelDb, LO, HI) - LO) / (HI - LO) * W);
    int ti = (int)((constrain((float)lastThrDb,   LO, HI) - LO) / (HI - LO) * W);
    char bar[W + 2];
    for (int i = 0; i <= W; i++) bar[i] = (i < li) ? '#' : '.';
    bar[ti] = '|';
    bar[W + 1] = 0;
    Serial.printf("L=%6.1f F=%6.1f T=%6.1f [%s] %s\n", (float)lastLevelDb, (float)floorDb,
                  (float)lastThrDb, bar,
                  voxOpen ? "OPEN" : (now - lastAudioMs < cfg.lockMs) ? "lock" : "");
  }

  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleCommand(line); line = ""; }
    else if (line.length() < 64) line += c;
  }

  delay(5);
}

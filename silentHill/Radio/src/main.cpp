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
 *   - ВЫЗОВ ОПЕРАТОРА: игроки стучат по рации 3 раза (паузы до ~1.2 с) → state=ON
 *     (плитка в хабе, лампа на пульте мигает белым), рация тихо шипит белым шумом.
 *     Вызов снимает оператор: нажал кнопку пульта (UDP-голос или radio/mic/state=ON).
 *     Стук = пик >= 0 dBFS (голос тише, до -2) И "ядро" у пика <= 40 мс (голос 105+ мс);
 *     отголоски звона корпуса (первые 250 мс после удара) склеиваются с ударом.
 *     Шипение и голос оператора смешиваются — ничто ничего не блокирует.
 *   - VOX (громкий крик) больше ни на что не влияет — только индикатор уровня в Serial.
 *   - Микрофон → ws://<ip>/ws (PCM 16 бит, 16 кГц): кнопка "Слушать" в хабе.
 *     Хаб показывает её сам по топику .../listen — у любого устройства, которое его шлёт.
 *   - Открылась дверь (door/main OPEN, RFID RELAY3 open, выход exit=OPEN) →
 *     через 5 с жуткие помехи 5 с с затуханием. Каждый раз разные.
 *
 * Команды: quest/radio/radio/cmd (кнопки хаба) или Serial:
 *   NOISE, SPK+ SPK-, MIC+ MIC-, KNOCK+ KNOCK- (чувствительность стука ±3 дБ), CALL / HANGUP (тест),
 *   THR+ THR-, VOX,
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

#define NOISE_VOLUME      0.9f     // помехи: доля от максимума, не зависит от Spk+/-

// Вызов оператора стуком
#define CALL_HISS_AMP     1800     // шипение во время вызова (из 32768, ~-25 dBFS), умножается на Spk
#define KNOCK_BLOCK       80       // анализ стука блоками по 5 мс
// Замеры на стенде (2026-10-27, тестовый скетч): удар — пик +6..+24 dBFS, "ядро" (в пределах 10 дБ от пика) 10–30 мс;
// голос — пик -7..-2 dBFS, ядро 105–760 мс. Стук = пик >= knockAbs И ядро <= KNOCK_CORE_MS.
// Записи 2026-10-28 (сырой звук): речь+музыка рядом — пик до -1, взял/поставил корпус — до +9 (одиночные),
// стук +9..+24 → порог +6, на стенде аккуратный стук тоже звал → +12. Плюс ритм: 3 удара с ровными промежутками (KNOCK_RHYTHM).
#define KNOCK_CORE_MS     40       // ядро удара короче этого; длиннее — голос/музыка, сбрасывает серию
#define KNOCK_LONG_MS     400      // звук длиннее — принудительно закрываем событие и подстраиваем фон
#define KNOCK_ECHO_MS     250      // отголоски звона корпуса: звук в первые 250 мс после начала удара — тот же удар
#define KNOCK_EV_BLOCKS   (KNOCK_LONG_MS / 5 + 1)
#define KNOCK_MAX_GAP_MS  1500     // дальше — серия начинается заново
#define KNOCK_RHYTHM      0.5f     // промежутки в серии отличаются не больше чем на 50% от большего
#define KNOCK_CAL_MS      10000    // калибровка: столько слушаем удары
#define KNOCK_CAL_MARGIN  6.0f     // порог = слабый удар калибровки (20-й процентиль) минус столько дБ
#define KNOCK_COUNT       3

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

static const Cfg CFG_DEFAULTS = { 1, 5, 5, 1, -18.0f, 12.0f, 6.0f, 8, 700, 500, 5000, 5000 };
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
static volatile bool     callActive   = false;  // вызов оператора идёт
static volatile uint8_t  knockSeq     = 0;      // стуков в текущей серии
static volatile float    knockBgDb    = -100.0f;
static float             knockDb      = 20.0f;  // начало удара: громче фона на столько дБ
static float             knockAbs     = 12.0f;  // пик удара не тише этого, dBFS (NVS "kth", калибруется KNOCKCAL)
static volatile uint32_t calUntil     = 0;      // калибровка идёт до этого millis(), 0 = нет
static volatile uint8_t  calN         = 0;      // ударов записано
static float             calPeaks[16];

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

// Полосовой (постоянный пик 0 дБ) — только коэффициенты, состояние не трогаем
static void biquadSetBandpass(Biquad& f, float fc, float q) {
  float w  = 2.0f * PI * fc / SAMPLE_RATE;
  float c  = cosf(w);
  float al = sinf(w) / (2.0f * q);
  float a0 = 1.0f + al;
  f.b0 = al / a0; f.b1 = 0; f.b2 = -al / a0;
  f.a1 = -2 * c / a0;
  f.a2 = (1 - al) / a0;
}

// ============================================================
//  Жуткие помехи: эфир (шипение, треск, гул, цифровые развалы) +
//  1–3 человеческих крика, рвано прорывающихся сквозь эфир.
//  Всё через перегруз. Параметры случайные при каждом старте.
// ============================================================

// Форманты гласных крика: А, Э, О, "а-э"
static const float VOWELS[4][3] = {
  { 1000, 1500, 2700 },
  {  750, 1900, 2700 },
  {  700, 1100, 2600 },
  {  900, 1700, 2800 },
};

struct Scream {
  bool     on;
  uint32_t at, len;
  float    f0, ph, vibPh, vibF, vibD, jit, shimmer, rough, drive, level;
  float    sylPh, sylF, sylD, brk, brkTarget;   // надрыв "АаААа" и срывы голоса
  uint32_t brkNext;
  bool     oddCycle;
  int      vFrom, vTo;
  Biquad   fm[3];
  float    gate, gateTarget;
  uint32_t gateNext;

  void init(uint32_t start, uint32_t total) {
    on    = true;
    at    = start;
    len   = (uint32_t)((0.5f + 1.2f * urand()) * SAMPLE_RATE);
    if (at + len > total) len = total > at ? total - at : 0;
    f0    = 600 + 500 * urand();
    ph = vibPh = jit = 0;
    vibF  = 5.5f + 4.0f * urand();
    vibD  = 0.02f + 0.05f * urand();
    shimmer  = 1;
    rough    = 0.3f + 0.6f * urand();          // "хрип": неровные периоды
    drive    = 5.0f + 6.0f * urand();
    sylPh = 0;
    sylF  = 3.0f + 3.0f * urand();
    sylD  = 0.08f + 0.1f * urand();
    brk = 1; brkTarget = 1; brkNext = 0;
    level    = 0.6f + 0.4f * urand();
    oddCycle = false;
    vFrom = (xrand() & 1) ? 0 : 3;              // "А" или "а-э"
    vTo   = (xrand() & 1) ? 0 : 3;
    for (int i = 0; i < 3; i++) { biquadInit(fm[i], false, 1000); }
    gate = 0; gateTarget = 1; gateNext = 0;
  }

  float next(uint32_t pos) {
    if (!on || pos < at) return 0;
    uint32_t t = pos - at;
    if (t >= len) { on = false; return 0; }
    float x = (float)t / len;
    const float dt = 1.0f / SAMPLE_RATE;

    // контур высоты: взлёт → держит → срывается вниз
    float pm;
    if (x < 0.2f)      pm = 0.8f + 0.35f * (x / 0.2f);
    else if (x < 0.7f) pm = 1.15f - 0.1f * ((x - 0.2f) / 0.5f);
    else               pm = 1.05f - 0.45f * ((x - 0.7f) / 0.3f);

    vibPh += 2 * PI * vibF * dt;
    if (vibPh > 2 * PI) vibPh -= 2 * PI;
    jit += (frand() * 0.04f - jit) * 0.02f;

    // надрыв: голос качается волнами + резкие срывы вверх
    sylPh += 2 * PI * sylF * dt;
    if (sylPh > 2 * PI) { sylPh -= 2 * PI; sylF = 3.0f + 3.0f * urand(); }
    float syl = sinf(sylPh);
    if (t >= brkNext) {
      brkTarget = (urand() < 0.3f) ? 1.25f + 0.25f * urand() : 1.0f;
      brkNext   = t + (uint32_t)((0.05f + 0.15f * urand()) * SAMPLE_RATE);
    }
    brk += (brkTarget - brk) * 0.004f;

    float f = f0 * pm * brk * (1 + sylD * syl) * (1 + vibD * sinf(vibPh)) * (1 + jit);

    // источник: пила с неровными периодами + придыхание
    ph += f * dt;
    if (ph >= 1) {
      ph -= 1;
      oddCycle = !oddCycle;
      shimmer  = (oddCycle ? 1.0f - rough : 1.0f) * (0.7f + 0.3f * urand());
    }
    float src = (2 * ph - 1) * shimmer + frand() * 0.35f;

    // форманты, плавно перетекают из одной гласной в другую
    if ((t & 63) == 0) {
      float lift = 1.1f + 0.3f * (pm * brk - 1); // выше крик — выше форманты
      static const float Q[3] = { 4, 7, 9 };
      for (int i = 0; i < 3; i++) {
        float fc = (VOWELS[vFrom][i] + (VOWELS[vTo][i] - VOWELS[vFrom][i]) * x) * lift;
        biquadSetBandpass(fm[i], fc, Q[i]);
      }
    }
    float v = biquadRun(fm[0], src) + 0.8f * biquadRun(fm[1], src) + 0.5f * biquadRun(fm[2], src);

    // огибающая
    float env = 1;
    uint32_t att = SAMPLE_RATE / 25, rel = SAMPLE_RATE / 5;
    if (t < att)       env = (float)t / att;
    if (t + rel > len) env *= (float)(len - t) / rel;

    // прорыв сквозь эфир: рваные куски 25–180 мс
    if (t >= gateNext) {
      gateTarget = (urand() < 0.72f) ? 1.0f : 0.03f;
      gateNext   = t + (uint32_t)((0.025f + 0.155f * urand()) * SAMPLE_RATE);
    }
    gate += (gateTarget - gate) * 0.01f;

    float amp = 0.65f + 0.35f * syl;
    return tanhf(v * drive) * env * gate * level * amp;
  }
};

// Скрежет "пенопластом по стеклу": высокий, рывками, с дрожанием трения
struct Screech {
  bool     on;
  uint32_t at, len, jumpAt;
  float    f, fTarget, ph, chatPh, chatF, chat, drive, level;
  Biquad   bp;

  void init(uint32_t start, uint32_t total) {
    on    = true;
    at    = start;
    len   = (uint32_t)((0.4f + 1.1f * urand()) * SAMPLE_RATE);
    if (at + len > total) len = total > at ? total - at : 0;
    f     = 2200 + 3300 * urand();
    fTarget = f;
    jumpAt = 0;
    ph = chatPh = 0;
    chatF = 15 + 40 * urand();
    chat  = 1;
    drive = 3.0f + 4.0f * urand();
    level = 0.5f + 0.4f * urand();
    biquadInit(bp, false, 1000);
  }

  float next(uint32_t pos) {
    if (!on || pos < at) return 0;
    uint32_t t = pos - at;
    if (t >= len) { on = false; return 0; }
    const float dt = 1.0f / SAMPLE_RATE;

    // рывки высоты
    if (t >= jumpAt) {
      fTarget = 2200 + 3300 * urand();
      jumpAt  = t + (uint32_t)((0.03f + 0.1f * urand()) * SAMPLE_RATE);
    }
    f += (fTarget - f) * 0.003f;
    if ((t & 31) == 0) biquadSetBandpass(bp, f, 12);

    // дрожание трения: залипает и срывается
    chatPh += chatF * dt;
    if (chatPh >= 1) { chatPh -= 1; chatF = 15 + 40 * urand(); }
    float target = (chatPh < 0.6f) ? 1.0f : 0.15f;
    chat += (target - chat) * 0.02f;

    ph += f * dt;
    if (ph >= 1) ph -= 1;
    float src = (2 * ph - 1) * 0.6f + biquadRun(bp, frand()) * 3.0f;

    float env = 1;
    uint32_t att = SAMPLE_RATE / 50, rel = SAMPLE_RATE / 8;
    if (t < att)       env = (float)t / att;
    if (t + rel > len) env *= (float)(len - t) / rel;

    return tanhf(src * drive) * chat * env * level;
  }
};

struct Creepy {
  bool     active = false;
  uint32_t pos = 0, len = 0, fadeOut = 0;

  // эфир
  Biquad hissLp, hissHp;
  float  hissLevel, fadePh, fadeF;
  float  crackRate, crEnv, crAmp, crDecay;
  // гул
  float  rumLp, rumPh, rumF, swellPh, swellF, rumLevel;
  // цифровые развалы
  bool     crushOn;
  uint32_t crushNext;
  int      crushHold, crushCnt;
  float    crushVal, crushStep;
  // свист настройки
  bool     sweepOn;
  uint32_t sAt, sLen;
  float    sPh, sFreq, sMul;
  // крики и скрежет
  Scream   sc[3];
  Screech  sq[2];
  // выход
  Biquad outHp, outLp;
  float  masterDrive;

  void start(uint32_t ms) {
    rngState ^= esp_random();
    len     = (uint32_t)ms * SAMPLE_RATE / 1000;
    fadeOut = min<uint32_t>(len / 2, 2 * SAMPLE_RATE);   // плавное затухание до 2 с
    pos     = 0;

    biquadInit(hissLp, false, 4000 + 2500 * urand());
    biquadInit(hissHp, true,  500 + 500 * urand());
    hissLevel = 0.35f + 0.25f * urand();
    fadePh    = 0;
    fadeF     = 0.3f + 1.2f * urand();
    crackRate = (15 + 35 * urand()) / SAMPLE_RATE;
    crEnv = 0; crAmp = 0; crDecay = 0.9f;

    rumLp = 0; rumPh = 0;
    rumF     = 55 + 50 * urand();
    swellPh  = 0;
    swellF   = 0.2f + 0.4f * urand();
    rumLevel = 0.1f + 0.15f * urand();

    crushOn = false; crushNext = 0; crushCnt = 0; crushVal = 0;
    crushHold = 2; crushStep = 0.1f;

    sweepOn = urand() < 0.4f;
    sLen    = (uint32_t)((0.4f + 0.8f * urand()) * SAMPLE_RATE);
    sAt     = (uint32_t)(urand() * (len > sLen ? len - sLen : 0));
    float f0 = 500 + 2000 * urand(), f1 = 500 + 2000 * urand();
    sFreq   = f0;
    sMul    = powf(f1 / f0, 1.0f / sLen);
    sPh     = 0;

    // что выпало: крик, скрежет или оба. Первое — через 0.2–1.2 с, остальное где попало
    for (int i = 0; i < 3; i++) sc[i].on = false;
    for (int i = 0; i < 2; i++) sq[i].on = false;
    uint32_t r = xrand() % 3;                     // 0 = крики, 1 = скрежет, 2 = оба
    int nSc = (r == 1) ? 0 : 1 + xrand() % 3;
    int nSq = (r == 0) ? 0 : 1 + xrand() % 2;
    bool first = true;
    for (int i = 0; i < nSc; i++) {
      uint32_t at = first ? (uint32_t)((0.2f + 1.0f * urand()) * SAMPLE_RATE)
                          : (uint32_t)(urand() * len * 0.8f);
      sc[i].init(at, len);
      first = false;
    }
    for (int i = 0; i < nSq; i++) {
      uint32_t at = first ? (uint32_t)((0.2f + 1.0f * urand()) * SAMPLE_RATE)
                          : (uint32_t)(urand() * len * 0.8f);
      sq[i].init(at, len);
      first = false;
    }

    biquadInit(outHp, true,  400);
    biquadInit(outLp, false, 6500);
    masterDrive = 2.0f + 1.5f * urand();
    active = true;
  }

  // Один сэмпл в масштабе int16
  float next() {
    if (!active) return 0;
    const float dt = 1.0f / SAMPLE_RATE;

    // огибающая: вход 60 мс, выход — плавно (cos) за fadeOut
    float env = 1.0f;
    uint32_t fin = SAMPLE_RATE * 6 / 100;
    if (pos < fin) env = (float)pos / fin;
    if (pos + fadeOut > len) {
      float x = (float)(len - pos) / fadeOut;          // 1 → 0
      env *= 0.5f - 0.5f * cosf(PI * x);
    }

    // шипение с замираниями
    fadePh += 2 * PI * fadeF * dt;
    if (fadePh > 2 * PI) { fadePh -= 2 * PI; fadeF = 0.3f + 1.2f * urand(); }
    float fade = 0.4f + 0.6f * (0.5f + 0.5f * sinf(fadePh));
    float hiss = biquadRun(hissHp, biquadRun(hissLp, frand())) * hissLevel * fade * 2.0f;

    // треск: щелчки и "хрусты"
    if (urand() < crackRate) {
      crEnv   = 1.0f;
      crAmp   = 0.4f + 0.6f * urand();
      crDecay = (urand() < 0.2f) ? 0.996f : 0.9f;
    }
    float crack = frand() * crEnv * crAmp;
    crEnv *= crDecay;

    // низкий перегруженный гул, накатывает волнами
    rumLp += (frand() - rumLp) * 0.06f;
    rumPh += rumF * dt;
    if (rumPh >= 1) rumPh -= 1;
    swellPh += 2 * PI * swellF * dt;
    if (swellPh > 2 * PI) swellPh -= 2 * PI;
    float rumble = tanhf(3.0f * (rumLp * 4.0f + 0.6f * (2 * rumPh - 1))) *
                   rumLevel * (0.3f + 0.7f * (0.5f + 0.5f * sinf(swellPh)));

    // свист настройки (грязный, почти квадрат)
    float sweep = 0;
    if (sweepOn && pos >= sAt && pos < sAt + sLen) {
      float x = (float)(pos - sAt) / sLen;
      sPh += 2 * PI * sFreq * dt;
      if (sPh > 2 * PI) sPh -= 2 * PI;
      sFreq *= sMul;
      sweep = tanhf(3.0f * sinf(sPh)) * sinf(PI * x) * 0.3f;
    }

    // крики и скрежет
    float scream = 0;
    for (int i = 0; i < 3; i++) scream += sc[i].next(pos);
    for (int i = 0; i < 2; i++) scream += sq[i].next(pos);

    float s = hiss * 0.7f + crack * 0.9f + rumble + sweep + scream * 1.2f;

    // цифровые развалы: куски с огрублением сэмплов
    if (pos >= crushNext) {
      crushOn   = urand() < 0.35f;
      crushHold = 2 + xrand() % 6;
      crushStep = 0.06f + 0.12f * urand();
      crushNext = pos + (uint32_t)((0.04f + 0.3f * urand()) * SAMPLE_RATE);
    }
    if (crushOn) {
      if (crushCnt-- <= 0) {
        crushCnt = crushHold;
        crushVal = roundf(s / crushStep) * crushStep;
      }
      s = crushVal;
    }

    // "радио" полоса и перегруз на выходе
    s = biquadRun(outLp, biquadRun(outHp, s));
    s = tanhf(s * masterDrive);

    if (++pos >= len) active = false;
    return s * env * 32767.0f;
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
  knockAbs = prefs.getFloat("kth", knockAbs);     // "kth": старый "kpk"=0 стоял вровень с громкой речью
  prefs.end();
}

static void cfgSave() {
  prefs.begin("radio", false);
  prefs.putBytes("cfg", &cfg, sizeof(Cfg));
  prefs.putFloat("kth", knockAbs);
  prefs.end();
}

static void cfgInfo(char* buf, size_t n) {
  if (calUntil) {
    snprintf(buf, n, "CAL knock now! %us left | hits %u", (unsigned)((calUntil - millis()) / 1000), (unsigned)calN);
    return;
  }
  snprintf(buf, n, "%s spk %u mic %u knock %.0f | k%u bg %.0f",
           callActive ? "CALL" : "idle", cfg.spkVol, cfg.micVol, knockAbs,
           (unsigned)knockSeq, (float)knockBgDb);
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
    if (callActive) {                                // оператор нажал кнопку и говорит — вызов снят
      callActive = false;
      Serial.println(F("[CALL] снят: голос оператора"));
    }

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
    bool  hissOn  = callActive;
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
      s *= vol;
      if (hissOn)  s += (float)((int32_t)(xrand() >> 16) - 32768) * (CALL_HISS_AMP / 32768.0f) * vol;   // вызов: тихое шипение
      if (noiseOn) s += creepy.next() * NOISE_VOLUME;   // помехи — всегда на своей громкости
      if (s >  32767) s =  32767;
      if (s < -32768) s = -32768;
      out[i] = (int16_t)s;
    }
    if (haveVoice || noiseOn || hissOn) lastAudioMs = millis();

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
  // стук: блоки по 5 мс, полоса выше 300 Гц (бас музыки не мешает)
  Biquad   khp;
  biquadInit(khp, true, 300);
  bool     kInit = false, kEv = false;
  int      kEvBlocks = 0, kBlk = 0;
  float    kPeak = -100, kAcc = 0;
  float    kEvE[KNOCK_EV_BLOCKS];          // уровни блоков текущего звука — для длины "ядра"
  uint32_t kLastKnock = 0, kHitStart = 0;  // начало последнего удара — от него отсчитываем отголоски
  uint32_t kPrevGap = 0;                   // промежуток между предыдущими ударами серии — для ритма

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

      // ——— стук ——— (сигнал без обрезки: удар бывает громче полной шкалы)
      float kf = biquadRun(khp, (float)(raw[i] >> 11));
      kAcc += kf * kf;
      if (++kBlk == KNOCK_BLOCK) {
        float    e   = 10.0f * log10f(kAcc / KNOCK_BLOCK / (32768.0f * 32768.0f) + 1e-12f);
        uint32_t t   = millis();
        bool     own = callActive || (t - lastAudioMs) < cfg.lockMs;   // свой динамик / вызов уже идёт
        kAcc = 0;
        kBlk = 0;
        if (!kInit) { knockBgDb = e; kInit = true; }
        if (own) {
          kEv = false;
        } else if (!kEv) {
          if (e > knockBgDb + knockDb) {
            kEv = true; kEvBlocks = 0; kPeak = e;
            kEvE[kEvBlocks++] = e;
          } else {
            float k = (e < knockBgDb) ? 0.05f : 0.003f;          // фон: вниз быстро, вверх ~2 с
            knockBgDb = knockBgDb + k * (e - knockBgDb);
          }
        } else {
          if (kEvBlocks < KNOCK_EV_BLOCKS) kEvE[kEvBlocks++] = e;
          if (e > kPeak) kPeak = e;
          bool ended = e < kPeak - 25.0f || e < knockBgDb + 6.0f;
          if (ended || kEvBlocks >= KNOCK_EV_BLOCKS) {
            kEv = false;
            int core = 0;                                          // сколько блоков держится у пика
            for (int j = 0; j < kEvBlocks; j++) if (kEvE[j] > kPeak - 10.0f) core++;
            uint32_t coreMs = core * 5, startMs = t - kEvBlocks * 5;
            bool echo = kHitStart && startMs - kHitStart < KNOCK_ECHO_MS;
            if (!ended) knockBgDb = e - 6.0f;                      // очень долгий звук — фон подтягиваем
            if (calUntil) {                                        // калибровка: записываем удары (без отголосков)
              if (!echo && kPeak > knockBgDb + 20.0f && coreMs <= KNOCK_CORE_MS) {
                kHitStart = startMs;
                if (calN < 16) calPeaks[calN++] = kPeak;
                Serial.printf("[KCAL] удар %u: пик %.0f, ядро %u мс\n", (unsigned)calN, kPeak, (unsigned)coreMs);
              }
            } else if (echo) {
              // звон корпуса после удара — не новый удар
            } else if (kPeak < knockAbs) {
              // тише удара — голос/комната, не считаем и не сбрасываем
            } else if (coreMs > KNOCK_CORE_MS) {
              if (knockSeq) Serial.printf("[KNOCK] громкий длинный звук (ядро %u мс) — серия сброшена\n", (unsigned)coreMs);
              knockSeq = 0;
            } else {
              uint32_t gap = startMs - kLastKnock;
              if (knockSeq == 0 || gap > KNOCK_MAX_GAP_MS) {
                knockSeq = 1;
              } else if (knockSeq >= 2 && fabsf((float)gap - kPrevGap) > KNOCK_RHYTHM * max(gap, kPrevGap)) {
                Serial.printf("[KNOCK] не в ритм (%u / %u мс) — серия с прошлого удара\n", (unsigned)kPrevGap, (unsigned)gap);
                knockSeq = 2;                                      // прошлый удар + этот — новая серия
              } else {
                knockSeq++;
              }
              kPrevGap   = gap;
              kLastKnock = startMs;
              kHitStart  = startMs;
              Serial.printf("[KNOCK] %u/%d пик %.0f ядро %u мс фон %.0f\n", (unsigned)knockSeq, KNOCK_COUNT,
                            kPeak, (unsigned)coreMs, (float)knockBgDb);
              if (knockSeq >= KNOCK_COUNT) {
                knockSeq   = 0;
                callActive = true;
                Serial.println(F("[CALL] ВЫЗОВ ОПЕРАТОРА"));
              }
            }
          }
        }
      }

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
    "Noise:" TOPIC_BASE "cmd:NOISE|"
    "Spk+:"  TOPIC_BASE "cmd:SPK+|"
    "Spk-:"  TOPIC_BASE "cmd:SPK-|"
    "Mic+:"  TOPIC_BASE "cmd:MIC+|"
    "Mic-:"  TOPIC_BASE "cmd:MIC-", 0, true);   // калибровка стука — командой KNOCKCAL (Serial/cmd)
}

static void printHelp() {
  Serial.println(F(
    "Команды (Serial или " TOPIC_BASE "cmd), всё сохраняется сразу:\n"
    "  NOISE          помехи сейчас\n"
    "  REBOOT         перезагрузка\n"
    "  SPK+ / SPK-    громкость динамика (0..10)\n"
    "  MIC+ / MIC-    громкость прослушки (0..10, шаг 3 дБ)\n"
    "  KNOCKCAL       калибровка: 10 с стучать по рации, порог встанет сам\n"
    "  KNOCK+/KNOCK-  порог громкости удара ∓3 дБ, knock 0 — точно (dBFS)\n"
    "  CALL / HANGUP  вызов вручную / снять\n"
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
  else if (cmd == "REBOOT")                 { Serial.println(F("[CMD] reboot")); delay(200); ESP.restart(); }
  else if (cmd == "SPK+")                   { if (cfg.spkVol < 10) cfg.spkVol++; }
  else if (cmd == "SPK-")                   { if (cfg.spkVol > 0)  cfg.spkVol--; }
  else if (cmd == "MIC+")                   { if (cfg.micVol < 10) cfg.micVol++; }
  else if (cmd == "MIC-")                   { if (cfg.micVol > 0)  cfg.micVol--; }
  else if (cmd == "KNOCK+")                 knockAbs = max(-30.0f, knockAbs - 3);   // + = чувствительнее
  else if (cmd == "KNOCK-")                 knockAbs = min(30.0f,  knockAbs + 3);
  else if (cmd == "KNOCK"     && hasArg)    knockAbs = constrain(arg.toFloat(), -30.0f, 30.0f);
  else if (cmd == "KNOCKCAL") {
    calN = 0;
    knockSeq = 0;
    calUntil = millis() + KNOCK_CAL_MS;
    if (calUntil == 0) calUntil = 1;
    Serial.println(F("[KCAL] стучите по рации 10 с"));
    if (mqtt.connected()) publishInfo();
    return;
  }
  else if (cmd == "CALL")                   { callActive = true;  Serial.println(F("[CALL] вручную")); return; }
  else if (cmd == "HANGUP")                 { callActive = false; Serial.println(F("[CALL] снят вручную")); return; }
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

// Каждая дверь даёт помехи один раз; повторные сообщения той же двери
// в течение DOOR_COOLDOWN_MS игнорируются (защита от "зависших" помех)
#define DOOR_COOLDOWN_MS 60000UL
enum { DOOR_TV = 0, DOOR_BOX, DOOR_EXIT, DOOR_COUNT };

static void scheduleNoise(int door, const char* why) {
  static uint32_t lastMs[DOOR_COUNT] = {0};
  uint32_t now = millis();
  if (lastMs[door] && now - lastMs[door] < DOOR_COOLDOWN_MS) {
    Serial.printf("[DOOR] %s — повтор, игнорирую\n", why);
    return;
  }
  lastMs[door] = now;
  noiseAtMs = now + cfg.doorDelayMs;
  if (noiseAtMs == 0) noiseAtMs = 1;
  Serial.printf("[DOOR] %s → помехи через %u мс\n", why, cfg.doorDelayMs);
}

static void setupMqtt() {
  mqtt.subscribe(TOPIC_BASE "cmd", [](const char* t, const char* p) { handleCommand(String(p)); });
  // оператор нажал кнопку пульта — вызов снят (дублирует снятие по UDP-голосу)
  mqtt.subscribe("quest/radio/mic/state", [](const char* t, const char* p) {
    if (callActive && strcasecmp(p, "ON") == 0) {
      callActive = false;
      Serial.println(F("[CALL] снят: кнопка оператора"));
    }
  });

  mqtt.subscribe(T_DOOR1, [](const char* t, const char* p) {
    if (strcasecmp(p, "OPEN") == 0) scheduleNoise(DOOR_TV, "дверь 1 (ТВ)");
  });
  // Бокс шлёт "RELAY3 open" один раз, а потом каждые 5 с "RELAY3 open, closing in Ns" —
  // реагируем только на точное первое сообщение
  mqtt.subscribe(T_BOX, [](const char* t, const char* p) {
    if (strcmp(p, "RELAY3 open") == 0) scheduleNoise(DOOR_BOX, "RFID-бокс RELAY3");
  });
  // Выход: ТВ шлёт info с "exit=CLOSED"/"exit=OPEN" — ловим переход в OPEN
  mqtt.subscribe(T_TV, [](const char* t, const char* p) {
    static int8_t prev = -1;
    int8_t now = strstr(p, "exit=OPEN") ? 1 : (strstr(p, "exit=CLOSED") ? 0 : -1);
    if (now < 0) return;
    if (prev == 0 && now == 1) scheduleNoise(DOOR_EXIT, "выходная дверь");
    prev = now;
  });

  mqtt.connected_callback = []() {
    Serial.println(F("[MQTT] connected"));
    publishAddress();
    publishButtons();
    mqtt.publish(TOPIC_BASE "state", callActive ? "ON" : "OFF");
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
//  Wi-Fi: переход на точку сильнее
//  ESP сама не уходит со своей точки, пока связь не оборвётся. Если сигнал
//  слабый (≤ ROAM_WEAK_DBM) и ROAM_STABLE_MS почти не меняется — рацию положили,
//  она стоит на месте. Тогда сканируем эфир и переходим на другую точку,
//  если та сильнее хотя бы на ROAM_BETTER_DB. Не чаще раза в ROAM_COOLDOWN_MS.
// ============================================================
#define ROAM_WEAK_DBM     -85
#define ROAM_STABLE_MS    20000UL
#define ROAM_STABLE_DB    6          // разброс rssi за окно: меньше — стоит на месте
#define ROAM_BETTER_DB    8
#define ROAM_COOLDOWN_MS  120000UL

static void roamCheck() {
  static int      rmin = 0, rmax = 0;
  static uint32_t winStart = 0, lastSample = 0, lastScan = 0;
  static bool     scanning = false;
  uint32_t now = millis();

  if (scanning) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    scanning = false;
    winStart = 0;
    if (n < 0) return;

    int     cur = WiFi.RSSI();
    uint8_t curB[6];
    memcpy(curB, WiFi.BSSID(), 6);
    int best = -1, bestR = -127;
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i) != WIFI_SSID) continue;
      if (memcmp(WiFi.BSSID(i), curB, 6) == 0) continue;
      if (WiFi.RSSI(i) > bestR) { bestR = WiFi.RSSI(i); best = i; }
    }
    if (best >= 0 && bestR >= cur + ROAM_BETTER_DB) {
      uint8_t b[6];
      memcpy(b, WiFi.BSSID(best), 6);
      int ch = WiFi.channel(best);
      Serial.printf("[ROAM] перехожу: %s %d dBm → %s %d dBm (канал %d)\n",
                    WiFi.BSSIDstr().c_str(), cur, WiFi.BSSIDstr(best).c_str(), bestR, ch);
      WiFi.scanDelete();
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS, ch, b);   // если эта точка пропадёт — wifiCheck вернёт обычный поиск
    } else {
      Serial.printf("[ROAM] точки сильнее нет (сейчас %d dBm, другая %d dBm)\n", cur, bestR);
      WiFi.scanDelete();
    }
    return;
  }

  if (WiFi.status() != WL_CONNECTED) { winStart = 0; return; }
  if (now - lastSample < 1000) return;
  lastSample = now;

  int r = WiFi.RSSI();
  if (r == 0 || r > ROAM_WEAK_DBM) { winStart = 0; return; }
  if (!winStart) { winStart = now; rmin = rmax = r; return; }
  if (r < rmin) rmin = r;
  if (r > rmax) rmax = r;
  if (rmax - rmin > ROAM_STABLE_DB) { winStart = now; rmin = rmax = r; return; }   // носят — ждём
  if (now - winStart < ROAM_STABLE_MS) return;
  if (lastScan && now - lastScan < ROAM_COOLDOWN_MS) return;
  if (now - lastAudioMs < 3000) return;    // идёт звук — скан его порвёт, подождём

  lastScan = now;
  Serial.printf("[ROAM] сигнал %d dBm (разброс %d dB за %lu с) — ищу точку сильнее\n",
                r, rmax - rmin, (now - winStart) / 1000);
  WiFi.scanNetworks(true, false, false, 120);   // фоном
  scanning = true;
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
  roamCheck();

  uint32_t now = millis();

  // калибровка стука: время вышло — порог по 3-му по громкости удару
  if (calUntil && (int32_t)(now - calUntil) >= 0) {
    calUntil = 0;
    uint8_t n = calN;
    if (n >= 3) {
      float p[16];
      memcpy(p, calPeaks, sizeof(float) * n);
      for (int i = 1; i < n; i++) for (int j = i; j > 0 && p[j] > p[j - 1]; j--) { float x = p[j]; p[j] = p[j - 1]; p[j - 1] = x; }
      float weak = p[(n * 8) / 10 < n ? (n * 8) / 10 : n - 1];   // p[] по убыванию → 20-й процентиль снизу
      knockAbs = constrain(weak - KNOCK_CAL_MARGIN, -30.0f, 30.0f);
      cfgSave();
      Serial.printf("[KCAL] ударов %u, слабый %.0f → порог %.0f dBFS (сохранён)\n", n, weak, knockAbs);
    } else {
      Serial.printf("[KCAL] мало ударов (%u) — порог не меняю (%.0f)\n", n, knockAbs);
    }
    publishInfo();
  }

  // дверь → помехи
  if (noiseAtMs && (int32_t)(now - noiseAtMs) >= 0) {
    noiseAtMs    = 0;
    noiseRequest = true;
  }

  // state: ON = вызов оператора. Сразу при смене + раз в 2 с (пульт по нему видит рацию)
  static bool     lastCall  = false;
  static uint32_t lastState = 0;
  if (callActive != lastCall || now - lastState >= 2000) {
    if (callActive != lastCall) publishInfo();
    lastCall  = callActive;
    lastState = now;
    mqtt.publish(TOPIC_BASE "state", lastCall ? "ON" : "OFF");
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

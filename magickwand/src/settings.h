#pragma once
#include <Arduino.h>

class WebServer;

// Все настройки палочки, хранятся в NVS одним блобом.
struct Settings {
  uint32_t magic;
  uint8_t  wandNo;          // 1..10 → хост wand-N
  char     ssid[33];
  char     pass[65];
  uint8_t  wifiOffAfterCast;  // 1 = после первого заклинания Wi-Fi выключается
  uint8_t  wifiSleep;         // энергосбережение Wi-Fi
  uint8_t  irInTraining;      // слать ИК, пока открыта тренировка
  uint8_t  txQdBm;            // мощность Wi-Fi, ед. 0,25 дБм (34 = 8,5 дБм)

  // вибро «готов» (замер)
  uint8_t  rdyLevel;  uint16_t rdyRiseMs; uint16_t rdyHoldMs; uint16_t rdyFallMs;
  // вибро «заклинание ушло»
  uint8_t  okLevel;   uint16_t okRiseMs;

  // замер и запись жеста
  uint16_t stillDps;     // гироскоп ниже — «неподвижна»
  uint16_t stillAccMg;   // |a|-1g в пределах
  uint16_t stillMs;      // сколько держать неподвижно до «готов»
  uint16_t armMs;        // сколько ждать начала жеста после «готов»
  uint16_t startDps;     // порог начала жеста по гироскопу
  uint16_t startMg;      // ... или по ускорению
  uint16_t prerollMs;    // сколько взять до начала
  uint16_t endDps;       // ниже — палочка снова замерла
  uint16_t endStillMs;   // сколько замереть, чтобы жест закончился
  uint16_t minMs;        // короче — отброс
  uint16_t maxMs;        // длиннее — отброс
  uint16_t shakeRevX10;  // разворотов в секунду ×10, больше — тряска (0 = выкл)
  uint16_t cooldownMs;   // пауза после жеста

  // распознавание
  uint8_t  wDir, wAcc, wTwist;  // веса каналов, /16
  uint8_t  bandPct;             // насколько можно растягивать по времени, %
  uint8_t  marginPct;           // лучший должен быть ≤ margin% от второго
  uint16_t defThr;              // порог по умолчанию

  // Люмос
  uint16_t lumosSec; uint8_t lumR, lumG, lumB;

  // ИК
  uint8_t  irRepeat; uint16_t irGapMs; uint8_t irKHz;

  // продольная ось палочки в осях датчика (калибровка «кончик вверх»)
  float    axis[3];

  // --- добавлено в 0.10 (в конце блоба — старые настройки читаются) ---
  uint8_t  waitLevel;    // слабое вибро, пока ждём начала жеста, % (0 — только импульс «готов»)
  uint16_t restDpsX10;   // дрожание ниже (°/с ×10) — палочка лежит, «готов» не даём
  uint8_t  dtwMode;
  uint8_t  winPct;
  uint16_t endAccMg;     // конец жеста: ускорение без гравитации ниже, мg
  uint8_t  peakPct;      // попытка сравнивается с эталоном, только если её пик ускорения ≥ peakPct% пика эталона
  uint16_t minPeakMg;    // и не меньше этого (слабее — не заклинание вообще); 0 и 0 — проверки силы нет
  // --- 0.22 ---
  uint8_t  minAngDeg;    // кончик повернулся от начала меньше — не заклинание (дёрг, переложил)
  uint8_t  layout;       // = SETTINGS_LAYOUT: блоб уже этой версии, нули в полях — настоящие       // окно записи = самый длинный эталон × winPct%      // 0 все каналы вместе, 1 по группам, 2 каждая ось отдельно (как старая палочка)
};

#define SETTINGS_LAYOUT 22

extern Settings cfg;

void   settingsLoad();
void   settingsSave();
String settingsJson();
void   settingsFromArgs(WebServer& srv);   // все известные поля из аргументов запроса

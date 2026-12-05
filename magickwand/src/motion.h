#pragma once
#include <Arduino.h>
#include "config.h"

// Датчик → ориентация (Mahony) → 7 каналов, не зависящих от хвата → замер/жест.
// Работает в своей задаче FreeRTOS на 200 Гц.
//
// Каналы точки жеста (int16):
//   0..2  направление кончика в мире ×1000 (x — куда смотрел кончик в начале жеста, z — вверх)
//   3..5  ускорение без гравитации в тех же осях, мg
//   6     проворот вокруг продольной оси от начала жеста, градусы ×5
namespace motion {

enum State : uint8_t { S_IDLE, S_ARMED, S_CAPTURE, S_COOL };

enum Pre : uint8_t { PRE_OK = 0, PRE_SHORT, PRE_LONG, PRE_SHAKE };

struct Attempt {
  uint32_t seq;
  uint16_t durMs;
  uint16_t nRaw;
  uint8_t  pre;
  float    revHz;
  uint16_t gapMs;    // самый большой пропуск опроса датчика во время жеста
  uint8_t  byWindow; // 1 — запись оборвало окно (палочку дальше куда-то вели), 0 — замерла
  uint16_t nRaw10;   // точек в raw
  int16_t  raw[RAW_MAX][N_CH];   // вся запись с шагом RAW_STEP_MS, те же каналы, что pts
  int16_t  pts[N_PTS][N_CH];
};

struct Live {
  uint32_t seq;
  int16_t  d[3];     // направление кончика в мире ×1000 (без выравнивания по началу)
  uint16_t gyro;     // |ω|, °/с
  uint8_t  st;
};

bool  begin();
void  pause(bool p);   // на время OTA: задача датчика стоит
bool  imuOk();
State state();

// Готовая попытка (жест закончился). Забрать и отпустить.
bool  takeAttempt(Attempt& out);

// Последние точки для живого графика, начиная после seq. Возвращает число.
int   liveSince(uint32_t seq, Live* out, int maxN);

// Диагностика
void  raw(float g[3], float a[3]);
float gyroMag();
void  biasDps(float b[3]);
float rateHz();
float tremorDps();  // дрожание за текущий замер (лежит ~0,3, рука ~6)
uint16_t gapMs();   // самый большой пропуск опроса за последние 2 с
uint32_t errors();

// Калибровка «кончик вверх»: продольная ось = среднее ускорение. false — палочка не неподвижна.
bool  calibrateUp();

}

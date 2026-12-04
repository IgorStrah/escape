#pragma once
#include "motion.h"
#include "spells.h"

// Общее состояние между loop() и веб-мордой.
namespace app {

struct HistItem {
  uint32_t seq;
  uint16_t durMs;
  int8_t   spell, second;
  uint32_t score, secondScore;
  uint8_t  accepted, training;
  const char* reason;
  uint16_t gapMs;      // самый большой пропуск опроса датчика за жест
  uint8_t  wifi;       // 1 — в момент жеста была связь с сетью квеста
};

static const int HIST_N = 30;

extern motion::Attempt last;
extern spells::Result  lastRes;
extern bool            hasLast;
extern bool            lastTraining;
extern HistItem        hist[HIST_N];
extern int             histCount;    // всего записей (кольцо по HIST_N)

void markTraining();   // морда на вкладке тренировки (heartbeat)
bool training();

}

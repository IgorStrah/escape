#pragma once
#include <Arduino.h>
#include "config.h"
#include "motion.h"

// Библиотека заклинаний и эталонов + распознавание.
// Заклинание 0 — «шум»: его эталоны (бег, тряска, взять/положить) только отбраковывают.
namespace spells {

struct Meta {
  char     name[32];
  uint32_t codes[MAX_CODES];
  uint8_t  nCodes;
  uint8_t  enabled;
  uint8_t  lumos;      // 1 — зажигает кончик на cfg.lumosSec, 2 — гасит кончик («Нокс»)
  uint8_t  _pad;
  uint16_t thr;        // 0 — порог по умолчанию
  uint16_t _pad2;
};

struct Tpl {
  uint8_t  used;
  uint8_t  _pad;
  uint16_t durMs;
  int16_t  pts[N_PTS][N_CH];
};

struct Result {
  int8_t   spell;          // лучший кандидат (−1 — нет эталонов)
  int8_t   tpl;
  uint32_t score;
  int8_t   second;
  uint32_t secondScore;
  uint8_t  accepted;
  const char* reason;
  uint32_t best[MAX_SPELLS];
  int8_t   bestTpl[MAX_SPELLS];
  uint32_t us;
  uint8_t  angDeg;         // на сколько кончик отвернулся от начального направления
};

void begin();                 // LittleFS + загрузка
extern Meta meta[MAX_SPELLS];
extern Tpl  tpl[MAX_SPELLS][MAX_TPL];

int  count(int s);
int  addTemplate(int s, const motion::Attempt& a);           // → индекс или −1 (полно)
bool replaceTemplate(int s, int t, const motion::Attempt& a);
bool deleteTemplate(int s, int t);
void clearSpell(int s);
void saveMeta();

Result recognize(const motion::Attempt& a);
uint32_t threshold(int s);
uint16_t windowMs();   // окно записи попытки, мс

// Экспорт/импорт всей библиотеки одним бинарником
size_t exportSize();
void   exportTo(void (*write)(const uint8_t*, size_t, void*), void* ctx);
bool   importFile(const char* path);

uint32_t benchmark(int nTemplates);   // мкс на nTemplates сравнений

}

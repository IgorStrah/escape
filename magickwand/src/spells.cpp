#include "spells.h"
#include "settings.h"
#include "dtw.h"
#include <LittleFS.h>

namespace spells {

Meta meta[MAX_SPELLS];
Tpl  tpl[MAX_SPELLS][MAX_TPL];

static const uint32_t EXP_MAGIC = 0x4C505357;   // 'WSPL'

struct ExpHeader {
  uint32_t magic;
  uint8_t  spells, tpls, pts, ch;
};

static void defaults() {
  memset(meta, 0, sizeof(meta));
  strlcpy(meta[0].name, "Шум (отказ)", sizeof(meta[0].name));
  meta[0].enabled = 1;
  for (int s = 1; s < MAX_SPELLS; s++) {
    snprintf(meta[s].name, sizeof(meta[s].name), s == 1 ? "Люмос" : "Заклинание %d", s);
    meta[s].codes[0] = IR_CODE_BASE + s;
    meta[s].nCodes = 1;
    meta[s].enabled = 1;
    meta[s].lumos = s == 1 ? 1 : s == 2 ? 2 : 0;   // 1 — Люмос, 2 — гасит
  }
}

static String spellPath(int s) { return "/s" + String(s) + ".bin"; }

void saveMeta() {
  File f = LittleFS.open("/meta.bin", "w");
  if (f) { f.write((const uint8_t*)meta, sizeof(meta)); f.close(); }
}

static void saveSpell(int s) {
  File f = LittleFS.open(spellPath(s), "w");
  if (f) { f.write((const uint8_t*)tpl[s], sizeof(tpl[s])); f.close(); }
}

void begin() {
  if (!LittleFS.begin(true)) Serial.println("[FS] LittleFS не поднялся");
  defaults();
  memset(tpl, 0, sizeof(tpl));
  // файлов ещё нет, пока ничего не сохраняли — не открываем, чтобы не шуметь в логе
  File f = LittleFS.exists("/meta.bin") ? LittleFS.open("/meta.bin", "r") : File();
  if (f && f.size() == sizeof(meta)) f.read((uint8_t*)meta, sizeof(meta));
  if (f) f.close();
  for (int s = 0; s < MAX_SPELLS; s++) {
    if (!LittleFS.exists(spellPath(s))) continue;
    File t = LittleFS.open(spellPath(s), "r");
    if (t && t.size() == sizeof(tpl[s])) t.read((uint8_t*)tpl[s], sizeof(tpl[s]));
    if (t) t.close();
  }
}

int count(int s) {
  int n = 0;
  for (int t = 0; t < MAX_TPL; t++) n += tpl[s][t].used ? 1 : 0;
  return n;
}

static void fill(Tpl& T, const motion::Attempt& a) {
  T.used = 1;
  T.durMs = a.durMs;
  memcpy(T.pts, a.pts, sizeof(T.pts));
}

int addTemplate(int s, const motion::Attempt& a) {
  if (s < 0 || s >= MAX_SPELLS) return -1;
  for (int t = 0; t < MAX_TPL; t++) {
    if (!tpl[s][t].used) { fill(tpl[s][t], a); saveSpell(s); return t; }
  }
  return -1;
}

bool replaceTemplate(int s, int t, const motion::Attempt& a) {
  if (s < 0 || s >= MAX_SPELLS || t < 0 || t >= MAX_TPL) return false;
  fill(tpl[s][t], a);
  saveSpell(s);
  return true;
}

bool deleteTemplate(int s, int t) {
  if (s < 0 || s >= MAX_SPELLS || t < 0 || t >= MAX_TPL) return false;
  memset(&tpl[s][t], 0, sizeof(Tpl));
  saveSpell(s);
  return true;
}

void clearSpell(int s) {
  if (s < 0 || s >= MAX_SPELLS) return;
  memset(tpl[s], 0, sizeof(tpl[s]));
  saveSpell(s);
}

// Порог: свой у заклинания, иначе общий; 0 — порога нет (как в старой палочке: решает ближайший эталон,
// «не заклинание» отсекает класс «шум»).
uint32_t threshold(int s) {
  uint32_t t = meta[s].thr ? meta[s].thr : cfg.defThr;
  return t ? t : UINT32_MAX;
}

// Сила взмаха у одного человека гуляет в разы (люмос: пик 6–9,5 g), а форма та же.
// Перед сравнением ускорение каждого жеста приводится к одному пику — сравниваем форму, не силу.
// Медленные жесты (пик < 1 g) не растягиваем больше чем ×2, чтобы не раздувать шум.
static const float ACC_PEAK_MG = 2000.f;
static void normAcc(const int16_t in[N_PTS][N_CH], int16_t out[N_PTS][N_CH]) {
  int m = 0;
  for (int k = 0; k < N_PTS; k++)
    for (int c = 3; c < 6; c++) { int v = abs(in[k][c]); if (v > m) m = v; }
  float f = ACC_PEAK_MG / (float)(m > 1000 ? m : 1000);
  for (int k = 0; k < N_PTS; k++) {
    for (int c = 0; c < N_CH; c++) out[k][c] = in[k][c];
    for (int c = 3; c < 6; c++) out[k][c] = (int16_t)lrintf(in[k][c] * f);
  }
}

// Окно записи попытки: самый длинный эталон заклинаний × winPct (у «шума» эталоны бывают длинными — не берём).
uint16_t windowMs() {
  uint16_t mx = 0;
  for (int s = 1; s < MAX_SPELLS; s++) {
    if (!meta[s].enabled) continue;
    for (int t = 0; t < MAX_TPL; t++) if (tpl[s][t].used && tpl[s][t].durMs > mx) mx = tpl[s][t].durMs;
  }
  if (!mx) return cfg.maxMs;
  uint32_t w = (uint32_t)mx * cfg.winPct / 100;
  if (w > cfg.maxMs) w = cfg.maxMs;
  if (w < cfg.minMs + 200) w = cfg.minMs + 200;
  return (uint16_t)w;
}

// Попытка на временной сетке эталона длиной durMs (шаг durMs/63), не длиннее DTW_MAX_M точек.
static int resampleTo(const motion::Attempt& a, uint16_t durMs, int16_t out[DTW_MAX_M][N_CH]) {
  if (a.nRaw10 < 2 || durMs < 50) return 0;
  float step = durMs / (float)(N_PTS - 1);            // мс между точками эталона
  float total = (a.nRaw10 - 1) * (float)RAW_STEP_MS;  // мс в попытке
  int m = (int)(total / step) + 1;
  if (m > DTW_MAX_M) m = DTW_MAX_M;
  for (int k = 0; k < m; k++) {
    float pos = k * step / RAW_STEP_MS;
    int i = (int)pos;
    if (i >= a.nRaw10 - 1) i = a.nRaw10 - 2;
    float f = pos - i;
    if (f > 1) f = 1;
    for (int c = 0; c < N_CH; c++) out[k][c] = (int16_t)lrintf(a.raw[i][c] + (a.raw[i + 1][c] - a.raw[i][c]) * f);
  }
  return m;
}

static void normAccM(int16_t x[][N_CH], int m) {
  int mx = 0;
  for (int k = 0; k < m; k++) for (int c = 3; c < 6; c++) { int v = abs(x[k][c]); if (v > mx) mx = v; }
  float f = ACC_PEAK_MG / (float)(mx > 1000 ? mx : 1000);
  for (int k = 0; k < m; k++) for (int c = 3; c < 6; c++) x[k][c] = (int16_t)lrintf(x[k][c] * f);
}

// Пик |ускорения без гравитации| (мg). Нормировка по пику стирает силу взмаха — без этой проверки
// «мини-дёрг» или неподвижная палочка сравнивались с люмосом на равных (2026-12-05: перекладывание = люмос).
static int peakOf(const int16_t x[][N_CH], int n) {
  float mx = 0;
  for (int k = 0; k < n; k++) {
    float v = sqrtf((float)x[k][3] * x[k][3] + (float)x[k][4] * x[k][4] + (float)x[k][5] * x[k][5]);
    if (v > mx) mx = v;
  }
  return (int)mx;
}

// Наибольший угол между кончиком в начале попытки и в любой её точке, градусы.
static int extentDeg(const int16_t x[][N_CH], int n) {
  if (n < 2) return 0;
  float x0 = x[0][0], y0 = x[0][1], z0 = x[0][2];
  float l0 = sqrtf(x0 * x0 + y0 * y0 + z0 * z0);
  if (l0 < 1) return 0;
  float mn = 1;
  for (int k = 1; k < n; k++) {
    float l = sqrtf((float)x[k][0] * x[k][0] + (float)x[k][1] * x[k][1] + (float)x[k][2] * x[k][2]);
    if (l < 1) continue;
    float c = (x0 * x[k][0] + y0 * x[k][1] + z0 * x[k][2]) / (l0 * l);
    if (c < mn) mn = c;
  }
  if (mn < -1) mn = -1;
  return (int)lrintf(acosf(mn) * 57.29578f);
}

Result recognize(const motion::Attempt& a) {
  static int16_t na[DTW_MAX_M][N_CH], nt[N_PTS][N_CH];
  int aPeak = peakOf(a.raw, a.nRaw10);
  bool anyStrongEnough = false;
  Result r;
  memset(&r, 0, sizeof(r));
  r.spell = -1; r.second = -1; r.tpl = -1;
  r.score = r.secondScore = UINT32_MAX;
  int ang = extentDeg(a.raw, a.nRaw10);
  r.angDeg = (uint8_t)(ang > 255 ? 255 : ang);
  bool tooSmall = ang < cfg.minAngDeg;
  uint32_t t0 = micros();
  int band = cfg.bandPct;

  for (int s = 0; s < MAX_SPELLS; s++) {
    r.best[s] = UINT32_MAX;
    r.bestTpl[s] = -1;
    if (!meta[s].enabled) continue;
    for (int t = 0; t < MAX_TPL; t++) {
      if (!tpl[s][t].used) continue;
      // сила: не слабее peakPct% этого эталона и не слабее minPeakMg (для «шума» — без проверки)
      if (s > 0 && (aPeak < cfg.minPeakMg || aPeak * 100 < peakOf(tpl[s][t].pts, N_PTS) * cfg.peakPct)) continue;
      if (s > 0) anyStrongEnough = true;
      normAcc(tpl[s][t].pts, nt);
      int m = resampleTo(a, tpl[s][t].durMs, na);
      normAccM(na, m);
      uint32_t sc = m ? dtwScoreMode(nt, na, m, band, cfg.wDir, cfg.wAcc, cfg.wTwist, cfg.dtwMode, r.best[s]) : UINT32_MAX;
      if (sc < r.best[s]) { r.best[s] = sc; r.bestTpl[s] = t; }
    }
  }
  for (int s = 0; s < MAX_SPELLS; s++) {
    if (r.best[s] == UINT32_MAX) continue;
    if (r.best[s] < r.score) {
      r.second = r.spell; r.secondScore = r.score;
      r.spell = s; r.score = r.best[s]; r.tpl = r.bestTpl[s];
    } else if (r.best[s] < r.secondScore) {
      r.second = s; r.secondScore = r.best[s];
    }
  }
  r.us = micros() - t0;

  if (a.pre == motion::PRE_SHORT) { r.reason = "передумал (дёрнул и замер)"; return r; }
  if (a.pre == motion::PRE_LONG)  { r.reason = "слишком долго"; return r; }
  if (a.pre == motion::PRE_SHAKE) { r.reason = "тряска"; return r; }
  if (tooSmall)                   { r.reason = "кончик почти не повернулся"; return r; }
  if (r.spell < 0)                { r.reason = anyStrongEnough ? "нет эталонов" : "слишком слабо"; return r; }
  if (r.spell == 0)               { r.reason = "похоже на шум"; return r; }
  if (r.score > threshold(r.spell)) { r.reason = "выше порога"; return r; }
  if (r.second >= 0 && (uint64_t)r.score * 100 > (uint64_t)r.secondScore * cfg.marginPct) {
    r.reason = "неуверенно";
    return r;
  }
  r.accepted = 1;
  r.reason = "засчитано";
  return r;
}

size_t exportSize() { return sizeof(ExpHeader) + sizeof(meta) + sizeof(tpl); }

void exportTo(void (*write)(const uint8_t*, size_t, void*), void* ctx) {
  ExpHeader h = {EXP_MAGIC, MAX_SPELLS, MAX_TPL, N_PTS, N_CH};
  write((const uint8_t*)&h, sizeof(h), ctx);
  write((const uint8_t*)meta, sizeof(meta), ctx);
  const uint8_t* p = (const uint8_t*)tpl;
  size_t left = sizeof(tpl);
  while (left) {
    size_t n = left > 4096 ? 4096 : left;
    write(p, n, ctx);
    p += n; left -= n;
  }
}

bool importFile(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  ExpHeader h;
  bool ok = f.size() == exportSize() && f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) &&
            h.magic == EXP_MAGIC && h.spells == MAX_SPELLS && h.tpls == MAX_TPL &&
            h.pts == N_PTS && h.ch == N_CH;
  if (ok) {
    ok = f.read((uint8_t*)meta, sizeof(meta)) == sizeof(meta) &&
         f.read((uint8_t*)tpl, sizeof(tpl)) == sizeof(tpl);
  }
  f.close();
  LittleFS.remove(path);
  if (!ok) { begin(); return false; }   // порченый файл — перечитать своё
  saveMeta();
  for (int s = 0; s < MAX_SPELLS; s++) saveSpell(s);
  return true;
}

uint32_t benchmark(int n) {
  static int16_t A[N_PTS][N_CH], B[N_PTS][N_CH];
  for (int i = 0; i < N_PTS; i++)
    for (int c = 0; c < N_CH; c++) { A[i][c] = random(-1000, 1000); B[i][c] = random(-1000, 1000); }
  int band = cfg.bandPct;
  uint32_t t0 = micros();
  volatile uint32_t sink = 0;
  for (int k = 0; k < n; k++) sink += dtwScoreMode(A, B, N_PTS, band, cfg.wDir, cfg.wAcc, cfg.wTwist, cfg.dtwMode, UINT32_MAX);
  return micros() - t0;
}

}

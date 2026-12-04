#include "dtw.h"

static inline uint32_t ad(int a, int b) { return (uint32_t)(a > b ? a - b : b - a); }

uint32_t dtwScore(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                  int band, uint8_t wDir, uint8_t wAcc, uint8_t wTwist, uint32_t abandon) {
  const uint32_t INF = 0x3FFFFFFF;
  static uint32_t rowA[N_PTS + 1], rowB[N_PTS + 1];
  uint32_t* prev = rowA;
  uint32_t* cur = rowB;
  if (band < 1) band = 1;
  uint32_t lim = abandon == UINT32_MAX ? INF : (abandon >= INF / N_PTS ? INF : abandon * N_PTS);

  prev[0] = 0;
  for (int j = 1; j <= N_PTS; j++) prev[j] = INF;

  for (int i = 1; i <= N_PTS; i++) {
    for (int j = 0; j <= N_PTS; j++) cur[j] = INF;
    int jlo = i - band; if (jlo < 1) jlo = 1;
    int jhi = i + band; if (jhi > N_PTS) jhi = N_PTS;
    const int16_t* p = a[i - 1];
    uint32_t rowMin = INF;
    for (int j = jlo; j <= jhi; j++) {
      const int16_t* q = b[j - 1];
      uint32_t c = (wDir * (ad(p[0], q[0]) + ad(p[1], q[1]) + ad(p[2], q[2]))
                  + wAcc * (ad(p[3], q[3]) + ad(p[4], q[4]) + ad(p[5], q[5]))
                  + wTwist * ad(p[6], q[6])) >> 4;
      uint32_t m = prev[j - 1];
      if (prev[j] < m) m = prev[j];
      if (cur[j - 1] < m) m = cur[j - 1];
      uint32_t v = m + c;
      if (v > INF) v = INF;
      cur[j] = v;
      if (v < rowMin) rowMin = v;
    }
    if (rowMin >= lim) return UINT32_MAX;
    uint32_t* t = prev; prev = cur; cur = t;
  }
  return prev[N_PTS] >= INF ? UINT32_MAX : prev[N_PTS] / N_PTS;
}

uint32_t dtwScoreSet(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                     int band, const uint8_t w[N_CH], uint8_t mask, uint32_t abandon) {
  const uint32_t INF = 0x3FFFFFFF;
  static uint32_t rowA[N_PTS + 1], rowB[N_PTS + 1];
  uint32_t* prev = rowA;
  uint32_t* cur = rowB;
  if (band < 1) band = 1;
  uint32_t lim = abandon == UINT32_MAX ? INF : (abandon >= INF / N_PTS ? INF : abandon * N_PTS);
  int ch[N_CH], wt[N_CH], nc = 0;
  for (int k = 0; k < N_CH; k++) if ((mask >> k) & 1) { ch[nc] = k; wt[nc] = w[k]; nc++; }

  prev[0] = 0;
  for (int j = 1; j <= N_PTS; j++) prev[j] = INF;
  for (int i = 1; i <= N_PTS; i++) {
    for (int j = 0; j <= N_PTS; j++) cur[j] = INF;
    int jlo = i - band; if (jlo < 1) jlo = 1;
    int jhi = i + band; if (jhi > N_PTS) jhi = N_PTS;
    const int16_t* p = a[i - 1];
    uint32_t rowMin = INF;
    for (int j = jlo; j <= jhi; j++) {
      const int16_t* q = b[j - 1];
      uint32_t c = 0;
      for (int n = 0; n < nc; n++) c += wt[n] * ad(p[ch[n]], q[ch[n]]);
      c >>= 4;
      uint32_t m = prev[j - 1];
      if (prev[j] < m) m = prev[j];
      if (cur[j - 1] < m) m = cur[j - 1];
      uint32_t v = m + c;
      if (v > INF) v = INF;
      cur[j] = v;
      if (v < rowMin) rowMin = v;
    }
    if (rowMin >= lim) return UINT32_MAX;
    uint32_t* t = prev; prev = cur; cur = t;
  }
  return prev[N_PTS] >= INF ? UINT32_MAX : prev[N_PTS] / N_PTS;
}

uint32_t dtwScoreMode(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                      int band, uint8_t wDir, uint8_t wAcc, uint8_t wTwist, uint8_t mode, uint32_t abandon) {
  if (mode == 0) return dtwScore(a, b, band, wDir, wAcc, wTwist, abandon);
  const uint8_t w[N_CH] = {wDir, wDir, wDir, wAcc, wAcc, wAcc, wTwist};
  static const uint8_t GROUPS[] = {0x07, 0x38, 0x40};
  static const uint8_t AXES[]   = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40};
  const uint8_t* parts = mode == 1 ? GROUPS : AXES;
  int np = mode == 1 ? 3 : 7;
  uint32_t sum = 0;
  for (int i = 0; i < np; i++) {
    uint32_t rest = abandon == UINT32_MAX ? UINT32_MAX : (abandon > sum ? abandon - sum : 0);
    if (rest == 0) return UINT32_MAX;
    uint32_t s = dtwScoreSet(a, b, band, w, parts[i], rest);
    if (s == UINT32_MAX) return UINT32_MAX;
    sum += s;
  }
  return sum;
}

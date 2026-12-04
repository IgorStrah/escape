#pragma once
#include <Arduino.h>
#include "config.h"

// Целочисленный DTW по всем 7 каналам сразу (одна общая временная ось),
// с ограничением растяжения band и досрочным выходом, если уже хуже abandon.
// Результат — средняя цена шага (сумма / N_PTS), UINT32_MAX если бросили.
// DTW только по каналам из маски mask (бит k — канал k), веса w[k] (/16).
uint32_t dtwScoreSet(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                     int band, const uint8_t w[N_CH], uint8_t mask, uint32_t abandon);

// Режим: 0 — все каналы вместе, 1 — по группам (направление / ускорение / проворот),
// 2 — каждая ось отдельно (как в старой палочке на STM32). Сумма частей.
uint32_t dtwScoreMode(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                      int band, uint8_t wDir, uint8_t wAcc, uint8_t wTwist, uint8_t mode, uint32_t abandon);

uint32_t dtwScore(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                  int band, uint8_t wDir, uint8_t wAcc, uint8_t wTwist, uint32_t abandon);

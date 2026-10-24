#pragma once
#include <Arduino.h>
#include "config.h"

// Целочисленный DTW по всем 7 каналам сразу (одна общая временная ось),
// с ограничением растяжения band и досрочным выходом, если уже хуже abandon.
// Результат — средняя цена шага (сумма / N_PTS), UINT32_MAX если бросили.
uint32_t dtwScore(const int16_t a[N_PTS][N_CH], const int16_t b[N_PTS][N_CH],
                  int band, uint8_t wDir, uint8_t wAcc, uint8_t wTwist, uint32_t abandon);

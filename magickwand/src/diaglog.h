#pragma once
#include <Arduino.h>

// Журнал палочки во flash (/diag.txt, до ~16 КБ, потом /diag.old) — чтобы видеть,
// что было без сети и без USB. Читается через /api/log.
namespace diaglog {

void begin();                              // после LittleFS: строка о загрузке + задача-пульс
void log(const char* fmt, ...);            // одна строка (с временем от старта)
void wifiOff(const char* why);             // Wi-Fi выключен — пульс каждые 5 с первые 3 мин, потом раз в минуту
void loopTick();                           // вызывать из loop() — пульс видит, жив ли основной цикл
String read();

}

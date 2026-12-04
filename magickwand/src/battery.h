#pragma once
#include <Arduino.h>

// Аккумулятор: MAX17048 (I2C 0x36) — заряд и напряжение; TP4054 CHRG на GPIO1 — идёт ли зарядка.
// На прототипе с SuperMini этих микросхем нет — present() вернёт false.
namespace battery {

void  begin();     // из задачи датчика, после инициализации I2C
void  poll();      // раз в ~2 с, из задачи датчика (там же, где весь I2C)
bool  present();
float volts();
float percent();
bool  charging();
float ratePctH();   // скорость изменения заряда, %/ч (+ заряд, − разряд), по CRATE MAX17048
int   minutesLeft(); // при зарядке — до полного, иначе — до разряда; −1 — пока не ясно

}

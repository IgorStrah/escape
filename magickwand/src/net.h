#pragma once
#include <Arduino.h>

// Wi-Fi: к сети квеста; нет её 35 с (или зажата BOOT при включении) — своя точка wand-N.
// OTA (ArduinoOTA + загрузка через морду) с автооткатом.
namespace net {

enum Mode : uint8_t { M_CONNECTING, M_STA, M_AP, M_OFF };

void   begin(bool forceAp);
void   loop();
void   turnOff();           // выключить Wi-Fi до перезагрузки
Mode   mode();
String host();
String ip();
int    rssi();
bool   otaPending();        // прошивка ещё не подтверждена

}

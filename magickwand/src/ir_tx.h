#pragma once
#include <Arduino.h>

// ИК-передатчик: Samsung 32 бит, старший бит первым (как sendSAMSUNG старой палочки),
// совместимо с приёмниками Tiny_ir_*.
namespace ir {

bool begin();
void send(uint32_t code);                       // один кадр
void sendCodes(const uint32_t* codes, uint8_t n); // каждый код cfg.irRepeat раз через cfg.irGapMs

}

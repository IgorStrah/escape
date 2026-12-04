#include "battery.h"
#include "config.h"
#include <Wire.h>

namespace battery {

static const uint8_t ADDR = 0x36;
static bool  s_present = false;
static float s_v = 0, s_pct = 0;

static bool rd16(uint8_t reg, uint16_t& v) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ADDR, 2) != 2) return false;
  v = (uint16_t)Wire.read() << 8;
  v |= Wire.read();
  return true;
}

void begin() {
  pinMode(PIN_CHRG, INPUT);      // на плате подтяжка 100 кОм к 3V3
  uint16_t ver = 0;
  s_present = rd16(0x08, ver) && (ver & 0xFFF0) == 0x0010;   // VERSION 0x001x
  if (s_present) poll();
}

void poll() {
  if (!s_present) return;
  uint16_t v;
  if (rd16(0x02, v)) s_v = v * 78.125e-6f;     // VCELL: 78,125 мкВ/ед.
  if (rd16(0x04, v)) s_pct = v / 256.0f;       // SOC: 1/256 %
}

bool  present() { return s_present; }
float volts() { return s_v; }
float percent() { return s_pct > 100 ? 100 : s_pct; }
bool  charging() { return s_present && digitalRead(PIN_CHRG) == LOW; }

}

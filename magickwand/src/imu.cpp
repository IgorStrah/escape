#include "imu.h"
#include <Wire.h>
#include "config.h"

namespace imu {

enum Kind : uint8_t { K_NONE, K_LSM6 };

static Kind     s_kind = K_NONE;
static uint8_t  s_addr = 0, s_id = 0;
static const char* s_model = "—";
static String   s_scan;
static volatile uint32_t s_int = 0;

static void IRAM_ATTR onInt() { s_int++; }

static bool wr(uint8_t r, uint8_t v) {
  Wire.beginTransmission(s_addr);
  Wire.write(r); Wire.write(v);
  return Wire.endTransmission() == 0;
}

static bool rd(uint8_t a, uint8_t r, uint8_t* b, size_t n) {
  Wire.beginTransmission(a);
  Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

static bool initLsm6() {
  wr(0x12, 0x01); delay(50);            // CTRL3_C: SW_RESET
  wr(0x12, 0x44);                       // CTRL3_C: BDU + автоинкремент адреса
  wr(0x10, 0x5C);                       // CTRL1_XL: 208 Гц, ±8 g
  wr(0x11, 0x5C);                       // CTRL2_G: 208 Гц, ±2000 °/с
  wr(0x0D, 0x01);                       // INT1_CTRL: data ready акселерометра
  delay(20);
  uint8_t c1 = 0, c2 = 0;
  rd(s_addr, 0x10, &c1, 1);
  rd(s_addr, 0x11, &c2, 1);
  return c1 == 0x5C && c2 == 0x5C;
}

bool begin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);

  s_scan = "";
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      char b[8]; snprintf(b, sizeof(b), "0x%02X ", a);
      s_scan += b;
    }
  }

  s_kind = K_NONE; s_addr = 0;
  for (uint8_t a : {0x6A, 0x6B}) {
    uint8_t id = 0;
    if (!rd(a, 0x0F, &id, 1)) continue;   // WHO_AM_I
    s_id = id;
    const char* m = id == 0x69 ? "LSM6DS3" : id == 0x6A ? "LSM6DS3TR-C/DSL" : id == 0x6C ? "LSM6DSO" : nullptr;
    if (m) { s_addr = a; s_kind = K_LSM6; s_model = m; break; }
  }
  if (!s_kind) return false;

  bool ok = initLsm6();

  pinMode(PIN_IMU_INT, INPUT);
  attachInterrupt(PIN_IMU_INT, onInt, RISING);
  return ok;
}

bool read(float g[3], float a[3]) {
  uint8_t b[12];
  if (s_kind == K_LSM6) {
    if (!rd(s_addr, 0x22, b, 12)) return false;      // OUTX_L_G … OUTZ_H_XL
    for (int i = 0; i < 3; i++) {
      g[i] = (int16_t)(b[2 * i + 1] << 8 | b[2 * i]) * 0.070f;          // 70 мdps/LSB
      a[i] = (int16_t)(b[6 + 2 * i + 1] << 8 | b[6 + 2 * i]) * 0.000244f; // 0,244 мg/LSB
    }
    return true;
  }
  return false;
}

uint8_t addr() { return s_addr; }
uint8_t chipId() { return s_id; }
const char* model() { return s_model; }
const String& scan() { return s_scan; }
uint32_t intCount() { return s_int; }

}

#include "ir_tx.h"
#include "config.h"
#include "settings.h"
#include "driver/gpio.h"

namespace ir {

static bool    s_ok = false;
static uint8_t s_khz = 0;

bool begin() {
  s_ok = rmtInit(PIN_IR, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000);   // тик 1 мкс
  // На плате magik_wand ИК-светодиод висит прямо на GPIO4 через 49,9 Ом — нужен максимальный ток выхода.
  gpio_set_drive_capability((gpio_num_t)PIN_IR, GPIO_DRIVE_CAP_3);
  return s_ok;
}

static rmt_data_t sym(uint16_t mark, uint16_t space) {
  rmt_data_t d;
  d.duration0 = mark;  d.level0 = 1;
  d.duration1 = space; d.level1 = 0;
  return d;
}

void send(uint32_t code) {
  if (!s_ok) return;
  if (s_khz != cfg.irKHz) {
    rmtSetCarrier(PIN_IR, true, true, cfg.irKHz * 1000UL, 0.33f);
    s_khz = cfg.irKHz;
  }
  rmt_data_t f[34];
  int k = 0;
  f[k++] = sym(4500, 4500);
  for (int i = 31; i >= 0; i--) f[k++] = sym(560, (code >> i) & 1 ? 1690 : 560);
  f[k++] = sym(560, 100);
  rmtWrite(PIN_IR, f, k, 200);
}

void sendCodes(const uint32_t* codes, uint8_t n) {
  bool first = true;
  for (uint8_t c = 0; c < n; c++) {
    for (uint8_t r = 0; r < cfg.irRepeat; r++) {
      if (!first) delay(cfg.irGapMs);
      send(codes[c]);
      first = false;
    }
  }
}

}

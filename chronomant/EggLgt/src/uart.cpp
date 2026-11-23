/*
 * Лампы яиц на LGT8F328P по командам основной платы (CrystalBase env:lgt-ota).
 * Приём: RX (D0) ← GPIO3 C3, 19200 8N1, общий GND. Обратно ничего не шлём (C3 не держит 5 В).
 * Кадр: A5 5A N r g b ×N x, x = XOR(N и всех байт) ^ 0x55. Мусор и битые кадры пропускаем.
 * Выход: D6 → DATA ламп (через 330 Ом), 45 пикселей, концы яиц 7 14 22 30 37 45, WS2811 RGB.
 * Лампы обновляем только когда цвет поменялся (и раз в 2 с на всякий случай): меньше отправок —
 * меньше шансов на сбой; а пока FastLED шлёт (~1,4 мс, прерывания выключены), приём глухой —
 * основная плата шлёт кадры не чаще 20 раз/с, LGT зажигает в паузе.
 * После включения, пока не пришёл ни один верный кадр, — белый 220 (видно, что LGT и лампы живы).
 * Связь пропала — оставляем как было (не гасим: свет не должен моргать из-за связи).
 */
#include <Arduino.h>
#include <FastLED.h>

#define LED_PIN   6
#define LED_COUNT 45
#define MAX_EGG   15
static const uint8_t EGG_END[] = {7, 14, 22, 30, 37, 45};
#define N_EGG (sizeof(EGG_END))

CRGB leds[LED_COUNT];
#define BOOT_WHITE 220
static uint8_t eggs[MAX_EGG][3];

static void render() {
  uint8_t k = 0;
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    if (i >= EGG_END[k] && k < N_EGG - 1) k++;
    leds[i] = CRGB(eggs[k][0], eggs[k][1], eggs[k][2]);
  }
  FastLED.show();
}

void setup() {
  Serial.begin(19200);
  FastLED.addLeds<WS2811, LED_PIN, RGB>(leds, LED_COUNT);
  memset(eggs, BOOT_WHITE, sizeof(eggs));                     // до первого кадра — белый 220
  render();
}

void loop() {
  static uint8_t st = 0, n = 0, x = 0, buf[3 * MAX_EGG];
  static uint8_t got = 0;
  static uint32_t lastShow = 0;
  static bool dirty = false;
  while (Serial.available()) {
    uint8_t b = Serial.read();
    switch (st) {
      case 0: st = b == 0xA5 ? 1 : 0; break;
      case 1: st = b == 0x5A ? 2 : (b == 0xA5 ? 1 : 0); break;
      case 2: if (b == 0 || b > MAX_EGG) { st = 0; break; } n = b; x = b; got = 0; st = 3; break;
      case 3: buf[got++] = b; x ^= b; if (got == 3 * n) st = 4; break;
      case 4:
        if ((x ^ 0x55) == b) {
          uint8_t m = n < N_EGG ? n : N_EGG;
          if (memcmp(eggs, buf, 3 * m)) { memcpy(eggs, buf, 3 * m); dirty = true; }
        }
        st = 0; break;
    }
  }
  if (st == 0 && (dirty || millis() - lastShow > 2000)) {   // в паузе между кадрами
    dirty = false; lastShow = millis();
    render();
  }
}

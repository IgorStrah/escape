/*
 * Тест света яиц на LGT8F328P: обычный strandtest, FastLED (Adafruit NeoPixel на LGT 32 МГц не собирается).
 * DATA → D6 (через резистор 330 Ом), 45 пикселей (6 яиц), RGB, 800 кГц. GND платы = минус БП ламп.
 * По кругу, всё плавно (переходы 2 с): красный → зелёный → синий → белый 99 на 5 с (как Work) →
 * радуга по яйцам (каждое яйцо одним цветом, оттенок медленно плывёт, круг за 20 с). Яркость не выше 99.
 * В монитор порта (115200) — частота ядра и номер круга: видно, что плата жива.
 */
#include <Arduino.h>
#include <FastLED.h>

#define LED_PIN   6
#define LED_COUNT 45
#define WHITE_LVL 99

CRGB leds[LED_COUNT];

static const uint8_t EGG_END[] = {7, 14, 22, 30, 37, 45};   // концы 6 яиц

// Плавно за ms перейти от того, что горит, к цвету c (все яйца)
static void fadeTo(CRGB c, uint32_t ms) {
  CRGB start[LED_COUNT];
  memcpy(start, leds, sizeof(leds));
  uint32_t t0 = millis();
  for (uint32_t t; (t = millis() - t0) < ms; ) {
    uint8_t k = t * 255 / ms;
    for (int i = 0; i < LED_COUNT; i++) leds[i] = blend(start[i], c, k);
    FastLED.show(); delay(15);
  }
  fill_solid(leds, LED_COUNT, c); FastLED.show();
}

// Радуга по яйцам: каждое яйцо одним цветом, соседние сдвинуты по оттенку, всё медленно плывёт
static void rainbowEggs(uint8_t hue) {
  int k = 0;
  for (int i = 0; i < LED_COUNT; i++) {
    if (i >= EGG_END[k]) k++;
    leds[i] = CHSV(hue + k * 24, 255, WHITE_LVL);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.print(F("=== EggLgt: FastLED D6, 45 px, F_CPU "));
  Serial.println(F_CPU);
  FastLED.addLeds<WS2811, LED_PIN, RGB>(leds, LED_COUNT);
  FastLED.clear(true);
}

void loop() {
  static uint32_t n = 0;
  Serial.print(F("круг ")); Serial.println(++n);
  fadeTo(CRGB(WHITE_LVL, 0, 0), 2000); delay(2000);         // красный
  fadeTo(CRGB(0, WHITE_LVL, 0), 2000); delay(2000);         // зелёный
  fadeTo(CRGB(0, 0, WHITE_LVL), 2000); delay(2000);         // синий
  fadeTo(CRGB(WHITE_LVL, WHITE_LVL, WHITE_LVL), 2000); delay(5000);   // белый, как Work
  rainbowEggs(0);                                           // плавно в радугу
  CRGB target[LED_COUNT]; memcpy(target, leds, sizeof(leds));
  fill_solid(leds, LED_COUNT, CRGB(WHITE_LVL, WHITE_LVL, WHITE_LVL));
  for (int k = 0; k <= 255; k += 3) { for (int i = 0; i < LED_COUNT; i++) leds[i] = blend(CRGB(WHITE_LVL, WHITE_LVL, WHITE_LVL), target[i], k); FastLED.show(); delay(20); }
  uint32_t t0 = millis();
  while (millis() - t0 < 20000) { rainbowEggs((millis() - t0) * 256UL / 20000); FastLED.show(); delay(20); }   // круг за 20 с
}

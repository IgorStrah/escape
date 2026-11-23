/*
 * Тест света яиц на LGT8F328P: обычный strandtest, FastLED (Adafruit NeoPixel на LGT 32 МГц не собирается).
 * DATA → D6 (через резистор 330 Ом), 45 пикселей (6 яиц), RGB, 800 кГц. GND платы = минус БП ламп.
 * По кругу: заливка красным, зелёным, синим → белый 99 на 5 с (как Work) → радуга 10 с.
 * В монитор порта (115200) — частота ядра и номер круга: видно, что плата жива.
 */
#include <Arduino.h>
#include <FastLED.h>

#define LED_PIN   6
#define LED_COUNT 45
#define WHITE_LVL 99

CRGB leds[LED_COUNT];

static void colorWipe(CRGB c, int ms) {
  for (int i = 0; i < LED_COUNT; i++) { leds[i] = c; FastLED.show(); delay(ms); }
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
  FastLED.setBrightness(255);
  colorWipe(CRGB::Red, 30);
  colorWipe(CRGB::Green, 30);
  colorWipe(CRGB::Blue, 30);
  fill_solid(leds, LED_COUNT, CRGB(WHITE_LVL, WHITE_LVL, WHITE_LVL));
  FastLED.show();
  delay(5000);
  FastLED.setBrightness(WHITE_LVL);
  uint32_t t0 = millis();
  while (millis() - t0 < 10000) { fill_rainbow(leds, LED_COUNT, (millis() - t0) / 20, 255 / LED_COUNT); FastLED.show(); delay(20); }
}

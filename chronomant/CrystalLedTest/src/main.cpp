/*
 * Мини-тест ленты кристалла: 20 × MW1838EA (Sunmoon, протокол SID, 800 кбит/с) на GPIO3.
 * Ничего, кроме ленты: ни Wi-Fi, ни I2C, ни датчика.
 * По кругу, по 1 с: красный, зелёный, синий, белый — сначала 800 кГц, потом 400 кГц.
 * Синий светодиод платы (GPIO8) мигает раз в секунду — прошивка жива.
 * Что сейчас выводится — пишется в порт (115200).
 */
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#define LED_PIN   3
#define LED_COUNT 20
#define BOARD_LED 8

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(BOARD_LED, OUTPUT);
  strip.begin();
  strip.setBrightness(255);
  strip.clear();
  strip.show();
  Serial.println(F("\n=== тест ленты: GPIO3, 20 шт ==="));
}

void loop() {
  static const struct { uint32_t c; const char* name; } C[] = {
    {0xFF0000, "красный"}, {0x00FF00, "зелёный"}, {0x0000FF, "синий"}, {0xFFFFFF, "белый"}};
  static int step = 0;
  bool slow = step >= 4;
  strip.updateType(NEO_GRB + (slow ? NEO_KHZ400 : NEO_KHZ800));
  strip.fill(C[step % 4].c);
  strip.show();
  Serial.printf("[test] %s, %s\n", slow ? "400 кГц" : "800 кГц", C[step % 4].name);
  digitalWrite(BOARD_LED, step & 1);
  step = (step + 1) % 8;
  delay(1000);
}

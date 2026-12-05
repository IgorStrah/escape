#pragma once
#include <Arduino.h>

// Вибро (огибающая через ШИМ) и WS2812 на кончике.
namespace feedback {

void begin();
void tick(uint16_t dtMs);   // огибающая вибро, вызывается из задачи датчика каждые 5 мс
void loop();                // светодиод (Люмос), из loop()

void vibroReady(uint16_t waitMs = 0);   // замер: 45% → спад до 25% → 25% до vibroStopWait (или waitMs)
void vibroOk();             // заклинание ушло: 3 коротких импульса
void vibroTest(uint8_t level, uint16_t riseMs, uint16_t holdMs, uint16_t fallMs);
void vibroStopWait();       // жест начался / ждать перестали — погасить слабое вибро
bool vibroBusy();
bool vibroRunning();       // мотор крутится (или только что встал): акселерометр видит до 10 g тряски          // мотор крутится или только что остановился — датчик видит его тряску

void lumos(uint16_t sec);   // зажечь кончик на sec секунд
void ledTest(uint8_t r, uint8_t g, uint8_t b, uint16_t ms);
bool lumosOn();
void lumosOff();
void statusSearching();   // кончик красный: ищем сеть
void statusGood();        // сеть устоялась (или решили без неё) — 3 вспышки синим и погас

}

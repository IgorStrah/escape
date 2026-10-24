#pragma once
#include <Arduino.h>

// Свой минимальный драйвер 6-осевого датчика ST по I2C (0x6A/0x6B):
//   LSM6DS3 / LSM6DS3TR-C / LSM6DSL / LSM6DSO — модель по WHO_AM_I.
// Настройка: ~200 Гц, гироскоп ±2000 °/с, акселерометр ±8 g, data ready на INT1.
namespace imu {

bool    begin();
bool    read(float gyroDps[3], float accG[3]);
uint8_t addr();       // 0 — не найден
uint8_t chipId();     // ID последнего опрошенного кандидата
const char* model();  // "LSM6DS3", … или "—"
const String& scan(); // адреса на шине при старте
uint32_t intCount();  // фронтов на INT1 с момента старта

}

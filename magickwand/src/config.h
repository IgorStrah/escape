#pragma once
#include <Arduino.h>

#define FW_VERSION "0.21"

// ---- Пины: плата magik_wand (ESP32-C3FH4) = прототип на C3 SuperMini ----
// 2, 8, 9 — strapping, 18/19 — USB: под периферию не берём.
#define PIN_FG_ALRT  0    // MAX17048 ALRT (на плате magik_wand)
#define PIN_CHRG     1    // TP4054 CHRG: LOW — идёт зарядка (на плате magik_wand)
#define PIN_SDA      5
#define PIN_SCL      6
#define PIN_IMU_INT  3    // LSM6DS3 INT1 (data ready — для самотеста)
#define PIN_IR       4    // ИК-светодиод (на плате — прямо с GPIO через 49,9 Ом)
#define PIN_VIBRO    7    // вибромотор через транзистор, ШИМ
#define PIN_LED      10   // WS2812 на кончике («Люмос»)
#define PIN_STATUS   8    // синий светодиод SuperMini, активный LOW (на плате — только подтяжка)
#define PIN_BOOT     9    // кнопка BOOT: зажата при включении → своя точка доступа

// ---- Отсчёты ----
#define SAMPLE_MS    5    // 200 Гц
#define N_PTS        64   // жест любой длины → 64 точки
#define N_CH         7    // направление кончика (3) + ускорение в мире (3) + проворот (1)
#define CAP_MAX      640  // до 3,2 с сырых отсчётов
#define PREROLL_MAX  64
#define RAW_STEP_MS  10   // попытка целиком для сравнения с открытым концом: точка каждые 10 мс
#define RAW_MAX      260  // до 2,6 с

// ---- Заклинания ----
#define MAX_SPELLS   11   // 0 = «шум» (отказ), 1..10 — заклинания
#define MAX_TPL      8    // эталонов на заклинание
#define MAX_CODES    4    // ИК-кодов на заклинание
#define IR_CODE_BASE 1111000000UL   // как у старой палочки: заклинание N → 1111000000+N

// ---- Сеть ----
#define STA_TIMEOUT_MS      35000UL           // нет сети 35 с → своя точка доступа
#define AP_IDLE_OFF_MS      (3UL * 60UL * 1000UL)   // к своей точке за 3 мин никто не подключился → Wi-Fi выкл
#define AP_PASS             "wandwand"
#define OTA_PASS            "wand"
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)

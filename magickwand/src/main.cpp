/*
 * Волшебная палочка (escape/magickwand)
 * ESP32-C3 SuperMini + LSM6DS3 + ИК-светодиод + вибромотор + WS2812 на кончике.
 *
 * Игрок: замер → палочка слабо задрожала («готов») → жест 0,4–2,5 с → палочка снова замерла →
 *        распознавание по эталонам → короткое нарастающее вибро + ИК-коды заклинания.
 *        Не узнала — ничего.
 * Настройка: веб-морда http://wand-N.local (или IP) — тренировка, эталоны, настройки, самотест, OTA.
 * Wi-Fi: weasgley; нет сети 35 с или BOOT зажата при включении — своя точка wand-N / wandwand.
 *        Переключатель «выключать Wi-Fi после первого заклинания» (по умолчанию выкл).
 */
#include <Arduino.h>
#include <WiFi.h>
#include "config.h"
#include "settings.h"
#include "motion.h"
#include "spells.h"
#include "feedback.h"
#include "ir_tx.h"
#include "net.h"
#include "web.h"
#include "app.h"
#include "imu.h"
#include "battery.h"

namespace app {
motion::Attempt last;
spells::Result  lastRes;
bool            hasLast = false;
bool            lastTraining = false;
HistItem        hist[HIST_N];
int             histCount = 0;

static uint32_t s_trainUntil = 0;
void markTraining() { s_trainUntil = millis() + 4000; }
bool training() { return (int32_t)(s_trainUntil - millis()) > 0; }
}

static void onAttempt(const motion::Attempt& a) {
  bool training = app::training();
  spells::Result r = spells::recognize(a);

  if (r.accepted) {
    feedback::vibroOk();
    const spells::Meta& m = spells::meta[r.spell];
    // Люмос — переключатель: первый раз зажигает кончик, второй (пока горит) — гасит. ИК уходит оба раза.
    if (m.lumos) { if (feedback::lumosOn()) feedback::lumosOff(); else feedback::lumos(cfg.lumosSec); }
    if (!training || cfg.irInTraining) ir::sendCodes(m.codes, m.nCodes);
  }

  app::last = a;
  app::lastRes = r;
  app::hasLast = true;
  app::lastTraining = training;
  app::HistItem& h = app::hist[app::histCount % app::HIST_N];
  h = {a.seq, a.durMs, r.spell, r.second, r.score, r.secondScore, r.accepted, (uint8_t)training, r.reason, a.gapMs, (uint8_t)(WiFi.status() == WL_CONNECTED)};
  app::histCount++;

  Serial.printf("[cast] #%u %u мс → %d (%s) score %d / второй %d (%d), %u мкс%s\n",
                a.seq, a.durMs, r.spell, r.reason,
                r.score == UINT32_MAX ? -1 : (int)r.score, r.second,
                r.secondScore == UINT32_MAX ? -1 : (int)r.secondScore, r.us,
                training ? " [тренировка]" : "");

  if (r.accepted && !training && cfg.wifiOffAfterCast && !net::otaPending()) net::turnOff();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== Волшебная палочка " FW_VERSION " ==="));

  pinMode(PIN_BOOT, INPUT_PULLUP);
  bool forceAp = digitalRead(PIN_BOOT) == LOW;

  settingsLoad();
  feedback::begin();
  ir::begin();
  spells::begin();

  if (motion::begin()) Serial.printf("[IMU] %s 0x%02X OK\n", imu::model(), imu::addr());
  else Serial.printf("[IMU] датчик не найден (шина: %s, id 0x%02X)\n", imu::scan().c_str(), imu::chipId());

  if (battery::present()) Serial.printf("[BAT] MAX17048: %.2f В, %.0f%%%s\n", battery::volts(), battery::percent(), battery::charging() ? ", заряжается" : "");
  else Serial.println("[BAT] MAX17048 нет (прототип на SuperMini)");

  net::begin(forceAp);
  web::begin();
  Serial.printf("[net] %s, точка доступа принудительно: %s\n", net::host().c_str(), forceAp ? "да" : "нет");
}

void loop() {
  static motion::Attempt a;
  if (motion::takeAttempt(a)) onAttempt(a);
  net::loop();
  web::loop();
  feedback::loop();
  delay(2);
}

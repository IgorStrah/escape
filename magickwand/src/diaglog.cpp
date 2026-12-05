#include "diaglog.h"
#include "config.h"
#include "motion.h"
#include "feedback.h"
#include "battery.h"
#include <LittleFS.h>
#include <Preferences.h>
#include <stdarg.h>
#include "esp_system.h"

namespace diaglog {

static const char* F_CUR = "/diag.txt";
static const char* F_OLD = "/diag.old";
static const size_t MAX_SIZE = 16 * 1024;
static SemaphoreHandle_t s_mx = nullptr;
static volatile uint32_t s_loops = 0;
static volatile uint32_t s_offAt = 0;   // millis() выключения Wi-Fi, 0 — не выключали

static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "включение питания";
    case ESP_RST_SW:        return "программная перезагрузка";
    case ESP_RST_PANIC:     return "СБОЙ (panic)";
    case ESP_RST_INT_WDT:   return "СТОРОЖ прерываний (int wdt)";
    case ESP_RST_TASK_WDT:  return "СТОРОЖ задач (task wdt)";
    case ESP_RST_WDT:       return "СТОРОЖ (wdt)";
    case ESP_RST_BROWNOUT:  return "ПРОСАДКА ПИТАНИЯ (brownout)";
    case ESP_RST_DEEPSLEEP: return "выход из сна";
    case ESP_RST_EXT:       return "внешний сброс (EN)";
    default:                return "другое";
  }
}

void log(const char* fmt, ...) {
  char buf[200];
  uint32_t t = millis();
  int n = snprintf(buf, sizeof(buf), "%5lu.%01lu ", (unsigned long)(t / 1000), (unsigned long)(t % 1000 / 100));
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf + n, sizeof(buf) - n, fmt, ap);
  va_end(ap);
  Serial.printf("[diag] %s\n", buf);
  if (!s_mx) return;
  xSemaphoreTake(s_mx, portMAX_DELAY);
  File f = LittleFS.open(F_CUR, "a");
  if (f) {
    bool full = f.size() > MAX_SIZE;
    f.println(buf);
    f.close();
    if (full) { LittleFS.remove(F_OLD); LittleFS.rename(F_CUR, F_OLD); }
  }
  xSemaphoreGive(s_mx);
}

void loopTick() { s_loops++; }

void wifiOff(const char* why) {
  log("Wi-Fi ВЫКЛ: %s", why);
  s_offAt = millis();
}

// Отдельная задача: пишет, живы ли датчик (отсчёты), основной цикл (loop) и вибро.
static void pulse(void*) {
  uint32_t lastLog = 0, lastLoops = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    if (!s_offAt) continue;
    uint32_t since = millis() - s_offAt;
    uint32_t every = since < 180000 ? 5000 : 60000;
    if (since < 1500 || millis() - lastLog >= every) {
      lastLog = millis();
      uint32_t l = s_loops;
      log("пульс: датчик %.0f Гц ошибок %lu | loop +%lu | сост %d | вибро %d | heap %u | бат %.0f%%",
          motion::rateHz(), (unsigned long)motion::errors(), (unsigned long)(l - lastLoops),
          (int)motion::state(), feedback::vibroRunning() ? 1 : 0, (unsigned)ESP.getFreeHeap(), battery::percent());
      lastLoops = l;
    }
  }
}

void begin() {
  s_mx = xSemaphoreCreateMutex();
  Preferences p;
  p.begin("diag", false);
  uint32_t n = p.getUInt("boots", 0) + 1;
  p.putUInt("boots", n);
  p.end();
  log("=== загрузка #%lu, fw %s, причина: %s", (unsigned long)n, FW_VERSION, resetName(esp_reset_reason()));
  xTaskCreate(pulse, "diag", 3072, nullptr, 1, nullptr);
}

String read() {
  String o;
  if (!s_mx) return o;
  xSemaphoreTake(s_mx, portMAX_DELAY);
  for (const char* fn : {F_OLD, F_CUR}) {
    File f = LittleFS.open(fn, "r");
    if (f) { o += f.readString(); f.close(); }
  }
  xSemaphoreGive(s_mx);
  return o;
}

}

// ======================= ESP32 Light Node =======================
// Arduino IDE compatible version
// WS2812 LED strip + Wi-Fi + MQTT (PubSubClient) + OTA updates
//
// THREE MODES:
// 1) SOFT_WHITE  - мягкий белый свет
// 2) HORROR      - вспышки белого/синего -> плавный красный -> красный пульс
// 3) FLICKER     - оригинальный horror flicker (зоны)
//
// БИБЛИОТЕКИ:
//  - Adafruit NeoPixel
//  - PubSubClient
//  - ArduinoOTA
// ================================================================

#include <Arduino.h>
#include <WiFi.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

#define WIFI_DIAG 1   // временная диагностика Wi-Fi (скан + причины отключения); 0 — выключить
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Adafruit_NeoPixel.h>

// ======================= НАСТРОЙКИ =======================

// --- Wi-Fi ---
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* WIFI_SSID     = "LMT-5DA0";
#else
const char* WIFI_SSID     = "weasgley";
#endif
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* WIFI_PASSWORD = "IH7R9QCREC";
#else
const char* WIFI_PASSWORD = "weasgley123";
#endif

// --- MQTT broker ---
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* MQTT_BROKER_HOST = "192.168.8.177";
#else
const char* MQTT_BROKER_HOST = "quest-hub.local";
#endif
const uint16_t MQTT_BROKER_PORT = 1883;

// --- Идентичность ноды (МЕНЯЙ НА КАЖДОЙ ПЛАТЕ!) ---
const char* LIGHT_TYPE  = "light";
const char* LIGHT_NAME  = "room1";   // room1 / room2 / room3
const char* LIGHT_GROUP = "floor1";  // "" чтобы отключить групповой топик

// --- LED strip ---
#define LED_PIN        2
#define LED_COUNT      360
#define LED_BRIGHTNESS 255

// --- Heartbeat ---
#define HEARTBEAT_PERIOD_MS 5000

// --- HORROR mode settings ---
#define HORROR_STROBE_MIN_MS      10000  // мин длительность фазы стробов
#define HORROR_STROBE_MAX_MS      20000  // макс длительность фазы стробов
#define HORROR_STROBE_FLASH_MS    100    // длительность одной вспышки
#define HORROR_STROBE_INTERVAL_MS 200    // интервал между вспышками (мин)
#define HORROR_REDUP_MS           3000   // время нарастания красного
#define HORROR_RED_MIN_BRIGHTNESS 0.15f
#define HORROR_RED_MAX_BRIGHTNESS 0.70f

float g_horror_pulse_amount = 0.3f;
float g_horror_pulse_speed  = 1.0f;
float g_horror_blue_freq    = 0.5f;

#define HORROR_BLUE_FLASH_MIN_LEN 5
#define HORROR_BLUE_FLASH_MAX_LEN 20
#define HORROR_BLUE_FLASH_DURATION_MS 150

// --- FLICKER zones ---
#define N_ZONES 6
#define ZONE_LEN (LED_COUNT / N_ZONES)

int   g_hue_deg           = 200;
float g_global_min_level  = 0.35f;
float g_global_max_level  = 0.85f;

// --- TOILET mode ---
#define TOILET_START_LED  300
#define TOILET_END_LED    360

// ======================= TYPES =======================

enum LightMode {
  MODE_OFF = 0,
  MODE_SOFT_WHITE,
  MODE_HORROR,
  MODE_FLICKER,
  MODE_TOILET
};

enum HorrorPhase {
  HORROR_PHASE_STROBE = 0,   // быстрые вспышки белого/синего
  HORROR_PHASE_REDUP,        // плавное нарастание красного
  HORROR_PHASE_RED_PULSE     // красный пульс + синие вспышки
};

enum FlickerPhase {
  PHASE_STABLE = 0,
  PHASE_DIMMING,
  PHASE_SPARKS,
  PHASE_RECOVER
};

struct ZoneState {
  FlickerPhase phase;
  float stable_level;
  float min_level;
  float cur_level;
  float start_level;
  float target_level;
  uint32_t phase_start_ms;
  uint32_t phase_end_ms;
};

struct BlueFlash {
  int start_led;
  int length;
  uint32_t start_ms;
  bool active;
};

#define MAX_BLUE_FLASHES 10

// ======================= GLOBALS =======================

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

WiFiClient espClient;
PubSubClient mqtt(espClient);

// Light state
bool g_on = false;
LightMode g_mode = MODE_SOFT_WHITE;

// Horror mode state
HorrorPhase g_horror_phase = HORROR_PHASE_STROBE;
uint32_t g_horror_phase_start_ms = 0;
uint32_t g_horror_strobe_duration_ms = 15000; // рандомная длина фазы стробов
uint32_t g_horror_next_flash_ms = 0;          // когда следующая вспышка
bool     g_horror_flash_active = false;        // сейчас горит вспышка?
uint32_t g_horror_flash_start_ms = 0;         // когда началась вспышка
bool     g_horror_flash_is_blue = false;       // синяя или белая вспышка
BlueFlash g_blue_flashes[MAX_BLUE_FLASHES];

// Flicker zone state
ZoneState g_zone[N_ZONES];

bool g_last_light_active = false;
uint32_t g_last_heartbeat_ms = 0;

// Topics
char topic_state[96];
char topic_info[96];
char topic_cmd[96];
char topic_mode[96];
char topic_buttons[96];
char topic_cmd_all[96];
char topic_cmd_group[96];

// ======================= UTILS =======================

float frand(float a, float b) {
  return a + (b - a) * (random(65536) / 65535.0f);
}

float fclamp(float val, float min_val, float max_val) {
  if (val < min_val) return min_val;
  if (val > max_val) return max_val;
  return val;
}

void hsv_to_rgb(int h_deg, float s, float v, uint8_t* r, uint8_t* g, uint8_t* b) {
  float h = (float)((h_deg % 360 + 360) % 360) / 60.0f;
  int i = (int)floor(h);
  float f = h - (float)i;
  float p = v * (1.0f - s);
  float q = v * (1.0f - s * f);
  float t = v * (1.0f - s * (1.0f - f));

  float rf, gf, bf;
  switch (i) {
    default:
    case 0: rf = v; gf = t; bf = p; break;
    case 1: rf = q; gf = v; bf = p; break;
    case 2: rf = p; gf = v; bf = t; break;
    case 3: rf = p; gf = q; bf = v; break;
    case 4: rf = t; gf = p; bf = v; break;
    case 5: rf = v; gf = p; bf = q; break;
  }

  *r = (uint8_t)(rf * 255.0f);
  *g = (uint8_t)(gf * 255.0f);
  *b = (uint8_t)(bf * 255.0f);
}

// ======================= LED FUNCTIONS =======================

void led_all_off() {
  strip.clear();
  strip.show();
}

void led_apply_soft_white() {
  uint8_t r = (uint8_t)(0.90f * 255.0f);
  uint8_t g = (uint8_t)(0.85f * 255.0f);
  uint8_t b = (uint8_t)(0.70f * 255.0f);
  for (int i = 0; i < LED_COUNT; i++) {
    strip.setPixelColor(i, strip.Color(r, g, b));
  }
  strip.show();
}

void led_apply_toilet() {
  strip.clear();
  uint8_t r = (uint8_t)(0.90f * 255.0f);
  uint8_t g = (uint8_t)(0.85f * 255.0f);
  uint8_t b = (uint8_t)(0.70f * 255.0f);
  for (int i = TOILET_START_LED; i < TOILET_END_LED && i < LED_COUNT; i++) {
    strip.setPixelColor(i, strip.Color(r, g, b));
  }
  strip.show();
}

// ======================= MODE: HORROR =======================

void horror_init() {
  g_horror_phase = HORROR_PHASE_STROBE;
  g_horror_phase_start_ms = millis();
  g_horror_strobe_duration_ms = (uint32_t)frand(HORROR_STROBE_MIN_MS, HORROR_STROBE_MAX_MS);
  g_horror_flash_active = false;
  g_horror_next_flash_ms = millis() + (uint32_t)frand(200, 1500);

  for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
    g_blue_flashes[i].active = false;
  }
}

void horror_spawn_blue_flash() {
  for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
    if (!g_blue_flashes[i].active) {
      g_blue_flashes[i].start_led = random(LED_COUNT);
      g_blue_flashes[i].length = random(HORROR_BLUE_FLASH_MIN_LEN, HORROR_BLUE_FLASH_MAX_LEN + 1);
      g_blue_flashes[i].start_ms = millis();
      g_blue_flashes[i].active = true;
      break;
    }
  }
}

void horror_update_frame() {
  uint32_t now = millis();
  uint32_t elapsed = now - g_horror_phase_start_ms;

  // --- Переходы между фазами ---
  if (g_horror_phase == HORROR_PHASE_STROBE && elapsed >= g_horror_strobe_duration_ms) {
    g_horror_phase = HORROR_PHASE_REDUP;
    g_horror_phase_start_ms = now;
    g_horror_flash_active = false;
    strip.clear();
    strip.show();
    return;
  }
  if (g_horror_phase == HORROR_PHASE_REDUP && elapsed >= HORROR_REDUP_MS) {
    g_horror_phase = HORROR_PHASE_RED_PULSE;
    g_horror_phase_start_ms = now;
    return;
  }

  // --- Фаза 1: стробы белого и синего ---
  if (g_horror_phase == HORROR_PHASE_STROBE) {
    strip.clear();

    if (g_horror_flash_active) {
      uint32_t flash_age = now - g_horror_flash_start_ms;
      if (flash_age >= HORROR_STROBE_FLASH_MS) {
        g_horror_flash_active = false;
        // После вспышки — либо очень короткая пауза (серия), либо длинная тишина
        // 40% шанс — следующая вспышка через 50-200мс (серия)
        // 60% шанс — пауза 800-4000мс (тишина)
        if (random(10) < 4) {
          g_horror_next_flash_ms = now + (uint32_t)frand(50, 200);
        } else {
          g_horror_next_flash_ms = now + (uint32_t)frand(800, 4000);
        }
      } else {
        if (g_horror_flash_is_blue) {
          int start = random(LED_COUNT - 30);
          int len   = random(10, 40);
          for (int i = start; i < start + len && i < LED_COUNT; i++) {
            strip.setPixelColor(i, strip.Color(0, 0, 220));
          }
        } else {
          for (int i = 0; i < LED_COUNT; i++) {
            strip.setPixelColor(i, strip.Color(220, 220, 220));
          }
        }
      }
    } else {
      if (now >= g_horror_next_flash_ms) {
        g_horror_flash_active   = true;
        g_horror_flash_start_ms = now;
        g_horror_flash_is_blue  = (random(10) < 3);
      }
    }

    strip.show();
    return;
  }

  // --- Фаза 2: нарастание красного ---
  if (g_horror_phase == HORROR_PHASE_REDUP) {
    float t = (float)elapsed / (float)HORROR_REDUP_MS;
    t = fclamp(t, 0.0f, 1.0f);
    float brightness = HORROR_RED_MIN_BRIGHTNESS + t * (HORROR_RED_MAX_BRIGHTNESS - HORROR_RED_MIN_BRIGHTNESS);
    uint8_t red = (uint8_t)(brightness * 255.0f);
    for (int i = 0; i < LED_COUNT; i++) {
      strip.setPixelColor(i, strip.Color(red, 0, 0));
    }
    strip.show();
    return;
  }

  // --- Фаза 3: красный пульс + синие вспышки ---
  if (g_horror_phase == HORROR_PHASE_RED_PULSE) {
    float t = (float)now / 1000.0f;
    float pulse = 0.5f + 0.5f * sin(t * 2.0f * PI * g_horror_pulse_speed);

    float base_brightness = HORROR_RED_MIN_BRIGHTNESS +
                            (HORROR_RED_MAX_BRIGHTNESS - HORROR_RED_MIN_BRIGHTNESS) *
                            (1.0f - g_horror_pulse_amount);
    float brightness = base_brightness + pulse * g_horror_pulse_amount *
                       (HORROR_RED_MAX_BRIGHTNESS - HORROR_RED_MIN_BRIGHTNESS);
    brightness = fclamp(brightness, HORROR_RED_MIN_BRIGHTNESS, HORROR_RED_MAX_BRIGHTNESS);
    uint8_t red = (uint8_t)(brightness * 255.0f);

    for (int i = 0; i < LED_COUNT; i++) {
      strip.setPixelColor(i, strip.Color(red, 0, 0));
    }

    if (g_horror_blue_freq > 0.001f && frand(0.0f, 1.0f) < g_horror_blue_freq * 0.02f) {
      horror_spawn_blue_flash();
    }

    for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
      if (!g_blue_flashes[i].active) continue;
      uint32_t flash_age = now - g_blue_flashes[i].start_ms;
      if (flash_age > HORROR_BLUE_FLASH_DURATION_MS) {
        g_blue_flashes[i].active = false;
        continue;
      }
      float flash_progress = (float)flash_age / (float)HORROR_BLUE_FLASH_DURATION_MS;
      float intensity = (flash_progress < 0.3f)
                        ? flash_progress / 0.3f
                        : 1.0f - (flash_progress - 0.3f) / 0.7f;
      intensity = fclamp(intensity, 0.0f, 1.0f);
      uint8_t blue = (uint8_t)(intensity * 255.0f);
      int start = g_blue_flashes[i].start_led;
      int end   = start + g_blue_flashes[i].length;
      if (end > LED_COUNT) end = LED_COUNT;
      for (int j = start; j < end; j++) {
        strip.setPixelColor(j, strip.Color(0, 0, blue));
      }
    }

    strip.show();
  }
}

// ======================= MODE: FLICKER =======================

void zone_set_phase_stable(ZoneState* z, bool is_first_type) {
  z->phase = PHASE_STABLE;
  z->stable_level = frand(0.75f, 0.85f);
  z->min_level = is_first_type ? frand(0.38f, 0.45f) : frand(0.42f, 0.50f);
  z->start_level = z->stable_level;
  z->target_level = z->stable_level;
  z->cur_level = z->stable_level;
  uint32_t now = millis();
  uint32_t dur = (uint32_t)frand(3000.0f, 7000.0f);
  z->phase_start_ms = now;
  z->phase_end_ms = now + dur;
}

void zone_set_phase_dimming(ZoneState* z) {
  z->phase = PHASE_DIMMING;
  z->start_level = z->stable_level;
  z->target_level = z->min_level;
  uint32_t now = millis();
  uint32_t dur = (uint32_t)frand(800.0f, 1600.0f);
  z->phase_start_ms = now;
  z->phase_end_ms = now + dur;
}

void zone_set_phase_sparks(ZoneState* z) {
  z->phase = PHASE_SPARKS;
  z->start_level = z->min_level;
  z->target_level = z->min_level;
  uint32_t now = millis();
  uint32_t dur = (uint32_t)frand(800.0f, 2000.0f);
  z->phase_start_ms = now;
  z->phase_end_ms = now + dur;
}

void zone_set_phase_recover(ZoneState* z) {
  z->phase = PHASE_RECOVER;
  z->start_level = z->min_level;
  z->target_level = z->stable_level;
  uint32_t now = millis();
  uint32_t dur = (uint32_t)frand(1200.0f, 2500.0f);
  z->phase_start_ms = now;
  z->phase_end_ms = now + dur;
}

float zone_update(ZoneState* z, bool is_first_type) {
  uint32_t now = millis();
  if (now >= z->phase_end_ms) {
    switch (z->phase) {
      case PHASE_STABLE:  zone_set_phase_dimming(z);  break;
      case PHASE_DIMMING: zone_set_phase_sparks(z);   break;
      case PHASE_SPARKS:  zone_set_phase_recover(z);  break;
      case PHASE_RECOVER:
      default:            zone_set_phase_stable(z, is_first_type); break;
    }
  }
  float t = 0.0f;
  uint32_t dt = z->phase_end_ms - z->phase_start_ms;
  if (dt > 0) {
    uint32_t elapsed = now - z->phase_start_ms;
    if (elapsed > dt) elapsed = dt;
    t = (float)elapsed / (float)dt;
  }
  float lvl = z->cur_level;
  switch (z->phase) {
    case PHASE_STABLE: {
      lvl = z->stable_level + frand(-0.05f, 0.05f);
      break;
    }
    case PHASE_DIMMING: {
      float base = z->start_level + (z->target_level - z->start_level) * t;
      lvl = base + frand(-0.03f, 0.02f);
      break;
    }
    case PHASE_SPARKS: {
      float base = z->min_level;
      uint32_t seg_ms = (uint32_t)frand(80.0f, 150.0f);
      if (seg_ms < 1) seg_ms = 1;
      uint32_t seg_idx = (now - z->phase_start_ms) / seg_ms;
      bool high = false;
      if (is_first_type) {
        if ((seg_idx % 5) == 1 || (seg_idx % 7) == 3) high = true;
      } else {
        if ((seg_idx % 6) == 2) high = true;
      }
      if (high) base = base + (z->stable_level - base) * frand(0.4f, 1.0f);
      lvl = base + frand(-0.04f, 0.04f);
      break;
    }
    case PHASE_RECOVER: {
      float base = z->start_level + (z->target_level - z->start_level) * t;
      lvl = base + frand(-0.02f, 0.03f);
      break;
    }
  }
  lvl = fclamp(lvl, g_global_min_level, g_global_max_level);
  z->cur_level = lvl;
  return lvl;
}

void flicker_init() {
  for (int z = 0; z < N_ZONES; z++) {
    bool is_first_type = ((z % 2) == 0);
    zone_set_phase_stable(&g_zone[z], is_first_type);
    uint32_t shift = (uint32_t)frand(300.0f, 1800.0f);
    g_zone[z].phase_start_ms += shift;
    g_zone[z].phase_end_ms += shift;
  }
}

void flicker_update_frame() {
  uint8_t rr[N_ZONES], gg[N_ZONES], bb[N_ZONES];
  for (int z = 0; z < N_ZONES; z++) {
    bool is_first_type = ((z % 2) == 0);
    float lvl = zone_update(&g_zone[z], is_first_type);
    float s = 0.2f + (0.6f - lvl) * 0.7f;
    s = fclamp(s, 0.15f, 0.45f);
    hsv_to_rgb(g_hue_deg, s, lvl, &rr[z], &gg[z], &bb[z]);
  }
  for (int z = 0; z < N_ZONES; z++) {
    int start = z * ZONE_LEN;
    int end = start + ZONE_LEN;
    if (end > LED_COUNT) end = LED_COUNT;
    for (int i = start; i < end; i++) {
      strip.setPixelColor(i, strip.Color(rr[z], gg[z], bb[z]));
    }
  }
  strip.show();
}

// ======================= MQTT PUBLISH =======================

void mqtt_publish_state_info() {
  if (!mqtt.connected()) return;
  const char* state_str = g_on ? "ON" : "OFF";
  const char* mode_str = "OFF";
  if (g_on) {
    switch (g_mode) {
      case MODE_SOFT_WHITE: mode_str = "SOFT_WHITE"; break;
      case MODE_HORROR:     mode_str = "HORROR"; break;
      case MODE_FLICKER:    mode_str = "FLICKER"; break;
      case MODE_TOILET:     mode_str = "TOILET"; break;
      default:              mode_str = "OFF"; break;
    }
  }
  mqtt.publish(topic_state, state_str);
  char info[128];
  snprintf(info, sizeof(info), "state=%s mode=%s", state_str, mode_str);
  mqtt.publish(topic_info, info);

  // rssi — доп. признак "жив и в сети" для хаба
  char t_rssi[96];
  snprintf(t_rssi, sizeof(t_rssi), "quest/%s/%s/rssi", LIGHT_TYPE, LIGHT_NAME);
  mqtt.publish(t_rssi, String(WiFi.RSSI()).c_str());
}

void mqtt_publish_buttons_config() {
  if (!mqtt.connected()) return;
  char buttons_config[512];
  snprintf(buttons_config, sizeof(buttons_config),
           "ON:%s:ON|OFF:%s:OFF|SOFT_WHITE:%s:SOFT_WHITE|HORROR:%s:HORROR|FLICKER:%s:FLICKER|TOILET:%s:TOILET",
           topic_cmd, topic_cmd, topic_mode, topic_mode, topic_mode, topic_mode);
  bool success = mqtt.publish(topic_buttons, buttons_config);
  Serial.println("[MQTT] Published buttons config:");
  Serial.println(buttons_config);
  Serial.print("[MQTT] Publish result: ");
  Serial.println(success ? "SUCCESS" : "FAILED");
}

// ======================= COMMAND HANDLERS =======================

void handle_on_command() {
  g_on = true;
  if (g_mode == MODE_OFF) g_mode = MODE_SOFT_WHITE;
  mqtt_publish_state_info();
}

void handle_off_command() {
  g_on = false;
  led_all_off();
  g_last_light_active = false;
  mqtt_publish_state_info();
}

void handle_mode_change(LightMode new_mode) {
  if (g_mode == new_mode) return;
  g_mode = new_mode;
  if (new_mode == MODE_HORROR) horror_init();
  else if (new_mode == MODE_FLICKER) flicker_init();
  mqtt_publish_state_info();
}

// ======================= MQTT CALLBACK =======================

void mqtt_callback(char* topic, byte* payload, unsigned int length) {
  char msg[256];
  if (length >= sizeof(msg)) length = sizeof(msg) - 1;
  memcpy(msg, payload, length);
  msg[length] = '\0';

  Serial.print("[MQTT] ");
  Serial.print(topic);
  Serial.print(" -> ");
  Serial.println(msg);

  bool is_self_cmd  = (strcmp(topic, topic_cmd) == 0);
  bool is_all_cmd   = (strcmp(topic, topic_cmd_all) == 0);
  bool is_group_cmd = (topic_cmd_group[0] != '\0' && strcmp(topic, topic_cmd_group) == 0);

  if (is_self_cmd || is_all_cmd || is_group_cmd) {
    if (strcasecmp(msg, "ON") == 0)  handle_on_command();
    else if (strcasecmp(msg, "OFF") == 0) handle_off_command();
    return;
  }

  if (strcmp(topic, topic_mode) == 0) {
    if      (strcasecmp(msg, "SOFT_WHITE") == 0) handle_mode_change(MODE_SOFT_WHITE);
    else if (strcasecmp(msg, "HORROR")     == 0) handle_mode_change(MODE_HORROR);
    else if (strcasecmp(msg, "FLICKER")    == 0) handle_mode_change(MODE_FLICKER);
    else if (strcasecmp(msg, "TOILET")     == 0) handle_mode_change(MODE_TOILET);
  }
}

// ======================= MQTT RECONNECT =======================

void mqtt_reconnect() {
  static unsigned long last_attempt = 0;
  if (millis() - last_attempt < 5000) return;
  last_attempt = millis();
  if (!mqtt.connected()) {
    Serial.print("[MQTT] Reconnecting...");
    char client_id[32];
    snprintf(client_id, sizeof(client_id), "light_%s", LIGHT_NAME);
    if (mqtt.connect(client_id)) {
      Serial.println(" OK!");
      mqtt.subscribe(topic_cmd);
      mqtt.subscribe(topic_cmd_all);
      if (topic_cmd_group[0] != '\0') mqtt.subscribe(topic_cmd_group);
      mqtt.subscribe(topic_mode);
      delay(500);
      mqtt_publish_buttons_config();
      mqtt_publish_state_info();
    } else {
      Serial.print(" FAILED, rc=");
      Serial.println(mqtt.state());
    }
  }
}

// ======================= SETUP =======================


// ---- Wi-Fi: выбор самой сильной точки + сторож слабого сигнала ----
// Две Cisco с одним SSID: по умолчанию ESP цепляется к ПЕРВОЙ найденной и сам не переходит.
// Если rssi хуже WEAK_RSSI_DBM дольше WEAK_RSSI_HOLD_MS — переподключаемся (с сортировкой по сигналу).
#define WEAK_RSSI_DBM      -86
#define WEAK_RSSI_HOLD_MS  60000UL
#define ROAM_COOLDOWN_MS   600000UL   // не чаще раза в 10 мин, если лучше точки всё равно нет
static uint32_t g_weak_since = 0, g_last_roam = 0;

void wifi_prefer_strongest() {
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
}

void wifi_roam_check() {
  if (WiFi.status() != WL_CONNECTED) { g_weak_since = 0; return; }
  int r = WiFi.RSSI();
  if (r == 0 || r > WEAK_RSSI_DBM) { g_weak_since = 0; return; }
  uint32_t now = millis();
  if (!g_weak_since) { g_weak_since = now; return; }
  if (now - g_weak_since < WEAK_RSSI_HOLD_MS) return;
  if (g_last_roam && now - g_last_roam < ROAM_COOLDOWN_MS) return;
  Serial.printf("[WiFi] rssi %d dBm хуже %d дольше минуты — ищу точку сильнее (%s)\n",
                r, WEAK_RSSI_DBM, WiFi.BSSIDstr().c_str());
  g_last_roam = now; g_weak_since = 0;
  WiFi.disconnect();
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void setup() {
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== ESP32 Light Node (PubSubClient) ===");

  strip.begin();
  strip.setBrightness(LED_BRIGHTNESS);
  strip.clear();
  strip.show();
  Serial.println("[LED] Strip initialized");

  snprintf(topic_state,     sizeof(topic_state),     "quest/%s/%s/state",   LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_info,      sizeof(topic_info),      "quest/%s/%s/info",    LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_cmd,       sizeof(topic_cmd),       "quest/%s/%s/cmd",     LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_mode,      sizeof(topic_mode),      "quest/%s/%s/mode",    LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_buttons,   sizeof(topic_buttons),   "quest/%s/%s/buttons", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_cmd_all,   sizeof(topic_cmd_all),   "quest/%s/all/cmd",    LIGHT_TYPE);
  if (LIGHT_GROUP[0] != '\0') {
    snprintf(topic_cmd_group, sizeof(topic_cmd_group), "quest/%s/%s/cmd", LIGHT_TYPE, LIGHT_GROUP);
  } else {
    topic_cmd_group[0] = '\0';
  }

  WiFi.mode(WIFI_STA);

#if WIFI_DIAG
  // ДИАГНОСТИКА: что слышим в эфире и почему не подключаемся
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
    Serial.printf("[WiFi] DISCONNECTED reason=%d (%s)\n",
                  info.wifi_sta_disconnected.reason,
                  WiFi.disconnectReasonName((wifi_err_reason_t)info.wifi_sta_disconnected.reason));
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
    Serial.printf("[WiFi] CONNECTED to %02X:%02X:%02X:%02X:%02X:%02X ch=%d\n",
                  info.wifi_sta_connected.bssid[0], info.wifi_sta_connected.bssid[1], info.wifi_sta_connected.bssid[2],
                  info.wifi_sta_connected.bssid[3], info.wifi_sta_connected.bssid[4], info.wifi_sta_connected.bssid[5],
                  info.wifi_sta_connected.channel);
  }, ARDUINO_EVENT_WIFI_STA_CONNECTED);
  {
    int n = WiFi.scanNetworks();
    Serial.printf("[SCAN] %d networks:\n", n);
    for (int i = 0; i < n; i++)
      Serial.printf("[SCAN] %-20s %s ch=%2d rssi=%d enc=%d\n", WiFi.SSID(i).c_str(),
                    WiFi.BSSIDstr(i).c_str(), WiFi.channel(i), WiFi.RSSI(i), WiFi.encryptionType(i));
    WiFi.scanDelete();
  }
#endif
  // Было: статический IP 192.168.8.169 (старая сеть LMT-5DA0). В weasgley — DHCP, как у остальных светильников.

  wifi_prefer_strongest();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  // C3 SuperMini без доработки: на полной мощности AUTH_EXPIRE — тогда раскомментировать.
  // Текущая плата с проволочной антенной 31 мм — работает на максимуме.
  // WiFi.setTxPower(WIFI_POWER_8_5dBm);
  Serial.print("[WiFi] Connecting to ");
  Serial.println(WIFI_SSID);
  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 60) {
    delay(500);
    Serial.print(".");
    retries++;
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] FAILED to connect!");
    ESP.restart();
  }
  Serial.print("[WiFi] Connected! IP: ");
  Serial.println(WiFi.localIP());

  char hostname[32];
  snprintf(hostname, sizeof(hostname), "sh-light2");
  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.setPassword("silent");
  ArduinoOTA.onStart([]() { Serial.println("[OTA] Start updating"); led_all_off(); });
  ArduinoOTA.onEnd([]()   { Serial.println("\n[OTA] Complete!"); });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("[OTA] Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA] Error[%u]: ", error);
    if      (error == OTA_AUTH_ERROR)    Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR)   Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR)     Serial.println("End Failed");
  });
  ArduinoOTA.begin();
  Serial.print("[OTA] Ready! Hostname: ");
  Serial.println(hostname);

  mqtt.setServer(MQTT_BROKER_HOST, MQTT_BROKER_PORT);
  mqtt.setCallback(mqtt_callback);
  mqtt.setBufferSize(512);

  g_on = false;
  g_mode = MODE_SOFT_WHITE;
  g_last_light_active = false;
  g_last_heartbeat_ms = millis();

  Serial.println("=== Ready! ===");
}

// ======================= LOOP =======================

static void ota_confirm_or_rollback() {
  if (!g_ota_pending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending = false;
    Serial.println("[OTA] сеть и хаб есть — прошивка ПОДТВЕРЖДЕНА");
  } else if (millis() > ROLLBACK_TIMEOUT_MS) {
    Serial.println("[OTA] нет сети/хаба 5 мин — ОТКАТ на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

void loop() {
  ota_confirm_or_rollback();
  wifi_roam_check();
  ArduinoOTA.handle();

  if (!mqtt.connected()) mqtt_reconnect();
  mqtt.loop();

  if (g_on) {
    if (g_mode == MODE_SOFT_WHITE) {
      if (!g_last_light_active) {
        led_apply_soft_white();
        g_last_light_active = true;
      }
    } else if (g_mode == MODE_TOILET) {
      if (!g_last_light_active) {
        led_apply_toilet();
        g_last_light_active = true;
      }
    } else if (g_mode == MODE_HORROR) {
      horror_update_frame();
      g_last_light_active = true;
    } else if (g_mode == MODE_FLICKER) {
      flicker_update_frame();
      g_last_light_active = true;
    }
  } else {
    if (g_last_light_active) {
      led_all_off();
      g_last_light_active = false;
    }
  }

  if (millis() - g_last_heartbeat_ms >= HEARTBEAT_PERIOD_MS) {
    mqtt_publish_state_info();
    g_last_heartbeat_ms = millis();
  }

  delay(20);
}
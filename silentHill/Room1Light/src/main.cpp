// ======================= ESP32 Light Node - Room 0 (v2 - Instant ACK) =======================
// Arduino IDE version
// WS2812 LED strip + Wi-Fi + MQTT (PubSubClient) + OTA
//
// FOUR MODES:
// 1) SOFT_WHITE  - просто белый свет
// 2) FLICKER     - белый свет мигает секциями (хоррор эффект)
// 3) HORROR      - темнота + редкие зловещие синие вспышки (40-50 LED)
// 4) OFF         - выключено
//
// ИЗМЕНЕНИЯ v2:
// - МГНОВЕННЫЙ ОТВЕТ на команды (не ждёт heartbeat)
// - ACK публикация сразу после выполнения
//
// MQTT topics:
//  - quest/light/<NAME>/cmd   : ON / OFF
//  - quest/light/<NAME>/mode  : SOFT_WHITE / FLICKER / HORROR
//  - quest/light/all/cmd      : ON / OFF (для всех)
// ========================================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Adafruit_NeoPixel.h>
#include <esp_task_wdt.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;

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
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* LIGHT_TYPE  = "light0";
#else
const char* LIGHT_TYPE  = "light";
#endif
const char* LIGHT_NAME  = "room0";   // room0 / room1 / room2 / room3
const char* LIGHT_GROUP = "floor1";  // "" чтобы отключить групповой топик

// --- LED strip ---
#define LED_PIN        2
#define LED_COUNT      400
#define LED_BRIGHTNESS 150

// --- Heartbeat ---
#define HEARTBEAT_PERIOD_MS 5000

// --- Watchdog timeout ---
#define WDT_TIMEOUT_SEC 10

// --- HORROR mode settings ---
// Комната тёмная, только редкие синие вспышки
float g_horror_blue_freq = 0.15f;             // Низкая частота = редкие вспышки

// Синие вспышки
#define HORROR_BLUE_FLASH_MIN_LED 40          // 40-50 LED
#define HORROR_BLUE_FLASH_MAX_LED 50
#define HORROR_BLUE_FLASH_MIN_DURATION_MS 100 // 100-150ms
#define HORROR_BLUE_FLASH_MAX_DURATION_MS 150
#define HORROR_BLUE_FLASH_MIN_AMPLITUDE 0.6f  // 40-100% яркости
#define HORROR_BLUE_FLASH_MAX_AMPLITUDE 1.0f
#define MAX_BLUE_FLASHES 8

// --- FLICKER zones ---
#define N_ZONES 6
#define ZONE_LEN (LED_COUNT / N_ZONES)

float g_global_min_level  = 0.35f;
float g_global_max_level  = 0.85f;

// ======================= TYPES =======================

enum LightMode {
  MODE_OFF = 0,
  MODE_SOFT_WHITE,
  MODE_FLICKER,
  MODE_HORROR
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
  float amplitude;
  uint32_t duration;
  uint32_t start_ms;
  bool active;
};

// ======================= GLOBALS =======================

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

WiFiClient espClient;
PubSubClient mqtt(espClient);

// Light state
bool g_on = false;
LightMode g_mode = MODE_SOFT_WHITE;

// Flicker zone state
ZoneState g_zone[N_ZONES];

// Horror mode blue flashes
BlueFlash g_blue_flashes[MAX_BLUE_FLASHES];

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

// ======================= MODE: HORROR =======================

void horror_init() {
  Serial.println("[HORROR] Initializing horror mode");
  
  for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
    g_blue_flashes[i].active = false;
  }
}

void horror_spawn_blue_flash() {
  for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
    if (!g_blue_flashes[i].active) {
      g_blue_flashes[i].start_led = random(LED_COUNT - HORROR_BLUE_FLASH_MAX_LED);
      g_blue_flashes[i].length = random(HORROR_BLUE_FLASH_MIN_LED, HORROR_BLUE_FLASH_MAX_LED + 1);
      g_blue_flashes[i].amplitude = frand(HORROR_BLUE_FLASH_MIN_AMPLITUDE, HORROR_BLUE_FLASH_MAX_AMPLITUDE);
      g_blue_flashes[i].duration = random(HORROR_BLUE_FLASH_MIN_DURATION_MS, HORROR_BLUE_FLASH_MAX_DURATION_MS + 1);
      g_blue_flashes[i].start_ms = millis();
      g_blue_flashes[i].active = true;
      break;
    }
  }
}

void horror_update_frame() {
  uint32_t now = millis();
  
  strip.clear();
  
  if (g_horror_blue_freq > 0.001f && frand(0.0f, 1.0f) < g_horror_blue_freq * 0.02f) {
    horror_spawn_blue_flash();
  }
  
  for (int i = 0; i < MAX_BLUE_FLASHES; i++) {
    if (!g_blue_flashes[i].active) continue;
    
    uint32_t age = now - g_blue_flashes[i].start_ms;
    
    if (age > g_blue_flashes[i].duration) {
      g_blue_flashes[i].active = false;
      continue;
    }
    
    float progress = (float)age / (float)g_blue_flashes[i].duration;
    float intensity;
    
    if (progress < 0.3f) {
      intensity = progress / 0.3f;
    } else {
      intensity = 1.0f - (progress - 0.3f) / 0.7f;
    }
    
    intensity = fclamp(intensity, 0.0f, 1.0f);
    intensity *= g_blue_flashes[i].amplitude;
    
    uint8_t blue = (uint8_t)(intensity * 255.0f);
    
    int start = g_blue_flashes[i].start_led;
    int end = start + g_blue_flashes[i].length;
    if (end > LED_COUNT) end = LED_COUNT;
    
    for (int j = start; j < end; j++) {
      strip.setPixelColor(j, strip.Color(0, 0, blue));
    }
  }
  
  strip.show();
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
      float jitter = frand(-0.05f, 0.05f);
      lvl = z->stable_level + jitter;
      break;
    }
    case PHASE_DIMMING: {
      float base = z->start_level + (z->target_level - z->start_level) * t;
      float jitter = frand(-0.03f, 0.02f);
      lvl = base + jitter;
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
      
      if (high) {
        float peak = z->stable_level;
        base = base + (peak - base) * frand(0.4f, 1.0f);
      }
      
      float jitter = frand(-0.04f, 0.04f);
      lvl = base + jitter;
      break;
    }
    case PHASE_RECOVER: {
      float base = z->start_level + (z->target_level - z->start_level) * t;
      float jitter = frand(-0.02f, 0.03f);
      lvl = base + jitter;
      break;
    }
  }
  
  lvl = fclamp(lvl, g_global_min_level, g_global_max_level);
  z->cur_level = lvl;
  return lvl;
}

void flicker_init() {
  Serial.println("[FLICKER] Initializing flicker mode");
  for (int z = 0; z < N_ZONES; z++) {
    bool is_first_type = ((z % 2) == 0);
    zone_set_phase_stable(&g_zone[z], is_first_type);
    
    uint32_t shift = (uint32_t)frand(300.0f, 1800.0f);
    g_zone[z].phase_start_ms += shift;
    g_zone[z].phase_end_ms += shift;
  }
}

void flicker_update_frame() {
  for (int z = 0; z < N_ZONES; z++) {
    bool is_first_type = ((z % 2) == 0);
    float lvl = zone_update(&g_zone[z], is_first_type);
    
    uint8_t brightness = (uint8_t)(lvl * 255.0f);
    
    int start = z * ZONE_LEN;
    int end = start + ZONE_LEN;
    if (end > LED_COUNT) end = LED_COUNT;
    
    for (int i = start; i < end; i++) {
      strip.setPixelColor(i, strip.Color(brightness, brightness, brightness));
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
      case MODE_FLICKER:    mode_str = "FLICKER"; break;
      case MODE_HORROR:     mode_str = "HORROR"; break;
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
           "ON:%s:ON|OFF:%s:OFF|SOFT_WHITE:%s:SOFT_WHITE|FLICKER:%s:FLICKER|HORROR:%s:HORROR",
           topic_cmd, topic_cmd, topic_mode, topic_mode, topic_mode);
  
  bool success = mqtt.publish(topic_buttons, buttons_config);
  
  Serial.println("[MQTT] Published buttons config");
  Serial.print("[MQTT] Result: ");
  Serial.println(success ? "SUCCESS" : "FAILED");
}

// ======================= COMMAND HANDLERS - v2 INSTANT ACK =======================

void handle_on_command() {
  Serial.println("[CMD] ON");
  g_on = true;
  if (g_mode == MODE_OFF) {
    g_mode = MODE_SOFT_WHITE;
  }
  
  // v2: МГНОВЕННЫЙ ОТВЕТ
  mqtt_publish_state_info();
  
  if (mqtt.connected()) {
    char ack[64];
    const char* mode_name = 
      g_mode == MODE_SOFT_WHITE ? "SOFT_WHITE" :
      g_mode == MODE_FLICKER ? "FLICKER" :
      g_mode == MODE_HORROR ? "HORROR" : "OFF";
    snprintf(ack, sizeof(ack), "ACK:ON mode=%s", mode_name);
    mqtt.publish(topic_info, ack);
    Serial.println("[ACK] Sent immediately");
  }
}

void handle_off_command() {
  Serial.println("[CMD] OFF");
  g_on = false;
  led_all_off();
  g_last_light_active = false;
  
  // v2: МГНОВЕННЫЙ ОТВЕТ
  mqtt_publish_state_info();
  
  if (mqtt.connected()) {
    mqtt.publish(topic_info, "ACK:OFF");
    Serial.println("[ACK] Sent immediately");
  }
}

void handle_mode_change(LightMode new_mode) {
  const char* mode_name = 
    new_mode == MODE_SOFT_WHITE ? "SOFT_WHITE" :
    new_mode == MODE_FLICKER ? "FLICKER" :
    new_mode == MODE_HORROR ? "HORROR" : "OFF";
  
  if (g_mode == new_mode) {
    // Режим уже активен - всё равно отвечаем
    Serial.print("[CMD] Mode already active: ");
    Serial.println(mode_name);
    
    if (mqtt.connected()) {
      char ack[64];
      snprintf(ack, sizeof(ack), "ACK:MODE=%s (already active)", mode_name);
      mqtt.publish(topic_info, ack);
    }
    return;
  }
  
  Serial.print("[CMD] Mode change: ");
  Serial.println(mode_name);
  
  g_mode = new_mode;
  
  if (new_mode == MODE_FLICKER) {
    flicker_init();
  } else if (new_mode == MODE_HORROR) {
    horror_init();
  }
  
  // v2: МГНОВЕННЫЙ ОТВЕТ
  mqtt_publish_state_info();
  
  if (mqtt.connected()) {
    char ack[64];
    snprintf(ack, sizeof(ack), "ACK:MODE=%s activated", mode_name);
    mqtt.publish(topic_info, ack);
    Serial.println("[ACK] Sent immediately");
  }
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
  
  bool is_self_cmd = (strcmp(topic, topic_cmd) == 0);
  bool is_all_cmd = (strcmp(topic, topic_cmd_all) == 0);
  bool is_group_cmd = (topic_cmd_group[0] != '\0' && strcmp(topic, topic_cmd_group) == 0);
  
  if (is_self_cmd || is_all_cmd || is_group_cmd) {
    if (strcasecmp(msg, "ON") == 0) {
      handle_on_command();
    } else if (strcasecmp(msg, "OFF") == 0) {
      handle_off_command();
    }
    return;
  }
  
  if (strcmp(topic, topic_mode) == 0) {
    if (strcasecmp(msg, "SOFT_WHITE") == 0) {
      handle_mode_change(MODE_SOFT_WHITE);
    } else if (strcasecmp(msg, "FLICKER") == 0) {
      handle_mode_change(MODE_FLICKER);
    } else if (strcasecmp(msg, "HORROR") == 0) {
      handle_mode_change(MODE_HORROR);
    }
  }
}

// ======================= MQTT RECONNECT =======================

void mqtt_reconnect() {
  static uint32_t last_attempt = 0;
  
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
      if (topic_cmd_group[0] != '\0') {
        mqtt.subscribe(topic_cmd_group);
      }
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

void setup() {
  {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
  }
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("=== ESP32 Light Node room0 - v2 INSTANT ACK ===");
  Serial.print("Node: ");
  Serial.print(LIGHT_TYPE);
  Serial.print("/");
  Serial.println(LIGHT_NAME);
  
  // Watchdog
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT_SEC * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_init(&wdt_config);
  esp_task_wdt_add(NULL);
  Serial.print("[WDT] Enabled, timeout: ");
  Serial.print(WDT_TIMEOUT_SEC);
  Serial.println(" sec");
  
  // LED strip init
  strip.begin();
  strip.setBrightness(LED_BRIGHTNESS);
  strip.clear();
  strip.show();
  Serial.println("[LED] Strip initialized");
  
  // Build topics
  snprintf(topic_state, sizeof(topic_state), "quest/%s/%s/state", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_info, sizeof(topic_info), "quest/%s/%s/info", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_cmd, sizeof(topic_cmd), "quest/%s/%s/cmd", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_mode, sizeof(topic_mode), "quest/%s/%s/mode", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_buttons, sizeof(topic_buttons), "quest/%s/%s/buttons", LIGHT_TYPE, LIGHT_NAME);
  snprintf(topic_cmd_all, sizeof(topic_cmd_all), "quest/%s/all/cmd", LIGHT_TYPE);
  
  if (LIGHT_GROUP[0] != '\0') {
    snprintf(topic_cmd_group, sizeof(topic_cmd_group), "quest/%s/%s/cmd", LIGHT_TYPE, LIGHT_GROUP);
  } else {
    topic_cmd_group[0] = '\0';
  }
  
  // Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);           // две точки с одним SSID —
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);       // берём сильнейшую, а не первую найденную
#ifdef PIN_TO_APB
  { // ТЕСТ: жёстко к AP-B (2.4 ГГц, канал 11)
    const uint8_t apb[6] = {0xA8,0x9D,0x21,0x0F,0xC8,0x00};
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD, 11, apb);
  }
#else
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#endif
  Serial.println("[WiFi] Using DHCP (dynamic IP)");
  Serial.print("[WiFi] Connecting");
  
  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 40) {
    delay(500);
    Serial.print(".");
    retries++;
    esp_task_wdt_reset();
  }
  Serial.println();
  
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] FAILED - continuing anyway");
  } else {
    Serial.print("[WiFi] Connected! IP: ");
    Serial.println(WiFi.localIP());
  }
  
  // OTA setup
  char hostname[32];
  snprintf(hostname, sizeof(hostname), "sh-light1");
  
  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.setPassword("silent");
  
  ArduinoOTA.onStart([]() {
    Serial.println("[OTA] Start");
    
    // КРИТИЧНО: Отключаем watchdog перед OTA
    // Иначе ESP перезагрузится через 10 секунд во время прошивки.
    // deinit() в IDF 5 не срабатывает, пока есть подписанные задачи —
    // поэтому сначала отписываем loop-задачу.
    esp_task_wdt_delete(NULL);
    esp_task_wdt_deinit();
    Serial.println("[WDT] Disabled for OTA");
    
    led_all_off();
  });
  
  ArduinoOTA.onEnd([]() {
    Serial.println("\n[OTA] Complete!");
  });
  
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("[OTA] %u%%\r", (progress / (total / 100)));
  });
  
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA] Error[%u]\n", error);
  });
  
  ArduinoOTA.begin();
  Serial.print("[OTA] Ready! Hostname: ");
  Serial.println(hostname);
  
  // MQTT setup
  mqtt.setServer(MQTT_BROKER_HOST, MQTT_BROKER_PORT);
  mqtt.setCallback(mqtt_callback);
  mqtt.setBufferSize(512);
  
  // Initial state
  g_on = false;
  g_mode = MODE_SOFT_WHITE;
  g_last_light_active = false;
  g_last_heartbeat_ms = millis();
  
  Serial.println("=== Ready! ===");
  Serial.println("Modes: OFF, SOFT_WHITE, FLICKER, HORROR");
  Serial.println("v2: INSTANT ACK enabled");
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
  esp_task_wdt_reset();
  ota_confirm_or_rollback();
  
  ArduinoOTA.handle();
  
  if (!mqtt.connected()) {
    mqtt_reconnect();
  }
  mqtt.loop();
  
  // Update LED animation
  if (g_on) {
    if (g_mode == MODE_SOFT_WHITE) {
      if (!g_last_light_active) {
        led_apply_soft_white();
        g_last_light_active = true;
      }
    }
    else if (g_mode == MODE_FLICKER) {
      flicker_update_frame();
      g_last_light_active = true;
    }
    else if (g_mode == MODE_HORROR) {
      horror_update_frame();
      g_last_light_active = true;
    }
  } else {
    if (g_last_light_active) {
      led_all_off();
      g_last_light_active = false;
    }
  }
  
  // Heartbeat
  if (millis() - g_last_heartbeat_ms >= HEARTBEAT_PERIOD_MS) {
    mqtt_publish_state_info();
    g_last_heartbeat_ms = millis();
  }
  
  delay(20);
}
// ======================= ESP32 Light Node - Room 2 =======================
// WS2812 LED strip + WiFi + MQTT + OTA + PIR датчик движения
//
// РЕЖИМЫ:
//   SOFT_WHITE — белый (служебный, запускается оператором)
//   HORROR     — имитация сломанной лампы: тёмный фон + красно-синие вспышки
//   DIM        — максимально тусклый
//
// PIR ЛОГИКА (двойное подтверждение):
//   1. Сигнал PIR → дебаунс 150 мс
//   2. Подтверждён → ждём 5 сек
//   3. Ждём второй сигнал PIR в течение 10 сек
//   4. Второй сигнал → HORROR + START на water game
//
// ФИНАЛЬНАЯ ПОСЛЕДОВАТЕЛЬНОСТЬ (после WON от water game):
//   0 сек  — room2 → DIM, PIR отключается, room0+room1 → FLICKER
//   120 сек — начинается плавное гашение room2 + звук PLAY:sound0.mp3
//   180 сек — room2 полностью выключен
//
// По умолчанию свет ВЫКЛЮЧЕН.
// SOFT_WHITE — только через MQTT оператором.
// =========================================================================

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

// объявлены ниже (автоподбор мощности Wi-Fi), используются в статусе
extern const char* TX_STEP_NAMES[];
extern int g_tx_step;

// ======================= НАСТРОЙКИ =======================

#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* WIFI_SSID        = "LMT-5DA0";
#else
const char* WIFI_SSID        = "weasgley";
#endif
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* WIFI_PASSWORD    = "IH7R9QCREC";
#else
const char* WIFI_PASSWORD    = "weasgley123";
#endif
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* MQTT_BROKER_HOST = "192.168.8.177";
#else
const char* MQTT_BROKER_HOST = "quest-hub.local";
#endif
const uint16_t MQTT_BROKER_PORT = 1883;

#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* LIGHT_TYPE  = "light0";
#else
const char* LIGHT_TYPE  = "light";
#endif
const char* LIGHT_NAME  = "room2";
const char* LIGHT_GROUP = "floor1";

#define LED_PIN         2
#define LED_COUNT       360
#define LED_BRIGHTNESS  255

#define PIR_PIN              5
#define PIR_DEBOUNCE_MS      150
#define PIR_DELAY_MS         5000
#define PIR_CONFIRM_WINDOW   10000

#define HEARTBEAT_MS    5000

// --- Water game ---
const char* WATER_STATE_TOPIC = "quest/water/room2/state";
const char* WATER_CMD_TOPIC   = "quest/water/room2/cmd";

// --- Другие комнаты ---
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* ROOM0_MODE_TOPIC  = "quest/light0/room0/mode";
#else
const char* ROOM0_MODE_TOPIC  = "quest/light/room0/mode";
#endif
const char* ROOM1_MODE_TOPIC  = "quest/light/room1/mode";
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* ROOM0_CMD_TOPIC   = "quest/light0/room0/cmd";
#else
const char* ROOM0_CMD_TOPIC   = "quest/light/room0/cmd";
#endif
const char* ROOM1_CMD_TOPIC   = "quest/light/room1/cmd";

// --- Звук ---
const char* SOUND_CMD_TOPIC   = "quest/player/room1/cmd";

// --- Финальная последовательность ---
#define WIN_DIM_TO_FADE_MS   45000   
#define WIN_FADE_DURATION_MS  45000   

// DIM яркость после победы (чуть ярче обычного DIM)
#define DIM_WIN_R  15
#define DIM_WIN_G  10
#define DIM_WIN_B  5

// Обычный DIM
#define DIM_R  8
#define DIM_G  7
#define DIM_B  5

// ======================= HORROR =======================

#define HORROR_FLICKER_ZONES  6
#define HORROR_ZONE_LEN       (LED_COUNT / HORROR_FLICKER_ZONES)
#define HORROR_FRAME_MS       30
#define HORROR_FLASH_MIN_MS   40
#define HORROR_FLASH_MAX_MS   180
#define HORROR_RED_CHANCE     65
#define HORROR_BURST_CHANCE   40
#define MAX_FLASHES           6

// ======================= ТИПЫ =======================

enum LightMode { MODE_OFF = 0, MODE_SOFT_WHITE, MODE_HORROR, MODE_DIM };

enum PirState {
    PIR_IDLE,
    PIR_DEBOUNCE,
    PIR_WAITING_DELAY,
    PIR_WAITING_CONFIRM
};

// Состояние финальной последовательности
enum WinSeqState {
    WIN_SEQ_NONE = 0,   // не активна
    WIN_SEQ_DIM,        // горит DIM, ждём 2 мин
    WIN_SEQ_FADING,     // плавно гаснет 1 мин
    WIN_SEQ_DONE        // выключено
};

struct HorrorZone  { float level, target; uint32_t next_ms; };
struct HorrorFlash {
    bool active, is_red;
    int  start_led, length;
    float amplitude;
    uint32_t start_ms, duration_ms;
};

// ======================= GLOBALS =======================

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
WiFiClient   espClient;
PubSubClient mqtt(espClient);

LightMode g_mode              = MODE_SOFT_WHITE;
bool      g_on                = false;
bool      g_last_light_active = false;
uint32_t  g_last_heartbeat    = 0;

// PIR
PirState g_pir_state    = PIR_IDLE;
uint32_t g_pir_timer    = 0;
bool     g_pir_last     = false;
bool     g_pir_disabled = false;   // отключён после WIN

// Water game
bool     g_water_start_sent = false;
bool     g_water_confirmed  = false;
uint32_t g_water_start_ms   = 0;

// Финальная последовательность
WinSeqState g_win_seq       = WIN_SEQ_NONE;
uint32_t    g_win_seq_ms    = 0;      // момент старта текущей фазы
bool        g_sound_sent    = false;  // звук уже отправлен
bool        g_win_pending   = false;  // WON получен, ждём выхода из callback
uint32_t    g_mqtt_conn_ms  = 0;      // момент подключения MQTT
#define MQTT_RETAIN_DEAF_MS 500       // игнорируем mode команды первые 500мс после подключения

// Horror
HorrorZone  g_hz[HORROR_FLICKER_ZONES];
HorrorFlash g_flashes[MAX_FLASHES];
uint32_t    g_horror_frame = 0;

char topic_state[96];
char topic_info[96];
char topic_cmd[96];
char topic_mode_t[96];
char topic_buttons[96];
char topic_cmd_all[96];
char topic_cmd_group[96];

// ======================= UTILS =======================

float frand(float a, float b) { return a + (b-a)*(random(65536)/65535.0f); }
float fclamp(float v, float lo, float hi) { return v<lo?lo:(v>hi?hi:v); }

const char* mode_name(LightMode m) {
    switch(m) {
        case MODE_SOFT_WHITE: return "SOFT_WHITE";
        case MODE_HORROR:     return "HORROR";
        case MODE_DIM:        return "DIM";
        default:              return "OFF";
    }
}

// ======================= LED =======================

void led_all_off()    { strip.clear(); strip.show(); }

void led_soft_white() {
    for (int i=0;i<LED_COUNT;i++) strip.setPixelColor(i,strip.Color(140,116,178));
    strip.show();
}

void led_dim() {
    for (int i=0;i<LED_COUNT;i++) strip.setPixelColor(i,strip.Color(DIM_R,DIM_G,DIM_B));
    strip.show();
}

void led_dim_win() {
    for (int i=0;i<LED_COUNT;i++) strip.setPixelColor(i,strip.Color(DIM_WIN_R,DIM_WIN_G,DIM_WIN_B));
    strip.show();
}

// Плавное гашение: factor 0.0=полный DIM_WIN, 1.0=выключено
void led_dim_fading(float factor) {
    factor = fclamp(factor, 0.0f, 1.0f);
    uint8_t r = (uint8_t)(DIM_WIN_R * (1.0f - factor));
    uint8_t g = (uint8_t)(DIM_WIN_G * (1.0f - factor));
    uint8_t b = (uint8_t)(DIM_WIN_B * (1.0f - factor));
    for (int i=0;i<LED_COUNT;i++) strip.setPixelColor(i,strip.Color(r,g,b));
    strip.show();
}

// ======================= HORROR =======================

void horror_init() {
    Serial.println("[HORROR] Init");
    for (int z=0;z<HORROR_FLICKER_ZONES;z++) {
        g_hz[z].level   = frand(0.02f,0.08f);
        g_hz[z].target  = frand(0.01f,0.10f);
        g_hz[z].next_ms = millis()+random(0,200);
    }
    for (int i=0;i<MAX_FLASHES;i++) g_flashes[i].active=false;
    g_horror_frame=0;
}

void horror_spawn_flash() {
    for (int i=0;i<MAX_FLASHES;i++) {
        if (!g_flashes[i].active) {
            g_flashes[i].active      = true;
            g_flashes[i].is_red      = (random(100) < HORROR_RED_CHANCE);
            g_flashes[i].length      = random(20,80);
            g_flashes[i].start_led   = random(LED_COUNT - g_flashes[i].length);
            g_flashes[i].amplitude   = frand(0.5f,1.0f);
            g_flashes[i].start_ms    = millis();
            g_flashes[i].duration_ms = random(HORROR_FLASH_MIN_MS,HORROR_FLASH_MAX_MS+1);
            return;
        }
    }
}

void horror_update_frame() {
    uint32_t now = millis();
    if (now - g_horror_frame < HORROR_FRAME_MS) return;
    g_horror_frame = now;
    strip.clear();

    for (int z=0;z<HORROR_FLICKER_ZONES;z++) {
        if (now >= g_hz[z].next_ms) {
            g_hz[z].target  = (random(100)<5)  ? frand(0.2f,0.4f)  :
                               (random(100)<30) ? frand(0.0f,0.15f) :
                               frand(0.01f,0.06f);
            g_hz[z].next_ms = now + random(20,120);
        }
        g_hz[z].level += (g_hz[z].target - g_hz[z].level) * 0.35f;
        g_hz[z].level  = fclamp(g_hz[z].level,0.0f,1.0f);
        uint8_t bri = (uint8_t)(g_hz[z].level*255);
        int start = z*HORROR_ZONE_LEN;
        int end   = start+HORROR_ZONE_LEN; if(end>LED_COUNT) end=LED_COUNT;
        for (int i=start;i<end;i++)
            strip.setPixelColor(i,strip.Color(
                (uint8_t)(bri*0.9f),(uint8_t)(bri*0.3f),(uint8_t)(bri*0.05f)));
    }

    if (random(100)<8) {
        horror_spawn_flash();
        if (random(100)<HORROR_BURST_CHANCE) horror_spawn_flash();
    }

    for (int i=0;i<MAX_FLASHES;i++) {
        if (!g_flashes[i].active) continue;
        uint32_t age = now - g_flashes[i].start_ms;
        if (age >= g_flashes[i].duration_ms) { g_flashes[i].active=false; continue; }
        float t = (float)age/g_flashes[i].duration_ms;
        float intensity = (t<0.2f)?(t/0.2f):(1.0f-(t-0.2f)/0.8f);
        intensity = fclamp(intensity,0.0f,1.0f)*g_flashes[i].amplitude;
        uint8_t val = (uint8_t)(intensity*255);
        uint32_t color = g_flashes[i].is_red
            ? strip.Color(val,(uint8_t)(val*0.08f),0)
            : strip.Color((uint8_t)(val*0.05f),(uint8_t)(val*0.05f),val);
        int start=g_flashes[i].start_led;
        int end=start+g_flashes[i].length; if(end>LED_COUNT) end=LED_COUNT;
        for (int j=start;j<end;j++) strip.setPixelColor(j,color);
    }
    strip.show();
}

// ======================= MQTT PUBLISH =======================

void mqtt_publish_state() {
    if (!mqtt.connected()) return;
    mqtt.publish(topic_state, g_on?"ON":"OFF");
    const char* water_s = g_water_confirmed?"PLAYING":g_water_start_sent?"waiting":"idle";
    const char* pir_s   = g_pir_disabled?"disabled":
                          g_pir_state==PIR_IDLE?"idle":
                          g_pir_state==PIR_DEBOUNCE?"debounce":
                          g_pir_state==PIR_WAITING_DELAY?"delay":"confirm";
    const char* win_s   = g_win_seq==WIN_SEQ_NONE?"none":
                          g_win_seq==WIN_SEQ_DIM?"dim_wait":
                          g_win_seq==WIN_SEQ_FADING?"fading":"done";
    char info[160];
    snprintf(info,sizeof(info),"state=%s mode=%s pir=%s water=%s win=%s tx=%s",
        g_on?"ON":"OFF",mode_name(g_mode),pir_s,water_s,win_s,TX_STEP_NAMES[g_tx_step]);
    mqtt.publish(topic_info,info);

    // rssi — доп. признак "жив и в сети" для хаба
    char t_rssi[96]; snprintf(t_rssi,sizeof(t_rssi),"quest/%s/%s/rssi",LIGHT_TYPE,LIGHT_NAME);
    mqtt.publish(t_rssi, String(WiFi.RSSI()).c_str());
}

void mqtt_publish_buttons() {
    if (!mqtt.connected()) return;
    char buf[512];
    snprintf(buf,sizeof(buf),
        "OFF:%s:OFF|SOFT_WHITE:%s:SOFT_WHITE|HORROR:%s:HORROR|DIM:%s:DIM|RESTART:%s:RESTART",
        topic_cmd,topic_mode_t,topic_mode_t,topic_mode_t,topic_cmd);
    mqtt.publish(topic_buttons,buf);
}

// ======================= ФИНАЛЬНАЯ ПОСЛЕДОВАТЕЛЬНОСТЬ =======================

void win_sequence_start() {
    Serial.println("[WIN_SEQ] Starting — DIM on room2, FLICKER on room0+room1");

    g_on                = false;
    g_last_light_active = false;
    led_all_off();

    g_pir_disabled      = true;
    g_pir_state         = PIR_IDLE;

    // Звук — сразу при победе
    if (mqtt.connected() && !g_sound_sent) {
        mqtt.publish(SOUND_CMD_TOPIC, "PLAY:sound0.mp3");
        g_sound_sent = true;
        Serial.println("[WIN_SEQ] Sound sent immediately");
    }

    // Выключаем room0 и room1 перед переключением режима
    if (mqtt.connected()) {
        mqtt.publish(ROOM0_CMD_TOPIC, "OFF");
        mqtt.publish(ROOM1_CMD_TOPIC, "OFF");
    }
    delay(300);

    if (mqtt.connected()) {
        mqtt.publish(ROOM0_CMD_TOPIC, "OFF");
        mqtt.publish(ROOM1_CMD_TOPIC, "OFF");
        Serial.println("[WIN_SEQ] OFF sent to room0+room1 (1/3)");
    }

    g_on                = true;
    g_mode              = MODE_DIM;
    g_last_light_active = false;
    g_win_seq           = WIN_SEQ_DIM;
    g_win_seq_ms        = millis();

    mqtt_publish_state();
    if (mqtt.connected()) mqtt.publish(topic_info, "WIN: sound+DIM active, waiting 2min for fade");
}

void win_sequence_update() {
    if (g_win_seq == WIN_SEQ_NONE || g_win_seq == WIN_SEQ_DONE) return;

    uint32_t now     = millis();
    uint32_t elapsed = now - g_win_seq_ms;

    if (g_win_seq == WIN_SEQ_DIM) {
        led_dim_win();

        static uint32_t last_off_ms = 0;
        if (now - last_off_ms >= 30000) {
            last_off_ms = now;
            if (mqtt.connected()) {
                mqtt.publish(ROOM0_CMD_TOPIC, "OFF");
                mqtt.publish(ROOM1_CMD_TOPIC, "OFF");
                Serial.println("[WIN_SEQ] OFF resent to room0+room1");
            }
        }

        if (elapsed >= WIN_DIM_TO_FADE_MS) {
            g_win_seq    = WIN_SEQ_FADING;
            g_win_seq_ms = now;
            Serial.println("[WIN_SEQ] Starting fade");
            if (mqtt.connected()) mqtt.publish(topic_info, "WIN: fade started");
        }
    }
    else if (g_win_seq == WIN_SEQ_FADING) {
        float factor = (float)elapsed / WIN_FADE_DURATION_MS;
        if (factor > 1.0f) factor = 1.0f;
        led_dim_fading(factor);

        if (elapsed >= WIN_FADE_DURATION_MS) {
            g_win_seq = WIN_SEQ_DONE;
            g_on      = false;
            led_all_off();
            Serial.println("[WIN_SEQ] Done — room2 off");
            if (mqtt.connected()) mqtt.publish(topic_info, "WIN: sequence complete, room2 off");
            mqtt_publish_state();
        }
    }
}

// ======================= КОМАНДЫ =======================

void water_send_start() {
    if (!mqtt.connected()) return;
    mqtt.publish(WATER_CMD_TOPIC,"START");
    g_water_start_sent=true; g_water_confirmed=false; g_water_start_ms=millis();
    Serial.println("[WATER] Sent START");
    mqtt.publish(topic_info,"water: START sent, waiting PLAYING...");
}

void do_turn_on(LightMode mode) {
    g_on=true; g_mode=mode; g_last_light_active=false;
    if (mode==MODE_HORROR) { horror_init(); water_send_start(); }
    mqtt_publish_state();
    char ack[64]; snprintf(ack,sizeof(ack),"ACK:ON mode=%s",mode_name(mode));
    if (mqtt.connected()) mqtt.publish(topic_info,ack);
    Serial.printf("[CMD] ON mode=%s\n",mode_name(mode));
}

void handle_on()  {
    if (g_win_seq != WIN_SEQ_NONE) { Serial.println("[CMD] ON ignored — win sequence active"); return; }
    do_turn_on(g_mode==MODE_OFF?MODE_SOFT_WHITE:g_mode);
}

void handle_off() {
    Serial.println("[CMD] OFF");
    g_on=false; g_last_light_active=false;
    if (g_win_seq == WIN_SEQ_NONE) g_pir_state=PIR_IDLE;
    led_all_off(); mqtt_publish_state();
    if (mqtt.connected()) mqtt.publish(topic_info,"ACK:OFF");
}

void handle_mode(LightMode m) {
    if (g_win_seq != WIN_SEQ_NONE) {
        Serial.println("[CMD] MODE ignored — win sequence active");
        return;
    }
    if (millis() - g_mqtt_conn_ms < MQTT_RETAIN_DEAF_MS) {
        Serial.println("[CMD] MODE ignored — retained deaf period");
        return;
    }
    Serial.printf("[CMD] MODE=%s\n",mode_name(m));
    g_mode=m; g_last_light_active=false;
    g_on=true;
    if (m==MODE_HORROR) { horror_init(); water_send_start(); }
    mqtt_publish_state();
    char ack[64]; snprintf(ack,sizeof(ack),"ACK:MODE=%s",mode_name(m));
    if (mqtt.connected()) mqtt.publish(topic_info,ack);
}

void handle_restart() {
    Serial.println("[CMD] RESTART — room2 only");
    g_on                = false;
    g_mode              = MODE_SOFT_WHITE;
    g_pir_state         = PIR_IDLE;
    g_pir_last          = false;
    g_pir_disabled      = false;
    g_last_light_active = false;
    g_water_start_sent  = false;
    g_water_confirmed   = false;
    g_win_seq           = WIN_SEQ_NONE;
    g_sound_sent        = false;
    g_win_pending       = false;
    led_all_off();
    mqtt_publish_state();
    mqtt_publish_buttons();
    if (mqtt.connected()) mqtt.publish(topic_info,"ACK:RESTART — room2 reset, PIR active");
}

// ======================= MQTT CALLBACK =======================

void mqtt_callback(char* topic, byte* payload, unsigned int length) {
    char msg[256]={};
    if (length>=sizeof(msg)) length=sizeof(msg)-1;
    memcpy(msg,payload,length);
    Serial.printf("[MQTT] %s -> %s\n",topic,msg);

    bool is_cmd = strcmp(topic,topic_cmd)==0 ||
                  strcmp(topic,topic_cmd_all)==0 ||
                  (topic_cmd_group[0] && strcmp(topic,topic_cmd_group)==0);

    if (is_cmd) {
        if      (strcasecmp(msg,"ON")      ==0) handle_on();
        else if (strcasecmp(msg,"OFF")     ==0) handle_off();
        else if (strcasecmp(msg,"RESTART") ==0) handle_restart();
        return;
    }

    if (strcmp(topic,topic_mode_t)==0) {
        if      (strcasecmp(msg,"SOFT_WHITE")==0) handle_mode(MODE_SOFT_WHITE);
        else if (strcasecmp(msg,"HORROR")    ==0) handle_mode(MODE_HORROR);
        else if (strcasecmp(msg,"DIM")       ==0) handle_mode(MODE_DIM);
        return;
    }

    if (strcmp(topic,WATER_STATE_TOPIC)==0) {
        if (strcasecmp(msg,"PLAYING")==0 && g_water_start_sent) {
            g_water_confirmed=true;
            Serial.println("[WATER] Confirmed: PLAYING");
            if (mqtt.connected()) mqtt.publish(topic_info,"water: confirmed PLAYING");
        }
        if (strcasecmp(msg,"WON")==0 && g_win_seq==WIN_SEQ_NONE && !g_win_pending) {
            g_win_pending = true;
            Serial.println("[WATER] WON received — will start win sequence from loop");
        }
    }
}

// ======================= MQTT RECONNECT =======================

void mqtt_reconnect() {
    static uint32_t last_attempt=0;
    if (millis()-last_attempt<5000) return;
    last_attempt=millis();
    if (mqtt.connected()) return;
    Serial.print("[MQTT] Connecting...");
    char cid[32]; snprintf(cid,sizeof(cid),"light_%s",LIGHT_NAME);
    if (mqtt.connect(cid)) {
        Serial.println(" OK");
        mqtt.subscribe(topic_cmd);
        mqtt.subscribe(topic_cmd_all);
        if (topic_cmd_group[0]) mqtt.subscribe(topic_cmd_group);
        mqtt.subscribe(topic_mode_t);
        mqtt.subscribe(WATER_STATE_TOPIC);
        delay(200);
        g_mqtt_conn_ms = millis();
        mqtt_publish_buttons();
        mqtt_publish_state();
    } else {
        Serial.printf(" FAILED rc=%d\n",mqtt.state());
    }
}

// ======================= PIR =======================

void pir_update() {
    if (g_pir_disabled || g_on) {
        g_pir_state=PIR_IDLE;
        return;
    }

    bool pir_now = (digitalRead(PIR_PIN)==HIGH);
    uint32_t now = millis();

    switch (g_pir_state) {
        case PIR_IDLE:
            if (pir_now && !g_pir_last) {
                g_pir_state=PIR_DEBOUNCE; g_pir_timer=now;
                Serial.println("[PIR] Signal — debouncing...");
            }
            break;
        case PIR_DEBOUNCE:
            if (now-g_pir_timer>=PIR_DEBOUNCE_MS) {
                if (digitalRead(PIR_PIN)==HIGH) {
                    g_pir_state=PIR_WAITING_DELAY; g_pir_timer=now;
                    Serial.printf("[PIR] Confirmed! Waiting %ds...\n",PIR_DELAY_MS/1000);
                    if (mqtt.connected()) mqtt.publish(topic_info,"PIR: confirmed, waiting 5s...");
                } else {
                    g_pir_state=PIR_IDLE;
                    Serial.println("[PIR] False trigger");
                }
            }
            break;
        case PIR_WAITING_DELAY:
            if (now-g_pir_timer>=PIR_DELAY_MS) {
                g_pir_state=PIR_WAITING_CONFIRM; g_pir_timer=now;
                Serial.printf("[PIR] Waiting 2nd signal (%ds)...\n",PIR_CONFIRM_WINDOW/1000);
                if (mqtt.connected()) mqtt.publish(topic_info,"PIR: waiting 2nd signal...");
            }
            break;
        case PIR_WAITING_CONFIRM:
            if (pir_now && !g_pir_last) {
                g_pir_state=PIR_IDLE;
                Serial.println("[PIR] 2nd signal — HORROR ON!");
                if (mqtt.connected()) mqtt.publish(topic_info,"PIR: confirmed x2 — HORROR!");
                do_turn_on(MODE_HORROR);
            } else if (now-g_pir_timer>=PIR_CONFIRM_WINDOW) {
                g_pir_state=PIR_IDLE;
                Serial.println("[PIR] Confirm timeout");
                if (mqtt.connected()) mqtt.publish(topic_info,"PIR: timeout, reset");
            }
            break;
    }
    g_pir_last=pir_now;
}

// ======================= SETUP =======================


// ---- Wi-Fi: выбор самой сильной точки + сторож слабого сигнала ----
// Две Cisco с одним SSID: по умолчанию ESP цепляется к ПЕРВОЙ найденной и сам не переходит.
// Если rssi хуже WEAK_RSSI_DBM дольше WEAK_RSSI_HOLD_MS — переподключаемся (с сортировкой по сигналу).
#define WEAK_RSSI_DBM      -86
#define WEAK_RSSI_HOLD_MS  60000UL
#define ROAM_COOLDOWN_MS   600000UL   // не чаще раза в 10 мин, если лучше точки всё равно нет
static uint32_t g_weak_since = 0, g_last_roam = 0;

// Автоподбор мощности передатчика: SuperMini на максимуме часто ловят AUTH_EXPIRE.
static const wifi_power_t TX_STEPS[]      = { WIFI_POWER_19_5dBm, WIFI_POWER_15dBm, WIFI_POWER_11dBm, WIFI_POWER_8_5dBm };
const char*               TX_STEP_NAMES[] = { "19.5",             "15",             "11",             "8.5" };
static const int          TX_STEP_COUNT   = 4;
int             g_tx_step = 0;
static uint32_t g_wifi_lost_ms = 0;
static volatile bool g_wifi_assoc = false;   // подключены к точке (ещё не значит, что есть IP)
static uint32_t g_assoc_noip_ms = 0;

void wifi_begin_step() {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    WiFi.setTxPower(TX_STEPS[g_tx_step]);
    Serial.printf("[WiFi] begin, tx=%s dBm\n", TX_STEP_NAMES[g_tx_step]);
}

// Блокирующий проход по ступеням (для setup): до ~8 с на ступень
bool wifi_connect_adaptive() {
    for (int i = 0; i < TX_STEP_COUNT; i++) {
        g_tx_step = i;
        wifi_begin_step();
        for (int t = 0; t < 30 && WiFi.status() != WL_CONNECTED; t++) delay(500);   // до 15 с на ступень
        // к точке подключились, но IP ещё нет — ждём DHCP до 60 с на этой же ступени
        for (int t = 0; t < 90 && g_wifi_assoc && WiFi.status() != WL_CONNECTED; t++) delay(500);
        if (WiFi.status() == WL_CONNECTED) return true;
        WiFi.disconnect();
        delay(100);
    }
    return false;
}

// Неблокирующий сторож: сети нет дольше 20 с — следующая ступень (по кругу)
void wifi_power_check() {
    if (WiFi.status() == WL_CONNECTED) { g_wifi_lost_ms = 0; g_assoc_noip_ms = 0; return; }
    uint32_t now = millis();
    // К точке подключены, но IP нет (мост Cisco ещё держит старую запись) — ждём до 60 с,
    // мощность не трогаем: DHCP сам повторит запрос.
    if (g_wifi_assoc) {
        g_wifi_lost_ms = 0;
        if (!g_assoc_noip_ms) { g_assoc_noip_ms = now; return; }
        if (now - g_assoc_noip_ms < 60000UL) return;
        Serial.println("[WiFi] 60 с без IP при подключении — переподключаюсь на той же мощности");
        g_assoc_noip_ms = now;
        WiFi.disconnect();
        delay(100);
        wifi_begin_step();
        return;
    }
    g_assoc_noip_ms = 0;
    if (!g_wifi_lost_ms) { g_wifi_lost_ms = now; return; }
    if (now - g_wifi_lost_ms < 20000UL) return;
    g_tx_step = (g_tx_step + 1) % TX_STEP_COUNT;
    g_wifi_lost_ms = now;
    WiFi.disconnect();
    delay(100);
    wifi_begin_step();
}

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
  wifi_begin_step();
}

void setup() {
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
    }
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== ESP32 Light Node room2 ===");

    pinMode(PIR_PIN,INPUT);
    Serial.printf("[PIR] GPIO%d\n",PIR_PIN);

    strip.begin(); strip.setBrightness(LED_BRIGHTNESS); strip.clear(); strip.show();
    Serial.println("[LED] OK");

    snprintf(topic_state,   sizeof(topic_state),   "quest/%s/%s/state",   LIGHT_TYPE,LIGHT_NAME);
    snprintf(topic_info,    sizeof(topic_info),     "quest/%s/%s/info",    LIGHT_TYPE,LIGHT_NAME);
    snprintf(topic_cmd,     sizeof(topic_cmd),      "quest/%s/%s/cmd",     LIGHT_TYPE,LIGHT_NAME);
    snprintf(topic_mode_t,  sizeof(topic_mode_t),   "quest/%s/%s/mode",    LIGHT_TYPE,LIGHT_NAME);
    snprintf(topic_buttons, sizeof(topic_buttons),  "quest/%s/%s/buttons", LIGHT_TYPE,LIGHT_NAME);
    snprintf(topic_cmd_all, sizeof(topic_cmd_all),  "quest/%s/all/cmd",    LIGHT_TYPE);
    if (LIGHT_GROUP[0])
        snprintf(topic_cmd_group,sizeof(topic_cmd_group),"quest/%s/%s/cmd",LIGHT_TYPE,LIGHT_GROUP);
    else
        topic_cmd_group[0]='\0';

    WiFi.mode(WIFI_STA);

#if WIFI_DIAG
    // ДИАГНОСТИКА: что слышим в эфире и почему не подключаемся
    WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
        Serial.printf("[WiFi] DISCONNECTED reason=%d (%s)\n", info.wifi_sta_disconnected.reason,
                      WiFi.disconnectReasonName((wifi_err_reason_t)info.wifi_sta_disconnected.reason));
    }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
        const uint8_t* b = info.wifi_sta_connected.bssid;
        Serial.printf("[WiFi] CONNECTED to %02X:%02X:%02X:%02X:%02X:%02X ch=%d\n",
                      b[0], b[1], b[2], b[3], b[4], b[5], info.wifi_sta_connected.channel);
    }, ARDUINO_EVENT_WIFI_STA_CONNECTED);
    {
        int n = WiFi.scanNetworks();
        Serial.printf("[SCAN] %d networks:\n", n);
        for (int i = 0; i < n; i++)
            Serial.printf("[SCAN] %-20s %s ch=%2d rssi=%d\n", WiFi.SSID(i).c_str(),
                          WiFi.BSSIDstr(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
        WiFi.scanDelete();
    }
#endif
    WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t i) { g_wifi_assoc = true;  }, ARDUINO_EVENT_WIFI_STA_CONNECTED);
    WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t i) { g_wifi_assoc = false; }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    wifi_prefer_strongest();
    Serial.println("[WiFi] Connecting (автоподбор мощности)");
    wifi_connect_adaptive();
    if (WiFi.status()==WL_CONNECTED)
        Serial.printf("[WiFi] IP: %s\n",WiFi.localIP().toString().c_str());
    else
        Serial.println("[WiFi] FAILED — offline");

    char hostname[32]; snprintf(hostname,sizeof(hostname),"sh-light3");
    ArduinoOTA.setHostname(hostname);
    ArduinoOTA.setPassword("silent");
    ArduinoOTA.onStart([]() {
        Serial.println("[OTA] Start");
        led_all_off();
    });
    ArduinoOTA.onEnd([]() { Serial.println("[OTA] Done!"); });
    ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
        Serial.printf("[OTA] %u%%\r", p / (t / 100));
    });
    ArduinoOTA.begin();
    Serial.printf("[OTA] %s\n",hostname);

    mqtt.setServer(MQTT_BROKER_HOST,MQTT_BROKER_PORT);
    mqtt.setCallback(mqtt_callback);
    mqtt.setBufferSize(512);

    g_on=false; g_mode=MODE_SOFT_WHITE; g_last_heartbeat=millis();
    Serial.println("=== Ready! Свет ВЫКЛЮЧЕН. PIR активен. ===");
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
    ArduinoOTA.handle();
    wifi_power_check();
    wifi_roam_check();
    if (!mqtt.connected()) mqtt_reconnect();
    mqtt.loop();

    pir_update();

    if (g_win_pending) {
        g_win_pending = false;
        win_sequence_start();
    }

    if (g_win_seq == WIN_SEQ_DIM || g_win_seq == WIN_SEQ_FADING) {
        win_sequence_update();
    } else {
        if (g_on) {
            switch (g_mode) {
                case MODE_SOFT_WHITE:
                    if (!g_last_light_active) { led_soft_white(); g_last_light_active=true; } break;
                case MODE_HORROR:
                    horror_update_frame(); g_last_light_active=true; break;
                case MODE_DIM:
                    if (!g_last_light_active) { led_dim(); g_last_light_active=true; } break;
                default: break;
            }
        } else {
            if (g_last_light_active) { led_all_off(); g_last_light_active=false; }
        }
    }

    uint32_t now=millis();
    if (now-g_last_heartbeat>=HEARTBEAT_MS) {
        g_last_heartbeat=now;
        mqtt_publish_state();
        if (g_on && g_mode==MODE_HORROR && g_water_start_sent && !g_water_confirmed) {
            if (now-g_water_start_ms<15000) {
                Serial.println("[WATER] No confirm — resending START");
                if (mqtt.connected()) mqtt.publish(WATER_CMD_TOPIC,"START");
            } else {
                if (mqtt.connected()) mqtt.publish(topic_info,"water: WARNING no confirm after 15s!");
            }
        }
    }

    delay(10);
}
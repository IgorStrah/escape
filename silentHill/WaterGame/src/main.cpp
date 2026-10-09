/*
 * ============================================================
 *  КВЕСТ-ИГРА "УРОВЕНЬ ВОДЫ"
 *  WiFi + MQTT + OTA + Web-кнопки
 * ============================================================
 *
 * 6 станций + 1 стрелка прогресса. Командная игра.
 *
 * При включении все сервы в центре (90°), ждём команду START.
 * После START — игра идёт.
 * FINISH — принудительная победа.
 * RESET  — сброс в начальное состояние.
 *
 * Железо:
 *   ESP32-C3 Super Mini + PCA9685 + HP4067
 *
 * Пины:
 *   GPIO8  — I2C SDA  -> PCA9685
 *   GPIO9  — I2C SCL  -> PCA9685
 *   GPIO0  — HP4067 S0
 *   GPIO1  — HP4067 S1
 *   GPIO2  — HP4067 S2
 *   GPIO3  — ADC      <- HP4067 SIG
 *   GPIO4  — WIN OUTPUT (HIGH при победе)
 *   HP4067 S3 -> GND (физически!)
 *
 * Прогресс-серва (канал 6):
 *   IDLE:    90° (центр)
 *   PLAYING: 90°..0° (влево по мере прогресса)
 *   WON:     плавно 0°..180° за WIN_ANIM_MS, затем PIN_WIN_OUT = HIGH
 *
 * MQTT топики (quest/water/room2/...):
 *   Публикует:
 *     quest/water/room2/state    — IDLE / PLAYING / WON
 *     quest/water/room2/info     — прогресс и детали
 *     quest/water/room2/buttons  — кнопки для веб-интерфейса
 *   Слушает:
 *     quest/water/room2/cmd      — START / FINISH / RESET
 *
 * Библиотеки:
 *   Adafruit PWM Servo Driver Library
 *   PubSubClient
 *   ArduinoOTA / ESPmDNS
 *
 * Переименовать в .ino перед загрузкой в Arduino IDE
 */

#include <Wire.h>
#include <WiFi.h>
#include "esp_ota_ops.h"

// ---- Автооткат OTA (правило ~/.claude/CLAUDE.md) ----
// Прошивка, пришедшая по OTA, считается рабочей только после Wi-Fi И MQTT к хабу.
// Не вышло за ROLLBACK_TIMEOUT_MS — откат на предыдущую прошивку.
#define ROLLBACK_TIMEOUT_MS (5UL * 60UL * 1000UL)
extern "C" bool verifyRollbackLater() { return true; }   // ядро не подтверждает само
static bool g_ota_pending = false;
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <Adafruit_PWMServoDriver.h>

/* ============================================================
 *  НАСТРОЙКИ WiFi / MQTT / OTA
 * ============================================================ */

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
#ifdef SH_LEGACY_NET   // старая сеть LMT-5DA0 / старый хаб .177 / старые топики
const char* MQTT_HOST     = "192.168.8.177";
#else
const char* MQTT_HOST     = "quest-hub.local";
#endif
const uint16_t MQTT_PORT  = 1883;

const char* T_STATE   = "quest/water/room2/state";
const char* T_INFO    = "quest/water/room2/info";
const char* T_BUTTONS = "quest/water/room2/buttons";
const char* T_CMD     = "quest/water/room2/cmd";

const char* OTA_HOSTNAME = "sh-water";
const char* OTA_PASSWORD = "silent";

/* ============================================================
 *  ПИНЫ
 * ============================================================ */

#define PIN_SDA         8
#define PIN_SCL         9

#define PIN_MUX_S0      0    // HP4067 адресный бит 0
#define PIN_MUX_S1      1    // HP4067 адресный бит 1
#define PIN_MUX_S2      2    // HP4067 адресный бит 2
                             // S3 -> GND физически (каналы 0-7)
#define PIN_ADC         3    // HP4067 сигнальный выход
#define PIN_WIN_OUT     4    // HIGH при победе

/* ============================================================
 *  СЕРВОПРИВОДЫ
 * ============================================================ */

#define SERVOMIN        102
#define SERVOMAX        512
#define SERVO_FREQ      50

/* ============================================================
 *  НАСТРОЙКИ ИГРЫ
 * ============================================================ */

#define NUM_STATIONS        6
#define PROGRESS_SERVO_CH   6

int active_players = 6;

#define DISTURB_MIN         40
#define DISTURB_MAX         85
#define DISTURB_TIME_MIN    1500
#define DISTURB_TIME_MAX    4000

#define PAUSE_MIN           2500
#define PAUSE_MAX           3000
#define PAUSE_AFTER_FIX     500

#define TOLERANCE           8
#define FAIL_TIME           5000

// Прогресс: центр = 0 (серва 90°)
// +PROGRESS_MAX = победа (серва 180°), все 6 в балансе — победа за ~20 сек
// -PROGRESS_MAX = дно (серва 0°)
// Расчёт: 20сек / 0.2сек_тик = 100 тиков, score=6 -> SPEED = 90000/(100*6) = 150
#define PROGRESS_SPEED      500
#define PROGRESS_MIN        (-80000)
#define PROGRESS_MAX        80000
#define PROGRESS_TICK       100

// Анимация победы: серва плавно едет от 0° до 180°
#define WIN_ANIM_MS         3000

#define ADC_MIN             5
#define ADC_MAX             4000

// Коэффициенты сглаживания 0-99 (больше = плавнее/инертнее)
#define INPUT_FILTER        85
#define SERVO_FILTER        88

#define MQTT_INFO_INTERVAL  2000
#define HEARTBEAT_INTERVAL  10000  // хартбит "живой" каждые 10 сек

/* ============================================================
 *  ОБЪЕКТЫ
 * ============================================================ */

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

/* ============================================================
 *  СОСТОЯНИЕ ИГРЫ
 * ============================================================ */

enum GameState { GAME_IDLE, GAME_PLAYING, GAME_WON };
GameState gameState = GAME_IDLE;

bool          win_anim_active   = false;
unsigned long win_anim_start_ms = 0;

enum Phase { PHASE_IDLE, PHASE_DISTURBING, PHASE_ACTIVE };

struct Station {
    Phase phase;

    int disturbance;
    int disturb_from;
    int disturb_to;
    unsigned long disturb_started;
    unsigned long disturb_duration;

    int  player_input;
    long player_input_smooth;   // хранит player_input * 100

    int  water_level;
    long servo_angle_smooth;    // хранит angle * 100
    unsigned long pause_until;

    bool balanced;
    bool failed;
    unsigned long unbalanced_since;
};

Station stations[NUM_STATIONS];
bool          active_mask[NUM_STATIONS] = {true, true, true, true, true, true};  // маска активных станций
long          progress_mdeg      = 0;
unsigned long last_progress_time = 0;
unsigned long last_mqtt_info     = 0;
unsigned long last_heartbeat     = 0;

/* ============================================================
 *  СЕРВО
 * ============================================================ */

void servoSetAngle(int channel, int angle)
{
    if (angle < 0)   angle = 0;
    if (angle > 180) angle = 180;
    int val = map(angle, 0, 180, SERVOMIN, SERVOMAX);
    pwm.setPWM(channel, 0, val);
}

void allServosCenter()
{
    for (int ch = 0; ch < NUM_STATIONS; ch++) servoSetAngle(ch, 90);
    servoSetAngle(PROGRESS_SERVO_CH, 90);
}

/* ============================================================
 *  МУЛЬТИПЛЕКСОР HP4067
 *
 *  Таблица каналов (S3=GND всегда):
 *    ch=0  S2=0 S1=0 S0=0
 *    ch=1  S2=0 S1=0 S0=1
 *    ch=2  S2=0 S1=1 S0=0
 *    ch=3  S2=0 S1=1 S0=1
 *    ch=4  S2=1 S1=0 S0=0
 *    ch=5  S2=1 S1=0 S0=1
 *    ch=6  S2=1 S1=1 S0=0
 *    ch=7  S2=1 S1=1 S0=1
 * ============================================================ */

const int MUX_TABLE[8][3] = {
    {0, 0, 0},  // канал 0
    {1, 0, 0},  // канал 1
    {0, 1, 0},  // канал 2
    {1, 1, 0},  // канал 3
    {0, 0, 1},  // канал 4
    {1, 0, 1},  // канал 5
    {0, 1, 1},  // канал 6
    {1, 1, 1},  // канал 7
};

// Маппинг логических каналов на физические пины мультиплексора
// Канал Y3 мёртв — станция 3 читается с Y6
const int CH_MAP[6] = { 0, 1, 2, 6, 4, 5 };

void muxSelect(int ch)
{
    if (ch < 0 || ch > 7) return;
    digitalWrite(PIN_MUX_S0, MUX_TABLE[ch][0]);
    digitalWrite(PIN_MUX_S1, MUX_TABLE[ch][1]);
    digitalWrite(PIN_MUX_S2, MUX_TABLE[ch][2]);
}

int readSensor(int channel)
{
    // Маппинг логического канала на физический (Y3 мёртв -> Y6)
    int phys = (channel >= 0 && channel < 6) ? CH_MAP[channel] : channel;
    muxSelect(phys);
    delayMicroseconds(300);  // стабилизация мультиплексора
    return analogRead(PIN_ADC);
}

/* ============================================================
 *  EASING
 * ============================================================ */

int easeInOut(int t)
{
    if (t < 500) {
        return (int)((long)2 * t * t / 1000);
    } else {
        int r = 1000 - t;
        return 1000 - (int)((long)2 * r * r / 1000);
    }
}

/* ============================================================
 *  ПЕРЕВОД ДАННЫХ
 * ============================================================ */

int adcToInput(int adc)
{
    int input = map(adc, ADC_MIN, ADC_MAX, -90, 90);
    if (input < -90) input = -90;
    if (input >  90) input =  90;
    return input;
}

int levelToAngle(int level)
{
    int angle = 90 + level;
    if (angle <   0) angle =   0;
    if (angle > 180) angle = 180;
    return angle;
}

/* ============================================================
 *  ЛОГИКА СТАНЦИИ
 * ============================================================ */

void startDisturbance(int i)
{
    stations[i].phase        = PHASE_DISTURBING;
    stations[i].disturb_from = stations[i].disturbance;

    int strength  = random(DISTURB_MIN, DISTURB_MAX + 1);
    int direction = random(2) ? 1 : -1;
    stations[i].disturb_to       = direction * strength;
    stations[i].disturb_started  = millis();
    stations[i].disturb_duration = random(DISTURB_TIME_MIN, DISTURB_TIME_MAX + 1);
}

void startPause(int i)
{
    stations[i].phase       = PHASE_IDLE;
    stations[i].disturbance = 0;
    stations[i].pause_until = millis() + PAUSE_AFTER_FIX + random(PAUSE_MIN, PAUSE_MAX + 1);
}

void updateStation(int i, unsigned long now)
{
    // Неактивная станция — держим в центре
    if (!active_mask[i]) {
        stations[i].phase               = PHASE_IDLE;
        stations[i].disturbance         = 0;
        stations[i].water_level         = 0;
        stations[i].player_input        = 0;
        stations[i].player_input_smooth = 0;
        stations[i].balanced            = true;
        stations[i].failed              = false;
        stations[i].unbalanced_since    = 0;
        stations[i].servo_angle_smooth  = 90 * 100;
        servoSetAngle(i, 90);
        return;
    }

    // Читаем рычаг
    int adc       = readSensor(i);
    int raw_input = adcToInput(adc);

    // Экспоненциальное сглаживание входа
    // smooth хранит значение * 100
    // формула: new = old * F/100 + raw * (100-F)
    stations[i].player_input_smooth =
        stations[i].player_input_smooth * INPUT_FILTER / 100 +
        (long)raw_input * (100 - INPUT_FILTER);

    stations[i].player_input = (int)(stations[i].player_input_smooth / 100);

    // Логика фазы
    switch (stations[i].phase) {

        case PHASE_IDLE:
            stations[i].disturbance = 0;
            stations[i].water_level = 0 - stations[i].player_input;

            if (now >= stations[i].pause_until) {
                int abs_lvl = stations[i].water_level;
                if (abs_lvl < 0) abs_lvl = -abs_lvl;
                if (abs_lvl <= TOLERANCE) startDisturbance(i);
            }
            break;

        case PHASE_DISTURBING: {
            unsigned long passed = now - stations[i].disturb_started;
            int t = 0;
            if (stations[i].disturb_duration > 0)
                t = (int)(passed * 1000 / stations[i].disturb_duration);
            if (t > 1000) t = 1000;

            int eased = easeInOut(t);
            stations[i].disturbance = stations[i].disturb_from +
                (stations[i].disturb_to - stations[i].disturb_from) * eased / 1000;
            stations[i].water_level = stations[i].disturbance - stations[i].player_input;

            if (t >= 1000) {
                stations[i].disturbance = stations[i].disturb_to;
                stations[i].phase       = PHASE_ACTIVE;
            }
            break;
        }

        case PHASE_ACTIVE: {
            stations[i].water_level = stations[i].disturbance - stations[i].player_input;

            int abs_lvl = stations[i].water_level;
            if (abs_lvl < 0) abs_lvl = -abs_lvl;
            if (abs_lvl <= TOLERANCE) startPause(i);
            break;
        }
    }

    // Плавное движение сервы
    // smooth хранит angle * 100
    // формула: new = old * F/100 + target * (100-F)
    int target_angle = levelToAngle(stations[i].water_level);
    stations[i].servo_angle_smooth =
        stations[i].servo_angle_smooth * SERVO_FILTER / 100 +
        (long)target_angle * (100 - SERVO_FILTER);

    servoSetAngle(i, (int)(stations[i].servo_angle_smooth / 100));

    // Статус баланса
    int abs_lvl = stations[i].water_level;
    if (abs_lvl < 0) abs_lvl = -abs_lvl;

    if (abs_lvl <= TOLERANCE) {
        stations[i].balanced         = true;
        stations[i].failed           = false;
        stations[i].unbalanced_since = 0;
    } else {
        stations[i].balanced = false;
        if (stations[i].unbalanced_since == 0) stations[i].unbalanced_since = now;
        stations[i].failed = ((now - stations[i].unbalanced_since) >= FAIL_TIME);
    }
}

/* ============================================================
 *  ПРОГРЕСС-СЕРВА (канал 6)
 *
 *  IDLE:    90° (центр)
 *  PLAYING: от 90° влево до 0° (progress 0 -> max)
           angle = 90 + progress * 90 / PROGRESS_MAX
 *  WON:     анимация от 0° до 180° за WIN_ANIM_MS,
 *           затем PIN_WIN_OUT = HIGH
 * ============================================================ */

void onGameWon();  // forward declaration

void updateProgress(unsigned long now)
{
    if (gameState != GAME_PLAYING) return;
    if ((now - last_progress_time) < PROGRESS_TICK) return;
    last_progress_time = now;

    int score = 0;
    for (int i = 0; i < NUM_STATIONS; i++) {
        if (!active_mask[i]) continue;
        if      (stations[i].balanced) score += 1;
        else if (stations[i].failed)   score -= 1;
    }

    progress_mdeg += (long)score * PROGRESS_SPEED;
    if (progress_mdeg < PROGRESS_MIN) progress_mdeg = PROGRESS_MIN;
    if (progress_mdeg >= PROGRESS_MAX) {
        progress_mdeg = PROGRESS_MAX;
        onGameWon();
        return;
    }

    // 90° при прогрессе 0, 180° при +MAX, 0° при -MAX
    int progress_angle = 90 + (int)(progress_mdeg * 90 / PROGRESS_MAX);
    servoSetAngle(PROGRESS_SERVO_CH, progress_angle);
}

void updateWinAnimation(unsigned long now)
{
    if (!win_anim_active) return;

    unsigned long elapsed = now - win_anim_start_ms;

    if (elapsed >= WIN_ANIM_MS) {
        servoSetAngle(PROGRESS_SERVO_CH, 170);
        digitalWrite(PIN_WIN_OUT, HIGH);
        delay(1000);
        digitalWrite(PIN_WIN_OUT, LOW);
        win_anim_active = false;
        Serial.println("[WIN] Анимация завершена, PIN_WIN_OUT = HIGH");
        return;
    }

    // Линейно от 0° до 180°
    int angle = 15 + (int)((long)elapsed * 155 / WIN_ANIM_MS);
    servoSetAngle(PROGRESS_SERVO_CH, angle);
}

/* ============================================================
 *  MQTT
 * ============================================================ */

void mqttPublishState()
{
    if (!mqtt.connected()) return;
    const char* state = "IDLE";
    if (gameState == GAME_PLAYING) state = "PLAYING";
    if (gameState == GAME_WON)     state = "WON";
    mqtt.publish(T_STATE, state, true);
}

void mqttPublishInfo(const char* msg)
{
    if (!mqtt.connected()) return;
    mqtt.publish(T_INFO, msg);
}

void mqttPublishButtons()
{
    if (!mqtt.connected()) return;
    char buf[512];
    snprintf(buf, sizeof(buf),
        "START:%s:START|FINISH:%s:FINISH|RESET:%s:RESET|2 players:%s:PLAYERS_2|4 players:%s:PLAYERS_4",
        T_CMD, T_CMD, T_CMD, T_CMD, T_CMD);
    mqtt.publish(T_BUTTONS, buf, true);
}

void mqttPublishProgress()
{
    if (!mqtt.connected()) return;
    if (gameState != GAME_PLAYING) return;
    unsigned long now = millis();
    if ((now - last_mqtt_info) < MQTT_INFO_INTERVAL) return;
    last_mqtt_info = now;

    int count_ok = 0, count_fixing = 0, count_fail = 0;
    for (int i = 0; i < NUM_STATIONS; i++) {
        if (!active_mask[i]) continue;
        if      (stations[i].balanced) count_ok++;
        else if (stations[i].failed)   count_fail++;
        else                           count_fixing++;
    }

    int progress_pct = (int)(progress_mdeg * 100 / PROGRESS_MAX);  // -100..+100

    char buf[128];
    snprintf(buf, sizeof(buf),
        "progress=%d%% | OK:%d fix:%d FAIL:%d | players:%d",
        progress_pct, count_ok, count_fixing, count_fail, active_players);
    mqtt.publish(T_INFO, buf);
}

/* ============================================================
 *  КОМАНДЫ ИГРЫ
 * ============================================================ */

void gameInit()
{
    unsigned long now = millis();
    // Сброс маски активных станций по active_players
    // (onSetPlayers уже мог её настроить — не трогаем)
    for (int i = 0; i < NUM_STATIONS; i++) {
        stations[i].phase               = PHASE_IDLE;
        stations[i].disturbance         = 0;
        stations[i].disturb_to          = 0;
        stations[i].player_input        = 0;
        stations[i].player_input_smooth = 0;
        stations[i].water_level         = 0;
        stations[i].servo_angle_smooth  = 90 * 100;
        stations[i].balanced            = true;
        stations[i].failed              = false;
        stations[i].unbalanced_since    = 0;
        stations[i].pause_until         = now + random(1000, 3001);
        servoSetAngle(i, 90);
    }
    progress_mdeg      = 0;
    last_progress_time = now;
    win_anim_active    = false;
    digitalWrite(PIN_WIN_OUT, LOW);
    servoSetAngle(PROGRESS_SERVO_CH, 90);
}

void onSetPlayers(int count)
{
    active_players = count;
    Serial.printf("=== РЕЖИМ: %d ИГРОКОВ ===\n", active_players);

    if (count >= 6) {
        // Все 6 станций: 0 1 2 3 4 5
        for (int i = 0; i < NUM_STATIONS; i++) active_mask[i] = true;
    } else if (count == 4) {
        // 4 игрока — станции 1 2 3 4
        for (int i = 0; i < NUM_STATIONS; i++) active_mask[i] = false;
        active_mask[1] = true;
        active_mask[2] = true;
        active_mask[3] = true;
        active_mask[4] = true;
        active_players = 4;
    } else {
        // 2 игрока — станции 2 и 3 (середина)
        for (int i = 0; i < NUM_STATIONS; i++) active_mask[i] = false;
        active_mask[2] = true;
        active_mask[3] = true;
        active_players = 2;
    }

    // Неактивные станции в центр
    for (int i = 0; i < NUM_STATIONS; i++) {
        if (!active_mask[i]) servoSetAngle(i, 90);
    }

    char msg[32];
    snprintf(msg, sizeof(msg), "players=%d", active_players);
    mqttPublishInfo(msg);
    mqttPublishButtons();
}

void onGameStart()
{
    Serial.println("=== СТАРТ ИГРЫ ===");
    gameState = GAME_PLAYING;
    gameInit();
    mqttPublishState();
    mqttPublishInfo("game started");
}

void onGameWon()
{
    Serial.println("=== ПОБЕДА! ===");
    gameState           = GAME_WON;
    win_anim_active     = true;
    win_anim_start_ms   = millis();
    mqttPublishState();
    mqttPublishInfo("game won!");
}

void onGameFinish()
{
    Serial.println("=== ПРИНУДИТЕЛЬНЫЙ ФИНИШ ===");
    onGameWon();
}

void onGameReset()
{
    Serial.println("=== СБРОС ===");
    gameState = GAME_IDLE;
    onSetPlayers(6);
    gameInit();
    allServosCenter();
    mqttPublishState();
    mqttPublishInfo("reset — waiting for START");
}

/* ============================================================
 *  MQTT CALLBACK + CONNECT
 * ============================================================ */

void mqttCallback(char* topic, byte* payload, unsigned int length)
{
    char buf[64] = {};
    unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
    memcpy(buf, payload, n);
    Serial.printf("[MQTT] %s -> '%s'\n", topic, buf);

    if (strcmp(topic, T_CMD) != 0) return;

    if      (strcasecmp(buf, "START")     == 0) onGameStart();
    else if (strcasecmp(buf, "FINISH")    == 0) onGameFinish();
    else if (strcasecmp(buf, "RESET")     == 0) onGameReset();
    else if (strcasecmp(buf, "PLAYERS_2") == 0) onSetPlayers(2);
    else if (strcasecmp(buf, "PLAYERS_4") == 0) onSetPlayers(4);
}

void connectMqtt()
{
    static unsigned long last_attempt = 0;
    if (millis() - last_attempt < 5000) return;
    last_attempt = millis();
    if (mqtt.connected()) return;

    Serial.print("[MQTT] Connecting...");

    String cid = "quest-water-";
    cid += String((uint32_t)(ESP.getEfuseMac()), HEX);

    if (mqtt.connect(cid.c_str())) {
        Serial.println(" OK");
        mqtt.subscribe(T_CMD);
        mqttPublishButtons();
        mqttPublishState();
        mqttPublishInfo("booted — waiting for START");
    } else {
        Serial.printf(" FAILED rc=%d\n", mqtt.state());
    }
}

/* ============================================================
 *  WiFi RECONNECT
 * ============================================================ */

void ensureWifi()
{
    if (WiFi.status() == WL_CONNECTED) return;

    static unsigned long lastTry = 0;
    unsigned long now = millis();
    if (now - lastTry < 10000) return;
    lastTry = now;

    Serial.println("[WiFi] Lost! Reconnecting...");
    WiFi.disconnect(true);
    delay(200);
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);       // две точки с одним SSID —
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);   // берём сильнейшую
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#ifndef SH_LEGACY_NET
    WiFi.setTxPower(WIFI_POWER_11dBm);  // C3 SuperMini + Cisco: на максимуме AUTH_EXPIRE
#endif

    int r = 0;
    while (WiFi.status() != WL_CONNECTED && r < 20) {
        delay(500); Serial.print("."); r++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WiFi] Reconnected! IP: %s\n", WiFi.localIP().toString().c_str());
        MDNS.end();
        delay(100);
        MDNS.begin(OTA_HOSTNAME);
    } else {
        Serial.println("[WiFi] Still failed, retry in 10s");
    }
}

/* ============================================================
 *  SETUP
 * ============================================================ */

void setup()
{
    {
        const esp_partition_t *run = esp_ota_get_running_partition();
        esp_ota_img_states_t st;
        g_ota_pending = (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY);
    }
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== КВЕСТ 'УРОВЕНЬ ВОДЫ' ===");

    // --- Пины мультиплексора ---
    // gpio_reset_pin снимает strapping-функцию с GPIO0/1/2 на ESP32-C3
    gpio_reset_pin(GPIO_NUM_0);
    gpio_reset_pin(GPIO_NUM_1);
    gpio_reset_pin(GPIO_NUM_2);
    pinMode(PIN_MUX_S0, OUTPUT);  digitalWrite(PIN_MUX_S0, LOW);
    pinMode(PIN_MUX_S1, OUTPUT);  digitalWrite(PIN_MUX_S1, LOW);
    pinMode(PIN_MUX_S2, OUTPUT);  digitalWrite(PIN_MUX_S2, LOW);
    Serial.println("[PIN] MUX S0/S1/S2 — OUTPUT LOW");

    // --- АЦП ---
    pinMode(PIN_ADC, INPUT);
    analogReadResolution(12);
    Serial.println("[PIN] ADC GPIO3 — INPUT 12bit");

    // --- Выход победы ---
    pinMode(PIN_WIN_OUT, OUTPUT);
    digitalWrite(PIN_WIN_OUT, LOW);
    Serial.println("[PIN] WIN_OUT GPIO4 — OUTPUT LOW");

    // --- randomSeed ---
    randomSeed(analogRead(PIN_ADC));

    // --- I2C ---
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);
    Serial.println("[I2C] OK");

    // --- PCA9685 ---
    pwm.begin();
    pwm.setPWMFreq(SERVO_FREQ);
    delay(10);
    Serial.println("[PCA9685] OK");

    // --- Тест мультиплексора ---
    Serial.println("[MUX] Тест переключения каналов:");
    for (int ch = 0; ch < 8; ch++) {
        muxSelect(ch);
        delay(5);
        Serial.printf("  ch=%d  S0=%d S1=%d S2=%d  adc=%d\n",
            ch,
            digitalRead(PIN_MUX_S0),
            digitalRead(PIN_MUX_S1),
            digitalRead(PIN_MUX_S2),
            analogRead(PIN_ADC));
    }

    // --- Тест сервоприводов (включая прогресс-серву) ---
    Serial.println("[SERVO] Тест: 0 -> 180 -> 90");
    for (int ch = 0; ch <= NUM_STATIONS; ch++) servoSetAngle(ch, 0);
    delay(800);
    for (int ch = 0; ch <= NUM_STATIONS; ch++) servoSetAngle(ch, 180);
    delay(800);
    allServosCenter();
    delay(500);
    Serial.println("[SERVO] Тест завершён");

    // --- WiFi ---
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);       // две точки с одним SSID —
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);   // берём сильнейшую
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#ifndef SH_LEGACY_NET
    WiFi.setTxPower(WIFI_POWER_11dBm);  // C3 SuperMini + Cisco: на максимуме AUTH_EXPIRE
#endif
    Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);

    int r = 0;
    while (WiFi.status() != WL_CONNECTED && r < 40) {
        delay(500); Serial.print("."); r++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("[WiFi] FAILED — offline mode");
    }

    // --- MQTT ---
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(mqttCallback);
    mqtt.setBufferSize(512);
    if (WiFi.status() == WL_CONNECTED) connectMqtt();

    // --- OTA ---
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]()  { Serial.println("[OTA] Start"); });
    ArduinoOTA.onEnd([]()    { Serial.println("[OTA] Done!"); });
    ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
        Serial.printf("[OTA] %u%%\r", p / (t / 100));
    });
    ArduinoOTA.begin();
    if (MDNS.begin(OTA_HOSTNAME)) Serial.printf("[mDNS] %s.local\n", OTA_HOSTNAME);
    Serial.printf("[OTA] Hostname: %s\n", OTA_HOSTNAME);

    // --- Начальное состояние ---
    gameState = GAME_IDLE;
    gameInit();

    Serial.println("\n=== Готово! Ждём START ===\n");
}

/* ============================================================
 *  LOOP
 * ============================================================ */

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

void loop()
{
    ArduinoOTA.handle();
    ota_confirm_or_rollback();
    ensureWifi();

    if (WiFi.status() == WL_CONNECTED) {
        if (!mqtt.connected()) connectMqtt();
        mqtt.loop();
    }

    unsigned long now = millis();

    // Хартбит — сообщаем серверу что живы
    if (mqtt.connected() && (now - last_heartbeat >= HEARTBEAT_INTERVAL)) {
        last_heartbeat = now;
        char hb[64];
        const char* state_str = "IDLE";
        if (gameState == GAME_PLAYING) state_str = "PLAYING";
        if (gameState == GAME_WON)     state_str = "WON";
        snprintf(hb, sizeof(hb), "alive state=%s players=%d", state_str, active_players);
        mqtt.publish(T_INFO, hb);
        // rssi — доп. признак "жив и в сети" для хаба
        mqtt.publish("quest/water/room2/rssi", String(WiFi.RSSI()).c_str());
    }

    // Отладка в IDLE: все каналы в одну строку каждые 300мс
    if (gameState == GAME_IDLE) {
        static unsigned long last_debug = 0;
        if (now - last_debug >= 300) {
            last_debug = now;
            Serial.print("[SENSORS] ");
            for (int ch = 0; ch < NUM_STATIONS; ch++) {
                Serial.printf("ch%d=%4d  ", ch, readSensor(ch));
            }
            Serial.println();
        }
    }

    // Игра
    if (gameState == GAME_PLAYING) {
        for (int i = 0; i < NUM_STATIONS; i++) updateStation(i, now);
        updateProgress(now);
        mqttPublishProgress();
    }

    // Анимация победы (работает и в состоянии GAME_WON)
    if (win_anim_active) updateWinAnimation(now);

    // Без delay — loop крутится максимально быстро
    // delayMicroseconds(300) уже внутри readSensor
}
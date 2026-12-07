// Тест стендов «5 рун»: считыватели PN532 на каналах мультиплексора TCA9548A, сервы стрелок на PCA9685,
// фотодатчики «нуля» стрелок. Всё видно в мониторе и на хабе (runes/room1).
// Стенд N: считыватель — канал READER_MUX[N] мультиплексора, серва — канал N PCA9685, датчик — SENSOR_PIN[N].
// Библиотеки: Adafruit PN532, Adafruit PWM Servo Driver, TCA9548 (Rob Tillaart), PicoMQTT.
//
// Опрос карт — по одному считывателю, по очереди, без пауз. Каждая команда PN532 доходит до конца
// (ответ дочитывается) прежде чем мультиплексор переключится на следующий канал.
//
// Стрелка выбранного стенда — с калибровкой из основной прошивки (hand.h): угол, руна под стрелкой.
//
// Команды (монитор или кнопки/cmd на хабе):
//   st N        — выбрать стенд N (0..7); next — следующий
//   fwd / back  — крутить стрелку выбранного стенда вперёд / назад, stop — все сервы стоп
//   home        — тиками до датчика: точный ноль
//   edge        — стрелку руками поставили на границу секторов → узнать, где границы (сохраняется)
//   cal         — снять таблицу «импульс → скорость» (несколько минут, сохраняется); tab — показать
//   rune K      — стрелку на руну K (0..9)
//   shift D     — сдвинуть все руны на D° (плюс — вперёд по ходу стрелки), сохраняется
//   roff K D    — поправка точки остановки руны K на D° (roff K-L D — для рун K..L), сохраняется у стенда
//   check 0|1   — (check без числа — переключить) проверка: карту положили на считыватель выбранного стенда → стрелка едет на её руну (по умолчанию 1)
//   cards?      — какие карты каким рунам принадлежат (в монитор, число — на хаб)
//   learn K     — карту на считывателе выбранного стенда записать за руной K; learn без числа — за руной под стрелкой
//   s N 1500    — импульс сервы N в мкс (1500 ≈ стоп)
//   r           — заново найти считыватели
#include <Arduino.h>
#include <Wire.h>
#include <TCA9548.h>
#include <Adafruit_PN532.h>
#include <Adafruit_PWMServoDriver.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PicoMQTT.h>
#include "esp_ota_ops.h"
#include "nvs.h"

// ---------- сеть ----------
const char *WIFI_SSID = "weasgley";
const char *WIFI_PASS = "weasgley123";
#define HOSTNAME   "runes-room1"
#define TOPIC      "quest/runes/room1/"
PicoMQTT::Client mqtt("quest-hub.local", 1883, HOSTNAME);

// Всё, что пишем в монитор, — ещё и на хаб построчно (топик log): станцию можно отлаживать без шнурка.
class Tee : public Print {
  char line[160]; size_t n = 0;
public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (c == '\n') { line[n] = 0; if (n && mqtt.connected()) mqtt.publish(TOPIC "log", line); n = 0; }
    else if (c != '\r' && n < sizeof(line) - 1) line[n++] = c;
    return 1;
  }
};
Tee Log;

// Автооткат: прошивка по воздуху подтверждает себя только с Wi-Fi и хабом; нет их 5 минут — откат на прошлую.
extern "C" bool verifyRollbackLater() { return true; }
const uint32_t ROLLBACK_MS = 5UL * 60 * 1000;
bool otaPending = false;

// ---------- железо ----------
const int SDA_PIN = 4;
const int SCL_PIN = 5;
const int CHANNELS = 8;                 // каналы мультиплексора и PCA9685 0..7
// фотодатчик стрелки каждого стенда (-1 — нет). Стенд 2 — GPIO0, как в основной прошивке.
const int SENSOR_PIN[CHANNELS] = { 1, 3, 0, 6, 7, -1, -1, -1 };
// Канал мультиплексора для считывателя стенда N (если канал мукса сдохнет — переставить здесь).
const int READER_MUX[CHANNELS] = { 0, 1, 2, 3, 4, 5, 6, 7 };
int watchCh = -1;                        // watch K: раз в секунду проверять считыватель стенда K, писать «появился/пропал»; -1 — выкл
const int SENSOR_ACTIVE = 0;            // уровень «стрелка над датчиком»
const int STOP_US = 1500;               // серва 360°: стоп
const int FWD_US  = 1560;               // «вперёд» без калибровки — медленно
const int BACK_US = 1440;
const int MISSES_TO_REMOVE = 3;         // столько промахов подряд — карту убрали (один промах бывает и с картой)

TCA9548 mux(0x70);
Adafruit_PN532 nfc(255, 255, &Wire);    // один объект на все считыватели: перед обращением выбираем канал
Adafruit_PWMServoDriver pca(0x40);
#include "hand.h"

// Мощность и чувствительность — подобраны вживую 2026-11-05 (nfc_test): tx 3, rx 5, th 8.
// RFConfiguration, пункт 0x0A — аналоговые настройки ISO14443A 106 кбит/с.
const uint8_t RF_SETTINGS[] = {
  0x32, 0x0A,
  0x59,   // CIU_RFCfg:       усиление приёмника 5 из 7
  0x34,   // CIU_GsNOn:       мощность поля 3 из 15
  0x0F,   // CIU_CWGsP:       мощность поля 3 из 15
  0x11,   // CIU_ModGsP       (заводское)
  0x4D,   // CIU_DemodRfOn    (заводское)
  0x85,   // CIU_RxThreshold: порог 8 из 15
  0x61, 0x6F, 0x26, 0x62, 0x87   // остальное заводское
};
// Сколько раз PN532 ищет карту за один запрос: заводское 0xFF = бесконечно (пустой считыватель ждал весь таймаут).
// 5 попыток: лежащую карту находит с первой, при нашей малой мощности одной попытки не хватало —
// карта «мигала» 2–3 раза в секунду. Пустой считыватель отвечает чуть дольше — это не страшно.
// Мощность поля по стендам (1..15). Стенд 4 (2026-12-07): на 3 карта мигала, на 6+ и на 1 не видна, на 2 — стабильно.
const uint8_t RF_POWER[CHANNELS] = {3, 3, 3, 3, 2, 3, 3, 3};
void sendRf(int ch, int P, int R = 5);
const uint8_t RETRIES_SETTING[] = { 0x32, 0x05, 0xFF, 0x01, 0x05 };
const uint16_t READ_TIMEOUT_MS = 100;   // запас: обычно ответ приходит быстрее

bool     present[CHANNELS];             // на канале есть PN532
String   card[CHANNELS];                // UID карты на считывателе, "" — карты нет
uint8_t  misses[CHANNELS];
uint8_t  readerFails[CHANNELS];         // сколько раз подряд считыватель не ответил
int      servoUs[CHANNELS];
int      passes[CHANNELS];              // сколько раз стрелка прошла над датчиком
int      lastSensor[CHANNELS];
int      selected = 2;                  // стенд для кнопок стрелки
uint32_t cycleMs = 0;                   // сколько занял последний круг опроса карт
bool     infoDirty = true;
String   pendingCmd;

// ---------- какая карта — какая руна ----------
// Привязку записала основная прошивка при обучении: раздел NVS "cards", ключ — UID (hex), значение — руна 0..9.
bool checkMode = true;
int  pendingRune = -1;                  // руна, на которую надо поехать (после круга опроса)
float walkFrom = -1, walkTo = -1;       // последний walk: откуда (через ноль) и докуда дошёл щелчками
int  pendingStand = -1;                 // карту положили на другой стенд — сначала переключиться на него

// Значение в NVS: руна + 10 × (стенд + 1) — карточки уникальны, у каждого стенда свой набор (2026-12-07);
// старые записи — просто руна 0..9 (стенд неизвестен).
int cardVal(const String &uid) {
  if (uid == "") return -1;
  Preferences p;
  if (!p.begin("cards", true)) return -1;
  int v = p.getChar(uid.c_str(), -1);
  p.end();
  return v;
}
int cardRune(const String &uid)  { int v = cardVal(uid); return v < 0 ? -1 : v % 10; }
int cardStand(const String &uid) { int v = cardVal(uid); return v < 10 ? -1 : v / 10 - 1; }

// Записать карту за руной rune стенда stand
void learnCard(const String &uid, int rune, int stand) {
  Preferences p;
  p.begin("cards", false);
  p.putChar(uid.c_str(), rune + 10 * (stand + 1));
  p.end();
  Log.printf("карта %s записана за руной %d стенда %d\n", uid.c_str(), rune, stand);
}

void listCards() {
  nvs_iterator_t it = nullptr;
  int n = 0, noStand = 0;
  esp_err_t e = nvs_entry_find("nvs", "cards", NVS_TYPE_ANY, &it);
  while (e == ESP_OK) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);
    int st = cardStand(info.key);
    Log.printf("  %s = стенд %d руна %d\n", info.key, st, cardRune(info.key));
    n++; if (st < 0) noStand++;
    e = nvs_entry_next(&it);
  }
  nvs_release_iterator(it);
  Log.printf("карт: %d, без стенда: %d\n", n, noStand);
  mqtt.publish(TOPIC "cards", ("обучено карт: " + String(n)).c_str());
}

// ---------- считыватели ----------
// Команда настройки + дочитать ответ (библиотека его не читает — тогда следующий поиск карты сбивается).
void sendSetting(const uint8_t *cmd, uint8_t len) {
  uint8_t buf[16];
  memcpy(buf, cmd, len);
  nfc.sendCommandCheckAck(buf, len);
  Wire.requestFrom(0x24, 12);
  while (Wire.available()) Wire.read();
}

// Аналоговые настройки с мощностью поля P (1..15) и усилением приёмника R (0..7); канал мукса уже выбран
void sendRf(int ch, int P, int R) {
  uint8_t s[sizeof(RF_SETTINGS)]; memcpy(s, RF_SETTINGS, sizeof(s));
  s[2] = (s[2] & 0x8F) | (R << 4);
  s[3] = (P << 4) | 0x04;
  s[4] = P == 3 ? 0x0F : (P * 63 + 7) / 15;          // 3 — как подобрано 2026-11-06 (0x0F)
  sendSetting(s, sizeof(s));
}

void hubLog(const char *fmt, ...);
// Настроить PN532 стенда ch (канал мукса уже выбран): true — считыватель есть и отвечает.
bool initReader(int ch, bool quiet = false) {
  present[ch] = false; card[ch] = ""; misses[ch] = 0;
  Wire.beginTransmission(0x24);           // спрашиваем только адрес PN532: перебор всех адресов его вешал
  if (Wire.endTransmission() != 0) { if (!quiet) Log.printf("канал %d (мукс %d): пусто\n", ch, READER_MUX[ch]); return false; }
  nfc.begin();
  uint32_t v = nfc.getFirmwareVersion();
  if (!v) { Log.printf("канал %d (мукс %d): на 0x24 кто-то есть, но PN532 не ответил\n", ch, READER_MUX[ch]); return false; }
  nfc.SAMConfig();
  sendSetting(RETRIES_SETTING, sizeof(RETRIES_SETTING));
  sendRf(ch, RF_POWER[ch]);
  present[ch] = true;
  Log.printf("канал %d (мукс %d): PN532, прошивка %d.%d\n", ch, READER_MUX[ch], (int)(v >> 16) & 0xFF, (int)(v >> 8) & 0xFF);
  return true;
}

void findReaders() {
  int n = 0;
  for (int ch = 0; ch < CHANNELS; ch++) {
    mux.selectChannel(READER_MUX[ch]);
    if (initReader(ch)) n++;
  }
  mux.disableAllChannels();
  Log.printf("считывателей: %d\n", n);
  infoDirty = true;
}

// watch: отвечает ли считыватель стенда watchCh на шине. Пишем только изменения; появился — сразу настраиваем.
int watchState = -1;                     // -1 неизвестно, 0 нет, 1 есть
uint32_t watchSince = 0;
void watchReader() {
  if (watchCh < 0 || watchCh >= CHANNELS) return;
  mux.selectChannel(READER_MUX[watchCh]);
  Wire.beginTransmission(0x24);
  bool ack = Wire.endTransmission() == 0;
  bool ok = ack && (present[watchCh] || initReader(watchCh, true));
  if (!ack) present[watchCh] = false;
  mux.disableAllChannels();
  int st = ok ? 1 : 0;
  if (st != watchState) {
    uint32_t was = (millis() - watchSince) / 1000;
    if (watchState >= 0) hubLog("watch: стенд %d (мукс %d): %s (до этого %s %lu с)", watchCh, READER_MUX[watchCh],
                                ok ? "PN532 ЕСТЬ" : ack ? "0x24 отвечает, PN532 нет" : "ПРОПАЛ", watchState ? "был" : "не было", (unsigned long)was);
    else hubLog("watch: стенд %d (мукс %d): %s", watchCh, READER_MUX[watchCh], ok ? "PN532 ЕСТЬ" : "нет");
    watchState = st; watchSince = millis(); infoDirty = true;
  }
}

// Один считыватель: прочитать карту, сообщить, если что-то поменялось.
void pollReader(int ch) {
  mux.selectChannel(READER_MUX[ch]);
  uint8_t uid[10], len = 0;
  uint32_t t0 = millis();
  String now = "";
  if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &len, READ_TIMEOUT_MS)) {
    char hex[3];
    for (int i = 0; i < len && i < 7; i++) { sprintf(hex, "%02X", uid[i]); now += hex; }
  } else if (millis() - t0 >= READ_TIMEOUT_MS) {
    // PN532 так и не ответил — прерываем его поиск кадром ACK, чтобы следующий запрос начался с чистого листа
    const uint8_t ack[] = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
    Wire.beginTransmission(0x24); Wire.write(ack, sizeof(ack)); Wire.endTransmission();
    Log.printf("канал %d: PN532 не ответил за %d мс\n", ch, READ_TIMEOUT_MS);
    if (++readerFails[ch] >= 3) {                  // три раза подряд — настраиваем считыватель заново
      readerFails[ch] = 0;
      Log.printf("канал %d: настраиваю считыватель заново\n", ch);
      nfc.begin();
      if (nfc.getFirmwareVersion()) {
        nfc.SAMConfig();
        sendSetting(RETRIES_SETTING, sizeof(RETRIES_SETTING));
        sendRf(ch, RF_POWER[ch]);
      }
    }
  } else readerFails[ch] = 0;
  if (now != "") readerFails[ch] = 0;

  if (now == "" && card[ch] != "" && ++misses[ch] < MISSES_TO_REMOVE) return;   // одиночный промах — не «убрали»
  misses[ch] = 0;
  if (now == card[ch]) return;
  if (now != "") Log.printf("%7lu мс  стенд %d: карта %s\n", millis(), ch, now.c_str());
  else           Log.printf("%7lu мс  стенд %d: карту убрали (%s)\n", millis(), ch, card[ch].c_str());
  card[ch] = now;
  int r = cardRune(now);
  if (now != "") Log.printf("           это руна %s\n", r >= 0 ? String(r).c_str() : "? (карта не обучена)");
  if (checkMode && now != "") {                    // калибровка: карту положили — этот стенд, стрелка на её руну
    if (ch != selected) pendingStand = ch;
    pendingRune = r;                               // -1 — карта не обучена: ждём learn K
    if (r < 0) hubLog("stand %d: card %s unknown - learn K", ch + 1, now.c_str());
  }
  mqtt.publish(TOPIC "card", (String(ch) + " " + (now == "" ? "-" : now) + (r >= 0 ? " " + String(r) : "")).c_str());
  infoDirty = true;
}

// ---------- сервы и датчики ----------
void pcaAllCallOff() {
  // PCA9685 по умолчанию отвечает и на общий адрес 0x70 — тот же, что у мультиплексора. Отключаем бит ALLCALL.
  Wire.beginTransmission(0x40); Wire.write(0x00); Wire.endTransmission();
  if (Wire.requestFrom(0x40, 1) == 1) {
    uint8_t mode1 = Wire.read();
    Wire.beginTransmission(0x40); Wire.write(0x00); Wire.write(mode1 & ~0x01); Wire.endTransmission();
  }
}

void setServo(int ch, int us) {
  servoUs[ch] = us;
  if (ch == H.ch) handUs(us);             // выбранная стрелка — через hand.h, чтобы угол считался
  else servoOut(ch, us);
  infoDirty = true;
}

void stopAll() {
  for (int ch = 0; ch < CHANNELS; ch++) setServo(ch, STOP_US);
}

bool overSensor(int ch) {
  return SENSOR_PIN[ch] >= 0 && digitalRead(SENSOR_PIN[ch]) == SENSOR_ACTIVE;
}

// Датчики опрашиваются и между считывателями: стрелка не должна проскочить датчик за круг опроса.
void sensorsPoll() {
  for (int ch = 0; ch < CHANNELS; ch++) {
    if (SENSOR_PIN[ch] < 0) continue;
    int v = digitalRead(SENSOR_PIN[ch]);
    if (v == lastSensor[ch]) continue;
    lastSensor[ch] = v;
    if (v == SENSOR_ACTIVE) {
      passes[ch]++;
      if (ch != H.ch) Log.printf("%7lu мс  стенд %d: стрелка над датчиком (проход %d)\n", millis(), ch, passes[ch]);
    }
    infoDirty = true;
  }
}

// ---------- проверка шины: провалы питания, зависания ----------
// После провала питания PCA9685 просыпается в режиме сна (сервы молчат) и снова отвечает на общий адрес 0x70.
// Мультиплексор может перестать отвечать, если кто-то держит линию. Раз в секунду проверяем и чиним что можем.
// PN532, который держит SCL, чинит только выключение питания — тогда на хабе «I2C!».
bool pcaOk = true, busOk = true;

void pcaInit() {
  pcaAllCallOff();                      // до всего: иначе PCA9685 отвечает и за мультиплексор
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  pcaAllCallOff();                      // begin() включает ALLCALL обратно
  for (int ch = 0; ch < CHANNELS; ch++) servoOut(ch, servoUs[ch]);   // вернуть сервам их импульсы
}

// Освободить шину: 9 тактов SCL (кто держал SDA — отпустит), потом STOP
void i2cRecover() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) { digitalWrite(SCL_PIN, LOW); delayMicroseconds(10); digitalWrite(SCL_PIN, HIGH); delayMicroseconds(10); }
  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(SDA_PIN, LOW); delayMicroseconds(10); digitalWrite(SDA_PIN, HIGH); delayMicroseconds(10);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(1000);
}

void busCheck() {
  // PCA9685: читаем MODE1. Бит 4 — сон, бит 0 — общий адрес: любой из них — плата сбрасывалась
  Wire.beginTransmission(0x40); Wire.write(0x00);
  bool answered = Wire.endTransmission() == 0 && Wire.requestFrom(0x40, 1) == 1;
  uint8_t mode1 = answered ? Wire.read() : 0;
  if (answered && (mode1 & 0x11)) {
    Log.printf("[pca] плата сбрасывалась (MODE1 %02X) — настраиваю заново\n", mode1);
    pcaInit();
  }
  if (answered != pcaOk) { pcaOk = answered; Log.println(pcaOk ? "[pca] отвечает" : "[pca] НЕ ОТВЕЧАЕТ"); infoDirty = true; }

  // Мультиплексор: не отвечает — освобождаем шину и поднимаем всё заново (не чаще раза в 5 с)
  static uint32_t lastFix = 0;
  if (mux.isConnected()) { if (!busOk) { busOk = true; infoDirty = true; Log.println("[i2c] шина в порядке"); } return; }
  if (millis() - lastFix < 5000) return;
  lastFix = millis();
  Log.println("[i2c] мультиплексор не отвечает — освобождаю шину, настраиваю всё заново");
  i2cRecover();
  pcaInit();
  busOk = mux.begin();
  if (busOk) { mux.disableAllChannels(); findReaders(); }
  else Log.println("[i2c] не помогло — нужно выключить питание станции");
  infoDirty = true;
}

#include "game.h"

// ---------- хаб ----------
// info на хабе — до 64 байт, поэтому только выбранный стенд. Пример: «ст2 руна 3 · 127° ⟳ | карта 2A81 | ● | 130 мс»
// (все карты всех стендов — в мониторе и в топике card)
String busy = "";                       // что делает стрелка сейчас (home, edge, cal, rune K)
String info() {
  if (gameOn) {
    String g = (!busOk ? "I2C! " : !pcaOk ? "PCA! " : "") + gameInfo();
    return g.length() > 64 ? g.substring(0, 64) : g;
  }
  String s = !busOk ? "I2C! " : !pcaOk ? "PCA! " : "";   // поломка — в начале, чтобы не обрезалась
  if (watchCh >= 0) s += "r" + String(READER_MUX[watchCh]) + (watchState == 1 ? "✓ " : "✗ ");
  s += "S" + String(selected + 1);
  int r = handRune();
  if (r >= 0) s += " rune " + String(r);
  s += H.angleKnown ? " · " + String((int)H.angle) + "°" : " · angle?";
  int us = servoUs[selected];
  s += busy.length() ? " " + busy : us > STOP_US ? " ⟳" : us < STOP_US ? " ⟲" : "";
  if (present[selected] && card[selected] != "") {
    int r = cardRune(card[selected]);
    s += " | card " + card[selected].substring(card[selected].length() - 4) + (r >= 0 ? "→" + String(r) : "→?");
  }
  else if (present[selected]) s += " | no card";
  else s += " | no NFC";
  if (overSensor(selected)) s += " | ●";
  s += " | " + String(cycleMs) + " ms";
  // хаб берёт 64 байта: длиннее — режем по границе символа (русская буква — 2 байта, значки — 3)
  int n = s.length();
  if (n > 64) { n = 64; while (n > 0 && ((uint8_t)s[n] & 0xC0) == 0x80) n--; s = s.substring(0, n); }
  return s;
}

void publishButtons() {
  mqtt.publish(TOPIC "buttons",
    "Fwd:"          TOPIC "cmd:fwd|"
    "Back:"         TOPIC "cmd:back|"
    "Stop:"         TOPIC "cmd:stop|"
    "Home:"         TOPIC "cmd:home|"
    "-2 deg:"       TOPIC "cmd:adj -2|"
    "+2 deg:"       TOPIC "cmd:adj 2|"
    "Check on/off:" TOPIC "cmd:check|"
    "Next stand:"   TOPIC "cmd:next|"
    "Game on/off:"  TOPIC "cmd:game|"
    "Test/Fight:"   TOPIC "cmd:gtest|"
    "Start:"        TOPIC "cmd:start|"
    "Reset:"        TOPIC "cmd:greset", 0, true);
}

// ---------- команды ----------
void ticksFwd(int n) {                           // n щелчков вперёд с паузой (видно глазом); stop прерывает
  for (int i = 0; i < n && pendingCmd != "stop"; i++) {
    tickOnce(1); uint32_t t = millis(); while (millis() - t < 350) { idle(); delay(1); }
  }
}

void command(String c) {
  // игра: on/off, тест/бой, старт, сброс, окно
  if (c == "game" || c.startsWith("game ")) { gameEnable(c == "game" ? !gameOn : c.substring(5).toInt()); return; }
  if (c == "gtest" || c.startsWith("gtest ")) { gameSetTest(c == "gtest" ? !gameTest : c.substring(6).toInt()); return; }
  if (c == "start") { if (gameOn) startBtn = true; else hubLog("start: игра выключена (game 1)"); return; }
  if (c == "greset") { if (gameOn) gamePark(); return; }
  if (c.startsWith("gwin ")) {
    GAME_WIN_S = constrain(c.substring(5).toFloat(), 2, 120);
    Preferences p; p.begin("game", false); p.putFloat("win", GAME_WIN_S); p.end();
    hubLog("[game] окно руны %.0f с", GAME_WIN_S); return;
  }
  if (gameOn) {                                    // во время игры стрелками командует игра
    static const char *motion[] = {"st ", "next", "walk", "go ", "rune", "home", "edge", "cal", "tickcal", "fwd", "back", "wig", "tour", "learn", "s "};
    for (auto m : motion) if (c.startsWith(m)) { hubLog("игра включена — сначала game 0 (Game on/off)"); return; }
  }
  c.trim();
  if (c == "stop") { stopAll(); Log.println("все сервы стоп"); }
  else if (c == "pca") {                  // диагностика PCA9685: регистры, потом настроить заново и стоп
    auto rd = [](uint8_t r) -> int { Wire.beginTransmission(0x40); Wire.write(r); if (Wire.endTransmission() != 0) return -1;
                                     return Wire.requestFrom(0x40, 1) == 1 ? Wire.read() : -1; };
    hubLog("pca: MODE1 %02X MODE2 %02X PRESCALE %d (50 Гц ≈ 121)", rd(0x00) & 0xFF, rd(0x01) & 0xFF, rd(0xFE));
    pcaInit(); stopAll();
    hubLog("pca: настроил заново, PRESCALE %d, все 1500", rd(0xFE));
  }
  else if (c.startsWith("rf ")) {                // rf CH P [R] — мощность поля P (1..15, у всех 3) и усиление приёмника R (0..7, у всех 5) считывателю CH, вживую
    int ch = -1, P = 3, R = 5;
    sscanf(c.c_str() + 3, "%d %d %d", &ch, &P, &R);
    if (ch < 0 || ch >= CHANNELS) { hubLog("rf: стенд?"); }
    else {
      P = constrain(P, 1, 15); R = constrain(R, 0, 7);
      mux.selectChannel(READER_MUX[ch]);
      sendRf(ch, P, R);
      card[ch] = ""; misses[ch] = 0;
      hubLog("rf: стенд %d мощность %d/15 приёмник %d/7 (до перезагрузки)", ch, P, R);
    }
  }
  else if (c == "i2c" || c.startsWith("i2c ")) {   // i2c [N] — скан шины: общие адреса + каждый канал мукса; N проходов — стабильность
    int passes = c.length() > 4 ? max(1, (int)c.substring(4).toInt()) : 1;
    auto ping = [](uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; };
    hubLog("i2c: линии в покое SDA=%d SCL=%d (должно 1 1), сервы: %d %d %d %d %d мкс", digitalRead(SDA_PIN), digitalRead(SCL_PIN),
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], servoUs[4]);
    mux.disableAllChannels();
    String root;
    for (int a = 1; a < 127; a++) if (ping(a)) root += " " + String(a, HEX);
    hubLog("i2c: без канала отвечают:%s (ждём 40 PCA, 70 мукс)", root.length() ? root.c_str() : " НИКТО");
    int ok24[8] = {0}, errMux = 0;
    for (int p = 0; p < passes; p++)
      for (int ch = 0; ch < 8; ch++) {
        if (!mux.selectChannel(ch)) { errMux++; continue; }
        if (ping(0x24)) ok24[ch]++;
        if (p == 0) {
          String l;
          for (int a = 1; a < 127; a++) if (a != 0x40 && a != 0x70 && ping(a)) l += " " + String(a, HEX);
          hubLog("i2c: канал %d:%s", ch, l.length() ? l.c_str() : " пусто");
        }
      }
    mux.disableAllChannels();
    if (passes > 1) hubLog("i2c: %d проходов, PN532 (0x24) ответил: к0 %d к1 %d к2 %d к3 %d к4 %d | мукс не переключился %d раз",
                           passes, ok24[0], ok24[1], ok24[2], ok24[3], ok24[4], errMux);
  }
  else if (c == "off") {                  // снять импульс со всех серв (360° без сигнала стоят)
    for (int ch = 0; ch < 16; ch++) pca.setPWM(ch, 0, 4096);
    hubLog("off: импульс снят со всех каналов");
  }
  else if (c == "fwd")  { setServo(selected, H.calibrated ? usFor(140) : FWD_US);  Log.printf("стенд %d: вперёд\n", selected); }
  else if (c == "back") { setServo(selected, H.calibrated ? usFor(-140) : BACK_US); Log.printf("стенд %d: назад\n", selected); }
  else if (c == "next" || c.startsWith("st ")) {
    int n = c == "next" ? (selected + 1) % CHANNELS : c.substring(3).toInt();
    if (n >= 0 && n < CHANNELS) { stopAll(); selected = n; handSelect(n, SENSOR_PIN[n]); lastRune = -1; lastGo = -1; walkFrom = walkTo = -1; }
  }
  else if (c == "home" || c == "edge" || c == "cal" || c.startsWith("rune ")) {
    if (SENSOR_PIN[selected] < 0) { Log.printf("стенд %d: нет датчика\n", selected); return; }
    busy = c; infoDirty = true; idle();
    if (c == "home") handHome();
    else if (c == "edge") handEdge();
    else if (c == "cal") handCalibrate();
    else handRuneGo(constrain(c.substring(5).toInt(), 0, SECTORS - 1));
    busy = "";
    servoUs[selected] = H.us;
  }
  else if (c.startsWith("edge ")) {              // edge A — граница секторов на A° от нуля датчика (без установки руками)
    H.edge = wrap360(c.substring(5).toFloat());
    for (int i = 0; i < SECTORS; i++) H.bnd[i] = -1;
    handSave();
    hubLog("edge: граница секторов стенда %d = %.1f°", selected, H.edge);
  }
  else if (c.startsWith("copy ")) {              // copy N — границы рун (edge + обученные) взять со стенда N, скорость — своя
    int n = c.substring(5).toInt();
    Preferences p;
    if (n < 0 || n >= CHANNELS || n == selected || !p.begin(("hand" + String(n)).c_str(), true)) { hubLog("copy: у стенда %d нет калибровки", n); return; }
    H.edge = p.getFloat("edge", -1);
    for (int i = 0; i < SECTORS; i++) H.bnd[i] = -1;
    p.getBytes("bnd", H.bnd, sizeof(H.bnd));
    p.end();
    handSave();
    String b; for (int i = 0; i < SECTORS; i++) b += String(H.bnd[i] < 0 ? -1 : (int)H.bnd[i]) + " ";
    hubLog("copy: стенд %d взял границы стенда %d: edge %.1f°, bnd %s", selected, n, H.edge, b.c_str());
  }
  else if (c == "tour" || c.startsWith("tour ")) { // прогон: руны 0..9 по очереди, на каждой пауза (по умолчанию 4 с), stop — прервать
    if (SENSOR_PIN[selected] < 0 || H.edge < 0) { hubLog("tour: нет датчика или границ (edge)"); return; }
    int pauseS = c == "tour" ? 4 : max(1L, c.substring(5).toInt());
    busy = "tour"; infoDirty = true;
    for (int k = 0; k < SECTORS; k++) {
      busy = "tour " + String(k); infoDirty = true; idle();
      if (!handRuneGo(k)) break;
      servoUs[selected] = H.us;
      hubLog("tour: стенд %d стоит на руне %d (%.0f°)", selected, k, H.angle);
      uint32_t t0 = millis();
      while (millis() - t0 < (uint32_t)pauseS * 1000 && pendingCmd != "stop") { idle(); delay(5); }
      if (pendingCmd == "stop") { hubLog("tour: прерван"); break; }
    }
    busy = "";
    servoUs[selected] = H.us;
  }
  else if (c == "tab") printTable();
  else if (c.startsWith("go ")) {                // go A — стрелку на A° от датчика (так же, как в игре: через проход датчика)
    busy = "go"; infoDirty = true; idle();
    handGo(atof(c.c_str() + 3)); servoUs[selected] = H.us; busy = "";
  }
  else if (c == "wig" || c.startsWith("wig ")) { // wig [N] — показать руну щелчками: N щелчков вперёд, 2N назад, N вперёд, 2 раза (N=2, щелчок ≈ tickDeg)
    int n = c.length() > 4 ? max(1L, c.substring(4).toInt()) : 2;
    auto ticks = [&](int k, int dir) { for (int i = 0; i < k; i++) { tickOnce(dir); uint32_t t = millis(); while (millis() - t < 350) { idle(); delay(1); } } };
    busy = "wig"; infoDirty = true;
    for (int r = 0; r < 2; r++) { ticks(n, 1); ticks(2 * n, -1); ticks(n, 1); }
    busy = ""; servoUs[selected] = H.us; infoDirty = true;
    hubLog("wig: %d ticks (~%.0f deg) each way x2 around %.0f deg", n, n * H.tickDeg, lastGo);
  }
  else if (c == "tickcal") {                    // длина щелчка: щёлкать вперёд, считать щелчки между двумя проходами датчика
    busy = "tickcal"; infoDirty = true; passPoll();
    int n = 0, got = 0, from = 0;
    uint32_t pc = passCount;                       // счётчик проходов (newPass съедает handTrack)
    while (got < 2 && n < 400 && pendingCmd != "stop") {
      tickOnce(1); n++;
      uint32_t t = millis(); while (millis() - t < 250) { idle(); delay(1); }
      passPoll(); if (passCount != pc) { pc = passCount; got++; if (got == 1) from = n; }
    }
    if (got == 2 && n > from) { H.tickDeg = 360.0f / (n - from); handSave(); hubLog("tickcal: stand %d, %d ticks per turn = %.2f deg/tick", selected + 1, n - from, H.tickDeg); }
    else hubLog("tickcal: failed (%d ticks, %d passes)", n, got);
    busy = ""; servoUs[selected] = H.us; infoDirty = true;
  }
  else if (c.startsWith("walk ")) {             // walk S E — встать на S° (через ноль), дальше только щелчками вперёд до E° (как в игре)
    float A = 0, B = 0;
    if (sscanf(c.c_str() + 5, "%f %f", &A, &B) != 2 || B < A) { hubLog("walk: walk S E (E >= S, deg from sensor)"); return; }
    busy = "walk"; infoDirty = true; idle();
    if (handReach(A)) {
      int n = (int)lroundf((B - A) / H.tickDeg);
      ticksFwd(n);
      walkFrom = wrap360(A); walkTo = wrap360(A + n * H.tickDeg);
      hubLog("walk: %.1f -> %.1f deg, %d ticks of %.1f deg", walkFrom, walkTo, n, H.tickDeg);
    }
    busy = ""; servoUs[selected] = H.us; infoDirty = true;
  }
  else if (c.startsWith("rs ") || c.startsWith("re ")) {   // rs K [A] / re K [B] — старт / конец руны K (по умолчанию — из последнего walk)
    int k = -1; float v = -1;
    int got = sscanf(c.c_str() + 3, "%d %f", &k, &v);
    if (got < 2) v = c[1] == 's' ? walkFrom : walkTo;      // walk S E: rs = S, re = E
    else v = wrap360(v);
    if (k < 0 || k >= SECTORS || v < 0) hubLog("rs/re: rs K [deg] / re K [deg] (K 0..9), or walk first");
    else { (c[1] == 's' ? H.rst : H.ren)[k] = v; handSave();
           hubLog("stand %d rune %d %s = %.1f deg", selected + 1, k, c[1] == 's' ? "START" : "END", v); }
  }
  else if (c == "runes?") {                      // старт/конец всех рун выбранного стенда
    String l;
    for (int k = 0; k < SECTORS; k++) l += " " + String(k) + ":" + (H.rst[k] >= 0 ? String((int)H.rst[k]) : "?") + "-" + (H.ren[k] >= 0 ? String((int)H.ren[k]) : "?");
    hubLog("stand %d runes start-end:%s", selected + 1, l.c_str());
  }
  else if (c.startsWith("adj ")) {               // adj D — поправка последней руны выбранного стенда +D° (вперёд), сохранить и переехать; adj K D — руны K
    int k = lastRune; float d = 0;
    if (sscanf(c.c_str() + 4, "%d %f", &k, &d) != 2) { k = lastRune; d = atof(c.c_str() + 4); }
    if (k < 0 || k >= SECTORS) hubLog("adj: no rune yet - place a card first");
    else { H.roff[k] += d; handSave(); hubLog("adj: stand %d rune %d offset %+.0f (total %+.0f)", selected + 1, k, d, H.roff[k]); command("rune " + String(k)); }
  }
  else if (c.startsWith("roff ")) {              // roff K D — руне K поправка D° (плюс — вперёд), сохраняется; roff K-L D — для рун K..L
    int k1 = -1, k2 = -1; float d = 0;
    if (sscanf(c.c_str() + 5, "%d-%d %f", &k1, &k2, &d) != 3) { k2 = -1; if (sscanf(c.c_str() + 5, "%d %f", &k1, &d) != 2) k1 = -1; k2 = k1; }
    if (k1 < 0 || k2 < k1 || k2 >= SECTORS) { hubLog("roff: формат roff K D или roff K-L D (руны 0..9)"); return; }
    for (int k = k1; k <= k2; k++) H.roff[k] = d;
    handSave();
    String t; for (int k = 0; k < SECTORS; k++) t += " " + String((int)H.roff[k]);
    hubLog("roff: стенд %d, поправки рун 0..9:%s", selected, t.c_str());
  }
  else if (c.startsWith("shift ")) {             // все руны сдвинуть на D° вперёд (стрелка вставала в начало руны)
    if (H.edge < 0) { hubLog("shift: границы не мерили — сначала edge"); return; }
    float d = c.substring(6).toFloat();
    H.edge = wrap360(H.edge + d);
    for (int i = 0; i < SECTORS; i++) if (H.bnd[i] >= 0) H.bnd[i] = wrap360(H.bnd[i] + d);
    handSave();
    hubLog("shift: руны сдвинуты на %+.0f°, граница секторов теперь %.1f°", d, H.edge);
  }
  else if (c == "cards?") listCards();
  else if (c.startsWith("cst ")) {               // cst UID N — карте UID указать стенд N (руна остаётся)
    char uid[24]; int n = -1;
    if (sscanf(c.c_str() + 4, "%23s %d", uid, &n) == 2 && n >= 0 && n < 5 && cardRune(uid) >= 0) learnCard(uid, cardRune(uid), n);
    else hubLog("cst: формат cst UID стенд, карта должна быть обучена");
  }
  else if (c == "learn" || c.startsWith("learn ")) {
    int r = c == "learn" ? handRune() : c.substring(6).toInt();
    if (card[selected] == "") Log.printf("стенд %d: на считывателе нет карты\n", selected);
    else if (r < 0 || r >= SECTORS) Log.println("руна под стрелкой неизвестна — сначала «Домой» или learn K");
    else { learnCard(card[selected], r, selected); mqtt.publish(TOPIC "card", (String(selected) + " " + card[selected] + " " + String(r)).c_str());
           if (checkMode) pendingRune = r; }
  }
  else if (c == "check" || c.startsWith("check ")) { checkMode = c == "check" ? !checkMode : c.substring(6).toInt(); Log.printf("проверка %s\n", checkMode ? "вкл" : "выкл"); }
  else if (c.startsWith("s ")) {
    int ch = -1, us = 0;
    if (sscanf(c.c_str() + 2, "%d %d", &ch, &us) == 2 && ch >= 0 && ch < CHANNELS && us >= 500 && us <= 2500) {
      setServo(ch, us);
      Log.printf("серва %d: %d мкс\n", ch, us);
    } else Log.println("формат: s N мкс (N 0..7, мкс 500..2500)");
  }
  else if (c == "r") findReaders();
  else if (c.startsWith("watch")) { watchCh = c.length() > 6 ? c.substring(6).toInt() : -1; watchState = -1; hubLog("watch: %s", watchCh >= 0 ? ("стенд " + String(watchCh)).c_str() : "выкл"); }
  else Log.println("команды: st N, next, fwd, back, stop, home, edge, cal, tab, rune K, check 0|1, cards?, s N мкс, r");
  infoDirty = true;
}

// ---------- сеть ----------
void hubLog(const char *fmt, ...) {
  char b[128];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  Serial.println(b);
  mqtt.publish(TOPIC "log", b);
}

void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASS);               // не ждём: стенды работают и без сети
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword("chrono");
  ArduinoOTA.onStart([]() {                       // заливка — сервы стоп, шину отпускаем
    stopAll(); mux.disableAllChannels(); Log.println("[OTA] начало");
  });
  ArduinoOTA.begin();
  mqtt.subscribe(TOPIC "cmd", [](const char *topic, const char *payload) { pendingCmd = payload; });
  mqtt.connected_callback = []() { Log.println("[хаб] подключён"); publishButtons(); infoDirty = true; };
  mqtt.begin();
}

void otaConfirmOrRollback() {
  if (!otaPending) return;
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    esp_ota_mark_app_valid_cancel_rollback();
    otaPending = false;
    Log.println("[OTA] сеть и хаб есть — прошивка подтверждена");
  } else if (millis() > ROLLBACK_MS) {
    Log.println("[OTA] нет сети/хаба 5 мин — откат на предыдущую прошивку");
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

// Пока стрелка едет (home, edge, cal, rune) — держим связь с хабом и показываем, что происходит.
// Команды в это время не выполняются (кроме заливки по воздуху — её тоже не принимаем, чтобы не оборвать ход).
void idle() {
  mqtt.loop();
  handTrack();
  static uint32_t last = 0;
  if (infoDirty || millis() - last >= 1000) {
    last = millis(); infoDirty = false;
    mqtt.publish(TOPIC "info", info().c_str());
  }
}

void network() {
  ArduinoOTA.handle();
  mqtt.loop();
  otaConfirmOrRollback();
  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; Log.printf("[хаб] %s\n", c.c_str()); command(c); }
  if (Serial.available()) command(Serial.readStringUntil('\n'));
}

void setup() {
  esp_ota_img_states_t state;
  otaPending = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
               state == ESP_OTA_IMG_PENDING_VERIFY;
  Serial.begin(115200);
  delay(1500);
  Log.println("\n=== тест стендов: считыватели + стрелки + датчики ===");

  Wire.begin(SDA_PIN, SCL_PIN, 100000);   // 100 кГц: PN532 через преобразователи уровней медленный
  Wire.setTimeOut(1000);

  for (int ch = 0; ch < CHANNELS; ch++) servoUs[ch] = STOP_US;
  pcaInit();                              // до мультиплексора: иначе PCA9685 отвечает и за него (общий адрес 0x70)

  busOk = mux.begin();
  if (!busOk) Log.println("мультиплексор 0x70 не отвечает — проверка шины попробует починить");
  mux.disableAllChannels();               // мультиплексор помнит канал после перезагрузки C3
  findReaders();

  for (int ch = 0; ch < CHANNELS; ch++)
    if (SENSOR_PIN[ch] >= 0) { pinMode(SENSOR_PIN[ch], INPUT_PULLUP); lastSensor[ch] = digitalRead(SENSOR_PIN[ch]); }

  handSelect(selected, SENSOR_PIN[selected]);
  gameBegin();                            // игра включена (NVS game/on, по умолчанию да) — стрелки в ноль
  netBegin();
  command("help");
}

void loop() {
  network();
  handTrack();

  gameStep();
  uint32_t t0 = millis();
  if (!(gameOn && gMoving())) {                           // стрелки в пути — стоп должен быть вовремя, карты не опрашиваем
    for (int ch = 0; ch < CHANNELS; ch++) {
      if (!present[ch]) continue;
      pollReader(ch);
      sensorsPoll();
      handTrack();
      gameStep();
    }
    mux.disableAllChannels();
    cycleMs = millis() - t0;
  }
  sensorsPoll();
  if (gameOn) pendingStand = pendingRune = -1;            // в игре карта стрелку не двигает
  if (pendingStand >= 0) { int n = pendingStand; pendingStand = -1; command("st " + String(n)); }
  if (pendingRune >= 0) {                                 // карту положили — стрелка на её руну
    int r = pendingRune; pendingRune = -1;
    Log.printf("проверка: стенд %d → руна %d\n", selected, r);
    command("rune " + String(r));
  }

  static uint32_t lastCheck = 0;
  if (millis() - lastCheck >= 1000) { lastCheck = millis(); busCheck(); if (busOk) watchReader(); }

  static uint32_t lastInfo = 0, lastAlive = 0;
  if (infoDirty && millis() - lastInfo >= 300) {          // на хаб — при изменениях, не чаще ~3 раз в секунду
    lastInfo = millis(); infoDirty = false;
    mqtt.publish(TOPIC "info", info().c_str());
  }
  if (millis() - lastAlive >= 5000) {
    lastAlive = millis(); infoDirty = true;
    mqtt.publish(TOPIC "state", "ON");
    mqtt.publish(TOPIC "rssi", String(WiFi.RSSI()).c_str());
    Serial.printf("круг %lu мс | %s\n", (unsigned long)cycleMs, info().c_str());
  }
}

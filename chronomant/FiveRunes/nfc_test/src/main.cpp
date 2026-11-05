// Тест: один PN532 на канале мультиплексора TCA9548A — показывает UID приложенной карты.
// Библиотеки: Adafruit PN532 (считыватель), TCA9548 Rob Tillaart (мультиплексор).
#include <Arduino.h>
#include <Wire.h>
#include <TCA9548.h>
#include <Adafruit_PN532.h>

const int SDA_PIN = 4;
const int SCL_PIN = 5;
const int CHANNEL = 2;        // SD2/SC2 на мультиплексоре (каналы считаются с 0)

TCA9548 mux(0x70);
Adafruit_PN532 nfc(255, 255, &Wire);   // ножки IRQ и RESET не подключены

// Чувствительность — таблица аналоговых настроек PN532 для ISO14443A 106 кбит/с
// (RFConfiguration, пункт 0x0A). Прямая запись регистров не годится: при каждом поиске карты
// PN532 перезаписывает их из этой таблицы.
//   tx 0..15 — мощность поля: обе половины выходного каскада (CWGsP и CWGsN), 15 — заводская
//   rx 0..7  — усиление приёмника RxGain, 5 = 38 дБ заводское, 0 = 18 дБ
//   th 0..15 — порог приёмника MinLevel, 8 заводской: выше — нужен сильный ответ карты
int tx = 3, rx = 0, th = 8;

void applyRF() {
  uint8_t cmd[] = {
    0x32, 0x0A,                                  // RFConfiguration, пункт 0x0A
    (uint8_t)(0x09 | (rx << 4)),                 // CIU_RFCfg: RxGain в битах 6..4
    (uint8_t)((tx << 4) | 0x04),                 // CIU_GsNOn: CWGsN | ModGsN
    (uint8_t)(tx * 4 + (tx ? 3 : 0)),            // CIU_CWGsP 0..0x3F
    0x11, 0x4D,                                  // CIU_ModGsP, CIU_DemodWhenRfOn — заводские
    (uint8_t)((th << 4) | 0x05),                 // CIU_RxThreshold: MinLevel | CollLevel
    0x61, 0x6F, 0x26, 0x62, 0x87                 // остальное — заводские значения
  };
  bool ok = nfc.sendCommandCheckAck(cmd, sizeof(cmd));
  // библиотека не читает ответ на такие команды — дочитываем сами, иначе следующий поиск карты сбивается
  uint8_t resp[12] = {0};
  int n = Wire.requestFrom(0x24, (int)sizeof(resp));
  for (int i = 0; i < n; i++) resp[i] = Wire.read();
  Serial.printf("чувствительность: tx %d/15, rx %d/7, th %d/15 — %s, ответ:", tx, rx, th, ok ? "ок" : "PN532 не принял");
  for (int i = 0; i < n; i++) Serial.printf(" %02X", resp[i]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n=== тест PN532 через TCA9548A ===");

  Wire.begin(SDA_PIN, SCL_PIN, 100000);  // 100 кГц: PN532 медленный
  Wire.setTimeOut(1000);

  if (!mux.begin()) {
    Serial.println("мультиплексор 0x70 не отвечает");
    while (true) delay(1000);
  }
  mux.selectChannel(CHANNEL);
  Serial.printf("мультиплексор ок, выбран канал %d\n", CHANNEL);

  nfc.begin();
  uint32_t version = nfc.getFirmwareVersion();
  if (!version) {
    Serial.println("PN532 не отвечает");
    while (true) delay(1000);
  }
  Serial.printf("PN532 найден, прошивка %d.%d\n", (version >> 16) & 0xFF, (version >> 8) & 0xFF);
  nfc.SAMConfig();
  applyRF();
  Serial.println("команды: tx N (мощность 0..15), rx N (усиление 0..7), th N (порог 0..15)");
  Serial.println("приложи карту...");
}

// Каждая попытка чтения — строка: время, сколько длилась, результат. Без пауз и фильтров.
void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n');
    c.trim();
    if (c.startsWith("tx ")) { tx = constrain(c.substring(3).toInt(), 0, 15); applyRF(); }
    if (c.startsWith("th ")) { th = constrain(c.substring(3).toInt(), 0, 15); applyRF(); }
    if (c.startsWith("rx ")) { rx = constrain(c.substring(3).toInt(), 0, 7);  applyRF(); }
  }
  uint8_t uid[7];
  uint8_t length = 0;
  uint32_t t0 = millis();
  bool ok = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &length, 500);
  uint32_t dt = millis() - t0;
  Serial.printf("%7lu мс  %4lu мс  ", (unsigned long)t0, (unsigned long)dt);
  if (ok) {
    for (int i = 0; i < length; i++) Serial.printf("%02X", uid[i]);
    Serial.println();
  } else {
    Serial.println("нет карты");
  }
}

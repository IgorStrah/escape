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
  Serial.println("приложи карту...");
}

void loop() {
  uint8_t uid[7];
  uint8_t length;
  if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &length, 500)) {
    Serial.print("карта: ");
    for (int i = 0; i < length; i++) Serial.printf("%02X ", uid[i]);
    Serial.println();
    delay(1000);
  }
}

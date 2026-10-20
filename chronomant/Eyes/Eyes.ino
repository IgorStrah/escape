// ГЛАЗА ХРОНОМАНТА — два круглых GC9A01 240x240 на ESP32-C3.
// Шаг 1: замер. Без сети — смотрим, какой размер глаза влез в память и сколько кадров в секунду.
// Графика — библиотека Adafruit Monster Eyes (MIT) с нашей правкой под C3 (monster_eyes_no_usb.patch),
// сборка и заливка — ./build.sh. OTA нет: это декорация, игра от неё не зависит.
//
// Подключение (оба экрана на одной шине SPI, разные CS):
//   экран      C3
//   VCC   ->   3V3
//   GND   ->   GND
//   SCL   ->   GPIO4   (SCK, общий)
//   SDA   ->   GPIO6   (MOSI, общий)
//   DC    ->   GPIO5   (общий)
//   RES   ->   GPIO3   (общий)
//   CS    ->   GPIO7   левый глаз / GPIO10 правый глаз
//   BLK   ->   3V3 или не подключать (подсветка всегда горит)
// GPIO2/8/9 — ножки загрузки C3, их не трогаем.
#include <Adafruit_Monster_Eyes.h>

#define TFT_SCK   4
#define TFT_MOSI  6
#define TFT_DC    5
#define TFT_RST   3
#define TFT_CS_L  7
#define TFT_CS_R  10
#define TFT_W     240
#define TFT_H     240
#define SPI_HZ    40000000      // 80 МГц — быстрее, но не все экраны держат

Eyes_ESPLCD display(EYES_ESPLCD_GC9A01A, TFT_W, TFT_H, TFT_SCK, TFT_MOSI,
                    TFT_CS_L, TFT_DC, TFT_RST, TFT_CS_R);
Adafruit_Monster_Eyes eyes(&display);

void setup() {
  Serial.begin(115200);
  delay(1500);                   // USB CDC: дать монитору подключиться
  Serial.println("\n=== Глаза Хрономанта: замер ===");
  eyes.setVerbose(Serial);       // размер глаза, таблицы, свободная память
  eyes.setSelfTest(true);        // при старте левый экран красный, правый синий — проверка проводов
  // без config.eye на флеше библиотека берёт радиус глаза 5 — глаз почти не двигается
  eyes.setEyeRadius(125);
  eyes.setIrisRadius(60);
  eyes.setProfile(true);         // время кадра и передачи — в строку EYES
  display.setSPISpeed(SPI_HZ);
  display.setOrientation(true /* invert */);
  if (!eyes.begin()) {
    Serial.print("Monster Eyes: ошибка: ");
    Serial.println(eyes.errorString());
    while (1) delay(1000);
  }
}

void loop() {
  eyes.animate();
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("EYES %.1f fps | кадр %.1f мс, передача %.1f мс | свободно %u байт\n",
                  eyes.frameRate(), eyes.renderMillis(), eyes.transferMillis(),
                  (unsigned)ESP.getFreeHeap());
  }
}

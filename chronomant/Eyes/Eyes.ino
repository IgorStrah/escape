// ГЛАЗА ХРОНОМАНТА — два круглых GC9A01 240x240 на ESP32-C3.
// Шаг 2: демо — чёрный экран / обычный глаз / спираль по кругу раз в 20 с. Без сети.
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
#define SWITCH_MS 20000         // смена режима

Eyes_ESPLCD display(EYES_ESPLCD_GC9A01A, TFT_W, TFT_H, TFT_SCK, TFT_MOSI,
                    TFT_CS_L, TFT_DC, TFT_RST, TFT_CS_R);
Adafruit_Monster_Eyes eyes(&display);

// Режимы демо (по кругу раз в SWITCH_MS):
//   SLEEP  — веки закрыты = чёрный экран
//   EYE    — обычный глаз (hazel): сам смотрит по сторонам и моргает
//   SPIRAL — спираль (doom-spiral): взгляд в центре и замер, не моргает, радужка крутится
// Наборы — папки на FAT-разделе (make_fat.sh), в каждой свой config.eye. demon тоже залит, но не в круге:
// у него щелевой зрачок, смена геометрии пересчитывает таблицы ~21 с.
enum Mode { SLEEP, EYE, SPIRAL, NMODES };
static const char *MODE_NAME[] = { "sleep", "eye", "spiral" };
static Mode mode = EYE;
static const char *loaded = "hazel";

// Плавно прикрыть/открыть веки: from→to за ms, с отрисовкой
static void lids(float from, float to, uint32_t ms) {
  uint32_t t0 = millis();
  for (;;) {
    float k = (millis() - t0) / (float)ms;
    if (k > 1) k = 1;
    eyes.setBlink(from + (to - from) * k);
    eyes.animate();
    if (k >= 1) break;
  }
}

// Набор глаз, если нужен другой — веки при этом уже закрыты
static void useSet(const char *set) {
  if (!strcmp(set, loaded)) return;
  char path[40];
  snprintf(path, sizeof(path), "%s/config.eye", set);
  uint32_t t0 = millis();
  bool ok = eyes.loadEye(path);
  Serial.printf("набор %s: %s за %lu мс, свободно %u байт\n", set, ok ? "ок" : eyes.errorString(),
                (unsigned long)(millis() - t0), (unsigned)ESP.getFreeHeap());
  if (ok) loaded = set;
}

static void setMode(Mode m) {
  if (mode != SLEEP) lids(0, 1, 300);    // закрыть глаза (если открыты)
  mode = m;
  Serial.printf("режим %s\n", MODE_NAME[m]);
  if (m == SLEEP) { eyes.setBlink(1); return; }   // так и держим закрытыми
  useSet(m == SPIRAL ? "doom-spiral" : "hazel");
  if (m == SPIRAL) {
    eyes.setAutoGaze(false);             // уставился в центр
    eyes.setGaze(0, 0);
    eyes.setAutoBlink(false);
  } else {
    eyes.setAutoGaze(true);
    eyes.setAutoBlink(true);
  }
  lids(1, 0, 300);
  eyes.releaseBlink();
}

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
  eyes.keepStorageMounted(true); // для смены наборов на ходу
  eyes.setConfigFile("hazel/config.eye");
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
  static uint32_t lastSwitch = millis();
  if (millis() - lastSwitch >= SWITCH_MS) {
    setMode((Mode)((mode + 1) % NMODES));
    lastSwitch = millis();
  }
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("EYES %.1f fps | кадр %.1f мс, передача %.1f мс | свободно %u байт\n",
                  eyes.frameRate(), eyes.renderMillis(), eyes.transferMillis(),
                  (unsigned)ESP.getFreeHeap());
  }
}

// ГЛАЗА ХРОНОМАНТА — два круглых GC9A01 240x240 на ESP32-C3. Декорация при «Замирании рун».
// Графика — библиотека Adafruit Monster Eyes (MIT) с нашей правкой под C3 (monster_eyes_c3.patch),
// сборка и заливка — ./build.sh, графика — ./make_fat.sh. OTA нет: игра от глаз не зависит.
//
// Что показывают (по состоянию, которое шлют Руны):
//   N ничего              — SLEEP:  веки закрыты = чёрный экран
//   M движение            — SEARCH: обычный глаз (hazel) открыт, часто водит взглядом — ищет
//   F лицо найдено        — STARE:  обычный глаз перестал искать, взгляд в центре — уставился
//   L захват держится 5 с — SPIRAL: спираль (doom-spiral), взгляд в центре, не моргает, крутится
//   D финиш               — DEMON:  глаз демона (огонь), рыщет взглядом. Навсегда, до команды R
// Пороги (5 с и т.п.) считают Руны; глаза только показывают присланный этап.
// Смена набора — за закрытыми веками (~2,3 с на загрузку).
//
// Связь с Рунами — провод, UART0 C3, 115200 8N1:
//   Руны → глаза: "S N|M|F|L|D\n" ~10 раз в секунду; "R\n" — сброс финиша. Нет строк 3 с — считаем N.
//   глаза → Руны: "E <режим> <к/с> <свободно байт>\n" раз в секунду — «живы».
//   Те же команды принимаются по USB (Serial) — для проверки без Рун.
//
// Подключение экранов (оба на одной шине SPI, разные CS):
//   экран      C3
//   VCC   ->   3V3
//   GND   ->   GND
//   SCL   ->   GPIO4   (SCK, общий)
//   SDA   ->   GPIO6   (MOSI, общий)
//   DC    ->   GPIO5   (общий)
//   RES   ->   GPIO3   (общий)
//   CS    ->   GPIO7   левый глаз / GPIO10 правый глаз
//   BLK   ->   3V3 или не подключать (подсветка всегда горит)
// Провод к Рунам (S3):
//   C3 GPIO20 (RX) <- S3 GPIO21 (TX)      C3 EN    <- S3 GPIO1 (сброс глаз, открытый сток)
//   C3 GPIO21 (TX) -> S3 GPIO14 (RX)      C3 GPIO9 <- S3 GPIO42 (вход в загрузчик, открытый сток;
//                                         не GPIO2 — на Freenove там светодиод, тянул бы BOOT к земле)
//   GND — общий
// GPIO2/8/9 — ножки загрузки C3, под экраны их не берём.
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
#define LINK_RX   20            // UART0 C3 — через эти же ножки C3 и прошивается
#define LINK_TX   21
#define LINK_LOST_MS 3000       // от Рун нет строк — считаем «ничего»

Eyes_ESPLCD display(EYES_ESPLCD_GC9A01A, TFT_W, TFT_H, TFT_SCK, TFT_MOSI,
                    TFT_CS_L, TFT_DC, TFT_RST, TFT_CS_R);
Adafruit_Monster_Eyes eyes(&display);

enum Mode { SLEEP, SEARCH, STARE, SPIRAL, DEMON };
static const char *MODE_NAME[] = { "sleep", "search", "stare", "spiral", "demon" };
static Mode mode = SLEEP;
static const char *loaded = "hazel";    // какой набор сейчас в памяти
static char state = 'N';                // последнее состояние от Рун
static bool finished = false;           // был финиш — демон навсегда
static uint32_t lastLine = 0;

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
  if (m == mode) return;
  const char *set = m == SPIRAL ? "doom-spiral" : m == DEMON ? "demon" : "hazel";
  // веки закрываем, только если глаза открыты и нужен другой набор (поиск ↔ уставился — без моргания)
  bool reload = m == SLEEP || mode == SLEEP || strcmp(set, loaded);
  if (reload && mode != SLEEP) lids(0, 1, 300);
  mode = m;
  Serial.printf("режим %s\n", MODE_NAME[m]);
  if (m == SLEEP) { eyes.setBlink(1); return; }   // так и держим закрытыми
  useSet(set);
  if (m == STARE || m == SPIRAL) {
    eyes.setAutoGaze(false);             // уставился в центр
    eyes.setGaze(0, 0);
    eyes.setAutoBlink(false);
  } else {
    eyes.setAutoGaze(true);              // ищет / рыщет: взгляд перескакивает часто
    eyes.setGazeMax(m == DEMON ? 600000 : 1000000);
    eyes.setAutoBlink(true);
  }
  if (reload) {
    lids(1, 0, 300);
    eyes.releaseBlink();
  }
}

// Строка от Рун (или с USB): "S N|M|F|D", "R"
static void command(const char *s) {
  lastLine = millis();
  if (s[0] == 'S' && s[1] == ' ' && s[2] && strchr("NMFLD", s[2])) {
    state = s[2];
    if (state == 'D') finished = true;
  } else if (s[0] == 'R') {
    if (finished) Serial.println("финиш сброшен");
    finished = false;
    state = 'N';
  }
}

static void readLine(Stream &in, char *buf, size_t &n) {
  while (in.available()) {
    char c = in.read();
    if (c == '\n' || c == '\r') {
      if (n) { buf[n] = 0; command(buf); n = 0; }
    } else if (n < 15) {
      buf[n++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial0.begin(115200, SERIAL_8N1, LINK_RX, LINK_TX);
  delay(1500);                   // USB CDC: дать монитору подключиться
  Serial.println("\n=== Глаза Хрономанта ===");
  eyes.setVerbose(Serial);       // размер глаза, таблицы, свободная память
  eyes.setSelfTest(true);        // при старте левый экран красный, правый синий — проверка проводов
  eyes.keepStorageMounted(true); // для смены наборов на ходу
  eyes.setConfigFile("hazel/config.eye");
  display.setSPISpeed(SPI_HZ);
  display.setOrientation(true /* invert */);
  if (!eyes.begin()) {
    Serial.print("Monster Eyes: ошибка: ");
    Serial.println(eyes.errorString());
    while (1) delay(1000);
  }
  eyes.setBlink(1);              // старт — спим
}

void loop() {
  eyes.animate();

  static char ub[16], lb[16];
  static size_t un = 0, ln = 0;
  readLine(Serial, ub, un);
  readLine(Serial0, lb, ln);
  if (millis() - lastLine > LINK_LOST_MS) state = 'N';

  setMode(finished ? DEMON : state == 'L' ? SPIRAL : state == 'F' ? STARE : state == 'M' ? SEARCH : SLEEP);

  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    char e[48];
    snprintf(e, sizeof(e), "E %s %.1f %u\n", MODE_NAME[mode], eyes.frameRate(), (unsigned)ESP.getFreeHeap());
    Serial0.print(e);
    Serial.print(e);
  }
}

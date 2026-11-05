// ДВА ГЛАЗА ХРОНОМАНТА (chronomant/TwoEyes) — два круглых GC9A01 240x240 на ESP32-C3. Декорация; этап шлёт OneEye (камера, S3).
// Графика — библиотека Adafruit Monster Eyes (MIT) с нашей правкой под C3 (monster_eyes_c3.patch),
// сборка и заливка — ./build.sh, графика — ./make_fat.sh. OTA нет: игра от глаз не зависит.
//
// Что показывают (по состоянию, которое шлют Руны):
//   N ничего              — SLEEP:  веки закрыты = чёрный экран
//   M движение            — SEARCH: обычный глаз (hazel) открыт, часто водит взглядом — ищет
//   F лицо найдено        — STARE:  обычный глаз перестал искать, взгляд в центре — уставился;
//                                   зрачок из точки растёт во весь глаз по ходу захвата ("S F <0..100>")
//   L захват держится 5 с — SPIRAL: спираль (doom-spiral), взгляд в центре, не моргает, крутится
//   D финиш               — DEMON:  глаз демона (огонь, щелевой зрачок), рыщет взглядом.
//                                   «Навсегда» держат Руны (шлют D, пока финиш не сбросят) — тут не запоминаем.
// Пороги (5 с и т.п.) считают Руны; глаза только показывают присланный этап.
// Смена набора — за закрытыми веками (~2,3 с на загрузку).
//
// Связь с Рунами — провод, UART0 C3, 115200 8N1:
//   Руны → глаза: "S N|M|F|L|D [прогресс захвата 0..100]\n" ~10 раз в секунду; "R\n" — сброс финиша. Нет строк 3 с — считаем N.
//   "G x y\n" (-100..100) — где лицо, пока камера его видит: глаза следят (поиск, уставился, спираль).
//                 "B\n" — перезагрузиться в загрузчик ROM (он слушает только GPIO20/21 — по нашему проводу прошить уже нельзя).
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
//   RES   ->   GPIO10  (общий)
//   CS    ->   GPIO7 / GPIO8 (какой из них левый — см. FLIP ниже)
//   BLK   ->   3V3 или не подключать (подсветка всегда горит)
// Провод к Рунам (S3), три жилы:
//   C3 GPIO1 (RX) <- S3 GPIO21 (TX)
//   C3 GPIO0 (TX) -> S3 GPIO14 (RX)
// GPIO20/21 не трогаем: рядом антенна, оставляем шанс включить Wi-Fi (перепутаны RX/TX — на камере ESWAP 1).
//   GND — общий
// EN на этой плате не выведен: зависание лечит сторожевой таймер (loop не вернулся 5 с — перезагрузка),
// загрузчик — командой B (программно, без ножки GPIO9; ROM слушает GPIO20/21).
// GPIO2/9 — ножки загрузки C3, не трогаем. GPIO8 (CS) тоже ножка загрузки, но мешает только при GPIO9 = 0;
// на SuperMini на нём синий светодиод — будет помигивать в такт кадрам.
#include <Adafruit_Monster_Eyes.h>
#include "soc/rtc_cntl_reg.h"

#define TFT_SCK   4
#define TFT_MOSI  6
#define TFT_DC    5
#define TFT_RST   10
// FLIP 1 — если сборку глаз поставят вверх ногами: картинка на 180°, левый/правый экраны меняются местами
#define FLIP      1
#if FLIP
#define TFT_CS_L  8
#define TFT_CS_R  7
#else
#define TFT_CS_L  7
#define TFT_CS_R  8
#endif
#define TFT_W     240
#define TFT_H     240
#define SPI_HZ    40000000      // 80 МГц — быстрее, но не все экраны держат
#define LINK_RX   1             // UART0 переназначен на GPIO1/0 (20/21 — у антенны)
#define LINK_TX   0
#define LINK_LOST_MS 3000       // от Рун нет строк — считаем «ничего»
#define LOOK_LOST_MS 700        // "G" не приходит — лицо пропало, глаза снова сами по себе

Eyes_ESPLCD display(EYES_ESPLCD_GC9A01A, TFT_W, TFT_H, TFT_SCK, TFT_MOSI,
                    TFT_CS_L, TFT_DC, TFT_RST, TFT_CS_R);
Adafruit_Monster_Eyes eyes(&display);

enum Mode { SLEEP, SEARCH, STARE, SPIRAL, DEMON };
static const char *MODE_NAME[] = { "sleep", "search", "stare", "spiral", "demon" };
static Mode mode = SLEEP;
static const char *loaded = "hazel";    // какой набор сейчас в памяти
static char state = 'N';                // последнее состояние от Рун
static int  progress = 0;               // прогресс захвата 0..100 — зрачок растёт
static float pupilNow = 1;              // зрачок в STARE (плавно догоняет цель)
static uint32_t lastLine = 0;
static float lookX = 0, lookY = 0;      // где лицо по камере, -1..1
static float gazeX = 0, gazeY = 0;      // куда смотрим сейчас (плавно догоняет)
static uint32_t lastLook = 0;           // когда пришла последняя "G"
static bool following = false;

// Плавно прикрыть/открыть веки: from→to за ms, с отрисовкой
static void lids(float from, float to, uint32_t ms) {
  uint32_t t0 = millis();
  for (;;) {
    feedLoopWDT();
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
  feedLoopWDT();
  bool ok = eyes.loadEye(path);         // ~2,3 с — меньше сторожевых 5 с
  feedLoopWDT();
  Serial.printf("набор %s: %s за %lu мс, свободно %u байт\n", set, ok ? "ок" : eyes.errorString(),
                (unsigned long)(millis() - t0), (unsigned)ESP.getFreeHeap());
  if (ok) loaded = set;
}

static void setMode(Mode m) {
  if (m == mode) return;
  const char *set = m == SPIRAL ? "doom-spiral" : m == DEMON ? "demon" : "hazel";
  // веки — только засыпая/просыпаясь; смена набора (глаз ↔ спираль ↔ демон) без век: пока грузится
  // новый (~2–3 с), на экранах застывает последний кадр
  bool reload = m == SLEEP || mode == SLEEP;
  if (reload && mode != SLEEP) lids(0, 1, 300);
  mode = m;
  Serial.printf("режим %s\n", MODE_NAME[m]);
  if (m == SLEEP) { eyes.setBlink(1); return; }   // так и держим закрытыми
  useSet(set);
  if (m == STARE) {                      // зрачок — индикатор захвата: от точки до «во весь глаз»
    eyes.setPupilRange(0.10, 0.95);
    pupilNow = 0;
  } else if (m == SEARCH) {              // обычная «живая» реакция зрачка
    eyes.setPupilRange(0.12, 0.35);
    eyes.releasePupil();
  } else {
    eyes.releasePupil();                 // спираль, демон — пределы из их config.eye (loadEye их ставит)
  }
  if (m == STARE || m == SPIRAL) {
    eyes.setAutoGaze(false);             // уставился в центр
    eyes.setGaze(0, 0);
    eyes.setAutoBlink(false);
  } else {
    eyes.releaseGaze();                  // после STARE взгляд «держали» в центре — отпустить, иначе не двигается
    eyes.setAutoGaze(true);              // ищет / рыщет: взгляд перескакивает часто
    eyes.setGazeMax(m == DEMON ? 600000 : 1000000);
    eyes.setAutoBlink(true);
  }
  if (reload) {
    lids(1, 0, 100);                     // открываем быстро — медленно выглядит неживым; закрываем 300 мс
    eyes.releaseBlink();
  }
}

// Строка от Рун (или с USB): "S N|M|F|L|D", "G x y", "R"
static void command(const char *s) {
  lastLine = millis();
  if (s[0] == 'S' && s[1] == ' ' && s[2] && strchr("NMFLD", s[2])) {
    state = s[2];
    progress = s[3] == ' ' ? constrain(atoi(s + 4), 0, 100) : 0;
  } else if (s[0] == 'B') {
    Serial.println("в загрузчик ROM");
    Serial.flush();
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
  } else if (s[0] == 'G' && s[1] == ' ') {   // "G x y" — лицо видно, следим
    int x, y;
    if (sscanf(s + 2, "%d %d", &x, &y) == 2) {
      lookX = constrain(x, -100, 100) / 100.0f;
      lookY = constrain(y, -100, 100) / 100.0f;
      if (millis() - lastLook > LOOK_LOST_MS) { gazeX = lookX; gazeY = lookY; }   // только появилось — сразу туда
      lastLook = millis();
    }
  } else if (s[0] == 'R') {              // сброс финиша: следом Руны уже шлют не D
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
  display.setOrientation(true /* invert */, false, FLIP, FLIP);   // отражение X+Y = поворот на 180°
  if (!eyes.begin()) {
    Serial.print("Monster Eyes: ошибка: ");
    Serial.println(eyes.errorString());
    while (1) delay(1000);
  }
  eyes.setBlink(1);              // старт — спим
  enableLoopWDT();               // loop не вернулся 5 с — перезагрузка
}

void loop() {
  eyes.animate();

  static char ub[16], lb[16];
  static size_t un = 0, ln = 0;
  readLine(Serial, ub, un);
  readLine(Serial0, lb, ln);
  if (millis() - lastLine > LINK_LOST_MS) state = 'N';

  setMode(state == 'D' ? DEMON : state == 'L' ? SPIRAL : state == 'F' ? STARE : state == 'M' ? SEARCH : SLEEP);
  // камера шлёт цель (лицо или движение) — следим (кроме сна и демона)
  bool follow = (mode == SEARCH || mode == STARE || mode == SPIRAL) && millis() - lastLook < LOOK_LOST_MS;
  if (follow) {
    gazeX += (lookX - gazeX) * 0.3f;
    gazeY += (lookY - gazeY) * 0.3f;
    eyes.setAutoGaze(false);
    eyes.setGaze(gazeX, gazeY);
    following = true;
  } else if (following) {                // цель пропала: поиск — смотрит куда попало, пока камера не усыпит; уставился/спираль — в центр
    following = false;
    if (mode == STARE || mode == SPIRAL) eyes.setGaze(0, 0);
    else { eyes.releaseGaze(); eyes.setAutoGaze(true); }
  }
  if (mode == STARE) {
    pupilNow += (progress / 100.0f - pupilNow) * 0.15f;   // плавно, строки приходят 10 раз в секунду
    eyes.setPupil(pupilNow);
  }

  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    char e[48];
    snprintf(e, sizeof(e), "E %s %.1f %u\n", MODE_NAME[mode], eyes.frameRate(), (unsigned)ESP.getFreeHeap());
    Serial0.print(e);
    Serial.print(e);
  }
}

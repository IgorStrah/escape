# escape — коды для квестов (эскейп-румы)

Монорепо прошивок и сервисов для квестов. Каждая подпапка — отдельный квест или общий компонент.

## Структура
- `questhub/` — хаб квестов на ESP-IDF (MQTT-брокер `broker.c`, устройства `devices.c`, веб-интерфейс `web.c` + `index.html`, настройки `settings.c`).
- `chronomant/` — квест «Хрономант»: устройства CandleAndMask, ESP32_book, FastLightAndColor, LightAndCrystals, PeltierPlates, Scales, TestHub.
- `silentHill/` — квест «Silent Hill»: DoorLock1, ExitTag, MazePlatform, MazePult, QuestPower, Room1-3 Light, Room2Rfid, SoundPlayer0/1.
  Сеть Wi-Fi (Cisco Aironet, SSID `weasgley`) описана в `silentHill/NETWORK.md` — это актуальный источник по сети.
- `magickwand/` — волшебная палочка (ESP32-C3 + BMI160, ИК, вибро, своя веб-морда, без хаба), см. `magickwand/README.md`.
- `bike/` — «велосипед»: ESP32-C3 + ИК-датчик на колесе, лента WS2812 (GPIO3) набирается белым за 15 с, пока автономно, настройка по USB-консоли.
- `doorbox/` — «дверь и коробка»: ESP32-C3 + 2x RC522 + кнопки + 2 защёлки + 2 WS2812; карта → 30 с на кнопки → защёлка 15 с, коробка после двери; автономно, USB-консоль.
- `streetlight/` — уличный «огненный фонарь» (ESP32-C3 + WS2812, эффект «Огонь» из GyverLamp), на хабе `power/streetlight`, вкладка Power.
- `ouija/`, `magic/`, `thinks/` — пока заготовки.

## Правила
- Прошивки ESP32, обновляемые по OTA, — с автооткатом (см. глобальный `~/.claude/CLAUDE.md`).
- После изменения состояния стенда — синхронизировать код в репо и коммитить.

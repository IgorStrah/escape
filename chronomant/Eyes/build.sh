#!/bin/bash
# Сборка (и заливка) глаз под ESP32-C3.
#   ./build.sh            — собрать
#   ./build.sh /dev/ttyACM0 — собрать и залить по USB
# Библиотеки качаются в .deps/ на зафиксированных коммитах (проверено на ядре esp32 3.3.7),
# к Adafruit Monster Eyes применяется monster_eyes_c3.patch (у C3 нет USB-диска; белку 30% памяти вместо 4 КБ).
# Остальные (Adafruit_SPIFlash 5.1.1, ArduinoJson 7.4.3, Adafruit_BusIO 1.17.4,
# Adafruit_GFX_Library 1.12.5) берутся из ~/Arduino/libraries.
set -e
cd "$(dirname "$0")"
CLI=${ARDUINO_CLI:-/var/lib/flatpak/app/cc.arduino.IDE2/x86_64/stable/active/files/arduino-ide/resources/app/lib/backend/resources/arduino-cli}
FQBN="esp32:esp32:esp32c3:FlashMode=dio,CDCOnBoot=cdc,PartitionScheme=noota_ffat,CPUFreq=160"
DEPS=.deps

dep() {   # каталог  репозиторий  коммит
    [ -d "$DEPS/$1/.git" ] || git clone -q "https://github.com/$2.git" "$DEPS/$1"
    git -C "$DEPS/$1" fetch -q --depth 1 origin "$3" 2>/dev/null || true
    git -C "$DEPS/$1" checkout -q -f "$3"
}
mkdir -p $DEPS
dep Adafruit_Monster_Eyes    adafruit/Adafruit_Monster_Eyes       b9294941badd2f7a59bdf976668d9586c46bd872
dep Adafruit_TinyUSB_Arduino adafruit/Adafruit_TinyUSB_Arduino    1b7317255f7127b816fad7913ffaeb7fd416ace3
dep SdFat                    adafruit/SdFat                       20f3ffa005c1db4e8184735329afbf7e5c90a66a
dep Adafruit_GC9A01A         adafruit/Adafruit_GC9A01A            6d9f194230a7b77209828c622d4482161a557921
dep Adafruit-ST7735-Library  adafruit/Adafruit-ST7735-Library     1cebcfc7567fe968772327db508ec2eca35f10c8
dep Adafruit_ILI9341         adafruit/Adafruit_ILI9341            bdd8a0f00b1c66e50c7efdfb5f1835e8df9f50cb
dep Arduino_GFX              moononournation/Arduino_GFX          c2e39350ff09c3720702bd3f050cb581fa45a8e9
dep Adafruit_TSL2585         adafruit/Adafruit_TSL2585            e46b6beb3fbc7d64d6d2e453762cb3f8b2d11483
git -C $DEPS/Adafruit_Monster_Eyes apply "$PWD/monster_eyes_c3.patch"

LIBS=""
for d in $DEPS/*/; do LIBS="$LIBS --library $PWD/$d"; done
"$CLI" compile --fqbn "$FQBN" $LIBS --build-path "$PWD/.build" "$PWD"
[ -n "$1" ] && "$CLI" upload --fqbn "$FQBN" -p "$1" --input-dir "$PWD/.build" "$PWD"
exit 0

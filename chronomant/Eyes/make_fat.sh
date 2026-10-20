#!/bin/bash
# Образ FAT-раздела с графикой глаз (наборы из Adafruit M4_Eyes, MIT) и заливка его на C3.
#   ./make_fat.sh                — скачать наборы, собрать .build/fat.img
#   ./make_fat.sh /dev/ttyACM0   — собрать и залить раздел (прошивку не трогает)
#   EYE=demon ./make_fat.sh ...  — какой набор показывать (корневой config.eye)
# Раздел ffat из схемы noota_ffat: 0x210000, 0x1E0000 байт. Библиотека читает его напрямую
# (без прослойки износа ESP-IDF), поэтому образ — обычный FAT с секторами 512 байт.
set -e
cd "$(dirname "$0")"
SETS="hazel doom-spiral hypno_red demon snake_green"   # всё не влезает: 15 наборов = 4,3 МБ
EYE=${EYE:-hazel}
OFFSET=0x210000
SIZE_KB=1920
URL=https://api.github.com/repos/adafruit/Adafruit_Learning_System_Guides/contents/M4_Eyes/eyes

mkdir -p .deps/eyes .build
for d in $SETS; do
    [ -f .deps/eyes/$d/config.eye ] && continue
    mkdir -p .deps/eyes/$d
    curl -s "$URL/$d" | python3 -c "import json,sys;[print(f['download_url']) for f in json.load(sys.stdin) if f['type']=='file']" |
        while read u; do curl -s -o ".deps/eyes/$d/$(basename "$u")" "$u"; done
done

IMG=.build/fat.img
rm -f $IMG
mkfs.fat -C -S 512 -n EYES $IMG $SIZE_KB >/dev/null
for d in $SETS; do mcopy -i $IMG -s .deps/eyes/$d ::/; done
mcopy -i $IMG .deps/eyes/$EYE/config.eye ::/config.eye
mdir -i $IMG ::/ | tail -3
echo "набор: $EYE"

if [ -n "$1" ]; then
    . ~/esp/v5.5.2/esp-idf/export.sh >/dev/null 2>&1
    esptool.py -p "$1" --chip esp32c3 write_flash $OFFSET $IMG
fi

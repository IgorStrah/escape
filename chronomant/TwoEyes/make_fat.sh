#!/bin/bash
# Образ FAT-раздела с графикой глаз (наборы из Adafruit M4_Eyes, MIT) и заливка его на C3.
#   ./make_fat.sh                — скачать наборы, собрать .build/fat.img
#   ./make_fat.sh /dev/ttyACM0   — собрать и залить раздел (прошивку не трогает)
#   EYE=demon ./make_fat.sh ...  — какой набор показывать (корневой config.eye)
# Раздел ffat из схемы noota_ffat: 0x210000, 0x1E0000 байт. Библиотека читает его напрямую
# (без прослойки износа ESP-IDF), поэтому образ — обычный FAT с секторами 512 байт.
set -e
cd "$(dirname "$0")"
SETS="hazel doom-spiral demon"   # классический, спираль, демон (огонь)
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

# hazel: текстуры заранее уменьшаем сами (prep_tex.py) под бюджет ~88 КБ на обе:
# радужка ~70%, белок 30% (правка в monster_eyes_c3.patch). Спираль без белка — ей весь бюджет.
STAGE=.build/eyes
rm -rf $STAGE && mkdir -p $STAGE
for d in $SETS; do cp -r .deps/eyes/$d $STAGE/; done
python3 prep_tex.py .deps/eyes/hazel/iris.bmp   $STAGE/hazel/iris.bmp   368 80
python3 prep_tex.py .deps/eyes/hazel/sclera.bmp $STAGE/hazel/sclera.bmp 400 30
# демон: радужка 80 (было 110 из 125 — глазу некуда двигаться), щель пропорционально (100 → 73).
# Щелевой зрачок пересчитывает таблицы при смене набора: в патче ускорено с ~21 с.
sed -i 's/"irisRadius"      : 110,/"irisRadius"      : 80,/; s/"slitPupilRadius" : 100,/"slitPupilRadius" : 73,/' $STAGE/demon/config.eye
grep -q '"irisRadius"      : 80' $STAGE/demon/config.eye
# hazel: радужка 60 px, как в M4_Eyes (без этого библиотека берёт 110 из 120 — радужка на весь глаз)
sed -i 's/"eyeRadius"     : 125,/"eyeRadius"     : 125,\n  "irisRadius"    : 60,/' $STAGE/hazel/config.eye
grep -q irisRadius $STAGE/hazel/config.eye

IMG=.build/fat.img
rm -f $IMG
mkfs.fat -C -S 512 -n EYES $IMG $SIZE_KB >/dev/null
for d in $SETS; do mcopy -i $IMG -s $STAGE/$d ::/; done
mcopy -i $IMG $STAGE/$EYE/config.eye ::/config.eye
mdir -i $IMG ::/ | tail -3
echo "набор: $EYE"

if [ -n "$1" ]; then
    . ~/esp/v5.5.2/esp-idf/export.sh >/dev/null 2>&1
    esptool.py -p "$1" --chip esp32c3 write_flash $OFFSET $IMG
fi

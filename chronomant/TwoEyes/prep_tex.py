#!/usr/bin/env python3
"""Подготовка текстуры глаза для C3: уменьшить качественно (Lanczos) до размера, который влезает
в память, и привести цвета к RGB565 с дизерингом — иначе библиотека сама уменьшит «через пиксель»
(рябь в рисунке) и обрежет младшие биты цвета (ступеньки на плавных переходах).

    prep_tex.py src.bmp dst.bmp ШИРИНА ВЫСОТА
"""
import sys
from PIL import Image

src, dst, w, h = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
im = Image.open(src).convert("RGB").resize((w, h), Image.LANCZOS)

# Флойд–Стейнберг до сетки 565: библиотека берёт старшие 5/6/5 бит, значит отдаём уже такие значения
px = [[list(im.getpixel((x, y))) for x in range(w)] for y in range(h)]
bits = (5, 6, 5)
for y in range(h):
    for x in range(w):
        old = px[y][x]
        new = []
        for c in range(3):
            v = min(255, max(0, round(old[c])))
            q = (v >> (8 - bits[c])) << (8 - bits[c])
            new.append(q)
            err = old[c] - q
            for dx, dy, k in ((1, 0, 7), (-1, 1, 3), (0, 1, 5), (1, 1, 1)):
                xx, yy = x + dx, y + dy
                if 0 <= xx < w and yy < h:
                    px[yy][xx][c] += err * k / 16
        px[y][x] = new
out = Image.new("RGB", (w, h))
out.putdata([tuple(p) for row in px for p in row])
out.save(dst, "BMP")                    # 24 бит — библиотека читает только такие
print(f"{src} -> {dst} {w}x{h} ({w * h * 2} байт в памяти)")

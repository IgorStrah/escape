#!/usr/bin/env python3
"""Комикс-подсказка из 4 кадров, каждый кадр - отдельная страница (книжная ориентация 680x920).

  1. маг у стелы, на стеле 3 кристалла     2. маг бросает 3 кристалла в чашу
  3. маг у стелы, на стеле 5 кристаллов    4. маг бросает 5 кристаллов в чашу

Маг зловещий: глубокий капюшон, лицо в тени со светящимися глазами-щелями,
рваный плащ, когти, кривой посох.

Результат - include/comic.h (COMIC_P1..COMIC_P4) и tools/comic_preview.png (4 страницы в ряд).
Запуск: python3 tools/gen_comic.py
"""

import math
import os

from PIL import Image, ImageDraw

import gen_strokes as g

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_H = os.path.join(HERE, "..", "include", "comic.h")
OUT_PNG = os.path.join(HERE, "comic_preview.png")

W, H = 680, 920        # страница в книжной ориентации (экран повёрнут на 90°)
GROUND = 850           # линия земли
S = 2.5                # масштаб фигур (исходные размеры заданы для роста ~250)

# ---------------------------------------------------------------- примитивы


def line(a, b, jitter=1.0):
    return g.hand_line(a, b, jitter=jitter, step=12)


def poly(vs, closed=False):
    return g.hand_poly(vs, closed=closed)


def arc(cx, cy, rx, ry, a0, a1, jitter=0.8, step=8):
    """Дуга эллипса от a0 до a1 градусов (0 - вправо, 90 - вниз), с дрожанием по радиусу."""
    n = max(4, int(abs(a1 - a0) / 360 * 2 * math.pi * max(rx, ry) / step))
    pts, off = [], 0.0
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        off = 0.6 * off + g.rng.uniform(-jitter, jitter)
        pts.append((cx + (rx + off) * math.cos(a), cy + (ry + off) * math.sin(a)))
    return pts


def crystal(cx, cy, h, angle=0.0):
    """Кристалл: вытянутый шестиугольник с ребром посередине."""
    w = h * 0.5
    shape = [(0, -h / 2), (w / 2, -h / 4), (w / 2, h / 4), (0, h / 2), (-w / 2, h / 4), (-w / 2, -h / 4)]
    ca, sa = math.cos(angle), math.sin(angle)
    rot = [(cx + x * ca - y * sa, cy + x * sa + y * ca) for x, y in shape]
    return [poly(rot, closed=True), line(rot[0], rot[3], jitter=0.4)]


def sparkle(cx, cy, r):
    s = [line((cx - r, cy), (cx + r, cy), 0.3), line((cx, cy - r), (cx, cy + r), 0.3)]
    d = r * 0.45
    s += [line((cx - d, cy - d), (cx + d, cy + d), 0.2), line((cx - d, cy + d), (cx + d, cy - d), 0.2)]
    return s


def hatch_ellipse(cx, cy, rx, ry, gap, holes=()):
    """Штриховка эллипса наклонными линиями; holes - эллипсы (cx, cy, rx, ry, угол), которые остаются белыми."""
    out = []
    ang = math.radians(-35)
    ca, sa = math.cos(ang), math.sin(ang)
    R = max(rx, ry) + 2
    k = -R
    while k <= R:
        run = []
        t = -R
        while t <= R:
            x = cx + t * ca - k * sa
            y = cy + t * sa + k * ca
            inside = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2 <= 1
            for hx, hy, hrx, hry, ha in holes:
                c, s_ = math.cos(-ha), math.sin(-ha)
                ux, uy = (x - hx) * c - (y - hy) * s_, (x - hx) * s_ + (y - hy) * c
                if (ux / hrx) ** 2 + (uy / hry) ** 2 <= 1:
                    inside = False
            if inside:
                run.append((x, y))
            elif run:
                if len(run) > 2:
                    out.append([run[0], run[-1]])
                run = []
            t += 1
        if len(run) > 2:
            out.append([run[0], run[-1]])
        k += gap
    return out


# ---------------------------------------------------------------- маг


def mage(ox, oy, pose):
    """Зловещий маг. ox - центр, oy - линия ног; координаты ниже заданы для роста ~250 и умножаются на S."""
    P = lambda x, y: (ox + x * S, oy + y * S)
    Ps = lambda pts: [P(x, y) for x, y in pts]
    s = []

    # Капюшон и лицо в тени
    s.append(poly(Ps([(-30, -150), (-35, -188), (-27, -218), (-10, -236), (10, -236), (26, -222), (35, -196), (32, -150)])))
    fx, fy = P(3, -184)
    s.append(arc(fx, fy, 15 * S, 21 * S, 0, 360, jitter=0.6))
    eyes = [(*P(-4, -190), 4.6 * S, 1.6 * S, math.radians(18)),   # злой прищур: внутренние уголки ниже
            (*P(10, -190), 4.6 * S, 1.6 * S, math.radians(-18))]
    s += hatch_ellipse(fx, fy, 14 * S, 20 * S, gap=4.5, holes=eyes)
    # Высокий воротник с шипами
    s.append(poly(Ps([(-30, -150), (-38, -164), (-26, -156)])))
    s.append(poly(Ps([(32, -150), (40, -164), (28, -156)])))

    # Плащ: расширяется книзу, рваный подол
    s.append(poly(Ps([(-30, -150), (-44, -146), (-50, -130), (-50, -100), (-54, -40), (-60, 0)])))
    s.append(poly(Ps([(32, -150), (45, -146), (50, -130), (49, -100), (52, -40), (58, 0)])))
    s.append(poly(Ps([(-60, 0), (-48, -13), (-40, 3), (-28, -11), (-17, 4), (-5, -14), (7, 2), (19, -10),
                      (30, 5), (42, -13), (58, 0)])))
    s.append(poly(Ps([(-9, -140), (-13, -70), (-17, -8)])))          # складки
    s.append(poly(Ps([(12, -138), (16, -72), (21, -6)])))
    for k in range(9):                                               # тень на правой поле плаща
        y = -128 + k * 13
        edge = 49 + max(0, (y + 100)) * (58 - 49) / 100
        s.append(line(P(edge - 3, y), P(edge - 13, y + 11), 0.4))

    # Левая рука: широкий рукав, когти на посохе
    s.append(poly(Ps([(-48, -136), (-58, -112), (-66, -98), (-54, -90), (-46, -110)])))
    for dy in (-98, -92, -86):
        s.append(poly(Ps([(-60, dy), (-70, dy - 1), (-72, dy + 4)])))
    # Кривой посох с когтями, держащими шар
    s.append(poly(Ps([(-68, 2), (-63, -50), (-70, -104), (-64, -160), (-68, -214)])))
    ox2, oy2 = P(-67, -234)
    s.append(arc(ox2, oy2, 9 * S, 9 * S, 0, 360, jitter=0.5))
    s.append(poly(Ps([(-68, -214), (-81, -226), (-79, -246)])))
    s.append(poly(Ps([(-68, -214), (-53, -226), (-55, -246)])))
    s.append(poly(Ps([(-68, -214), (-67, -222)])))
    s += sparkle(ox2, oy2, 5 * S)

    # Правая рука
    if pose == "point":
        s.append(poly(Ps([(46, -140), (66, -170), (82, -202), (94, -194), (76, -160), (50, -122)])))
        s.append(poly(Ps([(89, -202), (96, -218), (106, -232)])))    # длинный указующий коготь
        s.append(poly(Ps([(92, -198), (100, -204), (99, -195)])))    # поджатые пальцы
        s.append(poly(Ps([(93, -194), (100, -195), (97, -188)])))
    else:
        s.append(poly(Ps([(46, -140), (66, -170), (82, -202), (94, -194), (76, -160), (50, -122)])))
        for a in (-110, -80, -50, -20):                               # растопыренные когти, бросок вверх
            r = math.radians(a)
            mid = (90 + 9 * math.cos(r), -202 + 9 * math.sin(r))
            tip = (90 + 18 * math.cos(r + 0.35), -202 + 18 * math.sin(r + 0.35))
            s.append(poly(Ps([(90, -202), mid, tip])))
    return s


# ---------------------------------------------------------------- предметы


def rune(x, y, k, sz):
    """Одна из простых рун из отрезков."""
    shapes = [
        [[(0, 0), (0, 1)], [(0, 0.3), (0.5, 0)], [(0, 0.6), (0.5, 0.3)]],
        [[(0, 0), (0, 1)], [(0, 0), (0.5, 0.5)], [(0.5, 0.5), (0, 1)]],
        [[(0, 0), (0.5, 1)], [(0.5, 0), (0, 1)]],
        [[(0.25, 0), (0.25, 1)], [(0, 0.2), (0.5, 0.5)], [(0.5, 0.2), (0, 0.5)]],
    ]
    return [line((x + a * sz, y + b * sz), (x + c * sz, y + d * sz), 0.3) for (a, b), (c, d) in shapes[k % 4]]


def stele(cx, top, bottom, n):
    """Каменная стела со скруглённым верхом, рунами и n сверкающими кристаллами."""
    hw = 80
    s = []
    s.append(arc(cx, top + hw, hw, hw, 180, 360, jitter=1.2))
    s.append(poly([(cx - hw, top + hw), (cx - hw - 4, bottom)]))
    s.append(poly([(cx + hw, top + hw), (cx + hw + 3, bottom)]))
    s.append(poly([(cx - hw - 24, bottom), (cx + hw + 24, bottom), (cx + hw + 18, bottom + 20),
                   (cx - hw - 18, bottom + 20)], closed=True))
    s.append(line((cx - hw + 10, bottom - 70), (cx - hw + 38, bottom - 50), 0.6))    # трещины
    s.append(line((cx + hw - 12, bottom - 44), (cx + hw - 32, bottom - 20), 0.6))
    for k in range(4):                                                             # руны внизу
        s += rune(cx - 56 + k * 32, bottom - 150, k, 22)
    if n == 3:
        spots = [(cx, top + 110), (cx - 38, top + 220), (cx + 38, top + 220)]
    else:
        spots = [(cx, top + 100), (cx - 40, top + 190), (cx + 40, top + 190), (cx - 28, top + 285), (cx + 28, top + 285)]
    for x, y in spots:
        s += crystal(x, y, 46)
    for x, y in spots:                                    # искры - в конце, «загораются»
        s += sparkle(x + 26, y - 22, 10)
    return s


def pedestal(cx, top, bottom):
    """Каменный постамент под чашу: плита сверху, колонна, плита снизу."""
    s = [poly([(cx - 70, top), (cx + 70, top), (cx + 64, top + 18), (cx - 64, top + 18)], closed=True),
         poly([(cx - 46, top + 18), (cx - 50, bottom - 22)]),
         poly([(cx + 46, top + 18), (cx + 50, bottom - 22)]),
         poly([(cx - 78, bottom - 22), (cx + 78, bottom - 22), (cx + 84, bottom), (cx - 84, bottom)], closed=True),
         line((cx - 30, top + 60), (cx - 12, top + 76), 0.6),
         line((cx + 24, top + 120), (cx + 36, top + 140), 0.6)]
    return s


def night_sky():
    """Месяц и звёзды в верхнем углу."""
    s = [arc(120, 130, 46, 46, 70, 290, jitter=0.5), arc(140, 122, 38, 40, 95, 265, jitter=0.5)]
    for x, y, r in ((250, 90, 9), (330, 160, 6), (205, 215, 7), (420, 80, 5)):
        s += sparkle(x, y, r)
    return s


def bowl(cx, rim_y, rx=110):
    """Чаша на ножке с дымком. Высота ножки и основания - пропорционально rx."""
    q = rx / 110
    s = []
    s.append(arc(cx, rim_y, rx, 20 * q, 0, 360, jitter=0.7))
    s.append(arc(cx, rim_y, rx, 96 * q, 0, 180, jitter=1.2))
    s.append(poly([(cx - 15 * q, rim_y + 95 * q), (cx - 12 * q, rim_y + 150 * q)]))
    s.append(poly([(cx + 15 * q, rim_y + 95 * q), (cx + 12 * q, rim_y + 150 * q)]))
    s.append(arc(cx, rim_y + 160 * q, 60 * q, 12 * q, 0, 360, jitter=0.6))
    for k, x in enumerate((cx - 30 * q, cx + 30 * q)):     # дымок над чашей
        pts = []
        for i in range(7):
            y = rim_y - 14 - i * 9
            pts.append((x + 10 * math.sin(i * 0.9 + k * 2), y))
        s.append(pts)
    return s


def throw(hand, target, n, peak_y):
    """n кристаллов летят высокой дугой от руки в чашу: пунктир траектории,
    кристаллы вдоль дуги (попеременно чуть в стороны, чтобы не слипались), с чёрточками движения."""
    (x0, y0), (x1, y1) = hand, target

    def at(t):
        # квадратичная Безье с контрольной точкой над серединой
        cx, cy = (x0 + x1) / 2, 2 * peak_y - (y0 + y1) / 2
        x = (1 - t) ** 2 * x0 + 2 * (1 - t) * t * cx + t ** 2 * x1
        y = (1 - t) ** 2 * y0 + 2 * (1 - t) * t * cy + t ** 2 * y1
        return x, y

    s = []
    k = 0.03
    while k < 0.95:
        s.append(line(at(k), at(k + 0.022), 0.2))
        k += 0.045
    # Параметр t по равной длине дуги: иначе у вершины кристаллы слипаются
    ts = [j / 400 for j in range(401)]
    acc = [0.0]
    for j in range(1, 401):
        acc.append(acc[-1] + math.dist(at(ts[j - 1]), at(ts[j])))
    def t_at(frac):
        L = frac * acc[-1]
        j = next(j for j in range(401) if acc[j] >= L)
        return ts[j]

    for i in range(n):
        t = t_at(0.12 + 0.72 * i / max(1, n - 1))
        x, y = at(t)
        nx, ny = at(t + 0.01)
        ang = math.atan2(ny - y, nx - x)
        side = 26 if i % 2 else -26                       # в сторону от дуги
        x, y = x - math.sin(ang) * side, y + math.cos(ang) * side
        s += crystal(x, y, 40, ang + math.pi / 2 + (0.4 if i % 2 else -0.4))
        for off in (-8, 8):                               # чёрточки движения позади
            px, py = -math.sin(ang) * off, math.cos(ang) * off
            bx, by = x - math.cos(ang) * 28 + px, y - math.sin(ang) * 28 + py
            s.append(line((bx, by), (bx - math.cos(ang) * 16, by - math.sin(ang) * 16), 0.2))
    return s


# ---------------------------------------------------------------- страницы


def page_border():
    m = 16
    return [poly([(m, m), (W - m, m), (W - m, H - m), (m, H - m)], closed=True)]


def page_stele(n):
    s = page_border()
    s.append(line((34, GROUND), (W - 34, GROUND), 1.2))
    s += night_sky()
    s += stele(580, 110, GROUND - 22, n)
    s += mage(235, GROUND, "point")
    return s


def page_bowl(n):
    s = page_border()
    s.append(line((34, GROUND), (W - 34, GROUND), 1.2))
    s += night_sky()
    s += bowl(572, 560, rx=80)
    s += pedestal(572, 560 + 125, GROUND)
    s += mage(235, GROUND, "throw")
    hand = (235 + 92 * S, GROUND - 212 * S)
    s += throw(hand, (572, 552), n, peak_y=150)
    return s


def rounded(strokes):
    return [[(round(x), round(y)) for x, y in p] for p in strokes]


def main():
    pages = [rounded(page_stele(3)), rounded(page_bowl(3)), rounded(page_stele(5)), rounded(page_bowl(5))]
    with open(OUT_H, "w") as f:
        f.write("// Сгенерировано tools/gen_comic.py - не править руками\n")
        f.write(f"// Страницы {W}x{H} (книжная ориентация, экран повёрнут)\n")
        f.write("// Формат: пары x,y; пара PEN_UP,PEN_UP - перо поднимается\n#pragma once\n#include \"strokes.h\"\n\n")
        f.write(f"#define COMIC_W {W}\n#define COMIC_H {H}\n\n")
        for k, p in enumerate(pages, 1):
            g.emit(f"COMIC_P{k}", p, f)

    gap = 20
    img = Image.new("L", (4 * W + 3 * gap, H), 200)
    d = ImageDraw.Draw(img)
    for k, p in enumerate(pages):
        ox = k * (W + gap)
        d.rectangle([ox, 0, ox + W - 1, H - 1], fill=255)
        for st in p:
            d.line([(x + ox, y) for x, y in st], fill=0, width=3, joint="curve")
    img.save(OUT_PNG)
    for k, p in enumerate(pages, 1):
        print(f"страница {k}: путь пера {int(sum(g.plen(st) for st in p))} px")


if __name__ == "__main__":
    main()

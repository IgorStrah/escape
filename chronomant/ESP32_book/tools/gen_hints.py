#!/usr/bin/env python3
"""Подсказки книги «Хрономант» - по одной картинке на задание (id маячка bk:<id>).
Каждая картинка из двух слоёв: сначала проявляется сама сцена, потом поверх - подсказка.

  lights  - стена с кристаллами и чашей | кристаллы загораются, медальон с вороном, стрелка от чаши
  scales  - ворон в нише, чаша, чаша с мини-кристаллами | кристаллы летят к ворону, арка-врезка со стеной
  masks   - стена масок | у одной глаза сверкают, на лбу контур ладони
  candles - полка из 8 ниш | свечи в трёх нишах, сверху «свеча = костёр»
  candlestermo (плата Peltier) - та же полка | в нишах костерки (тепло) и снежинки (холод)

Результат - include/hints.h (HINT_<ID>_BASE и HINT_<ID>_TOP)
и tools/hints_preview.png (картинки в ряд, подсказка - чёрным, сцена - серым).
Запуск: python3 tools/gen_hints.py
"""

import math
import os

from PIL import Image, ImageDraw

import gen_strokes as g
import gen_comic as c
from gen_comic import W, H, line, poly, arc, rays, wavy, page_border, rounded, hatch_ellipse

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_H = os.path.join(HERE, "..", "include", "hints.h")
OUT_PNG = os.path.join(HERE, "hints_preview.png")

# ---------------------------------------------------------------- общее


def xform(strokes, src, dst, k):
    """Перенос группы штрихов: точка src уходит в dst, масштаб k."""
    return [[(dst[0] + (x - src[0]) * k, dst[1] + (y - src[1]) * k) for x, y in st] for st in strokes]


def arrow(a, b, ctrl):
    """Пунктирная стрелка по дуге a -> b."""
    (x0, y0), (cx, cy), (x1, y1) = a, ctrl, b
    at = lambda t: ((1 - t) ** 2 * x0 + 2 * (1 - t) * t * cx + t ** 2 * x1,
                    (1 - t) ** 2 * y0 + 2 * (1 - t) * t * cy + t ** 2 * y1)
    s, k = [], 0.0
    while k < 0.92:
        s.append(line(at(k), at(k + 0.035), 0.2))
        k += 0.07
    ex, ey = at(1.0)
    px, py = at(0.95)
    ang = math.atan2(ey - py, ex - px)
    for d in (0.45, -0.45):
        s.append(line((ex, ey), (ex - 26 * math.cos(ang + d), ey - 26 * math.sin(ang + d)), 0.2))
    return s


def gothic(x0, x1, top, bot, spring):
    """Стрельчатая арка: две дуги сходятся в вершине, стенки до bot."""
    w = x1 - x0
    r = w * 0.85
    a = math.degrees(math.acos((r - w / 2) / r))
    return [arc(x0 + r, spring, r, spring - top, 180, 180 + a, jitter=0.4, step=5),
            arc(x1 - r, spring, r, spring - top, 360 - a, 360, jitter=0.4, step=5),
            line((x0, spring), (x0, bot), 0.4), line((x1, spring), (x1, bot), 0.4)]


# ---------------------------------------------------------------- lights: стена + медальон с вороном

MEDAL = (150, 790, 100)     # центр и радиус медальона
LIT = (1, 6, 9)             # какие кристаллы стены горят в примере


def hint_lights():
    base = c.page_wall(())
    top = []
    for k in LIT:                                            # как в page_wall: второй контур, лучи, искра
        x, y, h, a = c.WALL_CRYSTALS[k]
        top += c.crystal(x, y, h * 1.25, a)
        top += rays(x, y, h * 0.75, h * 1.3, n=12)
        top += c.sparkle(x + h * 0.6, y - h * 0.55, 11)
    cx, cy, r = MEDAL
    top.append(arc(cx, cy, r, r, 0, 360, jitter=0.6))
    top.append(arc(cx, cy, r - 8, r - 8, 0, 360, jitter=0.4))
    bird = c.raven(352, 735) + c.raven_cup(*c.CUP)       # ворон с чашей, центр группы около (345, 615)
    top += xform(bird, (345, 615), (cx + 4, cy), 0.42)
    top += arrow((c.WALL_BOWL[0] - 30, c.WALL_BOWL[1] + 40), (cx + 70, cy - r - 8), (300, 680))
    return base, top


# ---------------------------------------------------------------- scales: ворон + арка с кристаллами


def hint_scales():
    base = page_border() + c.niche() + c.raven(352, 735) + c.raven_cup(*c.CUP) + c.crystal_bowl(92, 600, 46)
    top = c.carry((92, 570), (c.CUP[0], c.CUP[1] - 8), (110, 120), len(LIT))
    # Арка-врезка в левом верхнем углу: кристаллы стены и чаша, горят те же
    x0, x1, t, b = 34, 178, 40, 300
    top += gothic(x0, x1, t, b, t + 70)
    top.append(line((x0 - 8, b), (x1 + 8, b), 0.4))
    # Кристаллы крупнее, чем при честном масштабе, иначе превращаются в точки
    k, src, dst = 0.24, (330, 460), ((x0 + x1) / 2, t + 155)
    at = lambda x, y: (dst[0] + (x - src[0]) * k, dst[1] + (y - src[1]) * k)
    top += c.crystal_bowl(*at(*c.WALL_BOWL), 26)
    for j, (x, y, h, a) in enumerate(c.WALL_CRYSTALS):
        px, py = at(x, y)
        top += c.crystal(px, py, h * 0.42, a)
        if j in LIT:
            top += rays(px, py, h * 0.3, h * 0.5, n=8)
    return base, top


# ---------------------------------------------------------------- masks: ладонь на маске

FACES = [(140, 240, 66, 86, -0.12), (560, 280, 58, 76, 0.15), (330, 540, 96, 122, 0.0), (565, 700, 58, 78, 0.08),
         (130, 660, 60, 80, -0.05)]
GLOW = 2                    # маска со сверкающими глазами, на ней контур ладони


def face_at(cx, cy, rx, ry, tilt):
    """Перевод из долей полуосей маски в координаты страницы."""
    ca, sa = math.cos(tilt), math.sin(tilt)
    return lambda x, y: (cx + x * rx * ca - y * ry * sa, cy + x * rx * sa + y * ry * ca)


def face(cx, cy, rx, ry, tilt):
    """Каменная маска: вытянутое лицо, запавшие глазницы, сжатые губы. Глаза горят (закрашенная точка)."""
    P = face_at(cx, cy, rx, ry, tilt)
    Ps = lambda pts: [P(x, y) for x, y in pts]
    # Вытянутое лицо: книзу сужается
    outline = [(math.sin(a), -math.cos(a)) for a in [k * 2 * math.pi / 40 for k in range(41)]]
    s = [poly(Ps([(x * (0.82 + 0.18 * (1 - y) / 2), y) for x, y in outline]))]
    s.append([P((x - cx) / rx, (y - cy) / ry) for x, y in arc(cx, cy, rx * 1.15, ry * 1.1, 205, 335, jitter=1.4)])  # наплыв штукатурки
    s.append(poly(Ps([(-0.95, 0.3), (-1.05, 0.7), (-0.98, 1.25)])))                 # потёки стены вдоль щёк
    s.append(poly(Ps([(0.95, 0.35), (1.04, 0.8), (1.0, 1.3)])))
    for sx in (-1, 1):
        ex, ey = P(sx * 0.36, -0.16)
        er = rx * 0.13
        s.append(arc(ex, ey, rx * 0.25, ry * 0.15, 0, 360, jitter=0.5))           # глазница, лёгкая тень
        s += hatch_ellipse(ex, ey, rx * 0.24, ry * 0.14, gap=5, holes=((ex, ey, er * 1.1, er * 0.9, 0),))
        s.append(arc(ex, ey, er, er * 0.8, 0, 360, jitter=0.2))
        for r in (er * 0.5, er * 0.28):
            s.append(arc(ex, ey, r, r, 0, 360, jitter=0.1, step=3))
        s.append(poly(Ps([(sx * 0.64, -0.38), (sx * 0.38, -0.4), (sx * 0.12, -0.3)])))   # бровь
    s.append(poly(Ps([(-0.04, -0.24), (-0.1, 0.0), (-0.1, 0.2)])))                       # нос
    s.append(poly(Ps([(-0.2, 0.26), (-0.1, 0.3), (0, 0.27), (0.1, 0.3), (0.2, 0.25)])))
    s.append(poly(Ps([(-0.26, 0.26), (-0.34, 0.46)])))                                   # складки от носа
    s.append(poly(Ps([(0.28, 0.26), (0.36, 0.46)])))
    # Губы сжаты, уголки чуть вниз
    s.append(poly(Ps([(-0.26, 0.56), (-0.1, 0.52), (0.08, 0.53), (0.26, 0.58)])))
    s.append(poly(Ps([(-0.14, 0.62), (0.02, 0.64), (0.16, 0.62)])))
    s.append(poly(Ps([(-0.2, 0.86), (0, 0.82), (0.2, 0.86)])))                          # подбородок
    s.append(poly(Ps([(-0.1, -0.95), (-0.04, -0.8), (-0.14, -0.68)])))                  # трещина
    return s


# Контур ладони без руки, пальцы вверх, (0, 0) - середина ладони
PALM = [(-36, 70), (-40, 64), (-58, 36), (-78, 6), (-84, -8), (-74, -14), (-58, 4), (-44, 20),
        (-46, -56), (-40, -72), (-30, -74), (-24, -62), (-22, -24),
        (-20, -72), (-14, -92), (-4, -94), (2, -84), (2, -24),
        (4, -76), (10, -86), (19, -86), (24, -74), (24, -20),
        (26, -50), (32, -60), (40, -58), (45, -46), (46, 12), (42, 62), (38, 72), (0, 80)]


def palm_outline(ox, oy, k, ang):
    """Контур ладони (двойной - заметнее); второе значение - многоугольник, который книга
    перед рисованием ладони заливает белым, чтобы под ней не просвечивало лицо."""
    ca, sa = math.cos(ang), math.sin(ang)
    shape = [(ox + (x * ca - y * sa) * k, oy + (x * sa + y * ca) * k) for x, y in PALM]
    return [poly(shape, closed=True), poly(shape, closed=True)], shape


def hint_masks():
    base = page_border()
    for x, y0, y1, amp, sd in ((60, 40, 880, 10, 0.4), (250, 40, 140, 8, 1.1), (420, 40, 330, 9, 2.0),
                               (640, 440, 880, 10, 0.3), (330, 760, 880, 7, 1.7)):
        base.append(wavy(x, y0, y1, amp, sd))
    for cx, cy, rx, ry, t in FACES:
        base += face(cx, cy, rx, ry, t)
    # Подсказка: глаза одной маски сверкают, на лбу у неё контур ладони
    cx, cy, rx, ry, t = FACES[GLOW]
    P = face_at(cx, cy, rx, ry, t)
    top = []
    for sx in (-1, 1):
        er = rx * 0.13
        top += rays(*P(sx * 0.36, -0.16), er * 1.6, er * 3.4, n=10)
    bx, by = P(0, -0.44)                                              # низ ладони - над бровями
    k = 1.3
    hand, erase = palm_outline(bx + 4, by - 80 * k + 14, k, 0.08)
    return base, top + hand, erase


# ---------------------------------------------------------------- свечи и плиты: общее

N_ARCH, AW = 8, 76
AX0 = (W - N_ARCH * AW) / 2
A_TOP, A_BOT = 330, 560
WARM = (1, 4, 6)            # тёплые плиты в примере


def candle(cx, base, lit=True):
    s = [arc(cx, base - 3, 17, 4, 0, 360, jitter=0.2),                      # подставка
         poly([(cx - 4, base - 4), (cx - 4, base - 18), (cx + 4, base - 18), (cx + 4, base - 4)]),
         arc(cx, base - 20, 13, 3, 0, 360, jitter=0.2),
         poly([(cx - 11, base - 22), (cx - 11, base - 92)]), poly([(cx + 11, base - 22), (cx + 11, base - 92)]),
         poly([(cx - 11, base - 92), (cx - 4, base - 95), (cx + 4, base - 92), (cx + 11, base - 95)]),
         poly([(cx - 11, base - 84), (cx - 14, base - 70), (cx - 11, base - 66)]),   # потёки воска
         poly([(cx + 11, base - 88), (cx + 13, base - 62), (cx + 11, base - 58)]),
         line((cx, base - 94), (cx, base - 100), 0.1)]
    if lit:
        fy = base - 100
        s.append(poly([(cx, fy), (cx - 8, fy - 12), (cx - 2, fy - 26), (cx + 1, fy - 34), (cx + 7, fy - 18), (cx, fy)]))
        s += rays(cx, fy - 15, 22, 34, n=8)
    return s


def campfire(cx, cy, k=1.0):
    """Костерок: два скрещённых полена и языки пламени; k - масштаб."""
    P = lambda pts: [(cx + x * k, cy + y * k) for x, y in pts]
    return [poly(P([(-30, 26), (26, 8), (28, 16), (-28, 34)]), closed=True),
            poly(P([(30, 26), (-26, 8), (-28, 16), (28, 34)]), closed=True),
            poly(P([(-18, 12), (-22, -8), (-10, -30), (-8, -14), (0, -46), (8, -18), (14, -30), (22, -6), (18, 12)])),
            poly(P([(-6, 10), (-8, -4), (0, -18), (6, -4), (6, 10)]))]


def snowflake(cx, cy, r=28):
    s = []
    for k in range(3):
        a = math.radians(90 + k * 60)
        s.append(line((cx - r * math.cos(a), cy - r * math.sin(a)), (cx + r * math.cos(a), cy + r * math.sin(a)), 0.1))
    for k in range(6):                                                  # веточки на лучах
        a = math.radians(90 + k * 60)
        bx, by = cx + r * 0.6 * math.cos(a), cy + r * 0.6 * math.sin(a)
        for d in (0.7, -0.7):
            s.append(line((bx, by), (bx + r * 0.36 * math.cos(a + d), by + r * 0.36 * math.sin(a + d)), 0.1))
    return s


def shelf():
    """Стена и полка из 8 стрельчатых ниш (как на фото)."""
    s = page_border()
    for x, y0, y1, amp, sd in ((70, 40, 280, 10, 0.2), (590, 40, 120, 9, 1.4), (300, 780, 890, 8, 2.2),
                               (600, 760, 890, 10, 0.9)):
        s.append(wavy(x, y0, y1, amp, sd))
    for k in range(N_ARCH):
        x0 = AX0 + k * AW
        s += gothic(x0, x0 + AW, A_TOP, A_BOT, A_TOP + 70)                    # внешняя арка
        s += gothic(x0 + 10, x0 + AW - 10, A_TOP + 22, A_BOT - 6, A_TOP + 88)  # внутренняя
    # Цоколь и каменная полка
    s.append(poly([(AX0 - 10, A_BOT), (AX0 + N_ARCH * AW + 10, A_BOT), (AX0 + N_ARCH * AW + 10, A_BOT + 16),
                   (AX0 - 10, A_BOT + 16)], closed=True))
    s.append(poly([(AX0 - 14, A_BOT + 16), (AX0 + N_ARCH * AW + 14, A_BOT + 16), (AX0 + N_ARCH * AW + 4, A_BOT + 70),
                   (AX0 - 4, A_BOT + 70)], closed=True))
    s.append(line((AX0 + 60, A_BOT + 40), (AX0 + 110, A_BOT + 56), 0.6))
    return s


def niche_x(k):
    return AX0 + k * AW + AW / 2


# ---------------------------------------------------------------- candles: куда ставить свечи


def hint_candles():
    """Свечи в тёплых нишах; сверху «свеча = костёр»."""
    top = []
    for k in WARM:
        top += candle(niche_x(k), A_BOT - 6)
    top += candle(250, 230)
    top += [line((318, 160), (362, 160), 0.3), line((318, 180), (362, 180), 0.3)]   # знак «=»
    top += campfire(440, 180, 1.4)
    return shelf(), top


# ---------------------------------------------------------------- peltier: где тепло, где холод


def hint_peltier():
    """В нишах маленькие костерки (тёплая плита под нишей) и снежинки (холодная)."""
    top = []
    for k in range(N_ARCH):
        if k in WARM:
            top += campfire(niche_x(k), A_BOT - 50, 0.7)
        else:
            top += snowflake(niche_x(k), A_BOT - 60, r=20)
    return shelf(), top


HINTS = [("HINT_LIGHTS", hint_lights), ("HINT_SCALES", hint_scales), ("HINT_MASKS", hint_masks),
         ("HINT_CANDLES", hint_candles), ("HINT_PELTIER", hint_peltier)]


def main():
    g.rng.seed(7)
    pages = []
    for name, fn in HINTS:
        base, top, *erase = fn()
        pages.append((name, rounded(base), rounded(top), rounded(erase)))
    with open(OUT_H, "w") as f:
        f.write("// Сгенерировано tools/gen_hints.py - не править руками\n")
        f.write(f"// Страницы {W}x{H} (книжная ориентация, экран повёрнут)\n")
        f.write("// Формат: пары x,y; пара PEN_UP,PEN_UP - конец штриха\n")
        f.write("// _BASE - сама сцена, _TOP - подсказка поверх неё,\n")
        f.write("// _ERASE - многоугольники, которые перед подсказкой заливаются белым (может быть пусто)\n#pragma once\n#include \"strokes.h\"\n\n")
        f.write(f"#define HINT_W {W}\n#define HINT_H {H}\n\n")
        for name, base, top, erase in pages:
            g.emit(name + "_BASE", base, f)
            g.emit(name + "_TOP", top, f)
            g.emit(name + "_ERASE", erase or [[]], f)   # пустой массив C++ не любит - один маркер PEN_UP

    gap = 20
    img = Image.new("L", (len(pages) * W + (len(pages) - 1) * gap, H), 200)
    d = ImageDraw.Draw(img)
    for k, (_, base, top, erase) in enumerate(pages):
        ox = k * (W + gap)
        d.rectangle([ox, 0, ox + W - 1, H - 1], fill=255)
        for layer, ink in ((base, 140), (top, 0)):
            if ink == 0:
                for e in erase:
                    d.polygon([(x + ox, y) for x, y in e], fill=255)
            for st in layer:
                d.line([(x + ox, y) for x, y in st], fill=ink, width=3, joint="curve")
    img.save(OUT_PNG)
    for name, base, top, _ in pages:
        print(f"{name}: сцена {len(base)} штрихов, подсказка {len(top)} штрихов")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Генератор траекторий пера для книжки-подсказки.

Текст: рукописный шрифт рендерится по буквам, каждая буква утоньшается до скелета
(Zhang-Suen), скелет трассируется в штрихи, штрихи упорядочиваются как при письме.
Рисунок: кристалл задаётся векторно, с лёгким дрожанием руки и штриховкой.

Результат - include/strokes.h: массивы точек int16 {x, y, x, y, PEN_UP, PEN_UP, ...}
и tools/preview.png для проверки глазами.

Запуск: python3 tools/gen_strokes.py   (нужны только pillow и numpy)
"""

import math
import os
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_H = os.path.join(HERE, "..", "include", "strokes.h")
OUT_PNG = os.path.join(HERE, "preview.png")

W, H = 920, 680
PEN_UP = -1

# Строки текста: (текст, шрифт, размер, x, y базовой линии)
TEXT_LINES = [
    ("Хрономант", "BadScript-Regular.ttf", 96, 60, 120),
    ("Найди кристалл времени", "BadScript-Regular.ttf", 54, 60, 215),
]

# ---------------------------------------------------------------- скелет


def zhang_suen(img):
    """Утоньшение бинарного изображения до линий в 1 пиксель."""
    img = img.astype(np.uint8).copy()
    changed = True
    while changed:
        changed = False
        for step in (0, 1):
            p = np.pad(img, 1)
            p2, p3, p4 = p[:-2, 1:-1], p[:-2, 2:], p[1:-1, 2:]
            p5, p6, p7 = p[2:, 2:], p[2:, 1:-1], p[2:, :-2]
            p8, p9 = p[1:-1, :-2], p[:-2, :-2]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9]
            b = sum(n.astype(int) for n in nb)
            a = sum(((nb[i] == 0) & (nb[(i + 1) % 8] == 1)).astype(int) for i in range(8))
            if step == 0:
                c = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                c = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            m = (img == 1) & (b >= 2) & (b <= 6) & (a == 1) & c
            if m.any():
                img[m] = 0
                changed = True
    return img


NB8 = [(-1, 0), (0, 1), (1, 0), (0, -1), (-1, 1), (1, 1), (1, -1), (-1, -1)]  # сначала 4-соседи


def trace(skel):
    """Скелет -> список полилиний [(x, y), ...]."""
    pix = set(zip(*np.nonzero(skel)))  # (row, col)

    def nbrs(p):
        # 4-соседи всегда; диагональ - только если к ней не пройти через 4-соседа.
        # Иначе «лесенки» на диагоналях превращаются в сплошные развилки.
        out = []
        for dr, dc in NB8:
            q = (p[0] + dr, p[1] + dc)
            if q not in pix:
                continue
            if dr and dc and ((p[0] + dr, p[1]) in pix or (p[0], p[1] + dc) in pix):
                continue
            out.append(q)
        return out

    deg = {p: len(nbrs(p)) for p in pix}
    used = set()  # рёбра frozenset({a, b})

    def walk(start, nxt):
        path = [start, nxt]
        used.add(frozenset((start, nxt)))
        cur = nxt
        while deg[cur] == 2 or cur == start:
            cand = [n for n in nbrs(cur) if frozenset((cur, n)) not in used]
            if not cand:
                break
            n = cand[0]
            used.add(frozenset((cur, n)))
            path.append(n)
            cur = n
            if cur == start:
                break
        return path

    paths = []
    # Сначала от концов и развилок
    for s in sorted([p for p in pix if deg[p] != 2], key=lambda p: (p[1], p[0])):
        for n in nbrs(s):
            if frozenset((s, n)) not in used:
                paths.append(walk(s, n))
    # Потом замкнутые петли (о, в, б...)
    for s in sorted(pix, key=lambda p: (p[1], p[0])):
        for n in nbrs(s):
            if frozenset((s, n)) not in used:
                paths.append(walk(s, n))
    # Одиночные точки
    for s in pix:
        if deg[s] == 0:
            paths.append([s, s])

    return [[(c, r) for r, c in path] for path in paths]


def rdp(pts, eps):
    """Упрощение полилинии (Ramer-Douglas-Peucker)."""
    if len(pts) < 3:
        return pts
    a, b = np.array(pts[0], float), np.array(pts[-1], float)
    ab = b - a
    n = np.hypot(*ab)
    best, idx = 0.0, 0
    for i in range(1, len(pts) - 1):
        p = np.array(pts[i], float)
        d = abs(ab[0] * (a[1] - p[1]) - ab[1] * (a[0] - p[0])) / n if n else np.hypot(*(p - a))
        if d > best:
            best, idx = d, i
    if best > eps:
        return rdp(pts[: idx + 1], eps)[:-1] + rdp(pts[idx:], eps)
    return [pts[0], pts[-1]]


def plen(path):
    return sum(math.dist(path[i], path[i + 1]) for i in range(len(path) - 1))


def order_strokes(paths, pen):
    """Жадно: следующий штрих - тот, чей конец ближе к перу; штрих разворачивается при надобности."""
    rest = list(paths)
    out = []
    while rest:
        best = None
        for i, p in enumerate(rest):
            for rev in (False, True):
                q = p[::-1] if rev else p
                # лёгкий приоритет штрихам левее - письмо идёт слева направо
                d = math.dist(pen, q[0]) + 0.3 * q[0][0]
                if best is None or d < best[0]:
                    best = (d, i, q)
        _, i, q = best
        out.append(q)
        pen = q[-1]
        rest.pop(i)
    return out


SS = 2  # рендер с запасом разрешения: скелет получается глаже


def drop_spurs(paths, min_len):
    """Убираем короткие «усики»: штрих, у которого один конец свободный, а другой на развилке."""
    ends = {}
    for p in paths:
        for q in (p[0], p[-1]):
            ends[q] = ends.get(q, 0) + 1
    out = []
    for p in paths:
        free = (ends[p[0]] == 1) + (ends[p[-1]] == 1)
        if free == 1 and plen(p) < min_len:
            continue
        out.append(p)
    return out or paths


def text_strokes(text, font_file, size, x0, y0):
    font = ImageFont.truetype(os.path.join(HERE, "fonts", font_file), size * SS)
    strokes = []
    pen = (x0, y0 - size // 2)
    for i, ch in enumerate(text):
        if ch.isspace():
            continue
        cx = x0 * SS + font.getlength(text[:i])
        img = Image.new("1", (W * SS, H * SS), 0)
        ImageDraw.Draw(img).text((cx, y0 * SS), ch, font=font, fill=1, anchor="ls")
        skel = zhang_suen(np.array(img, dtype=np.uint8))
        paths = drop_spurs(trace(skel), min_len=3 * SS)
        paths = [[(x / SS, y / SS) for x, y in p] for p in paths]
        paths = [rdp(p, 0.9) for p in paths]
        # Обрезки с развилок скелета (их пиксели и так покрыты соседними штрихами)
        paths = [p for p in paths if plen(p) >= 2] or paths
        paths = order_strokes(paths, pen)
        # Сшиваем штрихи, если перо почти не отрывается
        for p in paths:
            if strokes and math.dist(strokes[-1][-1], p[0]) <= 1.5:
                strokes[-1].extend(p[1:])
            else:
                strokes.append(list(p))
        if paths:
            pen = paths[-1][-1]
    return strokes


# ---------------------------------------------------------------- кристалл

rng = random.Random(7)


def hand_line(a, b, jitter=1.2, step=14):
    """Отрезок с дрожанием руки: делим на куски и слегка смещаем поперёк."""
    n = max(1, int(math.dist(a, b) / step))
    dx, dy = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(dx, dy) or 1
    nx, ny = -dy / ln, dx / ln
    pts = []
    off = 0.0
    for i in range(n + 1):
        t = i / n
        if 0 < i < n:
            off = 0.6 * off + rng.uniform(-jitter, jitter)
        else:
            off = 0.0
        pts.append((a[0] + dx * t + nx * off, a[1] + dy * t + ny * off))
    return pts


def hand_poly(vs, closed=False):
    pts = []
    seq = vs + [vs[0]] if closed else vs
    for i in range(len(seq) - 1):
        seg = hand_line(seq[i], seq[i + 1])
        pts.extend(seg if not pts else seg[1:])
    return pts


def crystal_strokes(cx, top, bottom, half_w):
    """Кристалл: вытянутая шестигранная призма с острыми концами, грани и штриховка тени."""
    s = []
    hw = half_w
    shoulder_t = top + (bottom - top) * 0.22   # где верхняя пирамида переходит в призму
    shoulder_b = top + (bottom - top) * 0.82
    tip_t = (cx, top)
    tip_b = (cx + 4, bottom)
    # Три видимые вертикальные грани: левая, центральная, правая
    L, CL, CR, R = cx - hw, cx - hw * 0.35, cx + hw * 0.4, cx + hw
    # Контур
    s.append(hand_poly([tip_t, (L, shoulder_t), (L, shoulder_b), tip_b, (R, shoulder_b), (R, shoulder_t)], closed=True))
    # Рёбра граней
    s.append(hand_poly([tip_t, (CL, shoulder_t + 10), (CL, shoulder_b + 8), tip_b]))
    s.append(hand_poly([tip_t, (CR, shoulder_t + 8), (CR, shoulder_b + 6), tip_b]))
    # Поясок на плечах
    s.append(hand_poly([(L, shoulder_t), (CL, shoulder_t + 10), (CR, shoulder_t + 8), (R, shoulder_t)]))
    s.append(hand_poly([(L, shoulder_b), (CL, shoulder_b + 8), (CR, shoulder_b + 6), (R, shoulder_b)]))
    # Штриховка тени на правой грани (наклонные линии между CR и R)
    for k in range(1, 9):
        y = shoulder_t + 18 + k * (shoulder_b - shoulder_t - 30) / 9
        s.append(hand_line((CR + 6, y + 14), (R - 6, y - 10), jitter=0.8, step=10))
    # Блики: короткие штрихи на левой грани
    s.append(hand_line((L + 14, shoulder_t + 40), (L + 14, shoulder_t + 110), jitter=0.5))
    s.append(hand_line((L + 24, shoulder_t + 60), (L + 24, shoulder_t + 90), jitter=0.5))
    # Лучики сияния вокруг вершины
    for ang in (-150, -120, -60, -30):
        a = math.radians(ang)
        r0, r1 = 22, 48
        s.append(hand_line((tip_t[0] + r0 * math.cos(a), tip_t[1] + r0 * math.sin(a)),
                           (tip_t[0] + r1 * math.cos(a), tip_t[1] + r1 * math.sin(a)), jitter=0.6))
    return [[(round(x), round(y)) for x, y in p] for p in s]


# ---------------------------------------------------------------- вывод


def emit(name, strokes, f):
    flat = []
    for p in strokes:
        for x, y in p:
            flat += [int(round(x)), int(round(y))]
        flat += [PEN_UP, PEN_UP]
    f.write(f"// {len(strokes)} штрихов, {len(flat) // 2} точек, длина пера {int(sum(plen(p) for p in strokes))} px\n")
    f.write(f"const int16_t {name}[] = {{\n")
    for i in range(0, len(flat), 16):
        f.write("  " + ", ".join(str(v) for v in flat[i:i + 16]) + ",\n")
    f.write("};\n")
    f.write(f"const size_t {name}_len = sizeof({name}) / sizeof({name}[0]);\n\n")


def main():
    text = []
    for line in TEXT_LINES:
        text += text_strokes(*line)
    crystal = crystal_strokes(cx=460, top=305, bottom=660, half_w=78)

    with open(OUT_H, "w") as f:
        f.write("// Сгенерировано tools/gen_strokes.py - не править руками\n")
        f.write("// Формат: пары x,y; пара PEN_UP,PEN_UP - перо поднимается\n#pragma once\n#include <stdint.h>\n#include <stddef.h>\n\n")
        f.write(f"#define PEN_UP ({PEN_UP})\n\n")
        emit("TEXT_STROKES", text, f)
        emit("CRYSTAL_STROKES", crystal, f)

    img = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(img)
    for p in text + crystal:
        if len(p) == 1 or p[0] == p[-1] and len(p) == 2:
            d.ellipse([p[0][0] - 2, p[0][1] - 2, p[0][0] + 2, p[0][1] + 2], fill=0)
        else:
            d.line(p, fill=0, width=3, joint="curve")
    img.save(OUT_PNG)
    print(f"text: {len(text)} штрихов, crystal: {len(crystal)} штрихов -> {os.path.relpath(OUT_H)}")


if __name__ == "__main__":
    main()

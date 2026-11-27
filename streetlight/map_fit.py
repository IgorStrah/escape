#!/usr/bin/env python3
# Разбор съёмки map_scan.py: где на кадре каждый светодиод и где лента пересекает «перед» цилиндра.
# ./map_fit.py <папка> [x0,y0,x1,y1 — область фонаря на кадре]
import sys, numpy as np
from PIL import Image, ImageFilter
d = sys.argv[1]
X0, Y0, X1, Y1 = map(int, (sys.argv[2] if len(sys.argv) > 2 else '500,170,720,580').split(','))
N = 320
def load(n):
    im = Image.open(f'{d}/{n}.jpg').convert('L').crop((X0, Y0, X1, Y1)).filter(ImageFilter.GaussianBlur(3))
    return np.asarray(im, dtype=np.float32)
off = load('off')
P = []
for i in range(N):
    a = load(f'p{i:03d}') - off
    y, x = np.unravel_index(np.argmax(a), a.shape)
    P.append((x + X0, y + Y0, a[y, x]))
P = np.array(P)
vis = P[:, 2] > 60
np.save(f'{d}/pos.npy', P)
# пересечения середины: видимые подряд, x идёт справа налево
xs = P[vis, 0]; cx = (xs.min() + xs.max()) / 2
cross = []
for i in range(N - 1):
    if vis[i] and vis[i + 1] and P[i, 0] >= cx > P[i + 1, 0]:
        cross.append(i + (P[i, 0] - cx) / (P[i, 0] - P[i + 1, 0]))
print(f'видно {vis.sum()} из {N}, центр x={cx:.0f}')
print('перед цилиндра на светодиодах:', ' '.join(f'{c:.1f}' for c in cross))
print('на витке:', ' '.join(f'{b - a:.1f}' for a, b in zip(cross, cross[1:])))

#pragma once
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { int16_t x, y, w, h; } vision_rect_t;

typedef struct {
    int16_t x, y, w, h;          // рамка лица
    float   score;
    int16_t eye_x[2], eye_y[2];  // центры глаз: [0] — левый на кадре, [1] — правый
    int16_t nose_x, nose_y;      // кончик носа — по нему видно поворот головы
} vision_face_t;

void vision_init(void);
// Кадр камеры YUV422 (Y0 U Y1 V) w×h → уменьшенный вдвое RGB565LE (w/2 × h/2) для поиска лица.
void vision_yuv_half(const uint8_t *yuv, int w, int h, uint8_t *rgb565);
// То же без уменьшения (w × h) — лицо ищется по полному кадру: точнее, но дольше.
void vision_yuv_full(const uint8_t *yuv, int w, int h, uint8_t *rgb565);
// Рывок/моргание: насколько изменилась картинка в зоне (cx, cy, zw×zh) с прошлого раза — средняя
// разница яркости 0..255 без учёта общего сдвига яркости (автоэкспозиция). prev — Y зоны с прошлого
// раза (prev_size байт), *prev_ok = 0 — сравнивать не с чем (вернёт 0 и запомнит).
int  vision_zone_diff(const uint8_t *yuv, int w, int h, int cx, int cy, int zw, int zh,
                      uint8_t *prev, int prev_size, int *prev_ok);
// Самое крупное лицо в кадре (RGB565, младший байт первым — после jpg2rgb565). 1 — найдено.
int  vision_face(const uint8_t *rgb565, int w, int h, vision_face_t *out);
// Открыт ли глаз около (cx, cy): нейросеть OCEC по прямоугольнику ew×eh полного кадра YUV422. 1 — открыт, p_open — вероятность.
int  vision_eye_open(const uint8_t *yuv, int w, int h, int cx, int cy, int ew, int eh, float *p_open);

#ifdef __cplusplus
}
#endif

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
// Быстрая распаковка JPEG в RGB565 (младший байт первым). out выровнен на 16, w*h*2 байт. 1 — успех.
int  vision_decode(const uint8_t *jpg, size_t len, uint8_t *out, int w, int h);
// Самое крупное лицо в кадре (RGB565, младший байт первым — после jpg2rgb565). 1 — найдено.
int  vision_face(const uint8_t *rgb565, int w, int h, vision_face_t *out);
// Открыт ли глаз около (cx, cy): нейросеть OCEC по прямоугольнику ew×eh (RGB565LE кадр). 1 — открыт, p_open — вероятность.
int  vision_eye_open(const uint8_t *rgb565, int w, int h, int cx, int cy, int ew, int eh, float *p_open);

#ifdef __cplusplus
}
#endif

#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { int16_t x, y, w, h; } vision_rect_t;

typedef struct {
    int16_t x, y, w, h;          // рамка лица
    float   score;
    int16_t eye_x[2], eye_y[2];  // центры глаз: [0] — левый на кадре, [1] — правый
} vision_face_t;

void vision_init(void);
// Самое крупное лицо в кадре (RGB565, старший байт первым — как отдаёт камера). 1 — найдено.
int  vision_face(const uint8_t *rgb565be, int w, int h, vision_face_t *out);
// Открыт ли глаз около (cx, cy): ищет открытый глаз в квадрате size×size. 1 — открыт.
int  vision_eye_open(const uint8_t *gray, int w, int h, int cx, int cy, int size, vision_rect_t *found);

#ifdef __cplusplus
}
#endif

#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { int16_t x, y, w, h; } vision_rect_t;

void  vision_init(void);
// Доля кадра (0..100 %), где пиксели изменились сильнее pixel_thr относительно прошлого кадра
float vision_motion(const uint8_t *gray, int w, int h, int pixel_thr);
// Число найденных людей (кадр RGB565, младший байт первым), рамки — в out (не больше max_out)
int   vision_people(const uint8_t *rgb565, int w, int h, vision_rect_t *out, int max_out);

#ifdef __cplusplus
}
#endif

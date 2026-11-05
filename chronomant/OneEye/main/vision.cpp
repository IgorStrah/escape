// «Посмотри времени в глаза»: лицо + открыты ли глаза.
//   - лицо и 5 точек (глаза, нос, уголки рта): нейросеть Espressif ESP-DL human_face_detect
//     (msr+mnp, ~35 мс на S3). Глаза = две верхние точки из пяти — не зависим от порядка точек;
//   - открыт ли глаз: нейросеть OCEC (github.com/PINTO0309/OCEC, MIT) — сделана под мелкие глаза
//     издалека: вход 24x40 RGB, 0..1. ONNX сконвертирован в ESP-DL int16 (tools/ocec_quant.py).
#include <vector>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include "human_face_detect.hpp"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "vision.h"

using namespace cv;

#include "dl_model_base.hpp"

extern const uint8_t eye_model_start[] asm("_binary_ocec_p_s16_espdl_start");
extern const uint8_t eye_model_end[]   asm("_binary_ocec_p_s16_espdl_end");

static HumanFaceDetect *s_face   = nullptr;
static dl::Model       *s_eye    = nullptr;
static dl::TensorBase  *s_eye_in = nullptr, *s_eye_out = nullptr;

static inline uint8_t clamp8(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

// YUV (полный диапазон, как у OV2640) → RGB, целочисленно
static inline void yuv_rgb(int y, int u, int v, int *r, int *g, int *b)
{
    u -= 128; v -= 128;
    *r = clamp8(y + ((359 * v) >> 8));
    *g = clamp8(y - ((88 * u + 183 * v) >> 8));
    *b = clamp8(y + ((454 * u) >> 8));
}

// Полный кадр YUV422 → вдвое меньший RGB565LE: на каждый блок 2×2 — пара Y из верхней строки и её U/V.
extern "C" void vision_yuv_half(const uint8_t *yuv, int w, int h, uint8_t *rgb565)
{
    uint16_t *o = (uint16_t *)rgb565;
    for (int y = 0; y < h; y += 2) {
        const uint8_t *s = yuv + y * w * 2;
        for (int x = 0; x < w; x += 2, s += 4) {
            int r, g, b;
            yuv_rgb((s[0] + s[2]) >> 1, s[1], s[3], &r, &g, &b);
            *o++ = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
        }
    }
}

// Полный кадр YUV422 → RGB565LE того же размера (каждой паре пикселей — свои Y, общие U/V)
extern "C" void vision_yuv_full(const uint8_t *yuv, int w, int h, uint8_t *rgb565)
{
    uint16_t *o = (uint16_t *)rgb565;
    const uint8_t *s = yuv;
    for (int i = 0; i < w * h; i += 2, s += 4) {
        int r, g, b;
        yuv_rgb(s[0], s[1], s[3], &r, &g, &b);
        *o++ = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
        yuv_rgb(s[2], s[1], s[3], &r, &g, &b);
        *o++ = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
    }
}

extern "C" int vision_zone_diff(const uint8_t *yuv, int w, int h, int cx, int cy, int zw, int zh,
                                uint8_t *prev, int prev_size, int *prev_ok)
{
    int x0 = cx - zw / 2, y0 = cy - zh / 2;
    if (x0 < 0 || y0 < 0 || x0 + zw > w || y0 + zh > h) { *prev_ok = 0; return 0; }
    uint8_t cur[prev_size];
    int n = 0, sc = 0, sp = 0;
    for (int y = y0; y < y0 + zh && n < prev_size; y += 2)        // через пиксель — хватает
        for (int x = x0; x < x0 + zw && n < prev_size; x += 2) {
            cur[n] = yuv[(y * w + x) * 2];                          // Y пикселя x — байт 2x
            sc += cur[n]; sp += prev[n]; n++;
        }
    int r = 0;
    if (*prev_ok && n) {
        int dm = (sc - sp) / n, sum = 0;                            // общий сдвиг яркости не считаем
        for (int i = 0; i < n; i++) sum += abs(cur[i] - prev[i] - dm);
        r = sum / n;
    }
    memcpy(prev, cur, n);
    *prev_ok = 1;
    return r;
}

extern "C" void vision_init(void)
{
    s_face = new HumanFaceDetect();
    // модели ESP-DL нужен адрес, выровненный на 16 — встроенный файл этого не гарантирует, копируем
    size_t n = eye_model_end - eye_model_start;
    uint8_t *buf = (uint8_t *)heap_caps_aligned_alloc(16, n, MALLOC_CAP_SPIRAM);
    if (!buf) { ESP_LOGE("vision", "нет памяти под модель глаза"); return; }
    memcpy(buf, eye_model_start, n);
    s_eye = new dl::Model((const char *)buf, fbs::MODEL_LOCATION_IN_FLASH_RODATA, 64 * 1024,
                          dl::MEMORY_MANAGER_GREEDY, nullptr, true);
    s_eye_in  = s_eye->get_inputs().begin()->second;
    s_eye_out = s_eye->get_outputs().begin()->second;
    ESP_LOGI("vision", "модель глаза: %u байт, вход %dx%dx%d, exp %d, выход exp %d", (unsigned)n,
             (int)s_eye_in->shape[1], (int)s_eye_in->shape[2], (int)s_eye_in->shape[3],
             (int)s_eye_in->exponent, (int)s_eye_out->exponent);
}

extern "C" int vision_face(const uint8_t *rgb565, int w, int h, vision_face_t *out)
{
    if (!s_face) return 0;
    dl::image::img_t img = {};
    img.data     = (void *)rgb565;
    img.width    = (uint16_t)w;
    img.height   = (uint16_t)h;
    img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;
    std::list<dl::detect::result_t> &res = s_face->run(img);
    if (res.empty()) return 0;

    // самое крупное лицо
    const dl::detect::result_t *best = nullptr;
    int best_area = -1;
    for (const auto &r : res) {
        int a = (r.box[2] - r.box[0]) * (r.box[3] - r.box[1]);
        if (a > best_area) { best_area = a; best = &r; }
    }
    out->x = best->box[0];
    out->y = best->box[1];
    out->w = best->box[2] - best->box[0];
    out->h = best->box[3] - best->box[1];
    out->score = best->score;

    // глаза — две верхние точки из пяти, слева направо
    int idx[5] = {0, 1, 2, 3, 4};
    int nk = (int)best->keypoint.size() / 2;
    if (nk < 5) return 0;
    std::sort(idx, idx + 5, [&](int a, int b) { return best->keypoint[2 * a + 1] < best->keypoint[2 * b + 1]; });
    int e0 = idx[0], e1 = idx[1];
    if (best->keypoint[2 * e0] > best->keypoint[2 * e1]) std::swap(e0, e1);
    out->eye_x[0] = best->keypoint[2 * e0]; out->eye_y[0] = best->keypoint[2 * e0 + 1];
    out->eye_x[1] = best->keypoint[2 * e1]; out->eye_y[1] = best->keypoint[2 * e1 + 1];
    out->nose_x = best->keypoint[2 * idx[2]]; out->nose_y = best->keypoint[2 * idx[2] + 1];   // третья сверху
    return 1;
}

#define EYE_H 24
#define EYE_W 40
extern "C" int vision_eye_open(const uint8_t *yuv, int w, int h, int cx, int cy, int ew, int eh, float *p_open)
{
    if (!s_eye) return 0;
    int x0 = (cx - ew / 2) & ~1, y0 = cy - eh / 2;     // x чётный — пара Y0 U Y1 V не рвётся
    if (x0 < 0 || y0 < 0 || x0 + ew > w || y0 + eh > h || ew < 8 || eh < 5) return 0;

    // прямоугольник глаза → 24x40 RGB (усреднение по ячейкам), вход NHWC 0..1
    const float k = DL_RESCALE(s_eye_in->exponent);
    const bool i16 = s_eye_in->dtype == dl::DATA_TYPE_INT16;
    int16_t *in16 = (int16_t *)s_eye_in->data;
    int8_t  *in8  = (int8_t *)s_eye_in->data;
    int o = 0;
    for (int oy = 0; oy < EYE_H; oy++) {
        int sy0 = y0 + oy * eh / EYE_H, sy1 = y0 + (oy + 1) * eh / EYE_H;
        if (sy1 <= sy0) sy1 = sy0 + 1;
        for (int ox = 0; ox < EYE_W; ox++) {
            int sx0 = x0 + ox * ew / EYE_W, sx1 = x0 + (ox + 1) * ew / EYE_W;
            if (sx1 <= sx0) sx1 = sx0 + 1;
            int r = 0, g = 0, b = 0, n = 0;
            for (int y = sy0; y < sy1; y++)
                for (int x = sx0; x < sx1; x++) {
                    const uint8_t *q = yuv + (y * w + (x & ~1)) * 2;     // Y0 U Y1 V
                    int pr, pg, pb;
                    yuv_rgb(q[(x & 1) * 2], q[1], q[3], &pr, &pg, &pb);
                    r += pr; g += pg; b += pb;
                    n++;
                }
            float rgb[3] = { r / (255.0f * n), g / (255.0f * n), b / (255.0f * n) };
            for (int ch = 0; ch < 3; ch++, o++) {
                if (i16) in16[o] = dl::quantize<int16_t>(rgb[ch], k);
                else     in8[o]  = dl::quantize<int8_t>(rgb[ch], k);
            }
        }
    }
    s_eye->run();
    float p = s_eye_out->dtype == dl::DATA_TYPE_INT16
            ? dl::dequantize(((const int16_t *)s_eye_out->data)[0], DL_SCALE(s_eye_out->exponent))
            : dl::dequantize(((const int8_t *)s_eye_out->data)[0], DL_SCALE(s_eye_out->exponent));
    if (p_open) *p_open = p;     // модель сама отдаёт вероятность "открыт" (сигмоида внутри)
    return p >= 0.5f;
}

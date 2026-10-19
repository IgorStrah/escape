// Распознавание для «Замирания рун» на OpenCV (espressif/opencv 4.10).
//   - движение: разница соседних кадров (как в примере Espressif motion_detection):
//     absdiff → размытие → порог → erode/dilate → доля "движущихся" пикселей, %;
//   - люди: нейросеть Espressif ESP-DL pedestrian_detect (pico, ~130 мс на S3).
//     OpenCV HOG на S3 тратил 5 с на кадр — для игры не годится.
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "pedestrian_detect.hpp"
#include "vision.h"

using namespace cv;

static Mat           s_prev;
static PedestrianDetect *s_det = nullptr;

extern "C" void vision_init(void)
{
    s_det = new PedestrianDetect();
}

extern "C" float vision_motion(const uint8_t *gray, int w, int h, int pixel_thr)
{
    Mat cur(h, w, CV_8UC1, (void *)gray);
    Mat blurred;
    GaussianBlur(cur, blurred, Size(5, 5), 0);
    if (s_prev.empty() || s_prev.cols != w || s_prev.rows != h) {
        s_prev = blurred.clone();
        return 0;
    }
    Mat diff, mask;
    absdiff(blurred, s_prev, diff);
    threshold(diff, mask, pixel_thr, 255, THRESH_BINARY);
    Mat k = getStructuringElement(MORPH_ELLIPSE, Size(3, 3));
    erode(mask, mask, k);                       // шум матрицы — одиночные точки
    dilate(mask, mask, k);
    blurred.copyTo(s_prev);
    return 100.0f * (float)countNonZero(mask) / (float)(w * h);
}

extern "C" int vision_people(const uint8_t *rgb565, int w, int h, vision_rect_t *out, int max_out)
{
    if (!s_det) return 0;
    dl::image::img_t img = {};
    img.data     = (void *)rgb565;
    img.width    = (uint16_t)w;
    img.height   = (uint16_t)h;
    img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;
    std::list<dl::detect::result_t> &res = s_det->run(img);
    int n = 0;
    for (const auto &r : res) {
        if (n >= max_out) break;
        out[n].x = r.box[0];
        out[n].y = r.box[1];
        out[n].w = r.box[2] - r.box[0];
        out[n].h = r.box[3] - r.box[1];
        n++;
    }
    return (int)res.size();
}

// Распознавание для «Замирания рун» на OpenCV (espressif/opencv 4.10).
//   - движение: разница соседних кадров (как в примере Espressif motion_detection):
//     absdiff → размытие → порог → erode/dilate → доля "движущихся" пикселей, %;
//   - люди: HOGDescriptor с детектором людей по умолчанию (пример people_detection).
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include "vision.h"

using namespace cv;

static Mat           s_prev;
static HOGDescriptor *s_hog = nullptr;

extern "C" void vision_init(void)
{
    s_hog = new HOGDescriptor();
    s_hog->setSVMDetector(HOGDescriptor::getDefaultPeopleDetector());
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

extern "C" int vision_people(const uint8_t *gray, int w, int h, vision_rect_t *out, int max_out)
{
    if (!s_hog) return 0;
    Mat img(h, w, CV_8UC1, (void *)gray);
    std::vector<Rect> found;
    // окно 64x128: человек в кадре должен быть не ниже ~128 пикселей
    s_hog->detectMultiScale(img, found, 0, Size(8, 8), Size(), 1.05, 2, false);
    int n = 0;
    for (const Rect &r : found) {
        if (n >= max_out) break;
        out[n].x = r.x; out[n].y = r.y; out[n].w = r.width; out[n].h = r.height;
        n++;
    }
    return (int)found.size();
}

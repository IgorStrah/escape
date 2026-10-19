// «Посмотри времени в глаза»: лицо + открыты ли глаза.
//   - лицо и 5 точек (глаза, нос, уголки рта): нейросеть Espressif ESP-DL human_face_detect
//     (msr+mnp, ~35 мс на S3). Глаза = две верхние точки из пяти — не зависим от порядка точек;
//   - открыт ли глаз: OpenCV, каскад Хаара haarcascade_eye в небольшой области вокруг глаза.
//     Каскад находит только ОТКРЫТЫЙ глаз — пропал глаз = моргнул.
#include <vector>
#include <algorithm>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include "human_face_detect.hpp"
#include "esp_jpeg_dec.h"
#include "esp_log.h"
#include "vision.h"

using namespace cv;

extern const char eye_xml_start[] asm("_binary_haarcascade_eye_xml_start");

static HumanFaceDetect   *s_face = nullptr;
static CascadeClassifier  s_eye;
static bool               s_eye_ok = false;

// Быстрая распаковка JPEG (esp_new_jpeg, оптимизирована под S3) прямо в out (RGB565, младший байт первым).
// out — выровнен на 16 байт, размер w*h*2.
extern "C" int vision_decode(const uint8_t *jpg, size_t len, uint8_t *out, int w, int h)
{
    jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
    cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
    jpeg_dec_handle_t dec = NULL;
    if (jpeg_dec_open(&cfg, &dec) != JPEG_ERR_OK) return 0;
    jpeg_dec_io_t io = {};
    io.inbuf     = (uint8_t *)jpg;
    io.inbuf_len = len;
    jpeg_dec_header_info_t info = {};
    int ok = jpeg_dec_parse_header(dec, &io, &info) == JPEG_ERR_OK && info.width == w && info.height == h;
    if (ok) {
        io.outbuf = out;
        ok = jpeg_dec_process(dec, &io) == JPEG_ERR_OK;
    }
    jpeg_dec_close(dec);
    return ok;
}

extern "C" void vision_init(void)
{
    s_face = new HumanFaceDetect();
    FileStorage fs(std::string(eye_xml_start), FileStorage::READ | FileStorage::MEMORY);
    s_eye_ok = s_eye.read(fs.getFirstTopLevelNode());
    ESP_LOGI("vision", "каскад глаза %s", s_eye_ok ? "загружен" : "НЕ загружен");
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
    return 1;
}

extern "C" int vision_eye_open(const uint8_t *gray, int w, int h, int cx, int cy, int size, vision_rect_t *found)
{
    if (!s_eye_ok) return 0;
    Rect roi(cx - size / 2, cy - size / 2, size, size);
    roi &= Rect(0, 0, w, h);
    if (roi.width < 12 || roi.height < 12) return 0;
    Mat frame(h, w, CV_8UC1, (void *)gray);
    Mat patch = frame(roi), eq;
    equalizeHist(patch, eq);                    // ровнее к свету
    std::vector<Rect> eyes;
    int min_side = std::max(8, size / 4);
    s_eye.detectMultiScale(eq, eyes, 1.1, 2, 0, Size(min_side, min_side), Size(size, size));
    if (eyes.empty()) return 0;
    if (found) {
        found->x = roi.x + eyes[0].x; found->y = roi.y + eyes[0].y;
        found->w = eyes[0].width;     found->h = eyes[0].height;
    }
    return 1;
}

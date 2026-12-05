#include "motion.h"
#include "imu.h"
#include "settings.h"
#include "feedback.h"
#include "spells.h"
#include "battery.h"
#include <math.h>
#include <atomic>

namespace motion {

struct V3 { float x, y, z; };
static inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float len(const V3& a) { return sqrtf(dot(a, a)); }

static const float DEG2RAD = 0.01745329252f;
static const float DT = SAMPLE_MS / 1000.0f;
static float    s_dt = DT;          // реальный шаг между опросами (Wi-Fi может задержать задачу)
static uint16_t s_gapCap = 0;       // самый большой пропуск за жест, мс
static volatile uint16_t s_gapWin = 0, s_gapLast = 0;   // за последние 2 с — для диагностики

// ---- состояние фильтра ----
static float q0 = 1, q1 = 0, q2 = 0, q3 = 0;   // тело → мир
static V3    s_bias = {0, 0, 0};
static V3    s_accLP = {0, 0, 1};
static V3    s_gLP = {0, 0, 0};
static uint16_t s_steadyCnt = 0;
static V3    s_gRaw = {0, 0, 0}, s_aRaw = {0, 0, 1};
static float s_gyroMag = 0;
static uint32_t s_samples = 0, s_err = 0;
static bool  s_imuOk = false;
static TaskHandle_t s_task = nullptr;
static float s_rate = 0;

// ---- жест ----
struct Sample { float d[3]; float l[3]; float tw; };
static Sample s_ring[PREROLL_MAX];
static uint16_t s_ringPos = 0, s_ringFill = 0;
static Sample s_cap[CAP_MAX];
static uint16_t s_winMs = 2500;   // окно записи на эту попытку (самый длинный эталон +%)
static uint16_t s_capN = 0;
static volatile State s_state = S_IDLE;
static uint16_t s_cnt = 0;          // счётчик отсчётов в состоянии
static uint16_t s_stillCnt = 0, s_endCnt = 0;
static bool     s_needMotion = false;
// дрожание за время замера: лежит на столе ~0,3 °/с, замершая рука ~6 °/с
static const uint16_t TREMOR_SKIP = 100 / SAMPLE_MS;   // пропустить начало покоя
static const uint16_t TREMOR_MIN  = 100 / SAMPLE_MS;   // и мерить хотя бы 100 мс
static float    s_trSum[3], s_trSq[3];
static uint16_t s_trN = 0;
static float    s_tremor = 0;
static uint16_t s_rev = 0;
static bool     s_haveStrong = false;
static V3       s_lastStrong;

static Attempt  s_att;
static std::atomic<bool> s_pending(false);
static uint32_t s_attSeq = 0;

// ---- живой поток ----
static const int LIVE_N = 128;
static Live     s_live[LIVE_N];
static volatile uint32_t s_liveSeq = 0;

static V3 rotate(const V3& v) {
  float r00 = 1 - 2 * (q2 * q2 + q3 * q3), r01 = 2 * (q1 * q2 - q0 * q3), r02 = 2 * (q1 * q3 + q0 * q2);
  float r10 = 2 * (q1 * q2 + q0 * q3), r11 = 1 - 2 * (q1 * q1 + q3 * q3), r12 = 2 * (q2 * q3 - q0 * q1);
  float r20 = 2 * (q1 * q3 - q0 * q2), r21 = 2 * (q2 * q3 + q0 * q1), r22 = 1 - 2 * (q1 * q1 + q2 * q2);
  return { r00 * v.x + r01 * v.y + r02 * v.z,
           r10 * v.x + r11 * v.y + r12 * v.z,
           r20 * v.x + r21 * v.y + r22 * v.z };
}

// Mahony без интегральной части. Коррекция по акселерометру только когда |a|≈1g:
// во время жеста ориентация идёт по гироскопу (за 2–3 с он не уплывает).
static void mahony(float gx, float gy, float gz, V3 a, bool useAcc, float kp) {
  if (useAcc) {
    float n = len(a);
    if (n > 0.01f) {
      a.x /= n; a.y /= n; a.z /= n;
      float vx = q1 * q3 - q0 * q2;
      float vy = q0 * q1 + q2 * q3;
      float vz = q0 * q0 - 0.5f + q3 * q3;
      float ex = a.y * vz - a.z * vy;
      float ey = a.z * vx - a.x * vz;
      float ez = a.x * vy - a.y * vx;
      gx += 2 * kp * ex; gy += 2 * kp * ey; gz += 2 * kp * ez;
    }
  }
  gx *= 0.5f * s_dt; gy *= 0.5f * s_dt; gz *= 0.5f * s_dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += (qa * gx + qc * gz - q3 * gy);
  q2 += (qa * gy - qb * gz + q3 * gx);
  q3 += (qa * gz + qb * gy - qc * gx);
  float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= n; q1 /= n; q2 /= n; q3 /= n;
}

static inline int16_t clamp16(float v) {
  if (v > 32000) return 32000;
  if (v < -32000) return -32000;
  return (int16_t)lrintf(v);
}

static uint8_t s_byWindow = 0;

static void finalize(uint8_t pre) {
  uint16_t n = s_capN;
  float dur = n * SAMPLE_MS;
  float revHz = dur > 0 ? s_rev * 1000.f / dur : 0;
  // Дёрнул и сразу замер — передумал (отмена). Окно не обрывает «коротко»: значит, вёл дальше.
  if (pre == PRE_OK && dur < cfg.minMs) pre = PRE_SHORT;
  if (pre == PRE_OK && cfg.shakeRevX10 && revHz * 10 > cfg.shakeRevX10) pre = PRE_SHAKE;

  if (s_pending.load()) return;   // прошлую попытку ещё не забрали — эту теряем
  if (n < 2) return;

  // «вперёд» = куда смотрел кончик в начале (по горизонтали); если кончик был вертикален — без поворота
  float h = 0;
  float hx = s_cap[0].d[0], hy = s_cap[0].d[1];
  if (hx * hx + hy * hy > 0.35f * 0.35f) h = atan2f(hy, hx);
  float c = cosf(-h), s = sinf(-h);

  // проворот — накопленный от начала
  float tw = 0;
  for (uint16_t i = 0; i < n; i++) { tw += s_cap[i].tw; s_cap[i].tw = tw; }

  Attempt& A = s_att;
  A.seq = ++s_attSeq;
  A.durMs = (uint16_t)dur;
  A.nRaw = n;
  A.pre = pre;
  A.revHz = revHz;
  A.gapMs = s_gapCap;
  A.byWindow = s_byWindow;
  for (int k = 0; k < N_PTS; k++) {
    float pos = (float)k * (n - 1) / (N_PTS - 1);
    int i = (int)pos;
    if (i >= n - 1) i = n - 2;
    float f = pos - i;
    const Sample& u = s_cap[i];
    const Sample& w = s_cap[i + 1];
    float dx = u.d[0] + (w.d[0] - u.d[0]) * f, dy = u.d[1] + (w.d[1] - u.d[1]) * f, dz = u.d[2] + (w.d[2] - u.d[2]) * f;
    float lx = u.l[0] + (w.l[0] - u.l[0]) * f, ly = u.l[1] + (w.l[1] - u.l[1]) * f, lz = u.l[2] + (w.l[2] - u.l[2]) * f;
    float t  = u.tw + (w.tw - u.tw) * f;
    A.pts[k][0] = clamp16((c * dx - s * dy) * 1000);
    A.pts[k][1] = clamp16((s * dx + c * dy) * 1000);
    A.pts[k][2] = clamp16(dz * 1000);
    A.pts[k][3] = clamp16((c * lx - s * ly) * 1000);
    A.pts[k][4] = clamp16((s * lx + c * ly) * 1000);
    A.pts[k][5] = clamp16(lz * 1000);
    A.pts[k][6] = clamp16(t * 5);
  }
  // вся запись с шагом RAW_STEP_MS — для сравнения с открытым концом
  const int STEP = RAW_STEP_MS / SAMPLE_MS;
  uint16_t m = 0;
  for (uint16_t i = 0; i < n && m < RAW_MAX; i += STEP, m++) {
    const Sample& u = s_cap[i];
    A.raw[m][0] = clamp16((c * u.d[0] - s * u.d[1]) * 1000);
    A.raw[m][1] = clamp16((s * u.d[0] + c * u.d[1]) * 1000);
    A.raw[m][2] = clamp16(u.d[2] * 1000);
    A.raw[m][3] = clamp16((c * u.l[0] - s * u.l[1]) * 1000);
    A.raw[m][4] = clamp16((s * u.l[0] + c * u.l[1]) * 1000);
    A.raw[m][5] = clamp16(u.l[2] * 1000);
    A.raw[m][6] = clamp16(u.tw * 5);
  }
  A.nRaw10 = m;
  s_pending.store(true);
}

static void toState(State st) {
  s_state = st;
  s_cnt = 0;
}

static void segment(const Sample& smp, const V3& g, float gm, float linMag, bool still) {
  s_ring[s_ringPos] = smp;
  s_ringPos = (s_ringPos + 1) % PREROLL_MAX;
  if (s_ringFill < PREROLL_MAX) s_ringFill++;

  s_stillCnt = still ? s_stillCnt + 1 : 0;
  s_cnt++;

  switch (s_state) {
    case S_IDLE:
      if (s_needMotion && gm > cfg.stillDps * 2) s_needMotion = false;
      if (!s_needMotion && s_stillCnt * SAMPLE_MS >= cfg.stillMs && (!cfg.restDpsX10 || s_trN >= TREMOR_MIN)) {
        if (cfg.restDpsX10 && s_tremor * 10 < cfg.restDpsX10) {
          s_needMotion = true;        // лежит — не будим, пока не возьмут в руку
          break;
        }
        toState(S_ARMED);
        feedback::vibroReady();
      }
      break;

    case S_ARMED:
      // пока дрожит вибро «готов» (и чуть после), тряска от мотора — не начало жеста
      if (feedback::vibroBusy()) { s_cnt = 0; break; }
      // Мотор трясёт акселерометр до 10 g (замер в руке 2026-12-04), а гироскоп — до ~36 °/с.
      // Пока он крутится, начало жеста — только по гироскопу.
      if (gm > cfg.startDps || (!feedback::vibroRunning() && linMag * 1000 > cfg.startMg)) {
        uint16_t pre = min<uint16_t>(cfg.prerollMs / SAMPLE_MS, s_ringFill);
        if (pre > PREROLL_MAX - 1) pre = PREROLL_MAX - 1;
        s_capN = 0;
        for (int i = pre; i >= 1; i--) {
          s_cap[s_capN++] = s_ring[(s_ringPos + PREROLL_MAX - i) % PREROLL_MAX];
        }
        s_rev = 0; s_haveStrong = false; s_endCnt = 0; s_gapCap = 0;
        s_winMs = spells::windowMs();
        feedback::vibroStopWait();
        toState(S_CAPTURE);
      } else if (s_cnt * SAMPLE_MS > cfg.armMs) {
        s_needMotion = true;          // держал и не колдовал — не будим снова, пока не шевельнёт
        feedback::vibroStopWait();
        toState(S_IDLE);
      }
      break;

    case S_CAPTURE: {
      if (s_capN < CAP_MAX) s_cap[s_capN++] = smp;

      // развороты вращения — признак тряски
      if (gm > 100) {
        if (s_haveStrong && dot(g, s_lastStrong) < 0) s_rev++;
        s_lastStrong = g; s_haveStrong = true;
      }

      bool calm = gm < cfg.endDps && linMag * 1000 < cfg.endAccMg;   // «замер после» — с небольшим дрейфом руки
      s_endCnt = calm ? s_endCnt + 1 : 0;
      if (s_endCnt * SAMPLE_MS >= cfg.endStillMs) {
        s_capN = s_capN > s_endCnt ? s_capN - s_endCnt : 0;   // хвост покоя не нужен
        s_byWindow = 0;
        finalize(PRE_OK);
        toState(S_COOL);
      } else if (s_capN * SAMPLE_MS >= s_winMs + cfg.prerollMs || s_capN >= CAP_MAX) {
        // Окно кончилось: после заклинания палочку повели дальше (навели на предмет) — это уже не жест.
        s_byWindow = 1;
        finalize(PRE_OK);
        s_needMotion = true;          // следующий «готов» — только после нового движения и замирания
        toState(S_COOL);
      }
      break;
    }

    case S_COOL:
      if (s_cnt * SAMPLE_MS >= cfg.cooldownMs) {
        s_stillCnt = 0;
        toState(S_IDLE);
      }
      break;
  }
}

static void process(const float graw[3], const float araw[3]) {
  s_gRaw = {graw[0], graw[1], graw[2]};
  s_aRaw = {araw[0], araw[1], araw[2]};
  V3 g = {graw[0] - s_bias.x, graw[1] - s_bias.y, graw[2] - s_bias.z};
  V3 a = s_aRaw;
  float gm = len(g), am = len(a);
  s_gyroMag = gm;

  bool accCalm = fabsf(am - 1.f) * 1000 < cfg.stillAccMg;
  bool still = accCalm && gm < cfg.stillDps;

  // Дрожание — СКО сырого гироскопа за отрезок покоя, от смещения нуля не зависит.
  // Первые 100 мс покоя пропускаем: там «оседание» после того как положили / после вибро,
  // на столе оно давало 6–10 °/с вместо 0,3 и палочка будила сама себя.
  if (!still) s_trN = 0;
  else if (s_stillCnt >= TREMOR_SKIP) {
    if (s_trN == 0 || s_trN >= 2000) { s_trN = 0; for (int i = 0; i < 3; i++) { s_trSum[i] = 0; s_trSq[i] = 0; } }
    s_trN++;
    float v = 0;
    for (int i = 0; i < 3; i++) {
      s_trSum[i] += graw[i]; s_trSq[i] += graw[i] * graw[i];
      float m = s_trSum[i] / s_trN;
      float d = s_trSq[i] / s_trN - m * m;
      if (d > 0) v += d;
    }
    s_tremor = sqrtf(v);
  }

  // Смещение нуля гироскопа (у LSM6DS3 до ±10 °/с): подстраиваем, когда сырые показания
  // стабильны (палочка лежит) — по разбросу, а не по величине, иначе большое смещение не поймать.
  s_gLP.x += 0.05f * (graw[0] - s_gLP.x);
  s_gLP.y += 0.05f * (graw[1] - s_gLP.y);
  s_gLP.z += 0.05f * (graw[2] - s_gLP.z);
  bool steady = fabsf(graw[0] - s_gLP.x) < 3.f && fabsf(graw[1] - s_gLP.y) < 3.f && fabsf(graw[2] - s_gLP.z) < 3.f;
  s_steadyCnt = (steady && accCalm) ? s_steadyCnt + 1 : 0;
  if (s_steadyCnt > 100) {                         // 0,5 с без движения
    float k = s_samples < 1000 ? 0.02f : 0.002f;   // первые 5 с — быстро
    s_bias.x += k * (s_gLP.x - s_bias.x);
    s_bias.y += k * (s_gLP.y - s_bias.y);
    s_bias.z += k * (s_gLP.z - s_bias.z);
  }
  s_accLP.x += 0.05f * (a.x - s_accLP.x);
  s_accLP.y += 0.05f * (a.y - s_accLP.y);
  s_accLP.z += 0.05f * (a.z - s_accLP.z);

  float kp = s_samples < 400 ? 10.f : 1.f;   // первые 2 с — быстро сойтись
  mahony(g.x * DEG2RAD, g.y * DEG2RAD, g.z * DEG2RAD, a, fabsf(am - 1.f) < 0.15f, kp);

  V3 L = {cfg.axis[0], cfg.axis[1], cfg.axis[2]};
  float ln = len(L);
  if (ln < 0.1f) { L = {1, 0, 0}; ln = 1; }
  L.x /= ln; L.y /= ln; L.z /= ln;

  V3 d = rotate(L);
  V3 l = rotate(a); l.z -= 1.f;
  float linMag = len(l);

  Sample smp = {{d.x, d.y, d.z}, {l.x, l.y, l.z}, dot(g, L) * s_dt};
  segment(smp, g, gm, linMag, still);

  if ((s_samples & 3) == 0) {
    uint32_t sq = s_liveSeq + 1;
    Live& lv = s_live[sq % LIVE_N];
    lv.seq = sq;
    lv.d[0] = clamp16(d.x * 1000); lv.d[1] = clamp16(d.y * 1000); lv.d[2] = clamp16(d.z * 1000);
    lv.gyro = (uint16_t)min(gm, 60000.f);
    lv.st = s_state;
    s_liveSeq = sq;
  }
  s_samples++;
}

static void task(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t t0 = millis(), n0 = 0;
  uint32_t prevUs = micros();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS));
    uint32_t nowUs = micros();
    uint32_t dUs = nowUs - prevUs;
    prevUs = nowUs;
    uint16_t dMs = (uint16_t)min<uint32_t>((dUs + 500) / 1000, 60000);
    s_dt = constrain(dUs * 1e-6f, 0.001f, 0.05f);
    if (dMs > s_gapWin) s_gapWin = dMs;
    if (s_state == S_CAPTURE && dMs > s_gapCap) s_gapCap = dMs;
    float g[3], a[3];
    if (s_imuOk && imu::read(g, a)) process(g, a);
    else s_err++;
    feedback::tick(dMs ? dMs : 1);
    if (millis() - t0 >= 2000) {
      s_rate = (s_samples - n0) * 1000.f / (millis() - t0);
      s_gapLast = s_gapWin; s_gapWin = 0;
      t0 = millis(); n0 = s_samples;
      battery::poll();   // весь I2C — в этой задаче
    }
  }
}

bool begin() {
  s_imuOk = imu::begin();
  battery::begin();
  xTaskCreate(task, "motion", 6144, nullptr, 5, &s_task);
  return s_imuOk;
}

void pause(bool p) {
  if (!s_task) return;
  if (p) { vTaskSuspend(s_task); ledcWrite(PIN_VIBRO, 0); }
  else vTaskResume(s_task);
}

bool  imuOk() { return s_imuOk; }
State state() { return s_state; }

bool takeAttempt(Attempt& out) {
  if (!s_pending.load()) return false;
  out = s_att;
  s_pending.store(false);
  return true;
}

int liveSince(uint32_t seq, Live* out, int maxN) {
  uint32_t top = s_liveSeq;
  if (top - seq > (uint32_t)(LIVE_N - 8)) seq = top - (LIVE_N - 8);
  int n = 0;
  for (uint32_t s = seq + 1; s <= top && n < maxN; s++) out[n++] = s_live[s % LIVE_N];
  return n;
}

void raw(float g[3], float a[3]) {
  g[0] = s_gRaw.x; g[1] = s_gRaw.y; g[2] = s_gRaw.z;
  a[0] = s_aRaw.x; a[1] = s_aRaw.y; a[2] = s_aRaw.z;
}
float gyroMag() { return s_gyroMag; }
void  biasDps(float b[3]) { b[0] = s_bias.x; b[1] = s_bias.y; b[2] = s_bias.z; }
uint16_t gapMs() { return s_gapLast; }
float tremorDps() { return s_tremor; }
float rateHz() { return s_rate; }
uint32_t errors() { return s_err; }

bool calibrateUp() {
  if (s_gyroMag > cfg.stillDps) return false;
  float n = len(s_accLP);
  if (fabsf(n - 1.f) > 0.15f) return false;
  cfg.axis[0] = s_accLP.x / n;
  cfg.axis[1] = s_accLP.y / n;
  cfg.axis[2] = s_accLP.z / n;
  return true;
}

}

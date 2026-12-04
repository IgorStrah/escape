#include "settings.h"
#include <Preferences.h>
#include <WebServer.h>
#include <math.h>

Settings cfg;

static const uint32_t MAGIC = 0x57414E02;  // 'WAN' v1

static void defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = MAGIC;
  cfg.wandNo = 1;
  strlcpy(cfg.ssid, "weasgley", sizeof(cfg.ssid));
  strlcpy(cfg.pass, "weasgley123", sizeof(cfg.pass));
  cfg.wifiOffAfterCast = 0;
  cfg.wifiSleep = 1;
  cfg.irInTraining = 0;
  cfg.txQdBm = 78;   // 19,5 дБм (полная). Обрывы OTA 2026-12-04 были от отпаявшегося аккумулятора, не от мощности

  cfg.rdyLevel = 45; cfg.rdyRiseMs = 40; cfg.rdyHoldMs = 0; cfg.rdyFallMs = 500;   // «готов»: много → мало (спад в waitLevel)
  cfg.okLevel = 90; cfg.okRiseMs = 400;   // удалось: мало → много, 0 → 90% за 400 мс и стоп

  cfg.stillDps = 40;  cfg.stillAccMg = 200; cfg.stillMs = 250; cfg.armMs = 4000;
  cfg.startDps = 120; cfg.startMg = 600;    cfg.prerollMs = 100;
  cfg.endDps = 40;    cfg.endStillMs = 150;
  cfg.minMs = 400;    cfg.maxMs = 2500;     cfg.shakeRevX10 = 40; cfg.cooldownMs = 800;

  cfg.wDir = 16; cfg.wAcc = 4; cfg.wTwist = 8;
  cfg.bandPct = 25; cfg.marginPct = 85; cfg.defThr = 400;

  cfg.lumosSec = 30; cfg.lumR = 255; cfg.lumG = 230; cfg.lumB = 180;

  cfg.irRepeat = 2; cfg.irGapMs = 250; cfg.irKHz = 36;   // как у старой палочки — приёмники Tiny_ir_*

  cfg.axis[0] = 1; cfg.axis[1] = 0; cfg.axis[2] = 0;

  cfg.waitLevel = 20;     // замер 2026-12-04: в руке 25% трясёт ≤15 °/с (жест начинается со 120); 20% мотор почти не крутит
  cfg.restDpsX10 = 15;    // замер: лежит 0,2–0,4 °/с, замершая рука 5,8 °/с
}

void settingsLoad() {
  defaults();
  Preferences p;
  p.begin("wand", true);
  Settings tmp;
  size_t n = p.getBytes("cfg", &tmp, sizeof(tmp));
  p.end();
  // Блоб старой версии короче (новые поля дописаны в конец) — берём что есть, остальное по умолчанию.
  if (n >= offsetof(Settings, waitLevel) && n <= sizeof(tmp) && tmp.magic == MAGIC) memcpy(&cfg, &tmp, n);
  if (cfg.wandNo < 1 || cfg.wandNo > 10) cfg.wandNo = 1;
}

void settingsSave() {
  Preferences p;
  p.begin("wand", false);
  p.putBytes("cfg", &cfg, sizeof(cfg));
  p.end();
}

// ---- таблица полей для веб-морды ----
enum FType : uint8_t { T_U8, T_U16, T_STR };
struct Field { const char* key; FType t; void* p; uint16_t lo, hi; };

static const Field FIELDS[] = {
  {"wandNo", T_U8, &cfg.wandNo, 1, 10},
  {"ssid", T_STR, cfg.ssid, 0, sizeof(cfg.ssid)},
  {"pass", T_STR, cfg.pass, 0, sizeof(cfg.pass)},
  {"wifiOffAfterCast", T_U8, &cfg.wifiOffAfterCast, 0, 1},
  {"wifiSleep", T_U8, &cfg.wifiSleep, 0, 1},
  {"irInTraining", T_U8, &cfg.irInTraining, 0, 1},
  {"txQdBm", T_U8, &cfg.txQdBm, 8, 84},
  {"rdyLevel", T_U8, &cfg.rdyLevel, 0, 100},
  {"rdyRiseMs", T_U16, &cfg.rdyRiseMs, 0, 2000},
  {"rdyHoldMs", T_U16, &cfg.rdyHoldMs, 0, 3000},
  {"rdyFallMs", T_U16, &cfg.rdyFallMs, 0, 2000},
  {"okLevel", T_U8, &cfg.okLevel, 0, 100},
  {"okRiseMs", T_U16, &cfg.okRiseMs, 0, 2000},
  {"stillDps", T_U16, &cfg.stillDps, 1, 200},
  {"stillAccMg", T_U16, &cfg.stillAccMg, 10, 1000},
  {"stillMs", T_U16, &cfg.stillMs, 50, 5000},
  {"armMs", T_U16, &cfg.armMs, 500, 20000},
  {"startDps", T_U16, &cfg.startDps, 10, 2000},
  {"startMg", T_U16, &cfg.startMg, 50, 8000},
  {"prerollMs", T_U16, &cfg.prerollMs, 0, 300},
  {"endDps", T_U16, &cfg.endDps, 5, 500},
  {"endStillMs", T_U16, &cfg.endStillMs, 20, 2000},
  {"minMs", T_U16, &cfg.minMs, 100, 3000},
  {"maxMs", T_U16, &cfg.maxMs, 300, 3000},
  {"shakeRevX10", T_U16, &cfg.shakeRevX10, 0, 300},
  {"cooldownMs", T_U16, &cfg.cooldownMs, 0, 5000},
  {"wDir", T_U8, &cfg.wDir, 0, 64},
  {"wAcc", T_U8, &cfg.wAcc, 0, 64},
  {"wTwist", T_U8, &cfg.wTwist, 0, 64},
  {"bandPct", T_U8, &cfg.bandPct, 5, 100},
  {"marginPct", T_U8, &cfg.marginPct, 10, 100},
  {"defThr", T_U16, &cfg.defThr, 1, 60000},
  {"lumosSec", T_U16, &cfg.lumosSec, 1, 3600},
  {"lumR", T_U8, &cfg.lumR, 0, 255},
  {"lumG", T_U8, &cfg.lumG, 0, 255},
  {"lumB", T_U8, &cfg.lumB, 0, 255},
  {"irRepeat", T_U8, &cfg.irRepeat, 1, 5},
  {"irGapMs", T_U16, &cfg.irGapMs, 20, 2000},
  {"irKHz", T_U8, &cfg.irKHz, 30, 56},
  {"waitLevel", T_U8, &cfg.waitLevel, 0, 100},
  {"restDpsX10", T_U16, &cfg.restDpsX10, 0, 500},
};

static void jsonStr(String& o, const char* s) {
  o += '"';
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') o += '\\';
    if ((uint8_t)*s < 0x20) continue;
    o += *s;
  }
  o += '"';
}

String settingsJson() {
  String o = "{";
  for (const Field& f : FIELDS) {
    o += '"'; o += f.key; o += "\":";
    switch (f.t) {
      case T_U8:  o += *(uint8_t*)f.p; break;
      case T_U16: o += *(uint16_t*)f.p; break;
      case T_STR: jsonStr(o, (const char*)f.p); break;
    }
    o += ',';
  }
  o += "\"axis\":[" + String(cfg.axis[0], 3) + "," + String(cfg.axis[1], 3) + "," + String(cfg.axis[2], 3) + "]}";
  return o;
}

void settingsFromArgs(WebServer& srv) {
  for (const Field& f : FIELDS) {
    if (!srv.hasArg(f.key)) continue;
    String v = srv.arg(f.key);
    if (f.t == T_STR) { strlcpy((char*)f.p, v.c_str(), f.hi); continue; }
    long x = constrain(v.toInt(), (long)f.lo, (long)f.hi);
    if (f.t == T_U8) *(uint8_t*)f.p = (uint8_t)x;
    else             *(uint16_t*)f.p = (uint16_t)x;
  }
}

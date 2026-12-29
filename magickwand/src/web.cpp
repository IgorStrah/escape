#include "web.h"
#include "web_page.h"
#include "app.h"
#include "settings.h"
#include "net.h"
#include "diaglog.h"
#include "imu.h"
#include "battery.h"
#include "feedback.h"
#include "ir_tx.h"
#include <WebServer.h>
#include <LittleFS.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <WiFi.h>

namespace web {

static WebServer srv(80);
static File      s_upload;
static bool      s_otaOk = false;
static String    s_otaErr;

static void json(const String& s, int code = 200) {
  srv.sendHeader("Cache-Control", "no-store");
  srv.send(code, "application/json", s);
}
static void ok() { json("{\"ok\":1}"); }
static void fail(const char* msg) { json(String("{\"ok\":0,\"err\":\"") + msg + "\"}", 400); }

static int argInt(const char* k, int def = -1) { return srv.hasArg(k) ? srv.arg(k).toInt() : def; }

static void jstr(String& o, const char* s) {
  o += '"';
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') o += '\\';
    if ((uint8_t)*s < 0x20) continue;
    o += *s;
  }
  o += '"';
}

static void jscore(String& o, uint32_t v) { if (v == UINT32_MAX) o += "-1"; else o += v; }

static void jpts(String& o, const int16_t p[N_PTS][N_CH]) {
  o += '[';
  for (int i = 0; i < N_PTS; i++) {
    if (i) o += ',';
    o += '[';
    for (int c = 0; c < N_CH; c++) { if (c) o += ','; o += p[i][c]; }
    o += ']';
  }
  o += ']';
}

// ---------- состояние ----------
static void hState() {
  if (argInt("train", 0) == 1) app::markTraining();
  static const char* ST[] = {"idle", "armed", "capture", "cool"};
  static const char* NM[] = {"connecting", "sta", "ap", "off"};
  String o;
  o.reserve(400);
  o += "{\"name\":"; jstr(o, net::host().c_str());
  o += ",\"ver\":\"" FW_VERSION "\",\"wifi\":\""; o += NM[net::mode()];
  o += "\",\"ip\":\""; o += net::ip();
  o += "\",\"rssi\":"; o += net::rssi();
  o += ",\"heap\":"; o += ESP.getFreeHeap();
  o += ",\"up\":"; o += millis() / 1000;
  o += ",\"imu\":"; o += motion::imuOk() ? 1 : 0;
  o += ",\"st\":\""; o += ST[motion::state()];
  o += "\",\"seq\":"; o += app::hasLast ? app::last.seq : 0;
  o += ",\"lumos\":"; o += feedback::lumosOn() ? 1 : 0;
  o += ",\"otaPending\":"; o += net::otaPending() ? 1 : 0;
  o += ",\"train\":"; o += app::training() ? 1 : 0;
  o += ",\"wifiOff\":"; o += cfg.wifiOffAfterCast;
  o += ",\"bat\":"; o += battery::present() ? 1 : 0;
  o += ",\"batPct\":"; o += String(battery::percent(), 0);
  o += ",\"batV\":"; o += String(battery::volts(), 2);
  o += ",\"chg\":"; o += battery::charging() ? 1 : 0;
  o += ",\"batRate\":"; o += String(battery::ratePctH(), 1);
  o += ",\"batMin\":"; o += battery::minutesLeft();
  o += '}';
  json(o);
}

static void hLive() {
  uint32_t since = srv.hasArg("since") ? strtoul(srv.arg("since").c_str(), nullptr, 10) : 0;
  static motion::Live buf[64];
  int n = motion::liveSince(since, buf, 64);
  String o;
  o.reserve(64 + n * 36);
  o += "{\"seq\":"; o += n ? buf[n - 1].seq : since;
  o += ",\"p\":[";
  for (int i = 0; i < n; i++) {
    if (i) o += ',';
    o += '['; o += buf[i].d[0]; o += ','; o += buf[i].d[1]; o += ','; o += buf[i].d[2];
    o += ','; o += buf[i].gyro; o += ','; o += buf[i].st; o += ']';
  }
  o += "]}";
  json(o);
}

static void hAttempt() {
  if (!app::hasLast) { json("{\"seq\":0}"); return; }
  const motion::Attempt& a = app::last;
  const spells::Result& r = app::lastRes;
  String o;
  o.reserve(3600);
  o += "{\"seq\":"; o += a.seq;
  o += ",\"dur\":"; o += a.durMs;
  o += ",\"n\":"; o += a.nRaw;
  o += ",\"pre\":"; o += a.pre;
  o += ",\"rev\":"; o += String(a.revHz, 1);
  o += ",\"win\":"; o += a.byWindow;
  o += ",\"winMs\":"; o += spells::windowMs();
  o += ",\"train\":"; o += app::lastTraining ? 1 : 0;
  o += ",\"pts\":"; jpts(o, a.pts);
  o += ",\"res\":{\"spell\":"; o += r.spell;
  o += ",\"tpl\":"; o += r.tpl;
  o += ",\"score\":"; jscore(o, r.score);
  o += ",\"second\":"; o += r.second;
  o += ",\"secondScore\":"; jscore(o, r.secondScore);
  o += ",\"acc\":"; o += r.accepted;
  o += ",\"reason\":"; jstr(o, r.reason ? r.reason : "");
  o += ",\"us\":"; o += r.us;
  o += ",\"ang\":"; o += r.angDeg;
  { uint32_t t = r.spell >= 0 ? spells::threshold(r.spell) : 0; o += ",\"thr\":"; o += t == UINT32_MAX ? 0 : t; }   // 0 — без порога
  o += ",\"best\":[";
  for (int s = 0; s < MAX_SPELLS; s++) { if (s) o += ','; jscore(o, r.best[s]); }
  o += "],\"bestTpl\":[";
  for (int s = 0; s < MAX_SPELLS; s++) { if (s) o += ','; o += r.bestTpl[s]; }
  o += "]}}";
  json(o);
}

static void hHistory() {
  String o = "[";
  int n = min(app::histCount, app::HIST_N);
  for (int k = 0; k < n; k++) {
    const app::HistItem& h = app::hist[(app::histCount - 1 - k) % app::HIST_N];
    if (k) o += ',';
    o += "{\"seq\":"; o += h.seq;
    o += ",\"dur\":"; o += h.durMs;
    o += ",\"spell\":"; o += h.spell;
    o += ",\"score\":"; jscore(o, h.score);
    o += ",\"second\":"; o += h.second;
    o += ",\"secondScore\":"; jscore(o, h.secondScore);
    o += ",\"acc\":"; o += h.accepted;
    o += ",\"train\":"; o += h.training;
    o += ",\"reason\":"; jstr(o, h.reason ? h.reason : "");
    o += ",\"gap\":"; o += h.gapMs;
    o += ",\"net\":"; o += h.wifi;
    o += '}';
  }
  o += ']';
  json(o);
}

// ---------- заклинания ----------
static void hSpells() {
  String o;
  o.reserve(2500);
  o += "{\"defThr\":"; o += cfg.defThr;
  o += ",\"maxTpl\":" + String(MAX_TPL) + ",\"list\":[";
  for (int s = 0; s < MAX_SPELLS; s++) {
    const spells::Meta& m = spells::meta[s];
    if (s) o += ',';
    o += "{\"i\":"; o += s;
    o += ",\"name\":"; jstr(o, m.name);
    o += ",\"codes\":[";
    for (int c = 0; c < m.nCodes; c++) { if (c) o += ','; o += m.codes[c]; }
    o += "],\"thr\":"; o += m.thr;
    o += ",\"en\":"; o += m.enabled;
    o += ",\"lumos\":"; o += m.lumos;
    o += ",\"t\":[";
    for (int t = 0; t < MAX_TPL; t++) { if (t) o += ','; o += spells::tpl[s][t].used ? spells::tpl[s][t].durMs : 0; }
    o += "]}";
  }
  o += "]}";
  json(o);
}

static void hTpl() {
  int s = argInt("s"), t = argInt("t");
  if (s < 0 || s >= MAX_SPELLS || t < 0 || t >= MAX_TPL || !spells::tpl[s][t].used) { fail("нет эталона"); return; }
  String o;
  o.reserve(3200);
  o += "{\"dur\":"; o += spells::tpl[s][t].durMs;
  o += ",\"pts\":"; jpts(o, spells::tpl[s][t].pts);
  o += '}';
  json(o);
}

static void hSpellSave() {
  int s = argInt("s");
  if (s < 0 || s >= MAX_SPELLS) { fail("номер заклинания"); return; }
  spells::Meta& m = spells::meta[s];
  if (srv.hasArg("name")) strlcpy(m.name, srv.arg("name").c_str(), sizeof(m.name));
  if (srv.hasArg("thr")) m.thr = (uint16_t)constrain(srv.arg("thr").toInt(), 0, 60000);
  if (srv.hasArg("en")) m.enabled = srv.arg("en").toInt() ? 1 : 0;
  if (srv.hasArg("lumos")) m.lumos = (uint8_t)constrain(srv.arg("lumos").toInt(), 0, 2);
  if (srv.hasArg("codes")) {
    String c = srv.arg("codes");
    m.nCodes = 0;
    int i = 0;
    while (i < (int)c.length() && m.nCodes < MAX_CODES) {
      while (i < (int)c.length() && !isDigit(c[i])) i++;
      if (i >= (int)c.length()) break;
      uint32_t v = 0;
      while (i < (int)c.length() && isDigit(c[i])) v = v * 10 + (c[i++] - '0');
      m.codes[m.nCodes++] = v;
    }
  }
  spells::saveMeta();
  ok();
}

static void hRec() {
  int s = argInt("s"), t = argInt("t");
  if (!app::hasLast) { fail("нет попытки"); return; }
  if (app::last.pre != motion::PRE_OK) { fail("попытка отброшена (коротко/долго/тряска)"); return; }
  if (s < 0 || s >= MAX_SPELLS) { fail("номер заклинания"); return; }
  if (t >= 0) {
    if (!spells::replaceTemplate(s, t, app::last)) { fail("номер эталона"); return; }
  } else {
    t = spells::addTemplate(s, app::last);
    if (t < 0) { fail("эталоны заполнены — удали или замени"); return; }
  }
  json("{\"ok\":1,\"t\":" + String(t) + "}");
}

static void hDelTpl() {
  if (!spells::deleteTemplate(argInt("s"), argInt("t"))) { fail("номер"); return; }
  ok();
}

static void hClear() {
  int s = argInt("s");
  if (s < 0 || s >= MAX_SPELLS) { fail("номер"); return; }
  spells::clearSpell(s);
  ok();
}

static void writeClient(const uint8_t* p, size_t n, void*) { srv.sendContent((const char*)p, n); }

static void hExport() {
  srv.sendHeader("Access-Control-Allow-Origin", "*");
  srv.sendHeader("Content-Disposition", "attachment; filename=\"" + net::host() + "-spells.bin\"");
  srv.setContentLength(spells::exportSize());
  srv.send(200, "application/octet-stream", "");
  spells::exportTo(writeClient, nullptr);
}

static void hImportUpload() {
  HTTPUpload& u = srv.upload();
  if (u.status == UPLOAD_FILE_START) s_upload = LittleFS.open("/import.bin", "w");
  else if (u.status == UPLOAD_FILE_WRITE && s_upload) s_upload.write(u.buf, u.currentSize);
  else if (u.status == UPLOAD_FILE_END && s_upload) s_upload.close();
}

static void hImportDone() {
  if (spells::importFile("/import.bin")) ok();
  else fail("файл не подходит");
}

// ---------- настройки ----------
static void hSettingsGet() { json(settingsJson()); }

static void hSettingsSet() {
  uint8_t no = cfg.wandNo;
  String ssid = cfg.ssid, pass = cfg.pass;
  uint8_t sleep = cfg.wifiSleep;
  settingsFromArgs(srv);
  settingsSave();
  bool reboot = no != cfg.wandNo || ssid != cfg.ssid || pass != cfg.pass;
  if (sleep != cfg.wifiSleep && net::mode() == net::M_STA) WiFi.setSleep(cfg.wifiSleep ? true : false);
  json(String("{\"ok\":1,\"reboot\":") + (reboot ? 1 : 0) + "}");
}

static void hCalib() {
  if (!motion::calibrateUp()) { fail("держи неподвижно кончиком вверх"); return; }
  settingsSave();
  json("{\"ok\":1,\"axis\":[" + String(cfg.axis[0], 3) + "," + String(cfg.axis[1], 3) + "," + String(cfg.axis[2], 3) + "]}");
}

// ---------- самотест ----------
static void hDiag() {
  float g[3], a[3], b[3];
  motion::raw(g, a);
  motion::biasDps(b);
  String o;
  o.reserve(500);
  o += "{\"addr\":"; o += imu::addr();
  o += ",\"model\":"; jstr(o, imu::model());
  o += ",\"id\":"; o += imu::chipId();
  o += ",\"scan\":"; jstr(o, imu::scan().c_str());
  o += ",\"imu\":"; o += motion::imuOk() ? 1 : 0;
  o += ",\"rate\":"; o += String(motion::rateHz(), 1);
  o += ",\"gapMs\":"; o += motion::gapMs();
  o += ",\"tremor\":"; o += String(motion::tremorDps(), 2);
  o += ",\"err\":"; o += motion::errors();
  o += ",\"int\":"; o += imu::intCount();
  o += ",\"ms\":"; o += millis();
  o += ",\"tx\":"; o += (int)WiFi.getTxPower();
  o += ",\"rssi\":"; o += WiFi.RSSI();
  o += ",\"g\":[" + String(g[0], 1) + "," + String(g[1], 1) + "," + String(g[2], 1) + "]";
  o += ",\"a\":[" + String(a[0], 3) + "," + String(a[1], 3) + "," + String(a[2], 3) + "]";
  o += ",\"bias\":[" + String(b[0], 2) + "," + String(b[1], 2) + "," + String(b[2], 2) + "]";
  o += ",\"axis\":[" + String(cfg.axis[0], 3) + "," + String(cfg.axis[1], 3) + "," + String(cfg.axis[2], 3) + "]";
  o += '}';
  json(o);
}

static void hTest() {
  String w = srv.arg("what");
  if (w == "ready") feedback::vibroReady(1500);
  else if (w == "ok") feedback::vibroOk();
  else if (w == "vibro") feedback::vibroTest(argInt("level", 50), argInt("rise", 100), argInt("hold", 300), argInt("fall", 100));
  else if (w == "ir") {
    uint32_t c = srv.hasArg("code") ? strtoul(srv.arg("code").c_str(), nullptr, 10) : IR_CODE_BASE + 1;
    ir::sendCodes(&c, 1);
  }
  else if (w == "led") feedback::ledTest(argInt("r", 255), argInt("g", 255), argInt("b", 255), argInt("ms", 2000));
  else if (w == "lumos") feedback::lumos(cfg.lumosSec);
  else if (w == "pause") motion::pause(argInt("on", 1) != 0);   // проверка помех: датчик стоит
  else { fail("что тестировать?"); return; }
  ok();
}

static void hBench() {
  int n = constrain(argInt("n", 60), 1, MAX_SPELLS * MAX_TPL);
  uint32_t us = spells::benchmark(n);
  json("{\"n\":" + String(n) + ",\"us\":" + String(us) + ",\"band\":" + String(cfg.bandPct) + "}");
}

// Замер скорости флеша: стирание/запись в слоте для следующего обновления (не в работающем).
static void hFlashTest() {
  const esp_partition_t* p = esp_ota_get_next_update_partition(nullptr);
  if (!p) { fail("нет слота"); return; }
  uint32_t t0 = micros();
  esp_err_t e1 = esp_partition_erase_range(p, 0, 4096);
  uint32_t tSec = micros() - t0;
  t0 = micros();
  esp_err_t e2 = esp_partition_erase_range(p, 65536, 65536);
  uint32_t tBlk = micros() - t0;
  static uint8_t buf[4096];
  memset(buf, 0x5A, sizeof(buf));
  t0 = micros();
  esp_err_t e3 = esp_partition_write(p, 65536, buf, sizeof(buf));
  uint32_t tWr = micros() - t0;
  json("{\"part\":\"" + String(p->label) + "\",\"sec4k_us\":" + tSec + ",\"blk64k_us\":" + tBlk +
       ",\"wr4k_us\":" + tWr + ",\"err\":[" + e1 + "," + e2 + "," + e3 + "]}");
}

static void hReboot() {
  ok();
  delay(300);
  ESP.restart();
}

// ---------- OTA файлом ----------
static void hOtaUpload() {
  HTTPUpload& u = srv.upload();
  static uint32_t t0 = 0, nextLog = 0;
  if (u.status == UPLOAD_FILE_START) {
    s_otaOk = false; s_otaErr = "";
    t0 = millis(); nextLog = 65536;
    Serial.printf("[OTA] веб: %s, heap %u\n", u.filename.c_str(), ESP.getFreeHeap());
    motion::pause(true);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) s_otaErr = Update.errorString();
  } else if (u.status == UPLOAD_FILE_WRITE) {
    static uint32_t lastEnd = 0;
    uint32_t tIn = millis();
    if (lastEnd && tIn - lastEnd > 300) Serial.printf("[OTA] ждал данные %u мс на %u КБ\n", (unsigned)(tIn - lastEnd), (unsigned)(u.totalSize / 1024));
    if (s_otaErr.isEmpty() && Update.write(u.buf, u.currentSize) != u.currentSize) s_otaErr = Update.errorString();
    lastEnd = millis();
    if (lastEnd - tIn > 100) Serial.printf("[OTA] запись %u мс на %u КБ\n", (unsigned)(lastEnd - tIn), (unsigned)(u.totalSize / 1024));
    if (u.totalSize >= nextLog) {
      Serial.printf("[OTA] %u КБ за %u мс\n", (unsigned)(u.totalSize / 1024), (unsigned)(millis() - t0));
      nextLog += 65536;
    }
  } else if (u.status == UPLOAD_FILE_END) {
    if (s_otaErr.isEmpty()) {
      if (Update.end(true)) s_otaOk = true;
      else s_otaErr = Update.errorString();
    }
    Serial.printf("[OTA] конец: %u байт за %u мс\n", (unsigned)u.totalSize, (unsigned)(millis() - t0));
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    motion::pause(false);
    s_otaErr = "прервано";
    Serial.printf("[OTA] ОБРЫВ на %u КБ, %u мс\n", (unsigned)(u.totalSize / 1024), (unsigned)(millis() - t0));
  }
  if (!s_otaErr.isEmpty() && u.status != UPLOAD_FILE_ABORTED) {
    static String last;
    if (last != s_otaErr) { Serial.printf("[OTA] ошибка: %s\n", s_otaErr.c_str()); last = s_otaErr; }
  }
}

static void hOtaDone() {
  if (!s_otaOk) motion::pause(false);
  if (!s_otaOk) { fail(s_otaErr.isEmpty() ? "ошибка" : s_otaErr.c_str()); return; }
  ok();
  delay(500);
  ESP.restart();
}

static void hPage() {
  srv.sendHeader("Cache-Control", "no-store");
  srv.send_P(200, "text/html; charset=utf-8", PAGE_HTML);
}

void begin() {
  srv.on("/", HTTP_GET, hPage);
  srv.on("/api/state", HTTP_GET, hState);
  srv.on("/api/live", HTTP_GET, hLive);
  srv.on("/api/attempt", HTTP_GET, hAttempt);
  srv.on("/api/history", HTTP_GET, hHistory);
  srv.on("/api/spells", HTTP_GET, hSpells);
  srv.on("/api/tpl", HTTP_GET, hTpl);
  srv.on("/api/spell", HTTP_POST, hSpellSave);
  srv.on("/api/rec", HTTP_POST, hRec);
  srv.on("/api/deltpl", HTTP_POST, hDelTpl);
  srv.on("/api/clear", HTTP_POST, hClear);
  srv.on("/api/export", HTTP_GET, hExport);
  srv.on("/api/import", HTTP_POST, hImportDone, hImportUpload);
  srv.on("/api/settings", HTTP_GET, hSettingsGet);
  srv.on("/api/settings", HTTP_POST, hSettingsSet);
  srv.on("/api/calib", HTTP_POST, hCalib);
  srv.on("/api/diag", HTTP_GET, hDiag);
  srv.on("/api/log", HTTP_GET, []() { srv.send(200, "text/plain; charset=utf-8", diaglog::read()); });
  srv.on("/api/test", HTTP_POST, hTest);
  srv.on("/api/bench", HTTP_POST, hBench);
  srv.on("/api/reboot", HTTP_POST, hReboot);
  srv.on("/api/flashtest", HTTP_POST, hFlashTest);
  srv.on("/api/ota", HTTP_POST, hOtaDone, hOtaUpload);
  srv.onNotFound([]() { srv.send(404, "text/plain", "404"); });
  srv.begin();
}

void loop() {
  if (net::mode() != net::M_OFF) srv.handleClient();
}

}

/*
 * Rotary Phone v11
 * Тон — прямой новый I2S API (непрерывный синтез)
 * MP3  — ESP32-audioI2S
 * Переключение между ними через enable/disable канала
 *
 * GPIO14 — Hook (HIGH = трубка поднята)
 * GPIO3  — Dial ACTIVE (LOW = диск крутится)
 * GPIO4  — Dial PULSE  (импульсы, 1 клик=0 ... 10 кликов=9)
 * GPIO7  — I2S BCLK  → MAX98357
 * GPIO8  — I2S LRCLK → MAX98357
 * GPIO9  — I2S DOUT  → MAX98357
 *
 * WiFi AP: telefon01/telefon01 → http://telefon01.local
 * Партиция: 16M Flash (3MB APP / 9.9MB FATFS)
 */

#include <Arduino.h>
#include <FFat.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <Audio.h>
#include <math.h>
#include "driver/i2s_std.h"
#include "driver/gpio.h"

#define AP_SSID        "telefon01"
#define AP_PASS        "telefon01"
#define CONFIG_FILE    "/config.json"
#define SLOTS          4
#define NUMBER_LEN     7
#define PIN_HOOK       14
#define PIN_DIAL_ACT    3
#define PIN_DIAL_PULSE  4
#define PIN_BCLK        7
#define PIN_LRCLK       8
#define PIN_DOUT        9
#define TONE_HZ        425
#define TONE_RATE    44100
#define PULSE_MIN       20
#define PULSE_MAX      120
#define RING_ON_MS    1000
#define RING_OFF_MS   4000
#define RING_COUNT       2
#define BUSY_FILE      "/busy.wav"

// ─── Конфиг ──────────────────────────────────────────────────────────────────
char cfg_num[SLOTS][NUMBER_LEN+1];
char cfg_file[SLOTS][64];

void cfg_load() {
    for(int i=0;i<SLOTS;i++){cfg_num[i][0]=0;cfg_file[i][0]=0;}
    File f=FFat.open(CONFIG_FILE,"r"); if(!f) return;
    StaticJsonDocument<512> doc;
    if(deserializeJson(doc,f)==DeserializationError::Ok)
        for(int i=0;i<SLOTS;i++){
            char kn[8],kf[8]; snprintf(kn,8,"n%d",i); snprintf(kf,8,"f%d",i);
            strlcpy(cfg_num[i],doc[kn]|"",sizeof(cfg_num[i]));
            strlcpy(cfg_file[i],doc[kf]|"",sizeof(cfg_file[i]));
        }
    f.close();
}

void cfg_save() {
    File f=FFat.open(CONFIG_FILE,"w"); if(!f) return;
    StaticJsonDocument<512> doc;
    for(int i=0;i<SLOTS;i++){
        char kn[8],kf[8]; snprintf(kn,8,"n%d",i); snprintf(kf,8,"f%d",i);
        doc[kn]=cfg_num[i]; doc[kf]=cfg_file[i];
    }
    serializeJson(doc,f); f.close();
}

int find_slot(const char *d){
    for(int i=0;i<SLOTS;i++)
        if(strlen(cfg_num[i])==NUMBER_LEN && strcmp(d,cfg_num[i])==0) return i;
    return -1;
}

// ─── WAV генерация (только для busy) ─────────────────────────────────────────
void w32(File &f, uint32_t v){ f.write((uint8_t*)&v,4); }
void w16(File &f, uint16_t v){ f.write((uint8_t*)&v,2); }

void make_wav(const char *path, int hz, int rate, int tone_ms, int sil_ms) {
    int tn=rate*tone_ms/1000, sn=rate*sil_ms/1000;
    FFat.remove(path);
    File f=FFat.open(path,"w"); if(!f) return;
    f.write((uint8_t*)"RIFF",4); w32(f,36+(tn+sn)*2);
    f.write((uint8_t*)"WAVE",4); f.write((uint8_t*)"fmt ",4); w32(f,16);
    w16(f,1); w16(f,1); w32(f,rate); w32(f,rate*2); w16(f,2); w16(f,16);
    f.write((uint8_t*)"data",4); w32(f,(tn+sn)*2);
    float ph=0, step=2.f*M_PI*hz/rate;
    for(int i=0;i<tn;i++){
        int16_t s=(int16_t)(sinf(ph)*0.6f*32767);
        f.write((uint8_t*)&s,2); ph+=step; if(ph>2*M_PI)ph-=2*M_PI;
    }
    int16_t z=0; for(int i=0;i<sn;i++) f.write((uint8_t*)&z,2);
    f.close();
    Serial.printf("WAV: %s\n",path);
}

// ─── I2S для тона ─────────────────────────────────────────────────────────────
static i2s_chan_handle_t tx_chan = NULL;

void tone_i2s_init() {
    if(tx_chan){ i2s_channel_disable(tx_chan); i2s_del_channel(tx_chan); tx_chan=NULL; }
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    i2s_new_channel(&chan_cfg, &tx_chan, NULL);
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(TONE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)PIN_BCLK,
            .ws   = (gpio_num_t)PIN_LRCLK,
            .dout = (gpio_num_t)PIN_DOUT,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = { .mclk_inv=false, .bclk_inv=false, .ws_inv=false }
        }
    };
    i2s_channel_init_std_mode(tx_chan, &std_cfg);
    i2s_channel_enable(tx_chan);
    Serial.println("Tone I2S ready");
}

static volatile bool      tone_running     = false;
static volatile bool      tone_active      = false;
static volatile uint32_t  click_until      = 0;   // щелчок активен до этого времени
static TaskHandle_t       tone_task_handle = NULL;

void tone_task(void *p) {
    const int BUF = 256;
    int16_t buf[BUF];
    float ph = 0;
    float step_tone  = 2.f * M_PI * TONE_HZ / TONE_RATE;
    float step_click = 2.f * M_PI * 300.f  / TONE_RATE;  // щелчок 1200 Гц
    size_t written;
    while(tone_running) {
        bool clicking = (millis() < click_until);
        if(clicking) {
            // Щелчок — короткий импульс 1200 Гц
            for(int i=0;i<BUF;i++){
                buf[i]=(int16_t)(sinf(ph)*0.8f*32767.f);
                ph+=step_click; if(ph>2*M_PI) ph-=2*M_PI;
            }
        } else if(tone_active) {
            // Обычный гудок 425 Гц
            for(int i=0;i<BUF;i++){
                buf[i]=(int16_t)(sinf(ph)*0.6f*32767.f);
                ph+=step_tone; if(ph>2*M_PI) ph-=2*M_PI;
            }
        } else {
            memset(buf,0,sizeof(buf));
        }
        i2s_channel_write(tx_chan, buf, sizeof(buf), &written, pdMS_TO_TICKS(100));
        vTaskDelay(1);
    }
    vTaskDelete(NULL);
}

void tone_start() {
    if(tone_task_handle) return;
    tone_running = true;
    tone_active  = true;
    click_until  = 0;
    xTaskCreatePinnedToCore(tone_task,"tone",4096,NULL,5,&tone_task_handle,0);
    Serial.println("Tone task started");
}

void tone_stop_task() {
    if(tone_task_handle){
        tone_running = false;
        vTaskDelay(pdMS_TO_TICKS(300));
        tone_task_handle = NULL;
        Serial.println("Tone task stopped");
    }
    if(tx_chan){ i2s_channel_disable(tx_chan); i2s_del_channel(tx_chan); tx_chan=NULL; }
}

void tone_set(bool on) { tone_active = on; }

// Щелчок 20мс на каждый импульс диска
void tone_click() { click_until = millis() + 20; }

// ─── Аудио MP3 ────────────────────────────────────────────────────────────────
Audio *audio_p = nullptr;
bool   mp3_done  = false;
bool   busy_loop = false;

void my_audio_info(Audio::msg_t m) {
    if(m.e == Audio::evt_eof) mp3_done = true;
}

void mp3_play(const char *path) {
    tone_stop_task();
    delay(50);
    if(!audio_p) audio_p = new Audio();
    Audio::audio_info_callback = my_audio_info;
    audio_p->setPinout(PIN_BCLK, PIN_LRCLK, PIN_DOUT);
    audio_p->setVolume(18);
    mp3_done = false;
    audio_p->connecttoFS(FFat, path);
    Serial.printf("MP3: %s\n", path);
}

// ─── Состояния ───────────────────────────────────────────────────────────────
enum Mode { MODE_TONE, MODE_DIALING, MODE_RINGBACK, MODE_MP3, MODE_BUSY, MODE_SILENCE };
Mode mode = MODE_SILENCE;

char     dialed[NUMBER_LEN+2]={0};
int      dialed_len=0, pulse_cnt=0;
bool     dial_prev=false, pulse_prev=false;
uint32_t pulse_t=0, ring_t=0;
bool     ring_on=false;
int      ring_n=0, ring_slot=-1;
char     mp3_path[72]={0};

void on_digit(int pulses) {
    int d=pulses;
    if(dialed_len<NUMBER_LEN) dialed[dialed_len++]='0'+d;
    dialed[dialed_len]=0;
    Serial.printf("dialed:[%s]\n",dialed);
    if(dialed_len<NUMBER_LEN) return;
    int slot=find_slot(dialed);
    if(slot>=0 && cfg_file[slot][0]){
        Serial.printf("match %d\n",slot);
        mode=MODE_RINGBACK; ring_slot=slot; ring_n=0;
        ring_on=true; ring_t=millis();
        tone_set(true);
    } else {
        Serial.println("busy");
        mode=MODE_BUSY;
        tone_stop_task();
        delay(50);
        if(!audio_p) audio_p = new Audio();
        Audio::audio_info_callback = my_audio_info;
        audio_p->setPinout(PIN_BCLK, PIN_LRCLK, PIN_DOUT);
        audio_p->setVolume(18);
        busy_loop=true; mp3_done=false;
        audio_p->connecttoFS(FFat, BUSY_FILE);
    }
}

// ─── Веб ─────────────────────────────────────────────────────────────────────
WebServer server(80);
File upload_file;

 void web_root(){
    // Collect MP3 filenames first
    String files_js = "var files=[";
    File root=FFat.open("/"); File fx=root.openNextFile(); bool first=true;
    while(fx){
        String nm=fx.name();
        if(nm.endsWith(".mp3")||nm.endsWith(".MP3")){
            if(!first) files_js+=",";
            files_js+="\""+nm+"\""; first=false;
        }
        fx=root.openNextFile();
    }
    files_js+="];";

    String h="<!DOCTYPE html><html><head><meta charset='utf-8'><title>Rotary Phone</title>"
        "<style>body{font-family:sans-serif;max-width:640px;margin:40px auto;padding:20px}"
        "h2,h3{color:#333}table{width:100%;border-collapse:collapse;margin:16px 0}"
        "td,th{padding:8px;border:1px solid #ddd}th{background:#f5f5f5}"
        "input[type=text]{width:95%;padding:5px}"
        "select{width:100%;padding:5px}"
        ".btn{background:#2196F3;color:#fff;border:none;padding:10px 22px;font-size:14px;cursor:pointer;border-radius:4px}"
        ".del{background:#f44336;padding:5px 12px;font-size:12px}"
        ".row{display:flex;align-items:center;gap:10px;margin:6px 0;padding:6px;background:#f9f9f9;border-radius:4px}"
        "hr{border:none;border-top:1px solid #eee;margin:24px 0}"
        "</style></head><body>"
        "<script>"+files_js+
        "function fillSelect(sel,cur){"
        "  sel.innerHTML='<option value=\"\">-- none --</option>';"
        "  files.forEach(function(f){"
        "    var o=document.createElement('option');"
        "    o.value=f; o.text=f;"
        "    if(f===cur||'/'+f===cur) o.selected=true;"
        "    sel.appendChild(o);"
        "  });"
        "}"
        "window.onload=function(){"
        "  document.querySelectorAll('.fsel').forEach(function(sel){"
        "    fillSelect(sel, sel.dataset.cur);"
        "  });"
        "};"
        "</script>"
        "<h2>Rotary Phone Config</h2>"
        "<form method='POST' action='/save'><table>"
        "<tr><th>#</th><th>Number (7 digits)</th><th>Audio file</th></tr>";
    for(int i=0;i<SLOTS;i++){
        h+="<tr><td>"+String(i+1)+"</td>";
        h+="<td><input type='text' name='n"+String(i)+"' maxlength='7' value='"+cfg_num[i]+"'></td>";
        h+="<td><select class='fsel' name='f"+String(i)+"' data-cur='"+cfg_file[i]+"'></select></td></tr>";
    }
    h+="</table><button class='btn' type='submit'>Save</button></form><hr><h3>Files on device</h3>";

    // Re-scan for file list display
    root=FFat.open("/"); File f=root.openNextFile(); bool any=false;
    while(f){
        String nm=f.name();
        if(nm.endsWith(".mp3")||nm.endsWith(".MP3")){
            any=true;
            h+="<div class='row'><span>"+nm+" ("+String(f.size()/1024)+" KB)</span>"
               "<form method='POST' action='/delete' style='margin:0'>"
               "<input type='hidden' name='name' value='"+nm+"'>"
               "<button class='btn del'>delete</button></form></div>";
        }
        f=root.openNextFile();
    }
    if(!any) h+="<i>no files</i>";
    h+="<hr><h3>Upload MP3</h3>"
       "<form method='POST' action='/upload' enctype='multipart/form-data'>"
       "<input type='file' name='file' accept='.mp3' style='margin:10px 0;display:block'>"
       "<button class='btn'>Upload</button></form></body></html>";
    server.send(200,"text/html; charset=utf-8",h);
}

void web_save(){
    for(int i=0;i<SLOTS;i++){
        char kn[8],kf[8]; snprintf(kn,8,"n%d",i); snprintf(kf,8,"f%d",i);
        if(server.hasArg(kn)) strlcpy(cfg_num[i],server.arg(kn).c_str(),sizeof(cfg_num[i]));
        if(server.hasArg(kf)) strlcpy(cfg_file[i],server.arg(kf).c_str(),sizeof(cfg_file[i]));
    }
    cfg_save(); server.sendHeader("Location","/"); server.send(302);
}
void web_delete(){ if(server.hasArg("name")) FFat.remove("/"+server.arg("name")); server.sendHeader("Location","/"); server.send(302); }
void web_upload_done(){ server.sendHeader("Location","/"); server.send(302); }
void web_upload_file(){
    HTTPUpload &u=server.upload();
    if(u.status==UPLOAD_FILE_START){FFat.remove("/"+u.filename);upload_file=FFat.open("/"+u.filename,"w");}
    else if(u.status==UPLOAD_FILE_WRITE){if(upload_file)upload_file.write(u.buf,u.currentSize);}
    else if(u.status==UPLOAD_FILE_END){if(upload_file)upload_file.close();}
}

// ─── setup / loop ─────────────────────────────────────────────────────────────
void setup(){
    Serial.begin(115200); delay(500);
    Serial.println("\n=== Phone v11 ===");
    FFat.begin(true);
    Serial.printf("FFat free: %u KB\n", FFat.freeBytes()/1024);
    cfg_load();
    if(!FFat.exists(BUSY_FILE)) make_wav(BUSY_FILE, TONE_HZ, 44100, 350, 350);
    WiFi.softAP(AP_SSID,AP_PASS);
    Serial.printf("AP: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
    MDNS.begin("telefon01");
    server.on("/",HTTP_GET,web_root);
    server.on("/save",HTTP_POST,web_save);
    server.on("/delete",HTTP_POST,web_delete);
    server.on("/upload",HTTP_POST,web_upload_done,web_upload_file);
    server.begin();
    pinMode(PIN_HOOK,      INPUT_PULLUP);
    pinMode(PIN_DIAL_ACT,  INPUT_PULLUP);
    pinMode(PIN_DIAL_PULSE,INPUT_PULLUP);
    mode = MODE_SILENCE;
    Serial.println("Ready");
}

void loop(){
    server.handleClient();
    vTaskDelay(1);

    // ── Трубка: HIGH = поднята ────────────────────────────────────────────────
    bool hook_up = (digitalRead(PIN_HOOK) == HIGH);
    static bool hook_prev_state = false;

    if(!hook_up){
        if(hook_prev_state){
            if(audio_p){ audio_p->stopSong(); delete audio_p; audio_p=nullptr; }
            tone_stop_task();
            mode=MODE_SILENCE; dialed_len=0; memset(dialed,0,sizeof(dialed));
            dial_prev=false; pulse_prev=false; busy_loop=false; mp3_done=false;
            Serial.println("HOOK DOWN -> silence");
        }
        hook_prev_state=false;
        return;
    }
    if(!hook_prev_state){
        delay(50);
        tone_i2s_init();
        tone_start();
        mode=MODE_TONE; dialed_len=0; memset(dialed,0,sizeof(dialed));
        dial_prev=false; pulse_prev=false;
        Serial.println("HOOK UP -> tone");
    }
    hook_prev_state=true;

    // ── EOF ──────────────────────────────────────────────────────────────────
    if(mp3_done){
        mp3_done=false;
        if(busy_loop){
            if(audio_p) audio_p->connecttoFS(FFat, BUSY_FILE);
        } else {
            busy_loop=false;
            mode=MODE_SILENCE;
            Serial.println("MP3 done -> silence");
        }
    }

    // ── Диск ─────────────────────────────────────────────────────────────────
    if(mode==MODE_TONE || mode==MODE_DIALING){
        bool da=(digitalRead(PIN_DIAL_ACT)==LOW);
        bool pl=(digitalRead(PIN_DIAL_PULSE)==LOW);
        if(da && !dial_prev){
            pulse_cnt=0; mode=MODE_DIALING;
            tone_set(false);
        }
        if(!da && dial_prev){
            vTaskDelay(pdMS_TO_TICKS(50));
            on_digit(pulse_cnt);
            if(mode==MODE_DIALING) tone_set(false);
        }
        if(da){
            if(pl && !pulse_prev) pulse_t=millis();
            if(!pl && pulse_prev){
                uint32_t d=millis()-pulse_t;
                if(d>=PULSE_MIN&&d<=PULSE_MAX){
                      tone_click();  // ← щелчок на каждый импульс
                    pulse_cnt++;
                   
                }
            }
        }
        dial_prev=da; pulse_prev=pl;
    }

    // ── Ringback ──────────────────────────────────────────────────────────────
    if(mode==MODE_RINGBACK){
        uint32_t e=millis()-ring_t;
        if(ring_on && e>=RING_ON_MS){
            ring_on=false; ring_t=millis(); ring_n++;
            tone_set(false);
            if(ring_n>=RING_COUNT){
                mode=MODE_MP3; busy_loop=false;
                snprintf(mp3_path,sizeof(mp3_path),
                    cfg_file[ring_slot][0]=='/'?"%s":"/%s",cfg_file[ring_slot]);
                mp3_play(mp3_path);
            }
        }
        if(!ring_on && mode==MODE_RINGBACK && e>=RING_OFF_MS){
            ring_on=true; ring_t=millis();
            tone_set(true);
        }
    }

    // ── audio.loop() ─────────────────────────────────────────────────────────
    if((mode==MODE_MP3 || mode==MODE_BUSY) && audio_p){
        audio_p->loop();
    }
}
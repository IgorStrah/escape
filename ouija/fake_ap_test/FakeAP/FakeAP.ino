// Тестовая точка доступа "LMT-5DA0" для планшетки Уиджи (ESP8266).
// В Serial пишет: кто шлёт probe-запросы, кто подключился, какой IP выдан, кто отвалился.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>

const char* AP_SSID = "LMT-5DA0";
const char* AP_PASS = "IH7R9QCREC";
const int   AP_CHANNEL = 1;   // ESP8266 сканирует с 1-го канала — найдёт нас раньше роутера (он на 3-м)

String macStr(const uint8_t* m) {
  char b[18];
  sprintf(b, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(b);
}

// probe-запросы: печатаем каждый MAC не чаще раза в 10 с
#define SEEN_MAX 24
uint8_t       seenMac[SEEN_MAX][6];
unsigned long seenAt[SEEN_MAX];
int           seenCount = 0;

bool probeShouldPrint(const uint8_t* mac) {
  for (int i = 0; i < seenCount; i++) {
    if (memcmp(seenMac[i], mac, 6) == 0) {
      if (millis() - seenAt[i] < 10000) return false;
      seenAt[i] = millis();
      return true;
    }
  }
  int i = seenCount < SEEN_MAX ? seenCount++ : (int)(millis() % SEEN_MAX);
  memcpy(seenMac[i], mac, 6);
  seenAt[i] = millis();
  return true;
}

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_AP_PROBEREQRECVED: {
      const uint8_t* m = info.wifi_ap_probereqrecved.mac;
      if (probeShouldPrint(m))
        Serial.printf("[probe]   %s  rssi %d\n", macStr(m).c_str(), info.wifi_ap_probereqrecved.rssi);
      break;
    }
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
      Serial.printf(">>> ПОДКЛЮЧИЛСЯ  %s  aid %d\n",
                    macStr(info.wifi_ap_staconnected.mac).c_str(), info.wifi_ap_staconnected.aid);
      break;
    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
      Serial.printf(">>> ВЫДАН IP     " IPSTR "\n", IP2STR(&info.wifi_ap_staipassigned.ip));
      break;
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
      Serial.printf("<<< ОТКЛЮЧИЛСЯ   %s  reason %d\n",
                    macStr(info.wifi_ap_stadisconnected.mac).c_str(), info.wifi_ap_stadisconnected.reason);
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  WiFi.persistent(false);
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  esp_wifi_set_event_mask(WIFI_EVENT_MASK_NONE);   // включить события probe-запросов
  Serial.printf("\n=== FAKE AP %s  ssid=%s ch=%d  ip=%s  mac=%s\n", ok ? "OK" : "FAIL",
                AP_SSID, AP_CHANNEL, WiFi.softAPIP().toString().c_str(), WiFi.softAPmacAddress().c_str());
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last > 15000) {
    last = millis();
    Serial.printf("[status] клиентов: %d\n", WiFi.softAPgetStationNum());
  }
}

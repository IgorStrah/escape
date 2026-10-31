#pragma once
/*
 * Маячок для книги-подсказки (ESP32_book).
 * BLE-реклама с именем "bk:<id>" на минимальной мощности (-24 дБм):
 * книга слышит его сильно только вплотную (~0.5 м), соседнее задание в 1.5 м — заметно слабее.
 * Не подключаемый, раз в 100 мс; Wi-Fi/MQTT работают как раньше.
 */
#include <NimBLEDevice.h>

#define BOOK_BEACON_POWER_DBM  -24
#define BOOK_BEACON_INTERVAL   160   // ×0.625 мс = 100 мс

inline void bookBeaconBegin(const char* id) {
  NimBLEDevice::init("");
  NimBLEDevice::setPower(BOOK_BEACON_POWER_DBM);
  NimBLEAdvertisementData d;
  d.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  d.setName(std::string("bk:") + id);
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setAdvertisementData(d);
  adv->setConnectableMode(BLE_GAP_CONN_MODE_NON);
  adv->setMinInterval(BOOK_BEACON_INTERVAL);
  adv->setMaxInterval(BOOK_BEACON_INTERVAL);
  adv->start();
  Serial.printf("[BEACON] bk:%s, %d dBm\n", id, BOOK_BEACON_POWER_DBM);
}

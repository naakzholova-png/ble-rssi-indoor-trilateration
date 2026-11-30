/*
 * BLE Beacon firmware (ESP32)
 * Broadcasts BLE advertising packets with a unique name.
 * Upload to 3 boards: BEACON_1, BEACON_2, BEACON_3.
 */
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>

#define BEACON_NAME "BEACON_1"   // change for each board

void setup() {
  Serial.begin(115200);
  BLEDevice::init(BEACON_NAME);
  BLEDevice::setPower(ESP_PWR_LVL_P3);   // fixed TX power (+3 dBm)

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  BLEAdvertisementData data;
  data.setFlags(0x06);                   // general discoverable, BLE only
  data.setName(BEACON_NAME);
  adv->setAdvertisementData(data);
  adv->setMinInterval(32);               // 32 x 0.625 ms = 20 ms
  adv->setMaxInterval(64);               // 64 x 0.625 ms = 40 ms
  adv->start();
  Serial.println(String(BEACON_NAME) + " advertising");
}

void loop() {
  delay(1000);   // advertising runs in the background
}

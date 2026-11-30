/*
 * BLE RSSI Indoor Trilateration Node (ESP32 scanner)
 * 1. Scans BLE packets from BEACON_1..3
 * 2. Smooths RSSI with a 1D Kalman filter
 * 3. RSSI -> distance (log-distance path-loss model)
 * 4. Distances -> (x, y) by trilateration
 * 5. Prints one CSV line per second for offline analysis
 */
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>

// ---------- Settings ----------
const float TX_POWER = -59.0;  // RSSI at 1 m (dBm), set after calibration
const float PATH_N   = 2.0;    // path-loss exponent (tested 1.8 ... 3.5)

// Beacon positions in meters (measured in the room)
const float BX[3] = {0.0, 5.0, 0.0};
const float BY[3] = {0.0, 0.0, 4.0};
const char* NAMES[3] = {"BEACON_1", "BEACON_2", "BEACON_3"};

// ---------- 1D Kalman filter ----------
struct Kalman {
  float q, r, p, x;   // process noise, measurement noise, error, estimate
  bool ready;
  Kalman(float q_, float r_) : q(q_), r(r_), p(1), x(0), ready(false) {}
  float update(float z) {
    if (!ready) { x = z; ready = true; return x; }
    p += q;                   // predict
    float k = p / (p + r);    // Kalman gain
    x += k * (z - x);         // correct with new reading
    p *= (1 - k);
    return x;
  }
};

Kalman kf[3] = {Kalman(0.5, 9), Kalman(0.5, 9), Kalman(0.5, 9)};
float rawRssi[3], filtRssi[3];
bool seen[3] = {false, false, false};
BLEScan *scan;

// ---------- Called for every BLE packet ----------
class ScanCallback : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) {
    if (!dev.haveName()) return;
    String name = dev.getName().c_str();
    for (int i = 0; i < 3; i++) {
      if (name == NAMES[i]) {
        rawRssi[i]  = dev.getRSSI();
        filtRssi[i] = kf[i].update(rawRssi[i]);
        seen[i] = true;
      }
    }
  }
};

// ---------- RSSI -> distance (m) ----------
float rssiToDistance(float rssi) {
  return pow(10.0, (TX_POWER - rssi) / (10.0 * PATH_N));
}

// ---------- Trilateration ----------
bool trilaterate(const float d[3], float &x, float &y) {
  float A = 2 * (BX[1] - BX[0]), B = 2 * (BY[1] - BY[0]);
  float C = d[0]*d[0] - d[1]*d[1] - BX[0]*BX[0] + BX[1]*BX[1]
          - BY[0]*BY[0] + BY[1]*BY[1];
  float D = 2 * (BX[2] - BX[1]), E = 2 * (BY[2] - BY[1]);
  float F = d[1]*d[1] - d[2]*d[2] - BX[1]*BX[1] + BX[2]*BX[2]
          - BY[1]*BY[1] + BY[2]*BY[2];
  float det = A * E - B * D;
  if (fabs(det) < 1e-6) return false;   // beacons on one line
  x = (C * E - B * F) / det;
  y = (A * F - C * D) / det;
  return true;
}

void setup() {
  Serial.begin(115200);
  BLEDevice::init("SCANNER");
  scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new ScanCallback(), true); // keep duplicates
  scan->setActiveScan(false);   // passive scan is enough for RSSI
  scan->setInterval(100);
  scan->setWindow(99);
  Serial.println("time_ms,rssi1,rssi2,rssi3,f1,f2,f3,d1,d2,d3,x,y");
}

void loop() {
  scan->start(1, false);        // scan for 1 second
  scan->clearResults();
  if (!(seen[0] && seen[1] && seen[2])) {
    Serial.println("Waiting for all 3 beacons...");
    return;
  }
  float d[3], x, y;
  for (int i = 0; i < 3; i++) d[i] = rssiToDistance(filtRssi[i]);
  if (!trilaterate(d, x, y)) return;
  Serial.printf("%lu,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
    millis(), rawRssi[0], rawRssi[1], rawRssi[2],
    filtRssi[0], filtRssi[1], filtRssi[2], d[0], d[1], d[2], x, y);
}

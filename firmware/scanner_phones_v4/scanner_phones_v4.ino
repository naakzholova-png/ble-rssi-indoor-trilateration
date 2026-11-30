/*
 * BLE RSSI Indoor Trilateration Node - scanner for phone beacons
 * Version for Arduino ESP32 core 4.x (new BLE API: #include <BLE.h>)
 *
 * Beacons: 3 phones, recognised in either of two ways:
 *   - Android: iBeacon with Major = 4321 and Minor = 1, 2, 3
 *   - iPhone: advertising with the local name BEACON_1, BEACON_2 or BEACON_3
 *
 * Online mode: every second prints the estimated position and the
 *              filtered RSSI of each beacon (lines start with "#").
 * Log mode:    type the true position "x y" in meters (e.g. "1.2 1.0")
 *              in the Serial Monitor and press Enter. The scanner prints
 *              LOG_ROWS CSV rows: point,true_x,true_y,rssi1,rssi2,rssi3
 */
#include <Arduino.h>
#include <BLE.h>
#include <math.h>

// ---------- Settings ----------
const uint16_t MAJOR_ID = 4321;              // same Major on all 3 phones
float TX_POWER[3] = {-59.0, -59.0, -59.0};   // RSSI at 1 m per phone (calibrate!)
const float PATH_N = 2.7;                    // path-loss exponent

// Beacon (phone) positions in meters, measured in the room
const float BX[3] = {0.0, 5.0, 0.0};
const float BY[3] = {0.0, 0.0, 4.0};

const int LOG_ROWS = 40;                     // rows per test point (1 row per second)

// ---------- 1D Kalman filter ----------
struct Kalman {
  float q, r, p, x;
  bool ready;
  Kalman(float q_, float r_) : q(q_), r(r_), p(1), x(0), ready(false) {}
  float update(float z) {
    if (!ready) { x = z; ready = true; return x; }
    p += q;                   // predict
    float k = p / (p + r);    // Kalman gain
    x += k * (z - x);         // correct
    p *= (1 - k);
    return x;
  }
};

Kalman kf[3] = {Kalman(0.5, 9), Kalman(0.5, 9), Kalman(0.5, 9)};
float rawRssi[3], filtRssi[3];
bool seen[3] = {false, false, false};

int logLeft = 0, pointNo = 0;
float trueX = 0, trueY = 0;

// ---------- iBeacon: [4C 00] 02 15 UUID(16) Major(2) Minor(2) Tx(1) ----------
// Works whether or not the manufacturer data includes the company ID (4C 00).
bool parseIBeacon(const uint8_t *md, size_t n, uint16_t &major, uint16_t &minor) {
  size_t b;                                   // start of "02 15"
  if (n >= 25 && md[0] == 0x4C && md[1] == 0x00 && md[2] == 0x02 && md[3] == 0x15) b = 2;
  else if (n >= 23 && md[0] == 0x02 && md[1] == 0x15) b = 0;
  else return false;
  major = (md[b + 18] << 8) | md[b + 19];
  minor = (md[b + 20] << 8) | md[b + 21];
  return true;
}

const char* NAMES[3] = {"BEACON_1", "BEACON_2", "BEACON_3"};

// Returns beacon index 0..2, or -1 if the device is not one of our beacons
int beaconIndex(const BLEAdvertisedDevice &dev) {
  if (dev.haveManufacturerData()) {           // Android: iBeacon Major/Minor
    uint16_t major, minor;
    size_t mdLen = 0;
    const uint8_t *md = dev.getManufacturerData(&mdLen);
    if (md && parseIBeacon(md, mdLen, major, minor) &&
        major == MAJOR_ID && minor >= 1 && minor <= 3) return minor - 1;
  }
  if (dev.haveName()) {                       // iPhone: recognised by name
    String name = dev.getName().c_str();
    for (int i = 0; i < 3; i++) if (name == NAMES[i]) return i;
  }
  return -1;
}

// ---------- RSSI -> distance (m) ----------
float rssiToDistance(float rssi, float txPower) {
  return pow(10.0, (txPower - rssi) / (10.0 * PATH_N));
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
  if (fabs(det) < 1e-6) return false;
  x = (C * E - B * F) / det;
  y = (A * F - C * D) / det;
  return true;
}

// ---------- "x y" typed in the Serial Monitor starts logging ----------
void readSerialCommand() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  int sp = line.indexOf(' ');
  if (sp < 0) return;
  trueX = line.substring(0, sp).toFloat();
  trueY = line.substring(sp + 1).toFloat();
  pointNo++;
  logLeft = LOG_ROWS;
  Serial.printf("# Logging point %d at (%.2f, %.2f), keep still...\n", pointNo, trueX, trueY);
}

void setup() {
  Serial.begin(115200);
  BTStatus status = BLE.begin("SCANNER");
  if (!status) {
    Serial.printf("# BLE init failed: %s\n", status.toString());
    while (true) delay(1000);
  }
  BLEScan scan = BLE.getScan();
  scan.setActiveScan(true);       // also receives names sent in scan responses (iPhone)
  scan.setInterval(100);
  scan.setWindow(99);
  scan.setFilterDuplicates(true); // one result per device per scan
  Serial.println("point,true_x,true_y,rssi1,rssi2,rssi3");
}

void loop() {
  readSerialCommand();

  // Scan for 1 second and update the beacons that were found
  BLEScan scan = BLE.getScan();
  BLEScan::Results results = scan.startBlocking(1000);
  for (const BLEAdvertisedDevice &dev : results) {
    int i = beaconIndex(dev);
    if (i < 0) continue;
    rawRssi[i]  = dev.getRSSI();
    filtRssi[i] = kf[i].update(rawRssi[i]);
    seen[i] = true;
  }

  if (!(seen[0] && seen[1] && seen[2])) {
    Serial.printf("# Waiting for beacons: 1=%s 2=%s 3=%s\n",
                  seen[0] ? "ok" : "-", seen[1] ? "ok" : "-", seen[2] ? "ok" : "-");
    return;
  }

  if (logLeft > 0) {              // log mode: raw RSSI for offline analysis
    Serial.printf("%d,%.2f,%.2f,%.0f,%.0f,%.0f\n",
                  pointNo, trueX, trueY, rawRssi[0], rawRssi[1], rawRssi[2]);
    if (--logLeft == 0) Serial.println("# Point done. Move to the next point.");
    return;
  }

  // online mode: position in real time
  float d[3], x, y;
  for (int i = 0; i < 3; i++) d[i] = rssiToDistance(filtRssi[i], TX_POWER[i]);
  if (trilaterate(d, x, y)) {
    Serial.printf("# pos (%.2f, %.2f)  rssi %.1f %.1f %.1f\n",
                  x, y, filtRssi[0], filtRssi[1], filtRssi[2]);
  }
}

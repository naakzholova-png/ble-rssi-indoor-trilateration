/*
 * BLE RSSI Indoor Trilateration Node - scanner for phone beacons + OLED + switch
 * Hardware: ESP32, SSD1306 OLED (I2C: SDA 21, SCL 22), slide switch on GPIO 4.
 * OLED shows the position, the RSSI of each beacon, the Kalman mode and
 * the logging progress. The switch turns the Kalman filter ON/OFF for the
 * online position (the log always stores raw RSSI).
 * Libraries: Adafruit SSD1306, Adafruit GFX Library.
 *
 *
 * Beacons: 3 phones, recognised in either of two ways:
 *   - Android: iBeacon with Major = 4321 and Minor = 1, 2, 3
 *     (Beacon Simulator, or nRF Connect Advertiser with manufacturer data)
 *   - iPhone: advertising with the local name BEACON_1, BEACON_2 or BEACON_3
 *     (nRF Connect Advertiser; iOS does not allow custom manufacturer data)
 *
 * Online mode: every second prints the estimated position and the
 *              filtered RSSI of each beacon (lines start with "#").
 * Log mode:    type the true position "x y" in meters (e.g. "1.2 1.0")
 *              in the Serial Monitor and press Enter. The scanner prints
 *              LOG_ROWS CSV rows: point,true_x,true_y,rssi1,rssi2,rssi3
 *              for offline analysis (analysis/offline_trilateration.py).
 */
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

Adafruit_SSD1306 display(128, 64, &Wire, -1);
const int SWITCH_PIN = 4;     // HIGH = Kalman ON, LOW (to GND) = Kalman OFF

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
BLEScan *scan;

int logLeft = 0, pointNo = 0;
float trueX = 0, trueY = 0;

// ---------- Find an iBeacon in the raw advertising data ----------
// iBeacon = manufacturer data: 4C 00 | 02 15 | UUID(16) | Major(2) | Minor(2) | TxPower(1)
bool parseIBeacon(uint8_t *p, size_t n, uint16_t &major, uint16_t &minor) {
  size_t k = 0;
  while (k + 1 < n) {
    uint8_t len = p[k];
    if (len == 0 || k + len >= n) break;
    uint8_t type = p[k + 1];
    if (type == 0xFF && len >= 26) {          // manufacturer specific data
      uint8_t *m = p + k + 2;
      if (m[0] == 0x4C && m[1] == 0x00 && m[2] == 0x02 && m[3] == 0x15) {
        major = (m[20] << 8) | m[21];
        minor = (m[22] << 8) | m[23];
        return true;
      }
    }
    k += len + 1;
  }
  return false;
}

// ---------- Called for every BLE packet ----------
const char* NAMES[3] = {"BEACON_1", "BEACON_2", "BEACON_3"};

// Returns beacon index 0..2, or -1 if the packet is not from our beacons
int beaconIndex(BLEAdvertisedDevice &dev) {
  uint16_t major, minor;
  if (parseIBeacon(dev.getPayload(), dev.getPayloadLength(), major, minor)) {
    if (major == MAJOR_ID && minor >= 1 && minor <= 3) return minor - 1;
  }
  if (dev.haveName()) {                       // iPhone: recognised by name
    String name = dev.getName().c_str();
    for (int i = 0; i < 3; i++) if (name == NAMES[i]) return i;
  }
  return -1;
}

class ScanCallback : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) {
    int i = beaconIndex(dev);
    if (i < 0) return;
    rawRssi[i]  = dev.getRSSI();
    filtRssi[i] = kf[i].update(rawRssi[i]);
    seen[i] = true;
  }
};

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

// ---------- OLED ----------
void showScreen(const char* line2, const char* line3, bool useKalman) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("BLE Trilateration");
  display.println(line2);
  display.println(line3);
  display.printf("1:%s 2:%s 3:%s\n", seen[0] ? "ok" : "-", seen[1] ? "ok" : "-", seen[2] ? "ok" : "-");
  display.printf("Kalman: %s n=%.1f\n", useKalman ? "ON" : "OFF", PATH_N);
  if (logLeft > 0) display.printf("LOG P%d %d/%d\n", pointNo, LOG_ROWS - logLeft, LOG_ROWS);
  display.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  Wire.begin(21, 22);                        // SDA, SCL
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("# OLED not found");
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  BLEDevice::init("SCANNER");
  scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new ScanCallback(), true); // keep duplicates
  scan->setActiveScan(true);    // active scan: also receives names sent in scan responses (iPhone)
  scan->setInterval(100);
  scan->setWindow(99);
  Serial.println("point,true_x,true_y,rssi1,rssi2,rssi3");
}

void loop() {
  readSerialCommand();
  scan->start(1, false);          // scan for 1 second
  scan->clearResults();
  bool useKalman = digitalRead(SWITCH_PIN) == HIGH;
  char l2[24], l3[24];

  if (!(seen[0] && seen[1] && seen[2])) {
    Serial.printf("# Waiting for beacons: 1=%s 2=%s 3=%s\n",
                  seen[0] ? "ok" : "-", seen[1] ? "ok" : "-", seen[2] ? "ok" : "-");
    showScreen("Waiting for", "beacons...", useKalman);
    return;
  }

  if (logLeft > 0) {              // log mode: raw RSSI for offline analysis
    Serial.printf("%d,%.2f,%.2f,%.0f,%.0f,%.0f\n",
                  pointNo, trueX, trueY, rawRssi[0], rawRssi[1], rawRssi[2]);
    logLeft--;
    snprintf(l2, sizeof(l2), "True: %.2f, %.2f", trueX, trueY);
    snprintf(l3, sizeof(l3), "Logging...");
    showScreen(l2, l3, useKalman);
    if (logLeft == 0) Serial.println("# Point done. Move to the next point.");
    return;
  }

  // online mode: position in real time
  float d[3], x, y;
  for (int i = 0; i < 3; i++)
    d[i] = rssiToDistance(useKalman ? filtRssi[i] : rawRssi[i], TX_POWER[i]);
  if (trilaterate(d, x, y)) {
    Serial.printf("# pos (%.2f, %.2f)  rssi %.1f %.1f %.1f  kalman %s\n",
                  x, y, filtRssi[0], filtRssi[1], filtRssi[2], useKalman ? "ON" : "OFF");
    snprintf(l2, sizeof(l2), "Pos: %.2f, %.2f", x, y);
    snprintf(l3, sizeof(l3), "RSSI %.0f %.0f %.0f", filtRssi[0], filtRssi[1], filtRssi[2]);
    showScreen(l2, l3, useKalman);
  }
}

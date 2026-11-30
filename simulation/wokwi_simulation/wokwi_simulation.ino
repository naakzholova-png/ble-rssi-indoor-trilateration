/*
 * BLE RSSI Indoor Trilateration Node - SIMULATION (Wokwi, ESP32)
 * BLE radio is not simulated, so RSSI is generated from a "true"
 * position (set by 2 potentiometers) with a path-loss model + noise.
 * Then: Kalman filter -> distance -> trilateration -> position error.
 */
#include <math.h>

const int POT_X = 34, POT_Y = 35;
const float ROOM_W = 5.0, ROOM_H = 4.0;   // room size in meters

const float TX_POWER = -59.0;  // RSSI at 1 m (dBm)
const float N_TRUE   = 2.7;    // "real" room exponent (generates RSSI)
const float PATH_N   = 2.7;    // exponent used by estimator (tested 2.0, 2.5, 2.7, 3.0)
const float NOISE_DB = 4.0;    // RSSI noise, +/- dB

const float BX[3] = {0.0, 5.0, 0.0};   // beacon positions (m)
const float BY[3] = {0.0, 0.0, 4.0};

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

// Simulated RSSI at distance d (path-loss model + random noise)
float simulateRssi(float d) {
  if (d < 0.1) d = 0.1;
  float noise = (random(-100, 101) / 100.0) * NOISE_DB;
  return TX_POWER - 10.0 * N_TRUE * log10(d) + noise;
}

// RSSI -> distance (m)
float rssiToDistance(float rssi) {
  return pow(10.0, (TX_POWER - rssi) / (10.0 * PATH_N));
}

// Trilateration from 3 distances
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

void setup() {
  Serial.begin(115200);
  randomSeed(42);
  Serial.println("Simulation started");
}

void loop() {
  // True position from potentiometers
  float tx = analogRead(POT_X) / 4095.0 * ROOM_W;
  float ty = analogRead(POT_Y) / 4095.0 * ROOM_H;

  float d[3];
  for (int i = 0; i < 3; i++) {
    float trueDist = sqrt(sq(tx - BX[i]) + sq(ty - BY[i]));
    float raw  = simulateRssi(trueDist);
    float filt = kf[i].update(raw);
    d[i] = rssiToDistance(filt);
  }

  float x, y;
  if (trilaterate(d, x, y)) {
    float err = sqrt(sq(x - tx) + sq(y - ty));
    Serial.printf("true (%.2f, %.2f)  est (%.2f, %.2f)  error %.2f m\n",
                  tx, ty, x, y, err);
  }
  delay(200);
}

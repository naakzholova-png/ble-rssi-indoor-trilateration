/*
 * BLE RSSI Indoor Trilateration Node - SIMULATION (Wokwi, ESP32)
 * RSSI is generated from a "true" position (2 potentiometers)
 * with a path-loss model + noise.
 * Pipeline: Kalman filter -> distance -> trilateration -> error.
 * OLED shows position and error; switch turns the Kalman filter ON/OFF.
 * Button cycles the path-loss exponent n used by the estimator
 * (2.0 -> 2.5 -> 2.7 -> 3.0). RGB LED shows accuracy of the average error:
 * green < 0.5 m, yellow < 1.0 m, red >= 1.0 m.
 * Serial Monitor prints the same values as the OLED.
 */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

Adafruit_SSD1306 display(128, 64, &Wire, -1);

const int POT_X = 34, POT_Y = 35, SWITCH_PIN = 4, BUTTON_PIN = 18;
const int LED_R = 25, LED_G = 26, LED_B = 27;
const float ROOM_W = 5.0, ROOM_H = 4.0;   // room size in meters

const float TX_POWER = -59.0;  // RSSI at 1 m (dBm)
const float N_TRUE   = 2.7;    // "real" room exponent (generates RSSI)
const float N_OPTIONS[4] = {2.0, 2.5, 2.7, 3.0};  // exponents to compare (button)
int nIndex = 2;                // start with n = 2.7
float PATH_N = N_OPTIONS[2];   // exponent used by estimator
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

// ---------- Moving average of the error ----------
const int AVG_N = 25;
float errBuf[AVG_N];
int errIdx = 0, errCount = 0;

void resetAverage() { errIdx = 0; errCount = 0; }

float addError(float e) {
  errBuf[errIdx] = e;
  errIdx = (errIdx + 1) % AVG_N;
  if (errCount < AVG_N) errCount++;
  float sum = 0;
  for (int i = 0; i < errCount; i++) sum += errBuf[i];
  return sum / errCount;
}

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

// RGB LED colour by accuracy of the average error
void showAccuracy(float avg) {
  bool r = false, g = false;
  if (avg < 0.5)      { g = true; }              // green: good
  else if (avg < 1.0) { r = true; g = true; }    // yellow: medium
  else                { r = true; }              // red: bad
  digitalWrite(LED_R, r);
  digitalWrite(LED_G, g);
  digitalWrite(LED_B, LOW);
}

// Button press (with simple debounce) switches to the next n
bool buttonPressed() {
  static bool lastState = HIGH;
  static unsigned long lastChange = 0;
  bool state = digitalRead(BUTTON_PIN);
  bool pressed = false;
  if (state != lastState && millis() - lastChange > 50) {
    if (state == LOW) pressed = true;            // LOW = pressed (pull-up)
    lastChange = millis();
    lastState = state;
  }
  return pressed;
}

// Next n on each button press
bool nChanged = false;
void checkButton() {
  if (buttonPressed()) {
    nIndex = (nIndex + 1) % 4;
    PATH_N = N_OPTIONS[nIndex];
    nChanged = true;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  Wire.begin(21, 22);                       // SDA, SCL
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found");
  }
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  randomSeed(42);
}

void loop() {
  // Switch: HIGH = Kalman ON, LOW (connected to GND) = Kalman OFF
  bool useKalman = digitalRead(SWITCH_PIN) == HIGH;

  checkButton();

  // True position from potentiometers
  float tx = analogRead(POT_X) / 4095.0 * ROOM_W;
  float ty = analogRead(POT_Y) / 4095.0 * ROOM_H;

  // Reset the average when the mode or the position changes
  static bool lastMode = true;
  static float lastX = -1, lastY = -1;
  if (nChanged || useKalman != lastMode || fabs(tx - lastX) > 0.05 || fabs(ty - lastY) > 0.05) {
    resetAverage();
    nChanged = false;
    lastMode = useKalman; lastX = tx; lastY = ty;
  }

  float raw[3], filt[3], d[3];
  for (int i = 0; i < 3; i++) {
    float trueDist = sqrt(sq(tx - BX[i]) + sq(ty - BY[i]));
    raw[i]  = simulateRssi(trueDist);
    filt[i] = kf[i].update(raw[i]);
    d[i] = rssiToDistance(useKalman ? filt[i] : raw[i]);
  }

  float x, y;
  if (!trilaterate(d, x, y)) return;
  float err = sqrt(sq(x - tx) + sq(y - ty));
  float avg = addError(err);
  showAccuracy(avg);

  // Serial Monitor: the same information as on the OLED
  Serial.printf("True (%.2f, %.2f) | Est (%.2f, %.2f) | Err %.2f m | Avg %.2f m | Kalman %s | n %.1f\n",
                tx, ty, x, y, err, avg, useKalman ? "ON" : "OFF", PATH_N);

  // OLED
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("BLE Trilateration");
  display.printf("True: %.2f, %.2f\n", tx, ty);
  display.printf("Est : %.2f, %.2f\n", x, y);
  display.printf("Err : %.2f m\n", err);
  display.printf("Avg : %.2f m\n", avg);
  display.printf("Kalman: %s  n=%.1f\n", useKalman ? "ON" : "OFF", PATH_N);
  display.display();

  // Wait 0.2 s, but keep checking the button so short clicks are not missed
  for (int i = 0; i < 20; i++) { checkButton(); delay(10); }
}

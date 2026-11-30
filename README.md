# BLE RSSI Indoor Trilateration Node

An indoor positioning node that estimates its location from the Bluetooth Low Energy (BLE) signal strength (RSSI) of fixed ESP32 beacons, using a Kalman filter, the log-distance path-loss model and trilateration.

**Author:** Nargiza Akzholova · **Course:** Electronic Components and Circuits · **Type:** individual project

## Research question

> Which path-loss exponent model gives the lowest position error (in meters) in office rooms?

GPS does not work reliably indoors. BLE beacons are cheap and low-power, but RSSI is noisy and depends on the room. The path-loss exponent *n* describes how fast the signal weakens with distance (about 2 in free space, 2.5–4 indoors). This project measures how the choice of *n* affects the position error.

## How it works

![System architecture](docs/system_diagram.png)

1. **Beacons advertise.** Three ESP32 boards broadcast BLE packets named `BEACON_1`, `BEACON_2`, `BEACON_3` every 20–40 ms at a fixed transmit power.
2. **Scanner reads RSSI.** A fourth ESP32 scans continuously and records the RSSI (dBm) of each beacon.
3. **Kalman filter.** A 1D Kalman filter per beacon smooths the noisy RSSI.
4. **RSSI → distance.** Log-distance path-loss model, where *A* is the RSSI at 1 m:

   `d = 10 ^ ((A − RSSI) / (10 · n))`

5. **Trilateration.** Three distances and three known beacon positions give the (x, y) position by solving two linear equations.
6. **Online + offline.** The ESP32 computes the position in real time and prints a CSV log. The log is analysed offline in Python for many values of *n*.

## Repository structure

```
ble-rssi-indoor-trilateration/
├── firmware/
│   ├── beacon/beacon.ino                    # BLE beacon (upload to 3 boards)
│   ├── scanner/scanner.ino                  # positioning node for ESP32 beacons
│   ├── scanner_phones/scanner_phones.ino    # positioning node for phone beacons + data logging
│   ├── scanner_phones_oled/scanner_phones_oled.ino  # same, with OLED display and Kalman switch
│   └── scanner_phones_v4/scanner_phones_v4.ino      # phone-beacon scanner for Arduino ESP32 core 4.x (new BLE API)
├── simulation/
│   ├── wokwi_simulation/                    # basic version (used for the n tests)
│   │   ├── wokwi_simulation.ino
│   │   └── diagram.json
│   ├── wokwi_simulation_oled/               # extended version: OLED + Kalman ON/OFF switch
│   └── wokwi_simulation_full/               # full version: + button for n and RGB accuracy LED (live project)
│       ├── wokwi_simulation_oled.ino
│       ├── diagram.json
│       └── libraries.txt
├── analysis/
│   ├── offline_trilateration.py             # offline analysis of RSSI logs
│   ├── requirements.txt
│   ├── sample_log.csv                       # example log (simulated)
│   └── results/
│       ├── error_vs_n.png
│       └── results.txt
└── docs/
    ├── MT_Project_Progress_Report.pdf       # progress report
    ├── system_diagram.png
    └── images/                              # simulation screenshots
```

## Hardware (for a real build)

This project was implemented and tested in the Wokwi simulator. The components below and the firmware in `firmware/` are provided so that the system can be built on real hardware; the firmware has not yet been tested on a physical board.


| Component | Qty | Role | Key specifications |
| --- | --- | --- | --- |
| ESP32-WROOM-32 DevKit V1 | 4 | 3 beacons + 1 scanner | Dual-core 240 MHz, 520 KB SRAM, 4 MB flash, Wi-Fi + Bluetooth 4.2 (BLE), 3.3 V logic, 5 V USB |
| USB power bank | 3 | Powers the beacons | 5 V, ≥ 1 A |
| USB data cables | 4 | Power and programming | Must support data, not charge-only |
| Laptop | 1 | Programming, logging, analysis | Arduino IDE, Python 3 |
| Measuring tape | 1 | Ground truth | Beacon and test-point positions |

No external wiring is needed: the BLE radio and antenna are on the ESP32 board.

## Setup and usage

### 1. Firmware (for a real build, not yet tested on hardware)

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Add ESP32 support: *Settings → Additional boards manager URLs* →
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, then install **esp32** in *Boards Manager*.
3. Select board **ESP32 Dev Module** and the correct port.
4. Open `firmware/beacon/beacon.ino`, set `BEACON_NAME` to `BEACON_1` and upload. Repeat for `BEACON_2` and `BEACON_3` on the other boards.
5. Open `firmware/scanner/scanner.ino`, set the measured beacon positions (`BX`, `BY`) and upload to the fourth board.
6. Open the Serial Monitor at **115200 baud**. Each line is:
   `time_ms, rssi1, rssi2, rssi3, f1, f2, f3, d1, d2, d3, x, y`

**Calibration:** place the scanner 1 m from a beacon, average the filtered RSSI for one minute and write it to `TX_POWER`.

**Arduino ESP32 core version:** core 4.x has a new Bluetooth library (`#include <BLE.h>`). Use `firmware/scanner_phones_v4` with core 4.x; the other firmware files are for cores 2.x–3.x.

### 1b. Low-cost setup: phones as beacons

Instead of three ESP32 beacons, three phones can broadcast iBeacon packets (for example with the *Beacon Simulator* app on Android). Set the same **Major = 4321** on all phones and **Minor = 1, 2, 3**. Upload `firmware/scanner_phones/scanner_phones.ino` to one ESP32.

- **Online:** the Serial Monitor shows the estimated position every second.
- **Logging:** stand at a test point, type its true position (for example `1.2 1.0`) in the Serial Monitor and press Enter (line ending: *Newline*). The scanner prints 40 CSV rows. Save the whole Serial Monitor output as a `.csv` file; lines starting with `#` are ignored by the analysis script.
- **Calibration:** each phone has its own transmit power, so `TX_POWER` is set separately for each beacon (RSSI at 1 m).

### 2. Simulation (no hardware needed)

**Live simulation:** [wokwi.com/projects/482040527051031553](https://wokwi.com/projects/482040527051031553): open the link and press ▶.

To build it yourself:

1. Open [wokwi.com](https://wokwi.com) → new **ESP32** project.
2. Paste `simulation/wokwi_simulation/diagram.json` into the *diagram.json* tab and `wokwi_simulation.ino` into *sketch.ino*.
3. Press ▶. Turn the potentiometers to move the scanner in the room; the Serial Monitor shows the true position, the estimate and the error.

The simulation was first attempted in Tinkercad Circuits, but Tinkercad supports only Arduino boards and has no ESP32 or Bluetooth, so Wokwi was used instead. Wokwi does not simulate the BLE radio either, so RSSI is generated from the path-loss model (true room exponent 2.7) with ±4 dB noise.

#### Extended version: OLED display and Kalman switch

![Extended circuit](docs/images/wokwi_06_circuit_oled_switch.png)

`simulation/wokwi_simulation_oled` adds a 128×64 SSD1306 OLED display and a slide switch. The OLED shows the true and estimated position, the current error and the average error over the last 25 readings. The switch turns the Kalman filter on and off, so the effect of the filter can be seen directly. The Serial Monitor prints the same values as the OLED, one line every 0.2 s.

| Part | Part pin | ESP32 pin |
| --- | --- | --- |
| Potentiometer X | VCC / GND / SIG | 3V3 / GND / GPIO 34 |
| Potentiometer Y | VCC / GND / SIG | 3V3 / GND / GPIO 35 |
| OLED SSD1306 | VCC / GND / SCL / SDA | 3V3 / GND / GPIO 22 / GPIO 21 |
| Slide switch | pin 1 / pin 2 | GND / GPIO 4 |

Libraries (Wokwi *Library Manager*): **Adafruit SSD1306** and **Adafruit GFX Library**.

#### Full version: button for n and RGB accuracy LED

`simulation/wokwi_simulation_full` is the version in the live Wokwi project. It adds:

- a **push button** that cycles the path-loss exponent used by the estimator (2.0 → 2.5 → 2.7 → 3.0), so the research question can be tested live without editing the code;
- an **RGB LED** that shows the accuracy of the average error: green below 0.5 m, yellow below 1.0 m, red above 1.0 m.

| Part | Part pin | ESP32 pin |
| --- | --- | --- |
| Push button | pin 1 / pin 2 | GPIO 18 / GND |
| RGB LED (common cathode) | R / G / B (each through 220 Ω) / COM | GPIO 25 / GPIO 26 / GPIO 27 / GND |

Live demo in the full version (scanner placed at the corner (0, 0) next to BEACON_1):

| n = 2.7, Kalman ON | n = 2.0, Kalman ON | n = 3.0, Kalman OFF |
| --- | --- | --- |
| ![n=2.7 on](docs/images/wokwi_11_full_n2.7_on.png) | ![n=2.0 on](docs/images/wokwi_12_full_n2.0_on.png) | ![n=3.0 off](docs/images/wokwi_13_full_n3.0_off.png) |
| Avg ≈ 0.55 m, LED yellow | Avg ≈ 6.3 m, LED red | Avg ≈ 0.8 m, LED yellow |

### 3. Offline analysis

```bash
cd analysis
pip install -r requirements.txt
python offline_trilateration.py sample_log.csv     # example data
python offline_trilateration.py my_log.csv         # your measurements
```

Log format: `point, true_x, true_y, rssi1, rssi2, rssi3`. The script prints the mean error for every *n* from 1.6 to 4.0 and saves `results/error_vs_n.png`.

## Results so far

**Online test in Wokwi** (true position 1.20 m, 1.01 m; 7 readings per value):

| Path-loss exponent n | Mean error (m) |
| --- | --- |
| 2.0 | 3.00 |
| 2.5 | 0.40 |
| 2.7 | 0.36 |
| 3.0 | 0.38 |

<details>
<summary>Simulation screenshots</summary>

| n = 2.0 | n = 2.5 |
| --- | --- |
| ![n=2.0](docs/images/wokwi_02_test_point_n2.0.png) | ![n=2.5](docs/images/wokwi_03_test_point_n2.5.png) |
| **n = 2.7** | **n = 3.0** |
| ![n=2.7](docs/images/wokwi_04_test_point_n2.7.png) | ![n=3.0](docs/images/wokwi_05_test_point_n3.0.png) |

The centre of the room was not used as a test point: there all three beacons are at the same distance, so model errors cancel out ([screenshot](docs/images/wokwi_01_center_point_n2.0.png)).

</details>

**Kalman filter ON vs OFF** (extended simulation, same test point, n = 2.7, mean of 25 readings):

| Kalman filter | Mean error (m) |
| --- | --- |
| ON | 0.25 |
| OFF | 0.86 |

Without the filter the error is about 3.4 times larger, and the estimate sometimes jumps outside the room.

| Kalman ON | Kalman OFF |
| --- | --- |
| ![Kalman ON](docs/images/wokwi_09_kalman_on.png) | ![Kalman OFF](docs/images/wokwi_10_kalman_off.png) |

**Offline analysis** (simulated log, 9 test points, 60 scans each):

| Path-loss exponent n | Mean error (m) |
| --- | --- |
| 2.0 | 3.50 |
| 2.5 | 0.68 |
| 2.7 | 0.36 |
| 2.8 | 0.34 |
| 3.0 | 0.45 |
| 3.5 | 0.76 |

![Error vs n](analysis/results/error_vs_n.png)

The lowest error is reached when *n* is close to the true room value (2.7). Underestimating *n* is much worse than overestimating it. About 0.3 m of error remains from RSSI noise for any *n*. These results come from simulation; real office measurements are the next step.

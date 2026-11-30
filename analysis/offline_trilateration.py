"""
Offline trilateration analysis for the BLE RSSI Indoor Trilateration Node.

Reads an RSSI log (CSV) recorded at test points with known true positions,
applies the same Kalman filter as the ESP32, and runs trilateration for many
path-loss exponents n. Reports the mean position error (m) for each n and
the n with the lowest error.

CSV format (one row per scan):  point,true_x,true_y,rssi1,rssi2,rssi3
(the Serial Monitor output of scanner_phones.ino can be saved as is: lines
starting with "#" are ignored)
If no CSV is given, a simulated log is generated (same model as Wokwi).

Usage:
    python offline_trilateration.py            # simulated demo data
    python offline_trilateration.py sample_log.csv   # example log
    python offline_trilateration.py my_log.csv       # real measurements
"""
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---------- Settings (same as on the ESP32) ----------
TX_POWER = np.array([-59.0, -59.0, -59.0])   # RSSI at 1 m per beacon (dBm), from calibration
BEACONS = np.array([[0.0, 0.0],          # BEACON_1
                    [5.0, 0.0],          # BEACON_2
                    [0.0, 4.0]])         # BEACON_3
N_VALUES = np.round(np.arange(1.6, 4.01, 0.1), 1)   # exponents to test
SKIP = 10                                 # first samples per point (filter warm-up)


def kalman_filter(z, q=0.5, r=9.0):
    """1D Kalman filter, identical to the firmware version."""
    x, p = z[0], 1.0
    out = [x]
    for value in z[1:]:
        p += q
        k = p / (p + r)
        x += k * (value - x)
        p *= (1 - k)
        out.append(x)
    return np.array(out)


def rssi_to_distance(rssi, n):
    return 10 ** ((TX_POWER - rssi) / (10 * n))


def trilaterate(d):
    """Linearised trilateration for 3 beacons."""
    (x1, y1), (x2, y2), (x3, y3) = BEACONS
    A = np.array([[2 * (x2 - x1), 2 * (y2 - y1)],
                  [2 * (x3 - x2), 2 * (y3 - y2)]])
    b = np.array([d[0]**2 - d[1]**2 - x1**2 + x2**2 - y1**2 + y2**2,
                  d[1]**2 - d[2]**2 - x2**2 + x3**2 - y2**2 + y3**2])
    return np.linalg.solve(A, b)


def simulate_log(n_true=2.7, noise_db=4.0, samples=60, seed=42):
    """Generates a log like the one the scanner would record."""
    rng = np.random.default_rng(seed)
    points = [(x, y) for x in (1.0, 2.5, 4.0) for y in (1.0, 2.0, 3.0)]
    rows = []
    for i, (tx, ty) in enumerate(points):
        dist = np.maximum(np.linalg.norm(BEACONS - [tx, ty], axis=1), 0.1)
        for _ in range(samples):
            rssi = TX_POWER - 10 * n_true * np.log10(dist) \
                   + rng.uniform(-noise_db, noise_db, 3)
            rows.append([i + 1, tx, ty, *rssi])
    return pd.DataFrame(rows, columns=["point", "true_x", "true_y",
                                       "rssi1", "rssi2", "rssi3"])


def analyse(log):
    results = []
    for n in N_VALUES:
        errors = []
        for _, g in log.groupby("point"):
            filt = np.column_stack([kalman_filter(g[c].values)
                                    for c in ("rssi1", "rssi2", "rssi3")])
            true = g[["true_x", "true_y"]].values[0]
            for f in filt[SKIP:]:
                est = trilaterate(rssi_to_distance(f, n))
                errors.append(np.linalg.norm(est - true))
        results.append((n, np.mean(errors)))
    return pd.DataFrame(results, columns=["n", "mean_error_m"])


if __name__ == "__main__":
    if len(sys.argv) > 1:
        log = pd.read_csv(sys.argv[1], comment="#")   # "#" lines = scanner messages
        source = sys.argv[1]
    else:
        log = simulate_log()
        source = "simulated data (n_true = 2.7, noise +/-4 dB)"

    res = analyse(log)
    best = res.loc[res.mean_error_m.idxmin()]
    print(f"Source: {source}")
    print(f"Test points: {log.point.nunique()}, samples: {len(log)}\n")
    print(res.to_string(index=False, float_format="%.2f"))
    print(f"\nBest path-loss exponent: n = {best.n:.1f}, "
          f"mean error = {best.mean_error_m:.2f} m")

    plt.figure(figsize=(7, 4))
    plt.plot(res.n, res.mean_error_m, marker="o")
    plt.axvline(best.n, linestyle="--", color="gray")
    plt.xlabel("Path-loss exponent n")
    plt.ylabel("Mean position error (m)")
    plt.title("Position error vs path-loss exponent")
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig("results/error_vs_n.png", dpi=150)
    print("Plot saved: results/error_vs_n.png")

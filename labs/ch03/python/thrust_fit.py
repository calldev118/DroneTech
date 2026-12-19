"""Fit thrust = k * RPM^2 to thrust-stand data and find RD-2's hover RPM.

Worked example 3.2. Run:  python3 labs/ch03/python/thrust_fit.py
Needs numpy and matplotlib (inside your venv, see section 3.2).
"""
import csv
from pathlib import Path

import numpy as np

G = 9.80665                      # standard gravity, m/s^2
HERE = Path(__file__).resolve().parent


def load(path):
    """Read rpm and thrust (grams) from the CSV, skipping '#' comment lines."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(line for line in f if not line.startswith("#"))]
    rpm = np.array([float(r["rpm"]) for r in rows])
    thrust_N = np.array([float(r["thrust_g"]) for r in rows]) / 1000 * G
    return rpm, thrust_N


def fit_k(rpm, thrust_N):
    """Least-squares k for thrust = k * rpm^2 (a line through the origin in x = rpm^2)."""
    x = rpm ** 2
    return np.sum(x * thrust_N) / np.sum(x * x)


def main():
    rpm, thrust_N = load(HERE / "thrust_test.csv")
    k = fit_k(rpm, thrust_N)                       # N per RPM^2
    model_N = k * rpm ** 2
    err_pct = 100 * (thrust_N - model_N) / model_N
    print(f"k = {k:.4e} N/RPM^2")
    for r, t, m, e in zip(rpm, thrust_N, model_N, err_pct):
        print(f"  {r:6.0f} RPM  measured {t:5.2f} N  model {m:5.2f} N  error {e:+5.1f} %")
    print(f"largest error: {np.max(np.abs(err_pct)):.1f} %")

    mass_kg = 1.762                                # RD-2 mass budget (Chapter 1)
    hover_per_motor_N = mass_kg * G / 4
    hover_rpm = np.sqrt(hover_per_motor_N / k)
    print(f"RD-2 hover: {hover_per_motor_N:.2f} N per motor at {hover_rpm:,.0f} RPM")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        xs = np.linspace(0, 10000, 200)
        plt.plot(rpm, thrust_N, "o", label="measured")
        plt.plot(xs, k * xs ** 2, "-", label="fit: T = k RPM$^2$")
        plt.xlabel("RPM"); plt.ylabel("Thrust (N)"); plt.legend(); plt.grid(alpha=0.3)
        plt.savefig(HERE / "thrust_fit.png", dpi=150)
        print("plot saved:", HERE / "thrust_fit.png")
    except ImportError:
        print("(matplotlib not installed: no plot)")


if __name__ == "__main__":
    main()

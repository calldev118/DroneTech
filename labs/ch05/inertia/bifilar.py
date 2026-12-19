"""Lab 5.1: measure a moment of inertia with a bifilar pendulum (book Chapter 5, section 5.3).

Hang the object level from two parallel threads of length L, a distance D apart, with the
CG exactly half-way between them. Twist it a little (under 10 deg) about the vertical and
let go. Time N full swings. Then

    I = m g D^2 T^2 / (16 pi^2 L)

  python3 bifilar.py                                   # demonstration with simulated data
  python3 bifilar.py --mass 1.012 --d 0.20 --length 0.60 --time 31.6 --swings 20
  python3 bifilar.py --mass 1.012 --d 0.20 --length 0.60 --csv gyro.csv   # phyphox export
"""
import argparse
import csv
import math

import numpy as np
from scipy.integrate import solve_ivp

G = 9.80665


def inertia_from_period(m, D, L, T):
    return m * G * D ** 2 * T ** 2 / (16 * math.pi ** 2 * L)


def period_from_inertia(m, D, L, I):
    return 4 * math.pi * math.sqrt(I * L / (m * G)) / D


def simulate(m, D, L, I, amp_deg, t_end=30.0, damping=0.0, fs=100.0):
    """Exact (large-angle) twist of a bifilar pendulum.

    Twisting by theta lifts the object by u = L - sqrt(L^2 - 2 R^2 (1 - cos theta)), R = D/2.
    Lagrange: (I + m u'^2) theta'' + m u' u'' theta'^2 + m g u' + c theta' = 0.
    """
    R = D / 2

    def u_d(th):
        s = L * L - 2 * R * R * (1 - math.cos(th))
        root = math.sqrt(s)
        du = R * R * math.sin(th) / root
        ddu = R * R * math.cos(th) / root + (R * R * math.sin(th)) ** 2 / root ** 3
        return du, ddu

    def f(t, y):
        th, w = y
        du, ddu = u_d(th)
        acc = -(m * du * ddu * w * w + m * G * du + damping * w) / (I + m * du * du)
        return [w, acc]

    t = np.arange(0, t_end, 1 / fs)
    sol = solve_ivp(f, (0, t_end), [math.radians(amp_deg), 0.0], t_eval=t, rtol=1e-10, atol=1e-12)
    return sol.t, sol.y[0], sol.y[1]


def period_from_signal(t, x, smooth_s=0.1):
    """Mean period from upward zero crossings of a (smoothed) signal.

    A moving average over smooth_s seconds removes sensor noise, and a crossing only counts
    after the signal has gone clearly negative (hysteresis), so noise cannot add crossings.
    """
    x = np.asarray(x, float) - np.mean(x)
    n = max(1, int(round(smooth_s / (t[1] - t[0]))))
    x = np.convolve(x, np.ones(n) / n, mode="same")
    h = 0.2 * np.std(x)
    tc, armed = [], False
    for i in range(n, len(x) - n):
        if x[i] < -h:
            armed = True
        if armed and x[i] < 0 <= x[i + 1]:
            tc.append(t[i] - x[i] * (t[i + 1] - t[i]) / (x[i + 1] - x[i]))
            armed = False
    if len(tc) < 3:
        raise ValueError("fewer than 3 swings found")
    return (tc[-1] - tc[0]) / (len(tc) - 1), len(tc) - 1


def read_phyphox(path):
    """phyphox 'Gyroscope' export: Time (s), Gyroscope x/y/z (rad/s). Uses the busiest axis."""
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    head, data = rows[0], np.array([[float(v) for v in r[:4]] for r in rows[1:] if r])
    k = 1 + int(np.argmax(np.std(data[:, 1:4], axis=0)))
    return data[:, 0], data[:, k], head[k]


def error_budget(m, D, L, T, dm, dD, dL, dT):
    """Relative error of I from each measurement (I ~ m D^2 T^2 / L)."""
    parts = {"mass": dm / m, "thread spacing D (x2)": 2 * dD / D, "length L": dL / L,
             "period T (x2)": 2 * dT / T}
    return parts, math.sqrt(sum(v * v for v in parts.values()))


def demo():
    print("1. RD-2 (Izz 0.0231 kg m^2 from inertia_tensor.py), threads D = 0.30 m, L = 1.00 m")
    T = period_from_inertia(1.762, 0.30, 1.0, 0.0231)
    print(f"   expected period {T:.3f} s; 20 swings take {20 * T:.1f} s")

    print("\n2. A hardbound book you can try today: 1.012 kg, 0.280 x 0.210 m, D = 0.20 m, "
          "L = 0.60 m")
    m, a, b, D, L = 1.012, 0.280, 0.210, 0.20, 0.60
    I_true = m * (a * a + b * b) / 12
    T = period_from_inertia(m, D, L, I_true)
    print(f"   I from its shape m(a^2+b^2)/12 = {I_true:.5f} kg m^2 -> period {T:.3f} s")

    print("\n3. Period against amplitude (exact large-angle simulation of the book)")
    for amp in (5, 10, 20, 30, 45):
        t, th, w = simulate(m, D, L, I_true, amp, t_end=20)
        Tm, n = period_from_signal(t, th)
        print(f"   {amp:2d} deg: period {Tm:.4f} s -> I {inertia_from_period(m, D, L, Tm):.5f} "
              f"({(inertia_from_period(m, D, L, Tm) / I_true - 1) * 100:+.2f} %)")

    print("\n4. A phone on the book records its gyroscope (simulated: 100 Hz, noise 0.02 rad/s, "
          "light damping)")
    mp, Ip = 0.180, 0.180 * (0.150 ** 2 + 0.075 ** 2) / 12          # phone, centred on the book
    rng = np.random.default_rng(5)
    t, th, w = simulate(m + mp, D, L, I_true + Ip, 8, t_end=25, damping=0.0004)
    gyro = w + rng.normal(0, 0.02, w.size)
    Tm, n = period_from_signal(t, gyro)
    I_meas = inertia_from_period(m + mp, D, L, Tm)
    print(f"   {n} swings, period {Tm:.4f} s -> I {I_meas:.5f} kg m^2 (book + phone); "
          f"minus the phone's {Ip:.5f} -> book {I_meas - Ip:.5f} (true {I_true:.5f})")

    print("\n5. Error budget with a stopwatch (20 swings, reaction time 0.2 s), ruler +-1 mm, "
          "kitchen scale +-1 g")
    parts, tot = error_budget(m, D, L, T, 0.001, 0.001, 0.002, 0.2 / 20)
    for k, v in parts.items():
        print(f"   {k:22s} {v * 100:5.2f} %")
    print(f"   total (root-sum-square) {tot * 100:.2f} %")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mass", type=float, help="kg")
    ap.add_argument("--d", type=float, help="thread spacing D, m")
    ap.add_argument("--length", type=float, help="thread length L, m")
    ap.add_argument("--time", type=float, help="stopwatch time for --swings full swings, s")
    ap.add_argument("--swings", type=int, default=20)
    ap.add_argument("--csv", help="phyphox gyroscope CSV")
    a = ap.parse_args()
    if a.mass is None:
        demo()
    else:
        if a.csv:
            t, x, name = read_phyphox(a.csv)
            T, n = period_from_signal(t, x)
            print(f"{a.csv}: column '{name}', {n} swings, period {T:.4f} s")
        else:
            T = a.time / a.swings
            print(f"period {T:.4f} s from {a.swings} swings")
        print(f"I = {inertia_from_period(a.mass, a.d, a.length, T):.5f} kg m^2")

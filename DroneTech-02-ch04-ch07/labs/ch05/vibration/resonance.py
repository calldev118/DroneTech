"""Vibration and resonance on RD-2 (book Chapter 5, section 5.7).

  python3 resonance.py

1. A mass-spring-damper and its twin, the series RLC circuit.
2. Where the shaking comes from: propeller imbalance at 1x and 2x the rotor frequency.
3. Soft-mounting the flight controller: transmissibility.
4. The washing machine: a rotating imbalance spinning up through resonance.
5. A simulated accelerometer: spectrum and ArduPilot's VIBE number.
"""
import math

import numpy as np
from scipy.integrate import solve_ivp

RPM_HOVER = 6017
F1 = RPM_HOVER / 60                      # once per revolution, Hz


def magnification(r, zeta):
    """Displacement amplitude / static deflection for a force at frequency ratio r = f / f_n."""
    return 1 / np.sqrt((1 - r ** 2) ** 2 + (2 * zeta * r) ** 2)


def transmissibility(r, zeta):
    """Motion (or force) passed through a spring-damper mount."""
    return np.sqrt((1 + (2 * zeta * r) ** 2) / ((1 - r ** 2) ** 2 + (2 * zeta * r) ** 2))


def mount_design(m, fn, zeta):
    wn = 2 * math.pi * fn
    k = m * wn ** 2
    c = 2 * zeta * math.sqrt(k * m)
    return k, c


def spin_up(m=0.5, fn=5.0, zeta=0.05, mu_e=0.002, f_end=15.0, t_end=12.0):
    """Washing machine: imbalance m_u e spinning from 0 to f_end Hz in t_end s.

    m x'' + c x' + k x = m_u e Omega^2 cos(phi), phi = integral of Omega.
    """
    k, c = mount_design(m, fn, zeta)
    alpha = 2 * math.pi * f_end / t_end              # rad/s^2

    def f(t, y):
        x, v, = y[0], y[1]
        om = alpha * t
        phi = 0.5 * alpha * t * t
        F = mu_e * (om * om * math.cos(phi) + alpha * math.sin(phi))
        return [v, (F - c * v - k * x) / m]

    t = np.linspace(0, t_end, 12000)
    sol = solve_ivp(f, (0, t_end), [0, 0], t_eval=t, rtol=1e-8, atol=1e-11, max_step=1e-3)
    return t, sol.y[0], alpha * t / (2 * math.pi)


def lowpass(x, fc, fs):
    """First-order low-pass filter, like ArduPilot's LowPassFilter."""
    a = 1 - math.exp(-2 * math.pi * fc / fs)
    y = np.empty_like(x)
    acc = x[0]
    for i, v in enumerate(x):
        acc += a * (v - acc)
        y[i] = acc
    return y


def vibe_metric(az, fs):
    """ArduPilot VIBE: sqrt( LPF_2Hz( (a - LPF_5Hz(a))^2 ) ), AP_InertialSensor.cpp."""
    floor = lowpass(az, 5.0, fs)
    return np.sqrt(lowpass((az - floor) ** 2, 2.0, fs))


def fake_imu(amp1, amp2, fs=1000.0, t_end=4.0, noise=0.6, seed=2):
    """z accelerometer of a hovering drone: gravity, 1x and 2x vibration, sensor noise."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, t_end, 1 / fs)
    az = (-9.807 + amp1 * np.sin(2 * np.pi * F1 * t) + amp2 * np.sin(2 * np.pi * 2 * F1 * t + 0.7)
          + rng.normal(0, noise, t.size))
    return t, az


def top_peaks(fr, A, n=2, min_sep=20.0):
    """The n tallest local maxima of a spectrum, at least min_sep Hz apart."""
    order = np.argsort(A)[::-1]
    found = []
    for i in order:
        if all(abs(fr[i] - f) > min_sep for f in found):
            found.append(fr[i])
        if len(found) == n:
            break
    return sorted(found)


def spectrum(x, fs):
    x = (x - np.mean(x)) * np.hanning(len(x))
    X = np.abs(np.fft.rfft(x)) * 2 / np.sum(np.hanning(len(x)))
    return np.fft.rfftfreq(len(x), 1 / fs), X


if __name__ == "__main__":
    m, fn, zeta = 0.060, 30.0, 0.10
    k, c = mount_design(m, fn, zeta)
    print(f"1. Flight controller on 4 dampers: m {m * 1000:.0f} g, f_n {fn} Hz, zeta {zeta}")
    print(f"   k = m (2 pi f_n)^2 = {k:.0f} N/m in all ({k / 4:.0f} N/m each), c = {c:.3f} N s/m")
    print(f"   RLC twin: L = m = {m} H, C = 1/k = {1 / k * 1e6:.0f} uF, R = c = {c:.3f} ohm "
          f"-> f0 = 1/(2 pi sqrt(LC)) = {1 / (2 * math.pi * math.sqrt(m / k)):.1f} Hz, "
          f"Q = 1/(2 zeta) = {1 / (2 * zeta):.0f}")

    print(f"\n2. Hover {RPM_HOVER} rpm = {F1:.1f} Hz (1x); two blades -> {2 * F1:.1f} Hz (2x)")
    om = 2 * math.pi * F1
    for mu_g, e in ((0.05, 0.10), (0.1, 0.10), (0.3, 0.10)):
        F = mu_g / 1000 * e * om * om
        print(f"   {mu_g} g of imbalance at {e * 100:.0f} cm -> rotating force {F:.2f} N "
              f"({F / 4.32 * 100:.0f} % of the motor's hover thrust)")

    print("\n3. Transmissibility of the mount (fraction of frame vibration reaching the FC)")
    for z in (0.05, 0.1, 0.2, 0.5):
        tr1 = transmissibility(F1 / fn, z)
        tr2 = transmissibility(2 * F1 / fn, z)
        tr_n = transmissibility(1.0, z)
        print(f"   zeta {z:4.2f}: at {fn:.0f} Hz x{tr_n:5.2f}, at {F1:.0f} Hz x{tr1:.3f}, "
              f"at {2 * F1:.0f} Hz x{tr2:.3f}")
    for f_mount in (20, 30, 60, 100, 150):
        print(f"   f_n {f_mount:3d} Hz, zeta 0.1: at {F1:.0f} Hz x{transmissibility(F1 / f_mount, 0.1):.2f}")

    t, x, f = spin_up()
    i = np.argmax(np.abs(x))
    print(f"\n4. Washing machine (f_n 5 Hz): largest swing {np.max(np.abs(x)) * 1000:.1f} mm at "
          f"{f[i]:.1f} Hz; at the end ({f[-1]:.0f} Hz) "
          f"{np.max(np.abs(x[-1000:])) * 1000:.1f} mm")

    fs = 1000.0
    for label, a1, a2 in (("balanced props, soft mount", 2.0, 1.0),
                          ("one prop out of balance, hard mount", 50.0, 15.0)):
        tt, az = fake_imu(a1, a2, fs=fs)
        v = vibe_metric(az, fs)
        fr, A = spectrum(az, fs)
        peaks = top_peaks(fr, A)
        print(f"\n5. {label}: VIBE z settles at {np.mean(v[len(v) // 2:]):.1f} m/s^2 "
              f"(ArduPilot: < 30 good, > 60 trouble); spectrum peaks at "
              f"{', '.join(f'{p:.0f}' for p in peaks)} Hz")

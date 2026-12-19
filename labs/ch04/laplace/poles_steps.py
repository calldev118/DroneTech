"""Poles, damping and step responses (book Chapter 4, section 4.4).

  python3 poles_steps.py

1. First-order lag (a motor, an RC filter): G(s) = 1 / (tau s + 1).
2. Second order (the altitude loop of section 4.2):
   G(s) = wn^2 / (s^2 + 2 zeta wn s + wn^2), with wn = sqrt(kp),
   zeta = kd / (2 wn).  Poles s = -zeta wn +- j wn sqrt(1 - zeta^2).
   Overshoot = exp(-zeta pi / sqrt(1 - zeta^2)); settling (2 %) ~ 4 / (zeta wn).
Each result is checked against SciPy's step response.
"""
import numpy as np
from scipy import signal


def first_order(tau=0.05):
    sys = signal.TransferFunction([1], [tau, 1])
    t, y = signal.step(sys, T=np.linspace(0, 6 * tau, 601))
    for k in (1, 3, 5):
        i = np.argmin(abs(t - k * tau))
        print(f"   t = {k} tau = {t[i] * 1000:5.0f} ms: {100 * y[i]:5.1f} % "
              f"(formula {100 * (1 - np.exp(-k)):5.1f} %)")


def second_order(kp, kd):
    wn, zeta = np.sqrt(kp), kd / (2 * np.sqrt(kp))
    sys = signal.TransferFunction([kp], [1, kd, kp])
    poles = np.roots([1, kd, kp])
    t, y = signal.step(sys, T=np.linspace(0, 15, 3001))
    os_sim = 100 * (y.max() - 1)
    os_formula = (100 * np.exp(-zeta * np.pi / np.sqrt(1 - zeta ** 2))
                  if zeta < 1 else 0.0)
    outside = np.where(np.abs(y - 1) > 0.02)[0]
    ts = t[outside[-1] + 1] if len(outside) else 0.0
    print(f"   kp {kp}, kd {kd}: poles {np.round(poles, 3)}, wn {wn:.2f}, "
          f"zeta {zeta:.2f}\n      overshoot {os_sim:5.1f} % (formula "
          f"{os_formula:5.1f} %), 2 % settling {ts:5.2f} s "
          f"(4/(zeta wn) = {4 / (zeta * wn):5.2f} s)")


def main():
    print("1. first-order lag, tau = 50 ms (a motor answering a step):")
    first_order()
    print("2. altitude loop as a second-order system:")
    for kp, kd in ((4, 1), (4, 2.8), (4, 4)):
        second_order(kp, kd)


if __name__ == "__main__":
    main()

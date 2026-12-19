"""Euler, semi-implicit Euler and RK4 (book Chapter 4, sections 4.3 and 4.8).

  python3 integrators.py

Test problem with an exact answer: RD-2 falls after a motor failure.
    m dv/dt = m g - k v^2,   k = 0.5 rho Cd A
Exact: v(t) = v_t tanh(g t / v_t),  x(t) = (v_t^2 / g) ln cosh(g t / v_t),
with terminal speed v_t = sqrt(m g / k).
Also: an undamped oscillator, where plain Euler gains energy every step.
"""
import numpy as np

G, RHO = 9.807, 1.225
MASS_KG = 1.762
CDA_M2 = 0.05                 # assumed drag area of a tumbling quad (Ch 7)
K = 0.5 * RHO * CDA_M2
VT = np.sqrt(MASS_KG * G / K)


def f(t, y):
    """State y = [height fallen x, speed v]."""
    x, v = y
    return np.array([v, G - K / MASS_KG * v * abs(v)])


def exact(t):
    return np.array([VT ** 2 / G * np.log(np.cosh(G * t / VT)),
                     VT * np.tanh(G * t / VT)])


def euler(f, y, t, h):
    return y + h * f(t, y)


def semi_implicit(f, y, t, h):
    """Speed first, then position with the NEW speed (ArduPilot SITL)."""
    v = y[1] + h * f(t, y)[1]
    return np.array([y[0] + h * v, v])


def rk4(f, y, t, h):
    k1 = f(t, y)
    k2 = f(t + h / 2, y + h / 2 * k1)
    k3 = f(t + h / 2, y + h / 2 * k2)
    k4 = f(t + h, y + h * k3)
    return y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def run(step, f, y0, t_end, h):
    y, t, out = np.array(y0, float), 0.0, [np.array(y0, float)]
    for _ in range(int(round(t_end / h))):
        y = step(f, y, t, h)
        t += h
        out.append(y)
    return np.array(out)


def oscillator(t, y, w=2 * np.pi):
    """x'' = -w^2 x: a weight on a spring, 1 Hz."""
    return np.array([y[1], -w ** 2 * y[0]])


def main():
    print(f"terminal speed v_t = {VT:.1f} m/s (Cd A = {CDA_M2} m^2)")
    t_end = 3.0
    ex = exact(t_end)
    print(f"exact after {t_end} s: fallen {ex[0]:.4f} m, speed {ex[1]:.4f} m/s")
    for h in (0.1, 0.01, 0.001):
        row = []
        for name, step in (("Euler", euler), ("semi-impl.", semi_implicit),
                           ("RK4", rk4)):
            y = run(step, f, [0, 0], t_end, h)[-1]
            row.append(f"{name} {abs(y[0] - ex[0]):.2e}")
        print(f"h = {h:6.3f} s  height error (m):  " + "   ".join(row))
    # fall from the 120 m ceiling: time and impact speed (exact)
    t120 = VT / G * np.arccosh(np.exp(120 * G / VT ** 2))
    v120 = VT * np.tanh(G * t120 / VT)
    print(f"fall from 120 m: {t120:.2f} s, impact {v120:.1f} m/s, "
          f"energy {0.5 * MASS_KG * v120 ** 2:.0f} J "
          f"(no drag: {np.sqrt(2 * G * 120):.1f} m/s, "
          f"{MASS_KG * G * 120:.0f} J)")
    print("spring, 10 s at h = 0.01 s, amplitude at the end (exact 1.000):")
    for name, step in (("Euler", euler), ("semi-implicit", semi_implicit),
                       ("RK4", rk4)):
        y = run(step, oscillator, [1, 0], 10.0, 0.01)
        amp = np.sqrt(y[-1, 0] ** 2 + (y[-1, 1] / (2 * np.pi)) ** 2)
        print(f"   {name:14s} {amp:.3f}")


if __name__ == "__main__":
    main()

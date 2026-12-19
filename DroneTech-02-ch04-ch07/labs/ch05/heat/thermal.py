"""Heat in RD-2: battery, motor and a parked drone in the sun (book Chapter 5, section 5.8).

  python3 thermal.py

Lumped model (one temperature per part):
    m c dT/dt = P_in - h A (T - T_air) - eps sigma A (T^4 - T_air^4)
"""
import math

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq

SIGMA = 5.670e-8                  # Stefan-Boltzmann, W/(m^2 K^4)
K0 = 273.15

# 4S 5000 mAh pack, 155 x 48 x 35 mm, 520 g
PACK_M, PACK_C = 0.520, 1000.0    # kg, J/(kg K) (typical for LiPo cells)
PACK_A = 2 * (0.155 * 0.048 + 0.155 * 0.035 + 0.048 * 0.035)
PACK_R = 0.020                    # 4 cells x about 5 milliohm (measured in Ch 12)
EPS = 0.9


def heat_flow(T, P, h, A, t_air, eps=EPS):
    Tk, Ta = T + K0, t_air + K0
    conv = h * A * (T - t_air)
    rad = eps * SIGMA * A * (Tk ** 4 - Ta ** 4)
    return P - conv - rad, conv, rad


def pack_run(current, h, t_air=40.0, minutes=20.0, t0=None):
    P = current ** 2 * PACK_R
    t0 = t_air if t0 is None else t0

    def f(t, y):
        return [heat_flow(y[0], P, h, PACK_A, t_air)[0] / (PACK_M * PACK_C)]

    t = np.linspace(0, minutes * 60, 241)
    sol = solve_ivp(f, (0, t[-1]), [t0], t_eval=t, rtol=1e-8)
    return t / 60, sol.y[0], P


def steady(P, h, A, t_air, eps=EPS):
    return brentq(lambda T: heat_flow(T, P, h, A, t_air, eps)[0], t_air - 1, t_air + 400)


CASES = [  # label, current A, h W/(m^2 K)
    ("hover, 13.2 A, in the downwash", 13.2, 25),
    ("sport flying, 30 A, in the downwash", 30.0, 25),
    ("30 A on the bench, still air", 30.0, 8),
]

if __name__ == "__main__":
    print(f"Pack surface {PACK_A * 1e4:.0f} cm^2, heat capacity {PACK_M * PACK_C:.0f} J/K, "
          f"R {PACK_R * 1000:.0f} mOhm; ambient 40 C")
    for label, I, h in CASES:
        tm, T, P = pack_run(I, h)
        Ts = steady(P, h, PACK_A, 40.0)
        tau = PACK_M * PACK_C / (h * PACK_A) / 60
        print(f"  {label:36s} I^2R = {P:5.1f} W; after 20 min {T[-1]:5.1f} C; "
              f"steady {Ts:5.1f} C; time constant (convection only) {tau:4.0f} min")
    _, conv, rad = heat_flow(60.0, 0, 25, PACK_A, 40.0)
    print(f"  at 60 C in the downwash the pack sheds {conv:.1f} W by convection and "
          f"{rad:.1f} W by radiation")

    # Motor: 9.8 W lost per motor+ESC in hover (efficiency 0.80); say 7 W in the motor
    A_m = math.pi * 0.028 * 0.030 + 2 * math.pi * 0.014 ** 2
    for h in (30, 100):
        print(f"Motor (7 W, {A_m * 1e4:.0f} cm^2, h {h:3d}): steady {steady(7.0, h, A_m, 40.0):5.1f} C "
              "on a 40 C day")

    # Conduction through 1.5 mm of three materials under a 20 x 20 mm hot chip
    A_c, L = 0.02 * 0.02, 0.0015
    for name, k in (("aluminium", 205), ("FR-4 circuit board", 0.3), ("foam tape", 0.05)):
        print(f"Conduction through 1.5 mm of {name:18s} (k {k:6.2f} W/m K): "
              f"{k * A_c / L:8.3f} W per kelvin")

    # A black carbon top plate in Indian May sunshine, drone parked on the ground
    A_p = 0.14 * 0.14
    P_sun = 0.9 * 1000 * A_p
    Ts = steady(P_sun, 10, 2 * A_p, 40.0)
    print(f"Black top plate in the sun: absorbs {P_sun:.1f} W -> about {Ts:.0f} C "
          "(still air, both faces losing heat)")

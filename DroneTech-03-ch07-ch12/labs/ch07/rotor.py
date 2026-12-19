"""Shared numbers and data readers for Chapter 7 (propellers and rotors).

Every program in labs/ch07 imports this file. RD-2's rotor is modelled with
the APC Slow Flyer 10 x 4.7 propeller, whose shape and performance were
measured in the UIUC wind tunnel (data/get_uiuc.py downloads the files).

Coefficient conventions (both are used in practice, so both are here):
  propeller:  T = CT rho n^2 D^4,   P = CP rho n^3 D^5      (n in rev/s)
  rotor:      T = Ct rho A (Omega R)^2,  P = Cp rho A (Omega R)^3
  Ct = CT * 4 / pi^3 ,  Cp = CP * 4 / pi^4   (same propeller, same moment)
"""
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
UIUC = HERE / "data" / "uiuc"

G = 9.807                    # m/s^2 (as in Chapters 1 and 5)
RHO0 = 1.225                 # kg/m^3, ISA sea level
NU0 = 1.461e-5               # m^2/s, ISA sea level
A_SOUND = 340.3              # m/s, ISA sea level

# ---- RD-2 ------------------------------------------------------------------
RD2_MASS = 1.762             # kg, mass budget v1 (Ch 1)
RD2_ROTORS = 4
RD2_T_HOVER = RD2_MASS * G / RD2_ROTORS      # 4.32 N per rotor
RD2_D = 0.254                # m, 10-inch propeller
RD2_R = RD2_D / 2
RD2_A = math.pi * RD2_R ** 2                 # 0.0507 m^2
RD2_BLADES = 2
RD2_ARM_S = 0.159            # m, arm offset from the roll/pitch axes (Ch 4)
RD2_PROP_MASS = 0.013        # kg (Ch 5)
RD2_ETA_ME = 0.80            # motor + ESC efficiency (Ch 1 assumption)
RD2_PACK_WH = 74.0           # 4S 5000 mAh
RD2_USABLE = 0.80
PROP = "apcsf_10x4.7"        # RD-2's propeller in the data files

# ---- RD-3 (from Ch 6) ------------------------------------------------------
RD3_MASS = 3.5
RD3_V_CRUISE = 16.0          # m/s
RD3_DRAG_CRUISE = 2.82       # N, = thrust needed in level cruise (Ch 6)


def _table(path):
    rows = []
    for ln in Path(path).read_text().splitlines():
        parts = ln.split()
        try:
            rows.append([float(p) for p in parts])
        except ValueError:
            continue                              # header line
    return np.array(rows)


def geometry(prop=PROP):
    """Blade shape: arrays r/R, c/R and beta (deg)."""
    g = _table(UIUC / f"{prop}_geom.txt")
    return g[:, 0], g[:, 1], g[:, 2]


def static(prop=PROP):
    """Static test: arrays RPM, CT, CP (the first static file found)."""
    f = sorted(UIUC.glob(f"{prop}_static_*.txt"))[0]
    s = _table(f)
    return s[:, 0], s[:, 1], s[:, 2]


def dynamic(prop=PROP):
    """Forward-flight tests: {rpm: (J, CT, CP, eta)} from the file names."""
    out = {}
    for f in sorted(UIUC.glob(f"{prop}_*_*.txt")):
        tail = f.stem.split("_")[-1]
        if "static" in f.stem or "geom" in f.stem or not tail.isdigit():
            continue
        d = _table(f)
        out[int(tail)] = (d[:, 0], d[:, 1], d[:, 2], d[:, 3])
    return out


def diameter(prop):
    """Diameter in metres from a name such as apce_13x8 or da4022_9x6.75_3b."""
    size = [p for p in prop.split("_") if "x" in p][0]
    return float(size.split("x")[0]) * 0.0254


def thrust_power(prop, rpm, rho=RHO0):
    """Static thrust (N) and shaft power (W) at a given rpm from measured data."""
    r, ct, cp = static(prop)
    ct_i, cp_i = np.interp(rpm, r, ct), np.interp(rpm, r, cp)
    n, d = rpm / 60.0, diameter(prop)
    return ct_i * rho * n ** 2 * d ** 4, cp_i * rho * n ** 3 * d ** 5


def rpm_for_thrust(prop, thrust, rho=RHO0):
    """RPM that gives the requested static thrust (uses the measured CT(rpm))."""
    lo, hi = 500.0, 20000.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if thrust_power(prop, mid, rho)[0] < thrust:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def ideal_power(thrust, area, rho=RHO0):
    """Momentum-theory hover power T^1.5 / sqrt(2 rho A)."""
    return thrust ** 1.5 / math.sqrt(2 * rho * area)


def figure_of_merit(ct, cp):
    """FM from propeller-convention coefficients: sqrt(2/pi) CT^1.5 / CP."""
    return math.sqrt(2 / math.pi) * ct ** 1.5 / cp

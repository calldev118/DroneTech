"""A battery pack as an equivalent circuit (Section 12.2): OCV(SoC) + R0 + (R1 || C1), with heat.

    v = OCV(SoC) - i R0 - v1,      dv1/dt = (i R1 - v1) / tau1,     dSoC/dt = -i / (3600 Q)
    m c dT/dt = i^2 R0 + v1^2 / R1 - h A (T - T_air) - eps sigma A (T^4 - T_air^4)

R0 and R1 rise in the cold (Arrhenius) and near empty; Q falls in the cold (datasheet derating).
The load is a current, or a power (motors at a steady thrust draw a steady power, so their current
rises as the voltage falls). Run this file for a quick demonstration:

    python3 ecm/ecm.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import battery as b  # noqa: E402

SIGMA, EPS = 5.670e-8, 0.9


def simulate(load, t_end, cell=b.LIPO, s=4, p=1, dt=0.5, soc0=1.0, t_air=25.0, t0=None,
             h=b.H_DOWNWASH, area=b.PACK_AREA, mass=None, r_scale=1.0, q_scale=1.0,
             v_stop=None, thermal=True):
    """Simulate a pack of s cells in series and p in parallel.

    load(t) returns ("I", amps) or ("P", watts) at time t (s); discharge is positive.
    v_stop: stop when the terminal voltage per cell falls below it (None: run to t_end).
    The run also stops at SoC 0, the bottom of the OCV table.
    r_scale, q_scale: an aged pack (resistance up, capacity down).
    Returns a dict of numpy arrays: t, i, v (pack), v_cell, ocv (cell), soc, temp, ah, wh.
    """
    mass = mass if mass is not None else s * p * cell["mass"]
    a1 = None
    n = int(round(t_end / dt)) + 1
    out = {k: np.zeros(n) for k in ("t", "i", "v", "v_cell", "ocv", "soc", "temp", "ah", "wh",
                                    "r0")}
    soc, v1, temp = soc0, 0.0, (t_air if t0 is None else t0)
    ah = wh = 0.0
    k = 0
    for k in range(n):
        t = k * dt
        rf = b.r_temp_factor(temp) * b.r_soc_factor(soc) * r_scale
        r0 = s / p * cell["r0"] * rf
        r1 = s / p * cell["r1"] * rf
        tau = cell["tau1"]
        e = s * cell["ocv"](soc) - v1                    # source seen behind R0
        kind, val = load(t)
        if kind == "P":                                  # i (e - i r0) = P
            disc = e * e - 4 * r0 * val
            i = (e - math.sqrt(max(disc, 0.0))) / (2 * r0)
        else:
            i = val
        v = e - i * r0
        out["t"][k], out["i"][k], out["v"][k], out["v_cell"][k] = t, i, v, v / s
        out["ocv"][k], out["soc"][k], out["temp"][k] = cell["ocv"](soc), soc, temp
        out["ah"][k], out["wh"][k], out["r0"][k] = ah, wh, r0
        if soc <= 0 or (v_stop is not None and v / s < v_stop):
            break                                        # empty, or at the cut-off
        # advance one step
        q = p * cell["q_ah"] * b.cap_temp_factor(temp) * q_scale
        soc -= i * dt / (3600 * q)
        ah += i * dt / 3600
        wh += i * v * dt / 3600
        a1 = math.exp(-dt / tau)
        v1 = v1 * a1 + i * r1 * (1 - a1)
        if thermal:
            heat = i * i * r0 + v1 * v1 / r1
            tk, ta = temp + b.K0, t_air + b.K0
            loss = h * area * (temp - t_air) + EPS * SIGMA * area * (tk ** 4 - ta ** 4)
            temp += (heat - loss) * dt / (mass * b.PACK_C)
    return {key: arr[:k + 1] for key, arr in out.items()}


def constant(kind, value):
    return lambda t: (kind, value)


def steps(points, kind="I"):
    """Piecewise-constant load: points = [(t_start, value), ...] in time order."""
    def f(t):
        val = points[0][1]
        for ts, v in points:
            if t >= ts:
                val = v
        return kind, val
    return f


def main():
    print("RD-2's 4S 5000 mAh pack (model cell), 25 C, in the downwash")
    for label, load in [("1C, 5 A", constant("I", 5.0)),
                        ("hover, 186.4 W", constant("P", b.RD2_P_HOVER)),
                        ("full throttle, 34 A", constant("I", b.RD2_I_FULL))]:
        r = simulate(load, 4 * 3600, v_stop=3.3)
        print(f"  {label:18s} to 3.3 V/cell under load: {r['t'][-1] / 60:5.1f} min, "
              f"{r['ah'][-1] * 1000:5.0f} mAh, {r['wh'][-1]:5.1f} Wh, "
              f"current {r['i'][0]:.1f} -> {r['i'][-1]:.1f} A, pack {r['temp'][-1]:.1f} C")


if __name__ == "__main__":
    main()

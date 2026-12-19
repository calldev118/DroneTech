"""Lab 39.2: the first power-up, through a smoke stopper or a current-limited supply.

A smoke stopper is a 12 V car bulb in series with the battery's positive lead: here a 21 W
brake-light bulb (P21W) and, for comparison, a 55 W headlight bulb (H4 low beam).
Its tungsten filament is about 0.45 ohm cold and about 6.9 ohm hot, so it passes a healthy
drone's small idle current almost untouched but turns a short circuit into a bright bulb and
about 2 A. The model:

    bulb       R(T) = R_hot (T / T_hot)^1.2  (tungsten; 6.86 ohm at 12 V, 2,850 K)
               C_th dT/dt = I^2 R(T) - K (T^4 - T_air^4)   (it loses heat by radiation)
               C_th chosen so the bulb settles in about 0.1 s at 12 V: ASSUMED; the 55 W
               bulb has the same filament temperatures, 55/21 times the area and mass
    battery    16.6 V open circuit, 24 mOhm (RD-2's two P45B packs, Chapter 14)
    drone      1.97 mF of ESC and module capacitors (Chapter 14) with 7.5 mOhm ESR; the
               5 V supplies as a 4 W constant-power load that runs above 7 V; four idle ESCs
               2 W; ESC start-up tones as three 0.15 s steps of +1 A (ASSUMED: measure yours)
    faults     a dead short at the PDB (5 mOhm); the battery plugged in backwards (the ESCs'
               MOSFET body diodes conduct: two diode drops, 1.6 V, and 10 mOhm)
    supply     a bench supply set to 16.6 V with a current limit of 1 A or 2 A

For each case: peak current, current after 1 s, filament temperature (what the bulb shows),
the lowest drone voltage after start (a dip below 7 V resets the electronics) and the energy
put into the fault in the first second. Writes results/smoke.json and results/smoke.npz.

    tools/venv/bin/python labs/ch39/smoke_lab.py
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# bulb (P21W): 21 W at 12 V, filament near 2,850 K
V_RATED, P_RATED, T_HOT, T_AIR = 12.0, 21.0, 2850.0, 300.0
R_HOT = V_RATED ** 2 / P_RATED
R_COLD = R_HOT * (T_AIR / T_HOT) ** 1.2
K_RAD = P_RATED / (T_HOT ** 4 - T_AIR ** 4)
C_TH = 1.6e-3                     # J/K, about 12 mg of tungsten: ASSUMED (gives ~0.1 s)
# battery and drone
V_BATT, R_BATT = 16.6, 0.024
C_BUS, ESR = 1.97e-3, 0.0075
P_5V, P_ESC, V_ON = 4.0, 2.0, 7.0
TONES = [(0.40, 0.55), (0.60, 0.75), (0.80, 0.95)]
I_TONE = 1.0
R_SHORT = 0.005
V_DIODES, R_DIODES = 1.6, 0.010
T_END = 1.5


BULB = dict(w=21.0)                # the bulb in use (changed by run())


def r_bulb(temp):
    return R_HOT * 21.0 / BULB["w"] * (max(temp, T_AIR) / T_HOT) ** 1.2


def k_rad():
    return K_RAD * BULB["w"] / 21.0


def c_th():
    return C_TH * BULB["w"] / 21.0


def load_current(v, t, fault):
    i = 0.0
    if fault == "short":
        i += v / R_SHORT
    elif fault == "reverse":
        vv = -v                                   # the drone sees the battery backwards
        i -= max(0.0, vv - V_DIODES) / R_DIODES   # body diodes conduct
        return i
    if v > V_ON:
        i += (P_5V + P_ESC) / v
        if any(a <= t < b for a, b in TONES):
            i += I_TONE
    return i


def step_node(v, t, dt, fault, v_src, r_series, i_lim=None):
    """One backward-Euler step of the capacitor node (stiff: 10 microsecond time constants
    in a short), with the loads linearised about the last voltage."""
    g, j = 0.0, 0.0                       # load = g v + j
    if fault == "short":
        g = 1.0 / R_SHORT
    elif fault == "reverse":
        if -v > V_DIODES:
            g, j = 1.0 / R_DIODES, V_DIODES / R_DIODES
    if fault != "reverse" and v > V_ON:
        j += (P_5V + P_ESC) / v + (I_TONE if any(a <= t < b for a, b in TONES) else 0.0)
    if i_lim is not None and (v_src - v) / r_series > i_lim:      # supply in current limit
        return (C_BUS / dt * v + i_lim - j) / (C_BUS / dt + g), i_lim
    v_new = (C_BUS / dt * v + v_src / r_series - j) / (C_BUS / dt + 1 / r_series + g)
    return v_new, (v_src - v_new) / r_series


def simulate(kind, fault=None, i_lim=None):
    v_src = -V_BATT if fault == "reverse" else V_BATT
    v, temp, t = 0.0, T_AIR, 0.0
    rows = []
    k = 0
    while t < T_END:
        dt = 1e-6 if t < 0.02 else 1e-5
        if kind == "bulb":
            r_s = r_bulb(temp) + R_BATT + ESR
        elif kind == "direct":
            r_s = R_BATT + ESR
        else:
            r_s = 0.05
        v, i = step_node(v, t, dt, fault, v_src, r_s, i_lim if kind == "supply" else None)
        if kind == "bulb":
            rb = r_bulb(temp)
            temp += (i * i * rb - k_rad() * (temp ** 4 - T_AIR ** 4)) / c_th() * dt
        t += dt
        if (t < 0.02 and k % 20 == 0) or k % 100 == 0:
            rows.append((t, i, v, temp if kind == "bulb" else np.nan))
        k += 1
    a = np.array(rows)
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3]


def run(kind, fault=None, i_lim=None, watts=21.0):
    BULB["w"] = watts
    t, i, v_c, temp = simulate(kind, fault, i_lim)
    i_fault = np.array([abs(load_current(v, tt, fault)) if fault else 0.0
                        for v, tt in zip(v_c, t)])
    p_fault = (i_fault ** 2 * (R_SHORT if fault == "short" else 0.0)
               + (i_fault * V_DIODES + i_fault ** 2 * R_DIODES if fault == "reverse" else 0.0))
    one = t <= 1.0
    k1 = min(np.searchsorted(t, 1.0), len(t) - 1)
    up = np.nonzero(np.abs(v_c) > 0.9 * V_BATT)[0]          # once it has come up
    v_min_after = float(np.abs(v_c[up[0]:]).min()) if len(up) else float(np.abs(v_c).max())
    return dict(t=t, i=i, v=v_c, temp=temp), dict(
        peak_a=float(np.abs(i).max()), i_1s=float(abs(i[k1])), v_1s=float(v_c[k1]),
        t_max_k=None if kind != "bulb" else float(np.nanmax(temp)),
        t_1s_k=None if kind != "bulb" else float(temp[k1]),
        v_min_after_start=v_min_after,
        reset=bool(len(up) and v_min_after < V_ON),
        fault_j_1s=float(np.trapezoid(p_fault[one], t[one])))


CASES = [   # name, kind, fault, current limit, bulb watts
    ("healthy, 21 W bulb", "bulb", None, None, 21.0),
    ("short, 21 W bulb", "bulb", "short", None, 21.0),
    ("backwards, 21 W bulb", "bulb", "reverse", None, 21.0),
    ("healthy, 55 W bulb", "bulb", None, None, 55.0),
    ("short, 55 W bulb", "bulb", "short", None, 55.0),
    ("short, no bulb", "direct", "short", None, 21.0),
    ("backwards, no bulb", "direct", "reverse", None, 21.0),
    ("healthy, supply 1 A", "supply", None, 1.0, 21.0),
    ("healthy, supply 2 A", "supply", None, 2.0, 21.0),
    ("short, supply 1 A", "supply", "short", 1.0, 21.0),
]


def glow(temp):
    if temp is None:
        return "-"
    return "dark" if temp < 900 else ("dull red" if temp < 1600 else
                                       ("orange" if temp < 2300 else "bright"))


def main():
    RES.mkdir(exist_ok=True)
    print(f"bulb: cold {R_COLD:.3f} ohm, hot {R_HOT:.2f} ohm at 12 V ({R_HOT / R_COLD:.1f} times)")
    out, arrays = {}, {}
    for name, kind, fault, i_lim, watts in CASES:
        series, res = run(kind, fault, i_lim, watts)
        out[name] = res
        key = name.replace(", ", "_").replace(" ", "").replace("21W", "").replace("55W", "55")
        for k, v in series.items():
            arrays[f"{key}_{k}"] = v
        print(f"{name:22s} peak {res['peak_a']:6.1f} A, at 1 s {res['i_1s']:5.2f} A, drone "
              f"{res['v_1s']:6.2f} V, lowest after start {res['v_min_after_start']:5.2f} V"
              f"{' RESET' if res['reset'] else ''}, fault {res['fault_j_1s']:7.2f} J, bulb "
              f"{glow(res['t_1s_k'])}" + ("" if res["t_max_k"] is None else
                                          f" (max {res['t_max_k']:.0f} K)"))
    # the bulb alone at its rated 12 V: how fast does it settle?
    BULB["w"] = 21.0
    temp, dt, tt, rs = T_AIR, 1e-5, 0.0, []
    while tt < 0.3:
        i = V_RATED / r_bulb(temp)
        temp += (i * i * r_bulb(temp) - K_RAD * (temp ** 4 - T_AIR ** 4)) / C_TH * dt
        tt += dt
        rs.append((tt, i))
    i_end = rs[-1][1]
    t90 = next(t for t, i in rs if i < i_end * 1.1)
    out["bulb_at_12V"] = dict(i_first=V_RATED / R_COLD, i_end=i_end, t_within_10pc=t90)
    print(f"bulb at 12 V: first {V_RATED / R_COLD:.1f} A, settles to {i_end:.2f} A, within 10 % "
          f"after {t90 * 1000:.0f} ms")
    out["bulb"] = dict(r_cold=R_COLD, r_hot=R_HOT, c_th=C_TH)
    (RES / "smoke.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "smoke.npz", **arrays)


if __name__ == "__main__":
    main()

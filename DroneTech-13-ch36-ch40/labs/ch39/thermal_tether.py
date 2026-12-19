"""Lab 39.7: a thermal soak test you can stop early, and the forces in a tethered first hover.

1. BEC 2 (TPS54202) at its 1.5 A limit (R75), a thermocouple taped to the chip, a bench at
   30 C. The "measurement" is synthetic: two time constants, the fast chip-and-copper one and
   the slow board-and-air one, with a steady rise from Chapter 14's 0.74 W and a board a
   little worse than TI's evaluation board (66 C/W instead of 57.2): ASSUMED. Thermocouple
   noise 0.3 C. Fit one exponential and two exponentials to the first 6 minutes; predict the
   final temperature; compare with the 30-minute truth; move it to a 45 C day and add the
   junction-to-case-top difference (ASSUMED 4 C/W) to check R18 (junction <= 110 C).
2. The tether. RD-2 (1.898 kg, 35.4 N of thrust at the 40 A cap, Chapter 14) hovers at 0.6 m
   on a 1.0 m line from a sandbag. The pilot slams the throttle: it climbs the 0.4 m of slack
   and the line snatches tight. Peak line force for three lines (stiffness from their
   stretch at break, ASSUMED typical values), from energy and from a 1-D simulation with the
   line as a one-sided spring with a little damping.
Writes results/thermal_tether.json and results/thermal_tether.npz.

    tools/venv/bin/python labs/ch39/thermal_tether.py
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
RNG = np.random.default_rng(397)
G = 9.80665

# ---------------------------------------------------------------- 1 thermal soak
P_CHIP = 0.74                  # W at 1.5 A (Chapter 14)
THETA = 66.0                   # C/W, this board: ASSUMED (EVM 57.2)
SPLIT, TAU1, TAU2 = 0.35, 25.0, 300.0     # share and time constants (s): ASSUMED
T_BENCH, T_HOT_DAY, PSI_JT = 30.0, 45.0, 4.0
R18_TJ = 110.0


def truth(t):
    rise = P_CHIP * THETA
    return T_BENCH + rise * (SPLIT * (1 - np.exp(-t / TAU1)) + (1 - SPLIT) * (1 - np.exp(-t / TAU2)))


def one_exp(t, t0, d, tau):
    return t0 + d * (1 - np.exp(-t / tau))


def two_exp(t, t0, d1, tau1, d2, tau2):
    return t0 + d1 * (1 - np.exp(-t / tau1)) + d2 * (1 - np.exp(-t / tau2))


def soak(t_stop=360.0):
    t = np.arange(0, 1800.0 + 1, 2.0)
    meas = truth(t) + RNG.normal(0, 0.3, t.size)
    early = t <= t_stop
    p1, _ = curve_fit(one_exp, t[early], meas[early], p0=(30, 40, 100))
    p2, _ = curve_fit(two_exp, t[early], meas[early], p0=(30, 15, 20, 35, 250),
                      bounds=([20, 0, 1, 0, 60], [40, 80, 100, 120, 2000]))
    final_true = float(truth(np.array([1e5]))[0])
    f1 = p1[0] + p1[1]
    f2 = p2[0] + p2[1] + p2[3]
    tj_hot = f2 - T_BENCH + T_HOT_DAY + PSI_JT * P_CHIP
    return dict(t_stop=t_stop, at_stop=float(meas[early][-1]), final_true=final_true,
                fit1_final=float(f1), fit1_tau=float(p1[2]), fit2_final=float(f2),
                fit2_taus=[float(p2[2]), float(p2[4])], tj_45c=float(tj_hot),
                r18_margin=float(R18_TJ - tj_hot)), dict(soak_t=t, soak_meas=meas,
                                                          soak_fit1=one_exp(t, *p1),
                                                          soak_fit2=two_exp(t, *p2))


# ---------------------------------------------------------------- 2 tether
MASS = 1.8976
T_MAX = 35.4                   # N at the 40 A cap (Chapter 14: T/W 1.90)
SLACK, LINE = 0.4, 1.0         # m
LINES = {   # name: (EA in N, i.e. force per unit strain): ASSUMED typical
    "polyester braid 4 mm": 2400 / 0.03,        # ~3 % stretch at a 2.4 kN break
    "nylon paracord": 2450 / 0.30,              # ~30 % at 2.45 kN (550 lbf)
    "paracord + 0.3 m shock cord": None,        # series: 0.7 m paracord, 0.3 m shock cord
}
SHOCK_EA = 100.0               # N: shock cord stretches 100 % at about 100 N: ASSUMED


def stiffness(name):
    if LINES[name] is not None:
        return LINES[name] / LINE
    k_para = LINES["nylon paracord"] / 0.7
    k_shock = SHOCK_EA / 0.3
    return 1 / (1 / k_para + 1 / k_shock)


def snatch(name, zeta=0.05, dt=2e-5):
    k = stiffness(name)
    f_net = T_MAX - MASS * G
    v = math.sqrt(2 * f_net / MASS * SLACK)          # speed when the line comes tight
    f_energy = f_net + math.sqrt(f_net ** 2 + k * MASS * v * v)
    c = 2 * zeta * math.sqrt(k * MASS)
    x, vx, t, f_peak, rows = 0.0, v, 0.0, 0.0, []
    while t < 0.6:
        f_line = k * x + c * vx if x > 0 else 0.0
        f_line = max(f_line, 0.0)                    # a line can only pull
        a = (f_net - f_line - 0.5 * 1.2 * 0.06 * vx * abs(vx)) / MASS
        vx += a * dt
        x += vx * dt
        t += dt
        f_peak = max(f_peak, f_line)
        if int(t / dt) % 50 == 0:
            rows.append((t, x, f_line))
    a = np.array(rows)
    return dict(k=k, v_tight=v, f_energy=f_energy, f_sim=f_peak, x_peak=float(a[:, 1].max()),
                times_weight=f_peak / (MASS * G)), a


def main():
    RES.mkdir(exist_ok=True)
    s, arr = soak()
    print("1. BEC 2 thermal soak at 1.5 A, bench 30 C, stopped at 6 min")
    print(f"   at 6 min {s['at_stop']:.1f} C; true final {s['final_true']:.1f} C")
    print(f"   one exponential predicts {s['fit1_final']:.1f} C (tau {s['fit1_tau']:.0f} s); two "
          f"predict {s['fit2_final']:.1f} C (tau {s['fit2_taus'][0]:.0f} and "
          f"{s['fit2_taus'][1]:.0f} s)")
    print(f"   on a 45 C day the junction reaches {s['tj_45c']:.1f} C: R18 margin "
          f"{s['r18_margin']:.1f} C")
    print(f"\n2. Tethered hover: {SLACK} m of slack, full throttle (net {T_MAX - MASS * G:.1f} N up)")
    out_t = {}
    for name in LINES:
        r, a = snatch(name)
        out_t[name] = r
        key = name.split()[0]
        arr[f"tether_{key}_t"], arr[f"tether_{key}_f"] = a[:, 0], a[:, 2]
        print(f"   {name:28s} k {r['k']:8.0f} N/m: tight at {r['v_tight']:.2f} m/s, peak "
              f"{r['f_sim']:6.0f} N (energy {r['f_energy']:6.0f} N) = {r['times_weight']:4.1f} x "
              f"weight, stretch {r['x_peak'] * 1000:.0f} mm")
    (RES / "thermal_tether.json").write_text(json.dumps(dict(soak=s, tether=out_t), indent=1))
    np.savez_compressed(RES / "thermal_tether.npz", **arr)


if __name__ == "__main__":
    main()

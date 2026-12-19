"""Lab 35.6: spraying a field with ArduPilot's sprayer, and dropping a parcel.

Part A. ArduCopter 4.7.3 SITL sprays a 100 m x 40 m field (about one acre) in ten lines
4 m apart (the swath, ASSUMED), 2.5 m up, at 5 m/s. The sprayer library (AC_Sprayer)
drives the pump on output 10 (SERVO10_FUNCTION 22) and the spinner on output 11 (23).
The pump is ASSUMED to give 4 L/min at full output, in proportion to its command. The
target dose is 25 L/ha (about 10 L an acre, ASSUMED). Each line ends at the field's edge,
where RD-2 slows down, turns and speeds up again, as most spraying flights do. Four set-ups:
    constant   pump fixed at 75 % (SPRAY_PUMP_RATE 0, SPRAY_PUMP_MIN 75, SPEED_MIN 0),
               switched on at the first line and off after the last: what a simple
               on/off sprayer does;
    scaled     pump in proportion to ground speed (SPRAY_PUMP_RATE 15 % per m/s, i.e.
               75 % at 5 m/s), stopping below 1 m/s (SPRAY_SPEED_MIN 100), also on for the
               whole field;
    per_line   scaled, and switched on and off at the ends of each line by
               DO_SPRAYER in the mission;
    runout     per_line, with each line flown 5 m past the field at both ends, so that
               RD-2 is at full speed over the whole crop.
From the logged pump output and RD-2's track the lab builds the dose map (each sample
spreads its litres over a 4 m x 4 m square under RD-2, ASSUMED) and measures the mean
dose, its evenness, the area within +-20 % of the target and the spray that falls
outside the field.

Part B. A 1 kg medicine box (0.20 x 0.20 m face, drag coefficient 1.05, ASSUMED) is
released from 30 m at 5 m/s: how far ahead it lands and how hard, with and without a
small parachute (0.6 m across, Cd 1.5, ASSUMED); and how long a winch at 1 m/s takes.

Writes results/spray.json and spray.npz (Figure 35.17).
Run: tools/sitl/venv/bin/python labs/ch35/spray_lab.py   (about 8 minutes)
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

OUT = Path(__file__).resolve().parent / "results"
FIELD = dict(n0=20.0, n1=60.0, e0=0.0, e1=100.0)          # m from home
SWATH, ALT, V = 4.0, 2.5, 5.0
Q_MAX = 4.0                                               # L/min at full pump (ASSUMED)
TARGET = 25.0                                             # L/ha (ASSUMED)
GRID = 0.25
SCALED = dict(SPRAY_PUMP_RATE=15, SPRAY_PUMP_MIN=0, SPRAY_SPEED_MIN=100)
CASES = {                                                 # parameters, run-out past each end (m)
    "constant": (dict(SPRAY_PUMP_RATE=0, SPRAY_PUMP_MIN=75, SPRAY_SPEED_MIN=0), 0.0),
    "scaled": (SCALED, 0.0),
    "per_line": (SCALED, 0.0),
    "runout": (SCALED, 5.0),
}


def lines(runout=0.0):
    n_lines = int(round((FIELD["n1"] - FIELD["n0"]) / SWATH))
    out = []
    for k in range(n_lines):
        n = FIELD["n0"] + SWATH * (k + 0.5)
        a, b = (n, FIELD["e0"] - runout), (n, FIELD["e1"] + runout)
        out.append((a, b) if k % 2 == 0 else (b, a))
    return out


def steps(case):
    out = [("speed", V)]
    ls = lines(CASES[case][1])
    each = case in ("per_line", "runout")
    for k, (a, b) in enumerate(ls):
        out.append(("wp", a[0], a[1], ALT))
        if each or k == 0:
            out.append(("spray", True))
        out.append(("wp", b[0], b[1], ALT))
        if each or k == len(ls) - 1:
            out.append(("spray", False))
    return out


def fly(case):
    import sim35 as X
    p = dict(SPRAY_ENABLE=1, SERVO10_FUNCTION=22, SERVO11_FUNCTION=23, WP_SPD=V,
             RTL_ALT_M=15.0)
    p.update(CASES[case][0])
    with X.rd2(f"spray-{case}", params=p) as s:
        s.ready()
        end = lines(CASES[case][1])[-1][1]
        up, ok = X.fly_mission(s, X.mission(s.link, steps(case), alt0=ALT), end, 900)
        s.run_for(3.0)
        return dict(upload=up, reached=ok), np.array(s.aux, float)


def dose_map(aux):
    """L/ha on a 0.25 m grid from (t, n, e, speed, pwm9, pwm10, ...) samples."""
    pad = 8.0
    n = np.arange(FIELD["n0"] - pad, FIELD["n1"] + pad, GRID)
    e = np.arange(FIELD["e0"] - pad, FIELD["e1"] + pad, GRID)
    vol = np.zeros((len(n), len(e)))
    t, pn, pe, pwm = aux[:, 0], aux[:, 1], aux[:, 2], aux[:, 5]
    frac = np.clip((pwm - 1100) / 800.0, 0, 1)              # SERVO10_MIN/MAX defaults
    frac[pwm < 1000] = 0.0
    dt = np.diff(t, append=t[-1])
    h = SWATH / 2
    litres_total = 0.0
    for k in range(len(t)):
        if frac[k] <= 0 or dt[k] <= 0 or dt[k] > 0.5:
            continue
        litres = Q_MAX * frac[k] * dt[k] / 60.0
        litres_total += litres
        i0, i1 = np.searchsorted(n, [pn[k] - h, pn[k] + h])
        j0, j1 = np.searchsorted(e, [pe[k] - h, pe[k] + h])
        cells = max((i1 - i0) * (j1 - j0), 1)
        vol[i0:i1, j0:j1] += litres / cells
    dose = vol / (GRID * GRID) * 1e4                       # L/m^2 -> L/ha
    inside = np.zeros_like(dose, bool)
    inside[np.ix_((n >= FIELD["n0"]) & (n < FIELD["n1"]), (e >= FIELD["e0"]) & (e < FIELD["e1"]))] = True
    d_in = dose[inside]
    st = dict(litres=round(litres_total, 3),
              litres_outside=round(float(vol[~inside].sum()), 3),
              mean_lha=round(float(d_in.mean()), 2),
              cv_pct=round(float(d_in.std() / d_in.mean() * 100), 1),
              pct_within_20=round(float((np.abs(d_in / TARGET - 1) <= 0.2).mean() * 100), 1),
              pct_over_150=round(float((d_in > 1.5 * TARGET).mean() * 100), 2),
              pct_under_50=round(float((d_in < 0.5 * TARGET).mean() * 100), 2),
              max_lha=round(float(d_in.max()), 1))
    return st, dose.astype(np.float32), n, e


def pump_steps(aux):
    """How often the pump command changes while RD-2 accelerates: AC_Sprayer runs at
    3 Hz in ArduCopter's scheduler."""
    t, pwm = aux[:, 0], aux[:, 5]
    ch = np.flatnonzero(np.diff(pwm) != 0)
    gaps = np.diff(t[ch + 1])
    gaps = gaps[(gaps > 0.05) & (gaps < 1.0)]
    return round(float(np.median(gaps)), 3) if len(gaps) else None


def drop(mass=1.0, area=0.04, cd=1.05, h=30.0, v=5.0, chute=None, rho=1.18):
    """Fall of a released box with quadratic drag; chute = (diameter, Cd)."""
    def f(_, y):
        vx, vz = y[2], y[3]
        sp = math.hypot(vx, vz)
        k = 0.5 * rho * cd * area
        if chute:
            k += 0.5 * rho * chute[1] * math.pi * chute[0] ** 2 / 4
        return [vx, vz, -k * sp * vx / mass, 9.80665 - k * sp * vz / mass]
    hit = lambda _, y: y[1] - h
    hit.terminal = True
    s = solve_ivp(f, (0, 60), [0, 0, v, 0], events=hit, max_step=0.01, rtol=1e-8)
    y = s.y_events[0][0]
    return dict(time_s=round(float(s.t_events[0][0]), 2), ahead_m=round(float(y[0]), 2),
                impact_ms=round(float(math.hypot(y[2], y[3])), 2),
                energy_J=round(0.5 * mass * (y[2] ** 2 + y[3] ** 2), 1))


def main():
    OUT.mkdir(exist_ok=True)
    res, npz = {}, {}
    q_target = TARGET * V * SWATH / 166.667
    res["setup"] = dict(field_m2=(FIELD["n1"] - FIELD["n0"]) * (FIELD["e1"] - FIELD["e0"]),
                        swath=SWATH, v=V, q_max=Q_MAX, target_lha=TARGET,
                        q_target_lmin=round(q_target, 3),
                        litres_needed=round(TARGET * 0.4, 2))
    for case in CASES:
        info, aux = fly(case)
        st, dose, n, e = dose_map(aux)
        st.update(info)
        st["pump_update_s"] = pump_steps(aux)
        res[case] = st
        npz[f"{case}_dose"] = dose
        npz[f"{case}_aux"] = aux[::2]
        print(case, st)
    npz["n"], npz["e"] = n, e
    res["drop"] = dict(free=drop(), chute=drop(chute=(0.6, 1.5)), winch_s=30.0 / 1.0)
    print(res["drop"])
    (OUT / "spray.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "spray.npz", **npz)


if __name__ == "__main__":
    main()

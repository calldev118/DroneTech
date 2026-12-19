"""How hot do RD-2's motor and ESC get, and how long can they stay at high power? (Section 13.8)

Lumped thermal models, like Chapter 12's pack model:
  motor: node W (windings + stator) -- R_WB -- node B (bell + magnets) -- R_BA -- air
  ESC:   one node (board, MOSFETs) -- R_EA -- air
The heat comes from the model of motor.py: copper loss I^2 R(T) (copper's resistance rises
0.39 % per degree), no-load loss Io E, and the ESC's MOSFET and switching losses (Chapter 11).
THE THERMAL CONSTANTS ARE ASSUMED: the motor's heat capacities follow its 55 g of copper, iron,
magnets and aluminium, and its resistances are chosen so that it just meets its maker's rating
(13 A for 180 s, from 25 C, ends near 100 C in the windings); the ESC's are typical of a 10 g board
in heat-shrink in a propeller's downwash. Chapter 14 measures RD-2's own on the thrust stand.
Run: python3 labs/ch13/thermal/thermal.py   (writes results/thermal_*.csv)
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402
import elec  # noqa: E402

C_W, C_B = 15.0, 20.0        # J/K: 12 g copper + 15 g stator iron; bell, magnets, shaft, bearings
R_WB = 0.6                   # K/W: winding to bell, inside the motor
R_BA_5000 = 1.5              # K/W: bell to air at 5,000 rpm; the faster the air, the better it
                             # cools: R_BA ~ (5000 / rpm)^0.5 (forced convection, h ~ v^0.5)
C_E, R_EA = 8.0, 25.0        # J/K and K/W: a 10 g ESC board in heat-shrink, in the downwash
P_ESC_FIXED = 0.10           # W: microcontroller, gate drivers
RDS_25, RDS_TC = 1.9e-3, 0.008   # ohm per MOSFET at 25 C, rise per degree (1.6x at 100 C, Ch 11)
T_AIR = 40.0                 # deg C: R4's hot day
LIM_W, LIM_E = 100.0, 100.0  # deg C: our design limits for the winding and the ESC (see text)


def losses(m, i_m, rpm, t_w, t_e):
    p_cu = i_m * i_m * m.rm * (1 + elec.ALPHA_CU * (t_w - 25))
    p_nl = m.io * rpm / m.kv
    p_esc = i_m * i_m * 2 * RDS_25 * (1 + RDS_TC * (t_e - 25)) + M.P_SW_PER_A * i_m + P_ESC_FIXED
    return p_cu + p_nl, p_esc


def simulate(m, schedule, dt=0.5, t0=None, t_air=None):
    """schedule: list of (seconds, motor current A, rpm). Returns an array t, T_w, T_b, T_e, I."""
    t_air = T_AIR if t_air is None else t_air
    if t0 is None:
        t0 = (t_air, t_air, t_air)
    tw, tb, te = t0
    out = []
    t = 0.0
    for dur, i_m, rpm in schedule:
        for _ in range(int(round(dur / dt))):
            pm, pe = losses(m, i_m, rpm, tw, te)
            dtw = (pm - (tw - tb) / R_WB) / C_W
            r_ba = R_BA_5000 * (5000 / max(rpm, 1000)) ** 0.5
            dtb = ((tw - tb) / R_WB - (tb - t_air) / r_ba) / C_B
            dte = (pe - (te - t_air) / R_EA) / C_E
            tw, tb, te = tw + dtw * dt, tb + dtb * dt, te + dte * dt
            t += dt
            out.append((t, tw, tb, te, i_m))
    return np.array(out)


def time_to_limit(m, i_m, rpm, start, limit=LIM_W, node=1, t_max=900.0):
    a = simulate(m, [(t_max, i_m, rpm)], t0=start)
    hit = np.flatnonzero(a[:, node] >= limit)
    return a[hit[0], 0] if hit.size else np.inf


def main():
    M.RESULTS.mkdir(exist_ok=True)
    m = M.Motor.mn2212(780)
    h = M.thrust_point(m, M.RD2_W / 4)
    full = M.system_point(m, 1.0)
    # the 40 A cap point
    lo, hi = 0.3, 1.0
    for _ in range(40):
        d = 0.5 * (lo + hi)
        cap = M.system_point(m, d)
        lo, hi = (d, hi) if cap["i_tot"] < 40 else (lo, d)
    print(f"{m.name}, air {T_AIR:.0f} C. Hover {h['i_m']:.2f} A at {h['rpm']:.0f} rpm; 40 A cap "
          f"{cap['i_m']:.2f} A at {cap['rpm']:.0f} rpm; uncapped full {full['i_m']:.2f} A at "
          f"{full['rpm']:.0f} rpm")
    tau_m = (C_W + C_B) * (R_WB + R_BA_5000)
    print(f"time constants: motor about {tau_m:.0f} s, ESC {C_E*R_EA:.0f} s")
    a = simulate(m, [(180, 13.0, 7350)], t_air=25.0)
    print(f"calibration: 13 A for 180 s from 25 C -> winding {a[-1,1]:.1f} C, bell {a[-1,2]:.1f} C")

    hover = (h["i_m"], h["rpm"])
    cases = {
        "hover": [(900, *hover)],
        "climb_cap": [(240, *hover), (60, cap["i_m"], cap["rpm"]), (300, *hover)],
        "climb_full": [(240, *hover), (60, full["i_m"], full["rpm"]), (300, *hover)],
        "climb_full_180": [(240, *hover), (180, full["i_m"], full["rpm"]), (180, *hover)],
    }
    for name, sch in cases.items():
        a = simulate(m, sch)
        k = np.argmax(a[:, 1])
        print(f"  {name:15s} peak winding {a[:,1].max():5.1f} C at {a[k,0]:4.0f} s, bell "
              f"{a[:,2].max():5.1f} C, ESC {a[:,3].max():5.1f} C; end {a[-1,1]:.1f}/{a[-1,2]:.1f}/"
              f"{a[-1,3]:.1f} C")
        with open(M.RESULTS / f"thermal_{name}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "t_wind", "t_bell", "t_esc", "i_motor"])
            for r in a[::4]:
                w.writerow([f"{x:.4g}" for x in r])

    # time to the winding limit against current, from hover-steady temperatures
    hs = simulate(m, [(1200, *hover)])[-1, 1:4]
    print(f"\nhover steady: winding {hs[0]:.1f} C, bell {hs[1]:.1f} C, ESC {hs[2]:.1f} C")
    rows = []
    for i_m in np.arange(8.0, 20.01, 0.5):
        rpm = full["rpm"] * min(1.0, i_m / full["i_m"]) ** 0.5   # rough: rpm rises with sqrt(I)
        tw = time_to_limit(m, i_m, rpm, tuple(hs), LIM_W, 1)
        te = time_to_limit(m, i_m, rpm, tuple(hs), LIM_E, 3)
        rows.append((i_m, tw, te))
    print("motor A   s to winding 100 C   s to ESC 100 C")
    for i_m, tw, te in rows:
        if i_m in (10.0, 12.0, 12.5, 13.0, 13.5, 14.0, 15.0, 16.0, 18.0, 20.0):
            print(f"  {i_m:5.1f} {tw:10.0f} {te:16.0f}")
    with open(M.RESULTS / "thermal_limit.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["i_motor", "s_to_wind_lim", "s_to_esc_lim"])
        for r in rows:
            w.writerow([f"{x:.4g}" for x in r])
    # the Wingcopter lesson: a time limit set at one load, used at a higher one
    t12 = dict((round(r[0], 1), r[1]) for r in rows)
    print(f"\na limit set at 12.0 A ({t12[12.0]:.0f} s) at 13.5 A becomes {t12[13.5]:.0f} s "
          f"(+12 % current, -{(1-t12[13.5]/t12[12.0])*100:.0f} % time); at 15.0 A {t12[15.0]:.0f} s")


if __name__ == "__main__":
    main()

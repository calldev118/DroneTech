"""Voltage sag, internal resistance and what a C-rating really means (Section 12.2).

  1. A 34 A step on RD-2's pack at 60 % charge: the instant drop (R0), the slow part (R1 C1),
     the recovery, and the resistance you would "measure" at 1 ms, 1 s, 10 s and 30 s.
  2. The "50C" label: the voltage and the heat at the currents a C-rating promises.
  3. An honest continuous rating from two limits: voltage and temperature.
Writes results/sag_step.csv and results/c_rating.csv for the figures.

    python3 sag/sag.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

SOC = 0.60
I_STEP = b.RD2_I_FULL          # 34 A
T_ON, T_OFF, T_END = 10.0, 40.0, 100.0


def step_response():
    load = ecm.steps([(0, 0.0), (T_ON, I_STEP), (T_OFF, 0.0)])
    return ecm.simulate(load, T_END, soc0=SOC, dt=0.001 * 50, thermal=False)


def main():
    b.RESULTS.mkdir(exist_ok=True)
    r = step_response()
    t, v = r["t"], r["v"]
    v_rest = v[t < T_ON][-1]

    def v_at(dt_after):
        return np.interp(T_ON + dt_after, t, v)

    print(f"1. RD-2's pack at {SOC:.0%} charge, rest {v_rest:.3f} V; {I_STEP:.0f} A for "
          f"{T_OFF - T_ON:.0f} s")
    for label, dt in [("1 ms (the instant drop)", 0.001), ("1 s", 1.0), ("10 s", 10.0),
                      ("30 s", 29.95)]:
        dv = v_rest - (v_at(dt) if dt > 0.01 else v_rest - I_STEP * 4 * b.LIPO["r0"]
                       * b.r_soc_factor(SOC))
        print(f"   after {label:24s}: {v_rest - dv:6.3f} V, drop {dv:5.3f} V, "
              f"R = dV/dI = {dv / I_STEP * 1000:5.1f} mOhm ({dv / I_STEP * 1000 / 4:4.2f} per cell)")
    v_back = np.interp(T_OFF + 1.0, t, v), np.interp(T_END, t, v)
    print(f"   load off: {v_back[0]:.3f} V after 1 s, {v_back[1]:.3f} V after "
          f"{T_END - T_OFF:.0f} s (the rest voltage is now lower: {I_STEP * 30 / 3600 * 1000:.0f} "
          f"mAh have gone)")
    np.savetxt(b.RESULTS / "sag_step.csv", np.column_stack([t, r["i"], v]), delimiter=",",
               header="t_s,i_a,v_pack", comments="", fmt="%.4f")

    print("\n2. A 5000 mAh '50C' pack: the label promises 250 A. Our 5 mOhm cells at 50 % charge:")
    r_cell = (b.LIPO["r0"] + b.LIPO["r1"]) * b.r_soc_factor(0.5)
    ocv = float(b.lipo_ocv(0.5))
    m_c = b.RD2_PACK_KG * b.PACK_C
    rows = []
    for c in [1, 2.5, 5, 6.8, 10, 15, 20, 30, 50]:
        i = c * 5.0
        v_cell = ocv - i * r_cell
        p_heat = 4 * i * i * r_cell
        rise_rate = p_heat / m_c * 60                       # deg C per minute, no cooling
        rows.append((c, i, v_cell, p_heat, rise_rate))
        print(f"   {c:4.1f}C = {i:5.1f} A: cell {v_cell:5.2f} V, heat {p_heat:7.1f} W, "
              f"pack warms {rise_rate:6.1f} C per minute")
    np.savetxt(b.RESULTS / "c_rating.csv", np.array(rows), delimiter=",",
               header="c,i,v_cell,p_heat,rise_c_per_min", comments="", fmt="%.4f")

    print("\n3. An honest continuous rating for this pack (25 C day, in the downwash)")
    i_v = (ocv - 3.5) / r_cell
    print(f"   voltage limit, 3.5 V per cell at half charge: I = ({ocv:.2f} - 3.5) / "
          f"{r_cell * 1000:.1f} mOhm = {i_v:.0f} A = {i_v / 5:.1f}C")
    dt_allowed = 60 - 25
    for minutes in (3, 10):
        i_t = math.sqrt(m_c * dt_allowed / (4 * r_cell * minutes * 60))
        print(f"   heat limit, 25 -> 60 C in {minutes:2d} min with no cooling: I = "
              f"sqrt(m c dT / (R t)) = {i_t:.0f} A = {i_t / 5:.1f}C")
    sink = b.H_DOWNWASH * b.PACK_AREA * dt_allowed
    i_s = math.sqrt(sink / (4 * r_cell))
    print(f"   heat limit for ever, h A dT = {sink:.1f} W removed at 60 C: I = {i_s:.0f} A = "
          f"{i_s / 5:.1f}C")
    print(f"   RD-2 needs {b.RD2_I_FULL:.0f} A = {b.RD2_I_FULL / 5:.1f}C for seconds and about "
          f"12.6 A = 2.5C for twenty minutes: well inside all three.")


if __name__ == "__main__":
    main()

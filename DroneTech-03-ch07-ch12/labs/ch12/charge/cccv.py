"""Charging: constant current, then constant voltage (Section 12.5).

  0. A real cell first: PyBaMM's model of the LG M50 charged as its datasheet says (0.3C, CV at
     4.20 V, stop at 50 mA), at its maximum 0.7C, and at 1C (beyond the datasheet).
  1. RD-2's LiPo pack (our model) at 0.5C, 1C and 2C from a landed pack: time in each phase.
  2. Where to stop: the end current C/10 or C/20, and the charge left out.
  3. What CV prevents: keep pushing 1C after 4.20 V and the cell voltage overshoots.
  4. Storage charge: how much to take out or put in to reach 3.85 V per cell.
  5. The charger's power, for one pack and for four in parallel.
Writes results/cccv.csv and results/cccv_m50.csv for the figure. Part 0 needs PyBaMM.

    python3 charge/cccv.py
"""
import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault("PYBAMM_DISABLE_TELEMETRY", "true")

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "pack"))
import battery as b  # noqa: E402
import pack as pk  # noqa: E402

SOC_LANDED = 0.20          # a pack landed with the 20 % reserve this chapter recommends
Q = b.LIPO["q_ah"]


def new_pack(soc=SOC_LANDED):
    return pk.String(q_ah=[Q] * 4, r_scale=[1] * 4, soc0=[soc] * 4)


def m50_charge():
    import pybamm
    pybamm.set_logging_level("ERROR")
    print("0. LG M50 (PyBaMM DFN, 25 C) from 10 %: CC, then CV at 4.20 V until 50 mA")
    rows, total = [], {}
    for c, note in [(0.3, "datasheet standard"), (0.7, "datasheet maximum, 25-50 C"),
                    (1.0, "beyond the datasheet")]:
        exp = pybamm.Experiment([f"Charge at {c}C until 4.2 V", "Hold at 4.2 V until 50 mA"],
                                period="20 seconds")
        sol = pybamm.Simulation(pybamm.lithium_ion.DFN(),
                                parameter_values=pybamm.ParameterValues("Chen2020"),
                                experiment=exp).solve(initial_soc=0.1)
        cc = sol.cycles[0].steps[0]
        t_cc = cc["Time [s]"].entries[-1]
        q_cc = -cc["Discharge capacity [A.h]"].entries[-1]
        t = sol["Time [s]"].entries
        i = -sol["Current [A]"].entries
        q = -sol["Discharge capacity [A.h]"].entries
        print(f"   {c:3.1f}C ({note:27s}): CC {t_cc / 60:5.1f} min puts in {q_cc:.2f} Ah; "
              f"done after {t[-1] / 60:5.1f} min, {q[-1]:.2f} Ah")
        total[c] = t[-1]
        rows += [(c, tt, ii, vv, qq) for tt, ii, vv, qq in
                 zip(t, i, sol["Voltage [V]"].entries, q)]
    np.savetxt(b.RESULTS / "cccv_m50.csv", np.array(rows), delimiter=",",
               header="c_rate,t_s,i_a,v,ah_in", comments="", fmt="%.4f")
    saved = (total[0.3] - total[1.0]) / total[0.3]
    print(f"   {1.0 / 0.3:.1f} times the current saves {(total[0.3] - total[1.0]) / 3600:.1f} h of "
          f"{total[0.3] / 3600:.1f} h ({saved:.0%}), not the {1 - 0.3:.0%} you might expect: the "
          f"CV phase grows as the CC phase shrinks.\n")


def main():
    b.RESULTS.mkdir(exist_ok=True)
    m50_charge()
    print(f"1. CC/CV charge of RD-2's 4S {Q * 1000:.0f} mAh pack from {SOC_LANDED:.0%}, "
          f"end at C/10 = {0.1 * Q:.1f} A")
    saved = {}
    for c in (0.5, 1.0, 2.0):
        rows = pk.charge(new_pack(), i_cc=c * Q, mode="balance", dt=1.0)
        t, i = rows[:, 0], rows[:, 1]
        cc = t[i >= c * Q - 1e-6]
        t_cc = cc[-1] if len(cc) else 0.0
        ah = np.trapezoid(i, t) / 3600
        soc_end = rows[-1, 6:10].mean()
        print(f"   {c:3.1f}C = {c * Q:4.1f} A: CC {t_cc / 60:5.1f} min + CV {(t[-1] - t_cc) / 60:5.1f} "
              f"min = {t[-1] / 60:5.1f} min, {ah * 1000:5.0f} mAh in, ends at {soc_end:.1%}")
        saved[c] = rows
    with open(b.RESULTS / "cccv.csv", "w") as fh:
        fh.write("c_rate,t_s,i_a,v_cell,soc\n")
        for c, rows in saved.items():
            for r in rows[::10]:
                fh.write(f"{c},{r[0]:.1f},{r[1]:.4f},{r[2]:.4f},{r[6]:.4f}\n")

    print("\n2. Where to stop the CV phase (1C)")
    for frac in (0.10, 0.05, 0.02):
        rows = pk.charge(new_pack(), i_cc=Q, mode="balance", i_end=frac * Q, dt=1.0)
        print(f"   end at {frac:4.2f}C = {frac * Q * 1000:4.0f} mA: {rows[-1, 0] / 60:5.1f} min, "
              f"ends at {rows[-1, 6:10].mean():.1%}")

    print("\n3. Without the CV phase: keep 1C going after the first cell reads 4.20 V")
    st = new_pack()
    t, dt, reached = 0.0, 1.0, None
    while t < 2 * 3600:
        v = st.volts(-Q)
        if reached is None and v.max() >= 4.20:
            reached = t
        if reached is not None and t >= reached + 600:
            break
        st.step(-Q, dt)
        t += dt
    print(f"   4.20 V under charge at {reached / 60:.1f} min; ten minutes later the cells read "
          f"{v.max():.2f} V and hold {st.soc.mean():.0%} of their rated charge: overcharged")

    print("\n4. Storage charge, 3.85 V per cell at rest")
    soc_store = float(b.lipo_soc(b.LIPO["v_storage"]))
    for label, soc in [("full pack, 4.20 V", 1.0), ("landed pack, 20 %", SOC_LANDED)]:
        d_mah = (soc - soc_store) * Q * 1000
        verb = "take out" if d_mah > 0 else "put in"
        print(f"   {label:18s}: storage is {soc_store:.0%} charge: {verb} {abs(d_mah):4.0f} mAh")

    print("\n5. Charger power (CC at 1C, 4.20 V per cell at the end of CC)")
    p1 = 4 * 4.20 * Q
    print(f"   one pack: {p1:.0f} W into the pack; four packs on a parallel board at 1C each: "
          f"{4 * p1:.0f} W, about {4 * p1 / 0.9:.0f} W from the supply at 90 % charger efficiency")


if __name__ == "__main__":
    main()

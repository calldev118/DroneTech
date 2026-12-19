"""Cell chemistries and C-rates with PyBaMM's physics models of real cells (Sections 12.1-12.3).

  1. Resting-voltage (OCV) curves: a very slow discharge (C/50) of three published cell models:
       LCO / graphite pouch cell   (PyBaMM set Marquis2019, a Kokam pouch cell)
       NMC811 / graphite-SiOx      (Chen2020, the LG M50 21700 cell)
       LFP / graphite              (Prada2013, an A123 26650 cell)
  2. The LG M50 discharged at 0.2C to 2C (Doyle-Fuller-Newman model): capacity, energy and
     average voltage against the datasheet.
  3. Our typical LiPo cell (ecm.py) at 1C to 20C, for comparison.
Writes results/ocv_*.csv, results/m50_rates.csv and results/lipo_rates.csv for the figures.

    python3 chemistry/chemistry.py        (about a minute)
"""
import os
import sys
from pathlib import Path

os.environ.setdefault("PYBAMM_DISABLE_TELEMETRY", "true")
import numpy as np  # noqa: E402
import pybamm  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

pybamm.set_logging_level("ERROR")
OCV_SETS = [  # (file tag, label, PyBaMM set, lower cut-off, upper cut-off)
    ("lco", "LCO / graphite pouch (Marquis2019)", "Marquis2019", 3.0, 4.2),
    ("nmc", "NMC811 / graphite-SiOx, LG M50 (Chen2020)", "Chen2020", 2.5, 4.2),
    ("lfp", "LFP / graphite, A123 26650 (Prada2013)", "Prada2013", 2.0, 3.6),
]
M50_RATES = [0.2, 0.5, 1.0, 1.5, 2.0]
LIPO_RATES = [1, 5, 10, 20]


def slow_discharge(pset, lo, hi):
    pv = pybamm.ParameterValues(pset)
    pv["Lower voltage cut-off [V]"], pv["Upper voltage cut-off [V]"] = lo, hi
    exp = pybamm.Experiment([f"Discharge at C/50 until {lo} V"], period="5 minutes")
    sol = pybamm.Simulation(pybamm.lithium_ion.SPMe(), parameter_values=pv,
                            experiment=exp).solve(initial_soc=1.0)
    q = sol["Discharge capacity [A.h]"].entries
    return 1 - q / q[-1], sol["Voltage [V]"].entries, q[-1]


def m50_rate(c_rate):
    pv = pybamm.ParameterValues("Chen2020")
    exp = pybamm.Experiment([f"Discharge at {c_rate}C until 2.5 V"], period="10 seconds")
    sol = pybamm.Simulation(pybamm.lithium_ion.DFN(), parameter_values=pv,
                            experiment=exp).solve()
    q, v = sol["Discharge capacity [A.h]"].entries, sol["Voltage [V]"].entries
    return q, v


def main():
    b.RESULTS.mkdir(exist_ok=True)
    print("1. Resting-voltage curves (C/50, PyBaMM SPMe)")
    for tag, label, pset, lo, hi in OCV_SETS:
        soc, v, q = slow_discharge(pset, lo, hi)
        mid = (soc > 0.2) & (soc < 0.8)
        slope = np.polyfit(soc[mid], v[mid], 1)[0] / 100            # V per 1 % of SoC
        print(f"   {label:44s} {q:5.2f} Ah, average {np.trapezoid(v, -soc):.3f} V, "
              f"20-80 % slope {slope * 1000:5.1f} mV per 1 % SoC")
        np.savetxt(b.RESULTS / f"ocv_{tag}.csv", np.column_stack([soc, v]), delimiter=",",
                   header="soc,v", comments="", fmt="%.5f")
    lip = b.LIPO_OCV[(b.LIPO_SOC >= 0.2) & (b.LIPO_SOC <= 0.8)]
    print(f"   {'our LiPo table':44s} average {np.trapezoid(b.LIPO_OCV, b.LIPO_SOC):.3f} V, "
          f"20-80 % slope {(lip[-1] - lip[0]) / 60 * 1000:5.1f} mV per 1 % SoC")

    print("2. LG M50 at different C-rates (PyBaMM DFN, 25 C) against its datasheet")
    rows = []
    for c in M50_RATES:
        q, v = m50_rate(c)
        e = np.trapezoid(v, q)
        rows.append((c, q, v))
        print(f"   {c:3.1f}C = {c * 5.0:4.1f} A: {q[-1]:.3f} Ah, {e:5.2f} Wh, average {e / q[-1]:.3f} V"
              + ("   (datasheet: 18.20 Wh nominal at 0.2C, average 3.63 V)" if c == 0.2 else "")
              + ("   (datasheet maximum, 7.275 A)" if c == 1.5 else "")
              + ("   (above the datasheet maximum)" if c > 1.5 else ""))
    with open(b.RESULTS / "m50_rates.csv", "w") as fh:
        fh.write("c_rate,ah,v\n")
        for c, q, v in rows:
            for qq, vv in zip(q, v):
                fh.write(f"{c},{qq:.5f},{vv:.5f}\n")

    print("3. Our typical LiPo cell (ecm.py) at 1C to 20C, 25 C start, to 3.0 V")
    with open(b.RESULTS / "lipo_rates.csv", "w") as fh:
        fh.write("c_rate,ah,v,temp\n")
        for c in LIPO_RATES:
            i = c * b.LIPO["q_ah"]
            r = ecm.simulate(ecm.constant("I", i), t_end=3.6e3 / c * 1.05, s=1, p=1,
                             dt=0.05 if c >= 10 else 0.5, v_stop=3.0, mass=b.LIPO["mass"],
                             area=b.PACK_AREA / 4)
            e = r["wh"][-1]
            print(f"   {c:2d}C = {i:5.0f} A: {r['ah'][-1]:.2f} Ah, {e:5.2f} Wh, average "
                  f"{e / r['ah'][-1]:.3f} V, cell {r['temp'][-1]:5.1f} C at the end")
            step = max(1, len(r["t"]) // 400)
            for k in range(0, len(r["t"]), step):
                fh.write(f"{c},{r['ah'][k]:.5f},{r['v'][k]:.5f},{r['temp'][k]:.2f}\n")


if __name__ == "__main__":
    main()

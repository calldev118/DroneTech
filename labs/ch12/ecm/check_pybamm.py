"""Check our equivalent-circuit model against PyBaMM's Thevenin model (Section 12.2).

Two independent programs, the same cell: OCV table, R0, R1, C1, the same rise of resistance near
empty, constant temperature. If the voltages agree to a millivolt or so, ecm.py has no slip.
Needs PyBaMM in the venv (README). Telemetry is switched off below.

    python3 ecm/check_pybamm.py
"""
import os
import sys
from pathlib import Path

os.environ.setdefault("PYBAMM_DISABLE_TELEMETRY", "true")
import numpy as np  # noqa: E402
import pybamm  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import battery as b  # noqa: E402
import ecm  # noqa: E402

CELL = b.LIPO
SOC0 = 0.999                     # PyBaMM stops at exactly 100 %, so start a hair below
# (seconds from, amps) for one cell: a flight-like profile, then on to empty
PROFILE = [(0, 5.0), (600, 0.0), (720, 8.5), (750, 0.0), (870, 12.0)]


def run_pybamm():
    pybamm.set_logging_level("ERROR")
    pv = pybamm.ParameterValues("ECM_Example")
    ocv = pybamm.Interpolant  # shorthand

    def f_ocv(soc):
        return ocv(b.LIPO_SOC, b.LIPO_OCV, soc, interpolator="linear")

    def soc_factor(soc):
        return 1 + 0.5 * pybamm.exp(-soc / 0.10)

    pv.update({
        "Cell capacity [A.h]": CELL["q_ah"], "Nominal cell capacity [A.h]": CELL["q_ah"],
        "Initial SoC": SOC0, "Upper voltage cut-off [V]": 4.25, "Lower voltage cut-off [V]": 3.3,
        "Open-circuit voltage [V]": lambda sto: f_ocv(sto),
        "R0 [Ohm]": lambda T, I, soc: CELL["r0"] * soc_factor(soc),
        "R1 [Ohm]": lambda T, I, soc: CELL["r1"] * soc_factor(soc),
        "C1 [F]": lambda T, I, soc: CELL["tau1"] / (CELL["r1"] * soc_factor(soc)),
        "Entropic change [V/K]": lambda ocv, T: 0 * ocv,
        "Cell thermal mass [J/K]": 1e9, "Jig thermal mass [J/K]": 1e9,   # hold 25 C
    })
    exp = pybamm.Experiment([
        "Discharge at 5 A for 10 minutes", "Rest for 2 minutes",
        "Discharge at 8.5 A for 30 seconds", "Rest for 2 minutes",
        "Discharge at 12 A until 3.3 V"], period="1 second")
    sol = pybamm.Simulation(pybamm.equivalent_circuit.Thevenin(), parameter_values=pv,
                            experiment=exp).solve()
    return sol["Time [s]"].entries, sol["Voltage [V]"].entries


def main():
    t_p, v_p = run_pybamm()
    # Our model with the same tau: C1 tracks R1 above, so tau stays CELL["tau1"].
    r = ecm.simulate(ecm.steps(PROFILE), t_end=t_p[-1], cell=CELL, s=1, p=1, dt=0.25, soc0=SOC0,
                     thermal=False, v_stop=3.3)
    v_ours = np.interp(t_p, r["t"], r["v"])
    ok = t_p <= r["t"][-1]
    err = np.abs(v_ours - v_p)[ok]
    # At a load step the two programs sample the jump at slightly different instants, and in
    # the last 5 % of charge the OCV curve is so steep (about 70 mV per 1 % of SoC) that a
    # 0.1 % difference in SoC shows as several mV: leave those points out of the "steady"
    # figure, but print the overall maximum too.
    tt = t_p[ok]
    edges = np.array([ts for ts, _ in PROFILE[1:]])
    steady = (np.min(np.abs(tt[:, None] - edges[None, :]), axis=1) > 1.0) & (v_p[ok] > 3.65)
    print(f"PyBaMM {pybamm.__version__} Thevenin model vs ecm.py, one LiPo cell, flight-like profile")
    print(f"  time to 3.3 V: PyBaMM {t_p[-1] / 60:.2f} min, ecm.py {r['t'][-1] / 60:.2f} min")
    print(f"  voltage difference: max {err[steady].max() * 1e6:.1f} microvolts, mean "
          f"{err[steady].mean() * 1e6:.1f} microvolts away from load steps and above 3.65 V "
          f"({steady.sum()} points); {err.max() * 1000:.1f} mV at worst (a step edge or the "
          f"steep last 5 %)")
    b.RESULTS.mkdir(exist_ok=True)
    np.savetxt(b.RESULTS / "ecm_vs_pybamm.csv", np.column_stack([t_p[ok], v_p[ok], v_ours[ok]]),
               delimiter=",", header="t_s,v_pybamm,v_ecm", comments="", fmt="%.4f")


if __name__ == "__main__":
    main()

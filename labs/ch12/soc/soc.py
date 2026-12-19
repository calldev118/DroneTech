"""How much charge is left? Four estimators against the truth, over an RD-2 flight (Section 12.7).

  A  raw voltage:         the pack voltage under load, looked up in the OCV table
  B  load-compensated:    (V + I R_est) looked up in the table (ArduPilot's sag-compensated
                          voltage and PX4's load compensation do this)
  C  coulomb counting:    100 % at power-on, minus the counted mAh over BATT_CAPACITY
                          (ArduPilot's percentage works this way)
  D  fused:               starts from the resting voltage, then counts mAh, and leans on the
                          load-compensated voltage more as the pack empties (the idea of PX4's
                          estimator; this is our simple version, not PX4's code)
Three cases: a full pack at 25 C; a half-charged pack plugged in by mistake; a full pack at 5 C.
The current sensor reads 3 % high (R57 allows up to 3 %). Writes results/soc_est.csv.

    python3 soc/soc.py
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

R_EST = 0.020                  # ohm, the pack resistance set in the autopilot (25 C value)
GAIN_ERR = 1.03                # current sensor reads 3 % high
CAPACITY_SET = 5.0             # Ah, BATT_CAPACITY / BAT1_CAPACITY


def flight_load(t):
    """Hover power, with a 5 s climb at 450 W every 3 minutes."""
    return "P", (450.0 if (t % 180) < 5 and t > 10 else b.RD2_P_HOVER)


def estimators(r, soc_boot):
    t, i, v = r["t"], r["i"] * GAIN_ERR, r["v"]
    dt = np.diff(t, prepend=t[0])
    a = b.lipo_soc(v / 4)
    vb = b.lipo_soc((v + i * R_EST) / 4)
    c = 1.0 - np.cumsum(i * dt) / 3600 / CAPACITY_SET
    d = np.empty_like(c)
    d[0] = soc_boot                                      # resting voltage before arming
    for k in range(1, len(t)):
        pred = d[k - 1] - i[k] * dt[k] / 3600 / CAPACITY_SET
        w = 0.002 * (1.0 - pred) * dt[k]                 # more weight on voltage when emptier
        d[k] = (1 - w) * pred + w * vb[k]
    return dict(A=a, B=vb, C=c, D=d)


CASES = [("full pack, 25 C", 1.0, 25.0), ("half pack plugged in, 25 C", 0.5, 25.0),
         ("full pack, 5 C", 1.0, 5.0)]


def main():
    b.RESULTS.mkdir(exist_ok=True)
    rows = []
    for label, soc0, temp in CASES:
        r = ecm.simulate(flight_load, 3600, soc0=soc0, t_air=temp, v_stop=b.RD2_LAND_V, dt=0.5)
        soc_boot = float(b.lipo_soc(b.lipo_ocv(soc0)))    # resting voltage before arming
        est = estimators(r, soc_boot)
        true = r["soc"]
        k25 = int(np.argmin(np.abs(true - 0.25)))
        print(f"{label}: flight to {b.RD2_LAND_V} V/cell lasts {r['t'][-1] / 60:.1f} min")
        for key, name in [("A", "raw voltage"), ("B", "load-compensated voltage"),
                          ("C", "coulomb count from 100 %"), ("D", "fused")]:
            e = est[key] - true
            busy = r["i"] > 0.5
            print(f"   {key} {name:26s}: worst error {np.max(np.abs(e[busy])):5.1%}; when the "
                  f"truth is 25 % it says {est[key][k25]:5.1%}")
        for k in range(0, len(true), 20):
            rows.append([CASES.index((label, soc0, temp)), r["t"][k], true[k],
                         *(est[x][k] for x in "ABCD")])
    np.savetxt(b.RESULTS / "soc_est.csv", np.array(rows), delimiter=",",
               header="case,t_s,true,A,B,C,D", comments="", fmt="%.4f")


if __name__ == "__main__":
    main()

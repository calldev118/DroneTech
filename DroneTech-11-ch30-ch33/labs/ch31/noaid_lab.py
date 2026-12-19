"""Lab 31.3, part 2: why RD-2 drifts further than drag explains after GNSS loss.

    tools/sitl/venv/bin/python labs/ch31/noaid_lab.py         # about 1 minute

With no position source left, ArduPilot's EKF3 fuses the last known position as a
pseudo-measurement with an uncertainty of EK3_NOAID_M_NSE metres (default 10; see
sources/ardupilot-4.7.3.txt). A drone carried away by the wind contradicts that measurement,
and the filter turns part of the contradiction into a tilt error. Four flights at 30 m:
calm and a 5 m/s wind from the west, with the default 10 m and with 50 m. Reported: the
drift, the true lean late in the descent (SIMSTATE) and the true ground speed then.
Writes results/noaid.json.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
import rd2_frame as F                            # noqa: E402
import sitl31 as S                               # noqa: E402
import suite as SU                               # noqa: E402  (R189's WP_SPD_DN)


def flight(nse, wind):
    p = dict(EK3_NOAID_M_NSE=nse) | SU.FIX
    with S.SITL("noaid", F.frame_json(), speedup=10, params=p) as s:
        s.ready()
        s.takeoff(30)
        for k, v in dict(SIM_WIND_SPD=wind, SIM_WIND_DIR=270, SIM_WIND_T=1,
                         SIM_WIND_TC=0.1).items():
            s.set_param(k, v)
        s.goto(s.s["en"], s.s["ee"], 30)
        s.run_for(20)
        n0, e0, t0 = s.s["n"], s.s["e"], s.s["t"]
        s.set_param("SIM_GPS1_ENABLE", 0, check=False)
        s.run_until(lambda st: not st["armed"], 150)
        T = s.table(t0)
    tt = T["t"] - t0
    late = (tt > 30) & (tt < 45)
    ve = np.gradient(T["e"], T["t"])
    return dict(nse=nse, wind=wind, drift_n=float(T["n"][-1] - n0),
                drift_e=float(T["e"][-1] - e0),
                drift=float(np.hypot(T["n"][-1] - n0, T["e"][-1] - e0)),
                roll_late=float(np.mean(T["troll"][late])),
                pitch_late=float(np.mean(T["tpitch"][late])),
                ve_late=float(np.mean(ve[(tt > 40) & (tt < 45)])))


def main():
    out = []
    for nse in (10, 50):
        for wind in (0, 5):
            r = flight(nse, wind)
            out.append(r)
            print({k: round(v, 2) for k, v in r.items()})
    (HERE / "results" / "noaid.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()

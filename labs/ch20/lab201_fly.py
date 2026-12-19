"""Lab 20.1: fly RD-2 in your own simulator (book Section 20.9).

    python labs/ch20/lab201_fly.py            # the square mission in 5 m/s wind with gusts
    python labs/ch20/lab201_fly.py --calm     # the same with no wind
    python labs/ch20/lab201_fly.py --hover 8  # hover 40 s in 8 m/s gusty wind

RD-2 takes off from the ground, climbs to 10 m, flies a 20 m square (corners held 6 s
each) and lands. The controller is the placeholder in quadsim/ctrl.py (Chapter 23 replaces
it). Results go to labs/ch20/results/lab201_*.csv (50 rows a second) and a summary to .json.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rd2model as RD  # noqa: E402
from quadsim import model as MD, ctrl as C, sim as S, wind as W  # noqa: E402

WAYPOINTS = [  # (time from, NED position, yaw deg)
    (0.0, (0.0, 0.0, -10.0), 0.0),
    (8.0, (20.0, 0.0, -10.0), 0.0),
    (16.0, (20.0, 20.0, -10.0), 90.0),
    (24.0, (0.0, 20.0, -10.0), 180.0),
    (32.0, (0.0, 0.0, -10.0), 270.0),
    (40.0, (0.0, 0.0, 0.3), 270.0),
]
T_END = 50.0


def setpoint(t):
    sp = WAYPOINTS[0]
    for w in WAYPOINTS:
        if t >= w[0]:
            sp = w
    return {"pos": list(sp[1]), "yaw": math.radians(sp[2])}


def summary(log, dt):
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (log["q"][:, 1] ** 2 + log["q"][:, 2] ** 2), -1, 1)))
    p_batt = log["v_bus"] * log["i_batt"]
    e_wh = np.trapezoid(p_batt, log["t"]) / 3600
    q_mah = np.trapezoid(log["i_batt"], log["t"]) / 3.6
    air = log["t"] > 3.0
    return dict(max_tilt_deg=float(tilt.max()), max_duty=float(log["u"].max()),
                min_duty=float(log["u"][air].min()), max_batt_a=float(log["i_batt"].max()),
                mean_power_w=float(p_batt[air].mean()), energy_wh=float(e_wh),
                charge_mah=float(q_mah), min_bus_v=float(log["v_bus"].min()),
                max_alt=float(-log["p"][:, 2].min()))


def mission(wind_speed, gusts=True, seed=3):
    P = MD.Params()
    x0 = MD.state0([0.0, 0.0, 0.0], P.n, w_rotor=1500 * RD.RPM2RAD)
    wind = W.Wind(wind_speed, from_deg=270.0, gusts=gusts, t_end=T_END + 1, seed=seed)
    sim = S.Sim(P, x0, dt=0.002, wind=wind)
    ctrl = C.Cascade(P)
    return sim.run(T_END, ctrl, setpoint)


def hover(wind_speed, t_end=40.0, seed=5):
    P = MD.Params()
    wind = W.Wind(wind_speed, from_deg=270.0, gusts=True, t_end=t_end + 1, seed=seed)
    sim = S.Sim(P, MD.state0([0, 0, -10.0], P.n), dt=0.002, wind=wind)
    ctrl = C.Cascade(P)
    return sim.run(t_end, ctrl, lambda t: {"pos": [0.0, 0.0, -10.0], "yaw": 0.0})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calm", action="store_true")
    ap.add_argument("--hover", type=float, default=None)
    a = ap.parse_args()
    t0 = time.time()
    if a.hover is not None:
        name, log = f"lab201_hover{a.hover:g}", hover(a.hover)
    else:
        name = "lab201_calm" if a.calm else "lab201_mission"
        log = mission(0.0 if a.calm else 5.0)
    s = summary(log, 0.002)
    s["wall_s"] = time.time() - t0
    S.save_csv(log, RD.RESULTS / f"{name}.csv", every=10)
    (RD.RESULTS / f"{name}.json").write_text(json.dumps(s, indent=1))
    for k, v in s.items():
        print(f"  {k:14s} {v:.3f}")


if __name__ == "__main__":
    main()

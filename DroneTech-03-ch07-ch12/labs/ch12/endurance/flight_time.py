"""RD-2's flight time from the battery model, and when its failsafes fire (Sections 12.6-12.8).

For each case the pack (ecm.py) feeds RD-2's hover power, which comes from Chapter 8's
performance model at the drone's mass (Chapter 7's measured propeller). The current rises as the
voltage falls, because the motors need a steady power. We record:
  * the time to 20 % charge left (RTL by counted mAh: the endurance R3 asks about),
  * the time to 10 % left (land),
  * when R14's raw-voltage thresholds fire (3.5 and 3.3 V per cell under load, read at the power
    module, so the 3.4 mOhm of leads, XT60 and module count too).
Earlier chapters used "80 % of 74 Wh": that line is printed for comparison.
Writes results/flight_cases.csv for the figure.

    python3 endurance/flight_time.py
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

b.labs_path("ch08")
sys.path.insert(0, str(HERE.parents[1] / "ch08" / "performance"))
from rd2_perf import Quad  # noqa: E402

CASES = [  # label, air C, pack start C, capacity x, resistance x, mass kg, capacity set (Ah)
    ("new pack, 25 C", 25, 25, 1.0, 1.0, b.RD2_MASS, 5.0),
    ("new pack, 40 C summer day", 40, 40, 1.0, 1.0, b.RD2_MASS, 5.0),
    ("new pack, 5 C, pack cold", 5, 5, 1.0, 1.0, b.RD2_MASS, 5.0),
    ("new pack, 5 C, pack kept warm", 5, 25, 1.0, 1.0, b.RD2_MASS, 5.0),
    ("old pack (80 %, 1.5 x R), 25 C", 25, 25, 0.8, 1.5, b.RD2_MASS, 5.0),
    ("old pack, capacity set to 4.0 Ah", 25, 25, 0.8, 1.5, b.RD2_MASS, 4.0),
    ("new pack, 2.0 kg (R1 limit), 25 C", 25, 25, 1.0, 1.0, 2.0, 5.0),
]


def first(t, mask):
    idx = np.flatnonzero(mask)
    return t[idx[0]] / 60 if len(idx) else float("nan")


def mins(x):
    return f"{x:7.1f}min" if x == x else "    never"


def run(case):
    label, t_air, t0, qx, rx, mass, q_set = case
    p = Quad(mass=mass).power(0.0)["p_el"]
    r = ecm.simulate(ecm.constant("P", p), 3600, t_air=t_air, t0=t0, q_scale=qx, r_scale=rx,
                     v_stop=3.0, dt=0.5)
    t = r["t"]
    v_pm = (r["v"] - r["i"] * b.RD2_R_PATH) / 4              # per cell, at the power module
    used = r["ah"] / q_set                                    # counted against BATT_CAPACITY
    return dict(label=label, p=p, r=r,
                t20=first(t, used >= 0.80), t10=first(t, used >= 0.90),
                t_rtl_v=first(t, v_pm < b.RD2_RTL_V), t_land_v=first(t, v_pm < b.RD2_LAND_V),
                t_empty=t[-1] / 60, soc_at_rtl_v=np.interp(first(t, v_pm < b.RD2_RTL_V) * 60,
                                                           t, r["soc"]))


def main():
    b.RESULTS.mkdir(exist_ok=True)
    p0 = Quad(mass=b.RD2_MASS).power(0.0)["p_el"]
    print(f"Earlier chapters: 80 % of 74 Wh at {p0:.1f} W = {0.8 * 74 / p0 * 60:.1f} min\n")
    print(f"{'case':36s} {'power':>7s} {'20 % left':>9s} {'10 % left':>9s} "
          f"{'R14 3.5V':>9s} {'R14 3.3V':>9s} {'SoC at 3.5V':>11s}")
    rows = []
    for case in CASES:
        o = run(case)
        print(f"{o['label']:36s} {o['p']:6.1f}W {mins(o['t20'])} {mins(o['t10'])} "
              f"{mins(o['t_rtl_v'])} {mins(o['t_land_v'])} {o['soc_at_rtl_v']:10.0%}")
        r = o["r"]
        for k in range(0, len(r["t"]), 20):
            rows.append([CASES.index(case), r["t"][k], r["i"][k], r["v"][k], r["soc"][k],
                         r["temp"][k]])
    np.savetxt(b.RESULTS / "flight_cases.csv", np.array(rows), delimiter=",",
               header="case,t_s,i_a,v_pack,soc,temp_c", comments="", fmt="%.4f")
    print("\n'20 % left' counts mAh against the capacity set in the autopilot. With the label's\n"
          "5,000 mAh an old pack is nearly empty when the counter says 20 %: the raw-voltage\n"
          "threshold fires first. Set the capacity you measured (Lab 12.1) and the counter is right.")


if __name__ == "__main__":
    main()

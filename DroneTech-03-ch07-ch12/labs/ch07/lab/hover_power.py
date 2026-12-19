"""Lab 7.1: RD-2's hover power three ways, momentum theory, BEMT and measured
data, and what each one costs and knows.

Run:  python3 lab/hover_power.py   (from labs/ch07; about 20 s)
Writes results/lab71.csv for the book's table.
"""
import csv
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "bemt"))
import rotor  # noqa: E402
from bemt import Rotor, calibrate  # noqa: E402
from polars import Section  # noqa: E402

T = rotor.RD2_T_HOVER
ETA = rotor.RD2_ETA_ME
E_USE = rotor.RD2_PACK_WH * rotor.RD2_USABLE


def bemt_at_thrust(model, thrust=T):
    """rpm at which a BEMT model gives the thrust, and the power there."""
    lo, hi = 2000.0, 9000.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if model.solve(mid)["T"] < thrust:
            lo = mid
        else:
            hi = mid
    r = model.solve(0.5 * (lo + hi))
    return r["rpm"], r["P"], r["FM"]


def row(method, rpm, p_shaft, fm, note):
    p_el = 4 * p_shaft / ETA
    return dict(method=method, rpm=rpm, p_rotor=p_shaft, p_elec=p_el,
                fm=fm, endurance=E_USE / p_el * 60, note=note)


def main():
    rows = []
    p_id = rotor.ideal_power(T, rotor.RD2_A)
    rows.append(row("Momentum, ideal", float("nan"), p_id, 1.0, "the least possible; no blades"))
    rows.append(row("Momentum, FM 0.65", 6017, p_id / 0.65, 0.65,
                    "Chapter 1 assumption; rpm from the Ch 3 practice fit"))
    s5 = Section(5.0)
    rpm, p, fm = bemt_at_thrust(Rotor(section=s5))
    rows.append(row("BEMT, Ncrit 5", rpm, p, fm, "E63 sections from XFOIL, no calibration"))
    db, cf = calibrate(section=s5)
    rpm, p, fm = bemt_at_thrust(Rotor(section=s5, dbeta=db, cd_factor=cf))
    rows.append(row("BEMT, calibrated", rpm, p, fm,
                    f"blade angle {db:+.1f} deg, drag x{cf:.2f} from one static point"))
    rpm = rotor.rpm_for_thrust(rotor.PROP, T)
    _, p = rotor.thrust_power(rotor.PROP, rpm)
    r, ct, cp = rotor.static()
    import numpy as np
    fm = rotor.figure_of_merit(np.interp(rpm, r, ct), np.interp(rpm, r, cp))
    rows.append(row("Measured (UIUC)", rpm, p, fm, "wind-tunnel static test of the real propeller"))

    print(f"RD-2 hover: {T:.2f} N per rotor, motor+ESC efficiency {ETA}, {E_USE:.1f} Wh usable\n")
    print(f"{'method':20s} {'rpm':>6s} {'W/rotor':>8s} {'FM':>6s} {'battery W':>10s} "
          f"{'endurance':>10s}")
    for x in rows:
        rpm_txt = "-" if math.isnan(x["rpm"]) else f"{x['rpm']:.0f}"
        print(f"{x['method']:20s} {rpm_txt:>6s} {x['p_rotor']:8.1f} {x['fm']:6.3f} "
              f"{x['p_elec']:10.1f} {x['endurance']:8.1f} min   {x['note']}")
    meas = rows[-1]["p_rotor"]
    print("\nError in shaft power against the measurement:")
    for x in rows[1:-1]:
        print(f"  {x['method']:20s} {(x['p_rotor'] / meas - 1) * 100:+5.1f} %")

    out = HERE.parent / "results"
    out.mkdir(exist_ok=True)
    with open(out / "lab71.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()

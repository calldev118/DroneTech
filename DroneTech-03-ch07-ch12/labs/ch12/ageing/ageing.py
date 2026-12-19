"""How lithium cells age, from published numbers (Section 12.6).

  1. Calendar ageing: capacity left after a year of storage, by temperature and charge
     (Battery University BU-702, Table 2, estimates for Li-ion cobalt cells).
  2. Cycle ageing: the Molicel P45B datasheet's guaranteed capacity after 500 cycles at three
     currents, as loss per cycle.
  3. What that means for RD-2: packs per year, and a pack's flight time when it is old.
Writes results/ageing.csv for the figure.

    python3 ageing/ageing.py
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

# BU-702 Table 2: recoverable capacity after one year (the 60 C, 100 % figure is after 3 months)
BU702 = [  # (temperature C, at 40 % charge, at 100 % charge)
    (0, 0.98, 0.94),
    (25, 0.96, 0.80),
    (40, 0.85, 0.65),
    (60, 0.75, 0.60),
]
FLIGHTS_PER_YEAR = 300          # about one flight a day: the user's study drone
RETIRE = 0.80                   # retire a pack at 80 % of its rated capacity


def main():
    b.RESULTS.mkdir(exist_ok=True)
    print("1. One year in storage (BU-702 estimates; 60 C at full charge is after only 3 months)")
    for t, s40, s100 in BU702:
        print(f"   {t:3d} C: stored at 40 % charge keeps {s40:.0%}, stored full keeps {s100:.0%}"
              f"  -> full costs {s40 - s100:.0%} more")
    car = 1 - BU702[3][2]               # full, 60 C, 3 months
    cupboard = 1 - BU702[1][1]          # 40 %, 25 C, per year
    print(f"   A full pack left 3 months in a car in the sun (60 C) loses {car:.0%}; a storage-charged\n"
          f"   pack in a 25 C cupboard loses {cupboard:.0%} a year, so it would take "
          f"{car / cupboard:.0f} years (counting steadily).")

    print("\n2. Cycle ageing, Molicel P45B datasheet minimums after 500 cycles at 23 C")
    with open(b.RESULTS / "ageing.csv", "w") as fh:
        fh.write("kind,x,y,label\n")
        for t, s40, s100 in BU702:
            fh.write(f"calendar40,{t},{s40},\ncalendar100,{t},{s100},\n")
        for amps, keep in b.P45B["cycles"]:
            per_cycle = (1 - keep) / 500
            print(f"   {amps:4.1f} A ({amps / b.P45B['q_ah']:3.1f}C): keeps {keep:.0%} -> "
                  f"{per_cycle * 1e4:.1f} per 10,000 per cycle; 80 % after about "
                  f"{0.20 / per_cycle:4.0f} cycles")
            fh.write(f"cycle,{amps},{keep},P45B\n")

    print(f"\n3. RD-2: {FLIGHTS_PER_YEAR} flights a year")
    for cycles_to_80 in (300, 500):
        print(f"   a pack that reaches {RETIRE:.0%} after {cycles_to_80} cycles: "
              f"{FLIGHTS_PER_YEAR / cycles_to_80:.1f} packs a year with one pack; with three packs "
              f"in rotation each lasts {3 * cycles_to_80 / FLIGHTS_PER_YEAR:.1f} years (if storage "
              f"ageing does not end it first)")
    new = ecm.simulate(ecm.constant("P", b.RD2_P_HOVER), 3600, v_stop=b.RD2_LAND_V)
    old = ecm.simulate(ecm.constant("P", b.RD2_P_HOVER), 3600, v_stop=b.RD2_LAND_V,
                       q_scale=RETIRE, r_scale=1.5)
    print(f"   hover to {b.RD2_LAND_V} V per cell: new pack {new['t'][-1] / 60:.1f} min; at the end "
          f"of its life ({RETIRE:.0%} capacity, 1.5 x resistance) {old['t'][-1] / 60:.1f} min; "
          f"its lowest voltage at a 34 A punch from half charge is "
          f"{float(b.lipo_ocv(0.5)) - 34 * 1.5 * 5e-3:.2f} V per cell (new "
          f"{float(b.lipo_ocv(0.5)) - 34 * 5e-3:.2f} V)")


if __name__ == "__main__":
    main()

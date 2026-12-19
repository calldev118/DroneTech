"""Chapter 2 lab — check every LiPo in your battery log.

Reads battery_log.csv (one row per pack, updated after each charge) and gives
each pack a verdict: OK, WATCH or RETIRE. The rules are the ones in Section 2.2:
  * a puffed pack is retired at once, whatever its numbers say
  * cells at rest should agree within 0.02 V; 0.05 V or more means a weak cell
  * internal resistance (IR) that has grown by 50 % or more means a worn pack
  * a resting cell below 3.0 V may be damaged inside
Energy (Wh) and the airline rule are printed too, for travel.

Run:  python3 battery_log.py            (uses battery_log.csv next to it)
      python3 battery_log.py my_log.csv
Needs only the Python standard library.
"""
import csv
import sys
from pathlib import Path

from safety_numbers import airline_rule, pack_energy_Wh


def verdict(row):
    """Return (verdict, reasons) for one pack."""
    volts = [float(v) for v in row["rest_volts"].split()]
    spread = max(volts) - min(volts)
    ir_growth = float(row["ir_now_mohm"]) / float(row["ir_new_mohm"]) - 1
    reasons, level = [], 0          # 0 = OK, 1 = WATCH, 2 = RETIRE

    if row["puffed"].strip().lower() == "yes":
        reasons.append("puffed")
        level = 2
    if min(volts) < 3.0:
        reasons.append(f"cell at {min(volts):.2f} V (over-discharged)")
        level = 2
    if spread >= 0.05:
        reasons.append(f"cells differ by {spread * 1000:.0f} mV")
        level = max(level, 2 if spread >= 0.10 else 1)
    elif spread > 0.02:
        reasons.append(f"cells differ by {spread * 1000:.0f} mV")
        level = max(level, 1)
    if ir_growth >= 0.5:
        reasons.append(f"IR up {ir_growth * 100:.0f} %")
        level = max(level, 1)
    return ["OK", "WATCH", "RETIRE"][level], reasons


def main(path):
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    print(f"{'pack':8s} {'Wh':>6s}  {'verdict':7s}  reasons / travel")
    for row in rows:
        wh = pack_energy_Wh(int(row["cells"]), float(row["capacity_mAh"]))
        v, reasons = verdict(row)
        why = ", ".join(reasons) if reasons else "-"
        print(f"{row['pack']:8s} {wh:6.1f}  {v:7s}  {why}  [{airline_rule(wh)}]")


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    main(sys.argv[1] if len(sys.argv) > 1 else here / "battery_log.csv")

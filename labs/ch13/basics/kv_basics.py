"""KV, Kt and where they come from (Sections 13.1 to 13.3).

1. The bicycle-gear numbers: no-load speed and torque constant for any KV and cell count.
2. Where KV comes from: turns per tooth of a 2212-size motor, from F = B I L.
3. The table behind Figure 13.4: no-load rpm against volts for 400, 920 and 2,000 KV.
Run: python3 labs/ch13/basics/kv_basics.py
"""
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402


def no_load(kv, cells, v_per_cell=3.7):
    rpm_no_load = kv * cells * v_per_cell        # 920 x 4 x 3.7 = 13,616 rpm
    kt = 60 / (2 * math.pi * kv)                  # 0.0104 N m/A
    return rpm_no_load, kt


def turns_per_tooth(kv, b_gap=0.6, stack=0.013, r_gap=0.0112, k_w=0.866):
    """Turns per tooth of a 9-tooth, 12-pole motor in six-step drive (two phases conduct).

    Torque = 2 phases x 3 coils x 2 sides x N turns x k_w x B I L r = 12 N k_w B L r x I,
    so Kt = 12 N k_w B L r. B (average gap flux density) is ASSUMED, typical of neodymium
    outrunners; k_w = 0.866 is the winding factor of the 9-tooth/12-pole combination.
    """
    kt = 60 / (2 * math.pi * kv)
    return kt / (12 * k_w * b_gap * stack * r_gap)


def main():
    print("1. KV as gearing")
    for kv, cells in ((920, 4), (920, 3), (780, 4), (2000, 6), (400, 12)):
        rpm, kt = no_load(kv, cells)
        print(f"   {kv:5d} KV on {cells:2d}S ({cells*3.7:5.1f} V): no load {rpm:7,.0f} rpm, "
              f"Kt {kt:.5f} N m/A, torque per amp x {1/kt:.0f}")
    print("   RD-2 hover torque 0.0711 N m needs", ", ".join(
        f"{0.0711 / no_load(kv, 4)[1]:.2f} A at {kv} KV" for kv in (400, 780, 920, 2000)))

    print("\n2. Turns per tooth of a 22 x 13 mm stator (B = 0.6 T assumed)")
    for kv in (780, 920):
        n = turns_per_tooth(kv)
        print(f"   {kv} KV: Kt {60/(2*math.pi*kv):.5f} N m/A -> N = {n:.1f} turns per tooth")
    n780, n920 = turns_per_tooth(780), turns_per_tooth(920)
    print(f"   ratio {n780/n920:.3f} (= 920/780 = {920/780:.3f}): e.g. 13 and 11 turns "
          f"-> {780*13/11:.0f} KV from the 780 KV winding")

    print("\n3. Electrical vs mechanical speed (12 poles = 6 pole pairs)")
    rpm_h = M.rd2_hover()[0]
    print(f"   RD-2 hover {rpm_h:.0f} rpm -> {rpm_h*6:,.0f} eRPM, electrical {rpm_h*6/60:.0f} Hz, "
          f"commutations {rpm_h*6/60*6:,.0f} per second")

    M.RESULTS.mkdir(exist_ok=True)
    with open(M.RESULTS / "kv_noload.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["volts", "kv400", "kv920", "kv2000"])
        for i in range(0, 51):
            v = i * 0.5
            w.writerow([v, 400 * v, 920 * v, 2000 * v])
    print("\nwrote results/kv_noload.csv")


if __name__ == "__main__":
    main()

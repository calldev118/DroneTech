"""Beyond the battery: tethers, hybrids, hydrogen and sunlight (Section 14.10).

1. A tether for RD-2: 220 W at the drone through 100 m of two-wire cable. At battery voltage
   the copper would weigh more than the drone; at 400 V a thin pair is enough. For each voltage:
   the conductor that keeps the drop to 5 %, its copper mass, and the loss.
2. Could RD-3 cruise on sunlight? Its wing (0.5 m^2), 70 % covered with 22 % cells, at an
   Indian noon (about 900 W/m^2 on a horizontal surface; ASSUMED), with 85 % for wiring, MPPT
   and the wing's curvature (ASSUMED), against its 72.7 W cruise power (Chapter 8).
3. System energy per kilogram, from this chapter's packs and published figures (sources in
   the chapter's further reading); claims marked as claims.
Writes results/specific_energy.csv.

    python3 alt/alternatives.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

RHO_CU = S.elec.RHO_CU


def tether(p=220.0, length=100.0, drop=0.05):
    print(f"1. A {length:.0f} m tether carrying {p:.0f} W to the drone, at most {drop:.0%} drop")
    for v in (16.0, 48.0, 400.0, 800.0):
        i = p / v
        r_max = drop * v / i                               # out and back
        a = RHO_CU * 2 * length / r_max                    # m^2 per conductor
        mass = 8960 * a * 2 * length
        print(f"   {v:5.0f} V: {i:5.2f} A, loop R <= {r_max:7.3f} ohm, copper "
              f"{a * 1e6:7.3f} mm^2 per wire, {mass * 1000:7.0f} g of copper, loss {i * i * r_max:.1f} W")


def solar_rd3():
    area, cover, eff, sun, sys_eff = 0.5, 0.70, 0.22, 900.0, 0.85
    p = area * cover * eff * sun * sys_eff
    need = 72.7
    print(f"\n2. RD-3 under the noon sun: {area} m^2 x {cover:.0%} x {eff:.0%} x {sun:.0f} W/m^2 x "
          f"{sys_eff:.0%} = {p:.1f} W against {need} W in cruise ({p / need:.0%})")
    for h, s in ((9, 0.45), (12, 1.0), (15, 0.7), (17, 0.25)):
        print(f"   {h:2d}:00, about {s:.0%} of noon sun: {p * s:5.1f} W ({p * s / need:.0%} of cruise)")


def specific_energy():
    rows = [
        ("RD-2's LiPo pack (4S 5 Ah)", 74.0 / 0.520, "pack"),
        ("RD-2's Li-ion pair (2 x 4S1P P45B)", S.PACKS["liion2"].wh / S.PACKS["liion2"].mass, "pack"),
        ("Molicel P45B cell (datasheet)", 16.2 / 0.070, "cell"),
        ("DJI Mavic 3 battery (77 Wh, 335.5 g)", 77 / 0.3355, "pack"),
        ("DJI Agras T50 battery (1,567 Wh, 12.1 kg)", 1567 / 12.1, "pack"),
        ("Ingenuity's six 18650 cells (44.4 Wh, 273 g)", 44.4 / 0.273, "pack"),
        ("Hydrogen fuel-cell system (maker's claim)", 700.0, "claim"),
        ("Petrol, after engine and generator (fuel only)", 1800.0, "fuel only"),
    ]
    print("\n3. Energy per kilogram")
    for name, e, kind in rows:
        print(f"   {name:48s} {e:6.0f} Wh/kg  ({kind})")
    S.write_csv("specific_energy.csv", ["name", "wh_per_kg", "kind"], rows)


def main():
    tether()
    solar_rd3()
    specific_energy()


if __name__ == "__main__":
    main()

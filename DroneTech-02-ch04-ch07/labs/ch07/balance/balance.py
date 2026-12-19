"""Propeller imbalance: the rotating force from a small extra mass, its
frequency, and the ISO 1940 balance quality idea.

Worked example 7.13.  Run:  python3 balance/balance.py   (from labs/ch07)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402


def imbalance_force(mass_kg, radius_m, rpm):
    """Rotating force F = m r omega^2 (N)."""
    om = rpm * 2 * math.pi / 60
    return mass_kg * radius_m * om ** 2


def main():
    rpm = rotor.rpm_for_thrust(rotor.PROP, rotor.RD2_T_HOVER)
    om = rpm * 2 * math.pi / 60
    print(f"RD-2 hover: {rpm:.0f} rpm = {om:.1f} rad/s = {rpm / 60:.1f} Hz (1 x rotation)")
    for m_g, r_mm, what in ((0.05, 100, "a scrap of tape near the tip"),
                            (0.02, 60, "a drop of paint mid-blade"),
                            (0.20, 120, "a chipped tip (0.2 g missing)")):
        f = imbalance_force(m_g / 1000, r_mm / 1000, rpm)
        print(f"  {what:32s}: {m_g:.2f} g at {r_mm} mm -> {f:.2f} N rotating at {rpm / 60:.0f} Hz"
              f" ({f / rotor.RD2_T_HOVER * 100:.0f} % of the rotor's thrust)")
    for r in (3000, 5000, 7000):
        print(f"  0.05 g at 100 mm at {r} rpm: {imbalance_force(5e-5, 0.1, r):.2f} N"
              " (grows with rpm squared)")

    print("\nISO 1940 balance quality grade G (mm/s) = e x omega, e = permitted offset of the CG")
    m = rotor.RD2_PROP_MASS
    for g in (6.3, 2.5):
        e = g / om                                 # mm
        u = m * 1000 * e                           # g mm
        print(f"  G{g}: e = {e * 1000:.1f} um at {rpm:.0f} rpm -> residual imbalance {u:.3f} g mm"
              f" = {u / 100:.4f} g at 100 mm")


if __name__ == "__main__":
    main()

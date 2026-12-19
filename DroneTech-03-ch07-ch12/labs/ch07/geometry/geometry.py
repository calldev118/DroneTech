"""Propeller geometry: reading a propeller's name, pitch, twist, chord and
solidity, from the measured shape of RD-2's 10 x 4.7 propeller (UIUC data).

Worked example 7.1.  Run:  python3 geometry/geometry.py   (from labs/ch07)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

INCH = 0.0254


def pitch_from_beta(x, beta_deg, radius):
    """Geometric pitch (m) of a blade section: the distance a screw with that
    blade angle would advance in one turn, p = 2 pi r tan(beta)."""
    return 2 * math.pi * x * radius * np.tan(np.radians(beta_deg))


def helix_beta(x, pitch, radius):
    """Blade angle (deg) that gives a constant pitch at every radius."""
    return np.degrees(np.arctan(pitch / (2 * math.pi * x * radius)))


def solidity(x, c_over_r, blades):
    """Thrust-weighted solidity: blade area over disk area, weighted by r^2
    (the outer blade matters most). sigma = 3 B int(c/R x^2 dx) / pi."""
    return 3 * blades * np.trapezoid(c_over_r * x ** 2, x) / math.pi


def main():
    R, D = rotor.RD2_R, rotor.RD2_D
    x, cR, beta = rotor.geometry()
    print("RD-2's propeller: APC Slow Flyer 10 x 4.7 (UIUC measurements)")
    print("  name: diameter 10 in = %.3f m, nominal pitch 4.7 in = %.4f m" % (D, 4.7 * INCH))

    p = pitch_from_beta(x, beta, R)
    i75 = int(np.argmin(abs(x - 0.75)))
    print("\n  r/R   chord mm  beta deg   pitch in   (constant-pitch 4.7 in helix: beta)")
    for i in range(0, len(x), 2):
        print(f"  {x[i]:.2f}   {cR[i] * R * 1000:6.1f}    {beta[i]:6.2f}    {p[i] / INCH:6.2f}"
              f"      {helix_beta(x[i], 4.7 * INCH, R):6.2f}")
    print(f"\n  At 75 % radius: chord {cR[i75] * R * 1000:.1f} mm, beta {beta[i75]:.2f} deg,"
          f" pitch {p[i75] / INCH:.2f} in (nominal 4.7)")
    b47 = helix_beta(0.75, 4.7 * INCH, R)
    print(f"  A true 4.7-inch helix needs {b47:.2f} deg there; tan(beta) = "
          f"{4.7 * INCH:.4f} / (2 pi x {0.75 * R:.4f}) = {math.tan(math.radians(b47)):.4f}")
    print(f"  Twist from root (r/R {x[0]:.2f}) to tip: {beta[0]:.1f} -> {beta[-1]:.1f} deg;"
          f" widest blade {cR.max() * R * 1000:.1f} mm at r/R {x[np.argmax(cR)]:.2f}")

    sig = solidity(x, cR, rotor.RD2_BLADES)
    area = rotor.RD2_BLADES * np.trapezoid(cR * R, x * R)
    print(f"  Blade area (two blades, r/R {x[0]:.2f}-1) {area * 1e4:.1f} cm^2 of a "
          f"{rotor.RD2_A * 1e4:.0f} cm^2 disk: plain solidity {area / rotor.RD2_A:.3f},"
          f" thrust-weighted {sig:.3f}")

    rpm = rotor.rpm_for_thrust(rotor.PROP, rotor.RD2_T_HOVER)
    om = rpm * 2 * math.pi / 60
    v75 = om * 0.75 * R
    re75 = v75 * cR[i75] * R / rotor.NU0
    print(f"\n  Hover {rpm:.0f} rpm = {om:.1f} rad/s: tip speed {om * R:.1f} m/s "
          f"(Mach {om * R / rotor.A_SOUND:.3f}); 75 % radius {v75:.1f} m/s, Re {re75:,.0f}")
    adv = 4.7 * INCH * rpm / 60
    print(f"  'Pitch speed' p x n = {4.7 * INCH:.4f} x {rpm / 60:.1f} = {adv:.1f} m/s: how fast"
          f" a screw would move; the air does not (Section 7.4)")

    x7, c7, b7 = rotor.geometry("apcsf_10x7")
    p7 = pitch_from_beta(x7, b7, R)
    j = int(np.argmin(abs(x7 - 0.75)))
    print(f"\n  APC SF 10 x 7 for comparison: beta {b7[j]:.2f} deg at 75 %, pitch "
          f"{p7[j] / INCH:.2f} in, chord {c7[j] * R * 1000:.1f} mm")


if __name__ == "__main__":
    main()

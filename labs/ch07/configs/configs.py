"""Coaxial rotors, octocopters (flat and X8) and ducted rotors by momentum theory.

Worked example 7.12.  Run:  python3 configs/configs.py   (from labs/ch07)

Coaxial interference factor kappa_int: induced power of a coaxial pair divided by
the induced power of the same two rotors working in isolation. sqrt(2) = 1.414
if the pair acts as one disk; about 1.28 when the lower rotor sits in the fully
contracted wake of the upper one and both carry equal thrust (J. G. Leishman,
Principles of Helicopter Aerodynamics, Ch 3).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

RHO = rotor.RHO0
A10 = rotor.RD2_A
K_ONE_DISK = math.sqrt(2)
K_COAX = 1.28


def p_ideal(t, a=A10):
    return rotor.ideal_power(t, a, RHO)


def main():
    W = rotor.RD2_MASS * rotor.G
    print(f"RD-2 weight {W:.2f} N, 10-inch rotors (A = {A10:.4f} m^2 each), ideal induced power:")
    quad = 4 * p_ideal(W / 4)
    octo = 8 * p_ideal(W / 8)
    x8_disk = 4 * K_ONE_DISK * 2 * p_ideal(W / 8)
    x8 = 4 * K_COAX * 2 * p_ideal(W / 8)
    print(f"  quad, 4 rotors:                        {quad:6.1f} W")
    print(f"  flat octocopter, 8 rotors in clean air: {octo:6.1f} W ({(octo / quad - 1) * 100:+.0f} %"
          " vs quad; needs a frame about 1.4 x larger)")
    print(f"  X8 (4 coaxial pairs on the quad frame):  {x8:6.1f} W with kappa 1.28 "
          f"({(x8 / quad - 1) * 100:+.0f} % vs quad, {(x8 / octo - 1) * 100:+.0f} % vs flat octo)")
    print(f"  X8 if each pair acted as one disk:       {x8_disk:6.1f} W (= quad, kappa sqrt 2)")

    print("\nDucted rotor, wake expansion ratio sigma_d = A_exit / A_rotor:")
    for sd in (0.5, 0.8, 1.0, 1.2):
        ratio = 1 / math.sqrt(4 * sd) * math.sqrt(2)     # P_duct / P_open = 1 / sqrt(2 sigma_d)
        rotor_share = 1 / (2 * sd)
        label = " (open rotor's wake)" if sd == 0.5 else ""
        print(f"  sigma_d {sd:.1f}{label}: power x{ratio:.3f} of the open rotor; "
              f"rotor carries {rotor_share * 100:.0f} % of the thrust, the duct lip the rest")
    print(f"  RD-2 hover with ideal ducts (sigma_d 1): {quad / math.sqrt(2):.1f} W instead of "
          f"{quad:.1f} W, before the duct's own mass and drag")


if __name__ == "__main__":
    main()

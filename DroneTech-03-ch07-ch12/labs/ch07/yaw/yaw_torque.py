"""Torque reaction and yaw: RD-2's moment ratio c = Q / T from the measured
propeller data, the mixer's yaw column, and yaw against roll authority.

Worked example 7.9 (Section 7.6).  Run:  python3 yaw/yaw_torque.py   (from labs/ch07)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402


def moment_ratio(prop=rotor.PROP, rpm=None):
    """c = Q / T = (CP / CT) D / (2 pi) at one rpm (static data)."""
    r, ct, cp = rotor.static(prop)
    if rpm is None:
        rpm = rotor.rpm_for_thrust(prop, rotor.RD2_T_HOVER)
    CT, CP = np.interp(rpm, r, ct), np.interp(rpm, r, cp)
    return CP / CT * rotor.diameter(prop) / (2 * math.pi), rpm


def main():
    T = rotor.RD2_T_HOVER
    c, rpm = moment_ratio()
    q = c * T
    print(f"RD-2 hover, measured data: {rpm:.0f} rpm, Q = {q:.4f} N m per motor, c = Q/T = {c:.4f} m")
    vi = math.sqrt(T / (2 * rotor.RHO0 * rotor.RD2_A))
    om = rpm * 2 * math.pi / 60
    fm = rotor.figure_of_merit(*[np.interp(rpm, a, b) for a, b in
                                 ((rotor.static()[0], rotor.static()[1]),
                                  (rotor.static()[0], rotor.static()[2]))])
    print(f"  momentum check: c = v_i / (FM omega) = {vi:.3f} / ({fm:.3f} x {om:.1f}) = "
          f"{vi / (fm * om):.4f} m")
    print("  Chapter 5 estimate (FM 0.65 at 6,017 rpm): c = 0.0144 m; PX4 default 0.05 m")
    for rr in (3000, 5000, 6500):
        print(f"  c at {rr} rpm: {moment_ratio(rpm=rr)[0]:.4f} m")

    s = rotor.RD2_ARM_S
    print(f"\nMixer columns (per unit torque, thrust shared by four motors): roll/pitch +-1/(4 s) ="
          f" +-{1 / (4 * s):.2f}, yaw +-1/(4 c) = +-{1 / (4 * c):.1f}")
    dT = T                                       # every motor changed by up to one hover thrust
    roll, yaw = 4 * dT * s, 4 * dT * c
    print(f"Authority with +-{dT:.2f} N per motor: roll {roll:.2f} N m, yaw {yaw:.3f} N m"
          f" ({roll / yaw:.1f} times weaker)")
    izz = 0.02312
    print(f"Yaw acceleration {yaw / izz:.1f} rad/s^2 = {math.degrees(yaw / izz):.0f} deg/s^2 "
          f"(Izz {izz} kg m^2 from Ch 5)")
    one = q
    print(f"\nOne motor stops (others unchanged): unbalanced yaw torque {one:.4f} N m ->"
          f" {math.degrees(one / izz):.0f} deg/s^2 spin-up: why a quad cannot fly on three motors"
          " without spinning")


if __name__ == "__main__":
    main()

"""Rotor flow effects for RD-2: ground effect, translational lift, vortex ring
state limits and the downwash on the arms.

Worked examples 7.10 and 7.11.  Run:  python3 effects/effects.py  (from labs/ch07)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

T = rotor.RD2_T_HOVER
R = rotor.RD2_R
VH = math.sqrt(T / (2 * rotor.RHO0 * rotor.RD2_A))      # 5.90 m/s


def ground_effect(z_over_r):
    """Cheeseman and Bennett (1955), single rotor, image-source model:
    thrust ratio at the same power T_IGE/T_OGE = 1 / (1 - (R/4z)^2)."""
    k = (1 / (4 * z_over_r)) ** 2
    return 1 / (1 - k)


def forward_inflow(v, vh=VH):
    """Glauert's induced velocity for a lightly tilted rotor in level flight at
    speed v: v_i^4 + v^2 v_i^2 = vh^4."""
    x = (-v * v + math.sqrt(v ** 4 + 4 * vh ** 4)) / 2
    return math.sqrt(x)


# Vortex ring state limits in vertical descent, as multiples of v_h
# (W. Johnson, NASA TP-2005-213477): roughness observed from 0.23 to 1.25 v_h
# (Washizu et al.); the motion is unstable roughly from 0.5 to 1.5 v_h; VRS
# effects disappear above a forward speed of about 1 v_h (Taghizad et al.).
VRS_ROUGH = (0.23, 1.25)
VRS_UNSTABLE = (0.5, 1.5)
VRS_ESCAPE_VX = 1.0


def main():
    print(f"RD-2: hover induced velocity v_h = {VH:.2f} m/s, R = {R * 1000:.0f} mm")

    print("\n1. Ground effect (Cheeseman-Bennett, single rotor)")
    for zr in (0.5, 0.75, 1.0, 1.5, 2.0, 3.0):
        g = ground_effect(zr)
        print(f"   z/R {zr:4.2f} (z = {zr * R * 1000:3.0f} mm): thrust x{g:.3f} at the same power;"
              f" same thrust with {(1 - 1 / g) * 100:4.1f} % less induced velocity and power")
    z_land = 0.15
    print(f"   RD-2 on its legs, rotors {z_land * 1000:.0f} mm up: z/R {z_land / R:.2f} -> "
          f"x{ground_effect(z_land / R):.3f}")

    print("\n2. Forward flight: induced velocity falls as the rotor meets fresh air (Glauert)")
    for v in (0, 2, 4, 5.9, 8, 10, 15):
        vi = forward_inflow(v)
        print(f"   {v:4.1f} m/s: v_i {vi:.2f} m/s ({vi / VH * 100:5.1f} % of hover), induced power"
              f" {T * vi:5.2f} W per rotor")

    print("\n3. Vortex ring state for RD-2 (vertical descent)")
    print(f"   momentum theory has no valid solution for descent between 0 and 2 v_h = 0 to "
          f"{2 * VH:.1f} m/s")
    print(f"   roughness observed {VRS_ROUGH[0]} to {VRS_ROUGH[1]} v_h = {VRS_ROUGH[0] * VH:.1f} to "
          f"{VRS_ROUGH[1] * VH:.1f} m/s")
    print(f"   unstable {VRS_UNSTABLE[0]} to {VRS_UNSTABLE[1]} v_h = {VRS_UNSTABLE[0] * VH:.1f} to "
          f"{VRS_UNSTABLE[1] * VH:.1f} m/s")
    print(f"   escape: forward speed above about {VRS_ESCAPE_VX} v_h = {VRS_ESCAPE_VX * VH:.1f} m/s")
    for name, v in (("ArduPilot WP_SPD_DN / PX4 MPC_Z_V_AUTO_DN", 1.5),
                    ("PX4 MPC_LAND_SPEED", 0.7), ("ArduPilot LAND_SPD_MS", 0.5)):
        print(f"   {name:42s} {v:.1f} m/s = {v / VH:.2f} v_h")
    for m, sig in ((2.0, 1.0), (1.762, 0.625)):
        vh = math.sqrt(m * rotor.G / 4 / (2 * rotor.RHO0 * sig * rotor.RD2_A))
        print(f"   mass {m} kg, sigma {sig}: v_h {vh:.2f} m/s, roughness from {0.23 * vh:.1f} m/s")

    print("\n4. Downwash on the arms (blockage)")
    w_arm, l_arm, cd = 0.022, 0.100, 1.2       # 22 mm wide arm under 100 mm of the disk; flat
    for name, v in (("at the disk speed v_h", VH), ("at 1.5 v_h (slipstream speeding up)", 1.5 * VH)):
        d = 0.5 * rotor.RHO0 * v ** 2 * cd * w_arm * l_arm
        print(f"   arm drag {name:34s}: {d:.3f} N = {d / T * 100:.1f} % of {T:.2f} N")


if __name__ == "__main__":
    main()

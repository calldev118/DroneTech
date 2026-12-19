"""Momentum (actuator-disk) theory for RD-2's rotors: hover, climb, descent,
disk loading and power loading, and the effect of propeller size.

Worked examples 7.2 and 7.3.  Run:  python3 momentum/momentum.py   (from labs/ch07)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

RHO = rotor.RHO0


def hover(thrust, area, rho=RHO):
    """Everything momentum theory says about a hovering rotor."""
    vi = math.sqrt(thrust / (2 * rho * area))
    return dict(vi=vi, w=2 * vi, dp=thrust / area, mdot=rho * area * vi,
                p_ideal=thrust * vi, r_wake=math.sqrt(area / 2 / math.pi),
                p_above=-0.5 * rho * vi ** 2, p_below=0.5 * rho * vi ** 2 + 0 * vi)


def climb_inflow(vc, vh):
    """Induced velocity in a steady vertical climb at vc (m/s, >= 0)."""
    return -vc / 2 + math.sqrt((vc / 2) ** 2 + vh ** 2)


def descent_inflow(vd, vh):
    """Induced velocity in a fast descent (windmill-brake state), valid for vd >= 2 vh."""
    if vd < 2 * vh:
        return None                       # momentum theory has no valid answer here
    return vd / 2 - math.sqrt((vd / 2) ** 2 - vh ** 2)


def power_loading_ideal(disk_loading, rho=RHO):
    """T / P_ideal in N/W: sqrt(2 rho / DL)."""
    return math.sqrt(2 * rho / disk_loading)


# Real machines (published masses and rotor diameters); hover at maximum mass
MACHINES = [
    # name, mass kg, g, rho, number of rotor disks, diameter m
    ("Ingenuity on Mars", 1.8, 3.71, 0.017, 1, 1.21),
    ("RD-2 (Ch 1 budget)", 1.762, 9.807, 1.225, 4, 0.254),
    ("Robinson R22 helicopter", 621, 9.807, 1.225, 1, 7.67),
    ("CH-47 Chinook", 22680, 9.807, 1.225, 2, 18.29),
    ("V-22 Osprey (VTOL)", 23859, 9.807, 1.225, 2, 11.58),
]


def machines():
    out = []
    for name, m, g, rho, n, d in MACHINES:
        a = n * math.pi * d ** 2 / 4
        dl = m * g / a
        out.append((name, dl, power_loading_ideal(dl, rho), rho))
    return out


def main():
    T, A = rotor.RD2_T_HOVER, rotor.RD2_A
    h = hover(T, A)
    print(f"RD-2, one rotor: T = {T:.3f} N, A = {A:.4f} m^2, rho = {RHO}")
    print(f"  pressure jump dp = T/A = {h['dp']:.1f} Pa (disk loading)")
    print(f"  just above the disk p - p0 = -1/2 rho v^2 = {h['p_above']:.1f} Pa; just below"
          f" {h['p_above'] + h['dp']:.1f} Pa")
    print(f"  induced velocity v_i = {h['vi']:.3f} m/s; far wake w = {h['w']:.2f} m/s")
    print(f"  far-wake radius R/sqrt(2) = {h['r_wake'] * 1000:.1f} mm (rotor {rotor.RD2_R * 1000:.0f} mm)")
    print(f"  mass flow {h['mdot']:.3f} kg/s; check thrust mdot*w = {h['mdot'] * h['w']:.3f} N")
    print(f"  ideal power T v_i = {h['p_ideal']:.2f} W; kinetic energy flux 1/2 mdot w^2 = "
          f"{0.5 * h['mdot'] * h['w'] ** 2:.2f} W")
    pl = T / h["p_ideal"]
    print(f"  ideal power loading {pl:.4f} N/W = {pl / 9.807 * 1000:.1f} g/W")

    vh = h["vi"]
    print("\nClimb and descent (ideal power, one rotor):")
    for vc in (0, 1.0, 2.5, 5.0):
        v = climb_inflow(vc, vh)
        print(f"  climb {vc:3.1f} m/s: v_i {v:.2f} m/s, power T(Vc+v) = {T * (vc + v):.2f} W"
              f" ({T * (vc + v) / h['p_ideal']:.2f} x hover)")
    for vd in (6, 12, 15):
        v = descent_inflow(vd, vh)
        txt = "no valid momentum solution (0 to 2 v_h)" if v is None else \
            f"v_i {v:.2f} m/s, power T(v - Vd) = {T * (v - vd):.1f} W (rotor extracts power)"
        print(f"  descent {vd:3d} m/s: {txt}")

    print("\nThe same 4.32 N from different propeller sizes (ideal power):")
    for d_in in (8, 9, 10, 12, 13, 15):
        a = math.pi * (d_in * 0.0254 / 2) ** 2
        p = rotor.ideal_power(T, a)
        print(f"  {d_in:2d}-inch: disk {a * 1e4:6.1f} cm^2, DL {T / a:6.1f} N/m^2, v_i "
              f"{math.sqrt(T / (2 * RHO * a)):.2f} m/s, P_ideal {p:5.2f} W")

    print("\nDisk loading and ideal power loading of real machines:")
    for name, dl, pl, rho in machines():
        print(f"  {name:26s} DL {dl:7.1f} N/m^2  ideal T/P {pl:6.3f} N/W ({pl / 9.807 * 1000:5.1f} g/W)"
              f"  rho {rho}")


if __name__ == "__main__":
    main()

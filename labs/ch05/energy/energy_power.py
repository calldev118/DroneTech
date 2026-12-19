"""Work, energy and power for RD-2 (book Chapter 5, section 5.2).

  python3 energy_power.py

Where the battery's energy goes in hover, what a climb costs, and power = torque x speed.
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import rd2  # noqa: E402

M, G = rd2.MASS, rd2.G

if __name__ == "__main__":
    E_batt = rd2.E_BATT_WH * 3600
    print(f"Battery: {rd2.E_BATT_WH} Wh = {E_batt / 1e6:.3f} MJ; usable {rd2.USABLE:.0%} = "
          f"{rd2.E_BATT_WH * rd2.USABLE:.1f} Wh")

    T = rd2.hover_thrust_per_motor()
    p_ind = 4 * rd2.ideal_power(T)
    p_shaft = p_ind / rd2.FM
    p_elec = p_shaft / rd2.ETA_ME
    print("\nHover power chain (four rotors):")
    print(f"  ideal (momentum theory)      {p_ind:6.1f} W  -> kinetic energy of the downwash")
    print(f"  shaft (FM {rd2.FM})              {p_shaft:6.1f} W  (blade drag, tip losses, swirl "
          f"{p_shaft - p_ind:.1f} W)")
    print(f"  electrical (motor+ESC {rd2.ETA_ME:.0%})  {p_elec:6.1f} W  (heat in copper, iron, "
          f"MOSFETs {p_elec - p_shaft:.1f} W)")
    print(f"  battery current {p_elec / rd2.V_BATT:.1f} A at {rd2.V_BATT} V; endurance "
          f"{rd2.E_BATT_WH * rd2.USABLE / p_elec * 60:.1f} min")

    w = rd2.hover_rpm() * 2 * math.pi / 60
    q = p_shaft / 4 / w
    print(f"\nPower = torque x angular speed: {q:.4f} N m x {w:.1f} rad/s = {q * w:.1f} W per motor")

    h = 120
    pe = M * G * h
    print(f"\nWork against gravity to reach {h} m: m g h = {pe:.0f} J = {pe / 3600:.3f} Wh "
          f"({pe / E_batt * 100:.2f} % of the pack, but only {pe / p_elec:.1f} s of hovering)")
    for vc in (1, 2, 3, 5):
        print(f"  climbing at {vc} m/s adds about m g v = {M * G * vc:5.1f} W of useful power "
              f"(+{M * G * vc / p_ind * 100:3.0f} % of ideal hover power)")
    for v in (5, 10, 15, 20, 24):
        print(f"  kinetic energy at {v:2d} m/s: {0.5 * M * v * v:6.1f} J")

    print("\nFor scale: a ceiling fan uses about 75 W; RD-2 hovering uses "
          f"{p_elec / 75:.1f} fans' worth")

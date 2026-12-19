"""Centre of gravity of RD-2 and what an off-centre CG costs (book Chapter 5, section 5.5).

  python3 cg.py

Uses the parts list of ../inertia/rd2_parts.py.
"""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "inertia"))
from rd2_parts import parts, mass_and_cg  # noqa: E402

G = 9.80665
S = 0.159                  # motor offset along x and y, m
T_MAX = 9.45               # assumed full-throttle thrust per motor, N (RPM_MAX 8900)


def split(mass, x_cg):
    """Hover thrust of each front and each rear motor for a CG x_cg ahead of the centre."""
    w = mass * G
    return w * (S + x_cg) / (4 * S), w * (S - x_cg) / (4 * S)


def power_ratio(tf, tr, t0):
    """Hover power relative to a centred CG (ideal power grows as thrust^1.5)."""
    return (2 * tf ** 1.5 + 2 * tr ** 1.5) / (4 * t0 ** 1.5)


if __name__ == "__main__":
    P = parts()
    m, cg = mass_and_cg(P)
    print(f"Battery at the centre: CG x {cg[0] * 1000:+.1f} mm, z {cg[2] * 1000:+.1f} mm "
          "(x forward, z down)")
    print("  moments about the centre (m * x), g m:")
    for name, mp, c, _ in P:
        if abs(c[0]) > 1e-9 and name.split(" ")[-1] not in "1234":
            print(f"    {name:26s} {mp * 1000:5.0f} g at x {c[0] * 1000:+5.0f} mm -> "
                  f"{mp * c[0] * 1000:+6.1f} g m")
    batt = [p for p in P if p[0] == "battery"][0]
    x_b = -(cg[0] * m) / batt[1]
    _, cg2 = mass_and_cg(parts(battery_x=x_b))
    print(f"Move the battery to x = {x_b * 1000:+.1f} mm: CG x {cg2[0] * 1000:+.2f} mm")

    no_cam = [p for p in parts(battery_x=x_b) if p[0] != "camera + gimbal"]
    m3, cg3 = mass_and_cg(no_cam)
    print(f"Fly without the camera and gimbal ({m3 * 1000:.0f} g): CG x {cg3[0] * 1000:+.1f} mm, "
          f"z {cg3[2] * 1000:+.1f} mm")

    t0 = m * G / 4
    print(f"\nCG ahead of centre -> hover thrust per motor (T_max {T_MAX} N), "
          "nose-up and nose-down headroom")
    for x in (0.0, 0.010, 0.020, 0.040, 0.060):
        tf, tr = split(m, x)
        print(f"  {x * 1000:3.0f} mm: front {tf:.2f} N ({tf / T_MAX * 100:3.0f} %), "
              f"rear {tr:.2f} N ({tr / T_MAX * 100:3.0f} %); headroom front {T_MAX - tf:.2f} N, "
              f"rear {T_MAX - tr:.2f} N; hover power {(power_ratio(tf, tr, t0) - 1) * 100:+.1f} %")

    # The pendulum myth: a low CG gives no restoring torque in hover
    print("\nPendulum myth: thrust is fixed to the body, so its line of action tilts with it.")
    th = np.radians(10)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])   # (x, z) plane
    w = m * G
    for zc in (-0.05, 0.0, 0.05, 0.10):
        r_body = np.array([0.0, -0.045 - zc])          # rotor plane relative to the CG
        f_body = np.array([0.0, -w])                    # total thrust along body -z
        r, f = R @ r_body, R @ f_body
        thrust_torque = r[0] * f[1] - r[1] * f[0]
        hanging = w * abs(r_body[1]) * np.sin(th)       # if the same force were a vertical string
        print(f"  rotors {abs(r_body[1]) * 100:4.1f} cm above the CG, tilted 10 deg: thrust torque "
              f"{abs(thrust_torque):.4f} N m (a string pulling straight up would give {hanging:.3f} N m)")

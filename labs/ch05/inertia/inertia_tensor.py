"""RD-2's centre of gravity and inertia tensor from its parts (book Chapter 5, section 5.3).

  python3 inertia_tensor.py

Builds the 3x3 tensor with the parallel-axis theorem, finds the principal axes, and compares
with the guesses that the two simulators make when you give them no inertia at all.
"""
import numpy as np

from rd2_parts import parts, mass_and_cg, inertia_about

np.set_printoptions(precision=5, suppress=True)


def principal(I):
    w, V = np.linalg.eigh(I)
    return w, V


def angular_accel(I, torque):
    """Euler's equation at zero rate: I * alpha = torque."""
    return np.linalg.solve(I, torque)


if __name__ == "__main__":
    P = parts()
    m, cg = mass_and_cg(P)
    I = inertia_about(P, cg)
    print(f"mass {m * 1000:.0f} g, CG at x {cg[0] * 1000:+.1f}, y {cg[1] * 1000:+.1f}, "
          f"z {cg[2] * 1000:+.1f} mm (FRD, from the plate centre)")
    print("inertia tensor about the CG, kg m^2:\n", I)
    w, V = principal(I)
    tilt = np.degrees(np.arctan2(V[0, np.argmax(np.abs(V[2]))], V[2, np.argmax(np.abs(V[2]))]))
    print("principal moments:", w, f"; the principal 'z' axis is tilted {abs(tilt):.1f} deg "
          "from body z (because of Ixz)")

    print("\nWho contributes most to Ixx (roll), kg m^2:")
    rows = []
    for name, mp, c, Ic in P:
        Ii = inertia_about([(name, mp, c, Ic)], cg)
        rows.append((Ii[0, 0], Ii[2, 2], name))
    groups = {}
    for ixx, izz, name in rows:
        key = name.split(" ")[0] if name.split(" ")[-1].isdigit() else name
        groups.setdefault(key, [0, 0])
        groups[key][0] += ixx
        groups[key][1] += izz
    for k, (ixx, izz) in sorted(groups.items(), key=lambda kv: -kv[1][0]):
        print(f"  {k:28s} Ixx {ixx:.5f} ({ixx / I[0, 0] * 100:4.1f} %)   Izz {izz:.5f} "
              f"({izz / I[2, 2] * 100:4.1f} %)")

    print("\nSimulator defaults for comparison:")
    d = 0.45
    ix, iz = m * 0.25 * (d / 2) ** 2, m * 0.5 * (d / 2) ** 2
    print(f"  ArduPilot SITL (no inertia given, '50% of mass on ring'): Ixx = Iyy = {ix:.4f}, "
          f"Izz = {iz:.4f}")
    print("  PX4 SIH defaults (for a 1 kg quad):                   Ixx = Iyy = 0.0250, Izz = 0.0300")

    s = 0.159
    roll_torque = 2 * 4.32 * s * 2             # two motors to full (+4.32 N), two to zero
    yaw_torque = 4 * 0.0144 * 4.32             # moment ratio c = 0.0144 m (section 5.4)
    alpha = angular_accel(I, np.array([roll_torque, 0, 0]))
    print(f"\nFull roll torque {roll_torque:.2f} N m -> roll acceleration {alpha[0]:.0f} rad/s^2 "
          f"({np.degrees(alpha[0]):.0f} deg/s^2)")
    alpha = angular_accel(I, np.array([0, 0, yaw_torque]))
    print(f"Full yaw torque  {yaw_torque:.3f} N m -> yaw acceleration {alpha[2]:.1f} rad/s^2 "
          f"({np.degrees(alpha[2]):.0f} deg/s^2)")

    # The figure skater: the same yaw spin with the motor arms folded in to 0.15 m
    Pf = []
    for name, mp, c, Ic in P:
        c = np.array(c, float)
        if name.split(" ")[0] in ("motor", "prop"):
            c = c * np.array([0.15 / 0.225, 0.15 / 0.225, 1])
        Pf.append((name, mp, c, Ic))
    _, cgf = mass_and_cg(Pf)
    If = inertia_about(Pf, cgf)
    w0 = 90.0
    print(f"\nFigure skater: Izz {I[2, 2]:.4f} -> {If[2, 2]:.4f} kg m^2 when the motors move in to "
          f"0.15 m; a {w0:.0f} deg/s spin becomes {w0 * I[2, 2] / If[2, 2]:.0f} deg/s "
          "(angular momentum is conserved)")

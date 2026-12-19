"""Landing legs: hard-landing load and Euler buckling (Section 9.2, Worked example 9.5).

A hard landing: RD-2 touches down at v and stops over a distance s (tyre-like give of the
feet, the legs and the ground). Average deceleration a = v^2 / (2 s); peak about twice that
for a spring-like stop. The load shares between the legs that touch first.

Each leg is a column fixed at the top (in the frame) and free to swing at the foot: effective
length K L with K = 2. Euler: P_cr = pi^2 E I / (K L)^2. A thin tube can also crimp locally
(shell buckling), which is checked against sigma_cr ~ 0.6 E t / r x 0.3 (knock-down for
real, imperfect tubes).

Run:  python labs/ch09/structures/buckling.py
"""
import math
import sys
import pathlib

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import materials as M  # noqa: E402

LEG_L = 0.18         # m (Ch 5 parts list)
K = 2.0              # fixed-free column


def landing_load(v, s, legs=2, mass=M.RD2_MASS):
    a = v * v / (2 * s)
    peak = 2 * mass * a + mass * M.G      # spring-like stop: peak = 2 x average deceleration force
    return a, peak / legs


def euler(E, I, L=LEG_L, k=K):
    return math.pi ** 2 * E * I / (k * L) ** 2


def legs():
    out = []
    d, di = 0.010, 0.008
    I = math.pi / 64 * (d ** 4 - di ** 4)
    out.append(("CF tube 10 x 8 mm", 100e9, I, math.pi / 4 * (d * d - di * di), 1550, (d, (d - di) / 2)))
    d = 0.008
    out.append(("PLA rod 8 mm (printed)", 3.0e9, math.pi * d ** 4 / 64, math.pi / 4 * d * d, 1240, None))
    d = 0.012
    out.append(("PETG rod 12 mm (printed)", 2.0e9, math.pi * d ** 4 / 64, math.pi / 4 * d * d, 1270, None))
    d, di = 0.010, 0.009
    I = math.pi / 64 * (d ** 4 - di ** 4)
    out.append(("Al 6061 tube 10 x 0.5 mm", 68.9e9, I, math.pi / 4 * (d * d - di * di), 2700, (d, 0.0005)))
    return out


def main():
    print("Hard landings (load on each of the 2 legs that touch first):")
    cases = [(1.5, 0.02, "WP_SPD_DN 1.5 m/s, soft feet"), (3.0, 0.02, "3 m/s, soft feet"),
             (3.0, 0.005, "3 m/s, hard feet on concrete")]
    for v, s, what in cases:
        a, P = landing_load(v, s)
        print(f"  {what:32s} a = {a:6.0f} m/s^2 ({a / M.G:4.1f} g), peak per leg {P:6.0f} N")
    _, P_design = landing_load(3.0, 0.02)
    print(f"Design load per leg: {P_design:.0f} N (3 m/s, 20 mm stop, 2 legs)\n")

    print(f"{'leg':28s} {'EI N m2':>8s} {'P_cr N':>8s} {'margin':>7s} {'mass g':>7s} {'shell MPa':>9s}")
    for name, E, I, A, rho, tube in legs():
        Pcr = euler(E, I)
        shell = ""
        if tube:
            d, t = tube
            s_cr = 0.3 * 0.6 * E * t / (d / 2)
            s_axial = P_design / A
            shell = f"{s_cr / 1e6:5.0f}/{s_axial / 1e6:.0f}"
        print(f"{name:28s} {E * I:8.3f} {Pcr:8.0f} {Pcr / P_design:7.2f} {A * LEG_L * rho * 1000:7.1f} {shell:>9s}")
    print("(shell column: local-crimping stress / actual axial stress, MPa)")

    # what diameter of PLA rod would just carry the design load with margin 2
    E = 3.0e9
    d = (2 * P_design * (K * LEG_L) ** 2 * 64 / (math.pi ** 3 * E)) ** 0.25
    print(f"\nSolid PLA rod for margin 2: d = {d * 1000:.1f} mm, mass {math.pi / 4 * d * d * LEG_L * 1240 * 1000:.0f} g per leg")


if __name__ == "__main__":
    main()

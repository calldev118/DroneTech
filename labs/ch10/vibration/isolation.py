"""Soft-mounting the flight controller and the gimbal (Section 10.4).

A board of mass m on four rubber grommets is a mass on a spring with damping: base excitation
(the frame shaking) reaches the board multiplied by the transmissibility

    T(r) = sqrt(1 + (2 zeta r)^2) / sqrt((1 - r^2)^2 + (2 zeta r)^2),   r = f / fn

T > 1 below r = sqrt(2) (the mount makes things WORSE), T < 1 above it (isolation).
Rocking: the same grommets, d from the centre, give a rocking mode fn_rock = fn * d / rho,
rho = the board's radius of gyration.

Run:  python labs/ch10/vibration/isolation.py
"""
import math

F_1X, F_BP = 4983 / 60, 2 * 4983 / 60      # RD-2 hover: once per revolution 83 Hz, blade pass 166 Hz
F_1X_MAX = 6853 / 60                       # full thrust 114 Hz
POLES = 14                                 # 14-pole motor: 7 electrical cycles per turn
M_BOARD = 0.030                            # FC board + electronics on the grommets, kg (CAD)
BOARD = (0.036, 0.036, 0.010)              # FC board + IMU stack, m
D_GROMMET = 0.0305 / 2                     # 30.5 mm hole pattern: grommets 15.25 mm from the centre
ZETA = 0.10                                # silicone grommet, damping ratio (typical 0.05-0.15)


def transmissibility(f, fn, zeta=ZETA):
    r = f / fn
    return math.sqrt(1 + (2 * zeta * r) ** 2) / math.sqrt((1 - r * r) ** 2 + (2 * zeta * r) ** 2)


def db(x):
    return 20 * math.log10(x)


def board_mount(fn):
    k = M_BOARD * (2 * math.pi * fn) ** 2                       # all four grommets, N/m
    sag = M_BOARD * 9.81 / k
    rho = math.sqrt((BOARD[0] ** 2 + BOARD[2] ** 2) / 12)      # radius of gyration about x, m
    f_rock = fn * D_GROMMET / rho
    return k, sag, f_rock


def main():
    print(f"RD-2 hover excitation: 1x {F_1X:.0f} Hz, blade pass {F_BP:.0f} Hz,"
          f" motor electrical {POLES // 2 * F_1X:.0f} Hz; full thrust 1x {F_1X_MAX:.0f} Hz\n")
    print("Flight controller on four grommets (30 g board, zeta 0.1):")
    print(f"  {'fn':>5s} {'k each':>7s} {'sag 1g':>7s} {'rocking':>8s} {'T 1x':>12s} {'T blade':>12s}"
          f" {'T elec':>12s}")
    for fn in (15, 25, 40, 60, 120):
        k, sag, fr = board_mount(fn)
        t1, t2, t3 = (transmissibility(f, fn) for f in (F_1X, F_BP, POLES // 2 * F_1X))
        print(f"  {fn:4d}  {k / 4:6.0f}  {sag * 1000:5.2f} mm {fr:6.0f} Hz"
              f" {t1:5.2f} {db(t1):+5.0f}dB {t2:5.2f} {db(t2):+5.0f}dB {t3:5.3f} {db(t3):+5.0f}dB")
    fn = 25
    k, sag, fr = board_mount(fn)
    print(f"\n  choice fn = {fn} Hz: r = {F_1X / fn:.1f} at 1x -> T = {transmissibility(F_1X, fn):.2f}"
          f" ({db(transmissibility(F_1X, fn)):.0f} dB); grommets {k / 4:.0f} N/m each,"
          f" sag {sag * 1000:.2f} mm at 1 g, {4 * sag * 1000:.1f} mm in a 4 g turn")
    print(f"  but the board also rocks at {fr:.0f} Hz: inside the band the rate controller works in"
          " (Ch 23), so the gyro would see the board wobble; that is why most modern flight")
    print("  controllers are hard-mounted with good IMU filtering, or soft-mounted only stiffly")
    print(f"  ratio at which isolation starts: r = sqrt(2) -> f > {math.sqrt(2) * fn:.0f} Hz;"
          f" at resonance T = {transmissibility(fn, fn):.1f} (zeta {ZETA})")

    print("\nCamera gimbal on four rubber balls (300 g, zeta 0.08):")
    m_g = 0.300
    for fn in (8, 12, 20):
        k = m_g * (2 * math.pi * fn) ** 2
        t = transmissibility(F_1X, fn, 0.08)
        print(f"  fn {fn:2d} Hz: balls {k / 4:5.0f} N/m each, sag {m_g * 9.81 / k * 1000:4.1f} mm,"
              f" T at 1x {t:.3f} ({db(t):.0f} dB)")

    print("\nCar engine mount, for comparison: a 4-cylinder idling at 800 rpm shakes at 2 x 800/60 ="
          f" {2 * 800 / 60:.1f} Hz;\n  mounts near 9 Hz give r = {2 * 800 / 60 / 9:.1f},"
          f" T = {transmissibility(2 * 800 / 60, 9, 0.15):.2f}")


if __name__ == "__main__":
    main()

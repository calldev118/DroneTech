"""Fatigue of a drone arm shaken by propeller imbalance (Section 9.2, Worked example 9.6).

The 1x force from an imbalanced propeller is F = m_u * e * w^2 (Chapter 7). It shakes the arm,
and the arm answers with a dynamic amplification H(r) = 1 / sqrt((1 - r^2)^2 + (2 zeta r)^2),
r = f / f1. A hole or sharp corner at the root multiplies the stress by the fatigue notch
factor Kf. Damage adds up by Miner's rule: D = sum(n_i / N_i), failure expected at D = 1.

S-N curves (ESTIMATES, for teaching; real designs use tested data):
  aluminium 6061-T6: Basquin line through 0.9 Su at 1e3 cycles and 96.5 MPa at 5e8 cycles
                     (aluminium has no true endurance limit); mean stress by Goodman
  CF/epoxy tube:     line from Su at 1 cycle to 0.6 Su at 1e7 cycles (fibre-dominated)

Run:  python labs/ch09/structures/fatigue.py
"""
import math
import sys
import pathlib

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import materials as M  # noqa: E402
import arm  # noqa: E402

M_U, E_U = 0.05e-3, 0.100        # 0.05 g at 100 mm: the Ch 7 imbalance (Worked example 7.12)
ZETA = 0.02                      # damping ratio of a bolted metal or composite arm, typical
KF = 2.5                         # fatigue notch factor at a drilled hole near the root

# flight spectrum: fraction of flight time at each thrust (x hover), a survey-mission guess
SPECTRUM = [(0.8, 0.10), (1.0, 0.55), (1.15, 0.20), (1.35, 0.10), (1.6, 0.04), (2.0, 0.01)]


def sn_alu(sa, su=310e6, sf=96.5e6, nf=5e8):
    b = math.log10(sf / (0.9 * su)) / math.log10(nf / 1e3)
    return 1e3 * (sa / (0.9 * su)) ** (1 / b)


def sn_cf(sa, su=800e6):
    b = math.log10(0.6) / 7
    return (sa / su) ** (1 / b)


def amplification(f, f1, zeta=ZETA):
    r = f / f1
    return 1 / math.sqrt((1 - r * r) ** 2 + (2 * zeta * r) ** 2)


def damage_per_hour(opt, sn, su, kf=KF, mu=M_U):
    """Miner damage per flight hour for an arm option over the flight spectrum."""
    r = arm.analyse(*opt)
    sec = opt[2]
    D, rows = 0.0, []
    for thrust_x, frac in SPECTRUM:
        rpm = M.RD2_RPM_HOVER * math.sqrt(thrust_x)
        f = rpm / 60
        F = mu * E_U * (2 * math.pi * f) ** 2
        H = amplification(f, r["f1"])
        sa = kf * F * H * arm.L * sec["c"] / sec["I"]                  # stress amplitude
        sm = kf * thrust_x * M.RD2_T_HOVER * arm.L * sec["c"] / sec["I"]   # mean, from thrust
        sar = sa / (1 - sm / su)                                       # Goodman equivalent
        N = sn(sar) if sar > 0 else float("inf")
        n = f * 3600 * frac
        D += n / N
        rows.append((thrust_x, frac, f, F, H, sa / 1e6, sm / 1e6, N, n / N))
    return D, rows, r


def main():
    alu = next(o for o in arm.OPTIONS if o[0].startswith("Al"))
    cf = next(o for o in arm.OPTIONS if o[0].startswith("CF tube 20"))
    print(f"Imbalance {M_U * 1000:.2f} g at {E_U * 1000:.0f} mm; damping zeta {ZETA}; notch factor Kf {KF}\n")
    for name, opt, sn, su in (("aluminium 12 x 12 x 1", alu, sn_alu, 310e6), ("CF tube 20 x 18", cf, sn_cf, 800e6)):
        D, rows, r = damage_per_hour(opt, sn, su)
        print(f"{name}: first mode {r['f1']:.0f} Hz")
        print(f"  {'thrust':>6s} {'time':>5s} {'f Hz':>6s} {'F N':>6s} {'H':>6s} {'sa MPa':>7s} {'sm MPa':>7s}"
              f" {'N cycles':>10s} {'damage/h':>9s}")
        for t, fr, f, F, H, sa, sm, N, d in rows:
            print(f"  {t:6.2f} {fr * 100:4.0f}% {f:6.1f} {F:6.2f} {H:6.2f} {sa:7.1f} {sm:7.1f} {N:10.3g} {d:9.2e}")
        life = 1 / D if D > 0 else float("inf")
        print(f"  Miner damage {D:.3g} per flight hour -> expected life {life:.3g} h\n")

    # the single worst case: flying steadily at the aluminium arm's resonance
    r = arm.analyse(*alu)
    f = r["f1"]
    F = M_U * E_U * (2 * math.pi * f) ** 2
    sec = alu[2]
    s_static = F * arm.L * sec["c"] / sec["I"]
    H = amplification(f, f)
    rpm = f * 60
    tx = (rpm / M.RD2_RPM_HOVER) ** 2
    sm = KF * tx * M.RD2_T_HOVER * arm.L * sec["c"] / sec["I"]
    sa = KF * H * s_static
    sar = sa / (1 - sm / 310e6)
    N = sn_alu(sar)
    print(f"Aluminium arm held at resonance: {f:.1f} Hz ({rpm:.0f} rpm, {tx:.2f} x hover thrust)")
    print(f"  imbalance force {F:.2f} N; static stress {s_static / 1e6:.2f} MPa; x H {H:.0f} = {H * s_static / 1e6:.1f} MPa;"
          f" x Kf {KF} = {sa / 1e6:.0f} MPa; Goodman (mean {sm / 1e6:.0f} MPa) {sar / 1e6:.0f} MPa")
    print(f"  S-N: {N:.3g} cycles = {N / f / 3600:.1f} hours at that throttle")
    b = math.log10(96.5e6 / (0.9 * 310e6)) / math.log10(5e8 / 1e3)
    print(f"  (Basquin exponent b = {b:.4f}; halving the stress multiplies the life by {2 ** (-1 / b):.0f})")


if __name__ == "__main__":
    main()

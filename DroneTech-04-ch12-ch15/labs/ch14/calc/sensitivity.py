"""Calculators and your own model (Section 14.5).

1. The ladder: how RD-2's estimated hover time changed as the book replaced each assumption by a
   model or a measurement (Chapters 1, 7, 10, 12, 13 and this one).
2. The tornado: which input moves the answer most? Each input is changed by the same fraction
   (10 %; payload power 50 %; the reserve 10 points) one at a time, for RD-2 on Li-ion.
   Model: t = t0 x (usable / usable0) x (Q / Q0) x P0 / P, with
          P = P_av + P_rot (m / m0)^1.5 (rho0 / rho)^0.5 (FM0 / FM) (eta0 / eta)  (momentum theory).
Writes results/ladder.csv and results/tornado.csv.

    python3 calc/sensitivity.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

P_CAMERA = 6.0 / 0.9


def ch1_rule(mass, fm=0.65, eta=0.80, e_wh=74.0, usable=0.80):
    """Chapter 1's estimate: momentum theory with an assumed FM and efficiency."""
    t = mass * S.G / 4
    p = 4 * t ** 1.5 / math.sqrt(2 * S.RHO0 * S.rotor.RD2_A) / (fm * eta)
    return usable * e_wh / p * 60, p


def ladder():
    lp = S.PACKS["lipo5"]
    m0, m1 = 1.762, S.MASS_V2_G / 1000
    t1, p1 = ch1_rule(m0)
    rpm, p_shaft = S.F.rd2_hover_measured(m0)
    t2 = 0.8 * 74 / (4 * p_shaft / 0.8) * 60
    rpm, p_shaft10 = S.F.rd2_hover_measured(m1)
    t3 = 0.8 * 74 / (4 * p_shaft10 / 0.8) * 60
    t4 = lp.simulate(4 * p_shaft10 / 0.8, v_stop=3.0)
    t4 = t4["t"][(t4["ah"] / lp.q_ah >= 0.8).argmax()] / 60
    t5 = S.endurance(lp)["t20"]
    t6 = S.endurance(lp, p_extra=P_CAMERA)["t20"]
    t7 = S.endurance(lp, p_extra=P_CAMERA, q_scale=0.8, r_scale=1.5, q_set=4.0)["t20"]
    t8 = S.endurance(lp, rho=S.R4_RHO, t_air=40.0, p_extra=P_CAMERA)["t20"]
    li = S.PACKS["liion2"]
    t9 = S.endurance(li, p_extra=P_CAMERA)["t20"]
    t10 = S.endurance(li, p_extra=P_CAMERA, q_scale=0.8, r_scale=1.5, q_set=0.8 * li.q_ah)["t20"]
    rows = [
        ("Ch 1", "Rule: FM 0.65, motor+ESC 80 %, 80 % of 74 Wh, 1,762 g", t1),
        ("Ch 7", "Measured propeller (UIUC), 1,762 g", t2),
        ("Ch 10", "CAD mass 1,776.6 g", t3),
        ("Ch 12", "Pack model, mAh counted to 20 % left", t4),
        ("Ch 13", "Motor, ESC, wiring, avionics modelled", t5),
        ("Ch 14", "Camera and gimbal switched on (6 W)", t6),
        ("Ch 14", "... with an end-of-life pack", t7),
        ("Ch 14", "... new pack, 1,000 m and 40 C (R4)", t8),
        ("Ch 14", "Two 4S1P P45B Li-ion packs, new", t9),
        ("Ch 14", "... at end of life", t10),
    ]
    for ch, label, t in rows:
        print(f"  {ch:6s} {label:55s} {t:5.1f} min")
    S.write_csv("ladder.csv", ["chapter", "step", "minutes"], rows)


def tornado():
    li = S.PACKS["liion2"]
    base = S.endurance(li, p_extra=P_CAMERA)
    t0, p0 = base["t20"], base["p"]
    p_av = S.I_AV * base["hover"]["v_term"] + P_CAMERA
    p_rot = p0 - p_av

    def t(mass=1.0, fm=1.0, eta=1.0, cap=1.0, rho=1.0, pav=1.0, usable=0.8):
        p = p_av * pav + p_rot * mass ** 1.5 / math.sqrt(rho) / fm / eta
        return t0 * (usable / 0.8) * cap * p0 / p

    cases = [
        ("All-up mass ±10 %", t(mass=1.1), t(mass=0.9)),
        ("Reserve 30 % / 10 %", t(usable=0.7), t(usable=0.9)),
        ("Propeller FM ±10 %", t(fm=0.9), t(fm=1.1)),
        ("Motor+ESC efficiency ±10 %", t(eta=0.9), t(eta=1.1)),
        ("Pack capacity ±10 %", t(cap=0.9), t(cap=1.1)),
        ("Air density ±10 %", t(rho=0.9), t(rho=1.1)),
        ("Avionics+camera power ±50 %", t(pav=1.5), t(pav=0.5)),
    ]
    print(f"\n  base {t0:.1f} min at {p0:.1f} W (avionics and camera {p_av:.1f} W)")
    rows = []
    for name, lo, hi in sorted(cases, key=lambda c: -(c[2] - c[1])):
        print(f"  {name:30s} {lo:5.1f} to {hi:5.1f} min (span {hi - lo:4.1f})")
        rows.append((name, lo, hi, t0))
    S.write_csv("tornado.csv", ["input", "worse_min", "better_min", "base_min"], rows)


def main():
    print("1. RD-2's hover time through the book")
    ladder()
    print("\n2. One at a time: RD-2 on Li-ion")
    tornado()


if __name__ == "__main__":
    main()

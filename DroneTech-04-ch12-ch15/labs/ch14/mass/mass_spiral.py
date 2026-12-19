"""The mass spiral: more endurance needs a bigger battery, which needs more power... (Section 14.1)

RD-2's mass in three parts (Chapter 10's budget, 1,776.6 g):
  fixed      payload, avionics and wiring, 540 g: they do not grow with the drone
  scaling    structure 19.4 % and propulsion 20.9 % of the all-up mass
  battery    m_b = P t / e_eff, e_eff = the energy per kilogram we really get out of the pack

Two ways to grow a drone:
  "scaled"  a new design: frame, motors AND propellers grow with the mass, keeping RD-2's disk
            loading and T/W. Rotor power is then proportional to mass, P = P_av + p m, and
                m = (m_fixed + P_av t / e) / (1 - f_s - f_p - p t / e)
            which runs away when p t / e reaches 1 - f_s - f_p (the battery would need all of it).
  "fixed"   RD-2 as built: the frame, motors and propellers stay; only the battery grows.
            Rotor power grows as m^1.5 (same disks), m = m_rest + m_b(m).
Either way the mass is found by going round the loop until it stops changing ("the spiral").
e_eff is calibrated on this chapter's full simulations of the real packs (endurance/flight_time.py)
so that both curves pass through RD-2's actual design points.

    python3 mass/mass_spiral.py     (writes results/spiral_*.csv)
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

FIXED = sum(g for _, g, grp in S.MASS_V2 if grp in ("payload", "avionics", "wiring")) / 1000
F_STRUCT = sum(g for _, g, grp in S.MASS_V2 if grp == "structure") / S.MASS_V2_G
F_PROP = sum(g for _, g, grp in S.MASS_V2 if grp == "propulsion") / S.MASS_V2_G
F_FREE = 1 - F_STRUCT - F_PROP
M_REF = S.MASS_V2_G / 1000
P_AV = 10.5          # W from the pack: avionics 3.8 W + camera and gimbal through BEC 2, 6.7 W
# Calibration (endurance/flight_time.py, new packs, 25 C, hover until 20 % is left):
#   LiPo 5.0 Ah:      198.7 W at 1.7766 kg for 18.6 min, pack 0.520 kg
#   2 x 4S1P P45B:    217.9 W at 1.8976 kg for 27.8 min, pack 0.641 kg
CAL = {"LiPo": (198.7, 1.7766, 18.6, 0.520), "Li-ion": (217.9, 1.8976, 27.8, 0.641)}
P_SPEC = (CAL["LiPo"][0] - P_AV) / CAL["LiPo"][1]        # W per kg of drone for the rotors


def e_eff(chem):
    p, m, t, mb = CAL[chem]
    return p * t / 60 / mb


def g_scaled(m, t_min, chem):
    m_b = (P_AV + P_SPEC * m) * t_min / 60 / e_eff(chem)
    return (FIXED + m_b) / F_FREE, m_b


def g_fixed(m, t_min, chem):
    m_rest = M_REF - CAL["LiPo"][3]                       # RD-2 without its battery, 1.2566 kg
    p = P_AV + P_SPEC * M_REF * (m / M_REF) ** 1.5
    m_b = p * t_min / 60 / e_eff(chem)
    return m_rest + m_b, m_b


def solve(t_min, chem, how="scaled", m0=1.2, n=400):
    g = g_scaled if how == "scaled" else g_fixed
    path = [m0]
    m = m0
    for _ in range(n):
        m_new = g(m, t_min, chem)[0]
        path.append(m_new)
        if m_new > 30:
            return path, None
        if abs(m_new - m) < 1e-8:
            return path, m_new
        m = m_new
    return path, None


def t_limit(chem, how):
    if how == "scaled":                                    # the denominator reaches zero
        return F_FREE * e_eff(chem) / P_SPEC * 60
    lo, hi = 1.0, 300.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if solve(mid, chem, how)[1] is None else (mid, hi)
    return lo


def t_for_mass(m_target, chem, how):
    lo, hi = 1.0, t_limit(chem, how) - 1e-6
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        m = solve(mid, chem, how)[1]
        lo, hi = (lo, mid) if (m is None or m > m_target) else (mid, hi)
    return lo


def main():
    print(f"fixed {FIXED * 1000:.0f} g; structure {F_STRUCT:.3f} and propulsion {F_PROP:.3f} of the "
          f"mass; free for fixed items and battery {F_FREE:.3f}")
    print(f"rotor power {P_SPEC:.1f} W per kg of drone; avionics and camera {P_AV} W")
    for chem in CAL:
        print(f"\n{chem}: e_eff {e_eff(chem):.1f} Wh/kg of pack (used until 20 % is left)")
        for how in ("scaled", "fixed"):
            print(f"  {how}:")
            for t in (15, 18, 20, 25, 30, 35):
                path, m = solve(t, chem, how)
                if m is None:
                    print(f"   {t:4.0f} min: no answer, the spiral runs away")
                    continue
                g = g_scaled if how == "scaled" else g_fixed
                mb = g(m, t, chem)[1]
                print(f"   {t:4.0f} min: {m * 1000:6.0f} g all-up, battery {mb * 1000:5.0f} g "
                      f"({mb / m:5.1%}), {len(path) - 1:3d} turns"
                      + ("   over R1" if m > S.R1_MASS else ""))
            print(f"   runs away above {t_limit(chem, how):.1f} min; R1's 2.0 kg allows "
                  f"{t_for_mass(S.R1_MASS, chem, how):.1f} min")
            rows = []
            for t in np.arange(5.0, t_limit(chem, how), 0.1):
                m = solve(t, chem, how)[1]
                if m is not None and m < 12:
                    rows.append((t, m))
            S.write_csv(f"spiral_{how}_{chem.lower().replace('-', '')}.csv", ["t_min", "mass_kg"],
                        rows)
    cob = []
    for k, t in enumerate((18, 30, 45)):
        path, _ = solve(t, "LiPo", "scaled", m0=1.0, n=14)
        for i, m in enumerate(path[:15]):
            cob.append((k, t, i, m))
    S.write_csv("spiral_cobweb.csv", ["case", "t_min", "step", "mass_kg"], cob)


if __name__ == "__main__":
    main()

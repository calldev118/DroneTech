"""Step 2 again: is KV780 still right now that RD-2 flies on Li-ion? (Section 14.3)

Chapter 13 chose KV780 for a 4S LiPo. A Li-ion pack sits lower: 3.6 V nominal and well under
3.4 V per cell near the end of a flight under load. Would a higher KV give the thrust back?
For KVs from 650 to 1,000 (the same MN2212 stator rewound, Chapter 13's scaling rules) on two
4S1P P45B packs we compute:
  * hover: battery power and motor current at half charge,
  * T/W at 20 % left with the 40 A cap, and without any cap,
  * the uncapped full-throttle current per motor (the motor is rated about 13 A for 180 s).
Writes results/kv_liion.csv.

    python3 method/kv_check.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

KVS = (650, 700, 780, 850, 920, 1000)


def main():
    p = S.PACKS["liion2"]
    m = S.drone_mass(p)
    rows = []
    print(f"{p.name}, {m * 1000:.0f} g")
    for kv in KVS:
        mot = S.M.Motor.mn2212(780) if kv == 780 else S.M.Motor.rewound(kv, base=780)
        h = S.hover(p, m, 0.5, mot=mot)
        c = S.thrust_to_weight(p, m, 0.2, mot=mot)
        u = S.thrust_to_weight(p, m, 0.2, i_cap=None, mot=mot)
        u5 = S.thrust_to_weight(p, m, 0.5, i_cap=None, mot=mot)
        print(f"  KV {kv:4d}: hover {h['p_term']:6.1f} W, {h['i_m']:4.2f} A, duty {h['duty']:.3f} | "
              f"20 % left: cap T/W {c['tw']:.2f} ({c['i_m']:4.1f} A/motor), no cap {u['tw']:.2f} "
              f"({u['i_m']:4.1f} A/motor, {u['i_tot']:4.1f} A) | half charge no cap "
              f"{u5['i_m']:4.1f} A/motor")
        rows.append((kv, h["p_term"], h["i_m"], h["duty"], c["tw"], c["i_m"], u["tw"], u["i_m"],
                     u["i_tot"], u5["i_m"]))
    S.write_csv("kv_liion.csv", ["kv", "hover_w", "hover_a", "hover_duty", "tw20_cap",
                                 "i_m20_cap", "tw20_nocap", "i_m20_nocap", "i_tot20_nocap",
                                 "i_m50_nocap"], rows)
    print("With the cap, thrust at the cap is set by battery power (40 A x the bus voltage), "
          "not by KV.")


if __name__ == "__main__":
    main()

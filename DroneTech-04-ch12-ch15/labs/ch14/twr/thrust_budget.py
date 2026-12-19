"""How much thrust does RD-2 need, and how much does it have at the worst moment? (Section 14.2)

Need: R35 asks for 40 % of every motor's full thrust in reserve while holding position in an
8 m/s wind (6.5 deg of lean, Chapter 8): T/W >= 1 / (0.6 cos 6.5 deg) = 1.68.
Have: the thrust-to-weight ratio with the 40 A cap (MOT_BAT_CURR_MAX), step by step from the
best case (full pack, sea level, 25 C) to the worst (20 % left, R4's corner, an old pack).
Each step is a full solution of the chain (system.py) at that state.

    python3 twr/thrust_budget.py      (writes results/thrust_budget.csv)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

STEPS = [  # label, soc, rho, pack temperature, resistance factor
    ("Full pack, sea level, 25 C", 1.0, S.RHO0, 25.0, 1.0),
    ("Half charge", 0.5, S.RHO0, 25.0, 1.0),
    ("20 % left (RTL)", 0.2, S.RHO0, 25.0, 1.0),
    ("... at 1,000 m, 40 C (R4)", 0.2, S.R4_RHO, 40.0, 1.0),
    ("... and an old pack (1.5 x R)", 0.2, S.R4_RHO, 40.0, 1.5),
]


def budget(key):
    p = S.PACKS[key]
    m = S.drone_mass(p)
    out = []
    for label, soc, rho, t_c, rx in STEPS:
        s = S.thrust_to_weight(p, m, soc, rho, t_c, rx)
        h = S.hover(p, m, soc, rho, t_c, rx)
        out.append((label, s["tw"], s["rpm"], s["i_m"], s["v_bus"], s["capped"], h["duty"]))
    return m, out


def main():
    print(f"R35: T/W >= {S.TW_WIND:.3f} (40 % reserve on every motor at 6.5 deg of lean)")
    rows = []
    for key in ("lipo5", "liion2"):
        m, out = budget(key)
        print(f"\n{S.PACKS[key].name}, {m * 1000:.0f} g")
        for label, tw, rpm, i_m, v_bus, capped, duty in out:
            flag = "  <- below R35" if tw < S.TW_WIND else ""
            print(f"  {label:32s} T/W {tw:4.2f}  {rpm:5.0f} rpm  {i_m:4.1f} A/motor  bus {v_bus:5.2f} V"
                  f"  {'capped' if capped else 'full duty'}  hover duty {duty:.2f}{flag}")
            rows.append((key, label, tw, rpm, i_m, v_bus, int(capped), duty))
    # Leh in summer (3,500 m, 25 C) with 20 % left: does RD-2 keep its reserve there?
    for key in ("lipo5", "liion2"):
        p = S.PACKS[key]
        s = S.thrust_to_weight(p, soc=0.2, rho=S.LEH_RHO)
        s2 = S.thrust_to_weight(p, soc=0.4, rho=S.LEH_RHO)
        s3 = S.thrust_to_weight(p, soc=0.2, rho=S.LEH_RHO, i_cap=None)
        print(f"Leh, {p.short}: T/W at 20 % {s['tw']:.2f}, at 40 % {s2['tw']:.2f}; "
              f"no cap at 20 % {s3['tw']:.2f} ({s3['i_tot']:.1f} A)")
        rows.append((key, "Leh, 20 % left", s["tw"], s["rpm"], s["i_m"], s["v_bus"],
                     int(s["capped"]), 0.0))
    S.write_csv("thrust_budget.csv", ["key", "step", "tw", "rpm", "i_m", "v_bus", "capped",
                                      "hover_duty"], rows)


if __name__ == "__main__":
    main()

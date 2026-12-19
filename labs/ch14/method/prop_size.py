"""Step 1 of the method: the propeller diameter (Section 14.3, Worked example 14.4).

For RD-2 on its Li-ion packs (1,898 g), hover power from momentum theory with the measured
figure of merit of the 10 x 4.7 (Chapter 7) held fixed, and this chapter's motor+ESC and
avionics loads. The frame decides how big a propeller fits: on RD-2's 450 mm frame the motor
centres of neighbouring arms are 318 mm apart (Chapter 7, R29), so the gap between tips is
318 mm minus the diameter. Writes results/prop_size.csv.

    python3 method/prop_size.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

IN = 0.0254
SPACING = 0.254 + 0.064            # m between neighbouring motor centres (10" leaves 64 mm)


def main():
    li = S.PACKS["liion2"]
    m = S.drone_mass(li)
    e = S.endurance(li, p_extra=6.0 / 0.9)
    h = e["hover"]
    t_rot = m * S.G / 4
    p_ideal_10 = 4 * t_rot ** 1.5 / math.sqrt(2 * S.RHO0 * S.rotor.RD2_A)
    p_shaft_10 = 4 * h["p_shaft"]
    fm = p_ideal_10 / p_shaft_10
    eta = p_shaft_10 / (h["p_term"] - S.I_AV * h["v_term"])
    p_av = e["p"] - (h["p_term"] - S.I_AV * h["v_term"])
    print(f"RD-2 on Li-ion, {m * 1000:.0f} g: FM {fm:.3f}, motor+ESC+wiring {eta:.3f}, "
          f"avionics and camera {p_av:.1f} W")
    rows = []
    for d_in in (7, 8, 9, 10, 11, 12, 13):
        d = d_in * IN
        a = math.pi * d * d / 4
        dl = t_rot / a
        p_ideal = 4 * t_rot ** 1.5 / math.sqrt(2 * S.RHO0 * a)
        p = p_ideal / fm / eta + p_av
        t = e["t20"] * e["p"] / p
        gap = (SPACING - d) * 1000
        flag = "fits" if gap >= 25 else ("too close" if gap > 0 else "overlap")
        print(f"  {d_in:2d} in: DL {dl:6.1f} N/m^2, battery {p:6.1f} W, hover {t:5.1f} min, "
              f"tip gap {gap:5.0f} mm ({flag})")
        rows.append((d_in, dl, p, t, gap))
    S.write_csv("prop_size.csv", ["d_in", "dl", "p_w", "t_min", "gap_mm"], rows)


if __name__ == "__main__":
    main()

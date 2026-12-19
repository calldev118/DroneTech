"""Real drones side by side, and one chart that holds them all (Sections 14.3 and 14.5).

Momentum theory says the least power per newton of weight a rotor can hover with is the ideal
induced velocity v_h = sqrt(DL / (2 rho)), DL = W / A the disk loading. A real drone needs
P / W = v_h / (FM eta), where "FM eta" here also carries every other load on the battery.
We back out FM eta from published numbers:
  DJI Mavic 3 Classic: 895 g, 77 Wh, 40 min hover (dji.com); 9.4-inch propellers (9453F)
  DJI Agras T50: 52 kg empty-tank, 16.5 min hover; 92 kg full, 7 min; 1,567 Wh; eight 54-inch
      rotors on four coaxial arms (user manual)
  5-inch FPV (SpeedyBee Mario 5, measured by Oscar Liang): 697 g with a 6S 1,100 mAh pack,
      5.5-6.5 min of freestyle; 5.1-inch propellers
  NASA Ingenuity: 1.8 kg, two coaxial 1.2 m rotors, about 350 W in flight (press kit), Mars
      gravity 3.71 m/s^2, air about 0.017 kg/m^3
  RD-2 (this chapter, chain + camera)
"Hover time" figures from makers are to an empty pack; we take the whole energy for them, which
makes their FM eta slightly optimistic. Writes results/classes.csv.

    python3 calc/classes.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

IN = 0.0254
DRONES = [  # name, mass kg, g, rho, rotor positions, prop diameter m, power W, note, battery
    ("DJI Mavic 3 Classic", 0.895, 9.807, 1.225, 4, 9.4 * IN, 77.0 / (40 / 60), "hover", 77.0,
     0.3355, 40.0),
    ("DJI Agras T50, empty tank", 52.0, 9.807, 1.225, 4, 54 * IN, 1567 / (16.5 / 60), "hover",
     1567.0, 12.1, 16.5),
    ("DJI Agras T50, 40 kg load", 92.0, 9.807, 1.225, 4, 54 * IN, 1567 / (7 / 60), "hover",
     1567.0, 12.1, 7.0),
    ("5-inch FPV, freestyle", 0.697, 9.807, 1.225, 4, 5.1 * IN, 0.8 * 24.4 / (6 / 60),
     "average in freestyle", 24.4, 0.200, 6.0),
    ("NASA Ingenuity (Mars)", 1.8, 3.711, 0.017, 1, 1.21, 350.0, "flight", 44.4, 0.273, 1.5),
]


def main():
    li = S.PACKS["liion2"]
    lp = S.PACKS["lipo5"]
    rd2 = []
    for pk in (lp, li):
        e = S.endurance(pk, p_extra=6.0 / 0.9)
        rd2.append((f"RD-2, {pk.short}", S.drone_mass(pk), 9.807, 1.225, 4, S.rotor.RD2_D,
                    e["p"], "hover", pk.wh, pk.mass, e["t20"]))
    rows = []
    print(f"{'drone':28s} {'kg':>6s} {'DL N/m2':>8s} {'v_h':>5s} {'P/W':>6s} {'FM eta':>6s} "
          f"{'batt %':>6s} {'Wh/kg':>6s}")
    for name, m, g, rho, n, d, p, note, wh, mb, t in DRONES + rd2:
        w = m * g
        a = n * math.pi * d * d / 4
        dl = w / a
        vh = math.sqrt(dl / (2 * rho))
        pw = p / w
        print(f"{name:28s} {m:6.3f} {dl:8.1f} {vh:5.2f} {pw:6.2f} {vh / pw:6.2f} "
              f"{mb / m:6.1%} {wh / mb:6.0f}   ({note}, {t} min)")
        rows.append((name, m, dl, vh, pw, vh / pw, mb / m, wh / mb, note))
    S.write_csv("classes.csv", ["name", "mass_kg", "dl", "vh", "p_per_w", "fm_eta", "batt_frac",
                                "wh_per_kg", "note"], rows)


if __name__ == "__main__":
    main()

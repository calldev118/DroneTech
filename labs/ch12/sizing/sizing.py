"""Flight time against battery size, and the choice of chemistry (Section 12.8).

  1. RD-2 with 4S LiPo packs from 2 to 16 Ah: a bigger pack adds energy and mass, and the
     extra mass needs extra power. Flight time rises, flattens, and finally falls.
  2. RD-2 with 4S Li-ion packs of Molicel P45B cells (4S1P, 4S2P, 4S3P).
  3. RD-3, the fixed-wing: its Chapter 1 LiPo against packs of 21700 cells, each under 100 Wh.
Flight time = usable energy x (1 - I R / V) / power, with 20 % kept in reserve; the power at each
mass comes from Chapter 8's models. Writes results/sizing_rd2.csv for the figure.

    python3 sizing/sizing.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import battery as b  # noqa: E402

b.labs_path("ch08")
sys.path.insert(0, str(HERE.parents[1] / "ch08" / "performance"))
import flight as f8  # noqa: E402  (Chapter 8's shared numbers)
from rd2_perf import Quad  # noqa: E402

RESERVE = 0.20
LIPO_KG_PER_AH = b.RD2_PACK_KG / 5.0      # 0.104 kg per Ah of 4S LiPo (RD-2's pack)
CELL_PACK_FACTOR = 1.10                   # nickel strip, wrap, leads: +10 % on bare 21700 cells
P45B_DC_R = 12e-3                         # ohm per cell, assumed 1.5 x the 8 mOhm AC figure
THRUST_FULL = 2 * 1.762 * f8.G            # N: Chapter 7's full-throttle thrust (T/W 2 at 1.762 kg)


def endurance(e_wh, v_nom, r_pack, mass):
    p = Quad(mass=mass).power(0.0)["p_el"]
    i = p / v_nom
    eta = 1 - i * r_pack / v_nom                       # share not lost inside the pack
    return (1 - RESERVE) * e_wh * eta / p * 60, p, i


def rd2_lipo():
    rows = []
    for ah in np.arange(2.0, 16.01, 0.5):
        m_pack = LIPO_KG_PER_AH * ah
        mass = b.RD2_MASS - b.RD2_PACK_KG + m_pack
        r_pack = 4 * (b.LIPO["r0"] + b.LIPO["r1"]) * 5.0 / ah   # bigger cells, lower R
        t, p, i = endurance(4 * 3.7 * ah, 14.8, r_pack, mass)
        rows.append((ah, 4 * 3.7 * ah, m_pack, mass, p, t, THRUST_FULL / (mass * f8.G)))
    return np.array(rows)


def rd2_liion():
    out = []
    for n in (1, 2, 3):
        m_pack = 4 * n * b.P45B["mass"] * CELL_PACK_FACTOR
        mass = b.RD2_MASS - b.RD2_PACK_KG + m_pack
        e = 4 * 3.6 * 4.5 * n
        t, p, i = endurance(e, 14.4, 4 * P45B_DC_R / n, mass)
        out.append((f"4S{n}P P45B", e, m_pack, mass, p, t, b.RD2_I_FULL / n))
    return out


def rd3_power(mass, v=16.0):
    w = mass * f8.G
    q = 0.5 * f8.RHO0 * v * v
    cl = w / (q * f8.RD3_S)
    d = q * f8.RD3_S * (f8.RD3_CD0 + f8.RD3_K * cl * cl)
    return d * v / (f8.RD3_ETA_P * f8.RD3_ETA_ME)


def main():
    b.RESULTS.mkdir(exist_ok=True)
    rows = rd2_lipo()
    np.savetxt(b.RESULTS / "sizing_rd2.csv", rows, delimiter=",",
               header="ah,wh,pack_kg,mass_kg,p_hover_w,minutes,t_w", comments="", fmt="%.4f")
    best = rows[np.argmax(rows[:, 5])]
    print("1. RD-2, 4S LiPo packs (104 g per Ah), hover to 20 % left")
    for ah in (3.0, 4.0, 5.0, 6.5, 8.0, 10.0, 13.0, 16.0):
        r = rows[np.argmin(np.abs(rows[:, 0] - ah))]
        flag = "  <- RD-2 now" if ah == 5.0 else ""
        flag += "  (over 100 Wh)" if r[1] > b.WH_CARRY else ""
        print(f"   {r[0]:4.1f} Ah {r[1]:5.0f} Wh pack {r[2] * 1000:5.0f} g drone {r[3]:5.2f} kg: "
              f"{r[4]:5.1f} W, {r[5]:4.1f} min, T/W {r[6]:4.2f}{flag}")
    print(f"   longest: {best[0]:.1f} Ah ({best[2] * 1000:.0f} g), {best[5]:.1f} min at "
          f"{best[3]:.2f} kg, T/W {best[6]:.2f}")
    r5 = rows[np.argmin(np.abs(rows[:, 0] - 5.0))]
    r10 = rows[np.argmin(np.abs(rows[:, 0] - 10.0))]
    print(f"   doubling 5 -> 10 Ah adds {r10[5] - r5[5]:.1f} min ({(r10[5] / r5[5] - 1):.0%}) for "
          f"{(r10[2] - r5[2]) * 1000:.0f} g, and breaks R1 (2.0 kg) and R12 (100 Wh)")

    print("\n2. RD-2 with 4S Li-ion packs of Molicel P45B (70 g cells, +10 % for strip and wrap)")
    for name, e, m_pack, mass, p, t, i_cell in rd2_liion():
        print(f"   {name}: {e:5.1f} Wh, {m_pack * 1000:4.0f} g, drone {mass:.2f} kg: {t:4.1f} min; "
              f"full throttle {i_cell:4.1f} A per cell (P45B max 45 A; LG M50 max 7.3 A)"
              + ("  (over 100 Wh)" if e > b.WH_CARRY else ""))

    print("\n3. RD-3 at 16 m/s, Chapter 8's drag polar, 80 % of the energy used")
    options = [  # name, Wh, pack kg, number of packs, Wh per pack, take-off A per cell
        ("4S2P LiPo 10 Ah (Ch 1)", 148.0, 0.90, 1, 148.0),
        ("2 x 4S1P P45B", 2 * 64.8, 2 * 4 * b.P45B["mass"] * CELL_PACK_FACTOR, 2, 64.8),
        ("3 x 4S1P P45B", 3 * 64.8, 3 * 4 * b.P45B["mass"] * CELL_PACK_FACTOR, 3, 64.8),
        ("2 x 4S1P LG M50", 2 * 4 * 18.2, 2 * 4 * b.M50["mass"] * CELL_PACK_FACTOR, 2, 4 * 18.2),
    ]
    i_takeoff = f8.RD3_P_SHAFT_MAX / f8.RD3_ETA_ME / 14.4          # A from the battery
    for name, e, m_pack, n, e_each in options:
        mass = f8.RD3_MASS - 0.90 + m_pack
        p = rd3_power(mass)
        t = 0.8 * e / p * 60
        i_cell = i_takeoff / (2 if "LiPo" in name else n)
        print(f"   {name:24s} {e:5.1f} Wh ({e_each:5.1f} each) {m_pack * 1000:4.0f} g, aircraft "
              f"{mass:.2f} kg: {p:4.1f} W, {t:5.1f} min; full power {i_cell:4.1f} A per cell")
    print(f"   Full power: {f8.RD3_P_SHAFT_MAX:.0f} W shaft = {i_takeoff:.1f} A from the battery.")


if __name__ == "__main__":
    main()

"""How hot does a drone part get in the Indian sun? (Section 9.7, Worked example 9.12)

Steady state for a thin flat part lying in full sun: absorbed = lost
  alpha G = (h_c + h_r) (T - T_air) x 2      (both faces lose heat; only the top absorbs)
  h_r = 4 eps sigma T_m^3 (radiation, linearised)
Inputs: G = 1000 W/m^2 (clear noon), still air h_c = 5 W/m^2K (parked), moving air ~15
(a light breeze). Absorptance alpha: black 0.95, grey 0.7, white 0.3 (paint data).

Run:  python labs/ch09/environment/sun.py
"""
SIGMA = 5.670e-8
COLOURS = [("black", 0.95), ("dark grey", 0.75), ("natural / light grey", 0.5), ("white", 0.30)]
SOFTEN = [("PLA", 55), ("PETG", 70), ("ABS / ASA", 95), ("PA-CF", 110), ("room-temperature epoxy", 60),
          ("LiPo pack limit (R24)", 60)]


def temp(alpha, T_air, G=1000.0, h_c=5.0, eps=0.9):
    T = T_air + 20
    for _ in range(50):
        Tm = (T + T_air) / 2 + 273.15
        h_r = 4 * eps * SIGMA * Tm ** 3
        T = T_air + alpha * G / (2 * (h_c + h_r))
    return T


def main():
    for T_air, h_c, what in ((40, 5.0, "40 C, still air (parked on the ground)"),
                             (40, 15.0, "40 C, light breeze"),
                             (30, 5.0, "30 C, still air")):
        print(f"{what}:")
        for name, a in COLOURS:
            print(f"  {name:22s} alpha {a:.2f}: {temp(a, T_air, h_c=h_c):5.1f} C")
    print("\nSoftening temperatures (glass transition or heat deflection):")
    for n, t in SOFTEN:
        print(f"  {n:24s} {t:4d} C")
    print("\nA black PLA part parked in the sun on a 40 C day passes its softening point;"
          " a white PETG part does not.")


if __name__ == "__main__":
    main()

"""Reynolds numbers from a fruit fly to an airliner (Section 6.2, Worked example 6.3).

    python3 reynolds.py

Re = V L / nu compares the push of the moving fluid (inertia) with its
stickiness (viscosity). Speeds and sizes below are typical values; insect
numbers are rough estimates from wingbeat frequency, stroke and wing chord.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import aero  # noqa: E402

NU_AIR = aero.nu_air(15)                 # ISA sea level
NU_WATER = 1.0e-6                        # 20 C
NU_HONEY = 5.0 / 1420                    # about 5 Pa s, 1,420 kg/m^3 at 20 C
NU_11KM = aero.mu_air(-56.5) / 0.3639    # ISA at 11 km
NU_MARS = 1.1e-5 / 0.017                 # CO2 near -50 C, Mars density (Ch 5)


def rd2_blade():
    omega = 2 * math.pi * aero.RD2_RPM_HOVER / 60
    v = omega * 0.75 * aero.RD2_PROP_R
    return v, aero.RD2_CHORD_75


CASES = [
    # name, speed m/s, length m, nu, note
    ("Fruit fly wing", 2.2, 0.0008, NU_AIR, "wing chord, mean wing speed"),
    ("You swimming in honey", 0.5, 1.7, NU_HONEY, "body length"),
    ("Honeybee wing", 6.0, 0.003, NU_AIR, "wing chord"),
    ("Dragonfly wing", 3.0, 0.008, NU_AIR, "wing chord"),
    ("Ingenuity blade on Mars", 113.0, 0.08, NU_MARS, "chord at 3/4 radius (estimate)"),
    ("Pigeon wing", 10.0, 0.10, NU_AIR, "wing chord"),
    ("RD-2 propeller blade", *rd2_blade(), NU_AIR, "chord at 3/4 radius, hover"),
    ("Cricket ball", 35.0, 0.072, NU_AIR, "diameter, fast bowler"),
    ("RD-3 wing", aero.RD3_V_CRUISE, aero.RD3_CHORD, NU_AIR, "chord, cruise"),
    ("You swimming in water", 1.0, 1.7, NU_WATER, "body length"),
    ("Cessna 172 wing", 55.0, 1.5, NU_AIR, "chord, cruise"),
    ("Airliner wing at 11 km", 230.0, 4.2, NU_11KM, "mean chord, cruise"),
]


def table():
    return [(n, v, l, v * l / nu, note) for n, v, l, nu, note in CASES]


def main():
    print(f"kinematic viscosity: air {NU_AIR:.3e}, water {NU_WATER:.1e}, honey "
          f"{NU_HONEY:.1e}, air at 11 km {NU_11KM:.2e}, Mars {NU_MARS:.1e} m^2/s\n")
    for name, v, length, re, note in sorted(table(), key=lambda r: r[3]):
        print(f"{name:26s} V {v:7.1f} m/s  L {length * 1000:7.1f} mm  Re {re:13,.0f}  ({note})")


if __name__ == "__main__":
    main()

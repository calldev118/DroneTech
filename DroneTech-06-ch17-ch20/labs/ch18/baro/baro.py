"""Barometric altitude: resolution, wind, weather (Chapter 18, Worked example 18.11).

  python3 labs/ch18/baro/baro.py

Uses the ISA model of Chapter 5 (labs/ch05/atmosphere/isa.py) and the MS5611
datasheet numbers.  Delhi (216 m) on a hot afternoon (40 C).
"""
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
ROOT = LAB.parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"
R_AIR = 287.05
P0, T0, L = 101325.0, 288.15, 0.0065


def isa_pressure(h):
    return P0 * (1 - L * h / T0) ** 5.25588


def altitude_from_pressure(p, p_ref=P0, t_ref=T0):
    return t_ref / L * (1 - (p / p_ref) ** (1 / 5.25588))


def main():
    RES.mkdir(exist_ok=True)
    h = S.HOME["alt_m"]
    p = isa_pressure(h)
    t_air = 273.15 + 40.0
    rho_isa = p / (R_AIR * (T0 - L * h))
    rho_hot = p / (R_AIR * t_air)
    dpdh_isa = rho_isa * S.G0
    dpdh_hot = rho_hot * S.G0
    lines = [f"Delhi {h:.0f} m: ISA pressure {p:.0f} Pa; dP/dh {dpdh_isa:.2f} Pa/m (ISA), "
             f"{dpdh_hot:.2f} Pa/m at 40 C"]
    for osr, res, tc in zip(S.MS5611["osr"], S.MS5611["res_mbar"], S.MS5611["conv_ms_typ"]):
        lines.append(f"  MS5611 OSR {osr:4d}: {res * 100:.1f} Pa rms = {res * 100 / dpdh_hot * 100:5.1f} cm,"
                     f" conversion {tc:.2f} ms")
    lines.append(f"  absolute accuracy +-{S.MS5611['acc_25C_mbar']} mbar = "
                 f"+-{S.MS5611['acc_25C_mbar'] * 100 / dpdh_hot:.0f} m; long-term drift "
                 f"{S.MS5611['long_term_mbar_per_yr']} mbar/yr = {100 / dpdh_hot:.1f} m/yr")
    for v in (3.0, 5.0, 10.0):
        q = 0.5 * rho_hot * v * v
        lines.append(f"  wind of {v:4.1f} m/s straight onto the port: {q:5.1f} Pa = "
                     f"{q / dpdh_hot:5.2f} m of false altitude")
    for dp in (1.0, 2.5):
        lines.append(f"  weather change of {dp} hPa: {dp * 100 / dpdh_hot:.1f} m")
    # temperature: ISA altitude formula used on a hot day
    h_true = 100.0
    p_hot = p * np.exp(-S.G0 * h_true / (R_AIR * t_air))     # 100 m climb, isothermal 40 C
    h_isa = altitude_from_pressure(p_hot) - altitude_from_pressure(p)
    lines.append(f"  100 m true climb at 40 C read with the ISA formula: {h_isa:.1f} m "
                 f"({(h_isa / h_true - 1) * 100:+.1f} %)")
    txt = "\n".join(lines)
    (RES / "baro.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

"""Wires, connectors, sparks and solder joints (Sections 11.6 and 11.7).

  1  the AWG table: diameter, resistance, mass, and what 100 mm costs at RD-2's currents
  2  how hot a wire gets: still air and the propellers' downwash
  3  choosing RD-2's battery leads: grams against watts
  4  connectors: an XT60 at RD-2's currents, and how a multi-pin connector runs away
  5  the spark at plug-in: energy, peak current, and an anti-spark resistor
  6  soldering an XT60: why a small iron cannot do it

Run:  python3 wiring.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import elec as E  # noqa: E402

RHO_SIL = 1.2e3          # silicone rubber, kg/m^3 (approximate)
RHO_CU_KG = 8.96e3
T_INS = 0.5e-3           # silicone insulation thickness, m (typical soft wire)
SIGMA = 5.67e-8


def mass_per_m(n):
    d = E.awg_diameter(n)
    a_ins = np.pi / 4 * ((d + 2 * T_INS) ** 2 - d ** 2)
    return (E.awg_area(n) * RHO_CU_KG + a_ins * RHO_SIL) * 1e3      # g/m


def wire_temp(n, i, t_air=40.0, h=10.0, eps=0.9):
    """Steady temperature of an insulated wire: I^2 R(T) = (h + h_rad) pi D (T - T_air)."""
    d_out = E.awg_diameter(n) + 2 * T_INS
    t = t_air + 10
    for _ in range(100):
        tk, tak = t + 273.15, t_air + 273.15
        h_rad = eps * SIGMA * (tk ** 2 + tak ** 2) * (tk + tak)
        t_new = t_air + i ** 2 * E.r_per_m(n, t) / ((h + h_rad) * np.pi * d_out)
        if abs(t_new - t) < 1e-6:
            break
        t = 0.5 * (t + t_new)
    return t


def rlc_step(v, r, l, c, t_end=200e-6, n=20001):
    """Current when a voltage v is switched onto a series R, L and an empty C."""
    t = np.linspace(0, t_end, n)
    disc = (r / l) ** 2 - 4 / (l * c) + 0j
    s1, s2 = (-r / l + np.sqrt(disc)) / 2, (-r / l - np.sqrt(disc)) / 2
    i = (v / (l * (s1 - s2)) * (np.exp(s1 * t) - np.exp(s2 * t))).real
    return t, i


def pin_runaway(i_total=60.0, r_pin=2e-3, theta=40.0, n_max=12):
    """Illustration: temperature rise of each remaining pin of a multi-pin connector."""
    n = np.arange(1, n_max + 1)
    p = (i_total / n) ** 2 * r_pin
    return n, p, p * theta


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    print("\n1  AWG   d(mm)  mm2   mohm/m  g/m   per 100 mm at 34 A: mV, W")
    for n in (10, 12, 14, 16, 18, 20, 22, 24, 26, 28):
        r = E.r_per_m(n)
        print(f"   {n:3d} {E.awg_diameter(n)*1e3:6.2f} {E.awg_area(n)*1e6:6.3f} {r*1e3:7.2f}"
              f" {mass_per_m(n):6.1f}   {34*r*0.1*1e3:6.1f} {34**2*r*0.1:6.2f}")
    # 2 -------------------------------------------------------------------------------
    print("\n2  Steady wire temperature in 40 degC air (still air h=10, downwash h=50)")
    for n, i in ((12, 34), (14, 34), (18, 8.5), (18, 34), (22, 8.5), (26, 1.0)):
        print(f"   {n} AWG at {i:4.1f} A: still {wire_temp(n, i):6.1f} degC, "
              f"downwash {wire_temp(n, i, h=50):6.1f} degC")
    # 3 -------------------------------------------------------------------------------
    print("\n3  Battery leads, 2 x 100 mm, plus the 2 x 60 mm to the PDB (320 mm in all)")
    p_hover = 184.0
    for n in (10, 12, 14, 16):
        m = mass_per_m(n) * 0.32
        p = E.I_HOVER ** 2 * E.r_per_m(n) * 0.32
        dt_loss = p / p_hover * 19.3 * 60                 # s of hover lost to heat
        dt_mass = m * 1.0                                  # about 1 s per gram (Ch 10)
        print(f"   {n} AWG: {m:5.1f} g, {p:5.2f} W in hover -> {dt_loss:4.1f} s lost to heat,"
              f" {dt_mass:4.1f} s to carry it; total {dt_loss + dt_mass:4.1f} s;"
              f" at 34 A {34**2*E.r_per_m(n)*0.32:4.1f} W, {wire_temp(n, 34):4.0f} degC still air")
    # 4 -------------------------------------------------------------------------------
    print("\n4  XT60 (Holybro: 30 A continuous / 60 A for 1 min, rise < 60 degC)")
    for i in (12.4, 20.0, 34.0):
        print(f"   {i:4.1f} A: rise about {60*(i/30)**2:4.0f} degC (rating scaled by I^2); "
              f"contacts dissipate {i*i*2*E.R_CONTACT:.2f} W")
    print("   a worn or dirty contact at 5 milliohm instead of 0.5: "
          f"{34**2*5e-3:.1f} W at 34 A in one small pin")
    n, p, dt = pin_runaway()
    print("   multi-pin connector, 60 A, 2 milliohm and 40 degC/W per pin (illustration):")
    for k in (12, 8, 4, 2, 1):
        print(f"     {k:2d} pins in contact: {p[k-1]:6.2f} W per pin, rise {dt[k-1]:6.0f} degC")
    # 5 -------------------------------------------------------------------------------
    c, v = 4 * 470e-6, 16.8
    print(f"\n5  Plug-in: four ESCs, {c*1e6:.0f} uF, from {v} V")
    print(f"   energy to charge them: {0.5*c*v*v:.3f} J stored, the same again lost on the way")
    t, i = rlc_step(v, 0.0335, 0.35e-6, c)
    print(f"   loop: 33.5 milliohm, 0.35 uH: peak {i.max():.0f} A after {t[i.argmax()]*1e6:.0f} us"
          " (ngspice, spice/inrush.cir: 393 A)")
    for r in (5.6, 10.0):
        print(f"   anti-spark resistor {r} ohm: peak {v/r:.1f} A, time constant {r*c*1e3:.1f} ms,"
              f" full after about 5 tau = {5*r*c*1e3:.0f} ms")
    # 6 -------------------------------------------------------------------------------
    print("\n6  Soldering a 12 AWG lead into an XT60 cup (estimate)")
    c_pin = 1.0 * 0.38                               # brass contact about 1.0 g
    c_wire = E.awg_area(12) * 15e-3 * RHO_CU_KG * 1e3 * 0.385   # 15 mm of wire end
    heat = (c_pin + c_wire) * (250 - 25)
    k, per = 400.0, np.pi * E.awg_diameter(12)
    leak = np.sqrt(12 * per * k * E.awg_area(12)) * 225
    print(f"   heat capacity {c_pin + c_wire:.2f} J/K; to 250 degC: {heat:.0f} J;"
          f" heat leaking along the wire {leak:.1f} W")
    for p_eff in (8.0, 15.0, 35.0):
        print(f"   {p_eff:4.0f} W delivered into the joint: {heat/(p_eff-leak):5.1f} s")


if __name__ == "__main__":
    main()

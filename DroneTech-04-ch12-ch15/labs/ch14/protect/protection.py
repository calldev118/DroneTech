"""Protection: what can blow, what must not, and why (Section 14.8).

1. Plug-in surge into the ESC capacitors, and a precharge resistor that removes it.
2. A small branch wire (BEC 2's 22 AWG lead) against a short circuit: how fast it heats, with
   and without a 3 A fast fuse. The wire is a lumped thermal model per metre:
       m' c dT/dt = I^2 R'(T) - h pi d_out (T - T_air)
   with copper's resistance rising 0.39 %/K; silicone insulation is good to about 200 C.
   The fuse curve is ILLUSTRATIVE (a melting I^2 t of 1.5 A^2 s and no opening below 2 x its
   rating, typical of a 3 A fast-acting fuse): use your fuse's datasheet.
3. Why the main path has no fuse: a fuse that never opens on 40 A climbs would also not save
   the 12 AWG main leads from anything the pack could not already survive.
Writes results/fuse_wire.csv.

    python3 protect/protection.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

E = S.elec
C_BUS = 4 * (470e-6 + 10e-6) + 50e-6      # F: four ESC banks (R58/R67) + PM, PDB, BEC inputs
V_FULL = 16.8


def plug_in():
    r_pack = 4 * (S.P45B_CELL["r0"] + S.P45B_CELL["r1"])       # the first pack plugged in
    r_loop = r_pack + S.R_SHARED + 0.0075                       # + four capacitor banks' ESR
    i_pk = V_FULL / r_loop
    print("1. Plug-in surge (one Li-ion pack into the ESC capacitors)")
    print(f"   capacitance {C_BUS * 1e3:.2f} mF; resistive bound on the peak {i_pk:.0f} A "
          f"(Chapter 11 simulated the LiPo with its lead inductance: 393 A); energy "
          f"{0.5 * C_BUS * V_FULL ** 2:.2f} J, half of it lost in the spark and resistances")
    for r_pre in (5.0, 10.0, 22.0):
        tau = r_pre * C_BUS
        print(f"   precharge {r_pre:4.1f} ohm: peak {V_FULL / r_pre:4.2f} A, tau {tau * 1e3:5.1f} ms,"
              f" 99 % charged after {5 * tau * 1e3:5.0f} ms, resistor takes "
              f"{0.5 * C_BUS * V_FULL ** 2:.2f} J once")


def wire_time_to(i, awg=22, t_lim=200.0, t_air=40.0, h=15.0, wall=0.35e-3, t_max=3600.0):
    d_cu = E.awg_diameter(awg)
    a_cu = E.awg_area(awg)
    d_out = d_cu + 2 * wall
    m_c = 8960 * a_cu * 385 + 1200 * math.pi / 4 * (d_out ** 2 - d_cu ** 2) * 1300   # J/(m K)
    t, temp, dt = 0.0, t_air, 1e-4
    while t < t_max:
        r = E.RHO_CU * (1 + E.ALPHA_CU * (temp - 20)) / a_cu
        q = i * i * r - h * math.pi * d_out * (temp - t_air)
        if q <= 0 and temp < t_lim:
            return math.inf
        temp += q / m_c * dt
        t += dt
        if temp >= t_lim:
            return t
        dt = min(dt * 1.02, 0.5)
    return math.inf


def fuse_time(i, rating=3.0, i2t=1.5):
    if i <= 2 * rating:
        return math.inf
    return i2t / (i * i - (2 * rating) ** 2)


def fuse_vs_wire():
    print("\n2. BEC 2's 22 AWG lead: time to 200 C (silicone), 40 C air, and a 3 A fast fuse")
    rows = []
    for i in np.geomspace(4, 400, 40):
        tw = wire_time_to(i)
        tf = fuse_time(i)
        rows.append((i, tw, tf))
    for i in (5, 8, 10, 20, 50, 100, 270):
        print(f"   {i:4.0f} A: wire reaches 200 C after {wire_time_to(i):8.3g} s; fuse opens after "
              f"{fuse_time(i):8.3g} s")
    r_fault = 4 * (S.P45B_CELL["r0"] + S.P45B_CELL["r1"]) / 2 + S.R_SHARED + \
        E.r_per_m(22) * 0.66
    i_sc = V_FULL / r_fault
    print(f"   a short at the camera end of the lead: about {i_sc:.0f} A "
          f"({r_fault * 1e3:.0f} mOhm in the loop)")
    S.write_csv("fuse_wire.csv", ["i_a", "t_wire_s", "t_fuse_s"], rows)


def main_path():
    print("\n3. The main path (12 AWG) and the pack")
    for i in (40, 60, 100, 200):
        print(f"   {i:3d} A in 12 AWG: 200 C after {wire_time_to(i, awg=12, wall=0.5e-3):8.3g} s")
    print("   A main fuse must carry the 40 A cap for 30 s, thousands of times, and never open:"
          " rated 60 A or more. Below 60 A the 12 AWG lead needs no protecting; above it, the"
          " fault is a crash anyway. So: no main fuse; protect by design (R76).")


def main():
    plug_in()
    fuse_vs_wire()
    main_path()


if __name__ == "__main__":
    main()

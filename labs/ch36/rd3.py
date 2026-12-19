"""RD-3 version 2: the numbers every Chapter 36 lab shares.

RD-3 (the 2 m fixed-wing mapping aircraft) was designed piece by piece in earlier
chapters: the wing and airfoil in Chapter 6, the cruise propeller in Chapter 7, the
performance, tail and CG in Chapter 8, the spar in Chapter 9, the pod layout in
Chapter 10 and the battery in Chapter 12. This file gathers them, replaces the
provisional masses with the ones those chapters found (wing 564 g, battery 924 g),
and adds what Chapter 36 needs: the geometry of every surface, the moments of
inertia and the control surfaces.

Axes: x backwards from the wing's leading edge, y to the right, z up (metres).
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch08"))
import flight as F                                   # noqa: E402  (Chapter 8's numbers)

G = 9.80665
RHO0 = 1.225

# ------------------------------------------------------------------ wing (Ch 6, Ch 9)
B = 2.0                     # span, m
C = 0.25                    # chord, m (rectangular: also the mean aerodynamic chord)
S = B * C                   # 0.50 m^2
AR = B * B / S              # 8
ALPHA0 = math.radians(F.RD3_ALPHA0)   # SD7037 zero-lift angle, -3.2 deg
CM_AC = F.RD3_CM_AC                   # -0.080
CLMAX = F.RD3_CLMAX                   # 1.206 (0.9 x the airfoil's 1.34)
CD0 = F.RD3_CD0                       # 0.027
E_OSW = 0.85                          # Oswald factor used since Ch 6

# ------------------------------------------------------------------ tails (Ch 8, Ch 10)
LT = F.RD3_LT               # 0.80 m, wing AC to tail AC
X_TAIL_AC = 0.25 * C + LT   # 0.8625 m
ST = F.RD3_ST               # 0.0703 m^2
BT = F.RD3_BT               # 0.50 m
CT = ST / BT                # 0.141 m
I_TAIL = math.radians(-1.84)          # tail incidence (Ch 8)
Z_TAIL = 0.05               # m, tail plane above the wing plane (ASSUMED, boom mount)
SV = F.RD3_SV               # 0.0375 m^2
HV = 0.20                   # fin height, m (ASSUMED)
CV = SV / HV                # 0.1875 m

# ------------------------------------------------------------------ control surfaces
AIL_Y = (0.50, 0.95)        # aileron from 50 % to 95 % of the half-span (ASSUMED)
AIL_HINGE = 0.75            # hinge at 75 % chord: 25 % chord ailerons
ELEV_HINGE = 0.70           # elevator 30 % of the tail chord (Ch 8)
RUD_HINGE = 0.65            # rudder 35 % of the fin chord (ASSUMED)
# throws (deg): ailerons +-15, elevator +-12 (Lab 36.3: enough to reach the stall at the
# forward CG, not much more), rudder +-20
THROWS = dict(ail=15.0, elev=12.0, rud=20.0)
FLAP_EFF = 0.5 / 0.66       # real/ideal flap effectiveness: Ch 8's tau against thin-airfoil

# ------------------------------------------------------------------ mass budget v2
# (name, kg, x m behind the wing's leading edge, y m, z m, length along x of a rod)
PARTS = [
    ("motor, propeller, mount", 0.200, -0.420, 0.0, 0.00, 0.0),
    ("ESC", 0.050, -0.300, 0.0, 0.00, 0.0),
    ("autopilot, GNSS, radio", 0.120, -0.115, 0.0, 0.03, 0.0),     # Ch 10
    ("mapping camera", 0.270, 0.050, 0.0, -0.06, 0.0),             # ASSUMED (Ch 8)
    ("fuselage pod", 0.550, -0.080, 0.0, -0.02, 0.75),
    ("wing (Ch 9)", 0.564, 0.110, 0.0, 0.00, 0.0),                 # spread over the span
    ("wing servos", 0.040, 0.150, 0.0, 0.00, 0.0),
    ("tail boom", 0.100, 0.600, 0.0, 0.03, 0.70),
    ("horizontal tail + servo", 0.120, 0.890, 0.0, Z_TAIL, 0.0),
    ("vertical tail + servo", 0.080, 0.900, 0.0, 0.12, 0.0),
    ("wiring, skid, pitot", 0.170, 0.000, 0.0, 0.00, 0.0),
]
BATTERY = ("battery: 3 x 4S1P P45B (Ch 12)", 0.924)
BATTERY_L = 0.070           # each pack 4 cells of 21700 in a 2 x 2 block: 42 x 42 x 70 mm
CG_NOM, CG_FWD, CG_AFT = 0.076, 0.064, 0.089    # R36 (m behind the leading edge)
MASS_DESIGN = 3.5           # kg: the mass Chapters 6 to 12 designed for (kept as the limit)


def mass_empty():
    return sum(p[1] for p in PARTS)


def mass():
    return mass_empty() + BATTERY[1]


def battery_x(cg=CG_NOM, parts=PARTS):
    m = sum(p[1] for p in parts) + BATTERY[1]
    return (cg * m - sum(p[1] * p[2] for p in parts)) / BATTERY[1]


def inertia(xb=None, cg=CG_NOM):
    """Ixx, Iyy, Izz (kg m^2) about the CG. The wing is a uniform bar along y; rods along x
    add m L^2 / 12; everything else is a point mass."""
    xb = battery_x(cg) if xb is None else xb
    items = PARTS + [(BATTERY[0], BATTERY[1], xb, 0.0, 0.0, 0.0)]
    ixx = iyy = izz = 0.0
    for name, m, x, y, z, L in items:
        dx, dz = x - cg, z
        if name.startswith("wing ("):
            ixx += m * B * B / 12 + m * dz * dz
            izz += m * B * B / 12 + m * dx * dx
            iyy += m * C * C / 12 + m * (dx * dx + dz * dz)
            continue
        rod = m * L * L / 12
        ixx += m * (y * y + dz * dz)
        iyy += m * (dx * dx + dz * dz) + rod
        izz += m * (dx * dx + y * y) + rod
    return ixx, iyy, izz


def cl(v, m=None, rho=RHO0):
    m = mass() if m is None else m
    return 2 * m * G / (rho * v * v * S)


def cd(cl_, cd0=CD0, e=E_OSW):
    return cd0 + cl_ * cl_ / (math.pi * AR * e)


def v_stall(m=None, rho=RHO0, clmax=CLMAX):
    m = mass() if m is None else m
    return math.sqrt(2 * m * G / (rho * S * clmax))


if __name__ == "__main__":
    print(f"mass empty {mass_empty():.3f} kg, take-off {mass():.3f} kg "
          f"(designed for {MASS_DESIGN} kg)")
    print(f"battery centre for the nominal CG: {battery_x() * 1000:+.0f} mm")
    print("Ixx, Iyy, Izz:", [round(i, 4) for i in inertia()])
    print(f"stall {v_stall():.2f} m/s; CL at 16 m/s {cl(16):.3f}")

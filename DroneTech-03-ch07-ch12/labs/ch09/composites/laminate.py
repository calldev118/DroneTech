"""Carbon fibre in epoxy: rule of mixtures, off-axis stiffness and laminates (Section 9.4).

Fibre:  T300-class standard-modulus carbon: Ef = 230 GPa (along), 15 GPa (across), 3530 MPa,
        1760 kg/m^3 (maker's data sheet)
Matrix: epoxy, Em = 3.0 GPa, nu 0.35, 1150 kg/m^3
Ply:    E1 by the rule of mixtures; E2 by Halpin-Tsai (xi = 2); G12 = 4.5 GPa, nu12 = 0.30 typical.
Laminate: classical lamination theory, in-plane stiffness only (symmetric lay-ups).

Run:  python labs/ch09/composites/laminate.py
"""
import math

import numpy as np

EF1, EF2, RHO_F = 230e9, 15e9, 1760
EM, RHO_M = 3.0e9, 1150
G12, NU12 = 4.5e9, 0.30


def ply(vf=0.60):
    E1 = vf * EF1 + (1 - vf) * EM
    xi = 2.0
    eta = (EF2 / EM - 1) / (EF2 / EM + xi)
    E2 = EM * (1 + xi * eta * vf) / (1 - eta * vf)
    rho = vf * RHO_F + (1 - vf) * RHO_M
    return E1, E2, rho


def Q(E1, E2, G=G12, nu12=NU12):
    nu21 = nu12 * E2 / E1
    d = 1 - nu12 * nu21
    return np.array([[E1 / d, nu12 * E2 / d, 0], [nu12 * E2 / d, E2 / d, 0], [0, 0, G]])


def Qbar(Qm, theta_deg):
    c, s = math.cos(math.radians(theta_deg)), math.sin(math.radians(theta_deg))
    T = np.array([[c * c, s * s, 2 * c * s], [s * s, c * c, -2 * c * s], [-c * s, c * s, c * c - s * s]])
    R = np.diag([1, 1, 2])
    return np.linalg.inv(T) @ Qm @ R @ T @ np.linalg.inv(R)


def laminate_Ex(angles, Qm, load_deg=0.0):
    """Effective modulus along load_deg of a laminate of equal-thickness plies."""
    A = sum(Qbar(Qm, a - load_deg) for a in angles) / len(angles)
    a = np.linalg.inv(A)
    return 1 / a[0, 0]


def off_axis(E1, E2, theta_deg, G=G12, nu12=NU12):
    c, s = math.cos(math.radians(theta_deg)), math.sin(math.radians(theta_deg))
    return 1 / (c ** 4 / E1 + (1 / G - 2 * nu12 / E1) * s * s * c * c + s ** 4 / E2)


LAYUPS = {
    "UD [0]": [0],
    "cross-ply [0/90]s": [0, 90, 90, 0],
    "quasi-isotropic [0/45/-45/90]s": [0, 45, -45, 90, 90, -45, 45, 0],
    "angle-ply [+45/-45]s": [45, -45, -45, 45],
}


def main():
    E1, E2, rho = ply()
    print(f"Ply at Vf = 60 %: E1 = {E1 / 1e9:.1f} GPa (rule of mixtures), E2 = {E2 / 1e9:.2f} GPa (Halpin-Tsai),"
          f" density {rho:.0f} kg/m^3")
    print(f"  E1 / E2 = {E1 / E2:.0f}: a ply is {E1 / E2:.0f} times stiffer along its fibres than across")
    print(f"  fibre strength 3530 MPa x 0.6 = {3530 * 0.6:.0f} MPa ideal ply strength (real UD ~1500)")
    print("\nOff-axis modulus of one UD ply:")
    for t in (0, 5, 10, 15, 30, 45, 60, 90):
        print(f"  {t:2d} deg: {off_axis(E1, E2, t) / 1e9:6.1f} GPa")
    Qm = Q(E1, E2)
    print("\nLaminates (equal ply thicknesses), modulus vs load direction:")
    print(f"  {'lay-up':32s}" + "".join(f"{t:>8d}" for t in (0, 15, 30, 45, 60, 90)))
    for name, ang in LAYUPS.items():
        vals = [laminate_Ex(ang, Qm, t) / 1e9 for t in (0, 15, 30, 45, 60, 90)]
        print(f"  {name:32s}" + "".join(f"{v:8.1f}" for v in vals))
    al = 68.9e9 / 2700
    qi = laminate_Ex(LAYUPS["quasi-isotropic [0/45/-45/90]s"], Qm)
    print(f"\nSpecific stiffness: quasi-isotropic CF {qi / rho / 1e6:.1f}, aluminium {al / 1e6:.1f} MJ/kg"
          f" -> only {qi / rho / al:.1f} x better; UD along the fibres {E1 / rho / al:.1f} x")


if __name__ == "__main__":
    main()

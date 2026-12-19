"""RD-3 wing spar: bending moment, spar options and wing mass (Sections 9.2, 9.5; WE 9.7, 9.8).

Loads (R38): limit load factor +4, ultimate = 1.5 x limit = +6. Each half-wing carries half the
lift. The lift along the span follows Schrenk's approximation: the average of a uniform
(rectangular) and an elliptical distribution. Weight relief from the wing's own mass is
ignored (conservative). The half-wing is a cantilever from the root.

Spar options must fit inside the SD7037's depth: 9.2 % of 250 mm = 23 mm.

Run:  python labs/ch09/structures/spar.py
"""
import math
import sys
import pathlib

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import materials as M  # noqa: E402

SEMI = M.RD3_SPAN / 2          # 1.0 m
N_PTS = 401


def lift_distribution(n):
    """Lift per metre along the half-span y in [0, SEMI] for load factor n (Schrenk)."""
    y = np.linspace(0, SEMI, N_PTS)
    L_half = n * M.RD3_W / 2
    w_rect = np.full_like(y, L_half / SEMI)
    w_ell = 4 * L_half / (math.pi * SEMI) * np.sqrt(np.clip(1 - (y / SEMI) ** 2, 0, None))
    return y, 0.5 * (w_rect + w_ell)


def shear_moment(y, w):
    """Shear force and bending moment from the tip inwards."""
    dy = y[1] - y[0]
    V = np.zeros_like(y)
    Mb = np.zeros_like(y)
    for i in range(len(y) - 2, -1, -1):
        V[i] = V[i + 1] + 0.5 * (w[i] + w[i + 1]) * dy
        Mb[i] = Mb[i + 1] + 0.5 * (V[i] + V[i + 1]) * dy
    return V, Mb


def tip_deflection(y, Mb, EI):
    """Integrate curvature M/EI twice from the clamped root."""
    dy = y[1] - y[0]
    kappa = Mb / EI
    slope = np.concatenate([[0], np.cumsum(0.5 * (kappa[1:] + kappa[:-1]) * dy)])
    defl = np.concatenate([[0], np.cumsum(0.5 * (slope[1:] + slope[:-1]) * dy)])
    return defl


def options():
    """(name, EI N m^2, area-weighted mass kg/m, bending stress per N m, allowable MPa)."""
    out = []
    E = M.props("CF/epoxy tube, roll-wrapped")["E"]
    for do, di in ((14, 12), (16, 14), (18, 16)):
        a, b = do / 1000, di / 1000
        I = math.pi / 64 * (a ** 4 - b ** 4)
        A = math.pi / 4 * (a * a - b * b)
        out.append((f"CF tube {do} x {di} mm", E * I, A * 1550, (a / 2) / I, 800 * 0.6))
    # pultruded caps w x t at depth h between cap centres, plus a 3 mm balsa web
    Ec = M.props("CF/epoxy, pultruded rod (UD)")["E"]
    for w, t in ((6, 1.0), (10, 1.0), (10, 1.5)):
        h = 0.020
        A = w * t * 1e-6
        I = 2 * (A * (h / 2) ** 2 + (w / 1000) * (t / 1000) ** 3 / 12)
        web = 0.003 * (h - t / 1000) * 160
        out.append((f"CF caps {w} x {t:g} mm + balsa web", Ec * I, 2 * A * 1600 + web,
                    (h / 2 + t / 2000) / I, 1500 * 0.6 * 0.7))
    E = M.props("Aluminium 6061-T6")["E"]
    a, b = 0.016, 0.014
    I = math.pi / 64 * (a ** 4 - b ** 4)
    out.append(("Al 6061 tube 16 x 1 mm", E * I, math.pi / 4 * (a * a - b * b) * 2700, (a / 2) / I, 276))
    return out


def main():
    for n in (1.0, M.RD3_N_LIMIT, M.RD3_N_ULT):
        y, w = lift_distribution(n)
        V, Mb = shear_moment(y, w)
        print(f"n = {n:3.0f}: half-wing lift {n * M.RD3_W / 2:6.1f} N, root shear {V[0]:6.1f} N,"
              f" root moment {Mb[0]:6.2f} N m")
    y, w = lift_distribution(M.RD3_N_ULT)
    V, Mu = shear_moment(y, w)
    y, w = lift_distribution(M.RD3_N_LIMIT)
    _, Ml = shear_moment(y, w)
    y1, w1 = lift_distribution(1.0)
    _, M1 = shear_moment(y1, w1)
    Lh = M.RD3_N_ULT * M.RD3_W / 2
    print(f"check: uniform lift gives {Lh * SEMI / 2:.2f} N m, elliptic {Lh * 4 * SEMI / (3 * math.pi):.2f} N m\n")

    print(f"{'spar (both halves, 2 m)':34s} {'EI':>6s} {'mass g':>7s} {'stress':>7s} {'allow':>6s} {'RF':>5s}"
          f" {'tip 1g':>7s} {'tip 4g':>7s}")
    for name, EI, mpm, s_per_M, allow in options():
        sigma = Mu[0] * s_per_M / 1e6
        tip1 = tip_deflection(y1, M1, EI)[-1]
        tip4 = tip_deflection(y, Ml, EI)[-1]
        print(f"{name:34s} {EI:6.0f} {mpm * M.RD3_SPAN * 1000:7.0f} {sigma:7.0f} {allow:6.0f} {allow / sigma:5.2f}"
              f" {tip1 * 1000:6.0f}mm {tip4 * 1000:6.0f}mm")
    print("(stress at the root under the ULTIMATE load n = 6; allowables include knock-downs:"
          " tubes 0.6, caps 0.6 x 0.7 for compression; RF = reserve factor, must be >= 1)")

    # RD-3 wing mass estimate for a foam-core, glass-skinned wing with the chosen spar
    area = M.RD3_SPAN * M.RD3_CHORD
    core = 0.68 * M.RD3_DEPTH * M.RD3_CHORD * M.RD3_SPAN * 30          # XPS 30 kg/m^3
    wetted = 2 * area * 1.02
    skin = wetted * (0.080 + 0.060)                                    # 80 g/m^2 glass + resin
    spar = [o for o in options() if o[0].startswith("CF caps 10 x 1 ")][0][2] * M.RD3_SPAN
    joiner = math.pi / 4 * 0.012 ** 2 * 0.30 * 1600                     # 12 mm rod, 300 mm
    finish = 0.050                                                     # hinges, tape, servo bays
    total = core + skin + spar + joiner + finish
    print(f"\nRD-3 wing mass estimate ({area:.2f} m^2): core {core * 1000:.0f} g, skins {skin * 1000:.0f} g,"
          f" spar {spar * 1000:.0f} g, joiner {joiner * 1000:.0f} g, finish {finish * 1000:.0f} g"
          f" = {total * 1000:.0f} g (budget {M.RD3_WING_BUDGET * 1000:.0f} g)")
    # shear web at the root, ultimate: the web carries the shear force between the caps
    h_web = 0.018
    for name, t, tau_allow in (("balsa 3 mm, grain vertical", 0.003, 2.1e6), ("birch ply 1.5 mm", 0.0015, 8.0e6)):
        tau = V[0] / (t * h_web)
        print(f"web {name:28s}: shear {tau / 1e6:4.1f} MPa vs {tau_allow / 1e6:.1f} MPa -> RF {tau_allow / tau:.2f}")
    # joiner stress at ultimate
    I = math.pi * 0.012 ** 4 / 64
    print(f"12 mm CF rod joiner at the root, ultimate: {Mu[0] * 0.006 / I / 1e6:.0f} MPa"
          f" (UD rod allowable 1500 x 0.6 = 900 MPa)")


if __name__ == "__main__":
    main()

"""RD-3's wing: lift, stall, glide, drag polar and induced drag (Sections 6.4, 6.5, 6.8).

    python3 wing.py

Worked examples 6.5 (four forces and the glide), 6.6 (lift coefficient and stall
speed), 6.7 (the drag polar) and 6.10 (induced drag and the finite wing).
Prandtl's lifting-line theory is solved with a Fourier series to compare a
rectangular, a tapered and an elliptical wing of the same span and area.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import aero  # noqa: E402

CL_MAX_2D = 1.34             # SD7037 at Re 274,000 (labs/ch06/xfoil/compare3.py)
A0_2D = math.degrees(0.107)  # SD7037 lift slope per radian (0.107 per degree)
ALPHA0_2D = -3.2             # SD7037 zero-lift angle, degrees
ALPHA_CR_2D = 0.5            # SD7037 angle for Cl 0.438 at Re 274,000 (XFOIL polar, Worked example 6.8)

# Zero-lift drag build-up, referred to the wing area (estimates for a 2 m mapper)
CD0_PARTS = [("wing profile (from XFOIL, plus 8 % for build quality)", 0.0080),
             ("fuselage", 0.0090),
             ("tail surfaces", 0.0030),
             ("camera window, antennas, landing skid", 0.0045),
             ("interference, gaps, cooling", 0.0025)]


def k_induced(e=aero.RD3_E, ar=aero.RD3_AR):
    return 1 / (math.pi * e * ar)


def cd_polar(cl, cd0=aero.RD3_CD0, e=aero.RD3_E):
    return cd0 + k_induced(e) * cl ** 2


def best_ld(cd0=aero.RD3_CD0, e=aero.RD3_E):
    k = k_induced(e)
    cl = math.sqrt(cd0 / k)
    return cl, 1 / (2 * math.sqrt(k * cd0))


def speed_for_cl(cl, rho=aero.RHO0):
    return math.sqrt(2 * aero.rd3_weight() / (rho * aero.RD3_AREA * cl))


def lifting_line(chord_fn, span=aero.RD3_SPAN, a0=A0_2D, n=40):
    """Prandtl's lifting line for an untwisted wing at 1 rad of (alpha - alpha0).
    chord_fn(y) gives the chord at spanwise position y (-b/2..b/2).
    Returns CL per radian, span efficiency e, and the spanwise lift distribution."""
    th = np.arange(1, n + 1) * (np.pi / 2) / n       # collocation on one half-span (symmetric)
    y = -0.5 * span * np.cos(th)
    c = np.array([chord_fn(v) for v in y])
    nn = np.arange(1, 2 * n, 2)[:n]                  # odd terms (symmetric wing)
    M = np.zeros((n, n))
    for i in range(n):
        M[i] = (np.sin(nn * th[i]) * (4 * span / (a0 * c[i]) + nn / np.sin(th[i])))
    A = np.linalg.solve(M, np.ones(n))               # alpha - alpha0 = 1 rad
    ys = np.linspace(-0.5 * span, 0.5 * span, 2001)
    area = np.trapezoid([chord_fn(v) for v in ys], ys)
    ar = span ** 2 / area
    cl = math.pi * ar * A[0]
    delta = sum(nn[k] * (A[k] / A[0]) ** 2 for k in range(1, n))
    e = 1 / (1 + delta)
    yy = np.linspace(-0.5 * span, 0.5 * span, 201)
    tt = np.arccos(-2 * yy / span)
    gamma = 2 * span * np.array([np.sum(A * np.sin(nn * t)) for t in tt])   # per unit V, alpha
    return {"cl_per_rad": cl, "e": e, "ar": ar, "area": area, "y": yy, "lift": gamma}


def planforms(span=aero.RD3_SPAN, area=aero.RD3_AREA, taper=0.45):
    cm = area / span
    cr = 2 * area / (span * (1 + taper))
    ce = 4 * area / (math.pi * span)
    return {"rectangular": lambda y: cm,
            f"tapered (tip/root {taper})": lambda y: cr * (1 - (1 - taper) * abs(2 * y / span)),
            "elliptical": lambda y: ce * math.sqrt(max(1 - (2 * y / span) ** 2, 1e-9))}


def main():
    w, s, v = aero.rd3_weight(), aero.RD3_AREA, aero.RD3_V_CRUISE
    q = 0.5 * aero.RHO0 * v ** 2
    cl = aero.rd3_cl(v)
    cd = cd_polar(cl)
    print(f"RD-3: W {w:.2f} N, S {s} m^2, AR {aero.RD3_AR:.0f}, cruise {v} m/s, q {q:.1f} Pa")
    print(f"WE 6.5  lift = weight = {w:.2f} N; at L/D {cl / cd:.1f} drag = thrust = "
          f"{w * cd / cl:.2f} N; power to the air {w * cd / cl * v:.1f} W")
    ld = cl / cd
    h = 120.0
    g_ang = math.atan(1 / ld)
    print(f"        glide from {h:.0f} m: {h * ld:.0f} m over the ground, angle "
          f"{math.degrees(g_ang):.2f} deg, sink {v * math.sin(g_ang):.2f} m/s, "
          f"{h / (v * math.sin(g_ang)):.0f} s")

    cl3 = 0.9 * CL_MAX_2D
    print(f"\nWE 6.6  cruise CL {cl:.3f}; wing CLmax about 0.9 x {CL_MAX_2D} = {cl3:.2f}")
    for name, sig in (("sea level, ISA", 1.0), ("R4 corner (1,000 m, 40 C)", 0.816),
                      ("Leh, summer", 0.625)):
        vs = aero.rd3_stall_speed(cl3, aero.RHO0 * sig)
        print(f"        stall {name:26s}: true airspeed {vs:5.2f} m/s, indicated "
              f"{vs * math.sqrt(sig):.2f} m/s")

    print("\nWE 6.7  zero-lift drag build-up (referred to the wing area):")
    for n_, c_ in CD0_PARTS:
        print(f"          {n_:52s} {c_:.4f}")
    print(f"          {'total CD0':52s} {sum(c for _, c in CD0_PARTS):.4f}")
    k = k_induced()
    clb, ldb = best_ld()
    print(f"        k = 1 / (pi e AR) = {k:.4f}; at cruise CD = {cd:.4f}, L/D {ld:.1f} "
          f"(induced {k * cl ** 2 / cd * 100:.0f} % of drag)")
    print(f"        best L/D {ldb:.1f} at CL {clb:.2f}, speed {speed_for_cl(clb):.1f} m/s")
    for vv in (11.0, 13.0, 20.0, 25.0):
        c_ = aero.rd3_cl(vv)
        d_ = cd_polar(c_)
        print(f"        {vv:4.0f} m/s: CL {c_:.2f}, CD {d_:.4f}, L/D {c_ / d_:5.1f}, "
              f"induced {k * c_ ** 2 / d_ * 100:3.0f} % of drag")

    print("\nWE 6.10 lifting line, same span (2 m) and area (0.5 m^2), SD7037 slope:")
    for name, fn in planforms().items():
        r = lifting_line(fn)
        print(f"        {name:24s}: CL slope {r['cl_per_rad']:.3f}/rad "
              f"({math.radians(r['cl_per_rad']):.4f}/deg), span efficiency e = {r['e']:.3f}")
    rect = lifting_line(planforms()["rectangular"])
    a_wing, e_span = rect["cl_per_rad"], rect["e"]
    print(f"        RD-3's rectangular wing: slope {a_wing:.2f}/rad, "
          f"{a_wing / A0_2D * 100:.0f} % of the airfoil's {A0_2D:.2f}/rad")
    alpha_i = cl / (math.pi * e_span * aero.RD3_AR)
    extra = math.degrees(cl * (1 / a_wing - 1 / A0_2D))
    print(f"        downwash angle at cruise (simple formula): {math.degrees(alpha_i):.2f} deg; the wing "
          f"needs {extra:.1f} deg more than the airfoil:")
    print(f"        alpha {ALPHA_CR_2D + extra:.1f} deg instead of {ALPHA_CR_2D:.1f} deg (XFOIL, 2D)")
    cdi = cl ** 2 / (math.pi * e_span * aero.RD3_AR)
    print(f"        induced drag of the wing alone at cruise: CDi {cdi:.4f} = "
          f"{cdi * q * s:.2f} N (span efficiency {e_span:.3f})")


if __name__ == "__main__":
    main()

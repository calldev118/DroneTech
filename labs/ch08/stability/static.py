"""RD-3's static stability: neutral point, static margin, CG from the parts list,
where the battery must go, the tail load and the elevator needed to trim.

Worked examples 8.8 and 8.9 (Section 8.6). Run: python3 stability/static.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402

SM_TARGET = 0.10          # static margin we design for (fraction of the chord)


def neutral_point():
    """Stick-fixed neutral point, fraction of the chord behind the leading edge."""
    tail = f.RD3_ETA_T * f.RD3_VH * (f.RD3_A_T / cl_alpha()) * (1 - f.RD3_DEDA)
    return f.RD3_H_AC + tail + f.RD3_DH_FUS, tail


def cl_alpha():
    """Lift slope of the whole aircraft (wing + tail), per radian."""
    return f.RD3_A_W + f.RD3_ETA_T * (f.RD3_ST / f.RD3_S) * f.RD3_A_T * (1 - f.RD3_DEDA)


def mass_properties(x_batt):
    """Total mass, CG (m behind the wing leading edge) and pitch inertia Iyy (kg m^2)."""
    parts = f.RD3_PARTS + [("battery", f.RD3_BATTERY, x_batt, 0.0)]
    m = sum(p[1] for p in parts)
    xcg = sum(p[1] * p[2] for p in parts) / m
    iyy = sum(p[1] * ((p[2] - xcg) ** 2 + p[3] ** 2 / 12) for p in parts)
    return m, xcg, iyy


def battery_for_cg(h_cg):
    """Battery position that puts the CG at h_cg (fraction of the chord)."""
    m_rest = sum(p[1] for p in f.RD3_PARTS)
    mom_rest = sum(p[1] * p[2] for p in f.RD3_PARTS)
    m_tot = m_rest + f.RD3_BATTERY
    return (h_cg * f.RD3_C * m_tot - mom_rest) / f.RD3_BATTERY


def trim(v, h_cg, rho=f.RHO0):
    """Wing and tail lift coefficients for level flight at v with the CG at h_cg."""
    q = 0.5 * rho * v ** 2
    cl = f.RD3_W / (q * f.RD3_S)
    st_s = f.RD3_ST / f.RD3_S
    lt_cg = f.RD3_LT - (h_cg - f.RD3_H_AC) * f.RD3_C          # tail arm from the CG
    vh_cg = f.RD3_ST * lt_cg / (f.RD3_S * f.RD3_C)
    h_wb = f.RD3_H_AC + f.RD3_DH_FUS                         # wing + fuselage aerodynamic centre
    a = np.array([[1.0, f.RD3_ETA_T * st_s],
                  [h_cg - h_wb, -f.RD3_ETA_T * vh_cg]])
    b = np.array([cl, -f.RD3_CM_AC])
    cl_w, cl_t = np.linalg.solve(a, b)
    return cl_w, cl_t, q


def tail_angles(cl_w, cl_t):
    """Wing angle of attack, downwash and tail angle (degrees) for the trim lift coefficients."""
    a_w = f.RD3_ALPHA0 + math.degrees(cl_w / f.RD3_A_W)
    eps = f.RD3_DEDA * (a_w - f.RD3_ALPHA0)
    a_t = math.degrees(cl_t / f.RD3_A_T)            # tail angle incl. elevator effect
    return a_w, eps, a_t


def elevator(v, h_cg, i_t):
    """Elevator angle (deg, trailing edge down +) to trim at v with tail incidence i_t."""
    cl_w, cl_t, _ = trim(v, h_cg)
    a_w, eps, a_t_needed = tail_angles(cl_w, cl_t)
    a_t_geo = a_w - eps + i_t
    return (a_t_needed - a_t_geo) / f.RD3_TAU


def main():
    h_n, tail = neutral_point()
    print(f"tail: S_t {f.RD3_ST:.4f} m^2 ({f.RD3_BT:.2f} m x {f.RD3_ST / f.RD3_BT:.3f} m, AR {f.RD3_ART:.2f}),"
          f" arm {f.RD3_LT} m, V_H {f.RD3_VH}; tail lift slope {f.RD3_A_T:.2f}/rad;"
          f" downwash gradient {f.RD3_DEDA:.3f}")
    print(f"whole-aircraft lift slope {cl_alpha():.3f}/rad (wing alone {f.RD3_A_W})")
    print(f"neutral point: {f.RD3_H_AC} + {tail:.4f} (tail) {f.RD3_DH_FUS:+.2f} (fuselage) = {h_n:.4f} of the chord"
          f" = {h_n * f.RD3_C * 1000:.0f} mm behind the leading edge")
    h_cg = h_n - SM_TARGET
    print(f"static margin {SM_TARGET:.0%}: CG at {h_cg:.4f} c = {h_cg * f.RD3_C * 1000:.0f} mm;"
          f" range 5-15 %: {(h_n - 0.15) * f.RD3_C * 1000:.0f} to {(h_n - 0.05) * f.RD3_C * 1000:.0f} mm")
    xb = battery_for_cg(h_cg)
    m, xcg, iyy = mass_properties(xb)
    print(f"parts list: mass {m:.2f} kg; battery centre at x = {xb * 1000:.0f} mm (negative = ahead of the LE);"
          f" CG {xcg * 1000:.1f} mm; Iyy {iyy:.3f} kg m^2 (radius of gyration {math.sqrt(iyy / m):.3f} m)")
    for dx in (-0.05, 0.05):
        _, xc, _ = mass_properties(xb + dx)
        print(f"  battery moved {dx * 1000:+.0f} mm -> CG {xc * 1000:.1f} mm, static margin"
              f" {h_n - xc / f.RD3_C:.3f}")
    # trim at cruise
    cl_w, cl_t, q = trim(16, h_cg)
    l_t = f.RD3_ETA_T * q * f.RD3_ST * cl_t
    a_w, eps, a_t = tail_angles(cl_w, cl_t)
    i_t = a_t - (a_w - eps)                          # incidence for zero elevator at 16 m/s
    print(f"trim at 16 m/s: wing CL {cl_w:.4f} (lift {cl_w * q * f.RD3_S:.2f} N), tail CL {cl_t:.4f}"
          f" -> tail force {l_t:+.2f} N; wing alpha {a_w:.2f} deg, downwash {eps:.2f} deg,"
          f" tail alpha {a_t:.2f} deg -> tail incidence {i_t:.2f} deg")
    # with the CG at the wing's aerodynamic centre (Chapter 6's estimate)
    cl_w0, cl_t0, _ = trim(16, f.RD3_H_AC)
    print(f"  CG at the aerodynamic centre: tail force {f.RD3_ETA_T * q * f.RD3_ST * cl_t0:+.2f} N (Ch 6: about -2 N)")
    print("elevator to trim (deg, + = trailing edge down):")
    print("  V     " + "  ".join(f"SM {h_n - h:4.2f}" for h in (h_n - 0.20, h_n - 0.10, h_n - 0.05, h_n)))
    for v in (12.5, 14, 16, 20, 25):
        row = [elevator(v, h, i_t) for h in (h_n - 0.20, h_n - 0.10, h_n - 0.05, h_n)]
        print(f"  {v:4.1f} " + "  ".join(f"{e:+7.2f}" for e in row))
    # control power: elevator needed for a 2 g pull-up is a later exercise; directional stability:
    a_v = f.tail_slope(1.5)
    print(f"vertical tail: S_v {f.RD3_SV:.4f} m^2, V_V {f.RD3_VV}; weathercock stiffness"
          f" Cn_beta about {f.RD3_VV * a_v:.3f} per radian (a_v {a_v:.2f}/rad for AR 1.5)")


if __name__ == "__main__":
    main()

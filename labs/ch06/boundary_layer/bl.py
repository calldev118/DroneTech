"""The boundary layer (Section 6.3, Worked example 6.4).

    python3 bl.py

1. Solves the Blasius equation f''' + f f'' / 2 = 0 for the laminar velocity
   profile next to a flat plate, and compares it with the 1/7-power turbulent one.
2. Thickness and skin friction of RD-3's wing, laminar against turbulent.
3. The ceiling-fan blade: how slowly the air moves where the dust sits.
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import aero  # noqa: E402


def blasius(eta_max=8.0, n=400):
    """Return eta, u/U (= f') of the Blasius profile, found by shooting on f''(0)."""
    def rhs(_, y):
        f, fp, fpp = y
        return [fp, fpp, -0.5 * f * fpp]

    def miss(s):
        sol = solve_ivp(rhs, (0, eta_max), [0, 0, s], rtol=1e-9, atol=1e-11)
        return sol.y[1, -1] - 1.0

    s = brentq(miss, 0.1, 1.0)                   # f''(0) = 0.33206
    eta = np.linspace(0, eta_max, n)
    sol = solve_ivp(rhs, (0, eta_max), [0, 0, s], t_eval=eta, rtol=1e-9, atol=1e-11)
    return eta, sol.y[1], s


def delta_lam(x, re_x):
    return 4.91 * x / math.sqrt(re_x)


def delta_turb(x, re_x):
    return 0.37 * x / re_x ** 0.2


def cf_lam(re_l):
    """Average skin-friction coefficient over a laminar plate of length L."""
    return 1.328 / math.sqrt(re_l)


def cf_turb(re_l):
    return 0.074 / re_l ** 0.2


def main():
    eta, u, s = blasius()
    e99 = float(np.interp(0.99, u, eta))
    print(f"1. Blasius: f''(0) = {s:.5f}; u reaches 99 % of U at eta = {e99:.2f}")

    v, c, nu = aero.RD3_V_CRUISE, aero.RD3_CHORD, aero.nu_air(15)
    re = v * c / nu
    print(f"\n2. RD-3's wing: V {v} m/s, chord {c} m, Re {re:,.0f}")
    for x in (0.025, 0.10, 0.25):
        rx = v * x / nu
        print(f"   x = {x * 1000:3.0f} mm: Re_x {rx:8,.0f}; laminar thickness "
              f"{delta_lam(x, rx) * 1000:.2f} mm, turbulent {delta_turb(x, rx) * 1000:.2f} mm")
    q = 0.5 * aero.RHO0 * v ** 2
    s_wet = 2 * aero.RD3_AREA                    # top and bottom surfaces
    cl_, ct_ = cf_lam(re), cf_turb(re)
    d_total = aero.rd3_weight() / aero.RD3_LD_CH1
    print(f"   average Cf: laminar {cl_:.5f}, turbulent {ct_:.5f} ({ct_ / cl_:.1f} times)")
    print(f"   friction drag of the wing (both faces, {s_wet:.1f} m^2, q {q:.1f} Pa): "
          f"laminar {q * s_wet * cl_:.2f} N, turbulent {q * s_wet * ct_:.2f} N")
    print(f"   whole aircraft drag at L/D {aero.RD3_LD_CH1:.0f}: {d_total:.2f} N")
    print(f"   transition on a smooth flat plate starts near Re_x = 500,000, x = "
          f"{5e5 * nu / v * 1000:.0f} mm: beyond RD-3's chord")

    rpm, r_tip, x, y = 350, 0.6, 0.05, 20e-6
    ut = 2 * math.pi * rpm / 60 * r_tip
    rx = ut * x / nu
    eta_y = y * math.sqrt(ut / (nu * x))
    uy = float(np.interp(eta_y, eta, u)) * ut
    print(f"\n3. Ceiling fan, 1,200 mm sweep at {rpm} rpm: tip speed {ut:.1f} m/s")
    print(f"   {x * 1000:.0f} mm behind the leading edge: boundary layer "
          f"{delta_lam(x, rx) * 1000:.2f} mm thick")
    print(f"   at {y * 1e6:.0f} um from the surface (a dust grain) the air moves at "
          f"{uy:.2f} m/s relative to the blade ({uy / ut * 100:.1f} % of the blade speed)")


if __name__ == "__main__":
    main()

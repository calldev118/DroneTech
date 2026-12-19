"""RD-3's longitudinal dynamic stability: the short-period and phugoid modes from
the linearised equations of motion, how they change as the CG moves aft, and the
response to a disturbance.

Worked example 8.10 (Section 8.5). Run: python3 stability/dynamic.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402
import static as st  # noqa: E402


def derivatives(u0=16.0, sm=st.SM_TARGET, rho=f.RHO0):
    """Non-dimensional derivatives of RD-3 (stability axes, level flight)."""
    cl0 = f.rd3_cl(u0, rho)
    cd0 = f.rd3_cd(cl0)
    cla = st.cl_alpha()
    k_t = f.RD3_ETA_T * f.RD3_A_T * f.RD3_VH * (f.RD3_LT / f.RD3_C)
    return dict(cl0=cl0, cd0=cd0, cla=cla, cda=2 * f.RD3_K * cl0 * cla,
                cma=-cla * sm,                       # C_m_alpha = -C_L_alpha x static margin
                cmq=-2.2 * k_t,                      # tail, plus 10 % for wing and fuselage
                cmad=-2 * k_t * f.RD3_DEDA)          # lag of the downwash at the tail


def a_matrix(u0=16.0, sm=st.SM_TARGET, rho=f.RHO0, iyy=None):
    """State matrix for x = [du, dw, q, dtheta] (Nelson, Flight Stability and Automatic Control)."""
    d = derivatives(u0, sm, rho)
    m = f.RD3_MASS
    if iyy is None:
        iyy = st.mass_properties(st.battery_for_cg(st.neutral_point()[0] - st.SM_TARGET))[2]
    qs = 0.5 * rho * u0 ** 2 * f.RD3_S
    c = f.RD3_C
    xu = -2 * d["cd0"] * qs / (m * u0)               # constant thrust
    xw = -(d["cda"] - d["cl0"]) * qs / (m * u0)
    zu = -2 * d["cl0"] * qs / (m * u0)
    zw = -(d["cla"] + d["cd0"]) * qs / (m * u0)
    mw = d["cma"] * qs * c / (iyy * u0)
    mwd = d["cmad"] * (c / (2 * u0)) * qs * c / (iyy * u0)
    mq = d["cmq"] * (c / (2 * u0)) * qs * c / iyy
    return np.array([[xu, xw, 0.0, -f.G],
                     [zu, zw, u0, 0.0],
                     [mwd * zu, mw + mwd * zw, mq + mwd * u0, 0.0],
                     [0.0, 0.0, 1.0, 0.0]]), dict(xu=xu, zw=zw, mw=mw, mq=mq, mwd=mwd, iyy=iyy)


def modes(a):
    """Eigenvalues sorted: (short period pair or real roots, phugoid pair)."""
    lam = np.linalg.eigvals(a)
    return sorted(lam, key=lambda z: -abs(z))


def describe(z):
    if abs(z.imag) > 1e-6:
        wn = abs(z)
        zeta = -z.real / wn
        return f"{z.real:+.3f} {'+-'} {abs(z.imag):.3f}j: wn {wn:.3f} rad/s, zeta {zeta:.3f}, period {2 * math.pi / abs(z.imag):.2f} s"
    t = math.log(2) / abs(z.real)
    return f"{z.real:+.3f} (real): time to {'halve' if z.real < 0 else 'DOUBLE'} {t:.2f} s"


def simulate(a, x0, t_end, dt=0.002):
    """Linear response from initial state x0 (RK4)."""
    n = int(t_end / dt) + 1
    xs = np.zeros((n, 4))
    x = np.array(x0, float)
    for i in range(n):
        xs[i] = x
        k1 = a @ x
        k2 = a @ (x + 0.5 * dt * k1)
        k3 = a @ (x + 0.5 * dt * k2)
        k4 = a @ (x + dt * k3)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return np.arange(n) * dt, xs


def main():
    u0 = 16.0
    a, dd = a_matrix(u0)
    d = derivatives(u0)
    print(f"RD-3 at {u0} m/s, static margin {st.SM_TARGET:.0%}: CL {d['cl0']:.3f}, CD {d['cd0']:.4f},"
          f" CL_alpha {d['cla']:.2f}, Cm_alpha {d['cma']:.3f}, Cm_q {d['cmq']:.2f}, Cm_alpha_dot {d['cmad']:.2f}"
          f" per radian; Iyy {dd['iyy']:.3f} kg m^2")
    print("A matrix (du, dw, q, dtheta):")
    print(np.array2string(a, precision=4, suppress_small=True))
    lam = modes(a)
    print("short period:", describe(lam[0]))
    print("phugoid:     ", describe(lam[2]))
    # textbook approximations
    ld = d["cl0"] / d["cd0"]
    print(f"approximations: phugoid wn = sqrt(2) g/u0 = {math.sqrt(2) * f.G / u0:.3f} rad/s"
          f" (period {2 * math.pi * u0 / (math.sqrt(2) * f.G):.2f} s), zeta = 1/(sqrt(2) L/D) = {1 / (math.sqrt(2) * ld):.3f};"
          f" short period wn = sqrt(Z_a M_q / u0 - M_a) ="
          f" {math.sqrt(dd['zw'] * dd['mq'] - dd['mw'] * u0):.2f} rad/s")
    print("\nCG moving aft:")
    for sm in (0.20, 0.10, 0.05, 0.02, 0.0, -0.05, -0.10):
        lam = [z for z in modes(a_matrix(u0, sm)[0]) if z.imag >= 0]   # one of each pair
        print(f"  SM {sm:+.2f}: " + "; ".join(describe(z) if abs(z) > 1e-6 else "0 (neutral)"
                                             for z in lam))
    # responses: a 2 m/s upward gust (angle of attack disturbance) and a 2 m/s speed disturbance
    t, xs = simulate(a, [0, 2.0, 0, 0], 3.0)        # +w: air arrives from below
    peak = np.degrees(np.max(np.abs(xs[:, 2])))
    print(f"\n2 m/s upward gust (alpha +{math.degrees(2 / u0):.1f} deg): peak pitch rate {peak:.1f} deg/s;"
          f" alpha back within 10 % after {t[np.argmax(np.abs(xs[:, 1]) < 0.2)]:.2f} s")
    t, xs = simulate(a, [2.0, 0, 0, 0], 60.0)
    i = np.argmax(xs[:, 0] < 0)
    print(f"2 m/s speed disturbance: speed swings for {t[-1]:.0f} s, after 30 s still"
          f" {np.max(np.abs(xs[t > 30, 0])):.2f} m/s; first speed zero-crossing {t[i]:.2f} s")


if __name__ == "__main__":
    main()

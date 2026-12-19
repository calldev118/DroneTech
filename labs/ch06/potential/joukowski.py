"""Ideal (inviscid) flow round an airfoil, exactly, by the Joukowski transform.

    python3 joukowski.py

The flow round a spinning cylinder is known exactly. The Joukowski map
z = zeta + a^2 / zeta bends a circle into an airfoil shape, and carries the
flow with it. Choosing the circulation so that the flow leaves the sharp
trailing edge smoothly (the Kutta condition) gives the lift.

Used for:
  * streamlines round a lifting airfoil (Figure 6.x),
  * the "equal transit time" test: release a line of air particles in front
    of the wing and see where they are later (Section 6.1),
  * the lift coefficient 2 pi sin(alpha + beta) against thin-airfoil theory.
"""
import cmath
import math

import numpy as np

A = 1.0                      # map constant; the chord comes out close to 4a
EPS, DEL = 0.10, 0.06        # circle centre offset: thickness and camber


def geometry(eps=EPS, dl=DEL, a=A):
    mu = complex(-eps * a, dl * a)               # circle centre in the zeta plane
    r = abs(a - mu)                              # circle passes through zeta = a (the cusp)
    beta = math.asin(mu.imag / r)                # angle of the zero-lift direction
    return mu, r, beta


def to_z(zeta, a=A):
    return zeta + a * a / zeta


def shape(n=400, **kw):
    mu, r, _ = geometry(**kw)
    th = np.linspace(0, 2 * np.pi, n)
    z = to_z(mu + r * np.exp(1j * th))
    return z.real, z.imag


def chord_info(**kw):
    x, y = shape(2000, **kw)
    le, te = x.min(), x.max()
    return le, te, te - le


def circulation(alpha, u=1.0, **kw):
    """Kutta condition: Gamma = 4 pi U R sin(alpha + beta) (clockwise positive)."""
    _, r, beta = geometry(**kw)
    return 4 * math.pi * u * r * math.sin(alpha + beta)


def dw_dzeta(zeta, alpha, u=1.0, **kw):
    """Complex velocity in the circle plane: uniform flow + doublet + vortex."""
    mu, r, _ = geometry(**kw)
    g = circulation(alpha, u, **kw)
    s = zeta - mu
    return u * (np.exp(-1j * alpha) - r * r * np.exp(1j * alpha) / s ** 2) + 1j * g / (2 * np.pi * s)


def velocity_z(zeta, alpha, u=1.0, a=A, **kw):
    """Velocity (u, v) in the airfoil plane at the point that maps from zeta."""
    w = dw_dzeta(zeta, alpha, u, **kw) / (1 - a * a / zeta ** 2)
    return w.real, -w.imag                          # dw/dz = u - i v


def zeta_of_z(z, a=A, **kw):
    """Inverse map, choosing the root outside the circle."""
    mu, r, _ = geometry(**kw)
    root = np.sqrt(z * z - 4 * a * a + 0j)
    z1, z2 = (z + root) / 2, (z - root) / 2
    return np.where(np.abs(z1 - mu) >= np.abs(z2 - mu), z1, z2)


def stream_grid(alpha, nr=160, nt=360, rmax=6.0, **kw):
    """Stream function on a polar grid round the circle, mapped to the airfoil plane."""
    mu, r, _ = geometry(**kw)
    g = circulation(alpha, **kw)
    rr = r * np.geomspace(1.0, rmax, nr)
    th = np.linspace(0, 2 * np.pi, nt)
    R, T = np.meshgrid(rr, th, indexing="ij")
    s = R * np.exp(1j * T)
    w = (s * np.exp(-1j * alpha) + r * r * np.exp(1j * alpha) / s
         + 1j * g / (2 * np.pi) * np.log(s))
    z = to_z(mu + s)
    return z.real, z.imag, w.imag


def track(z0, alpha, t_end, dt=0.002, u=1.0, a=A, **kw):
    """Follow particles starting at points z0 (array) through the flow (RK4 in the zeta
    plane, where the body is a simple circle). Returns z positions at each step."""
    mu, r, _ = geometry(**kw)
    zeta = zeta_of_z(np.asarray(z0, dtype=complex), a, **kw)

    def f(zt):
        dzdt = np.conj(dw_dzeta(zt, alpha, u, **kw) / (1 - a * a / zt ** 2))
        out = dzdt / (1 - a * a / zt ** 2)
        return np.where(np.abs(zt - mu) < r * 1.0005, 0, out)

    steps = int(round(t_end / dt))
    hist = [to_z(zeta, a)]
    for _ in range(steps):
        k1 = f(zeta)
        k2 = f(zeta + 0.5 * dt * k1)
        k3 = f(zeta + 0.5 * dt * k2)
        k4 = f(zeta + dt * k3)
        zeta = zeta + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        hist.append(to_z(zeta, a))
    return np.array(hist)


def mid_camber(**kw):
    """Height of the camber line at mid-chord: halfway between the two surfaces."""
    x, y = shape(4000, **kw)
    le, te, _ = chord_info(**kw)
    xm = 0.5 * (le + te)
    near = np.abs(x - xm) < 0.01 * (te - le)
    return xm, 0.5 * (y[near].max() + y[near].min())


def passes_above(hist, **kw):
    """For each particle track (columns of hist), True if it passes above the airfoil."""
    xm, ym = mid_camber(**kw)
    out = []
    for k in range(hist.shape[1]):
        h = hist[:, k]
        i = int(np.argmax(h.real >= xm))
        out.append(bool(h[i].imag > ym))
    return np.array(out)


def transit_times(alpha, offset=0.05, **kw):
    """Release particles on a vertical line 0.5 chord ahead of the leading edge, just
    above and just below the dividing streamline (+/- offset chords), and time how long
    each takes to reach the x position of the trailing edge (in units of c / U)."""
    le, te, c = chord_info(**kw)
    x0 = le - 0.5 * c
    ys = np.linspace(-0.5 * c, 0.3 * c, 161)
    hist = track(x0 + 1j * ys, alpha, t_end=3.0 * c, dt=0.004, **kw)
    above = passes_above(hist, **kw)
    k = int(np.argmax(above))                     # first particle (from below) going over
    y_div = 0.5 * (ys[k - 1] + ys[k])
    out = {}
    for name, y in (("upper", y_div + offset * c), ("lower", y_div - offset * c)):
        h = track(np.array([x0 + 1j * y]), alpha, t_end=6.0 * c, dt=0.002, **kw)[:, 0]
        idx = int(np.argmax(h.real >= te))
        out[name] = idx * 0.002 / c
    return out, y_div / c


def main():
    mu, r, beta = geometry()
    le, te, c = chord_info()
    x, y = shape(2000)
    print(f"Joukowski airfoil: chord {c:.3f} (a = {A}), thickness about "
          f"{(np.max(y) - np.min(y)) / c * 100:.0f} % of chord (incl. camber); "
          f"zero-lift angle {-math.degrees(beta):.1f} deg")
    for adeg in (0, 4, 8):
        al = math.radians(adeg)
        g = circulation(al)
        cl = 2 * g / (1.0 * c)
        cl_thin = 2 * math.pi * (al + beta)
        print(f"alpha {adeg} deg: circulation {g:.3f}, Cl {cl:.3f} "
              f"(thin-airfoil theory 2 pi (alpha - alpha0) = {cl_thin:.3f})")
    t, ydiv = transit_times(math.radians(5))
    print(f"\nEqual transit test at 5 deg: dividing streamline starts at y = {ydiv:+.3f} c")
    print(f"  0.05 c above it: reaches the trailing edge after {t['upper']:.2f} c/U;"
          f" 0.05 c below it: after {t['lower']:.2f} c/U")


if __name__ == "__main__":
    main()

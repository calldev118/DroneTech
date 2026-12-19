"""Linearisation about hover (book Section 20.6).

The full model has a quaternion (4 numbers for 3 degrees of freedom). For the linear model we
use a 3-number small rotation dtheta instead, so the linear state is 12 + n numbers:
    [p (3), v (3), dtheta (3), w (3), om (n)]
and   d(dx)/dt = A dx + B du   with A = df/dx, B = df/du at the trim point.
The Jacobians are found numerically (central differences) and checked against the
hand-derived hover model in the book (Worked example 20.10).
"""
import numpy as np

from . import model as MD
from rotlib import q_mul, q_conj  # noqa: E402


def rotvec_to_q(th):
    a = np.linalg.norm(th)
    if a < 1e-12:
        return np.array([1.0, 0.5 * th[0], 0.5 * th[1], 0.5 * th[2]]) / np.sqrt(1 + 0.25 * a * a)
    return np.concatenate([[np.cos(a / 2)], np.sin(a / 2) * th / a])


def full_from_reduced(xr, n):
    x = np.zeros(13 + n)
    x[0:6] = xr[0:6]
    x[6:10] = rotvec_to_q(xr[6:9])
    x[10:13] = xr[9:12]
    x[13:] = xr[12:]
    return x


def reduced_from_full(x):
    q = x[6:10] if x[6] >= 0 else -x[6:10]
    s = np.linalg.norm(q[1:])
    th = 2 * np.arctan2(s, q[0]) * q[1:] / s if s > 1e-12 else 2 * q[1:]
    return np.concatenate([x[0:6], th, x[10:13], x[13:]])


def f_reduced(P, xr, u, wind=np.zeros(3)):
    """Reduced-state derivative; the attitude part uses dtheta' = 2 vec(q^-1 q')."""
    x = full_from_reduced(xr, P.n)
    dx = MD.deriv(P, x, u, wind)
    dq = q_mul(q_conj(x[6:10]), dx[6:10])
    return np.concatenate([dx[0:6], 2 * dq[1:], dx[10:13], dx[13:]])


def trim_hover(P, z=-10.0, iters=30):
    """Equal duty that holds a steady hover (rotor speeds and duty consistent)."""
    u = np.full(P.n, MD.RD.U_HOVER)
    w = np.full(P.n, MD.RD.W_HOVER)
    for _ in range(iters):
        x = MD.state0([0, 0, z], P.n, w_rotor=w)
        # Newton step on (vertical acceleration, rotor acceleration) for equal u and w
        def res(uw):
            xx = MD.state0([0, 0, z], P.n, w_rotor=np.full(P.n, uw[1]))
            d = MD.deriv(P, xx, np.full(P.n, uw[0]))
            return np.array([d[5], d[13]])
        uw = np.array([u[0], w[0]])
        J = np.zeros((2, 2))
        for k, h in enumerate((1e-5, 1e-2)):
            e = np.zeros(2)
            e[k] = h
            J[:, k] = (res(uw + e) - res(uw - e)) / (2 * h)
        uw = uw - np.linalg.solve(J, res(uw))
        u, w = np.full(P.n, uw[0]), np.full(P.n, uw[1])
    x = MD.state0([0, 0, z], P.n, w_rotor=w)
    return x, u


def jacobians(P, x0, u0, eps_x=1e-6, eps_u=1e-6):
    xr0 = reduced_from_full(x0)
    nx, nu = len(xr0), len(u0)
    A, B = np.zeros((nx, nx)), np.zeros((nx, nu))
    for k in range(nx):
        h = eps_x * max(1.0, abs(xr0[k]))
        e = np.zeros(nx)
        e[k] = h
        A[:, k] = (f_reduced(P, xr0 + e, u0) - f_reduced(P, xr0 - e, u0)) / (2 * h)
    for k in range(nu):
        e = np.zeros(nu)
        e[k] = eps_u
        B[:, k] = (f_reduced(P, xr0, u0 + e) - f_reduced(P, xr0, u0 - e)) / (2 * eps_u)
    return A, B


STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "p", "q", "r"]


def simulate_linear(A, B, x0r, u0, u_fun, t_end, dt):
    """Integrate the linear model (RK4) for duty u_fun(t); returns times and FULL-size reduced
    states (trim added back)."""
    n = int(round(t_end / dt))
    t = np.arange(n + 1) * dt
    dx = np.zeros(len(x0r))
    out = [x0r + dx]
    for k in range(n):
        du = u_fun(t[k]) - u0
        f = lambda d: A @ d + B @ du   # noqa: E731
        k1 = f(dx)
        k2 = f(dx + 0.5 * dt * k1)
        k3 = f(dx + 0.5 * dt * k2)
        k4 = f(dx + dt * k3)
        dx = dx + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        out.append(x0r + dx)
    return t, np.array(out)

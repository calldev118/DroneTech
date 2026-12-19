"""Minimum-derivative trajectories through waypoints (Section 34.4).

Each axis is planned on its own as M polynomial pieces of degree 2k-1 (k = 4 for snap:
degree 7, eight coefficients a piece), one piece per leg. Piece i runs for T_i seconds;
inside it, time is normalised, tau = t / T_i in [0, 1], which keeps the numbers tame.

    minimise   sum_i  integral_0^T_i ( d^k p_i / dt^k )^2 dt
    subject to p_i(0) = w_i,  p_i(T_i) = w_(i+1)            (pass every waypoint)
               derivatives 1..k-1 zero at the very start and end (rest to rest)
               derivatives 1..k-1 continuous where pieces meet

This is a quadratic cost with linear equality constraints, solved exactly through its
KKT system. With k = 4 the optimum also makes derivatives up to 6 continuous; with
k = 1 (minimum "velocity") it gives straight legs. Mellinger and Kumar (ICRA 2011)
introduced minimum snap for quadrotors; this is the plain form without corridors.
"""
import math

import numpy as np


def _dcoef(n, d, tau):
    """Row of d-th derivative (with respect to tau) of [1, tau, ..., tau^(n-1)]."""
    row = np.zeros(n)
    for i in range(d, n):
        row[i] = math.factorial(i) / math.factorial(i - d) * tau ** (i - d)
    return row


def _cost(n, k):
    """integral_0^1 (d^k p / dtau^k)^2 dtau as a matrix on the coefficients."""
    Q = np.zeros((n, n))
    for i in range(k, n):
        for j in range(k, n):
            ci = math.factorial(i) / math.factorial(i - k)
            cj = math.factorial(j) / math.factorial(j - k)
            Q[i, j] = ci * cj / (i + j - 2 * k + 1)
    return Q


def solve_axis(w, T, k=4):
    """Coefficients (M x n) of the minimum-k trajectory of one axis through w."""
    M, n = len(T), 2 * k
    N = M * n
    H = np.zeros((N, N))
    Qk = _cost(n, k)
    for i, Ti in enumerate(T):
        H[i * n:(i + 1) * n, i * n:(i + 1) * n] = Qk / Ti ** (2 * k - 1)
    A, b = [], []

    def row(i, d, tau, scale=1.0):
        r = np.zeros(N)
        r[i * n:(i + 1) * n] = _dcoef(n, d, tau) * scale
        return r
    for i, Ti in enumerate(T):
        A += [row(i, 0, 0.0), row(i, 0, 1.0)]
        b += [w[i], w[i + 1]]
    for d in range(1, k):
        A.append(row(0, d, 0.0, 1 / T[0] ** d))
        b.append(0.0)
        A.append(row(M - 1, d, 1.0, 1 / T[-1] ** d))
        b.append(0.0)
        for i in range(M - 1):
            A.append(row(i, d, 1.0, 1 / T[i] ** d) - row(i + 1, d, 0.0, 1 / T[i + 1] ** d))
            b.append(0.0)
    A, b = np.array(A), np.array(b)
    m = len(b)
    K = np.block([[2 * H, A.T], [A, np.zeros((m, m))]])
    sol = np.linalg.solve(K, np.concatenate([np.zeros(N), b]))
    return sol[:N].reshape(M, n)


class Trajectory:
    """Piecewise polynomial in 1-3 axes; sample(t, d) gives the d-th time derivative."""

    def __init__(self, wps, T, k=4):
        self.w = np.asarray(wps, float)
        self.T = np.asarray(T, float)
        self.k = k
        self.t0 = np.concatenate([[0.0], np.cumsum(self.T)])
        self.C = [solve_axis(self.w[:, a], self.T, k) for a in range(self.w.shape[1])]

    @property
    def duration(self):
        return float(self.t0[-1])

    def sample(self, t, d=0):
        t = np.atleast_1d(np.asarray(t, float))
        i = np.clip(np.searchsorted(self.t0, t, side="right") - 1, 0, len(self.T) - 1)
        tau = np.clip((t - self.t0[i]) / self.T[i], 0.0, 1.0)
        n = 2 * self.k
        R = np.zeros((len(t), n))                         # d-th derivative rows, all t
        for p in range(d, n):
            R[:, p] = math.factorial(p) / math.factorial(p - d) * tau ** (p - d)
        R /= self.T[i][:, None] ** d
        return np.stack([np.sum(C[i] * R, axis=1) for C in self.C], axis=1)

    def peaks(self, dt=0.05):
        t = np.arange(0.0, self.duration + dt / 2, dt)
        v, a = self.sample(t, 1), self.sample(t, 2)
        j, s = self.sample(t, 3), self.sample(t, 4)
        h = slice(0, 2)                                   # horizontal axes
        return dict(v=float(np.max(np.linalg.norm(v[:, h], axis=1))),
                    a=float(np.max(np.linalg.norm(a[:, h], axis=1))),
                    jerk=float(np.max(np.linalg.norm(j[:, h], axis=1))),
                    snap_int=float(np.sum(np.sum(s[:, h] ** 2, axis=1)) * dt),
                    jerk_int=float(np.sum(np.sum(j[:, h] ** 2, axis=1)) * dt),
                    tilt_deg=float(np.degrees(np.arctan(
                        np.max(np.linalg.norm(a[:, h], axis=1)) / 9.80665))))


def allocate(wps, v=10.0):
    """First guess of each leg's time: its length at speed v (at least 1 s)."""
    d = np.linalg.norm(np.diff(np.asarray(wps, float), axis=0), axis=1)
    return np.maximum(d / v, 1.0)


def fit_limits(wps, T, v_lim, a_lim, k=4):
    """Stretch or shrink all times by one factor so the trajectory just touches the
    speed or the acceleration limit. Speed scales as 1/s, acceleration as 1/s^2."""
    tr = Trajectory(wps, T, k)
    p = tr.peaks()
    s = max(p["v"] / v_lim, math.sqrt(p["a"] / a_lim))
    return Trajectory(wps, np.asarray(T) * s, k)


def stop_and_go(wps, v_lim, a_lim):
    """Straight legs, stopping at every waypoint with a trapezoidal speed profile:
    the slow, safe baseline. Returns the total time."""
    total = 0.0
    for d in np.linalg.norm(np.diff(np.asarray(wps, float), axis=0), axis=1):
        d_ramp = v_lim ** 2 / a_lim                       # accelerate + brake distance
        total += (d / v_lim + v_lim / a_lim) if d >= d_ramp else 2 * math.sqrt(d / a_lim)
    return total


def densify(wps, step=25.0):
    """Add points along each leg, at most `step` apart, so that long legs can cruise
    at a steady speed instead of one bell-shaped speed profile per leg."""
    out = [np.asarray(wps[0], float)]
    for a, b in zip(wps[:-1], wps[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * (j / n) for j in range(1, n + 1)]
    return np.array(out)


def optimise_times(wps, T, v_lim, a_lim, k=4, rounds=12):
    """Shorten the whole flight by moving time between pieces: try each piece's time
    times 0.85 and 1.15 (then smaller steps), keep a change if the flight, refitted
    to the limits, gets shorter. Plain coordinate search; Mellinger and Kumar used a
    gradient method on the same idea."""
    T = np.asarray(T, float).copy()
    best = fit_limits(wps, T, v_lim, a_lim, k)
    T = best.T.copy()
    for r in range(rounds):
        f = 0.15 if r < rounds // 2 else 0.05
        improved = False
        for i in range(len(T)):
            for g in (1 - f, 1 + f):
                T2 = T.copy()
                T2[i] *= g
                tr = fit_limits(wps, T2, v_lim, a_lim, k)
                if tr.duration < best.duration - 1e-3:
                    best, T, improved = tr, tr.T.copy(), True
                    break
        if not improved and f == 0.05:
            break
    return best


def round_corners(wps, c=15.0):
    """Replace each inside waypoint by two points c metres back along the legs on
    either side (at most 40 % of a leg): the trajectory may then cut the corner, as
    ArduPilot's S-curves do inside their corner radius. c = 0 keeps the waypoints."""
    w = np.asarray(wps, float)
    if c <= 0:
        return w
    out = [w[0]]
    for i in range(1, len(w) - 1):
        a, b, n = w[i - 1], w[i], w[i + 1]
        ca = min(c, 0.4 * np.linalg.norm(b - a))
        cb = min(c, 0.4 * np.linalg.norm(n - b))
        out += [b + (a - b) * ca / np.linalg.norm(b - a),
                b + (n - b) * cb / np.linalg.norm(n - b)]
    out.append(w[-1])
    return np.array(out)


def corner_miss(tr, wps, dt=0.05):
    """Closest horizontal approach of the trajectory to each inside waypoint."""
    p = tr.sample(np.arange(0.0, tr.duration + dt / 2, dt))[:, :2]
    return [float(np.min(np.linalg.norm(p - w[:2], axis=1))) for w in np.asarray(wps)[1:-1]]


def allocate_profile(wps, v_lim, a_lim):
    """Times from a speed profile along the polyline: at each point the speed is at
    most sqrt(a_lim * R), R the radius of the circle through it and its neighbours;
    then a forward and a backward pass limit speeding up and braking to a_lim; the
    drone starts and ends at rest. Each piece gets length / mean speed."""
    w = np.asarray(wps, float)[:, :2]
    n = len(w)
    v = np.full(n, v_lim)
    v[0] = v[-1] = 0.0
    for i in range(1, n - 1):
        a, b, c = w[i - 1], w[i], w[i + 1]
        ab, bc, ca = np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(a - c)
        cross = abs((b - a)[0] * (c - a)[1] - (b - a)[1] * (c - a)[0])
        if cross > 1e-9:
            R = ab * bc * ca / (2 * cross)                # circumradius
            v[i] = min(v_lim, math.sqrt(a_lim * R))
    d = np.linalg.norm(np.diff(w, axis=0), axis=1)
    for i in range(1, n):                                 # speeding up
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_lim * d[i - 1]))
    for i in range(n - 2, -1, -1):                        # braking
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_lim * d[i]))
    return d / np.maximum((v[:-1] + v[1:]) / 2, 0.3)

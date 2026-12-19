"""Wind: a steady part plus Dryden turbulence (book Section 20.5).

The Dryden model (MIL-F-8785C, kept in MIL-HDBK-1797) shapes white noise with filters whose
corner frequency is V/L: turbulence 'eddies' of size L blow past at the mean wind speed V.
Low-altitude form (h below 1,000 ft), with h in feet as the standard writes it:
    sigma_w = 0.1 W20                       W20 = wind speed at 20 ft (6 m)
    sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
    L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h)^1.2
    H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + (L_u/V) s)
    H_v(s) = sigma_v sqrt(L_v / (pi V)) (1 + sqrt(3) (L_v/V) s) / (1 + (L_v/V) s)^2  (same for w)
Here u is along the mean wind, v across it, w vertical (down positive in NED).
"""
import math

import numpy as np
from scipy import signal

FT = 0.3048


def dryden_series(t_end, dt, w20, height_m=20.0, seed=0):
    """Gust velocities (u along the wind, v across, w down), m/s, sampled every dt."""
    rng = np.random.default_rng(seed)
    n = int(round(t_end / dt)) + 1
    t = np.arange(n) * dt
    if w20 <= 0:
        return t, np.zeros((n, 3))
    h = max(height_m / FT, 10.0)                         # ft
    sw = 0.1 * w20
    su = sw / (0.177 + 0.000823 * h) ** 0.4
    lw = h * FT
    lu = h / (0.177 + 0.000823 * h) ** 1.2 * FT
    V = w20                                              # eddies carried by the mean wind
    filters = [
        ([su * math.sqrt(2 * lu / (math.pi * V))], [lu / V, 1.0]),
        (np.array([math.sqrt(3) * lu / V, 1.0]) * su * math.sqrt(lu / (math.pi * V)),
         np.polymul([lu / V, 1.0], [lu / V, 1.0])),
        (np.array([math.sqrt(3) * lw / V, 1.0]) * sw * math.sqrt(lw / (math.pi * V)),
         np.polymul([lw / V, 1.0], [lw / V, 1.0])),
    ]
    out = np.zeros((n, 3))
    for k, (num, den) in enumerate(filters):
        white = rng.normal(size=n) / math.sqrt(dt)       # unit-PSD white noise
        _, y, _ = signal.lsim((num, den), white, t)
        out[:, k] = y
    return t, out


class Wind:
    """Steady wind from a direction plus Dryden gusts, as a function of time (NED, m/s)."""

    def __init__(self, speed=0.0, from_deg=0.0, gusts=True, t_end=120.0, dt=0.01, seed=0,
                 height_m=20.0):
        self.speed = speed
        a = math.radians(from_deg)
        self.dir = -np.array([math.cos(a), math.sin(a), 0.0])    # blowing towards
        self.across = np.array([-self.dir[1], self.dir[0], 0.0])
        self.dt = dt
        if gusts and speed > 0:
            self.t, self.g = dryden_series(t_end, dt, speed, height_m, seed)
        else:
            self.t, self.g = None, None

    def __call__(self, t):
        w = self.speed * self.dir
        if self.g is not None:
            k = min(int(t / self.dt), len(self.g) - 1)
            u, v, d = self.g[k]
            w = w + u * self.dir + v * self.across + np.array([0.0, 0.0, d])
        return w

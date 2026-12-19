"""Reference trajectories with their derivatives (position, velocity, acceleration, jerk,
snap), as the flatness-based controllers of Section 24.3 need them."""
import math

import numpy as np


def smoothstep(x):
    """0 -> 1 with zero first and second derivatives at both ends (C2)."""
    x = min(max(x, 0.0), 1.0)
    return x * x * x * (10 - 15 * x + 6 * x * x)


class FigureEight:
    """A horizontal figure-eight (Gerono lemniscate) at height h, centred at c (NED):
        n = A sin(phi),  e = (A/2) sin(2 phi),  phi grows at w rad/s after a smooth ramp.
    Its top speed is about A w (the crossing point) and its largest acceleration about
    2 A w^2 (the turns)."""

    def __init__(self, a=10.0, period=20.0, h=10.0, ramp=4.0, c=(0.0, 0.0), t0=2.0, z_amp=0.0):
        self.a, self.w, self.h, self.ramp, self.c, self.t0 = a, 2 * math.pi / period, h, ramp, c, t0
        self.z_amp = z_amp

    def phi(self, t):
        """phase: integral of w * smoothstep((t - t0) / ramp), in closed form for the ramp."""
        s = t - self.t0
        if s <= 0:
            return 0.0
        r = self.ramp
        if s < r:
            x = s / r      # integral of 10x^3 - 15x^4 + 6x^5 dx = 2.5x^4 - 3x^5 + x^6
            return self.w * r * (2.5 * x ** 4 - 3 * x ** 5 + x ** 6)
        return self.w * (r * 0.5 + (s - r))

    def pos(self, t):
        p = self.phi(t)
        return np.array([self.c[0] + self.a * math.sin(p),
                         self.c[1] + 0.5 * self.a * math.sin(2 * p),
                         -self.h - self.z_amp * math.sin(p)])

    def __call__(self, t, h=2e-3):
        """(p, v, a, jerk, snap) at time t by central differences of the closed form."""
        f = [self.pos(t + k * h) for k in (-3, -2, -1, 0, 1, 2, 3)]
        fm3, fm2, fm1, f0, f1, f2, f3 = f
        v = (-f2 + 8 * f1 - 8 * fm1 + fm2) / (12 * h)
        a = (-f2 + 16 * f1 - 30 * f0 + 16 * fm1 - fm2) / (12 * h * h)
        j = (-f3 + 8 * f2 - 13 * f1 + 13 * fm1 - 8 * fm2 + fm3) / (8 * h ** 3)
        s = (-f3 + 12 * f2 - 39 * f1 + 56 * f0 - 39 * fm1 + 12 * fm2 - fm3) / (6 * h ** 4)
        return f0, v, a, j, s


class Hover:
    def __init__(self, p=(0.0, 0.0, -10.0)):
        self.p = np.array(p, float)

    def __call__(self, t):
        z = np.zeros(3)
        return self.p.copy(), z, z, z, z


class HoverLand:
    """Hold p until t_land, then come straight down at `speed` m/s (smooth start over 1 s)."""

    def __init__(self, p=(0.0, 0.0, -10.0), t_land=1e9, speed=1.0, ramp=1.0):
        self.p, self.t_land, self.speed, self.ramp = np.array(p, float), t_land, speed, ramp

    def pos(self, t):
        s = t - self.t_land
        if s <= 0:
            return self.p.copy()
        r = self.ramp
        x = min(s / r, 1.0)
        d = self.speed * r * (2.5 * x ** 4 - 3 * x ** 5 + x ** 6) if s < r else \
            self.speed * (0.5 * r + (s - r))
        p = self.p.copy()
        p[2] = min(p[2] + d, 0.0)
        return p

    __call__ = FigureEight.__call__

"""Dryden gusts, corrected and checked (Chapter 31, Lab 31.2).

Chapter 20's generator (labs/ch20/quadsim/wind.py, dryden_series) shapes white noise of
unit two-sided spectral density (normal / sqrt(dt)) with the MIL-F-8785C filters, e.g.

    H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + (L_u / V) s).

The standard's spectrum Phi_u(w) = |H_u(jw)|^2 is one-sided: sigma_u^2 = integral from 0
to infinity of Phi_u dw. Unit white noise through H_u gives a variance of
(1 / 2 pi) x integral over all w of |H_u|^2 = sigma_u^2 / pi, so every gust came out
sqrt(pi) = 1.77 times too small. The noise must have spectral density pi, i.e. it must be
multiplied by sqrt(pi). Lab 31.2 found this by measuring the standard deviation of a long
series (the check below); Chapter 20's file is left as it was, so that its results can
be repeated, and the results it affects are listed in labs/ch31/README.md.
"""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "labs" / "ch20"))
from quadsim import wind as W20                  # noqa: E402  Chapter 20's version

FT = 0.3048
FIX = math.sqrt(math.pi)


def sigmas(w20, height_m):
    """MIL-F-8785C low-altitude intensities and scales (m/s, m)."""
    h = max(height_m / FT, 10.0)
    sw = 0.1 * w20
    su = sw / (0.177 + 0.000823 * h) ** 0.4
    lu = h / (0.177 + 0.000823 * h) ** 1.2 * FT
    return dict(sigma_u=su, sigma_v=su, sigma_w=sw, L_u=lu, L_v=lu, L_w=h * FT)


def dryden_series(t_end, dt, w20, height_m=20.0, seed=0):
    """As Chapter 20's dryden_series, with the sqrt(pi) put right."""
    t, g = W20.dryden_series(t_end, dt, w20, height_m, seed)
    return t, g * FIX


class Wind(W20.Wind):
    """Chapter 20's Wind (steady part + gusts), with corrected gusts."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        if self.g is not None:
            self.g = self.g * FIX


def check(w20=8.0, height_m=20.0, t_end=20000.0, dt=0.05, seeds=(11, 12, 13)):
    """Verification: the standard deviation of long series against the standard's sigma."""
    s = sigmas(w20, height_m)
    old = np.vstack([W20.dryden_series(t_end, dt, w20, height_m, k)[1] for k in seeds])
    return dict(theory=[s["sigma_u"], s["sigma_v"], s["sigma_w"]],
                ch20=list(np.std(old, axis=0)), fixed=list(np.std(old * FIX, axis=0)),
                ratio=list(np.std(old, axis=0) / np.array([s["sigma_u"], s["sigma_v"],
                                                            s["sigma_w"]])),
                one_over_sqrt_pi=1 / FIX)


if __name__ == "__main__":
    c = check()
    for k, v in c.items():
        print(f"{k:16s}", np.round(v, 3))

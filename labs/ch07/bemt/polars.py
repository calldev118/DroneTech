"""Airfoil table for the blade-element programs: lift and drag coefficients of
the blade section against angle of attack and Reynolds number.

The section is the Eppler E63, a thin (4.25 %) cambered low-speed airfoil
close to the shape of slow-flyer propeller blades (an assumption: APC does
not publish its sections). XFOIL (labs/ch06/xfoil/xfoilrun.py) computes it at
five Reynolds numbers; the table is saved in results/ so later runs are instant.
Two tables are made: Ncrit 9 (XFOIL's default, a calm wind tunnel) and Ncrit 5
(the turbulent air round a propeller), to show how much the result depends on
the section data.

Beyond the angles where XFOIL converges, the section is blended into a flat
plate after stall (Cl = sin 2a, Cd = 2 sin^2 a), a common engineering patch:
the inner part of a propeller blade can reach such angles at low rpm or in
static thrust.

Run:  python3 bemt/polars.py      (from labs/ch07; about 30 s the first time)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ch06" / "xfoil"))
import subprocess  # noqa: E402
import xfoilrun  # noqa: E402

xfoilrun._run.__defaults__ = (60,)      # give up on a stuck XFOIL run after 60 s

FOIL = HERE / "airfoils" / "e63.dat"
RES = [20_000, 35_000, 50_000, 75_000, 100_000]     # RD-2's blade stays below about 110,000
NCRIT = 5.0         # transition setting: 9 = calm wind tunnel, about 5 = turbulent air
                    # round a spinning propeller (the blades meet each other's wakes)


def cache(ncrit):
    return HERE / "results" / f"e63_table_n{ncrit:.0f}.csv"


def build(ncrit=NCRIT):
    cache(ncrit).parent.mkdir(exist_ok=True)
    rows = []
    for re in RES:
        p = {"alpha": []}
        for k in (1.0, 1.03, 0.97, 1.06, 0.94):   # XFOIL sometimes fails at one Re:
            try:                                  # try nearby values, keep the best
                q = xfoilrun.polar(str(FOIL), re * k, alphas=(-8.0, 16.0, 1.0),
                                   ncrit=ncrit, iters=150)
            except subprocess.TimeoutExpired:
                continue
            if len(q["alpha"]) > len(p["alpha"]):
                p = q
            if len(p["alpha"]) >= 21:
                break
        for a, cl, cd in zip(p["alpha"], p["CL"], p["CD"]):
            rows.append((re, a, cl, cd))
        print(f"Ncrit {ncrit:.0f}, Re {re:>7,}: {len(p['alpha'])} angles, Clmax {max(p['CL']):.2f}")
    with open(cache(ncrit), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Re", "alpha", "Cl", "Cd"])
        w.writerows(rows)


class Section:
    """Cl(alpha, Re) and Cd(alpha, Re) by interpolation in the XFOIL table.
    alpha in degrees. Re is clipped to the table's range."""

    def __init__(self, ncrit=NCRIT):
        if not cache(ncrit).exists():
            build(ncrit)
        data = {}
        with open(cache(ncrit)) as f:
            for row in csv.DictReader(f):
                re = float(row["Re"])
                data.setdefault(re, []).append((float(row["alpha"]), float(row["Cl"]),
                                                float(row["Cd"])))
        self.res = sorted(data)
        self.tab = {}
        for re in self.res:
            d = np.array(sorted(data[re]))
            self.tab[re] = (d[:, 0], d[:, 1], d[:, 2])

    def _one(self, re, a):
        al, cl, cd = self.tab[re]
        if al[0] <= a <= al[-1]:
            return np.interp(a, al, cl), np.interp(a, al, cd)
        # outside the converged range: blend into a flat plate over 6 degrees
        edge = al[-1] if a > al[-1] else al[0]
        i = -1 if a > al[-1] else 0
        r = math.radians(a)
        cl_fp, cd_fp = math.sin(2 * r), 2 * math.sin(r) ** 2 + cd[i]
        w = min(abs(a - edge) / 6.0, 1.0)
        return (1 - w) * cl[i] + w * cl_fp, (1 - w) * cd[i] + w * max(cd_fp, cd[i])

    def coeffs(self, alpha_deg, re):
        re = min(max(re, self.res[0]), self.res[-1])
        lr = math.log(re)
        lres = [math.log(x) for x in self.res]
        j = max(1, min(len(lres) - 1, int(np.searchsorted(lres, lr))))
        t = (lr - lres[j - 1]) / (lres[j] - lres[j - 1])
        cl0, cd0 = self._one(self.res[j - 1], alpha_deg)
        cl1, cd1 = self._one(self.res[j], alpha_deg)
        return (1 - t) * cl0 + t * cl1, (1 - t) * cd0 + t * cd1


if __name__ == "__main__":
    for nc in (9.0, NCRIT):
        if not cache(nc).exists():
            build(nc)
    s = Section()
    for re in (30_000, 85_000):
        print(f"Re {re:,}: Cl, Cd at 0, 4, 8 deg:",
              ", ".join(f"{s.coeffs(a, re)[0]:.2f}/{s.coeffs(a, re)[1]:.4f}" for a in (0, 4, 8)))

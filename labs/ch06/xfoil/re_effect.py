"""How the Reynolds number changes an airfoil (Section 6.7).

    python3 re_effect.py                  # SD7037 from Re 40,000 to 1,000,000
    python3 re_effect.py --foil clarky

1. Runs the same airfoil at several Reynolds numbers and prints maximum lift,
   minimum drag and the best lift-to-drag ratio: small, slow wings pay a heavy
   price in drag.
2. Looks for a laminar separation bubble on the upper surface at a low
   Reynolds number: a stretch where the skin friction Cf is negative (the flow
   next to the surface runs backwards) and the pressure stays flat.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from xfoilrun import cp, polar  # noqa: E402

RES = [40_000, 60_000, 100_000, 200_000, 500_000, 1_000_000]


def sweep(foil, res=RES):
    out = []
    for re in res:
        p = polar(foil, re, (-4.0, 16.0, 0.5))
        cl, cd = np.array(p["CL"]), np.array(p["CD"])
        ld = cl / cd
        out.append({"re": re, "polar": p, "cl_max": cl.max(), "cd_min": cd.min(),
                    "ld_max": ld.max(), "cl_ldmax": cl[ld.argmax()]})
    return out


def bubble(foil, re, alpha):
    """Find the separated stretch on the upper surface: Cf < 0 between x_sep and x_reat."""
    r = cp(foil, alpha, re)
    bl = r["bl"]
    x, cf = np.array(bl["x"]), np.array(bl["cf"])
    n = len(r["x"])                          # surface points only (the wake follows)
    x, cf = x[:n], cf[:n]
    le = int(np.argmin(x))
    xu, cfu = x[:le + 1][::-1], cf[:le + 1][::-1]      # upper surface, LE -> TE
    neg = np.where((cfu < 0) & (xu > 0.02))[0]
    if len(neg) == 0:
        return None, r
    # the first continuous negative stretch
    start = neg[0]
    end = start
    while end + 1 < len(cfu) and cfu[end + 1] < 0:
        end += 1
    return (float(xu[start]), float(xu[end])), r


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--foil", default="sd7037")
    args = ap.parse_args()
    print(f"{args.foil}: effect of Reynolds number")
    print(f"{'Re':>10s} {'Clmax':>6s} {'Cdmin':>8s} {'L/Dmax':>7s} {'at Cl':>6s}")
    for s in sweep(args.foil):
        print(f"{s['re']:10,d} {s['cl_max']:6.2f} {s['cd_min']:8.5f} {s['ld_max']:7.1f} "
              f"{s['cl_ldmax']:6.2f}")
    print()
    for re in (60_000, 274_000):
        for alpha in (2.0, 5.0):
            b, _ = bubble(args.foil, re, alpha)
            if b is None:
                txt = "no separated stretch found"
            elif b[1] > 0.97:
                txt = f"separates at x/c = {b[0]:.2f} and does not reattach before the trailing edge"
            else:
                txt = (f"bubble from x/c = {b[0]:.2f} to {b[1]:.2f} "
                       f"({(b[1] - b[0]) * 100:.0f} % of the chord)")
            print(f"Re {re:7,d}, alpha {alpha:3.1f} deg: {txt}")


if __name__ == "__main__":
    main()

"""Lab 6.1: compare three airfoils for RD-3's wing with XFOIL.

    python3 compare3.py                       # NACA 2412, Clark Y, SD7037 at RD-3's Re
    python3 compare3.py --re 150000 --foils "NACA 4412" clarky e387

For each airfoil it runs a viscous polar at the wing's Reynolds number and
prints the numbers a designer looks at: maximum lift and the stall angle, the
drag at RD-3's cruise lift coefficient, the best lift-to-drag ratio, the
pitching moment and the thickness. Results are saved as CSV in results/ for
the book's figures.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import aero  # noqa: E402
from xfoilrun import coords, polar  # noqa: E402

RESULTS = HERE / "results"
DEFAULT_FOILS = ["NACA 2412", "clarky", "sd7037"]
NAMES = {"clarky": "Clark Y", "sd7037": "SD7037", "e387": "Eppler 387", "s1223": "Selig S1223"}


def label(foil):
    return NAMES.get(foil.lower(), foil.upper() if foil.upper().startswith("NACA") else foil)


def thickness(foil):
    """Maximum thickness (fraction of chord): upper minus lower surface at the same x."""
    x, y = coords(foil)
    x, y = np.array(x), np.array(y)
    le = int(np.argmin(x))
    xu, yu = x[:le + 1][::-1], y[:le + 1][::-1]          # LE -> TE, upper
    xl, yl = x[le:], y[le:]                                # LE -> TE, lower
    xs = np.linspace(0.0, 1.0, 400)
    return float(np.max(np.interp(xs, xu, yu) - np.interp(xs, xl, yl)))


def summarise(foil, re, cl_cruise):
    p = polar(foil, re, (-4.0, 18.0, 0.5))
    a, cl, cd, cm = (np.array(p[k]) for k in ("alpha", "CL", "CD", "CM"))
    i = int(np.argmax(cl))
    ld = cl / cd
    j = int(np.argmax(ld))
    up = a <= a[i]                                      # pre-stall branch for interpolation
    cd_cruise = float(np.interp(cl_cruise, cl[up], cd[up]))
    a_cruise = float(np.interp(cl_cruise, cl[up], a[up]))
    cm_cruise = float(np.interp(cl_cruise, cl[up], cm[up]))
    lin = (a >= -2) & (a <= 4)
    slope = float(np.polyfit(a[lin], cl[lin], 1)[0])        # per degree
    a0 = float(np.interp(0.0, cl[up], a[up]))                # zero-lift angle
    return {"foil": foil, "name": label(foil), "re": re, "polar": p,
            "cl_max": float(cl[i]), "a_stall": float(a[i]), "cd_min": float(cd.min()),
            "ld_max": float(ld[j]), "cl_ldmax": float(cl[j]),
            "cd_cruise": cd_cruise, "a_cruise": a_cruise, "cm_cruise": cm_cruise,
            "ld_cruise": cl_cruise / cd_cruise, "slope": slope, "a0": a0,
            "t_c": thickness(foil)}


def save(s):
    RESULTS.mkdir(exist_ok=True)
    f = RESULTS / f"polar_{s['foil'].replace(' ', '').lower()}_{int(s['re'])}.csv"
    p = s["polar"]
    with open(f, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["alpha", "CL", "CD", "CDp", "CM", "xtr_top", "xtr_bot"])
        for row in zip(*(p[k] for k in ("alpha", "CL", "CD", "CDp", "CM", "xtr_top", "xtr_bot"))):
            w.writerow(row)
    return f


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--foils", nargs="+", default=DEFAULT_FOILS)
    ap.add_argument("--re", type=float,
                    default=round(aero.reynolds(aero.RD3_V_CRUISE, aero.RD3_CHORD), -3))
    ap.add_argument("--cl", type=float, default=aero.rd3_cl(aero.RD3_V_CRUISE),
                    help="cruise lift coefficient (default: RD-3 at 16 m/s)")
    args = ap.parse_args()

    print(f"Reynolds number {args.re:,.0f}; cruise lift coefficient {args.cl:.3f}\n")
    hdr = (f"{'airfoil':12s} {'t/c':>5s} {'a0':>5s} {'dCl/da':>7s} {'Clmax':>6s} "
           f"{'stall':>6s} {'Cdmin':>7s} {'Cd@cr':>7s} {'L/D@cr':>7s} {'L/Dmax':>7s} "
           f"{'at Cl':>6s} {'Cm@cr':>7s}")
    print(hdr)
    print("-" * len(hdr))
    for foil in args.foils:
        s = summarise(foil, args.re, args.cl)
        save(s)
        print(f"{s['name']:12s} {s['t_c'] * 100:4.1f}% {s['a0']:5.1f} {s['slope']:7.3f} "
              f"{s['cl_max']:6.2f} {s['a_stall']:5.1f}° {s['cd_min']:7.4f} "
              f"{s['cd_cruise']:7.4f} {s['ld_cruise']:7.1f} {s['ld_max']:7.1f} "
              f"{s['cl_ldmax']:6.2f} {s['cm_cruise']:7.3f}")
    print("\na0: zero-lift angle (deg); dCl/da per degree; Cd@cr, L/D@cr, Cm@cr at the cruise Cl")


if __name__ == "__main__":
    main()

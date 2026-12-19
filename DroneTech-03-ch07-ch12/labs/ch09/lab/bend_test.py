"""Lab 9.1: bending test of a printed arm and a carbon-fibre tube.

Clamp each specimen to a table as a cantilever, hang known masses at the tip and measure how far
the tip moves (dial gauge), or how far a laser spot moves on a wall (optical lever: a small mirror
taped at the tip, laser at distance D; the spot moves 2 x tip slope x D).

Then:  k = F / deflection (least-squares line through the origin)
       EI = k L^3 / 3         (or EI = F L^2 / (2 slope) with the optical lever)
       E  = EI / I            (I from the measured section)
and compare the tap-test frequency (phone app, e.g. phyphox "Audio Spectrum") with
       f1 = (1 / 2 pi) sqrt(k / (m_tip + 0.236 m_beam)).

CSV columns: specimen, method (dial | laser), L_mm, D_mm (laser only), section (tube | box),
             a_mm, b_mm, t_mm, m_tip_g, m_beam_g, load_g, reading_mm, tap_hz
Run:  python labs/ch09/lab/bend_test.py [your.csv]      (default: the example file)
"""
import csv
import math
import sys
import pathlib
from collections import defaultdict

G = 9.80665
HERE = pathlib.Path(__file__).resolve().parent


def second_moment(section, a, b, t):
    """mm -> m^4. tube: a = outer dia, t = wall; box: a wide, b deep, t wall (0 = solid)."""
    a, b, t = a / 1000, b / 1000, t / 1000
    if section == "tube":
        return math.pi / 64 * (a ** 4 - (a - 2 * t) ** 4)
    if t == 0:
        return a * b ** 3 / 12
    return (a * b ** 3 - (a - 2 * t) * (b - 2 * t) ** 3) / 12


def fit_through_origin(x, y):
    return sum(xi * yi for xi, yi in zip(x, y)) / sum(xi * xi for xi in x)


def analyse(rows):
    r0 = rows[0]
    L = float(r0["L_mm"]) / 1000
    F = [float(r["load_g"]) / 1000 * G for r in rows]
    rd = [float(r["reading_mm"]) / 1000 for r in rows]
    I = second_moment(r0["section"], float(r0["a_mm"]), float(r0["b_mm"]), float(r0["t_mm"]))
    if r0["method"] == "laser":
        D = float(r0["D_mm"]) / 1000
        slope_per_N = fit_through_origin(F, rd) / (2 * D)        # tip slope per newton
        EI = L * L / (2 * slope_per_N)
    else:
        EI = L ** 3 / (3 * fit_through_origin(F, rd))           # deflection per newton -> EI
    k = 3 * EI / L ** 3
    m_eff = (float(r0["m_tip_g"]) + 0.236 * float(r0["m_beam_g"])) / 1000
    f_pred = math.sqrt(k / m_eff) / (2 * math.pi)
    taps = [float(r["tap_hz"]) for r in rows if r.get("tap_hz")]
    return dict(L=L, I=I, EI=EI, E=EI / I, k=k, f_pred=f_pred, f_tap=sum(taps) / len(taps) if taps else None,
                n=len(rows))


def main():
    path = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "example_bend.csv"
    lines = [ln for ln in path.read_text().splitlines() if not ln.startswith("#")]
    groups = defaultdict(list)
    for r in csv.DictReader(lines):
        groups[r["specimen"]].append(r)
    print(f"Data: {path.name}")
    print(f"{'specimen':34s} {'pts':>3s} {'EI N m2':>8s} {'E GPa':>6s} {'k N/m':>7s} {'f pred':>7s} {'f tap':>6s}")
    for name, rows in groups.items():
        a = analyse(rows)
        ft = f"{a['f_tap']:6.1f}" if a["f_tap"] else "     -"
        print(f"{name:34s} {a['n']:3d} {a['EI']:8.2f} {a['E'] / 1e9:6.2f} {a['k']:7.0f} {a['f_pred']:7.1f} {ft}")
    print("\nCompare E with materials.py: CF tube ~100 GPa, PETG ~2.0, PLA ~3.0 (printed along the layers).")


if __name__ == "__main__":
    main()

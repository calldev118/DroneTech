"""Redundant IMUs: what two and three sensors buy (Chapter 18, Worked example 18.16).

  python3 labs/ch18/redundancy/vote.py

Part 1, probabilities: each IMU fails in a flight with probability p (ASSUMED),
independently.  Part 2, a simulated fault: three gyros, one develops a
0.5 deg/s bias step at 20 s and later sticks at a constant value; the median
vote and a simple consistency check are compared.
"""
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"


def probabilities(p):
    one = p
    two_both = p * p                       # both of two fail: nothing left
    two_one = 2 * p * (1 - p)              # exactly one fails: which one?
    three_two = 3 * p * p * (1 - p) + p ** 3   # two or more of three fail
    return one, two_both, two_one, three_two


def simulate(seed=8, fs=100.0, secs=60.0):
    rng = np.random.default_rng(seed)
    t = np.arange(int(secs * fs)) / fs
    truth = 10.0 * np.sin(2 * np.pi * 0.2 * t)                 # deg/s, gentle turns
    nd = S.ICM42688["gyro_nd_dps"] * np.sqrt(fs)
    g = np.array([truth + nd * rng.standard_normal(len(t)) for _ in range(3)])
    g[2, t >= 20] += 0.5                                        # bias step
    g[2, t >= 40] = g[2, np.searchsorted(t, 40)]                # stuck
    med = np.median(g, axis=0)
    mean = g.mean(0)
    # consistency: each sensor's distance from the median, low-passed over 1 s
    k = int(fs)
    dist = np.abs(g - med)
    filt = np.array([np.convolve(d, np.ones(k) / k, mode="same") for d in dist])
    flag = filt[2] > 0.25
    t_flag = t[np.argmax(flag)] if flag.any() else None
    return t, truth, g, med, mean, t_flag


def main():
    RES.mkdir(exist_ok=True)
    lines = []
    for p in (1e-3, 1e-4):
        one, both, either, two3 = probabilities(p)
        lines.append(f"p = {p:.0e} per flight: one IMU lost {one:.0e}; two IMUs: both lost "
                     f"{both:.0e}, one lost (which?) {either:.1e}; three IMUs: two or more lost "
                     f"{two3:.1e}")
    t, truth, g, med, mean, t_flag = simulate()
    sel = (t > 25) & (t < 39)
    lines.append(f"Bias step of 0.5 deg/s on gyro 3 at 20 s: mean of three off by "
                 f"{np.mean(mean[sel] - truth[sel]):.3f} deg/s, median off by "
                 f"{np.mean(med[sel] - truth[sel]):.4f} deg/s; flagged at {t_flag:.2f} s")
    sel = t > 45
    lines.append(f"Gyro 3 stuck from 40 s: worst error of the mean {np.max(np.abs(mean[sel] - truth[sel])):.2f}"
                 f" deg/s, of the median {np.max(np.abs(med[sel] - truth[sel])):.3f} deg/s")
    np.savetxt(RES / "vote.csv", np.column_stack((t, truth, g.T, med, mean)), delimiter=",",
               header="t,truth,g1,g2,g3,median,mean", comments="", fmt="%.4f")
    txt = "\n".join(lines)
    (RES / "vote.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

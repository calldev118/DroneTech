"""Lab 18.1: Allan deviation of an IMU lying still (book Chapter 18).

  python3 labs/ch18/allan/allan.py                 # 3 h simulated ICM-42688-P
  python3 labs/ch18/allan/allan.py --phone my.csv  # your phone's gyro (phyphox CSV)

The book's run simulates three hours of a still IMU at 100 Hz with the error
model of model/imu_model.py (noise densities from the datasheet, bias
instability and rate random walk ASSUMED), computes the overlapping Allan
deviation with its own 15-line function, checks it against the allantools
library, and reads the three noise terms back off the curve:

  slope -1/2:  sigma = N / sqrt(tau)      N = angle random walk (= noise density)
  flat:        sigma = 0.664 B            B = bias instability
  slope +1/2:  sigma = K sqrt(tau / 3)    K = rate random walk

Results go to labs/ch18/results/allan_*.csv and allan.txt.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "model"))
import sensors as S                      # noqa: E402
import imu_model as M                    # noqa: E402

RES = HERE.parent / "results"


def oadev(y, fs, ms):
    """Overlapping Allan deviation of rate samples y for cluster sizes ms."""
    theta = np.concatenate(([0.0], np.cumsum(y))) / fs      # integrated signal
    n = len(theta)
    out = []
    for m in ms:
        tau = m / fs
        d = theta[2 * m:] - 2.0 * theta[m:n - m] + theta[:n - 2 * m]
        out.append(np.sqrt(np.mean(d * d) / (2.0 * tau * tau)))
    return np.array(ms) / fs, np.array(out)


def cluster_sizes(n, per_decade=12, max_frac=0.2):
    ms = np.unique(np.round(np.logspace(0, np.log10(n * max_frac),
                                        int(np.log10(n * max_frac) * per_decade))).astype(int))
    return ms[ms >= 1]


def fit_terms(tau, sig):
    """Read N, B, K off an Allan deviation curve (IEEE Std 952 style)."""
    lt, ls = np.log10(tau), np.log10(sig)
    slope = np.gradient(ls, lt)
    # N: points on the -1/2 line; sigma(1 s) on that line
    sel = (slope < -0.4) & (slope > -0.6) & (tau <= 1.0)
    n_est = 10 ** np.mean(ls[sel] + 0.5 * lt[sel]) if sel.any() else np.nan
    # B: the minimum of the curve divided by 0.664
    b_est = sig.min() / M.FLICKER_FLOOR
    # K: points on the +1/2 line after the minimum; sigma(3 s) on that line
    imin = np.argmin(sig)
    sel = (slope > 0.35) & (slope < 0.65) & (tau > 3 * tau[imin])
    k_est = 10 ** np.mean(ls[sel] - 0.5 * lt[sel]) * np.sqrt(3.0) if sel.any() else np.nan
    return n_est, b_est, k_est, tau[imin]


def fit_model(tau, sig):
    """Fit sigma^2 = N^2/tau + (0.664 B)^2 + K^2 tau/3 to the whole curve at once
    (non-negative least squares, each point weighted by 1/sigma^2)."""
    from scipy.optimize import nnls
    A = np.column_stack((1.0 / tau, np.ones_like(tau), tau / 3.0)) / sig[:, None] ** 2
    c, _ = nnls(A, np.ones_like(tau))
    return np.sqrt(c[0]), np.sqrt(c[1]) / M.FLICKER_FLOOR, np.sqrt(c[2])


def simulate(hours=3.0, fs=100.0):
    """Three gyro and three accel axes of a still ICM-42688-P-class IMU."""
    i, a = S.ICM42688, S.ICM42688_ASSUMED
    secs = hours * 3600
    gyro_truth = (i["gyro_nd_dps"], a["gyro_bias_instab_dph"] / 3600.0, a["gyro_rrw_dps_rts"])
    acc_nd = i["accel_nd_ug"] * 1e-6 * S.G0
    acc_truth = (acc_nd, a["accel_bias_instab_ug"] * 1e-6 * S.G0, a["accel_rrw_ms2_rts"])
    gyro = [M.static_axis(secs, fs, *gyro_truth, bias0=b, seed=10 + k)[1]
            for k, b in enumerate((0.21, -0.35, 0.12))]                 # deg/s
    accel = [M.static_axis(secs, fs, *acc_truth, bias0=b, seed=20 + k)[1]
             for k, b in enumerate((0.08, -0.05, -S.G0 + 0.11))]        # m/s^2
    return fs, gyro, accel, gyro_truth, acc_truth


def read_phone(path):
    """phyphox 'Gyroscope' CSV: Time (s), x, y, z in rad/s -> 100 Hz deg/s."""
    rows = list(csv.reader(open(path)))
    data = np.array([[float(v) for v in r[:4]] for r in rows[1:] if len(r) >= 4])
    t = data[:, 0]
    fs = 100.0
    tt = np.arange(t[0], t[-1], 1.0 / fs)
    gyro = [np.interp(tt, t, data[:, k]) * 180.0 / np.pi for k in (1, 2, 3)]
    return fs, gyro


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phone", help="phyphox gyroscope CSV")
    ap.add_argument("--hours", type=float, default=3.0)
    args = ap.parse_args()
    RES.mkdir(exist_ok=True)

    if args.phone:
        fs, gyro = read_phone(args.phone)
        ms = cluster_sizes(len(gyro[0]))
        print(f"{len(gyro[0]) / fs / 3600:.2f} h of phone data")
        for ax, y in zip("xyz", gyro):
            tau, sig = oadev(y - y.mean(), fs, ms)
            n, b, k, tmin = fit_terms(tau, sig)
            print(f"gyro {ax}: ARW {n * 60:.3f} deg/sqrt(h) ({n * 1000:.2f} mdps/sqrt(Hz)), "
                  f"bias instability {b * 3600:.2f} deg/h at {tmin:.0f} s, K {k:.2e}")
        return

    import allantools
    fs, gyro, accel, gt, at = simulate(args.hours)
    n = len(gyro[0])
    ms = cluster_sizes(n)
    lines = [f"Lab 18.1: {args.hours:g} h at {fs:g} Hz, {n:,} samples per axis "
             f"(simulated ICM-42688-P-class IMU; B and K ASSUMED)", ""]

    worst = 0.0
    for name, chans, truth, unit in (("gyro", gyro, gt, "deg/s"), ("accel", accel, at, "m/s^2")):
        rows = []
        fits = []
        for ax, y in zip("xyz", chans):
            tau, sig = oadev(y, fs, ms)
            t2, s2, _, _ = allantools.oadev(y, rate=fs, data_type="freq", taus=tau)
            assert np.allclose(t2, tau)
            worst = max(worst, float(np.max(np.abs(s2 / sig - 1.0))))
            fits.append(fit_terms(tau, sig) + fit_model(tau, sig))
            rows.append(sig)
        with open(RES / f"allan_{name}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["tau_s", "x", "y", "z"])
            for k in range(len(tau)):
                w.writerow([f"{tau[k]:.4f}"] + [f"{r[k]:.6e}" for r in rows])
        nf = np.array(fits)
        if name == "gyro":
            lines.append(f"Gyro ({unit}):          truth        x        y        z")
            lines.append(f"  ARW N, deg/sqrt(h)   {truth[0] * 60:7.4f}  " +
                         "  ".join(f"{v * 60:7.4f}" for v in nf[:, 0]))
            lines.append(f"  bias instab B, deg/h {truth[1] * 3600:7.3f}  " +
                         "  ".join(f"{v * 3600:7.3f}" for v in nf[:, 1]))
            lines.append(f"  RRW K, deg/s/sqrt(s) {truth[2]:7.1e}  " +
                         "  ".join(f"{v:7.1e}" for v in nf[:, 2]))
            lines.append("  minimum at tau, s              " +
                         "  ".join(f"{v:7.0f}" for v in nf[:, 3]))
            lines.append("  whole-curve fit: N             " +
                         "  ".join(f"{v * 60:7.4f}" for v in nf[:, 4]))
            lines.append("                   B             " +
                         "  ".join(f"{v * 3600:7.3f}" for v in nf[:, 5]))
            lines.append("                   K             " +
                         "  ".join(f"{v:7.1e}" for v in nf[:, 6]))
        else:
            ug = 1e6 / S.G0
            lines.append(f"Accel ({unit}):        truth        x        y        z")
            lines.append(f"  VRW, ug/sqrt(Hz)     {truth[0] * ug:7.1f}  " +
                         "  ".join(f"{v * ug:7.1f}" for v in nf[:, 0]))
            lines.append(f"  bias instab, ug      {truth[1] * ug:7.1f}  " +
                         "  ".join(f"{v * ug:7.1f}" for v in nf[:, 1]))
            lines.append(f"  ARW-like K, m/s^2/sqrt(s) {truth[2]:6.1e} " +
                         "  ".join(f"{v:7.1e}" for v in nf[:, 2]))
            lines.append("  minimum at tau, s              " +
                         "  ".join(f"{v:7.0f}" for v in nf[:, 3]))
            lines.append("  whole-curve fit: VRW           " +
                         "  ".join(f"{v * ug:7.1f}" for v in nf[:, 4]))
            lines.append("                   bias instab   " +
                         "  ".join(f"{v * ug:7.1f}" for v in nf[:, 5]))
            lines.append("                   K             " +
                         "  ".join(f"{v:7.1e}" for v in nf[:, 6]))
        lines.append("")
    lines.append(f"Own oadev() vs allantools.oadev: largest relative difference {worst:.1e}")

    # what the noise means for a drone: angle error from integrating the gyro
    nd = gt[0]
    for t in (1, 10, 60, 600):
        lines.append(f"  angle random walk after {t:4d} s: {nd * np.sqrt(t):.4f} deg (1 sigma)")
    txt = "\n".join(lines)
    (RES / "allan.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

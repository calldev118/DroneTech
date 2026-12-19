"""IMU calibration on the bench (Chapter 18, Worked examples 18.5 and 18.6).

  python3 labs/ch18/calib/calib.py

Part 1, six-position accelerometer calibration.  The IMU is laid still with
each axis up and then down.  Model:  a_meas = (I + E) a_true + b  with
E = scale errors on the diagonal and misalignment off it (ASSUMED values).
  simple  b = (up + down)/2,  scale = (up - down)/(2 g)   per axis
  full    12 unknowns (b and all of I+E) by least squares
ArduPilot's accelerometer calibration also uses six poses (level, on each
side, nose up, nose down, on its back) and fits offsets and scales.

Part 2, temperature calibration of a gyro.  A warm-up run from 18 to 58 C;
the bias follows a cubic in temperature (ASSUMED coefficients).  A cubic is
fitted about 35 C, as ArduPilot's INS_TCALn_GYR1..3 coefficients are.
"""
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"
B_TRUE = np.array([0.08, -0.05, 0.11])                   # m/s^2
E_TRUE = np.array([[0.015, 0.004, -0.006],
                   [0.002, -0.008, 0.005],
                   [-0.003, 0.003, 0.006]])
NOISE = S.ICM42688["accel_nd_ug"] * 1e-6 * S.G0 * np.sqrt(100.0)   # per sample at 100 Hz


def six_positions(seed=2, seconds=2.0, fs=100.0):
    rng = np.random.default_rng(seed)
    truth = []
    for ax in range(3):
        for sign in (1, -1):
            v = np.zeros(3)
            v[ax] = sign * S.G0          # specific force when that axis points up
            truth.append(v)
    truth = np.array(truth)
    n = int(seconds * fs)
    meas = np.array([((np.eye(3) + E_TRUE) @ t + B_TRUE
                      + NOISE * rng.standard_normal((n, 3))).mean(0) for t in truth])
    return truth, meas


def simple_cal(meas):
    b = np.array([(meas[2 * k, k] + meas[2 * k + 1, k]) / 2 for k in range(3)])
    s = np.array([(meas[2 * k, k] - meas[2 * k + 1, k]) / (2 * S.G0) for k in range(3)])
    return b, s


def full_cal(truth, meas):
    A = np.column_stack((truth, np.ones(len(truth))))     # meas = [M | b] [t; 1]
    X = np.linalg.lstsq(A, meas, rcond=None)[0]
    return X[3], X[:3].T


def tilt_error_deg(b):
    """Level error from an x/y bias: atan(b / g)."""
    return np.degrees(np.arctan(np.abs(b[:2]) / S.G0))


def tempcal(seed=4):
    rng = np.random.default_rng(seed)
    t = np.linspace(0, 1800, 1801)                        # 30 min warm-up, 1 Hz averages
    temp = 58 - 40 * np.exp(-t / 500.0)                   # 18 -> 58 C
    dT = temp - 35.0
    c = (0.0042, 6.0e-5, -2.0e-6)                         # deg/s per C, C^2, C^3 (ASSUMED)
    bias = 0.20 + c[0] * dT + c[1] * dT ** 2 + c[2] * dT ** 3
    meas = bias + 0.0028 * rng.standard_normal(len(t))   # 1 s averages: N / sqrt(1 s)
    p = np.polyfit(dT, meas, 3)
    resid = meas - np.polyval(p, dT)
    return t, temp, meas, np.polyval(p, dT), p, resid, bias


def main():
    RES.mkdir(exist_ok=True)
    truth, meas = six_positions()
    b_s, s_s = simple_cal(meas)
    b_f, M_f = full_cal(truth, meas)
    lines = ["Six-position accelerometer calibration (2 s per pose at 100 Hz):",
             f"  true bias {B_TRUE} m/s^2; true scale errors {np.diag(E_TRUE)}",
             f"  simple: bias {np.round(b_s, 4)}  scale {np.round(s_s - 1, 4)}",
             f"  full:   bias {np.round(b_f, 4)}",
             f"          (I+E) estimated =\n{np.round(M_f, 4)}",
             f"  level error from the true x, y bias before calibration: "
             f"{np.round(tilt_error_deg(B_TRUE), 3)} deg",
             f"  after (full): {np.round(tilt_error_deg(b_f - B_TRUE), 4)} deg"]
    # what a 0.05 m/s^2 bias does to dead reckoning
    for t in (1, 10, 30):
        lines.append(f"  0.05 m/s^2 uncorrected bias, position error after {t:2d} s: "
                     f"{0.5 * 0.05 * t * t:.2f} m")
    t, temp, m, fit, p, resid, bias = tempcal()
    lines += ["", "Gyro temperature calibration (30 min warm-up, 18 -> 58 C):",
              f"  bias change over the run {bias.max() - bias.min():.4f} deg/s "
              f"= {(bias.max() - bias.min()) * 60:.1f} deg/min of heading drift",
              f"  cubic about 35 C (deg/s per C^k, highest first): {np.round(p, 7)}",
              f"  residual after the fit: {resid.std():.5f} deg/s rms "
              f"(noise of a 1 s average: 0.0028)"]
    np.savetxt(RES / "tempcal.csv", np.column_stack((t, temp, m, fit)), delimiter=",",
               header="t_s,temp_C,bias_meas_dps,bias_fit_dps", comments="", fmt="%.5f")
    txt = "\n".join(lines)
    (RES / "calib.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

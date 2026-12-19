"""Section 25.4: the six-position accelerometer calibration, two ways.

    tools/venv/bin/python labs/ch25/calib/calib_lab.py        # seconds

An accelerometer axis reads  m = s * a + b  (scale s close to 1, offset b). Held still, the
only acceleration is gravity, so in any position the true vector has length g. The simple
method puts each axis straight up and straight down:  b = (m_up + m_down) / 2,
s = (m_up - m_down) / (2 g). It is exact only if the drone is held exactly level each time.
ArduPilot's AccelCalibrator and PX4's calibration instead fit offsets and scales so that every
corrected sample has length g ("sphere fit"): the drone's exact attitude does not matter, only
that it is still and the six positions point in different directions.

The lab simulates an ICM-42688-P (noise 70 ug/sqrt(Hz), 1 kHz, 2 s averaged per position) with
known errors, holds it 0 to 10 deg off each position, and compares the two methods.
Results: results/calib.json.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"
G = 9.80665
TRUE_B = np.array([0.12, -0.08, 0.25])          # m/s^2, ASSUMED (typical of a MEMS part)
TRUE_S = np.array([1.012, 0.991, 1.005])        # ASSUMED
NOISE = 70e-6 * G * np.sqrt(500)                # one sample at 1 kHz (500 Hz bandwidth)
N_AVG = 2000                                    # 2 s at 1 kHz per position


def rot(ax, ang):
    c, s = np.cos(ang), np.sin(ang)
    if ax == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if ax == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def positions(tilt_deg, rng):
    """Gravity in body axes for level, upside down, nose up/down, left/right side, each held
    within tilt_deg of the ideal position (random direction)."""
    ideal = [np.array(v, float) for v in ([0, 0, -G], [0, 0, G], [G, 0, 0], [-G, 0, 0],
                                          [0, G, 0], [0, -G, 0])]
    # an accelerometer at rest reads the reaction to gravity: level -> z = -g (NED, FRD body)
    out = []
    for v in ideal:
        a1, a2 = rng.uniform(-1, 1, 2) * np.radians(tilt_deg)
        out.append(rot(0, a1) @ rot(1, a2) @ v)
    return out


def measure(acc, rng):
    m = TRUE_S * acc + TRUE_B
    return m + rng.normal(0, NOISE / np.sqrt(N_AVG), 3)


def simple(meas):
    """Axis up / axis down: z from positions 0 (z = -g) and 1 (z = +g), x from 2/3, y from 4/5."""
    b, s = np.zeros(3), np.zeros(3)
    for axis, (i_pos, i_neg) in enumerate(((2, 3), (4, 5), (1, 0))):
        hi, lo = meas[i_pos][axis], meas[i_neg][axis]
        b[axis] = (hi + lo) / 2
        s[axis] = (hi - lo) / (2 * G)
    return b, s


def sphere(meas, iters=20):
    """Gauss-Newton: find b, s so that |(m - b) / s| = g for every sample."""
    M = np.array(meas)
    b, s = np.zeros(3), np.ones(3)
    for _ in range(iters):
        a = (M - b) / s
        r = np.linalg.norm(a, axis=1) - G
        J = np.zeros((len(M), 6))
        n = a / np.linalg.norm(a, axis=1)[:, None]
        J[:, :3] = -n / s                       # d|a|/db
        J[:, 3:] = -n * a / s                   # d|a|/ds
        step = np.linalg.lstsq(J, -r, rcond=None)[0]
        b, s = b + step[:3], s + step[3:]
    return b, s


def accel_six_position(seed=1, tilt_deg=5.0):
    rng = np.random.default_rng(seed)
    meas = [measure(a, rng) for a in positions(tilt_deg, rng)]
    b, s = sphere(meas)
    return dict(offset_err_max=float(np.abs(b - TRUE_B).max()),
                scale_err_max=float(np.abs(s - TRUE_S).max()))


def tilt_after(b, s):
    """Level drone: tilt the calibrated accelerometer reports (degrees)."""
    m = TRUE_S * np.array([0, 0, -G]) + TRUE_B
    a = (m - b) / s
    return float(np.degrees(np.arctan2(np.hypot(a[0], a[1]), -a[2])))


def main():
    out = dict(true_offset=TRUE_B.tolist(), true_scale=TRUE_S.tolist(),
               noise_per_sample=NOISE, noise_avg=NOISE / np.sqrt(N_AVG))
    out["tilt_uncalibrated"] = tilt_after(np.zeros(3), np.ones(3))
    sweep = []
    for tilt in (0, 1, 2, 3, 5, 7, 10):
        e_s, e_f, t_s, t_f = [], [], [], []
        for seed in range(200):
            rng = np.random.default_rng(seed)
            meas = [measure(a, rng) for a in positions(tilt, rng)]
            bs, ss = simple(meas)
            bf, sf = sphere(meas)
            e_s.append(np.abs(bs - TRUE_B).max()); e_f.append(np.abs(bf - TRUE_B).max())
            t_s.append(tilt_after(bs, ss)); t_f.append(tilt_after(bf, sf))
        row = dict(tilt=tilt, simple_offset_mm=1000 * float(np.percentile(e_s, 95)),
                   sphere_offset_mm=1000 * float(np.percentile(e_f, 95)),
                   simple_level_deg=float(np.percentile(t_s, 95)),
                   sphere_level_deg=float(np.percentile(t_f, 95)))
        sweep.append(row)
        print(f"held within {tilt:2d} deg: offset error 95 % simple {row['simple_offset_mm']:7.1f}, "
              f"sphere {row['sphere_offset_mm']:5.2f} mm/s^2; level reads "
              f"{row['simple_level_deg']:.3f} / {row['sphere_level_deg']:.4f} deg")
    out["sweep"] = sweep
    print(f"uncalibrated, a level drone reads {out['tilt_uncalibrated']:.2f} deg of tilt")
    (RES / "calib.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()

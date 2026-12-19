"""Compass calibration by least squares (book Chapter 4, Worked example 4.7).

  python3 mag_calibration.py

A magnetometer on a drone reads the Earth's field plus a constant "hard-iron"
offset b from magnets and steel near it.  Turned in every direction, its
readings lie on a sphere of radius |B| whose centre is b, not 0.  Fitting a
sphere to the readings finds b; subtracting b gives a working compass.
ArduPilot's calibrator (AP_Compass/CompassCalibrator.cpp) does the same,
first for a sphere and then an ellipsoid, and accepts the result if the RMS
error ("fitness") is at most COMPASS_CAL_FIT = 16 mGauss.

The trick: |m - b|^2 = r^2 is not linear in b, but expanded it is
    mx^2 + my^2 + mz^2 = 2 mx bx + 2 my by + 2 mz bz + (r^2 - |b|^2)
which IS linear in the four unknowns (bx, by, bz, c).  Then  A theta = y.
"""
import numpy as np

import sys
sys.path.insert(0, __file__.rsplit("/", 2)[0] + "/rotations")
import rotlib as rl                                            # noqa: E402

B_NED_MG = np.array([397.8, -4.0, 178.7])  # Hyderabad, earth_field.py
OFFSET_MG = np.array([85.0, -140.0, 60.0])  # hard-iron offset to discover
NOISE_MG = 4.0                              # sensor noise, 1 sigma
CAL_FIT_MG = 16.0                           # ArduPilot COMPASS_CAL_FIT


def make_readings(n=300, seed=7, offset=OFFSET_MG, noise=NOISE_MG):
    """Readings while the drone is turned to n random attitudes."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        q = rl.q_normalize(rng.normal(size=4))        # uniform random attitude
        R = rl.q_to_dcm(q)                            # body -> NED
        out.append(R.T @ B_NED_MG + offset + rng.normal(0, noise, 3))
    return np.array(out)


def fit_sphere(m):
    """Linear least-squares sphere fit. Returns centre b, radius r."""
    A = np.column_stack([2 * m, np.ones(len(m))])
    y = np.sum(m ** 2, axis=1)
    theta, *_ = np.linalg.lstsq(A, y, rcond=None)     # solves A^T A x = A^T y
    b = theta[:3]
    r = np.sqrt(theta[3] + b @ b)
    return b, r


def fitness(m, b, r):
    """RMS distance of the readings from the sphere (ArduPilot's measure)."""
    return np.sqrt(np.mean((np.linalg.norm(m - b, axis=1) - r) ** 2))


def main():
    np.set_printoptions(precision=1, suppress=True)
    m = make_readings()
    print(f"{len(m)} readings; first three (mGauss):\n{m[:3]}")
    b, r = fit_sphere(m)
    fit = fitness(m, b, r)
    print(f"true offset  {OFFSET_MG}   |B| = {np.linalg.norm(B_NED_MG):.1f}")
    print(f"fitted       {b}   r   = {r:.1f}")
    print(f"error        {b - OFFSET_MG} mGauss")
    print(f"fitness {fit:.2f} mGauss  ->  "
          f"{'PASS' if fit <= CAL_FIT_MG else 'FAIL'} (limit {CAL_FIT_MG})")
    before = np.linalg.norm(m, axis=1)
    after = np.linalg.norm(m - b, axis=1)
    print(f"|reading| before: {before.min():.0f} to {before.max():.0f}; "
          f"after: {after.min():.0f} to {after.max():.0f} mGauss")
    # only a half-turn of data: still works?
    few = make_readings(n=40, seed=3)
    b2, r2 = fit_sphere(few)
    print(f"40 readings: offset error {np.linalg.norm(b2 - OFFSET_MG):.1f} "
          f"mGauss, fitness {fitness(few, b2, r2):.2f}")


if __name__ == "__main__":
    main()

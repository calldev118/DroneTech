"""A MEMS IMU error model for Chapter 18.

  python3 labs/ch18/model/imu_model.py          # quick self-check

One axis of a gyro (or accelerometer) at rest reads

    y = (1 + s) * truth + bias0 + b_flicker(t) + b_rw(t) + w(t)

  s          scale-factor error
  bias0      constant bias (turn-on bias)
  w          white noise            -> angle (velocity) random walk, slope -1/2
  b_flicker  1/f ("flicker") noise  -> bias instability, flat
  b_rw       random-walk bias       -> rate (acceleration) random walk, slope +1/2

The three noise terms are made so that their Allan deviations are exactly
the textbook ones:  N / sqrt(tau),  0.664 B,  K sqrt(tau / 3).
"""
import numpy as np

FLICKER_FLOOR = np.sqrt(2.0 * np.log(2.0) / np.pi)   # 0.664


def white(n, fs, nd, rng):
    """White noise of density nd (units/sqrt(Hz)): sample sigma = nd*sqrt(fs)."""
    return nd * np.sqrt(fs) * rng.standard_normal(n)


def flicker(n, fs, b_instab, rng):
    """1/f noise whose Allan deviation floor is 0.664 * b_instab.

    One-sided PSD S(f) = h/f has Allan variance 2 ln2 h, so
    h = (0.664 B)^2 / (2 ln 2) = B^2 / pi.  White noise of unit variance has
    one-sided PSD 2/fs; its spectrum is shaped by sqrt(S(f) / (2/fs)).
    """
    h = b_instab ** 2 / np.pi
    nfft = 1 << int(np.ceil(np.log2(2 * n)))       # padding avoids wrap-around
    X = np.fft.rfft(rng.standard_normal(nfft))
    f = np.fft.rfftfreq(nfft, 1.0 / fs)
    gain = np.zeros_like(f)
    gain[1:] = np.sqrt(h * fs / (2.0 * f[1:]))
    return np.fft.irfft(X * gain, nfft)[:n]


def random_walk(n, fs, k, rng):
    """Bias that random-walks: its rate of change is white with density k."""
    return np.cumsum(k * np.sqrt(1.0 / fs) * rng.standard_normal(n))


def static_axis(seconds, fs, nd, b_instab, k_rw, bias0=0.0, seed=1):
    """One axis of a sensor lying still: returns (t, y)."""
    rng = np.random.default_rng(seed)
    n = int(round(seconds * fs))
    y = (bias0 + white(n, fs, nd, rng) + flicker(n, fs, b_instab, rng)
         + random_walk(n, fs, k_rw, rng))
    return np.arange(n) / fs, y


if __name__ == "__main__":
    import sys
    sys.path.insert(0, __file__.rsplit("/", 2)[0])
    import sensors as S
    t, y = static_axis(600, 100.0, S.ICM42688["gyro_nd_dps"], 4.0 / 3600, 1e-4, seed=3)
    print(f"{len(y)} samples, mean {y.mean():+.5f} deg/s, std {y.std():.5f} deg/s "
          f"(white alone: {S.ICM42688['gyro_nd_dps'] * 10:.5f})")

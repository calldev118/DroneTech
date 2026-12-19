"""Probability and noise on a drone's sensors (book Chapter 4, section 4.7).

  python3 noise_stats.py

1. Gyro noise from a datasheet: noise density x sqrt(bandwidth) = sigma.
2. The 68-95-99.7 rule, checked on 100,000 simulated samples.
3. Averaging N samples divides the noise by sqrt(N).
4. Fusing a barometer and a GPS altitude: inverse-variance weighting.
5. Integrating a gyro: noise makes the angle wander (random walk): after n
   samples of spacing dt the spread is sigma dt sqrt(n) = sigma sqrt(dt t),
   growing like sqrt(t); a bias makes it run away, growing like t.
Sensor: TDK InvenSense ICM-42688-P (Pixhawk 6C), datasheet DS-000347:
gyro noise 2.8 mdps/sqrt(Hz), accelerometer 70 ug/sqrt(Hz).
"""
import numpy as np

GYRO_ND_DPS = 0.0028          # deg/s per sqrt(Hz)
BANDWIDTH_HZ = 100.0          # after the gyro's own filter (example setting)
RATE_HZ = 200.0               # 2 x bandwidth: samples are independent


def gyro_samples(n, rng, bias_dps=0.0):
    sigma = GYRO_ND_DPS * np.sqrt(BANDWIDTH_HZ)
    return bias_dps + rng.normal(0.0, sigma, n), sigma


def fuse(x1, s1, x2, s2):
    """Best combination of two independent measurements (Kalman's core)."""
    w1, w2 = 1 / s1 ** 2, 1 / s2 ** 2
    return (w1 * x1 + w2 * x2) / (w1 + w2), np.sqrt(1 / (w1 + w2)), \
        w1 / (w1 + w2)


def main():
    rng = np.random.default_rng(42)
    x, sigma = gyro_samples(100_000, rng)
    print(f"1. sigma = {GYRO_ND_DPS} x sqrt({BANDWIDTH_HZ:.0f}) = "
          f"{sigma:.4f} deg/s; measured std {x.std():.4f}, mean {x.mean():+.5f}")
    for k in (1, 2, 3):
        frac = np.mean(np.abs(x) < k * sigma)
        print(f"2. within {k} sigma: {100 * frac:.2f} %")
    for n in (1, 4, 16, 100):
        means = x[: (len(x) // n) * n].reshape(-1, n).mean(axis=1)
        print(f"3. average of {n:3d}: std {means.std():.4f} "
              f"(sigma/sqrt(N) = {sigma / np.sqrt(n):.4f})")
    h, s, wb = fuse(20.4, 0.3, 21.8, 1.5)
    print(f"4. baro 20.4 +- 0.3 m, GPS 21.8 +- 1.5 m -> {h:.2f} +- {s:.2f} m"
          f" (baro weight {wb:.3f})")
    dt, T = 1 / RATE_HZ, 60.0
    n = int(T / dt)
    walks = []
    for _ in range(200):
        g, _ = gyro_samples(n, rng)
        walks.append(np.cumsum(g) * dt)
    walks = np.array(walks)
    predicted = sigma * np.sqrt(dt * T)
    print(f"5. after {T:.0f} s, noise only: angle spread {walks[:, -1].std():.4f}"
          f" deg (sigma sqrt(dt t) = {predicted:.4f}); a 0.1 deg/s bias "
          f"alone: {0.1 * T:.1f} deg")


if __name__ == "__main__":
    main()

"""Derivatives amplify noise; integrals smooth it (book Chapter 4, 4.3).

  python3 derivative_noise.py

A barometer reports height 50 times a second with 0.1 m of noise.  Taking
velocity as (h_k - h_(k-1)) / dt turns 0.1 m of noise into about 7 m/s of
noise, which is why autopilots estimate velocity with a filter (Chapter 22)
and why a PID controller's D term needs filtering (Chapter 23).
"""
import numpy as np

RATE_HZ = 50.0
NOISE_M = 0.10


def main():
    rng = np.random.default_rng(1)
    dt = 1 / RATE_HZ
    t = np.arange(0, 20, dt)
    true_h = 20 * (1 - np.cos(np.pi * t / 20)) / 2        # smooth climb, 20 m
    true_v = 20 * np.pi / 40 * np.sin(np.pi * t / 20)
    h = true_h + rng.normal(0, NOISE_M, t.size)
    v_diff = np.diff(h) / dt
    err = v_diff - 0.5 * (true_v[1:] + true_v[:-1])
    print(f"height noise {NOISE_M} m at {RATE_HZ:.0f} Hz")
    print(f"velocity by differencing: noise {err.std():.2f} m/s "
          f"(theory sqrt(2) x {NOISE_M} / {dt} = "
          f"{np.sqrt(2) * NOISE_M / dt:.2f} m/s); true peak speed "
          f"{true_v.max():.2f} m/s")
    for span in (5, 25):                       # difference over a longer span
        v_span = (h[span:] - h[:-span]) / (span * dt)
        e = v_span - (true_h[span:] - true_h[:-span]) / (span * dt)
        print(f"  difference over {span * dt:.2f} s: noise {e.std():.3f} m/s"
              f" (but {span * dt / 2:.2f} s late)")
    climb = np.cumsum(v_diff) * dt
    print(f"integrating the noisy velocity back: height error at the end "
          f"{abs(climb[-1] - (true_h[-1] - true_h[0])):.2f} m")


if __name__ == "__main__":
    main()

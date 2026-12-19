"""Why engineers use NumPy: the same calculation as a Python loop and as one array line.

Computes the tip speed of a propeller for one million RPM values both ways and times them.
Each method runs five times and the fastest run is kept, which hides one-off delays
(another program, the first use of new memory).
Run:  python3 labs/ch03/python/numpy_speed.py
"""
import math
import time

import numpy as np

D_m = 0.254                                   # 10-inch propeller
rpm = np.linspace(1000, 10000, 1_000_000)     # one million operating points
rpm_list = rpm.tolist()                       # the same numbers as a plain Python list


def with_loop():
    tip = []
    for n in rpm_list:                        # one value at a time, in Python
        tip.append(math.pi * D_m * n / 60)
    return tip


def with_numpy():
    return np.pi * D_m * rpm / 60             # the whole array at once, in compiled code


def best_of(fn, runs=5):
    times = []
    for _ in range(runs):
        t0 = time.perf_counter()
        result = fn()
        times.append(time.perf_counter() - t0)
    return min(times), result


t_loop, tip_loop = best_of(with_loop)
t_np, tip_np = best_of(with_numpy)
assert np.allclose(tip_loop, tip_np)
print(f"Python loop: {t_loop * 1000:7.1f} ms")
print(f"NumPy array: {t_np * 1000:7.1f} ms")
print(f"NumPy is about {t_loop / t_np:.0f} times faster, with the same answer.")

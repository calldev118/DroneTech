"""Make gyro_sample.csv: a simulated roll-rate gyro on a hovering drone.

The 'true' motion is a slow 1 Hz rocking. On top of it we add motor vibration at
100 Hz (a propeller at 6,000 RPM turns 100 times a second) and random sensor noise.
The data is simulated, so the true rate is known and the filter can be judged.
Run:  python3 make_gyro_sample.py
"""
import math
import random

FS_HZ = 1000.0            # gyro sample rate
SECONDS = 2.0
random.seed(3)
with open("gyro_sample.csv", "w") as f:
    f.write("time_s,gyro_raw_rads,true_rate_rads\n")
    for i in range(int(FS_HZ * SECONDS)):
        t = i / FS_HZ
        true = 0.5 * math.sin(2 * math.pi * 1.0 * t)          # pilot's slow rocking, rad/s
        vib = 0.3 * math.sin(2 * math.pi * 100.0 * t)          # motor vibration, rad/s
        noise = random.gauss(0.0, 0.05)                        # sensor noise, rad/s
        f.write(f"{t:.3f},{true + vib + noise:.5f},{true:.5f}\n")
print("wrote gyro_sample.csv")

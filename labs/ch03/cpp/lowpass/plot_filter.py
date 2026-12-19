"""Compare raw and filtered gyro data; print how much vibration was removed and the delay.
Run after ./build/lowpass gyro_sample.csv filtered.csv
"""
import csv
import math

raw, filt, true = [], [], []
with open("gyro_sample.csv") as f:
    true = [float(r["true_rate_rads"]) for r in csv.DictReader(f)]
with open("filtered.csv") as f:
    for r in csv.DictReader(f):
        raw.append(float(r["raw_rads"]))
        filt.append(float(r["filtered_rads"]))

skip = 200                                    # ignore the first 0.2 s while the filter settles
def rms(a, b):
    d = [x - y for x, y in zip(a[skip:], b[skip:])]
    return math.sqrt(sum(v * v for v in d) / len(d))

print(f"error before filter: {rms(raw, true):.3f} rad/s RMS")
print(f"error after filter:  {rms(filt, true):.3f} rad/s RMS")
# delay: the shift (in samples) that best lines the filtered signal up with the truth
best = min(range(0, 40), key=lambda k: sum((filt[i + k] - true[i]) ** 2 for i in range(skip, len(true) - 40)))
print(f"filter delay: about {best} ms")

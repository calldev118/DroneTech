"""Section 30.7 and Worked example 30.9: why PX4's odometry looked 216 ms old.

    tools/venv/bin/python labs/ch30/timesync_lab.py      # reads offboard_series.npz

offboard_lab.py stored, for every vehicle_odometry sample, our wall clock minus the stamp
PX4 put on it (PX4 converts its own clock to ours with the offset its time-sync filter
estimates). The "age" climbs about 30 ms each second and drops back to a millisecond or two
about every 15 s. This script splits the record at each drop, fits the climb, and compares
it with PX4 v1.18's filter (src/lib/timesync/Timesync.hpp/.cpp): a sample more than 100 ms
from the estimate is refused, and after more than 10 refusals in a row (one sync a second)
the filter resets and starts again. Writes results/timesync.json.
"""
import json
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parent / "results"
MAX_DEVIATION_MS = 100        # Timesync.hpp MAX_DEVIATION_SAMPLE = 100_ms
MAX_HIGH = 10                 # MAX_CONSECUTIVE_HIGH_DEVIATION; reset when the count is > 10
SYNC_PERIOD_S = 1.0           # uxrce_dds_client.cpp: a sync session when > 1_s since the last


def main():
    s = np.load(RES / "offboard_series.npz")
    t, age = s["odom_age"][:, 0], s["odom_age"][:, 1]
    bad = age > 10_000                                  # stamps PX4 sent while not synced
    t, age = t[~bad], age[~bad]
    cut = np.where(np.diff(age) < -150)[0] + 1
    segs = []
    for idx in np.split(np.arange(len(t)), cut):
        tt, aa = t[idx], age[idx]
        b = np.floor((tt - tt[0]) / 0.5)
        xs = np.array([tt[b == k].mean() for k in np.unique(b)])
        ys = np.array([np.percentile(aa[b == k], 5) for k in np.unique(b)])
        slope = np.polyfit(xs, ys, 1)[0] if len(xs) > 4 else None
        segs.append({"t0": round(float(tt[0]), 2), "t1": round(float(tt[-1]), 2),
                     "n": int(len(idx)), "first_ms": round(float(aa[:20].min()), 2),
                     "last_ms": round(float(aa[-20:].max()), 1),
                     "slope_ms_per_s": None if slope is None else round(float(slope), 2)})
    full = [g for g in segs[1:-1]]                      # whole segments: a reset at each end
    slope = float(np.median([g["slope_ms_per_s"] for g in full]))
    period = float(np.median(np.diff([g["t0"] for g in segs[1:]])))
    # the filter: the offset stays put; refusals start once the error passes 100 ms
    t_first_refusal = MAX_DEVIATION_MS / slope
    t_reset = t_first_refusal + (MAX_HIGH + 1) * SYNC_PERIOD_S
    out = {
        "samples": int(len(s["odom_age"])), "unsynced_samples_removed": int(bad.sum()),
        "segments": segs, "slope_ms_per_s": round(slope, 2),
        "clock_rate_percent": round(100 - slope / 10, 2),
        "reset_period_s": round(period, 2),
        "min_age_after_reset_ms": [g["first_ms"] for g in full],
        "true_delay_ms_median_of_minima": round(float(np.median([g["first_ms"] for g in full])), 2),
        "model": {"first_refusal_s": round(t_first_refusal, 2),
                  "reset_after_s": round(t_reset, 2),
                  "age_at_reset_ms": round(slope * t_reset, 0)},
        "real_crystal_20ppm": {"ms_per_s": 0.02,
                               "seconds_to_100ms": round(MAX_DEVIATION_MS / 0.02, 0)}}
    print(json.dumps({k: v for k, v in out.items() if k != "segments"}, indent=1))
    (RES / "timesync.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()

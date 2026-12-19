"""Lab 27.7: plan and analyse a range test, on a simulated log first.

    tools/venv/bin/python labs/ch27/rangetest.py

RD-2 flies straight out at 30 m height and 5 m/s from 50 m to 1,500 m with the ExpressLRS
transmitter turned DOWN to 10 mW, as a range test should start. The 'truth' is the two-ray
model of Lab 27.2 plus slow shadowing (sigma 2 dB, 50 m correlation) and Rician fading
(K = 10 dB) on every 250 Hz packet: all ASSUMED. The log holds what a receiver reports:
RSSI each 0.1 s and LQ (per cent of the last 100 packets received). The analysis fits
PL(d) = PL(100 m) + 10 n log10(d / 100 m) and predicts the full-power range.
Writes results/rangetest.json.
"""
import json
from pathlib import Path

import numpy as np

import rf

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
F = 2.44e9
SENS = -108.0                 # ExpressLRS 250 Hz (4.1.0)
EIRP_LOSSES = 2.0 + 2.0 - 1.0 - 3.0 - 3.0 - 3.0   # antennas, cables, pol, body, frame: as Lab 27.1
TEST_DBM, FULL_DBM = 10.0, 20.0                  # 10 mW test, 100 mW in service
NEED_MARGIN = 10.0


def simulate(rng):
    t = np.arange(0, (1500 - 50) / 5.0, 1 / 250)           # one packet every 4 ms
    d = 50 + 5.0 * t
    mean_loss = rf.two_ray_ground_db(d, F, 1.5, 30.0)
    # shadowing: a random walk smoothed over 50 m of track
    step = d[1] - d[0]
    n = int(50 / step)
    raw = rng.standard_normal(d.size + n)
    shadow = np.convolve(raw, np.ones(n) / np.sqrt(n), mode="valid")[: d.size] * 2.0
    k = 10 ** (10 / 10)                                       # Rician K = 10 dB
    los = np.sqrt(k / (k + 1))
    scat = np.sqrt(1 / (2 * (k + 1))) * (rng.standard_normal(d.size)
                                         + 1j * rng.standard_normal(d.size))
    fade = 20 * np.log10(np.abs(los + scat))
    prx = TEST_DBM + EIRP_LOSSES - mean_loss + shadow + fade
    ok = prx > SENS
    lq = np.convolve(ok.astype(float), np.ones(100), mode="full")[: d.size]  # last 100
    lq[:100] = lq[:100] / np.arange(1, 101) * 100
    # the log: every 25th packet (10 Hz), RSSI is an average over those 25 packets (dBm)
    idx = np.arange(24, d.size, 25)
    rssi = 10 * np.log10(np.convolve(10 ** (prx / 10), np.ones(25) / 25, mode="full")
                         [: d.size])[idx]
    return dict(t=t[idx], d=d[idx], rssi=rssi, lq=lq[idx], mean_loss=mean_loss[idx])


def fit(d, rssi):
    """Least-squares fit of RSSI = A - 10 n log10(d / 100)."""
    x = -10 * np.log10(d / 100.0)
    a = np.vstack([np.ones_like(x), x]).T
    (a0, n), res, *_ = np.linalg.lstsq(a, rssi, rcond=None)
    resid = rssi - (a0 + n * x)
    return a0, n, float(np.std(resid))


def main():
    RES.mkdir(exist_ok=True)
    rng = np.random.default_rng(7)
    log = simulate(rng)
    a0, n, sig = fit(log["d"], log["rssi"])
    # full power adds 10 dB; where does the fitted median hit sensitivity + 10 dB margin?
    target = SENS + NEED_MARGIN
    d_full = 100 * 10 ** ((a0 + (FULL_DBM - TEST_DBM) - target) / (10 * n))
    d_test = 100 * 10 ** ((a0 - target) / (10 * n))
    # the truth for the same question, on the mean two-ray curve
    dd = np.linspace(50, 20000, 200000)
    true_full = FULL_DBM + EIRP_LOSSES - rf.two_ray_ground_db(dd, F, 1.5, 30.0)
    first_bad = float(dd[np.argmax(true_full < target)])
    lq70 = float(log["d"][np.argmax(log["lq"] < 70)]) if np.any(log["lq"] < 70) else None
    # the safe reading: worst 1 s average RSSI inside the 1 km that R7 asks for
    sec = np.convolve(log["rssi"], np.ones(10) / 10, mode="valid")   # trailing 1 s mean
    d_sec = log["d"][9:]
    m = d_sec <= 1000
    worst = float(np.min(sec[m]))
    worst_d = float(d_sec[m][np.argmin(sec[m])])
    full_margin = worst + (FULL_DBM - TEST_DBM) - SENS
    out = dict(worst_rssi=worst, worst_d=worst_d, full_margin=full_margin,
               n=float(n), rssi_100m=float(a0), sigma=sig, d_test=float(d_test),
               d_full=float(d_full), truth_full=first_bad, lq70_at_10mw=lq70,
               ratio_fs=10 ** ((FULL_DBM - TEST_DBM) / 20),
               ratio_fit=10 ** ((FULL_DBM - TEST_DBM) / (10 * n)),
               log={k: v.tolist() for k, v in log.items()})
    print(f"Fit over 50-1,500 m at 10 mW: RSSI(100 m) {a0:.1f} dBm, n = {n:.2f},"
          f" residual sigma {sig:.1f} dB")
    print(f"10 dB margin lasts to {d_test:.0f} m at 10 mW; at 100 mW the fit says"
          f" {d_full / 1000:.2f} km (x{out['ratio_fit']:.2f}; free space would say"
          f" x{out['ratio_fs']:.2f})")
    print(f"The two-ray truth: margin first falls below 10 dB at {first_bad / 1000:.2f} km")
    print(f"LQ first under 70 % at 10 mW: {lq70:.0f} m")
    print(f"Worst 1 s RSSI within 1 km at 10 mW: {worst:.1f} dBm at {worst_d:.0f} m -> at"
          f" 100 mW {worst + FULL_DBM - TEST_DBM:.1f} dBm, margin {full_margin:.1f} dB")
    (RES / "rangetest.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()

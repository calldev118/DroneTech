"""Lab 39.6: vibration on the bench. A tap test of one arm, and the spectrum of RD-2 tied down.

1. Tap test (R48). Tap the motor mount with a screwdriver handle and record the ring with a
   phone's sound recorder (48 kHz). The record here is synthetic: the arm's first bending mode
   at 226 Hz (the FEA's 236 Hz less 4 % for the real clamp: ASSUMED), damping ratio 0.02
   (ASSUMED), its second mode 6.27 times higher, and room noise. Find the frequency (FFT,
   zero-padding, a parabola through the peak) and the damping (the decay of the envelope).
   Then the same ring through a phone ACCELEROMETER sampling at 400 Hz with no anti-alias
   filter: the 226 Hz mode folds to 174 Hz, right on top of the hover blade-pass frequency.
2. The tied-down spectrum (R68, R131, R147). A 10 s accelerometer record at 2 kHz, synthetic,
   built from what a batch-sampler log of a quad this size shows: each rotor's once-per-turn
   line from propeller imbalance, its blade-pass line, the motors' electrical line, the arm
   mode excited by broadband noise. Amplitudes ASSUMED, chosen to look like real logs.
   Three builds: props as bought, props balanced, and balanced but with one arm clamp loose
   (its mode falls to 165 Hz, near blade pass). For each: Welch spectrum, peaks named by
   rpm, ArduPilot's VIBE number (its own filters: 5 Hz floor, square, 2 Hz, root), clipping
   at the ICM-42688's 15.5 g, and the spectrum after the harmonic notch of R68 (ArduPilot's
   notch equations, one notch per motor on harmonics 1 and 2, Q fixed by FREQ 60 and BW 30).
Writes results/vibe.json and results/vibe.npz.

    tools/venv/bin/python labs/ch39/vibe_lab.py
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
RNG = np.random.default_rng(3906)
G = 9.80665

# ---------------------------------------------------------------- 1 tap test
F_ARM, ZETA, F2_RATIO = 226.0, 0.02, 6.27
FS_AUDIO, FS_PHONE_ACC = 48000, 400
RPM_HOVER, RPM_CAP = 5152.0, 6930.0          # Chapter 14: RD-2 v3 hover and at the 40 A cap


def tap_record(fs, t_len=0.6, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(int(t_len * fs)) / fs
    t0 = 0.05
    tt = np.clip(t - t0, 0, None)
    on = t >= t0
    wd1 = 2 * math.pi * F_ARM * math.sqrt(1 - ZETA ** 2)
    f2 = F_ARM * F2_RATIO
    y = on * (np.exp(-ZETA * 2 * math.pi * F_ARM * tt) * np.sin(wd1 * tt)
              + 0.3 * np.exp(-0.03 * 2 * math.pi * f2 * tt) * np.sin(2 * math.pi * f2 * tt))
    return t, y + 0.01 * rng.normal(size=t.size)


def peak_freq(y, fs, fmin=50, fmax=None, pad=16):
    n = len(y) * pad
    w = np.hanning(len(y))
    spec = np.abs(np.fft.rfft(y * w, n))
    f = np.fft.rfftfreq(n, 1 / fs)
    sel = (f >= fmin) & (f <= (fmax or fs / 2))
    k = np.nonzero(sel)[0][np.argmax(spec[sel])]
    a, b, c = spec[k - 1], spec[k], spec[k + 1]          # parabola through the top 3 bins
    d = 0.5 * (a - c) / (a - 2 * b + c)
    return f[k] + d * (f[1] - f[0]), f, spec


def damping(t, y, f_est, fs):
    """Band-pass around the mode, take the envelope, fit a straight line to its logarithm."""
    sos = signal.butter(4, [0.7 * f_est, 1.3 * f_est], "bandpass", fs=fs, output="sos")
    yb = signal.sosfiltfilt(sos, y)
    env = np.abs(signal.hilbert(yb))
    sel = (t > 0.07) & (env > 0.05 * env.max())
    slope, _ = np.polyfit(t[sel], np.log(env[sel]), 1)
    return -slope / (2 * math.pi * f_est)


def tap_test():
    t, y = tap_record(FS_AUDIO)
    f1, f, spec = peak_freq(y, FS_AUDIO, 50, 1000)
    z = damping(t, y, f1, FS_AUDIO)
    # the same ring sampled by a phone accelerometer at 400 Hz, no anti-alias filter
    tp = np.arange(int(0.6 * FS_PHONE_ACC)) / FS_PHONE_ACC
    yp = np.interp(tp, t, y)
    fa, fp, specp = peak_freq(yp, FS_PHONE_ACC, 50, FS_PHONE_ACC / 2)
    bp_hover = 2 * RPM_HOVER / 60
    bp_cap = 2 * RPM_CAP / 60
    ok = f1 >= 168 and not (0.85 * f1 <= bp_hover <= f1)
    return dict(f1=f1, zeta=z, f_alias=fa, bp_hover=bp_hover, bp_cap=bp_cap,
                band=(0.85 * f1, f1), r48_pass=bool(ok),
                cap_in_band=bool(0.85 * f1 <= bp_cap <= f1)), \
        dict(tap_t=t[::8], tap_y=y[::8], tap_f=f[f < 2000], tap_spec=spec[f < 2000],
             phone_f=fp, phone_spec=specp)


# ---------------------------------------------------------------- 2 tied-down spectrum
FS, T_LEN = 2000, 10.0
POLE_PAIRS = 6                                  # MN2212: 12 magnet poles (R68)
BUILDS = {   # 1x amplitude per rotor, arm mode Hz, arm-mode band RMS (m/s^2)
    "as bought": dict(a1=13.0, f_arm=226.0, arm_rms=2.5),
    "balanced": dict(a1=2.0, f_arm=226.0, arm_rms=2.5),
    "loose clamp": dict(a1=2.0, f_arm=165.0, arm_rms=6.0),
}
A_BP, A_ELEC, NOISE = 3.0, 1.0, 1.5             # m/s^2: blade pass, electrical, broadband
CLIP = 15.5 * G                                  # ICM-42688 in ArduPilot


def rotor_rpm():
    return RPM_HOVER * (1 + np.array([0.012, -0.008, 0.004, -0.015]))   # rotors differ a little


def record(build):
    b = BUILDS[build]
    t = np.arange(int(T_LEN * FS)) / FS
    rpm = rotor_rpm()
    y = np.zeros_like(t)
    for k, r in enumerate(rpm):
        f1 = r / 60 * (1 + 0.003 * np.sin(2 * math.pi * 0.3 * t + k))   # the speed wanders
        ph = 2 * math.pi * np.cumsum(f1) / FS + RNG.uniform(0, 2 * math.pi)
        y += b["a1"] * np.sin(ph)                                       # imbalance, 1x
        bp_gain = 1 / abs(1 - (2 * r / 60 / b["f_arm"]) ** 2 + 2j * 0.03 * 2 * r / 60 / b["f_arm"])
        y += A_BP * min(bp_gain, 8.0) * np.sin(2 * ph + RNG.uniform(0, 6.3))   # blade pass
        y += A_ELEC * np.sin(POLE_PAIRS * ph + RNG.uniform(0, 6.3))          # electrical
    sos = signal.butter(2, [b["f_arm"] * 0.95, b["f_arm"] * 1.05], "bandpass", fs=FS,
                        output="sos")
    band = signal.sosfilt(sos, RNG.normal(size=t.size))
    y += b["arm_rms"] * band / band.std()
    y += NOISE * RNG.normal(size=t.size)
    return t, y


def vibe(y, fs=FS):
    """ArduPilot's VIBE: first-order 5 Hz low-pass as the floor, square the difference,
    first-order 2 Hz low-pass, square root (AP_InertialSensor::calc_vibration_and_clipping)."""
    dt = 1 / fs

    def lp(x, hz):
        rc = 1 / (2 * math.pi * hz)
        a = dt / (dt + rc)
        return signal.lfilter([a], [1, a - 1], x)

    floor = lp(y, 5.0)
    return np.sqrt(lp((y - floor) ** 2, 2.0))


def ap_notch(fs, fc, bw_base=30.0, f_base=60.0, att_db=40.0):
    """One ArduPilot notch: Q from the base frequency and bandwidth (fixed for every
    harmonic and as the centre moves with rpm), depth A from the attenuation."""
    A = 10 ** (-att_db / 40)
    octaves = math.log2(f_base / (f_base - bw_base / 2)) * 2
    Q = math.sqrt(2 ** octaves) / (2 ** octaves - 1)
    w = 2 * math.pi * fc / fs
    alpha = math.sin(w) / (2 * Q)
    b = np.array([1 + alpha * A * A, -2 * math.cos(w), 1 - alpha * A * A])
    a = np.array([1 + alpha, -2 * math.cos(w), 1 - alpha])
    return b / a[0], a / a[0], Q


def notched(y, bw=30.0):
    out = y.copy()
    for r in rotor_rpm():
        for h in (1, 2):                                  # INS_HNTCH_HMNCS 3
            b, a, Q = ap_notch(FS, h * r / 60, bw_base=bw)
            out = signal.lfilter(b, a, out)
    return out, Q


def peaks(f, p, n=6):
    idx, _ = signal.find_peaks(10 * np.log10(p), prominence=6)
    idx = idx[np.argsort(p[idx])[::-1][:n]]
    f_rot = rotor_rpm() / 60
    lines = {1: "1x rotor", 2: "blade pass", POLE_PAIRS: "electrical"}
    named = []
    for k in sorted(idx, key=lambda i: f[i]):
        name = "frame mode"
        for h, label in lines.items():                     # within 2 % of a rotor's line
            if np.any(np.abs(f[k] - h * f_rot) < 0.02 * h * f_rot):
                name = label
        named.append(dict(f=float(f[k]), asd=float(math.sqrt(p[k])), name=name))
    return named


def notch_lag(f_test=(5.0, 10.0, 20.0), bw=30.0):
    """Phase lag of the eight notches at low frequency, where the rate loop works."""
    lag = {}
    for ft in f_test:
        h = 1.0 + 0j
        for r in rotor_rpm():
            for hh in (1, 2):
                b, a, _ = ap_notch(FS, hh * r / 60, bw_base=bw)
                _, resp = signal.freqz(b, a, worN=[ft], fs=FS)
                h *= resp[0]
        lag[ft] = float(-np.degrees(np.angle(h)))
    return lag


def wrong_poles(poles_set=14, poles_true=12):
    """SERVO_BLH_POLES wrong: the autopilot divides the ESC's electrical rpm by the wrong
    number of pole pairs, so every notch sits off its line. Depth left at the true lines."""
    f_true = RPM_HOVER / 60
    f_seen = f_true * poles_true / poles_set
    out = {}
    for h in (1, 2):
        for name, fc in (("right", h * f_true), ("wrong", h * f_seen)):
            b, a, _ = ap_notch(FS, fc)
            _, resp = signal.freqz(b, a, worN=[h * f_true], fs=FS)
            out[f"{name}_{h}x_db"] = float(20 * math.log10(abs(resp[0])))
    out["f_seen"] = f_seen
    out["rpm_seen"] = RPM_HOVER * poles_true / poles_set
    return out


def spectra():
    res, arrays = {}, {}
    for build in BUILDS:
        t, y = record(build)
        f, p = signal.welch(y, FS, nperseg=4096)
        yn, Q = notched(y)
        _, pn = signal.welch(yn, FS, nperseg=4096)
        yn15, Q15 = notched(y, 15.0)
        v = vibe(y)[int(3 * FS):]
        res[build] = dict(vibe=float(v.mean()), clip=int(np.sum(np.abs(y) > CLIP)),
                          peak_g=float(np.abs(y).max() / G), peaks=peaks(f, p),
                          rms_before=float(y.std()), rms_after_notch=float(yn.std()),
                          rms_after_bw15=float(yn15.std()))
        key = build.replace(" ", "_")
        arrays[f"{key}_psd"] = p
        arrays[f"{key}_psd_notched"] = pn
    arrays["f"] = f
    res["notch_q"] = Q
    res["notch_lag_deg"] = notch_lag()
    res["notch_q_bw15"] = Q15
    res["notch_lag_deg_bw15"] = notch_lag(bw=15.0)
    res["wrong_poles"] = wrong_poles()
    return res, arrays


def main():
    RES.mkdir(exist_ok=True)
    tap, a1 = tap_test()
    print("1. Tap test of one arm (phone sound recorder, 48 kHz)")
    print(f"   first mode {tap['f1']:.1f} Hz (set {F_ARM}), damping ratio {tap['zeta']:.4f} "
          f"(set {ZETA})")
    print(f"   R48: f1 >= 168 Hz and hover blade pass {tap['bp_hover']:.0f} Hz outside "
          f"{tap['band'][0]:.0f}-{tap['band'][1]:.0f} Hz -> {'PASS' if tap['r48_pass'] else 'FAIL'};"
          f" at the 40 A cap blade pass is {tap['bp_cap']:.0f} Hz"
          f"{' (inside the band: brief, check in logs)' if tap['cap_in_band'] else ''}")
    print(f"   a phone accelerometer at {FS_PHONE_ACC} Hz shows the same ring at "
          f"{tap['f_alias']:.1f} Hz (aliased)")
    sp, a2 = spectra()
    print("\n2. Tied down at hover throttle (2 kHz accelerometer, 10 s)")
    for build in BUILDS:
        r = sp[build]
        print(f"   {build:12s} VIBE {r['vibe']:5.1f} m/s^2, peak {r['peak_g']:.1f} g, clipped "
              f"{r['clip']}, rms {r['rms_before']:.1f} -> {r['rms_after_notch']:.1f} m/s^2 "
              f"after the notch")
        print("      " + ", ".join(f"{p['f']:.0f} Hz {p['name']}" for p in r["peaks"]))
    print(f"   notch Q {sp['notch_q']:.2f} (FREQ 60, BW 30): -3 dB width "
          f"{RPM_HOVER / 60 / sp['notch_q']:.0f} Hz at the 1x line")
    print("   phase lag of the eight notches: " + ", ".join(
        f"{lag:.1f} deg at {ft:g} Hz" for ft, lag in sp["notch_lag_deg"].items()))
    print(f"   with BW 15 (Q {sp['notch_q_bw15']:.2f}): rms after "
          + ", ".join(f"{b} {sp[b]['rms_after_bw15']:.1f}" for b in BUILDS) + "; lag "
          + ", ".join(f"{lag:.1f} deg at {ft:g} Hz"
                      for ft, lag in sp["notch_lag_deg_bw15"].items()))
    wp = sp["wrong_poles"]
    print(f"   SERVO_BLH_POLES 14 on a 12-pole motor: reads {wp['rpm_seen']:.0f} rpm, notch at "
          f"{wp['f_seen']:.1f} Hz; depth at the true 1x line {wp['wrong_1x_db']:.1f} dB "
          f"(right: {wp['right_1x_db']:.1f}), at 2x {wp['wrong_2x_db']:.1f} dB")
    (RES / "vibe.json").write_text(json.dumps(dict(tap=tap, spectra=sp), indent=1))
    np.savez_compressed(RES / "vibe.npz", **a1, **a2)


if __name__ == "__main__":
    main()

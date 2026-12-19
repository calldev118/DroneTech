"""Lab 21.2: the digital filters a flight controller runs on its gyro, and what they cost.

Three filters, each a Python port of ArduPilot's own code (libraries/Filter):
  LowPass1   first-order low-pass:  y += alpha (x - y),  alpha = dt / (dt + 1/(2 pi fc))
             (LowPassFilter.cpp, calc_lowpass_alpha_dt)
  LowPass2p  second-order Butterworth biquad by the bilinear transform with pre-warping
             (LowPassFilter2p.cpp; INS_GYRO_FILTER, default 20 Hz for Copter)
  Notch      biquad notch with a finite depth (NotchFilter.cpp; INS_HNTCH_FREQ / _BW / _ATT,
             defaults 80 Hz, 40 Hz, 40 dB)
PX4 uses the same two biquads (IMU_GYRO_CUTOFF 40 Hz, IMU_GYRO_NF0_FRQ / _BW).

Run: python labs/ch21/filters/biquad.py   -> results/filters.json, results/filters_gyro.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))


class Biquad:
    """Direct form II: w = x - a1 w1 - a2 w2;  y = b0 w + b1 w1 + b2 w2 (ArduPilot's form)."""

    def __init__(self, b, a):
        self.b0, self.b1, self.b2 = b
        self.a1, self.a2 = a
        self.w1 = self.w2 = 0.0
        self.started = False

    def apply(self, x):
        if not self.started:                      # start at the input's value, not at zero
            self.w1 = self.w2 = x / (1 + self.a1 + self.a2)
            self.started = True
        w0 = x - self.a1 * self.w1 - self.a2 * self.w2
        y = self.b0 * w0 + self.b1 * self.w1 + self.b2 * self.w2
        self.w2, self.w1 = self.w1, w0
        return y

    def coeffs(self):
        return [self.b0, self.b1, self.b2], [1.0, self.a1, self.a2]


class LowPass2p(Biquad):
    def __init__(self, fs, fc):
        fc = min(fc, 0.4 * fs)                    # ArduPilot clamps the cutoff to 0.4 fs
        ohm = math.tan(math.pi * fc / fs)         # pre-warped analogue frequency
        c = 1 + 2 * math.cos(math.pi / 4) * ohm + ohm * ohm
        b0 = ohm * ohm / c
        a1 = 2 * (ohm * ohm - 1) / c
        a2 = (1 - 2 * math.cos(math.pi / 4) * ohm + ohm * ohm) / c
        super().__init__((b0, 2 * b0, b0), (a1, a2))


class Notch(Biquad):
    def __init__(self, fs, f0, bw, att_db):
        A = 10 ** (-att_db / 40)                  # depth: 40 dB -> A = 0.1
        octaves = math.log2(f0 / (f0 - bw / 2)) * 2
        Q = math.sqrt(2 ** octaves) / (2 ** octaves - 1)
        omega = 2 * math.pi * f0 / fs
        alpha = math.sin(omega) / (2 * Q)
        a0 = 1 + alpha
        b0, b1, b2 = (1 + alpha * A * A) / a0, -2 * math.cos(omega) / a0, (1 - alpha * A * A) / a0
        super().__init__((b0, b1, b2), (b1, (1 - alpha) / a0))
        self.Q = Q


class LowPass1:
    def __init__(self, fs, fc):
        dt, rc = 1.0 / fs, 1.0 / (2 * math.pi * fc)
        self.alpha = dt / (dt + rc)
        self.y = None

    def apply(self, x):
        self.y = x if self.y is None else self.y + self.alpha * (x - self.y)
        return self.y

    def coeffs(self):
        a = self.alpha                            # y[n] = a x[n] + (1 - a) y[n-1]
        return [a, 0.0, 0.0], [1.0, -(1 - a), 0.0]


def response(filt, f_hz, fs):
    """Gain (linear) and phase (deg) of a filter at frequencies f_hz, sampled at fs."""
    b, a = filt.coeffs()
    _, h = signal.freqz(b, a, worN=np.asarray(f_hz, dtype=float), fs=fs)
    return np.abs(h), np.degrees(np.unwrap(np.angle(h)))


def phase_at(filt, f_hz, fs):
    g, ph = response(filt, [1e-3, f_hz], fs)
    return float(ph[-1]), float(g[-1])


def main():
    sys.path.insert(0, str(HERE.parent / "rig"))
    import ctl
    fs = 8000.0                                           # filters run at the gyro rate
    f_x = 14.26 / (2 * math.pi)                           # the rate loop's crossover (Hz)
    rpm = ctl.RD.RPM_HOVER
    f_rot, f_bp = rpm / 60, 2 * rpm / 60                  # 85.9 Hz, 171.7 Hz
    filters = {
        "lp1_20": LowPass1(fs, 20.0),
        "lp2_20": LowPass2p(fs, 20.0),
        "lp2_40": LowPass2p(fs, 40.0),
        "lp2_80": LowPass2p(fs, 80.0),
        "notch_bp": Notch(fs, f_bp, 40.0, 40.0),
        "notch_rot": Notch(fs, f_rot, 20.0, 40.0),
    }
    out = dict(fs=fs, f_cross_hz=f_x, f_rotor_hz=f_rot, f_blade_hz=f_bp, table={})
    for name, flt in filters.items():
        ph, g = phase_at(flt, f_x, fs)
        g_bp = response(flt, [f_bp], fs)[0][0]
        out["table"][name] = dict(phase_deg_at_cross=ph, gain_at_cross=g,
                                  delay_ms=-math.radians(ph) / (2 * math.pi * f_x) * 1000,
                                  gain_at_blade_db=20 * math.log10(max(g_bp, 1e-12)))
    out["notch_q"] = filters["notch_bp"].Q
    # ---- the gyro on the hovering rig: vibration + noise through three filter chains
    from rig1dof import GYRO_ND, VIB_1X, VIB_2X
    rng = np.random.default_rng(3)
    t = np.arange(0, 4.0, 1 / fs)
    raw = np.zeros_like(t)
    for m in range(4):
        th0 = rng.uniform(0, 2 * math.pi)
        wobble = 1 + 0.004 * np.sin(2 * math.pi * 0.7 * t + m)   # rotor speeds wander a little
        th = th0 + 2 * math.pi * f_rot * np.cumsum(wobble) / fs
        raw += (VIB_1X * np.sin(th) + VIB_2X * np.sin(2 * th + 0.7)) / 2
    raw += GYRO_ND * math.sqrt(fs / 2) * rng.standard_normal(len(t))
    raw += 0.3 * np.sin(2 * math.pi * 1.0 * t)                     # a real 1 Hz roll motion
    chains = {"raw": [], "lp2_20": [LowPass2p(fs, 20)], "lp2_80": [LowPass2p(fs, 80)],
              "notch_lp2_80": [Notch(fs, f_bp, 40, 40), Notch(fs, f_rot, 20, 40),
                               LowPass2p(fs, 80)]}
    sig = {}
    for name, ch in chains.items():
        y = raw.copy()
        for flt in ch:
            y = np.array([flt.apply(v) for v in y])
        sig[name] = y
    true = 0.3 * np.sin(2 * math.pi * 1.0 * t)
    tail = t > 1.0
    out["rms_error"] = {k: float(np.sqrt(np.mean((v[tail] - true[tail]) ** 2)))
                        for k, v in sig.items()}
    out["chain_phase_deg"] = {
        "lp2_20": phase_at(LowPass2p(fs, 20), f_x, fs)[0],
        "notch_lp2_80": sum(phase_at(f, f_x, fs)[0] for f in
                            (Notch(fs, f_bp, 40, 40), Notch(fs, f_rot, 20, 40),
                             LowPass2p(fs, 80)))}
    f, p_raw = signal.welch(raw[tail], fs=fs, nperseg=8192)
    spec = {k: signal.welch(v[tail], fs=fs, nperseg=8192)[1] for k, v in sig.items()}
    ctl.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(ctl.RESULTS / "filters_gyro.npz", t=t, true=true, f=f,
                        **{f"sig_{k}": v for k, v in sig.items()},
                        **{f"psd_{k}": v for k, v in spec.items()})
    (ctl.RESULTS / "filters.json").write_text(json.dumps(out, indent=1))
    print(f"crossover {f_x:.2f} Hz, rotor {f_rot:.1f} Hz, blade passage {f_bp:.1f} Hz")
    for k, v in out["table"].items():
        print(f"  {k:10s} phase {v['phase_deg_at_cross']:7.2f} deg = {v['delay_ms']:5.2f} ms,"
              f" at blade passage {v['gain_at_blade_db']:7.1f} dB")
    print("  rms error vs the true 1 Hz motion (rad/s):",
          {k: round(v, 4) for k, v in out["rms_error"].items()})
    print("  phase of the chains at crossover:",
          {k: round(v, 2) for k, v in out["chain_phase_deg"].items()})


if __name__ == "__main__":
    main()

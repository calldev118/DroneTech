"""Vibration, aliasing and clipping (Chapter 18, Worked examples 18.7 and 18.8).

  python3 labs/ch18/vib/alias.py

RD-2 at hover (Chapter 13): 5,002 rpm = 83.4 Hz shaft rotation, 166.7 Hz
blade passing (2 blades), 500 Hz electrical frequency (12 poles).  The
accelerometer signal below is built from those lines plus a 900 Hz frame
resonance (ASSUMED amplitudes), then sampled at 1 kHz three ways:
  (a) by a sensor that samples fast and filters first (anti-alias filter)
  (b) by sampling the raw signal at 1 kHz with no filter
Part 2: an accelerometer clipping at +-16 g makes a false steady
acceleration when the vibration is large.
"""
import sys
from pathlib import Path

import numpy as np
from scipy import signal

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"
FS_FAST = 32000.0               # internal sampling of the sensor
FS = 1000.0                     # what the flight code reads
LINES = [(83.4, 2.0), (166.7, 4.0), (500.2, 1.5), (900.0, 3.0)]   # Hz, m/s^2 amplitude


def alias_of(f, fs=FS):
    """Frequency at which a tone f appears after sampling at fs."""
    f = f % fs
    return min(f, fs - f)


def spectra(seconds=4.0, seed=6):
    rng = np.random.default_rng(seed)
    t = np.arange(int(seconds * FS_FAST)) / FS_FAST
    x = sum(a * np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) for f, a in LINES)
    x = x + 0.2 * rng.standard_normal(len(t))
    raw = x[::int(FS_FAST / FS)]                                   # no filter
    sos = signal.butter(4, 250.0, fs=FS_FAST, output="sos")         # anti-alias, 250 Hz
    filt = signal.sosfilt(sos, x)[::int(FS_FAST / FS)]     # causal, like a chip
    out = {}
    for name, y in (("raw", raw), ("aaf", filt)):
        f, p = signal.welch(y, fs=FS, nperseg=1000)
        out[name] = (f, np.sqrt(p))
    ft, pt = signal.welch(x, fs=FS_FAST, nperseg=32000)
    out["true"] = (ft, np.sqrt(pt))
    return out


def clipping(amp_g=(8, 14, 17, 20, 25), fs_g=S.ICM42688["accel_fs_g"]):
    """Mean of a clipped vertical accel signal: -1 g plus a sine of amplitude A."""
    t = np.linspace(0, 1, 100000, endpoint=False)
    res = []
    for a in amp_g:
        x = -1.0 + a * np.sin(2 * np.pi * 167 * t)
        y = np.clip(x, -fs_g, fs_g)
        res.append((a, y.mean() + 1.0, 100.0 * np.mean(np.abs(x) > fs_g)))
    return res


def main():
    RES.mkdir(exist_ok=True)
    lines = ["Where each vibration line appears when sampled at 1 kHz:"]
    for f, a in LINES:
        lines.append(f"  {f:6.1f} Hz -> {alias_of(f):6.1f} Hz")
    sp = spectra()
    f, a_raw = sp["raw"]
    _, a_aaf = sp["aaf"]
    k = np.argmin(np.abs(f - 100.0))
    lines.append(f"  amplitude density at 100 Hz: no filter {a_raw[k]:.3f}, "
                 f"with 250 Hz anti-alias filter {a_aaf[k]:.4f} (m/s^2)/sqrt(Hz)")
    np.savetxt(RES / "alias_spectra.csv", np.column_stack((f, a_raw, a_aaf)), delimiter=",",
               header="f_Hz,raw,aaf", comments="", fmt="%.5f")
    ft, at = sp["true"]
    sel = ft <= 1200
    np.savetxt(RES / "alias_true.csv", np.column_stack((ft[sel], at[sel])), delimiter=",",
               header="f_Hz,true", comments="", fmt="%.5f")
    lines += ["", "Clipping at +-16 g of a vertical accel = -1 g + A sin(2 pi 167 t):"]
    for a, bias, pct in clipping():
        lines.append(f"  A = {a:2d} g: false mean acceleration {bias * S.G0:+.3f} m/s^2 "
                     f"({bias:+.3f} g), clipped {pct:4.1f} % of the time")
    a, bias, _ = clipping((20,))[0]
    for t in (1, 3, 5):
        lines.append(f"    A = 20 g, after {t} s the height estimate (accel only) is off "
                     f"{0.5 * bias * S.G0 * t * t:.1f} m")
    txt = "\n".join(lines)
    (RES / "alias.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

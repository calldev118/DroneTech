"""How far up the radio spectrum does an ESC's switching reach? (Section 14.9)

One ESC leg's switch node is a trapezoidal wave: 0 to V_bus at 24 kHz, duty D, rise and fall
time t_r. Its Fourier series has harmonics c_n = 2 V D |sinc(n D)| |sinc(n t_r / T)| (sinc(x) =
sin(pi x) / (pi x)), whose envelope is flat up to f1 = 1 / (pi D T), falls 20 dB per decade up
to f2 = 1 / (pi t_r), then 40 dB per decade. We compare that envelope at the radio bands RD-2
uses with how weak a GNSS signal is at the antenna (about -130 dBm, Chapter 22).
Writes results/emi_envelope.csv.

    python3 emi/spectrum.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

V, F0, D = 14.4, 24e3, 0.56            # bus volts in hover on Li-ion, PWM frequency, duty
BANDS = [("Telemetry 433 MHz", 433e6), ("RC / telemetry 868-915 MHz", 900e6),
         ("GNSS L1 1,575 MHz", 1575.42e6), ("RC / Wi-Fi 2.4 GHz", 2.44e9),
         ("Video 5.8 GHz", 5.8e9)]


def envelope(f, tr):
    t = 1 / F0
    f1, f2 = 1 / (math.pi * D * t), 1 / (math.pi * tr)
    a = 2 * V * D
    return a * np.minimum(1, f1 / f) * np.minimum(1, f2 / f)


def dbuv(v):
    return 20 * np.log10(np.maximum(v, 1e-30) / 1e-6)


def main():
    f = np.geomspace(1e4, 1e10, 600)
    rows = [(x, dbuv(envelope(x, 20e-9)), dbuv(envelope(x, 5e-9))) for x in f]
    S.write_csv("emi_envelope.csv", ["f_hz", "dbuv_tr20ns", "dbuv_tr5ns"], rows)
    fund = dbuv(envelope(F0, 20e-9))
    print(f"switch node {V} V, {F0 / 1e3:.0f} kHz, duty {D}: corners f1 "
          f"{1 / (math.pi * D / F0) / 1e3:.1f} kHz, f2 {1 / (math.pi * 20e-9) / 1e6:.1f} MHz "
          f"(t_r 20 ns), {1 / (math.pi * 5e-9) / 1e6:.0f} MHz (5 ns)")
    for name, fb in BANDS:
        e20, e5 = dbuv(envelope(fb, 20e-9)), dbuv(envelope(fb, 5e-9))
        print(f"   {name:28s} envelope {e20:6.1f} dBuV (t_r 20 ns), {e5:6.1f} dBuV (5 ns); "
              f"{fund - e20:5.1f} dB below the fundamental")
    p_gnss_dbm = -130.0
    v_gnss = math.sqrt(10 ** (p_gnss_dbm / 10) / 1000 * 50)
    noise_dbm = -174 + 10 * math.log10(2e6)
    print(f"GNSS at the antenna: {p_gnss_dbm} dBm = {v_gnss * 1e9:.0f} nV in 50 ohm "
          f"({dbuv(v_gnss):.0f} dBuV); thermal noise in 2 MHz {noise_dbm:.0f} dBm: the signal is "
          f"{noise_dbm - p_gnss_dbm:.0f} dB BELOW the noise and is dug out by correlation")


if __name__ == "__main__":
    main()

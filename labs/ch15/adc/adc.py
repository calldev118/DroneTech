"""ADC arithmetic for battery sensing on a flight controller (Chapter 15, Section 15.3).

    python3 labs/ch15/adc/adc.py

1. Resolution: a 12-bit ADC on 3.3 V behind a divider.
2. Sampling time: the ADC's sample capacitor must charge through the source
   resistance to within half a count: t >= (R_src + R_adc) C_adc ln(2^(N+2)).
3. Aliasing: a battery voltage with the ESCs' 24 kHz ripple, sampled at 1 kHz,
   with and without a 100 nF capacitor across the divider's lower resistor.
Writes results/adc.csv (numbers) and results/adc_alias.csv (for the figure).
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
RES = Path(__file__).resolve().parents[1] / "results"
VREF, BITS = 3.3, 12
R_ADC, C_ADC = 6e3, 4e-12          # STM32F4 datasheet: sampling switch about 6 kOhm, about 4 pF
F_ADC = 21e6                       # ADC clock: 84 MHz APB2 / 4
SAMPLE_CYCLES = (3, 15, 28, 56, 84, 112, 144, 480)


def divider(r_top, r_bot, v_max):
    ratio = (r_top + r_bot) / r_bot
    return dict(ratio=ratio, v_pin=v_max / ratio, lsb_mv=VREF / 2 ** BITS * ratio * 1e3,
                r_src=r_top * r_bot / (r_top + r_bot), i_ua=v_max / (r_top + r_bot) * 1e6)


def t_sample(r_src, bits=BITS):
    return (r_src + R_ADC) * C_ADC * np.log(2 ** (bits + 2))


def cycles_needed(t):
    need = t * F_ADC
    return next(c for c in SAMPLE_CYCLES if c >= need), need


def main():
    RES.mkdir(exist_ok=True)
    rows = []
    print("Battery divider for up to 4S (16.8 V) into a 3.3 V, 12-bit ADC")
    for rt, rb in [(10e3, 1e3), (100e3, 10e3)]:
        d = divider(rt, rb, 16.8)
        t = t_sample(d["r_src"])
        cyc, need = cycles_needed(t)
        print(f"  {rt / 1e3:5.0f}k/{rb / 1e3:4.0f}k: ratio {d['ratio']:.0f}, pin {d['v_pin']:.2f} V, "
              f"{d['lsb_mv']:.2f} mV per count, source {d['r_src']:.0f} Ohm, draws {d['i_ua']:.0f} uA; "
              f"sample {t * 1e9:.0f} ns = {need:.1f} ADC clocks -> use {cyc}")
        rows.append((f"{rt / 1e3:.0f}k/{rb / 1e3:.0f}k", d["ratio"], d["lsb_mv"], d["r_src"], d["i_ua"], t * 1e9, cyc))
    conv = (15 + 12) / F_ADC
    print(f"  conversion with 15 sampling cycles: (15 + 12) / 21 MHz = {conv * 1e6:.2f} us, "
          f"{1 / conv / 1e3:.0f} k samples/s")

    # Aliasing: 24 kHz ripple of 0.3 V on 15.2 V, sampled at 1 kHz (slightly off 24x)
    fs, f_rip = 1000.0, 24_013.0            # ESC PWM is never exactly a multiple of the loop
    t = np.arange(0, 0.2, 1 / fs)
    tc = np.linspace(0, 0.2, 200_001)
    v = lambda tt: 15.2 + 0.3 * np.sin(2 * np.pi * f_rip * tt)
    raw = v(t)
    rc = 9091 * 100e-9                       # 100k/10k divider (9.09 kOhm) with 100 nF: 175 Hz
    gain = 1 / np.sqrt(1 + (2 * np.pi * f_rip * rc) ** 2)
    filt = 15.2 + 0.3 * gain * np.sin(2 * np.pi * f_rip * t - np.arctan(2 * np.pi * f_rip * rc))
    alias = abs(f_rip - round(f_rip / fs) * fs)
    print(f"\nAliasing: a {f_rip:.0f} Hz ripple sampled at {fs:.0f} Hz appears at {alias:.0f} Hz;"
          f" peak-to-peak {raw.max() - raw.min():.2f} V raw, {filt.max() - filt.min():.3f} V after an RC "
          f"of {1 / (2 * np.pi * rc):.0f} Hz (gain {gain:.4f})")
    np.savetxt(RES / "adc_alias.csv", np.column_stack([t, raw, filt]), delimiter=",",
               header="t_s,v_raw,v_rc", comments="", fmt="%.6f")
    sel = tc < 0.002
    np.savetxt(RES / "adc_ripple.csv", np.column_stack([tc[sel], v(tc[sel])]), delimiter=",",
               header="t_s,v", comments="", fmt="%.7f")
    with open(RES / "adc.csv", "w") as f:
        f.write("divider,ratio,lsb_mV,r_source_ohm,current_uA,t_sample_ns,cycles\n")
        for r in rows:
            f.write(",".join(str(round(x, 3)) if isinstance(x, float) else str(x) for x in r) + "\n")
    print("wrote results/adc.csv, adc_alias.csv, adc_ripple.csv")


if __name__ == "__main__":
    main()

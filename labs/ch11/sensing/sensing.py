"""Measuring the battery: dividers, shunts, amplifiers and anti-alias filters (Section 11.3).

  1  the voltage divider into a 3.3 V ADC, and ArduPilot's BATT_VOLT_MULT
  2  the shunt and its amplifier, BATT_AMP_PERVLT, resolution, heat and offset error
  3  op-amp gain and bandwidth
  4  aliasing: the ESC's 24 kHz ripple sampled at 1 kHz, with and without an RC filter

Run:  python3 sensing.py
"""
import numpy as np

ADC_FS, ADC_BITS = 3.3, 12
LSB = ADC_FS / 2 ** ADC_BITS


def divider(r_top, r_bot, v_in):
    v = v_in * r_bot / (r_top + r_bot)
    return v, (r_top + r_bot) / r_bot, r_top * r_bot / (r_top + r_bot)


def rc_gain(f, fc, order=1):
    return 1 / np.sqrt(1 + (f / fc) ** 2) ** order


def alias(f, fs):
    """Frequency at which a tone f appears after sampling at fs (0 ... fs/2)."""
    f = np.mod(f, fs)
    return np.minimum(f, fs - f)


def sampled_current(fs=1000.0, f_rip=24_010.0, i_dc=12.4, i_rip=2.0, fc=None, t_end=1.0):
    """The current sensor's output sampled by the ADC, with an optional first-order RC.

    A 24.01 kHz ripple (the ESC's PWM, its clock slightly off) beats with the 1 kHz
    sampling and shows up as a slow 10 Hz wobble in the readings."""
    t = np.arange(0, t_end, 1 / fs)
    g = 1.0 if fc is None else rc_gain(f_rip, fc)
    ph = 0.0 if fc is None else -np.arctan(f_rip / fc)
    return t, i_dc + g * i_rip * np.sin(2 * np.pi * f_rip * t + ph)


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    print(f"\n1  Divider 10 k / 1 k into a {ADC_BITS}-bit, {ADC_FS} V ADC")
    for v_bat in (16.8, 13.2):
        v, mult, r_th = divider(10e3, 1e3, v_bat)
        print(f"   {v_bat:4.1f} V -> {v:.3f} V at the pin; BATT_VOLT_MULT {mult:.2f}; "
              f"one count = {LSB*mult*1e3:.1f} mV of battery")
    print(f"   full scale {ADC_FS*mult:.1f} V of battery (6S full is 25.2 V: room to spare);"
          f" divider drains {16.8/11e3*1e3:.2f} mA: {5000/(16.8/11e3*1e3)/24:.0f} days"
          " to empty a 5,000 mAh pack left plugged in")
    print(f"   source resistance {r_th:.0f} ohm; with 100 nF the filter corner is "
          f"{1/(2*np.pi*r_th*100e-9):.0f} Hz")
    # 2 -------------------------------------------------------------------------------
    rs, gain = 0.5e-3, 100
    print(f"\n2  Shunt {rs*1e3:.1f} milliohm, amplifier gain {gain}")
    for i in (12.4, 34.0):
        print(f"   {i:4.1f} A: {i*rs*1e3:5.1f} mV across the shunt, {i*rs*gain:.3f} V out, "
              f"{i*i*rs:.2f} W in the shunt")
    app = 1 / (rs * gain)
    print(f"   BATT_AMP_PERVLT {app:.1f} A/V; full scale {ADC_FS*app:.0f} A; "
          f"one count = {LSB*app*1e3:.0f} mA")
    vos = 0.15e-3
    err = vos / rs
    print(f"   amplifier offset {vos*1e3:.2f} mV = {err:.2f} A of false current; over 20 min "
          f"{err*20/60*1000:.0f} mAh ({err*20/60/5*100:.1f} % of 5,000 mAh): set BATT_AMP_OFFSET")
    # 3 -------------------------------------------------------------------------------
    print("\n3  Op-amp: closed-loop bandwidth = gain-bandwidth / noise gain")
    for gbw in (1e6, 10e6):
        print(f"   GBW {gbw/1e6:.0f} MHz, gain 100: bandwidth {gbw/100/1e3:.0f} kHz")
    # 4 -------------------------------------------------------------------------------
    print("\n4  ESC ripple 2 A (amplitude) at 24.01 kHz, sampled at 1 kHz")
    print(f"   appears at {alias(24_010, 1000):.0f} Hz")
    for fc in (None, 1000.0, 100.0):
        t, x = sampled_current(fc=fc)
        lab = "no filter" if fc is None else f"RC {fc:.0f} Hz"
        g = 1 if fc is None else rc_gain(24_010, fc)
        print(f"   {lab:10s}: readings {x.min():5.2f} to {x.max():5.2f} A "
              f"(ripple x {g:.4f}, {20*np.log10(g):.0f} dB)")


if __name__ == "__main__":
    main()

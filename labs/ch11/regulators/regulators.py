"""Linear and switching regulators for RD-2 (Section 11.4).

  1  an LDO against a buck for the 5 V avionics rail from the 4S pack
  2  designing BEC 2 (the camera's 5 V): duty, inductor, capacitors, ripple
  3  the losses and junction temperature of BEC 2 against R18 (110 degC at 45 degC air)
  4  the LM2596 module of Lab 11.1 across its load range

Run:  python3 regulators.py
"""
import numpy as np

from buck_model import Buck


def ldo_loss(vin, vout, iout, iq=5e-3):
    return (vin - vout) * iout + vin * iq


def buck_design(vin_max, vout, iout, fsw, ripple_frac=0.3, dv_out=0.02):
    """Textbook continuous-mode design at the highest input voltage (largest ripple)."""
    d = vout / vin_max
    di = ripple_frac * iout
    L = (vin_max - vout) * d / (fsw * di)
    c = di / (8 * fsw * dv_out)
    return d, di, L, c


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    print("\n1  5 V at 1.0 A from the pack")
    for vin in (16.8, 14.8, 13.2):
        p_ldo = ldo_loss(vin, 5.0, 1.0)
        p_buck = 5.0 * (1 / 0.88 - 1)
        print(f"   {vin:4.1f} V in: LDO wastes {p_ldo:4.1f} W (eff {5/(vin*1.005)*100:3.0f} %);"
              f" a buck at 88 % wastes {p_buck:.2f} W")
    th = (125 - 45) / ldo_loss(16.8, 5.0, 1.0)
    print(f"   to keep the LDO below 125 degC in 45 degC air needs theta_JA <= {th:.1f} degC/W:"
          " a heat sink the size of a matchbox")

    # 2 -------------------------------------------------------------------------------
    print("\n2  BEC 2: 12.0-16.8 V in, 5.0 V, 2.0 A, synchronous buck at 500 kHz")
    d, di, L, c = buck_design(16.8, 5.0, 2.0, 500e3)
    print(f"   duty {5/16.8:.3f} at 16.8 V, {5/12:.3f} at 12 V; for 30 % ripple ({di:.2f} A) "
          f"L = {L*1e6:.1f} uH -> choose 15 uH")
    L = 15e-6
    di15 = (16.8 - 5) * (5 / 16.8) / (500e3 * L)
    print(f"   with 15 uH: ripple {di15:.2f} A p-p, peak current {2 + di15/2:.2f} A "
          "(the inductor's saturation rating must exceed this)")
    c_eff = 2 * 22e-6 * 0.6
    dv = di15 / (8 * 500e3 * c_eff) + 0.002 * di15
    print(f"   output: 2 x 22 uF ceramic, about 60 % left at 5 V of DC bias = {c_eff*1e6:.0f} uF; "
          f"ripple {dv*1e3:.1f} mV")
    for vin in (12.0, 16.8):
        dd = 5 / vin
        print(f"   input capacitor ripple current at {vin} V: {2*np.sqrt(dd*(1-dd)):.2f} A rms")

    # 3 -------------------------------------------------------------------------------
    print("\n3  BEC 2 losses (synchronous: 60 and 30 milliohm switches, 20 milliohm inductor,"
          " 0.15 W core and gate drive)")
    b = Buck(vin=16.8, fsw=500e3, L=15e-6, rdcr=0.020, cout=26e-6, esr=0.002, rload=2.5,
             vsat0=0.0, rsw=0.060, d_is=1e-12, d_n=1.0, d_rs=0.030, t_sw=20e-9, iq=1e-3,
             p_extra=0.15)
    # the "diode" of a synchronous buck is the low-side MOSFET: d_rs = its R_DS(on)
    b.d_n = 1e-6                                           # no knee voltage: a resistor
    b.set_duty_for(5.0)
    loss, pout, eta = b.losses(5.0)
    p = sum(loss.values())
    for k, v in loss.items():
        print(f"   {k:20s} {v:.3f} W")
    print(f"   total {p:.2f} W, efficiency {eta*100:.1f} %")
    for theta in (40.0, 60.0):
        print(f"   theta_JA {theta:.0f} degC/W: T_J = 45 + {p:.2f} x {theta:.0f} = {45+p*theta:.0f} degC"
              f" -> R18 {'passes' if 45 + p*theta <= 110 else 'FAILS'}")

    # 4 -------------------------------------------------------------------------------
    print("\n4  LM2596 module (Lab 11.1), 12 V in, 5 V out")
    for io in (0.5, 1.0, 2.0, 3.0):
        b = Buck(vin=12.0, rload=5.0 / io)
        b.set_duty_for(5.0)
        loss, pout, eta = b.losses(5.0)
        print(f"   {io:3.1f} A: duty {b.duty:.3f}, ripple {b.ripple_pp(5.0):.2f} A p-p, "
              f"loss {sum(loss.values()):.2f} W, efficiency {eta*100:.1f} %")


if __name__ == "__main__":
    main()

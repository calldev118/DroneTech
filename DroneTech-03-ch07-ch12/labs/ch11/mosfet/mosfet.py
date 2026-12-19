"""MOSFETs as switches on a drone (Chapter 11, Section 11.2).

  1  a logic-level MOSFET switching a spray pump from a flight-controller pin
  2  what happens when an inductive load is switched off without a diode
  3  one ESC MOSFET: the switching edges from ngspice (spice/mosfet_switch.cir)
  4  conduction and switching loss against PWM frequency, and the junction temperature

Run:  python3 mosfet.py          (part 3 needs ngspice; see labs/ch11/README.md)
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "spice"))

# AO3400A (Alpha & Omega, SOT-23, 30 V): datasheet maximum R_DS(on)
AO3400A_RDS = {10.0: 0.0265, 4.5: 0.032, 2.5: 0.048}
SOT23_THETA_JA = 100.0          # degC/W on a small pad (datasheet class value)

# the generic 40 V ESC MOSFET of spice/mosfet_switch.cir
RDS_25 = 1.9e-3                 # ohm at Vgs 10 V, 25 degC, measured from the simulation
RDS_TC = 1.6                    # R_DS(on) at 100 degC / at 25 degC (typical datasheet curve)
L_MOTOR = 30e-6                 # winding inductance seen by the ESC, H (typical size; Ch 13 measures)


def rds_at(vgs, table=AO3400A_RDS):
    """Interpolate a datasheet R_DS(on) table in 1/(Vgs) (good enough between points)."""
    v = np.array(sorted(table))
    r = np.array([table[k] for k in v])
    return float(np.interp(1 / vgs, 1 / v[::-1], r[::-1]))


def switching_edges():
    """Run the ngspice switching test; return energies, gate charge and the waveforms."""
    from spice import run
    d = run("mosfet_switch.cir", ["v(drv)", "v(g)", "v(d)", "i(vid)"])
    t, vdrv, vg, vd, i_d = d["time"], d["v(drv)"], d["v(g)"], d["v(d)"], d["i(vid)"]
    p = vd * i_d
    on = (t > 190e-9) & (t < 600e-9)
    off = (t > 1.19e-6) & (t < 1.6e-6)
    ig = (vdrv - vg) / 4.7
    qg = np.trapezoid(ig[on], t[on])
    return dict(t=t, vg=vg, vd=vd, i_d=i_d, p=p,
                e_on=np.trapezoid(p[on], t[on]), e_off=np.trapezoid(p[off], t[off]), qg=qg)


def esc_leg_loss(i, v, f_pwm, duty, e_sw_16v_10a, rds=RDS_25 * RDS_TC, t_dead=200e-9, vf=0.8):
    """Losses in one half-bridge leg (high and low MOSFET) carrying i amps at duty.

    Switching energy scales with V and I from the simulated 16 V, 10 A edge pair."""
    cond_hi = duty * i ** 2 * rds
    cond_lo = (1 - duty) * i ** 2 * rds
    sw = e_sw_16v_10a * (v / 16) * (i / 10) * f_pwm
    dead = 2 * t_dead * f_pwm * vf * i
    return cond_hi, cond_lo, sw, dead


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    print("\n1  Spray pump, 2.0 A from the 4S battery, switched by a 3.3 V pin through an AO3400A")
    r = rds_at(3.3)
    p = 2.0 ** 2 * r
    print(f"   R_DS(on) at 3.3 V about {r*1e3:.0f} milliohm (datasheet max: 32 at 4.5 V, 48 at 2.5 V)")
    print(f"   loss {p:.2f} W, junction rise {p*SOT23_THETA_JA:.0f} degC on a small pad; "
          "R_DS(on) is promised only down to 2.5 V: a lower pin voltage needs a gate driver")
    # 2 -------------------------------------------------------------------------------
    print("\n2  Switching the pump off with no diode")
    L, I, t_off = 1e-3, 2.0, 50e-9
    print(f"   L di/dt = {L*1e3:.0f} mH x {I} A / {t_off*1e9:.0f} ns = {L*I/t_off/1e3:.0f} kV "
          f"(attempted): the MOSFET avalanches and absorbs 1/2 L I^2 = {0.5*L*I*I*1e3:.1f} mJ "
          "every time; with a diode the drain stops at the battery voltage + 0.7 V")
    # 3 -------------------------------------------------------------------------------
    print("\n3  ESC MOSFET edges from ngspice (16 V, 10 A, 4.7 ohm gate resistor)")
    try:
        s = switching_edges()
    except FileNotFoundError as e:
        print("   ", e)
        return
    e_sw = s["e_on"] + s["e_off"]
    print(f"   E_on {s['e_on']*1e6:.2f} uJ, E_off {s['e_off']*1e6:.2f} uJ, "
          f"gate charge to 10 V {s['qg']*1e9:.0f} nC; peak V_DS {s['vd'].max():.1f} V")
    # 4 -------------------------------------------------------------------------------
    print("\n4  One ESC leg at full throttle (10 A, 16 V, duty 0.85) against PWM frequency")
    for f in (8e3, 24e3, 48e3, 96e3):
        hi, lo, sw, dead = esc_leg_loss(10, 16, f, 0.85, e_sw)
        tot = hi + lo + sw + dead
        ripple = 16 * 0.85 * 0.15 / (L_MOTOR * f)
        print(f"   {f/1e3:5.0f} kHz: conduction {hi+lo:.3f} W, switching {sw:.3f} W, "
              f"dead time {dead:.3f} W, total {tot:.3f} W; motor ripple {ripple:.1f} A p-p")
    qg = s["qg"]
    print(f"   gate drive at 24 kHz: {qg*10*24e3*1e3:.1f} mW per MOSFET, "
          f"average driver current {qg*24e3*1e3:.2f} mA (peaks of {10/(4.7+1.2):.1f} A)")


if __name__ == "__main__":
    main()

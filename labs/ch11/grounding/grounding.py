"""Grounding and decoupling on RD-2 (Section 11.5).

  1  a shared ground wire: the flight controller's ground is not the battery's ground
  2  a ground loop through an ESC's signal wire
  3  capacitor impedance against frequency: why decoupling uses several capacitors
  4  the ESC's input: no capacitor, a ceramic only, and a low-ESR electrolytic (ngspice)

Run:  python3 grounding.py          (part 4 needs ngspice; see labs/ch11/README.md)
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "spice"))
import elec as E  # noqa: E402

CAPS = {  # name: (C, ESR, ESL)
    "100 nF ceramic (0402)": (100e-9, 0.020, 0.4e-9),
    "10 uF ceramic (1206)": (10e-6, 0.003, 1.0e-9),
    "470 uF low-ESR electrolytic": (470e-6, 0.030, 10e-9),
}


def z_cap(f, c, esr, esl):
    w = 2 * np.pi * f
    return esr + 1j * (w * esl - 1 / (w * c))


def esc_input_cases():
    from spice import run
    cases = [("no capacitor", 1e-12, 1e-12), ("10 uF ceramic only", 1e-12, 10e-6),
             ("470 uF low-ESR + 10 uF", 470e-6, 10e-6)]
    out = []
    for label, cb, cc in cases:
        d = run("esc_input.cir", ["v(esc)", "i(lw)"], params={"CBULK": cb, "CCER": cc})
        out.append((label, d))
    return out


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    r_gh = 0.150 * E.r_per_m(26) / 2                 # two 26 AWG ground wires, 150 mm, in parallel
    v_off = E.I_AVIONICS * r_gh
    print(f"\n1  Power-module cable: two 26 AWG grounds, 150 mm: {r_gh*1e3:.1f} milliohm")
    print(f"   {E.I_AVIONICS} A of avionics current lifts the FC's ground by {v_off*1e3:.1f} mV:"
          f" voltage reading {v_off*11:.2f} V low, current reading {v_off*20:.2f} A wrong")
    print("   (constant parts are calibrated out; the part that changes with load is not)")
    # 2 -------------------------------------------------------------------------------
    r_sig = 0.25 * E.r_per_m(28)                     # ESC signal ground, 28 AWG, 250 mm
    r_pwr = 0.150 * E.r_per_m(18) + 1.0e-3            # ESC power negative and its contact
    i_esc = 8.5
    share = r_pwr / (r_pwr + r_sig)
    print(f"\n2  ESC negative {r_pwr*1e3:.1f} milliohm vs signal ground {r_sig*1e3:.0f} milliohm")
    print(f"   at {i_esc} A, {share*100:.1f} % ({share*i_esc:.2f} A) returns through the signal wire"
          f" and the FC's ground plane; the signal ground bounces {i_esc*r_pwr*1e3:.0f} mV"
          " with every PWM edge")
    # 3 -------------------------------------------------------------------------------
    print("\n3  Capacitor impedance (ohm)")
    f = np.array([1e3, 24e3, 100e3, 1e6, 10e6, 100e6])
    print("   " + " " * 30 + "".join(f"{x:>10.0e}" for x in f))
    for name, (c, esr, esl) in CAPS.items():
        z = np.abs(z_cap(f, c, esr, esl))
        srf = 1 / (2 * np.pi * np.sqrt(c * esl))
        print(f"   {name:30s}" + "".join(f"{x:10.4f}" for x in z) + f"   SRF {srf/1e6:.2f} MHz")
    # 4 -------------------------------------------------------------------------------
    print("\n4  ESC input, hover (6.3 A winding current, duty 0.49, 24 kHz), 0.35 uH leads")
    try:
        cases = esc_input_cases()
    except FileNotFoundError as e:
        print("   ", e)
        return
    for label, d in cases:
        v, i = d["v(esc)"], d["i(lw)"]
        print(f"   {label:24s}: {v.min():6.2f} to {v.max():6.2f} V; lead current "
              f"{i.min():5.2f} to {i.max():5.2f} A")
    d = 0.49
    print(f"   capacitor ripple current {E.I_PHASE_HOVER*np.sqrt(d*(1-d)):.2f} A rms per ESC in hover,"
          f" {E.I_PHASE_FULL*np.sqrt(0.85*0.15):.2f} A at full throttle")


if __name__ == "__main__":
    main()

"""Continuity and Bernoulli (Section 6.1): the hose, the pitot tube, the limits.

    python3 flow.py

1. A garden hose with and without a thumb over the end (Worked example 6.1).
2. RD-3's pitot tube: dynamic pressure, the sensor's resolution, and indicated
   against true airspeed at Leh (Worked example 6.2).
3. When Bernoulli stops working: compressibility against Mach number.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import aero  # noqa: E402

RHO_W = aero.RHO_WATER


def hose(d_hose=0.0127, flow_lpm=15.0, a_thumb=20e-6, height=1.0):
    a1 = math.pi * d_hose ** 2 / 4
    q = flow_lpm / 60_000                        # m^3/s
    v1, v2 = q / a1, q / a_thumb
    dp = 0.5 * RHO_W * (v2 ** 2 - v1 ** 2)       # Bernoulli: extra pressure needed
    t = math.sqrt(2 * height / aero.G)           # time to fall 'height'
    return {"a1": a1, "q": q, "v1": v1, "v2": v2, "dp": dp, "reach1": v1 * t, "reach2": v2 * t}


def pitot_q(v, rho=aero.RHO0):
    return 0.5 * rho * v ** 2


def ms4525_pa_per_count():
    """TE MS4525DO, +/-1 psi range: 14-bit output from 10 % to 90 % of full scale."""
    span_pa = 2 * 6894.76
    counts = 0.8 * 2 ** 14
    return span_pa / counts


def mach_density_change(m):
    """Fractional density change at a stagnation point, isentropic flow, gamma 1.4."""
    return (1 + 0.2 * m ** 2) ** 2.5 - 1


def main():
    h = hose()
    print("1. Garden hose, 1/2 inch (12.7 mm bore), 15 litres per minute, nozzle 1 m up")
    print(f"   open end: area {h['a1'] * 1e6:.0f} mm^2, speed {h['v1']:.2f} m/s, reaches "
          f"{h['reach1']:.2f} m")
    print(f"   thumb leaves 20 mm^2: speed {h['v2']:.1f} m/s, reaches {h['reach2']:.1f} m")
    print(f"   pressure needed behind the thumb (Bernoulli): {h['dp'] / 1000:.1f} kPa "
          f"= {h['dp'] / 1e5:.2f} bar")
    print(f"   (an overhead tank 10 m above the tap gives "
          f"{RHO_W * aero.G * 10 / 1e5:.2f} bar)\n")

    print("2. RD-3's pitot tube")
    cnt = ms4525_pa_per_count()
    for v in (5, 10, 16, 25):
        q = pitot_q(v)
        dv = cnt / (aero.RHO0 * v)               # dq = rho v dv
        print(f"   {v:2d} m/s: dynamic pressure {q:6.1f} Pa = {q / cnt:5.0f} sensor counts;"
              f" one count = {dv:.3f} m/s")
    sigma = 0.625                                 # Leh, summer day (Ch 5)
    ias = 16.0
    print(f"   at Leh (sigma {sigma}): indicated {ias:.0f} m/s means true airspeed "
          f"{ias / math.sqrt(sigma):.1f} m/s\n")

    print("3. Compressibility: density change at the nose of a body")
    for m in (0.1, 0.2, 0.3, 0.5, 0.8):
        print(f"   Mach {m:.1f} ({m * 340.3:5.0f} m/s at sea level): "
              f"{mach_density_change(m) * 100:5.1f} %")
    tip = 2 * math.pi * aero.RD2_RPM_HOVER / 60 * aero.RD2_PROP_R
    print(f"   RD-2's propeller tip in hover: {tip:.0f} m/s = Mach {tip / 340.3:.2f}")


if __name__ == "__main__":
    main()

"""RD-3's performance: power curve, best endurance and best range speeds, range in
wind, crosswind crab angle, top speed and climb.

Worked example 8.7 (Section 8.4). Run: python3 performance/rd3_perf.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402

ETA = f.RD3_ETA_P * f.RD3_ETA_ME        # battery to air, 0.62


def power(v, rho=f.RHO0):
    """Drag (N), power to the air (W) and battery power (W) in level flight."""
    q = 0.5 * rho * v ** 2
    cl = f.RD3_W / (q * f.RD3_S)
    d = q * f.RD3_S * f.rd3_cd(cl)
    return d, d * v, d * v / ETA, cl


def stall(rho=f.RHO0):
    return math.sqrt(2 * f.RD3_W / (rho * f.RD3_S * f.RD3_CLMAX))


def best(headwind=0.0, v_min=None, rho=f.RHO0):
    v_min = v_min or 1.3 * stall(rho)
    vs = [v_min + i * 0.01 for i in range(int((30 - v_min) / 0.01))]
    be = min(vs, key=lambda v: power(v, rho)[1])
    br = max((v for v in vs if v > headwind), key=lambda v: (v - headwind) / power(v, rho)[1])
    return be, br


def main():
    vs = stall()
    print(f"RD-3: stall {vs:.2f} m/s, slowest commanded speed 1.3 Vs = {1.3 * vs:.2f} m/s (R26)")
    k, cd0 = f.RD3_K, f.RD3_CD0
    cl_md, cl_mp = math.sqrt(cd0 / k), math.sqrt(3 * cd0 / k)
    v_md = math.sqrt(2 * f.RD3_W / (f.RHO0 * f.RD3_S * cl_md))
    v_mp = math.sqrt(2 * f.RD3_W / (f.RHO0 * f.RD3_S * cl_mp))
    print(f"minimum drag (best L/D): CL {cl_md:.3f}, {v_md:.2f} m/s; minimum power: CL {cl_mp:.3f},"
          f" {v_mp:.2f} m/s (below the stall, {f.RD3_CLMAX:.3f} is the most the wing gives)")
    e = f.RD3_E_USABLE
    print(" V    drag   P_air  P_batt  endur(min)  range(km)")
    for v in (12.5, 14, 16, 18, 20, 22, 25):
        d, pa, pb, cl = power(v)
        t = e / pb * 60
        print(f"{v:4.1f} {d:6.2f} {pa:7.1f} {pb:7.1f} {t:10.1f} {v * t * 60 / 1000:10.1f}")
    be, br = best()
    for name, v in (("best endurance", be), ("best range", br), ("cruise (Ch 1)", 16.0)):
        d, pa, pb, _ = power(v)
        t = e / pb * 60
        print(f"{name:15s} {v:5.2f} m/s: {pb:5.1f} W, {t:5.1f} min, {v * t * 60 / 1000:5.1f} km")
    for hw in (4, 8):
        _, brw = best(headwind=hw)
        for v in (brw, 16.0):
            pb = power(v)[2]
            print(f"  headwind {hw} m/s at {v:5.2f} m/s: ground speed {v - hw:5.2f}, ground range"
                  f" {(v - hw) * e / pb * 3.6:5.1f} km")
    # out and back in a wind: the round trip always loses
    for wind in (4, 8):
        v = 16.0
        ratio = (v ** 2 - wind ** 2) / v ** 2
        print(f"out and back at 16 m/s with {wind} m/s along the track: radius x {ratio:.3f}")
    # crosswind on a mapping line
    for wind in (4, 8):
        crab = math.degrees(math.asin(wind / 16))
        gs = math.sqrt(16 ** 2 - wind ** 2)
        print(f"crosswind {wind} m/s at 16 m/s: crab {crab:.1f} deg, ground speed {gs:.2f} m/s")
    # top speed at full power
    p_av = f.RD3_P_SHAFT_MAX * f.RD3_ETA_P
    lo, hi = 16.0, 50.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if power(mid)[1] < p_av else (lo, mid)
    print(f"full power {f.RD3_P_SHAFT_MAX:.0f} W shaft -> {p_av:.0f} W to the air: top level speed {lo:.1f} m/s")
    # altitude: Leh in summer
    rho = 1.225 * 0.625
    bel, brl = best(rho=rho)
    print(f"Leh (rho {rho:.3f}): stall {stall(rho):.2f} m/s true, best range {brl:.2f} m/s,"
          f" power at 16 m/s IAS = {16 / math.sqrt(0.625):.1f} m/s TAS: {power(16 / math.sqrt(0.625), rho)[2]:.1f} W")


if __name__ == "__main__":
    main()

"""How RD-3 flies: level flight, climb, glide and turns.

Worked examples 8.4 and 8.5 (Section 8.3). Run: python3 fixedwing/fixedwing.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402


def level(v, rho=f.RHO0, n=1.0):
    """Lift coefficient, drag coefficient, drag (N) and power to the air (W) at load factor n."""
    q = 0.5 * rho * v ** 2
    cl = n * f.RD3_W / (q * f.RD3_S)
    cd = f.rd3_cd(cl)
    d = q * f.RD3_S * cd
    return cl, cd, d, d * v


def stall_speed(n=1.0, rho=f.RHO0):
    return math.sqrt(2 * n * f.RD3_W / (rho * f.RD3_S * f.RD3_CLMAX))


def turn(v, bank_deg):
    """Load factor, radius (m), turn rate (deg/s) and time for 360 deg in a level turn."""
    phi = math.radians(bank_deg)
    n = 1 / math.cos(phi)
    r = v ** 2 / (f.G * math.tan(phi))
    rate = v / r
    return n, r, math.degrees(rate), 2 * math.pi / rate


def climb_rate(v, p_shaft=f.RD3_P_SHAFT_MAX, rho=f.RHO0):
    """Steady climb from excess power (small climb angles)."""
    _, _, d, p_req = level(v, rho)
    return (f.RD3_ETA_P * p_shaft - p_req) / f.RD3_W


def main():
    w = f.RD3_W
    vs = stall_speed()
    print(f"RD-3: weight {w:.2f} N, wing loading {w / f.RD3_S:.1f} N/m^2, stall {vs:.2f} m/s (CLmax {f.RD3_CLMAX})")
    # level flight at the cruise speed
    cl, cd, d, p = level(16)
    print(f"16 m/s level: CL {cl:.3f}, CD {cd:.4f}, L/D {cl / cd:.1f}, drag {d:.2f} N, {p:.1f} W to the air,"
          f" {p / f.RD3_ETA_P:.1f} W shaft, {p / f.RD3_ETA_P / f.RD3_ETA_ME:.1f} W electrical")
    # climb (Worked example 8.4)
    for v in (12.5, 14, 16, 20):
        rc = climb_rate(v)
        print(f"climb at {v:4.1f} m/s, full power ({f.RD3_P_SHAFT_MAX:.0f} W shaft): {rc:.2f} m/s,"
              f" angle {math.degrees(math.asin(min(rc / v, 1))):.1f} deg")
    # glide
    for v in (12.15, 16):
        cl, cd, d, p = level(v)
        g = math.atan(cd / cl)
        print(f"glide at {v:5.2f} m/s: angle {math.degrees(g):.2f} deg, sink {v * math.sin(g):.2f} m/s,"
              f" 120 m -> {120 / math.tan(g):,.0f} m")
    # glide in an 8 m/s headwind and tailwind at best L/D speed
    cl, cd, _, _ = level(12.15)
    sink = 12.15 * cd / cl
    for wind in (-8, 0, 8):
        gs = 12.15 - wind
        print(f"  wind {wind:+d} m/s (head +): ground speed {gs:.2f}, distance from 120 m {120 / sink * gs:,.0f} m")
    # turns (Worked example 8.5)
    for bank in (15, 30, 45, 60):
        n, r, rate, t360 = turn(16, bank)
        _, _, d, p = level(16, n=n)
        print(f"turn 16 m/s bank {bank:2d}: n {n:.3f}, radius {r:5.1f} m, rate {rate:4.1f} deg/s,"
              f" 360 in {t360:4.1f} s, stall {stall_speed(n):5.2f} m/s, drag {d:.2f} N")
    # turnaround at the end of a mapping line, 60 m between lines
    r = 30.0
    bank = math.degrees(math.atan(16 ** 2 / (f.G * r)))
    print(f"U-turn of radius {r:.0f} m at 16 m/s needs {bank:.0f} deg of bank"
          f" (ArduPlane ROLL_LIMIT_DEG default 45)")
    print(f"minimum radius at 45 deg: {turn(16, 45)[1]:.1f} m at 16 m/s, {turn(12.5, 45)[1]:.1f} m at 12.5 m/s")


if __name__ == "__main__":
    main()

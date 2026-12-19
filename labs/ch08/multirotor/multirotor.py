"""How RD-2 flies: tilt to accelerate, tilt to fly steadily against drag, the top
speed allowed by the autopilot's lean limit, turns, and what happens with no
control at all (one motor 1 % strong). Also the numbers behind two myths.

Worked examples 8.2 and 8.3 (Section 8.2). Run: python3 multirotor/multirotor.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402


def tilt_for_speed(v, rho=f.RHO0, mass=f.RD2_MASS, cda=f.RD2_F):
    """Steady level flight: thrust tilted so that its forward part equals the drag."""
    d = 0.5 * rho * v ** 2 * cda
    w = mass * f.G
    return math.degrees(math.atan2(d, w)), math.hypot(w, d), d


def speed_at_tilt(tilt_deg, rho=f.RHO0, mass=f.RD2_MASS, cda=f.RD2_F):
    d = mass * f.G * math.tan(math.radians(tilt_deg))
    return math.sqrt(2 * d / (rho * cda))


def open_loop(dT_frac=0.01, t_end=2.0, dt=0.001):
    """One motor (front-right) 1 % strong, no controller: roll, pitch and drift."""
    dT = dT_frac * f.RD2_W / 4
    m_roll = -dT * f.RD2_ARM_S       # front-right motor: rolls left (negative) ...
    m_pitch = dT * f.RD2_ARM_S       # ... and pitches nose-up
    p = q = phi = th = 0.0
    vy = vx = y = x = 0.0
    out = []
    t = 0.0
    while t <= t_end + 1e-9:
        out.append((t, math.degrees(phi), math.degrees(th), x, y))
        p += m_roll / f.RD2_IXX * dt
        q += m_pitch / f.RD2_IYY * dt
        phi += p * dt
        th += q * dt
        # the thrust (still equal to the weight) tilts with the body
        vy += f.G * math.tan(phi) * dt          # roll right -> accelerate right
        vx += -f.G * math.tan(th) * dt          # nose up -> accelerate backwards
        y += vy * dt
        x += vx * dt
        t += dt
    return out


def main():
    w = f.RD2_W
    print(f"RD-2: weight {w:.2f} N, drag area {f.RD2_F} m^2 (Ch 4)")
    # --- Worked example 8.2: tilt to accelerate and to cruise
    for th in (10, 20, 30):
        a = f.G * math.tan(math.radians(th))
        print(f"tilt {th:2d} deg: acceleration {a:.2f} m/s^2, thrust {1 / math.cos(math.radians(th)):.3f} x weight,"
              f" 0 -> 10 m/s in {10 / a:.1f} s (no drag)")
    for v in (5, 8, 10, 15):
        tilt, t, d = tilt_for_speed(v)
        print(f"steady {v:2d} m/s: drag {d:.2f} N, tilt {tilt:.1f} deg, thrust {t:.2f} N ({t / w:.3f} W)")
    for lim, who in ((30, "ArduCopter ATC_ANGLE_MAX"), (45, "PX4 MPC_TILTMAX_AIR")):
        v = speed_at_tilt(lim)
        print(f"{who} {lim} deg: top airspeed {v:.1f} m/s; thrust per motor"
              f" {w / math.cos(math.radians(lim)) / 4:.2f} N")
    print(f"R5 wind 8 m/s: tilt {tilt_for_speed(8)[0]:.1f} deg; same at the R4 corner (rho 1.000):"
          f" {tilt_for_speed(8, rho=1.0)[0]:.1f} deg")
    # turns
    for v, r in ((10, 20), (5, 10)):
        bank = math.degrees(math.atan(v ** 2 / (f.G * r)))
        print(f"turn at {v} m/s, radius {r} m: sideways acceleration {v ** 2 / r:.1f} m/s^2, bank {bank:.0f} deg")
    # --- Worked example 8.3: no control
    print("\nOne motor 1 % strong, no controller:")
    for t, phi, th, x, y in open_loop():
        if abs(t * 4 - round(t * 4)) < 1e-6:
            print(f"  t {t:4.2f} s: roll {phi:6.1f} deg, pitch {th:6.1f} deg, drift forward {x:6.2f} m, right {y:6.2f} m")
    m = 0.01 * w / 4 * f.RD2_ARM_S
    print(f"  moment {m:.5f} N m each about roll and pitch;"
          f" roll acceleration {m / f.RD2_IXX:.3f} rad/s^2")
    # --- the gyroscope myth
    i_spin = 0.0477 / (6017 * math.pi / 30)      # kg m^2, propeller + bell (Ch 5: 0.0477 N m s at 6,017 rpm)
    h_prop = i_spin * f.rd2_hover_measured()[0] * math.pi / 30   # at today's hover rpm
    print(f"\nAngular momentum: one rotor {h_prop:.4f} N m s; two CW + two CCW: {2 * h_prop - 2 * h_prop:.4f} N m s")
    print(f"A single rotor would precess at {m / h_prop:.3f} rad/s under the same moment: it never rights itself")


if __name__ == "__main__":
    main()

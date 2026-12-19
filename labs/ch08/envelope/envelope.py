"""Flight envelopes: RD-3's V-n diagram with gust lines, and RD-2's envelope of
airspeed and vertical speed.

Worked example 8.11 (Section 8.7). Run: python3 envelope/envelope.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "performance"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "stability"))
import flight as f  # noqa: E402
import rd2_perf  # noqa: E402
import static as st  # noqa: E402

N_POS, N_NEG = 4.0, -2.0        # limit load factors (provisional; structure Ch 9)
CL_MIN = -0.6                   # most negative lift coefficient of the wing (estimate)
V_C = 22.0                      # m/s, highest commanded speed (ArduPlane AIRSPEED_MAX default)
V_D = 1.25 * V_C                # m/s, design dive speed


def vn_lines(rho=f.RHO0):
    vs = math.sqrt(2 * f.RD3_W / (rho * f.RD3_S * f.RD3_CLMAX))
    vs_neg = vs * math.sqrt(f.RD3_CLMAX / -CL_MIN)
    v_a = vs * math.sqrt(N_POS)
    return vs, vs_neg, v_a


def gust_dn(v, u, rho=f.RHO0):
    """Load factor change from a sharp-edged gust u, with the Pratt-Walker alleviation factor."""
    a = st.cl_alpha()
    ws = f.RD3_W / f.RD3_S
    mu = 2 * ws / (rho * f.RD3_C * a * f.G)
    kg = 0.88 * mu / (5.3 + mu)
    return kg * rho * v * a * u / (2 * ws), kg, mu


def rd2_envelope(quad=None, p_avail=None):
    """Highest climb rate against airspeed at full power."""
    q = quad or rd2_perf.Quad()
    rpm = f.rotor.rpm_for_thrust(f.rotor.PROP, 2 * q.w / 4)
    if p_avail is None:
        p_avail = 4 * f.rotor.thrust_power(f.rotor.PROP, rpm)[1]
    out = []
    for i in range(0, 50):
        v = i * 0.5
        if q.power(v)["p"] >= p_avail or not q.thrust_ok(v, 0.0, rpm):
            break
        lo, hi = 0.0, 20.0
        for _ in range(50):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if q.power(v, mid)["p"] < p_avail else (lo, mid)
        out.append((v, lo, q.max_climb_thrust(rpm, v)))     # power limit, thrust limit
    return out, p_avail


def main():
    vs, vs_neg, v_a = vn_lines()
    print(f"RD-3 V-n: stall {vs:.2f} m/s; manoeuvring speed V_A = Vs sqrt({N_POS:.0f}) = {v_a:.2f} m/s;"
          f" negative stall {vs_neg:.2f} m/s (CL {CL_MIN}); V_C {V_C}, V_D {V_D:.1f} m/s")
    for v in (16, V_C, V_D):
        print(f"  most load the wing can make at {v:.1f} m/s: {(v / vs) ** 2:.2f} g")
    for u in (5, 10, 15.2):
        for v in (16, V_C):
            dn, kg, mu = gust_dn(v, u)
            print(f"  gust {u:4.1f} m/s at {v:4.1f} m/s: n = 1 + {dn:.2f} = {1 + dn:.2f}"
                  f" (stall limit {(v / vs) ** 2:.2f}; K_g {kg:.3f}, mu {mu:.2f})")
    env, p_av = rd2_envelope()
    print(f"\nRD-2 at full power ({p_av:.0f} W shaft): highest climb rate against airspeed"
          " (power limit / propeller thrust limit)")
    print("  " + ", ".join(f"{v:.0f}: {c:.1f}/{t:.1f}" for v, c, t in env[::4]))
    print(f"  top level speed about {env[-1][0]:.1f} m/s")
    print("Autopilot defaults: ArduCopter ATC_ANGLE_MAX 30 deg, WP_SPD 10 m/s, PILOT_SPD_UP 2.5 m/s,"
          " WP_SPD_DN 1.5 m/s; PX4 MPC_TILTMAX_AIR 45 deg, MPC_XY_VEL_MAX 12 m/s, MPC_Z_VEL_MAX_UP 3 m/s,"
          " MPC_Z_VEL_MAX_DN 1.5 m/s")


if __name__ == "__main__":
    main()

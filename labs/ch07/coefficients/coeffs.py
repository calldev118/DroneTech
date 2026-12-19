"""Thrust and power coefficients, figure of merit, scaling laws, dynamic
thrust and advance ratio, from the UIUC wind-tunnel data.

Worked examples 7.3 (propeller size), 7.6 (RD-2 on the thrust stand) and
7.7 (RD-3's cruise propeller).  Run:  python3 coefficients/coeffs.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

RHO = rotor.RHO0


def at_thrust(prop, thrust, rho=RHO):
    """Static operating point of a propeller that gives `thrust`."""
    rpm = rotor.rpm_for_thrust(prop, thrust, rho)
    r, ct, cp = rotor.static(prop)
    CT, CP = np.interp(rpm, r, ct), np.interp(rpm, r, cp)
    d = rotor.diameter(prop)
    n = rpm / 60
    P = CP * rho * n ** 3 * d ** 5
    return dict(rpm=rpm, CT=CT, CP=CP, P=P, Q=P / (2 * math.pi * n), D=d,
                FM=rotor.figure_of_merit(CT, CP), tip=math.pi * d * n,
                in_range=r[0] <= rpm <= r[-1])


def cruise_point(prop, rpm_file, v, thrust, rho=RHO):
    """Forward-flight operating point from one measured CT(J), CP(J) curve.
    The rpm that gives the thrust at speed v satisfies CT(J)/J^2 = T/(rho v^2 D^2)."""
    J, ct, cp, eta = rotor.dynamic(prop)[rpm_file]
    d = rotor.diameter(prop)
    target = thrust / (rho * v ** 2 * d ** 2)
    f = ct / J ** 2 - target                      # falls as J rises
    if f[0] < 0 or f[-1] > 0:
        return None
    k = int(np.where(f < 0)[0][0])
    t = f[k - 1] / (f[k - 1] - f[k])
    j = J[k - 1] + t * (J[k] - J[k - 1])
    n = v / (j * d)
    CT, CP, et = (np.interp(j, J, a) for a in (ct, cp, eta))
    P = CP * rho * n ** 3 * d ** 5
    return dict(J=j, rpm=n * 60, CT=CT, CP=CP, eta=et, P=P, D=d)


def main():
    T = rotor.RD2_T_HOVER
    print("1. RD-2's propeller (APC SF 10 x 4.7) in hover, from the measured static data")
    h = at_thrust(rotor.PROP, T)
    print(f"   {T:.3f} N at {h['rpm']:.0f} rpm: CT {h['CT']:.4f}, CP {h['CP']:.4f}, shaft power"
          f" {h['P']:.2f} W, torque {h['Q']:.4f} N m, FM {h['FM']:.3f}")
    ct_r, cp_r = h["CT"] * 4 / math.pi ** 3, h["CP"] * 4 / math.pi ** 4
    print(f"   rotor convention: Ct = {ct_r:.5f}, Cp = {cp_r:.6f}; FM = Ct^1.5/(sqrt2 Cp) = "
          f"{ct_r ** 1.5 / (math.sqrt(2) * cp_r):.3f}")
    k = T / h["rpm"] ** 2
    print(f"   thrust constant k = T/rpm^2 = {k:.3e} N/rpm^2 (Ch 3 practice fit 1.193e-07)")
    pe = 4 * h["P"] / rotor.RD2_ETA_ME
    print(f"   four rotors: shaft {4 * h['P']:.1f} W, electrical (eta 0.80) {pe:.1f} W, endurance "
          f"{rotor.RD2_PACK_WH * rotor.RD2_USABLE / pe * 60:.1f} min; {T / (h['P'] / 0.8) / 9.807 * 1000:.1f} g/W")
    for sig, name in ((0.816, "R4 corner, 1,000 m and 40 C"), (0.625, "Leh in summer")):
        hs = at_thrust(rotor.PROP, T, RHO * sig)
        pe_s = 4 * hs["P"] / rotor.RD2_ETA_ME
        print(f"   {name} (sigma {sig}): {hs['rpm']:.0f} rpm (x{hs['rpm'] / h['rpm']:.3f}), "
              f"{pe_s:.0f} W (x{pe_s / pe:.3f}), {rotor.RD2_PACK_WH * rotor.RD2_USABLE / pe_s * 60:.1f} min")
    T2 = 2.0 * rotor.G / 4
    h2 = at_thrust(rotor.PROP, T2)
    pe2 = 4 * h2["P"] / rotor.RD2_ETA_ME
    print(f"   at the 2.0 kg limit (R1): {h2['rpm']:.0f} rpm, {pe2:.0f} W, "
          f"{rotor.RD2_PACK_WH * rotor.RD2_USABLE / pe2 * 60:.1f} min")
    tw2 = at_thrust(rotor.PROP, 2 * T)
    print(f"   T/W = 2 needs {2 * T:.2f} N per rotor: {tw2['rpm']:.0f} rpm, {tw2['P']:.0f} W shaft;"
          f" APC limits for 10 in: Slow Flyer 65,000/10 = 6,500 rpm, multirotor 105,000/10 = 10,500 rpm")

    print("\n2. Scaling laws at constant CT, CP (fan laws): T ~ n^2, P ~ n^3")
    for f in (1.1, 1.2, 1.414):
        print(f"   rpm x{f:.3f}: thrust x{f ** 2:.2f}, power x{f ** 3:.2f}")
    r, ct, cp = rotor.static(rotor.PROP)
    print(f"   measured CT rises from {ct[0]:.4f} at {r[0]:.0f} rpm to {ct[-1]:.4f} at {r[-1]:.0f}"
          f" rpm (+{(ct[-1] / ct[0] - 1) * 100:.0f} %): the Reynolds-number effect of Chapter 6")
    print("   FM at " + ", ".join(f"{rr:.0f} rpm {rotor.figure_of_merit(c1, c2):.3f}"
                                 for rr, c1, c2 in zip(r[::3], ct[::3], cp[::3])))

    print("\n3. The same 4.32 N from different propellers (measured static data)")
    for p in ("da4022_9x6.75", rotor.PROP, "apcsf_10x7", "apce_12x6", "apce_13x65"):
        a = at_thrust(p, T)
        ideal = rotor.ideal_power(T, math.pi * a["D"] ** 2 / 4)
        flag = "" if a["in_range"] else "  (rpm below the tested range: CT, CP extrapolated)"
        print(f"   {p:18s} D {a['D'] / 0.0254:4.1f} in: {a['rpm']:5.0f} rpm, tip {a['tip']:5.1f} m/s, "
              f"P {a['P']:5.2f} W (ideal {ideal:5.2f}), FM {a['FM']:.3f}{flag}")

    print("\n4. Blade count, Selig DA4022 9 x 6.75 (same blades, 2, 3 and 4 on the hub)")
    for p in ("da4022_9x6.75", "da4022_9x6.75_3b", "da4022_9x6.75_4b"):
        a = at_thrust(p, T)
        flag = "" if a["in_range"] else " (extrapolated)"
        print(f"   {p:18s}: {a['rpm']:5.0f} rpm, tip {a['tip']:5.1f} m/s, P {a['P']:5.2f} W, "
              f"FM {a['FM']:.3f}{flag}")

    print("\n5. Forward flight (axial): RD-2's propeller at 5,018 rpm")
    J, ct, cp, eta = rotor.dynamic(rotor.PROP)[5018]
    n, d = 5018 / 60, rotor.RD2_D
    for v in (0.0, 2.5, 5.0, 10.0):
        j = v / (n * d)
        cti = np.interp(j, J, ct) if j >= J[0] else np.interp(5018, *rotor.static()[:2])
        print(f"   V {v:4.1f} m/s: J {j:.3f}, CT {cti:.4f}, thrust {cti * RHO * n ** 2 * d ** 4:.2f} N")
    print(f"   pitch speed 4.7 in x n = {4.7 * 0.0254 * n:.1f} m/s; best efficiency {eta.max():.3f} at J"
          f" {J[np.argmax(eta)]:.2f} (V = {J[np.argmax(eta)] * n * d:.1f} m/s)")

    print("\n6. RD-3's cruise propeller: thrust 2.82 N at 16 m/s (Ch 6), APC Electric data")
    best = None
    for p in ("apce_12x6", "apce_12x8", "apce_13x65", "apce_13x8", "apce_13x10", "apcsf_10x7"):
        sols = []
        for f in rotor.dynamic(p):             # every measured rpm; keep the closest match
            c = cruise_point(p, f, rotor.RD3_V_CRUISE, rotor.RD3_DRAG_CRUISE)
            if c is not None:
                sols.append((abs(c["rpm"] - f), f, c))
        if not sols:
            print(f"   {p:12s}: thrust not reached within the measured J range")
            continue
        _, f, c = min(sols, key=lambda s: s[0])
        st = rotor.thrust_power(p, 7000)[0]
        print(f"   {p:12s}: J {c['J']:.3f}, {c['rpm']:5.0f} rpm (data at {f}), eta {c['eta']:.3f},"
              f" shaft {c['P']:5.1f} W; static thrust at 7,000 rpm {st:5.1f} N")
        if p == "apce_12x8":
            best = (p, c)
    # 12 x 8 and 13 x 10 tie on efficiency (0.73); the 12 x 8 is smaller and lighter, keeps
    # more ground clearance and still gives about half RD-3's weight as static thrust.
    p, c = best
    pel = c["P"] / 0.85
    e = 148 * 0.80
    print(f"   choice: {p}, eta {c['eta']:.3f}; 45.1 W to the air needs {c['P']:.1f} W of shaft"
          f" power, {pel:.1f} W electrical (motor+ESC 0.85) -> {e / pel * 60:.0f} min on 80 % of"
          f" 148 Wh (propulsion only); T/W at 7,000 rpm {rotor.thrust_power(p, 7000)[0] / (3.5 * 9.807):.2f}")


if __name__ == "__main__":
    main()

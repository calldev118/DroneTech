"""Electromagnetism on RD-2: wires near the compass, and the motor (book Chapter 5, section 5.9).

  python3 em_demo.py

1. Field of a straight wire (Ampere) against the Earth's field, and the heading error.
2. Supply and return wires side by side: their fields almost cancel.
3. The motor: torque constant, back-EMF, motor current against battery current.
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import rd2  # noqa: E402

MU0 = 4e-7 * math.pi
B_H = 397.8          # horizontal Earth field at Hyderabad, mG (Chapter 4, ArduPilot tables)
MG_PER_T = 1e7       # 1 T = 10^4 G = 10^7 mG


def wire_field(I, r):
    """mG at distance r (m) from a long straight wire carrying I amperes."""
    return MU0 * I / (2 * math.pi * r) * MG_PER_T


def pair_field(I, r, d):
    """mG at distance r from the middle of a pair (out and back) d apart, in their plane."""
    return MU0 * I / (2 * math.pi) * (1 / (r - d / 2) - 1 / (r + d / 2)) * MG_PER_T


def heading_error(b):
    """Worst case: disturbance at right angles to the horizontal Earth field."""
    return math.degrees(math.atan2(b, B_H))


if __name__ == "__main__":
    print(f"Earth's horizontal field at Hyderabad: {B_H} mG")
    print("\n1. One wire carrying the battery current:")
    for I in (13.2, 30.0):
        for r in (0.02, 0.05, 0.10, 0.20):
            b = wire_field(I, r)
            print(f"   {I:4.1f} A at {r * 100:3.0f} cm: {b:6.0f} mG -> heading error up to "
                  f"{heading_error(b):4.1f} deg")

    print("\n2. Supply and return wires 6 mm apart (30 A):")
    for r in (0.05, 0.10, 0.20):
        b = pair_field(30.0, r, 0.006)
        print(f"   at {r * 100:3.0f} cm: {b:5.1f} mG -> heading error up to {heading_error(b):4.1f} deg "
              f"(single wire {wire_field(30.0, r):4.0f} mG)")

    kv = rd2.KV
    kt = 60 / (2 * math.pi * kv)
    w = rd2.hover_rpm() * 2 * math.pi / 60
    q = rd2.ideal_power(rd2.hover_thrust_per_motor()) / rd2.FM / w
    R_w, I0 = 0.10, 0.4           # winding resistance and no-load current (Ch 11 measures)
    i_m = q / kt + I0
    emf = kt * w
    v_m = emf + i_m * R_w
    duty = v_m / rd2.V_BATT
    print(f"\n3. Motor {kv} KV: Kt = Ke = 60 / (2 pi KV) = {kt:.5f} N m/A (= V s/rad)")
    print(f"   hover {rd2.hover_rpm():.0f} rpm = {w:.1f} rad/s, torque {q:.4f} N m")
    print(f"   motor current Q / Kt + I0 = {q / kt:.2f} + {I0} = {i_m:.2f} A")
    print(f"   back-EMF Ke w = {emf:.2f} V; plus I R = {i_m * R_w:.2f} V -> motor needs {v_m:.2f} V")
    print(f"   ESC duty {v_m:.2f} / {rd2.V_BATT} = {duty:.2f} -> battery current per motor about "
          f"{duty * i_m:.2f} A (x4 = {4 * duty * i_m:.1f} A, before ESC losses)")
    print(f"   copper loss I^2 R = {i_m ** 2 * R_w:.2f} W per motor")

"""Control effectors of RD-2: which motors change for each command, and how much
angular acceleration a 10 % thrust change buys about each axis.

Worked example 8.1 (Section 8.1). Run: python3 effectors/effectors.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402

# Quad X, ArduPilot/PX4 numbering (Ch 4): x forward, y right, z down (FRD).
# spin: +1 = counter-clockwise seen from above (CCW), -1 = clockwise (CW)
MOTORS = [  # (name, x, y, spin)
    ("1 front-right", +1, +1, +1),
    ("2 rear-left", -1, -1, +1),
    ("3 front-left", +1, -1, -1),
    ("4 rear-right", -1, +1, -1),
]


def effect(dT):
    """Body forces and moments (Fz up, L roll, M pitch, N yaw) for thrust changes dT (N)."""
    s, c = f.RD2_ARM_S, f.RD2_C
    up = sum(dT)
    roll = sum(-y * s * t for (_, x, y, _), t in zip(MOTORS, dT))     # right wing down +
    pitch = sum(x * s * t for (_, x, y, _), t in zip(MOTORS, dT))     # nose up +
    # a CCW propeller pushes the frame clockwise (seen from above) = +yaw in FRD
    yaw = sum(sp * c * t for (_, x, y, sp), t in zip(MOTORS, dT))
    return up, roll, pitch, yaw


def main():
    t0 = f.RD2_W / 4
    d = 0.10 * t0                                  # 10 % of hover thrust, 0.432 N
    cmds = {
        "climb": [+d, +d, +d, +d],
        "roll right": [-d, +d, +d, -d],            # left motors (2, 3) faster
        "pitch nose-up": [+d, -d, +d, -d],         # front motors (1, 3) faster
        "yaw right (CW)": [+d, +d, -d, -d],        # CCW motors (1, 2) faster
    }
    inertia = {"roll right": f.RD2_IXX, "pitch nose-up": f.RD2_IYY, "yaw right (CW)": f.RD2_IZZ}
    print(f"RD-2: hover thrust {t0:.2f} N per motor; each step changes it by +/-{d:.3f} N")
    for name, dT in cmds.items():
        up, l, m, n = effect(dT)
        line = (f"{name:15s} motors " + " ".join(f"{'+' if t > 0 else '-'}" for t in dT)
                + f"  Fz {up:+.2f} N  L {l:+.4f}  M {m:+.4f}  N {n:+.4f} N m")
        if name == "climb":
            line += f"  -> {up / f.RD2_MASS:.2f} m/s^2 up"
        else:
            mom = max(abs(l), abs(m), abs(n))
            acc = mom / inertia[name]
            line += f"  -> {acc:.1f} rad/s^2 = {np.degrees(acc):,.0f} deg/s^2"
        print(line)
    print("Inputs: 4 motor speeds. Degrees of freedom: 6. RD-2 cannot push sideways without tilting.")


if __name__ == "__main__":
    main()

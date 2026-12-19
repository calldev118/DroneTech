"""Tip speed, tip Mach number, blade-passing frequency and how sound levels add
and fall with distance.

Worked example 7.8 (Section 7.5).  Run:  python3 noise/noise.py   (from labs/ch07)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotor  # noqa: E402

A = rotor.A_SOUND


def tip(d_m, rpm, v_axial=0.0, a=A):
    vt = math.pi * d_m * rpm / 60
    return vt, vt / a, math.hypot(vt, v_axial) / a


def bpf(rpm, blades):
    """Blade-passing frequency in Hz: blades x revolutions per second."""
    return blades * rpm / 60


def a_weight_db(f):
    """IEC 61672 A-weighting in dB at frequency f (Hz)."""
    f2 = f * f
    ra = (12194.0 ** 2 * f2 * f2) / ((f2 + 20.6 ** 2) *
                                     math.sqrt((f2 + 107.7 ** 2) * (f2 + 737.9 ** 2)) *
                                     (f2 + 12194.0 ** 2))
    return 20 * math.log10(ra) + 2.00


def add_db(*levels):
    """Total level of incoherent sources."""
    return 10 * math.log10(sum(10 ** (l / 10) for l in levels))


CASES = [
    # name, diameter in, rpm, blades, axial speed m/s, speed of sound
    ("RD-2 hover (10 x 4.7, 2 blades)", 10, 4983, 2, 0.0, A),
    ("RD-2 at full thrust T/W 2", 10, 6853, 2, 0.0, A),
    ("RD-3 cruise (12 x 8, 16 m/s)", 12, 5379, 2, 16.0, A),
    ("5-inch racer, 3 blades, 30,000 rpm", 5, 30000, 3, 0.0, A),
    ("Ingenuity on Mars, 2,537 rpm", 1.21 / 0.0254, 2537, 2, 0.0, 240.0),
]


def main():
    print("Tip speed, Mach number and blade-passing frequency")
    for name, d_in, rpm, b, v, a in CASES:
        vt, m, mh = tip(d_in * 0.0254, rpm, v, a)
        f = bpf(rpm, b)
        print(f"  {name:36s} tip {vt:6.1f} m/s, Mach {m:.3f} (helical {mh:.3f}), BPF {f:6.0f} Hz,"
              f" A-weighting there {a_weight_db(f):+5.1f} dB")

    print("\nHow levels add and fall (incoherent sources, free field):")
    l1 = 60.0
    print(f"  one rotor {l1:.0f} dB -> two {add_db(l1, l1):.1f} dB -> four {add_db(*[l1] * 4):.1f} dB")
    for r in (1, 2, 4, 10, 30, 100):
        print(f"  distance {r:3d} m: {-20 * math.log10(r):6.1f} dB relative to 1 m")
    print("\nTip-speed scaling (same thrust, theory for a compact dipole source: intensity ~ U^6):")
    for ratio in (0.8, 0.9, 1.1, 1.25, 2.0):
        print(f"  tip speed x{ratio:.2f}: {60 * math.log10(ratio):+5.1f} dB (U^6), "
              f"{50 * math.log10(ratio):+5.1f} dB (U^5)")


if __name__ == "__main__":
    main()

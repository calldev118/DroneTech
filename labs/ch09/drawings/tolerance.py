"""Tolerances: stack-up (worst case, RSS, Monte Carlo), fits and position tolerance (Section 9.1).

1. Stack-up: the gap between RD-2's soft-mounted flight controller and the top plate.
2. Fits: the 20 mm arm tube in a printed clamp, and an ISO 286 H7/g6 shaft-in-bearing fit.
3. Position tolerance for a floating fastener (screw through clearance holes in both parts):
   T = H - F  (diameter of the position-tolerance zone = hole size - screw size, at MMC).

Run:  python labs/ch09/drawings/tolerance.py
"""
import math

import numpy as np

# chain of dimensions: (name, nominal mm, +/- tolerance mm, sign in the stack)
# The soft-mounted flight controller must not touch the top plate: if it does, the rubber
# grommets are bypassed and the frame's vibration goes straight into the IMU (R23).
STACK = [
    ("standoffs: space between the plates", 30.0, 0.10, +1),
    ("printed FC case base", 2.0, 0.20, -1),
    ("rubber grommets, as compressed", 6.0, 0.50, -1),
    ("FC circuit board (1.6 mm, +/-10 %)", 1.6, 0.16, -1),
    ("tallest part on the board + its connector", 19.6, 0.30, -1),
]


def stack(rng=np.random.default_rng(9), n=2_000_000):
    nom = sum(s * v for _, v, _, s in STACK)
    wc = sum(t for _, _, t, _ in STACK)
    rss = math.sqrt(sum(t * t for _, _, t, _ in STACK))
    # Monte Carlo: each tolerance is +/-3 sigma of a normal distribution centred on nominal
    samples = sum(s * rng.normal(v, t / 3, n) for _, v, t, s in STACK)
    return nom, wc, rss, samples


def main():
    nom, wc, rss, samp = stack()
    print("1. Stack-up of the gap between the flight controller and the top plate (positive = gap):")
    var = sum(t * t for _, _, t, _ in STACK)
    for name, v, t, s in STACK:
        print(f"   {'+' if s > 0 else '-'} {name:44s} {v:6.2f} +/- {t:.2f}   {t * t / var * 100:4.0f} % of the variance")
    print(f"   nominal gap {nom:.2f} mm")
    print(f"   worst case {nom - wc:+.2f} to {nom + wc:+.2f} mm  (sum of tolerances {wc:.2f})")
    print(f"   RSS        {nom - rss:+.2f} to {nom + rss:+.2f} mm  (root of sum of squares {rss:.2f})")
    lo, hi = np.percentile(samp, [0.135, 99.865])
    print(f"   Monte Carlo 99.73 % of builds between {lo:+.2f} and {hi:+.2f} mm;"
          f" {np.mean(samp < 0) * 100:.3f} % touch (gap < 0), about 1 build in"
          f" {1 / max(np.mean(samp < 0), 1e-9):,.0f}")

    print("\n2. Fits")
    tube_d, tube_t = 20.0, 0.05             # roll-wrapped tube: 20.00 +/- 0.05 mm
    bore_d, bore_t = 20.15, 0.15            # printed clamp bore as designed: FDM +/- 0.15 mm
    print(f"   arm tube {tube_d:.2f} +/- {tube_t:.2f} in printed clamp bore {bore_d:.2f} +/- {bore_t:.2f}:"
          f" clearance {bore_d - bore_t - tube_d - tube_t:+.2f} to {bore_d + bore_t - tube_d + tube_t:+.2f} mm"
          f" (closed up by the clamp screw)")
    # ISO 286, 10-18 mm: IT6 = 11 um, IT7 = 18 um; g: fundamental deviation -6 um
    hole = (0.000, 0.018)
    shaft = (-0.006 - 0.011, -0.006)
    print(f"   motor bearing seat 16 H7/g6: hole +{hole[0]:.3f}/+{hole[1]:.3f}, shaft {shaft[0]:.3f}/{shaft[1]:.3f}"
          f" -> clearance {hole[0] - shaft[1]:.3f} to {hole[1] - shaft[0]:.3f} mm (a sliding fit)")

    print("\n3. Motor mount: M3 screws through 3.2 mm holes in the mount and the motor's own threads")
    for H, F, kind in ((3.2, 3.0, "floating (clearance holes in both parts)"), ):
        print(f"   {kind}: T = H - F = {H} - {F} = {H - F:.1f} mm diameter zone at MMC")
    H, F = 3.2, 3.0
    print(f"   fixed fastener (the motor is threaded): T = (H - F) / 2 = {(H - F) / 2:.2f} mm for each part")
    # bonus tolerance: hole made at 3.30 (largest allowed if the hole is 3.2 +0.1/0)
    print(f"   a hole made at 3.30 mm (LMC) gets a bonus of 0.10: zone {(3.3 - F) / 2:.2f} mm")
    # what a 0.1 mm position error does: angle of a 16 mm hole pattern
    print(f"   a 0.1 mm shift across the 16 mm pattern tilts the motor by up to"
          f" {math.degrees(math.atan(0.1 / 16)):.2f} deg if it is forced to fit")


if __name__ == "__main__":
    main()

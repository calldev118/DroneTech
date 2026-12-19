"""Why carbon fibre blocks radio: skin depth and absorption loss (Section 9.5, ECE link).

Skin depth  delta = 1 / sqrt(pi f mu0 sigma)
Absorption  A = 8.686 t / delta  dB through a sheet of thickness t (plane wave; reflection adds more)
Conductivity of CF/epoxy in the plane of a woven plate: about 1e3 to 1e4 S/m (it varies with
lay-up and fibre type); across the thickness 10-100 x lower. Glass fibre and epoxy are insulators.

Run:  python labs/ch09/composites/rf_shield.py
"""
import math

MU0 = 4e-7 * math.pi
BANDS = [("RC 868 MHz (ELRS 868 / 915)", 0.868e9), ("GNSS L1 1575.42 MHz", 1.57542e9),
         ("RC / Wi-Fi 2.4 GHz", 2.44e9), ("video 5.8 GHz", 5.8e9)]
MATERIALS = [("CF/epoxy, low (1e3 S/m)", 1e3), ("CF/epoxy, high (1e4 S/m)", 1e4),
             ("aluminium (3.5e7 S/m)", 3.5e7)]
T = 1.5e-3     # 1.5 mm plate


def skin_depth(f, sigma):
    return 1 / math.sqrt(math.pi * f * MU0 * sigma)


def main():
    print(f"Skin depth and absorption through a {T * 1000:.1f} mm plate:")
    print(f"  {'band':30s}" + "".join(f"{m[0]:>28s}" for m in MATERIALS))
    for name, f in BANDS:
        cells = []
        for _, s in MATERIALS:
            d = skin_depth(f, s)
            A = 8.686 * T / d
            cells.append(f"{d * 1e6:8.1f} um {A:9.0f} dB")
        print(f"  {name:30s}" + "".join(f"{c:>28s}" for c in cells))
    d = skin_depth(1.57542e9, 1e3)
    print(f"\nEven at the low conductivity, 1.5 mm is {T / d:.1f} skin depths at GNSS L1:"
          f" the signal drops by {8.686 * T / d:.0f} dB = 1/{10 ** (8.686 * T / d / 10):.0f} of its power.")
    print("A GNSS receiver needs signals near -130 dBm; it has no margin for that. Antennas go on top,"
          " with open sky, never under or inside a carbon shell.")
    # 2.4 GHz wavelength and a slot
    lam = 3e8 / 2.44e9
    print(f"\n2.4 GHz wavelength {lam * 1000:.0f} mm: a slot or gap in a carbon shell narrower than about"
          f" {lam / 2 * 1000:.0f} mm (half a wavelength) passes little; plan windows of glass fibre instead.")


if __name__ == "__main__":
    main()

"""Typical properties of drone structural materials, and RD-2 / RD-3 constants for Chapter 9.

Every number here is a *typical* value for design at the concept stage. Real parts differ:
a printed part depends on the printer, the settings and the direction of the layers; a carbon
tube on its lay-up; a metal on its temper. Before a part flies, use the maker's datasheet or
test it (Lab 9.1).

Sources (see the chapter's Further reading):
  metals         ASM / MatWeb data sheets (6061-T6, 7075-T6, Ti-6Al-4V, carbon steel, 12.9 screws)
  woods, bamboo  USDA Forest Products Laboratory, Wood Handbook (FPL-GTR-282, 2021); bamboo
                 values are a mid-range of published tests on culm strips
  composites     supplier data for epoxy laminates and pultruded / roll-wrapped carbon tubes
  filaments      makers' technical data sheets (injection-moulded or printed test bars);
                 printed parts across the layers are much weaker (about half or less)
  foams          supplier data for EPS / XPS / EPO and EPP at 20-35 kg/m^3, order of magnitude
"""
import math

G = 9.80665

# name: (E GPa, density kg/m^3, strength MPa, elongation at break %, softening temp C, group, note)
# strength = tensile strength (yield for metals is in YIELD); softening = glass transition or
# heat deflection temperature, whichever limits a loaded part; None for metals and composites
MATERIALS = {
    "CF/epoxy, pultruded rod (UD)":   (135.0, 1600, 1500, 1.1, 120, "composite", "fibres all along the rod"),
    "CF/epoxy tube, roll-wrapped":    (100.0, 1550, 800, 1.0, 120, "composite", "mostly 0-degree plies"),
    "CF/epoxy plate, woven 0/90":     (70.0, 1600, 600, 1.0, 120, "composite", "3K twill plate, in 0 or 90"),
    "Glass/epoxy (G10, FR4)":         (20.0, 1850, 300, 2.0, 130, "composite", "PCB material too"),
    "Aluminium 6061-T6":              (68.9, 2700, 310, 12.0, None, "metal", "yield 276 MPa"),
    "Aluminium 7075-T6":              (71.7, 2810, 572, 11.0, None, "metal", "yield 503 MPa"),
    "Titanium Ti-6Al-4V":             (114.0, 4430, 950, 14.0, None, "metal", "yield 880 MPa"),
    "Steel, mild":                    (200.0, 7850, 400, 25.0, None, "metal", "yield 250 MPa"),
    "Birch plywood":                  (10.0, 680, 60, 2.0, None, "wood", "along the face grain"),
    "Balsa, medium (160 kg/m3)":      (3.71, 160, 21.6, 1.0, None, "wood", "Wood Handbook, bending"),
    "Bamboo (along the culm)":        (17.0, 700, 160, 2.0, None, "wood", "natural composite"),
    "PLA (printed)":                  (3.0, 1240, 50, 4.0, 55, "polymer", "stiff, brittle, softens 55 C"),
    "PETG (printed)":                 (2.0, 1270, 48, 20.0, 70, "polymer", "tough, easy to print"),
    "ABS (printed)":                  (2.1, 1040, 38, 10.0, 95, "polymer", "warps, yellows in sun"),
    "ASA (printed)":                  (2.0, 1070, 42, 15.0, 95, "polymer", "ABS that resists UV"),
    "Nylon PA12 (printed)":           (1.6, 1010, 45, 50.0, 80, "polymer", "tough; absorbs water"),
    "Polycarbonate (printed)":        (2.3, 1200, 60, 60.0, 115, "polymer", "tough, hot to print"),
    "PA-CF (carbon-filled nylon)":    (6.0, 1170, 80, 3.0, 110, "polymer", "stiff along the print lines"),
    "PA66-GF30 (moulded)":            (8.0, 1350, 150, 3.0, 200, "polymer", "moulded frame arms"),
    "TPU 95A (printed)":              (0.026, 1210, 35, 500.0, 80, "polymer", "rubbery: bumpers, mounts"),
    "Epoxy (cast)":                   (3.0, 1150, 70, 4.0, 60, "polymer", "room-temperature cure"),
    "EPS/XPS/EPO foam (30 kg/m3)":    (0.010, 30, 0.3, 3.0, 75, "foam", "wing cores, foam planes"),
    "EPP foam (30 kg/m3)":            (0.004, 30, 0.3, 25.0, 100, "foam", "bounces back after a crash"),
}

YIELD = {"Aluminium 6061-T6": 276, "Aluminium 7075-T6": 503, "Titanium Ti-6Al-4V": 880,
         "Steel, mild": 250}
FATIGUE = {"Aluminium 6061-T6": (96.5, 5e8), "Aluminium 7075-T6": (159, 5e8)}   # MPa at N cycles

# ---------------------------------------------------------------- RD-2 (Ch 1, 5, 7)
RD2_MASS = 1.762
RD2_W = RD2_MASS * G                       # 17.28 N
RD2_T_HOVER = RD2_W / 4                    # 4.32 N per motor
RD2_T_MAX = 2 * RD2_T_HOVER                # T/W 2: 8.64 N per motor
RD2_ARM_R0, RD2_ARM_R1 = 0.040, 0.225      # arm runs from the plate edge to the motor, m (Ch 5)
RD2_ARM_L = RD2_ARM_R1 - RD2_ARM_R0        # 0.185 m free length (cantilever)
RD2_ARM_BUDGET = 0.0425                    # kg per arm in the Ch 1 mass budget (frame 330 g)
RD2_TIP_MASS = 0.055 + 0.013               # motor + propeller at the arm tip, kg
RD2_RPM_HOVER, RD2_RPM_MAX = 4983, 6853    # Ch 7 (T/W 2)
RD2_F1_HOVER = RD2_RPM_HOVER / 60          # 83.1 Hz once per revolution
RD2_F1_MAX = RD2_RPM_MAX / 60              # 114.2 Hz
RD2_BLADES = 2
RD2_C = 0.0163                             # moment ratio Q/T, m (Ch 7)
RD2_IZZ = 0.02312                          # kg m^2 (Ch 5)

# ---------------------------------------------------------------- RD-3 (Ch 6, 8)
RD3_MASS = 3.5
RD3_W = RD3_MASS * G                       # 34.32 N
RD3_SPAN, RD3_CHORD = 2.0, 0.25
RD3_T_C = 0.092                            # SD7037 thickness ratio
RD3_DEPTH = RD3_T_C * RD3_CHORD            # 23 mm
RD3_N_LIMIT, RD3_N_ULT = 4.0, 6.0          # R38: +4 g limit, x1.5 ultimate
RD3_WING_BUDGET = 0.90                     # kg (Ch 8 parts list)


def props(name):
    E, rho, s, el, t, grp, note = MATERIALS[name]
    return dict(name=name, E=E * 1e9, rho=rho, strength=s * 1e6, elong=el, t_soft=t, group=grp, note=note)


def indices(name):
    """Specific stiffness and the Ashby indices for light ties, beams and plates (SI, per kg/m^3)."""
    p = props(name)
    return dict(tie=p["E"] / p["rho"], beam=math.sqrt(p["E"]) / p["rho"], plate=p["E"] ** (1 / 3) / p["rho"])


def main():
    print(f"{'material':32s} {'E GPa':>7s} {'rho':>6s} {'MPa':>6s} {'E/rho':>7s} {'beam':>7s} {'plate':>7s}")
    al = indices("Aluminium 6061-T6")
    for n in MATERIALS:
        p, ix = props(n), indices(n)
        print(f"{n:32s} {p['E'] / 1e9:7.3g} {p['rho']:6.0f} {p['strength'] / 1e6:6.4g}"
              f" {ix['tie'] / al['tie']:7.2f} {ix['beam'] / al['beam']:7.2f} {ix['plate'] / al['plate']:7.2f}")
    print("(indices relative to aluminium 6061-T6: larger = lighter for the same stiffness)")


if __name__ == "__main__":
    main()

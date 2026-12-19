"""Simple stand-in 3D bodies for the PM-19 parts whose models KiCad does not ship
(the two XT60PW connectors, the BVR4026 shunt and the SRP7028A inductor).

Each body is a list of boxes (x1, y1, z1, x2, y2, z2, colour) in footprint
coordinates: mm, x right, y DOWN as in the footprint editor, z up from the board.
pm19_pcb.py writes them as .wrl files (KiCad 3D viewer); step_bodies.py writes
the same boxes as .step files with FreeCAD, for the STEP export.
"""
YELLOW, GOLD, BLACK = "0.93 0.78 0.12", "0.85 0.65 0.25", "0.12 0.12 0.13"
COPPER, ALLOY = "0.80 0.45 0.25", "0.70 0.70 0.72"
BODIES = {   # simple stand-ins for the three parts whose models KiCad lacks
    "xt60m.wrl": [(-4.15, -16.35, 0, 11.35, -2.15, 8.1, YELLOW),
                  (-1.0, -2.15, 0.8, 1.0, 1.4, 2.8, GOLD), (6.2, -2.15, 0.8, 8.2, 1.4, 2.8, GOLD)],
    "xt60f.wrl": [(-11.35, -7.65, 0, 4.15, -2.15, 8.1, YELLOW),
                  (-10.5, -15.35, 0.6, 3.3, -7.65, 7.5, YELLOW),
                  (-8.2, -2.15, 0.8, -6.2, 1.4, 2.8, GOLD), (-1.0, -2.15, 0.8, 1.0, 1.4, 2.8, GOLD)],
    "shunt.wrl": [(-5.1, -3.4, 0, -2.4, 2.0, 1.2, COPPER), (2.4, -3.4, 0, 5.1, 2.0, 1.2, COPPER),
                  (-2.4, -3.4, 0.25, 2.4, 1.6, 1.2, ALLOY),
                  (-5.1, 2.8, 0, -2.9, 3.6, 0.6, COPPER), (2.9, 2.8, 0, 5.1, 3.6, 0.6, COPPER)],
    "srp7028.wrl": [(-3.65, -3.3, 0, 3.65, 3.3, 2.8, BLACK)],
}

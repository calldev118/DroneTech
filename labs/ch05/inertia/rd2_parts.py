"""RD-2 as a list of simple solid parts (book Chapter 5, sections 5.3 and 5.5).

Masses are the Ch 1 mass budget (1,762 g). Positions are our planned layout in the body
FRD frame (x forward, y right, z DOWN), origin at the centre of the frame plates, metres.
Each part is a point, a box, a thin rod or a thin ring, with the textbook inertia of that
shape about its own centre; parallel_axis() moves it to any other point.
"""
import numpy as np

S45 = np.sqrt(0.5)
DIAG = [(+S45, +S45), (-S45, -S45), (+S45, -S45), (-S45, +S45)]   # motors 1..4 (quad X)


def box_I(m, a, b, c):
    """Solid box, sides a (x), b (y), c (z)."""
    return m / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def rod_I(m, length, direction):
    """Thin rod along a unit vector: m L^2 / 12 about any axis through its centre at right angles."""
    u = np.asarray(direction, float) / np.linalg.norm(direction)
    return m * length ** 2 / 12 * (np.eye(3) - np.outer(u, u))


def ring_I(m, r):
    """Thin horizontal ring (wires laid around the plates)."""
    return m * r * r * np.diag([0.5, 0.5, 1.0])


def parts(battery_x=0.0):
    """List of (name, mass kg, centre xyz m, inertia 3x3 about own centre)."""
    P = []
    P.append(("frame plates", 0.110, (0, 0, 0), box_I(0.110, 0.14, 0.14, 0.04)))
    r0, r1 = 0.04, 0.225
    for i, (cx, cy) in enumerate(DIAG):
        rm = (r0 + r1) / 2
        P.append((f"arm {i + 1}", 0.0425, (cx * rm, cy * rm, 0), rod_I(0.0425, r1 - r0, (cx, cy, 0))))
        P.append((f"leg {i + 1}", 0.0125, (cx * 0.09, cy * 0.09, 0.09), rod_I(0.0125, 0.18, (0, 0, 1))))
        P.append((f"motor {i + 1}", 0.055, (cx * r1, cy * r1, -0.02),
                  0.055 * np.diag([(3 * 0.014 ** 2 + 0.03 ** 2) / 12] * 2 + [0.014 ** 2 / 2])))
        # a propeller at rest: average of a rod over all angles in its plane
        P.append((f"prop {i + 1}", 0.013, (cx * r1, cy * r1, -0.045),
                  0.013 * 0.254 ** 2 / 12 * np.diag([0.5, 0.5, 1.0])))
        P.append((f"ESC {i + 1}", 0.025, (cx * 0.11, cy * 0.11, 0.01), box_I(0.025, 0.05, 0.025, 0.008)))
    P.append(("battery", 0.520, (battery_x, 0, 0.045), box_I(0.520, 0.155, 0.048, 0.035)))
    P.append(("FC + power module", 0.070, (0, 0, -0.03), box_I(0.070, 0.08, 0.05, 0.02)))
    P.append(("GPS on mast", 0.040, (-0.04, 0, -0.12), box_I(0.040, 0.06, 0.06, 0.02)))
    P.append(("RC receiver + telemetry", 0.040, (-0.055, 0, -0.03), box_I(0.040, 0.05, 0.04, 0.015)))
    P.append(("wiring, connectors, screws", 0.090, (0, 0, 0), ring_I(0.090, 0.08)))
    P.append(("camera + gimbal", 0.300, (0.07, 0, 0.075), box_I(0.300, 0.08, 0.07, 0.08)))
    return P


def mass_and_cg(P):
    m = sum(p[1] for p in P)
    cg = sum(p[1] * np.array(p[2], float) for p in P) / m
    return m, cg


def parallel_axis(I_c, m, d):
    """Inertia about a point displaced by d from the part's own centre (Steiner's theorem)."""
    d = np.asarray(d, float)
    return I_c + m * (d @ d * np.eye(3) - np.outer(d, d))


def inertia_about(P, point):
    return sum(parallel_axis(I, m, np.array(c, float) - point) for _, m, c, I in P)
